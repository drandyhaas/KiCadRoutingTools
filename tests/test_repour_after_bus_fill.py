#!/usr/bin/env python3
"""autoroute's planes step after the bus step (repour_after_bus) joins a ball the bus step's copper left off its
net's pour -- by KiCad's own fill, before and after.

  python3 tests/test_repour_after_bus_fill.py

A synthetic 4-layer board: a 3x3 ball array whose centre ball is of a rail (P) poured as a region of In1.Cu, its
four corner balls of the net poured as that layer's background (Q), two capacitors of P and two of Q, and a signal
net (S) between them. The planes are poured first, as the chain pours them before its bus step. Then the bus step's
copper: the centre ball dropped to a via on the diagonal beside it -- the place its four neighbours share, which the
split gave to the background, between the rail's ball and the background's balls --, the capacitors' vias, and a run
of S across the split layer. The step's own audit (route_bus.plane_balls_grade, KiCad's filler) reads the centre
ball on no pour. The pass pours the planes again round that copper: the ball's via now seeds its net's share, so the
same audit reads it joined; no ball joined before is lost, every track and via is as the bus step left it, and the
pass keeps the board and names the ball. Needs KiCad's python (the filler); without it, SKIP.
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('tests', 'py_router', 'awx'):
    sys.path.insert(0, os.path.join(ROOT, _d))

RUN_ALL_TIMEOUT = 300

from run_utils import evidence, run_step     # noqa: E402
from synth import RoutingBoard               # noqa: E402

PLANES = [('P', 'In1.Cu'), ('Q', 'In1.Cu')]


class Board(RoutingBoard):
    def grid(self, ref, x0, y0, nets, pitch=1.0):
        pads = []
        for r, row in enumerate(nets):
            for c, net in enumerate(row):
                pads.append('(pad "%s%d" smd circle (at %s %s) (size 0.5 0.5) (layers "F.Cu" "F.Mask") '
                            '(net %d "%s") (uuid "%s"))' % ('ABC'[r], c + 1, c * pitch, r * pitch, self.net(net), net,
                                                          self._uid()))
        self.items.append(
            '  (footprint "synth:BGA" (layer "F.Cu") (uuid "%s") (at %s %s)\n'
            '    (property "Reference" "%s" (at 0 -2 0) (layer "F.SilkS") (uuid "%s")\n'
            '      (effects (font (size 0.5 0.5) (thickness 0.1))))\n    %s\n  )'
            % (self._uid(), x0, y0, ref, self._uid(), '\n    '.join(pads)))


def board(path):
    b = Board(w=40, h=30, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    b.grid('U1', 8, 13, [['Q', 'S', 'Q'], ['S', 'P', 'S'], ['Q', 'S', 'Q']])
    b.pad('C1', 30, 15, 'P')
    b.pad('C2', 30, 20, 'P')
    b.pad('C3', 20, 5, 'Q')
    b.pad('C4', 20, 25, 'Q')
    b.pad('R1', 35, 8, 'S')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    return path


def copper(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    return (sorted((s.layer, round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4), s.net_id)
                   for s in pcb.segments), sorted((round(v.x, 4), round(v.y, 4), v.net_id) for v in pcb.vias))


def main():
    import kicad_exact_fill as kf
    if not kf.find_kicad_python():
        print('SKIP: no KiCad python to fill the pours with (kicad_exact_fill)')
        return 77
    import autoroute as ar
    import route_bus as rb
    from kicad_parser import parse_kicad_pcb
    from kicad_writer import add_tracks_and_vias_to_pcb
    tmp = tempfile.mkdtemp(prefix='repour_fill_')
    try:
        src = evidence(board(os.path.join(tmp, 'in.kicad_pcb')))
        pre = os.path.join(tmp, 'pre.kicad_pcb')
        run_step([os.path.join(ROOT, 'py_router', 'route_planes.py'), src, pre, '--nets', *[n for n, _ in PLANES],
                  '--plane-layers', *[l for _, l in PLANES], '--clearance', '0.15'], outputs=[pre])
        # (the bus step's copper on the board it was handed)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(pre)
        ids = {n.name: i for i, n in pcb.nets.items()}
        trk = lambda a, b, net, w=0.15, layer='F.Cu': dict(start=a, end=b, width=w, layer=layer, net_id=ids[net])  # noqa: E731
        via = lambda x, y, net: dict(x=x, y=y, size=0.45, drill=0.2, layers=['F.Cu', 'B.Cu'], net_id=ids[net])  # noqa: E731
        tracks = [trk((9, 14), (9.5, 14.5), 'P'), trk((30, 15), (30.8, 15), 'P'), trk((30, 20), (30.8, 20), 'P'),
                  trk((20, 5), (20.8, 5), 'Q'), trk((20, 25), (20.8, 25), 'Q'), trk((15, 4), (15, 24), 'S', 0.2, 'In1.Cu')]
        vias = [via(9.5, 14.5, 'P'), via(30.8, 15, 'P'), via(30.8, 20, 'P'), via(20.8, 5, 'Q'), via(20.8, 25, 'Q')]
        routed = os.path.join(tmp, 'routed.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            add_tracks_and_vias_to_pcb(pre, routed, tracks, vias, [],
                                       net_id_to_name={i: n.name for i, n in pcb.nets.items()})
        shutil.copy(pre[:-len('.kicad_pcb')] + '.kicad_pro', routed[:-len('.kicad_pcb')] + '.kicad_pro')
        g = rb.plane_balls_grade(routed, ['U1'], log=lambda *a: None, board=pre)
        if g.get('skipped'):
            print(f"SKIP: the pours could not be filled ({g['skipped']})")
            return 77
        assert 'U1.B2 (P)' in g['off'] + g['cut'], f'the rail ball should be left off its pour: {g}'
        # (the step's summary, its group's audit as the step wrote it)
        stem = routed[:-len('.kicad_pcb')]
        os.makedirs(stem + '.bus', exist_ok=True)
        with open(stem + '.bus/group.summary.json', 'w', encoding='utf-8') as fh:
            json.dump({'grade': {'plane_balls': g}}, fh)
        with open(ar.bus_summary_path(routed), 'w', encoding='utf-8') as fh:
            json.dump({'buses': [{'src': 'U1', 'dest': 'U2', 'group': stem + '.bus/group.summary.json'}]}, fh)
        work = os.path.join(tmp, 'work')
        os.makedirs(work)
        ch = ar.Chain(routed, work)
        a = dict(planes=list(PLANES), pour_seeds=[], bus={'arrays': ['U1'], 'buses': [{'src': 'U1'}]},
                 clearance=0.15, kept_pours=False, board_rules=False)

        def pour(planes, tag, parent=None, seeds=(), keep_copper=False):
            return ch.run('planes', ['{IN}', '{OUT}', '--nets', *[n for n, _ in planes], '--plane-layers',
                                     *[l for _, l in planes], '--clearance', str(a['clearance']),
                                     *(['--keep-copper'] if keep_copper else [])], tag, parent=parent)[0]
        with contextlib.redirect_stdout(io.StringIO()):
            got = ar.repour_after_bus(ch, a, pour, pre)
        d = ch.decisions[-1]
        assert got and d['kept'] and 'U1.B2' in d['joined'] and d['lost'] == [], d
        assert copper(got) == copper(routed), 'the pour after the bus step changed the copper'
        g2 = rb.plane_balls_grade(got, ['U1'], log=lambda *a: None, board=pre)
        assert 'U1.B2 (P)' not in g2['off'] + g2['cut'], g2
        print(f"OK  the rail ball the bus step's copper left off its pour is joined by the pour after it ({d['why']})")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
