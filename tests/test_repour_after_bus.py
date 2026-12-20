#!/usr/bin/env python3
"""autoroute's planes step after the bus step (repour_after_bus) and its reshape (seed_pours): when each acts.

  python3 tests/test_repour_after_bus.py

The pass reads the bus step's own real-fill audit of its plane balls from the step's summary, and pours the planes
again round the step's copper (route_planes --keep-copper, the planes and seeds the first pass kept) only where a
ball of a net sharing a layer is left cut off or on no pour; the board poured is kept only when the same audit
finds more balls joined and none of those joined before lost. Here the audit is answered by a stand-in (a module in
place of route_bus, the only thing replaced), the pours are route_planes' own on a synthetic 4-layer board:

1. no ball cut or on no pour: nothing is poured and one decision says so;
2. only balls of a net poured alone on its layer: nothing is poured, and the decision says why;
3. a ball of a shared layer's net cut off, the board poured again joins it: kept -- the recorded step carries
   --keep-copper, the chain goes on from it, the board's copper is the same, the decision names the ball joined and
   every ball still left;
4. the board poured again would lose a ball joined before: not kept -- the chain stays on the bus step's board, the
   decision names the ball it would lose;
5. a summary that reads no plane ball: nothing is poured, said so;
6. with no bus step in the chain (no `bus`, or one missing what it needs), the reshape asks nothing and returns the
   board as poured.
The real-fill case of a ball the pass joins is test_repour_after_bus_fill.py (it needs KiCad).
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from run_utils import evidence, run_step     # noqa: E402
from synth import RoutingBoard               # noqa: E402
import autoroute as ar                       # noqa: E402

PLANES = [('GND', 'In2.Cu'), ('BG', 'In1.Cu'), ('RG', 'In1.Cu')]


def board(path):
    b = RoutingBoard(w=40, h=30, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    for i, (x, y) in enumerate(((3, 3), (37, 3), (3, 27), (37, 27), (20, 25))):
        b.pad('B%d' % i, x, y, 'BG')
    for i, x in enumerate((6, 10, 14)):
        b.pad('R%d' % i, x, 8, 'RG')
    b.pad('G1', 20, 15, 'GND')
    b.seg(6, 8, 6.5, 8.5, 'RG', w=0.2)
    b.via(6.5, 8.5, 'RG')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    return path


class Audit:
    """route_bus in the pass's hands: plane_balls_grade answers ANSWER (off, cut) and records each call"""
    def __init__(self, off=(), cut=()):
        self.answer, self.calls = (list(off), list(cut)), []

    def plane_balls_grade(self, path, refs, log=None, board=None):
        self.calls.append((path, list(refs), board))
        off, cut = self.answer
        return {'balls': 5, 'joined': 5 - len(off) - len(cut), 'off': [f'{k} (X)' for k in off],
                'cut': [f'{k} (X)' for k in cut]}


def summary(routed, off=(), cut=(), plane_balls=True):
    """the bus step's summary beside ROUTED, its group's audit OFF / CUT"""
    stem = routed[:-len('.kicad_pcb')]
    os.makedirs(stem + '.bus', exist_ok=True)
    group = stem + '.bus/group.summary.json'
    with open(group, 'w', encoding='utf-8') as fh:
        json.dump({'grade': {'plane_balls': {'balls': 5, 'joined': 5 - len(off) - len(cut),
                                             'off': [f'{k} (X)' for k in off], 'cut': [f'{k} (X)' for k in cut]}}
                   if plane_balls else {}}, fh)
    with open(ar.bus_summary_path(routed), 'w', encoding='utf-8') as fh:
        json.dump({'buses': [{'src': 'U1', 'dest': 'U2', 'group': group}]}, fh)


def chain_on(routed, work, seeds=()):
    """a chain on ROUTED, the analysis' planes, and its pour() as run_plan builds it"""
    os.makedirs(work, exist_ok=True)
    ch = ar.Chain(routed, work)
    a = dict(planes=list(PLANES), pour_seeds=list(seeds), bus={'arrays': ['R0'], 'buses': [{'src': 'U1'}]},
             clearance=0.15, kept_pours=False, board_rules=False)

    def pour(planes, tag, parent=None, seeds=(), keep_copper=False):
        return ch.run('planes', [
            '{IN}', '{OUT}', '--nets', *[n for n, _ in planes], '--plane-layers', *[l for _, l in planes],
            '--clearance', str(a['clearance']),
            *[v for n, l, (x, y) in seeds for v in ('--via-place', f'{n}:{l}:{x:.4f},{y:.4f}')],
            *(['--keep-copper'] if keep_copper else [])], tag, parent=parent)[0]
    return ch, a, pour


def run_pass(routed, work, audit):
    real = ar._awx
    ar._awx = lambda: audit
    try:
        ch, a, pour = chain_on(routed, work)
        with contextlib.redirect_stdout(io.StringIO()):
            got = ar.repour_after_bus(ch, a, pour, routed)
    finally:
        ar._awx = real
    return ch, got


def copper(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    return (sorted((s.layer, round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4), s.net_id)
                   for s in pcb.segments), sorted((round(v.x, 4), round(v.y, 4), v.net_id) for v in pcb.vias))


def main():
    tmp = tempfile.mkdtemp(prefix='repour_')
    try:
        src = evidence(board(os.path.join(tmp, 'in.kicad_pcb')))
        routed = os.path.join(tmp, 'routed.kicad_pcb')
        run_step([os.path.join(ROOT, 'py_router', 'route_planes.py'), src, routed, '--nets', *[n for n, _ in PLANES],
                  '--plane-layers', *[l for _, l in PLANES], '--clearance', '0.15'], outputs=[routed])

        # 1. nothing cut
        summary(routed)
        audit = Audit()
        ch, got = run_pass(routed, os.path.join(tmp, 'w1'), audit)
        d = ch.decisions[-1]
        assert got is None and not ch.steps and not audit.calls, (got, ch.steps, audit.calls)
        assert d['tag'] == 'planes_again' and not d['kept'] and 'no plane ball the bus step left cut off' in d['why'], d
        print('OK  nothing cut: nothing poured, one decision says so')

        # 2. only a ball of a net poured alone on its layer
        summary(routed, cut=['G1.1'])
        ch, got = run_pass(routed, os.path.join(tmp, 'w2'), Audit())
        d = ch.decisions[-1]
        assert got is None and not ch.steps and 'poured alone on their layer' in d['why'] and 'G1.1' in d['why'], d
        print('OK  a ball of a net alone on its layer: nothing poured, said why')

        # 3. a shared layer's ball cut off, joined by the board poured again
        summary(routed, off=['B0.1'], cut=['R1.1'])
        ch, got = run_pass(routed, os.path.join(tmp, 'w3'), Audit(off=['B0.1']))
        d = ch.decisions[-1]
        assert got and d['kept'] and d['joined'] == ['R1.1'] and d['lost'] == [], d
        assert d['left'] == {'B0.1': 'on no pour'} and 'joined R1.1' in d['why'] and 'still not joined' in d['why'], d
        assert ch.cur == got and ch.steps and '--keep-copper' in ch.steps[-1]['argv'], (ch.cur, ch.steps)
        assert copper(got) == copper(routed), 'the pour after the bus step changed the copper'
        print('OK  a cut ball joined by the pour after the bus step: kept, copper unchanged, named')

        # 4. ...and a pour that would lose a ball joined before
        summary(routed, cut=['R1.1'])
        ch, got = run_pass(routed, os.path.join(tmp, 'w4'), Audit(cut=['R2.1']))
        d = ch.decisions[-1]
        assert got is None and not d['kept'] and d['lost'] == ['R2.1'] and 'it would lose R2.1' in d['why'], d
        assert ch.cur == os.path.abspath(routed), ch.cur
        print('OK  a pour that would lose a joined ball: not kept, the chain stays on the bus step\'s board')

        # 5. a summary with no plane-ball audit
        summary(routed, plane_balls=False)
        ch, got = run_pass(routed, os.path.join(tmp, 'w5'), Audit())
        assert got is None and not ch.steps and 'reads no plane ball' in ch.decisions[-1]['why'], ch.decisions
        print('OK  no audit in the summary: nothing poured, said so')

        # 6. the reshape with no bus step in the chain asks nothing
        def refuse(*a_, **k_):
            raise AssertionError('the supply test was asked with no bus step')
        for bus in ({}, {'arrays': ['R0'], 'buses': [{'src': 'U1'}], 'missing': 'ortools'}):
            ch, a, pour = chain_on(routed, os.path.join(tmp, 'w6'))
            a['bus'] = bus
            out = ar.seed_pours(ch, a, routed, pour, supply=refuse)
            assert out == routed and not ch.steps and not ch.decisions and a['pour_seeds'] == [], (out, ch.decisions)
        print('OK  no bus step: the reshape asks nothing and returns the board as poured')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
