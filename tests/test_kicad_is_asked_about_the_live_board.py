#!/usr/bin/env python3
"""In the plugin KiCad is asked about the board as it stands, not as last saved.

Two steps ask KiCad's own fill about a board FILE before they act: the via
stitching (which sites stand on the pour that holds the net together) and the
pour repair's last gate (is this pour really cut in two). On the command line
the step's input file is that board. In the plugin it is the board as last
SAVED, without the pours and tracks of the session: no stitch via was placed,
or a pour a new track had cut was called complete and left cut. Checked with
KiCad's answers replaced by a look at the file it is handed, so it runs without
KiCad:

  1. the repair's gate asks about the board its `stage_board_fn` gives, with
     the repair's own copper; without one, about its input file, as the
     command line does. That copper goes on its nets in either way a file
     names them, by number or, as KiCad 10 saves the live board, by name;
  2. in batch_route's in-memory run (the plugin's) that board is the live one
     with THIS run's tracks on it, or as it stands where the run has laid
     none, and no temporary file is left behind;
  3. the via stitching asks about the live copy the plugin's PCBData gives,
     drops it afterwards, and asks about the input file where there is none.

    python3 tests/test_kicad_is_asked_about_the_live_board.py
"""
import contextlib
import io
import os
import re
import shutil
import sys
import tempfile
from collections import Counter

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools'), TESTS_DIR]

import kicad_exact_fill                                          # noqa: E402
import repair_planes                                             # noqa: E402
import route                                                     # noqa: E402
import route_planes                                              # noqa: E402
from kicad_parser import parse_kicad_pcb                         # noqa: E402
from test_plane_tap_transaction import FULL, write_board         # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def quiet(fn, *a, **kw):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        r = fn(*a, **kw)
    return r, out.getvalue()


KEEPOUT = ('\t(zone (net 0) (net_name "") (layers "*.Cu") (uuid "00000000-0000-0000-0000-000000000902") (hatch edge 0.5) (connect_pads (clearance 0))'
           ' (min_thickness 0.25) (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed))'
           ' (fill (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon (pts (xy 8 11) (xy 12 11) (xy 12 15) (xy 8 15))))\n')


def names_for_numbers(text):
    """a board of numbered nets as KiCad 10 writes it: no table of them, each named where it is used"""
    name = dict(re.findall(r'^\t\(net (\d+) ("\w*")\)$', text, re.M))
    text = re.sub(r'^\t\(net \d+ "\w*"\)\n', '', text, flags=re.M).replace('(net 0) (net_name "") ', '')
    text = re.sub(r'\(net \d+\) \(net_name ("\w+")\)', r'(net \1)', text)
    return re.sub(r'\(net (\d+)( "\w+")?\)', lambda m: f'(net {name[m[1]]})', text)


def copper(path):
    """tracks and vias of a board file by the name of their net"""
    pcb, _ = quiet(parse_kicad_pcb, path)
    return Counter(pcb.nets[c.net_id].name if c.net_id in pcb.nets else c.net_id for c in [*pcb.segments, *pcb.vias])


def nets_with_tracks(path):
    pcb, _ = quiet(parse_kicad_pcb, path)
    return sorted({pcb.nets[s.net_id].name for s in pcb.segments})


def main():
    tmp = tempfile.mkdtemp(prefix='live_board_')
    saved, live, cut, named = (os.path.join(tmp, f'{n}.kicad_pcb') for n in ('saved', 'live', 'cut', 'named'))
    # G poured on the back; its pad P stands in a ring of the signal S laid in
    # this session, which cuts the pour. T is still to be routed.
    pads = [('P', 10, 10, 'G', 'th', 1.0, 1.0), ('Y', 4, 4, 'G', 'th', 1.0, 1.0),
            ('S1', 8, 8, 'S', 'B.Cu', .3, .3), ('S2', 12, 12, 'S', 'B.Cu', .3, .3),
            ('T1', 4, 16, 'T', 'B.Cu', .5, .5), ('T2', 16, 16, 'T', 'B.Cu', .5, .5)]
    ring = [(8, 8, 12, 8, 'S', 'B.Cu'), (12, 8, 12, 12, 'S', 'B.Cu'), (12, 12, 8, 12, 'S', 'B.Cu'), (8, 12, 8, 8, 'S', 'B.Cu')]
    write_board(saved, pads, [('G', 'B.Cu', FULL)], [])
    write_board(live, pads, [('G', 'B.Cu', FULL)], ring)
    copies, asked = [], []

    def copy_of_live():
        fd, p = tempfile.mkstemp(suffix='.kicad_pcb', dir=tmp)
        os.close(fd)
        shutil.copyfile(live, p)
        copies.append(p)
        return p

    def unconnected(board_file, *a, **kw):
        asked.append(nets_with_tracks(board_file))
        return []                                                # (KiCad: nothing is open)

    was = kicad_exact_fill.exact_unconnected, kicad_exact_fill.refill_islands, repair_planes.repair_planes
    try:
        kicad_exact_fill.exact_unconnected = unconnected
        kw = dict(track_width=.2, clearance=.15, via_size=.4, via_drill=.2, hole_to_hole_clearance=.2,
                  board_edge_clearance=.3, routing_layers=['B.Cu'], net_track_widths={}, return_results=True)
        print("1. the repair's gate")
        for what, given, stage, want in (('the staged board', saved, copy_of_live, ['S']),
                                         ('its input file without one', live, None, ['S'])):
            asked.clear()
            pcb, _ = quiet(parse_kicad_pcb, live)
            quiet(repair_planes.repair_planes, given, '', ['G'], ['B.Cu'], pcb_data=pcb, stage_board_fn=stage, **kw)
            check(f'asks about {what}', len(asked) >= 1 and all(a == want for a in asked), asked)

        # G poured inside, its pad X still to be joined and its pad Z in a keep-out: the repair lays a via for X and asks
        # KiCad about the rest. The staged board as KiCad 10 saves it, its nets by name; the plugin's own numbers are others
        write_board(cut, [('S1', 3, 17, 'S', 'F.Cu', .6, .6), ('S2', 17, 17, 'S', 'F.Cu', .6, .6), ('Y', 4, 4, 'G', 'th', 1.2, 1.2),
                          ('X', 10, 6, 'G', 'F.Cu', .6, .6), ('Z', 10, 13, 'G', 'F.Cu', .6, .6), ('A', 3, 10, 'A', 'F.Cu', .6, .6)],
                    [('G', 'In1.Cu', FULL)], [(3, 17, 17, 17, 'S', 'F.Cu')])
        text = open(cut, encoding='utf-8').read().rstrip()[:-1] + KEEPOUT + ')\n'
        text = re.sub(r'\(net ([1-9])', lambda m: f'(net {int(m[1]) + 3}', text)
        open(cut, 'w', encoding='utf-8').write(text)
        open(named, 'w', encoding='utf-8').write(names_for_numbers(text))
        laid = []
        kicad_exact_fill.exact_unconnected = lambda f, *a, **k: laid.append(copper(f)) or []
        pcb, _ = quiet(parse_kicad_pcb, cut)
        quiet(repair_planes.repair_planes, cut, '', ['G'], ['In1.Cu'], pcb_data=pcb,
              stage_board_fn=lambda: shutil.copy(named, os.path.join(tmp, 'copy.kicad_pcb')),
              **{**kw, 'routing_layers': ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']})
        check('on a board that names its nets, what the repair laid is on its net',
              laid and all(c['S'] == 1 and c['G'] > 0 and set(c) == {'S', 'G'} for c in laid), laid)
        kicad_exact_fill.exact_unconnected = unconnected
        text = open(live, encoding='utf-8').read()               # (its nets: G 1, S 2, T 3)
        for what, body, n in (('by number', text, dict(G=1, S=2)), ('by name', names_for_numbers(text), dict(G=2, S=7))):
            src, dst = os.path.join(tmp, 'src.kicad_pcb'), os.path.join(tmp, 'dst.kicad_pcb')
            open(src, 'w', encoding='utf-8').write(body)
            quiet(repair_planes._write_output, src, dst, [dict(start=(4, 5), end=(4, 7), width=.2, layer='B.Cu', net_id=n['G'])],
                  [dict(x=4, y=7, size=.4, drill=.2, layers=['F.Cu', 'B.Cu'], net_id=n['G'])],
                  net_id_to_name={v: k for k, v in n.items()}, exclude_net_ids=[n['S']])
            pcb, _ = quiet(parse_kicad_pcb, dst)
            on = [pcb.nets[c.net_id].name for c in [*pcb.segments, *pcb.vias]]
            check(f'a file that names its nets {what}: the new track and via are on G, the ripped S is gone', on == ['G', 'G'], on)

        print("2. the plugin's route step")
        got = []

        def repair(*a, stage_board_fn=None, **k):
            got.append(stage_board_fn and nets_with_tracks(stage_board_fn()))
            return 0, 0, [], [], [], {}
        repair_planes.repair_planes = repair
        copies.clear()
        there = set(os.listdir(tempfile.gettempdir()))
        pcb, _ = quiet(parse_kicad_pcb, live)                    # (its ring locked: G stays cut in two)
        for s in pcb.segments:
            s.locked = True
        _, log = quiet(route.batch_route, saved, '', ['G', 'T'], layers=['B.Cu'], clearance=.15, track_width=.2,
                       via_size=.4, via_drill=.2, pcb_data=pcb, return_results=True, stage_board_fn=copy_of_live)
        check("hands the repair the live board with this run's track T", got == [['S', 'T']], (got, log[-600:]))
        got.clear()
        _, log = quiet(route.batch_route, saved, '', ['G'], layers=['B.Cu'], clearance=.15, track_width=.2,
                       via_size=.4, via_drill=.2, pcb_data=pcb, return_results=True, stage_board_fn=copy_of_live)
        check('and the live board as it stands where the run has laid nothing', got == [['S']], (got, log[-600:]))
        left = [p for p in copies if os.path.exists(p)] + [
            f for f in set(os.listdir(tempfile.gettempdir())) - there if f.endswith(('.kicad_pcb', '.kicad_pro'))]
        check('and leaves no temporary board behind', copies and not left, left)
        repair_planes.repair_planes = was[2]

        print('3. the via stitching')

        def fill(board_file, *a, **k):
            asked.append(nets_with_tracks(board_file))
            return {('G', 'B.Cu'): [[(1, 1), (19, 1), (19, 19), (1, 19)]]}
        kicad_exact_fill.refill_islands = fill
        for what, provider, given in (('the live copy', lambda: (copy_of_live(), None), saved),
                                      ('its input file where the board was read from one', None, live)):
            asked.clear(), copies.clear()
            pcb, _ = quiet(parse_kicad_pcb, live)
            pcb.live_copy_provider = provider
            g = next(i for i, n in pcb.nets.items() if n.name == 'G')
            val, _ = quiet(route_planes._build_exact_stitch_validator, pcb, [g], {g: 'G'}, {g: {'B.Cu'}}, given, [], [], [], [])
            check(f'asks about {what}', asked == [['S']] and val and val[g], (asked, val))
            check('   and drops it' if provider else '   and leaves it there',
                  not any(os.path.exists(p) for p in copies) and os.path.isfile(live), copies)
        pcb.live_copy_provider = lambda: (None, None)            # (KiCad could not save it)
        val, _ = quiet(route_planes._build_exact_stitch_validator, pcb, [g], {g: 'G'}, {g: {'B.Cu'}}, saved, [], [], [], [])
        check('asks about nothing where the live board could not be saved', val is None, val)
    finally:
        kicad_exact_fill.exact_unconnected, kicad_exact_fill.refill_islands, repair_planes.repair_planes = was
        shutil.rmtree(tmp, ignore_errors=True)
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
