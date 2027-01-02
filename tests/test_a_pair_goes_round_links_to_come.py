#!/usr/bin/env python3
"""A pair goes round the short links that are still to be laid (py_router/obstacle_costs.py: links_to_come, priced by route_diff.py).

  python3 tests/test_a_pair_goes_round_links_to_come.py

The pairs are laid first. Where the straight way of one leads between two rows of pads that short lines are still to join, each such line goes under it by two vias afterwards, or round.

1. WHAT IS PRICED: the straight line between two pads of a net on one face, as wide as its track with its clearance, at two vias for whoever crosses it; not one longer than two vias are worth in
   track, nor of a net that this step routes, that has a pour or a track already, nor one that another pad lies in, nor between pads of one part, nor to one that is drilled, nor from a pad that
   stands between the two of a pair, as on an HDMI connector.
2. A PAIR whose straight way crosses eight such links goes round them all, the two lines still coupled, and no links are crossed; without the price it goes straight across.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import route_diff  # noqa: E402
import obstacle_costs as OC  # noqa: E402
import rust_alloc  # noqa: E402,F401
from kicad_parser import parse_kicad_pcb  # noqa: E402
from obstacle_map import build_base_obstacle_map  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from test_circuit_record import board, pad, part  # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('ok   ' if cond else 'FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


LINKS = range(8)
ROWS = [part('RN1', 16, 8, [pad(k + 1, k, 0, f'L{k}', (0.5, 0.5)) for k in LINKS]), part('RN2', 16, 12, [pad(k + 1, k, 0, f'L{k}', (0.5, 0.5)) for k in LINKS])]
ENDS = [part('J1', 5, 9.75, [pad(1, 0, 0, 'D_P', (0.3, 0.3)), pad(2, 0, 0.5, 'D_N', (0.3, 0.3))]), part('U1', 35, 9.75, [pad(1, 0, 0, 'D_P', (0.3, 0.3)), pad(2, 0, 0.5, 'D_N', (0.3, 0.3))])]


def priced(pcb, cfg, pairs):
    """(links_to_come's rows, what it says) on the map of all that stands on PCB"""
    with contextlib.redirect_stdout(io.StringIO()):
        on = build_base_obstacle_map(pcb, cfg, [])
    with contextlib.redirect_stdout(io.StringIO()) as said:
        return OC.links_to_come(pcb, cfg, pairs, on).tolist(), said.getvalue()


def crossed(pcb):
    """how many of the links the pair's tracks cross on their face"""
    from shapely.geometry import LineString
    its = [LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]) for s in pcb.segments if s.layer == 'F.Cu' and pcb.nets[s.net_id].name.startswith('D_')]
    return sum(any(LineString([(16 + k, 8), (16 + k, 12)]).intersects(t) for t in its) for k in LINKS)


def main():
    with tempfile.TemporaryDirectory(prefix='links_') as td:
        cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.1, track_width=0.2, clearance=0.2, via_size=0.5, via_drill=0.3)
        far = 2 * cfg.via_cost * 0.1
        more = [part('R1', 3, 3, [pad(1, 0, 0, 'FAR'), pad(2, 2, 0, 'ONE')]), part('R2', 3 + far + 1, 3, [pad(1, 0, 0, 'FAR')]), part('R3', 3, 17, [pad(1, 0, 0, 'LAID'), pad(2, 2, 0, 'OWN')]),
                part('R4', 9, 17, [pad(1, 0, 0, 'LAID'), pad(2, 2, 0, 'OWN')]), part('R5', 12, 3, [pad(1, 0, 0, 'ONE'), pad(2, 1.2, 0, 'ONE')]), part('R6', 30, 17, [pad(1, 0, 0, 'POUR')]),
                part('R7', 33, 17, [pad(1, 0, 0, 'POUR')]), part('R8', 27, 3, [pad(1, 0, 0, 'SHUT')]), part('R9', 31, 3, [pad(1, 0, 0, 'SHUT')]), part('TP1', 29, 3, [pad(1, 0, 0, 'N')]), '\t(segment (start 3 17) (end 9 17) (width 0.2) (layer "F.Cu") (net "LAID"))\n',
                '\t(zone (net "POUR") (net_name "POUR") (layer "B.Cu") (uuid "0e000000-0000-4000-8000-0000000000dd") (hatch edge 0.5) (connect_pads (clearance 0.2)) (min_thickness 0.2)\n'
                '\t\t(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts (xy 28 15) (xy 35 15) (xy 35 19) (xy 28 19))))\n']
        pcb = read(board(td, 'priced', [*ROWS, *ENDS, *more], size=(40, 20)))
        ids = {n.name: i for i, n in pcb.nets.items()}
        rows, said = priced(pcb, cfg, [(ids['D_P'], ids['D_N']), (ids['OWN'], ids['LAID'])])
        cols = {x for _l, x, _y, _c in rows}
        ok('1. each of the eight links and the one from R1 to the nearer pad of R5, and no other', f'{len(LINKS) + 1} short link(s)' in said and {160 + 10 * k for k in LINKS} <= cols and min(cols) == 48 and max(cols) == 232,
           (said, sorted(cols)))
        over = [c for _l, x, y, c in rows if y == 100 and x < 168]
        ok('1. ...on their own face, as wide as they will lie, at two vias across', {layer for layer, *_r in rows} == {0} and len(over) == 5 and abs(sum(over) - 2 * cfg.via_cost_units()) < 5
           and all(78 <= y <= 122 for _l, x, y, _c in rows if x >= 158), (over, rows[:4]))
        three = [pad(k + 1, 0, 0.5 * k, n, (0.3, 0.3)) for k, n in enumerate(('D_P', 'MID', 'D_N', 'SIDE'))]
        pcb = read(board(td, 'between', [part('J1', 5, 9.5, three), part('U1', 15, 9.5, three)], size=(40, 20)))
        ids = {n.name: i for i, n in pcb.nets.items()}
        rows, _said = priced(pcb, cfg, [(ids['D_P'], ids['D_N'])])
        ok("1. ...not the one from a pad between the pair's two; the one beside them is", {y for _l, _x, y, _c in rows} == {108, 109, 110, 111, 112}, sorted({y for _l, _x, y, _c in rows}))
        src = board(td, 'pair', [*ROWS, *ENDS], size=(40, 20))
        real, got = OC.links_to_come, {}
        for name, with_it in (('round', True), ('straight', False)):
            out = os.path.join(td, name + '.kicad_pcb')
            OC.links_to_come = real if with_it else lambda *_a: OC.np.zeros((0, 4), dtype=OC.np.int32)
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    route_diff.batch_route_diff_pairs(src, out, ['D_P', 'D_N'], layers=['F.Cu', 'B.Cu'], track_width=0.15, clearance=0.15, diff_pair_gap=0.15, via_size=0.5, via_drill=0.3, grid_step=0.1)
            finally:
                OC.links_to_come = real
            got[name] = read(out)
        mm = {n: round(sum(((s.start_x - s.end_x) ** 2 + (s.start_y - s.end_y) ** 2) ** .5 for s in p.segments if p.nets[s.net_id].name == 'D_P'), 1) for n, p in got.items()}
        ok('2. without the price the pair goes straight across all eight', crossed(got['straight']) == len(LINKS) and 29 < mm['straight'] < 32, (crossed(got['straight']), mm))
        ok('2. with it the pair goes round them, and no farther than that takes', crossed(got['round']) == 0 and mm['straight'] < mm['round'] < mm['straight'] + 10 and not got['round'].vias, (crossed(got['round']), mm, len(got['round'].vias)))
    print(f'\n{"PASS" if not FAILS else "FAIL"}: {len(FAILS)} failure(s)')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
