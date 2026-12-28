#!/usr/bin/env python3
"""A differential pair sets out from the END of its pads, however long they are.

The pair's own pads are obstacles to its centre line but for a way in at each
end. That way was measured from the pads' middle, 0.75 mm or so, while the pair
sets out from their end (#165): at pads longer than about a millimetre (M.2, FFC
and DIMM connectors, card edges, castellated modules) it stood in its own
keep-out at every distance, and the pair went by single legs or not at all. And
open from the middle on both sides, the way led through between the two pads: a
search went through, round in a loop and in from the far side, one track over the
other's pad, and the pair was thrown away. So did one that set out backwards, from
one end of the pads over the pads themselves.

On a board written here, two connectors of two rows, their pads 0.3 x 2.4 mm at
0.5 mm:

1. The way beyond either end of the pads is open; the line between the two pads is
   closed while the pair is routed, on their layer, and only then; two pads with
   room for the pair between them are none of that.
2. Pads that face each other: the pair is coupled from its pads on, by the
   ordinary route.
3. Pads whose outer side is shut by the board's edge: it leaves on the inner side
   at both ends, from the pads' end there, coupled as well.
4. Pads shut in on their own layer, a via in each: the pair sets out on the other
   layer from the vias, not from the pads' end, where that layer has no copper, and
   is joined.
5. Another net's pad between the pair's two, as on an HDMI connector: what has to be
   clear are the pair's two legs, not the straight line from the middle of the two
   pads, which is that pad. No such pair set out by the ordinary route.

    python3 tests/test_pair_out_of_long_pads.py
"""
import json
import os
import re
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

import diff_pair_routing as D                                              # noqa: E402
from kicad_parser import parse_kicad_pcb                                   # noqa: E402
from routing_config import GridCoord, GridRouteConfig                      # noqa: E402
from run_utils import check as run_check, evidence                         # noqa: E402

LONG, ROW, PITCH, PINS = 2.4, 2.8, 0.5, 12
failures = []


def ok(name, cond, detail=''):
    print(f"  {'PASS' if cond else 'FAIL'}: {name}" + (f' -- {str(detail)[:300]}' if not cond else ''))
    if not cond:
        failures.append(name)


def board(work, name, rows, room, walled=False, apart=1):
    """J1 above J2, each two rows of long pads; the pair on two neighbouring pads of ROWS[k] (-1 the upper row, 1 the lower),
    the board's edge ROOM mm beyond each part's outer pads. WALLED: a track of another net all round the four pads on their
    layer, 0.2 mm off, and a via in the middle of each. APART: how many pads on N's stands from P's"""
    half = ROW + LONG / 2
    parts, at = [], (30 + room + half, 30 + room + half + 24)
    for ref, y, mine in zip(('J1', 'J2'), at, rows):
        pads = ''.join(
            f'    (pad "{2 * i + (s > 0) + 1}" smd rect (at {round((i - (PINS - 1) / 2) * PITCH, 3)} {s * ROW}) (size 0.3 {LONG}) (layers "F.Cu")'
            + ({5: ' (net 1 "/D_P")', 5 + apart: ' (net 2 "/D_N")'}.get(i, ' (net 3 "/WALL")' if 5 < i < 5 + apart else '') if s == mine else '') + ')\n'
            for s in (-1, 1) for i in range(PINS))
        parts.append(f' (footprint "t:TWO_ROWS" (layer "F.Cu") (at 50 {y})\n    (property "Reference" "{ref}" (at 0 0) (layer "F.Fab"))\n{pads}  )\n')
    if walled:
        x0, x1 = (50 + (i - (PINS - 1) / 2) * PITCH for i in (4.5, 6.5))
        for k, (y, mine) in enumerate(zip(at, rows)):
            y0, y1 = y + mine * ROW - LONG / 2 - 0.25, y + mine * ROW + LONG / 2 + 0.25
            for n, (a, b, c, d) in enumerate(((x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0))):
                parts.append(f' (segment (start {a:.3f} {b:.3f}) (end {c:.3f} {d:.3f}) (width 0.1) (layer "F.Cu") (net 3) (uuid "w{k}{n}"))\n')
            for i in (5, 6):
                parts.append(f' (via (at {50 + (i - (PINS - 1) / 2) * PITCH:.3f} {y + mine * ROW:.3f}) (size 0.3) (drill 0.15) (layers "F.Cu" "B.Cu") '
                             f'(net {i - 4}) (uuid "v{k}{i}"))\n')
    p = os.path.join(work, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "test") (general (thickness 1.6)) (paper "A4")\n'
                 ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n (setup) (net 0 "") (net 1 "/D_P") (net 2 "/D_N") (net 3 "/WALL")\n'
                 + ''.join(parts) + f' (gr_rect (start 35 30) (end 65 {at[1] + half + room}) (stroke (width 0.05) (type default)) (fill none) '
                 '(layer "Edge.Cuts")))\n')
    return p


def test_way_in(work):
    print("1. the way in begins at the pads' end")
    from obstacle_map import GridObstacleMap
    from layer_swap_fallback import add_own_pads_as_obstacles_for_diff_pair
    pcb = parse_kicad_pcb(board(work, 'way', (1, -1), 3.0))
    config = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.1, clearance=0.1, diff_pair_gap=0.1, grid_step=0.05)
    m, coord = GridObstacleMap(2), GridCoord(0.05)
    add_own_pads_as_obstacles_for_diff_pair(m, pcb, 1, 2, config, 0.1)
    pads = [p for p in pcb.footprints['J1'].pads if p.net_id]
    x, y = sum(p.global_x for p in pads) / 2, pads[0].global_y

    def shut(from_y, to_y):
        n = 24
        return [m.is_blocked(*coord.to_grid(x, y + from_y + (to_y - from_y) * k / n), 0) for k in range(n + 1)]
    ok('beyond the end that faces the other part it is open', not any(shut(LONG / 2 + 0.05, LONG / 2 + 0.6)), shut(LONG / 2 + 0.05, LONG / 2 + 0.6))
    ok('and beyond the other end', not any(shut(-LONG / 2 - 0.05, -LONG / 2 - 0.6)), shut(-LONG / 2 - 0.05, -LONG / 2 - 0.6))

    pair, seen = D.DiffPairNet(base_name='/D', p_net_id=1, n_net_id=2, p_net_name='/D_P', n_net_name='/D_N'), []

    def between(layer):
        gy = round(y / 0.05)
        return [m.is_blocked(gx, gy, layer) for gx in range(round(pads[0].global_x / 0.05), round(pads[1].global_x / 0.05) + 1)]
    had = D._route_diff_pair_bound
    D._route_diff_pair_bound = lambda *a, **k: seen.append((all(between(0)), any(between(1))))
    try:
        D._route_diff_pair_keepouts(pcb, pair, config, m)
    finally:
        D._route_diff_pair_bound = had
    ok('while the pair is routed the line between its two pads is closed, on their layer', seen == [(True, False)], seen)
    ok('...and only then', not all(between(0)), between(0))
    for q in pcb.footprints['J1'].pads + pcb.footprints['J2'].pads:
        q.global_x += 1.5 * (q.net_id == 2)
    ok('two pads with room for the pair between them: nothing is closed', D._between_own_pads(pcb, pair, config) is None)


def pair_step(src, dst):
    r = run_check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_diff.py'), src, dst, '--nets', '/D_P', '/D_N',
                   '--layers', 'F.Cu', 'B.Cu', '--track-width', '0.1', '--clearance', '0.1', '--diff-pair-gap', '0.1', '--via-size', '0.45',
                   '--via-drill', '0.2', '--grid-step', '0.05', '--no-gnd-vias'], accept=True)
    evidence(dst, 'the routed board')
    s = json.loads(re.findall(r'^JSON_SUMMARY: (\{.*\})', r.stdout, re.M)[-1])
    q = s['pair_reports'][0]
    return q['outcome'], q.get('escape'), (q.get('copper') or {}).get('coupled_share') or 0.0, r.stdout


def test_routes(work):
    print("2., 3., 5. the pair step")
    for what, rows, room, apart in (('pads that face each other', (1, -1), 3.0, 1), ("pads shut in by the board's edge", (-1, 1), 0.4, 1),
                                    ('pads with another between them', (1, -1), 3.0, 2)):
        src = board(work, f'r{rows[0]}{apart}', rows, room, apart=apart)
        outcome, escape, share, log = pair_step(src, src.replace('.kicad_pcb', '_out.kicad_pcb'))
        ok(f'{what}: coupled by the ordinary route', outcome == 'coupled' and escape != 'hybrid', (outcome, escape, log[-900:]))
        ok(f'{what}: side by side for 85 % of the way and more', share > 0.85, share)


def test_from_the_vias(work):
    print("4. on another layer")
    src = board(work, 'vias', (1, -1), 3.0, walled=True)
    dst = src.replace('.kicad_pcb', '_out.kicad_pcb')
    outcome, escape, share, log = pair_step(src, dst)
    ok('pads shut in on their layer, a via in each: coupled on the other', outcome == 'coupled' and escape != 'hybrid' and share > 0.85,
       (outcome, escape, share, log[-700:]))
    pcb = parse_kicad_pcb(dst)
    ok('...all of it there', {s.layer for s in pcb.segments if s.net_id in (1, 2)} == {'B.Cu'}, {s.layer for s in pcb.segments if s.net_id in (1, 2)})
    r = run_check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_connected.py'), dst, '--nets', '/D_P', '/D_N'], accept=True)
    ok('...and joined to the pads', 'ALL NETS FULLY CONNECTED' in r.stdout, r.stdout[-400:])


def test_not_back_over_its_pads():
    had, config = D._find_open_positions, GridRouteConfig(layers=['F.Cu'], track_width=0.1, clearance=0.1, diff_pair_gap=0.1, grid_step=0.05)
    D._find_open_positions = lambda x, y, dx, dy, layer, s, *a, **k: [(0, 0, dx, dy, 0.0, 9.0)] if dy < -0.9 else []      # (open behind alone)
    try:
        found = [bool(D._find_open_positions_laddered(0.0, 0.0, 0.0, 1.0, 0, 0.5, 0.25, 'source', ['F.Cu'], 0.1, config, None, None,
                                                      GridCoord(0.05), [], quiet=True, behind=back)[0]) for back in (0.0, LONG)]
    finally:
        D._find_open_positions = had
    ok('no launch backwards that ends over the own pads (one from a stub may)', found == [True, False], found)


def main():
    work = tempfile.mkdtemp(prefix='krt_long_pads_')
    try:
        test_way_in(work)
        test_routes(work)
        test_not_back_over_its_pads()
        test_from_the_vias(work)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print(f'FAILED: {len(failures)}' if failures else 'PASS')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
