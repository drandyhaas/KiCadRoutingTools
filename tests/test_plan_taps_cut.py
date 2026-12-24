#!/usr/bin/env python3
"""The supply pads a plan's own routes strand, given their copper by the same plan (py_router/plan_together.py:
KICAD_PLAN_TAPS_CUT, KICAD_PLAN_TAPS_PADS, with KICAD_PLAN_TOGETHER=1 KICAD_PLAN_TAPS=1).

  python3 tests/test_plan_taps_cut.py            (--record prints the knobs-off plans of check 6, to paste)

A supply pad on a layer its net pours on is left to that pour. The routes a plan lays across the pour part the pad's
ground from the rest, the plane step finds the pad on an island when every route stands, and gives it a via by taking
a route up. With the knobs the plan judges its own routes and gives such a pad its copper before any is laid.

Each board is small and drawn here: four copper layers, a net poured on one or two of them, pads of walls round the
place looked at, two signals for the plan (it plans two nets or none). The plan is the route step's own, run in this
process on the parsed board, the knobs in the environment as the step reads them.

1. KICAD_PLAN_TAPS_CUT=1 -- a pad in a pocket its pour reaches by one mouth, a planned route across the mouth, and no
   place in the pocket for a via clear of that route: the plan gives the pad a via to the net's inner pour and the
   route gives way round it. With the knob off the route runs across the mouth and the pad gets nothing.
2. KICAD_PLAN_TAPS_CUT=3 -- the same pocket on a net with ONE pour, so no other layer to take a via to: the plan lays
   copper of the pad's own layer to another pad of its net. At level 2 (no such copper) and with the knob off: none.
3. KICAD_PLAN_TAPS_CUT=3 -- a pour a wall of holes parts in two, and a ring of holes with a sliver of the pour inside:
   the pads over the second piece (two stand over it) get their vias, the pad over the sliver (it alone) none. With
   the knob off a via lands on the largest piece only, and the second piece's pads are left to the plane step.
4. KICAD_PLAN_TAPS_CUT=3 -- a pad's via between two signals the plan runs on the pour's own layer, the strip between
   them closed at both ends: the via stands on ground the plan's copper cut off, and is found again outside the two.
   With the knob off it stays between them.
5. KICAD_PLAN_TAPS_PADS -- a pad named (as an earlier pass of the step names one it found stranded) has its via from
   the plan's first round, and the judging passes are not run for it; a name no pad has is no pad's.
6. With the knobs off the plan of every board above is the plan the tree gave before the knobs were there: the same
   rounds, the same routes, the same vias (recorded from that tree; --record prints them).
7. The plan's verdict alone (KICAD_PLAN_ONLY, what a caller asks of a board before the step runs) names THE SUPPLY
   PADS IT FOUND NO PLACE FOR A VIA, `taps_boxed`: the pocket with its mouth walled shut, a pad under the pad on the
   far face -- no via stands anywhere its copper reaches. The pocket with its mouth open names none.
8. KICAD_PLAN_TAPS_CUT=3 -- A PIECE OF A POUR THAT IS NOT ITS MAIN BODY IS JOINED TO IT BY THE PLAN: a pour a track of
   another net on its own layer parts in two, two plated pads of the net standing in each piece. The second piece is
   ground two pads stand over, and the plan read it as the pour's own: nothing joined it to the main body, the
   signals were planned across the way it had, and the rail's own search came after them all. The plan now lays that
   join as a route of its own, from the piece's copper to copper standing in the main body. With the knob off it
   asks none. A THIRD piece, one plated pad standing in it, is no ground the plan ever read as the pour's own (a
   sliver one pad stands over): it is asked no join -- its pad is its net's own search's, as before. A join asked
   for every such sliver laid one of thirty-five millimetres for a gap of four, across the one corridor of a net
   the plan does not see.

9. KICAD_PLAN_TAPS_CUT=3 -- the pocket of check 1 with nothing under the pad, plated pads of the net in both its pours: a
   via in the pad is clear of every route.
   The plan lays it: an island needs its way whoever lays it, and the router's search asked KiCad's fill for each.
10. KICAD_PLAN_TAPS_CUT=3 -- the same pad, its net poured on an inner layer in two places, one an islet round the pad that
   no copper of the net joins to the rest: a via onto the islet joins nothing. The way goes on to the net's body.

The lines that say "knob off", check 2's level 2 (which lays nothing on that board) and check 6 are the controls:
they hold on a tree without the knobs too. Every other line names a knob and fails there, the knob being read by
nothing.
"""
import contextlib
import io
import json
import os
import re
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

BAD = []
N = [0]
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
TRACK = CLEAR = 0.15
STEP = 0.1
FULL = [(0.5, 0.5), (19.5, 0.5), (19.5, 19.5), (0.5, 19.5)]
KNOBS = ('KICAD_PLAN_TOGETHER', 'KICAD_PLAN_TAPS', 'KICAD_PLAN_TAPS_CUT', 'KICAD_PLAN_TAPS_PADS', 'KICAD_PLAN_ONLY',
         'KICAD_PLAN_ROUNDS', 'KICAD_PLAN_MAX_PADS')


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def write_board(path, pads, zones, w=20, h=20, tracks=()):
    """a board: `pads` [(ref, x, y, net name, kind, size x, size y)] -- kind 'th' a plated hole on every layer, else
    the layer of an SMD pad --, `zones` [(net name, layer, outline)], `tracks` [(net name, layer, x1, y1, x2, y2,
    width)], the outline (0, 0)-(w, h)"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nid = {n: i + 1 for i, n in enumerate(sorted({p[3] for p in pads} | {z[0] for z in zones}))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user)'
         ' (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, x, y, net, kind, sx, sy in pads:
        L += [f'\t(footprint "synth:P" (layer "{"B.Cu" if kind == "B.Cu" else "F.Cu"}") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))']
        if kind == 'th':
            L.append(f'\t\t(pad "1" thru_hole circle (at 0 0) (size {sx} {sy}) (drill {round(sx / 2, 3)}) (layers "*.Cu" "*.Mask") (net {nid[net]} "{net}") (uuid "{U()}"))')
        else:
            L.append(f'\t\t(pad "1" smd rect (at 0 0) (size {sx} {sy}) (layers "{kind}") (net {nid[net]} "{net}") (uuid "{U()}"))')
        L.append('\t)')
    for net, layer, pts in zones:
        L += [f'\t(zone (net {nid[net]}) (net_name "{net}") (layer "{layer}") (uuid "{U()}") (hatch edge 0.5)',
              f'\t\t(connect_pads yes (clearance {CLEAR}))', '\t\t(min_thickness 0.2) (filled_areas_thickness no)',
              '\t\t(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))',
              '\t\t(polygon (pts ' + ' '.join(f'(xy {x} {y})' for x, y in pts) + '))', '\t)']
    for net, layer, x1, y1, x2, y2, wd in tracks:
        L.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {wd}) (layer "{layer}") (net {nid[net]}) '
                 f'(uuid "{U()}"))')
    for (x1, y1), (x2, y2) in (((0, 0), (w, 0)), ((w, 0), (w, h)), ((w, h), (0, h)), ((0, h), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def plan(path, signals, costs=(1.0, 1.0, 1.0, 1.0), **knobs):
    """The route step's plan of the board at `path` (plan_together.plan_run), the knobs `knobs` in the environment
    with KICAD_PLAN_TOGETHER=1 KICAD_PLAN_TAPS=1 -> (the supply pads' copper {name: (tracks [(x1, y1, x2, y2,
    layer)], vias [(x, y)])}, the signals' routes {net: (tracks, vias)}, the plan's own lines)."""
    import env_knobs
    import plan_together as pt
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    old = {k: os.environ.pop(k, None) for k in KNOBS}
    os.environ.update({'KICAD_PLAN_TOGETHER': '1', 'KICAD_PLAN_TAPS': '1', **{k: str(v) for k, v in knobs.items()}})
    env_knobs.refresh()
    try:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            pcb = parse_kicad_pcb(path)
            cfg = GridRouteConfig(layers=list(LAYERS), clearance=CLEAR, track_width=TRACK, via_size=0.5,
                                  via_drill=0.3, grid_step=STEP, layer_costs=list(costs))
            ids = {n.name: i for i, n in pcb.nets.items()}
            pt.plan_run(pcb, cfg, [(n, ids[n]) for n in signals], tap_ids=[i for n, i in ids.items() if n])

        def shape(r):
            return ([(round(s.start_x, 3), round(s.start_y, 3), round(s.end_x, 3), round(s.end_y, 3), s.layer)
                     for s in r['new_segments']], [(round(v.x, 3), round(v.y, 3)) for v in r['new_vias']])
        name = {i: n for n, i in ids.items()}
        return ({r['tap']: shape(r) for r in getattr(cfg, '_planned_taps', None) or ()},
                {name[i]: shape(r) for i, r in sorted((getattr(cfg, '_planned_routes', None) or {}).items())},
                [ln for ln in buf.getvalue().splitlines() if ln.startswith('Plan:')])
    finally:
        for k in KNOBS:
            os.environ.pop(k, None)
        os.environ.update({k: v for k, v in old.items() if v is not None})
        env_knobs.refresh()


def pocket(net='G', inner=True, cut=True):
    """a pad P of the poured net `net` in a pocket of wall pads open to the south, a pad of another net under it on
    the far face (no via by the pad itself), two more pads of the net out on the pour; the signal S's pads either side
    of the pocket's mouth (`cut`) or far below it; a second signal T off in a corner"""
    y = 10.9 if cut else 14.0
    pads = [('P', 10.0, 10.0, net, 'F.Cu', 0.4, 0.4),
            ('WN', 10.0, 9.25, 'W', 'F.Cu', 2.0, 0.6), ('WE', 10.75, 10.1, 'W', 'F.Cu', 0.6, 1.0),
            ('WW', 9.25, 10.1, 'W', 'F.Cu', 0.6, 1.0), ('WB', 10.0, 10.0, 'W', 'B.Cu', 0.6, 0.6),
            ('G1', 4.0, 16.0, net, 'F.Cu', 0.6, 0.6), ('G2', 16.0, 16.0, net, 'F.Cu', 0.6, 0.6),
            ('S1', 7.0, y, 'S', 'F.Cu', 0.4, 0.4), ('S2', 13.0, y, 'S', 'F.Cu', 0.4, 0.4),
            ('T1', 3.0, 3.0, 'T', 'F.Cu', 0.4, 0.4), ('T2', 6.0, 3.0, 'T', 'F.Cu', 0.4, 0.4)]
    return pads, [(net, 'F.Cu', FULL)] + ([(net, 'In1.Cu', FULL)] if inner else [])


def pieces():
    """a net R poured on an inner layer; a wall of holes down the board parts the pour in two, the left the larger;
    two of R's pads over each piece; a ring of holes with a sliver of the pour inside it and one pad of R over that"""
    pads = [(f'K{k}', 12.0, round(0.9 + 0.9 * k, 2), 'W', 'th', 0.8, 0.8) for k in range(21)]
    ring = [(round(16 + 0.9 * i, 2), round(15 + 0.9 * j, 2)) for i in range(-2, 3) for j in range(-2, 3)
            if max(abs(i), abs(j)) == 2]
    pads += [(f'Q{k}', x, y, 'W', 'th', 0.8, 0.8) for k, (x, y) in enumerate(ring)]
    pads += [('L1', 4.0, 5.0, 'R', 'F.Cu', 0.4, 0.4), ('L2', 4.0, 8.0, 'R', 'F.Cu', 0.4, 0.4),
             ('R1', 15.0, 5.0, 'R', 'F.Cu', 0.4, 0.4), ('R2', 15.0, 8.0, 'R', 'F.Cu', 0.4, 0.4),
             ('X', 16.0, 15.0, 'R', 'F.Cu', 0.4, 0.4),
             ('S1', 3.0, 16.0, 'S', 'F.Cu', 0.4, 0.4), ('S2', 6.0, 16.0, 'S', 'F.Cu', 0.4, 0.4),
             ('T1', 3.0, 3.0, 'T', 'F.Cu', 0.4, 0.4), ('T2', 6.0, 3.0, 'T', 'F.Cu', 0.4, 0.4)]
    return pads, [('R', 'In1.Cu', FULL)]


def fence():
    """a net R poured on an inner layer, a pad P of it on the front; two signals A and B whose holes stand either side
    of P's column, a bar across the front between their ends so both go by the pour's layer; each pair of holes a
    fifth of a millimetre apart, so the strip of pour between the two tracks is closed at both ends"""
    pads = [('P', 10.0, 10.0, 'R', 'F.Cu', 0.4, 0.4), ('Q1', 3.0, 10.0, 'R', 'F.Cu', 0.4, 0.4),
            ('Q2', 17.0, 10.0, 'R', 'F.Cu', 0.4, 0.4),
            ('A1', 9.5, 5.0, 'A', 'th', 0.8, 0.8), ('A2', 9.5, 15.0, 'A', 'th', 0.8, 0.8),
            ('B1', 10.5, 5.0, 'B', 'th', 0.8, 0.8), ('B2', 10.5, 15.0, 'B', 'th', 0.8, 0.8),
            ('WF', 10.0, 7.0, 'W', 'F.Cu', 19.0, 0.4)]
    return pads, [('R', 'In1.Cu', FULL)]


FRONT = (1, 5, 5, 5)             # the layers' prices: the front cheap (a signal stays on it)
PLANE = (1, 2, 20, 20)           # ...and the pour's layer next to it (the two signals, barred from the front, take it)
#: the boards of the checks: name -> (pads and zones, the signals planned, the layers' prices)
BOARDS = {'pocket': (pocket(), ['S', 'T'], FRONT), 'one pour': (pocket('V', inner=False), ['S', 'T'], FRONT),
          'pieces': (pieces(), ['S', 'T'], (1.0, 1.0, 1.0, 1.0)), 'fence': (fence(), ['A', 'B'], PLANE),
          'named': (pocket(cut=False), ['S', 'T'], FRONT)}

#: check 6: each board's plan with the knobs off, as the tree gave it before the knobs were there -- (rounds, the
#: supply pads' copper, the signals' routes)
BEFORE = {
    'pocket': (1, {}, {'S': ([(7.0, 10.9, 13.0, 10.9, 'F.Cu')], []), 'T': ([(3.0, 3.0, 6.0, 3.0, 'F.Cu')], [])}),
    'one pour': (1, {}, {'S': ([(7.0, 10.9, 13.0, 10.9, 'F.Cu')], []), 'T': ([(3.0, 3.0, 6.0, 3.0, 'F.Cu')], [])}),
    'pieces': (1, {'R at L1.1': ([], [(4.0, 5.0)]), 'R at L2.1': ([], [(4.0, 8.0)])},
               {'S': ([(3.0, 16.0, 6.0, 16.0, 'F.Cu')], []), 'T': ([(3.0, 3.0, 6.0, 3.0, 'F.Cu')], [])}),
    'fence': (1, {'R at P.1': ([], [(10.0, 10.0)]), 'R at Q1.1': ([], [(3.0, 10.0)]),
                  'R at Q2.1': ([], [(17.0, 10.0)])},
              {'A': ([(9.5, 5.0, 9.5, 15.0, 'In1.Cu')], []), 'B': ([(10.5, 5.0, 10.5, 15.0, 'In1.Cu')], [])}),
    'named': (1, {}, {'S': ([(7.0, 14.0, 13.0, 14.0, 'F.Cu')], []), 'T': ([(3.0, 3.0, 6.0, 3.0, 'F.Cu')], [])}),
}


def rounds(lines):
    m = re.search(r'\((\d+) round\(s\)', lines[0]) if lines else None
    return int(m.group(1)) if m else None


def dist(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5


with tempfile.TemporaryDirectory() as td:
    path = {}
    for name, ((pads_, zones_), _sig, _c) in BOARDS.items():
        path[name] = os.path.join(td, name.replace(' ', '_') + '.kicad_pcb')
        write_board(path[name], pads_, zones_)

    def run(name, **knobs):
        return plan(path[name], BOARDS[name][1], BOARDS[name][2], **knobs)

    off = {name: run(name) for name in BOARDS}
    if '--record' in sys.argv[1:]:
        for name, (taps, routes, lines) in off.items():
            print(f'    {name!r}: ({rounds(lines)}, {taps}, {routes}),')
        sys.exit(0)

    # ---- 1. a pad the plan's route cuts off its pour, with no place of its own for a via
    taps, routes, lines = off['pocket']
    mouth = [s for s in routes.get('S', ([], []))[0] if min(s[1], s[3]) <= 10.9 + 1e-6 and min(s[0], s[2]) < 10.0 < max(s[0], s[2])]
    check('1. knob off: the signal runs across the pocket\'s mouth and the pad in the pocket gets no via',
          bool(mouth) and not taps, f'the route {routes.get("S")}, the supply pads\' copper {taps}')
    taps, routes, lines = run('pocket', KICAD_PLAN_TAPS_CUT=1)
    tracks, vias = taps.get('G at P.1', ([], []))
    s_tracks = routes.get('S', ([], []))[0]
    check('1. KICAD_PLAN_TAPS_CUT=1: the pad has a via by the plan, its way ending on the pour within a millimetre of it',
          len(vias) == 1 and bool(tracks) and min(dist(q, (10.0, 10.0)) for q in vias + [t[2:4] for t in tracks]) <= 1.0 + 1e-6,
          f'its copper {taps.get("G at P.1")}')
    check('1. ...the signal gives way: routed still, on the front, its ends the via\'s reach from the via',
          bool(s_tracks) and all(s[4] == 'F.Cu' for s in s_tracks) and len(vias) == 1
          and all(min(dist(vias[0], s[:2]), dist(vias[0], s[2:4])) >= 0.25 + CLEAR + TRACK / 2 - 1e-6 for s in s_tracks),
          f'the route {routes.get("S")}')
    check('1. ...and the plan says which pad it judged cut off', any('pass 1' in ln and 'G at P.1' in ln for ln in lines),
          '; '.join(ln for ln in lines if 'pass' in ln) or 'no judging pass in the plan\'s lines')

    # ---- 2. a net with one pour: copper of the pad's own layer
    for level in (0, 2):
        taps, routes, lines = run('one pour', **({'KICAD_PLAN_TAPS_CUT': level} if level else {}))
        check(f'2. a net with one pour, {"level " + str(level) if level else "knob off"}: the pad in the pocket gets '
              f'nothing', not taps, f'{taps}')
    taps, routes, lines = run('one pour', KICAD_PLAN_TAPS_CUT=3)
    tracks, vias = taps.get('V at P.1', ([], []))
    ends = {(s[2], s[3]) for s in tracks} | {(s[0], s[1]) for s in tracks}
    check('2. KICAD_PLAN_TAPS_CUT=3: the pad has copper from itself to another pad of its net, and the signal is '
          'routed still', (10.0, 10.0) in ends and bool(ends & {(4.0, 16.0), (16.0, 16.0)})
          and bool(routes.get('S', ([], []))[0]), f'its copper {taps.get("V at P.1")}, the signal {routes.get("S")}')

    # ---- 3. a pour in pieces
    taps, routes, lines = off['pieces']
    check('3. knob off: the pads over the pour\'s largest piece have their vias, the others are left',
          sorted(taps) == ['R at L1.1', 'R at L2.1'], f'vias for {sorted(taps)}')
    taps, routes, lines = run('pieces', KICAD_PLAN_TAPS_CUT=3)
    check('3. KICAD_PLAN_TAPS_CUT=3: the two pads over the second piece have their vias too, and the pad alone over '
          'a sliver none', sorted(taps) == ['R at L1.1', 'R at L2.1', 'R at R1.1', 'R at R2.1']
          and any('left to the plane step' in ln and 'X.1' in ln for ln in lines), f'vias for {sorted(taps)}')

    # ---- 4. a via the plan's own routes fence off its pour
    taps, routes, lines = off['fence']
    xa = {s[0] for s in routes.get('A', ([], []))[0] if s[4] == 'In1.Cu'}
    xb = {s[0] for s in routes.get('B', ([], []))[0] if s[4] == 'In1.Cu'}
    via = (taps.get('R at P.1', ([], [None]))[1] or [None])[0]
    between = bool(xa) and bool(xb) and via is not None and max(xa) < via[0] < min(xb)
    check('4. knob off: the two signals run on the pour\'s layer and the pad\'s via stands between them',
          between, f'the signals at x = {sorted(xa)} and {sorted(xb)}, the via {via}')
    taps, routes, lines = run('fence', KICAD_PLAN_TAPS_CUT=3)
    xa = [x for s in routes.get('A', ([], []))[0] if s[4] == 'In1.Cu' for x in (s[0], s[2])]
    xb = [x for s in routes.get('B', ([], []))[0] if s[4] == 'In1.Cu' for x in (s[0], s[2])]
    via = (taps.get('R at P.1', ([], [None]))[1] or [None])[0]
    check('4. KICAD_PLAN_TAPS_CUT=3: the via is found again and stands outside the two signals',
          bool(xa) and bool(xb) and via is not None and not (min(xa) <= via[0] <= max(xb))
          and dist(via, (10.0, 10.0)) <= 1.0 + 1e-6, f'the signals at x = {sorted(set(xa))} and {sorted(set(xb))}, '
          f'the pad\'s copper {taps.get("R at P.1")}')
    check('4. ...the plan says so', any('found again' in ln and 'R at P.1' in ln for ln in lines),
          '; '.join(ln for ln in lines if 'pass' in ln))

    # ---- 5. a pad named
    taps, routes, lines = off['named']
    check('5. knob off: a pad its pour joins, with nothing across the pocket\'s mouth, gets no via', not taps, f'{taps}')
    taps, routes, lines = run('named', KICAD_PLAN_TAPS_PADS='P.1, Z9.9')
    tracks, vias = taps.get('G at P.1', ([], []))
    check('5. KICAD_PLAN_TAPS_PADS: the pad named has a via by the plan -- from its first round: one round, no '
          'judging pass --, and a name no pad has is no pad\'s',
          sorted(taps) == ['G at P.1'] and len(vias) == 1 and dist(vias[0], (10.0, 10.0)) <= 1.0 + 1e-6
          and rounds(lines) == 1 and not any('pass ' in ln for ln in lines), f'{taps}; ' + '; '.join(lines))

    # ---- 6. the knobs off: the plan as it was
    for name, (taps, routes, lines) in off.items():
        got = (rounds(lines), taps, routes)
        check(f'6. knobs off, the board "{name}": the plan the tree gave before the knobs', got == BEFORE[name],
              '' if got == BEFORE[name] else f'{got}')

    # ---- 7. the plan's verdict alone names the supply pads with no place for a via
    def verdict(name, pads_, zones_):
        p_, rep_ = os.path.join(td, name + '.kicad_pcb'), os.path.join(td, name + '.plan.json')
        write_board(p_, pads_, zones_)
        try:
            plan(p_, ['S', 'T'], KICAD_PLAN_TAPS_CUT=3, KICAD_PLAN_ONLY=rep_, KICAD_PLAN_ROUNDS=1)
        except SystemExit:
            pass
        with open(rep_) as f:
            return json.load(f)
    pads_, zones_ = pocket()
    shut = verdict('shut', pads_ + [('WS', 10.0, 10.95, 'W', 'F.Cu', 2.0, 0.6)], zones_)
    wide = verdict('open', pads_, zones_)
    check('7. KICAD_PLAN_ONLY: a supply pad walled in, a pad under it, is named in the verdict as a pad the plan '
          'found no place for a via', shut.get('taps_boxed') == ['G at P.1'],
          f'taps_boxed {shut.get("taps_boxed")}' if 'taps_boxed' in shut else 'the verdict names no supply pad')
    check('7. ...and the pocket with its mouth open names none', wide.get('taps_boxed') == [] and 'G at P.1' in
          (wide.get('ways') or {}), f'taps_boxed {wide.get("taps_boxed")}; a way for {sorted(wide.get("ways") or {})}')

    # ---- 8. a piece of a pour off its main body: its join a route of the plan
    pads_ = [('L1', 4.0, 5.0, 'R', 'th', 0.8, 0.8), ('L2', 4.0, 8.0, 'R', 'th', 0.8, 0.8),
             ('R1', 15.0, 5.0, 'R', 'th', 0.8, 0.8), ('R2', 15.0, 8.0, 'R', 'th', 0.8, 0.8),
             ('X1', 15.0, 16.0, 'R', 'th', 0.8, 0.8),
             ('WP', 18.5, 18.5, 'W', 'F.Cu', 0.4, 0.4),
             ('S1', 3.0, 16.0, 'S', 'F.Cu', 0.4, 0.4), ('S2', 6.0, 16.0, 'S', 'F.Cu', 0.4, 0.4),
             ('T1', 3.0, 3.0, 'T', 'F.Cu', 0.4, 0.4), ('T2', 6.0, 3.0, 'T', 'F.Cu', 0.4, 0.4)]
    p8 = os.path.join(td, 'two_pieces.kicad_pcb')
    write_board(p8, pads_, [('R', 'In1.Cu', FULL)], tracks=[('W', 'In1.Cu', 12.0, 0.6, 12.0, 19.4, 0.3),
                                                            ('W', 'In1.Cu', 12.0, 12.0, 19.4, 12.0, 0.3)])
    taps, routes, lines = plan(p8, ['S', 'T'], KICAD_PLAN_TAPS_CUT=3)
    join = [k for k in taps if k.endswith(' piece')]
    said8 = [ln for ln in lines if 'off its main body' in ln]
    tracks8, vias8 = taps.get(join[0], ([], [])) if join else ([], [])
    ends8 = {(x, y) for x1, y1, x2, y2, _L in tracks8 for x, y in ((x1, y1), (x2, y2))}
    check('8. KICAD_PLAN_TAPS_CUT=3: the second piece of the pour is joined to the main body by the plan -- one join, '
          'from a pad standing in the piece to a pad standing in the main body',
          bool(join) and join[0] == 'R at R1.1 piece' and bool(tracks8)
          and bool(ends8 & {(15.0, 5.0), (15.0, 8.0)}) and bool(ends8 & {(4.0, 5.0), (4.0, 8.0)})
          and len(said8) == 1,
          f'{join}; {len(tracks8)} track(s), {len(vias8)} via(s); ' + ('; '.join(said8) if said8 else
                                                                      'the plan asks no join for the piece'))
    check('8. ...and the third piece, one pad standing in it, is asked none: a sliver was never the pour\'s own ground',
          join == ['R at R1.1 piece'] and not any('X1' in ln for ln in said8),
          f'{join}' + ('' if join == ['R at R1.1 piece'] else ' -- a join is asked for a sliver one pad stands over'))
    taps, routes, lines = plan(p8, ['S', 'T'])
    check('8. knob off: no join is asked', not [k for k in taps if k.endswith(' piece')]
          and not [ln for ln in lines if 'off its main body' in ln], f'{sorted(taps)}')

    # ---- 9. an island with a place of its own for a via; 10. a pour in many places, one an islet
    pads_ = [(r_, x, y, n_, 'th', 0.8, 0.8) if r_ in ('G1', 'G2') else (r_, x, y, n_, k_, sx, sy)
             for r_, x, y, n_, k_, sx, sy in pocket()[0] if r_ != 'WB']
    p9 = os.path.join(td, 'own_place.kicad_pcb')
    write_board(p9, pads_, pocket()[1])
    taps, routes, lines = plan(p9, ['S', 'T'], FRONT, KICAD_PLAN_TAPS_CUT=3)
    tracks9, vias9 = taps.get('G at P.1', ([], []))
    check('9. KICAD_PLAN_TAPS_CUT=3: a pad cut off with a place for a via clear of every route: the plan lays it, and '
          'the route across the mouth stays', len(vias9) == 1 and dist(vias9[0], (10.0, 10.0)) < 1.0
          and routes['S'] == ([(7.0, 10.9, 13.0, 10.9, 'F.Cu')], []), f'{tracks9}, {vias9}; S {routes["S"]}')
    p10 = os.path.join(td, 'islet.kicad_pcb')
    write_board(p10, pads_, [('G', 'F.Cu', FULL), ('G', 'In2.Cu', [(8.0, 8.0), (12.0, 8.0), (12.0, 11.5), (8.0, 11.5)]),
                             ('G', 'In2.Cu', [(2.0, 14.0), (18.0, 14.0), (18.0, 18.0), (2.0, 18.0)])])
    taps, routes, lines = plan(p10, ['S', 'T'], FRONT, KICAD_PLAN_TAPS_CUT=3)
    tracks10, vias10 = taps.get('G at P.1', ([], []))
    ends10 = {(x, y) for x1, y1, x2, y2, _L in tracks10 for x, y in ((x1, y1), (x2, y2))} | set(vias10)
    check('10. KICAD_PLAN_TAPS_CUT=3: a pour in many places: the pad\'s way ends on ground or copper joined to its net, past '
          'the route that cut it off, not on the islet of its own pour a via beside it would reach',
          bool(vias10) and max((y for _x, y in ends10), default=0.0) > 11.2, f'{tracks10}, {vias10}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
