#!/usr/bin/env python3
"""A supply pad's tap the plan lays ends clear of another net's copper (py_router/plan_together.py, the tap's targets
in plan_routes' `ready`; with KICAD_PLAN_TOGETHER=1 KICAD_PLAN_TAPS=1).

  python3 tests/test_plan_tap_end_clear.py

A tap runs from its pad to any place on its net's pour within TAP_REACH of the pad. The plan's search may END a leg on
a cell closed to it -- its own pad's cells, where a neighbour's reach lies over them -- and the places on the pour were
targets of the same kind: a place the pour's fill covers, but within a track's reach of another net's track (the fill
keeps the zone's clearance from it, a track's centre the clearance and both half widths), was a place to end on. A
tap that came to the pour from outside the reach ended its track there, nearer that track than the spacing.

The board: a pad P of the net R on the front, R poured on the first inner layer; pads of another net round P leave
it one corridor out, too narrow for a via, so its via stands beyond the reach and its track comes back on the pour's
layer; another net's track on that layer stands across the way back, the first places on the pour within the reach
inside that track's reach.

1. the tap is laid: a via, and a track on the pour's layer back to the pour within the reach of P;
2. no track of the tap stands nearer the other net's track than the spacing.
"""
import contextlib
import io
import math
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

BAD, N = [], [0]
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
TRACK = CLEAR = 0.15
VIA = 0.5
STEP = 0.1
KNOBS = ('KICAD_PLAN_TOGETHER', 'KICAD_PLAN_TAPS', 'KICAD_PLAN_TAPS_CUT', 'KICAD_PLAN_TAPS_PADS', 'KICAD_PLAN_ONLY',
         'KICAD_PLAN_ROUNDS', 'KICAD_PLAN_MAX_PADS')
X_AT = 10.75                     # (the other net's track on the pour's layer: x = X_AT, from y 8 to 12)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def write_board(path):
    U = lambda: str(uuid.uuid4())  # noqa: E731
    pads = [('P', 10.0, 10.0, 'R', 0.4, 0.4),
            # (the walls round P on the front: one corridor east, 0.6 mm wide and out to 1.5 mm from P)
            ('WN', 10.0, 9.4, 'W', 3.0, 0.6), ('WS', 10.0, 10.6, 'W', 3.0, 0.6), ('WW', 8.8, 10.0, 'W', 0.6, 0.6),
            ('G1', 4.0, 16.0, 'R', 0.6, 0.6), ('G2', 16.0, 16.0, 'R', 0.6, 0.6),
            ('S1', 3.0, 3.0, 'S', 0.4, 0.4), ('S2', 6.0, 3.0, 'S', 0.4, 0.4),
            ('T1', 14.0, 3.0, 'T', 0.4, 0.4), ('T2', 17.0, 3.0, 'T', 0.4, 0.4),
            ('X1', 18.0, 18.0, 'X', 0.4, 0.4)]
    nid = {n: i + 1 for i, n in enumerate(sorted({p[3] for p in pads}))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user)'
         ' (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, x, y, net, sx, sy in pads:
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") '
              f'(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd rect (at 0 0) (size {sx} {sy}) (layers "F.Cu") (net {nid[net]} "{net}") '
              f'(uuid "{U()}"))', '\t)']
    L.append(f'\t(segment (start {X_AT} 8) (end {X_AT} 12) (width {TRACK}) (layer "In1.Cu") (net {nid["X"]}) '
             f'(uuid "{U()}"))')
    L += [f'\t(zone (net {nid["R"]}) (net_name "R") (layer "In1.Cu") (uuid "{U()}") (hatch edge 0.5)',
          f'\t\t(connect_pads yes (clearance {CLEAR}))', '\t\t(min_thickness 0.2) (filled_areas_thickness no)',
          '\t\t(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))',
          '\t\t(polygon (pts (xy 0.5 0.5) (xy 19.5 0.5) (xy 19.5 19.5) (xy 0.5 19.5)))', '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 20)), ((20, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def plan(path):
    """the route step's plan of the board (plan_together.plan_run) -> the supply pads' copper {name: (tracks
    [(x1, y1, x2, y2, layer)], vias [(x, y)])}"""
    import env_knobs
    import plan_together as pt
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    old = {k: os.environ.pop(k, None) for k in KNOBS}
    os.environ.update({'KICAD_PLAN_TOGETHER': '1', 'KICAD_PLAN_TAPS': '1'})
    env_knobs.refresh()
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            cfg = GridRouteConfig(layers=list(LAYERS), clearance=CLEAR, track_width=TRACK, via_size=VIA,
                                  via_drill=0.3, grid_step=STEP, layer_costs=[1.0, 1.0, 1.0, 1.0])
            ids = {n.name: i for i, n in pcb.nets.items()}
            pt.plan_run(pcb, cfg, [(n, ids[n]) for n in ('S', 'T')], tap_ids=[i for n, i in ids.items() if n])
        return {r['tap']: ([(s.start_x, s.start_y, s.end_x, s.end_y, s.layer) for s in r['new_segments']],
                           [(v.x, v.y) for v in r['new_vias']]) for r in getattr(cfg, '_planned_taps', None) or ()}
    finally:
        for k in KNOBS:
            os.environ.pop(k, None)
        os.environ.update({k: v for k, v in old.items() if v is not None})
        env_knobs.refresh()


def seg_dist(a, b):
    """the least distance between two segments (x1, y1, x2, y2)"""
    def pt(px, py, s):
        x1, y1, x2, y2 = s
        vx, vy = x2 - x1, y2 - y1
        L2 = vx * vx + vy * vy
        u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - x1) * vx + (py - y1) * vy) / L2))
        return math.hypot(px - x1 - u * vx, py - y1 - u * vy)
    return min(pt(a[0], a[1], b), pt(a[2], a[3], b), pt(b[0], b[1], a), pt(b[2], b[3], a))


with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    write_board(path)
    taps = plan(path)
    tracks, vias = taps.get('R at P.1', ([], []))
    inner = [s for s in tracks if s[4] == 'In1.Cu']
    check('1. the tap is laid: a via, and a track on the pour\'s layer back to the pour within the reach of P',
          len(vias) == 1 and bool(inner), f'its copper {taps.get("R at P.1")}')
    x_track = (X_AT, 8.0, X_AT, 12.0)
    need = CLEAR + TRACK
    gaps = [round(seg_dist(s[:4], x_track), 3) for s in inner]
    check('2. no track of the tap stands nearer the other net\'s track than the spacing',
          bool(inner) and min(gaps) >= need - 1e-3,
          f'centre to centre {min(gaps) if gaps else None} mm, the spacing {need} mm; the tracks {inner}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
