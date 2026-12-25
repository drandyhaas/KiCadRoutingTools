"""WHAT STANDS ON THE BOARD, asked thing by thing (awx/round_room.py Beside.each): the audit's one reading (awx/plan_audit.py
check_static, check_dives).

  python3 tests/test_622_what_stands.py

The audit measured pads, holes, tracks, vias, keep-outs, cut-outs and the board's edge by lists of its own, a lane's and a
via's apart, and the via's had no keep-out areas: a plan with a via in one passed every audit, and the lay found no place
for it.

On a made board, points all over it:
1. how far off each thing's copper is said to be is what check_drc measures, for a pad of every shape, turned or not, a
   track and a via;
2. a track is asked about its own layer, a via about every one;
3. an area that keeps vias off alone is in a via's way and in no track's; one that keeps both off is in both's, on its
   layer; a cut-out and the board's edge stand in a via's way by the edge's clearance;
4. what asks more than the clearance says so: a pad's own clearance, the wall of a hole with no copper;
5. the copper of the nets left out is left out;
6. the audit names a via in an area that keeps vias off;
7. whose copper keeps a via off a place is the same answer: every net of the things that stand nearer than they ask, 0 the
   board's own; the nets of what was laid since, and a hole's only where holes are asked for;
8. how much nearer a lane could come (spare, which the search and the solve count lanes by) is the same measure: a pad's round corners shut nothing beyond them."""
import contextlib
import io
import math
import os
import random
import sys
import tempfile
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
for d in ('awx', 'py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(HERE, '..', d))

import numpy as np  # noqa: E402
import round_room  # noqa: E402
import plan_audit  # noqa: E402
from check_drc import point_to_pad_distance  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

BAD, N = [], [0]
CLR, TRK, EDGE = 0.1, 0.1, 0.3
AREA = '''  (zone (net 0) (net_name "") (layers "{lay}") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)
    (keepout (tracks {t}) (vias {v}) (pads allowed) (copperpour allowed) (footprints allowed)) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))
    (polygon (pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1}))))
'''
BOARD = '''(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "") (net 1 "A") (net 2 "B")
  (footprint "t:Q" (layer "F.Cu") (at 5 5 0)
    (property "Reference" "Q1" (at 0 -4) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0 30) (size 1.2 0.6) (layers "F.Cu" "F.Mask") (net 1 "A"))
    (pad "2" smd roundrect (at 3 0) (size 1.2 0.6) (layers "F.Cu" "F.Mask") (roundrect_rratio 0.25) (net 2 "B"))
    (pad "3" smd oval (at 0 3 90) (size 1.4 0.5) (layers "B.Cu" "B.Mask") (net 2 "B"))
    (pad "4" thru_hole circle (at 3 3) (size 1.1 1.1) (drill 0.6) (layers "*.Cu" "*.Mask") (net 2 "B"))
    (pad "5" smd circle (at 6 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") (clearance 0.4) (net 2 "B"))
    (pad "" np_thru_hole circle (at 6 3) (size 1 1) (drill 1) (layers "*.Cu" "*.Mask")))
''' + AREA.format(lay='In1.Cu', t='allowed', v='not_allowed', x0=14, y0=2, x1=16, y1=4) \
    + AREA.format(lay='B.Cu', t='not_allowed', v='not_allowed', x0=14, y0=7, x1=16, y1=9) + '''  (segment (start 3 12) (end 9 13) (width 0.2) (layer "F.Cu") (net 2) (uuid "s1"))
  (via (at 11 12) (size 0.5) (drill 0.25) (layers "F.Cu" "B.Cu") (net 2) (uuid "v1"))
  (gr_rect (start 0 0) (end 20 16) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
'''


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- {got}'))


with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(BOARD)
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
B = round_room.Beside(pcb, pcb.board_info.copper_layers, TRK, CLR, 0.0, 0.0, edge=EDGE)
rng = random.Random(3)
pads = {f'Q1.{p.pad_number}': p for p in pcb.footprints['Q1'].pads}
worst, seen = {}, {}
for _ in range(1500):
    q = rng.uniform(0.3, 19.7), rng.uniform(0.3, 15.7)
    for L in B.layers:
        for kind, nm, net, on, d, more in B.each(q, L):
            seen.setdefault(nm if kind == 'pad' else kind, set()).add(L)
            if kind == 'pad':
                want = point_to_pad_distance(*q, pads[nm])
            elif kind == 'track':
                a, b = np.array((3.0, 12.0)), np.array((9.0, 13.0))
                t = min(1.0, max(0.0, float((np.array(q) - a) @ (b - a) / ((b - a) @ (b - a)))))
                want = max(0.0, math.dist(q, a + t * (b - a)) - 0.1)
            elif kind == 'via':
                want = max(0.0, math.dist(q, (11.0, 12.0)) - 0.25)
            else:
                continue
            key = nm if kind == 'pad' else kind
            worst[key] = max(worst.get(key, 0.0), abs(max(0.0, float(d[0])) - want))
check('1. each pad, the track and the via stand as far off as check_drc measures', len(worst) == 7 and max(worst.values()) < 1e-6, worst)
check('2. a track is asked about its own layer', seen['Q1.1'] == {'F.Cu'} and seen['Q1.3'] == {'B.Cu'} and seen['Q1.4'] == set(B.layers) and seen['track'] == {'F.Cu'}, seen)
near = lambda q, L=None, **k: {(kind, nm): (round(float(d[0]), 3), round(more, 3)) for kind, nm, _i, _on, d, more in B.each(q, L, **k)}     # noqa: E731
check('2. ...a via about every one', {('pad', 'Q1.1')} <= set(near((5, 5))) and ('pad', 'Q1.3') in near((5, 8)), near((5, 8)))
via_alone, both = near((15, 3)), near((15, 8))
check('3. an area that keeps vias off alone is in a via\'s way', any(k == 'keepout' and d == -1.0 for (k, _n), (d, _m) in via_alone.items()), via_alone)
check('3. ...and in no track\'s', not any(k == 'keepout' for L in B.layers for k, _n in near((15, 3), L)))
check('3. one that keeps both off is in both\'s, on its layer', any(k == 'keepout' for k, _n in both)
      and [any(k == 'keepout' for k, _n in near((15, 8), L)) for L in ('F.Cu', 'In1.Cu', 'B.Cu')] == [False, False, True], both)
check('3. the board\'s edge stands in a via\'s way, by its own clearance', near((0.5, 8)).get(('edge', 'board edge')) == (0.5, round(EDGE - CLR, 3)), near((0.5, 8)))
check('4. a pad\'s own clearance is said', near((11, 5.6), 'F.Cu')[('pad', 'Q1.5')][1] == 0.3, near((11, 5.6), 'F.Cu'))
hole = near((11, 8.7), 'F.Cu')
check('4. ...and what the wall of a hole with no copper asks', hole[('hole', 'Q1.')][0] == 0.2 and hole[('hole', 'Q1.')][1] > 0, hole)
check('5. the nets left out are left out', ('pad', 'Q1.2') not in near((8, 5), 'F.Cu', but={2}) and ('pad', 'Q1.2') in near((8, 5), 'F.Cu', but={1}))

q = np.array([(rng.uniform(0.3, 19.7), rng.uniform(0.3, 15.7)) for _ in range(3000)])
got = B.spare(q)[0]
want = np.array([[min([d[0] - more for _k, _n, _i, _on, d, more in B.each(p, L)] + [-float(B.rim.off(p[None])[0]) - (EDGE - CLR)]) - (TRK / 2 + CLR) for L in B.layers] for p in q])
near_ = want < 0.25
check('8. the room beside a thing is counted off the outline the audit measures', near_.sum() > 500 and np.abs(got - want)[near_].max() < 1e-9, float(np.abs(got - want)[near_].max()))

ctx = SimpleNamespace(cfg=GridRouteConfig(via_size=0.4, via_drill=0.2, clearance=CLR, track_width=TRK, grid_step=0.05, layers=['F.Cu', 'B.Cu']), pairs={}, pcb=pcb,
                      base_segments=pcb.segments, base_vias=pcb.vias, byname={'A': (1,)}, net_key=lambda s: s)


def dives(at):
    lane = SimpleNamespace(idx=0, members=['A'], virtual_vias_of=lambda ns: [at], virtual_of=lambda ns: [((at[0] - 1.5, at[1]), at, 'F.Cu'), (at, (at[0] + 1.5, at[1]), 'B.Cu')])
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        plan_audit.check_dives(ctx, [lane])
    return [ln for ln in buf.getvalue().splitlines() if 'static' in ln and ln.startswith('DIVE A')]


check('6. the audit names a via in an area that keeps vias off', any('keep-out' in ln for ln in dives((15.0, 3.0))), dives((15.0, 3.0)))
check('6. ...and none where nothing stands', dives((15.0, 12.0)) == [], dives((15.0, 12.0)))

VIA = 0.4
B.holes = np.zeros((0, 3)), np.zeros(0, int)


def nets_at(stands, q):
    got = [i for _k, _n, i, _on, d, more in stands.each(q) if d[0] < VIA / 2 + CLR + more]
    return (min(got), max(got)) if got else (round_room.NOBODY, -round_room.NOBODY)


spots = [(rng.uniform(0.1, 19.9), rng.uniform(0.1, 15.9)) for _ in range(1500)] + [(11 + r * math.cos(t), 8 + r * math.sin(t)) for r in (0.65, 0.75, 0.85, 0.95, 1.05) for t in range(6)]
one = [tuple(int(v[0]) for v in B.whose(q, VIA)) for q in spots]
all_ = [(int(a), int(b)) for a, b in zip(*B.whose(spots, VIA))]
check('7. whose copper keeps a via off is what stands there, asked one by one or all at once', one == all_ == [nets_at(B, q) for q in spots]
      and {(1, 1), (2, 2), (0, 0), (round_room.NOBODY, -round_room.NOBODY)} <= set(one), sorted(set(one)))
laid = B.plus([(18.0, 12.0, 0.4, 7)], [(16.0, 14.0, 18.0, 14.0, 0.1, 'In1.Cu', 8)], hole=0.9)
ask = lambda q, **k: tuple(int(v[0]) for v in laid.whose(q, VIA, **k))     # noqa: E731
check('7. ...and what was laid since is its own net\'s, its hole asked for or not', [ask((18.3, 12.0)), ask((17.0, 14.2)), ask((18.8, 12.0)), ask((18.8, 12.0), holes=False)]
      == [(7, 7), (8, 8), (7, 7), (round_room.NOBODY, -round_room.NOBODY)], [ask((18.3, 12.0)), ask((17.0, 14.2)), ask((18.8, 12.0)), ask((18.8, 12.0), holes=False)])

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
