#!/usr/bin/env python3
"""The copper-conflict sweep measures only the pieces near enough to conflict, and answers as before
(py_router/rip_restore.py: _conflict_sweep, the gate of a restore and of each route the run's plan lays).

  python3 tests/test_conflict_sweep_near_only.py

It measured every candidate point against every piece of the board: the run's loop asks it of each route of a plan
as it lays it, and on an 88-net board that was 125 of a 180 s route step. A piece whose box stands further from the
candidate's than the most the pair could need -- two half widths and the largest clearance the candidate's net keeps
from a net the board has -- is now passed over unmeasured. The bound must hold the WIDEST class on the board, not the
run's clearance:

1. a track of a net with a 0.5 mm class, 0.6 mm from the candidate's centre line, conflicts (it needs 0.7); a track of
   a net at the run's clearance at the same distance does not; past 0.7 neither does;
2. a via of a 0.3 mm class within its reach of a candidate track conflicts;
3. a candidate via whose copper clears a foreign via and whose drill is inside the hole-to-hole floor conflicts;
4. a candidate via near a 0.5 mm class's track on another layer conflicts (a via stands on every layer);
5. on 300 random boards -- tracks and vias of nets of five classes, candidates of one net --, `collect` True and False
   and both tolerances answer exactly as every pair measured does;
6. the copper a part draws on its own pad -- the bridge of a declared net tie, which carries no net -- is no foe of that
   pad's net and is one of every other net's, tracks and vias alike.
"""
import math
import os
import random
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from routing_config import GridRouteConfig                  # noqa: E402
from kicad_parser import Footprint                          # noqa: E402
from synth import make_pad, make_seg, make_via, make_pcb    # noqa: E402
from geometry_utils import point_to_segment_distance       # noqa: E402
import rip_restore                                          # noqa: E402

A, B, C, D = 1, 2, 3, 4
failures = []


def check(label, got, want):
    ok = got == want
    print(f"  [{'ok' if ok else 'FAIL'}] {label}: got {got!r}, want {want!r}")
    if not ok:
        failures.append(label)


def cfg(classes=None, h2h=0.5):
    c = GridRouteConfig(clearance=0.127, track_width=0.2, via_size=0.5, via_drill=0.3, hole_to_hole_clearance=h2h,
                        layers=['F.Cu', 'B.Cu'], grid_step=0.1)
    c.net_clearances = dict(classes or {})
    return c


def owners(pcb, config, segs=(), vias=(), collect=True):
    return rip_restore._conflict_sweep(pcb, config, {A}, list(segs), list(vias), collect=collect)


cand = make_seg(10.0, 10.0, 20.0, 10.0, net_id=A)
config = cfg({B: 0.5, D: 0.3})

print("1. a wide class's track: the bound holds the widest class")
pcb = make_pcb(segments=[make_seg(10.0, 10.6, 20.0, 10.6, net_id=B), make_seg(10.0, 9.4, 20.0, 9.4, net_id=C)])
check("the 0.5 class's track at 0.6 conflicts, the run's class's does not", owners(pcb, config, [cand]), {B})
pcb = make_pcb(segments=[make_seg(10.0, 10.75, 20.0, 10.75, net_id=B)])
check("past 0.7 it does not", owners(pcb, config, [cand]), set())

print("2. a via of a 0.3 class")
pcb = make_pcb(vias=[make_via(15.0, 10.6, net_id=D)])
check("within 0.1 + 0.25 + 0.3 of the track", owners(pcb, config, [cand]), {D})
pcb = make_pcb(vias=[make_via(15.0, 10.7, net_id=D)])
check("past it", owners(pcb, config, [cand]), set())

print("3. a via pair on its drills")
pcb = make_pcb(vias=[make_via(30.0, 30.0, net_id=C, size=0.3, drill=0.15)])
near = make_via(30.0, 30.5, net_id=A, size=0.3, drill=0.15)       # copper 0.2 apart, drills 0.35 < 0.5
check("copper clear, drills inside the floor", owners(pcb, config, vias=[near]), {C})
check("the same pair at a 0.2 floor", owners(pcb, cfg({B: 0.5, D: 0.3}, h2h=0.2), vias=[near]), set())

print("4. a via near a wide class's track on another layer")
pcb = make_pcb(segments=[make_seg(40.0, 40.0, 50.0, 40.0, net_id=B, layer='B.Cu')])
check("the via conflicts on every layer", owners(pcb, config, vias=[make_via(45.0, 40.8, net_id=A)]), {B})


def every_pair(pcb, config, segs, vias, tol, h2h):
    """the sweep's answer with every pair measured (collect): no layer rules, so a pair's clearance is the larger
    of the two nets'"""
    clr = lambda a, b: max(config.obstacle_clearance(a), config.obstacle_clearance(b))  # noqa: E731
    out = set()
    for c in segs:
        for s in pcb.segments:
            if s.net_id != A and s.layer == c.layer and any(
                    point_to_segment_distance(px, py, s.start_x, s.start_y, s.end_x, s.end_y)
                    < c.width / 2 + s.width / 2 + clr(c.net_id, s.net_id) - tol for px, py in rip_restore._seg_points(c)):
                out.add(s.net_id)
        for v in pcb.vias:
            if v.net_id != A and any(math.hypot(px - v.x, py - v.y) < c.width / 2 + v.size / 2
                                     + clr(c.net_id, v.net_id) - tol for px, py in rip_restore._seg_points(c)):
                out.add(v.net_id)
    for cv in vias:
        for v in pcb.vias:
            need = max(cv.size / 2 + v.size / 2 + clr(cv.net_id, v.net_id), cv.drill / 2 + v.drill / 2 + h2h)
            if v.net_id != A and math.hypot(cv.x - v.x, cv.y - v.y) < need - tol:
                out.add(v.net_id)
        for s in pcb.segments:
            if s.net_id != A and point_to_segment_distance(cv.x, cv.y, s.start_x, s.start_y, s.end_x, s.end_y) \
                    < cv.size / 2 + s.width / 2 + clr(cv.net_id, s.net_id) - tol:
                out.add(s.net_id)
    return out


print("5. random boards, against every pair measured")
rng = random.Random(7)
differ = hits = n = 0
for k in range(300):
    classes = {nid: rng.choice([0.1, 0.127, 0.2, 0.3, 0.5]) for nid in range(1, 9)}
    config = cfg(classes, h2h=rng.choice([0.0, 0.25, 0.5]))
    P = lambda: (rng.uniform(0, 16), rng.uniform(0, 16))  # noqa: E731
    board_segs = [make_seg(*P(), *P(), net_id=rng.randint(1, 8), width=rng.choice([0.1, 0.2, 0.4]),
                           layer=rng.choice(['F.Cu', 'B.Cu'])) for _ in range(rng.randint(0, 25))]
    board_vias = [make_via(*P(), net_id=rng.randint(1, 8), size=rng.choice([0.3, 0.5]),
                           drill=rng.choice([0.15, 0.3])) for _ in range(rng.randint(0, 10))]
    pcb = make_pcb(segments=board_segs, vias=board_vias)
    segs = [make_seg(*P(), *P(), net_id=A, width=rng.choice([0.1, 0.2]), layer=rng.choice(['F.Cu', 'B.Cu']))
            for _ in range(rng.randint(0, 4))]
    vias = [make_via(*P(), net_id=A, size=rng.choice([0.3, 0.5]), drill=0.15) for _ in range(rng.randint(0, 2))]
    for tol in (0.0, 1e-6):
        want = every_pair(pcb, config, segs, vias, tol, config.hole_to_hole_clearance)
        got = rip_restore._conflict_sweep(pcb, config, {A}, segs, vias, collect=True, tol=tol)
        first = rip_restore._conflict_sweep(pcb, config, {A}, segs, vias, collect=False, tol=tol)
        n += 1
        hits += bool(want)
        if got != want or bool(first) != bool(want) or not first <= want:
            differ += 1
            if differ <= 3:
                print(f"    board {k} tol {tol}: got {got} first {first}, every pair {want}")
check(f"{n} sweeps ({hits} with a conflict) answer as every pair measured", differ, 0)

print("6. a net tie's bridge")
pads = [make_pad(A, 10.0, 10.0, ref='NT1', num='1'), make_pad(B, 11.0, 10.0, ref='NT1', num='2')]
tie = Footprint(reference='NT1', footprint_name='synth:NT', x=10.5, y=10.0, rotation=0.0, layer='F.Cu', pads=pads,
                net_tie_groups=[['1', '2']])
bridge = make_seg(10.0, 10.0, 11.0, 10.0, net_id=0, graphic=True, owner_ref='NT1')
pcb = make_pcb(segments=[bridge], footprints={'NT1': tie})
config = cfg()
check("the tied net's track into its pad", owners(pcb, config, [make_seg(8.0, 10.0, 10.0, 10.0, net_id=A)]), set())
check("...and its via in the pad", owners(pcb, config, vias=[make_via(10.0, 10.0, net_id=A)]), set())
other = make_seg(8.0, 10.2, 10.0, 10.2, net_id=C)
check("another net's track there", rip_restore._conflict_sweep(pcb, config, {C}, [other], [], collect=True), {0})
check("...and its via", rip_restore._conflict_sweep(pcb, config, {C}, [], [make_via(10.0, 10.3, net_id=C)], collect=True), {0})

print()
if failures:
    print(f"FAIL: {len(failures)} check(s): {failures}")
    sys.exit(1)
print("PASS: test_conflict_sweep_near_only")
