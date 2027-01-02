"""The hot-loop rewrites in check_connected.check_net_connectivity,
geometry_utils.point_to_segment_distance and rip_up_reroute's collider
prefilter answer exactly what the loops they replace answered: the same floats,
the same colliders, and of a net's connectivity the same joints in the same
order."""
import hashlib
import math
import os
import random
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))

import check_connected  # noqa: E402
from geometry_utils import point_to_segment_distance  # noqa: E402
from kicad_parser import Pad, Segment, Via  # noqa: E402
import rip_up_reroute  # noqa: E402

#: what the Python code found, asked in each of the ways of the test: how many joints, and the md5 of them in their order
JOINTS = [(13967, '7e8a9cfe200bd3ef58b0358172deb11a'), (13730, 'cfd0592126c9779218b05ed036e21991'), (13917, '5fd828ec6cc8207c0b6d8213d1d554cd')]


# --- the replaced implementations, verbatim -------------------------------

def _ref_ptseg(px, py, x1, y1, x2, y2):
    dx = x2 - x1
    dy = y2 - y1
    length_sq = dx * dx + dy * dy
    if length_sq < 1e-10:
        return math.sqrt((px - x1)**2 + (py - y1)**2)
    t = max(0, min(1, ((px - x1) * dx + (py - y1) * dy) / length_sq))
    proj_x = x1 + t * dx
    proj_y = y1 + t * dy
    return math.sqrt((px - proj_x)**2 + (py - proj_y)**2)


def _coord(r):
    # Grid-aligned, negative, signed-zero and plain values all occur on boards.
    return r.choice([r.uniform(-12, 12), float(r.randint(-4, 4)), 0.0, -0.0,
                     r.randint(-40, 40) * 0.25])


def _segs(r, n):
    return [SimpleNamespace(start_x=_coord(r), start_y=_coord(r), end_x=_coord(r),
                            end_y=_coord(r), layer=r.choice(['F.Cu', 'B.Cu', 'In1.Cu']),
                            width=r.choice([0.1, 0.2, 0.5, 2.0]),
                            net_id=r.randint(0, 6)) for _ in range(n)]


def test_point_to_segment_distance_matches_clamp():
    r = random.Random(7)
    for _ in range(100000):
        a = [_coord(r) for _ in range(6)]
        assert point_to_segment_distance(*a) == _ref_ptseg(*a)
    # The clamp's edges: exactly 0, exactly 1, NaN-free degenerate point.
    assert point_to_segment_distance(0, 0, 0, 0, 1, 0) == _ref_ptseg(0, 0, 0, 0, 1, 0)
    assert point_to_segment_distance(1, 0, 0, 0, 1, 0) == _ref_ptseg(1, 0, 0, 0, 1, 0)
    assert point_to_segment_distance(3, 4, 0, 0, 0, 0) == 5.0


def _nets(r, n):
    """N nets of short and long tracks, some that cross in the middle, some that end on another, with vias and pads on them and beside them. (Made by sums and
    products alone, which are the same on every machine.)"""
    for _ in range(n):
        segs, vias, pads, at = [], [], [], (r.randrange(0, 300) / 10, r.randrange(0, 300) / 10)
        for _k in range(r.randrange(2, 25)):
            dx, dy = r.choice(((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1), (.95, .3), (-.3, .95)))
            mm = r.choice((.4, 3.0, 25.0))
            b = at[0] + mm * dx, at[1] + mm * dy
            segs.append(Segment(*at, *b, r.choice((.05, .15, .5)), r.choice(('F.Cu', 'F.Cu', 'B.Cu')), 1))
            t, off = r.randrange(0, 9) / 8, r.choice((0.0, 0.0, .03, .11, .2))
            at = r.choice((b, (r.randrange(0, 300) / 10, r.randrange(0, 300) / 10), (at[0] + t * (b[0] - at[0]) + off, at[1] + t * (b[1] - at[1]))))
            if r.random() < .2:
                vias.append(Via(at[0] + off, at[1], r.choice((.3, .6)), .15, r.choice((['F.Cu', 'B.Cu'], ['F.Cu', 'In1.Cu'])), 1))
            if r.random() < .25:
                shape, sx, sy = r.choice(('rect', 'circle', 'oval', 'roundrect')), r.choice((.05, .4, 2.5)), r.choice((.3, 1.2))
                pads.append(Pad(component_ref='P', pad_number=str(len(pads)), global_x=at[0] + off, global_y=at[1] - off, local_x=0.0, local_y=0.0, size_x=sx, size_y=sx if shape == 'circle' else sy,
                                shape=shape, roundrect_rratio=.25, layers=r.choice((['F.Cu'], ['B.Cu'], ['*.Cu'])), net_id=1, net_name='A', drill=0.0))
                if pads[-1].layers == ['*.Cu']:
                    pads[-1].drill, pads[-1].pad_type = .2, 'thru_hole'
        yield segs, vias, pads


def test_connectivity_the_same_joints_in_the_same_order():
    """The joints of 250 nets, asked as the graders ask and as the strict view does: those, in that order, that the Python code found which the compiled router
    replaced (rust_router/src/joins.rs). Callers read parts off their order."""
    sums = []
    for kw in ({}, {'strict_fragments': True}, {'tolerance': .002, 'via_in_pad_margin': .002, 'unflashed_hole_only': True}):
        r, joints = random.Random(19), []
        for segs, vias, pads in _nets(r, 250):
            joints.append([tuple(map(int, e)) for e in check_connected.check_net_connectivity(1, segs, vias, pads, [], return_graph=True, **kw)['graph']['edges']])
        sums.append((sum(map(len, joints)), hashlib.md5(repr(joints).encode()).hexdigest()))
    assert sums == JOINTS, sums


def _ref_colliders(saved, pcb, own, clearance):
    """The full-board pairwise test the prefilter must not change."""
    segs = saved['new_segments']
    out = []
    for o in pcb.segments:
        if o.net_id == 0 or o.net_id in own:
            continue
        for s in segs:
            if s.layer != o.layer:
                continue
            thr = s.width / 2 + o.width / 2 + clearance
            if rip_up_reroute._seg_seg_dist_sq(s.start_x, s.start_y, s.end_x, s.end_y,
                                               o.start_x, o.start_y, o.end_x, o.end_y) < thr * thr:
                out.append(id(o))
                break
    return sorted(out)


def test_saved_route_colliders_prefilter_keeps_every_collider():
    r = random.Random(17)
    for _ in range(60):
        board = _segs(r, 250)
        pcb = SimpleNamespace(segments=board, vias=[], pads_by_net={})
        own = {1}
        saved = {'new_segments': [s for s in _segs(r, 4)], 'new_vias': []}
        for s in saved['new_segments']:
            s.net_id = 1
        hits = rip_up_reroute._saved_route_colliders(saved, pcb, own, 0.2)
        got = sorted(id(o) for kind, o in hits if kind == 'segment')
        assert got == _ref_colliders(saved, pcb, own, 0.2)


def main():
    tests = [test_point_to_segment_distance_matches_clamp,
             test_connectivity_the_same_joints_in_the_same_order,
             test_saved_route_colliders_prefilter_keeps_every_collider]
    for t in tests:
        t()
        print('PASS', t.__name__)
    return 0


if __name__ == '__main__':
    sys.exit(main())
