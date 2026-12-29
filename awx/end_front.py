"""end_front.py -- what stands in front of a lane's END: in the straight run out of an array's or a row part's edge, on a
layer, against copper that is none of the run's (lattice_ends.Fronts asks it of a search's exits)."""

import math

import braid as _bd

STEP = 0.05         # mm between the points of the run asked


def own_parts(st, end):
    """the parts a lane of the bus `st` runs TO from its end `end` (0 its tooth, 1 its berth): the destination's --
    every part of a group's -- from a tooth, the source from a berth. Their pads are where the lane goes, not what
    stands in front of it (front's `skip`).

    Of a bus to a SMALL PART alone -- a part of two pads, a row of pins: one to an ARRAY OF PADS (three rows and
    three columns at least, bga_fanout's grid) has none. An array's pads stand in front of a lane as any copper does
    -- the lane comes in by its berth, not through them -- and read as no copper, a bus of sixteen lanes across a
    two-millimetre channel was given ends its solve had no plan for"""
    got = st.get('_own_parts')
    if got is None:
        from bga_fanout.grid import analyze_bga_grid
        dests = st.get('dests') or [st['dref']]
        fps = st['pcb'].footprints

        def grid(ref):
            g = analyze_bga_grid(fps[ref]) if ref in fps else None
            return g is not None and len(g.rows) >= 3 and len(g.cols) >= 3
        small = not any(grid(d) for d in dests)
        got = st['_own_parts'] = (frozenset(dests), frozenset([st['sref']])) if small else (frozenset(), frozenset())
    return got[0 if end == 0 else 1]


def front(pcb, nid, face, at, layer, kids, reach, skip=frozenset()):
    """the level of an end of net `nid` at the point `at` that leaves by the direction `face` (escape_moves.DIRS) on `layer`:
    what stands in the straight run out of it, `reach` mm, against copper outside the run (braid.build_obstacles: every
    foreign pad, segment and via, inflated by clearance and half a track; the segments of the run's nets `kids` left out,
    as they move with the search). 0 where the run is clear;
    1 where it is blocked but a via fits on the way before the block (clear of that copper on every layer by a via's room,
    a barrel piercing them all); 2 where none does. Kept on the board per end.

    `skip`: the parts the lane itself runs to (own_parts), their pads no copper here. A lane to a part a millimetre off its
    array has that part's other pads within the reach of its tooth's straight run, and the array's balls within its berth's:
    read as blocked, its every front-layer end across the channel was held to a change of layer no lane that short has room
    for, and the lane left the array by another face -- 2.75 mm under the edge row of balls to the next face, 6.2 mm laid
    where the straight way is 2.3"""
    from escape_moves import DIRS
    d, skip = DIRS[face], frozenset(skip)
    key = (nid, layer, face, round(at[0], 4), round(at[1], 4), reach, skip)
    memo = pcb.__dict__.setdefault('_end_front', {})
    if key in memo:
        return memo[key]
    kids = frozenset(kids) | {nid}
    n = int(reach / STEP + 1e-9)
    pts = [(at[0] + d[0] * STEP * k, at[1] + d[1] * STEP * k) for k in range(n + 1)]
    track = _bd.build_obstacles(pcb, nid, kids, layer, skip_refs=skip)
    k0 = next((k for k in range(1, n + 1) if track.point_violation(pts[k])), None)
    out = 0
    if k0 is not None:
        bar = _bd.VIA_SIZE / 2 + _bd.CLEAR
        layers = list(getattr(pcb.board_info, 'copper_layers', None) or ('F.Cu', 'B.Cu'))
        vias = [_bd.build_obstacles(pcb, nid, kids, L, margin=bar, skip_refs=skip) for L in layers]
        out = 1 if any(not any(o.point_violation(pts[k]) for o in vias) for k in range(k0)) else 2
    memo[key] = out
    return out
