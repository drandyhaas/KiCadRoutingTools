"""end_front.py -- what stands in front of a lane's END: in the straight run out of an array's or a row part's edge, on a
layer, against copper that is none of the run's (lattice_ends.Fronts asks it of a search's exits)."""

import math

import braid as _bd
import pairs as _pairs

STEP = 0.05         # mm between the points of the run asked


def corner_blocked(pcb, nid, layer, pts, bar, skip=frozenset()):
    """[bool per point]: within `bar` of a foreign pad's copper on `layer` -- its copper as KiCad draws it, and in its
    corner's zone the router's corner buffer further (pairs.pad_corner_buffer), as the router keeps a single's track
    or via off it and the audit measures it (plan_audit.check_static); an unplated hole by its drill. The parts
    `skip` have no pad here (front)"""
    import numpy as _np
    P = _np.asarray(pts, float)
    out = _np.zeros(len(P), bool)
    x0, y0 = P.min(0) - bar - 3.0
    x1, y1 = P.max(0) + bar + 3.0
    for ref, fp in pcb.footprints.items():
        if ref in skip:
            continue
        for pd in fp.pads:
            if pd.net_id == nid and nid or not (x0 <= pd.global_x <= x1 and y0 <= pd.global_y <= y1):
                continue
            if pd.pad_type == 'np_thru_hole':
                d = _np.hypot(P[:, 0] - pd.global_x, P[:, 1] - pd.global_y) - (pd.drill or 0) / 2
            elif (pd.drill and pd.drill > 0) or '*.Cu' in pd.layers or layer in pd.layers:
                cr = _pairs.pad_corner_radius(pd)
                dx, dy = _pairs.into_pad(P[:, 0] - pd.global_x, P[:, 1] - pd.global_y, _pairs.pad_tilt(pd))
                d = (_pairs.pad_distance(dx, dy, pd.size_x / 2, pd.size_y / 2, cr)
                     - _pairs.pad_corner_buffer(dx, dy, pd.size_x / 2, pd.size_y / 2, cr, _bd.GRID))
            else:
                continue
            out |= d < bar - 1e-9
    return out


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
    as they move with the search; a pad also by the router's bar at its corners, corner_blocked). 0 where the run is clear;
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
    corner = corner_blocked(pcb, nid, layer, pts, _bd.CLEAR + _bd.TRACK / 2, skip)
    k0 = next((k for k in range(1, n + 1) if track.point_violation(pts[k]) or corner[k]), None)
    out = 0
    if k0 is not None:
        bar = _bd.VIA_SIZE / 2 + _bd.CLEAR
        layers = list(getattr(pcb.board_info, 'copper_layers', None) or ('F.Cu', 'B.Cu'))
        vias = [(_bd.build_obstacles(pcb, nid, kids, L, margin=bar, skip_refs=skip), corner_blocked(pcb, nid, L, pts[:k0], bar, skip))
                for L in layers]
        out = 1 if any(not any(o.point_violation(pts[k]) or c[k] for o, c in vias) for k in range(k0)) else 2
    memo[key] = out
    return out
