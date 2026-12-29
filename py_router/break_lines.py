"""Where a board is meant to be BROKEN, and which pours end there.

Tabs hold a board in its panel, or two parts of it together, and a row of small holes across each says where it breaks. What copper lies
across the row is torn there and stands bare on the broken edge: a supply beside the ground, layer over layer. The designers' pours end at
the row on ten of the twelve boards of the corpus that have such tabs; a pour laid over the whole board does not know it.

THE ROW (`break_lines`): small holes in a line, without copper round them or cut out of the board as circles, that lead from one edge of it to
another with no stretch of board between longer than two holes are wide -- so a third of the way, at least, is hole. A row of a connector's pegs
ends in the board, not at its edges, and pins in such a neck have copper round them. (On those boards the holes are 0.38 to 0.8 mm wide; of 659
boards the rule finds these twelve and no other.)

WHOSE POUR ENDS THERE (`shut`): that of every net that has nothing beyond the row to join; what lies beyond is closed to it with the row. A net
with pads on both sides keeps its way over the tabs between them: cut there it would stand open, and many such parts are never broken off.
"""
import math

#: mm a hole of such a row is wide at most: from here on it is a screw's, a peg's or a wire's
WIDEST = 1.0

#: How many holes wide the bridge between two of them is at most
BRIDGE = 2.0


def _holes(pcb):
    """[(x, y, how wide)] of the small holes without copper round them: a part's, and the cut-outs of the board that are as wide as long"""
    bare = lambda p: p.pad_type == 'np_thru_hole' or not p.net_id and max(p.size_x, p.size_y) <= p.drill + 1e-6            # noqa: E731
    out = [(p.global_x if p.hole_x is None else p.hole_x, p.global_y if p.hole_y is None else p.hole_y, p.drill)
           for fp in pcb.footprints.values() for p in fp.pads if p.drill and bare(p)]
    for ring in getattr(pcb.board_info, 'board_cutouts', None) or ():
        (x0, x1), (y0, y1) = ((min(v), max(v)) for v in zip(*ring))
        if abs((x1 - x0) - (y1 - y0)) <= 0.1 * (x1 - x0):
            out.append(((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0))
    return sorted({(round(x, 4), round(y, 4), round(d, 4)) for x, y, d in out if d <= WIDEST})


def _board(pcb):
    """The board, its small round cut-outs filled in: they are holes here"""
    from shapely import union_all
    from shapely.geometry import Polygon, box
    bi = pcb.board_info
    rings = getattr(bi, 'board_outlines', None) or ([bi.board_outline] if bi.board_outline else [])
    whole = union_all([Polygon(r).buffer(0) for r in rings if len(r) > 2]) if rings else box(*bi.board_bounds) if bi.board_bounds else Polygon()
    cut = [Polygon(r).buffer(0) for r in getattr(bi, 'board_cutouts', None) or () if len(r) > 2]
    return whole.difference(union_all([g for g in cut if max(g.bounds[2] - g.bounds[0], g.bounds[3] - g.bounds[1]) > WIDEST]))


def break_lines(pcb):
    """[(the line, how wide its holes are)]: from the nearest point of the board's edge through the holes to the nearest beyond the last"""
    from shapely.geometry import LineString, Point
    from shapely.ops import nearest_points
    holes = _holes(pcb)
    if len(holes) < 3:
        return []
    edge, out, used = _board(pcb).boundary, [], set()
    bridge = lambda a, b: math.dist(a[:2], b[:2]) - (a[2] + b[2]) / 2                                             # noqa: E731
    near = lambda a, b: bridge(a, b) <= BRIDGE * max(a[2], b[2]) + 1e-6                                          # noqa: E731
    for i, a in enumerate(holes):
        for j in range(i + 1, len(holes)):
            b = holes[j]
            if i in used or j in used or not near(a, b) or math.dist(a[:2], b[:2]) < 1e-6:
                continue
            # those on the line through the two, in its order; of them the run without a gap that the two are in
            far = math.dist(a[:2], b[:2])
            ux, uy = (b[0] - a[0]) / far, (b[1] - a[1]) / far
            row = sorted(((h[0] - a[0]) * ux + (h[1] - a[1]) * uy, k) for k, h in enumerate(holes)
                         if abs((h[1] - a[1]) * ux - (h[0] - a[0]) * uy) <= a[2] / 4)
            runs = [[row[0][1]]]
            for (_s, k), (_t, m) in zip(row, row[1:]):
                if not near(holes[k], holes[m]):
                    runs.append([])
                runs[-1].append(m)
            run = next(r for r in runs if i in r)
            if len(run) < 3 or j not in run:
                continue
            ends = [holes[run[0]], holes[run[-1]]]
            rim = [nearest_points(edge, Point(h[:2]))[0] for h in ends]
            if rim[0].distance(rim[1]) > 1e-3 and all(p.distance(Point(h[:2])) - h[2] / 2 <= BRIDGE * h[2] + 1e-6 for p, h in zip(rim, ends)):
                used.update(run)
                out.append((LineString([rim[0].coords[0], *(holes[k][:2] for k in run), rim[1].coords[0]]), max(holes[k][2] for k in run)))
    return out


def _pieces(pcb, lines):
    """([the pieces the lines part the board into], [the two pieces of each line])"""
    from shapely import union_all
    left = _board(pcb).difference(union_all([line.buffer(0.01) for line, _d in lines]))
    pieces = [g for g in getattr(left, 'geoms', [left]) if g.area > 0.01]
    beside = []
    for line, _d in lines:
        along = sorted(((g.boundary.intersection(line.buffer(0.02)).length, k) for k, g in enumerate(pieces) if g.distance(line) < 0.02), reverse=True)
        beside.append([k for _much, k in along[:2]])
    return pieces, beside


def shut(pcb, net_id, edge):
    """[the shape no pour of NET_ID lies in]: the pieces of the board, parted along those lines, where the net has nothing, neither a pad nor its
    way from one pad's piece to another's, and the lines that lead to them, with the board-edge clearance EDGE round their holes, for that is an
    edge once the board is broken. [] for a net without a pad, or on a board that is not to be broken"""
    from shapely.geometry import Point
    lines = break_lines(pcb)
    if not lines:
        return []
    pieces, beside = _pieces(pcb, lines)
    own = {k for p in pcb.pads_by_net.get(net_id, ()) for k, g in enumerate(pieces) if g.covers(Point(p.global_x, p.global_y))}
    if not own:
        return []
    # the pieces without a pad of the net that hang together, and the pieces with one that they touch: two of those, and the net's way
    # from one to the other leads over them
    at = list(range(len(pieces)))

    def root(k):
        while at[k] != k:
            k = at[k]
        return k
    for two in beside:
        if len(two) == 2 and not own & set(two):
            at[root(two[0])] = root(two[1])
    touches = {}
    for two in beside:
        for k in two:
            if k not in own:
                touches.setdefault(root(k), set()).update(own & set(two))
    held = own | {k for k in range(len(pieces)) if len(touches.get(root(k), ())) > 1}
    rows = [line.buffer(d / 2 + max(edge, 0.0), cap_style='flat')
            for (line, d), two in zip(lines, beside) if len(two) < 2 or not set(two) <= held]
    return rows + [g.buffer(0.02) for k, g in enumerate(pieces) if k not in held]
