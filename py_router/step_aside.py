"""Tracks that step aside for a meander.

A net that has to be drawn out needs ground beside a straight stretch of it, and often what stands there are other nets' tracks that could lie a little farther off. This moves
them: what is asked for is a rectangle beside the stretch, as long as the meander and as deep as its arms reach. The track next to it goes round that, up at 45 degrees, along the top
and down again; the next one follows it, where that one now comes too near, and so on outward. How much is to stay between them is the caller's choice: the ground that their own meanders
need, and they move out as one into what is free beyond the last of them, or no more than the rules ask, and they close up. Between the ends of such a way -- a via, a pad, another track of its net -- all else of a track stays
as it is; no via moves, no net changes its layer or crosses another, and nothing that has to stay is pushed."""
import math

import numpy as np
import shapely
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import substring, unary_union

SLOPE = math.sqrt(2) - 1
#: (mm) how far below the middle of the stretch the ground begins
BELOW = -0.05


def _tidy(points):
    """the line without the corners it does not turn at"""
    out = []
    for p in points:
        if out and math.dist(p, out[-1]) < 1e-6:
            continue
        while len(out) > 1:
            (ax, ay), (bx, by) = out[-2:]
            if abs((bx - ax) * (p[1] - by) - (by - ay) * (p[0] - bx)) > 1e-7 * max(1.0, math.dist(p, out[-1])):
                break
            out.pop()
        out.append(p)
    return out


def _flank(line, s0, deep, off):
    """[(along, aside)] of the first side of what a track OFF the rectangle that begins at S0 goes round, from below the stretch up to the corner of its top: 45 degrees all the way;
    where LINE begins on that slope, or comes from below the stretch to it, straight up from there and then the slope; and straight up beside the rectangle where that is nearer still"""
    top, rise = (s0 - SLOPE * off, deep + off), deep + off - s0 + SLOPE * off
    x, y = min((line[0], line[-1]))
    under = [a + (b - a) * (BELOW - u) / (v - u) for (a, u), (b, v) in zip(line, line[1:]) if (u < BELOW) != (v < BELOW)]
    under = [s for s in under if BELOW - rise < s < s0]
    if under:
        x, y = max(under), BELOW
    if y < BELOW or y >= x + rise or y >= deep + off:
        return [(BELOW - rise, BELOW), top]
    return [(x, BELOW), (x, x + rise), top] if x <= s0 - off else [(s0 - off, BELOW), (s0 - off, deep + SLOPE * off), top]


def _round(line, s0, s1, deep, off):
    """what LINE goes round to stay OFF the rectangle from S0 to S1 along the stretch and DEEP beside it"""
    other = _flank([(-x, y) for x, y in line], -s1, deep, off)
    return Polygon([*_flank(line, s0, deep, off), *((-x, y) for x, y in reversed(other))])


def _off(line, r):
    """all that is nearer than R to LINE, with corners at 45 degrees"""
    ring = r * np.array([(1, SLOPE), (SLOPE, 1), (-SLOPE, 1), (-1, SLOPE), (-1, -SLOPE), (-SLOPE, -1), (SLOPE, -1), (1, -SLOPE)])
    points, part = shapely.get_coordinates(shapely.get_parts(line), return_index=True)
    on = part[1:] == part[:-1]
    ends = np.stack([points[:-1][on], points[1:][on]], axis=1)
    return shapely.union_all(shapely.convex_hull(shapely.multipoints((ends[:, :, None] + ring[None, None]).reshape(len(ends), -1, 2))))


def way_round(line, ground):
    """LINE [(along, aside)] led round GROUND on the side away from the stretch; the line itself where it does not cross it; None where it begins or ends there"""
    for part in getattr(ground, 'geoms', [ground]):
        old, inside = LineString(line), part.buffer(-1e-5)
        if not old.intersects(inside):
            continue
        if inside.contains(Point(line[0])) or inside.contains(Point(line[-1])):
            return None
        cut = old.intersection(part)
        at = [old.project(Point(q)) for g in getattr(cut, 'geoms', [cut]) if g.length > 1e-6 for q in (g.coords[0], g.coords[-1])]
        ring, one, two = part.exterior, old.interpolate(min(at)), old.interpolate(max(at))
        if any(q.y < 0 and all(math.dist(q.coords[0], c) > 1e-4 for c in ring.coords) for q in (one, two)):
            return None                                 # (it comes in from under the stretch itself)
        a, b = ring.project(one), ring.project(two)
        ways = [list(substring(ring, min(a, b), max(a, b)).coords), [*substring(ring, max(a, b), ring.length).coords, *substring(ring, 0.0, min(a, b)).coords]]
        way = max(ways, key=lambda w: max(y for _x, y in w))
        if math.dist(way[0], one.coords[0]) > math.dist(way[-1], one.coords[0]):
            way.reverse()
        first, last = substring(old, 0, min(at)), substring(old, max(at), old.length)
        line = _tidy([*(first.coords if first.length > 1e-6 else [line[0]]), *way, *(last.coords if last.length > 1e-6 else [line[-1]])])
    return line


def step_aside(runs, s0, s1, deep, half, room, pitch, lot=lambda inner, outer: 0.0):
    """{which of the RUNS: its new line} so that a rectangle from S0 to S1, DEEP beside the stretch, comes free; where one of them cannot give way, how far along. RUNS {key: (net, width, line)},
    each line as [(along, aside)] with the stretch at 0; HALF: from the middle of what is drawn there to its edge; ROOM(net): what it asks of the net; PITCH(net, net): what two others
    ask of each other, both edge to edge; LOT(key, key): how much more is to stay between two of them beside the rectangle, the inner one first, or between it (None) and one"""
    wide, high = 4 * deep + 2, 99.0
    near, on, beside, abreast = box(s0 - wide, BELOW, s1 + wide, high), box(s0, BELOW, s1, high), {}, set()
    for key, (_net, _w, line) in runs.items():
        part = LineString(line).intersection(near)
        if part.length > 1e-6:
            here = part.intersection(on)
            beside[key] = here if here.length > 1e-6 else part
            if here.length > 1e-6:
                abreast.add(key)
    out, moved = {}, []
    for key in sorted(beside, key=lambda k: (beside[k].bounds[1], str(k))):
        net, width, line = runs[key]
        was, need = LineString(line), {}
        for other, _new in moved:
            net2, width2, _line = runs[other]
            need[other] = width / 2 + width2 / 2 + (pitch(net, net2) if net != net2 else 0.0)
        # (as far as before of the one that it lies next to, and in any case as far as it must of each)
        next_to = min((o for o in need if o in abreast), key=lambda o: beside[key].distance(beside[o]), default=None) if key in abreast else None
        new = None
        own, more = (lot(None, key), lot(next_to, key) if next_to is not None else 0.0) if key in abreast else (0.0, 0.0)
        for part in ((1, 0) if max(own, more) > 1e-6 else (0,)):
            ground = [_round(line, s0, s1, deep, half + room(net) + width / 2 + part * own)]
            for other, there in moved:
                r = need[other] + (part * more if other == next_to else 0.0)
                if net != runs[other][0]:
                    ground.append(_off(there, r))
            new = way_round(line, unary_union(ground))
            if new is not None:
                break
        if new is None:
            # (it begins or ends too near)
            return min((q[0] for q in (line[0], line[-1])), key=lambda s: max(s0 - s, s - s1))
        if new is not line:
            out[key] = new
            apart = LineString(new).difference(was.buffer(1e-6))
            if apart.length > 1e-6:
                moved.append((key, apart))
    return out
