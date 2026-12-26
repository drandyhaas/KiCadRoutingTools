"""pad_entry.py -- A TRACK THE RUN LAID INTO A PAD ENDS AT THE PAD'S CENTRE, AT THE WIDTH IT ARRIVES WITH.

The search ends on a grid cell and the passes after it cut and move ends: a track could stop at the pad's outline, wiggle inside the
pad beside its centre, or arrive through a narrow piece where its full width had room. KiCad grades each of them joined.

  pad_ends      the track ends of a net that stop on one of its pads, with the chain of tracks behind each
  finish_ends   each such end taken to the pad's centre, its in-pad jog and needless neck replaced

A way to the centre is, in this order: the last track lengthened or shortened; the last track moved over, parallel, onto the centre
(the corner behind it slides along the track before); the last track to abreast of the centre, less than ABREAST aside; an elbow; the end as it is with a piece added from it to the centre;
the last track to abreast of the centre, however far aside. No piece lies in the pad from end to end (check_weird calls it removable). All run at
multiples of 45 degrees and stand as clear as clean_angles.Room asks, or as clear as the copper they replace did. A pad narrower than
the track is left alone, as StrictRemovalModel leaves it."""
import math
from collections import defaultdict

import eight_ways
from clean_angles import ASIDE, Room, _joined_on, clean_ways

SAME = 1e-3         # (mm: two ends this near are one point)
ABREAST = 0.1       # (mm: an end this near to the centre, across its track, needs no jog to reach it)
MAX_NECK = 3.0      # (mm: a longer narrow run into a pad is the route's, not a pad entry's)


def _on(pad, layer) -> bool:
    from kicad_parser import pad_is_plated_through
    return layer in pad.layers or '*.Cu' in pad.layers or pad_is_plated_through(pad)


def _beside(p, o) -> bool:
    """whether p lies on the copper of the track `o` between its ends"""
    dx, dy, x, y = o.end_x - o.start_x, o.end_y - o.start_y, p[0] - o.start_x, p[1] - o.start_y
    n = math.hypot(dx, dy)
    return n > SAME and SAME < (x * dx + y * dy) / n < n - SAME and abs(x * dy - y * dx) / n <= o.width / 2.0


def _ends(s):
    return (s.start_x, s.start_y), (s.end_x, s.end_y)


def _near(p, q, tol=SAME) -> bool:
    return math.hypot(p[0] - q[0], p[1] - q[1]) <= tol


class _Net:
    """a net's tracks by the points they end at"""

    def __init__(self, segs):
        self.at = defaultdict(list)
        for s in segs:
            for p in _ends(s):
                self.at[self._cell(p)].append((s, p))

    @staticmethod
    def _cell(p):
        return round(p[0] / 0.01), round(p[1] / 0.01)

    def meeting(self, p, layer, but=None):
        cx, cy = self._cell(p)
        return [s for dx in (-1, 0, 1) for dy in (-1, 0, 1) for s, q in self.at.get((cx + dx, cy + dy), ())
                if s is not but and s.layer == layer and _near(p, q)]


def pad_ends(net, segs, vias, pads, skip):
    """[(pad, [track, ..], [point, ..])]: from the end that stops on the pad, outwards, the tracks up to the first whose far end is off
    the pad's copper, and behind it as far as the run narrows; the points are the end's and each track's far end."""
    from check_drc import point_depth_in_pad
    out = []
    held = lambda s: skip(s) or s.graphic or getattr(s, 'arc', 0) or _near(*_ends(s))                        # noqa: E731
    on_via = lambda p: any(math.hypot(p[0] - v.x, p[1] - v.y) < v.size / 2.0 for v in vias)                 # noqa: E731
    for s in segs:
        if held(s):
            continue
        for end, far in (_ends(s), _ends(s)[::-1]):
            if net.meeting(end, s.layer, s) or on_via(end):
                continue
            on = [(d, p) for p in pads if p.size_x and p.size_y and _on(p, s.layer)
                  and math.hypot(end[0] - p.global_x, end[1] - p.global_y) < p.size_x + p.size_y + s.width
                  for d in (point_depth_in_pad(*end, p),) if d >= -s.width / 2.0]
            if not on:
                continue
            # (an end on the run of another track is a branch of it: that track, not this end, is the pad's joint)
            if any(o is not s and o.layer == s.layer and _beside(end, o) for o in segs):
                continue
            pad = max(on, key=lambda t: t[0])[1]
            tracks, points = [s], [end, far]
            while len(tracks) < 60:
                p = points[-1]
                inside = point_depth_in_pad(*p, pad) > 1e-6
                run = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
                then = net.meeting(p, s.layer, tracks[-1])
                if len(then) != 1 or held(then[0]) or then[0] in tracks or on_via(p):
                    break
                if not inside and not _widens(net, then[0], p, run, held):
                    break
                a, b = _ends(then[0])
                tracks.append(then[0])
                points.append(b if _near(a, p) else a)
            out.append((pad, tracks, points))
    return out


def _widens(net, s, p, run, held) -> bool:
    """whether the run through `s`, entered at `p`, meets a wider track of the net within MAX_NECK"""
    for _ in range(60):
        a, b = _ends(s)
        p = b if _near(a, p) else a
        run += math.dist(a, b)
        then = net.meeting(p, s.layer, s)
        if run > MAX_NECK or len(then) != 1 or held(then[0]):
            return False
        if then[0].width > s.width + 1e-6:
            return True
        s = then[0]
    return False


def _ways(points, centre, before):
    """The ways to `centre` that replace the chain with these `points` (the end first): [(the points of the way, from outside in, the
    moved outer corner or None)]. `before`: the far end of the track behind the chain, which alone joins it there, or None."""
    o, last = points[-1], points[-2]
    out = []
    if math.dist(points[0], centre) <= ASIDE + 1e-6:
        out.append((points[::-1], None))        # (a neck alone: the way stays, only the width changes)
    if eight_ways.straight(o, centre):
        out.append(([o, centre], None))
    d = (last[0] - o[0], last[1] - o[1])
    n = math.hypot(*d)
    d = (d[0] / n, d[1] / n)
    if before is not None:
        u = (o[0] - before[0], o[1] - before[1])
        den = d[0] * u[1] - d[1] * u[0]
        if abs(den) > 1e-6 * math.hypot(*u) and eight_ways.straight((0.0, 0.0), d, 1e-6):
            # before + t * u stands on the line through the centre along d
            t = (d[0] * (centre[1] - before[1]) - d[1] * (centre[0] - before[0])) / den
            q = (round(before[0] + t * u[0], 6), round(before[1] + t * u[1], 6))
            if t > 0.05 and (centre[0] - q[0]) * d[0] + (centre[1] - q[1]) * d[1] > SAME and math.dist(q, o) < 0.25:
                out.append(([q, centre], q))
    # (no corner to slide: the last track ends abreast of the centre, rather than with a crumb of a jog to it)
    on = (centre[0] - o[0]) * d[0] + (centre[1] - o[1]) * d[1]
    q = (round(o[0] + on * d[0], 6), round(o[1] + on * d[1], 6))
    if on > SAME and math.dist(q, centre) < ABREAST and eight_ways.straight(o, last):
        out.append(([o, q], None))
    elbows = clean_ways(o, centre, before and (o[0] - before[0], o[1] - before[1]))
    first = lambda w: 0 if (w[1][0] - o[0]) * d[0] + (w[1][1] - o[1]) * d[1] > 0.9999 * math.dist(o, w[1]) else 1   # noqa: E731
    out += [(w, None) for w in sorted(elbows, key=lambda w: (first(w), len(w))) if all(math.dist(a, b) > 1e-6 for a, b in zip(w, w[1:]))]
    if not _near(points[0], centre):
        out += [(points[::-1] + w[1:], None) for w in clean_ways(points[0], centre) if len(w) <= 3]
    # (each way that bends inside the pad is out: the end stays aside of the centre, as deep in the pad as its line takes it)
    if on > SAME and not _near(q, centre, ABREAST) and not _near(q, points[0]) and eight_ways.straight(o, last):
        out.append(([o, q], None))
    return out


def _buried(legs, width, pad) -> bool:
    """whether a leg lies in the pad from end to end: the track before it is joined to the pad without it, so the end-of-run collapse
    (StrictRemovalModel, a quarter of the width in the pad) takes it out again and check_weird reports it"""
    from check_drc import point_depth_in_pad
    return any(point_depth_in_pad(*a, pad) >= width / 4.0 - 1e-6 and point_depth_in_pad(*b, pad) >= width / 4.0 - 1e-6 for a, b in legs)


def finish_ends(board, config, net_ids, skip=lambda s: False):
    """Take the ends of `net_ids`' tracks on `board` that stop on their own pads to the pads' centres (`skip`(track): not to be
    touched). Returns ([(track, [piece, ..])], ends finished, necks widened, [(net, pad, mm) an end was left off by]); a track may
    become no piece. `board`'s segments are changed to match. A net no better joined than before keeps its tracks."""
    from dataclasses import replace
    from check_connected import check_net_connectivity
    from check_drc import point_depth_in_pad
    from connectivity import COINCIDENCE_TOL
    from kicad_parser import is_immutable_copper
    from pcb_modification import (STRICT_REMOVAL_MAX_SEGS, StrictRemovalModel, _soft_joint_pairs,
                                  strict_removable_segments)
    from fix_kicad_drc_settings import connection_width_floor
    by_net = defaultdict(list)
    for s in board.segments:
        if s.net_id in net_ids:
            by_net[s.net_id].append(s)
    hold = lambda s: skip(s) or is_immutable_copper(s)                                                      # noqa: E731
    zoned = {z.net_id for z in getattr(board, 'zones', None) or ()}
    layers = getattr(getattr(board, 'board_info', None), 'copper_layers', None) or ['F.Cu', 'B.Cu']
    web = connection_width_floor(board, shipped=True)

    def removable(net_id, ss, vias, pads):
        model = StrictRemovalModel(net_id, ss, vias, pads, layers, web_floor=web)
        return [ss[i] for i in strict_removable_segments(model)]
    room, pairs, left = None, [], []
    ends = necks = 0

    for net_id in sorted(by_net):
        segs = by_net[net_id]
        vias = [v for v in board.vias if v.net_id == net_id]
        pads = board.pads_by_net.get(net_id, [])
        plans, used, net = [], set(), _Net(segs)
        for pad, tracks, points in pad_ends(net, segs, vias, pads, hold):
            centre = (pad.global_x, pad.global_y)
            off = math.dist(points[0], centre)
            behind = net.meeting(points[-1], tracks[0].layer, tracks[-1])
            wide = max([s.width for s in tracks] + ([behind[0].width] if len(behind) == 1 else []))
            depth = point_depth_in_pad(*centre, pad)
            narrow = min(s.width for s in tracks)
            width = max(narrow, min(wide, 2.0 * depth))
            jog = sum(point_depth_in_pad(*p, pad) > 1e-6 for p in points[1:]) > 0 and len(tracks) > 1
            neck = width > narrow + 1e-6 and sum(map(math.dist, points, points[1:])) <= MAX_NECK
            if 2.0 * depth < narrow - 1e-6 or (off <= ASIDE + 1e-6 and not neck):
                continue
            if any(id(s) in used for s in tracks):
                continue
            room = room or Room(board, config)
            layer = tracks[0].layer
            was = min(room(net_id, *_ends(s)[0], *_ends(s)[1], layer, s.width) for s in tracks)
            floor = min(0.0, was) - 1e-4
            others = [s for s in segs if all(s is not t for t in tracks)]
            stops = [at for s in tracks for _t, at in _joined_on(s, others, vias, [p for p in pads if p is not pad])]
            slides = (len(behind) == 1 and not hold(behind[0]) and not behind[0].graphic and not getattr(behind[0], 'arc', 0)
                      and id(behind[0]) not in used and not any(math.hypot(points[-1][0] - v.x, points[-1][1] - v.y) < v.size / 2 for v in vias))
            before = next((p for p in _ends(behind[0]) if not _near(p, points[-1])), None) if slides else None
            got = None
            for w in ([width, narrow] if width > narrow + 1e-6 else [narrow]):
                if w == narrow and off <= ASIDE + 1e-6:
                    break
                for way, moved in _ways(points, centre, before):
                    legs = [(p, q) for p, q in zip(way, way[1:]) if math.dist(p, q) > 1e-6]
                    if w == narrow and _near(way[-1], points[0]) and len(tracks) == 1:
                        got = ()                    # (it ends abreast of the centre already)
                        break
                    if _buried(legs, w, pad) and not _near(way[-1], points[0]):
                        continue
                    if any(math.dist(e, (v.x, v.y)) < v.size / 2.0 and math.dist(f, (v.x, v.y)) < v.size / 2.0
                           for e, f in legs for v in vias):
                        continue
                    if point_depth_in_pad(*way[-1], pad) < min(point_depth_in_pad(*points[0], pad), w / 4.0) - 1e-6:
                        continue
                    if any(_off(at, legs) > w / 2.0 for at in stops):
                        continue
                    if any(room(net_id, *p, *q, layer, w) < floor for p, q in legs):
                        continue
                    host = None
                    if moved is not None:
                        host = behind[0]
                        # (a corner on the run of a third track is a tap, and stays on the grid the route tapped it at: #1291)
                        if any(_beside(moved, s) for s in others if s is not host and s.layer == layer):
                            continue
                        # (nor into a via or another pad, where what is left of the track before would be removable)
                        if any(math.dist(moved, (v.x, v.y)) < v.size / 2.0 + 0.05 for v in vias) or any(
                                p is not pad and _on(p, layer) and point_depth_in_pad(*moved, p) > -0.05 for p in pads):
                            continue
                        if room(net_id, *before, *moved, layer, host.width) < floor or any(
                                _off(at, [(before, moved)]) > host.width / 2.0
                                for _t, at in _joined_on(host, [s for s in others if s is not host], vias, pads)):
                            continue
                    got = (w, legs, host, moved)
                    break
                if got is not None:
                    break
            if got == ():
                continue
            if got is None:
                if off > ASIDE + 1e-6:
                    left.append((net_id, pad, off))
                continue
            w, legs, host, moved = got
            blank = dict(uuid='', start_x_str='', start_y_str='', end_x_str='', end_y_str='')
            new = [replace(tracks[-1], start_x=p[0], start_y=p[1], end_x=q[0], end_y=q[1], width=w, **blank) for p, q in legs]
            plan = [(tracks[-1], new)] + [(s, []) for s in tracks[:-1]]
            if host is not None:
                plan.append((host, [replace(host, start_x=before[0], start_y=before[1], end_x=moved[0], end_y=moved[1], **blank)]))
            used.update(id(s) for s, _ in plan)
            plans.append((plan, off > ASIDE + 1e-6 or jog, w > narrow + 1e-6))
        if not plans:
            continue

        def joints(ss):
            r = check_net_connectivity(net_id, ss, vias, pads, [])
            return (len(r.get('disconnected_pads') or ()), r.get('num_components') or 1,
                    len(_soft_joint_pairs(ss, vias, pads, COINCIDENCE_TOL)))

        def applied(ss, chosen):
            new = {id(h): ps for plan, _e, _n in chosen for h, ps in plan}
            return [p for s in ss for p in new.get(id(s), [s])]

        def sound(chosen, base):
            """the plans of `chosen` that leave the net joined as it was: all at once, or by halves"""
            if not chosen:
                return []
            if all(x <= y for x, y in zip(joints(applied(segs, base + chosen)), was_joined)):
                return base + chosen
            if len(chosen) == 1:
                return base
            half = len(chosen) // 2
            return sound(chosen[half:], sound(chosen[:half], base) or base) or base
        was_joined = joints(segs)
        kept = sound(plans, [])
        # what the end-of-run collapse would take out again is not laid: check_weird grades the board by the same model
        if kept and net_id not in zoned and len(segs) <= STRICT_REMOVAL_MAX_SEGS:
            found = removable(net_id, segs, vias, pads)
            while kept:
                new = [s for s in removable(net_id, applied(segs, kept), vias, pads) if all(s is not o for o in found)]
                if not new:
                    break
                at = [p for s in new for p in _ends(s)]
                kept = [c for c in kept if not any(_near(p, q) for _h, ps in c[0] for s in ps for p in _ends(s) for q in at)] \
                    if any(_near(p, q) for c in kept for _h, ps in c[0] for s in ps for p in _ends(s) for q in at) else []
                kept = sound(kept, [])
        if not kept:
            continue
        gone = {id(h) for plan, _e, _n in kept for h, _ps in plan}
        board.segments = [s for s in board.segments if id(s) not in gone] + [p for plan, _e, _n in kept for _h, ps in plan for p in ps]
        board._foreign_seg_arr_cache = None
        for plan, e, n in kept:
            pairs += plan
            ends += e
            necks += n
    return pairs, ends, necks, left


def _off(p, legs) -> float:
    from geometry_utils import point_to_segment_distance
    return min(point_to_segment_distance(*p, *a, *b) for a, b in legs)
