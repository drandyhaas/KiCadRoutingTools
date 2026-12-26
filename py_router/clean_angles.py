"""clean_angles.py -- EVERY TRACK A RUN SHIPS RUNS AT 0, 45 OR 90 DEGREES.

The router's search turns by 45 degrees on its grid. The passes after it work off the grid, and a point of theirs drew its track
with it: an end slid a few microns off a graze turns its whole leg, a track whose via goes is drawn to the via that stays, a joint
is closed by the line from a via to the middle of a pad. Such a line was clear where it was laid. Nobody had looked for a way.

  clean_ways       the ways between two points in the eight directions (eight_ways), the one of the fewest corners first
  clean_way        the first of them that fits what stands there
  clean_way_into   ...into a pad's copper, by the nearest side
  Room             the room a track has beside other nets' copper as it is drawn, holes and the board's edge, by the run's rules
  turn_odd_tracks  the tracks a run laid at any other angle, each given such a way
  contacts         what of another net a track lies on

A line no longer than a grid step is let be: it is the last bit from the grid to a point off it. A way is one of the two elbows, or
a step aside anywhere along the line. The pass is for what is left at the end of a run and says what it was given: a source that
feeds it long lines is to be mended itself. A line that lies on another net's copper is a short whatever its angle: it is not
turned, which would hide where it came from, but left and named."""
import math
from collections import defaultdict

import eight_ways

ASIDE = 5e-3        # (mm: what rounding leaves: an end this near to where one of the eight directions leads stands there)
STEPS = (0.5, 0.25, 0.75, 0.1, 0.9)     # (how far along the line the step aside is made)


def aside(x1, y1, x2, y2) -> float:
    """how far (mm) a track's end stands beside the nearest of the eight directions"""
    dx, dy = abs(x2 - x1), abs(y2 - y1)
    return min(dx, dy, abs(dx - dy) / math.sqrt(2.0))


def is_clean(x1, y1, x2, y2, step: float) -> bool:
    """whether a track runs in one of the eight directions, or is no longer than `step`"""
    return math.hypot(x2 - x1, y2 - y1) <= step + 1e-9 or eight_ways.straight((x1, y1), (x2, y2), ASIDE)


def _turn(u, v) -> float:
    """what a corner from direction u to v counts: none, 45 degrees, 90, and back on itself"""
    if u is None or v is None:
        return 0.0
    c = (u[0] * v[0] + u[1] * v[1]) / (math.hypot(*u) * math.hypot(*v))
    return 0.0 if c > 0.9999 else 1.0 if c > 0.7 else 1.5 if c > -1e-6 else 4.0


def clean_ways(a, b, before=None, after=None, beside=ASIDE):
    """The ways [[point, ..], ..] from `a` to `b` in the eight directions, by their corners: the two elbows, and those with one step
    aside (the shorter leg of an elbow in the midst of the longer, or half of it at either end). `before` and `after`: the
    directions of the tracks that arrive at `a` and leave `b`, whose corners count too. An end `beside` one of the directions
    by no more than this is on it, and by no more than eight_ways.HAIR in any case: nearer than that there is no way but the line."""
    if eight_ways.straight(a, b, max(beside, eight_ways.HAIR)):
        return [[a, b]]
    ways = eight_ways.ways(a, b)
    for _a, t, _b in list(ways):
        u, v = (t[0] - a[0], t[1] - a[1]), (b[0] - t[0], b[1] - t[1])
        ways += [[a, (a[0] + u[0] * f, a[1] + u[1] * f), (a[0] + u[0] * f + v[0], a[1] + u[1] * f + v[1]), b] for f in STEPS]
    ways = [[a, *((round(x, 6), round(y, 6)) for x, y in w[1:-1]), b] for w in ways]

    def corners(w):
        legs = [(q[0] - p[0], q[1] - p[1]) for p, q in zip(w, w[1:])]
        return sum(_turn(u, v) for u, v in zip([before, *legs], [*legs, after]))
    return sorted(ways, key=corners)


def clean_way(a, b, fits, step: float, before=None, after=None):
    """The pieces [(p, q), ..] of the first way from `a` to `b` whose every piece `fits`(x1, y1, x2, y2), or None: where none does
    there is no way, never a line at another angle, however clear. A line short or near enough to one of the directions to be let
    be is asked first, and the ways exactly along them after it: two track ends 54 um apart, the one 2 um beside the other, had
    a third track at the very clearance beside them, and the line from end to end stood 1 um too near it."""
    a, b = tuple(a), tuple(b)
    for pts in ([[a, b]] if is_clean(*a, *b, step) else []) + clean_ways(a, b, before, after, beside=eight_ways.HAIR):
        if all(fits(*p, *q) for p, q in zip(pts, pts[1:])):
            return list(zip(pts, pts[1:]))
    return None


def clean_way_into(x: float, y: float, pad, width: float, goal, fits, step: float):
    """...from (x, y) into `pad`'s copper: straight in along the shortest of the eight directions that takes its end `width`/2 past
    the pad's edge, so that all of its width lands on the pad, else to `goal`, a point of the pad. A long pad is entered where it is
    near, not run along to its middle."""
    from check_drc import pad_corner_radius, point_to_rect_distance
    from routing_utils import _to_pad_frame
    ends = []
    hx, hy = pad.size_x / 2.0 - width / 2.0, pad.size_y / 2.0 - width / 2.0
    if not getattr(pad, 'polygons', None) and min(hx, hy) >= -1e-9:
        hx, hy = max(hx, 0.0), max(hy, 0.0)
        r = max(0.0, min(pad_corner_radius(pad) - width / 2.0, hx, hy))
        lx, ly = _to_pad_frame(x, y, pad)
        ax, ay = _to_pad_frame(x + 1.0, y, pad)
        c, s = ax - lx, ay - ly                 # (the board's x axis in the pad's frame)
        reach = math.hypot(lx, ly) + 0.01
        n = int(math.ceil(reach / 0.01))
        for k in range(8):
            ux, uy = (round(v, 9) for v in (math.cos(k * math.pi / 4.0), math.sin(k * math.pi / 4.0)))
            px, py = ux * c - uy * s, ux * s + uy * c
            t = next((i * reach / n for i in range(1, n + 1) if point_to_rect_distance(
                lx + i * reach / n * px, ly + i * reach / n * py, 0.0, 0.0, hx, hy, r) <= 1e-6), None)
            if t is not None:
                ends.append((t, (round(x + t * ux, 6), round(y + t * uy, 6))))
    for _t, end in sorted(ends):
        if fits(x, y, *end):
            return [((x, y), end)]
    return clean_way((x, y), goal, fits, step)


class Room:
    """The room (mm) a track of a net has: how much farther its line stands off other nets' tracks, vias and pads, off holes and
    off the board's edge than it must, by the rules the run lays copper by (a net's class, the board's own rules, a pad's own
    clearance), the least of them; below 0 it is short. -1 in a keep-out, off the board and in filled copper art."""

    def __init__(self, board, config):
        from check_drc import FilledCopperGate, board_edge_geometry, copper_keepout_gate, npth_slot_capsules
        from kicad_parser import pad_drill_capsule
        from obstacle_map import resolve_hole_clearance
        from routing_defaults import NPTH_TO_TRACK_CLEARANCE
        self.board, self.config = board, config
        self.classes = getattr(config, 'net_clearances', None) or None
        self.hole = max(config.clearance, NPTH_TO_TRACK_CLEARANCE, resolve_hole_clearance(board, config))
        self.edge = max(config.clearance, getattr(config, 'board_edge_clearance', 0.0) or 0.0)
        self.rings, self.outer, self.cutouts = board_edge_geometry(board.board_info)
        self.slots = npth_slot_capsules(board)
        # (the pads' holes, where a rule of the board says how far copper stands off a hole; a via's is read with the vias)
        self.rules = getattr(config, 'hole_rules', None)
        self.holes = [(p, *pad_drill_capsule(p)) for f in board.footprints.values() for p in f.pads if p.drill] if self.rules is not None else []
        self.keepouts, self.art = copper_keepout_gate(board), FilledCopperGate(board)

    def __call__(self, net_id, x1, y1, x2, y2, layer, width) -> float:
        from check_drc import _point_on_board, _segment_to_rings_distance, segment_to_npth_slots_distance
        from geometry_utils import segment_to_segment_distance
        from kicad_parser import Segment
        from pcb_modification import _own_net_npth_hole_dist
        from sense_branch import terminal_sense_dist
        from single_ended_routing import (_seg_foreign_hole_dist, _seg_foreign_pad_dist, _seg_foreign_seg_dist,
                                          _seg_foreign_via_dist)
        b, c, line, half = self.board, self.config, (x1, y1, x2, y2), width / 2.0
        own = max(c.clearance, (self.classes or {}).get(net_id, c.clearance))
        if self.keepouts is not None and self.keepouts([Segment(*line, width=width, layer=layer, net_id=net_id)]):
            return -1.0
        if self.art and self.art.segment_hit(*line, width, layer, net_id, own) is not None:
            return -1.0
        if self.rings and not (_point_on_board(x1, y1, self.outer, self.cutouts) and _point_on_board(x2, y2, self.outer, self.cutouts)):
            return -1.0
        rules = dict(net_clearances=self.classes, base_clearance=own, config=c)
        copper = min(_seg_foreign_via_dist(b, net_id, *line, layer, **rules),
                     _seg_foreign_pad_dist(b, net_id, *line, layer, need=own + half, **rules),
                     _seg_foreign_seg_dist(b, net_id, *line, layer, need=own + half, exact=True, **rules),
                     terminal_sense_dist(b, net_id, *line, layer, half)) - own
        hole = min(_seg_foreign_hole_dist(b, net_id, *line, base_clearance=self.hole), _own_net_npth_hole_dist(b, net_id, *line)) - self.hole
        edge = segment_to_npth_slots_distance(self.slots, *line)
        if self.rings:
            edge = min(edge, _segment_to_rings_distance(*line, self.rings))
        elif b.board_info.board_bounds:
            bx0, by0, bx1, by1 = b.board_info.board_bounds
            edge = min(edge, *(min(x - bx0, bx1 - x, y - by0, by1 - y) for x, y in ((x1, y1), (x2, y2))))
        ruled = [segment_to_segment_distance(*line, *p, *q) - r - far for pad, p, q, r in self.holes if pad.net_id != net_id
                 for far in (self.rules.pad_value(pad, layer),) if far is not None]
        return min(copper, hole, edge - self.edge, *ruled) - half


def contacts(board, s) -> list:
    """What of other nets the track `s` lies on, copper on copper: ['pad C34.2 of +3V3', 'a track of ..', 'a via of ..'], [] where
    it lies on none. A pad that a footprint ties to the track's net is no other's, nor is copper drawn without a net."""
    from check_drc import segment_to_pad_copper_distance
    from geometry_utils import point_to_segment_distance, segment_to_segment_distance, via_on_layer
    from kicad_parser import pad_is_plated_through
    line, half = (s.start_x, s.start_y, s.end_x, s.end_y), s.width / 2.0 - 1e-6
    named = lambda n: board.nets[n].name or 'no net' if n in board.nets else 'no net'                       # noqa: E731
    tied = board.net_tie_exempt_pad_ids(s.net_id)
    out = [f'pad {p.component_ref}.{p.pad_number} of {named(net_id)}' for net_id, pads in board.pads_by_net.items()
           if net_id != s.net_id for p in pads if p.pad_type != 'np_thru_hole' and id(p) not in tied
           and (s.layer in p.layers or '*.Cu' in p.layers or pad_is_plated_through(p)) and segment_to_pad_copper_distance(*line, p) < half]
    out += [f'a track of {named(o.net_id)}' for o in board.segments if o.net_id != s.net_id and o.layer == s.layer and not o.graphic
            and segment_to_segment_distance(*line, o.start_x, o.start_y, o.end_x, o.end_y) < half + o.width / 2.0]
    out += [f'a via of {named(v.net_id)}' for v in board.vias if v.net_id != s.net_id and via_on_layer(v, s.layer)
            and point_to_segment_distance(v.x, v.y, *line) < half + v.size / 2.0]
    return sorted(set(out))


def _joined_on(s, others, vias, pads):
    """The points of the track `s` between its ends where copper of its net joins it: [(how far along, 0 to 1, the point)]"""
    from kicad_parser import pad_is_plated_through
    ax, ay, dx, dy = s.start_x, s.start_y, s.end_x - s.start_x, s.end_y - s.start_y
    l2 = dx * dx + dy * dy
    pts = [q for o in others if o.layer == s.layer for q in ((o.start_x, o.start_y), (o.end_x, o.end_y))]
    pts += [(v.x, v.y) for v in vias]
    pts += [(p.global_x, p.global_y) for p in pads if s.layer in p.layers or '*.Cu' in p.layers or pad_is_plated_through(p)]
    out = {}
    for x, y in pts:
        t = ((x - ax) * dx + (y - ay) * dy) / l2
        fx, fy = ax + t * dx, ay + t * dy
        if min(t, 1.0 - t) * math.sqrt(l2) > ASIDE and math.hypot(x - fx, y - fy) <= s.width / 2.0:
            at = (x, y) if math.hypot(x - fx, y - fy) <= 1e-3 else (round(fx, 6), round(fy, 6))
            out.setdefault(at, t)
    return sorted((t, at) for at, t in out.items())


def turn_odd_tracks(board, config, net_ids, step: float, skip=lambda s: False):
    """The tracks of `net_ids` on `board` that run at no multiple of 45 degrees, longer than `step` (`skip`(track): not to be
    touched), each with the pieces of a clean way between its two ends: ([(track, [piece, ..])], [the tracks left]). A point
    where other copper of the net joins the track stays where it is. Every way stands clear of what is on the board with the ways
    before it laid, or, beside something its track was short of, no nearer to it; a track that lies on another net's copper
    (`contacts`) is left; a net no better joined than before keeps its tracks. `board`'s segments are changed to match."""
    from dataclasses import replace
    from check_connected import check_net_connectivity
    from connectivity import COINCIDENCE_TOL
    from kicad_parser import is_immutable_copper
    from pcb_modification import _soft_joint_pairs
    by_net = defaultdict(list)
    for s in board.segments:
        if s.net_id in net_ids:
            by_net[s.net_id].append(s)
    odd = {n: [s for s in segs if not is_clean(s.start_x, s.start_y, s.end_x, s.end_y, step) and not s.graphic
               and not getattr(s, 'arc', 0) and not is_immutable_copper(s) and not skip(s)] for n, segs in by_net.items()}
    odd = {n: segs for n, segs in odd.items() if segs}
    if not odd:
        return [], []
    room = Room(board, config)
    turned, left = [], []

    def lay(old, new):
        gone = {id(s) for s in old}
        board.segments = [s for s in board.segments if id(s) not in gone] + new
        board._foreign_seg_arr_cache = None

    for net_id in sorted(odd):
        vias = [v for v in board.vias if v.net_id == net_id]
        pads = board.pads_by_net.get(net_id, [])

        def joints(segs):
            r = check_net_connectivity(net_id, segs, vias, pads, [])
            return (len(r.get('disconnected_pads') or ()), r.get('num_components') or 1,
                    len(_soft_joint_pairs(segs, vias, pads, COINCIDENCE_TOL)))
        segs, was = list(by_net[net_id]), None
        for s in sorted(odd[net_id], key=lambda s: (s.layer, s.start_x, s.start_y, s.end_x, s.end_y)):
            others = [o for o in segs if o is not s]
            a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
            stops = [a, *(at for _t, at in _joined_on(s, others, vias, pads)), b]

            def beyond(p):
                """the direction of the one track that joins `s` at its end p, out of it"""
                q = [(o.end_x - p[0], o.end_y - p[1]) if math.hypot(o.start_x - p[0], o.start_y - p[1]) <= 1e-3 else
                     (o.start_x - p[0], o.start_y - p[1]) for o in others if o.layer == s.layer and min(
                         math.hypot(o.start_x - p[0], o.start_y - p[1]), math.hypot(o.end_x - p[0], o.end_y - p[1])) <= 1e-3]
                return q[0] if len(q) == 1 and math.hypot(*q[0]) > 1e-3 else None
            into, out = beyond(a), beyond(b)
            into = into and (-into[0], -into[1])
            short = room(net_id, *a, *b, s.layer, s.width)
            if short < 0.0 and contacts(board, s):
                left.append(s)
                continue
            floor = min(0.0, short) - 1e-4
            fits = lambda *line: room(net_id, *line, s.layer, s.width) >= floor                             # noqa: E731
            way = []
            for i, (p, q) in enumerate(zip(stops, stops[1:])):
                got = clean_way(p, q, fits, step, into if i == 0 else None, out if i == len(stops) - 2 else None)
                if got is None:
                    way = None
                    break
                way += got
            if way:
                new = [replace(s, start_x=p[0], start_y=p[1], end_x=q[0], end_y=q[1], uuid='',
                               start_x_str='', start_y_str='', end_x_str='', end_y_str='') for p, q in way]
                was = was or joints(segs)
                if all(x <= y for x, y in zip(joints(others + new), was)):
                    segs = others + new
                    lay([s], new)
                    turned.append((s, new))
                    continue
            left.append(s)
    return turned, left
