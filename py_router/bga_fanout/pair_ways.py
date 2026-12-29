"""The ways out of a ball array for its differential pairs, laid before any other net's.

The two tracks of a pair are to run as one from the array on, so they leave it on one layer, side by side and in the order
in which their far ends stand. The gap between two rows of balls mostly holds one track with its clearances, not two: on the
balls' own layer each track takes the gap on its own side of the row, and the two meet past the last ball ahead of them, a few
millimetres on and with no via at all. Below, vias stand in place of the balls and the same holds with their size.

A way is priced as what it costs in the end: its vias (a pair that leaves on a layer its far pads are not on needs two more
there, one that has to pass another on its way as many to change its layer and as many to come back to pads there, and an
outer ball shut in between its two tracks two), its length out and on to its far end, what it takes of the array's own room,
and two tracks that arrive in the wrong order; the cheapest one that is clear is laid. No pair leaves on the far side of the
array, or with another's way out between its two tracks: they close in front of it on its layer. The pairs whose far ends
stand on the balls' layer choose first there, those with the shortest way out before the deeper ones; one that finds no way
left goes before the pairs beside it, which move over. The other nets then find their ways round them.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from bga_fanout.collision import check_segment_collision
from bga_fanout.types import BGAGrid, DiffPairPads, FanoutRoute, create_track

#: (mm) What a via costs, as the router prices it (routing_defaults.VIA_COST)
VIA_MM = 7.5
#: What a mm inside the array costs for one outside: no other net can go there
ROOM = 3.0
#: What a mm on an inner layer costs for one on an outer layer, where signals belong
INNER = 1.1
#: (mm) How finely the place is looked for where two tracks turn towards each other
STEP = 0.05
#: How many pairs beside one that has no way left are laid again after it
BESIDE = 3

#: The sides an array is left on: (x, y) -> (how far out, how far across), and back
SIDES = {'right': (lambda x, y: (x, y), lambda u, v: (u, v)), 'left': (lambda x, y: (-x, y), lambda u, v: (-u, v)),
         'down': (lambda x, y: (y, x), lambda u, v: (v, u)), 'up': (lambda x, y: (-y, x), lambda u, v: (v, -u))}


def octile(a, b) -> float:
    """mm between two points at 0, 45 and 90 degrees"""
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)


def middle(a, b) -> Tuple[float, float]:
    return (a[0] + b[0]) / 2, (a[1] + b[1]) / 2


def far_ends(pair: DiffPairPads, footprint, pcb_data) -> Optional[Tuple]:
    """(where the pair's nearest pads beyond the array stand: P's and N's; the layers of each, None: all of them) or None if
    it has none. The two on one part, if there is a part with both."""
    from kicad_parser import pad_is_plated_through
    beyond = [[p for p in pcb_data.pads_by_net.get(b.net_id, ()) if p.component_ref != footprint.reference]
              for b in (pair.p_pad, pair.n_pad)]
    if not all(beyond):
        return None
    at = middle((pair.p_pad.global_x, pair.p_pad.global_y), (pair.n_pad.global_x, pair.n_pad.global_y))
    where = lambda p: (p.global_x, p.global_y)                                                              # noqa: E731
    a, b = min(((a, b) for a in beyond[0] for b in beyond[1]),
               key=lambda t: (t[0].component_ref != t[1].component_ref, round(math.dist(at, middle(where(t[0]), where(t[1]))), 4),
                              t[0].component_ref, t[0].pad_number, t[1].pad_number))
    on = [None if pad_is_plated_through(p) else {l for l in p.layers if l.endswith('.Cu')} for p in (a, b)]
    return where(a), where(b), on


class Room:
    """The room of one array for tracks of one width, and what is laid in it. NETS: the pairs'; OTHERS: those this fan-out
    leads out besides"""

    def __init__(self, footprint, pcb_data, grid: BGAGrid, layers: Sequence[str], costs: Dict[str, float], config, gap: float,
                 exit_margin: float, nets, others, step: float = 0.0):
        from bga_fanout.geometry import clamp_via_to_pad
        from bga_fanout.grid import is_edge_pad
        from bga_fanout.reroute import OwnBalls, PadFreeMap
        from fab_tiers import escalation_rungs
        from obstacle_map import build_base_obstacle_map
        self.part, self.pcb, self.grid, self.layers, self.costs, self.config = footprint, pcb_data, grid, list(layers), costs, config
        self.width, self.gap, self.margin, self.step = config.track_width, gap, exit_margin, step
        self.top = self.layers[0]
        stack = pcb_data.board_info.copper_layers or self.layers
        self.outer = {stack[0], stack[-1]}
        self.drilled = any((p.drill or 0) > 0 for p in footprint.pads)
        self.balls = OwnBalls(footprint, config, config.track_width)
        self.map = PadFreeMap(build_base_obstacle_map(pcb_data, config, nets_to_route=list(nets), extra_clearance=config.track_width / 2,
                                                      net_clearances=config.net_clearances, stamp_pads=False),
                              pcb_data, set(nets), config)
        # (every ball that goes anywhere has a via to come below; on the balls' own layer, where it may stand out over a small
        # ball, all but the outer ones that are led out straight there: a plane's ball gets its via at the rim as well)
        floors = escalation_rungs(len(pcb_data.board_info.copper_layers or []) or 4)
        self.vias = [(p.global_x, p.global_y, p.net_id, clamp_via_to_pad(config.via_size, config.via_drill, p, floors)[0] / 2,
                      is_edge_pad(p.global_x, p.global_y, grid)[0] and p.net_id in {*nets, *others})
                     for p in footprint.pads if p.net_id and len(pcb_data.pads_by_net.get(p.net_id, ())) > 1]
        self.others = others
        self.at = np.array([(x, y) for x, y, *_ in self.vias], dtype=float).reshape(-1, 2).T
        self.reach = self.width + config.max_pair_clearance() + 1e-6              # (farther off no two tracks of two nets are too near)
        self.laid: Dict[str, List[Tuple]] = {l: [] for l in self.layers}          # [(from, to, net, the box round it: x from, to, y from, to)]
        self.rim: Dict[str, List[Tuple]] = {s: [] for s in SIDES}                 # the straight ways out of the outer balls on a side: [(where across it, that piece, may the ball leave elsewhere?)]
        self.bound: Dict[str, List[Tuple]] = {l: [] for l in self.layers}         # [(a pair's balls, where it leaves the array, its far end)]

    def spacing(self, nets, layer) -> float:
        """mm from the middle of P's track to that of N's on LAYER, as the pair step builds them: at the call's gap, at the
        clearance the two are graded at where that is more, and inside the window of the board's diff_pair_gap rules (#865)"""
        rules, least = getattr(self.config, 'rules', None), self.config.pair_clearance(*nets, layer, kind='track')
        if rules is None:
            return self.width + max(self.gap, least)
        its = [rules.item_for_net(n, 'track', layer) for n in nets]
        own, c = rules.pair_gap_clearance(*its, layer), rules.resolve('diff_pair_gap', *its, layer)
        if own:                             # (a class whose pairs stand nearer than its clearance: KiCad grades them at that, #1542)
            least = min(least, own[0])
        gap = max(self.gap, least)
        if c.max is not None:
            gap = min(gap, max(c.max, least))
        if c.min_rule is not None:
            gap = max(gap, c.min)
        return self.width + gap

    def lay(self, layer, way, net):
        self.laid[layer] += [(a, b, net, (min(a[0], b[0]), max(a[0], b[0]), min(a[1], b[1]), max(a[1], b[1]))) for a, b in zip(way, way[1:])]

    def clear(self, layer, way, net, mate, but=()) -> bool:
        """May a track of NET, whose partner is MATE, go this way on LAYER? BUT: the outer balls' ways there that would go, each of
        which then has a via to come as well"""
        from geometry_utils import point_to_segment_distance
        pieces, down = list(zip(way, way[1:])), {a for a, *_ in but}
        x0, x1, y0, y1 = (f(q[k] for q in way) + s * self.reach for k in (0, 1) for f, s in ((min, -1), (max, 1)))
        for piece in self.laid[layer]:
            a, b, other, (u0, u1, v0, v1) = piece
            if u1 < x0 or u0 > x1 or v1 < y0 or v0 > y1 or other in (net, mate) or piece in but:
                continue
            apart = self.width + self.config.pair_clearance(net, other, layer)
            if any(check_segment_collision(p, q, a, b, apart) for p, q in pieces):
                return False
        if (layer == self.top or self.drilled) and not self.balls.clear([{'start': p, 'end': q} for p, q in pieces], layer, net):
            return False
        for p, q in () if self.drilled else pieces:
            x0, x1, y0, y1 = min(p[0], q[0]) - 1, max(p[0], q[0]) + 1, min(p[1], q[1]) - 1, max(p[1], q[1]) + 1
            near = np.flatnonzero((self.at[0] > x0) & (self.at[0] < x1) & (self.at[1] > y0) & (self.at[1] < y1))
            if any(n != net and not (outer and layer == self.top and (x, y) not in down) and point_to_segment_distance(x, y, *p, *q)
                   < r + self.width / 2 + self.config.pair_clearance(net, n, layer, kind='layer') - 1e-6 for x, y, n, r, outer in (self.vias[k] for k in near)):
                return False
        return all(self.map.line_clear(*p, *q, layer, self.config) for p, q in pieces)

    def lanes(self, v, rows) -> List[float]:
        """Where across the way out a track from a ball at V may run: along its own row, or in the gap to either side"""
        gaps = [(a + b) / 2 for a, b in zip(rows, rows[1:])]
        pitch = min((b - a for a, b in zip(rows, rows[1:])), default=0.0)
        return [v] + [g for g in gaps if abs(g - v) < pitch]

    def ways(self, pair: DiffPairPads, side: str, spacing: float):
        """[(the lanes of P and of N, the two balls)] out on SIDE, a gap each or both in one, at least SPACING apart"""
        rows, to = self.grid.rows if side in ('left', 'right') else self.grid.cols, SIDES[side][0]
        balls = [to(p.global_x, p.global_y) for p in (pair.p_pad, pair.n_pad)]
        p, n = (self.lanes(v, rows) for _u, v in balls)
        half = spacing / 2
        both = [(a, b) for a in p for b in n if abs(a - b) > spacing - 1e-6]
        both += [(g + s * half, g - s * half) for g in p[1:] if g in n[1:] for s in (1, -1)]
        return [(lanes, balls) for lanes in both]

    def drawn(self, side, lanes, balls, turn, spacing):
        """[way] of P and of N: each at 45 degrees into its lane, along it to TURN and there together, side by side past the array. The
        middle between their ends stands on the router's grid (`step`), where the pair step sets out: off it, it had to shift both
        lines at one height, and there they stand nearer than their gap. Where both have to shift one way here, the one on that side
        goes first and the other follows by as much as keeps the two pieces at 45 degrees at the gap"""
        g, (to, back), step = self.grid, SIDES[side], self.step
        edge = max(to(g.min_x, g.min_y)[0], to(g.max_x, g.max_y)[0])
        mid, sign = sum(lanes) / 2, 1 if lanes[0] > lanes[1] else -1
        if step:
            mid = round(mid / step) * step
        last = [mid + s * spacing / 2 for s in (sign, -sign)]
        aside = [b - a for a, b in zip(lanes, last)]
        turns = [turn, turn]
        if aside[0] * aside[1] > 0:
            first = 0 if (lanes[0] > lanes[1]) == (aside[0] > 0) else 1
            turns[1 - first] += spacing * math.tan(math.pi / 8)
        joined = [t + abs(d) for t, d in zip(turns, aside)]
        far = max(edge + self.margin, max(joined) + spacing)
        if step:
            far = math.ceil(far / step - 1e-6) * step
        out = []
        for (u, v), lane, at, turn_, end in zip(balls, lanes, last, turns, joined):
            way = [(u, v)]
            for q in ((u + abs(lane - v), lane), (turn_, lane), (end, at), (far, at)):
                if math.dist(q, way[-1]) > 1e-6:
                    way.append(q)
            out.append([back(*q) for q in way])
        return out

    def crossed(self, layer, way) -> int:
        """How many pairs laid on LAYER one that goes WAY there (from its balls, out, straight to its far end) has to cross: those it
        meets once. One it meets twice, at the way out and beyond, it goes round."""
        def side(a, b, c):
            return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 0

        def meet(a, b, c, d):
            return side(a, b, c) != side(a, b, d) and side(c, d, a) != side(c, d, b)
        return sum(sum(meet(*p, *q) for p in zip(way, way[1:]) for q in zip(other, other[1:])) % 2 for other in self.bound[layer])

    def gaps_for(self, side, lanes, balls, nets) -> bool:
        """Is there a gap for each inner ball that is shut in between the two LANES on the way out, where no via stands in a ball?"""
        g, to = self.grid, SIDES[side][0]
        across, along = (g.rows, g.cols) if side in ('left', 'right') else (g.cols, g.rows)
        first, low, high = min(u for u, _v in balls), min(lanes) + 1e-6, max(lanes) - 1e-6
        shut = sum(not outer and n not in nets and u > first + 1e-6 and low < v < high
                   for (u, v), n, outer in ((to(x, y), n, outer) for x, y, n, _r, outer in self.vias))
        return shut <= sum(low < (a + b) / 2 < high for a, b in zip(across, across[1:])) * sum(
            to(*((c, 0.0) if along is g.cols else (0.0, c)))[0] > first + 1e-6 for c in along)

    def best(self, pair: DiffPairPads, far, layers, down=True):
        """(layer, [way of P, way of N], the outer balls' ways that go, its price) of the cheapest clear way out on one of LAYERS, or None.
        DOWN: a ball shut in between the two tracks can leave on another layer from where it is"""
        from geometry_utils import segment_to_segment_distance
        nets = pair.p_pad.net_id, pair.n_pad.net_id
        spacing = {l: self.spacing(nets, l) for l in layers}
        at_p, at_n, on = far
        start = middle((pair.p_pad.global_x, pair.p_pad.global_y), (pair.n_pad.global_x, pair.n_pad.global_y))
        goal, across, plans = middle(at_p, at_n), (at_p[0] - at_n[0], at_p[1] - at_n[1]), []
        for side, (to, back) in SIDES.items():
            g, ahead = self.grid, back(1.0, 0.0)
            low, edge = sorted((to(g.min_x, g.min_y)[0], to(g.max_x, g.max_y)[0]))
            if to(*start)[0] < (low + edge) / 2 - 1e-6:
                continue
            for apart, lanes, balls in ((mm, *w) for mm in sorted(set(spacing.values())) for w in self.ways(pair, side, mm)):
                starts = [u + abs(lane - v) for (u, v), lane in zip(balls, lanes)]
                if max(starts) > edge + self.margin:
                    continue
                p, n = (w[-1] for w in self.drawn(side, lanes, balls, max(starts), apart))
                here, on_to = middle(p, n), (goal[0] - middle(p, n)[0], goal[1] - middle(p, n)[1])
                # (P on the same side of N where they arrive as where they set out, seen by one who goes along)
                turned = ((ahead[0] * (p[1] - n[1]) - ahead[1] * (p[0] - n[0]))
                          * (on_to[0] * across[1] - on_to[1] * across[0])) < 0
                inside = max(edge - u for u, _v in balls) + abs(lanes[0] - lanes[1]) / 2
                between = [(piece, free) for v, piece, free in self.rim[side] if min(lanes) < v < max(lanes)]
                if not down and not self.gaps_for(side, lanes, balls, nets):
                    continue
                for layer in (l for l in layers if spacing[l] == apart):
                    if any(to(*out)[0] > to(*start)[0] and min(lanes) < to(*out)[1] < max(lanes) for _balls, out, _far in self.bound[layer]):
                        continue                                                  # (the two would close in front of a pair laid there)
                    shut = between if layer == self.top else []
                    if shut and not (down and all(free for _piece, free in shut)):
                        continue
                    vias = 2 * len(shut) + 2 * (layer != self.top and not self.drilled) + sum(l is not None and layer not in l for l in on)
                    crossed = self.crossed(layer, (start, here, goal))
                    vias += crossed * (4 if any(l is not None and layer in l for l in on) else 2)
                    rate = self.costs.get(layer, 1.0) * (1.0 if layer in self.outer else INNER)
                    plans.append((round((vias + turned) * VIA_MM + ROOM * inside + rate * octile(here, goal), 4), crossed,
                                  self.layers.index(layer), len(plans), side, lanes, balls, max(starts), edge + self.margin, [p for p, _free in shut]))
        for cost, _crossed, li, _k, side, lanes, balls, turn, end, shut in sorted(plans, key=lambda t: t[:4]):
            while turn <= end:
                ways = self.drawn(side, lanes, balls, turn, spacing[self.layers[li]])
                if all(self.clear(self.layers[li], w, a, b, shut) for w, a, b in zip(ways, nets, nets[::-1])) and min(
                        segment_to_segment_distance(*a, *b, *c, *d) for a, b in zip(ways[0], ways[0][1:])
                        for c, d in zip(ways[1], ways[1][1:])) > spacing[self.layers[li]] - 1e-6:
                    return self.layers[li], ways, shut, cost
                turn += STEP
        return None


def pairs_first(room: Room, pairs: Dict[str, DiffPairPads], via_drill: float, hole_to_hole, vias_too=True, barred=lambda net: False):
    """(tracks, vias, {the pairs laid}) for the PAIRS that have a clear way out beside the straight ways of the array's outer balls
    of the other nets led out. VIAS_TOO: a via may stand in a ball. BARRED: is an inner ball of this net kept off the balls' layer?"""
    from bga_fanout import manage_vias
    from bga_fanout.grid import is_edge_pad
    from net_keepouts import via_ban_rule
    size, clearance = room.config.via_size, room.config.clearance
    for p in room.part.pads:
        outer, side = is_edge_pad(p.global_x, p.global_y, room.grid)
        if outer and p.net_id in room.others:
            (to, back), pitch = SIDES[side], room.grid.pitch_x if side in ('left', 'right') else room.grid.pitch_y
            u, v = to(p.global_x, p.global_y)
            room.lay(room.top, [(p.global_x, p.global_y), back(u + pitch / 2 + room.margin, v)], p.net_id)
            room.rim[side].append((v, room.laid[room.top][-1], not via_ban_rule(room.pcb, p.net_id)))
    ends = {i: far_ends(q, room.part, room.pcb) for i, q in pairs.items()}
    g = room.grid

    def rank(i):
        on, (x, y) = ends[i][2], middle(*((p.global_x, p.global_y) for p in (pairs[i].p_pad, pairs[i].n_pad)))
        return (sum(l is not None and room.top not in l for l in on), sum(l is None for l in on),
                round(min(x - g.min_x, g.max_x - x, y - g.min_y, g.max_y - y), 4), i)

    def legs(i, layer, ways):
        return [FanoutRoute(pad=p, pad_pos=w[0], stub_end=w[-2], exit_pos=w[-1], layer=layer, pair_id=i, is_p=k == 0)
                for k, (p, w) in enumerate(zip((pairs[i].p_pad, pairs[i].n_pad), ways))]

    def vias_of(routes, ask=False):
        return manage_vias(routes, room.pcb, room.top, size, via_drill, clearance, track_width=room.width,
                           hole_to_hole_clearance=hole_to_hole, ask=ask)
    at, on, found, bare = {}, {}, {}, ({l: list(its) for l, its in room.laid.items()}, dict(room.rim))
    order = sorted((i for i, e in ends.items() if e), key=rank)
    for i in order:
        balls = pairs[i].p_pad, pairs[i].n_pad
        here = [(p.global_x, p.global_y) for p in balls]
        low = vias_too and not vias_of(legs(i, room.layers[-1], [[q, q] for q in here]), ask=True)[2]
        off = any(barred(p.net_id) and not is_edge_pad(*q, room.grid)[0] for p, q in zip(balls, here))
        at[i], on[i] = middle(*here), (room.layers if low else room.layers[:1])[off:]

    def place(i, layer, ways, shut, cost):
        found[i] = layer, ways, shut, cost
        room.laid[layer] = [piece for piece in room.laid[layer] if piece not in shut]
        room.rim = {s: [t for t in its if t[1] not in shut] for s, its in room.rim.items()}
        for p, w in zip((pairs[i].p_pad, pairs[i].n_pad), ways):
            room.lay(layer, w, p.net_id)
        room.bound[layer].append((at[i], middle(*(w[-1] for w in ways)), middle(*ends[i][:2])))

    def lay(i) -> bool:
        way = room.best(pairs[i], ends[i], on[i], vias_too and len(room.layers) > 1)
        if way:
            place(i, *way)
        return bool(way)

    def only(ways):
        """the room with these WAYS of pairs in it and no others"""
        room.laid, room.rim, room.bound = {l: list(its) for l, its in bare[0].items()}, dict(bare[1]), {l: [] for l in room.layers}
        found.clear()
        for i, way in ways.items():
            place(i, *way)
    for i in order:
        lay(i)
    for i in [i for i in order if i not in found]:
        # (the pairs beside it hold the gaps it needs: it goes first, and they take their next best ways round it; of
        # one, two or three of them moved over the cheapest)
        had, near, moved = dict(found), sorted(found, key=lambda j: math.dist(at[i], at[j]))[:BESIDE], []
        for k in range(1, len(near) + 1):
            only({j: way for j, way in had.items() if j not in near[:k]})
            if all(lay(j) for j in (i, *near[:k])):
                moved.append((round(sum(way[3] for way in found.values()), 4), k, dict(found)))
        only(min(moved, key=lambda t: t[:2])[2] if moved else had)
    routes = {i: legs(i, *way[:2]) for i, way in found.items()}
    vias, _gone, blocked = vias_of([r for its in routes.values() for r in its])
    out = {r.pair_id for r in blocked}
    ids = {p.net_id for i in out for p in (pairs[i].p_pad, pairs[i].n_pad)}
    tracks = [create_track(a, b, room.width, layer, p.net_id, i) for i, (layer, ways, *_) in found.items() if i not in out
              for p, w in zip((pairs[i].p_pad, pairs[i].n_pad), ways) for a, b in zip(w, w[1:])]
    return tracks, [v for v in vias if v['net_id'] not in ids], {i: found[i][0] for i in found if i not in out}
