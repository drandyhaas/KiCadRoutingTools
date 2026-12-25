"""ways_on.py -- WHETHER THE PIECES OF A NET STILL TO BE ROUTED CAN STILL MEET.

A route is laid through free ground, and that ground may hold the last way another net has: a finger whose lane is crossed, two pads
whose rooms were one room. Nothing later gives it back where the route is a protected one (a routed pair), and the net ships open.
So a route is asked, before it is laid, which nets still to come it cuts apart.

THE QUESTION IS THE ROUTER'S OWN, put as a later step would put it: a search from one piece of the net to the others, on the run's
map at the finest sizes a later step draws (later_sizes), with the keep-outs that bind the net; and where the run's grid has no way,
on the finer grid and in the window route.py's rescue would look in (net_rescue.gap_window). That each of two ends can go ON is not
enough: they may go on into two rooms that do not meet.

WHAT IS A WALL is asked twice:
  as it stands    all copper. A net cut apart so is joined only where a later step takes up what else stands in its way
  for good        what no later step moves: every pad, the copper of protected nets, of poured ones and of the routes laid so far,
                  locked copper. A net cut apart so ships open

  WaysOn    asked about a board: apart(net) the groups its pieces fall in, cut_by(copper) what some copper cuts apart. It keeps the
            ways it has found, and asks again only of the nets whose way the copper lies across
  leave_ways_on   a routed pair that cuts some apart is routed once more with their ways held (stamp_held_ways), and gives way to that
            route where it is whole, cuts fewer apart, is coupled as the first was, and neither of its two tracks comes to a via too
            many (MOST_VIAS) that it had not: a net left open is worse than vias. Its length is no matter. Else the first stands, and
            the run says what it cuts off -- but where it was laid by taking up others (`ripped`) and cuts one of those apart for good,
            it is no route: one that was laid would be lost for it

A net with a pour of its own is left out: its pads are joined by the pour, or by the taps of the steps that lay it."""
from collections import defaultdict
from contextlib import contextmanager
from copy import copy
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

import routing_defaults as defaults
from grid_router import GridObstacleMap, GridRouter
from kicad_parser import Segment, Via, is_immutable_copper, pad_is_plated_through
from obstacle_cache import _cache_cells_and_vias, add_net_obstacles_from_cache, precompute_net_obstacles, remove_net_obstacles_from_cache
from routing_config import GridCoord

REACH = 2.0         # (mm: a net is asked about the copper this near one of its pads or ends)
LOOK = 5000         # (cells: a search that ends before it has seen this many has seen all of the room it is in...)
FAR = 400000        # (...and one that has seen this many stands in no pocket: its net is let be)
MOST_VIAS = 3       # (on one track of a pair that goes another way to leave a net its own)
TRIES = 3           # (as many choices of the ways it is to leave a pair is asked with)
LAUNCH = 1.0        # (mm: where a route comes out of its own pads and stubs it cannot give way; farther on it can move aside)


def later_sizes(pcb_data, track, via, drill, clearance, floors=None):
    """(track, via, drill, clearance): THE FINEST A LATER STEP DRAWS, after a step at these: the via and the clearance of the fab
    ladder's last rung (autoroute's floor pass), and the track of route.py's last retry of a net (net_rescue's terminal
    escalation), which stops at the fab floor of the board's layer count. The step's own where nothing may be narrowed
    (--escalation off). `floors`: the least the board's rules leave a rung"""
    from fab_tiers import escalation_rungs, fab_floors
    n = len(pcb_data.board_info.copper_layers) or 2
    rungs = escalation_rungs(n, extra_floors=floors)
    if not rungs:
        return track, via, drill, clearance
    last = rungs[-1]
    return (max(last['track_width'], min(track, fab_floors(n)['track_width'])), min(via, last['via_diameter']), min(drill, last['via_drill']),
            min(clearance, last['clearance']))


def _off(points, segments, vias):
    """[point]: how far it stands off the nearest of the tracks' and vias' middles"""
    ends = np.array([(s.start_x, s.start_y, s.end_x, s.end_y) for s in segments] + [(v.x, v.y, v.x, v.y) for v in vias], float).reshape(-1, 4)
    a, d = ends[:, :2], ends[:, 2:] - ends[:, :2]
    w = points[:, None] - a
    t = np.clip((w * d).sum(2) / np.maximum((d * d).sum(1), 1e-12), 0.0, 1.0)
    return np.hypot(*np.moveaxis(w - t[..., None] * d, -1, 0)).min(1)


def crossing_price(config):
    """what a step over a track costs, on either side of the bargain -- a way over a pair's own way out, a pair's leg over a way held --, that one crossing is dearer than
    the vias a track of the pair may take to go round"""
    return round(MOST_VIAS * config.via_cost_units() * config.grid_step / (2 * (config.track_width + config.clearance)))


def _crossings(path, obstacles):
    """the places (numbers) of the path where that map blocks its cell, or a via where it changes layers"""
    return [k for k, c in enumerate(path) if obstacles.is_blocked(*c) or k and path[k - 1][2] != c[2] and obstacles.is_via_blocked(*c[:2])]


def _crossed(path, obstacles):
    return bool(_crossings(path, obstacles))


@contextmanager
def _ends_marked(on, cells):
    """those cells as ends of a route on that map: its search may stand on them whatever stands beside"""
    for its in cells:
        for c in its:
            on.add_source_target_cell(*c)
    try:
        yield
    finally:
        on.clear_source_target_cells()


class _Ground:
    """What is a wall to a net still to be routed, as a map, and the ways found on it: all copper, or (`good`) what no later step moves"""

    def __init__(self, ways, good):
        self.of, self.good, self.map, self.laid, self.found = ways, good, None, {}, {}

    def in_step(self):
        """the map as the board has its nets now: a net that was routed or ripped since has another entry in the run's cache, one laid stays"""
        w = self.of
        if self.map is None:
            self.map = w.bare()
        now = {n: (w.cache.get(n) if w.cache is not None else None, not self.good or n in w.held or n in w.stays()) for n in w.nets if w.cache is None or n in w.cache}
        gone = [n for n, (key, _e) in self.laid.items() if n not in now or now[n][0] is not key[0] or now[n][1] != key[1]]
        for n in gone:
            remove_net_obstacles_from_cache(self.map, self.laid.pop(n)[1])
        new = [n for n in now if n not in self.laid]
        if not new:
            return
        its = defaultdict(lambda: ([], []))
        for k, all_ in enumerate((w.pcb.segments, w.pcb.vias)):
            for o in all_:
                if o.net_id in now and (now[o.net_id][1] or is_immutable_copper(o)):
                    its[o.net_id][k].append(o)
        for n in new:
            entry = entry_of(w.pcb, w.config, n, *its[n], pads=True) if n in its else w.pads_alone(n)
            add_net_obstacles_from_cache(self.map, entry)
            self.laid[n] = now[n], entry
        if self.found:
            since = w.map_of(self.laid[n][1] for n in new)
            for n in [n for n, (_groups, ways) in self.found.items() if any(path and _crossed(path, since) for _i, _j, path in ways)]:
                del self.found[n]

    def _asked(self, net_id, on, ask):
        """`ask`() with the net's own copper off that map, its cells ends of a route, and the keep-outs that bind it on it"""
        from net_keepouts import stamp
        entry = self.laid[net_id][1]
        remove_net_obstacles_from_cache(on, entry)
        try:
            with stamp(on, self.of.pcb, (net_id,), self.of.config), _ends_marked(on, (p.cells for p in self.of.pieces(net_id))):
                return ask()
        finally:
            add_net_obstacles_from_cache(on, entry)

    def _search(self, on, router, sources, targets):
        """a path between the two lists of cells on that map; None where the room of either ends without one; () where neither does within FAR cells"""
        for most in (LOOK, FAR):
            for a, b in ((sources, targets), (targets, sources)):
                path, seen, _blocked = router.route_with_frontier(on, a, b, most)
                if path is not None or seen < most:
                    return path and [tuple(c) for c in path]
        return ()

    def _finer(self, net_id, me, rest, more):
        """a way between those two groups of its pieces on the rescue's finer grid, in the window it retries their gap in, told on the run's: a fit too exact for any
        point of the run's grid holds one of that. With the copper `more` (tracks, vias) laid as well. None where there is none either"""
        from net_keepouts import stamp
        from net_rescue import _closest_pair, gap_window
        from obstacle_map import build_base_obstacle_map
        from plane_pad_tap import make_local_window
        w, its = self.of, self.of.pieces(net_id)
        gap = _closest_pair(*([q for i in g for q in its[i].at] for g in (me, rest)))
        cx, cy, half, half_y, step = gap_window(gap, w.config)
        if step >= w.config.grid_step:
            return None
        stays = w.held | set(w.stays()) | {net_id}
        view = copy(w.pcb)
        view.segments, view.vias = ([o for o in its_ if not self.good or o.net_id in stays or o.net_id not in w.asked or is_immutable_copper(o)] + list(new)
                                    for its_, new in zip((w.pcb.segments, w.pcb.vias), more))
        view = make_local_window(view, cx, cy, half, half_y)
        config, at = replace(w.config, grid_step=step), GridCoord(step)
        on, (x0, y0, x1, y1) = build_base_obstacle_map(view, config, [net_id]), view.board_info.board_bounds
        (i0, j0), (i1, j1) = at.to_grid(x0, y0), at.to_grid(x1, y1)
        # (the window's sides are walls: past them stands none of the copper)
        side = [(i, j) for i in range(i0 - 1, i1 + 2) for j in (j0 - 1, j1 + 1)] + [(i, j) for i in (i0 - 1, i1 + 1) for j in range(j0, j1 + 1)]
        on.add_static_blocked_cells_batch(np.array([(i, j, k) for i, j in side for k in range(len(w.layers))], np.int32))
        inside = lambda cells: [c for c in cells if i0 <= c[0] <= i1 and j0 <= c[1] <= j1]          # noqa: E731
        ends = [[(inside(all_), inside(some)) for i in g for all_, some in (w.cells(its[i], at),)] for g in (me, rest)]
        with stamp(on, view, (net_id,), config), _ends_marked(on, (all_ for g in ends for all_, _some in g)):
            some = [[c for _all, some in g for c in some] for g in ends]
            path = self._search(on, w.router(net_id), *some) if all(some) else None
        if path is None:
            return None
        k = step / w.config.grid_step
        told = [(round(x * k), round(y * k), layer) for x, y, layer in path]
        return [c for i, c in enumerate(told) if not i or c != told[i - 1]]

    def meet(self, net_id, known=(), more=((), ())):
        """([the groups its pieces fall in, each a set of their numbers], [the ways (i, j, path) that join them]): `known` ways taken as they are, the rest looked for;
        `more`: the copper laid on the map beyond the board's"""
        its, ways, router = self.of.pieces(net_id), list(known), self.of.router(net_id)
        piece, group = {}, {i: {i} for i in range(len(its))}

        def join(i, j):
            group[i] |= group[j]
            for k in group[j]:
                group[k] = group[i]
        for i, p in enumerate(its):                 # (two pieces on one point of the grid: a step's own weld joins them)
            for j in {piece.setdefault(c, i) for c in p.cells} - group[i]:
                join(i, j)
        for i, j, _path in ways:
            join(i, j)
        cells = lambda some: [c for i in sorted(some) for c in its[i].ends]                      # noqa: E731

        def look():
            done, left = [], set(group)
            while left:
                me = group[min(left)]
                rest = left - me
                path = self._search(self.map, router, cells(me), cells(rest)) if rest else None
                fine = self._finer(net_id, me, rest, more) if rest and path is None else None
                if path is None and fine is None:   # (no way on: a group of its own)
                    done.append(me)
                    left = rest
                elif path or fine:
                    ways.append((piece[path[0]], piece[path[-1]], path) if path else (*self._ends(its, me, rest, fine), fine))
                    join(*ways[-1][:2])
                else:                               # (in no pocket: taken as joined)
                    ways.extend((min(me), j, ()) for j in rest)
                    return done + [me | rest]
            return done
        return self._asked(net_id, self.map, look), ways

    @staticmethod
    def _ends(its, me, rest, path):
        """the pieces of the two groups whose cells are nearest the two ends of that path"""
        def nearest(g, c):
            return min(g, key=lambda i: min((x - c[0]) ** 2 + (y - c[1]) ** 2 for x, y, _layer in its[i].cells))
        a, b = path[0], path[-1]
        way = [(nearest(me, p), nearest(rest, q)) for p, q in ((a, b), (b, a))]
        off = lambda i, c: min((x - c[0]) ** 2 + (y - c[1]) ** 2 for x, y, _layer in its[i].cells)   # noqa: E731
        return min(zip(way, ((a, b), (b, a))), key=lambda t: off(t[0][0], t[1][0]) + off(t[0][1], t[1][1]))[0]

    def ways(self, net_id):
        """meet's answer for the board as it is now"""
        self.in_step()
        self.of.pieces(net_id)
        if net_id not in self.found:
            # (a way past all copper is one past what stays)
            self.found[net_id] = self.meet(net_id, self.of.stands.ways(net_id)[1] if self.good else ())
        return self.found[net_id]

    def cut(self, nets, more, new, ways_past=None):
        """([(net, the way (i, j, path) lost)] of `nets`, with the copper `more` (its entries `new`) laid as well: two pieces that could meet and then cannot,
        {net: the ways it has then}). `ways_past`: those it has then past all copper"""
        fresh, ask, out, then = self.of.map_of(new), [], [], {}
        for n in nets:
            groups, ways = self.ways(n)
            lost = [w for w in ways if w[2] and _crossed(w[2], fresh)]
            if lost:
                ask.append((n, [w for w in ways if w not in lost] + (ways_past or {}).get(n, []), lost))
        for e in new if ask else ():
            add_net_obstacles_from_cache(self.map, e)
        try:
            for n, free, lost in ask:
                groups, then[n] = self.meet(n, free, more)
                out += [(n, w) for w in lost if not any({w[0], w[1]} <= g for g in groups)]
        finally:
            for e in new if ask else ():
                remove_net_obstacles_from_cache(self.map, e)
        return out, then

    def way_round(self, net_id, way, dear, taken=()):
        """the shortest way between the two pieces that `way` joins, the cells `dear` at their price, clear of the ways `taken` (entries) for other nets if it can be"""
        its, (i, j, path) = self.of.pieces(net_id), way
        if len(dear) or taken:
            on = self.map.clone_fresh()
            on.set_layer_proximity_batch(dear)
            for e in taken:
                add_net_obstacles_from_cache(on, e)
            path = self._asked(net_id, on, lambda: self._search(on, self.of.router(net_id, 1.0), its[i].ends, its[j].ends)) or path
        return path


class WaysOn:
    """...of the nets of `cache` (a run's obstacle cache: a net routed or ripped since has another entry) or, without one, of every net of the board. `stays`(): the nets
    whose copper no later step moves, besides the protected and the poured ones"""

    def __init__(self, pcb_data, config, cache=None, stays=lambda: ()):
        from protected_nets import cached_protection_map
        self.pcb, self.cache, self.stays = pcb_data, cache, stays
        track, via, drill, clearance = later_sizes(pcb_data, config.track_width, config.via_size, config.via_drill, config.clearance)
        self.config = replace(config, track_width=track, via_size=via, via_drill=drill, clearance=clearance, net_clearances={}, layer_widths={}, net_layer_widths={}, net_track_widths={},
                              power_net_widths={}, coplanar_net_ids=set(), coplanar_layer_widths={}, reserve_layer_widths=False, net_via_sizes={}, bga_exclusion_zones=[], pour_barriers=[],
                              layer_costs=[], via_span=None, via_span_type=None)
        self.coord, self.layers = GridCoord(config.grid_step), {name: i for i, name in enumerate(config.layers)}
        self.nets = [n for n, pads in pcb_data.pads_by_net.items() if n and len(pads) > 1 and (cache is None or n in cache)]
        self.asked = set(self.nets)
        poured, names = {z.net_id for z in getattr(pcb_data, 'zones', None) or () if z.net_id}, cached_protection_map(pcb_data)
        self.held = poured | {n for n in self.nets if pcb_data.nets[n].name in names}
        self.stands, self.good = _Ground(self, False), _Ground(self, True)
        self._base, self._pads, self._pieces = None, {}, {}
        ours = set(self.nets) - poured
        at = [(p.global_x, p.global_y, n) for n in ours for p in pcb_data.pads_by_net[n]]
        at += [(x, y, s.net_id) for s in pcb_data.segments if s.net_id in ours for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
        self.at = np.array([q[:2] for q in at], float).reshape(-1, 2)
        self.net_at = np.array([q[2] for q in at], int)

    # ---- the maps
    def bare(self):
        """a map of what belongs to no net asked about"""
        if self._base is None:
            from obstacle_map import build_base_obstacle_map
            # (not by build_working_obstacle_map: the map it builds is the one the run's obstacle audit follows. Of a copy: the build leaves its records on the board it is given)
            self._base = build_base_obstacle_map(copy(self.pcb), self.config, self.nets)
        return self._base.clone_fresh()

    def pads_alone(self, net_id):
        if net_id not in self._pads:
            self._pads[net_id] = entry_of(self.pcb, self.config, net_id, [], [], pads=True)
        return self._pads[net_id]

    def map_of(self, entries):
        out = GridObstacleMap(len(self.layers))
        for e in entries:
            add_net_obstacles_from_cache(out, e)
        return out

    def router(self, net_id, weight=None):
        from net_keepouts import config_for_nets
        c = config_for_nets(self.pcb, (net_id,), self.config)
        return GridRouter(via_cost=c.via_cost_units(), h_weight=weight or c.heuristic_weight, turn_cost=c.turn_cost, via_proximity_cost=0, layer_costs=c.get_layer_costs())

    # ---- what there is to ask for
    def pieces(self, net_id):
        """[the pieces of the net], none where it is whole, by the connectivity the graders read: each its points `at` (mm), its `cells` and the `ends` a search is given (`cells`(), below)"""
        key, got = self.cache.get(net_id) if self.cache is not None else None, self._pieces.get(net_id)
        if got is None or got[0] is not key:
            got = self._pieces[net_id] = key, self._parts(net_id)
            self.stands.found.pop(net_id, None)
            self.good.found.pop(net_id, None)
        return got[1]

    def _parts(self, net_id):
        from check_connected import check_net_connectivity
        from net_queries import expand_pad_layers
        from connectivity import UnionFind, via_copper_layers
        pads = list(self.pcb.pads_by_net.get(net_id, ()))
        segs, vias = ([o for o in its if o.net_id == net_id] for its in (self.pcb.segments, self.pcb.vias))
        got = check_net_connectivity(net_id, segs, vias, pads, return_graph=True, pcb_data=self.pcb)
        if got['connected']:
            return []
        g, uf, step = got['graph'], UnionFind(), self.config.grid_step
        for a, b in g['edges']:
            uf.union(a, b)
        parts, every = {}, list(self.layers)

        def take(node, points, names):
            if node is not None:
                p = parts.setdefault(uf.find(node), SimpleNamespace(net_id=net_id, runs=[], pads=[]))
                on = [self.layers[name] for name in names if name in self.layers]
                p.runs.append((points, on))
                return p, on
        for i, pad in enumerate(pads):
            got = take(g['pad_index_repr'].get(i), [(pad.global_x, pad.global_y)], every if pad_is_plated_through(pad) else expand_pad_layers(pad.layers, every))
            if got:
                got[0].pads.append((pad, got[1]))
        for i, s in enumerate(segs):
            n = max(1, int(np.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / step))
            take(2 * i, [(s.start_x + (s.end_x - s.start_x) * k / n, s.start_y + (s.end_y - s.start_y) * k / n) for k in range(n + 1)], [s.layer])
        for i, v in enumerate(vias):
            take(g['via_index_repr'].get(i), [(v.x, v.y)], via_copper_layers(v, every))
        for p in parts.values():
            p.cells, p.ends = self.cells(p, self.coord)
            p.at = [q for points, _on in p.runs for q in points]
        its = [p for p in parts.values() if p.cells]
        return its if len(its) > 1 else []

    @staticmethod
    def cells(piece, coord):
        """({(x, y, layer)}: where a route may set out from that piece on the grid `coord`: along its tracks, at its vias, and from its pads -- their middles and the points along
        their edges, one of which every way off a pad or onto it goes over --, [those a search is given: a millimetre apart along a track, a dozen round a pad. It walks along
        the rest])"""
        from check_drc import point_to_pad_distance
        step, out, some = coord.grid_step, set(), set()
        for points, on in piece.runs:
            its, k = [coord.to_grid(x, y) for x, y in points], max(1, round(1.0 / step))
            out.update((*c, layer) for c in its for layer in on)
            some.update((*c, layer) for c in its[::k] + its[-1:] for layer in on)
        for pad, on in piece.pads:
            h = max(pad.size_x, pad.size_y) / 2
            (x0, y0), (x1, y1) = (coord.to_grid(pad.global_x + k * h, pad.global_y + k * h) for k in (-1, 1))
            its = {(x, y) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1) if point_to_pad_distance(x * step, y * step, pad) <= 0}
            rim = sorted((c for c in its if any((c[0] + dx, c[1] + dy) not in its for dx in (-1, 0, 1) for dy in (-1, 0, 1))),
                         key=lambda c: np.arctan2(c[1] * step - pad.global_y, c[0] * step - pad.global_x))
            out.update((*c, layer) for c in rim for layer in on)
            some.update((*c, layer) for c in rim[::max(1, len(rim) // 12)] for layer in on)
        return out, sorted(some)

    def near(self, segments, vias, but=()):
        """[the nets not whole with a pad or an end within REACH of that copper], none of `but`"""
        if not len(self.at) or not (segments or vias):
            return []
        return [n for n in sorted(set(self.net_at[_off(self.at, segments, vias) <= REACH].tolist()) - set(but)) if self.pieces(n)]

    # ---- the question
    def apart(self, net_id, good=True):
        """[[the pieces of the net that can still meet], ..] past what no later step moves (`good`) or past all copper: one group unless the board cuts it apart, none where it is whole"""
        its = self.pieces(net_id)
        return [[its[i] for i in sorted(g)] for g in (self.good if good else self.stands).ways(net_id)[0]] if its else []

    def cut_by(self, segments, vias, but=()):
        """[(net, the way (i, j, path) lost, whether for good)] of the ways that copper would cut, no other left: two pieces of a net still to be routed that could meet and
        then cannot. Of no net in `but`"""
        nets = self.near(segments, vias, but)
        if not nets:
            return []
        new = self._entries(segments, vias)
        now, then = self.stands.cut(nets, (segments, vias), new)
        cut = [(n, way, True) for n, way in self.good.cut(nets, (segments, vias), new, then)[0]] + [(n, way, False) for n, way in now]
        return [q for k, q in enumerate(cut) if not any(q[0] == o[0] and {*q[1][:2]} == {*o[1][:2]} for o in cut[:k])]        # (cut for good: named so alone)

    def _entries(self, segments, vias):
        return [entry_of(self.pcb, self.config, n, [s for s in segments if s.net_id == n], [v for v in vias if v.net_id == n]) for n in sorted({o.net_id for o in [*segments, *vias]})]

    def to_hold(self, cut, segments, vias, but=()):
        """[(net, tracks, vias)]: a way for each of those `cut` by that copper, as its net's route would lay it: past the copper `but` [(tracks, vias)] and where that copper
        comes out of its own ends only where nothing else is left, clear of the ways before it, and only as far as it runs within REACH of what cuts it"""
        new, reach = self.map_of(self._entries(segments, vias)), self.coord.to_grid_dist(REACH)
        own = [entry_of(self.pcb, self.config, n, self._launches(n, [s for s in segments if s.net_id == n]), []) for n in sorted({o.net_id for o in segments})]
        dear = np.concatenate([np.empty((0, 3), int)] + [_cache_cells_and_vias(e)[0] for e in own + [e for tracks, more in but for e in self._entries(tracks, more)]])
        dear = np.unique(dear, axis=0)
        dear = np.stack([dear[:, 2], dear[:, 0], dear[:, 1], np.full(len(dear), crossing_price(self.config))], 1).astype(np.int32)
        out = []
        for n, way, good in cut:
            path = (self.good if good else self.stands).way_round(n, way, dear, [e for m, tracks, more in out if m != n for e in self._entries(tracks, more)])
            on, runs = sorted({j for k in _crossings(path, new) for j in range(max(0, k - reach), min(len(path), k + reach + 1))}), []
            for before, k in zip([None, *on], on):
                if before != k - 1:
                    runs.append([])
                runs[-1].append(path[k])
            out.append((n, *self.as_copper(n, runs)))
        return out

    def _launches(self, net_id, segments):
        """the parts of a net's new tracks within LAUNCH of its pads and of the ends of the tracks it has"""
        at = [(p.global_x, p.global_y) for p in self.pcb.pads_by_net.get(net_id, ())]
        at += [q for s in self.pcb.segments if s.net_id == net_id for q in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
        out, ends = [], [SimpleNamespace(x=x, y=y) for x, y in at]
        for s in segments if at else ():
            n = max(1, int(np.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / self.config.grid_step))
            q = np.stack([np.linspace(s.start_x, s.end_x, n + 1), np.linspace(s.start_y, s.end_y, n + 1)], 1)
            near = _off(q, [], ends) <= LAUNCH
            out += [Segment(*map(float, (*a, *b)), s.width, s.layer, net_id) for a, b, i, j in zip(q, q[1:], near, near[1:]) if i and j]
        return out

    def as_copper(self, net_id, stretches):
        """(the tracks, the vias) of a way, as its net's route would lay them"""
        c, runs, vias, out = self.config, [], [], []
        for path in stretches:
            runs.append([path[0]])
            for a, b in zip(path, path[1:]):
                if a[2] != b[2]:
                    vias.append(Via(*self.coord.to_float(*a[:2]), c.via_size, c.via_drill, [c.layers[0], c.layers[-1]], net_id))
                    runs.append([])
                runs[-1].append(b)
        for run in runs:
            turns = [run[0]] + [b for a, b, d in zip(run, run[1:], run[2:]) if (b[0] - a[0], b[1] - a[1]) != (d[0] - b[0], d[1] - b[1])] + run[-1:]
            at = [self.coord.to_float(x, y) for x, y, _layer in turns]
            out += [Segment(*a, *b, c.track_width, c.layers[run[0][2]], net_id) for a, b in zip(at, at[1:]) if a != b]
        return out, vias


def entry_of(pcb_data, config, net_id, segments, vias, extra_clearance=0.0, pads=False):
    """the obstacle entry of these tracks and vias of a net, as they would be laid (its pads are on a run's maps already; `pads`: with them)"""
    bare = copy(pcb_data)
    bare.segments, bare.vias, bare.pads_by_net = segments, vias, {net_id: pcb_data.pads_by_net.get(net_id, [])} if pads else {}
    return precompute_net_obstacles(bare, net_id, config, extra_clearance, defaults.DIAGONAL_MARGIN)


def stamp_held_ways(obstacles, pcb_data, config, extra_clearance=0.0):
    """the ways held open while a pair is routed again (leave_ways_on), on a map it is routed on. The coupled run's (with the pair's extra clearance): closed, it can start
    elsewhere and go round. A hybrid's legs' (without): a leg has to come out of its own pad, wherever that stands, so it pays for a way it crosses (crossing_price); no via of
    it stands on one"""
    price = crossing_price(config)
    for net_id, segments, vias in getattr(pcb_data, '_held_ways', None) or ():
        its = entry_of(pcb_data, config, net_id, segments, vias, extra_clearance)
        if not extra_clearance:
            cells, _vias = _cache_cells_and_vias(its)
            obstacles.set_layer_proximity_batch(np.stack([cells[:, 2], cells[:, 0], cells[:, 1], np.full(len(cells), price)], 1).astype(np.int32))
            its = replace(its, blocked_cells=its.blocked_cells[:0], blocked_cell_spans=its.blocked_cell_spans[:0])
        add_net_obstacles_from_cache(obstacles, its)


def _copper(result):
    return list(result.get('new_segments') or ()), list(result.get('new_vias') or ())


def _whole(result):
    return bool(result) and not (result.get('failed') or result.get('probe_blocked') or result.get('connector_graze'))


def _coupled(result, pair, config):
    """whether the pair's own tracks run coupled, as the run's report reads it"""
    from diff_pair_custody import COUPLED_GAP_FACTOR, meets_coupled_floor
    from net_queries import diff_pair_coupling
    p, n = ([s for s in result.get('new_segments') or () if s.net_id == i] for i in (pair.p_net_id, pair.n_net_id))
    got = diff_pair_coupling(None, pair.p_net_id, pair.n_net_id, None, COUPLED_GAP_FACTOR * config.diff_pair_gap, p_tracks=p, n_tracks=n, obstruction=False)
    return meets_coupled_floor(got['coupled_mm'], max(got['length_p_mm'], got['length_n_mm']), config.track_width + config.diff_pair_gap)


def leave_ways_on(state, pair, config, result, again, ripped=()):
    """`result`, a pair's route about to be laid -- or the one `again()` finds, the same routing asked once more with the ways held that `result` would cut (above).
    `ripped`: the nets taken up to lay it; a failed route where it shuts one of them in for good"""
    if not _whole(result) or not state.net_obstacles_cache or result.get('ways_asked'):
        return result
    ways = state.__dict__.get('ways_on')
    if ways is None:
        # (the pairs laid, and those still to come, which will be laid from the stubs they have. A pair's member laid as a single is no pair: a later step may take it up)
        ways = state.__dict__['ways_on'] = WaysOn(state.pcb_data, state.config, state.net_obstacles_cache, lambda: {*state.remaining_net_ids, *(
            n for n, r in state.routed_results.items() if not (r or {}).get('se_member_fallback'))})
    pcb, (segments, vias) = state.pcb_data, _copper(result)
    own = {pair.p_net_id, pair.n_net_id, *(o.net_id for o in (*segments, *vias))}
    cut = ways.cut_by(segments, vias, own)
    if not cut:
        return result
    names = lambda its: ', '.join(sorted({pcb.nets[n].name + (' for good' if good else '') for n, _way, good in its}))      # noqa: E731
    count = lambda its: (sum(good for _n, _way, good in its), len(its))                       # noqa: E731
    before, seen, best, whys = [], set(), None, []
    for _ in range(TRIES):
        held = ways.to_hold(cut, segments, vias, before)
        places = frozenset((n, s.layer, s.start_x, s.start_y, s.end_x, s.end_y) for n, its, _vias in held for s in its)
        if places in seen or best and best[0][0] == (0, 0):         # (there are no others, or none is cut any more)
            break
        seen.add(places)
        pcb._held_ways = held
        try:
            other = again()
        finally:
            pcb._held_ways = None
        if not _whole(other):
            whys.append('it has no other way')
        else:
            tracks, more = _copper(other)
            left = ways.cut_by(tracks, more, own)
            on = lambda its: max((sum(v.net_id == n for v in its) for n in (pair.p_net_id, pair.n_net_id)))     # noqa: E731
            why = (f'its other way cuts that of {names(left)}' if count(left) >= count(cut) else
                   f'its other way takes {on(more)} vias on one track' if on(more) > max(MOST_VIAS, on(vias)) else
                   'its other way is not coupled' if _coupled(result, pair, config) and not _coupled(other, pair, config) else None)
            if why:
                whys.append(why)
            elif best is None or (count(left), len(more)) < best[0]:
                best = (count(left), len(more)), other, left
        # (the ways that were held may be ones the pair cannot leave, across its own way out: others are held, if there are any)
        before += [(tracks_, vias_) for _n, tracks_, vias_ in held]
    told = state.__dict__.setdefault('cut_apart', {})
    if best is None:
        print(f'  The pair cuts the last way of {names(cut)}: {whys[-1]}, laid as it is')
        left, why, out = cut, whys[-1], result
    else:
        _count, out, left = best
        why = f'its other way still cuts that of {names(left)}'
        print(f'  The pair laid another way, that of {names(cut)} left open' + (f'; still cut: {names(left)}' if left else ''))
    lost = [c for c in left if c[2] and c[0] in ripped]
    if lost:
        print(f'  The pair would shut in {names(lost)}, taken up to lay it: not laid')
        return {'failed': True, 'iterations': result.get('iterations', 0), 'blocked_cells_forward': [], 'blocked_cells_backward': []}
    told.update({n: (pcb.nets[pair.p_net_id].name, why) for n, _way, good in left if good})
    out['ways_asked'] = True                    # (a caller that took others up asks before it lets them go, and again with every route it lays)
    return out


def nets_cut_apart(state):
    """{net: {'by': a pair's P net, 'why': why it was laid all the same}}: the nets a pair of this run cut apart for good and that still are, on the board as it is now"""
    ways, told = state.__dict__.get('ways_on'), state.__dict__.get('cut_apart') or {}
    return {state.pcb_data.nets[n].name: {'by': by, 'why': why} for n, (by, why) in told.items() if len(ways.apart(n)) > 1}
