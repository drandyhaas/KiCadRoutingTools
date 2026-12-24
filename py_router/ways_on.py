"""ways_on.py -- WHETHER A NET STILL TO BE ROUTED CAN GO ON FROM WHERE IT ENDS.

A route is laid through free ground, and free ground beside another net's bare pad or stub end may be the last that net has: one
track laid past the end of an escape leaves it no place for a via and no gap to go through, and the net ships open. Nothing later
gives the ground back where the route is a protected one (a routed pair). So a route is asked, before it is laid, what it takes
from the nets that are still to come.

  WaysOn    the question, asked of the walls the run's own searches meet: a map of what belongs to no net and every net's entry of
            the run's obstacle cache, from which a net's own copper can be lifted out. (The run's working map cannot say it: a net
            the step does not route is stamped in its base as well.)
    pieces  the parts a net is in, by the connectivity the graders read: each part of a net that is not whole needs a way on
    way     how a piece goes on: by a track from any point of it to a place where a via may stand, or REACH away from it, or to
            another piece of its net; None where it cannot -- it is shut in
    shut_by the pieces that have a way on now and none once some copper is laid
  leave_ways_on   a routed pair that shuts some in is routed once more with those ways held (stamp_held_ways), and gives way to that
            route where it is whole, shuts fewer in, is coupled as the first was and has at most MORE_VIAS more. Its length is
            no matter. Else the first stands, and the run says what it shuts in

A net with a pour of its own is left out: its pads are joined by the pour, or by the taps of the steps that lay it."""
import heapq
from copy import copy
from dataclasses import replace
from types import SimpleNamespace

import numpy as np

import routing_defaults as defaults
from grid_router import GridObstacleMap
from kicad_parser import Segment, Via, pad_is_plated_through
from obstacle_cache import _cache_cells_and_vias, add_net_obstacles_from_cache, precompute_net_obstacles, remove_net_obstacles_from_cache
from routing_config import GridCoord

REACH = 2.0         # (mm: a track that gets this far off its piece is out; copper farther off than this from a piece shuts nothing in)
MORE_VIAS = 2       # (what a pair may pay for leaving a way: one more change of layer)
LAUNCH = 1.0        # (mm: where a route comes out of its own pads and stubs it cannot give way; farther on it can move aside)
TAKEN = 20          # (a step over that ground, in free steps: the way held for a piece leaves the route's own way out alone where it can)
STEPS = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))


def _off(points, segments, vias):
    """[point]: how far it stands off the nearest of the tracks' and vias' middles"""
    ends = np.array([(s.start_x, s.start_y, s.end_x, s.end_y) for s in segments] + [(v.x, v.y, v.x, v.y) for v in vias], float).reshape(-1, 4)
    a, d = ends[:, :2], ends[:, 2:] - ends[:, :2]
    w = points[:, None] - a
    t = np.clip((w * d).sum(2) / np.maximum((d * d).sum(1), 1e-12), 0.0, 1.0)
    return np.hypot(*np.moveaxis(w - t[..., None] * d, -1, 0)).min(1)


def _crossed(way, obstacles):
    """whether that map blocks a cell of the way, or the via at its end"""
    path, via = way
    return via and obstacles.is_via_blocked(*path[-1][:2]) or any(obstacles.is_blocked(*c) for c in path)


class WaysOn:
    def __init__(self, pcb_data, config, cache):
        self.pcb, self.config, self.cache = pcb_data, config, cache
        self.coord, self.layers = GridCoord(config.grid_step), {name: i for i, name in enumerate(config.layers)}
        self.reach = self.coord.to_grid_dist(REACH)
        self.map, self.laid, self._pieces = None, {}, {}
        poured = {z.net_id for z in getattr(pcb_data, 'zones', None) or () if z.net_id}
        at = [(p.global_x, p.global_y, n) for n, pads in pcb_data.pads_by_net.items() if n and n not in poured and len(pads) > 1 and n in cache for p in pads]
        at += [(x, y, s.net_id) for nets in ({n for _x, _y, n in at},) for s in pcb_data.segments if s.net_id in nets
               for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
        self.at = np.array([q[:2] for q in at], float).reshape(-1, 2)
        self.of = np.array([q[2] for q in at], int)

    def _in_step(self):
        """the map as the run's cache has its nets now: a net that was routed or ripped since has another entry"""
        if self.map is None:
            from obstacle_map import build_base_obstacle_map
            # (not by build_working_obstacle_map: the map it builds is the one the run's obstacle audit follows. Of a copy: the build leaves its records on the board it is given)
            self.map = build_base_obstacle_map(copy(self.pcb), self.config, list(self.cache), net_clearances=self.config.net_clearances or None)
        for n in [n for n, entry in self.laid.items() if self.cache.get(n) is not entry]:
            remove_net_obstacles_from_cache(self.map, self.laid.pop(n))
        new = {n: entry for n, entry in self.cache.items() if n not in self.laid}
        if not new:
            return
        for entry in new.values():
            add_net_obstacles_from_cache(self.map, entry)
        self.laid.update(new)
        since = self._map_of(new.values())
        for _entry, its in self._pieces.values():
            for p in its:
                if p.found and _crossed(p.found, since):
                    p.found = None

    def _map_of(self, entries):
        out = GridObstacleMap(len(self.layers))
        for e in entries:
            add_net_obstacles_from_cache(out, e)
        return out

    # ---- what there is to ask for
    def pieces(self, net_id):
        """[the pieces of the net], none where it is whole: each its cells (x, y, layer), whether a barrel is in it, its points in mm"""
        got = self._pieces.get(net_id)
        if got is None or got[0] is not self.cache.get(net_id):
            got = self._pieces[net_id] = self.cache.get(net_id), self._apart(net_id)
        return got[1]

    def _apart(self, net_id):
        from check_connected import check_net_connectivity
        from net_queries import expand_pad_layers
        from connectivity import UnionFind, via_copper_layers
        pads = list(self.pcb.pads_by_net.get(net_id, ()))
        segs, vias = ([o for o in its if o.net_id == net_id] for its in (self.pcb.segments, self.pcb.vias))
        got = check_net_connectivity(net_id, segs, vias, pads, return_graph=True, pcb_data=self.pcb)
        if got['connected']:
            return []
        g, uf = got['graph'], UnionFind()
        for a, b in g['edges']:
            uf.union(a, b)
        parts, every = {}, list(self.layers)

        def take(node, points, layers, barrel=False):
            if node is None:
                return
            p = parts.setdefault(uf.find(node), SimpleNamespace(net_id=net_id, cells=set(), barrel=False, points=[], found=None))
            p.barrel |= barrel
            for x, y in points:
                p.points.append((x, y))
                c = self.coord.to_grid(x, y)
                p.cells.update((*c, self.layers[name]) for name in layers if name in self.layers)
        for i, pad in enumerate(pads):
            through = pad_is_plated_through(pad)
            take(g['pad_index_repr'].get(i), [(pad.global_x, pad.global_y)], every if through else expand_pad_layers(pad.layers, every), through)
        for i, s in enumerate(segs):
            n = max(1, int(np.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / self.config.grid_step))
            take(2 * i, [(s.start_x + (s.end_x - s.start_x) * k / n, s.start_y + (s.end_y - s.start_y) * k / n) for k in range(n + 1)], [s.layer])
        for i, v in enumerate(vias):
            take(g['via_index_repr'].get(i), [(v.x, v.y)], via_copper_layers(v, every), True)
        its = [p for p in parts.values() if p.cells]
        for p in its:
            p.points, p.flat = np.array(p.points, float), np.array(sorted({c[:2] for c in p.cells}))
        return its if len(its) > 1 else []

    def near(self, segments, vias, but=()):
        """[the pieces within REACH of that copper], of no net in `but`"""
        if not len(self.at) or not (segments or vias):
            return []
        nets = set(self.of[_off(self.at, segments, vias) <= REACH].tolist()) - set(but)
        return [p for n in sorted(nets) for p in self.pieces(n) if _off(p.points, segments, vias).min() <= REACH]

    # ---- the question
    def way(self, piece, taken=None):
        """([its cells (x, y, layer), from the piece on], whether a via stands at the last) or None: shut in. Any way (and the piece keeps it: `found`); `taken` (a map): the
        shortest, where a step over what that map blocks counts as TAKEN"""
        self._in_step()
        entry, others = self.laid.get(piece.net_id), set().union(*(p.cells for p in self.pieces(piece.net_id) if p is not piece))
        if entry is not None:
            remove_net_obstacles_from_cache(self.map, entry)
        try:
            got = self._walk(piece, others, taken)
            if got and taken is None:
                piece.found = got
            return got
        finally:
            if entry is not None:
                add_net_obstacles_from_cache(self.map, entry)

    def _walk(self, piece, others, taken):
        blocked, no_via, far = self.map.is_blocked, self.map.is_via_blocked, self.reach
        # (whether there is a way at all is asked outwards first: the cost is then what is left to REACH)
        far0 = far if taken is None else 0
        came = {c: (far0, None, c) for c in piece.cells}        # cell -> (what it costs to come there, the one before it, the cell of the piece it set out from)
        todo, done = [(far0, *c) for c in came], set()
        heapq.heapify(todo)
        while todo:
            at, x, y, layer = heapq.heappop(todo)
            if (x, y, layer) in done:
                continue
            done.add((x, y, layer))
            _at, before, start = came[x, y, layer]
            # (a piece with a barrel is on every layer already: it has to get away)
            via = not piece.barrel and not no_via(x, y) and (taken is None or not taken.is_via_blocked(x, y))
            if via or (x, y, layer) in others or max(abs(x - start[0]), abs(y - start[1])) >= far and np.abs(piece.flat - (x, y)).max(1).min() >= far:
                path = [(x, y, layer)]
                while before is not None:
                    path.append(before)
                    before = came[before][1]
                return path[::-1], via
            for dx, dy in STEPS:
                to = x + dx, y + dy, layer
                if to in done or to not in others and blocked(*to):
                    continue
                cost = far - max(abs(to[0] - start[0]), abs(to[1] - start[1])) if taken is None else at + (TAKEN if taken.is_blocked(*to) else 1)
                if to not in came or cost < came[to][0]:
                    came[to] = cost, (x, y, layer), start
                    heapq.heappush(todo, (cost, *to))
        return None

    def shut_by(self, segments, vias, but=()):
        """[(piece, a way it has now, clear of where that copper comes out of its own ends if it can be)] of the pieces that copper would shut in, of no net in `but`"""
        its = self.near(segments, vias, but)
        if not its:
            return []
        self._in_step()
        new = [self.entry(n, segments, vias) for n in sorted({o.net_id for o in [*segments, *vias]})]
        fresh = self._map_of(new)
        its = [p for p in its if p.found is None or _crossed(p.found, fresh)]        # (the others keep the way they are known to have)
        for e in new:
            add_net_obstacles_from_cache(self.map, e)
        try:
            shut = [p for p in its if self.way(p) is None]
        finally:
            for e in new:
                remove_net_obstacles_from_cache(self.map, e)
        if not shut:
            return []
        taken = self._map_of(entry_of(self.pcb, self.config, n, self._launches(n, [s for s in segments if s.net_id == n]), []) for n in {o.net_id for o in segments})
        return [(p, w) for p in shut for w in (self.way(p, taken),) if w is not None]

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

    def entry(self, net_id, segments, vias):
        """the obstacle entry of that net's copper among these, as if it were laid"""
        return entry_of(self.pcb, self.config, net_id, [s for s in segments if s.net_id == net_id], [v for v in vias if v.net_id == net_id])

    def as_copper(self, piece, way):
        """(the tracks, the vias) of a way (`way`), as its net's route would lay them"""
        (path, via), c, n = way, self.config, piece.net_id
        turns = [path[0]] + [b for a, b, d in zip(path, path[1:], path[2:]) if (b[0] - a[0], b[1] - a[1]) != (d[0] - b[0], d[1] - b[1])] + path[-1:]
        name, at = c.layers[path[0][2]], [self.coord.to_float(x, y) for x, y, _layer in turns]
        return ([Segment(*a, *b, c.get_net_track_width(n, name), name, n) for a, b in zip(at, at[1:]) if a != b],
                [Via(*at[-1], c.via_size, c.via_drill, [c.layers[0], c.layers[-1]], n)] if via else [])


def entry_of(pcb_data, config, net_id, segments, vias, extra_clearance=0.0):
    """the obstacle entry of these tracks and vias of a net, as they would be laid (its pads are on every map already)"""
    bare = copy(pcb_data)
    bare.segments, bare.vias, bare.pads_by_net = segments, vias, {}
    return precompute_net_obstacles(bare, net_id, config, extra_clearance, defaults.DIAGONAL_MARGIN)


def stamp_held_ways(obstacles, pcb_data, config, extra_clearance=0.0):
    """the ways held open while a pair is routed again (leave_ways_on), on a map it is routed on. The coupled run's (with the pair's extra clearance): closed, it can start
    elsewhere and go round. A hybrid's legs' (without): a leg has to come out of its own pad, wherever that stands, so it pays for a way it crosses, more than the vias it may
    take to go round; no via of it stands on one"""
    price = round((MORE_VIAS + 1) * config.via_cost_units() * config.grid_step / (2 * (config.track_width + config.clearance)))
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


def leave_ways_on(state, pair, config, result, again):
    """`result`, a pair's route about to be laid -- or the one `again()` finds, the same routing asked once more with the ways held that `result` would shut (above)"""
    if not _whole(result) or not state.net_obstacles_cache:
        return result
    ways = state.__dict__.get('ways_on')
    if ways is None:
        ways = state.__dict__['ways_on'] = WaysOn(state.pcb_data, state.config, state.net_obstacles_cache)
    pcb, (segments, vias) = state.pcb_data, _copper(result)
    own = {pair.p_net_id, pair.n_net_id, *(o.net_id for o in (*segments, *vias))}
    shut = ways.shut_by(segments, vias, own)
    if not shut:
        return result
    names = lambda its: ', '.join(sorted({pcb.nets[p.net_id].name for p, _way in its}))      # noqa: E731
    pcb._held_ways = [(p.net_id, *ways.as_copper(p, way)) for p, way in shut]
    try:
        other = again()
    finally:
        pcb._held_ways = None
    kept = f'  The pair takes the last way on from {names(shut)}'
    if not _whole(other):
        print(f'{kept}: it has no other way, laid as it is')
        return result
    segments, more = _copper(other)
    left = ways.shut_by(segments, more, own)
    if len(left) >= len(shut):
        print(f'{kept}: the other way it has shuts in {names(left)}, laid as it is')
    elif len(more) > len(vias) + MORE_VIAS:
        print(f'{kept}: the other way it has takes {len(more) - len(vias)} more vias, laid as it is')
    elif _coupled(result, pair, config) and not _coupled(other, pair, config):
        print(f'{kept}: the other way it has is not coupled, laid as it is')
    else:
        print(f'  The pair laid another way, that {names(shut)} can go on' + (f'; {names(left)} still cannot' if left else ''))
        return other
    return result
