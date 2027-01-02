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
  shut_in_by      the nets a laid pair keeps for good from their only way at the end of its run: the pair gives way to them (diff_pair_loop.give_way)

A net with a pour of its own is asked pin by pin: one that no via and no plated hole of its net hangs on has to come out of the pocket
it stands in, to such a via or REACH from it on any layer, or neither the pour nor a tap ever gets to it (WaysOn.pins). Only past what
no later step moves: what else stands in a tap's way is taken up for it.

  no_way    the same question put to a whole board before a route step's next pass (autoroute): the nets of which some piece stands in a
            pocket that no order of routing opens, or two in rooms that never meet, and what the walls are. A net with a pour is asked
            too, with its pour
  still_apart   ...and whether of such a net other pieces are apart that a pass may join
  ways_from     ...and to the best board the passes have so far: which of the nets open on it have a way as it stands, so that a pass may go on from there

A PAIR GIVES WAY WITH THE STRETCH OF IT THAT STANDS IN THE WAY, not whole: what lies within GIVE_WAY_REACH of the pads it walls in (`stretch`). Taken up whole for one pin, its two lines were
laid again singly from end to end; of a clock pair of 16 mm one ran coupled, with the stretch alone 12. Its two lines are joined there by the next route step, with every other net"""
from collections import defaultdict
from contextlib import contextmanager, redirect_stdout
from copy import copy
from dataclasses import replace
from io import StringIO
from types import SimpleNamespace

import numpy as np

import routing_defaults as defaults
import open_ground
import rules_said
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
from geometry_utils import stretch
from grid_router import GridObstacleMap, GridRouter
from kicad_parser import Segment, Via, is_immutable_copper, pad_is_plated_through
from mask_openings import lifted
from obstacle_cache import _cache_cells_and_vias, add_net_obstacles_from_cache, precompute_net_obstacles, remove_net_obstacles_from_cache
from progress_stages import tick
from routing_config import GridCoord

REACH = 2.0         # (mm: a net is asked about the copper this near one of its pads or ends; a way that comes this far out of a pocket is one)
LOOK = 5000         # (cells: a search that ends before it has seen this many has seen all of the room it is in...)
FAR = 400000        # (...and one that has seen this many stands in no pocket: its net is let be)
MOST_VIAS = 3       # (on one track of a pair that goes another way to leave a net its own)
ROOM = 4000000      # (...asked what closes it a room is searched to its end, up to this many: more would take the memory of a route pass)
TRIES = 3           # (as many choices of the ways it is to leave a pair is asked with, and as many pairs near a pad one by one for their stretch)
ASKS = 60           # (...and as many times in all a board is asked again without a stretch)
FEW = 4             # (pads: pieces with more of them together are not walled in at one)
LAUNCH = 1.0        # (mm: where a route comes out of its own pads and stubs it cannot give way; farther on it can move aside)
LONG = 400.0        # (mm2: a window larger than this is not looked at on the finer grid: a piece that long stands in no pocket)
SAMPLE = 400        # (closed cells looked at for what closes them, spread over the pocket's rim)
NAMED = 3           # (as many pockets of a net are told, and as many...
WALLS = 6           # ...pads, and other walls, of a pocket)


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
        self.lifted = None                          # (the net whose copper is off the map just now, for all its pins to be asked: know)

    def in_step(self):
        """the map as the board has its nets now: a net that was routed or ripped since has another entry in the run's cache, one laid stays"""
        w = self.of
        if self.map is None:
            self.map = w.bare()
        stays = w.held | set(w.stays()) if self.good else ()
        now = {n: (w.cache.get(n) if w.cache is not None else None, not self.good or n in stays) for n in w.nets if w.cache is None or n in w.cache}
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
        its, net_id = self.of.pieces(net_id), self.of.net(net_id)
        entry = None if on is self.map and net_id == self.lifted else self.laid[net_id][1]
        if entry is not None:
            remove_net_obstacles_from_cache(on, entry)
        try:
            with stamp(on, self.of.pcb, (net_id,), self.of.config), _ends_marked(on, (p.cells for p in its)):
                return ask()
        finally:
            if entry is not None:
                add_net_obstacles_from_cache(on, entry)

    def _search(self, on, router, sources, targets):
        """a path between the two lists of cells on that map; None where the room of either ends without one; () where neither does within FAR cells"""
        for most in (LOOK, FAR):
            for a, b in ((sources, targets), (targets, sources)):
                tick()
                path, seen, _blocked = router.route_with_frontier(on, a, b, most)
                if path is not None or seen < most:
                    return path and [tuple(c) for c in path]
        return ()

    def _window(self, net_id, cx, cy, half, half_y, step, more=((), ()), lifted=False):
        """(a map of its own of what is a wall to that net in a window of the board on a grid of `step`, with the copper `more` laid as well; the window's
        board; its config; its grid; what of a list of cells lies in it). Its sides are walls: past them stands none of the copper. `lifted`: the map the
        rescue routes this one net on, which has what is no wall to it taken off (what its own part draws round its pad)"""
        from net_rescue import _pristine_rescue_map
        from obstacle_map import build_base_obstacle_map
        from plane_pad_tap import make_local_window
        w = self.of
        stays = w.held | set(w.stays()) | {net_id}
        view = copy(w.pcb)
        view.segments, view.vias = ([o for o in its_ if not self.good or o.net_id in stays or o.net_id not in w.asked or is_immutable_copper(o)] + list(new)
                                    for its_, new in zip((w.pcb.segments, w.pcb.vias), more))
        view = make_local_window(view, cx, cy, half, half_y)
        config, at = replace(w.config, grid_step=step), GridCoord(step)
        on = _pristine_rescue_map(view, SimpleNamespace(), config, net_id, None, None) if lifted else build_base_obstacle_map(view, config, [net_id])
        x0, y0, x1, y1 = view.board_info.board_bounds
        (i0, j0), (i1, j1) = at.to_grid(x0, y0), at.to_grid(x1, y1)
        side = [(i, j) for i in range(i0 - 1, i1 + 2) for j in (j0 - 1, j1 + 1)] + [(i, j) for i in (i0 - 1, i1 + 1) for j in range(j0, j1 + 1)]
        on.add_static_blocked_cells_batch(np.array([(i, j, k) for i, j in side for k in range(len(w.layers))], np.int32))
        return on, view, config, at, lambda cells: [c for c in cells if i0 <= c[0] <= i1 and j0 <= c[1] <= j1]

    def pockets(self, net_id):
        """[(a piece of the net that stands in a pocket, the closed cells round it)]: last_word's first half"""
        self.in_step()
        its, router = self.of.pieces(net_id), self.of.router(net_id)
        if net_id in self.of.pins:          # (a pin of a net with a pour: what meet says of it)
            return [(its[0], [])] if its and not self.ways(net_id)[1] else []

        def pocket(p):
            path, seen, closed = router.route_with_frontier(self.map, p.ends, [c for q in its if q is not p for c in q.ends], LOOK)
            return (p, closed) if path is None and seen < LOOK else None
        if len(its) < 2:
            return []
        return [q for q in self._asked(net_id, self.map, lambda: [pocket(p) for p in its if not p.around]) if q and self._way_out(net_id, q[0], its) is None]

    def last_word(self, net_id, why=True):
        """([(a piece of the net, the closed cells round it)], (a piece, one it never meets, the closed cells between) or None): WHAT NO ORDER OF ROUTING
        JOINS, past what no later step moves; neither where all its pieces may meet. A piece in a pocket: a search from it alone ends before it has seen
        another piece of the net, on the run's grid and, where a gap or a via may fit that the run's grid rounds away, REACH round it on the finest. Or
        two rooms with a wall between them, a slot across the board, pairs from edge to edge: asked of a net without a pour, on the run's grid and
        in the widest window the rescue looks in. Of a net that a rule of the board allows no via, two on layers that none of its pieces links: no search tells
        more. WHY: with the cells that close two rooms, for which each is gone through; without it only that there are such two"""
        from net_keepouts import stamp, via_ban_rule
        w, its, router = self.of, self.of.pieces(net_id), self.of.router(net_id)
        apart = self._on_layers_apart(its) if via_ban_rule(w.pcb, net_id) else None
        if apart:
            return [], (*apart, [])
        shut = self.pockets(net_id)
        if len(its) < 2:
            return [], None
        costs = w.costs(net_id)
        if shut or net_id in w.poured or self._asked(net_id, self.map, lambda: self._rooms(self.map, router, its, costs, False)) is None:
            return shut, None
        # (the map here holds a via a little farther off a pad than the router does, and has walls that are none to this one net: the router's own is asked)
        x0, y0, x1, y1 = w.pcb.board_info.board_bounds
        on, view, config, _grid, _inside = self._window(net_id, (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2, w.config.grid_step, lifted=True)
        with stamp(on, view, (net_id,), config), _ends_marked(on, (p.cells for p in its)):
            rooms = self._rooms(on, router, its, costs, why)
        return [], None if rooms is None or self._joined(net_id, *rooms[:2]) else (rooms[0][0], rooms[1][0], None if rooms[2] is None else _nearest(*rooms[2:]))

    @staticmethod
    def _on_layers_apart(its):
        """(a piece, one that stands on none of its layers, nor on those of any piece it may meet), each with a pad; None where there are no such two"""
        groups = []
        for p in its:
            on = {layer for _x, _y, layer in p.cells}
            met = [g for g in groups if g[0] & on]
            groups = [g for g in groups if g not in met] + [(on.union(*(g[0] for g in met)), [*(q for g in met for q in g[1]), p])]
        named = [q[0] for _on, g in groups for q in ([p for p in g if p.pads],) if q]
        return tuple(named[:2]) if len(named) > 1 else None

    @staticmethod
    def _rooms(on, router, its, costs, why):
        """(pieces that meet, the others, none of which they do, the closed cells round the room of each, where WHY asks for them and it is not too large),
        None where all meet"""
        ends = lambda g: [c for p in g for c in p.ends]                                         # noqa: E731
        groups = [[p] for p in its]
        while len(groups) > 1:
            told = {}
            # (the smallest room ends soonest: each group is asked with a small budget before one is with the whole)
            for most, me in ((most, g) for most in (LOOK, FAR, ROOM) for g in groups):
                rest = [p for g in groups if g is not me for p in g]
                tick()
                if most > LOOK:
                    # (none ended at the first look: which of them are apart from the others, and how large their rooms are, the map says)
                    if id(me) not in told:
                        told[id(me)] = open_ground.between(on, ends(me), ends(rest), costs)
                    joined, room, _ = told[id(me)]
                    if not joined and not why:
                        return me, rest, None, None
                    if not joined and room >= most:
                        continue
                path, seen, closed = router.route_with_frontier(on, ends(me), ends(rest), most)
                if path is not None:
                    met = next(g for g in groups if g is not me and any(tuple(c) in p.cells for c in (path[0], path[-1]) for p in g))
                    groups = [g for g in groups if g is not me and g is not met] + [me + met]
                    break
                if seen < most:
                    return me, rest, closed, router.route_with_frontier(on, ends(rest), [], ROOM)[2]
            else:
                # (rooms too large to go through for what closes them)
                me = min((g for g in groups if not told[id(g)][0]), key=lambda g: told[id(g)][1], default=None)
                return me and (me, [p for g in groups if g is not me for p in g], None, None)
        return None

    def _joined(self, net_id, me, rest):
        """whether those two groups of pieces may meet on the finer grid, in the widest window the rescue looks in"""
        from net_keepouts import stamp
        from net_rescue import _closest_pair, gap_window
        w = self.of
        gap = _closest_pair(*([q for p in g for q in p.at] for g in (me, rest)))
        cx, cy, half, half_y, step = gap_window(gap, w.config, fit_gap=True)
        on, view, config, grid, inside = self._window(net_id, cx, cy, half, half_y, step, lifted=True)
        cells = [[tuple(map(inside, w.cells(p, grid, view.board_info.board_bounds))) for p in g] for g in (me, rest)]
        with stamp(on, view, (net_id,), config), _ends_marked(on, (all_ for g in cells for all_, _some in g)):
            a, b = ([c for _all, some in g for c in some] for g in cells)
            return open_ground.between(on, a, b, w.costs(net_id))[0]

    def _way_out(self, net_id, piece, its, more=((), ()), room=None):
        """the way a route comes out of that piece's pocket on the rescue's finer grid, told on the run's: to another piece of the net, or REACH from its pads. With the copper
        `more` laid as well. None where it does not, () where it stands in no pocket. ROOM ((x0, y0), (x1, y1)): out of that square, not the one REACH round it"""
        from net_keepouts import stamp
        w, step, net_id = self.of, min(self.of.config.grid_step, defaults.RESCUE_GRID_STEP), self.of.net(net_id)
        (x0, y0), (x1, y1) = _around(piece) if room is None else room
        # (the ground beside a window's side is closed as beside the board's edge: the window is that much wider)
        side = max(w.config.board_edge_clearance, w.config.clearance) + w.config.track_width + 4 * step
        half, half_y = (x1 - x0) / 2 + side, (y1 - y0) / 2 + side
        if 4 * half * half_y > LONG:
            return ()
        on, view, config, grid, inside = self._window(net_id, (x0 + x1) / 2, (y0 + y1) / 2, half, half_y, step, more, lifted=True)
        (i0, j0), (i1, j1) = grid.to_grid(x0, y0), grid.to_grid(x1, y1)
        ring = [(i, j) for i in range(i0, i1 + 1) for j in (j0, j1)] + [(i, j) for i in (i0, i1) for j in range(j0 + 1, j1)]
        box = view.board_info.board_bounds
        all_, mine = map(inside, w.cells(piece, grid, box))
        others = [tuple(map(inside, w.cells(p, grid, box))) for p in its if p is not piece]
        with stamp(on, view, (net_id,), config):
            out = [(i, j, k) for i, j in inside(ring) for k in range(len(w.layers)) if not on.is_blocked(i, j, k)]
            out += [c for _all, some in others for c in some]
            if not out:
                return None
            with _ends_marked(on, [all_] + [a for a, _some in others]):
                path, seen, _closed = w.router(net_id).route_with_frontier(on, mine, out, FAR)
        return w.told(path, step) if path is not None else () if seen >= FAR else None

    def _dead_end(self, net_id, path, more):
        """whether that way out of a pin of a net with a pour, REACH from it, comes to nothing: it stays on the pin's layer, and the room it leads into ends farther on without
        a place for a via or a via of the net. Between two pairs that close up 2.3 mm from a connector its ground pin had such a way, and shipped open"""
        its = self.of.pieces(net_id)
        if not path or len({c[2] for c in path}) > 1 or path[-1] in its[1].cells:
            return False
        every = [c for r in self.of._hangs(self.of.net(net_id))[2] for c in self.of.cells(SimpleNamespace(runs=[r], pads=[]), self.of.coord)[1]]
        on, seen, closed = self._asked(net_id, self.map, lambda: self.of.router(net_id).route_with_frontier(self.map, its[0].ends + [path[-1]], every, LOOK))
        if on is not None or seen >= LOOK or not closed:
            return False
        # (a via may fit that the run's grid rounds away: the whole room is looked at on the finer one)
        at = np.array([self.of.coord.to_float(*c[:2]) for c in closed])
        return self._way_out(net_id, its[0], its, more, (at.min(0), at.max(0))) is None

    def _finer(self, net_id, me, rest, more):
        """a way between those two groups of its pieces on the rescue's finer grid, in the window it retries their gap in, told on the run's: a fit too exact for any
        point of the run's grid holds one of that. With the copper `more` (tracks, vias) laid as well. None where there is none either"""
        from net_keepouts import stamp
        from net_rescue import _closest_pair, gap_window
        w, its = self.of, self.of.pieces(net_id)
        gap = _closest_pair(*([q for i in g for q in its[i].at] for g in (me, rest)))
        cx, cy, half, half_y, step = gap_window(gap, w.config)
        if step >= w.config.grid_step:
            return None
        on, view, config, at, inside = self._window(net_id, cx, cy, half, half_y, step, more)
        ends = [[(inside(all_), inside(some)) for i in g for all_, some in (w.cells(its[i], at, view.board_info.board_bounds),)] for g in (me, rest)]
        with stamp(on, view, (net_id,), config), _ends_marked(on, (all_ for g in ends for all_, _some in g)):
            some = [[c for _all, some in g for c in some] for g in ends]
            path = self._search(on, w.router(net_id), *some) if all(some) else None
        return None if path is None else w.told(path, step)

    def meet(self, net_id, known=(), more=((), ())):
        """([the groups its pieces fall in, each a set of their numbers], [the ways (i, j, path) that join them]): `known` ways taken as they are, the rest looked for;
        `more`: the copper laid on the map beyond the board's. Of a pin of a net with a pour: the pin and the ground round it, and its way out"""
        its, ways, router = self.of.pieces(net_id), list(known), self.of.router(net_id)
        if net_id in self.of.pins:
            if not ways:
                path = self._asked(net_id, self.map, lambda: self._search(self.map, router, its[0].ends, its[1].ends))
                path = self._way_out(net_id, its[0], its, more) if path is None else path
                ways = [] if path is None or self._dead_end(net_id, path, more) else [(0, 1, path)]
            return ([{0, 1}] if ways else [{0}, {1}]), ways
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

        def in_a_pocket(me, rest):
            path, seen, _closed = router.route_with_frontier(self.map, cells(me), cells(rest), LOOK)
            return path is None and seen < LOOK and (not self.of.finer or self._finer(net_id, me, rest, more) is None)

        def look():
            done, left = [], set(group)
            while left:
                me = group[min(left)]
                rest = left - me
                path = self._search(self.map, router, cells(me), cells(rest)) if rest else None
                fine = self._finer(net_id, me, rest, more) if rest and path is None and self.of.finer else None
                if path is None and fine is None:   # (no way on: a group of its own)
                    done.append(me)
                    left = rest
                elif path or fine:
                    ways.append((piece[path[0]], piece[path[-1]], path) if path else (*self._ends(its, me, rest, fine), fine))
                    join(*ways[-1][:2])
                else:                               # (too far for a search to tell. In no pocket: taken as joined, but for those of the others that stand in one)
                    shut = [g for g in {min(group[j]): group[j] for j in sorted(rest)}.values() if in_a_pocket(g, left - g)]
                    rest = rest.difference(*shut)
                    ways.extend((min(me), j, ()) for j in rest)
                    return done + shut + [me | rest]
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
        self.know([net_id])
        return self.found[net_id]

    def know(self, nets):
        """`found` holds meet's answer for each of those `nets` for the board as it is now. The copper of a net is taken off the map once for all that is asked of it:
        beside a connector that is each of its ground pins, and the ground of a large board has the cells of thousands of pads"""
        self.in_step()
        new = defaultdict(list)
        for n in nets:
            self.of.pieces(n)
            if n not in self.found:
                new[self.of.net(n)].append(n)
        if self.good:
            self.of.stands.know([n for its in new.values() for n in its if n not in self.of.pins])
        for net_id, its in new.items():
            entry = self.laid[net_id][1]
            remove_net_obstacles_from_cache(self.map, entry)
            self.lifted = net_id
            try:
                for n in its:                       # (a way past all copper is one past what stays)
                    self.found[n] = self.meet(n, self.of.stands.found[n][1] if self.good and n not in self.of.pins else ())
            finally:
                self.lifted = None
                add_net_obstacles_from_cache(self.map, entry)

    def cut(self, nets, more, new, ways_past=None):
        """([(net, the way (i, j, path) lost)] of `nets`, with the copper `more` (its entries `new`, {net: entry}) laid as well: two pieces that could meet and then cannot,
        {net: the ways it has then}). `ways_past`: those it has then past all copper"""
        out, then, own = [], {}, {n: self.of.net(n) if self.of.net(n) in new else 0 for n in nets}
        for me in sorted(set(own.values())):        # (a pair brings vias of the ground net with it: no wall to that net's own pins)
            foreign, ask = [e for n, e in new.items() if n != me], []
            fresh = self.of.map_of(foreign)
            self.know([n for n in nets if own[n] == me])
            for n in (n for n in nets if own[n] == me):
                groups, ways = self.found[n]
                lost = [w for w in ways if w[2] and _crossed(w[2], fresh)]
                if lost:
                    ask.append((n, [w for w in ways if w not in lost] + (ways_past or {}).get(n, []), lost))
            for e in foreign if ask else ():
                add_net_obstacles_from_cache(self.map, e)
            try:
                for n, free, lost in ask:
                    groups, then[n] = self.meet(n, free, more)
                    out += [(n, w) for w in lost if not any({w[0], w[1]} <= g for g in groups)]
            finally:
                for e in foreign if ask else ():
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


def _around(piece):
    """((x0, y0), (x1, y1)): the square REACH round that piece's pads, or round all of it where it has none"""
    at = np.array([(q.global_x, q.global_y) for q, _on in piece.pads] or piece.at, float)
    return at.min(0) - REACH, at.max(0) + REACH


def _nearest(cells, others):
    """those of `cells` that `others` come nearest to, a step of the grid more in each round; all of them where the two have no layer in common"""
    if not {c[2] for c in cells} & {c[2] for c in others}:
        return cells
    a, b = np.array(cells), np.array(others)
    low, high = np.minimum(a.min(0), b.min(0)) - 1, np.maximum(a.max(0), b.max(0)) + 2
    mine, theirs = (np.zeros(high - low, bool) for _ in 'ab')
    mine[tuple((a - low).T)], theirs[tuple((b - low).T)] = True, True
    while not (mine & theirs).any():
        for axis in (0, 1):
            grown = theirs.copy()
            grown[(slice(None),) * axis + (slice(1, None),)] |= theirs[(slice(None),) * axis + (slice(None, -1),)]
            grown[(slice(None),) * axis + (slice(None, -1),)] |= theirs[(slice(None),) * axis + (slice(1, None),)]
            theirs = grown
    return [tuple(int(v) for v in c) for c in np.argwhere(mine & theirs) + low]


class WaysOn:
    """...of the nets of `cache` (a run's obstacle cache: a net routed or ripped since has another entry) or, without one, of every net of the board. `stays`(): the nets
    whose copper no later step moves, besides the protected and the poured ones. `now`: asked for the step at hand, whose clearance no retry of its own goes below; `as_it_is`:
    of its search alone, at its own track and via and on its own grid, not at the finest a retry draws"""

    def __init__(self, pcb_data, config, cache=None, stays=lambda: (), now=False, as_it_is=False):
        from protected_nets import cached_protection_map
        self.pcb, self.cache, self.stays = pcb_data, cache, stays
        track, via, drill, clearance = later_sizes(pcb_data, config.track_width, config.via_size, config.via_drill, config.clearance)
        clearance = config.clearance if now else clearance
        self.finer = not as_it_is
        if as_it_is:
            track, via, drill, clearance = config.track_width, config.via_size, config.via_drill, config.clearance
        # (a net class that asks more than the run keeps it in the later steps too: such a net's ways are asked at its distance, others' round its copper)
        apart = {n: c for n, c in config.net_clearances.items() if c > config.clearance + 1e-9}
        self.config = replace(config, track_width=track, via_size=via, via_drill=drill, clearance=clearance, net_clearances=apart, classes_net_by_net=True, net_clearance_floor=clearance,
                              run_config=None, layer_widths={}, net_layer_widths={}, net_track_widths={},
                              power_net_widths={}, coplanar_net_ids=set(), coplanar_layer_widths={}, reserve_layer_widths=False, net_via_sizes={}, bga_exclusion_zones=[], pour_barriers=[],
                              layer_costs=[], via_span=None, via_span_type=None)
        self.coord, self.layers = GridCoord(config.grid_step), {name: i for i, name in enumerate(config.layers)}
        self.nets = [n for n, pads in pcb_data.pads_by_net.items() if n and len(pads) > 1 and (cache is None or n in cache)]
        self.asked = set(self.nets)
        poured, names = {z.net_id for z in getattr(pcb_data, 'zones', None) or () if z.net_id}, cached_protection_map(pcb_data)
        self.poured = poured
        self.held = poured | {n for n in self.nets if pcb_data.nets[n].name in names}
        self.stands, self.good = _Ground(self, False), _Ground(self, True)
        self._base, self._pads, self._pieces, self._hung = None, {}, {}, {}
        ours = set(self.nets) - poured
        # (the pins of a net with a pour are asked one by one, each under a number of its own below 0: {number: (net, pad)}. A plated hole has every layer)
        its = [(n, p) for n in self.nets if n in poured for p in pcb_data.pads_by_net[n] if not pad_is_plated_through(p) and p.pad_type != 'np_thru_hole']
        self.pins = {-1 - k: q for k, q in enumerate(its)}
        at = [(p.global_x, p.global_y, n) for n in ours for p in pcb_data.pads_by_net[n]] + [(p.global_x, p.global_y, n) for n, (_net, p) in self.pins.items()]
        at += [(x, y, s.net_id) for s in pcb_data.segments if s.net_id in ours for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
        self.at = np.array([q[:2] for q in at], float).reshape(-1, 2)
        self.net_at = np.array([q[2] for q in at], int)

    # ---- the maps
    def bare(self):
        """a map of what belongs to no net asked about"""
        if self._base is None:
            from obstacle_map import build_base_obstacle_map
            # (not by build_working_obstacle_map: the map it builds is the one the run's obstacle audit follows. Of a copy: the build leaves its records on the board it is given.
            # Nothing of it is ever taken off again: a bit a cell)
            self._base = build_base_obstacle_map(copy(self.pcb), self.config, self.nets, static_base=True)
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
        c = self.config
        return GridRouter(via_cost=c.via_cost_units(), h_weight=weight or c.heuristic_weight, turn_cost=c.turn_cost, via_proximity_cost=0, layer_costs=self.costs(net_id))

    def costs(self, net_id):
        """what each layer costs that net, less than nothing where it may not run"""
        from net_keepouts import config_for_nets
        return config_for_nets(self.pcb, (self.net(net_id),), self.config).get_layer_costs()

    # ---- what there is to ask for
    def net(self, n):
        """the net that number asks about: itself, or the one of a pin of a net with a pour"""
        return self.pins[n][0] if n in self.pins else n

    def called(self, n):
        """...in words"""
        name = self.pcb.nets[self.net(n)].name
        return f'{name} at {self.pins[n][1].component_ref}.{self.pins[n][1].pad_number}' if n in self.pins else name

    def told(self, path, step):
        """a path on a grid of `step`, told on the run's"""
        k = step / self.config.grid_step
        out = [(round(x * k), round(y * k), layer) for x, y, layer in path]
        return [c for i, c in enumerate(out) if not i or c != out[i - 1]]

    def pieces(self, net_id):
        """[the pieces of the net], none where it is whole, by the connectivity the graders read: each its points `at` (mm), its `cells` and the `ends` a search is given (`cells`(), below).
        Of a pin of a net with a pour: _pin"""
        key, got = self.cache.get(self.net(net_id)) if self.cache is not None else None, self._pieces.get(net_id)
        if got is None or got[0] is not key:
            got = self._pieces[net_id] = key, self._pin(net_id) if net_id in self.pins else self._parts(net_id)
            self.stands.found.pop(net_id, None)
            self.good.found.pop(net_id, None)
        return got[1]

    def _parts(self, net_id):
        its = self._groups(net_id, [z for z in getattr(self.pcb, 'zones', None) or () if z.net_id == net_id])
        for p in its:
            p.cells, p.ends = self.cells(p, self.coord)
            p.at = [q for points, _on in p.runs for q in points]
        its = [p for p in its if p.cells]
        return its if len(its) > 1 else []

    def _pin(self, n):
        """[the pin with the tracks that hang on it, the ground its way out leads to]: the vias and plated holes of its net within REACH, and the sides of the square that far
        round it. None where such a via or hole hangs on it already"""
        of, _first, barrels = self._hangs(self.net(n))
        me = of[n]
        if me is None or me.barrels:
            return []
        me.cells, me.ends = self.cells(me, self.coord)
        me.at = [q for points, _on in me.runs for q in points]
        (x0, y0), (x1, y1) = _around(me)
        out = SimpleNamespace(net_id=me.net_id, runs=[r for r in barrels if x0 <= r[0][0][0] <= x1 and y0 <= r[0][0][1] <= y1], pads=[], around=True)
        out.cells, out.ends = self.cells(out, self.coord)
        out.at = [q for points, _on in out.runs for q in points]
        (i0, j0), (i1, j1) = self.coord.to_grid(x0, y0), self.coord.to_grid(x1, y1)
        side = [(i, j) for i in range(i0, i1 + 1, 4) for j in (j0, j1)] + [(i, j) for i in (i0, i1) for j in range(j0, j1 + 1, 4)]
        # (not among its `cells`: a search may stand on those whatever stands beside, on these only where they are free)
        out.ends += [(i, j, k) for i, j in side for k in self.layers.values()]
        return [me, out] if me.cells else []

    def _hangs(self, net_id):
        """({pin of that net: what hangs together with it by tracks and vias alone}, {the same: the first pin of it, asked for all}, [the net's vias and plated holes])"""
        key, got = self.cache.get(net_id) if self.cache is not None else None, self._hung.get(net_id)
        if got is None or got[0] is not key:
            its = self._groups(net_id, [])
            by = {id(pad): p for p in its for pad, _on in p.pads}
            of = {n: by.get(id(pad)) for n, (net, pad) in self.pins.items() if net == net_id}
            heads = {}
            first = {n: heads.setdefault(id(p), n) for n, p in of.items()}
            got = self._hung[net_id] = key, (of, first, [r for p in its for r in p.barrels])
        return got[1]

    def _groups(self, net_id, pours):
        """[what of the net hangs together, by the connectivity the graders read, with these pours of it]; none where all of it does and there are pours"""
        from check_connected import check_net_connectivity
        from net_queries import expand_pad_layers
        from connectivity import UnionFind, via_copper_layers
        pads = list(self.pcb.pads_by_net.get(net_id, ()))
        segs, vias = ([o for o in its if o.net_id == net_id] for its in (self.pcb.segments, self.pcb.vias))
        got = check_net_connectivity(net_id, segs, vias, pads, pours, return_graph=True, pcb_data=self.pcb)
        if got['connected'] and (pours or net_id not in self.poured):
            return []
        g, uf, step = got['graph'], UnionFind(), self.config.grid_step
        for a, b in g['edges']:
            uf.union(a, b)
        parts, every = {}, list(self.layers)

        def take(node, points, names, barrel=False):
            if node is not None:
                p = parts.setdefault(uf.find(node), SimpleNamespace(net_id=net_id, runs=[], pads=[], barrels=[], around=False))
                on = [self.layers[name] for name in names if name in self.layers]
                p.runs.append((points, on))
                if barrel:
                    p.barrels.append((points, on))
                return p, on
        for i, pad in enumerate(pads):
            through = pad_is_plated_through(pad)
            got = take(g['pad_index_repr'].get(i), [(pad.global_x, pad.global_y)], every if through else expand_pad_layers(pad.layers, every), through)
            if got:
                got[0].pads.append((pad, got[1]))
        for i, s in enumerate(segs):
            n = max(1, int(np.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / step))
            take(2 * i, [(s.start_x + (s.end_x - s.start_x) * k / n, s.start_y + (s.end_y - s.start_y) * k / n) for k in range(n + 1)], [s.layer])
        for i, v in enumerate(vias):
            take(g['via_index_repr'].get(i), [(v.x, v.y)], via_copper_layers(v, every), True)
        return list(parts.values())

    @staticmethod
    def cells(piece, coord, box=None):
        """({(x, y, layer)}: where a route may set out from that piece on the grid `coord`: along its tracks, at its vias, and from its pads -- their middles and the points along
        their edges, one of which every way off a pad or onto it goes over --, [those a search is given: a millimetre apart along a track, a dozen round a pad. It walks along
        the rest]); for who looks into a window of the board alone, BOX (mm), without the pads that do not reach into it"""
        from check_drc import point_to_pad_distance
        step, out, some = coord.grid_step, set(), set()
        for points, on in piece.runs:
            its, k = [coord.to_grid(x, y) for x, y in points], max(1, round(1.0 / step))
            out.update((*c, layer) for c in its for layer in on)
            some.update((*c, layer) for c in its[::k] + its[-1:] for layer in on)
        for pad, on in piece.pads:
            h = max(pad.size_x, pad.size_y) / 2
            if box and (max(box[0] - pad.global_x, pad.global_x - box[2]) > h + step or max(box[1] - pad.global_y, pad.global_y - box[3]) > h + step):
                continue
            (x0, y0), (x1, y1) = (coord.to_grid(pad.global_x + k * h, pad.global_y + k * h) for k in (-1, 1))
            its = {(x, y) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1) if point_to_pad_distance(x * step, y * step, pad) <= 0}
            rim = sorted((c for c in its if any((c[0] + dx, c[1] + dy) not in its for dx in (-1, 0, 1) for dy in (-1, 0, 1))),
                         key=lambda c: np.arctan2(c[1] * step - pad.global_y, c[0] * step - pad.global_x))
            out.update((*c, layer) for c in rim for layer in on)
            some.update((*c, layer) for c in rim[::max(1, len(rim) // 12)] for layer in on)
        return out, sorted(some)

    def staying(self, item):
        """a track or via no later step moves, in words: its net's name and why it stays"""
        name = self.pcb.nets[item.net_id].name if item.net_id in self.pcb.nets else 'no net'
        poured = item.net_id in {z.net_id for z in getattr(self.pcb, 'zones', None) or ()}
        return f"{name} ({'locked' if is_immutable_copper(item) else 'a net with a pour' if poured else 'protected'})"

    def near(self, segments, vias, but=()):
        """[the nets not whole with a pad or an end within REACH of that copper], none of `but`, and the pins there of nets with a pour that nothing joins to it yet"""
        if not len(self.at) or not (segments or vias):
            return []
        its = set(self.net_at[_off(self.at, segments, vias) <= REACH].tolist()) - set(but)
        return [n for n in sorted({self._hangs(self.net(n))[1][n] if n in self.pins else n for n in its}) if self.pieces(n)]

    # ---- the question
    def apart(self, net_id, good=True, afresh=False):
        """[[the pieces of the net that can still meet], ..] past what no later step moves (`good`) or past all copper: one group unless the board cuts it apart, none where it is whole.
        `afresh`: whatever was found of it before, for copper may have been taken up since"""
        for ground in (self.stands, self.good) if afresh else ():
            ground.found.pop(net_id, None)
        its = self.pieces(net_id)
        return [[its[i] for i in sorted(g)] for g in (self.good if good else self.stands).ways(net_id)[0]] if its else []

    def cut_by(self, segments, vias, but=()):
        """[(net, the way (i, j, path) lost, whether for good)] of the ways that copper would cut, no other left: two pieces of a net still to be routed that could meet and
        then cannot. Of no net in `but`"""
        nets = self.near(segments, vias, but)
        if not nets:
            return []
        new = self._entries(segments, vias)
        now, then = self.stands.cut([n for n in nets if n not in self.pins], (segments, vias), new)
        cut = [(n, way, True) for n, way in self.good.cut(nets, (segments, vias), new, then)[0]] + [(n, way, False) for n, way in now]
        return [q for k, q in enumerate(cut) if not any(q[0] == o[0] and {*q[1][:2]} == {*o[1][:2]} for o in cut[:k])]        # (cut for good: named so alone)

    def _entries(self, segments, vias):
        return {n: entry_of(self.pcb, self.config, n, [s for s in segments if s.net_id == n], [v for v in vias if v.net_id == n]) for n in sorted({o.net_id for o in [*segments, *vias]})}

    def to_hold(self, cut, segments, vias, but=()):
        """[(net, tracks, vias)]: a way for each of those `cut` by that copper, as its net's route would lay it: past the copper `but` [(tracks, vias)] and where that copper
        comes out of its own ends only where nothing else is left, clear of the ways before it, and only as far as it runs within REACH of what cuts it"""
        new, reach = self._entries(segments, vias), self.coord.to_grid_dist(REACH)
        own = [entry_of(self.pcb, self.config, n, self._launches(n, [s for s in segments if s.net_id == n]), []) for n in sorted({o.net_id for o in segments})]
        dear = np.concatenate([np.empty((0, 3), int)] + [_cache_cells_and_vias(e)[0] for e in own + [e for tracks, more in but for e in self._entries(tracks, more).values()]])
        dear = np.unique(dear, axis=0)
        dear = np.stack([dear[:, 2], dear[:, 0], dear[:, 1], np.full(len(dear), crossing_price(self.config))], 1).astype(np.int32)
        out = []
        for n, way, good in cut:
            path = (self.good if good else self.stands).way_round(n, way, dear, [e for m, tracks, more in out if m != n for e in self._entries(tracks, more).values()])
            cuts = self.map_of(e for m, e in new.items() if m != self.net(n))
            on, runs = sorted({j for k in _crossings(path, cuts) for j in range(max(0, k - reach), min(len(path), k + reach + 1))}), []
            for before, k in zip([None, *on], on):
                if before != k - 1:
                    runs.append([])
                runs[-1].append(path[k])
            out.append((n, *self.as_copper(self.net(n), runs)))
        return [(self.net(n), tracks, more) for n, tracks, more in out]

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
            its = replace(its, cell_columns=its.cell_columns[:0], blocked_cell_spans=its.blocked_cell_spans[:0])
        add_net_obstacles_from_cache(obstacles, its)


@contextmanager
def _of_file(board, nets, track, via, drill, clearance, grid, own_rules=False, nearer=None):
    """(a board file, the config of a route pass at those sizes), to be asked about those NETS. OWN_RULES: the passes keep the board's own rules
    (fab_tiers.keeps_board_rules, installed for this process), its distance of copper from holes too. NEARER: the nets of the classes that ask more
    clearance (list_nets.classes_that_ask_more) keep it, but for these, by name, which come as near as any other; None: no class is asked about"""
    from fix_kicad_drc_settings import effective_board_edge_clearance
    from kicad_dru import install_layer_clearances, install_track_clearances
    from kicad_parser import parse_kicad_pcb
    from list_nets import board_floor
    from net_keepouts import attach
    from routing_config import GridRouteConfig
    pcb = parse_kicad_pcb(board)
    config = GridRouteConfig(track_width=track, via_size=via, via_drill=drill, clearance=clearance, grid_step=grid, layers=list(pcb.board_info.copper_layers),
                             board_edge_clearance=effective_board_edge_clearance(board, 0.0), hole_to_hole_clearance=board_floor(board, 'hole_to_hole', fallback=defaults.HOLE_TO_HOLE_CLEARANCE)[0])
    if own_rules:
        from fab_tiers import set_policy_from_args
        with redirect_stdout(StringIO()):
            set_policy_from_args(SimpleNamespace(escalation='board', clearance=clearance), board)
    with rules_said.quietly():
        install_layer_clearances(config, None, board, pcb, net_keepouts=True)
        install_track_clearances(config, None, board, pcb, routed_net_ids=[i for i, n in pcb.nets.items() if n.name in nets])
    if nearer is not None:
        from list_nets import classes_that_ask_more
        its = classes_that_ask_more(board, {i: n.name for i, n in pcb.nets.items() if n.name and len(n.pads) > 1})
        asked = {n: r['clearance'] for r in its.values() for n in r['nets'] if n not in nearer}
        config.set_net_clearances({i: asked[n.name] for i, n in pcb.nets.items() if n.name in asked}, pcb.nets, net_by_net=True)
    # (what a rule of the board keeps a net from. A region that no rule makes is let be: a later step may give it up)
    attach(pcb, [k for k in getattr(config.rules, 'net_keepouts', None) or () if k.get('rule') or k.get('edge_band')])
    with lifted(pcb):                   # (another pad's mask opening is no wall: a gap with no other way is closed through one)
        yield pcb, config


def ways_from(board, nets, pairs=(), last=False, since=None, tried=False, **sizes):
    """{'way': [of those NETS of a board file the ones that have a way ON IT at those SIZES, all their pieces], 'without': [[P, N, [[x, y]]], ..], 'ground': {net: [[x, y], ..]}}: MAY A
    PASS GO ON FROM THIS BOARD? One that starts there joins a net that has a way on it as it stands, and as good as never one that has none.
    'ground': a net that other tracks shut in has one with those round its pads away (geometry_utils.stretch): whose, round which pads. The router lifts one net for another, and round such
    a pad several have to move at once: taken up together they are planned together, the shut-in net with them. None that the board SINCE has as well: those were not laid by the chain.
    'without': pieces of a net that cannot meet may do so without the stretch of a pair that stands
    round a pad of theirs: of PAIRS, [(P, N)] by name, those with copper that near it are asked for theirs, the nearest first, then all together: whose stretch, round which pad.
    That is asked for a net that has no way past what no pass moves either, those pairs whole; with LAST, no other pass being left, for any net: where other tracks are in its way as well
    as the pair, the step laid anew joined one in two with the pair whole.
    TRIED: every pass left these nets open. One that has a way on the board as it stands was not joined by it, and is given the ground round its loose pads all the same, with LAST the
    stretch of the nearest pair there.
    'of', where more than one net is given ground: that of each by itself, {the net: its 'ground'}"""
    out = {'way': [], 'without': [], 'ground': {}}
    with _of_file(board, nets, **sizes) as (pcb, config):
        marks = dict.fromkeys(pcb.pads_by_net, 0)       # ({net: a mark, another once its copper has changed}: the maps look at that net again)
        ids = {pcb.nets[n].name: n for n in pcb.pads_by_net if n}
        theirs = {ids[n] for pair in pairs for n in pair if n in ids}
        ways = WaysOn(pcb, config, marks, stays=lambda: theirs, now=True)
        mine, drawn = [n for n in ways.nets if pcb.nets[n].name in nets], set()
        if since:
            from kicad_parser import parse_kicad_pcb
            first = parse_kicad_pcb(since)
            drawn = {o.uuid for o in [*first.segments, *first.vias] if o.uuid}
        asks, told = iter(range(ASKS)), {}
        first, touched = (pcb.segments, pcb.vias), set()

        def rooms(n):
            """the groups of the net's pieces that can meet past all copper there is now, asked once of the same copper: what is put back is the two lists there were"""
            now = pcb.segments, pcb.vias
            key = n, *map(id, now)
            if key not in told:
                told[key] = now, ways.apart(n, good=False, afresh=True)
            return told[key][1]

        def lay(segments, vias, its):
            pcb.segments, pcb.vias = segments, vias
            touched.update(its)
            for n in its:
                marks[n] += 1

        def given(n, at, left):
            """a stretch of a pair round that pad is off the board, where fewer than LEFT groups of the net's pieces are apart without it"""
            near = []
            for pair in pairs:
                segs, vias = ([o for o in lst if o.net_id in (ids.get(pair[0]), ids.get(pair[1]))] for lst in (pcb.segments, pcb.vias))
                far = _off(np.array([at], float), segs, vias)[0] if segs or vias else np.inf
                near += [(far, pair, segs, vias)] if far < defaults.GIVE_WAY_REACH else []
            near.sort(key=lambda q: q[:2])
            for group in [[q] for q in near[:TRIES]] + ([near] if len(near) > 1 else []):
                if next(asks, None) is None:
                    return
                was = pcb.segments, pcb.vias
                gone, more, kept = stretch([at], [s for q in group for s in q[2]], [v for q in group for v in q[3]])
                away, own = {id(o) for o in [*gone, *more]}, {o.net_id for o in [*gone, *more]}
                lay([s for s in pcb.segments if id(s) not in away] + sum(kept, []), [v for v in pcb.vias if id(v) not in away], own)
                if len(rooms(n)) < max(left, 2):
                    out['without'] += [[*q[1], [[round(at[0], 4), round(at[1], 4)]]] for q in group]
                    return
                lay(*was, own)

        def shut(n):
            """where the pads are of the net's groups that cannot meet, but for a large one: that is where the others have to get to. Where all can, of its pieces"""
            its = rooms(n)
            groups = sorted(([(q.global_x, q.global_y) for p in g for q, _on in p.pads] for g in (its if len(its) > 1 else [[p] for p in ways.pieces(n)])), key=len)
            return [at for g in groups if len(g) <= FEW for at in g]

        def cleared(n, ground):
            """the ground round those pads is off the board, where the net has its way then, and noted in GROUND: the tracks and vias of nets a pass may lay elsewhere (none with a locked one is among them)"""
            at, own, was = shut(n), {}, (pcb.segments, pcb.vias)
            for o in [*pcb.segments, *pcb.vias] if at else ():
                if o.net_id and o.net_id not in ways.held | theirs and o.net_id not in mine and o.uuid not in drawn:
                    own.setdefault(o.net_id, ([], []))[hasattr(o, 'drill')].append(o)
            its = {m: stretch(at, *q) for m, q in own.items() if _off(np.array(at, float), *q).min() < defaults.GIVE_WAY_REACH}
            away = {id(o) for q in its.values() for o in [*q[0], *q[1]]}
            lay([s for s in pcb.segments if id(s) not in away] + [s for q in its.values() for k in q[2] for s in k], [v for v in pcb.vias if id(v) not in away], its)
            if len(rooms(n)) > 1:
                return lay(*was, its)
            for m in its:
                ground.setdefault(pcb.nets[m].name, []).extend([round(x, 4), round(y, 4)] for x, y in at)
            return bool(its)
        gave = []
        for n in mine:
            must, has = len(ways.apart(n)) > 1, len(rooms(n)) < 2       # (no way past what no pass moves; one on the board as it stands)
            if has and not tried:
                continue
            for at in shut(n) if pairs and (last or must) else ():
                left = len(rooms(n))
                if left < 2 and not has:
                    break
                given(n, at, left)
            if not must and (has or len(rooms(n)) > 1) and cleared(n, out['ground']):
                gave.append(n)
        out['way'] = sorted(pcb.nets[n].name for n in mine if len(rooms(n)) < 2)
        for n in gave if len(gave) > 1 else ():
            lay(*first, set(touched))
            own = {}
            if cleared(n, own):
                out.setdefault('of', {})[pcb.nets[n].name] = own
    return out


def whose_distance(board, nets, **sizes):
    """{an open net of a board file: the nets that have to come nearer}: OF WHICH NETS THE CLASS CLOSES THE LAST WAY. A net class that asks more clearance than the board's ordinary
    nets keeps it, and an open net may stand behind such a net's distance, or its own. Each of those NETS that no class keeps apart, or that is apart with every class as near as any
    other, is left out. First the net itself comes nearer, where it is of such a class; else those whose distance a way breaks that is found with all of them near, and
    of these none without which the net has its way all the same. A pass's own search is asked first, at its via and on its grid; and for a net that has no way so with every class near,
    the FINEST that a retry of the same pass draws. (A ground's last pin that only a finer via joins was let be, and the chain gave up every class of the board for it)"""
    out, near = {}, set()
    with _of_file(board, nets, nearer=(), **sizes) as (pcb, config):
        own = dict(config.net_clearances)

        def asked(these, finest):
            config.set_net_clearances({n: c for n, c in own.items() if n not in these}, pcb.nets, net_by_net=True)
            return WaysOn(pcb, config, now=finest, as_it_is=not finest)

        def meets(n, these, finest):
            ways = asked(these, finest)
            # (on the finer grid a search may end before it can tell: there only a way that was found counts)
            return len(ways.apart(n, good=False)) < 2 and (not finest or all(path for _i, _j, path in ways.stands.ways(n)[1]))

        def broken(n, finest):
            """the nets whose distance the way of N breaks that it has with every class near"""
            if not meets(n, own, finest):
                return None
            ways, held = asked(own, finest), asked((), finest)
            paths, laid = [p for _i, _j, p in ways.stands.ways(n)[1] if p], defaultdict(lambda: ([], []))
            for k, all_ in enumerate((pcb.segments, pcb.vias)):
                for o in all_:
                    laid[o.net_id][k].append(o)
            return {n} & set(own) | {m for m in own if m != n and any(
                _crossed(p, held.map_of([entry_of(pcb, held.config, m, *laid[m], pads=True)])) for p in paths)}

        def waits_for(n, finest):
            """the nets N waits for, beside those near already; None where it has no way with all of them near"""
            these = {n} if n in own and meets(n, near | {n}, finest) else broken(n, finest)
            if these is None:
                return None
            these -= near
            if not meets(n, near | these, finest):
                if finest:                                   # (a way of the finer grid, told on the run's: to look for the nets it breaks among all takes as many maps as there are)
                    return None
                these = set(own) - near
            for m in sorted(these - {n}, key=lambda m: pcb.nets[m].name) if len(these) > 1 else ():
                if meets(n, near | these - {m}, finest):
                    these.discard(m)
            return these
        for n in [n for n in pcb.pads_by_net if n and pcb.nets[n].name in nets and len(pcb.pads_by_net[n]) > 1] if own else ():
            for finest in (False, True):
                if meets(n, near, finest):
                    break
                these = waits_for(n, finest)
                if these is not None:
                    near |= these
                    out[pcb.nets[n].name] = sorted(pcb.nets[m].name for m in these)
                    break
    return out


def no_way(board, nets, **sizes):
    """{net: why, in words}: OF THOSE NETS OF A BOARD FILE, THE ONES NO ORDER OF ROUTING CLOSES. Asked of the board a route step starts from, before another pass of the step: a piece of the net stands in a pocket past
    what no pass moves -- pads, keep-outs, the board's edge, locked copper, that of protected nets and of poured ones -- at the finest sizes a pass at
    these SIZES (_of_file) draws. The copper a pass lays itself is not on that board, and its other tracks count for nothing: the next pass may lay them elsewhere"""
    from net_keepouts import via_ban_rule
    nets, out = set(nets), {}
    with _of_file(board, nets, **sizes) as (pcb, config):
        ways = WaysOn(pcb, config)
        for n in [n for n in ways.nets if pcb.nets[n].name in nets]:
            shut, rooms = ways.good.last_word(n)
            shut = [(p, closed) for p, closed in shut if p.pads]
            rule = via_ban_rule(pcb, n)
            flat = f", and the rule '{rule}' allows the net no via" if rule else ''
            if shut:
                why = [f"{_pin(p)} {_said(*walls(ways, n, p, closed))}" for p, closed in shut[:NAMED]]
                out[pcb.nets[n].name] = '; '.join(why) + (f'; and {len(shut) - NAMED} more' if len(shut) > NAMED else '') + flat
            elif rooms and rooms[0].pads and rooms[1].pads:
                a, b, closed = rooms
                areas, its = walls(ways, n, a, closed or [])
                out[pcb.nets[n].name] = (f'{_pin(a)} {_said(areas, its)}' if areas else f'{_pin(a)} and {_pin(b)} ' + (
                    'have no layer in common' if rule and closed == [] else 'stand in rooms that do not meet' + (f': between them {its}' if its else ''))) + flat
    return out


def still_apart(board, nets, **sizes):
    """{net: in how many pieces it lies on a board file, not counting those no order of routing joins (no_way)}, of those NETS: more than one where a pass may join more of it. A net with a pad that
    nothing reaches stays open whatever is routed; the other pads of it are to be joined all the same"""
    nets, out = set(nets), {}
    with _of_file(board, nets, **sizes) as (pcb, config):
        ways = WaysOn(pcb, config)
        for n in (n for n in ways.nets if pcb.nets[n].name in nets):
            shut, rooms = ways.good.last_word(n, why=False)
            out[pcb.nets[n].name] = (len(ways.pieces(n)) or 1) - sum(bool(p.pads) for p, _closed in shut) - bool(rooms)
    return out


def _pin(piece):
    p = piece.pads[0][0]
    return f'{p.component_ref}.{p.pad_number} at ({p.global_x:.2f}, {p.global_y:.2f})'


def _said(areas, its):
    return f'stands in {areas}' if areas else f'is walled in by {its}' if its else 'is walled in'


def walls(ways, net_id, piece, closed):
    """(the no-tracks areas a pad of the piece stands in, what closes those cells round its room), in words, what closes the most of them first"""
    from check_drc import point_to_pad_distance
    from net_keepouts import _expand_layers, binds
    from net_queries import expand_pad_layers
    from obstacle_map import point_in_polygon, point_to_polygon_edge_distance, point_to_segment_distance
    pcb, c = ways.pcb, ways.config
    info, half, held = pcb.board_info, c.track_width / 2, ways.held | set(ways.stays())
    ruled = [k for k in getattr(pcb, '_net_keepouts', None) or () if binds(k, pcb.nets[net_id].name)]
    areas = [(k, set(_expand_layers(k.get('layers'), c.layers))) for k in [*(info.keepouts or ()), *ruled]
             if not k.get('tracks_allowed', True) and not k.get('edge_band') and not k.get('part_clearance')]
    called = lambda k: (f"the ground the rule '{k['rule']}' keeps the net off" if k.get('rule') else f"the no-tracks area of {k['owner']}" if k.get('owner') else       # noqa: E731
                        f"the no-tracks area '{k['name']}'" if k.get('name') else 'a no-tracks area')
    within = lambda x, y, k: k.get('layer_ban') or point_in_polygon(x, y, k['polygon']) and not any(point_in_polygon(x, y, h) for h in k.get('holes') or ())       # noqa: E731
    on_it = sorted({called(k) for q, on in piece.pads for k, names in areas if within(q.global_x, q.global_y, k) and any(c.layers[i] in names for i in on)})
    x0, y0, x1, y1 = min(x for x, _y in piece.at), min(y for _x, y in piece.at), max(x for x, _y in piece.at), max(y for _x, y in piece.at)
    cells = sorted(closed)[::max(1, len(closed) // SAMPLE)]
    at = [(*ways.coord.to_float(i, j), c.layers[k]) for i, j, k in cells]
    if at:
        x0, y0, x1, y1 = min(x0, *(p[0] for p in at)), min(y0, *(p[1] for p in at)), max(x1, *(p[0] for p in at)), max(y1, *(p[1] for p in at))
    near = lambda x, y, r=0.0: x0 - 1 - r <= x <= x1 + 1 + r and y0 - 1 - r <= y <= y1 + 1 + r               # noqa: E731
    its = []            # (its words, its layers, how far off it a track's middle has to stay, the distance to it)
    for p in (p for n, pads in pcb.pads_by_net.items() if n != net_id for p in pads):
        if near(p.global_x, p.global_y, max(p.size_x, p.size_y)):
            its.append((f'pad {p.component_ref}' + (f'.{p.pad_number}' if p.pad_number else ' without a number'), set(c.layers if p.drill else expand_pad_layers(p.layers, c.layers)), half + max(c.clearance, p.local_clearance),
                        lambda x, y, p=p: point_to_pad_distance(x, y, p)))
    for s in pcb.segments:
        if s.net_id != net_id and (s.graphic or s.net_id in held or is_immutable_copper(s)) and (near(s.start_x, s.start_y, 5) or near(s.end_x, s.end_y, 5)):
            words = f'the drawn copper of {s.owner_ref}' if s.graphic and s.owner_ref else 'drawn copper' if s.graphic else ways.staying(s)
            its.append((words, {s.layer}, half + s.width / 2 + c.clearance, lambda x, y, s=s: point_to_segment_distance(x, y, s.start_x, s.start_y, s.end_x, s.end_y)))
    for v in pcb.vias:
        if v.net_id != net_id and (v.net_id in held or is_immutable_copper(v)) and near(v.x, v.y, v.size):
            its.append((ways.staying(v), set(c.layers), half + v.size / 2 + c.clearance, lambda x, y, v=v: float(np.hypot(v.x - x, v.y - y))))
    for k in (k for k in ruled if k.get('part_clearance') and not k.get('tracks_allowed', True)):
        its.append((f"the {k['clearance']:g} mm of the rule '{k['rule']}'", set(_expand_layers(k['layers'], c.layers)), half + k['clearance'],
                    lambda x, y, k=k: 0.0 if within(x, y, k) else point_to_polygon_edge_distance(x, y, k['polygon'])))
    b = info.board_bounds
    rings = [r for r in [*(info.board_outlines or ([info.board_outline] if info.board_outline else [])), *(info.board_cutouts or ())] if r] or (
        [[(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])]] if b else [])
    count = defaultdict(int)
    for x, y, layer in at:
        found = [(-1.0, called(k)) for k, names in areas if layer in names and within(x, y, k)]
        found += [(far(x, y) - due, words) for words, names, due, far in its if layer in names]
        found += [(point_to_polygon_edge_distance(x, y, r) - half - max(c.board_edge_clearance, c.clearance), "the board's edge") for r in rings]
        found = [f for f in found if f[0] <= c.grid_step]
        if found:
            count[min(found)[1]] += 1
    most = sorted(count, key=lambda k: (-count[k], k))
    most = [k for k in most if count[k] * 10 >= count[most[0]]]
    pads = [k[4:] for k in most if k.startswith('pad ')]
    its = [('the pads ' if len(pads) > 1 else 'the pad ') + ', '.join(pads[:WALLS])] if pads else []
    its += [k for k in most if not k.startswith('pad ')][:WALLS]
    return ' and '.join(on_it), ' and '.join(filter(None, [', '.join(its[:-1]), its[-1]])) if its else ''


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


def asker(state):
    """the run's WaysOn, made when it is first asked for"""
    if 'ways_on' not in state.__dict__:
        # (the pairs laid, and those still to come, which will be laid from the stubs they have. A pair's member laid as a single is no pair: a later step may take it up)
        state.__dict__['ways_on'] = WaysOn(state.pcb_data, state.config, state.net_obstacles_cache, lambda: {*state.remaining_net_ids, *(
            n for n, r in state.routed_results.items() if not (r or {}).get('se_member_fallback'))})
    return state.__dict__['ways_on']


def leave_ways_on(state, pair, config, result, again, ripped=()):
    """`result`, a pair's route about to be laid -- or the one `again()` finds, the same routing asked once more with the ways held that `result` would cut (above).
    `ripped`: the nets taken up to lay it; a failed route where it shuts one of them in for good"""
    if not _whole(result) or not state.net_obstacles_cache or result.get('ways_asked'):
        return result
    ways, pcb, (segments, vias) = asker(state), state.pcb_data, _copper(result)
    own = {pair.p_net_id, pair.n_net_id, *(o.net_id for o in (*segments, *vias))}
    cut = ways.cut_by(segments, vias, own)
    if not cut:
        return result
    names = lambda its: ', '.join(sorted({ways.called(n) + (' for good' if good else '') for n, _way, good in its}))      # noqa: E731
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
    told = state.__dict__.get('cut_apart') or {}
    return {asker(state).called(n): {'by': by, 'why': why} for n, (by, why) in told.items() if len(asker(state).apart(n, afresh=True)) > 1}


def shut_in_by(state, pair, result, away, known=None):
    """[(a net, in words, the pads of its that stand shut in)]: THE NETS THAT NO LATER STEP JOINS, as the board stands, and one would without the route `result` that a pair of the run has, or the
    stretch of it in question, of those near it: a piece of theirs
    stands in a pocket past what none moves, on the rescue's finer grid too. `away`(): the context in which that copper is off the board. None of them is a net that other
    copper keeps from its way as well, an escape of a net still to be routed: later steps lay such copper again, and joined nets that stood so. Nor one with two pieces in
    two rooms that do not meet: a step that lays a track off every grid has joined two such.
    `known`: {net: its pads that stand shut in} as the board stands, for a caller that asks of one pair after the other: a net near ten of them has the one answer"""
    if not state.net_obstacles_cache:
        return []
    known = {} if known is None else known
    ways, (segments, vias) = asker(state), _copper(result)

    def shut(n):
        return [q for p, _closed in ways.good.pockets(n) for q in ([(x.global_x, x.global_y) for x, _on in p.pads] or p.at)] if len(ways.apart(n, afresh=True)) > 1 else []
    # (no pair is still to come: the stubs of one that was given up are a single's now, like any escape)
    stays, ways.stays = ways.stays, lambda: {n for n, r in state.routed_results.items() if not (r or {}).get('se_member_fallback')}
    try:
        near = ways.near(segments, vias, {pair.p_net_id, pair.n_net_id, *(o.net_id for o in (*segments, *vias))})
        known.update((n, shut(n)) for n in near if n not in known)
        near = [(n, known[n]) for n in near if known[n]]
        if near:
            with away():
                near = [(n, at) for n, at in near if not shut(n)]
    finally:
        ways.stays = stays
    return sorted((ways.called(n), at) for n, at in near)
