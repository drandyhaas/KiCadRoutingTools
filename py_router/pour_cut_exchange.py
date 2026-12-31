"""A PIECE OF A NET THAT THIS RUN'S ROUTES CUT OFF FROM THE REST OF IT, joined by laying them again: a transaction.

A route step ends with a net open where the ground its join needs is taken: a pin between two neighbours' tracks, a pad
with a route on either side; or, of a net with a pour, a few pads that the routes ring off, with no gap between them wide
enough for the fill, so that KiCad's own refill leaves them on a piece of their own. A search through free ground finds
nothing, and one that takes up a route finds that route no way back while its neighbours stand.

So each piece is asked for TOGETHER WITH THE ROUTES IN ITS WAY:
  1. WHO THEY ARE: the cheapest way from the piece to the rest of its net over the ground of the routes that may move,
     each of which it crosses at the price of laying it again (net_rescue's search and prices): over free ground
     first, then over one route, then two. A way asked for later is dearer over the routes the ones before it crossed.
  2. THEY ARE LAID AGAIN TOGETHER, in a box about that way, at half the run's grid (box_plan). An ordinary net is planned
     with them. A net with a pour gets a NECK first, that way itself, a track at the run's width and a wall to them as any
     track is: from copper to copper, for one that ended in the pour would be gone round at its end. So does an ordinary
     net that has no way at the run's own sizes: the narrower one found is laid, and they round it. And one that no plan
     can lay (plan_together.plannable_ids: it keeps a width of its own along its whole route, or has a rule of its own).
  3. Where one of them is left with no way, those in ITS way are laid again too; one of these that has no way in the box but
     the one it had stays as it was. The least is tried first: every way with the routes it crosses alone, in a small box
     and then in larger ones, before any with more.
  4. KICAD DECIDES (kicad_oracle.kicad_unconnected, its own refill): kept is what leaves fewer links of the net missing
     and no more of any other's. Where a route laid again has cut a pour, that is given its neck in turn, and the two are
     kept as one or not at all.

What may move is this run's copper of the nets protected_nets.exchange_refusal lifts (movable_copper, laid_since): never
a matched net or a routed pair, nor locked or held copper, nor the taps of a pour, which no plan of routes reads.

It is asked twice in a route step. After the plane finalize, for the poured nets its oracle leaves in pieces: a strap
across the cut is a track through the same ring, and the custody links that follow would ask the reconciliation to
route the same gap again. And at the end, for whatever net is open then (route.py's _ask_open_nets). A step that leaves
nothing open pays nothing, and what the others pay is bounded: ASKS and ASKS_ALL.

The board file is edited in place, as the oracle edits it, and the copper taken and laid is returned in the oracle's own
keys (new_segments / new_vias / removed_segments / removed_vias, on the caller's net ids) so the GUI merges it the way it
merges the oracle's."""
from __future__ import annotations

import contextlib
import copy
import io
import math
import os
import re
import shutil
import tempfile
import time
from collections import Counter
from dataclasses import dataclass, replace
from typing import Optional

import routing_defaults as defaults
from routing_config import GridRouteConfig

#: THE ROOM ROUTES ARE LAID AGAIN IN, past the way on every side, in tracks of the run beside one another (_tracks): a
#: small box first, then larger ones. What gives way moves by a track's room or two, and what it meets by as much; and the
#: less of a route is taken up, the less of it has to find its way again: of pieces that boards kept open a box of 16
#: first joined nine where 24 and 60 alone joined seven, in half the time
BOX_TRACKS = (16, 24, 60)
#: ...and the room, in tracks as well, past a gap on every side in which a way over it is looked for
WAY_TRACKS = 24
# WHAT A QUESTION MAY COST. None of these says what is allowed, only how long is looked: where one is reached the piece is
# as open as it was and the board as it was, and what a longer look might have joined is not joined
CELLS = 1e6                # cells of a box on a layer: the larger box ends there. Where the small one holds more at half the
                           # run's grid it is planned at the run's own, and where it does so too the way is not asked
WAYS = 4                   # ways asked for a piece
MORE = 3                   # so often those in the way of a route that is left with none are laid again too
DEEPER = 1                 # so often the neck of a pour that a route laid again cut is asked for in turn
PIECES = 4                 # pieces of a net tried in vain
ASKS_ALL = 120             # searches for a way and plans in a box, together, for all that are asked for at a time
ASKS = (10, 48)            # ...and for one piece: where they do not reach for the more of each net, the fewer first (most of
                           # what is joined is joined with these), and the more for those left once every net was asked
ASKED_FOR = (8, 120)       # ways and questions for one piece that a step names by its pads
DEARER = 4                 # (a route a way crossed in vain costs the next so many times more: only the order of the ways)
LISTED = 499               # missing links KiCad's check lists at most
#: what a run's config keeps by net number and a net laid again needs: handed on by name, for the board asked about is
#: parsed anew and numbers its nets itself
BY_NET = ('power_net_widths', 'net_track_widths', 'net_layer_widths', 'netclass_width_floors', 'net_via_sizes',
          'net_priorities', 'closed_nearer', 'coplanar_net_ids')
#: ...and what only pairs have, none of which is laid here
OF_PAIRS = ('timed_pairs', 'coupled_pair_clearances', 'skew_graded_net_ids', 'intra_pair_tolerances', 'intra_pair_lanes')


def _tracks(cfg, n):
    """the room of `n` of the run's tracks beside one another, mm"""
    return n * (cfg.track_width + cfg.clearance)


def _seg_key(s):
    a = (round(s.start_x, 3), round(s.start_y, 3))
    b = (round(s.end_x, 3), round(s.end_y, 3))
    return (s.layer, min(a, b), max(a, b))


def _via_key(v):
    return (round(v.x, 3), round(v.y, 3))


def movable_copper(pcb_data, results) -> dict:
    """{net name: (segment keys, via keys)}: the copper of `results` (this run's) a transaction may move -- not copper
    the step was handed (rip_up_reroute.mark_input_copper), not locked or held copper, and only of the nets
    protected_nets.exchange_refusal lifts."""
    from kicad_parser import is_immutable_copper
    from protected_nets import exchange_refusal
    mark = getattr(pcb_data, '_input_copper', None)
    handed = mark[0] if mark else frozenset()
    out, refused = {}, {}
    for r in results or ():
        for o in list(r.get('new_segments') or ()) + list(r.get('new_vias') or ()):
            nid = getattr(o, 'net_id', None)
            if not nid or id(o) in handed or is_immutable_copper(o) or nid not in pcb_data.nets:
                continue
            if nid not in refused:
                refused[nid] = bool(exchange_refusal(pcb_data, nid))
            if refused[nid]:
                continue
            segs, vias = out.setdefault(pcb_data.nets[nid].name, (set(), set()))
            if hasattr(o, 'start_x'):
                segs.add(_seg_key(o))
            else:
                vias.add(_via_key(o))
    if mark:
        # (the file is read by key: a key the step was handed stays, whichever object carries it now)
        for o in tuple(mark[1]) + tuple(mark[2]):
            nm = pcb_data.nets[o.net_id].name if o.net_id in pcb_data.nets else None
            if nm in out:
                out[nm][0 if hasattr(o, 'start_x') else 1].discard(
                    _seg_key(o) if hasattr(o, 'start_x') else _via_key(o))
    return {n: sv for n, sv in out.items() if sv[0] or sv[1]}


def laid_since(pcb_data, before, open_before) -> dict:
    """movable_copper's map read off two boards: the copper of `pcb_data` that the board `before`, which the step was
    given, has not -- and of a net in `open_before` (its names) the copper it had there too: the escapes and stubs of a net
    the step was given to route, which go with its route as the step's own trim takes the ones a route left unused. (Which
    nets have to stay is read off `before`, beside which its project lies)"""
    from protected_nets import exchange_refusal
    name = lambda pcb, o: pcb.nets[o.net_id].name if o.net_id in pcb.nets else ''                        # noqa: E731
    key = lambda o: _via_key(o) if hasattr(o, 'drill') else _seg_key(o)                                 # noqa: E731
    had = {(name(before, o), key(o)) for o in list(before.segments) + list(before.vias)}
    ids, out, refused = {n.name: i for i, n in before.nets.items()}, {}, {}
    for o in list(pcb_data.segments) + list(pcb_data.vias):
        n = name(pcb_data, o)
        if not n or getattr(o, 'graphic', False) or (n, key(o)) in had and n not in open_before:
            continue
        if n not in refused:
            refused[n] = bool(exchange_refusal(before, ids.get(n)))
        if not refused[n]:
            out.setdefault(n, (set(), set()))[1 if hasattr(o, 'drill') else 0].add(key(o))
    return out


def by_name(config, nets):
    """the run's config for a board parsed anew -> (it with nothing keyed by net but the class map, which has its own way;
    {field of BY_NET: {net name: value}}); `nets`: the run's"""
    maps = {}
    for field in BY_NET:
        held = getattr(config, field) or {}
        named = {nets[n].name: held[n] if isinstance(held, dict) else True for n in held if n in nets}
        if named:
            maps[field] = named
    empty = GridRouteConfig()
    return replace(config, **{field: getattr(empty, field) for field in BY_NET + OF_PAIRS}), maps


def _quiet(fn, *a, **kw):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return fn(*a, **kw)


def _clusters(pcb, net_id, islands):
    """KiCad-truth clusters of the net that hold a pad (kicad_exact_fill.exact_clusters), largest first by pads."""
    from kicad_exact_fill import exact_clusters
    cl = [c for c in _quiet(exact_clusters, pcb, net_id, islands) if c.get('has_pads')]
    return sorted(cl, key=lambda c: -len(c.get('pads') or ()))


def _net_islands(isl, name):
    return [(layer, poly) for (n, layer), polys in (isl or {}).items() if n == name for poly in polys]


def _stage(board_file, tmpdir, content):
    """`content` written as a board in `tmpdir` with `board_file`'s siblings -> its path"""
    stem = os.path.splitext(os.path.basename(board_file))[0]
    dst = os.path.join(tmpdir, stem + '.kicad_pcb')
    with open(dst, 'w', encoding='utf-8') as f:
        f.write(content)
    for ext in ('.kicad_pro', '.kicad_dru'):
        src = os.path.splitext(board_file)[0] + ext
        if os.path.exists(src):
            shutil.copyfile(src, os.path.join(tmpdir, stem + ext))
    return dst


def _links(board_file, project_from, between=False):
    """{net name: the links KiCad's own check finds missing} on the board, its pours refilled; None with no answer, or
    where the list is cut off at LISTED: but for a step that asks between two of its own (KICAD_LAID_SINCE, `between`), on a
    board of which little is routed yet. There our own check counts, and the step grades what it gets with the pours filled"""
    import env_knobs
    from kicad_oracle import find_kicad_cli, kicad_unconnected
    cli = find_kicad_cli()
    links = _quiet(kicad_unconnected, board_file, cli, project_from=project_from) if cli else None
    if (between or env_knobs.LAID_SINCE) and (links is None or len(links) >= LISTED):
        from improvement_gate import net_connectivity_map
        from kicad_parser import parse_kicad_pcb
        pcb = _quiet(parse_kicad_pcb, board_file)
        return Counter({pcb.nets[i].name: got[2] for i, got in net_connectivity_map(pcb).items() if got[2]})
    return None if links is None or len(links) >= LISTED else Counter(lk[0] for lk in links)


def _bump(pcb):
    pcb._copper_epoch = getattr(pcb, '_copper_epoch', 0) + 1


def _put(pcb, segments, vias):
    pcb.segments[:], pcb.vias[:] = segments, vias
    _bump(pcb)


def _line(s):
    from shapely.geometry import LineString
    return LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)])


def _ends(clusters, islands, cfg, box=None):
    """where a neck may begin or end on the pieces `clusters`: [(x, y, layer)] of their pads, vias and track ends, and
    of their fill, on the run's grid, so deep inside its edge that the neck stays in it where a route laid again takes a
    track's room off that edge; within `box` alone where one is given"""
    import numpy as np
    import shapely
    from shapely.geometry import Polygon
    out, step, deep = [], cfg.grid_step, cfg.track_width / 2 + _tracks(cfg, 1)
    for c in clusters:
        out += [tuple(p) for p in c.get('copper_points') or ()]
        for k in (c.get('islands') or ()) if islands else ():
            layer, poly = islands[k]
            g = Polygon(poly).buffer(0).buffer(-deep) if len(poly) >= 3 else None
            if g is not None and box is not None:
                g = g.intersection(shapely.box(*box))
            if g is None or g.is_empty:
                continue
            x0, y0, x1, y1 = g.bounds
            xs, ys = np.meshgrid(np.arange(math.ceil(x0 / step), math.floor(x1 / step) + 1) * step,
                                 np.arange(math.ceil(y0 / step), math.floor(y1 / step) + 1) * step, indexing='ij')
            ok = shapely.contains_xy(g, xs, ys)
            out += [(float(x), float(y), layer) for x, y in zip(xs[ok], ys[ok])]
    if box is not None:
        out = [p for p in out if box[0] <= p[0] <= box[2] and box[1] <= p[1] <= box[3]]
    return out


def _gap(a, b):
    """(distance, ax, ay, bx, by) of the two nearest points of `a` and `b`"""
    import numpy as np
    from scipy.spatial import cKDTree
    d, i = cKDTree(np.array([p[:2] for p in b])).query(np.array([p[:2] for p in a]))
    k = int(np.argmin(d))
    return (float(d[k]), *a[k][:2], *b[int(i[k])][:2])


def _way_over(pcb, nid, gap, cfg, ncl, may, dearer, **how):
    """THE CHEAPEST WAY for a gap of the net `nid` over ground the routes `may` (an item -> whether it may move) hold at a
    price, each net's `dearer` steps of DEARER times more -> (its tracks, its vias, the nets it cannot stand beside, its
    rung), or None. `how`: what else _attempt_edge is asked with"""
    from net_rescue import _attempt_edge
    from rip_restore import _conflict_sweep
    from rip_up_reroute import copper_alone
    _d, ax, ay, bx, by = gap
    m = _tracks(cfg, WAY_TRACKS)
    x0, y0, x1, y1 = min(ax, bx) - m, min(ay, by) - m, max(ax, bx) + m, max(ay, by) + m
    segs, vias = list(pcb.segments), list(pcb.vias)
    lift = {}
    for o in segs + vias:
        ex, ey = ((o.x, o.x), (o.y, o.y)) if hasattr(o, 'drill') else ((o.start_x, o.end_x), (o.start_y, o.end_y))
        if o.net_id != nid and max(ex) >= x0 and min(ex) <= x1 and max(ey) >= y0 and min(ey) <= y1 and may(o):
            lift.setdefault(o.net_id, []).append(o)
    off = {id(o) for copper in lift.values() for o in copper}
    _put(pcb, [s for s in segs if id(s) not in off], [v for v in vias if id(v) not in off])
    try:
        way, used = _quiet(_attempt_edge, pcb, nid, gap, cfg, ncl, fit_gap=True,
                           lifted=[(n, lift[n], DEARER ** dearer[n]) for n in sorted(lift)], **how)
    finally:
        _put(pcb, segs, vias)
    if way is None:
        return None
    laid = list(way['new_segments']), list(way.get('new_vias') or ())
    alone = copper_alone(pcb, *laid)
    # (a route the way passes at the clearance itself, which measures a rounding error under it, is not in its way)
    crossed = {n for n, copper in lift.items() for o in copper if _conflict_sweep(
        alone, used, set(), *(([], [o]) if hasattr(o, 'drill') else ([o], [])), tol=1e-6)}
    return (*laid, crossed, (nid, used, way))


def _same_way(a, b):
    """whether two ways of _way_over's are the same tracks and vias"""
    return all({key(o) for o in a[i]} == {key(o) for o in b[i]} for i, key in ((0, _seg_key), (1, _via_key)))


def _gap_of(pcb, nid):
    """(the shortest gap between the largest part of the net and another, that part's points), or None: it is whole"""
    from net_rescue import _closest_pair, _main_component, _net_component_info
    _num, points, pads = _quiet(_net_component_info, pcb, nid)
    main = _main_component(pads)
    gaps = [(pair[0], cid, pair) for cid, pts in points.items() if cid != main and cid in pads
            for pair in (_closest_pair(points[main], pts),) if pair]
    return (min(gaps)[2], points.island(min(gaps)[1])) if gaps else None


def _beside(pcb, way, nets, reach, may):
    """the nets, `nets` aside, with copper of `may` within `reach` of `way`"""
    import shapely
    from shapely.geometry import Point
    path = shapely.union_all([_line(s) for s in way.tracks] + [Point(v.x, v.y) for v in way.vias])
    return {o.net_id for o in list(pcb.segments) + list(pcb.vias) if o.net_id not in nets and may(o)
            and (Point(o.x, o.y) if hasattr(o, 'drill') else _line(o)).distance(path) <= reach}


def _whole_again(pcb, cfg, ncl, nets, box, grid, goal, may, rungs):
    """the routes of `nets` laid again in `box` round what now stands there: planned together at `grid` (box_plan), a net the plan
    leaves in more parts than `goal` joined by the rescue's search at the run's sizes -> (the nets in more parts than
    that: none, or those left when one of them had no way; of those the ones the plan found no way for at all)"""
    from box_plan import draw_wide, replan_in_box
    from cleanup_pipeline import run_post_route_cleanup
    from net_rescue import _net_component_info, _rejoin_parts
    boxed = set((_quiet(replan_in_box, pcb, cfg, nets, box, ncl, may, grid) or {}).get('boxed') or ())
    own = cfg.grid_step > defaults.RESCUE_GRID_STEP + 1e-9      # (a finer grid to ask at the run's own sizes)
    left = [n for n in sorted(nets, key=lambda n: (len(pcb.nets[n].pads), n))
            if _quiet(_net_component_info, pcb, n)[0] > goal[n]]
    while left and _quiet(_rejoin_parts, pcb, left[0], cfg, ncl, goal[left[0]], rungs, run_sizes=own) <= goal[left[0]]:
        del left[0]
    if left:
        return left, {n for n in left if pcb.nets[n].name in boxed}
    # (cleaned as the run cleans its own routes: what of their old copper leads nowhere any more goes, the plan's ways,
    # which come in steps of its grid, are straightened, and each joint is made one KiCad reads)
    ours = [{'net_id': n, 'net_name': pcb.nets[n].name, 'new_segments': [s for s in pcb.segments if s.net_id == n and may(s)],
             'new_vias': [v for v in pcb.vias if v.net_id == n and may(v)]} for n in sorted(nets)]
    _quiet(run_post_route_cleanup, ours, pcb, set(nets), cfg, phantom=False, smooth=True, keep_input_copper=True)
    _bump(pcb)
    _quiet(draw_wide, pcb, cfg, nets, may)
    return [], set()


def _clear(pcb, cfg, new, rungs, kin=None):
    """whether the items `new` keep their distance from every other net's copper on the board, a net with a way found at a
    smaller one (`rungs`: [(net id, rung config, way)]) that: KiCad's list of links, which decides, tells nothing of a
    short. `kin`: {a net id: the ids that are the same net on the board} (_Board.lines)"""
    from rip_restore import _conflict_sweep
    by, at = {}, {}
    for o in new:
        by.setdefault(o.net_id, ([], []))[1 if hasattr(o, 'drill') else 0].append(o)
    for n, rung, *_way in rungs:
        if rung.clearance < at.get(n, cfg).clearance - 1e-9:
            at[n] = replace(rung, net_clearances={i: c for i, c in (rung.net_clearances or {}).items() if i != n})
    return not any(_conflict_sweep(pcb, at.get(n, cfg), {n, *(kin or {}).get(n, ())}, segs, vias) for n, (segs, vias) in by.items())


def _take_over(out, gone, new):
    """one repair's copper into the caller's lists: what an earlier repair of the same call laid is no copper of the board
    the caller has"""
    for what, laid, taken, key in (('segments', [o for o in new if not hasattr(o, 'drill')],
                                    [o for o in gone if not hasattr(o, 'drill')], _seg_key),
                                   ('vias', [o for o in new if hasattr(o, 'drill')],
                                    [o for o in gone if hasattr(o, 'drill')], _via_key)):
        at = lambda o: (o.net_id, key(o))                                                             # noqa: E731
        mine, off = {at(o) for o in out[f'new_{what}']}, {at(o) for o in taken}
        out[f'new_{what}'] = [o for o in out[f'new_{what}'] if at(o) not in off] + laid
        out[f'removed_{what}'] += [o for o in taken if at(o) not in mine]


def _pads_key(cluster):
    """a piece by its first pad"""
    return min((str(p.component_ref), str(p.pad_number)) for p in cluster['pads'])


class _Spent(Exception):
    """a search has asked as often as it may"""


@dataclass(eq=False)
class _Way:
    """a way for a piece, as _way_over finds it, and what goes with it"""
    tracks: list
    vias: list
    crosses: set                # the nets it cannot stand beside
    rung: tuple
    grid: float                 # the grid they are planned at
    boxes: list                 # the boxes routes are laid again in, the smallest first
    first: bool                 # it is laid as it is, and they round it
    nets: Optional[set] = None  # those laid again with it (None: nothing more to ask)


@dataclass(eq=False)
class _Asked:
    """nets laid again in a box: the question and its answer"""
    nets: set
    way: Optional[_Way]         # the way that stood there first
    box: tuple
    grid: float
    left: set                   # those that had no way
    rungs: list                 # what the others' joins were found at
    more: Optional[set]         # who is in the way of those left (None: they have no way at all)
    before: bool = False        # (asked for another way)


class _Search:
    """ONE PIECE of a net joined on the parsed board `board.pcb` (which every way out leaves as it was)"""

    def __init__(self, board, name, asks):
        self.board, self.pcb, self.name = board, board.pcb, name
        self.asks, self.asked, self.ways, self.plans = asks, 0, 0, 0
        self.short = self.large = False             # (it had to stop asking; it found a way whose box holds too many cells)
        may, self.stay = board.may(), set()         # (stay: the nets found to have no way but the one they had)
        self.may = lambda o: o.net_id not in self.stay and may(o)
        self.first = list(self.pcb.segments), list(self.pcb.vias)
        self.was = {id(o) for o in self.first[0] + self.first[1]}

    def ask(self):
        """one question more: a search for a way, or a plan"""
        if self.asked >= self.asks:
            raise _Spent
        self.asked += 1

    def in_the_way(self, nid, nets):
        """the nets, `nets` aside, in the way of the net `nid`, which was laid again among `nets` and stands in parts: those
        its cheapest way over the others' ground crosses, `nets` where they stand; or where it has none so, over theirs
        too; None where it has none at all"""
        got = _gap_of(self.pcb, nid)
        if got is None:
            return set()
        self.ask()
        (gap, island), cfg, ncl = got, self.board.cfg, self.board.ncl
        others = lambda o: o.net_id not in nets and self.may(o)                                            # noqa: E731
        way = _way_over(self.pcb, nid, gap, cfg, ncl, others, Counter(), island_points=island) \
            or _way_over(self.pcb, nid, gap, cfg, ncl, self.may, Counter(nets), island_points=island)
        return way[2] - set(nets) if way else None

    def pushed(self, way, nets):
        """the nets, `nets` aside, that have to move for those `way` crosses: `way` on the board, and each of `nets` it takes
        copper from asked for its cheapest way beside it"""
        from rip_restore import _conflict_sweep
        from rip_up_reroute import copper_alone
        pcb, out = self.pcb, set()
        segs, vias = list(pcb.segments), list(pcb.vias)
        alone = copper_alone(pcb, way.tracks, way.vias)
        hit = {id(o) for o in segs + vias if o.net_id in nets and self.may(o) and _conflict_sweep(
            alone, way.rung[1], set(), *(([], [o]) if hasattr(o, 'drill') else ([o], [])), tol=1e-6)}
        _put(pcb, [s for s in segs if id(s) not in hit] + way.tracks, [v for v in vias if id(v) not in hit] + way.vias)
        for n in sorted(nets):
            got = _gap_of(pcb, n)
            if got is None:
                continue
            self.ask()
            beside = _way_over(pcb, n, got[0], self.board.cfg, self.board.ncl, lambda o: o.net_id not in nets and self.may(o),
                               Counter(), island_points=got[1])
            out |= beside[2] if beside else set()
        _put(pcb, segs, vias)
        return out - set(nets)

    def change(self):
        """(the items of the board as it was that are gone, those laid since)"""
        now = list(self.pcb.segments) + list(self.pcb.vias)
        on = {id(o) for o in now}
        return [o for o in self.first[0] + self.first[1] if id(o) not in on], [o for o in now if id(o) not in self.was]

    def verdict(self, rungs):
        """KiCad's answer on the board as it stands now, `rungs` what its ways were found at -> ((its text, the links after)
        where the net has fewer links missing and no other net more, else None; (a net with a pour, its pieces, their
        fill, which of them) where a route laid again has cut that off and nothing else is worse)"""
        board, name = self.board, self.name
        gone, new = self.change()
        if not _clear(self.pcb, board.cfg, new, rungs, board.kin()):
            return None, None
        text = board.written(gone, new)
        staged = _stage(board.file, board.tmpdir, text)
        if not board.lines_hold(staged, gone + new):
            return None, None
        after, before = _links(staged, board.src, board.pads is not None), board.links
        if after is None or after[name] > before[name]:
            return None, None
        worse = sorted(n for n in after if after[n] > before[n])
        if after[name] < before[name] and not worse:
            return (text, after), None
        cut = worse[0] if worse else name
        if any(n not in board.poured for n in worse) or cut not in board.poured:
            return None, None
        pieces, islands = board.pieces(cut, staged)
        old = board.pieces_were(cut, self.first)
        piece = next((c for c in pieces[1:] if _pads_key(c) not in old), None) or (
            pieces[1] if cut == name and len(pieces) > 1 else None)
        return None, piece and (cut, pieces, islands, piece)

    def join(self, *question):
        """_join's answer, or None with the board as it was: also where the search has asked as often as it may"""
        try:
            return self._join(*question)
        except _Spent:
            self.short = True
            _put(self.pcb, *self.first)
            return None

    def _join(self, name, piece, pieces, islands, deeper, rungs=()):
        """`piece` (one of `pieces`, of the net `name`) joined to the rest of its net, and every route it takes ground from
        laid again -> (the verdict's answer, the nets laid again, the rungs of the ways found, the first way's length) with
        the board as they leave it, or None"""
        board, pcb = self.board, self.pcb
        nid, neck = board.ids[name], name in board.poured or board.pads is not None
        cfg = board.thin(name) if neck else board.cfg
        # (from copper to copper. In the fill only where the rest of the net has no copper near)
        a = _ends([piece], (), cfg)
        xs, ys, r = [p[0] for p in a], [p[1] for p in a], _tracks(board.cfg, BOX_TRACKS[-1])
        rest, near_it = [c for c in pieces if c is not piece], (min(xs) - r, min(ys) - r, max(xs) + r, max(ys) + r)
        b = _ends(rest, (), cfg, near_it if neck else None) or _ends(rest, islands, cfg, near_it)
        if not b:
            return None
        ends, dearer, ways, asked = [(_gap(a, b), (a, b))], Counter(), [], []
        if board.pads is not None and islands:
            # (the least copper: out of the fill and into it; in turn with that to the net's copper, where a route may be laid again and go round its end)
            a, b = _ends([piece], islands, cfg), _ends(rest, islands, cfg, near_it)
            ends = [(_gap(a, b), (a, b)), *(ends if board.movable else ())]
        if board.lines and not board.line_near(ends[0][0]):
            return None                             # (asked before with the lines where they are)
        start = list(pcb.segments), list(pcb.vias)
        last = len(BOX_TRACKS) - 1                  # (a turn a box; from the largest on those in the way of who is left are laid again too)
        for turn in range(last + 1 + MORE if deeper else last + 1):
            for k in range(WAYS if board.pads is None else ASKED_FOR[0]):
                while k == len(ways) and ends:
                    # (another way, where the last one with these ends crosses a route: none is cheaper than one that crosses none)
                    it, *ends = ends
                    one = self.another(nid, *it, cfg, dearer, ways, neck)
                    ways += [one] if one else []
                    ends += [it] if one and one.crosses else []
                if k >= len(ways):
                    break
                way = ways[k]
                if way.nets is None:
                    continue
                q = self.laid_again(way, turn, start, nid, asked)
                if q.left or q.before:
                    if q.left and deeper and turn < last + MORE and way.boxes[min(turn, last)] == way.boxes[last]:
                        way.nets = self.with_more(way, q, turn, start, nid)
                    _put(pcb, *start)
                    continue
                found = [*rungs, *([way.rung] if way.first else ()), *q.rungs]
                said, then = self.verdict(found)
                mm = sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in way.tracks)
                if said:
                    return said, set(way.nets), found, mm
                if then and deeper:
                    # (that is asked for next, on the board as it is now)
                    cut, others, fill, it = then
                    got = self._join(cut, it, others, fill, deeper - 1, found)
                    if got:
                        return got[0], way.nets | got[1], got[2], mm + (got[3] if cut == name else 0.0)
                _put(pcb, *start)
        return None

    def another(self, nid, gap, ends, cfg, dearer, ways, neck):
        """a way for the gap of the net `nid` that is none of `ways`, or None"""
        self.ask()
        got = _way_over(self.pcb, nid, gap, cfg, self.board.ncl, self.may, dearer, strict_endpoints=True, endpoints=ends)
        if not got or any(_same_way(got, (w.tracks, w.vias)) for w in ways):
            return None
        boxes = self.boxes(got)
        if boxes is None:
            self.large = True
            return None
        dearer.update(got[2])
        self.ways += 1
        return _Way(*got, *boxes, neck or nid not in self.board.plain, set(got[2]))

    def laid_again(self, way, turn, start, nid, asked):
        """the nets of `way` laid again in its box, with the board as they leave it -> the question's record, one of `asked`:
        an earlier one where another way asked for the same nets in about the same box"""
        box = way.boxes[min(turn, len(way.boxes) - 1)]
        while True:
            for q in asked:
                if q.nets == way.nets and q.way is (way if way.first else None) and q.grid <= way.grid \
                        and max(abs(u - v) for u, v in zip(box, q.box)) < _tracks(self.board.cfg, BOX_TRACKS[0]) / 2:
                    q.before = True
                    return q
            self.ask()
            self.plans += 1
            rungs = []
            left, boxed = self.lay(way, box, start, nid, rungs)
            asked.append(_Asked(way.nets, way if way.first else None, box, way.grid, set(left), rungs, set()))
            if nid in boxed:
                # (the net has no way at the run's own sizes: the narrower one found is laid as it is)
                way.first = True
            elif boxed - way.crosses:
                # (a route taken along that has no way in the box but the one it had stays as it was)
                self.stay |= boxed - way.crosses
                way.nets = way.nets - boxed | way.crosses
            else:
                return asked[-1]

    def with_more(self, way, q, turn, start, nid):
        """the nets of `way`, laid again in vain (`q`), and those that have to move with them; None where nobody else may"""
        ours, cfg = way.nets | {nid}, self.board.cfg
        if not q.before:
            for n in sorted(q.left):
                held = self.in_the_way(n, ours)
                if held is None:
                    q.more = None
                    break
                q.more |= held
        _put(self.pcb, *start)
        if q.more is None:
            return None
        more = q.more or self.pushed(way, ours) \
            or _beside(self.pcb, way, ours, (cfg.via_size + cfg.clearance) * max(1, turn + 2 - len(way.boxes)), self.may)
        return way.nets | more if more else None

    def boxes(self, way):
        """(the grid, the boxes) the routes in the way of `way` are laid again at and in, BOX_TRACKS past it: the finest
        grid at which CELLS allow the smallest box, and the larger ones no further than they allow there; None where they
        allow it at none"""
        import shapely
        from box_plan import grids
        from shapely.geometry import Point
        cfg, step = self.board.cfg, self.board.cfg.grid_step
        x0, y0, x1, y1 = shapely.union_all([_line(s) for s in way[0]] + [Point(v.x, v.y) for v in way[1]]).bounds
        w, h, (near, *more) = x1 - x0, y1 - y0, (_tracks(cfg, n) for n in BOX_TRACKS)
        grid = next((g for g in grids(cfg) if (w + 2 * near) * (h + 2 * near) <= CELLS * g * g), None)
        if grid is None:
            return None
        most = (math.sqrt((w - h) ** 2 + 4 * CELLS * grid * grid) - (w + h)) / 4
        return grid, [tuple(round(v / step) * step for v in (x0 - m, y0 - m, x1 + m, y1 + m)) for m in (near, *(min(far, most) for far in more))]

    def lay(self, way, box, start, nid, rungs):
        """the board `start` with the nets of `way` laid again in `box`: round the way where it is laid `first`, else together
        with the net `nid`, which is to have a part fewer -> _whole_again's answer"""
        from net_rescue import _net_component_info
        pcb, cfg, (segs, vias) = self.pcb, self.board.cfg, start
        _put(pcb, segs, vias)
        goal = {n: _quiet(_net_component_info, pcb, n)[0] for n in way.nets}
        if way.first:
            _put(pcb, segs + way.tracks, vias + way.vias)
        else:
            goal[nid] = _quiet(_net_component_info, pcb, nid)[0] - 1
        if not goal:
            return [], set()
        was = {}

        def copies(items):
            """`items`, those that may move a copy of their own each: the cleaning moves ends in place"""
            out = [copy.copy(o) if o.net_id in goal and self.may(o) else o for o in items]
            was.update((id(c), o) for c, o in zip(out, items) if c is not o)
            return out
        _put(pcb, copies(pcb.segments), copies(pcb.vias))
        left, boxed = _whole_again(pcb, cfg, self.board.ncl, set(goal), box, way.grid, goal, self.may, rungs)
        if not left:
            _quiet(self.own_vias, set(goal))
        # (one that came out as it was is what it was)
        back = lambda o: was[id(o)] if id(o) in was and vars(o) == vars(was[id(o)]) else o                 # noqa: E731
        _put(pcb, [back(o) for o in pcb.segments], [back(o) for o in pcb.vias])
        return left, boxed

    def own_vias(self, nets):
        """the vias laid now for the nets of `nets` with a via size of their own, drawn at it where they fit"""
        from plan_together import draw_own_vias
        laid = {n: {'new_segments': [], 'new_vias': [v for v in self.pcb.vias if v.net_id == n and id(v) not in self.was]}
                for n in nets}
        draw_own_vias(self.pcb, self.board.cfg, laid, net_clearances=self.board.ncl)


class _Board:
    """THE BOARD FILE BEING REPAIRED, parsed, with the run's config bound to it and KiCad's list of the links on it"""

    def __init__(self, board_file, src, config, classes, maps, movable, asked, log, pads=None):
        self.file, self.src, self.config, self.classes, self.maps, self.pads = board_file, src, config, classes, maps or {}, pads
        self.movable, self.asked, self.log = {n: (set(sv[0]), set(sv[1])) for n, sv in movable.items()}, asked, log
        self.tmpdir, self.links = tempfile.mkdtemp(prefix='cutpiece_'), None
        self.lines, self.give = {}, False           # (sensing lines that may move: give_lines)
        self.read()

    def give_lines(self):
        """let the sensing lines the step laid (sense_lines) go too, each as the net of its own it is (sense_branch.on_their_own) -> whether there are any"""
        self.give = True
        self.read()
        return bool(self.lines)

    def read(self):
        """the file as it is now"""
        from kicad_parser import parse_kicad_pcb, pour_zones
        with open(self.file, encoding='utf-8') as f:
            self.text = f.read()
        self.pcb = pcb = _quiet(parse_kicad_pcb, self.file)
        self.ids = {n.name: i for i, n in pcb.nets.items()}
        self.poured = {pcb.nets[z.net_id].name for z in pour_zones(pcb.zones or ()) if z.net_id in pcb.nets}
        if self.give:
            from sense_branch import on_their_own
            laid = lambda b, n: any(_seg_key(s) in n[0] for s in b.segments) or any(_via_key(v) in n[1] for v in b.vias)       # noqa: E731
            name = lambda b: pcb.nets[b.net_id].name                                                    # noqa: E731
            self.lines = on_their_own(pcb, lambda b: name(b) not in self.asked and laid(b, self.movable.get(name(b), ((), ()))))
        self.cfg = self._bound(pcb)
        self.ncl = getattr(self.cfg, 'net_clearances', None)
        self.plain = self._plannable()
        self._were = {}

    def kin(self):
        """{a net id: the ids that are the same net on the board}: a sensing line's and its net's"""
        out = {}
        for i, b in self.lines.items():
            if i != b.net_id:
                out.setdefault(i, set()).add(b.net_id)
                out.setdefault(b.net_id, set()).add(i)
        return out

    def line_near(self, gap):
        """whether a sensing line that may move stands in the room about `gap` where routes are laid again"""
        (ax, ay, bx, by), m = gap[1:], _tracks(self.cfg, BOX_TRACKS[-1])
        x0, y0, x1, y1 = min(ax, bx) - m, min(ay, by) - m, max(ax, bx) + m, max(ay, by) + m
        return any(max(s.start_x, s.end_x) >= x0 and min(s.start_x, s.end_x) <= x1 and max(s.start_y, s.end_y) >= y0 and min(s.start_y, s.end_y) <= y1
                   for s in self.pcb.segments if s.net_id in self.lines)

    def lines_hold(self, staged, items):
        """whether the sensing lines some of `items` are of still lead from their resistor's pad to the chip's, and meet their net there alone, on the board `staged`"""
        from kicad_parser import parse_kicad_pcb
        names = {self.lines[o.net_id].name for o in items if o.net_id in self.lines}
        return not names or names <= {b.name for b in _quiet(parse_kicad_pcb, staged).sense_branches if b.protected}

    def _bound(self, pcb):
        """the run's config on the board just parsed: its by-name maps by THIS board's net numbers, and the board's own rules
        where every run gets them (kicad_dru.install_layer_clearances): they are bound to a board, and the config handed
        in has another's, or none"""
        import rules_said
        from kicad_dru import install_layer_clearances, install_track_clearances
        from kicad_oracle import rekey_by_name
        from net_keepouts import attach
        cfg, ours = replace(self.config), [i for i, n in pcb.nets.items() if n.name in self.movable or n.name in self.asked]
        if self.classes:
            cfg.net_clearances = rekey_by_name(self.classes, pcb.nets)
        for field, named in self.maps.items():
            held = {i: v for i, v in rekey_by_name(named, pcb.nets).items() if i not in self.lines}      # (a line is of the run's own width)
            setattr(cfg, field, set(held) if isinstance(getattr(cfg, field), set) else held)
        with rules_said.quietly():
            install_layer_clearances(cfg, dict(cfg.layer_clearances or {}), self.src, pcb, net_keepouts=True)
            install_track_clearances(cfg, None, self.src, pcb, routed_net_ids=ours)
        attach(pcb, getattr(cfg.rules, 'net_keepouts', None))
        return cfg

    def _plannable(self):
        """the nets, of those that may move and those asked for, that a plan can lay again (plan_together.plannable_ids, as every
        plan of the run's): not one that keeps its width along its whole route -- an impedance's, any wider than the run's
        track where nothing may be narrower than asked --, nor one with a rule of its own the plan does not hold"""
        from plan_together import at_rule_width, plannable_ids
        # (the rest of a net whose sensing line has gone apart from it stands: its end at the resistor's pad would be read as a loose one)
        ids = sorted({self.ids[n] for n in {*self.movable, *self.asked} if n in self.ids} - {b.net_id for b in self.lines.values()} | set(self.lines))
        return set(plannable_ids(self.pcb, at_rule_width(self.cfg, ids), ids, self.ncl or {}))

    def thin(self, name):
        """the config with the net `name` at the run's track, whatever width its own tracks are given, where the run may lay one
        narrower than asked: a neck's"""
        from fab_tiers import may_narrow
        if not may_narrow():
            return self.cfg
        nid = self.ids[name]
        return replace(self.cfg, **{f: {n: w for n, w in getattr(self.cfg, f).items() if n != nid} for f in self.maps
                                    if 'width' in f})

    def may(self):
        """an item -> whether it is a route's that may move: by its place, or laid here; of a net a plan can lay again. (None
        with a pour of its own is: its pads hang on the pour by taps no plan of routes reads)"""
        from kicad_parser import stands_as_drawn
        moves, plain = {self.ids[n]: sv for n, sv in self.movable.items() if n in self.ids}, self.plain
        moves.update({i: self.movable[self.pcb.nets[i].name] for i in self.lines})
        old = {id(o) for o in list(self.pcb.segments) + list(self.pcb.vias)}

        def answer(o):
            if o.net_id not in plain or stands_as_drawn(o):
                return False
            segs, vias = moves.get(o.net_id, ((), ()))
            return id(o) not in old or (_via_key(o) in vias if hasattr(o, 'drill') else _seg_key(o) in segs)
        return answer

    def pieces(self, name, board_file=None):
        """(the pieces of the net `name` on the parsed board as it stands, the largest first; its fill, as KiCad makes it of
        `board_file`, or of the file being repaired)"""
        from kicad_exact_fill import refill_islands_ex
        islands = []
        if name in self.poured:
            isl, st = _quiet(refill_islands_ex, board_file or self.file, project_from=self.src)
            if not getattr(st, 'ok', False) or isl is None:
                self.log(f"  Cut-piece repair: no exact fill ({getattr(st, 'why', st)}) -- not tried")
                return [], []
            islands = _net_islands(isl, name)
        return _clusters(self.pcb, self.ids[name], islands), islands

    def pieces_were(self, name, first):
        """the pieces of the net `name`, by a pad each, on the board as it was: its copper `first`"""
        if name not in self._were:
            now = list(self.pcb.segments), list(self.pcb.vias)
            _put(self.pcb, *first)
            self._were[name] = {_pads_key(c) for c in self.pieces(name)[0]}
            _put(self.pcb, *now)
        return self._were[name]

    def written(self, gone, new):
        """the board's text with the items `gone` off it and `new` on it"""
        from kicad_parser import board_uses_name_nets
        from kicad_writer import (generate_segment_sexpr, generate_via_sexpr, remove_segments_from_content,
                                  remove_vias_from_content)
        from sense_branch import regrouped
        by_name, nets = board_uses_name_nets(self.text), self.pcb.nets
        name = lambda n: nets[n].name if by_name else None                                            # noqa: E731
        off = {o.net_id: nets[o.net_id].name for o in gone} if by_name else None
        text, _n = remove_segments_from_content(self.text, [o for o in gone if not hasattr(o, 'drill')], net_id_to_name=off)
        text, _n = remove_vias_from_content(text, [o for o in gone if hasattr(o, 'drill')], net_id_to_name=off)
        sx = [generate_via_sexpr(o.x, o.y, o.size, o.drill, list(o.layers or ['F.Cu', 'B.Cu']), o.net_id,
                                 net_name=name(o.net_id), via_type=getattr(o, 'via_type', None))
              if hasattr(o, 'drill') else
              generate_segment_sexpr((o.start_x, o.start_y), (o.end_x, o.end_y), o.width, o.layer, o.net_id, name(o.net_id))
              for o in new]
        i = text.rfind(')')
        text = text[:i] + '\n'.join(sx) + '\n' + text[i:]
        for n, b in self.lines.items():             # (a sensing line laid again is held as it was)
            off, on = [o.uuid for o in gone if o.net_id == n], [re.search(r'\(uuid "([^"]+)"', x)[1] for o, x in zip(new, sx) if o.net_id == n]
            if off or on:
                text = regrouped(text, b.name, off, on)
        return text


def repair_cut_pieces(board_file, links, movable, config, project_from=None, net_clearances_by_name=None,
                      net_widths_by_name=None, net_ids_by_name=None, log=print, pads=None) -> dict:
    """The module's transaction for each net among `links` (the links KiCad finds missing, [(net name, ..), ...]), the
    one with the fewest first -> {'repaired': [net names, one a piece joined], 'whole': [those with no link left],
    'tried': plans in a box made, 'asked': searches and plans, 'time': s, 'new_segments', 'new_vias', 'removed_segments',
    'removed_vias'}. `movable` is movable_copper's map, `config` the run's (never mutated). `pads` {'REF.PAD'}: the pieces
    they stand on alone, whatever else of their nets lies apart -- for a step that asks between two of its own, little routed
    yet: each by the way found for it, one net's as another's, and by as many ways as its questions reach."""
    from net_rescue import _note_rungs
    from progress_stages import doing
    t0 = time.time()
    out = {'repaired': [], 'whole': [], 'tried': 0, 'asked': 0, 'time': 0.0, 'new_segments': [], 'new_vias': [],
           'removed_segments': [], 'removed_vias': []}
    names, board = {lk[0] for lk in links}, None
    if not names:
        return out
    try:
        board = _Board(board_file, project_from or board_file, config, net_clearances_by_name, net_widths_by_name, movable,
                       names, log, pads)
        board.links = _links(board_file, board.src, pads is not None)
        if board.links is None:
            log('  Cut-piece repair: KiCad gave no list of the missing links -- nothing asked')
            return out
        todo = sorted((n for n in names if board.links[n] and n in board.ids), key=lambda n: (board.links[n], n))
        vain, most = {n: {} for n in todo}, ASKS_ALL        # {net: {a piece asked for in vain: with how many questions}}

        def turns():
            """(questions, net) for each net asked for; then for those still open with the sensing lines the step laid let go: they stand as long as they are in nobody's only way"""
            nonlocal most
            if pads is not None:
                most = PIECES * ASKED_FOR[1]
                yield from [(ASKED_FOR[1], n) for n in todo]
                return
            order = lambda nets: [(a, n) for a in (ASKS if len(nets) * ASKS[-1] > ASKS_ALL else ASKS[-1:]) for n in nets]      # noqa: E731
            yield from order(todo)
            left = [n for n in todo if board.links[n]]
            if left and board.give_lines():
                most = out['asked'] + ASKS_ALL
                vain.update({n: {} for n in left})
                yield from order(left)
        for asks, name in turns():
            while board.links[name] and sum(q >= asks for q in vain[name].values()) < PIECES and out['asked'] < most:
                pieces, islands = board.pieces(name)
                # (a named pad may hang on the largest piece of a net with no pour: that is no main body, and is asked for as any)
                piece = next((c for c in pieces[pads is None or name in board.poured:] if vain[name].get(_pads_key(c), 0) < asks
                              and (pads is None or any(f'{p.component_ref}.{p.pad_number}' in pads for p in c['pads']))), None)
                if piece is None:
                    break
                at = f"{piece['pads'][0].component_ref}.{piece['pads'][0].pad_number}"
                doing(f"a way for {name}'s piece at {at} with the routes round it")
                pcb, search = board.pcb, _Search(board, name, min(asks, most - out['asked']))
                got = search.join(name, piece, pieces, islands, DEEPER)
                out['tried'] += search.plans
                out['asked'] += search.asked
                if got is None:
                    vain[name][_pads_key(piece)] = asks if search.short or pads is not None else ASKS[-1]
                    if vain[name][_pads_key(piece)] >= ASKS[-1] and (search.ways or not board.give):          # (named the first time)
                        log(f"  Cut-piece repair: {name}'s piece at {at} not joined: no way round which every route comes back "
                            f"({search.ways} asked for{', one more too long to ask for' if search.large else ''})")
                    continue
                (text, after), nets, rungs, mm = got
                gone, new = search.change()
                others = sorted(pcb.nets[n].name for n in nets if pcb.nets[n].name != name)
                log(f"  Cut-piece repair: {name}'s piece at {at} joined"
                    + (f" by a neck of {mm:.1f} mm" if name in board.poured else '')
                    + (f", {len(others)} route(s) laid again with it: {', '.join(others)}" if others else '')
                    + f" ({len(gone)} item(s) taken, {len(new)} laid); {name} {board.links[name]} -> {after[name]} link(s)")
                with open(board_file, 'w', encoding='utf-8') as f:
                    f.write(text)
                _note_rungs(pcb, board.cfg, rungs, 'cut-piece repair: routes laid again with the piece joined')
                for o in new:
                    board.movable.setdefault(pcb.nets[o.net_id].name, (set(), set()))[1 if hasattr(o, 'drill') else 0].add(
                        _via_key(o) if hasattr(o, 'drill') else _seg_key(o))
                for o in gone + new:
                    o.net_id = (net_ids_by_name or {}).get(pcb.nets[o.net_id].name, o.net_id)
                _take_over(out, gone, new)
                out['repaired'].append(name)
                if pads and name not in board.poured:
                    # (a net without a pour has no main body to reach, and lies in many pieces still: one join a pad)
                    pads = pads - {f'{p.component_ref}.{p.pad_number}' for p in piece['pads']}
                board.read()
                board.links = after
            if name in out['repaired'] and name not in out['whole'] and not board.links[name]:
                out['whole'].append(name)
        left = [n for n in todo if board.links[n]] if out['asked'] >= most else []
        if left:
            log(f"  Cut-piece repair: {ASKS_ALL} questions are as many as are asked at a time; still open: {', '.join(left)}")
    except Exception as e:                                      # noqa: BLE001
        # an earner, never a blocker: what was kept stays (the file is written only with a repair's verdict), the
        # rest is left to the passes after it as before
        log(f"  Cut-piece repair: stopped ({type(e).__name__}: {e})")
    finally:
        if board is not None:
            shutil.rmtree(board.tmpdir, ignore_errors=True)
        out['time'] = round(time.time() - t0, 1)
    return out
