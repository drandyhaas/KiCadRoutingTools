"""rail_widths.py -- THE FINISHING STEP'S PASS: every track of a net asked for a width of its own, as wide as it fits
where it lies.

A power net is asked for a width (`--power-nets-widths`), and the search that routes it keeps that width, necking only
where it does not fit. Not every step that lays its copper asks: a plan finds its ways for the run's track and draws them
at it, a tap or an escape of an earlier step was drawn before the width was known, and a search refuses by its grid what
fits by a few hundredths. Measured on eleven finished boards: 5158 mm of supply track under the width asked for, and room
for the whole of it beside 3337 mm; 115 mm had none.

`widen_rails` runs once, on the finished board (route.py --rails-only), and moves nothing. AFTER EVERY STEP THAT LAYS
COPPER, never inside one: what it draws wide is room a later step no longer has, and no step can know that it is the last.

A track is drawn wider where the wider track keeps the clearance KiCad holds it to AND everything the router holds the
net to while it routes: the one question every pass that redraws copper asks (pcb_modification.track_clears_fn: rules of
every scope, holes, the edge, every kind of keep-out, the net-bound ones too, guarded pours), the room round a terminal
(single_ended_routing._terminal_room, the net's own sense copper with it), the copper-to-hole floor
(area_clearance._hole_room), and no more track in another net's keep-away band than before. One thing the router does
not ask is asked here, since a track drawn to the last hundredth meets it: a pad's solder-mask opening may reach farther
than the clearance, and no track is widened into one of another net. ONE NET AT A TIME, each on the board as it then
stands, so of two rails side by side the second takes what room the first has left, and no pair is widened into the
other.

ANOTHER NET'S POUR IS NOT PARTED for it, NOR SQUEEZED TO A THREAD: a wide track takes more of the fill it lies in, and
by a ball's via that can be the last channel of the pour to it. Each widening is asked of pour_guard.PourSplitCheck, as
each straightened chain of the smoothing is; where it would, the track is raised piece by piece, each as far as leaves
every pad on its pour. (Measured without it: one ground ball off its plane, a net open that was whole.) Nor does it
leave a new web of the pour narrower than the board is graded at. That guard reads KiCad's fill where there is one, and a
chain's grade reads our model of it, which loses a web that KiCad just pours: so at the end the model is asked too, about
every poured net, and the tracks it costs a pad go back to their width (`_back_for_the_pours`). A whole board's power
tracks had been left thin for one such web: 4 in 717 chains.

NO JOINT IS MADE of two ends that only touch: two free ends of a net a hair apart overlap once their tracks are wide,
and such a joint reads as one and is none (check_drc's segment-endpoint-gap). NOR OF A TRACK THAT ONLY GRAZES other
copper of its net, a pad's corner beside it, by less than the narrowest web the board is graded at (KiCad's
connection_width). The tracks that would make one stay as they are.

NOTHING IS LEFT IN A PAD THAT THE JOINT NO LONGER NEEDS (`without_needless_ends`): a wide track meets its pad well where it
enters it, a thin one maybe only farther in. The bit from there on then joins nothing, and check_weird names such copper on the
board that ships. Where the track would end on the pad's rim without it, it stays, and so does what leads it on to the middle of
the pad, where the last look has it end.

WHAT STAYS AS IT IS: locked and held copper; what the caller skips (a branch to pads that carry no current); a track in a
rule region with a track_width rule of its own (area_clearance's pass drew it by that rule); and within `neckdown_length`
of a pad no track is wider than that pad's short side (#1318), as the search enters one.

ONE ITEM, ONE WIDTH: an arc is read as many chords and is one track of the board, and a track with exposed copper cannot
be cut without its solder-mask opening being drawn anew. Each is widened whole, as far as its tightest spot allows, and an
exposed one keeps other nets' copper out of its opening.

WIDER THAN ASKED (`beyond_asked`, `useful_widths`). The width asked of a supply is a least one, so once every net has it the
same pass goes on with the supplies, the grounds without a pour and the outputs of power stages, the net that can use the
most first: up to what the pads on both sides of each track can take, and as the table of widths goes. Such a track is as
narrow as a pad only as near it as the pad is wide; and IT IS DRAWN EVEN (`_even`): along a line of tracks, through its pads and
forks, the width changes only where that saves `CHANGE` squares of copper. Drawn as wide as its room is everywhere it looks like
beads on a string, and a short wide piece between two narrow ones takes next to nothing off the drop.

A FINISHED BOARD STAYS AS IT IS WHEN IT IS FINISHED AGAIN. What a net asks for is read off its tracks as they were routed, not as
wide as they were drawn, and without the pours laid since (`pour_last.before`); and a line drawn before is drawn anew only where
that saves more than a change of width, for its forks and ends may lie elsewhere now. What is left of that, a bit of 0.1 mm that a
wide neighbour's end lies over, say, is settled at once: a net whose tracks changed is asked again, till none does (route.py).

THE LINE TO AN ANTENNA (config.feed_nets) IS AS WIDE AS ITS OHMS ASK UP TO THE PAD, whatever that pad measures: a neck in it is a fault, so it is as short as can be. It is cut into
pieces of a quarter of its width, and only a wide piece shorter than it is wide is an island. But it comes NO NEARER TO ANY OTHER PAD OF A PART THAN ITS OWN PAD THERE STANDS TO
ITS NEIGHBOUR (`_own_gaps`): it does not fill the gap under a capacitor of 0402, nor that between two pins. As wide as its own narrowest pad it may be all the same.

A NECK IS ONE TIGHT SPOT, so every other track is widened piece by piece, and three rules keep it from becoming a saw:
  - no track is cut finer than the width asked for: what is shorter lies under the round ends of its neighbours (one wider than
    the search's taper is long, `neckdown_taper_length`, no finer than that);
  - a piece takes one of `RUNGS` widths, evenly spaced from the run's track to the width asked for (from the least track a fab
    makes, in the finishing step); one wider than asked, of widths each a sixth under the one before;
  - a wide piece no longer than twice the search's taper (`neckdown_taper_length`) with a narrower one beside it is drawn
    as narrow as that: the search's own rule for a wide island (_apply_neckdown_widths), kept here along the whole run of
    tracks and not track by track. A run that is wide from its pad to its via is no island, however short."""
import collections
import copy
import heapq
import math
from dataclasses import replace

from progress_stages import ticking

RUNGS = 8           # widths from the run's track (not counted) to the one asked for: 0.025 mm apart from 0.1 to 0.3
CHANGE = 4.0        # squares of copper (2 mV at one ampere) a change of width has to save on a track drawn wider than asked. Such
                    # tracks change their width 0.7 times in 10 mm so, designers' 0.2 times, and 2.3 times where each is as
                    # wide as its room; it gives back 6 % of what the widening takes off the drop
LINE_SHARE = 0.5    # the plan of a route step holds room for a line this share as wide as its pads take, what designers draw of
                    # 760 such lines in the middle, pads of 0.3 mm and of 3: the finishing step gives it the rest where there is room
NM = 1e-6           # the file's own step: a track that fits exactly fits (a neighbour on the same grid stands at the
                    # clearance to the bit; asked for a hair more, every such track was drawn a whole rung narrower)


def _node(x, y):
    return (round(x, 4), round(y, 4))


def _length(s):
    return math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)


def pad_neck_zone_mm() -> float:
    """Length of the router's pad-entry zone: the stretch of a power route at
    each pad end that may run at the pad's own width (#1318)."""
    from routing_config import GridRouteConfig
    return float(GridRouteConfig.__dataclass_fields__['neckdown_length'].default)


def segment_span_in_disc(seg, cx, cy, r):
    """(start, end) distances along `seg` of its part inside the disc of
    radius `r` around (cx, cy), or None when no part of it is."""
    dx, dy = seg.end_x - seg.start_x, seg.end_y - seg.start_y
    fx, fy = seg.start_x - cx, seg.start_y - cy
    a = dx * dx + dy * dy
    c = fx * fx + fy * fy - r * r
    if a <= 0:
        return (0.0, 0.0) if c <= 0 else None
    b = 2.0 * (fx * dx + fy * dy)
    disc = b * b - 4.0 * a * c
    if disc < 0:
        return None
    root = math.sqrt(disc)
    f0 = max(0.0, (-b - root) / (2.0 * a))
    f1 = min(1.0, (-b + root) / (2.0 * a))
    if f1 <= f0:
        return None
    L = math.sqrt(a)
    return (f0 * L, f1 * L)


def union_length(spans) -> float:
    """Total length covered by (start, end) intervals, overlaps counted once."""
    total, end = 0.0, None
    for a, b in sorted(spans):
        if end is None or a > end:
            total += b - a
            end = b
        elif b > end:
            total += b - end
            end = b
    return total


def pad_neck_mm(seg, pads, width, zone) -> float:
    """The LENGTH of `seg` that is a neck at one of `pads`, its own net's:
    within `zone` mm of a pad narrower than `width`, at no less than that
    pad's short side -- the width the router enters a pad at where the full
    one cannot sit on it (#1318). Only that much is a neck; the rest of the
    segment is not excused by touching the zone at one end."""
    spans = [segment_span_in_disc(seg, p.global_x, p.global_y,
                                  zone + max(p.size_x, p.size_y) / 2.0)
             for p in pads
             if min(p.size_x, p.size_y) < width - 1e-9
             and seg.width >= min(p.size_x, p.size_y) - 1e-3]
    return union_length(s for s in spans if s)


def _pad_nodes(board, net_id, segs):
    """{(layer, node): the short side of the net's pad a track ends in there} (single_ended_routing._end_pad_caps)"""
    from types import SimpleNamespace
    from single_ended_routing import _end_pad_caps
    pads = (getattr(board, 'pads_by_net', None) or {}).get(net_id) or ()
    grid = collections.defaultdict(list)
    for p in pads:
        r = math.hypot(p.size_x, p.size_y) / 2.0 + 0.01
        for i in range(int((p.global_x - r) // 1), int((p.global_x + r) // 1) + 1):
            for j in range(int((p.global_y - r) // 1), int((p.global_y + r) // 1) + 1):
                grid[(i, j)].append(p)
    out = {}
    for s in segs:
        near = {id(p): p for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))
                for p in grid.get((int(x // 1), int(y // 1)), ())}
        if near:
            caps = _end_pad_caps([s], SimpleNamespace(pads_by_net={net_id: list(near.values())}), net_id)
            for (x, y), c in zip(((s.start_x, s.start_y), (s.end_x, s.end_y)), caps):
                if c is not None:
                    out[(s.layer, _node(x, y))] = c
    return out


def _pad_reach(segs, pad_at, reach):
    """{(layer, node): [(mm along the net's tracks from a pad, that pad's short side)]}, within `reach`"""
    ways = collections.defaultdict(list)
    for s in segs:
        a, b, ln = _node(s.start_x, s.start_y), _node(s.end_x, s.end_y), _length(s)
        ways[(s.layer, a)].append(((s.layer, b), ln))
        ways[(s.layer, b)].append(((s.layer, a), ln))
    out = collections.defaultdict(list)
    for at, cap in pad_at.items():
        seen, heap = {}, [(0.0, at)]
        while heap:
            d, n = heapq.heappop(heap)
            if n in seen:
                continue
            seen[n] = d
            out[n].append((d, cap))
            for m, ln in ways[n]:
                if m not in seen and d + ln < reach:
                    heapq.heappush(heap, (d + ln, m))
    return out


def _finer(want, asked):
    """the widths a track wider than asked may take, from WANT down to ASKED, each a sixth under the one before: what fits is
    drawn no more than that below its room, a narrow place too"""
    out = [want]
    while out[-1] / 1.2 > asked:
        out.append(round(out[-1] / 1.2, 6))
    return out


def _own_gaps(board, nid):
    """[(another net's pad as a shape, how far the pad of the net `nid` on that part stands from its nearest neighbour)] of every part the net has a pad on"""
    import shapely
    from net_keepouts import _pad_copper_rings
    shape = lambda p: shapely.union_all([shapely.Polygon(r).buffer(0) for r in _pad_copper_rings(p) if len(r) > 2])      # noqa: E731
    out = []
    for ref in sorted({p.component_ref for p in board.pads_by_net.get(nid, ())} & set(board.footprints)):
        mine, others = ([shape(p) for p in board.footprints[ref].pads if (p.net_id == nid) == own and p.pad_type != 'np_thru_hole'] for own in (True, False))
        others = [q for q in others if not q.is_empty]
        near = min((p.distance(q) for p in mine for q in others), default=0.0)
        out += [(q, near) for q in others]
    return out


def _widths(want, base):
    """the widths a piece may be drawn at, the widest first"""
    if base >= want - 1e-9:
        return [want]
    return [round(base + (want - base) * k / RUNGS, 6) for k in range(RUNGS, 0, -1)]


def _joints(pieces, stops):
    """({node: the indices of the `pieces` that end there}, the nodes where a run goes on: two pieces meet and nothing else)"""
    at = collections.defaultdict(list)
    for k, (p, _w0) in enumerate(pieces):
        for n in {_node(p.start_x, p.start_y), _node(p.end_x, p.end_y)}:
            at[n].append(k)
    return at, {n for n, ks in at.items() if len(ks) == 2 and n not in stops}


def _even(pieces, share, asked):
    """draw `pieces` ([[piece, its width before]] of one net on one layer) with few changes of width, none wider than it is now nor
    narrower than before: along each line of them the widths that make its squares, each piece's times its SHARE of the net's
    current, and CHANGE for each change of width the least together. A line goes on through pads and forks, by the two pieces
    with the most room there; the others begin at it. One with a piece wider than ASKED was drawn before, and is drawn anew
    only where that saves more than a change of width: a finished board stays as it is when it is finished again"""
    at, _inner = _joints(pieces, ())
    on = {}                                                     # {(a piece, the node it ends at): the piece the line goes on with}
    for n, ks in at.items():
        if len(ks) > 1:
            a, b = sorted(ks, key=lambda k: (-pieces[k][0].width, k))[:2]
            on[a, n], on[b, n] = b, a
    ends = lambda k: (_node(pieces[k][0].start_x, pieces[k][0].start_y), _node(pieces[k][0].end_x, pieces[k][0].end_y))      # noqa: E731
    left = dict.fromkeys(range(len(pieces)))
    while left:
        first = next(iter(left))
        del left[first]
        line = collections.deque([first])
        for add, n in zip((line.appendleft, line.append), ends(first)):
            k = on.get((first, n))
            while k in left:
                del left[k]
                add(k)
                n = next((m for m in ends(k) if m != n), n)
                k = on.get((k, n))
        cost, came, widths = {None: 0.0}, [], sorted({pieces[k][0].width for k in line})
        for k in line:
            p, was = pieces[k]
            best = min(cost, key=lambda w: (cost[w], -(w or 0.0)))
            from_ = {w: w if cost.get(w, math.inf) <= cost[best] + (best is not None) * CHANGE else best
                     for w in widths if was - 1e-9 <= w <= p.width + 1e-9}
            cost = {w: cost[u] + (u != w and u is not None) * CHANGE + share[k] * _length(p) / w for w, u in from_.items()}
            came.append(from_)
        w = min(cost, key=lambda w: (cost[w], -w))
        had = [pieces[k][1] for k in line]
        stays = max(had) > asked + 1e-6 and cost[w] + CHANGE >= (
            sum(share[k] * _length(pieces[k][0]) / was for k, was in zip(line, had)) + CHANGE * sum(a != b for a, b in zip(had, had[1:])))
        for k, from_ in zip(reversed(line), reversed(came)):
            pieces[k][0].width, w = pieces[k][1] if stays else w, from_[w]


def _no_islands(pieces, stops, floor, least=0.0):
    """draw a wide run no longer than `floor` with a narrower run beside it as narrow as that (the text above), never
    below `least`, what a rule of the board asks. `pieces`: [[piece, its width before]] of one net on one layer,
    `stops`: the nodes a run ends at (a pad, a via)"""
    at, inner = _joints(pieces, stops)
    todo = list(range(len(pieces)))
    while todo:
        k0 = todo.pop()
        w = pieces[k0][0].width
        run, beside, stack = {k0}, set(), [k0]
        while stack:
            p = pieces[stack.pop()][0]
            for n in (_node(p.start_x, p.start_y), _node(p.end_x, p.end_y)):
                for m in at[n] if n in inner else ():
                    if m in run:
                        continue
                    if abs(pieces[m][0].width - w) < 1e-9:
                        run.add(m)
                        stack.append(m)
                    else:
                        beside.add(m)
        if (not beside or any(pieces[m][0].width > w for m in beside)
                or sum(_length(pieces[m][0]) for m in run) > floor):
            continue
        to = max(least, max(pieces[m][0].width for m in beside))
        lowered = [m for m in run if pieces[m][0].width > max(to, pieces[m][1]) + 1e-9]
        for m in lowered:
            pieces[m][0].width = max(to, pieces[m][1])
        todo += lowered


def _items(tracks):
    """{id(track): the tracks that are one item of the board with it}, of the arcs and the tracks with exposed copper"""
    arcs = collections.defaultdict(list)
    for s in tracks:
        if getattr(s, 'arc', 0):
            arcs[s.arc].append(s)
    out = {id(s): item for item in arcs.values() for s in item}
    out.update({id(s): [s] for s in tracks if getattr(s, 'mask_exposed', False) and id(s) not in out})
    return out


def _bulge(item):
    """the mm an arc reaches past its chords `item`, which every clearance is measured on"""
    s = item[0]
    a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
    c = max(((p.end_x, p.end_y) for p in item), key=lambda q: math.dist(a, q) + math.dist(b, q))
    twice = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
    if len(item) < 2 or twice < 1e-12:
        return 0.0
    ab = math.dist(a, b)
    r = ab * math.dist(b, c) * math.dist(c, a) / (2.0 * twice)
    return r - math.sqrt(max(0.0, r * r - ab * ab / 4.0))


def _one_width(drawn, items, at_width):
    """draw each of `items` at the least width of its pieces in `drawn`; False where nothing changed"""
    changed = False
    for item in items:
        got = [q for m in item for q in drawn.get(id(m), [[m, m.width]])]
        w = min(q[0].width for q in got)
        if len(got) == len(item) and all(abs(q[0].width - w) < 1e-9 for q in got):
            continue
        changed = True
        for m in item:
            drawn.pop(id(m), None)
            if w > m.width + 1e-9:
                drawn[id(m)] = [[at_width(m, w), m.width]]
    return changed


def _touching_ends(board, segments, net_id, config):
    """{(the two nodes)}: the pairs of free ends of the net that only touch (pcb_modification.close_soft_joints)"""
    import contextlib
    import io
    from pcb_modification import close_soft_joints
    view, got = copy.copy(board), []
    view.segments = list(segments)
    view._foreign_seg_arr_cache = None
    with contextlib.redirect_stdout(io.StringIO()):
        close_soft_joints(got, view, {net_id}, config)
    return {frozenset((_node(c.start_x, c.start_y), _node(c.end_x, c.end_y)))
            for r in got for c in r.get('new_segments') or ()}


def _mask_openings(board):
    """{outer copper layer: (its solder-mask openings that reach farther than the copper they open, their (x, y, reach,
    net) as an array)}, those that are drawn or a pad without copper has among them"""
    import numpy as np
    from mask_artwork import board_drawn_openings
    from paste_apertures import mask_openings
    out, more = {}, getattr(board.board_info, 'mask_to_copper_clearance', 0.0) or 0.0     # (the project's distance off one)
    for o in mask_openings(board):
        if o.margin + more > 0.0:
            out.setdefault(o.layer[0] + '.Cu', []).append(replace(o, margin=o.margin + more))
    for o in board_drawn_openings(board):
        if o.nets or o.kind != 'pad':
            out.setdefault(o.layer, []).append(replace(o, margin=more))
    return {L: (got, np.array([(*o.centre, o.reach, getattr(o, 'net_id', 0)) for o in got], dtype=float)) for L, got in out.items()}


def _mask_room(openings, net_id, track, top):
    """How far from its centre line `track` may reach before it enters a solder-mask opening of other nets beside it
    (KiCad's solder_mask_bridge); one it lies in already does not count. `top`: the widest it is asked for"""
    import numpy as np
    if track.layer not in openings:
        return math.inf
    got, at = openings[track.layer]
    vx, vy = track.end_x - track.start_x, track.end_y - track.start_y
    dx, dy = at[:, 0] - track.start_x, at[:, 1] - track.start_y
    t = np.clip((dx * vx + dy * vy) / max(vx * vx + vy * vy, 1e-18), 0.0, 1.0)
    near = np.flatnonzero((np.hypot(dx - t * vx, dy - t * vy) < at[:, 2] + top / 2.0) & (at[:, 3] != net_id))
    rooms = (got[i].track_distance(track.start_x, track.start_y, track.end_x, track.end_y) for i in near.tolist()
             if net_id not in getattr(got[i], 'nets', ()))
    return min((r for r in rooms if r >= track.width / 2.0 - 1e-6), default=math.inf)


def _grazing(board, net_id, swap, web):
    """The keys of `swap` ({id(track): its pieces}, not yet on `board`) with a piece that touches copper of its own net the
    track did not touch, over less than `web` mm, and no other copper of the net lies on the spot"""
    import numpy as np
    import shapely
    from geometry_utils import via_copper_layers
    from net_queries import expand_pad_layers
    from pour_guard import _pad_shape, _seg_shape
    from shapely.geometry import Point
    layers = list(board.board_info.copper_layers or ())
    own = [s for s in board.segments if s.net_id == net_id and not getattr(s, 'graphic', False)]
    out = set()
    for L in {s.layer for s in own if id(s) in swap}:
        tracks = [s for s in own if s.layer == L]
        items = [(id(s), _seg_shape(p), s) for s in tracks for p in swap.get(id(s), (s,))]
        items += [(None, _pad_shape(p), None) for p in (getattr(board, 'pads_by_net', None) or {}).get(net_id) or ()
                  if p.pad_type != 'np_thru_hole' and L in (layers if (p.drill or 0) > 0
                                                            else expand_pad_layers(p.layers or [], layers))]
        items += [(None, Point(v.x, v.y).buffer(v.size / 2.0), None) for v in board.vias
                  if v.net_id == net_id and L in via_copper_layers(v, layers)]
        shape = np.array([g for _k, g, _s in items], dtype=object)
        before = np.array([g if t is None else _seg_shape(t) for _k, g, t in items], dtype=object)
        whose = np.array([k or 0 for k, _g, _s in items], dtype=object)
        shapely.prepare(shape)
        tree = shapely.STRtree(shape)
        for s in tracks:
            if id(s) not in swap:
                continue
            was = _seg_shape(s)
            shapely.prepare(was)
            for p in swap[id(s)]:
                g = _seg_shape(p)
                near = tree.query(g, predicate='intersects')
                near = near[whose[near] != id(s)]
                fresh = np.flatnonzero(~shapely.intersects(was, before[near]))
                lenses = shapely.intersection(g, shape[near[fresh]])
                # (how long a spot is: its box settles nearly every one, and the farthest two corners the rest)
                x0, y0, x1, y1 = shapely.bounds(lenses).reshape(-1, 4).T
                small = ~(np.maximum(x1 - x0, y1 - y0) >= web - 1e-6)
                lenses, own_of = lenses[small], fresh[small]
                # (one neighbour over all of a spot settles it. Each is asked about all the spots still open, those the
                # track was joined to first: where many short tracks lie in a heap, uniting them all for every spot was
                # most of the pass's time)
                old = np.ones(len(near), dtype=bool)
                old[fresh] = False
                open_ = np.arange(len(lenses))
                for k in (*np.flatnonzero(old).tolist(), *fresh.tolist()):
                    if not len(open_):
                        break
                    open_ = open_[~(shapely.covers(shape[near[k]], lenses[open_]) & (own_of[open_] != k))]
                for lens, j in zip(lenses[open_], own_of[open_]):
                    at = shapely.get_coordinates(lens)
                    if len(at) and np.hypot(*(at[:, None] - at[None]).transpose(2, 0, 1)).max() >= web - 1e-6:
                        continue
                    there = near[np.arange(len(near)) != j]
                    there = there[shapely.intersects(shape[there], lens)]       # (nothing else can cover it)
                    if not shapely.union_all(shape[there]).covers(lens):
                        out.add(id(s))
                        break
                if id(s) in out:
                    break
    return out


def _back_for_the_pours(board, before, pairs):
    """PAIRS (widen_rails') without the tracks whose width leaves a pad of a poured net off its pour (pour_guard.back_for_the_pours); those
    of other nets on the pour's layers go back. BEFORE: the board's tracks as they were"""
    from kicad_parser import pour_zones
    from pour_guard import back_for_the_pours
    key = lambda s: ('arc', s.arc) if getattr(s, 'arc', 0) else id(s)       # noqa: E731  (an arc's chords go together)
    layers = {}
    for z in pour_zones(board.zones):
        if z.net_id:
            layers.setdefault(board.nets[z.net_id].name, set()).add(z.layer)

    def drawn(back):
        swap = {id(s): ps for s, ps in pairs if key(s) not in back}
        return [p for s in before for p in swap.get(id(s), (s,))], board.vias
    back = back_for_the_pours(board, (before, board.vias), drawn, sorted(layers), lambda name: list(dict.fromkeys(
        key(s) for s, _ps in pairs if s.layer in layers[name] and board.nets[s.net_id].name != name)))
    return [(s, ps) for s, ps in pairs if key(s) not in back] if back else pairs


def _takes(board, net_ids, input_file=None):
    """{net id: {the index of a pad in the net's: mm}}: the pads of NET_IDS a current runs through, and the widest track each takes, its
    short side: where the part can carry one (small_supplies' reading of the circuit: `carries`), but no pin's that draws none
    (power_paths.pads_without_current) or that senses the net by a held line of its own (sense_branch)"""
    from power_paths import pads_without_current
    from small_supplies import stands_on
    names, stands = [board.nets[i].name for i in sorted(net_ids)], stands_on(board)
    none = pads_without_current(board, names, names, input_file=input_file) if names else {}
    return {i: {k: min(p.size_x, p.size_y) for k, p in enumerate(board.pads_by_net.get(i) or ())
                if not p.sense and stands.carries(p) and (p.component_ref, p.pad_number) not in none.get(board.nets[i].name, {})} for i in net_ids}


def one_part_brings(board, net_ids, input_file=None, takes=None):
    """{net id: mm}: HOW MUCH COPPER EACH OF `net_ids` CAN USE AT MOST: one part brings its current, so no more than the pads of any one part
    and those of all the others both take, each its short side (`takes`: _takes of those nets). 0 where a current runs through
    the pads of one part alone. What a supply bears where no record says it: plane_resistance rates that width in amperes"""
    out = {}
    for i, its in (takes or _takes(board, net_ids, input_file)).items():
        by = collections.Counter()
        for k, mm in its.items():
            by[board.pads_by_net[i][k].component_ref] += mm
        out[i] = max((min(mm, sum(by.values()) - mm) for mm in by.values()), default=0.0)
    return out


def line_widths(board, names, input_file=None):
    """{net name: mm} a route step is asked to draw the nets NAMES at, which lead a current from one part to another: LINE_SHARE of
    what such a line can be of use, the short side of the second widest pad a current runs through. One with a single such pad
    is left out"""
    from power_paths import WIDEST_BY_CURRENT
    got = _takes(board, [i for i, n in board.nets.items() if n.name in set(names)], input_file)
    wide = {}
    for i, takes in got.items():
        by = collections.Counter()
        for k, mm in takes.items():
            by[board.pads_by_net[i][k].component_ref] = max(by[board.pads_by_net[i][k].component_ref], mm)
        if len(by) > 1:
            wide[board.nets[i].name] = round(min(LINE_SHARE * sorted(by.values())[-2], WIDEST_BY_CURRENT), 3)
    return wide


def _as_routed(segs, vias, pads, layers, wide):
    """(the tracks SEGS of a net, those over WIDE mm drawn at WIDE; the links to its pads and vias that they lose by it: a wide track may end
    half its width in front of the pad it leads to, `without_needless_ends`)"""
    from check_drc import pad_copper_layers, point_to_pad_distance
    from geometry_utils import point_to_segment_distance, via_on_layer
    its, links = [s if s.width <= wide + 1e-9 else _at_width(s, wide) for s in segs], []
    for s in segs:
        for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)) if s.width > wide + 1e-9 else ():
            near = [(point_to_pad_distance(x, y, p), p.global_x, p.global_y) for p in pads if s.layer in pad_copper_layers(p, layers)]
            near = min(near + [(math.hypot(x - v.x, y - v.y) - v.size / 2, v.x, v.y) for v in vias if via_on_layer(v, s.layer)], default=(math.inf,))
            if wide / 2 < near[0] <= s.width / 2 + 1e-6 and not any(
                    q is not s and q.layer == s.layer and point_to_segment_distance(x, y, q.start_x, q.start_y, q.end_x, q.end_y) <= wide / 2 for q in segs):
                links.append(replace(s, start_x=x, start_y=y, end_x=near[1], end_y=near[2], width=wide))
    return its, links


def useful_widths(board, net_ids, input_file=None, asked=None):
    """{id(track): mm}: HOW WIDE EACH TRACK OF `net_ids` CAN BE OF USE (routing_common.segment_loads). What comes along a track
    enters the net by the pads on its one side and leaves by those on its other (_takes): a track wider than the side that takes
    less adds nothing. And one part brings the current: nor does a track wider than any one part's pads and all the others' both
    take. Where that is more than the table of widths knows (WIDEST_BY_CURRENT), as on a net two connectors share by ten pins
    each, a pour is the copper for it, not a track of 23 mm: of 3400 supplies in tracks designers draw 4 wider. A pour of the
    net takes any; a track inside one, and a ground's that has one, is left out: it only leads to the pour.
    READ AS IT WAS ROUTED, so that a second look at a finished board says what the first did: no track counts wider than its net was
    ASKED for ({net id: mm}; None: as the board's records have it), since wide ones overlap and make rings where there is none, and
    no pour that the last step laid since"""
    from check_connected import point_in_polygon
    from kicad_parser import pour_zones
    from list_nets import board_grounds
    from power_paths import WIDEST_BY_CURRENT
    from protected_nets import read_power_widths_for_pcb_data
    from pour_last import before
    from routing_common import segment_loads
    if asked is None:
        told = read_power_widths_for_pcb_data(board, input_file)
        asked = {i: float(told[n.name]) for i, n in board.nets.items() if n.name in told}
    pours, grounds = collections.defaultdict(list), board_grounds(board)
    for z in pour_zones(before(getattr(board, 'zones', None))):
        if not z.in_footprint:
            pours[z.net_id].append(z)
    ids, segs, vias = {i for i in net_ids if i not in pours or board.nets[i].name not in grounds}, collections.defaultdict(list), collections.defaultdict(list)
    for s in board.segments:
        if s.net_id in ids and not getattr(s, 'graphic', False):
            segs[s.net_id].append(s)
    for v in board.vias:
        if v.net_id in ids:
            vias[v.net_id].append(v)
    out, takes = {}, _takes(board, sorted(segs), input_file)
    brings = one_part_brings(board, sorted(segs), input_file, takes)
    for i in sorted(segs):
        pads, layers = list(board.pads_by_net.get(i) or ()), board.board_info.copper_layers
        its, links = _as_routed(segs[i], vias.get(i, ()), pads, layers, asked.get(i, math.inf))
        got = segment_loads(i, its + links, vias.get(i, ()), pads, pours.get(i, ()), takes[i], layers)
        got = {id(s): got[id(t)] for s, t in zip(segs[i], its) if id(t) in got}
        for s in segs[i] if i in pours else ():
            if any(z.layer == s.layer and point_in_polygon(s.start_x, s.start_y, z.polygon) and point_in_polygon(s.end_x, s.end_y, z.polygon) for z in pours[i]):
                got.pop(id(s), None)
        out.update({k: min(mm, brings[i], WIDEST_BY_CURRENT) for k, mm in got.items()})
    return out


def beyond_asked(board, net_ids, input_file=None):
    """those of NET_IDS a finishing step draws wider than asked where there is room: the supplies, the grounds and the outputs
    of power stages (list_nets.net_roles), but for a net whose current is on record, up to where the table of widths ends
    (power_paths.recorded_widths), and an output of a class wider than the Default class. A supply's class is no end to it: of
    424 supplies in such a class designers had poured 186 and drawn 59 wider"""
    from list_nets import NetSigns, net_roles, wide_class_nets
    from power_paths import WIDEST_BY_CURRENT, recorded_widths
    signs = NetSigns(board)
    roles = net_roles(board, signs)
    by_current, by_class = {n for n, w in recorded_widths(board, input_file).items() if w < WIDEST_BY_CURRENT}, wide_class_nets(board, input_file) if input_file else ()
    return {i for i in net_ids for name in [board.nets[i].name] if name not in by_current and (
        roles.get(name, (None,))[0] in ('supply', 'ground') or name in signs.outputs and name not in by_class)}


def one_after_the_other(first, then):
    """the changes [(track, its pieces)] of two passes of widen_rails, THEN on the tracks FIRST left, as those of one"""
    more = {id(s): ps for s, ps in then}
    out = [(s, [q for p in ps for q in more.pop(id(p), (p,))]) for s, ps in first]
    return out + [(s, ps) for s, ps in then if id(s) in more]


def _most_at(board, rules):
    """`most(track)`: the widest a rule of the board lets a track be where it lies, as check_drc grades it; None where no rule that
    goes by a place, a rule area or a part's courtyard, sets a maximum (one that goes by the net: config.rule_width_bounds)"""
    its = [r for r in getattr(rules, 'rules', None) or () if (r.constraints.get('track_width') or {}).get('max') is not None]
    if not any(r.area_scoped_condition is not None or r.courtyard_condition is not None for r in its):
        return None
    rules.area_index(board)
    yards = rules.courtyard_index(board, getattr(rules, 'source', '') or getattr(board, 'source_path', '') or None, kinds=('track_width',))

    def most(track):
        hi = rules.resolve('track_width', rules.track_item(track, yards), None, track.layer).max
        return math.inf if hi is None else hi
    return most


class Room:
    """HOW WIDE a track may be drawn where it lies on `board`: the module's text, from the clearance to the keep-away bands. `via_hole`:
    the rule for copper to a via's hole, as widen_rails has it. `of` says whose track it is"""

    def __init__(self, board, config, via_hole=None):
        from obstacle_map import resolve_hole_clearance, shipped_hole_rule
        from pcb_modification import track_clears_fn
        from single_ended_routing import _keepout_gate
        self.board, self.config, self.net_id = board, config, None
        self.hole = float(resolve_hole_clearance(board, config) or 0.0)
        self.via_hole = shipped_hole_rule(config) if via_hole is None else via_hole
        self.area = getattr(config, 'area_clearance', None)
        self.keepout, self.openings = _keepout_gate(board), _mask_openings(board)
        self.clears, _base = track_clears_fn(board, config, config.clearance, getattr(config, 'net_clearances', None),
                                             float(getattr(config, 'board_edge_clearance', 0.0) or 0.0))
        self.most = _most_at(board, getattr(config, 'rules', None))

    def of(self, net_id):
        import numpy as np
        from area_clearance import foreign_holes
        from keep_away import band_meter
        self.net_id, self.band = net_id, band_meter(self.board, self.config, net_id)
        # (a via's hole at the rule the board ships with, as the router's own tracks keep it: its ring and the clearance
        # stand between them. At the board's declared floor a supply was refused its width beside every via)
        self.holes = (np.asarray(foreign_holes(self.board, net_id, max(0.0, self.hole - self.via_hole)), dtype=float).reshape(-1, 3)
                      if self.hole > 0.0 else None)
        return self

    def widest(self, piece, cap, want, steps, bulge=0.0):
        """the width up to `want`, and to `cap`, `piece` may be drawn at, one of `steps()` where not that one; its own where no wider
        one fits. `bulge`: how far the item it is a chord of reaches past it"""
        from area_clearance import _hole_room, room_width_of
        from paste_apertures import track_mask_margin
        from single_ended_routing import _terminal_room
        board, config, nid = self.board, self.config, self.net_id
        low = config.rule_width_bounds(nid, piece.layer, 0.0)       # (a rule of the board: none narrower, a pad's cap or no)
        top = max(min(want, cap), low)
        if top <= piece.width + 1e-9 or (self.area is not None and room_width_of(self.area, _at_width(piece, want)) is not None):
            return piece.width
        # what a wide item needs beside it more than its width: an arc reaches past its chords, and the opening of
        # a track with exposed copper may reach farther than the clearance
        more = 2.0 * bulge
        if getattr(piece, 'mask_exposed', False):
            more += 2.0 * max(0.0, track_mask_margin(piece, board.board_info) - config.clearance)
        q = _at_width(piece, top)
        need, d, edge, _sense = _terminal_room(q, (), board, nid, config)
        room = 2.0 * (min(d - need, edge, _hole_room(board, nid, q, self.hole, self.holes) + top / 2.0,
                          _mask_room(self.openings, nid, piece, top)) + NM) - more
        line = (piece.start_x, piece.start_y, piece.end_x, piece.end_y)
        most = self.most or (lambda _track: math.inf)
        for w in sorted({top, min(top, most(q)), *(max(w_, low) for w_ in steps())}, reverse=True):
            if (piece.width + 1e-9 < w <= min(top, room) + 1e-9 and w <= most(_at_width(piece, w)) + 1e-9 and self.clears(*line, piece.layer, nid, w + more)
                    and (self.keepout is None or not self.keepout(segments=[_at_width(piece, w)], vias=[]))
                    and (self.band is None or self.band(piece.layer, *line, w) <= self.band(piece.layer, *line, piece.width) + 1e-6)):
                return w
        return piece.width


def _at_width(piece, w):
    q = copy.copy(piece)
    q.width = w
    return q


def widen_rails(board, config, net_ids, skip=None, stats=None, pours=True, via_hole=None, useful=None):
    """THE TRACKS OF `net_ids` ON `board`, EACH AS WIDE AS IT FITS up to config.get_net_track_width (the module's text):
    [(track, its pieces)], the tracks that change. `board.segments` is left holding the pieces (pass a view), in the net
    ids `config` reads. `skip(track)`: leave it as it is. `stats` (a dict): 'pour_held', the tracks drawn narrower than
    fits, or as they were, for another net's pour. The nets go by name and their tracks by place, so that a board read
    from KiCad and the same board read from its file are drawn alike. `pours` False: for a
    count of the room, which asks neither other nets' pours nor whether a joint would only touch. `via_hole`: the rule for
    copper to a via's hole the board ships with, where the caller writes none (None: the one a routing step writes,
    obstacle_map.shipped_hole_rule). `useful` ({id(track): mm}, useful_widths): a track in it up to that where it is more than
    the net's width, the net that can use the widest first"""
    from shapely.geometry import LineString
    from area_clearance import split_segment
    from fix_kicad_drc_settings import connection_width_floor
    from kicad_parser import is_immutable_copper
    from pour_guard import PourSplitCheck
    from single_ended_routing import fixed_copper
    room, at_width = Room(board, config, via_hole), _at_width
    reach = float(getattr(config, 'neckdown_length', 0.0) or 0.0)
    floor = 2.0 * float(getattr(config, 'neckdown_taper_length', 0.0) or 0.0)
    web = connection_width_floor(board)
    pours = (PourSplitCheck(board, lambda n, L: config.layer_clearance(L, config.obstacle_clearance(n)), web=web)
             if pours else None)
    pairs, held, before = [], 0, list(board.segments)
    # (wider than asked, but never than a rule of the board lets the net be there)
    useful, most = {id(s): min(useful[id(s)], config.rule_width_bounds(s.net_id, s.layer, useful[id(s)]))
                    for s in board.segments if id(s) in useful} if useful else {}, collections.Counter()
    for s in board.segments if useful else ():
        most[s.net_id] = max(most[s.net_id], useful.get(id(s), 0.0))

    def want_of(s):
        return max(config.get_net_track_width(s.net_id, s.layer), useful.get(id(s), 0.0))

    def steps(want, s):
        # (wider than asked: by way of the width that was)
        asked = config.get_net_track_width(s.net_id, s.layer)
        return sorted({*_finer(want, asked), *_widths(asked, config.track_width)} if useful else _widths(want, config.track_width), reverse=True)
    for nid in ticking(sorted(net_ids, key=lambda n: (-most[n], board.nets[n].name))):
        own = sorted((s for s in board.segments if s.net_id == nid and not getattr(s, 'graphic', False)),
                     key=lambda s: (s.layer, *sorted((_node(s.start_x, s.start_y), _node(s.end_x, s.end_y))), s.width))
        one = _items(own)
        may = {id(s) for s in own if s.width < want_of(s) - 1e-6
               and not is_immutable_copper(s) and not (skip is not None and skip(s))}
        thin = [s for s in own if id(s) in may and _length(s) > 1e-6 and all(id(m) in may for m in one.get(id(s), ()))]
        if not thin:
            continue
        pad_at, feed = _pad_nodes(board, nid, own), nid in (getattr(config, 'feed_nets', None) or ())
        caps, gaps = {} if feed else _pad_reach(own, pad_at, reach), _own_gaps(board, nid) if feed else ()
        slim = min((min(p.size_x, p.size_y) for p in board.pads_by_net.get(nid, ())), default=0.0) if feed else 0.0
        room.of(nid)

        def widest(piece, cap, want):
            if gaps:
                at_ = LineString([(piece.start_x, piece.start_y), (piece.end_x + 1e-9, piece.end_y)])
                cap = min(cap, max(slim, min(2 * (at_.distance(q) - gap) for q, gap in gaps)))
            return room.widest(piece, cap, want, lambda: steps(want, piece), _bulge(one[id(piece)]) if getattr(piece, 'arc', 0) else 0.0)

        def drawn_at(track, ws):
            """`track` in len(ws) equal parts of these widths: one piece for each run of one width -- it is cut where its
            width changes and nowhere else"""
            at = [j for j in range(1, len(ws)) if abs(ws[j] - ws[j - 1]) > 1e-9]
            return [at_width(p, ws[j]) for p, j in zip(split_segment(track, [j / len(ws) for j in at]), [0, *at])]

        drawn = {}                      # id(track) -> [[piece, its width before]]
        with fixed_copper(board):
            for s in ticking(thin):
                ln, want = _length(s), want_of(s)
                ends = [caps.get((s.layer, _node(*e)), ()) for e in ((s.start_x, s.start_y), (s.end_x, s.end_y))]

                def cap_of(t0, t1):
                    # (wider than asked, a track is as narrow as a pad no farther from it than the pad is wide)
                    return min([c for got, off in zip(ends, (t0 * ln, (1.0 - t1) * ln)) for d, c in got
                                if d + off < (min(reach, c) if useful else reach)], default=math.inf)
                w = widest(s, cap_of(0.0, 1.0), want)
                if w >= want - 1e-9 or id(s) in one:
                    if w > s.width + 1e-9:
                        drawn[id(s)] = [[at_width(s, w), s.width]]
                    continue
                # (its ends as the file will have them: a length of seven widths is seven, read back or not)
                n, cuts, fine = max(1, int(ln / want + 10 * NM)), 0, want / 4 if feed else min(want, floor / 2.0 or want)
                # (a track wider than the taper is long is halved where it does not fit whole, down to parts of that length)
                while ln / (n << (cuts + 1)) >= fine - NM:
                    cuts += 1
                parts = split_segment(s, [j / (n << cuts) for j in range(1, n << cuts)])

                def widths_of(j, k):
                    """the widths of the parts from J on, 1 << K of them, drawn as one where that is as wide as wanted"""
                    p = copy.copy(parts[j])
                    p.end_x, p.end_y = parts[j + (1 << k) - 1].end_x, parts[j + (1 << k) - 1].end_y
                    w = widest(p, cap_of(j / (n << cuts), (j + (1 << k)) / (n << cuts)), want)
                    return [w] * (1 << k) if not k or w >= want - 1e-9 else widths_of(j, k - 1) + widths_of(j + (1 << k - 1), k - 1)
                got = [[at_width(p, w), s.width] for p, w in zip(parts, [w for j in range(n) for w in widths_of(j << cuts, cuts)])]
                if any(p.width > w0 + 1e-9 for p, w0 in got):
                    drawn[id(s)] = got
        items = list({id(item): item for item in one.values()}.values())
        _one_width(drawn, items, at_width)
        if not drawn:
            continue
        stops = {(L, n) for L, n in pad_at}
        vias = {_node(v.x, v.y) for v in board.vias if v.net_id == nid}
        while True:
            for L in {s.layer for s in own}:
                its = [(q, s) for s in own if s.layer == L for q in drawn.get(id(s), [[s, s.width]])]
                if useful:
                    _even([q for q, _s in its], [useful.get(id(s), 0.0) / (most[nid] or 1.0) for _q, s in its], config.get_net_track_width(nid, L))
                _no_islands([q for q, _s in its], {n for l_, n in stops if l_ == L} | vias, config.get_net_track_width(nid, L) if feed else floor, config.rule_width_bounds(nid, L, 0.0))
            if not _one_width(drawn, items, at_width):
                break
        swap, seen = {}, set()
        for s in ticking(thin):
            got = [p for p, _w0 in drawn.get(id(s), ())]
            if id(s) in seen or not any(p.width > s.width + 1e-9 for p in got):
                continue
            want = want_of(s)
            item = one.get(id(s))
            if item is not None:
                seen.update(id(m) for m in item)
                fit, new = got[0].width, [at_width(m, got[0].width) for m in item]
                if pours is not None and pours.zones and pours.squeezed(nid, s.layer, fit, item, new):
                    held += 1
                    new = next((n for w in steps(want, s) if s.width + 1e-9 < w < fit - 1e-9
                                for n in ([at_width(m, w) for m in item],)
                                if not pours.squeezed(nid, s.layer, w, item, n)), None)
                    if new is None:
                        continue
                if pours is not None:
                    pours.commit(nid, item, new)
                for m, p in zip(item, new):
                    swap[id(m)] = [p]
                    pairs.append((m, [p]))
                continue
            cut_by = (pours is not None and pours.zones
                      and (lambda new, t=s: pours.squeezed(nid, t.layer, max(p.width for p in new), [t], new)))
            ws = [p.width for p in got]
            new = drawn_at(s, ws)
            if cut_by and cut_by(new):
                # (raised piece by piece, each as far as the pour allows: the rest of a long track is wide all the same)
                held += 1
                n = max(len(got), int(_length(s) / want), 1)
                fits = [ws[k * len(ws) // n] for k in range(n)]
                ws, todo = [s.width] * n, [(n // 2, n), (0, n // 2)] if n > 1 else [(0, 1)]
                while todo:
                    # (a run of pieces at once where the pour bears it, else its halves; one piece at the widest it bears)
                    a, b = todo.pop()
                    if max(fits[a:b]) <= s.width + 1e-9:
                        continue
                    if not cut_by(drawn_at(s, ws[:a] + fits[a:b] + ws[b:])):
                        ws[a:b] = fits[a:b]
                    elif b - a > 1:
                        todo += [((a + b) // 2, b), (a, (a + b) // 2)]
                    else:
                        less = [w for w in steps(want, s) if s.width + 1e-9 < w < fits[a] - 1e-9]
                        while less:                             # (the widest first; a narrower one cuts no more)
                            w = less[len(less) // 2]
                            if cut_by(drawn_at(s, ws[:a] + [w] + ws[b:])):
                                less = less[len(less) // 2 + 1:]
                            else:
                                ws[a], less = w, less[:len(less) // 2]
                new = drawn_at(s, ws)
            if max(ws) <= s.width + 1e-9:
                continue
            if pours is not None:
                pours.commit(nid, [s], new)
            swap[id(s)] = new
            pairs.append((s, new))
        # (a count of the room does not ask which joints only touch: that is a few tracks, and slow to ask)
        was = _touching_ends(board, board.segments, nid, config) if swap and pours is not None else ()
        while swap and pours is not None:
            drawn_on = [p for s in board.segments for p in swap.get(id(s), (s,))]
            made = {n for j in _touching_ends(board, drawn_on, nid, config) - was for n in j}
            back = {k for k, ps in swap.items() if any(_node(p.start_x, p.start_y) in made or _node(p.end_x, p.end_y)
                                                       in made for p in ps)} | _grazing(board, nid, swap, web)
            back |= {id(m) for k in back for m in one.get(k, ())}
            if not back:
                break
            swap = {k: ps for k, ps in swap.items() if k not in back}
            pairs = [(s, ps) for s, ps in pairs if id(s) not in back]
        if swap:
            board.segments = [p for s in board.segments for p in swap.get(id(s), (s,))]
            board._foreign_seg_arr_cache = None
    kept = _back_for_the_pours(board, before, pairs) if pairs and pours is not None and pours.zones else pairs
    if len(kept) < len(pairs):
        held += len(pairs) - len(kept)
        pairs, swap = kept, {id(s): ps for s, ps in kept}
        board.segments = [p for s in before for p in swap.get(id(s), (s,))]
        board._foreign_seg_arr_cache = None
    if stats is not None:
        stats['pour_held'] = held
    return pairs


def without_needless_ends(board, pairs):
    """PAIRS (widen_rails'), and `board.segments` with them, without the pieces that lie on one pad or via of their net from
    end to end and join nothing now that the tracks are wide: a track left without a piece has none in its pair. Asked of
    StrictRemovalModel, which check_weird names such copper by: no pad, joint or web is lost for it. No other piece is
    asked, so a way round of the net's own stays; nor a chord of an arc or a track with exposed copper, one item each. What
    leads a track on to the middle of its pad or via stays, as wherever copper is cleaned up: the last look laid it."""
    from check_drc import pad_copper_layers, point_to_pad_distance
    from connectivity import COINCIDENCE_TOL
    from geometry_utils import via_on_layer
    from kicad_parser import pad_on_layer
    from pcb_modification import MIDDLE_NEAR, collapse_strict_redundant
    vias = collections.defaultdict(list)
    for v in board.vias:
        vias[v.net_id].append(v)

    def on_one(p):
        """one end of P is in the copper of a pad or via, the other no farther off it than half the track's width"""
        off = [lambda x, y, q=pad_on_layer(q, p.layer, joins=True): point_to_pad_distance(x, y, q)
               for q in board.pads_by_net.get(p.net_id) or () if p.layer in pad_copper_layers(q, board.board_info.copper_layers)]
        off += [lambda x, y, v=v: math.hypot(x - v.x, y - v.y) - v.size / 2 for v in vias[p.net_id] if via_on_layer(v, p.layer)]
        return any(min(d) <= COINCIDENCE_TOL and max(d) <= p.width / 2
                   for d in ((f(p.start_x, p.start_y), f(p.end_x, p.end_y)) for f in off))
    ends = [p for h, ps in pairs if not getattr(h, 'arc', 0) and not getattr(h, 'mask_exposed', False)
            for p in ps if on_one(p)]
    if not ends:
        return pairs
    collapse_strict_redundant([{'new_segments': ends}], board, {p.net_id for p in ends}, keep_input_copper=True, keep_middles=MIDDLE_NEAR)
    gone = {id(p) for p in ends} - {id(s) for s in board.segments}
    if not gone:
        return pairs
    board._foreign_seg_arr_cache = None
    return [(h, [p for p in ps if id(p) not in gone]) for h, ps in pairs]


def narrow_places(pcb, tracks, net_id, want, branch=()):
    """[{'mm', 'narrowest_mm', 'layers', 'pads', 'at', 'more_squares'}], the worst first: WHERE THE NET IS NARROWER THAN `want`
    mm: its `tracks` under it that hang together, by their ends or by a via, for more than one neck's length
    (pad_neck_zone_mm). As in thin_supplies the neck at a pad and a `branch` to pads that carry no current are not counted,
    nor a net with a pour, which carries its current.
    'pads': those of the net the place ends on ('U1.3'), 'at': the middle of its longest narrow track, [x, y],
    'more_squares': what it adds to the net's resistance over a track of the width asked for, in squares of copper"""
    from check_drc import pad_copper_layers, point_to_pad_distance
    from connectivity import COINCIDENCE_TOL
    from geometry_utils import via_copper_layers
    from kicad_parser import pour_zones
    if any(z.net_id == net_id and not z.in_footprint for z in pour_zones(pcb.zones)):
        return []
    zone, pads, layers = pad_neck_zone_mm(), pcb.pads_by_net.get(net_id) or (), list(pcb.board_info.copper_layers or ())
    thin = [s for s in tracks if s.width < want - 1e-3 and id(s) not in branch and _length(s) > 1e-9]
    ends = {id(s): [(s.layer, _node(s.start_x, s.start_y)), (s.layer, _node(s.end_x, s.end_y))] for s in thin}
    root = {n: n for two in ends.values() for n in two}

    def find(n):
        while root[n] != n:
            root[n] = root[root[n]]
            n = root[n]
        return n

    def join(ns):
        for n in ns[1:]:
            root[find(n)] = find(ns[0])
    for two in ends.values():
        join(two)
    for v in pcb.vias:
        if v.net_id == net_id:
            join([n for L in via_copper_layers(v, layers) for n in ((L, _node(v.x, v.y)),) if n in root])
    places = collections.defaultdict(list)
    for s in thin:
        places[find(ends[id(s)][0])].append((s, _length(s) - pad_neck_mm(s, pads, want, zone)))
    out = []
    for got in places.values():
        mm = sum(m for _s, m in got)
        if mm <= zone:
            continue
        far, _m = max(got, key=lambda sm: sm[1])
        tips = {(s.layer, q) for s, _m in got for q in ((s.start_x, s.start_y), (s.end_x, s.end_y))}
        on = {f'{p.component_ref}.{p.pad_number}' for p in pads for L, q in tips
              if (getattr(p, 'polygons', None) or math.dist(q, (p.global_x, p.global_y)) <= math.hypot(p.size_x, p.size_y) / 2 + COINCIDENCE_TOL)
              and L in pad_copper_layers(p, layers) and point_to_pad_distance(*q, p) <= COINCIDENCE_TOL}
        out.append(dict(mm=round(mm, 1), narrowest_mm=round(min(s.width for s, m in got if m > 1e-6), 4),
                        layers=[L for L in layers if any(s.layer == L for s, _m in got)], pads=sorted(on),
                        at=[round((far.start_x + far.end_x) / 2, 2), round((far.start_y + far.end_y) / 2, 2)],
                        more_squares=round(sum(m / s.width - m / want for s, m in got), 1)))
    return sorted(out, key=lambda r: (-r['more_squares'], r['at']))


def said_places(rows, most=5):
    """one line on the narrow places `rows` [(net, the width asked for, narrow_places' row)], the worst first, or ''"""
    rows = sorted(rows, key=lambda r: (-r[2]['more_squares'], r[0]))
    return '; '.join(f"{net} {r['mm']:g} mm down to {r['narrowest_mm']:g} of {want:g} mm "
                     + (f"at {', '.join(r['pads'][:3])}{', ..' if len(r['pads']) > 3 else ''}" if r['pads'] else f"round ({r['at'][0]:g}, {r['at'][1]:g})")
                     + f" ({'/'.join(L.replace('.Cu', '') for L in r['layers'])})"
                     for net, want, r in rows[:most]) + (f'; {len(rows) - most} more' if len(rows) > most else '')


def thin_supplies(pcb, asked, input_file=None, also=()):
    """{net: {'asked_mm', 'under_mm', 'length_mm', 'narrowest_mm', 'places'}}, the most millimetres first: the supplies of PCB
    (list_nets.net_roles), and the nets named in ALSO, that lie in tracks alone, no pour of theirs on it, and narrower than ASKED(name) mm, for more
    than one neck's length in all (pad_neck_zone_mm). Not counted is what is narrow on purpose: a neck at a pad
    (pad_neck_mm) and a branch to pads that carry no current (routing_common.power_branch_ids). 'places': narrow_places'
    rows of the net"""
    from kicad_parser import pour_zones
    from list_nets import NetSigns, net_roles
    from routing_common import power_branch_ids
    signs = NetSigns(pcb)
    roles = net_roles(pcb, signs)
    poured = {z.net_id for z in pour_zones(pcb.zones) if not z.in_footprint}
    laid = {i: [] for i, n in pcb.nets.items() if i not in poured and (n.name in also or (
        len(n.pads) > 2 or n.name in signs.carried) and roles.get(n.name, (None,))[0] == 'supply')}
    for s in pcb.segments:
        if s.net_id in laid and not getattr(s, 'graphic', False):
            laid[s.net_id].append(s)
    zone = pad_neck_zone_mm()
    branch = power_branch_ids(pcb, [s for k in laid.values() for s in k], sorted(pcb.nets[i].name for i in laid), input_file)
    out = {}
    for i, segs in laid.items():
        name = pcb.nets[i].name
        want = asked(name)
        thin = [(s, _length(s) - pad_neck_mm(s, pcb.pads_by_net.get(i) or (), want, zone))
                for s in segs if s.width < want - 1e-3 and id(s) not in branch]
        under = sum(mm for _s, mm in thin)
        if under > zone:
            out[name] = dict(asked_mm=want, under_mm=round(under, 1), length_mm=round(sum(map(_length, segs)), 1),
                             narrowest_mm=min(s.width for s, mm in thin if mm > 1e-6), places=narrow_places(pcb, segs, i, want, branch))
    return dict(sorted(out.items(), key=lambda r: (-r[1]['under_mm'], r[0])))
