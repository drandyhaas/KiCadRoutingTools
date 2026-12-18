"""A POCKET'S WAYS OUT, COUNTED AGAINST THE PADS THAT NEED THEM -- and the poured nets' pads of an over-full pocket
tied inside it (route_bus._pocket_ties, after the supply ties), or, where the lanes leave them no place inside it,
tied before the lanes of a lay made again (route_bus.route_buses, field_ties.lay_rails).

A bus's lanes leave the parts beside them standing in a pocket of their layer: a strip between two lanes, closed at
one end, a gap one track wide at the other, the lanes of the other layers over it at their pitch so that no via fits
inside. The step's walls tests ask each pad ALONE, at the fab ladder's finest rung (route_bus.walled_grade: the cage,
a via site, the pocket of a pad whose net's other bare pads stand beside it), and each pad of such a part has its way
out -- the same one. A way out serves one net. Measured: a decoupling capacitor between two ball arrays, its two pads
a rail's and the ground's, in a strip of its layer with one gap between two of the bus's escape vias, a track wide,
and no place for a via of the chain's size; both pads read free, the chain's route step gave the gap to the ground
pad's via -- 7 mm of track out through it -- and the rail's pad, whose net has no pour and no way but that gap,
shipped open at every pass and every size.

THE QUESTION (full): of the bare pads the step's pads test asks (route_bus._cage_pads), none on a layer its own net
pours on, which its pour joins -- can every pad of a pocket have its way out AT ONCE, at the sizes the chain routes
at? A pad's way is a track from it, over the cells of its layer with room for it (the step's own raster:
placement.reachability's slack field over the walls no later step moves, route_bus._walls), to
  * a place a via of the chain's stands clear on every layer, on the route step's tap grid (a via site: one way) --
    one off its own pad first, as route_bus.ball_way takes them;
  * copper its net already has that reaches on (a track, a via, a plated pad -- not another bare pad of its net), or
    the way of a pad of its net served before it: two pads of a net joined by a track share the way of one;
  * or the edge of the view (the cage test's own: a gap out of the pocket, one way for each track it has room for).
The pads are served in turn, each by its nearest way with the ways before it standing -- another net's as copper at
the track's pitch (a via's at its own). Where some order serves them all the pads have their ways; where NO ORDER
DOES the pocket holds more pads than it has ways out, and the pads the best order leaves are named. Asked first in a
view a via's reach wide, where only a via site or the net's copper is a way, and of the whole view only where that
is not enough: most parts stand beside their own via sites.

A POCKET IS THE ROOM, NOT THE PART. Each part's bare pads on a layer are asked by themselves first, and every pad's
way is kept; the parts whose ways, so found, cannot stand together -- two lines nearer than a track's pitch, a line
through another's via, two vias on one place -- stand in ONE pocket, and its pads are asked together, across the
parts. Asked part by part, a row of capacitors in one strip of their layer, the lanes of every other layer under the
row, each read two ways for its two pads -- the same two for every part of the row -- and the row was handed on with
one via place for six pads: the chain gave it to a rail, and the ground shipped open at two of them. A part whose
ways cross no other part's is a pocket by itself, as it was asked before, and so is one over-full by itself: its
shortage is its own, named and answered as it was. A part whose bare pads are of a single net is no pocket by itself
(its pad joins nothing it has to share), and stands in another's where its way crosses it.

THE ANSWER (tie, way_out): the pad of a POURED net of such a pocket -- its pour on another layer, one via away -- is
tied INSIDE the pocket, by field_ties.way: a stub and a via to its pour's main body, the other nets' ways out held
as copper while it is searched, in the box of the ground the pad reaches with those ways held -- a pad tied needs
no way out, and the pads a round of ties leaves are asked again with the tied pads' ways released. The gap is then the
pad's that has no pour, and its way through it is laid too (way_out): a track to the first place past the gap a via
of the chain's fits. At the sizes the board stands at there is by the question's own answer no via inside; the
caller asks again a rung of the fab ladder at a time, for those ties alone (route_bus._pocket_ties, as the supply
cuts' ties are). A poured pad its pour gives no tie place inside the pocket at any rung -- its pour not over the
pocket, or over it only as a strip no via fits -- is answered as a pad with no pour is: the pocket's other poured
pads tied inside it, and its way out laid (the pocket's `out`). A pocket that neither answers has its poured pads
tied BEFORE the lanes, a via beside each (field_ties.lay_rails), and its group laid again round them
(route_bus.route_buses)."""
import collections
import copy
import itertools
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
EPS = 1e-6
ORDERS = 3          # the pads of one pocket asked in every order up to this many; past it, each pad first once


def _rect(q, view, shape, step, grow=0.0):
    """the cells (j0, j1, i0, i1) of pad `q`'s box in a raster of `view`, `grow` wider"""
    h, w = shape
    i0 = int(math.floor((q.global_x - q.size_x / 2 - grow - view[0]) / step))
    i1 = int(math.ceil((q.global_x + q.size_x / 2 + grow - view[0]) / step))
    j0 = int(math.floor((q.global_y - q.size_y / 2 - grow - view[1]) / step))
    j1 = int(math.ceil((q.global_y + q.size_y / 2 + grow - view[1]) / step))
    return max(j0, 0), min(j1, h), max(i0, 0), min(i1, w)


def _net_rooms(walls, pcb, nid, home, layers, view, rung, step):
    """net `nid`'s rooms in `view`, on `walls` (route_bus._walls: its walls and its own copper): {free: the cells of
    `home` a track of `rung` fits (its own copper's too), via_ok: those of the route step's tap grid where a via of
    `rung` stands clear on every layer, joined: the cells of its copper that reaches on (not a bare pad's), copper:
    the cells of its own copper}"""
    import numpy as np
    from scipy import ndimage
    import route_bus as rb
    if os.path.join(HERE, '..', 'py_placer') not in sys.path:
        sys.path.insert(0, os.path.join(HERE, '..', 'py_placer'))
    from placement.reachability import slack_field
    track, via, clearance = rung
    s, own, D = slack_field(walls, nid, home, view, clearance, None, step)
    free = s >= track - EPS
    via_ok = D >= via / 2.0 - EPS
    for L in layers:
        if L != home:
            _s, _o, D2 = slack_field(walls, nid, L, view, clearance, None, step)
            via_ok &= D2 >= via / 2.0 - EPS
    h, w = free.shape
    via_ok &= rb._tap_cells(view, w, h, step)
    # (the net's bare pads in the view are no copper that reaches on: route_bus._pocketed's reading)
    bare = np.zeros((h, w), dtype=bool)
    for q in pcb.nets[nid].pads:
        if home in q.layers and view[0] - 1 <= q.global_x <= view[2] + 1 and view[1] - 1 <= q.global_y <= view[3] + 1 \
                and rb._bare_pad(pcb, q):
            j0, j1, i0, i1 = _rect(q, view, (h, w), step, step)
            bare[j0:j1, i0:i1] = True
    return dict(free=free, via_ok=via_ok, joined=own & ~ndimage.binary_dilation(bare), copper=own)


def _rooms(net_rooms, pads, view, step):
    """the rooms of the pads `pads` of a net (`net_rooms`: _net_rooms' of that net in `view`): its free, via_ok and
    joined, with own: the pads' cells, start: those cells' indices"""
    import numpy as np
    shape = net_rooms['free'].shape
    mine = np.zeros(shape, dtype=bool)
    for q in pads:
        j0, j1, i0, i1 = _rect(q, view, shape, step)
        mine[j0:j1, i0:i1] = True
    mine &= net_rooms['copper']
    return dict(free=net_rooms['free'], via_ok=net_rooms['via_ok'], joined=net_rooms['joined'], own=mine,
                start=np.flatnonzero(mine.ravel()).tolist())


def _way(free, via_ok, joined, start, edge):
    """the nearest way from the cells `start`: (its cells, 'net' | 'via' | 'edge') -- a walk of the free cells, to
    one of `joined`, to one of `via_ok`, or (`edge`) to the view's edge; None where there is none"""
    h, w = free.shape
    f, vo, jn = free.ravel(), via_ok.ravel(), joined.ravel()
    seen = bytearray(h * w)
    prev = {}
    dq = collections.deque()
    for u in start:
        seen[u] = 1
        prev[u] = -1
        dq.append(u)
    first = set(start)
    while dq:
        u = dq.popleft()
        j, i = divmod(u, w)
        kind = 'net' if jn[u] and u not in first else 'via' if vo[u] else \
            'edge' if edge and (i == 0 or j == 0 or i == w - 1 or j == h - 1) else None
        if kind:
            path = []
            while u != -1:
                path.append(u)
                u = prev[u]
            return path[::-1], kind
        for dj in (-1, 0, 1):
            jj = j + dj
            if jj < 0 or jj >= h:
                continue
            for di in (-1, 0, 1):
                ii = i + di
                if ii < 0 or ii >= w or (not dj and not di):
                    continue
                v = jj * w + ii
                if seen[v] or not f[v]:
                    continue
                if dj and di and not (f[j * w + ii] and f[jj * w + i]):
                    continue        # (no step between two closed cells)
                seen[v] = 1
                prev[v] = u
                dq.append(v)
    return None


def _nearest(room, edge, tb=None, vb=None):
    """net's nearest way in its rooms `room`, the cells `tb` closed to its track and `vb` to its via: a via site off
    its own pad first, one in it only where there is no other way"""
    import numpy as np
    free = room['free'] if tb is None else room['free'] & (~tb | room['own'])
    vo = room['via_ok'] if vb is None else room['via_ok'] & ~vb
    jn = room['joined'] & free
    return _way(free, vo & ~room['own'], jn, room['start'], edge) or \
        (_way(free, vo, np.zeros_like(free), room['start'], False) if (vo & room['own']).any() else None)


def _standing(way, shape, rung, step):
    """a way as copper to the nets asked after it: (the cells closed to their track, the cells closed to their via)
    -- a track's pitch off its line, a via's off its via"""
    import numpy as np
    from scipy import ndimage
    track, via, clearance = rung
    path, kind = way
    line = np.zeros(shape, dtype=bool)
    line.ravel()[path] = True
    d = ndimage.distance_transform_edt(~line) * step
    tb, vb = d < track + clearance - EPS, d < track / 2.0 + clearance + via / 2.0 - EPS
    if kind == 'via':
        at = np.zeros(shape, dtype=bool)
        at.ravel()[path[-1]] = True
        d = ndimage.distance_transform_edt(~at) * step
        tb |= d < via / 2.0 + clearance + track / 2.0 - EPS
        vb |= d < via + clearance - EPS
    return tb, vb


def _served(rooms, order, edge, rung, step, net_of):
    """{pad: its way} of the pads `order` served in turn, each with the ways before it standing: another net's
    (`net_of` {pad: its net}) as copper to it, its own net's as copper of its net that reaches on -- a pad may end
    on the way of a pad of its net served before it"""
    import numpy as np
    stand = {}          # net -> [the cells its ways close to another net's track, to its via, the ways' cells]
    got = {}
    for k in order:
        n = net_of[k]
        tb = vb = None
        for m, (t2, v2, _cells) in stand.items():
            if m != n:
                tb, vb = (t2, v2) if tb is None else (tb | t2, vb | v2)
        room, mine = rooms[k], stand.get(n)
        if mine is not None:
            on = np.zeros(room['free'].shape, dtype=bool)
            on.ravel()[mine[2]] = True
            room = dict(room, free=room['free'] | on, joined=room['joined'] | on)
        way = _nearest(room, edge, tb, vb)
        if way is None:
            continue
        got[k] = way
        t2, v2 = _standing(way, room['free'].shape, rung, step)
        if mine is None:
            stand[n] = [t2, v2, list(way[0])]
        else:
            mine[0], mine[1] = mine[0] | t2, mine[1] | v2
            mine[2] += list(way[0])
    return got


def _line(path, shape, view, step):
    """a way's cells as the corners of its line [(x, y)]"""
    w = shape[1]
    pts = [(view[0] + (u % w + 0.5) * step, view[1] + (u // w + 0.5) * step) for u in path]
    out = pts[:1]
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        if abs((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])) > 1e-12:
            out.append(b)
    return out + pts[-1:] if len(pts) > 1 else out


def near_view(rung):
    """how far round a part's pads the question is asked first: a via of `rung` (track, via, clearance) beside the
    pad either way, its clearance, and a track's pitch more"""
    track, via, clearance = rung
    return 2.0 * (via + clearance) + track + clearance


def _key(p):
    return f'{p.component_ref}.{p.pad_number}'


def ask(pcb, crop, home, pads, fixed, rung, poured=()):
    """THE QUESTION of the bare pads `pads` on the layer `home`, asked together: `crop` the board round them
    (route_bus._cropped), `fixed` the nets whose copper no later step moves, `rung` (track, via, clearance) the sizes
    asked at, `poured` the nets with a pour: asked last of each order's ties, so that of two orders that serve as
    many pads the one that leaves a POURED net's is taken -- its pad is one via from its pour, the other's has its
    way out or nothing. {full: whether no order serves every pad, lines: {'REF.PAD': (its way in the best order as a
    line [(x, y)], its kind 'via' | 'net' | 'edge')}} and, where full, served: {'REF.PAD': the kind of its way}, left:
    ['REF.PAD' with none], ways: {'REF.PAD': (its way ALONE as a line, its kind) -- None with none}, site: the same
    to the nearest via site or copper of its net (the view's edge no way), box: {'REF.PAD': the box of the ground it
    reaches with the other nets' ways standing}, room: {'REF.PAD': the same with the ways of the other nets that
    have no pour alone standing}, view}"""
    import numpy as np
    from scipy import ndimage
    import route_bus as rb
    from kicad_parser import is_immutable_copper
    layers = list(pcb.board_info.copper_layers)
    by = collections.defaultdict(list)      # (pads of one number on a part are one pad, asked as one)
    for p in pads:
        by[_key(p)].append(p)
    net_of = {k: ps[0].net_id for k, ps in by.items()}
    xs, ys = [p.global_x for p in pads], [p.global_y for p in pads]
    step = rb.CAGE_STEP
    ids = sorted(by, key=lambda k: (net_of[k] in poured, pcb.nets[net_of[k]].name, net_of[k], k))
    orders = list(itertools.permutations(ids)) if len(ids) <= ORDERS else \
        [tuple(ids[k:] + ids[:k]) for k in range(len(ids))]
    best = rooms = view = None
    for reach, edge in ((near_view(rung), False), (rb.CAGE_VIEW, True)):
        view = (min(xs) - reach, min(ys) - reach, max(xs) + reach, max(ys) + reach)
        nets = {}
        for n in sorted(set(net_of.values())):
            nets[n] = _net_rooms(rb._walls(crop, fixed, n, is_immutable_copper), pcb, n, home, layers, view, rung, step)
        rooms = {k: _rooms(nets[net_of[k]], by[k], view, step) for k in ids}
        best = None
        for order in orders:
            got = _served(rooms, order, edge, rung, step, net_of)
            if best is None or len(got) > len(best[1]):
                best = (order, got)
            if len(got) == len(ids):
                break
        if len(best[1]) == len(ids):
            break
    order, got = best
    shape = rooms[ids[0]]['free'].shape
    as_line = lambda w: (_line(w[0], shape, view, step), w[1]) if w else None      # noqa: E731
    lines = {k: as_line(got[k]) for k in got}
    if len(got) == len(ids):
        return dict(full=False, lines=lines)
    alone = {k: _nearest(rooms[k], True) for k in ids}

    def ground(k, standing):
        """the box of the ground pad `k` reaches with the ways out of the pads `standing` standing (None: none)"""
        tb = None
        for m in standing:
            if alone[m] is not None:
                t2, _v2 = _standing(alone[m], shape, rung, step)
                tb = t2 if tb is None else tb | t2
        free = rooms[k]['free'] if tb is None else rooms[k]['free'] & (~tb | rooms[k]['own'])
        lab, _k = ndimage.label(free, structure=np.ones((3, 3), dtype=bool))
        here = np.isin(lab, [c for c in np.unique(lab.ravel()[rooms[k]['start']]) if c])
        jj, ii = np.nonzero(here)
        if not len(jj):
            return None
        return (view[0] + ii.min() * step, view[1] + jj.min() * step, view[0] + (ii.max() + 1) * step,
                view[1] + (jj.max() + 1) * step)
    box, room = {}, {}
    for k in ids:
        # (the ground the pad reaches with the other nets' ways out standing: where its tie is searched -- and, once
        # the other poured nets' pads stand tied, with the ways of the nets with no pour alone: a pad tied has its
        # way to its pour and needs no way out of the pocket, tie)
        others = [m for m in ids if net_of[m] != net_of[k]]
        got_ = ground(k, others)
        if got_ is not None:
            box[k] = got_
        got_ = ground(k, [m for m in others if net_of[m] not in poured])
        if got_ is not None:
            room[k] = got_
    # (...and each pad's way ALONE to the nearest place a via of the chain's fits, or copper of its net: where a way
    # out laid for it ends -- way_out)
    site = {k: _nearest(rooms[k], False) for k in ids}
    return dict(full=True, lines=lines, served={k: got[k][1] for k in got}, left=[k for k in ids if k not in got],
                ways={k: as_line(alone[k]) for k in ids}, site={k: as_line(site[k]) for k in ids}, box=box, room=room,
                view=view)


def _off(p, a, b):
    """the distance from point `p` to the run a-b"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _gap(P, Q):
    """the least distance between the lines `P` and `Q` [(x, y)] (a line of one point: that point)"""
    def cross(a, b, c, d):
        o = lambda u, v, w: (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0])      # noqa: E731
        return o(a, b, c) * o(a, b, d) < 0 and o(c, d, a) * o(c, d, b) < 0
    runs = lambda L: list(zip(L, L[1:])) or [(L[0], L[0])]      # noqa: E731
    best = math.inf
    for a, b in runs(P):
        for c, d in runs(Q):
            if cross(a, b, c, d):
                return 0.0
            best = min(best, _off(a, c, d), _off(b, c, d), _off(c, a, b), _off(d, a, b))
    return best


def together(wa, wb, rung):
    """whether two pads' ways (each (its line [(x, y)], its kind), as ask's `lines`) can stand TOGETHER at `rung`
    (track, via, clearance): their lines a track's pitch apart, a line a via's room off the other's via, two vias a
    via's pitch apart"""
    track, via, clearance = rung
    (pa, ka), (pb, kb) = wa, wb
    if _gap(pa, pb) < track + clearance - EPS:
        return False
    room = via / 2.0 + clearance + track / 2.0
    if ka == 'via' and _gap(pa[-1:], pb) < room - EPS:
        return False
    if kb == 'via' and _gap(pb[-1:], pa) < room - EPS:
        return False
    return not (ka == 'via' and kb == 'via' and _gap(pa[-1:], pb[-1:]) < via + clearance - EPS)


def full(pcb, path, refs, names, rung, only=None, of=None):
    """THE POCKETS THAT HOLD MORE PADS THAN THEY HAVE WAYS OUT on `pcb` (the board at `path`), at `rung` (track, via,
    clearance: the sizes the chain routes at): of the pads the step's pads test asks beside the arrays `refs` (`names`
    the bus nets, full: route_bus._cage_pads), the bare surface pads on one layer, none on a layer its net pours on.
    Each part's are asked by themselves; of the parts that have their ways so, those whose ways cannot stand together
    are one pocket (together), and a pocket of two or more nets is asked whole (ask); a part over-full by itself is
    a pocket by itself. `only`: the parts asked, where given. `of`: the parts whose
    pads are asked in place of the pads test's -- a pocket's, asked of the board its lanes were laid on, where the
    pads test (which asks the pads by the bus's copper) names none.
    [{ref: its parts ('A+B'), refs: [its parts], layer, nets: {net name: ['REF.PAD']}, net_of: {'REF.PAD': net name},
    served: {'REF.PAD': 'via' | 'net' | 'edge'}, left: [the names of the nets with a pad left], pads: the pads left
    ['REF.PAD'], poured: [net names poured on another layer], ways, site, box, room (ask's, by pad), ids: {net name:
    id}}]"""
    import types
    import route_bus as rb
    bus = set(names)
    fixed = rb._fixed_nets(pcb, path, bus)
    ids_ = {i for i, nn in pcb.nets.items() if nn.name in bus}
    if of is None:
        asked = rb._cage_pads(pcb, refs, bus, [s for s in pcb.segments if s.net_id in ids_ and
                                               not getattr(s, 'graphic', False)],
                              [v for v in pcb.vias if v.net_id in ids_])
    else:
        asked = {r: [p for p in pcb.footprints[r].pads if p.net_id and p.net_name and p.pad_type != 'np_thru_hole'
                     and len(pcb.nets[p.net_id].pads) > 1] for r in sorted(of) if r in pcb.footprints}
    layers = list(pcb.board_info.copper_layers)
    pours = collections.defaultdict(set)
    for z in pcb.zones or ():
        if z.net_id:
            pours[z.net_id].add(z.layer)
    poured = {n for n in pours if pours[n]}
    parts = collections.defaultdict(list)       # (layer, part) -> its bare pads there
    for ref in sorted(asked):
        if (only is not None and ref not in only) or pcb.footprints.get(ref) is None:
            continue
        for p in asked[ref]:
            on = [L for L in layers if L in p.layers]
            if len(on) != 1 or (p.drill or 0) or p.pad_type == 'np_thru_hole' or on[0] in pours.get(p.net_id, ()) \
                    or not rb._bare_pad(pcb, p):
                continue
            parts[on[0], ref].append(p)
    # each part by itself: whether its pads have their ways, and every pad's way
    alone = {k: ask(pcb, rb._cropped(pcb, pcb.footprints[k[1]]), k[0], ps, fixed, rung, poured)
             for k, ps in sorted(parts.items())}
    # the parts whose ways cannot stand together are one pocket
    root = {k: k for k in parts}

    def find(k):
        while root[k] != k:
            root[k] = root[root[k]]
            k = root[k]
        return k
    reach = rung[0] + rung[1] + 2.0 * rung[2]
    span = {}
    for k, got in alone.items():
        pts = [q for ln, _kind in got['lines'].values() for q in ln]
        span[k] = (min(q[0] for q in pts) - reach, min(q[1] for q in pts) - reach, max(q[0] for q in pts) + reach,
                   max(q[1] for q in pts) + reach) if pts else None
    keys = sorted(parts)
    for i, a in enumerate(keys):
        for b in keys[i + 1:]:
            if a[0] != b[0] or alone[a]['full'] or alone[b]['full'] or span[a] is None or span[b] is None \
                    or find(a) == find(b) or span[a][0] > span[b][2] or span[b][0] > span[a][2] \
                    or span[a][1] > span[b][3] or span[b][1] > span[a][3]:
                continue
            if any(not together(wa, wb, rung) for wa in alone[a]['lines'].values()
                   for wb in alone[b]['lines'].values()):
                root[find(a)] = find(b)
    pockets = collections.defaultdict(list)
    for k in keys:
        pockets[find(k)].append(k)
    out = []
    for members in sorted(pockets.values()):
        home = members[0][0]
        pads = [p for k in members for p in parts[k]]
        if len({p.net_id for p in pads}) < 2:
            continue
        if len(members) == 1:
            got = alone[members[0]]
        else:
            feet = [q for _h, r in members for q in pcb.footprints[r].pads]
            got = ask(pcb, rb._cropped(pcb, types.SimpleNamespace(pads=feet)), home, pads, fixed, rung, poured)
        if not got['full']:
            continue
        nm = {p.net_id: pcb.nets[p.net_id].name for p in pads}
        net_of = {_key(p): nm[p.net_id] for p in pads}
        nets = collections.defaultdict(list)
        for p in pads:
            nets[nm[p.net_id]].append(_key(p))
        out.append(dict(
            ref='+'.join(r for _h, r in members), refs=[r for _h, r in members], layer=home,
            nets={n: sorted(set(ks)) for n, ks in nets.items()}, net_of=net_of, served=got['served'],
            left=sorted({net_of[k] for k in got['left']}), pads=sorted(got['left']),
            poured=sorted(n for i, n in nm.items() if pours.get(i)), ids={n: i for i, n in nm.items()},
            ways=got['ways'], site=got['site'], box=got['box'], room=got['room'], view=got['view']))
    return out


def tie(a, pocket, filled, track, via, drill):
    """THE POURED NETS' PADS OF `pocket` (one of full's) TIED INSIDE IT on the board `a` (parsed), at the active
    rules' sizes (field_ties.way's): each, in its net's name's order, a stub and a via from its pad to the main body
    of a pour of its net on another layer (`filled` {(net name, layer): [polygon]}: field_ties._pours), searched in
    the box of the ground the pad reaches with the pocket's other nets' ways out held as copper (`track` wide; a way
    that ends in a via, that via `via` / `drill`) -- so the tie takes no way out another net of the pocket has. A
    tie laid is copper to the next.

    A PAD TIED NEEDS NO WAY OUT: its way is to its pour, and that stands. So the pads a round leaves with no tie are
    asked again, while a round ties one more, with the ways of the pads tied no longer held -- searched then in the
    box of the ground they reach with the ways of the nets with no pour alone standing (ask's `room`; the ways of the
    poured pads not yet tied held as copper all the same). The first round is asked as before, every other net's way
    held: where it ties every pad, its ties stand as they were. Measured: a capacitor of two poured nets, a rail's and
    the ground's, in a strip between two lanes of its layer with one place a via of the chain's fits, each pad's way
    out the same one: each pad's tie was searched with the other's way to that place held, the rail's found a finer
    via's place beside its pad, and the ground's -- that one place still held for a pad already tied -- had none at
    any rung, and the whole group was laid again.

    The pads of the pocket's `out` ['REF.PAD'] (route_bus._pocket_ties': poured pads whose pour gave them no tie
    place inside the pocket at any rung) are not tied: their ways out are held as an unpoured net's are, and laid by
    way_out.

    Returns {'tracks', 'vs' (as field_ties._pass returns them), 'tied': {'REF.PAD': mm}, 'none': {'REF.PAD': why it
    has no tie}, 'board': `a` with the ties on it}"""
    import field_ties
    import route_bus as rb
    from kicad_parser import Segment, Via
    cu = list(a.board_info.copper_layers)
    area = lambda P: abs(sum(P[k][0] * P[(k + 1) % len(P)][1] - P[(k + 1) % len(P)][0] * P[k][1]  # noqa: E731
                             for k in range(len(P)))) / 2.0
    tracks, vs, tied, none = [], [], {}, {}
    board = copy.copy(a)
    board.segments, board.vias = list(a.segments), list(a.vias)
    mains = {nm: [(L, max(ps, key=area)) for (n_, L), ps in sorted(filled.items())
                  if n_ == nm and L != pocket['layer'] and ps] for nm in pocket['poured']}
    out = set(pocket.get('out') or ())      # (the poured pads answered by a way out instead: way_out)
    todo = [(nm, key) for nm in pocket['poured'] for key in pocket['nets'][nm] if key not in out]
    again = False
    while todo:
        left = []
        for nm, key in todo:
            # (asked again, a pad of another net tied: its way out released, the ground the unpoured nets' ways leave)
            freed = again and any(pocket['net_of'][m] != nm for m in tied)
            box = pocket['room'].get(key) if freed else pocket['box'].get(key)
            ref, num = key.rsplit('.', 1)
            pad = next((p for p in a.footprints[ref].pads if str(p.pad_number) == num), None)
            if pad is None or box is None or not mains[nm]:
                none[key] = 'no such pad on the board' if pad is None else \
                    'no ground of its own in the pocket' if box is None else \
                    'no pour of its net filled on another layer'
                left.append((nm, key))
                continue
            # (the box of its ground and a track's width more: the grid points at the ground's edge are in it)
            bx = (box[0] - track, box[1] - track, box[2] + track, box[3] + track)
            held = copy.copy(board)
            held.segments, held.vias = list(board.segments), list(board.vias)
            for m, way in sorted(pocket['ways'].items()):
                if pocket['net_of'][m] == nm or not way or (again and m in tied):
                    continue
                pts, kind = way
                mid = pocket['ids'][pocket['net_of'][m]]
                held.segments += [Segment(p[0], p[1], q[0], q[1], track, pocket['layer'], mid)
                                  for p, q in zip(pts, pts[1:])]
                if kind == 'via':
                    held.vias.append(Via(pts[-1][0], pts[-1][1], via, drill, [cu[0], cu[-1]], mid))
            fills = [(L, c) for L, c in ((L, rb._clip_box(P, bx)) for L, P in mains[nm]) if c]
            if not fills:
                none[key] = 'no pour of its net over the pocket'
                left.append((nm, key))
                continue
            got = field_ties.way(held, pad, bx, fills,
                                 pours=[(L, P) for (n_, L), ps in filled.items() if n_ != nm for P in ps])
            if got.get('why'):
                none[key] = got['why']
                left.append((nm, key))
                continue
            none.pop(key, None)
            tied[key] = got['length']
            tracks += got['tracks']
            vs += got['vs']
            board.segments += [Segment(t['start'][0], t['start'][1], t['end'][0], t['end'][1], t['width'],
                                       t['layer'], t['net_id']) for t in got['tracks']]
            board.vias += [Via(v['x'], v['y'], v['size'], v['drill'], list(v['layers']), v['net_id'])
                           for v in got['vs']]
        if len(left) == len(todo):
            break
        todo, again = left, True
    return {'tracks': tracks, 'vs': vs, 'tied': tied, 'none': none, 'board': board}


def way_out(board, pocket, filled, grow):
    """THE WAY OUT, LAID FOR THE PADS IT WAS LEFT TO: each bare pad of `pocket` whose net has NO pour given a track
    of its own layer out of the pocket, on `board` (parsed: tie's, the poured pads' ties standing on it), at the
    active rules' sizes -- from the pad to the nearest place a via of the chain's stands clear on every layer, or to
    copper of its net that reaches on (ask's `site`: the place the step's own remedies take for a pad's way,
    route_bus.ball_way), by field_ties.way: a run measured against the copper as it stands, which takes a gap that
    is an exact fit for the track. Searched in the box of that way, `grow` wider. No via is laid: where the track
    ends the route step has every layer.

    The gap is a way the chain's plan takes (it reads a via's reach exactly) and its search does not (it rounds the
    reach up to its grid's cells, a quarter cell more). The step's walls test asks the search's question
    (route_bus._on_route_grid) and names the pad walled in the moment the poured pad's via stands on the one via
    site the pocket had, so the ties' gate takes that via out again; and left to the plan, the pad's way is one of a
    rail's many legs, dropped with every leg after the first that crosses a route. Laid here, the pad starts the
    route step past the gap, as a fanned-out ball does past its escape. A pad of the pocket's `out` (a poured net's
    pad its pour gave no tie place inside the pocket at any rung: route_bus._pocket_ties) is given its way out the
    same. Returns {'tracks', 'vs', 'joined': {'REF.PAD': mm}, 'none': {'REF.PAD': why}, 'board': `board` with the ways
    on it}"""
    import field_ties
    from kicad_parser import Segment
    from routing_defaults import FINE_TAP_GRID_STEP as TAP
    tracks, vs, joined, none = [], [], {}, {}
    b = copy.copy(board)
    b.segments, b.vias = list(board.segments), list(board.vias)
    out = set(pocket.get('out') or ())
    for nm in sorted(pocket['nets']):
        for key in pocket['nets'][nm]:
            if nm in pocket['poured'] and key not in out:
                continue
            to = pocket['site'].get(key)
            ref, num = key.rsplit('.', 1)
            pad = next((p for p in b.footprints[ref].pads if str(p.pad_number) == num), None)
            if pad is None or not to:
                none[key] = 'no such pad on the board' if pad is None else \
                    'no place for a via and no copper of its net on its way out'
                continue
            pts = to[0]
            # (its end: the point of the route step's tap grid the raster's cell holds -- route_bus._tap_cells)
            end = tuple(round(round(c / TAP) * TAP, 6) for c in pts[-1]) if to[1] == 'via' else pts[-1]
            xs, ys = [q[0] for q in pts] + [pad.global_x], [q[1] for q in pts] + [pad.global_y]
            bx = (min(xs) - grow, min(ys) - grow, max(xs) + grow, max(ys) + grow)
            got = field_ties.way(b, pad, bx, [], joined=[(end[0], end[1], pocket['layer'])],
                                 pours=[(L, P) for (n_, L), ps in filled.items() if n_ != nm for P in ps])
            if got.get('why'):
                none[key] = got['why']
                continue
            if got['vs']:
                none[key] = 'its way out of the pocket changes layer'
                continue
            joined[key] = got['length']
            tracks += got['tracks']
            b.segments += [Segment(t['start'][0], t['start'][1], t['end'][0], t['end'][1], t['width'], t['layer'],
                                   t['net_id']) for t in got['tracks']]
    return {'tracks': tracks, 'vs': vs, 'joined': joined, 'none': none, 'board': b}
