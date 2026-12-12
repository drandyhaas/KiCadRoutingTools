"""A POCKET'S WAYS OUT, COUNTED AGAINST THE NETS THAT NEED THEM -- and the poured net's pad of an over-full pocket
tied inside it (route_bus._pocket_ties, after the supply ties).

A bus's lanes leave a part beside them standing in a pocket of its own layer: a strip between two lanes, closed at one
end, a gap one track wide at the other, the lanes of the other layers over it at their pitch so that no via fits
inside. The step's walls tests ask each pad ALONE, at the fab ladder's finest rung (route_bus.walled_grade: the cage,
a via site, the pocket of a pad whose net's other bare pads stand beside it), and each pad of such a part has its way
out -- the same one. A way out serves one net. Measured: a decoupling capacitor between two ball arrays, its two pads
a rail's and the ground's, in a strip of its layer with one gap between two of the bus's escape vias, a track wide,
and no place for a via of the chain's size; both pads read free, the chain's route step gave the gap to the ground
pad's via -- 7 mm of track out through it -- and the rail's pad, whose net has no pour and no way but that gap,
shipped open at every pass and every size.

THE QUESTION (full): of the bare pads a part has on one layer, of two or more nets -- the pads the step's pads test
asks (route_bus._cage_pads), none on a layer its own net pours on, which its pour joins -- can every net have a way
out AT ONCE, at the sizes the chain routes at? A net's way is a track from its pads, over the cells of their layer
with room for it (the step's own raster: placement.reachability's slack field over the walls no later step moves,
route_bus._walls), to
  * a place a via of the chain's stands clear on every layer, on the route step's tap grid (a via site: one way) --
    one off its own pad first, as route_bus.ball_way takes them;
  * copper its net already has that reaches on (a track, a via, a plated pad -- not another bare pad of its net);
  * or the edge of the view (the cage test's own: a gap out of the pocket, one way for each track it has room for).
The nets are served in turn, each by its nearest way with the ways before it standing as copper at the track's pitch
(a via's at its own). Where some order serves them all the part's pads have their ways; where NO ORDER DOES the
pocket holds more nets than it has ways out, and the nets the best order leaves are named. Asked first in a view a
via's reach wide, where only a via site or the net's copper is a way, and of the whole view only where that is not
enough: most parts stand beside their own via sites.

THE ANSWER (tie, way_out): the pad of a POURED net of such a pocket -- its pour on another layer, one via away -- is
tied INSIDE the pocket, by field_ties.way: a stub and a via to its pour's main body, the other nets' ways out held
as copper while it is searched, in the box of the ground the pad reaches with those ways held. The gap is then the
pad's that has no pour, and its way through it is laid too (way_out): a track to the first place past the gap a via
of the chain's fits. At the sizes the board stands at there is by the question's own answer no via inside; the
caller asks again a rung of the fab ladder at a time, for those ties alone (route_bus._pocket_ties, as the supply
cuts' ties are)."""
import collections
import copy
import itertools
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
EPS = 1e-6
ORDERS = 3          # the nets of one pocket asked in every order up to this many; past it, each net first once


def _rooms(walls, pcb, nid, pads, home, layers, view, rung, step):
    """net `nid`'s rooms in `view`, on `walls` (route_bus._walls: its walls and its own copper): {free: the cells of
    `home` a track of `rung` fits (its own copper's too), via_ok: those of the route step's tap grid where a via of
    `rung` stands clear on every layer, joined: the cells of its copper that reaches on (not a bare pad's), own: its
    pads' cells (`pads`: the part's), start: those cells' indices}"""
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

    def rect(q, grow=0.0):
        i0 = int(math.floor((q.global_x - q.size_x / 2 - grow - view[0]) / step))
        i1 = int(math.ceil((q.global_x + q.size_x / 2 + grow - view[0]) / step))
        j0 = int(math.floor((q.global_y - q.size_y / 2 - grow - view[1]) / step))
        j1 = int(math.ceil((q.global_y + q.size_y / 2 + grow - view[1]) / step))
        return max(j0, 0), min(j1, h), max(i0, 0), min(i1, w)
    # (the net's bare pads in the view are no copper that reaches on: route_bus._pocketed's reading)
    bare = np.zeros((h, w), dtype=bool)
    for q in pcb.nets[nid].pads:
        if home in q.layers and view[0] - 1 <= q.global_x <= view[2] + 1 and view[1] - 1 <= q.global_y <= view[3] + 1 \
                and rb._bare_pad(pcb, q):
            j0, j1, i0, i1 = rect(q, step)
            bare[j0:j1, i0:i1] = True
    mine = np.zeros((h, w), dtype=bool)
    for q in pads:
        j0, j1, i0, i1 = rect(q)
        mine[j0:j1, i0:i1] = True
    mine &= own
    return dict(free=free, via_ok=via_ok, joined=own & ~ndimage.binary_dilation(bare), own=mine,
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


def _served(rooms, order, edge, rung, step):
    """{net: its way} of the nets `order` served in turn, each with the ways before it standing"""
    tb = vb = None
    got = {}
    for nid in order:
        way = _nearest(rooms[nid], edge, tb, vb)
        if way is None:
            continue
        got[nid] = way
        t2, v2 = _standing(way, rooms[nid]['free'].shape, rung, step)
        tb, vb = (t2, v2) if tb is None else (tb | t2, vb | v2)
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


def ask(pcb, foot, home, nets, fixed, rung, poured=()):
    """THE QUESTION of the pads `nets` {net id: [its bare pads]} of the part `foot` on the layer `home`, `fixed` the
    nets whose copper no later step moves, `rung` (track, via, clearance) the sizes asked at, `poured` the nets with
    a pour: asked last of each order's ties, so that of two orders that serve as many nets the one that leaves a
    POURED net is taken -- its pad is one via from its pour, the other's has its way out or nothing. None where every
    net has its way at once; else {served: {net id: the kind of its way}, left: [net ids with none], ways: {net id: (its
    way ALONE as a line [(x, y)], its kind) -- None with none}, site: the same to the nearest via site or copper of
    its net (the view's edge no way), box: {net id: the box of the ground it reaches with the others' ways
    standing}, view}"""
    import numpy as np
    from scipy import ndimage
    import route_bus as rb
    from kicad_parser import is_immutable_copper
    layers = list(pcb.board_info.copper_layers)
    crop = rb._cropped(pcb, foot)
    pads = [p for ps in nets.values() for p in ps]
    xs, ys = [p.global_x for p in pads], [p.global_y for p in pads]
    step = rb.CAGE_STEP
    ids = sorted(nets, key=lambda n: (n in poured, pcb.nets[n].name, n))
    orders = list(itertools.permutations(ids)) if len(ids) <= ORDERS else \
        [tuple(ids[k:] + ids[:k]) for k in range(len(ids))]
    best = rooms = view = None
    for reach, edge in ((near_view(rung), False), (rb.CAGE_VIEW, True)):
        view = (min(xs) - reach, min(ys) - reach, max(xs) + reach, max(ys) + reach)
        rooms = {n: _rooms(rb._walls(crop, fixed, n, is_immutable_copper), pcb, n, nets[n], home, layers, view, rung,
                           step) for n in ids}
        best = None
        for order in orders:
            got = _served(rooms, order, edge, rung, step)
            if len(got) == len(ids):
                return None
            if best is None or len(got) > len(best[1]):
                best = (order, got)
    order, got = best
    shape = rooms[ids[0]]['free'].shape
    alone = {n: _nearest(rooms[n], True) for n in ids}
    box = {}
    for n in ids:
        # (the ground the net reaches with the others' ways out standing: where its tie is searched)
        tb = None
        for m in ids:
            if m != n and alone[m] is not None:
                t2, _v2 = _standing(alone[m], shape, rung, step)
                tb = t2 if tb is None else tb | t2
        free = rooms[n]['free'] if tb is None else rooms[n]['free'] & (~tb | rooms[n]['own'])
        lab, _k = ndimage.label(free, structure=np.ones((3, 3), dtype=bool))
        here = np.isin(lab, [k for k in np.unique(lab.ravel()[rooms[n]['start']]) if k])
        jj, ii = np.nonzero(here)
        if len(jj):
            box[n] = (view[0] + ii.min() * step, view[1] + jj.min() * step, view[0] + (ii.max() + 1) * step,
                      view[1] + (jj.max() + 1) * step)
    # (...and each net's way ALONE to the nearest place a via of the chain's fits, or copper of its net: where a way
    # out laid for it ends -- way_out)
    site = {n: _nearest(rooms[n], False) for n in ids}
    as_line = lambda w: (_line(w[0], shape, view, step), w[1]) if w else None      # noqa: E731
    return dict(served={n: got[n][1] for n in got}, left=[n for n in ids if n not in got],
                ways={n: as_line(alone[n]) for n in ids}, site={n: as_line(site[n]) for n in ids}, box=box, view=view)


def full(pcb, path, refs, names, rung, only=None):
    """THE POCKETS THAT HOLD MORE NETS THAN THEY HAVE WAYS OUT on `pcb` (the board at `path`), at `rung` (track, via,
    clearance: the sizes the chain routes at): of the pads the step's pads test asks beside the arrays `refs` (`names`
    the bus nets, full: route_bus._cage_pads), each part's bare surface pads on one layer, of two or more nets, none
    on a layer its net pours on -- asked together (ask). `only`: the parts asked, where given.
    [{ref, layer, nets: {net name: ['REF.PAD']}, served: {net name: 'via' | 'net' | 'edge'}, left: [net names],
    pads: the left nets' ['REF.PAD'], poured: [net names poured on another layer], ways, site, box (ask's, by net
    name), ids: {net name: id}}]"""
    import route_bus as rb
    bus = set(names)
    fixed = rb._fixed_nets(pcb, path, bus)
    ids_ = {i for i, nn in pcb.nets.items() if nn.name in bus}
    asked = rb._cage_pads(pcb, refs, bus, [s for s in pcb.segments if s.net_id in ids_ and
                                           not getattr(s, 'graphic', False)],
                          [v for v in pcb.vias if v.net_id in ids_])
    layers = list(pcb.board_info.copper_layers)
    pours = collections.defaultdict(set)
    for z in pcb.zones or ():
        if z.net_id:
            pours[z.net_id].add(z.layer)
    out = []
    for ref in sorted(asked):
        if only is not None and ref not in only:
            continue
        foot = pcb.footprints.get(ref)
        if foot is None:
            continue
        by_layer = collections.defaultdict(lambda: collections.defaultdict(list))
        for p in asked[ref]:
            on = [L for L in layers if L in p.layers]
            if len(on) != 1 or (p.drill or 0) or p.pad_type == 'np_thru_hole' or on[0] in pours.get(p.net_id, ()) \
                    or not rb._bare_pad(pcb, p):
                continue
            by_layer[on[0]][p.net_id].append(p)
        for home in sorted(by_layer):
            nets = by_layer[home]
            if len(nets) < 2:
                continue
            got = ask(pcb, foot, home, nets, fixed, rung, {n for n in nets if pours.get(n)})
            if got is None:
                continue
            nm = {n: pcb.nets[n].name for n in nets}
            key = lambda p: f'{ref}.{p.pad_number}'      # noqa: E731
            out.append(dict(
                ref=ref, layer=home, nets={nm[n]: sorted(key(p) for p in ps) for n, ps in nets.items()},
                served={nm[n]: k for n, k in got['served'].items()}, left=sorted(nm[n] for n in got['left']),
                pads=sorted(key(p) for n in got['left'] for p in nets[n]),
                poured=sorted(nm[n] for n in nets if pours.get(n)), ids={nm[n]: n for n in nets},
                ways={nm[n]: w for n, w in got['ways'].items()}, site={nm[n]: w for n, w in got['site'].items()},
                box={nm[n]: b for n, b in got['box'].items()}, view=got['view']))
    return out


def tie(a, pocket, filled, track, via, drill):
    """THE POURED NETS' PADS OF `pocket` (one of full's) TIED INSIDE IT on the board `a` (parsed), at the active
    rules' sizes (field_ties.way's): each, in its net's name's order, a stub and a via from its pad to the main body
    of a pour of its net on another layer (`filled` {(net name, layer): [polygon]}: field_ties._pours), searched in
    the box of the ground the pad reaches with the pocket's other nets' ways out held as copper (`track` wide; a way
    that ends in a via, that via `via` / `drill`) -- so the tie takes no way out another net of the pocket has. A
    tie laid is copper to the next. Returns {'tracks', 'vs' (as field_ties._pass returns them), 'tied': {'REF.PAD':
    mm}, 'none': {'REF.PAD': why it has no tie}, 'board': `a` with the ties on it}"""
    import field_ties
    import route_bus as rb
    from kicad_parser import Segment, Via
    cu = list(a.board_info.copper_layers)
    name = {i: n.name for i, n in a.nets.items()}
    area = lambda P: abs(sum(P[k][0] * P[(k + 1) % len(P)][1] - P[(k + 1) % len(P)][0] * P[k][1]  # noqa: E731
                             for k in range(len(P)))) / 2.0
    tracks, vs, tied, none = [], [], {}, {}
    board = copy.copy(a)
    board.segments, board.vias = list(a.segments), list(a.vias)
    for nm in pocket['poured']:
        nid = pocket['ids'][nm]
        box = pocket['box'].get(nm)
        mains = [(L, max(ps, key=area)) for (n_, L), ps in sorted(filled.items())
                 if n_ == nm and L != pocket['layer'] and ps]
        for key in pocket['nets'][nm]:
            ref, num = key.rsplit('.', 1)
            pad = next((p for p in a.footprints[ref].pads if str(p.pad_number) == num), None)
            if pad is None or box is None or not mains:
                none[key] = 'no such pad on the board' if pad is None else \
                    'no ground of its own in the pocket' if box is None else \
                    'no pour of its net filled on another layer'
                continue
            # (the box of its ground and a track's width more: the grid points at the ground's edge are in it)
            bx = (box[0] - track, box[1] - track, box[2] + track, box[3] + track)
            held = copy.copy(board)
            held.segments, held.vias = list(board.segments), list(board.vias)
            for m, way in sorted(pocket['ways'].items()):
                if m == nm or not way:
                    continue
                pts, kind = way
                held.segments += [Segment(p[0], p[1], q[0], q[1], track, pocket['layer'], pocket['ids'][m])
                                  for p, q in zip(pts, pts[1:])]
                if kind == 'via':
                    held.vias.append(Via(pts[-1][0], pts[-1][1], via, drill, [cu[0], cu[-1]], pocket['ids'][m]))
            fills = [(L, c) for L, c in ((L, rb._clip_box(P, bx)) for L, P in mains) if c]
            if not fills:
                none[key] = 'no pour of its net over the pocket'
                continue
            got = field_ties.way(held, pad, bx, fills,
                                 pours=[(L, P) for (n_, L), ps in filled.items() if n_ != nm for P in ps])
            if got.get('why'):
                none[key] = got['why']
                continue
            tied[key] = got['length']
            tracks += got['tracks']
            vs += got['vs']
            board.segments += [Segment(t['start'][0], t['start'][1], t['end'][0], t['end'][1], t['width'],
                                       t['layer'], t['net_id']) for t in got['tracks']]
            board.vias += [Via(v['x'], v['y'], v['size'], v['drill'], list(v['layers']), v['net_id'])
                           for v in got['vs']]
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
    route step past the gap, as a fanned-out ball does past its escape. Returns {'tracks', 'vs', 'joined':
    {'REF.PAD': mm}, 'none': {'REF.PAD': why}, 'board': `board` with the ways on it}"""
    import field_ties
    from kicad_parser import Segment
    from routing_defaults import FINE_TAP_GRID_STEP as TAP
    tracks, vs, joined, none = [], [], {}, {}
    b = copy.copy(board)
    b.segments, b.vias = list(board.segments), list(board.vias)
    for nm in sorted(pocket['nets']):
        if nm in pocket['poured']:
            continue
        to = pocket['site'].get(nm)
        for key in pocket['nets'][nm]:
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
