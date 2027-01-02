"""What the board says, handed to the compiled placement.

`grid_router.Placement` (rust_router/src/place_model.rs, place_anneal.rs)
holds one arrangement of the parts, weighs every term of the objective and
the overlap, and makes the anneal's moves. It knows parts, nets and turns by
number and every shape as an offset from its part's origin. `Compiled` reads
those off the placer's own state once -- each part put at the origin at each
turn it can have and asked what it always answers (`quench._Part`,
`simple.Model`) -- and translates both ways from then on, so no shape is
measured here in a way of its own.

Two things are asked of Python while the compiled placement runs, on the few
boards that have them: how far a part reaches into a rule area's band
(`LegalityContext.keepout_excess`) and what two parts' heights say of them
(`heights.Heights.verdict`).
"""
from __future__ import annotations

from typing import Dict, List

from .edge_seat import SEAT_GAP_MM
from .legality import CONTAINMENT_FRAC, bodyless_pad_shape, far_boxes
from .parser import shape_boxes, union_boxes

#: how the compiled placement names the kinds of move, in its order
KINDS = ('shift', 'turn', 'swap', 'jump', 'dock', 'gshift', 'gturn', 'gswap', 'escape')
#: ... a hint's kinds and a board's edges
HINTS = {'near': 0, 'apart': 1, 'within': 2, 'edge': 3}
EDGES = {'N': 0, 'S': 1, 'W': 2, 'E': 3}
#: a net on more parts than this reaches everywhere by design, and draws no part
#: to it (`Compiled.core.wants`)
DRAWN_FANOUT = 20
#: mm more than the board's clearance before a pad counts as asking for more
CLOSE = 1e-6


def _turn_key(rot) -> float:
    """An angle in [0, 360), to a millionth of a degree."""
    rot = round(rot % 360.0, 6)
    return 0.0 if rot >= 360.0 else rot


def _faces(sides) -> int:
    """The faces of a part's `sides`, a bit each."""
    return ('F' in sides) + 2 * ('B' in sides)


def turns_alike(part, fp) -> bool:
    """Whether every quarter turn leaves `part` the same to the placer: its
    pads (place, net, size, shape, drill) map onto each other turned about
    its origin, and every box it is priced by -- courtyard or body, the
    grade's, the far side, the pad copper, the drawn box -- is the same at
    each turn. A one-pin test point or fiducial with a round pad and a
    square courtyard: turning it changes nothing but its picture, so the
    anneal leaves its turn alone."""
    if fp is None or not fp.pads or part.rot % 90:
        return False
    pads = []
    for p in fp.pads:
        sx, sy, shape = float(p.size_x), float(p.size_y), (p.shape or '').lower()
        round_ = shape in ('circle', 'rect', 'roundrect', 'oval') and abs(sx - sy) < 1e-6
        if not round_ or getattr(p, 'hole_x', None) is not None:
            return False
        pads.append((round(p.local_x, 4), round(p.local_y, 4), p.net_id, shape, round(sx, 4),
                     round(float(p.drill or 0.0), 4), tuple(sorted(p.layers or ()))))
    turned = sorted((round(-y, 4) + 0.0, round(x, 4) + 0.0, *rest) for x, y, *rest in pads)
    if turned != sorted((x + 0.0, y + 0.0, *rest) for x, y, *rest in pads):
        return False

    def boxes(rot):
        out = [part.rect(0.0, 0.0, rot), part.grade_rect(0.0, 0.0, rot),
               part.padbox(0.0, 0.0, rot), part.drawn_rect(0.0, 0.0, rot)]
        own = getattr(out[0], 'boxes', None)    # a courtyard of several boxes
        out += sorted(own) if own else []
        far = part.tht_rect(0.0, 0.0, rot)
        out += sorted(far_boxes(far)) if far is not None else []
        return [None if b is None else tuple(round(v, 4) for v in b) for b in out]
    first = boxes(part.rot)
    for q in (90.0, 180.0, 270.0):
        rot = (part.rot + q) % 360.0
        part.ensure_rotation(rot)
        if boxes(rot) != first:
            return False
    return True


class Compiled:
    """The compiled placement of `model` with `movable` free to move and
    `seats` ({ref: `edge_seat.EdgeSeat`}) held on their edges: `core`, and the
    names it goes by. `sync` takes the state's live poses over, `show` writes
    the compiled ones back into the state."""

    def __init__(self, model, movable, seats=None):
        from .simple_anneal import rules
        self.model, self.state = model, model.state
        st = self.state
        self.names = sorted(st.parts)
        self.id = {r: i for i, r in enumerate(self.names)}
        self.seats = dict(seats or {})
        self.mov = sorted(r for r in movable if r in st.parts)
        self.movset = frozenset(self.mov)
        #: the board less the margin the legality gate holds a courtyard to
        #: (`QuenchState.usable`: the larger of the clearance and the edge
        #: clearance), so a pose inside it is never refused for the edge
        self.inner = tuple(st.usable)
        self.span = max(self.inner[2] - self.inner[0], self.inner[3] - self.inner[1])
        fps = st.pcb_data.footprints
        #: each group's movable members, and the groups no fixed part holds
        self.groups = [m for m in ([r for r in m if r in self.movset] for _n, m in model.groups)
                       if len(m) >= 2]
        free = [m for _n, m in model.groups if len(m) >= 2 and all(r in self.movset for r in m)]

        # two parts of one footprint can change places: seated on one edge or
        # neither (a seated part's pose is on its own edge, a free part's on none)
        def kind(r):
            return (st.parts[r].footprint_name, self.seats[r].edge if r in self.seats else None)
        by: Dict[tuple, List[str]] = {}
        for r in self.mov:
            by.setdefault(kind(r), []).append(r)
        self.twins = {r: [o for o in by[kind(r)] if o != r] for r in self.mov}
        self._turns()
        self.roofs = self._roofs()
        self.barring = frozenset(r for r in self.names if self._barred(r))
        drawn = self.roofs | (self.barring & set(st.legality_ctx.graphics if st.legality_ctx else ()))
        alike = [r for r in self.mov if r not in drawn and turns_alike(st.parts[r], fps.get(r))]
        spec = self._spec()
        seated = [{'part': self.id[r], 'axis': s.axis,
                   'lines': [(self.turn[_turn_key(q)], ln.coord, [tuple(f) for f in ln.free])
                             for q, ln in s.lines.items()]} for r, s in sorted(self.seats.items())]
        nums = rules()
        can = {'swap': any(self.twins.values()), 'gshift': bool(self.groups),
               'gturn': bool(self.groups), 'gswap': len(free) >= 2}
        #: the kinds of move this board can make
        self.kinds = [k for k in KINDS if can.get(k, True)]
        nums['weights'] = [nums['weights'][k] if k in self.kinds else 0.0 for k in KINDS]
        moves = {'movable': self.ids(self.mov), 'groups': [self.ids(m) for m in self.groups],
                 'free': [self.ids(m) for m in free],
                 'twins': [self.ids(self.twins.get(r, ())) for r in self.names],
                 'alike': self.ids(alike), 'seats': seated, **nums}
        from .simple import grid_router
        self.core = grid_router.Placement(spec, moves, self._live(), self._band(), self._heights())

    # -- names ------------------------------------------------------------------
    def ids(self, refs):
        return [self.id[r] for r in refs]

    def placed(self, new):
        """{ref: pose} as the compiled placement takes a move."""
        return [(self.id[r], x, y, _turn_key(rot)) for r, (x, y, rot) in new.items()]

    def named(self, moves):
        """... and a move it gives as {ref: pose}."""
        return {self.names[i]: (x, y, rot) for i, x, y, rot in moves}

    def _live(self):
        P = self.state.parts
        return [(P[r].x, P[r].y, _turn_key(P[r].rot)) for r in self.names]

    def sync(self):
        """Every part put where the state has it, everything weighed anew."""
        self.core.put(self._live())
        return self

    def show(self, poses=None):
        """The movable parts put, in the state, where the compiled placement
        has them (or the parts of `poses`, {ref: pose}, where it says)."""
        from .simple_anneal import _place
        P = self.state.parts
        if poses is None:
            poses = {r: q for r, q in zip(self.names, self.core.poses()) if r in self.movset}
        for r, (x, y, rot) in poses.items():
            p = P[r]
            if (x, y, rot) != (p.x, p.y, _turn_key(p.rot)):     # one left alone keeps its own angle
                p.ensure_rotation(rot)
                _place(self.state, r, x, y, rot)

    # -- what Python is asked ---------------------------------------------------
    def _band(self):
        """mm a part at a pose reaches into the board's rule-area keep-out
        bands past what the gate admits (#1031); None without one."""
        ctx = self.state.legality_ctx
        if ctx is None or ctx.keepouts is None or not ctx.keepouts.active:
            return None
        names = self.names
        return lambda r, x, y, rot: ctx.keepout_excess(names[r], x, y, rot)

    def _areas(self):
        """Those rule areas as rings (the outline, then its holes), and how far
        from one a part's copper cannot be in its band: every landing the
        measure looks at lies on a pad or within half a grid cell's diagonal
        of its middle (`RuleAreaKeepouts.landings`)."""
        if self._band() is None:
            return [], 0.0
        k = self.state.legality_ctx.keepouts
        return ([[[tuple(map(float, q[:2])) for q in ring] for ring in a['rings']] for a in k.areas],
                k.band + k.grid_step * 0.7072 + 1e-5)

    def _heights(self):
        """What the heights say of a pair (#1443): (one fits under the other,
        mm2 their bodies share under a raised one), or None; None on a board
        where no part has room under it."""
        st = self.state
        if not st.covers:
            return None
        names, P, judge = self.names, st.parts, st.heights.verdict

        def ask(a, x, y, rot, b, u, v, turn):
            a, b = names[a], names[b]
            got = judge(a, (x, y, rot), P[a].bounds_by_rot[0.0], P[a].side,
                        b, (u, v, turn), P[b].bounds_by_rot[0.0], P[b].side, st.clearance)
            return None if got is None else (bool(got[0]), float(got[1]))
        return ask

    # -- what the board says ------------------------------------------------------
    def _turns(self):
        """Each part's turns -- the quarter turns of the board, of its own
        angle, its twins' (they change places), its template's and its
        seat's -- and the list of them all, four by four a quarter turn
        apart."""
        P = self.state.parts

        def odd(rot):
            return _turn_key(rot % 90.0) % 90.0
        own = {r: {0.0, odd(P[r].rot), odd(P[r].orig_rot)} for r in self.names}
        for r, others in self.twins.items():
            own[r].update(odd(P[o].rot) for o in others)
        for _a, m in self.model.tmpl:
            own[m['ref']].add(odd(float(m['rot'])))
        for r, s in self.seats.items():
            own[r].update(odd(q) for q in s.lines)
        every = sorted(set().union(*own.values())) if own else [0.0]
        self.turn = {_turn_key(b + 90.0 * k): 4 * i + k for i, b in enumerate(every) for k in range(4)}
        self.turns_of = {r: [_turn_key(b + 90.0 * k) for b in sorted(v) for k in range(4)]
                         for r, v in own.items()}

    def _at_turns(self, r, read):
        """[(turn's place, read())] with part `r` at the origin at each of its
        turns, and put back where it was."""
        p = self.state.parts[r]
        was, out = (p.x, p.y, p.rot), []
        try:
            for rot in self.turns_of[r]:
                p.ensure_rotation(rot)
                p.x, p.y, p.rot = 0.0, 0.0, rot
                out.append((self.turn[rot], read()))
        finally:
            p.x, p.y, p.rot = was
        return out

    def _shape(self, key, r, read):
        """The place in the list of shapes of `read()`'s rects, part `r` at
        each of its turns; one named twice by `key` is read once."""
        if key not in self._shapes:
            at = [(t, [tuple(map(float, q)) for q in rects]) for t, rects in self._at_turns(r, read)]
            self._shapes[key] = (len(self._shapes), {'at': at})
        return self._shapes[key][0]

    def _spec(self):
        m, st = self.model, self.state
        b = m.pcb.board_info.board_bounds
        self._shapes = {}
        signal = list(m.nets)
        nets = signal + sorted({n for p in st.parts.values() for n in p.nets} - m.signal)
        self.net = {n: i for i, n in enumerate(nets)}
        priced, spread = m.signal | set(m.rnets), set(m.cnets) if m.qw > 0 else set()
        frames = sorted(r for r in st.container_refs if r in st.frame_refs and r in st.parts)
        areas, near = self._areas()
        from .simple import HALO_SMALL_PADS, KEEP_AWAY_WEIGHT
        from .simple_anneal import FLOOR, HARD
        fine = sorted(m._fine)
        spec = {
            'parts': self._parts(set(frames)),
            'turns': sorted(self.turn, key=self.turn.get),
            'clearance': st.clearance, 'seat_gap': SEAT_GAP_MM, 'least': FLOOR, 'hard': HARD,
            'small': HALO_SMALL_PADS, 'inner': self.inner,
            'centre': ((b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0),
            'nets': [(m.wire_weight(n) if n in priced else 0.0, n in m.signal, n in spread,
                      len(st.net_refs.get(n, ())) <= DRAWN_FANOUT) for n in nets],
            'groups': [self.ids(refs) for _n, refs in m.groups],
            'hints': [self._hint(h) for h in m.hints],
            'claims': [{'a': self.id[s], 'b': self.id[p],
                        'legs': [(m._pad_at(s, sp), [i for q in pp for i in m._pad_at(p, q)])
                                 for sp, pp in legs], 'weight': w, 'most': most}
                       for (s, p, legs), w, most in zip(m.claims, m.claim_weights, m.claim_limits)],
            'clusters': [{'caps': [(self.id[c], m._pad_on(c, net)) for c in caps],
                          'sites': [[(self.id[ic], i) for ic, num in s for i in m._pad_at(ic, num)]
                                    for s in sites],
                          'chips': self.ids(sorted({ic for s in sites for ic, _n in s} & m._fine))}
                         for net, caps, sites in m.clusters],
            'templates': [(self.id[a], self.id[t['ref']], (float(t['at'][0]), float(t['at'][1])),
                           self.turn[_turn_key(float(t['rot']))]) for a, t in m.tmpl],
            'limits': [self._limit(t) for t in m.limit_terms], 'limit_reach': m.limit_reach,
            'keep': [{'gap': g, 'a': self._pads_of(a), 'b': self._pads_of(v)} for g, a, v in m.ka],
            'fine': self.ids(fine),
            'touching': [(self.id[f], self.id[r]) for f in fine for r in self.names if r != f and
                         min(st.parts[f].pin_count, st.parts[r].pin_count) <= HALO_SMALL_PADS
                         and m.wired(f, r)],
            'weights': (m.cw, m.pw_pad, m.kw, m.klw, m.dw, m.limit_weight, m.gw, m.tw,
                        KEEP_AWAY_WEIGHT, m.halo_weight, m.qw),
            'grid': (*m.grid, m.pitch, len(m.layers)), 'gate': self._gate(),
            'areas': areas, 'near': near,
            'frames': self.ids(frames)}
        spec['shapes'] = [s for _i, s in sorted(self._shapes.values(), key=lambda q: q[0])]
        return spec

    def _pads_of(self, by):
        return [(self.id[r], [int(i) for i in ix]) for r, ix in sorted(by.items())]

    def _hint(self, h):
        from .simple import APART_MM
        m = self.model
        # a part named with its pads is measured from those, any other from
        # its courtyard (#1819)
        pads = [(self.id[r], self._shape(('pads', r, tuple(nums)), r, lambda r=r, nums=nums: [
            q for n in nums for q in m._pad_rects(r, n)])) for r, nums in (h.get('pads') or {}).items()]
        return {'kind': HINTS[h['kind']], 'a': self.ids(h['a']), 'b': self.ids(h['b'] or ()),
                'weight': float(h['weight']),
                'most': APART_MM if h['kind'] == 'apart' else float(h.get('max_mm') or 0.0),
                'edge': EDGES.get(h.get('edge'), 0), 'pads': pads}

    def _limit(self, t):
        """An intent decap limit (`simple.Model.set_limits`) with its shapes:
        a supply pin and the caps' pads on its net, or a cap's middle and the
        chips' bounds."""
        m = self.model
        if t['kind'] == 'pin':
            net = t['net']
            own = self._shape(('pin', t['anchor'], t['pad']), t['anchor'],
                              lambda: [m.pin_rect(t['anchor'], t['pad'])])
            mem = [(self.id[c], self._shape(('cap', c, net), c, lambda c=c: m.net_rects(c, net))
                    if m.net_rects(c, net) else None) for c in t['members']]
        else:
            own = self._shape(('middle', t['anchor']), t['anchor'],
                              lambda: [m.middle(t['anchor']) * 2])
            mem = [(self.id[c], self._shape(('chip', c), c, lambda c=c: m.chip_rects(c)))
                   for c in t['members']]
        return {'kind': 0 if t['kind'] == 'pin' else 1, 'anchor': self.id[t['anchor']],
                'shape': own, 'members': mem, 'most': t['most'], 'far': t['far'],
                'radius': t['radius']}

    def _gate(self):
        """The real outline where it is not its box (a cutout, a notch), None
        when the box is exact."""
        g = self.state.edge_gate
        if not g.active:
            return None
        g.rect_bbox_decides(self.inner)     # builds its grid
        outers = [] if not g.outer else [g.outer] if isinstance(g.outer[0], tuple) else g.outer
        of = {}
        for i, ring in enumerate(list(g.cutouts) + list(g.milled)):
            for p, q in zip(ring, ring[1:] + ring[:1]):
                of[(p[0], p[1], q[0], q[1])] = i
        grid = g._sides_safe
        return {'margin': g.margin, 'usable': tuple(g.usable),
                'outers': [[tuple(p[:2]) for p in o] for o in outers],
                'cutouts': [[tuple(p[:2]) for p in c] for c in g.cutouts],
                'edges': [tuple(e) for e in g.edges()], 'ring': [of.get(tuple(e), -1) for e in g.edges()],
                'inside': [tuple(q) for q in g._swallow_pts],
                'grid': (*grid[:5], grid[5].ravel().tolist()) if grid else None}

    # -- what lies under a drawn body -----------------------------------------------
    def _past(self, r):
        """Part `r`'s drawn .Fab body where its courtyard keeps nothing off
        it, where the part stands: what reaches past the courtyard, or all of
        it when the part has room under it (#1443: its courtyard keeps
        nothing off that fits there). None without a .Fab."""
        from shapely.geometry import box
        from shapely.ops import unary_union
        body = self.state.fab_shape(r)
        if body is None or r in self.state.covers:
            return body
        rect = self.state.parts[r].rect()
        return body.difference(unary_union([box(*q) for q in far_boxes(rect)]))

    def _under(self, r):
        """The box of part `r` that no other part's drawn body may lie over,
        where it stands: its pads when check_assembly asks after those
        (`QuenchState._open_pads`), else its own drawn body; None for a marker
        or a container."""
        st = self.state
        if r in st._open_pads():
            p = st.parts[r]
            return tuple(bodyless_pad_shape(st.pcb_data.footprints[r], p.x, p.y, p.rot).bounds)
        return None if r in st.body_exempt_refs() else st.fab_rect(r)

    def _roofs(self):
        """The parts whose drawn body can lie over what their courtyard does
        not keep off, as check_assembly gates it: a body that reaches past its
        courtyard far enough to cover `CONTAINMENT_FRAC` of the smallest other
        part (a pin-1 mark does not), and a part with room under it on a board
        with pads that have to be reached from above."""
        st = self.state
        under = {r: self._under(r) for r in self.names}
        size = {r: (q[2] - q[0]) * (q[3] - q[1]) for r, q in under.items() if q is not None}
        out = set()
        for r in self.names:
            if r in st.body_exempt_refs():
                continue
            past = self._past(r)
            if past is None or past.is_empty:
                continue
            least = min((v for o, v in size.items() if o != r), default=None)
            if (any(st._open_pads().values()) if r in st.covers
                    else least is not None and past.area >= CONTAINMENT_FRAC * least):
                out.add(r)
        return frozenset(out)

    # -- where a part lets no other copper in ------------------------------------------
    def _drawn(self, r, more=0.0):
        """Part `r`'s drawn copper (an antenna, a tab) where it stands, grown
        by `more`: [(shape, face, its one net or 0)]; not a net tie's, which is
        made to be touched and is the seat's to judge."""
        from shapely.geometry import LineString, Point, Polygon
        from check_drc import copper_width
        p, out = self.state.parts[r], []
        pieces = self.state.legality_ctx.graphics.get(r)
        for q in pieces.at(p.x, p.y, p.rot) if pieces is not None else ():
            if q.tie:
                continue
            shapes = [LineString([(k.start_x, k.start_y), (k.end_x, k.end_y)]).buffer(
                copper_width(k) / 2.0 + more, cap_style=3, join_style=2) for k in q.strokes]
            if q.filled is not None:
                c = q.filled.circle
                shapes.append((Polygon(q.filled.ring) if c is None else Point(c[:2]).buffer(c[2])).buffer(
                    more, join_style=2))
            out += [(k, {'F.Cu': 'F', 'B.Cu': 'B'}.get(q.layer),
                     next(iter(q.nets)) if len(q.nets) == 1 else 0) for k in shapes]
        return out

    def _barred(self, r):
        """Where part `r` lets no other part's copper in although its courtyard
        keeps nothing off there, where it stands: round its drawn copper, and
        round the pads that ask for more than the board's clearance (a
        fiducial's keep-clear, a high-voltage net), by what the seat asks of
        them (`LegalityContext.pair_shortfall`). [(box, faces, the net let in
        or 0)]; what is on a drawing's own net may come near it, never onto
        it."""
        ctx, p = self.state.legality_ctx, self.state.parts[r]
        if ctx is None:
            return []
        from shapely.geometry import box
        from shapely.ops import unary_union
        gap, pads = ctx.clearance, ctx.parts.get(r)
        asks = self._drawn(r, gap) + [(q, side, 0) for q, side, net in self._drawn(r) if net]
        if pads is not None and ctx._floors is not None:
            for (x0, y0, x1, y1, net, side), floor in zip(pads.pad_rects(p.x, p.y, p.rot), pads.pad_floors):
                need = ctx._floors.pair(floor, ctx._graphic_floor('B.Cu' if side == 'B' else 'F.Cu'))
                if need > gap + CLOSE:
                    asks.append((box(x0, y0, x1, y1).buffer(need), side, net))
        if not asks:
            return []
        court = unary_union([box(*q).buffer(gap, join_style=2) for q in far_boxes(p.rect())])
        by = {}
        for shape, side, net in asks:
            by.setdefault((3 if side is None else _faces(side), net), []).extend(shape_boxes(shape.difference(court)))
        return [(q, faces, net) for (faces, net), boxes in sorted(by.items()) for q in union_boxes(boxes)]

    def _lands(self, r):
        """Its own copper, as `_barred` asks after the others'."""
        p, pads = self.state.parts[r], self.state.legality_ctx.parts.get(r)
        out = [(tuple(q[:4]), q[5], q[4]) for q in (pads.pad_rects(p.x, p.y, p.rot) if pads is not None else ())]
        out += [(q, side, net) for shape, side, net in self._drawn(r) for q in shape_boxes(shape)]
        return [(q, 3 if side is None else _faces(side), net) for q, side, net in out]

    def _parts(self, frames):
        """Each part: what it is to the overlap, its pads, and its shapes at
        each of its turns.

        The overlap pairs two parts by their courtyards on a face both have,
        with these exceptions. A container (a pin frame, an enclosure:
        `QuenchState.container_refs`) is a frame, not a body, and has no face;
        a pin frame is paired by its drilled pins instead (#1307). Two parts of
        opposite faces with a drilled one among them are paired, face by face,
        by what each presents there -- a drilled part's far face is its lead
        boxes alone (`legality.pair_overlap_area`) -- and a part can be in such
        a pair only when the other face holds a part it can pair with there (a
        drilled part if it is not drilled itself). Its leads may reach past its
        courtyard (a connector's pins beyond the courtyard drawn round its
        body). And a drawn body can reach where its courtyard keeps nothing
        off (`_roofs`): it takes that room from what no body may lie over
        (`_under`). So can what its copper asks, from the others' (`_barred`)."""
        st, m = self.state, self.model
        P, h = st.parts, st.clearance / 2.0
        bodies = [r for r in self.names if r not in st.container_refs]
        drilled = {r for r in bodies if P[r].tht_by_rot is not None}
        with_leads, on = {P[r].side for r in drilled}, {P[r].side for r in bodies}
        outline = st.edge_gate.active
        copper = st.legality_ctx.parts if self._band() is not None else {}
        out = []
        for r in self.names:
            p = P[r]
            pads = m._conn(r)
            body = r not in st.container_refs
            box = P[r].rects()

            def read():
                rect, far, k = p.rect(), p.tht_rect(), p.padbox()
                return {
                    'rect': tuple(rect), 'boxes': [tuple(q) for q in getattr(rect, 'boxes', None) or ()],
                    'grade': tuple(p.grade_rect()), 'far': [tuple(q) for q in far_boxes(far)],
                    'padbox': None if k is None else tuple(k),
                    'pads': [(x, y) for x, y, _n in p._pad_offsets(p.rot)],
                    'copper': m._conn_rects(r), 'rows': m._pad_boxes(r, st.clearance),
                    'uses': m._pad_boxes(r, h),
                    'fronts': [q or (0.0, 0.0, 0.0) for q in m.fronts(r)],
                    'facing': [sum(1 << s for s in m._pin_sides(r, q.pad_number)) for q in pads]
                    if r in m._fine else [0] * len(pads),
                    'holes': [tuple(q) for q in st.pin_hole_boxes(r)] if r in frames else [],
                    'pins': [(tuple(q[:4]), _faces(q[4])) for q in st.pin_copper_boxes(r)]
                    if r in frames else [],
                    'court': [(tuple(q[:4]), _faces(q[4])) for q in st.frame_court_boxes(r)]
                    if r in frames else [],
                    'cover': tuple(st.cover_reach(r)) if body and r in st.covers else None,
                    'roof': union_boxes(shape_boxes(self._past(r))) if r in self.roofs else [],
                    'solid': self._under(r) if self.roofs else None,
                    'barred': self._barred(r) if r in self.barring else [],
                    'lands': self._lands(r) if self.barring else [],
                    'copper_box': copper[r].extent(0.0, 0.0, p.rot) if r in copper else None}
            layers = [q[4] for q in m._pad_shapes(r)]
            out.append({
                'side': int(p.side == 'B'), 'sides': _faces(p.sides), 'faces': _faces(p.sides) if body else 0,
                'locked': bool(p.locked), 'movable': r in self.movset, 'seated': r in self.seats,
                'container': not body, 'fence': not body and st.container_kinds.get(r) == 'fence',
                'far': body and bool((on if r in drilled else with_leads) - {p.side}),
                'drilled': r in drilled,
                'wide': r in drilled and any(
                    q[0] < box[0][0] or q[1] < box[0][1] or q[2] > box[0][2] or q[3] > box[0][3]
                    for q in far_boxes(box[1])),
                'pad_net': [self.net[q.net_id] for q in pads],
                # a through-hole pad is in the way on both faces
                'pad_weight': [2 if '*.Cu' in q else 1 for q in layers],
                'pad_layers': [sum(1 << i for i, name in enumerate(m.layers) if name in q or '*.Cu' in q)
                               for q in layers],
                'deep': float(m._reach[r]), 'intent': self._claims_on(r),
                'open': _faces(p.sides if r in st._open_pads() else p.side),
                'probe': bool(st._open_pads().get(r)),
                'rings': sorted(st._owned_rings(r)) if outline else [],
                'tabs': [{'turn': t, **q} for t, q in self._at_turns(r, read)]})
        return out

    def _claims_on(self, r):
        """What the intent keeps part `r` out of, or in (`quench._IntentTerm`)."""
        from .floorplan import open_zone_rect
        out = []
        for t in self.state.intent_spec_for(r):
            if t.rule == 'keepout':
                box = t.entry.get('rect')
                out.append((1, (*map(float, t.entry['circle']), 0.0), t.threshold, False) if box is None
                           else (0, tuple(map(float, box)), t.threshold, False))
            elif t.rule == 'zone_exclusive':
                out.append((2, tuple(map(float, t.rect)), t.threshold, False))
            else:
                out.append((3, tuple(map(float, open_zone_rect(t.rect, t.open_sides))), t.threshold,
                            bool(t.anchor)))
        return out
