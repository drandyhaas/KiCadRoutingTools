"""The simple placement path's cost model: groups, one objective.

A GROUP is a set of parts optimised together and kept together; the shape
it takes is whatever the objective and the free space make of it. Only the
parts the file locks or the intent seats stay put. `simple_anneal.py` lowers
this cost by simulated annealing; `place_simple.py` is the CLI.

    cost = sum over signal nets of the Manhattan MST of their pads
         + rail_weight / ground_weight x each rail's MST (below)
         + crossing_weight x crossings among the signal trees' edges
         + claim_weight x each claimed pad's distance to its partner's pad
         + claim_limit_weight x mm each claimed pad is past its claim's
           `max_mm`, pad edge to its partner pad as `check_floorplan` grades
           it (`claim_over`: a crystal leg past 8.1 mm of its pin, a load cap
           past 2.2 mm of its crystal)
         + KEEP_AWAY_WEIGHT x mm each part pair falls short of a declared
           `keep_away[]` gap, pad edge to pad edge as `check_floorplan`
           grades it (`keep_away_pair`: an aggressor part's pads on the
           rule's aggressor nets against a victim part's on its victim nets,
           two pads of one net or one part never measured)
         + template_weight x each datasheet-template member's mean pad
           distance from where its template puts it for its chip's live pose
           (`placement.templates`: the members are seated there before the
           anneal and carried with every move of the chip)
         + decap_weight x each decap's distance to the supply-pin site it
           is matched to: the decaps of one rail and one set of pins (its own
           group's IC's, any IC's when its group has none) are matched to
           that rail's pin SITES (pins of one IC within SITE_MM of each
           other) at the least total distance, a site taking one decap
           before any takes two -- so they spread over the pins rather than
           crowding the nearest
         + group_weight x each group's spanning tree over its members'
           courtyards, an edge priced by the gap between the two courtyards
           -- nothing while the group is one contiguous piece, whatever its
           shape
         + the halo, in front of fine-pitch parts' pads only: a part with
           HALO_MIN_PADS pads or more at a pitch of HALO_PITCH_MM or less (a
           QFN, a QFP, a BGA, a fine-pitch connector) keeps, on each side its
           pads face (`pad_fronts`), a strip `coef x the nets that leave by
           it` deep (ground, dropping a via to its plane, leaves none),
           spanning those pads, for its tracks to fan out in; a
           part sharing a board side with it, where a strip reaches it,
           pays halo_weight x the shortfall squared on the axis that
           separates the two best. Everything else packs as
           tight as legality lets it, and a part off the end of a pad row (a
           chip's corner) pays nothing. A small part wired to it (a decap at
           its pin, a crystal at its oscillator pins: HALO_SMALL_PADS pads or
           fewer) is meant to touch and pays nothing -- a decap only on the
           side of the pin it is matched to, priced with its cluster
           (`_offside_halo`); a bigger one wired to
           it (a header its signals go to) leaves the fan-out room all the
           same.
         + pad_weight x each tree edge's crossings of foreign pads: a pad of
           a part other than the edge's two ends, grown by the clearance, a
           through-hole pad counting twice (it blocks both layers)
         + the groups file's hints, each weighted: `near`, the gap between
           two groups' nearest courtyards; `apart`, how far that gap falls
           short of APART_MM; `edge`, how far a group is from its board edge;
           and the intent's `links[]` / `chains[]` (`within`, #1477), how far
           that gap between the link's two sets of parts is past its `max_mm`
         + decap_limit_weight x mm past the intent's decap limits, where it
           grades them at error (`set_limits`): each cap's distance to the
           nearest chip on its rail, each supply pin's gap to its nearest
           cap, measured as the grade measures them
         + congestion_weight x the sum over a grid of each cell's routing
           overflow squared: every net spreads its tree's length evenly over
           its bounding box (the demand, mm of track); a cell holds its area
           free of pad copper, per copper layer, over the track pitch (the
           supply). Ground, poured as a plane, is left out.

Rails -- ground, and nets reaching more than a quarter of the parts and
more than six of them (`grouping.rail_net_ids`) -- carry a fraction of a signal's cost per mm of
their tree: a supply `rail_weight` (wide or poured, but not nothing, or
nothing pulls a regulator toward the parts it feeds), ground `ground_weight`
(a plane: each pad only drops a via, so almost nothing). They take no part
in crossings.

A move re-prices only the parts it moves and the nets they are on, against the
rest as it stands, so it costs about the same on a board of any size. The
terms themselves, and the sums a move is priced against, live in the compiled
placement (`grid_router.Placement`, rust_router/src/place_model.rs); this
module gathers what the board, the groups and the intent say of each, once,
and `compiled.Compiled` hands it over. `Model.total` has the whole cost of the
state's live poses, term by term.
"""
from __future__ import annotations

import math
import os
import sys as _sys
from typing import Dict, List, Sequence, Set, Tuple

import numpy as np

_sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..',
                                                 'rust_router')))
_sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', 'py_router')))
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
import grid_router  # noqa: E402  the compiled placement

ROTS = (0.0, 90.0, 180.0, 270.0)
#: mm two groups the groups file keeps `apart` must leave between them.
APART_MM = 3.0
#: mm between two supply pins of one IC that make them one decap site.
SITE_MM = 1.5
#: a part keeps a halo only when it is fine pitch with many pins (a QFN,
#: a QFP, a BGA, a fine-pitch connector): at least this many connected pads
HALO_MIN_PADS = 8
#: ... at a pad pitch (the median distance from a pad to its nearest
#: neighbour) of at most this many mm
HALO_PITCH_MM = 1.0
#: mm a halo strip reaches past the end pads of its side
FAN_MM = 0.25
#: a part with at most this many pads, wired to a fine-pitch part, may sit
#: in its halo (a decap at its pin, a crystal at its oscillator pins)
HALO_SMALL_PADS = 4
#: cost per mm a part pair falls short of a declared `keep_away[]` gap
#: (#1476): a declared separation, so it outweighs the wire a breach saves.
#: Measured on a 92-part board with one rule over 12 parts, 4 seeds: at 10
#: (the claim-limit weight) 2 seeds ended inside the gap, at 100 one, at
#: 500 none, the mean wire within the seeds' spread of the unpriced run.
KEEP_AWAY_WEIGHT = 500.0
#: cost per mm an intent link's two sets of parts are past its `max_mm`
#: (#1477). Measured on a 21-part board, one link "within 1 mm", 6 seeds: at
#: 2 (the `near` weight) no seed met it and one ended further away than
#: with no link at all; at 50 and at 500 all six met it, the mean wire within
#: the seeds' spread of the unlinked run.
LINK_WEIGHT = 50.0


def pad_pitch(offs: Sequence[Tuple[float, float]]) -> float:
    """The median distance from each pad to its nearest neighbour; inf
    for fewer than two pads."""
    if len(offs) < 2:
        return float('inf')
    P = np.asarray(offs, dtype=float)
    D = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1])
    np.fill_diagonal(D, np.inf)
    return float(np.median(D.min(axis=1)))


def pad_fronts(pads: Sequence[Tuple[float, float, int]], coef: float,
               skip=frozenset()):
    """The sides of a part its pads face, from its pads' `(dx, dy, net)`,
    offsets from the part's origin in the board frame: for W, E, N, S (-x,
    +x, -y, +y), `(h, lo, hi)` -- the halo depth in front of that side,
    `coef x the nets that leave by it` (each a track, and tracks
    turning along a side stack one pitch deep each: a net on several pads
    is one track, a net in `skip` -- ground, dropping a via to its plane --
    none), and the span of its facing pads along it (y for W and E, x for N
    and S, as offsets, FAN_MM past the end pads) -- or None for a side no
    such net leaves by.

    A pad faces the side its offset from the pads' centre points to, each
    axis scaled by the pads' half-extent: a two-pad part faces along the
    line through its pads, a chip's pin rows face out. A pad in the inner
    half (an exposed pad, an inner ball) faces nothing. A corner pad faces
    the side whose line of pads (its row or column) is longer, both on a
    tie. A single line of three or more pads (a pin header) faces both
    sides across the line."""
    eps = 0.05
    face: List[List[Tuple[float, float, int]]] = [[], [], [], []]
    if pads:
        xs, ys = [p[0] for p in pads], [p[1] for p in pads]
        cx, cy = (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0
        hw, hh = (max(xs) - min(xs)) / 2.0, (max(ys) - min(ys)) / 2.0
        if len(pads) >= 3 and hh < eps <= hw:
            face[2] = face[3] = list(pads)
        elif len(pads) >= 3 and hw < eps <= hh:
            face[0] = face[1] = list(pads)
        else:
            for x, y, n in pads:
                u = (x - cx) / hw if hw >= eps else 0.0
                v = (y - cy) / hh if hh >= eps else 0.0
                if max(abs(u), abs(v)) < 0.5:
                    continue
                sx, sy = (0 if u < 0 else 1), (2 if v < 0 else 3)
                if abs(u) > abs(v) + eps:
                    face[sx].append((x, y, n))
                elif abs(v) > abs(u) + eps:
                    face[sy].append((x, y, n))
                else:
                    col = sum(1 for q in pads if abs(q[0] - x) < eps)
                    row = sum(1 for q in pads if abs(q[1] - y) < eps)
                    if col >= row:
                        face[sx].append((x, y, n))
                    if row >= col:
                        face[sy].append((x, y, n))
    out = []
    for k, f in enumerate(face):
        nets = {q[2] for q in f} - set(skip)
        if not nets:
            out.append(None)
            continue
        along = [q[1] for q in f] if k < 2 else [q[0] for q in f]
        out.append((coef * len(nets), min(along) - FAN_MM, max(along) + FAN_MM))
    return tuple(out)


# --------------------------------------------------------------------------
# geometry

def _turn(x, y, q):
    """(x, y) turned by q degrees (a multiple of 90), the state's way."""
    q = int(round(q)) % 360
    if q == 0:
        return x, y
    if q == 90:
        return y, -x
    if q == 180:
        return -x, -y
    return -y, x


def follow(was, now, pose):
    """Where a part at `pose` goes when it is carried by a move of another
    part from `was` to `now`: kept at its offset from that part and turned
    with it (a turn that is no quarter-turn multiple only steps it)."""
    x0, y0, r0 = was
    x1, y1, r1 = now
    cx, cy, crot = pose
    q = (r1 - r0) % 360.0
    if abs(q) < 1e-9 or abs(q - 360.0) < 1e-9 or abs(q / 90.0 - round(q / 90.0)) > 1e-9:
        return (cx + x1 - x0, cy + y1 - y0, crot)
    tx, ty = _turn(cx - x0, cy - y0, q)
    return (x1 + tx, y1 + ty, (crot + q) % 360.0)


def rect_gap(a, b) -> float:
    """Manhattan gap between two rects `(x0, y0, x1, y1)`; 0 when they touch
    or overlap."""
    return (max(0.0, max(a[0], b[0]) - min(a[2], b[2]))
            + max(0.0, max(a[1], b[1]) - min(a[3], b[3])))


# --------------------------------------------------------------------------
# the cost model

class Model:
    """What the objective is over: a QuenchState's parts, its nets, claims,
    decaps, groups, hints, templates, keep-aways and limits, gathered once.
    The cost itself is the compiled placement's (`placement`)."""

    def __init__(self, state, pcb, *, rails: Set[int], claims: List,
                 decaps: List[Tuple[str, int]], supply: Dict[int, List[Tuple[str, str]]],
                 decap_pins: Dict[str, List[Tuple[str, str]]],
                 groups: List[Tuple[str, List[str]]],
                 crossing_weight: float, claim_weight: float, decap_weight: float,
                 group_weight: float, congestion_weight: float = 0.0,
                 track_pitch: float = 0.33, cell: float = 0.5,
                 congestion_nets=None, rail_weight: float = 0.0,
                 ground_nets=(), ground_weight: float = 0.0, pad_weight: float = 0.0,
                 hints: Sequence[Dict] = (), halo_coef: float = 0.25,
                 halo_weight: float = 10.0, claim_limits: Sequence = (),
                 claim_limit_weight: float = 0.0, templates: Sequence = (),
                 template_weight: float = 0.0, keep_away: Sequence = (),
                 claim_weights: Sequence = ()):
        self.state, self.pcb = state, pcb
        self.halo_coef, self.halo_weight = halo_coef, halo_weight
        self.hints = [h for h in hints if h['weight'] > 0]
        self.cw, self.kw, self.dw, self.gw = (crossing_weight, claim_weight,
                                              decap_weight, group_weight)
        self.nets = sorted(n for n, refs in state.net_refs.items()
                           if n and n not in rails and len(refs) >= 1)
        self.signal = set(self.nets)
        self.rw, self.grw = rail_weight, ground_weight
        self.pw_pad = pad_weight
        self.ground = set(ground_nets)
        self.rnets = sorted(n for n in rails if n and state.net_refs.get(n)
                            and (ground_weight if n in self.ground else rail_weight) > 0)
        self.qw, self.pitch = congestion_weight, track_pitch
        # the nets that need channels: every signal net and every rail but
        # the ones poured as planes (the caller's `congestion_nets`)
        self.cnets = sorted(congestion_nets if congestion_nets is not None else self.nets)
        b = pcb.board_info.board_bounds
        #: the congestion grid: its origin, its cell, its columns and rows
        self.grid = (b[0], b[1], cell, max(1, int(math.ceil((b[2] - b[0]) / cell))),
                     max(1, int(math.ceil((b[3] - b[1]) / cell))))
        self.layers = list(pcb.board_info.copper_layers or ['F.Cu', 'B.Cu'])
        self.claims = claims            # [(subject, partner, [(spad, ppads)])]
        # each claim's limit (its `max_mm`, pad edge), where it has one: the
        # hinge past it is priced at `claim_limit_weight` per mm
        self.klw = claim_limit_weight
        self.claim_limits = [None if claim_limit_weight <= 0 or k >= len(claim_limits)
                             or claim_limits[k] is None else float(claim_limits[k])
                             for k in range(len(claims))]
        # each claim's own `weight` (the intent row's, default 1): a
        # multiplier on both of its priced terms, the distance one
        # (`claim_weight`) and the limit one (`claim_limit_weight`)
        self.claim_weights = [1.0 if k >= len(claim_weights) or claim_weights[k] is None
                              else float(claim_weights[k]) for k in range(len(claims))]
        # the intent's keep_away[] rules (#1476), each (gap, aggressor
        # nets, victim nets), priced at KEEP_AWAY_WEIGHT per mm of a part
        # pair's shortfall: per rule, each part's connected-pad indices (in
        # `pad_globals` order) on either side
        self._pads_memo: Dict = {}
        self.ka = []
        for gap, agg, vic in keep_away or ():
            sides = []
            for nets in (agg, vic):
                by = {r: [i for i, p in enumerate(self._conn(r))
                          if p.net_id in nets and p.pad_type != 'np_thru_hole'] for r in state.parts}
                sides.append({r: ix for r, ix in by.items() if ix})
            if sides[0] and sides[1]:
                self.ka.append((float(gap), *sides))
        self.ka_parts = {r for _g, A, V in self.ka for r in set(A) | set(V)}
        # datasheet templates, one entry per member: (anchor, member row
        # {ref, at, rot}) -- `placement.templates`
        self.tw = template_weight
        self.tmpl = [(t['anchor'], m) for t in templates for m in t['members']
                     if t['anchor'] in state.parts and m['ref'] in state.parts]
        self.decaps = decaps            # [(cap ref, rail net)]
        self.supply = supply            # rail net -> [(ic ref, pad number)]
        self.decap_pins = decap_pins    # cap -> the supply pins it serves
        self.groups = groups            # [(name, [members])], two or more each
        self._fr: Dict = {}
        self._psides: Dict = {}
        self._copper: Dict = {}
        self._sites()
        # the parts that keep a halo (fine pitch, many pins), and how far
        # each one's reaches: its deepest front, the same at every turn
        self._fine, self._reach = set(), {}
        for r, part in state.parts.items():
            offs = [(x - part.x, y - part.y) for x, y, _n in part.pad_globals()]
            if len(offs) >= HALO_MIN_PADS and pad_pitch(offs) <= HALO_PITCH_MM + 1e-6:
                self._fine.add(r)
            self._reach[r] = max((f[0] for f in self.fronts(r) if f), default=0.0)
        #: the intent's decap limits (`set_limits`)
        self.limit_terms: List[Dict] = []
        self.limit_weight = self.limit_reach = 0.0
        #: {ref: `edge_seat.EdgeSeat`}: the parts held on a board edge
        self.edge_seats: Dict = {}
        self._placements: Dict = {}

    # -- the compiled placement -------------------------------------------------
    def placement(self, movable=None, seats=None):
        """The compiled placement (`compiled.Compiled`) with `movable` free to
        move and `seats` held on their edges -- by default every part the
        state does not lock, and `edge_seats` -- made once for each. Its
        parts stand where they stood when it was last told (`sync`)."""
        from .compiled import Compiled
        if movable is None:
            movable = [r for r, p in self.state.parts.items() if not p.locked]
        seats = self.edge_seats if seats is None else seats
        key = (frozenset(movable), frozenset(seats))
        if key not in self._placements:
            self._placements[key] = Compiled(self, movable, seats)
        return self._placements[key]

    def _now(self):
        """The compiled placement with every part at its live pose."""
        return self.placement().sync()

    def total(self) -> Dict:
        """The cost of the live poses and each of its terms, unweighted: mm of
        tree (`wire`, each net at its weight), crossings, claims and claim
        limits (each claim at its own weight), decaps, groups, hints (weighted),
        halo, congestion, pad hits, decap limits, templates, keep-away; how many
        limits, claims and keep-away pairs are broken; and the groups' and the
        hints' one by one."""
        t = self._now().core.totals()
        t['per_group'] = dict(zip((n for n, _m in self.groups), t['per_group']))
        t['per_hint'] = dict(zip((h['key'] for h in self.hints), t['per_hint']))
        t['decap_broken'] = sum(1 for (v, _p), q in zip(self.limits(), self.limit_terms)
                                if v > q['most'] + _eps())
        t['claim_broken'] = self.claims_broken()
        return {k: t[k] for k in (
            'wire', 'crossings', 'claims', 'decaps', 'groups', 'per_group', 'hints', 'per_hint',
            'halo', 'congestion', 'pad_hits', 'decap_limits', 'decap_broken', 'claim_limits',
            'claim_broken', 'template', 'keep_away', 'keep_away_broken', 'cost')}

    def wire_weight(self, n):
        if n in self.signal:
            return 1.0
        return self.grw if n in self.ground else self.rw

    def claims_past(self) -> List[float]:
        """Each claim's mm past its limit at the live poses, summed over its
        subject pads: each pad's edge gap to the nearest partner pad on its
        net, as `floorplan.proximity_reaches` grades a claim that names its
        pads; 0 for one without a limit."""
        return [past for _d, past, _g in self._now().core.claims()]

    def claims_broken(self) -> int:
        """How many claims the live poses put past their limit."""
        return sum(1 for past in self.claims_past() if past > _eps())

    def broken_claims(self) -> List[Dict]:
        """The claims `claims_broken` counts, named (#1600): `{'index', 'ref',
        'near', 'max_mm', 'pad', 'gap_mm'}` each, `pad` the subject pad
        furthest past the limit and `gap_mm` its edge gap to the nearest
        partner pad on its net."""
        out = []
        for i, (_d, past, gaps) in enumerate(self._now().core.claims()):
            if past > _eps():
                subj, part, legs = self.claims[i]
                k = max(range(len(gaps)), key=lambda j: gaps[j])
                out.append({'index': i, 'ref': subj, 'near': part, 'max_mm': self.claim_limits[i],
                            'pad': legs[k][0], 'gap_mm': round(gaps[k], 3)})
        return out

    def limits(self) -> List[Tuple[float, Dict[str, float]]]:
        """Per decap limit (`limit_terms`), its value at the live poses and
        its distance to each part that can meet it."""
        return [(v, {m: d for m, d in zip(t['members'], pairs) if d is not None})
                for (v, pairs), t in zip(self._now().core.limits(), self.limit_terms)]

    def hint_gaps(self) -> Dict[str, float]:
        """{hint's key: the gap it is priced by} at the live poses: between
        its two sets of parts, or from its group to its edge."""
        return dict(zip((h['key'] for h in self.hints), self._now().core.gaps()))

    # -- pads ---------------------------------------------------------------
    def _conn(self, ref):
        """`ref`'s connected pads, in the order `pad_globals` has them."""
        got = self._pads_memo.get(ref)
        if got is None:
            got = self._pads_memo[ref] = [p for p in self.pcb.footprints[ref].pads if p.net_id > 0]
        return got

    def _pad_at(self, ref, num) -> List[int]:
        """Where `ref`'s connected pads numbered `num` stand among them."""
        return [i for i, p in enumerate(self._conn(ref)) if str(p.pad_number) == str(num)]

    def _pad_on(self, ref, net):
        """... and its first one on `net`, or None."""
        return next((i for i, p in enumerate(self._conn(ref)) if p.net_id == net), None)

    def _pad_xy(self, ref, num):
        pg = self.state.parts[ref].pad_globals()
        return [(pg[i][0], pg[i][1]) for i in self._pad_at(ref, num) if i < len(pg)]

    def _conn_rects(self, ref):
        """The copper rects of `ref`'s connected pads at its live pose, as
        `legality.pad_rect` gives them: each centre, its copper box's offset
        from it (`legality.pad_copper_box`), which turns with the part, and its
        half-extents, which a quarter turn from the board's pose swaps."""
        hx = self._copper.get(ref)
        if hx is None:
            from .legality import pad_copper_box
            hx = self._copper[ref] = [(cx - p.global_x, cy - p.global_y, a, b)
                                      for p in self._conn(ref) for cx, cy, a, b in [pad_copper_box(p)]]
        part = self.state.parts[ref]
        odd = abs((part.rot - part.orig_rot) % 180.0 - 90.0) < 1e-6
        out = []
        for (x, y, _n), (ox, oy, a, b) in zip(part.pad_globals(), hx):
            if ox or oy:
                ox, oy = _turn(ox, oy, part.rot - part.orig_rot)
                x, y = x + ox, y + oy
            if odd:
                a, b = b, a
            out.append((x - a, y - b, x + a, y + b))
        return out

    def _pad_rects(self, ref, num):
        """`_conn_rects` of the pads numbered `num`."""
        rects = self._conn_rects(ref)
        return [rects[i] for i in self._pad_at(ref, num) if i < len(rects)]

    def _pad_shapes(self, ref):
        """`[(x, y, w, h, layers)]` of `ref`'s connected pads at its live
        pose."""
        part = self.state.parts[ref]
        fp = self.pcb.footprints[ref]
        out = []
        turn = int(round((part.rot - fp.rotation) % 180.0)) == 90
        for p, (x, y, _n) in zip(self._conn(ref), part.pad_globals()):
            layers = list(p.layers) if p.drill == 0 else ['*.Cu']
            cb = getattr(p, 'copper_box', None)
            if cb is not None:
                # copper to one side of the pad (`Pad.copper_box`): its own
                # box, the offset turned with the part
                dx, dy = _turn((cb[0] + cb[2]) / 2.0, (cb[1] + cb[3]) / 2.0,
                               part.rot - fp.rotation)
                x, y, w, hh = x + dx, y + dy, cb[2] - cb[0], cb[3] - cb[1]
            else:
                w, hh = p.size_x, p.size_y
            if turn:
                w, hh = hh, w
            out.append((x, y, w, hh, layers))
        return out

    def _pad_boxes(self, ref, grow):
        """`_pad_shapes` as rects, each grown by `grow`."""
        return [(x - w / 2 - grow, y - h / 2 - grow, x + w / 2 + grow, y + h / 2 + grow)
                for x, y, w, h, _l in self._pad_shapes(ref)]

    # -- datasheet templates --------------------------------------------------
    def template_target(self, i):
        """Template member `i`'s pose for its anchor's live pose."""
        from .templates import member_target
        a, m = self.tmpl[i]
        A = self.state.parts[a]
        return member_target((A.x, A.y, A.rot), m)

    # -- decaps ---------------------------------------------------------------
    def pins_for(self, cap, net):
        """The supply pins `cap` decouples: its group's, else its rail's."""
        return self.decap_pins.get(cap) or self.supply.get(net, ())

    def _sites(self):
        """The decap clusters, `[(net, caps, sites)]`: the decaps of one
        rail that serve one set of pins, and those pins' SITES -- a site the
        pins of one IC within SITE_MM of each other, chained (measured once:
        an IC is rigid)."""
        by: Dict = {}
        for cap, net in self.decaps:
            by.setdefault((net, tuple(sorted(self.pins_for(cap, net)))), []).append(cap)
        self.clusters = []
        for (net, pins), caps in sorted(by.items()):
            up = list(range(len(pins)))

            def root(i):
                while up[i] != i:
                    up[i] = up[up[i]]
                    i = up[i]
                return i
            xy = [self._pad_xy(ic, num) for ic, num in pins]
            for i in range(len(pins)):
                for j in range(i):
                    if pins[i][0] == pins[j][0] and any(
                            math.dist(p, q) <= SITE_MM for p in xy[i] for q in xy[j]):
                        up[root(i)] = root(j)
            sites: Dict[int, List] = {}
            for i, pin in enumerate(pins):
                sites.setdefault(root(i), []).append(pin)
            self.clusters.append((net, sorted(caps), [sites[k] for k in sorted(sites)]))

    def _pin_sides(self, ic, num):
        """The sides of `ic` (0..3: W, E, N, S, as `pad_fronts`) its pad
        `num` faces at its live turn, as `pad_fronts` reads a pad: by its
        offset from the pads' centre scaled by their half-extent; none for a
        pad in the inner half (an exposed pad)."""
        part = self.state.parts[ic]
        key = (ic, part.rot, tuple(part.sides), str(num))
        got = self._psides.get(key)
        if got is None:
            pg = [(x - part.x, y - part.y) for x, y, _n in part.pad_globals()]
            xs, ys = [q[0] for q in pg], [q[1] for q in pg]
            cx, cy = (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0
            hw, hh = (max(xs) - min(xs)) / 2.0, (max(ys) - min(ys)) / 2.0
            got = set()
            for x, y in self._pad_xy(ic, num):
                u = (x - part.x - cx) / hw if hw >= 0.05 else 0.0
                v = (y - part.y - cy) / hh if hh >= 0.05 else 0.0
                if max(abs(u), abs(v)) < 0.5:
                    continue
                if abs(u) >= abs(v) - 0.05:
                    got.add(0 if u < 0 else 1)
                if abs(v) >= abs(u) - 0.05:
                    got.add(2 if v < 0 else 3)
            got = self._psides[key] = frozenset(got)
        return got

    def wired(self, a, b):
        """Are parts `a` and `b` meant to touch: a shared signal net, or a
        decap and an IC it serves? (Fixed by the netlist: computed once.)"""
        w = getattr(self, '_wired', None)
        if w is None:
            w = self._wired = {}
        key = (a, b) if a < b else (b, a)
        got = w.get(key)
        if got is None:
            got = w[key] = self._wired_now(a, b)
        return got

    def _wired_now(self, a, b):
        st = self.state
        if set(st.parts[a].nets) & set(st.parts[b].nets) & self.signal:
            return True
        for cap, ic in ((a, b), (b, a)):
            if any(i == ic for i, _n in self.decap_pins.get(cap, ())):
                return True
            if any(c == cap for c, _n in self.decaps) and any(
                    i == ic for c, n in self.decaps if c == cap
                    for i, _num in self.pins_for(cap, n)):
                return True
        return False

    def fronts(self, ref):
        """`pad_fronts` of `ref` at its live turn; none for a part that is
        not fine pitch with many pins."""
        if ref not in self._fine:
            return (None, None, None, None)
        part = self.state.parts[ref]
        key = (ref, part.rot)
        fr = self._fr.get(key)
        if fr is None:
            fr = self._fr[key] = pad_fronts(
                [(x - part.x, y - part.y, n) for x, y, n in part.pad_globals()],
                self.halo_coef, self.ground)
        return fr

    # -- the intent's decap limits ---------------------------------------------
    def set_limits(self, view, weight):
        """Price the intent's decap limits (`decaps.max_distance_mm`,
        `max_pin_distance_mm`, the ones it grades at error) at `weight` per mm
        past each: `view` is a `quench.TetherGateView` over the state's parts,
        whose terms are the grade's own pairings. Each limit is a MINIMUM over
        pairs, as the grade measures it: a supply pin's pad-edge gap to each
        cap that can serve it (`floorplan._pin_gap`, which `nearest_rail_cap`
        minimises), or a cap's pad centroid to each chip on its rail
        (`groups._point_to_bounds`, which `elect_live` minimises).

        `limit_terms`, one row each: `kind` ('pin' | 'decap'), `anchor` (the
        pin's IC; the cap), `members` (the caps that can serve the pin; the
        chips on the cap's rail), `most` (the limit, mm), a pin's `pad` (its
        place among its IC's pads) and `net`, and

        `far`, how far out it pulls. A cap's own limit and a supply pin's
        within the tether search radius are tethers: priced however far past
        the limit, so a cap stranded across the board comes home and a pin a cap
        must sit at has one from the start. A pin limit wider than the radius
        is no tether -- any cap on the rail meets it, and no sane placement
        breaks it -- so it is priced only up to the radius past the limit:
        further out it is the scatter's accident, and a pull there shapes the
        board by whichever rail cap lands nearest (measured: a 26 mm pin limit
        tore a buck converter toward another chip's caps);

        `radius`, for a cap the grade does not grade beyond it
        (`decap_ungraded`, a warning): further out its limit reads 0."""
        from .groups import DECAP_RADIUS_MM
        self.limit_weight = weight
        self.limit_reach = float((view.tethers.get('decap_distance') or {}).get('radius', DECAP_RADIUS_MM))
        self.limit_terms = []
        for t in view._tether_terms:
            d = t.data
            if t.kind == 'pin':
                pad = self.pcb.footprints[d['ic']].pads[d['pad_index']]
                row = {'anchor': d['ic'], 'members': list(d['caps']), 'pad': d['pad_index'],
                       'net': pad.net_id, 'radius': None}
            elif t.kind == 'decap':
                held = d['graded'] or d.get('stranded_error')
                row = {'anchor': d['cap'], 'members': list(d['rail']),
                       'radius': None if held else float(d['radius'])}
            else:
                continue
            self.limit_terms.append({'kind': t.kind, 'most': t.threshold, **row,
                                     'far': t.kind == 'decap' or t.threshold <= self.limit_reach})
        self._placements = {}

    def _posed(self, ref):
        """`ref`'s footprint at its live pose, as the grade poses it."""
        from .legality import footprint_at_pose
        p = self.state.parts[ref]
        return footprint_at_pose(self.pcb.footprints[ref], (p.x, p.y, p.rot))

    def pin_rect(self, ic, pad):
        """The copper rect of `ic`'s pad number `pad` in its list, live."""
        from .legality import pad_rect
        return pad_rect(self._posed(ic).pads[pad])

    def net_rects(self, ref, net):
        """The copper rects of `ref`'s pads on `net`, live."""
        from .legality import pad_rect
        return [pad_rect(q) for q in self._posed(ref).pads if q.net_id == net]

    def middle(self, cap):
        """`groups._centroid` of `cap` at its live pose."""
        from .groups import _centroid
        return tuple(_centroid(self._posed(cap)))

    def chip_rects(self, chip):
        """`groups.chip_bounds_of` of `chip` at its live pose, as a list."""
        from .groups import chip_bounds_of
        b = chip_bounds_of(self._posed(chip))
        return [] if b is None else [tuple(b)]


def _eps():
    from .legality import EPS
    return EPS


# --------------------------------------------------------------------------
# legality

def _rot_ok(state, ref, rot):
    state.parts[ref].ensure_rotation(rot)


def legal(state, ref, x, y, rot, exclude=frozenset()):
    from placement.seeder import pose_ok
    return pose_ok(state, ref, x, y, rot, set(exclude))


# --------------------------------------------------------------------------
# targets

def target(model, ref):
    """Where `ref` wants to be at the live poses: its claim partner's pins,
    else its decap site's supply pin, else where its wires are shortest (each
    net one vote, joined at its nearest pad), else the board's centre."""
    got = model.placement().sync()
    return got.core.wants(got.id[ref])


def nearest_legal(state, ref, tx, ty, rot, exclude, reach=12.0, step=0.25, accept=None):
    """The legal pose nearest (tx, ty) at `rot`, walking square rings out to
    `reach` mm, or None. `accept(x, y, rot)`, when given, must also hold
    there (place_simple's `--legalise-only` passes the intent's claims)."""
    _rot_ok(state, ref, rot)

    def fits(x, y):
        return legal(state, ref, x, y, rot, exclude) and (accept is None or accept(x, y, rot))
    if fits(tx, ty):
        return (tx, ty, rot)
    k = 1
    while k * step <= reach:
        best = None
        for i in range(-k, k + 1):
            for x, y in ((tx + i * step, ty - k * step), (tx + i * step, ty + k * step),
                         (tx - k * step, ty + i * step), (tx + k * step, ty + i * step)):
                if fits(x, y):
                    d = (x - tx) ** 2 + (y - ty) ** 2
                    if best is None or d < best[0]:
                        best = (d, x, y)
        if best is not None:
            return (round(best[1], 4), round(best[2], 4), rot)
        k += 1
    return None
