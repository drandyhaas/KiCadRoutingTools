#!/usr/bin/env python3
"""served_pairs.py BOARD OUT [--before PRE] [--arrays REF ..] [--summary SUMMARY.json] [sizes] -- THE TEETH of the
differential pairs at the ball arrays a bus step served, laid on its finished board.

The bus step serves every ball of an array it fans out: a ball of a net no bus routes gets a via beside it (the field's
dog-bone) and the chain goes on from there. A differential pair cannot: the pair step starts a coupled pair at its two
legs' ends, and two dog-bones a pitch apart among the other balls' vias leave it no room to launch -- one track between
two rows of vias, no pair. So the chain took such a pair's escapes up and fanned its balls out again as a pair, where
the array's corner often had no room left for it either.

THE PAIRS GO FIRST (`led_first`): before the step lays its first bus, bga_fanout leads the pairs no bus has out of the arrays the buses serve, side by
side to the array's edge, as on a board without a bus; the buses' fan-out and lanes then stand round them. Led out last, a pair found other nets' vias
on its way, and left at another face, with its legs on the wrong sides, or on an inner layer. The teeth, below, are for the pairs that did not get
out so.

A TOOTH is a pair's way out of the array, laid as a pair: both legs on one copper layer, from the field's dog-bones (a
VIA tooth: the vias kept, the ways on past them taken up) or from the balls themselves on their own layer (a PAD tooth: the pair's own escape copper
taken up), each leg a straight run, a 45-degree jog onto its line and a straight run out (the leg behind the other,
in the way out, steps aside round the front leg's via or ball), the two legs side by side at the pair step's own
spacing past the array's last row, pointing out, with the pair step's own setback clear in front of them -- where the
pair step launches.

WHICH PAIRS: every differential pair (pairs.on_board, as the chain reads them) both of whose legs are
balls of one ball array the step served, neither leg a net the step handed on (its records' protected nets), not both of them joined already, that is
not electrically short (the pair step's own test, diff_pair_multipoint.diff_pair_is_short): the pairs the chain would
fan out again -- but a pair whose far end is a part with surface pads on both outer faces (card-edge fingers, read off
its pads, `two_faced`): the chain's finger rules lay that end and its way, and a tooth at the array gave the pair
nothing there while its legs, laid single-ended, took the fingers' room from the other nets to them; and a pair a
skew rule of the board's matches in length against nets outside the pair (`skew_tied`: a clock among the address
lines it is matched to): its route belongs to the length matching, which a tooth would start for it. Its direction: a face of the array on the pair's own half of it (a corner's pairs leave by the near edge
and turn, as a human lays them, even when the far end is the other way); of two that fit, the one that leaves the
shorter way to the far pads.

THE OPTIONS of a pair, over those faces, both kinds, every copper layer both its starts reach, both
hands (which leg stands on which side) and the lines the pair may run on: each one legal against the board's copper at
check_drc's own pairwise clearance (the config's class map and .kicad_dru layer rules). An option that comes within
clearance of ANOTHER tooth pair's escape copper needs that pair to take a pad tooth (its escape taken up) -- of its way
on past a via, any tooth (`way_on`) --: an inner pair's way out on a layer below is often the column its outer neighbour leaves free by not using vias. Any other copper
in the way refuses the option, and is named.

THE CHOICE, per board: one small exact model (CP-SAT): at most one option a pair, no two options' copper or launch room
in each other's way, every dependency held; the most pairs with a tooth, then the fewest vias (the tooth's own and the
far end's, when the tooth's layer is not the far pads'; a pair whose legs stand on the wrong sides for its far pads,
`hands_agree`, crosses them on its way, which takes four), then a layer no
pour covers, then the shortest (the tooth and the way left from its tips to the far pads).

THE FIELD'S OWN PAIRS: a pair whose two escapes, as `led_first` or the one search laid them (one_leaving), end side by side
on one layer (`leave_together`), each leg on the side its far pad asks for, leaves the array as a pair already: it is recorded with the teeth
(kind 'field'), nothing laid, and the chain leaves its escapes alone. With the legs on the wrong sides it is kept so only where no tooth is laid.

NO FIT: any other pair with no option, or none the model can choose, keeps the field's escapes, and the chain's re-fan
takes it as before. It is named with what refused it first, so each miss says which kind of option would have fitted.

NOBODY SHUT IN: a ball let out flat, its track ending past the array's last row with no via, is another net's way out: a tooth whose legs come together
over it, or that with another tooth leaves it no way on to a place for a via, is no option (WaysOut).

Every number is the board's or the pair step's own: its rules (clearance, the class map, the layer rules), the pair
step's width and gap (autoroute.pair_step_sizes, floored at the pair's own clearance as route_diff floors it), its
setback (4 half-spacings, diff_pair_multipoint's), the array's pitch.

    python3 awx/served_pairs.py bus.kicad_pcb teeth.kicad_pcb --before input.kicad_pcb \\
        --summary bus.bus/summary.json --clearance-ceiling 0.1 --track-width 0.1 --via-size 0.45 --via-drill 0.2
"""
KRT_TOOL = {'scope': [], 'kind': 'actor'}   # a research tool (awx), catalogued, shown at no door

import argparse
import collections
import contextlib
import glob
import io
import json
import math
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))

import rules_said  # noqa: E402

EPS = 1e-6
TINY = 1e-3         # mm: a jog or a run shorter is none (no sliver of track)
# the model's ranks, one above the next: a tooth, then vias (CROSSING of them where the legs have to change sides on the way), then a pour's
# layer, then the mm of the tooth and of the way left from its tips to the far pads (in hundredths)
_TOOTH, _VIA, _POUR, _MM = 10 ** 10, 10 ** 8, 10 ** 6, 100
CROSSING = 4
KEEP = 4            # options kept a pair, face, kind, layer and hand: the fewest dependencies, then the shortest


# ---------------------------------------------------------------------------------------------------------------------
# the geometry

class Face:
    """An array's face, by its outward unit D (an axis): a point's A (along D) and C (across, along N = D turned a
    quarter) and back"""

    def __init__(self, d):
        self.d = d
        self.n = (-d[1], d[0])

    def ac(self, x, y):
        return (x * self.d[0] + y * self.d[1], x * self.n[0] + y * self.n[1])

    def xy(self, a, c):
        return (a * self.d[0] + c * self.n[0], a * self.d[1] + c * self.n[1])


def leg_points(face, start, t, h, a_tip):
    """A leg's points in board mm: from START (x, y), straight out H, a 45-degree jog onto the line T (across), then
    straight out to A_TIP (along); None when the jog ends past A_TIP"""
    a, c = face.ac(*start)
    pts = [(a, c)]
    if h > TINY:
        pts.append((a + h, c))
    dl = abs(t - c)
    if dl > TINY:
        pts.append((pts[-1][0] + dl, t))
    if pts[-1][0] > a_tip + TINY:
        return None
    if a_tip > pts[-1][0] + TINY:
        pts.append((a_tip, pts[-1][1]))
    return [face.xy(*p) for p in pts]


def _segs(pts, width, layer, net):
    from kicad_parser import Segment
    return [Segment(start_x=p[0], start_y=p[1], end_x=q[0], end_y=q[1], width=width, layer=layer, net_id=net)
            for p, q in zip(pts, pts[1:]) if math.hypot(q[0] - p[0], q[1] - p[1]) > TINY]


def _length(segs):
    return sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in segs)


def _box(segs, grow=0.0):
    xs = [v for s in segs for v in (s.start_x, s.end_x)]
    ys = [v for s in segs for v in (s.start_y, s.end_y)]
    return (min(xs) - grow, min(ys) - grow, max(xs) + grow, max(ys) + grow)


# ---------------------------------------------------------------------------------------------------------------------
# the board's copper, indexed

class Item:
    __slots__ = ('kind', 'obj', 'net', 'box', 'owner')

    def __init__(self, kind, obj, net, box, owner=None):
        self.kind, self.obj, self.net, self.box, self.owner = kind, obj, net, box, owner


class Copper:
    """The board's tracks, vias and pads in BOX, in an index; each with its owner: (the tooth pair whose escape it is,
    'on' for the way on past a leg's via, which goes with any tooth of the pair, else 'bone', which goes with a tooth from
    the balls alone)"""

    def __init__(self, pcb, box, owners):
        import shapely
        from shapely.strtree import STRtree
        x0, y0, x1, y1 = box

        def inside(b):
            return not (b[2] < x0 or b[0] > x1 or b[3] < y0 or b[1] > y1)
        items = []
        for s in pcb.segments:
            r = getattr(s, 'drawn_width', None) or s.width
            b = (min(s.start_x, s.end_x) - r / 2, min(s.start_y, s.end_y) - r / 2,
                 max(s.start_x, s.end_x) + r / 2, max(s.start_y, s.end_y) + r / 2)
            if inside(b):
                items.append(Item('seg', s, s.net_id, b, owners.get(id(s))))
        for v in pcb.vias:
            b = (v.x - v.size / 2, v.y - v.size / 2, v.x + v.size / 2, v.y + v.size / 2)
            if inside(b):
                items.append(Item('via', v, v.net_id, b, owners.get(id(v))))
        for fp in pcb.footprints.values():
            for p in fp.pads:
                r = math.hypot(p.size_x, p.size_y) / 2 + (getattr(p, 'drill', 0) or 0)
                b = (p.global_x - r, p.global_y - r, p.global_x + r, p.global_y + r)
                if inside(b):
                    items.append(Item('pad', p, p.net_id, b))
        self.items = items
        self.tree = STRtree([shapely.box(*it.box) for it in items]) if items else None
        self._shapely = shapely

    def near(self, b):
        if self.tree is None:
            return []
        return [self.items[i] for i in self.tree.query(self._shapely.box(*b))]


class Checker:
    """A tooth's copper against the board's: check_drc's own primitives at the config's pairwise clearance, exactly
    as check_drc.new_copper_refusal grades not-yet-laid copper -- tracks against tracks on their layer, vias and pads;
    an NPTH hole at its drill -- the board edge (BoardEdgeGate) and keep-out areas besides"""

    def __init__(self, pcb, cfg, copper, names, edge_clearance):
        from check_drc import BoardEdgeGate
        self.pcb, self.cfg, self.copper, self.names = pcb, cfg, copper, names
        self.layers = list(cfg.layers)
        self.hc = getattr(cfg, 'hole_clearance', 0.0) or 0.0
        cl = [cfg.clearance] + list((cfg.net_clearances or {}).values())
        for v in (getattr(cfg, 'layer_clearances', None) or {}).values():
            cl += list(v.values()) if isinstance(v, dict) else [v]
        self.reach = max(float(x) for x in cl if x is not None) + max(self.hc, 0.0)
        self.edge = BoardEdgeGate(pcb, edge_clearance)
        self.keepouts = bool(getattr(pcb.board_info, 'keepouts', None))
        self.cache = {}

    def clr(self, a, b, layer):
        return self.cfg.pair_clearance(a, b, layer)

    def label(self, it, layer=None):
        n = self.names.get(it.net, '') or 'no net'
        if it.kind == 'pad':
            return f'pad {it.obj.component_ref}.{it.obj.pad_number} ({n})'
        if it.kind == 'via':
            return f'{n} via at ({it.obj.x:.2f}, {it.obj.y:.2f})'
        return f'{it.obj.layer}: {n} ' + ('copper art' if getattr(it.obj, 'graphic', False) else 'track')

    def hits(self, segs, own, kind):
        """(fixed, owners) for SEGS (one net's, one layer's): the first copper in their way no tooth takes away -- its
        label -- or None, and the owners of the escape copper of other tooth pairs in their way. OWN: the pair they are a
        tooth of: its own escape is no obstacle to a PAD tooth (taken up); to a VIA tooth its balls' tracks and vias are
        (kept), the ways on past them are not"""
        from check_drc import check_via_segment_overlap, check_pad_segment_overlap
        owners = set()
        for s in segs:
            if self.edge and self.edge.segment_refused(s.start_x, s.start_y, s.end_x, s.end_y, s.width):
                return 'the board edge', owners
            for it in self.copper.near(_box([s], s.width / 2 + self.reach)):
                if it.net == s.net_id and it.kind != 'pad':
                    continue
                if it.owner is not None and it.owner[0] == own and (kind == 'pad' or it.owner[1] == 'on'):
                    continue
                o = it.obj
                if it.kind == 'seg':
                    if o.layer != s.layer or o.net_id == s.net_id:
                        continue
                    hit = tracks_meet(s, o, self.clr(s.net_id, o.net_id, s.layer))
                elif it.kind == 'via':
                    hit = check_via_segment_overlap(o, s, self.clr(s.net_id, o.net_id, s.layer), 0.0)[0]
                else:
                    if o.pad_type == 'np_thru_hole':
                        hit = bool(o.drill) and self._npth(o, s)
                    elif o.net_id == s.net_id:
                        continue
                    else:
                        hit = check_pad_segment_overlap(o, s, self.clr(s.net_id, o.net_id, s.layer),
                                                        self.layers, 0.0)[0]
                if not hit:
                    continue
                if it.owner is not None and it.owner[0] != own:
                    owners.add(it.owner)
                    continue
                return self.label(it), owners
        if self.keepouts:
            from check_drc import keepout_refusal
            why = keepout_refusal(self.pcb, segs)
            if why:
                return why, owners
        return None, owners

    def _npth(self, p, s):
        from kicad_parser import pad_drill_capsule
        from geometry_utils import segment_to_segment_distance
        (c1x, c1y), (c2x, c2y), prad = pad_drill_capsule(p)
        d = segment_to_segment_distance(s.start_x, s.start_y, s.end_x, s.end_y, c1x, c1y, c2x, c2y) - prad
        return d < s.width / 2.0 + max(self.hc, self.clr(s.net_id, 0, s.layer)) - 1e-6

    def cached(self, key, segs, own, kind):
        if key not in self.cache:
            self.cache[key] = self.hits(segs, own, kind)
        return self.cache[key]


def tracks_meet(a, b, clr):
    """True when the tracks A and B (two nets', one layer) come within CLR -- check_drc's two grades of it: the
    clearance (its closest points) and a crossing (an end on the other counted, as KiCad counts it)"""
    from check_drc import check_segment_overlap, segments_cross
    return (a.layer == b.layer and (check_segment_overlap(a, b, clr, 0.0)[0]
                                    or segments_cross(a, b, touching=True)[0]))


def apart(sa, sb, clr):
    """True when no segment of SA comes within CLR of one of SB (two nets' copper, one layer)"""
    return not any(tracks_meet(a, b, clr) for a in sa for b in sb)


# ---------------------------------------------------------------------------------------------------------------------
# the pairs

def escape_of(pcb, pad):
    """The copper (tracks, vias) of PAD's net joined to PAD: the field's escape of a ball of a net no bus routes"""
    from geometry_utils import via_on_layer
    nid = pad.net_id
    segs = [s for s in pcb.segments if s.net_id == nid and not getattr(s, 'graphic', False)]
    vias = [v for v in pcb.vias if v.net_id == nid]
    hx, hy = pad.size_x / 2 + 1e-3, pad.size_y / 2 + 1e-3

    def on_pad(x, y):
        return abs(x - pad.global_x) <= hx and abs(y - pad.global_y) <= hy
    got_s, got_v, todo = set(), set(), []
    for s in segs:
        if s.layer in pad.layers or any(l.startswith('*') for l in pad.layers):
            for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                if on_pad(x, y):
                    got_s.add(id(s))
                    todo.append(('s', s))
                    break
    for v in vias:
        if on_pad(v.x, v.y):
            got_v.add(id(v))
            todo.append(('v', v))
    while todo:
        k, o = todo.pop()
        if k == 's':
            ends = [(o.start_x, o.start_y), (o.end_x, o.end_y)]
            for s in segs:
                if id(s) not in got_s and s.layer == o.layer and any(
                        math.hypot(x - ex, y - ey) <= 1e-3 for ex, ey in ends
                        for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))):
                    got_s.add(id(s))
                    todo.append(('s', s))
            for v in vias:
                if id(v) not in got_v and via_on_layer(v, o.layer) and any(
                        math.hypot(v.x - ex, v.y - ey) <= v.size / 2 for ex, ey in ends):
                    got_v.add(id(v))
                    todo.append(('v', v))
        else:
            for s in segs:
                if id(s) not in got_s and via_on_layer(o, s.layer) and any(
                        math.hypot(x - o.x, y - o.y) <= o.size / 2
                        for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))):
                    got_s.add(id(s))
                    todo.append(('s', s))
    return [s for s in segs if id(s) in got_s], [v for v in vias if id(v) in got_v]


def way_on(segs, vias, ball, via):
    """(tracks, vias) of BALL's escape (escape_of) past VIA, the one a tooth starts from: what no way from the ball comes to but
    through it. The search lets a served ball's net run on from its via to the array's edge; a tooth is that way on, drawn
    beside its mate's, and the two together leave the leg with two ends"""
    here, todo = set(), []
    at_via = lambda x, y: math.hypot(x - via.x, y - via.y) <= via.size / 2 + 1e-3        # noqa: E731
    on_ball = lambda x, y: abs(x - ball.global_x) <= ball.size_x / 2 + 1e-3 and abs(y - ball.global_y) <= ball.size_y / 2 + 1e-3       # noqa: E731
    ends = lambda s: ((s.start_x, s.start_y), (s.end_x, s.end_y))        # noqa: E731
    for s in segs:
        if (s.layer in ball.layers or '*.Cu' in ball.layers) and any(on_ball(*q) for q in ends(s)):
            here.add(id(s))
            todo.append(s)
    while todo:
        o = todo.pop()
        for q in ends(o):
            for s in segs if not at_via(*q) else ():
                if id(s) not in here and s.layer == o.layer and any(math.hypot(q[0] - x, q[1] - y) <= 1e-3 for x, y in ends(s)):
                    here.add(id(s))
                    todo.append(s)
    return [s for s in segs if id(s) not in here], [v for v in vias if v is not via]


class WaysOut:
    """THE OTHER NETS' WAYS OUT OF ARRAY REF THAT END ON THEIR OWN LAYER, with no via: each has to stay one a track can go on from, to a place for a via
    (round_room.On). A tooth's legs stand apart in the array and come together past it: over whatever ends between them. `own`: the tooth pairs' nets"""

    def __init__(self, pcb, ref, own, cfg, edge_clearance):
        self.pcb, self.cfg, self.edge, self.held, self.ends = pcb, cfg, edge_clearance, {}, []
        count = lambda es: collections.Counter((round(x, 3), round(y, 3)) for s in es for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)))     # noqa: E731
        for pad in pcb.footprints[ref].pads:
            if not pad.net_id or pad.net_id in own or pad.net_id not in pcb.nets:
                continue
            es, ev = escape_of(pcb, pad)
            if not es or ev:
                continue
            free = [q for q, k in count(es).items() if k == 1 and all(abs(q[0] - p.global_x) > p.size_x / 2 + 1e-3 or abs(q[1] - p.global_y) > p.size_y / 2 + 1e-3
                                                                      for p in pcb.nets[pad.net_id].pads)]
            self.ends += [(pad.net_id, q, es[0].layer) for q in free[:1]]

    def _on(self, end, pcb, but=()):
        """the ground round `end` on board `pcb`, without the copper of the nets `but`"""
        import round_room
        c = self.cfg
        near = lambda x0, y0, x1, y1: min(x0, x1) < end[1][0] + 3 and max(x0, x1) > end[1][0] - 3 and min(y0, y1) < end[1][1] + 3 and max(y0, y1) > end[1][1] - 3   # noqa: E731
        B = round_room.Beside(pcb, c.layers, c.track_width, c.clearance, 0.0, 0.0, self.edge or None, nets={end[0], *but},
                              segments=[s for s in pcb.segments if near(s.start_x, s.start_y, s.end_x, s.end_y)], vias=[v for v in pcb.vias if near(v.x, v.y, v.x, v.y)])
        return round_room.On(B, end[1], end[2], (c.via_size - c.track_width) / 2, 0.05)

    def by(self, segs):
        """the ends near the copper SEGS, on a layer of theirs"""
        x0, y0, x1, y1 = _box(segs, 1.0)
        return [e for e in self.ends if e[2] in {s.layer for s in segs} and x0 < e[1][0] < x1 and y0 < e[1][1] < y1]

    def on(self, end, but=(), pcb=None):
        k = end, tuple(sorted(but))
        if pcb is None and k not in self.held:
            self.held[k] = self._on(end, self.pcb, but)
        return self._on(end, pcb, but) if pcb is not None else self.held[k]

    def shut(self, segs, but=()):
        """the net of the first way out that a track can go on from as the board stands, and not with SEGS on it and the escapes of the nets BUT gone; None"""
        for e in self.by(segs):
            if self.on(e).on() and not self.on(e, but).on([(s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer) for s in segs if s.net_id != e[0]]):
                return e[0]
        return None


def leave_together(pcb, bp, bn, pitch):
    """(layer, [P's end, N's]) where the escapes of a pair's balls `bp` and `bn`, as the field has them, end side by side: each in one place, a
    track's end that no other copper of its net meets and no pad of it (such a leg goes nowhere from there: it is joined), both on one layer and
    nearer each other than two balls of the array (`pitch`) stand; None"""
    tips = []
    for ball in (bp, bn):
        segs, vias = escape_of(pcb, ball)
        ends = [(s.layer, x, y) for s in segs for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
        free = [e for e in ends if sum(o[0] == e[0] and math.hypot(o[1] - e[1], o[2] - e[2]) <= 1e-3 for o in ends) == 1
                and not any(math.hypot(v.x - e[1], v.y - e[2]) <= v.size / 2 for v in vias)
                and not (abs(e[1] - ball.global_x) <= ball.size_x / 2 + 1e-3 and abs(e[2] - ball.global_y) <= ball.size_y / 2 + 1e-3)]
        if len(free) != 1 or any(q is not ball and abs(free[0][1] - q.global_x) <= q.size_x / 2 + 1e-3 and abs(free[0][2] - q.global_y) <= q.size_y / 2 + 1e-3
                                 for q in pcb.nets[ball.net_id].pads):
            return None
        tips.append(free[0])
    (La, xa, ya), (Lb, xb, yb) = tips
    if La != Lb or math.hypot(xa - xb, ya - yb) >= pitch - 1e-6:
        return None
    return La, [[round(xa, 4), round(ya, 4)], [round(xb, 4), round(yb, 4)]]


def far_pads(pcb, p_net, n_net, ref):
    """The pads a pair ends on off REF, one a leg, or None: where both legs land on one part, its two pads nearest each
    other (of two parts alike, the one nearer the pair's balls on REF) -- a pair with a part on the way, a pull or a
    termination, still ends on that part's pads two by two; else the two pads nearest each other"""
    fp_ = [q for q in p_net.pads if q.component_ref != ref]
    fn_ = [q for q in n_net.pads if q.component_ref != ref]
    if not fp_ or not fn_:
        return None
    balls = [q for q in list(p_net.pads) + list(n_net.pads) if q.component_ref == ref]
    bx = sum(q.global_x for q in balls) / max(len(balls), 1)
    by = sum(q.global_y for q in balls) / max(len(balls), 1)

    def key(ab):
        a, b = ab
        return (round(math.hypot(a.global_x - b.global_x, a.global_y - b.global_y), 3),
                math.hypot((a.global_x + b.global_x) / 2 - bx, (a.global_y + b.global_y) / 2 - by))
    same = [(a, b) for a in fp_ for b in fn_ if a.component_ref == b.component_ref]
    return min(same or [(a, b) for a in fp_ for b in fn_], key=key)


def two_faced(fp, layers):
    """True when the part FP has surface pads on both outer copper faces of the board (LAYERS, top to bottom) --
    card-edge fingers, plated on both sides of the board's edge. Read off its pads, never its name"""
    if len(layers) < 2:
        return False
    on = {l for q in fp.pads if q.pad_type in ('smd', 'connect') for l in pad_copper_layers(q, layers)}
    return layers[0] in on and layers[-1] in on


def pad_copper_layers(pad, layers):
    if pad.pad_type == 'np_thru_hole':
        return []
    if (getattr(pad, 'drill', 0) or 0) > 0:
        return list(layers)
    return [l for l in layers if l in pad.layers or '*.Cu' in pad.layers]


def skew_tied(board, pcb):
    """{net id: rule name} of the nets a skew rule of the board's (its .kicad_dru's, as check_drc grades them:
    check_drc.skew_rule_groups) matches in length against nets OUTSIDE their own differential pair -- a clock among
    the address lines it is matched to. A rule that matches each pair's P against its own N only (within_diff_pairs)
    ties no pair to anything"""
    from check_drc import skew_rule_groups
    from pairs import on_board
    partner = {}
    by = {n.name: i for i, n in pcb.nets.items() if n.name}
    for p, n in on_board(pcb):
        p, n = by.get(p), by.get(n)
        if p is not None and n is not None:
            partner[p], partner[n] = n, p
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        groups, _undecided = skew_rule_groups(board, pcb)
    out = {}
    for rule, members in groups:
        ms = set(members)
        for nid in ms:
            if ms - {nid, partner.get(nid)}:
                out.setdefault(nid, getattr(rule, 'name', None) or str(rule))
    return out


def tooth_pairs(pcb, arrays, handed, width, gap, tied=None):
    """[(ref, P name, N name)]: the pairs that get teeth (the module's WHICH PAIRS); and {(P, N): why} the pairs on an
    array left out by the rule, for the record. TIED: skew_tied's {net id: rule}"""
    from diff_pair_multipoint import diff_pair_is_short
    from net_rescue import _net_component_info
    from pairs import on_board
    by = {n.name: n for n in pcb.nets.values() if n.name}
    out, out_why = [], {}
    for p, n in on_board(pcb):
        if p not in by or n not in by:
            continue
        for ref in arrays:
            bp = [q for q in by[p].pads if q.component_ref == ref]
            bn = [q for q in by[n].pads if q.component_ref == ref]
            if len(bp) != 1 or len(bn) != 1:
                continue
            if {p, n} & set(handed):
                out_why[(ref, p, n)] = 'handed on by the bus step'
                continue
            if all(_net_component_info(pcb, by[leg].net_id)[0] == 1 for leg in (p, n)):
                out_why[(ref, p, n)] = 'both its lines are joined already'
                continue
            rule = (tied or {}).get(by[p].net_id) or (tied or {}).get(by[n].net_id)
            if rule:
                out_why[(ref, p, n)] = (f"its length is matched to other nets (skew rule {rule}): its route is the "
                                        f"length matching's, and a tooth fixes where it starts")
                continue
            if diff_pair_is_short(pcb, by[p].net_id, by[n].net_id, width, gap):
                out_why[(ref, p, n)] = 'electrically short: the pair step lays it single-ended'
                continue
            out.append((ref, p, n))
    return out, out_why


# ---------------------------------------------------------------------------------------------------------------------
# the options

class Option:
    __slots__ = ('unit', 'face', 'kind', 'layer', 'hand', 'legs', 'zones', 'owners', 'vias', 'far_vias', 'mismatch',
                 'pour', 'length', 'detour', 'tips', 'cost', 'idx')

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k))

    def segs(self):
        return [s for leg in self.legs for s in leg]

    def all_segs(self):
        return self.segs() + [s for z in self.zones for s in z]


def solid_layers(pcb):
    """The inner layers a pour stands on: a plane the chain's steps keep off (autoroute's reading of the board's own
    pours)"""
    from kicad_parser import pour_zones
    layers = list(pcb.board_info.copper_layers)
    inner = set(layers[1:-1])
    return {z.layer for z in pour_zones(pcb.zones) if not getattr(z, 'in_footprint', False) and z.net_name
            and z.layer in inner}


def hands_agree(face, across, way, far):
    """Whether a pair that leaves by FACE with P ACROSS mm from N (along the face's C) comes to its far pads (P, N), WAY (dx, dy) from there,
    with each leg at its own pad. Laid side by side a pair keeps its hand however it turns: P on the left of N, seen the way it goes, is on the
    left when it arrives, square to the line of the two pads. (Compared across the way out alone, a pair that leaves at the lower edge for a
    connector on the left had either hand right: its two far pads stand at one place there. Half of them wound round the connector.)"""
    u = (far[0].global_x - far[1].global_x, far[0].global_y - far[1].global_y)
    return across * (way[0] * u[1] - way[1] * u[0]) >= -EPS


def leaves_rightly(pcb, ref, bp, bn, grid, far):
    """`leave_together`'s answer for the pair's balls BP and BN of the array REF, where the legs' ends stand beside each other across the way out,
    each on the side its far pad asks for; else None"""
    got = leave_together(pcb, bp, bn, max(grid.pitch_x, grid.pitch_y))
    if got is None:
        return None
    (px, py), (nx, ny) = got[1]
    x, y = (px + nx) / 2, (py + ny) / 2
    face = Face(max((grid.min_x - x, (-1, 0)), (x - grid.max_x, (1, 0)), (grid.min_y - y, (0, -1)), (y - grid.max_y, (0, 1)))[1])
    way = ((far[0].global_x + far[1].global_x) / 2 - x, (far[0].global_y + far[1].global_y) / 2 - y)
    across = face.ac(px, py)[1] - face.ac(nx, ny)[1]
    return got if abs(across) > TINY and hands_agree(face, across, way, far) else None


def unit_options(pcb, unit, grid, starts, checker, width, gap_of, setback, far, layers, solid, blockers, ways=None):
    """Every option of UNIT (ref, P, N) -- see the module's OPTIONS. GRID: the array's bga grid; STARTS: {'pad':
    ((x, y), (x, y), layers), 'via': ...} the two legs' starts of each kind; FAR: the far pads (P, N); GAP_OF(layer):
    the P/N gap there; BLOCKERS: a Counter each tried line's first refusal is told into, once; WAYS: the other nets'
    ways out of the array (WaysOut), none of which it may shut in.

    Every face on the pair's own half of the array is tried (the row it stands in counted with both halves): the way
    out a human takes is often not the face toward the far end (a corner's pairs leave by the near edge and turn), and
    a tooth across the middle of the field would take a channel the length of the array. A tooth's length is ranked
    with the way still left from its tips to the far pads, so the face toward the far end wins where both fit."""
    ref, pn, nn = unit
    nets = {pn: pcb_net_id(pcb, pn), nn: pcb_net_id(pcb, nn)}
    fmid = ((far[0].global_x + far[1].global_x) / 2, (far[0].global_y + far[1].global_y) / 2)
    balls = [(p.global_x, p.global_y) for p in pcb.footprints[ref].pads if p.pad_type != 'np_thru_hole']
    far_layers = set(pad_copper_layers(far[0], layers)) & set(pad_copper_layers(far[1], layers))
    bp_, bn_ = starts['balls']
    out = []
    for face in (Face(d) for d in ((1, 0), (-1, 0), (0, 1), (0, -1))):
        pd_ = grid.pitch_x if face.d[0] else grid.pitch_y
        pc_ = grid.pitch_y if face.d[0] else grid.pitch_x
        a_edge = max(face.ac(*b)[0] for b in balls)
        a_back = min(face.ac(*b)[0] for b in balls)
        a_pair = min(face.ac(*bp_)[0], face.ac(*bn_)[0])
        if a_edge - a_pair > (a_edge - a_back) / 2 + pd_ / 2 + EPS:
            continue
        a0 = a_edge + pd_
        for kind in ('pad', 'via'):
            st = starts.get(kind)
            if not st:
                continue
            (xp, yp), (xn, yn), kl = st
            (ap, cp), (an, cn) = face.ac(xp, yp), face.ac(xn, yn)
            for layer in kl:
                w = width
                s = w + gap_of(layer, nets[pn], nets[nn])
                half = s / 2
                cm = (cp + cn) / 2
                K = int(math.ceil((pc_ + abs(cp - cn) / 2) / half))
                H = [k * half for k in range(int(round(pd_ / half)) + 1)]
                for hand in (1, -1):
                    kept = []
                    for k in sorted(range(-K, K + 1), key=abs):
                        c0 = cm + k * half
                        tp, tn = c0 + hand * half, c0 - hand * half
                        first = None
                        # the lines out: past the array's last row by its pitch, the pair step's setback clear on both
                        for nm, t in ((pn, tp), (nn, tn)):
                            z = _segs([face.xy(a0, t), face.xy(a0 + setback, t)], w, layer, nets[nm])
                            fixed, own_ = checker.cached(('z', kind, layer, nm, face.d, round(t, 4), round(a0, 4)),
                                                         z, unit, kind)
                            if fixed:
                                first = f'its way out past the array: {fixed}'
                                break
                        if first:
                            blockers[f'{kind} tooth, {first}'] += 1
                            continue
                        best = None
                        legal = {}
                        for nm, (a_, c_), xy_, t in ((pn, (ap, cp), (xp, yp), tp), (nn, (an, cn), (xn, yn), tn)):
                            legal[nm] = []
                            for h in H:
                                e = a_ + h + abs(t - c_)
                                pts = leg_points(face, xy_, t, h, e)
                                if pts is None:
                                    continue
                                sg = _segs(pts, w, layer, nets[nm])
                                if not sg:
                                    legal[nm].append((h, e, set()))
                                    continue
                                fixed, own_ = checker.cached(('j', kind, layer, nm, round(t, 4), round(h, 4),
                                                              face.d), sg, unit, kind)
                                if fixed:
                                    first = first or f'a leg\'s start: {fixed}'
                                    continue
                                legal[nm].append((h, e, own_))
                                if len(legal[nm]) >= 3:
                                    break
                        if not legal[pn] or not legal[nn]:
                            blockers[f'{kind} tooth, {first}'] += 1
                            continue
                        first = None
                        for hp, ep, op in legal[pn]:
                            for hn, en, on_ in legal[nn]:
                                a_t = max(a0, ep, en)
                                lp = leg_points(face, (xp, yp), tp, hp, a_t)
                                ln = leg_points(face, (xn, yn), tn, hn, a_t)
                                if lp is None or ln is None:
                                    continue
                                sp_ = _segs(lp, w, layer, nets[pn])
                                sn_ = _segs(ln, w, layer, nets[nn])
                                zp = _segs([face.xy(a_t, tp), face.xy(a_t + setback, tp)], w, layer, nets[pn])
                                zn = _segs([face.xy(a_t, tn), face.xy(a_t + setback, tn)], w, layer, nets[nn])
                                own = set(op) | set(on_)
                                bad = None
                                for nm, t, e_, z in ((pn, tp, ep, zp), (nn, tn, en, zn)):
                                    ray = _segs([face.xy(e_, t), face.xy(a_t + setback, t)], w, layer, nets[nm])
                                    fixed, o_ = checker.cached(('r', kind, layer, nm, face.d, round(t, 4),
                                                                round(e_, 4), round(a_t, 4)), ray, unit, kind)
                                    if fixed:
                                        bad = f'a leg\'s run out: {fixed}'
                                        break
                                    own |= o_
                                if bad:
                                    first = first or bad
                                    continue
                                # (the legs stand at the floored gap exactly: graded a hair under it, so a float's
                                # last bit is no graze)
                                if not apart(sp_ + zp, sn_ + zn, checker.clr(nets[pn], nets[nn], layer) - EPS):
                                    first = first or 'its legs too close'
                                    continue
                                L = _length(sp_) + _length(sn_)
                                if best is None or (len(own), L) < (len(best[0]), best[1]):
                                    best = (own, L, sp_, sn_, zp, zn, a_t)
                        if best is None:
                            blockers[f'{kind} tooth, {first}'] += 1
                            continue
                        own, L, sp_, sn_, zp, zn, a_t = best
                        hemmed = ways and ways.shut(sp_ + sn_, tuple(nets.values()) if kind == 'pad' else ())
                        if hemmed:
                            blockers[f"{kind} tooth, shuts in {pcb.nets[hemmed].name}'s way out"] += 1
                            continue
                        tmid = face.xy(a_t, (tp + tn) / 2)
                        match = hands_agree(face, tp - tn, (fmid[0] - tmid[0], fmid[1] - tmid[1]), far)
                        kept.append(Option(
                            unit=unit, face=face.d, kind=kind, layer=layer, hand=hand, legs=(sp_, sn_),
                            zones=(zp, zn), owners=frozenset(own), vias=2 if kind == 'via' else 0,
                            far_vias=0 if layer in far_layers else 2, mismatch=0 if match else 1,
                            pour=1 if layer in solid else 0, length=L,
                            detour=math.hypot(fmid[0] - tmid[0], fmid[1] - tmid[1]),
                            tips=[list(face.xy(a_t, tp)), list(face.xy(a_t, tn))]))
                    kept.sort(key=lambda o: (len(o.owners), o.length + o.detour))
                    out += kept[:KEEP]
    for o in out:
        o.cost = ((o.vias + o.far_vias + CROSSING * o.mismatch) * _VIA + o.pour * _POUR
                  + min(int(round((o.length + o.detour) * _MM)), _POUR - 1))
    return out


def pcb_net_id(pcb, name):
    for i, n in pcb.nets.items():
        if n.name == name:
            return i
    return None


def conflicts(options, clr):
    """[(i, j)]: two options of different pairs, on one layer, whose copper or launch room is in the other's way"""
    import shapely
    from shapely.strtree import STRtree
    out = []
    by_layer = collections.defaultdict(list)
    for o in options:
        by_layer[o.layer].append(o)
    for layer, os_ in by_layer.items():
        boxes = [shapely.box(*_box(o.all_segs(), 0.5)) for o in os_]
        tree = STRtree(boxes)
        for i, o in enumerate(os_):
            for j in tree.query(boxes[i]):
                q = os_[j]
                if q.idx <= o.idx or q.unit == o.unit:
                    continue
                c = max(clr(a, b, layer) for a in {x.net_id for x in o.segs()} for b in {x.net_id for x in q.segs()})
                if not apart(o.all_segs(), q.all_segs(), c):
                    out.append((o.idx, q.idx))
    return out


def choose(options, units, clashes, banned=()):
    """The options the model chooses: {unit: option}"""
    from ortools.sat.python import cp_model
    m = cp_model.CpModel()
    x = {o.idx: m.NewBoolVar(f'o{o.idx}') for o in options if o.idx not in banned}
    by_unit = collections.defaultdict(list)
    for o in options:
        if o.idx in x:
            by_unit[o.unit].append(o)
    for u, os_ in by_unit.items():
        m.Add(sum(x[o.idx] for o in os_) <= 1)
    for i, j in clashes:
        if i in x and j in x:
            m.Add(x[i] + x[j] <= 1)
    for o in options:
        if o.idx not in x:
            continue
        # (in one order: read as the set came, which of two teeth of one price was taken changed from run to run)
        for q, part in sorted(o.owners):
            takes = [x[p.idx] for p in by_unit.get(q, ()) if part == 'on' or p.kind == 'pad']
            if takes:
                m.Add(x[o.idx] <= sum(takes))
            else:
                m.Add(x[o.idx] == 0)
    m.Maximize(sum(x[o.idx] * (_TOOTH - o.cost) for o in options if o.idx in x))
    s = cp_model.CpSolver()
    s.parameters.num_workers = 1
    s.parameters.max_deterministic_time = 60.0          # (work, not seconds: a busy machine gets the same teeth)
    r = s.Solve(m)
    if r not in (cp_model.OPTIMAL, cp_model.FEASIBLE):
        return {}
    return {o.unit: o for o in options if o.idx in x and s.Value(x[o.idx])}


# ---------------------------------------------------------------------------------------------------------------------
# the step

def make_config(board, pcb, sizes, width):
    """The config the teeth are graded with: the step's clearance (its ceiling capping every class, as route_diff
    caps them under --clearance-ceiling), the class map and the board's .kicad_dru layer rules"""
    from routing_config import GridRouteConfig
    from list_nets import net_clearance_map_by_id
    from kicad_dru import install_layer_clearances
    import route_bus as rb
    with rules_said.quietly(), contextlib.redirect_stderr(io.StringIO()):
        rules = rb.resolve_rules(board, log=lambda *a, **k: None, **{k: v for k, v in sizes.items()
                                                                     if k in rb.SIZE_ARGS})
        ncl = net_clearance_map_by_id(board, {i: n.name for i, n in pcb.nets.items() if n.name}) or {}
        if sizes.get('clearance_ceiling') is not None and ncl:
            from fab_tiers import cap_net_clearances
            ncl = cap_net_clearances(ncl, rules.clearance, net_names={i: n.name for i, n in pcb.nets.items()},
                                     board_path=board)
        cfg = GridRouteConfig(track_width=width, clearance=rules.clearance, via_size=rules.via_size,
                              via_drill=rules.via_drill, layers=list(pcb.board_info.copper_layers),
                              net_clearances=ncl,
                              hole_to_hole_clearance=rules.hole_to_hole or 0.0)
        install_layer_clearances(cfg, None, None, pcb)
    return cfg, rules


class RegionConfig:
    """The teeth's config (make_config) at an array that stands in a rule region -- a `.kicad_dru` clearance rule
    scoped by its courtyard or by a rule area (area_clearance): every pair of nets held to the region's clearance
    where that is the larger, the rest the config's own"""

    def __init__(self, cfg, clearance):
        self._cfg, self._floor = cfg, clearance
        self.clearance = max(cfg.clearance, clearance)

    def __getattr__(self, name):
        return getattr(self._cfg, name)

    def pair_clearance(self, a, b, layer=None):
        return max(self._cfg.pair_clearance(a, b, layer), self._floor)


def region_teeth(pcb, arrays, cfg, clearance, width, log=print):
    """{array: (the width its teeth are drawn at, the config they are spaced and graded with)}: `width` and `cfg`,
    and at an array whose pads stand in a rule region the region's track_width minimum and clearance where those are
    the larger (area_clearance.part_region_floors) -- as the pair step builds a pair that has to pass such a region,
    at the region's values (area_clearance.pair_gap_plan), so it goes on from the tooth as a pair there too"""
    from area_clearance import part_region_floors
    out = {}
    for ref in arrays:
        c_, w_, lines = part_region_floors(pcb, pcb.footprints[ref], None, clearance, width, what='pair tooth')
        for ln in lines:
            log(f'served_pairs: {ln}')
        out[ref] = (w_, RegionConfig(cfg, c_) if c_ > clearance + 1e-9 else cfg)
    return out


def lay_teeth(board, out, before=None, arrays=(), sizes=None, board_rules=False, log=print):
    """THE TEETH on BOARD (the bus step's finished board), written to OUT: {'teeth': [{ref, legs, kind, layer, dir,
    tips, vias, far_vias, hand_match, length}], 'left': [{ref, legs, why}], 'board': OUT, or None when it laid
    nothing, 'unserved': the ball arrays of ARRAYS the step laid no copper on, which get no tooth, 'secs'}. BEFORE: the
    board the step was given (the nets the step handed on are the protected nets BOARD's records hold and BEFORE's do
    not, and the arrays it served those with copper of its own on a ball); ARRAYS: the parts of the step's buses (its
    ball arrays are taken)"""
    import autoroute as ar
    from kicad_parser import parse_kicad_pcb
    from protected_nets import read_protected_nets, pro_path_for_board
    from bga_fanout.grid import analyze_bga_grid
    from route_bus import is_array
    t0 = time.time()
    sizes = dict(sizes or {})
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    names = {i: n.name for i, n in pcb.nets.items()}
    handed = set(read_protected_nets(pro_path_for_board(board)))
    if before:
        handed -= set(read_protected_nets(pro_path_for_board(before)))
    arrays = [r for r in dict.fromkeys(arrays) if r in pcb.footprints and is_array(pcb.footprints[r])]
    # (THE ARRAYS THE STEP SERVED, and no other: those with copper of the step's on a ball, as the chain's hand-off
    # reads them (autoroute.bus_handoff). A group whose ends were refused lays nothing and leaves its arrays as they
    # came, for the chain to fan out, pairs and all; a tooth on such an array is the only copper on its balls, and
    # the hand-off then reads the array as served and skips its fanout)
    unserved = []
    if before:
        served = set(ar.bus_handoff(before, board, arrays)['served'])
        unserved = [r for r in arrays if r not in served]
        arrays = [r for r in arrays if r in served]
    width, gap = ar.pair_step_sizes(board, board_rules)
    units, out_why = tooth_pairs(pcb, arrays, handed, width, gap, skew_tied(board, pcb))
    rec = {'teeth': [], 'left': [], 'board': None, 'width': width, 'gap': gap, 'unserved': unserved}
    if unserved:
        log(f'served_pairs: no tooth at {", ".join(unserved)}: the step laid no copper on a ball of it, and the chain '
            f'fans it out')
    if not units:
        rec['left'] = [dict(ref=ref, legs=[pn, nn], why=w_, rule=True) for (ref, pn, nn), w_ in sorted(out_why.items())]
        rec['secs'] = round(time.time() - t0, 1)
        log(f'served_pairs: no pair to lay a tooth for at {", ".join(arrays) or "no array"}'
            + (': ' + '; '.join(f"{x['legs'][0]}/{x['legs'][1]} {x['why']}" for x in rec['left']
                               if not x['why'].startswith('handed')) if rec['left'] else ''))
        return rec
    cfg, rules = make_config(board, pcb, sizes, width)
    layers = list(pcb.board_info.copper_layers)
    solid = solid_layers(pcb)
    edge_cl = rules.edge_clearance or 0.0

    by = {n.name: n for n in pcb.nets.values() if n.name}
    # (each array's own width and config: a rule region's where the array stands in one -- region_teeth)
    at = region_teeth(pcb, arrays, cfg, rules.clearance, width, log)
    # (...and no narrower than the board's rules bind its pairs' legs, wherever they stand: the widest of the widths
    # route_bus.rule_widths gives a leg on a layer -- a custom rule's track_width minimum)
    import route_bus as rb
    for ref in arrays:
        w_ref, cfg_ref = at[ref]
        legs = [{'start': (0.0, 0.0), 'end': (0.0, 0.0), 'width': w_ref, 'layer': L, 'net_id': by[n_].net_id}
                for u in units if u[0] == ref for n_ in u[1:] if n_ in by for L in layers]
        w2 = max([t_['width'] for t_ in rb.rule_widths(pcb, legs)] + [w_ref])
        if w2 > w_ref + 1e-9:
            log(f'served_pairs: {ref}\'s pair teeth drawn at the track_width minimum the board\'s rules set their '
                f'legs, {w_ref:g} -> {w2:g} mm')
            at[ref] = (w2, cfg_ref)
    grids = {r: analyze_bga_grid(pcb.footprints[r]) for r in arrays}
    # each unit's escape copper, its starts, its far end
    owners, starts, escapes, onward, fars, skip = {}, {}, {}, {}, {}, {}
    for u in units:
        ref, pn, nn = u
        bp = next(q for q in by[pn].pads if q.component_ref == ref)
        bn = next(q for q in by[nn].pads if q.component_ref == ref)
        far = far_pads(pcb, by[pn], by[nn], ref)
        if far is None:
            skip[u] = 'no far end off the array'
            continue
        two = [r for r in dict.fromkeys(q.component_ref for q in far) if two_faced(pcb.footprints[r], layers)]
        if two:
            skip[u] = (f"its far end {two[0]} has pads on both outer faces (card-edge fingers): the chain's finger "
                       f"rules lay that end, and the pair keeps the field's escapes")
            continue
        fars[u] = far
        if leaves_rightly(pcb, ref, bp, bn, grids[ref], far):
            skip[u] = 'it leaves the array as a pair already'       # (recorded as the field's own, below)
            continue
        es, ev = escape_of(pcb, bp)
        es2, ev2 = escape_of(pcb, bn)
        escapes[u] = (es + es2, ev + ev2)
        for o in es + es2 + ev + ev2:
            owners[id(o)] = u, 'bone'
        st = {'balls': ((bp.global_x, bp.global_y), (bn.global_x, bn.global_y))}
        kl = [l for l in pad_copper_layers(bp, layers) if l in pad_copper_layers(bn, layers)]
        if kl:
            st['pad'] = ((bp.global_x, bp.global_y), (bn.global_x, bn.global_y), kl)
        from geometry_utils import via_copper_layers

        def own_via(ball, vs):
            # the leg's dog-bone: the via of its escape nearest its ball
            return min(vs, key=lambda v: math.hypot(v.x - ball.global_x, v.y - ball.global_y)) if vs else None
        vp, vn = own_via(bp, ev), own_via(bn, ev2)
        onward[u] = [], []
        for ball, segs_, vias_, via_ in ((bp, es, ev, vp), (bn, es2, ev2, vn)):
            its = way_on(segs_, vias_, ball, via_) if via_ is not None else ([], [])
            for k in (0, 1):
                onward[u][k].extend(its[k])
                owners.update((id(o), (u, 'on')) for o in its[k])
        if vp is not None and vn is not None:
            vl = [l for l in via_copper_layers(vp, layers) if l in via_copper_layers(vn, layers)]
            if vl:
                st['via'] = ((vp.x, vp.y), (vn.x, vn.y), vl)
        starts[u] = st
    options, blockers, ways = [], {}, {}
    for ref in arrays:
        us = [u for u in units if u[0] == ref and u in starts]
        if not us:
            continue
        g = grids[ref]
        p = max(g.pitch_x, g.pitch_y)
        box = (g.min_x - 6 * p, g.min_y - 6 * p, g.max_x + 6 * p, g.max_y + 6 * p)
        copper = Copper(pcb, box, owners)
        w_ref, cfg_ref = at[ref]
        checker = Checker(pcb, cfg_ref, copper, names, edge_cl)
        ways[ref] = WaysOut(pcb, ref, {by[n_].net_id for u_ in us for n_ in u_[1:]}, cfg_ref, edge_cl)

        def gap_of(layer, a, b, cfg_ref=cfg_ref):
            # route_diff floors the gap at the pair's own clearance (#441, #1145): the teeth stand at the floored gap
            return max(gap, cfg_ref.pair_clearance(a, b, layer))
        # diff_pair_multipoint: 4 half-spacings when no setback is set
        s0 = w_ref + (gap if cfg_ref is cfg else max(gap, cfg_ref.clearance))
        setback = 4 * s0 / 2
        for u in us:
            blockers[u] = collections.Counter()
            os_ = unit_options(pcb, u, g, starts[u], checker, w_ref, gap_of, setback, fars[u], layers, solid,
                               blockers[u], ways[ref])
            options += os_
    for i, o in enumerate(options):
        o.idx = i
    # (two arrays' teeth against each other at the larger of their configs' clearances)
    wide = max((c_ for _w, c_ in at.values() if c_ is not cfg), key=lambda c_: c_.clearance, default=cfg)
    clashes = conflicts(options, wide.pair_clearance)
    cfg_at = {ref: c_ for ref, (_w, c_) in at.items()}
    banned, chosen, tries = set(), {}, 0
    while True:
        tries += 1
        chosen = choose(options, units, clashes, banned)
        why = _laid(board, out, pcb, chosen, (escapes, onward), names, cfg_at, edge_cl, ways)
        if not why or tries > 5:
            break
        for u, w_ in why.items():
            banned.add(chosen[u].idx)
            log(f'served_pairs: {u[0]} {u[1]}/{u[2]}: the laid check refused its {chosen[u].kind} tooth on '
                f'{chosen[u].layer} ({w_}); chosen again without it')
    while why:
        for u in why:
            log(f'served_pairs: {u[0]} {u[1]}/{u[2]}: the laid check refused its tooth again ({why[u]}): left')
            banned.add(chosen.pop(u).idx)
        why = _laid(board, out, pcb, chosen, (escapes, onward), names, cfg_at, edge_cl, ways)
    for u in units:
        o = chosen.get(u)
        if o is not None:
            rec['teeth'].append(dict(
                ref=u[0], legs=[u[1], u[2]], kind=o.kind, layer=o.layer, dir=list(o.face), tips=o.tips,
                vias=o.vias, far_vias=o.far_vias, hand_match=not o.mismatch, length=round(o.length, 3)))
            continue
        its = [next(q for q in by[n_].pads if q.component_ref == u[0]) for n_ in u[1:]]
        got = leave_together(pcb, *its, max(grids[u[0]].pitch_x, grids[u[0]].pitch_y))
        if got is not None:
            rec['teeth'].append(dict(ref=u[0], legs=[u[1], u[2]], kind='field', layer=got[0], tips=got[1]))
            continue
        if u in skip:
            w_ = skip[u]
        elif not any(o.unit == u for o in options):
            top = blockers.get(u, collections.Counter()).most_common(2)
            w_ = ('no option fits: ' + '; '.join(f'{k} ({v}x)' for k, v in top)) if top else 'no start to lay from'
        else:
            w_ = _why_not(u, options, chosen, clashes, banned)
        rec['left'].append(dict(ref=u[0], legs=[u[1], u[2]], why=w_))
    for (ref, pn, nn), w_ in sorted(out_why.items()):
        rec['left'].append(dict(ref=ref, legs=[pn, nn], why=w_, rule=True))
    rec['board'] = out if chosen else None
    rec['secs'] = round(time.time() - t0, 1)
    for ref in arrays:
        t_ = [t for t in rec['teeth'] if t['ref'] == ref]
        l_ = [x for x in rec['left'] if x['ref'] == ref and not x.get('rule')]
        if t_ or l_:
            log(f'served_pairs: {ref}: {len(t_)} of {len(t_) + len(l_)} pair(s) with a tooth '
                f'({sum(1 for t in t_ if t["kind"] == "pad")} from the balls, '
                f'{sum(1 for t in t_ if t["kind"] == "via")} from the field\'s vias, '
                f'{sum(1 for t in t_ if t["kind"] == "field")} by the field\'s own ways, side by side)'
                + (f'; left: ' + '; '.join(f"{x['legs'][0]}/{x['legs'][1]}: {x['why']}" for x in l_) if l_ else ''))
    log(f'served_pairs: {len(rec["teeth"])} tooth/teeth, {len(rec["left"])} pair(s) left, {rec["secs"]} s')
    return rec


def _why_not(u, options, chosen, clashes, banned):
    mine = [o for o in options if o.unit == u and o.idx not in banned]
    if not mine:
        return 'its options failed the laid check'
    taken = {o.idx: o for o in chosen.values()}
    cl = collections.Counter()
    for i, j in clashes:
        for a, b in ((i, j), (j, i)):
            if any(o.idx == a for o in mine) and b in taken:
                o = taken[b]
                cl[f"{o.unit[1]}/{o.unit[2]}'s tooth"] += 1
    need = collections.Counter()
    for o in mine:
        for q, part in sorted(o.owners):
            if q not in chosen or part != 'on' and chosen[q].kind != 'pad':
                need[f"{q[1]}/{q[2]}'s " + ('way on (taken up only by a tooth there)' if part == 'on' else 'escape (taken up only by a pad tooth there)')] += 1
    parts = [f'clashes with {k}' for k, _ in cl.most_common(2)] + [f'needs {k}' for k, _ in need.most_common(2)]
    return '; '.join(parts) or 'not chosen'


def loose_beneath(pcb, option, gone):
    """The tracks of the tooth's own nets that end loose on its copper, but for those GONE, where the net hangs together as well without them.
    A small part's pad beneath the array has a way out of its own, and a tooth of its net may come to lie along that way, a fraction of a track beside
    it: two ends then stand that far apart, which check_drc counts against the whole step (nine buses, all laid clean, were given up for one such end)"""
    from check_connected import check_net_connectivity
    from check_drc import point_to_pad_distance
    from geometry_utils import point_to_segment_distance
    from kicad_parser import is_immutable_copper
    out, gone = [], {id(o) for o in gone}
    ends = lambda s: ((s.start_x, s.start_y), (s.end_x, s.end_y))                                           # noqa: E731
    for net in sorted({s.net_id for s in option.segs()}):
        tooth, pads = [s for s in option.segs() if s.net_id == net], pcb.nets[net].pads
        segs, vias = ([o for o in its if o.net_id == net and id(o) not in gone] for its in (pcb.segments, pcb.vias))
        pieces = lambda its: check_net_connectivity(net, its + tooth, vias, pads, pcb_data=pcb)['num_components']       # noqa: E731,B023
        for s in [s for s in segs if s.layer == option.layer and not s.graphic and not is_immutable_copper(s)]:
            rest = [o for o in segs if o is not s]
            met = [q for o in rest if o.layer == s.layer for q in ends(o)] + [(v.x, v.y) for v in vias]
            if any(any(point_to_segment_distance(*q, *ends(t)[0], *ends(t)[1]) < (s.width + t.width) / 2 for t in tooth)
                   and all(math.hypot(q[0] - x, q[1] - y) > TINY for x, y in met) and all(point_to_pad_distance(*q, p) > 0 for p in pads)
                   for q in ends(s)) and pieces(rest) <= pieces(segs):
                out.append(s)
                segs = rest
    return out


def joints(pcb, chosen, gone, cfg_at):
    """The short tracks that join the teeth to other copper of their nets, but for that GONE, whose end only overlaps theirs: a way that loose_beneath has to leave"""
    import copy
    from pcb_modification import close_soft_joints
    view, got, gone = copy.copy(pcb), [], {id(o) for o in gone}
    view.segments = [s for s in pcb.segments if id(s) not in gone] + [s for o in chosen.values() for s in o.segs()]
    view.vias, view._foreign_seg_arr_cache = [v for v in pcb.vias if id(v) not in gone], None
    with contextlib.redirect_stdout(io.StringIO()):
        for u, o in chosen.items():
            close_soft_joints(got, view, {s.net_id for s in o.segs()}, cfg_at[u[0]])
    return [s for r in got for s in r.get('new_segments') or ()]


def _laid(board, out, pcb, chosen, escapes, names, cfg_at, edge_cl, ways):
    """Write BOARD with CHOSEN's teeth (ESCAPES: a pad tooth's pair's whole escape taken up, a via tooth's the ways on past
    its vias; with either what of its nets it lies on: loose_beneath) to OUT, then grade each tooth on it as
    check_drc.new_copper_refusal grades not-yet-laid copper, with its array's config (CFG_AT {array: config}):
    {unit: why} for the ones it refuses -- and for one that with the others shuts in another net's way out of the array (WAYS {array: WaysOut})"""
    from copy_board import copy_board
    from kicad_parser import parse_kicad_pcb, board_uses_name_nets
    from kicad_writer import remove_segments_from_content, remove_vias_from_content, generate_segment_sexpr
    from check_drc import new_copper_refusal, keepout_refusal, BoardEdgeGate
    with open(board, encoding='utf-8') as fh:
        content = fh.read()
    by_name = board_uses_name_nets(content)
    nbi = {i: n.name for i, n in pcb.nets.items()} if by_name else None
    rm_s, rm_v = ([x for u, o in chosen.items() for x in escapes[o.kind != 'pad'][u][k]] for k in (0, 1))
    rm_s += [s for o in chosen.values() for s in loose_beneath(pcb, o, rm_s + rm_v)]
    if rm_s:
        content, _n = remove_segments_from_content(content, rm_s, nbi)
    if rm_v:
        content, _n = remove_vias_from_content(content, rm_v, nbi)
    new = [generate_segment_sexpr((s.start_x, s.start_y), (s.end_x, s.end_y), s.width, s.layer, s.net_id, names.get(s.net_id) if by_name else None)
           for s in [s for o in chosen.values() for s in o.segs()] + joints(pcb, chosen, rm_s + rm_v, cfg_at)]
    if new:
        end = content.rstrip().rfind(')')
        content = content[:end] + '\n'.join(new) + '\n' + content[end:]
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(board, out)
    with open(out, 'w', encoding='utf-8') as fh:
        fh.write(content)
    if not chosen:
        return {}
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        laid = parse_kicad_pcb(out)
    gate = BoardEdgeGate(laid, edge_cl)
    bad = {}
    for u, o in chosen.items():
        segs = o.segs()
        cfg = cfg_at[u[0]]
        why = new_copper_refusal(segs, [], laid, cfg) or keepout_refusal(laid, segs)
        if not why:
            # (a crossing too: new_copper_refusal grades the clearance between closest points)
            b_ = _box(segs, 1.0)
            for t in laid.segments:
                if t.net_id in {x.net_id for x in segs} or not (
                        b_[0] <= max(t.start_x, t.end_x) and min(t.start_x, t.end_x) <= b_[2]
                        and b_[1] <= max(t.start_y, t.end_y) and min(t.start_y, t.end_y) <= b_[3]):
                    continue
                if any(tracks_meet(x, t, cfg.pair_clearance(x.net_id, t.net_id, x.layer)) for x in segs):
                    why = f'track {t.layer} meets net {t.net_id} track'
                    break
        if not why and gate and any(gate.segment_refused(s.start_x, s.start_y, s.end_x, s.end_y, s.width)
                                    for s in segs):
            why = 'the board edge'
        if why:
            bad[u] = why
    # (two teeth may do together what neither does alone: the nearest goes)
    for ref in {u[0] for u in chosen}:
        mine = [(u, o.segs()) for u, o in chosen.items() if u[0] == ref]
        for e in ways[ref].by([s for _u, segs in mine for s in segs]):
            if ways[ref].on(e).on() and not ways[ref].on(e, pcb=laid).on():
                far = lambda s: math.hypot((s.start_x + s.end_x) / 2 - e[1][0], (s.start_y + s.end_y) / 2 - e[1][1])     # noqa: E731,B023
                bad.setdefault(min(mine, key=lambda t: min(far(s) for s in t[1] if s.layer == e[2]) if any(s.layer == e[2] for s in t[1]) else 1e9)[0],
                               f"shuts in {names.get(e[0])}'s way out")
    return bad


# ---------------------------------------------------------------------------------------------------------------------
# the pairs no bus has, led out before the buses

def led_first(board, work, buses, sizes=None, board_rules=False, log=print):
    """THE PAIRS NO BUS HAS, LED OUT FIRST: (the board with their ways out, or BOARD itself where there are none, {array: [(P, N)]}). For each
    ball array of BUSES [(src, dest)], bga_fanout escapes the balls of the pairs the pair step will lay (tooth_pairs) as pairs, with the step's
    sizes and the pair step's track and gap, on every layer no pour covers, holding every part where it stands: the command the chain fans an
    array's pairs out with where no bus is. A pair it does not get out as one -- a ball dropped, its copper in a violation, the legs apart --
    goes without, and the rest are escaped again: such a pair is the buses' field's and the teeth's (lay_teeth). The boards go to WORK, the project
    beside each as it came: the step settles the board's floors at its end."""
    import autoroute as ar
    import field_ties
    import route_bus as rb
    from kicad_parser import parse_kicad_pcb
    from bga_fanout.geometry import movable_passive
    from bga_fanout.grid import analyze_bga_grid
    from check_drc import run_drc
    from copy_board import copy_board
    from list_nets import net_clearance_map
    t0 = time.time()
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    arrays = [r for r in dict.fromkeys(r for s, d in buses for r in [s, *d.split('+')]) if r in pcb.footprints and rb.is_array(pcb.footprints[r])]
    if not arrays:
        return board, {}
    rules = rb.resolve_rules(board, log=lambda *a, **k: None, **{k: v for k, v in (sizes or {}).items() if k in rb.SIZE_ARGS})
    width, gap = ar.pair_step_sizes(board, board_rules)
    units, _why = tooth_pairs(pcb, arrays, {n for s, d in buses for n in rb.bus_claims(pcb, s, d)[0]}, width, gap, skew_tied(board, pcb))
    cur, led, solid, layers = board, {}, solid_layers(pcb), list(pcb.board_info.copper_layers)
    names = {n.name: n for n in pcb.nets.values() if n.name}
    classes = {n: mm if board_rules else min(mm, rules.clearance) for n, mm in (net_clearance_map(board, list(names)) or {}).items()}
    balls = lambda p_, ref, pr: [next(q for q in p_.nets[names[n].net_id].pads if q.component_ref == ref) for n in pr]      # noqa: E731
    for ref in arrays:
        left = [(p, n) for r, p, n in units if r == ref]
        if not left:
            continue
        grid = analyze_bga_grid(pcb.footprints[ref])
        held = sorted({fp.reference for k, fp in pcb.footprints.items() if k != ref and fp.reference and movable_passive(
            fp, pcb, [p for p in fp.pads if any(str(l_).endswith('.Cu') for l_ in p.layers)])})
        tries, asked = 0, len(left)
        while left:
            tries += 1
            out = os.path.join(work, f'pairs_first_{ref}_{tries}.kicad_pcb')
            globs = [glob.escape(n) for pr in left for n in pr]
            with contextlib.redirect_stdout(io.StringIO()):
                copy_board(cur, out)
            r = subprocess.run(
                [sys.executable, '-X', 'utf8', os.path.join(HERE, '..', 'py_router', 'bga_fanout.py'), cur, '--output', out, '--component', ref,
                 '--nets', *globs, '--diff-pairs', *globs, '--layers', *layers, '--layer-costs', *['-1.0' if l_ in solid else '1.0' for l_ in layers],
                 '--track-width', f'{width:g}', '--diff-pair-gap', f'{max(gap, rules.clearance):g}', '--grid-step', f'{ar.GRID_FINE:g}',
                 '--no-fix-drc-settings', '--plane-drop', 'off',        # (the supplies' balls are the step's own, in one plan with its lanes)
                 '--clearance', f'{rules.clearance:g}', *([] if board_rules else ['--clearance-ceiling', f'{rules.clearance:g}']),
                 *(['--escalation', 'board'] if board_rules else []), '--via-size', f'{rules.via_size:g}', '--via-drill', f'{rules.via_drill:g}',
                 *(['--immovable-refs', ','.join(held)] if held else [])],
                capture_output=True, text=True, encoding='utf-8', errors='replace')
            said = re.search(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
            if r.returncode or not said:
                log(f'served_pairs: the fan-out of the pairs on {ref} gave no board (exit {r.returncode}): left to the field')
                left = []
                break
            said = json.loads(said.group(1))
            lost = set(said.get('unescaped_nets') or ())
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                laid = parse_kicad_pcb(out)
                rows = run_drc(out, clearance=rules.clearance, quiet=True, max_print=0, check_sizes=False, pcb_data=laid, via_in_paste=False,
                               net_clearances=classes or None) if ar.rung_grazes(said) else ()
            lost |= {x for row in rows if any(k in row['type'] for k in ('segment', 'via', 'track')) for x in (row.get('net1'), row.get('net2'))}
            whole = [pr for pr in left if not lost & set(pr) and leave_together(laid, *balls(laid, ref, pr), max(grid.pitch_x, grid.pitch_y))]
            if whole == left:
                cur, led[ref] = out, left
                # (the project's least track as thin as theirs: graded at the board's own, each of their tracks stood in the count of the board the buses came to, and hid
                # as many violations of theirs)
                its = {i for i, n in laid.nets.items() if any(n.name in pr for pr in left)}
                field_ties.floors_to_drawn(out, [dict(width=s.width) for s in laid.segments if s.net_id in its], [])
                break
            left = whole
        log(f'served_pairs: {ref}: {len(led.get(ref) or ())} of {asked} pair(s) no bus has led out before the buses')
    if led:
        log(f'served_pairs: led out first in {time.time() - t0:.1f} s')
    return cur, led


def given_back(board, out, before, first, led, arrays):
    """The board to go on with after the buses: BOARD, or OUT, written without the ways out `led_first` laid (FIRST: its board, BEFORE: the one it was
    given) at an array of LED the buses laid no copper on. The chain fans such an array out itself, pairs and all, and would read those ways as its
    fan-out (autoroute.bus_handoff)."""
    import autoroute as ar
    from copy_board import copy_board
    from kicad_parser import parse_kicad_pcb, board_uses_name_nets
    from kicad_writer import remove_segments_from_content, remove_vias_from_content
    served = set(ar.bus_handoff(first, board, arrays)['served'])
    legs = {n for ref, prs in led.items() if ref not in served for pr in prs for n in pr}
    if not legs:
        return board
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        had, pcb = parse_kicad_pcb(before), parse_kicad_pcb(board)
    was = {x.uuid for x in (*had.segments, *had.vias)}
    segs, vias = ([x for x in its if x.net_id in pcb.nets and pcb.nets[x.net_id].name in legs and x.uuid not in was] for its in (pcb.segments, pcb.vias))
    with open(board, encoding='utf-8') as fh:
        content = fh.read()
    nbi = {i: n.name for i, n in pcb.nets.items()} if board_uses_name_nets(content) else None
    content, _n = remove_segments_from_content(content, segs, nbi)
    content, _n = remove_vias_from_content(content, vias, nbi)
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(board, out)
    with open(out, 'w', encoding='utf-8') as fh:
        fh.write(content)
    return out


def arrays_of_summary(path):
    with open(path) as f:
        s = json.load(f)
    return sorted({r for b in s.get('buses') or [] for r in [b['src']] + str(b['dest']).split('+')})


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0], formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('board', help="the bus step's finished board")
    ap.add_argument('out', help='the board with the teeth')
    ap.add_argument('--before', help='the board the bus step was given (the nets it handed on)')
    ap.add_argument('--arrays', nargs='*', default=[], help="the step's parts (its ball arrays are taken)")
    ap.add_argument('--summary', help="the bus step's summary.json: its buses' parts as --arrays")
    ap.add_argument('--json-out', help='the record, as JSON')
    ap.add_argument('--board-rules', action='store_true', help='the pair step at the board\'s own rules')
    for a in ('clearance', 'clearance-ceiling', 'track-width', 'fanout-track-width', 'via-size', 'via-drill',
              'hole-to-hole-clearance', 'board-edge-clearance'):
        ap.add_argument(f'--{a}', type=float)
    ap.add_argument('--inproc', action='store_true', help=argparse.SUPPRESS)
    ap.add_argument('--rounds', help=argparse.SUPPRESS)
    args = ap.parse_args(argv)
    arrays = list(args.arrays) + (arrays_of_summary(args.summary) if args.summary else [])
    sizes = {k: getattr(args, k) for k in ('clearance', 'clearance_ceiling', 'track_width', 'fanout_track_width',
                                           'via_size', 'via_drill', 'hole_to_hole_clearance', 'board_edge_clearance')
             if getattr(args, k) is not None}
    rec = lay_teeth(args.board, args.out, args.before, arrays, sizes, args.board_rules)
    if rec.get('board'):
        # (the floor the step ships, as route_bus ships it after the teeth: shipped_rules)
        import route_bus as rb
        rules = rb.resolve_rules(args.board, log=lambda *a, **k: None, **{k: v for k, v in sizes.items()
                                                                          if k in rb.SIZE_ARGS})
        rb.shipped_rules(args.out, args.before or args.board, sorted({n for t in rec['teeth'] for n in t['legs']}),
                         rules)
    if args.json_out:
        with open(args.json_out, 'w') as f:
            json.dump(rec, f, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
