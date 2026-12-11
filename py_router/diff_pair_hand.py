"""A differential pair's escape legs in the OTHER leg order (#1055).

A pair's HAND at one of its ends is the side of its direction of travel P
stands on -- the sign ``diff_pair_routing._detect_polarity`` reads. A pair
with the same hand at both ends routes coupled with no crossover; one whose
ends need opposite hands needs a crossover, which a constrained board often
has no room for, and then the pair ships as an uncoupled hybrid.

Two pads that stand IN LINE along the way their legs leave them -- two BGA
balls one behind the other in an escape row -- can leave in either leg order,
and the two orders are the two hands: P's leg on one side of the line through
the two pads and N's on the other, or the reverse (both legs on one side, in
the one order that keeps them from crossing, mirrors the same way). An
earlier step (the BGA fanout) lays one order by its own rule, which knows
nothing of the far end.

The other order is the MIRROR of the legs in that line. The mirror keeps both
pads where they are (they lie on the line), every leg's length, the legs'
spacing and their progress along the line; it puts each leg on the other
side, so the pair leaves with the other hand. It is read off the copper
itself (`other_hand_legs`), so no earlier step has to record an alternative
for it, and copper a later step moved is simply the copper that is mirrored.

Only `diff_pair_loop.couple_uncoupled_hybrids` uses it: for a pair still
uncoupled after the crossover's second search, the mirrored legs replace the
legs as laid, and the pair is routed again; the swap is kept only where the
mirrored legs clear the board (`legs_refusal`) and the new route is coupled,
complete and clean. Every other pair, and every pair it does not couple, keeps
its copper exactly.
"""
from __future__ import annotations

import math
from dataclasses import replace
from typing import Dict, List, Optional, Tuple

#: Points of a leg nearer the line through the two pads than this (mm) are ON
#: the line, and the mirror keeps them exactly where they are -- a via in the
#: pad, a track's start at the pad centre.
ON_LINE_MM = 1e-4

#: Two of a leg's pieces touch where an end of one lies this close (mm) to the
#: other (connectivity.COINCIDENCE_TOL, the engine's coincidence radius).
TOUCH_MM = 0.02


def _mirror(ax: float, ay: float, ux: float, uy: float, x: float, y: float):
    """(x, y) mirrored in the line through (ax, ay) along unit (ux, uy); a
    point on the line (within ON_LINE_MM) is returned unchanged."""
    dx, dy = x - ax, y - ay
    across = dx * uy - dy * ux
    if abs(across) <= ON_LINE_MM:
        return x, y
    t = dx * ux + dy * uy
    return (round(ax + 2.0 * t * ux - dx, 6), round(ay + 2.0 * t * uy - dy, 6))


def pad_leg(pad, segs, vias, layers) -> Tuple[list, list]:
    """The copper of `pad`'s net that reaches `pad`, piece by piece: every
    track and via of `segs` / `vias` (the net's) joined to the pad through
    the others -- a track end on another track of its layer, or on a via."""
    from connectivity import _pad_touches_copper_group
    from geometry_utils import point_to_segment_distance
    seg_ids = {id(s) for s in segs}
    todo = [s for s in segs if _pad_touches_copper_group(pad, [s], vias, layers)]
    hx, hy = (pad.size_x or 0) / 2.0, (pad.size_y or 0) / 2.0
    todo_v = [v for v in vias if abs(v.x - pad.global_x) <= hx and abs(v.y - pad.global_y) <= hy]
    got_s, got_v = {}, {}

    def on(seg, x, y):
        return point_to_segment_distance(x, y, seg.start_x, seg.start_y,
                                         seg.end_x, seg.end_y) <= TOUCH_MM

    while todo or todo_v:
        while todo_v:
            v = todo_v.pop()
            if id(v) in got_v:
                continue
            got_v[id(v)] = v
            todo += [s for s in segs if id(s) not in got_s and on(s, v.x, v.y)]
        if not todo:
            break
        s = todo.pop()
        if id(s) in got_s or id(s) not in seg_ids:
            continue
        got_s[id(s)] = s
        ends = ((s.start_x, s.start_y), (s.end_x, s.end_y))
        for t in segs:
            if id(t) in got_s or t.layer != s.layer:
                continue
            if any(on(t, x, y) for x, y in ends) or on(s, t.start_x, t.start_y) \
                    or on(s, t.end_x, t.end_y):
                todo.append(t)
        for v in vias:
            if id(v) not in got_v and any(math.hypot(v.x - x, v.y - y) <= TOUCH_MM
                                          for x, y in ends):
                todo_v.append(v)
    return list(got_s.values()), list(got_v.values())


def other_hand_legs(pcb_data, pair, layers, is_input, skip=frozenset()) -> List[Dict]:
    """For each end of `pair` whose two pads stand in line along the way
    their legs leave them, the legs in the other order: a dict with
    'pads' (P pad, N pad), 'strip_segs' / 'strip_vias' (the pieces the
    mirror moves) and 'add_segs' / 'add_vias' (where it moves them), pieces
    the mirror leaves in place in neither. Read off `pcb_data` without the
    tracks and vias whose id() is in `skip` (the copper a caller is about to
    lift and re-route).

    An end qualifies when both of its pads carry legs of their own net
    and those legs
      * are copper an earlier step laid, as it laid them (`is_input(item)`),
        none of it locked or held;
      * reach no other pad of their net (they are an escape, not a route);
      * leave ALONG the line through the two pads: the legs' copper, taken
        together, lies more along that line from the pads than across it
        (two pads side by side, whose legs leave across their line, are not
        in line, and their mirror would turn back across the part);
      * are not their own mirror.
    """
    from connectivity import _pad_touches_copper_group, routable
    from diff_pair_multipoint import get_diff_pair_terminals
    from kicad_parser import is_immutable_copper
    nets = (pair.p_net_id, pair.n_net_id)
    segs = {nid: routable(s for s in pcb_data.segments
                          if s.net_id == nid and not getattr(s, 'graphic', False)
                          and id(s) not in skip)
            for nid in nets}
    vias = {nid: routable(v for v in pcb_data.vias if v.net_id == nid and id(v) not in skip)
            for nid in nets}
    pads = {nid: routable(pcb_data.pads_by_net.get(nid, [])) for nid in nets}
    out = []
    for pp, nn in get_diff_pair_terminals(pcb_data, *nets):
        ax, ay = pp.global_x, pp.global_y
        L = math.hypot(nn.global_x - ax, nn.global_y - ay)
        if L < 1e-6:
            continue
        ux, uy = (nn.global_x - ax) / L, (nn.global_y - ay) / L
        legs = []
        for pad in (pp, nn):
            s, v = pad_leg(pad, segs[pad.net_id], vias[pad.net_id], layers)
            if not s:
                break
            if any(o is not pad and (_pad_touches_copper_group(o, s, v, layers)
                                     or any(abs(w.x - o.global_x) <= (o.size_x or 0) / 2
                                            and abs(w.y - o.global_y) <= (o.size_y or 0) / 2
                                            for w in v))
                   for o in pads[pad.net_id]):
                break
            if not all(is_input(x) and not is_immutable_copper(x) for x in s + v):
                break
            legs.append((s, v))
        if len(legs) != 2:
            continue
        pts = [p for s, v in legs for t in s for p in ((t.start_x, t.start_y), (t.end_x, t.end_y))]
        mx, my = (ax + nn.global_x) / 2.0, (ay + nn.global_y) / 2.0
        ex = sum(x for x, _y in pts) / len(pts) - mx
        ey = sum(y for _x, y in pts) / len(pts) - my
        along, across = ex * ux + ey * uy, ex * uy - ey * ux
        if abs(along) <= abs(across) or abs(along) < 1e-6:
            continue
        strip_s, strip_v, add_s, add_v = [], [], [], []
        for s, v in legs:
            for t in s:
                a = _mirror(ax, ay, ux, uy, t.start_x, t.start_y)
                b = _mirror(ax, ay, ux, uy, t.end_x, t.end_y)
                if a == (t.start_x, t.start_y) and b == (t.end_x, t.end_y):
                    continue
                strip_s.append(t)
                add_s.append(replace(t, start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                                     uuid='', start_x_str='', start_y_str='',
                                     end_x_str='', end_y_str=''))
            for w in v:
                c = _mirror(ax, ay, ux, uy, w.x, w.y)
                if c == (w.x, w.y):
                    continue
                strip_v.append(w)
                add_v.append(replace(w, x=c[0], y=c[1], uuid=''))
        if not strip_s and not strip_v:
            continue
        out.append({'pads': (pp, nn), 'strip_segs': strip_s, 'strip_vias': strip_v,
                    'add_segs': add_s, 'add_vias': add_v})
    return out


def swap_legs(pcb_data, legs, back: bool = False) -> None:
    """Put the mirrored legs on the board in place of the legs as laid (or,
    `back`, the reverse), in the same lists, at the same places in them."""
    from pcb_modification import bump_copper_epoch
    for lst, old, new in ((pcb_data.segments, legs['strip_segs'], legs['add_segs']),
                          (pcb_data.vias, legs['strip_vias'], legs['add_vias'])):
        if back:
            old, new = new, old
        to = {id(a): b for a, b in zip(old, new)}
        lst[:] = [to.get(id(x), x) for x in lst]
    bump_copper_epoch(pcb_data)


def legs_refusal(legs, pcb_data, config) -> str:
    """'' when the mirrored legs, on the board in place of the legs as laid,
    clear it as the router would have to: every other net's copper and pad
    (`check_drc.new_copper_refusal`, which also holds each leg against the
    partner's), filled copper graphics, the board edge, and every keep-out
    and rule area that forbids their copper; else why not."""
    from check_drc import (new_copper_refusal, rule_area_audit, BoardEdgeGate,
                           FilledCopperGate)
    from net_keepouts import audit as keepout_audit
    segs, vias = legs['add_segs'], legs['add_vias']
    why = new_copper_refusal(segs, vias, pcb_data, config)
    if why:
        return why
    filled = FilledCopperGate(pcb_data)
    if filled:
        def clr(net_id, layer=None):
            return (config.pair_clearance(net_id, 0, layer)
                    if hasattr(config, 'pair_clearance') else config.clearance)
        if any(filled.segment_hit(s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer,
                                  s.net_id, clr(s.net_id, s.layer)) is not None for s in segs) \
                or any(filled.via_hit(v.x, v.y, v.size, v.net_id, clr(v.net_id)) is not None
                       for v in vias):
            return 'a leg on a filled copper graphic'
    # 0 = the copper clearance (routing_config)
    edge = BoardEdgeGate(pcb_data, getattr(config, 'board_edge_clearance', 0.0)
                         or config.clearance)
    if edge and (any(edge.segment_refused(s.start_x, s.start_y, s.end_x, s.end_y, s.width)
                     for s in segs)
                 or any(edge.via_refused(v.x, v.y, v.size) for v in vias)):
        return 'a leg within the board edge clearance'
    if rule_area_audit(pcb_data, segs, vias):
        return 'a leg inside a keep-out rule area'
    if keepout_audit(pcb_data, segs, vias):
        return 'a leg inside a net keep-out'
    return ''
