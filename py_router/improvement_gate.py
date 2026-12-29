"""Board-level improvement gate (#600): never ship a board a run made WORSE.

Why this exists
---------------
`route.py` may rip already-routed copper -- the in-run finalize/reconciliation
rips a routed net to clear a blocker or place a plane tap, and
`--rip-existing-nets` retry rounds rip nets as blockers -- and a rip whose
restore is refused (its corridor was taken by copper routed while it was
ripped) leaves that net broken. The run then reports the damage honestly and
writes the board anyway. In the sets-21-27 wave that was the single largest
source of lost connectivity, larger than routing failure itself: 7 of 99
boards, `bms_sensor` turning a 3-pad problem into a 20-pad one while trying to
fix it, `spartan6_4layer` losing 20 nets all of their copper.

The missing half was never detection -- the coverage gate and the #293 warning
both fire correctly. It was that **a rip which cannot be restored was not
treated as a reason to roll back**. In every recorded case the pre-rip board
was the better artifact.

Scoping the retry does NOT protect you: `ftdi_debug_toolkit` regressed from a
retry naming three nets. It is the rip PERMISSION that does the damage, not
the route scope -- so this gate is about permission and outcome, and lives at
the write boundary where every rip entry point converges.

The measurement
---------------
Per multi-pad net, "is it fully connected", by the same authoritative
union-find (`check_net_connectivity`) and the same within-outline rule
(`net_break_within_outlines`) route.py's own coverage gate and check_connected
use -- so a verdict here cannot disagree with the engine's own sweep or with
the grader.

- **lost**    -- connected BEFORE, broken AFTER. The regression this exists for.
- **gained**  -- broken (or bare) BEFORE, connected AFTER. The run's actual work.

A run is REJECTED when it ends worse on EITHER axis: more nets broken than it
connected, **or** more disconnected pads than it started with. Both must be
non-worse to ship.

Neither axis may outvote the other, and `spartan6_4layer` is why. Re-running
its wave command produced:

    lost 36 nets, gained 43   ->  net count says BETTER by 7
    disconnected pads 83 -> 154  ->  the board's open pads nearly DOUBLED

An earlier version of this gate compared the two lexicographically with the net
count first, and shipped that board: the 36 lost nets were far larger than the
43 gained ones, so a favourable net count hid a doubling of open pads. Pad count
is the honest measure of how much of the board is unreachable -- it is what the
graders report and what a human sees as damage -- so a run that increases it is
worse no matter how the net tally looks.

This is still not an "any regression" test. A pass that closes five nets and
breaks one ships, provided the pad count did not rise: the recovered pads
outnumber the lost ones, which is exactly the case where discarding the run
would throw away more than it saves.

The pad count has a blind spot of its own (#1808): it counts the pads outside
a net's LARGEST piece, so cutting an already-open net's stray piece into more
pieces moves nothing. Two such boards -- one open net in 2 pieces, then in 6,
the same 5 pads stranded -- graded as no change while board_score's `broken`
rose by 4. So the gate also counts the JOINS each net still needs (its pad
pieces minus one, outline-aware, the unit board_score's `broken` and
`joins_needed` use) and rejects a run that raises their sum: a third axis
beside the other two, which no axis outvotes either.

An exact draw on both axes ships, and is reported loudly with both net lists.
`bms_sensor`'s retry reproduced today closes the three nets it was asked to
close, breaks three others, and leaves the pad count unchanged at 3 -- a
genuine lateral trade. The operator who passed `--rip-existing-nets` authorised
that; what they could not do before is see it. The one draw that does NOT ship
is a POUR TRADE: it broke a net that owns a pour to connect one that does not
-- see gate_verdict.

The prior art is unanimous on why the gate has to exist at all: five separate
measurements (2026-08-05/06) found that the SAME rip authority WITHOUT an
accept gate closes opens and trades them for casualties, while the identical
authority WITH a grade-and-revert gate closes them at zero casualties.
Authority is only safe when someone checks the result and can say no.
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple


def net_connectivity_map(pcb_data, tolerance: float = 0.02,
                         segs_by_net: Optional[Dict[int, list]] = None,
                         vias_by_net: Optional[Dict[int, list]] = None,
                         zones_by_net: Optional[Dict[int, list]] = None,
                         reuse: Optional[tuple] = None
                         ) -> Dict[int, Tuple[bool, int, int]]:
    """{net_id: (fully_connected, disconnected_pad_count, joins_needed)} per
    multi-pad net.

    `joins_needed` is the net's pad pieces minus one (#1808), counted within
    each board outline as the #409 pad-pair tally counts them: 0 exactly when
    the net is connected, and the unit board_score's `broken` /
    `joins_needed` use. Readers that index [0] and [1] are unaffected; a
    2-tuple entry (a grade from elsewhere that has no piece count) is still
    accepted everywhere below, its joins unknown.

    Copper defaults to the board's own segments/vias/zones; pass the
    *_by_net overrides to measure a WRITE MODEL (the copper a run is about
    to emit) instead of what is currently in pcb_data.

    `reuse` = (other_board, other_map): the map of the board this one is
    compared with, graded at the same tolerance on that board's own copper.
    A net whose grade cannot differ between the two takes the other board's
    entry instead of being graded again (`_GradeReuse` says when), so a gate
    comparing a run's input with its output grades only what the run could
    have changed -- on a board of 43 copper-art strips, ~0.3 s a strip.
    """
    segs_by_net, vias_by_net, zones_by_net = _copper_by_net(
        pcb_data, segs_by_net, vias_by_net, zones_by_net)
    _reuse = _GradeReuse.make(pcb_data, reuse, tolerance)
    out: Dict[int, Tuple[bool, int, int]] = {}
    for net_id, pads in (pcb_data.pads_by_net or {}).items():
        if not net_id or len(pads or []) < 2:
            continue          # net 0 pseudo-net / trivially connected
        if _reuse is not None:
            hit = _reuse.entry(net_id, pads, segs_by_net.get(net_id, []),
                               vias_by_net.get(net_id, []),
                               zones_by_net.get(net_id, []))
            if hit is not None:
                out[net_id] = hit
                continue
        broken, dis_pads, pairs = _grade_net(
            pcb_data, net_id, pads, segs_by_net.get(net_id, []),
            vias_by_net.get(net_id, []), zones_by_net.get(net_id, []),
            tolerance)
        joins = max(1, pairs[0] - pairs[1]) if broken else 0
        out[net_id] = (not broken, len(dis_pads) if broken else 0, joins)
    return out


class _GradeReuse:
    """When another board's grade of a net is this board's too.

    A net's grade reads its own pads, tracks, vias and zones, the board's
    outlines (the #479 per-outline tally) and its copper layers -- nothing
    else (`_grade_net`). So on two boards with the same outlines and copper
    layers, a net that has no zone on either board and whose pads, tracks
    and vias are equal in order, attribute by attribute (all but `uuid`),
    grades the same. A zone net never qualifies: its fill is cut by every
    other net's copper. Anything that cannot be compared is graded."""

    def __init__(self, other, other_map, segs, vias, zones):
        self.other, self.other_map = other, other_map
        self.segs, self.vias, self.zones = segs, vias, zones
        self.reused = 0

    @classmethod
    def make(cls, pcb_data, reuse, tolerance):
        if not reuse:
            return None
        other, other_map = reuse[0], reuse[1]
        if len(reuse) > 2 and reuse[2] != tolerance:
            return None
        bi, obi = pcb_data.board_info, other.board_info
        try:
            if (getattr(bi, 'board_outlines', None) != getattr(obi, 'board_outlines', None)
                    or list(getattr(bi, 'copper_layers', None) or [])
                    != list(getattr(obi, 'copper_layers', None) or [])):
                return None
        except Exception:                                   # noqa: BLE001
            return None
        segs, vias, zones = _copper_by_net(other, None, None, None)
        return cls(other, other_map, segs, vias, zones)

    def entry(self, net_id, pads, segs, vias, zones):
        hit = self.other_map.get(net_id)
        if hit is None or zones or self.zones.get(net_id):
            return None
        try:
            # equal pads carry the same net_name, so the net is the same net
            same = (_same_items(pads, (self.other.pads_by_net or {}).get(net_id) or [])
                    and _same_items(segs, self.segs.get(net_id, []))
                    and _same_items(vias, self.vias.get(net_id, [])))
        except Exception:                                   # noqa: BLE001
            return None
        if not same:
            return None
        self.reused += 1
        return hit


def _same_items(a, b) -> bool:
    """Same items in the same order, compared on every attribute but `uuid`."""
    if len(a) != len(b):
        return False
    for x, y in zip(a, b):
        if x is y:
            continue
        dx, dy = vars(x), vars(y)
        if dx.keys() != dy.keys():
            return False
        for k, v in dx.items():
            if k != 'uuid' and not bool(v == dy[k]):
                return False
    return True


def entry_joins(entry) -> Optional[int]:
    """The joins a map entry says its net still needs, or None when the
    entry carries no piece count (a 2-tuple grade)."""
    return entry[2] if len(entry) > 2 and entry[2] is not None else None


def copper_signature(segments, vias, net_name) -> Dict[str, object]:
    """{net name: multiset of its copper} for "did this run change the net's
    copper?" -- the one question a per-net diff has to answer (#1069).

    Values, not object identity (a nudge moves a via object in place), keyed
    by NAME (two parses of one board may number nets differently), rounded to
    0.1 um so the writer's nm quantisation does not read as a change. A
    segment is direction-free. Net 0 is skipped.
    """
    from collections import Counter

    out: Dict[str, Counter] = {}
    for item in list(segments) + list(vias):
        name = net_name(item.net_id) if item.net_id else None
        if not name:
            continue
        out.setdefault(name, Counter())[copper_item_key(item)] += 1
    return out


def copper_item_key(item) -> tuple:
    """One segment's or via's key in copper_signature: its values, rounded to
    0.1 um, a segment direction-free."""
    def r(v):
        return round(float(v), 4)
    if hasattr(item, 'start_x'):
        a = (r(item.start_x), r(item.start_y))
        b = (r(item.end_x), r(item.end_y))
        return ('s', item.layer, min(a, b), max(a, b), r(item.width))
    return ('v', r(item.x), r(item.y), r(item.size), r(item.drill),
            tuple(item.layers or ()))


def also_on(pcb, items, other, others) -> set:
    """{id(item)} of ITEMS, tracks or vias of the board PCB, that are among OTHERS of the board OTHER as well (copper_item_key, the net by its
    name): each of OTHERS stands for one. What a step on the finished board leaves as it is: the copper of the board the run was given."""
    from collections import Counter

    def key(board, item):
        return board.nets[item.net_id].name if item.net_id in board.nets else '', copper_item_key(item)
    left, out = Counter(key(other, i) for i in others), set()
    for i in items:
        k = key(pcb, i)
        if left[k] > 0:
            left[k] -= 1
            out.add(id(i))
    return out


def tracks_along(segments, signature, net_name, tol: float = 0.001) -> set:
    """The ids of those `segments` that lie along a track of `signature` (a
    copper_signature) of their net and layer, for some length: that track's
    copper in whatever pieces it is now. copper_item_key knows a track by its
    ends, and those go when a pass joins the pieces of a straight run into one
    or splits it at a joint."""
    import math
    import numpy as np
    rows: Dict[tuple, list] = {}
    for net, keys in (signature or {}).items():
        for k in keys:
            if k[0] == 's':
                rows.setdefault((net, k[1]), []).append(k[2] + k[3])
    ends = {at: np.array(r) for at, r in rows.items()}
    out = set()
    for s in segments:
        r = ends.get((net_name(s.net_id), s.layer))
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        length = math.hypot(dx, dy)
        if r is None or length <= tol:
            continue
        x, y = r[:, 0::2] - s.start_x, r[:, 1::2] - s.start_y
        along, aside = (x * dx + y * dy) / length, np.abs(x * dy - y * dx) / length
        common = np.minimum(along.max(1), length) - np.maximum(along.min(1), 0.0)
        if np.any((aside.max(1) <= tol) & (common > tol)):
            out.add(id(s))
    return out


def _copper_by_net(pcb_data, segs_by_net, vias_by_net, zones_by_net):
    """Fill in whichever per-net copper maps the caller did not pass."""
    def _by_net(items):
        d: Dict[int, list] = {}
        for it in items:
            d.setdefault(it.net_id, []).append(it)
        return d

    if segs_by_net is None:
        segs_by_net = _by_net(pcb_data.segments)
    if vias_by_net is None:
        vias_by_net = _by_net(pcb_data.vias)
    if zones_by_net is None:
        zones_by_net = _by_net(getattr(pcb_data, 'zones', None) or [])
    return segs_by_net, vias_by_net, zones_by_net


def _grade_net(pcb_data, net_id, pads, segs, vias, zones, tolerance):
    """(broken, disconnected_pad_locations, (pairs_total, pairs_connected))
    for one net: the zone/fill-aware union-find route.py's own sweeps grade
    with, multi-board aware, and its #409 pad-pair tally."""
    from check_connected import (check_net_connectivity,
                                 net_break_within_outlines,
                                 net_pad_pairs_within_outlines)
    r = check_net_connectivity(net_id, segs, vias, pads, zones,
                               tolerance=tolerance, pcb_data=pcb_data)
    # #479 multi-board: only a break WITHIN one outline is a real break.
    broken, dis_pads = net_break_within_outlines(pcb_data, r)
    return (bool(broken), (list(dis_pads or []) if broken else []),
            net_pad_pairs_within_outlines(pcb_data, r, pads))


def grade_nets(pcb_data, net_ids, tolerance: float = 0.02,
               segs_by_net: Optional[Dict[int, list]] = None,
               vias_by_net: Optional[Dict[int, list]] = None,
               zones_by_net: Optional[Dict[int, list]] = None
               ) -> Dict[int, Dict]:
    """Per-net detail for `net_ids` ONLY, on `net_connectivity_map`'s grade:
    {net_id: {'pads', 'broken', 'copper', 'pad_pairs', 'failed_pads'}},
    `pad_pairs` the (pairs_total, pairs_connected) tally, `failed_pads`
    shaped like route.py's failed_multipoint entries. Nets with fewer than two
    pads are skipped (trivially connected). route.py's final re-grade (#1069)
    uses it because it must grade the nets the run OWNS, never the whole
    board: a scoped step would otherwise report other steps' nets."""
    from check_connected import failed_pad
    segs_by_net, vias_by_net, zones_by_net = _copper_by_net(
        pcb_data, segs_by_net, vias_by_net, zones_by_net)
    out: Dict[int, Dict] = {}
    for net_id in net_ids:
        pads = (pcb_data.pads_by_net or {}).get(net_id) or []
        if not net_id or len(pads) < 2:
            continue
        segs = segs_by_net.get(net_id, [])
        vias = vias_by_net.get(net_id, [])
        broken, dis, pairs = _grade_net(pcb_data, net_id, pads, segs, vias,
                                        zones_by_net.get(net_id, []), tolerance)
        out[net_id] = {
            'pads': len(pads),
            'broken': broken,
            'copper': bool(segs or vias),
            'pad_pairs': list(pairs),
            'failed_pads': [
                {**failed_pad(pads, p),
                 'x': round(float(p[0]), 4), 'y': round(float(p[1]), 4)}
                for p in dis],
        }
    return out


def compare_connectivity(before: Dict[int, Tuple[bool, int]],
                         after: Dict[int, Tuple[bool, int]],
                         net_name: callable,
                         zone_net_ids=None) -> Dict:
    """Per-net connectivity delta between two states of the same board.

    Only nets present in BOTH maps are compared: a net that exists in one
    reading and not the other is a parse/scope difference, not a routing
    outcome, and must not be able to trip the gate.

    `worsened` lists every compared net whose disconnected-pad count ROSE
    WITHOUT being newly broken (it was already open before the run), as
    (name, before, after) -- disjoint from `lost`, so a net is named once. A
    pad-count rejection used to name no net at all in that case, because the
    net is then not `lost`.

    `zone_net_ids` (the nets that own a pour) adds `lost_zone` /
    `gained_zone`, the pour nets among `lost` / `gained`, which
    gate_verdict's tie rule reads.

    `joins_needed_before` / `joins_needed_after` (#1808) sum the joins the
    compared nets still need, over the nets whose entry carries a piece count
    on BOTH sides (`joins_compared` of them); `fragmented` lists every net
    open on both sides whose pieces rose, as (name, pieces before, pieces
    after) -- a cut the pad count cannot see when the pads it strands were
    already outside the net's largest piece. It may share a net with
    `worsened`.
    """
    zone_ids = set(zone_net_ids or ())
    lost: List[str] = []
    gained: List[str] = []
    lost_zone: List[str] = []
    gained_zone: List[str] = []
    worsened: List[Tuple[str, int, int]] = []
    fragmented: List[Tuple[str, int, int]] = []
    pads_before = pads_after = 0
    joins_before = joins_after = 0
    joins_compared = 0
    compared = 0
    for net_id, entry_b in before.items():
        if net_id not in after:
            continue
        entry_a = after[net_id]
        conn_b, dis_b = entry_b[0], entry_b[1]
        conn_a, dis_a = entry_a[0], entry_a[1]
        compared += 1
        pads_before += dis_b
        pads_after += dis_a
        j_b, j_a = entry_joins(entry_b), entry_joins(entry_a)
        if j_b is not None and j_a is not None:
            joins_compared += 1
            joins_before += j_b
            joins_after += j_a
            if not conn_b and not conn_a and j_a > j_b:
                fragmented.append((net_name(net_id), j_b + 1, j_a + 1))
        if conn_b and not conn_a:
            lost.append(net_name(net_id))
            if net_id in zone_ids:
                lost_zone.append(net_name(net_id))
        elif conn_a and not conn_b:
            gained.append(net_name(net_id))
            if net_id in zone_ids:
                gained_zone.append(net_name(net_id))
        elif dis_a > dis_b:
            worsened.append((net_name(net_id), dis_b, dis_a))
    return {
        'lost': sorted(lost),
        'gained': sorted(gained),
        'lost_zone': sorted(lost_zone),
        'gained_zone': sorted(gained_zone),
        'worsened': sorted(worsened),
        'fragmented': sorted(fragmented),
        'disconnected_pads_before': pads_before,
        'disconnected_pads_after': pads_after,
        'joins_needed_before': joins_before,
        'joins_needed_after': joins_after,
        'joins_compared': joins_compared,
        'nets_compared': compared,
    }


def pour_trade(cmp: Dict) -> bool:
    """True when `cmp` is an exact draw (as many nets connected as broken,
    the disconnected-pad count unchanged) that BROKE more pour nets than it
    connected: a plane net's connection traded for a signal's."""
    return (len(cmp['lost']) == len(cmp['gained'])
            and cmp['disconnected_pads_after']
            == cmp['disconnected_pads_before']
            and len(cmp.get('lost_zone') or ())
            > len(cmp.get('gained_zone') or ()))


def gate_verdict(cmp: Dict) -> str:
    """'reject' when the run left the board worse on ANY axis.

    Worse = more nets broken than connected, OR more disconnected pads than it
    started with, OR more joins needed than it started with (#1808: an open
    net cut into more pieces, its stranded pads unchanged). No axis may
    outvote another: spartan6_4layer gained 7 on the net count while DOUBLING
    its open pads (83 -> 154), because the nets it broke were much larger than
    the ones it closed. See the module docstring.

    An exact draw on both axes ships -- unless it is a POUR TRADE
    (pour_trade): it broke a net that owns a pour to connect one that does
    not. The input had that pour whole and the run's in-run plane finalize
    already tried to mend the cut before this grade, so shipping the draw
    takes power pins off their plane to buy a signal, which is any later
    step's ordinary retry. The draw goes to the board whose pours are whole.
    A pour's state must be KiCad's for this: route.py re-grades the pour
    nets a rejection rests on with KiCad's exact fill of both boards before
    acting on it (one retry read as GND for /P0.17 on the raster, but
    KiCad had GND split on the input already, so it was a plain gain).
    """
    net_delta = len(cmp['lost']) - len(cmp['gained'])
    pad_delta = cmp['disconnected_pads_after'] - cmp['disconnected_pads_before']
    join_delta = (cmp.get('joins_needed_after', 0)
                  - cmp.get('joins_needed_before', 0))
    if net_delta > 0 or pad_delta > 0 or join_delta > 0 or pour_trade(cmp):
        return 'reject'
    return 'accept'


def verified_pour_compare(before: Dict[int, Tuple[bool, int]],
                          after: Dict[int, Tuple[bool, int]],
                          net_name: callable,
                          kicad_before: Dict[int, Tuple[bool, int]],
                          kicad_after: Dict[int, Tuple[bool, int]],
                          zone_net_ids) -> Tuple[Dict, str]:
    """(cmp, verdict) for route.py's verified-pour re-audit: the board the
    in-run finalize's oracle VERIFIED (`before`, its connectivity map)
    against the board after the final reconciliation and the re-audit's own
    weld (`after`).

    The pours KiCad graded (`kicad_before` / `kicad_after`, {net id:
    (connected, disconnected pads)}) take KiCad's word over the raster's: a
    raster map can join fill islands KiCad's refill splits (measured on GND
    and +3V3 pours of three boards), so its "connected" is not evidence for a
    pour. A pour KiCad graded on one side only is left out of both -- its
    change is unknown. Everything else is the improvement gate's own grade,
    and the verdict is gate_verdict's, pour-trade tie rule included: a
    reconciliation that connected one signal by cutting a pour the weld
    could not mend is refused."""
    b = dict(before)
    a = dict(after)
    b.update(kicad_before)
    a.update(kicad_after)
    for nid in set(kicad_before) ^ set(kicad_after):
        b.pop(nid, None)
        a.pop(nid, None)
    cmp = compare_connectivity(b, a, net_name, zone_net_ids=zone_net_ids)
    return cmp, gate_verdict(cmp)


def excluded_plane_attribution(before: Dict[int, Tuple[bool, int]],
                               after: Dict[int, Tuple[bool, int]],
                               net_name: callable,
                               excluded_names) -> Dict:
    """Which of a rejection's nets are zone nets the in-run finalize excluded
    BY PLAN, and whether the run is rejected on them ALONE (#1114).

    Since #562 the plane repair is the route step's own finalize, which runs
    before this gate -- but only over the zone nets in the step's --nets. A
    scoped round whose copper cuts a pour outside that scope ships the cut
    unrepaired, and the gate rejects the round on the plane net. The verdict
    is right; what the agent needs is to be TOLD that the plane net is the
    whole reason, and that carrying it in --nets lets the finalize repair the
    pour before the gate grades it.

    Returns {'nets': names among `excluded_names` that the run broke or
    worsened, 'alone': True when the verdict without them would accept}."""
    excluded = set(excluded_names or ())
    if not excluded:
        return {'nets': [], 'alone': False}
    ids = {nid for nid in before if net_name(nid) in excluded}
    hit = sorted(net_name(nid) for nid in ids if nid in after
                 and (after[nid][1] > before[nid][1]
                      or (entry_joins(before[nid]) is not None
                          and entry_joins(after[nid]) is not None
                          and entry_joins(after[nid])
                          > entry_joins(before[nid]))))
    if not hit:
        return {'nets': [], 'alone': False}
    rest = compare_connectivity(
        {k: v for k, v in before.items() if k not in ids},
        {k: v for k, v in after.items() if k not in ids}, net_name)
    return {'nets': hit, 'alone': gate_verdict(rest) == 'accept'}


# ---- the record of earlier steps' trades (#1807) ------------------------------
# Each route.py step is its own process, and a retry step that breaks what the
# step before it connected could not tell: the gate's lists were printed and
# forgotten. Every gated step that traded nets (lost or gained something)
# appends its lists to the board's records (`kicad_routing_tools`, through
# tool_records like every other record, so the GUI's records survive KiCad's
# project save), and the next step's gate compares its own trade with them.

#: The records key: a list of the last LAP_HISTORY gated trades, oldest first,
#: each {'lost', 'gained', 'verdict', 'attackers'} -- `attackers` maps a lost
#: net to the nets the run ripped it for, in order. The newest ACCEPTED trade
#: is always one of them (`trim_lap_history`).
LAP_KEY = 'route_laps'
LAP_HISTORY = 4

# Process-local, like protected_nets' notes: the gate notes the new history,
# the step boundary that knows the output's records persists it.
_lap_note: List[Optional[list]] = [None]


def lap_entry(cmp: Dict, verdict: str, attackers=None) -> Optional[Dict]:
    """This step's record, or None when it traded nothing (no net lost or
    gained): a step that changed no net's state leaves the earlier trade the
    one the board carries."""
    if not cmp.get('lost') and not cmp.get('gained'):
        return None
    att = attackers or {}
    return {'lost': sorted(cmp['lost']), 'gained': sorted(cmp['gained']),
            'verdict': verdict,
            'attackers': {n: list(att[n]) for n in sorted(cmp['lost'])
                          if att.get(n)}}


def lap_history(ns) -> List[Dict]:
    """The recorded trades in a records namespace, oldest first ([] when
    none or malformed)."""
    h = (ns or {}).get(LAP_KEY)
    if not isinstance(h, list):
        return []
    return [e for e in h if isinstance(e, dict)
            and isinstance(e.get('lost'), list)
            and isinstance(e.get('gained'), list)]


def trim_lap_history(history: List[Dict]) -> List[Dict]:
    """The LAP_HISTORY records a step leaves: the last ones, and always the
    newest ACCEPTED one -- the step that made the board every retry after it
    ran on, which `rip_cycle` compares with. Rejected retries leave the board
    as it was, so they push each other out of the record, never that step."""
    h = list(history or [])
    kept = h[-LAP_HISTORY:]
    if any(e.get('verdict') == 'accept' for e in kept):
        return kept
    acc = next((e for e in reversed(h) if e.get('verdict') == 'accept'), None)
    return [acc] + h[-(LAP_HISTORY - 1):] if acc else kept


def rip_cycle(history: List[Dict], cmp: Dict, attackers=None
              ) -> Optional[Dict]:
    """A RIP CYCLE: this step's trade against the trade that made its input
    board -- the newest ACCEPTED record (a rejected step's board was
    discarded, so its trade is not on the board).

    - `undone`: nets this step broke that that step connected;
    - `redone`: nets this step connected that that step broke -- a cycle
      only when this step broke something to do it (otherwise a repair);
    - `repeats_rejected`: an identical trade (same lost, same gained) was
      already REJECTED since that step: the retry is running it again.

    Returns None when none holds, else {'undone', 'redone', 'contested'
    (every net of this step's trade, `undone` and `redone` included),
    'previous' (that step's lost / gained / verdict), 'repeats_rejected',
    'attackers' ({lost net: [nets it was ripped for]}, both steps')}."""
    lost, gained = set(cmp.get('lost') or ()), set(cmp.get('gained') or ())
    if not lost and not gained:
        return None
    acc = None
    rejected_since = []
    for e in reversed(history or []):
        if e.get('verdict') == 'accept':
            acc = e
            break
        rejected_since.append(e)
    undone = sorted(lost & set(acc['gained'])) if acc else []
    redone = sorted(gained & set(acc['lost'])) if (acc and lost) else []
    repeats = any(set(e['lost']) == lost and set(e['gained']) == gained
                  for e in rejected_since)
    if not undone and not redone and not repeats:
        return None
    contested = set(lost) | gained
    att: Dict[str, List[str]] = {}

    def _add(n, names):
        for x in names or ():
            if x not in att.setdefault(n, []):
                att[n].append(x)
    if undone or redone:
        for n, a in (acc.get('attackers') or {}).items():
            if n in contested:
                _add(n, a)
    for n in sorted(lost):
        _add(n, (attackers or {}).get(n))
    att = {n: a for n, a in att.items() if a}
    return {'undone': undone, 'redone': redone,
            'contested': sorted(contested),
            'previous': ({'lost': list(acc['lost']),
                          'gained': list(acc['gained']),
                          'verdict': acc['verdict']} if acc else None),
            'repeats_rejected': repeats,
            'attackers': att}


def format_rip_cycle(cyc: Dict) -> str:
    """The one console line (and its advice) for a rip_cycle()."""
    parts = []
    if cyc['undone']:
        parts.append(f"this run broke {', '.join(cyc['undone'])}, which the "
                     f"route step that made its input board connected")
    if cyc['redone']:
        parts.append(f"this run connected {', '.join(cyc['redone'])}, which "
                     f"the route step that made its input board broke, by "
                     f"breaking others")
    if cyc['repeats_rejected']:
        parts.append("an earlier step tried this exact trade and was "
                     "REJECTED")
    att = cyc.get('attackers') or {}
    line = ("RIP CYCLE: " + "; ".join(parts)
            + f". Contested set: {', '.join(cyc['contested'])}")
    if att:
        line += " (ripped for: " + "; ".join(
            f"{n} by {', '.join(a)}" for n, a in sorted(att.items())) + ")"
    return (line + ". These nets compete for the same room: a retry of one "
            "at a time trades them back and forth. Route the contested set "
            "together in one step's --nets, with a changed approach (finer "
            "grid, thinner track, other layers), rather than repeating this "
            "retry.")


def note_lap_history(history: Optional[list]) -> None:
    """The gate's new history for this step, for the step boundary to
    persist (None: nothing to record)."""
    _lap_note[0] = history


def consume_lap_history() -> Optional[list]:
    h = _lap_note[0]
    _lap_note[0] = None
    return h


def format_report(cmp: Dict, verdict: str, action: str) -> str:
    """The human line(s). Names the nets -- a count alone is not actionable,
    and the whole point of the gate is that the operator can see WHICH
    already-routed copper a rip took out."""
    lines = []
    # The head line NAMES what it judged on, each list at its OWN
    # clause (#1032). `broke 1 ... REJECTED` hid that the one net was GND; a
    # pad-count-only rejection (the net was already broken before the run,
    # so it is not `lost`) named nothing; and one bracket after "connected"
    # read as if a net that got WORSE had been connected.
    worsened = cmp.get('worsened') or []
    lost = list(cmp['lost'])
    # `worsened` is disjoint from `lost` (compare_connectivity): pad count
    # rose on a net that was already open. The filter only guards a caller
    # that built the dict by hand.
    wors = [(n, b, a) for n, b, a in worsened if n not in lost]

    def _capped(items, cap=6):
        shown = ', '.join(items[:cap])
        if len(items) > cap:
            shown += f", +{len(items) - cap} more"
        return f" [{shown}]" if items else ""

    frag = list(cmp.get('fragmented') or [])
    head = ("IMPROVEMENT GATE: this run broke "
            f"{len(lost)} previously-connected net(s){_capped(lost)}, "
            f"worsened {len(wors)}"
            f"{_capped([f'{n} {b}->{a}' for n, b, a in wors])}, "
            + (f"cut {len(frag)} open net(s) into more pieces"
               f"{_capped([f'{n} {b}->{a}' for n, b, a in frag])}, "
               if frag else "")
            + f"connected {len(cmp['gained'])}")
    lines.append(head + f" -- {verdict.upper()}ED")
    if cmp['lost']:
        lines.append(f"  broken by this run: {', '.join(cmp['lost'])}")
    if worsened:
        lines.append("  more disconnected pads: " + ', '.join(
            f"{n} {b}->{a}" for n, b, a in worsened))
    if frag:
        lines.append("  more pieces (still open): " + ', '.join(
            f"{n} {b}->{a}" for n, b, a in frag))
    if cmp['gained']:
        lines.append(f"  connected by this run: {', '.join(cmp['gained'])}")
    lines.append(f"  disconnected pads: {cmp['disconnected_pads_before']} "
                 f"-> {cmp['disconnected_pads_after']} "
                 f"over {cmp['nets_compared']} multi-pad net(s)")
    if cmp.get('joins_compared'):
        lines.append(f"  joins needed: {cmp['joins_needed_before']} -> "
                     f"{cmp['joins_needed_after']}")
    if pour_trade(cmp):
        lines.append(f"  a draw that breaks pour net(s) "
                     f"{', '.join(cmp['lost_zone'])} to connect signal(s): "
                     f"the board whose pours are whole wins the tie")
    excl = cmp.get('excluded_plane_nets') or []
    if excl:
        # #1114: the plane net is outside --nets, so the finalize that would
        # have repaired its pour before this grade skipped it BY PLAN.
        lines.append(
            f"  zone net(s) outside this run's --nets, so NOT repaired by the "
            f"in-run finalize: {', '.join(excl)}"
            + (" -- the verdict rests on them ALONE"
               if cmp.get('rejected_on_excluded_plane_nets_alone') else ""))
    lines.append(f"  {action}")
    return "\n".join(lines)
