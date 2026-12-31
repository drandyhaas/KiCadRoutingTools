"""Tracks and vias lying ON another net's pad (#1680): measure, repair, report.

A part the clearance step could not move off fanout copper keeps a foreign
via or track in contact with its pad: a short, which KiCad grades
`shorting_items`. Nothing else in a route step removes it, because the copper
is the input's and a net that reads connected never routes. So:

* ``pad_contacts`` is the one measure, check_drc's own pad arms at zero
  clearance, so a row here is an item check_drc marks ``short``.
* ``rip_pad_contacts`` runs before a route step's already-connected filter. It
  takes the offending via or track out of the board together with the stub
  that leads to it, so its net is open and routes clear of the pad like any
  other net (the router prices the pad as an obstacle). Only copper of a net
  the step was asked to route: nothing else would reconnect it. Locked and
  sense-held copper and protected nets stay, under the rules every other rip
  obeys (#521, #1279), and an open net is preferred to a short: the net is not
  given its copper back if the reroute fails, and the run's own tally names it.
* ``shipped_report`` is the audit of the board the run ships, printed and
  carried in ``JSON_SUMMARY_MIN`` and ``--json-out``: ``pad_contacts``, a short
  whose net was outside the step or that is protected, and ``pad_grazes``, copper
  inside the clearance of another net's pad, measured at the floor the run
  writes back (so a pair a net class raises above it is check_drc's to name). A
  part the clearance step could not clear is thereby said at the end of the run
  as well as in that step's log (#1681). Report-only.
"""
from __future__ import annotations

import math
from typing import Dict, List, Set

from kicad_parser import is_immutable_copper


def _row(pcb, pad, kind, item, net_id, at, overlap, clearance, layer=None):
    return {
        'item': item,
        'short': overlap - clearance > 1e-6,
        'pad': f'{pad.component_ref}.{pad.pad_number}',
        'pad_net': pad.net_name or '',
        'net': pcb.nets[net_id].name if net_id in pcb.nets else f'net_{net_id}',
        'net_id': net_id,
        'kind': kind,
        'at': [round(at[0], 4), round(at[1], 4)],
        'overlap_mm': round(overlap, 4),
        **({'clearance_mm': clearance} if clearance else {}),
        **({'layer': layer} if layer else {}),
    }


#: Float slack on the contact skip: a pad is skipped only when its disc lies
#: this much beyond the contact distance, so rounding never skips a contact.
_SKIP_SLACK_MM = 1e-6


def _pad_disc(pad):
    """`(x, y, r)`: a disc about the pad's centre that holds all its copper,
    as the pad checks measure it (`point_to_pad_distance`): the custom
    polygons when it has them, else the circumscribed circle of its rect,
    which also holds the rotated and the rounded shapes."""
    cx, cy = pad.global_x, pad.global_y
    polys = getattr(pad, 'polygons', None)
    if polys:
        r = max((math.hypot(x - cx, y - cy) for poly in polys for x, y in poly),
                default=0.0)
    else:
        r = math.hypot(pad.size_x, pad.size_y) / 2.0
    return cx, cy, r


def _point_segment_distance(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    ll = dx * dx + dy * dy
    if ll <= 0.0:
        return math.hypot(px - x1, py - y1)
    t = ((px - x1) * dx + (py - y1) * dy) / ll
    t = 0.0 if t < 0.0 else 1.0 if t > 1.0 else t
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def pad_contacts(pcb, segments=None, vias=None, clearance=0.0, area=None) -> List[dict]:
    """Every via and track in contact with the copper of a pad of another net,
    sorted by pad; `item` is the copper object. `segments` / `vias` measure a
    copper list other than the board's own (the GUI's write model). A net tie's
    partner pad is exempt, as check_drc and KiCad exempt it, and for a track the
    pad one of its own net lies on as the board is given (PCBData.overlaid_pads;
    `forced_contacts` names those). With a `clearance`
    a row also covers copper inside it (`short` false), at the 10% margin
    check_drc takes to filter grid quantization, and `overlap_mm` is measured
    from it. `area` (#1843, `config.area_clearance`) holds copper a rule
    area binds to the area's clearance."""
    margin = 0.1 if clearance else 0.0
    base_clearance = clearance
    from check_drc import (_pad_has_no_copper, check_pad_segment_overlap,
                           check_pad_via_overlap, copper_width)
    segments = pcb.segments if segments is None else segments
    vias = pcb.vias if vias is None else vias
    layers = list(getattr(pcb.board_info, 'copper_layers', None) or [])
    # A pad with no net shorts no two nets (KiCad grades that contact as a
    # clearance item): a board may stitch a shield tab that way on purpose.
    pads = [p for fp in pcb.footprints.values() for p in fp.pads
            if p.net_id and not _pad_has_no_copper(p)]
    if not pads:
        return []
    reach = max(math.hypot(p.size_x, p.size_y) / 2.0 for p in pads)
    cell = max(2.0 * reach, 1.0)
    grid: Dict[tuple, list] = {}
    for p in pads:
        grid.setdefault((int(p.global_x // cell), int(p.global_y // cell)),
                        []).append(p)

    # Each pad's copper lies inside a disc about its centre: the circumscribed
    # circle of its (rotated, rounded) rect, or of its custom polygons. A pad
    # whose disc is farther from the copper than the contact distance cannot
    # be in contact, so its exact check is skipped. The grid's cell is sized
    # by the board's LARGEST pad, and one big pad (a shield, a thermal slug)
    # makes every cell hold hundreds of pads the exact checks then reject.
    # The skip is conservative and leaves the candidate order alone, so the
    # rows are the same, in the same order.
    disc = {id(p): _pad_disc(p) for p in pads}

    def near(x0, y0, x1, y1, r):
        for cx in range(int((x0 - r) // cell) - 1, int((x1 + r) // cell) + 2):
            for cy in range(int((y0 - r) // cell) - 1, int((y1 + r) // cell) + 2):
                yield from grid.get((cx, cy), ())

    rows = []
    for v in vias:
        if not v.net_id:
            continue    # an orphan barrel: no net for a contact to short
        exempt = pcb.net_tie_exempt_pad_ids(v.net_id)
        clearance = (area.via_clearance(v, base_clearance)
                     if area is not None and base_clearance else base_clearance)
        reach = v.size / 2.0 + clearance
        for p in near(v.x, v.y, v.x, v.y, v.size / 2.0 + clearance):
            if p.net_id == v.net_id or id(p) in exempt:
                continue
            px, py, pr = disc[id(p)]
            if math.hypot(v.x - px, v.y - py) - pr > reach + _SKIP_SLACK_MM:
                continue
            hit, overlap = check_pad_via_overlap(p, v, clearance, layers, margin)
            if hit:
                rows.append(_row(pcb, p, 'via', v, v.net_id, (v.x, v.y), overlap,
                                 clearance))
    for s in segments:
        if not s.net_id or getattr(s, 'graphic', False):
            continue
        exempt = pcb.net_tie_exempt_pad_ids(s.net_id) | pcb.overlaid_pads(s.net_id).keys()
        clearance = (area.segment_clearance(s, base_clearance)
                     if area is not None and base_clearance else base_clearance)
        reach = copper_width(s) / 2.0 + clearance
        for p in near(min(s.start_x, s.end_x), min(s.start_y, s.end_y),
                      max(s.start_x, s.end_x), max(s.start_y, s.end_y),
                      s.width / 2.0 + clearance):
            if p.net_id == s.net_id or id(p) in exempt:
                continue
            px, py, pr = disc[id(p)]
            if (_point_segment_distance(px, py, s.start_x, s.start_y,
                                        s.end_x, s.end_y) - pr
                    > reach + _SKIP_SLACK_MM):
                continue
            hit, overlap, pt = check_pad_segment_overlap(p, s, clearance, layers,
                                                         margin)
            if hit:
                rows.append(_row(pcb, p, 'track', s, s.net_id,
                                 pt or (s.start_x, s.start_y), overlap, clearance,
                                 s.layer))
    rows.sort(key=lambda r: (r['pad'], r['net'], r['kind'], r['at']))
    return rows


def _is_node(pcb, net_id, x, y, tracks_here, gone_vias):
    """A run of track stops here: at a pad or a surviving via of its net, or
    at a junction."""
    if tracks_here > 2:
        return True
    for v in pcb.vias:
        if (v.net_id == net_id and id(v) not in gone_vias
                and math.hypot(v.x - x, v.y - y) < v.size / 2.0):
            return True
    from check_drc import point_to_pad_distance
    return any(point_to_pad_distance(x, y, p) <= 1e-3
               for p in pcb.pads_by_net.get(net_id, ()))


def _end(x, y):
    return round(x, 3), round(y, 3)


def _stub(pcb, seed, tracks, gone_vias):
    """The tracks of the run from `seed` out to the first node at either end:
    what the via or track on a pad leaves dangling once it goes. An arc is one
    track (Segment.arc): with one chord of it goes the whole of it."""
    run, stack = {id(seed): seed}, [seed]
    while stack:
        s = stack.pop()
        for t in tracks if getattr(s, 'arc', 0) else ():
            if t.arc == s.arc and id(t) not in run:
                run[id(t)] = t
                stack.append(t)
        for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            here = [t for t in tracks if t.layer == s.layer and id(t) != id(s)
                    and _end(x, y) in (_end(t.start_x, t.start_y),
                                       _end(t.end_x, t.end_y))]
            if _is_node(pcb, s.net_id, x, y, len(here) + 1, gone_vias):
                continue
            for t in here:
                if id(t) not in run:
                    run[id(t)] = t
                    stack.append(t)
    return list(run.values())


def rip_pad_contacts(pcb, scope_ids: Set[int], input_file=None,
                     overrides=None, taken=None) -> List[dict]:
    """Take out of `pcb` the copper in contact with a foreign pad, for the nets
    in `scope_ids`, with the stubs that led to it. Returns one record per
    contact it parted, with what it removed; `taken`, a pair of lists, receives
    the tracks and vias themselves: the input copper's custody is the caller's,
    who strips it from the written file and lists it for the plugin, whether or
    not the run then finds anything to route."""
    rows = pad_contacts(pcb)
    if not rows:
        return []
    from protected_nets import filter_rippable_names, protection_map
    prot = protection_map(pcb, input_file)
    names = sorted({r['net'] for r in rows if r['net_id'] in scope_ids})
    known = {net.name for net in pcb.nets.values()}
    keep = set(filter_rippable_names(names, prot,
                                     override_patterns=list(overrides or ()),
                                     context='pad contact',
                                     known_names=known)) if prot else set(names)
    parted = []
    removed_v, removed_s = set(), set()
    for r in rows:
        if r['net_id'] not in scope_ids or r['net'] not in keep:
            continue
        nid, item = r['net_id'], r['item']
        if (is_immutable_copper(item)
                or id(item) in (removed_v if r['kind'] == 'via' else removed_s)):
            continue
        by_net = [s for s in pcb.segments
                  if s.net_id == nid and id(s) not in removed_s
                  and not getattr(s, 'graphic', False)]
        if r['kind'] == 'via':
            # What ends in the barrel is what the via served.
            seeds = [s for s in by_net
                     if min(math.hypot(s.start_x - item.x, s.start_y - item.y),
                            math.hypot(s.end_x - item.x, s.end_y - item.y))
                     < item.size / 2.0]
            vias = [item]
        else:
            seeds, vias = [item], []
        gone = removed_v | {id(v) for v in vias}
        stubs = {}
        for s in seeds:
            for t in _stub(pcb, s, by_net, gone):
                stubs[id(t)] = t
        if any(is_immutable_copper(t) for t in stubs.values()):
            continue
        removed_v = gone
        removed_s.update(stubs)
        parted.append({k: r[k] for k in ('pad', 'pad_net', 'net', 'kind', 'at')}
                      | {'removed_vias': len(vias),
                         'removed_tracks': len(stubs)})
    if parted:
        if taken is not None:
            taken[0].extend(s for s in pcb.segments if id(s) in removed_s)
            taken[1].extend(v for v in pcb.vias if id(v) in removed_v)
        pcb.vias = [v for v in pcb.vias if id(v) not in removed_v]
        pcb.segments = [s for s in pcb.segments if id(s) not in removed_s]
        from pcb_modification import bump_copper_epoch
        bump_copper_epoch(pcb)
    return parted


def net_protection(pcb, input_file=None) -> Dict[str, str]:
    """#1766: {net name: why a route step will not rip that net's copper}.

    Protection is PER NET (protection_map marks a whole net 'locked' when any
    of its copper is), so this is what decides whether a step that names the
    net in --nets can take its contact off the pad -- not whether the one
    shorting item is itself locked. What this run's pad-contact rip refused
    (PROTECTED_SKIPPED['pad contact']) wins over the board's own map."""
    from protected_nets import PROTECTED_SKIPPED, protection_map
    try:
        prot = dict(protection_map(pcb, input_file) or {})
    except Exception:                                           # noqa: BLE001
        prot = {}
    prot.update(PROTECTED_SKIPPED.get('pad contact') or {})
    return prot


def protection_remedy(reason: str) -> str:
    """#1766: what lifts a protection reason, in the words protected_nets'
    own refusal line uses. Locked and `sense:`-held copper have NO flag."""
    from protected_nets import is_sense_reason
    if reason == 'locked':
        return ("KiCad-locked copper: no flag lifts it; unlock it in the "
                "board, or report the short as the board's own copper")
    if is_sense_reason(reason):
        return (f"held by the `{reason}` group (#1279): no flag lifts it; "
                f"ungroup or rename the group in the board, or report the "
                f"short as the board's own copper")
    return (f"protected ({reason}): name the net exactly (no glob) in "
            f"--nets to lift it")


def format_rows(rows: List[dict], limit: int = 8) -> List[str]:
    """One console line per contact, capped with an explicit remainder."""
    def line(r):
        where = f"{r['kind']} at ({r['at'][0]:.2f}, {r['at'][1]:.2f})"
        prot = (f" [net {r['net']}: {r['net_protected']}]"
                if r.get('net_protected') else '')
        if r.get('short', True):
            return (f"{r['pad']} ({r['pad_net']}) on a {r['net']} {where}, "
                    f"overlap {r['overlap_mm'] - r.get('clearance_mm', 0.0):.3f} mm"
                    f"{prot}")
        return (f"{r['pad']} ({r['pad_net']}) {r['overlap_mm']:.3f} mm inside "
                f"the {r['clearance_mm']:g} mm clearance of a {r['net']} {where}"
                f"{prot}")
    out = [line(r) for r in rows[:limit]]
    if len(rows) > limit:
        out.append(f"... and {len(rows) - limit} more")
    return out


def shipped_report(pcb, segments=None, vias=None, clearance=0.0, area=None) -> List[dict]:
    """`pad_contacts` as JSON-ready rows. A row whose copper's NET a route
    step will not rip carries `net_protected`, the reason (`locked`, a
    `sense:` group, or a .kicad_pro protection), #1766."""
    rows = pad_contacts(pcb, segments, vias, clearance, area)
    prot = net_protection(pcb) if rows else {}
    return [{k: v for k, v in r.items() if k not in ('net_id', 'item')}
            | ({'net_protected': prot[r['net']]} if r['net'] in prot else {})
            for r in rows]


def audit_shipped(pcb, segments=None, vias=None, clearance=0.0, area=None):
    """The end of a route run's audit: says what it found and returns (shorts,
    grazes), each [] when clean. An audit that cannot run says so and returns
    ([], []), since it only reports."""
    try:
        rows = shipped_report(pcb, segments, vias, clearance, area)
    except Exception as exc:                                    # noqa: BLE001
        print(f"  WARNING: pad-contact audit skipped "
              f"({type(exc).__name__}: {exc})")
        return [], []
    shorts = [r for r in rows if r['short']]
    grazes = [r for r in rows if not r['short']]
    from terminal_colors import RED, RESET
    for found, head in ((shorts, "SHORTED on the board this run ships: {n} "
                                 "via(s)/track(s) on another net's pad:"),
                        (grazes, "NOT CLEAR on the board this run ships: {n} "
                                 "via(s)/track(s) inside the clearance of "
                                 "another net's pad:")):
        if found:
            print(f"\n{RED}  {head.format(n=len(found))}{RESET}")
            for line in format_rows(found):
                print(f"  {RED}{line}{RESET}")
    # #1766: one remedy per protection reason, so the next step is chosen
    # before a route step is spent naming a net no flag can release.
    whys = sorted({r['net_protected'] for r in shorts + grazes
                   if r.get('net_protected')})
    for why in whys:
        nets = sorted({r['net'] for r in shorts + grazes
                       if r.get('net_protected') == why})
        print(f"  {', '.join(nets[:4])}{' ...' if len(nets) > 4 else ''}: "
              f"{protection_remedy(why)}")
    return shorts, grazes


def forced_contacts(pcb, segments=None, vias=None) -> List[dict]:
    """The contacts the board makes with part copper its footprint forces (check_drc.forced_pad_windows): a pad its
    own part's copper covers while touching another of the part's nets -- a printed antenna's feed pad under its
    polygon -- reached by a track or a via of the pad's net. KiCad reports each (`shorting_items`, or `clearance` at
    actual 0); no copper reaches such a pad without it, and check_drc accepts it as a counted `forced-contact` row.
    [{'pad', 'net'}], one per pad. `segments`/`vias`: the copper to read, else the board's.

    And those of a track with another part's pad that one of its own net lies on as the board is given
    (PCBData.overlaid_pads): [{'pad', 'net', 'own_pad'}], accepted and counted the same way.

    And those with a pad in whose middle a hole of its part asks more room round itself than the pad is wide
    (Pad.ring_in_pad): [{'pad', 'net', 'ring'}], mm."""
    from check_drc import check_pad_segment_overlap, forced_pad_windows
    segs = pcb.segments if segments is None else segments
    out, layers = [], pcb.board_info.copper_layers
    for net_id, net in pcb.nets.items():
        for ours, theirs in pcb.overlaid_pads(net_id).values():
            if any(t.net_id == net_id and not getattr(t, 'graphic', False)
                   and check_pad_segment_overlap(theirs, t, 0.0, layers, 0.0)[0] for t in segs):
                out.append({'pad': f'{theirs.component_ref}.{theirs.pad_number}', 'net': net.name,
                            'own_pad': f'{ours[0].component_ref}.{ours[0].pad_number}'})
    from geometry_utils import point_to_segment_distance
    from check_drc import point_to_pad_distance
    for fp in pcb.footprints.values():
        for h in (p for p in fp.pads if getattr(p, 'ring_in_pad', 0.0)):
            at, far = (h.global_x, h.global_y), h.drill / 2 + h.ring_in_pad
            for q in fp.pads:
                if q is h or not q.net_id or point_to_pad_distance(*at, q) > 0.0:
                    continue
                if any(t.net_id == q.net_id and not getattr(t, 'graphic', False)
                       and point_to_segment_distance(*at, t.start_x, t.start_y, t.end_x, t.end_y) - t.width / 2 < far - 1e-6
                       for t in segs) or any(v.net_id == q.net_id and math.dist(at, (v.x, v.y)) - v.size / 2 < far - 1e-6
                                             for v in (pcb.vias if vias is None else vias)):
                    n = pcb.nets.get(q.net_id)
                    out.append({'pad': f'{q.component_ref}.{q.pad_number}', 'net': n.name if n else f'net_{q.net_id}',
                                'ring': h.ring_in_pad})
    wins = [w for ws in forced_pad_windows(pcb).values() for w in ws]
    if not wins:
        return out
    from shapely.geometry import LineString, Point
    vs = pcb.vias if vias is None else vias
    for w in wins:
        hit = any(not getattr(t, 'graphic', False) and t.net_id == w.net_id
                  and LineString([(t.start_x, t.start_y), (t.end_x, t.end_y)]).buffer(
                      max(t.width, 1e-6) / 2.0).intersects(w.poly) for t in segs) \
            or any(v.net_id == w.net_id and Point(v.x, v.y).buffer(v.size / 2.0).intersects(w.poly) for v in vs)
        if hit:
            n = pcb.nets.get(w.net_id)
            out.append({'pad': f'{w.pad.component_ref}.{w.pad.pad_number}',
                        'net': n.name if n else f'net_{w.net_id}'})
    return out


def audit_forced(pcb, segments=None, vias=None) -> List[dict]:
    """The end of a route run's disclosure of `forced_contacts`: said, and returned ([] when none or when it cannot
    run, since it only reports)."""
    try:
        rows = forced_contacts(pcb, segments, vias)
    except Exception as exc:                                    # noqa: BLE001
        print(f"  WARNING: forced-contact disclosure skipped ({type(exc).__name__}: {exc})")
        return []
    laid = [r for r in rows if 'own_pad' in r]
    if laid:
        print(f"\n  TWO PARTS' PADS ON EACH OTHER on the board this run ships: {len(laid)} pad(s) crossed by a track "
              f"of the net whose own pad lies on them as the board is given -- "
              + ', '.join(f"{r['pad']} under {r['own_pad']} [{r['net']}]" for r in laid)
              + ". KiCad reports each (shorting_items, or clearance at actual 0), check_drc accepts and counts it "
                "(forced-contact)")
    rings = [r for r in rows if 'ring' in r]
    if rings:
        print(f"\n  A HOLE IN THE PAD on the board this run ships: {len(rings)} pad(s) in whose middle a hole of the part "
              f"asks more room round itself than the pad is wide -- "
              + ', '.join(f"{r['pad']} [{r['net']}], {r['ring']:g} mm" for r in rings)
              + ". No copper reaches such a pad without coming nearer to the hole; KiCad reports each (hole_clearance), "
                "check_drc accepts and counts it (forced-contact)")
    drawn = [r for r in rows if 'own_pad' not in r and 'ring' not in r]
    if drawn:
        print(f"\n  FORCED BY THE FOOTPRINT on the board this run ships: {len(drawn)} pad(s) reached through part "
              f"copper that covers them and touches another of the part's nets -- "
              + ', '.join(f"{r['pad']} [{r['net']}]" for r in drawn)
              + ". No copper reaches such a pad without touching it; KiCad reports each (shorting_items, or "
                "clearance at actual 0), check_drc accepts and counts it (forced-contact)")
    return rows
