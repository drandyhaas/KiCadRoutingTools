"""A pad's solder-mask opening, and how far other nets' copper keeps off the pad because of it.

The mask leaves a pad bare and a ring round it: the pad's mask expansion (its own, else its footprint's, else the board's).
Another net's track or via in that ring lies bare beside the pad, with nothing between the two that would stop solder: KiCad
reports it as solder_mask_bridge, an error, however well the copper keeps its clearance. A board whose openings reach
further than the clearance it is routed at (0.2 mm round every pad against a clearance of 0.127) got them by the hundred.

`Pad.mask_reach` (`set_reach`, which both parse paths call) is the ring's width plus the project's
solder_mask_to_copper_clearance, and `keep(pad, layer)` what it asks for on a copper layer: the outer layer the opening is
on, 0 everywhere else. It is a field of its own beside `Pad.local_clearance`: a clearance is a rule between any two items,
two pads among them, and replaces the class's; an opening is no such rule, and what keeps copper off a pad is the larger of
the two. Every step that lays copper reads it where it reads the pad's own clearance -- most of them through the config
(GridRouteConfig.pad_override_clearance and pad_pair_clearance_before_override).

NO NET STAYS OPEN FOR IT. The ring's room is kept free of every other net, so it is still there at the end: a gap no way was
found for is asked once more with the openings `lifted`, and the run names the nets that lie in one (`rows_of`, the count
check_drc's `mask-opening` makes of a board too).

On by default with the mask artwork (mask_artwork.py), and off with it: route.py --no-mask-keepouts.
"""
import contextlib
import math
from typing import Dict, List, Tuple

#: KiCad's own play when it compares a distance with a rule (mm)
EPS = 5e-4
_SIDES = {'F.Cu': ('F.Mask', '*.Mask', 'F&B.Mask'), 'B.Cu': ('B.Mask', '*.Mask', 'F&B.Mask')}


def set_reach(footprints, board_info) -> None:
    """`Pad.mask_reach` of every pad: its resolved mask expansion and the project's mask-to-copper distance. 0 for a pad
    without copper, one no opening lies on, those of a footprint that allows such bridges (KiCad's check leaves its openings
    out), and for all of them in a run told not to keep out of the mask"""
    from paste_apertures import pad_has_copper, resolve_mask_margin
    to_copper = float(getattr(board_info, 'mask_to_copper_clearance', 0.0) or 0.0)
    off = getattr(board_info, 'mask_keepouts', None) is False
    for fp in footprints.values():
        allows = off or 'allow_soldermask_bridges' in (getattr(fp, 'attrs', None) or ())
        for pad in fp.pads:
            opens = not allows and pad_has_copper(pad) and any(n.endswith('.Mask') for n in pad.layers or ())
            pad.mask_reach = max(0.0, resolve_mask_margin(pad, fp, board_info) + to_copper) if opens else 0.0


def keep(pad, layer=None) -> float:
    """How far (mm) other nets' copper on `layer` keeps from the copper of `pad` because of its mask opening. No layer:
    the larger side's, for a via that reaches both"""
    reach = getattr(pad, 'mask_reach', 0.0) or 0.0
    if reach <= 0.0 or layer is None:
        return reach
    return reach if any(n in pad.layers for n in _SIDES.get(layer, ())) else 0.0


def pad_asks(pad, layer=None) -> float:
    """What the pad itself asks of other nets' copper on `layer` (none named: of a via, or of copper on any side): its own
    clearance or its opening, the larger. For a step that holds a pad at max(the pair's clearance, this)"""
    return max(getattr(pad, 'local_clearance', 0.0) or 0.0, keep(pad, layer))


def bind(pcb_data, config) -> bool:
    """Has the board a pad whose opening asks for more than the least clearance a gap is asked at?"""
    from plane_pad_tap import fab_floor_clearance_track
    least = min(config.clearance, fab_floor_clearance_track(pcb_data)[0]) + 1e-6
    return any((getattr(p, 'mask_reach', 0.0) or 0.0) > least for ps in pcb_data.pads_by_net.values() for p in ps)


@contextlib.contextmanager
def lifted(pcb_data):
    """The board's pads without their openings for the block: for the last question a gap is asked. What was read off the
    pads is read anew, and so are the rescue's maps (net_rescue._pristine_rescue_map: none of them knows of the openings in it,
    and one made with them would answer for a map without); a window cut inside the block shares the pads and keeps stores of
    its own (plane_pad_tap.make_local_window)"""
    had = [(p, p.mask_reach) for ps in pcb_data.pads_by_net.values() for p in ps if getattr(p, 'mask_reach', 0.0)]
    kept = {k: pcb_data.__dict__.pop(k, None) for k in ('_foreign_pad_arr_cache', '_rescue_map_cache')}
    for p, _r in had:
        p.mask_reach = 0.0
    try:
        yield
    finally:
        for p, r in had:
            p.mask_reach = r
        pcb_data.__dict__.update(kept)


def pad_rows(pcb_data, layer):
    """`keep` of each row of single_ended_routing._foreign_pad_arrays(pcb_data, layer), in its order; None where no pad
    asks for anything there. Asked right after those rows, and kept in their own store, which knows when the pads change"""
    store = getattr(pcb_data, '_foreign_pad_arr_cache', None)
    if layer not in _SIDES or not store:
        return None
    rows, key = store[1], ('mask opening', layer)
    if key not in rows:
        import numpy as np
        from net_queries import expand_pad_layers
        got = np.array([keep(p, layer) for ps in pcb_data.pads_by_net.values() for p in ps
                        if layer in expand_pad_layers(p.layers, [layer]) and not getattr(p, 'polygons', None)], dtype=float)
        rows[key] = got if got.any() else None
    return rows[key]


_CELL = 2.0


def rows_of(pcb_data, segments, vias) -> List[dict]:
    """The tracks and vias of `segments` / `vias` that lie in the mask opening of another net's pad: {'pad', 'net_id' (the
    copper's), 'kind' 'track' | 'via', 'item', 'layer', 'gap' (mm of room between the two coppers), 'need'}"""
    from check_drc import point_to_pad_distance, segment_to_pad_copper_distance
    from geometry_utils import via_on_layer
    grid: Dict[Tuple, list] = {}
    for s in segments:
        if s.layer in _SIDES and not getattr(s, 'graphic', False):
            n = int(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / _CELL) + 1
            for at in {(int((s.start_x + (s.end_x - s.start_x) * t / n) // _CELL),
                        int((s.start_y + (s.end_y - s.start_y) * t / n) // _CELL)) for t in range(n + 1)}:
                grid.setdefault((s.layer, *at), []).append(('track', s))
    for v in vias:
        for l in _SIDES:
            if via_on_layer(v, l):
                grid.setdefault((l, int(v.x // _CELL), int(v.y // _CELL)), []).append(('via', v))
    out: List[dict] = []
    ties: Dict[int, set] = {}
    for nid, pads in pcb_data.pads_by_net.items() if grid else ():
        for p in pads:
            for l in _SIDES:
                need = keep(p, l)
                if need <= 0.0:
                    continue
                r, seen = math.hypot(p.size_x, p.size_y) / 2 + need + 1.0, set()
                for i in range(int((p.global_x - r) // _CELL), int((p.global_x + r) // _CELL) + 1):
                    for j in range(int((p.global_y - r) // _CELL), int((p.global_y + r) // _CELL) + 1):
                        for kind, it in grid.get((l, i, j), ()):
                            if it.net_id == nid or id(it) in seen:
                                continue
                            seen.add(id(it))
                            gap = (segment_to_pad_copper_distance(it.start_x, it.start_y, it.end_x, it.end_y, p) - it.width / 2
                                   if kind == 'track' else point_to_pad_distance(it.x, it.y, p) - it.size / 2)
                            if gap >= need - EPS:
                                continue
                            if it.net_id not in ties:
                                ties[it.net_id] = set(pcb_data.net_tie_exempt_pad_ids(it.net_id) or ())
                            if id(p) not in ties[it.net_id]:
                                out.append(dict(pad=p, net_id=it.net_id, kind=kind, item=it, layer=l, gap=gap, need=need))
    return out


def entered(pcb_data, segments=None, vias=None) -> List[dict]:
    """`rows_of` told by net: {'net', 'pad' 'REF.NUMBER', 'layer', 'deep_mm' (how much of the ring the copper takes),
    'pieces'}, a row a net, pad and side, the deepest first. The copper given, else the board's"""
    got: Dict[Tuple, dict] = {}
    for r in rows_of(pcb_data, pcb_data.segments if segments is None else segments, pcb_data.vias if vias is None else vias):
        net = getattr(pcb_data.nets.get(r['net_id']), 'name', '') or f"net_{r['net_id']}"
        pad = f"{r['pad'].component_ref}.{r['pad'].pad_number}"
        row = got.setdefault((net, pad, r['layer']), dict(net=net, pad=pad, layer=r['layer'], deep_mm=0.0, pieces=0))
        row['deep_mm'] = max(row['deep_mm'], round(r['need'] - r['gap'], 3))
        row['pieces'] += 1
    return sorted(got.values(), key=lambda r: (-r['deep_mm'], r['net'], r['pad'], r['layer']))


def audit_shipped(pcb_data, had, segments=None, vias=None) -> List[dict]:
    """The end of a route run: the nets that lie in the mask opening of another net's pad on the board it ships and did not
    at its start (HAD: `entered` of the board it was given), said and returned. It only reports, so a failure is no more
    than said"""
    try:
        old = {(r['net'], r['pad'], r['layer']) for r in had or ()}
        rows = [r for r in entered(pcb_data, segments, vias) if (r['net'], r['pad'], r['layer']) not in old]
    except Exception as exc:                                    # noqa: BLE001
        print(f"  WARNING: mask-opening disclosure skipped ({type(exc).__name__}: {exc})")
        return []
    if rows:
        by = {}
        for r in rows:
            by.setdefault(r['net'], []).append(r)
        print(f"\n  In the mask opening of another net's pad (KiCad: solder_mask_bridge): {len(by)} net(s) -- " + '; '.join(
            f"{net} {rs[0]['deep_mm']:.3f} mm deep at {', '.join(r['pad'] for r in rs[:3])}{' ...' if len(rs) > 3 else ''}"
            for net, rs in list(by.items())[:12]) + (f'; {len(by) - 12} more' if len(by) > 12 else ''))
    return rows
