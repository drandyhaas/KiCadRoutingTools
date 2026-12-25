#!/usr/bin/env python3
"""Route RF nets (RF_* with class RF_<freq>) to the class geometry, then fence.

    python3 py_router/route_rf.py board.kicad_pcb routed.kicad_pcb

Identifies nets named RF_*, reads frequency from the RF_<freq> net class,
computes per-layer width and CPWG gap from the stackup (optional rf_rules.toml
beside the board; ``--material`` overlays a laminate Dk), routes those nets
first at that geometry, grades the RF rules, and on success locks the nets
and places ground return vias plus a via fence. A net that cannot meet the
rules is reported and left unrouted rather than compromised.
"""
from __future__ import annotations

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

import argparse
import json
import os
import sys
from typing import Optional

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import env_knobs  # noqa: F401
import routing_defaults as defaults
from rf_materials import (
    describe, known_names, require, stackup_material_conflict,
)
from rf_nets import (
    SETTINGS_DEFAULTS, collect_rf_nets, format_hz, geometry_for_rules,
    grade_rf_board, keep_away_specs, lambda_for_class, rf_clearance_mm,
    stamp_rf_ground_pads_solid,
)


def _gnd_net_id(pcb):
    for nid, n in pcb.nets.items():
        if n.name == 'GND':
            return nid
    for nid, n in pcb.nets.items():
        if n.name and n.name.upper() in ('GND', 'GNDA') or (
                n.name and n.name.upper().endswith('GND')):
            return nid
    return None


def _copper_pad_layers(pcb, net_ids) -> set:
    """Copper layers the pads of ``net_ids`` actually sit on."""
    copper = set(pcb.board_info.copper_layers or [])
    out = set()
    for nid in net_ids:
        for pad in pcb.pads_by_net.get(nid, []) or []:
            for layer in pad.layers or []:
                if layer in copper:
                    out.add(layer)
                elif layer in ('*.Cu', 'F&B.Cu'):
                    out.update(copper)
    return out


def _poured_copper_layers(pcb) -> set:
    """Copper layers that already carry a zone (filled or not)."""
    out = set()
    copper = set(pcb.board_info.copper_layers or [])
    for z in pcb.zones or []:
        layer = getattr(z, 'layer', None)
        if layer in copper:
            out.add(layer)
        for L in getattr(z, 'layers', None) or []:
            if L in copper:
                out.add(L)
    return out


def _rf_grid_step(pcb, nets, neck_floor_mm: float, grid_step: float) -> float:
    """Grid that can land a neck of ``neck_floor_mm`` on the RF pads.

    The pad-landing rule keeps the neck's cross-section inside the pad
    copper. A 0.29 mm QFN pad with a 0.20 mm neck has a 0.09 mm window, so
    the default 0.1 mm grid often has no landing cell and the search dies
    boxed in. Halve the step until that window is at least one grid step,
    not below 0.025 mm."""
    step = float(grid_step or 0.0) or 0.1
    floor = float(neck_floor_mm or 0.0)
    window = None
    ids = {getattr(n, 'net_id', None) for n in nets}
    for nid in ids:
        if nid is None:
            continue
        for pad in pcb.pads_by_net.get(nid, []) or []:
            short = min(float(pad.size_x or 0.0), float(pad.size_y or 0.0))
            left = short - floor
            if left > 1e-9:
                window = left if window is None else min(window, left)
    if window is None:
        return step
    while step > window + 1e-12 and step > 0.025 + 1e-12:
        step = round(step / 2.0, 6)
    return step


def _rf_neck_floor_mm(pcb, rf_width_mm: float) -> float:
    """Pad-entry neck floor for RF geometry width ``rf_width_mm``.

    Same ladder as power/impedance neck-down: full RF width on the trunk,
    narrower only where the escape needs it. Prefer the standard fab track
    floor when the RF width is above it; else the advanced floor; else the
    RF width itself (already at the fab floor — nothing narrower to try).
    """
    from fab_tiers import fab_floor_min, fab_floors

    n_cu = len(pcb.board_info.copper_layers or []) or 2
    std = float(fab_floors(n_cu).get('track_width') or 0.0)
    adv = float(fab_floor_min(n_cu).get('track_width') or 0.0)
    w = float(rf_width_mm or 0.0)
    if w > std + 1e-9 and std > 0:
        return std
    if w > adv + 1e-9 and adv > 0:
        return adv
    return w if w > 0 else float(defaults.TRACK_WIDTH)


def _rf_route_layers(pcb, nets, board_layers, line: str = 'cpwg'):
    """Layers to route this RF class on.

    Copper order is the board stack (first = top face, last = bottom face),
    not a hard-coded name list. Microstrip / CPWG use the outer faces;
    ``stripline`` uses the inner copper between those faces (and may keep a
    top-face hop when pads sit there so a via can reach the stripline).
    Layer switch is on when more than one layer is offered; via cost stays
    high so ``max_vias`` is still the grade.
    """
    layers = list(board_layers) or ['F.Cu', 'B.Cu']
    top = layers[0]
    bottom = layers[-1]
    pad_layers = _copper_pad_layers(pcb, [n.net_id for n in nets])
    line_l = (line or 'cpwg').strip().lower()
    if line_l == 'stripline':
        inners = layers[1:-1] if len(layers) > 2 else []
        if not inners:
            # Two-layer board: geometry remaps stripline to microstrip.
            surfaces = [top] if top == bottom else [top, bottom]
        else:
            hit = [L for L in inners if L in pad_layers] if pad_layers else []
            surfaces = list(hit or inners)
            # Outer pad on top can via down onto the stripline layer set.
            if pad_layers and top in pad_layers and top not in surfaces:
                surfaces = [top] + surfaces
        return surfaces, len(set(surfaces)) > 1

    surfaces = []
    wildcard = bool(pad_layers) and any(
        L in pad_layers for L in ('*.Cu', 'F&B.Cu'))
    if not pad_layers or top in pad_layers or wildcard:
        surfaces.append(top)
    if bottom != top and (
            not pad_layers or bottom in pad_layers or top in pad_layers
            or wildcard):
        surfaces.append(bottom)
    if not surfaces:
        surfaces = [top] if top == bottom else [top, bottom]
    return surfaces, len(set(surfaces)) > 1


def _rf_reason_is_topology(reason: str) -> bool:
    text = (reason or '').lower()
    return ('stub end' in text or 't-junction' in text
            or '90-degree' in text or 'acute corner' in text)


def _unique_net_pads(pcb, net_id):
    pads = []
    seen = set()
    for pad in pcb.pads_by_net.get(net_id, []) or []:
        key = (round(pad.global_x, 3), round(pad.global_y, 3))
        if key in seen:
            continue
        seen.add(key)
        pads.append(pad)
    return pads


def _mst_pad_edges(pads):
    import math
    n = len(pads)
    if n < 2:
        return []
    used = {0}
    edges = []
    while len(used) < n:
        best = None
        for i in used:
            for j in range(n):
                if j in used:
                    continue
                dist = math.hypot(pads[i].global_x - pads[j].global_x,
                                  pads[i].global_y - pads[j].global_y)
                if best is None or dist < best[0]:
                    best = (dist, i, j)
        edges.append((best[1], best[2]))
        used.add(best[2])
    return edges


def _pad_endpoint_rows(pad, route_layers, layer_idx, coord):
    copper = set(route_layers)
    lays = []
    for layer in pad.layers or []:
        if layer in copper:
            lays.append(layer)
        elif layer in ('*.Cu', 'F&B.Cu'):
            lays.extend(route_layers)
    if not lays:
        lays = [route_layers[0]]
    seen = []
    for layer in lays:
        if layer not in seen and layer in layer_idx:
            seen.append(layer)
    gx, gy = coord.to_grid(pad.global_x, pad.global_y)
    return [(gx, gy, layer_idx[layer], pad.global_x, pad.global_y)
            for layer in seen]


def _rewrite_net_copper(path, pcb, net_id, names, tracks, vias):
    from kicad_writer import (add_tracks_and_vias_to_pcb,
                              remove_segments_from_content,
                              remove_vias_from_content)
    from pcb_modification import remove_net_from_pcb_data
    segs, old_vias = remove_net_from_pcb_data(pcb, net_id)
    with open(path, encoding='utf-8') as fh:
        text = fh.read()
    text, _ = remove_segments_from_content(text, segs, net_id_to_name=names)
    text, _ = remove_vias_from_content(text, old_vias, net_id_to_name=names)
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text)
    if tracks or vias:
        add_tracks_and_vias_to_pcb(path, path, tracks, vias, net_id_to_name=names)


def _chain_route_rf_net(path, pcb, rf, geom, route_layers, grid_step,
                        clearance, via_size, via_drill, via_cost, names):
    """Route a multipoint RF net as pad-to-pad MST edges, not trunk taps."""
    from kicad_parser import parse_kicad_pcb
    from list_nets import net_clearance_map_by_id
    from obstacle_map import build_base_obstacle_map
    from routing_config import GridCoord, GridRouteConfig
    from single_ended_routing import route_net_with_obstacles

    pads = _unique_net_pads(pcb, rf.net_id)
    if len(pads) < 2:
        return False
    gmap = geom.get(rf.class_name) or {}
    surface = route_layers[0] if route_layers else 'F.Cu'
    geom_row = gmap.get(surface) or (next(iter(gmap.values())) if gmap else None)
    width = float(getattr(geom_row, 'width_mm', 0.0) or 0.3)
    layers = list(route_layers) or list(pcb.board_info.copper_layers)
    layer_idx = {layer: i for i, layer in enumerate(layers)}
    step = float(grid_step or 0.1)
    last_ok = False
    for attempt in (step, round(step / 2.0, 6) if step > 0.025 else step):
        cfg = GridRouteConfig(
            track_width=width,
            clearance=clearance,
            grid_step=attempt,
            via_size=via_size,
            via_drill=via_drill,
            via_cost=int(via_cost),
            layers=layers,
            same_net_pad_clearance=0.1,
            hole_to_hole_clearance=defaults.HOLE_TO_HOLE_CLEARANCE,
            board_edge_clearance=0.2,
        )
        coord = GridCoord(cfg.grid_step)
        nc = net_clearance_map_by_id(path, names)
        tracks = []
        vias = []
        pcb_work = parse_kicad_pcb(path)
        ok = True
        for i, j in _mst_pad_edges(pads):
            rows_a = _pad_endpoint_rows(pads[i], layers, layer_idx, coord)
            rows_b = _pad_endpoint_rows(pads[j], layers, layer_idx, coord)
            if not rows_a or not rows_b:
                ok = False
                break
            obs = build_base_obstacle_map(
                pcb_work, cfg, [rf.net_id], net_clearances=nc)
            result = route_net_with_obstacles(
                pcb_work, rf.net_id, cfg, obs,
                sources_override=rows_a, targets_override=rows_b)
            if (not result or result.get('failed')
                    or not (result.get('new_segments') or result.get('new_vias'))):
                ok = False
                break
            for seg in result.get('new_segments') or []:
                pcb_work.segments.append(seg)
                tracks.append({
                    'start': (seg.start_x, seg.start_y),
                    'end': (seg.end_x, seg.end_y),
                    'width': seg.width,
                    'layer': seg.layer,
                    'net_id': seg.net_id,
                })
            for via in result.get('new_vias') or []:
                pcb_work.vias.append(via)
                vias.append({
                    'x': via.x, 'y': via.y, 'size': via.size,
                    'drill': via.drill, 'layers': via.layers,
                    'net_id': via.net_id,
                })
        if ok and tracks:
            _rewrite_net_copper(path, pcb_work, rf.net_id, names, tracks, vias)
            last_ok = True
            break
        if attempt <= 0.025 + 1e-12:
            break
    return last_ok


def _mitre_rf_free_90s(path, pcb, rf, width):
    """Replace free-copper 90-degree RF corners with a 45-degree chamfer."""
    import math
    from collections import defaultdict
    from kicad_parser import Segment, is_immutable_copper, parse_kicad_pcb

    segs = [s for s in pcb.segments
            if s.net_id == rf.net_id and not getattr(s, 'graphic', False)]
    if len(segs) < 2:
        return False
    pads = []
    for pad in pcb.pads_by_net.get(rf.net_id, []) or []:
        pads.append((pad.global_x, pad.global_y,
                     max(pad.size_x, pad.size_y) / 2.0))
    vias = [v for v in pcb.vias if v.net_id == rf.net_id]

    def _pt(x, y, nd=3):
        return (round(x, nd), round(y, nd))

    def _at_terminal(x, y, slop=0.25):
        for px, py, radius in pads:
            if math.hypot(x - px, y - py) <= radius + slop:
                return True
        for via in vias:
            if math.hypot(x - via.x, y - via.y) <= via.size / 2.0 + slop:
                return True
        return False

    at = defaultdict(list)
    for i, seg in enumerate(segs):
        a = _pt(seg.start_x, seg.start_y)
        b = _pt(seg.end_x, seg.end_y)
        at[a].append((i, b, seg))
        at[b].append((i, a, seg))

    replace = {}
    extra = []
    changed = False
    w = float(width or 0.3)
    for pt, arms in at.items():
        if len(arms) != 2 or _at_terminal(pt[0], pt[1]):
            continue
        (i1, p1, s1), (i2, p2, s2) = arms
        if is_immutable_copper(s1) or is_immutable_copper(s2):
            continue
        if s1.layer != s2.layer:
            continue
        h1 = math.degrees(math.atan2(p1[1] - pt[1], p1[0] - pt[0])) % 360.0
        h2 = math.degrees(math.atan2(p2[1] - pt[1], p2[0] - pt[0])) % 360.0
        h_in = (h1 + 180.0) % 360.0
        turn = abs((h2 - h_in + 180.0) % 360.0 - 180.0)
        if not (82.0 <= turn <= 98.0):
            continue
        len1 = math.hypot(p1[0] - pt[0], p1[1] - pt[1])
        len2 = math.hypot(p2[0] - pt[0], p2[1] - pt[1])
        cut = min(max(3.0 * w, 0.4), 0.45 * len1, 0.45 * len2)
        if cut < 0.15:
            continue
        u1x = (p1[0] - pt[0]) / len1
        u1y = (p1[1] - pt[1]) / len1
        u2x = (p2[0] - pt[0]) / len2
        u2y = (p2[1] - pt[1]) / len2
        c1 = (pt[0] + cut * u1x, pt[1] + cut * u1y)
        c2 = (pt[0] + cut * u2x, pt[1] + cut * u2y)
        far1 = (s1.start_x, s1.start_y) if _pt(s1.end_x, s1.end_y) == pt else (s1.end_x, s1.end_y)
        far2 = (s2.start_x, s2.start_y) if _pt(s2.end_x, s2.end_y) == pt else (s2.end_x, s2.end_y)
        replace[i1] = Segment(
            start_x=far1[0], start_y=far1[1], end_x=c1[0], end_y=c1[1],
            width=s1.width, layer=s1.layer, net_id=s1.net_id)
        replace[i2] = Segment(
            start_x=c2[0], start_y=c2[1], end_x=far2[0], end_y=far2[1],
            width=s2.width, layer=s2.layer, net_id=s2.net_id)
        extra.append(Segment(
            start_x=c1[0], start_y=c1[1], end_x=c2[0], end_y=c2[1],
            width=max(s1.width, s2.width), layer=s1.layer, net_id=rf.net_id))
        changed = True
    if not changed:
        return False
    names = {nid: n.name for nid, n in pcb.nets.items()}
    tracks = []
    for i, seg in enumerate(segs):
        use = replace.get(i, seg)
        if math.hypot(use.end_x - use.start_x, use.end_y - use.start_y) < 1e-6:
            continue
        tracks.append({
            'start': (use.start_x, use.start_y),
            'end': (use.end_x, use.end_y),
            'width': use.width, 'layer': use.layer, 'net_id': use.net_id,
        })
    for seg in extra:
        tracks.append({
            'start': (seg.start_x, seg.start_y),
            'end': (seg.end_x, seg.end_y),
            'width': seg.width, 'layer': seg.layer, 'net_id': seg.net_id,
        })
    vias = [{
        'x': v.x, 'y': v.y, 'size': v.size, 'drill': v.drill,
        'layers': v.layers, 'net_id': v.net_id,
        'tenting_attrs': dict(getattr(v, 'tenting_attrs', {}) or {}),
        'inherit_when_unspecified': True,
    } for v in pcb.vias if v.net_id == rf.net_id]
    _rewrite_net_copper(path, pcb, rf.net_id, names, tracks, vias)
    parse_kicad_pcb(path)
    return True


def _repair_failing_rf_nets(path, pcb, census, geom_by_class, *,
                            grid_step, clearance, via_size, via_drill,
                            via_cost, thermal_bottom=False):
    """Re-route RF nets that fail stub, T-junction, or corner rules.

    Multipoint routing taps remaining pads onto the trunk. The RF grade
    treats a mid-segment landing as a stub or a free-copper T-junction.
    A pad-visiting chain lands every arm on a pad, which the grade allows.
    """
    from check_drc import run_drc
    from kicad_parser import is_immutable_copper, parse_kicad_pcb
    from rf_nets import grade_rf_net

    names = {nid: n.name for nid, n in pcb.nets.items()}
    board_layers = list(pcb.board_info.copper_layers or ['F.Cu', 'B.Cu'])
    repaired = []
    for rf in census.nets:
        geom = geom_by_class.get(rf.class_name) or {}
        reasons = grade_rf_net(pcb, rf, geom)
        if not reasons or not any(_rf_reason_is_topology(r) for r in reasons):
            continue
        copper = [s for s in pcb.segments
                  if s.net_id == rf.net_id and not getattr(s, 'graphic', False)]
        copper += [v for v in pcb.vias if v.net_id == rf.net_id]
        if any(is_immutable_copper(item) for item in copper):
            continue
        line = (rf.rules.line if rf.rules else 'cpwg') or 'cpwg'
        route_layers, _allow = _rf_route_layers(pcb, [rf], board_layers, line=line)
        if thermal_bottom:
            from thermal_bottom import drop_thermal_layer
            route_layers = drop_thermal_layer(pcb, route_layers) or [board_layers[0]]
        with open(path, encoding='utf-8') as fh:
            original = fh.read()
        print(f"RF: pad-chain repair for {rf.name}")
        # Strip first so the chain search does not treat the old tap as a target.
        empty_pcb = parse_kicad_pcb(path)
        _rewrite_net_copper(path, empty_pcb, rf.net_id, names, [], [])
        ok = _chain_route_rf_net(
            path, parse_kicad_pcb(path), rf, geom_by_class, route_layers,
            grid_step, clearance, via_size, via_drill, via_cost, names)
        pcb_try = parse_kicad_pcb(path)
        new_reasons = grade_rf_net(pcb_try, rf, geom) if ok else reasons
        if ok and new_reasons and any('90-degree' in r or 'acute corner' in r
                                      for r in new_reasons):
            g0 = geom.get(route_layers[0]) if route_layers else None
            width = float(getattr(g0, 'width_mm', 0.0) or 0.3)
            if _mitre_rf_free_90s(path, pcb_try, rf, width):
                pcb_try = parse_kicad_pcb(path)
                new_reasons = grade_rf_net(pcb_try, rf, geom)
        keep = False
        if ok and not new_reasons:
            viol = run_drc(path, clearance=clearance, quiet=True,
                           print_summary=False, clearance_margin=0.1)
            keep = not viol
            if viol:
                print(f"RF: pad-chain repair for {rf.name} left "
                      f"{len(viol)} DRC violation(s); keeping the previous copper")
        if keep:
            repaired.append(rf.name)
            pcb = pcb_try
        else:
            with open(path, 'w', encoding='utf-8') as fh:
                fh.write(original)
            pcb = parse_kicad_pcb(path)
            if new_reasons:
                print(f"RF: pad-chain repair for {rf.name} did not meet the rules")
    # Remaining free-copper 90s on nets that were not chain-repaired.
    pcb = parse_kicad_pcb(path)
    for rf in census.nets:
        geom = geom_by_class.get(rf.class_name) or {}
        reasons = grade_rf_net(pcb, rf, geom)
        if not reasons or not any('90-degree' in r for r in reasons):
            continue
        copper = [s for s in pcb.segments
                  if s.net_id == rf.net_id and not getattr(s, 'graphic', False)]
        if any(is_immutable_copper(item) for item in copper):
            continue
        with open(path, encoding='utf-8') as fh:
            original = fh.read()
        g0 = next(iter(geom.values())) if geom else None
        width = float(getattr(g0, 'width_mm', 0.0) or 0.3)
        if not _mitre_rf_free_90s(path, pcb, rf, width):
            continue
        pcb_try = parse_kicad_pcb(path)
        new_reasons = grade_rf_net(pcb_try, rf, geom)
        viol = run_drc(path, clearance=clearance, quiet=True,
                       print_summary=False, clearance_margin=0.1)
        if not new_reasons and not viol:
            print(f"RF: mitred 90-degree corners on {rf.name}")
            repaired.append(rf.name)
            pcb = pcb_try
        else:
            with open(path, 'w', encoding='utf-8') as fh:
                fh.write(original)
            pcb = parse_kicad_pcb(path)
    return repaired


def batch_route_rf(input_file: str, output_file: str,
                   json_out: Optional[str] = None,
                   dry_run: bool = False,
                   grid_step: float = 0.1,
                   via_size: float = None,
                   via_drill: float = None,
                   clearance: float = None,
                   verbose: bool = False,
                   net_pattern: Optional[str] = None,
                   via_fence: Optional[bool] = None,
                   return_vias: Optional[bool] = None,
                   lock_first: Optional[bool] = None,
                   class_overrides: Optional[dict] = None,
                   material: Optional[str] = None,
                   force_material: bool = False,
                   progress_callback=None,
                   cancel_check=None,
                   rf_surrogate: bool = False,
                   rf_variants: int = 8,
                   explicit_rf=None,
                   via_cost: Optional[float] = None,
                   layer_cost_scale: float = 1.0,
                   reverse_nets: bool = False,
                   thermal_bottom: bool = False,
                   _inner: bool = False) -> dict:
    """Route every RF net on the board. Returns a JSON-able summary dict.

    ``via_fence``, ``return_vias`` and ``lock_first`` default to the sidecar
    ``rf_rules.toml`` (else on). ``net_pattern`` defaults the same way
    (else ``RF_*``). ``material`` defaults the same way (else ``board``:
    use the stackup Er as written). A non-``board`` material that conflicts
    with the stackup's declared laminate refuses unless ``force_material``.

    ``progress_callback(current, total, net_name)`` reports RF-scoped
    progress (only RF nets, not the whole board). ``cancel_check`` is
    forwarded to each ``batch_route`` call.
    """
    from copy_board import copy_board
    from kicad_parser import parse_kicad_pcb

    def _done(summ):
        if json_out:
            parent = os.path.dirname(os.path.abspath(json_out))
            if parent:
                os.makedirs(parent, exist_ok=True)
            with open(json_out, 'w', encoding='utf-8') as fh:
                json.dump(summ, fh, indent=2)
        return summ

    if rf_surrogate and not _inner and not dry_run:
        return _route_rf_variants(
            input_file, output_file, json_out=json_out, dry_run=dry_run,
            grid_step=grid_step, via_size=via_size, via_drill=via_drill,
            clearance=clearance, verbose=verbose, net_pattern=net_pattern,
            via_fence=via_fence, return_vias=return_vias, lock_first=lock_first,
            class_overrides=class_overrides, material=material,
            force_material=force_material, progress_callback=progress_callback,
            cancel_check=cancel_check, rf_variants=rf_variants,
            explicit_rf=explicit_rf, thermal_bottom=thermal_bottom)

    pcb = parse_kicad_pcb(input_file)
    census = collect_rf_nets(pcb, input_file, net_pattern=net_pattern,
                            class_overrides=class_overrides,
                            explicit=explicit_rf)
    s = dict(SETTINGS_DEFAULTS)
    s.update(census.settings or {})
    if via_fence is not None:
        s['via_fence'] = bool(via_fence)
    if return_vias is not None:
        s['return_vias'] = bool(return_vias)
    if lock_first is not None:
        s['lock_first'] = bool(lock_first)
    if net_pattern is not None:
        s['net_pattern'] = net_pattern
    try:
        spec = require(material if material is not None else s.get('material'))
        s['material'] = spec.key
    except ValueError as e:
        census.errors.append(str(e))
        spec = require('board')
        s['material'] = spec.key
    conflict = stackup_material_conflict(pcb, spec.key)
    if conflict and not force_material:
        census.errors.append(
            conflict + ' (pass --force-material to overlay anyway)')
    elif conflict and force_material:
        print(f"RF: WARNING: {conflict} (--force-material: overlaying anyway)")
    summary = {
        'rf_nets': [n.name for n in census.nets],
        'errors': list(census.errors),
        'failures': [],
        'geometry': {},
        'fenced_vias': 0,
        'return_vias': 0,
        'rules_file': census.rules_path,
        'settings': s,
        'material': {
            'key': spec.key,
            'name': spec.name,
            'epsilon_r': spec.epsilon_r,
            'loss_tangent': spec.loss_tangent,
            'dk_note': spec.dk_note,
        },
        'material_forced': bool(force_material and conflict),
    }
    if census.errors:
        for e in census.errors:
            print(f"RF: {e}")
        summary['ok'] = False
        return _done(summary)
    if not census.nets:
        print("RF: no nets named RF_*")
        summary['ok'] = True
        if not dry_run and output_file:
            copy_board(input_file, output_file)
        return _done(summary)

    geom_by_class = {}
    print("RF nets:")
    print(f"  material: {describe(spec)}")
    for cname, nets in census.by_class().items():
        rules = nets[0].rules
        geom = geometry_for_rules(pcb, rules, material=spec.key)
        geom_by_class[cname] = geom
    from rf_board_route import apply_board_geometry
    board_decisions = apply_board_geometry(pcb, input_file, census, geom_by_class)
    summary['board_decisions'] = board_decisions
    for cname, nets in census.by_class().items():
        rules = nets[0].rules
        geom = geom_by_class[cname]
        lam = lambda_for_class(pcb, rules, geom)
        names = ', '.join(n.name for n in nets)
        print(f"  {cname}: f_max={format_hz(rules.f_max_hz)}  "
              f"harmonic={rules.harmonic}  f_d={format_hz(rules.f_d_hz)}  "
              f"Z0={rules.impedance:g} ohm  line={rules.line}  "
              f"max_vias={rules.max_vias}")
        print(f"    nets: {names}")
        if lam:
            print(f"    lambda_eff={lam:.1f} mm  fence pitch <= {lam / 20:.2f} mm")
        for layer, g in geom.items():
            print(f"    {layer}: width={g.width_mm:.3f} mm  gap={g.gap_mm:.3f} mm  "
                  f"er_eff={g.epsilon_eff:.2f}  3W/3h clearance={rf_clearance_mm(g):.3f} mm")
            summary['geometry'].setdefault(cname, {})[layer] = {
                'width_mm': round(g.width_mm, 4),
                'gap_mm': round(g.gap_mm, 4),
                'epsilon_eff': round(g.epsilon_eff, 3),
                'line': g.line,
            }
        if any(g.width_mm <= 0 for g in geom.values()):
            msg = (f"class {cname}: could not solve a {rules.impedance:g} ohm "
                   f"{rules.line} width from the stackup")
            print(f"RF: {msg}")
            census.errors.append(msg)
    if census.errors:
        summary['errors'] = list(census.errors)
        summary['ok'] = False
        return _done(summary)
    blocked = [n for n in census.nets
               if n.name in board_decisions and not board_decisions[n.name].get('reference')]
    if blocked:
        blocked_names = {n.name for n in blocked}
        census.nets = [n for n in census.nets if n.name not in blocked_names]
        summary['failures'] = [
            {'net': n.name, 'class': n.class_name,
             'reasons': ['no layer gives 50 ohm at the board width; left unrouted']}
            for n in blocked]
        if not census.nets:
            summary['ok'] = False
            if not dry_run and output_file:
                copy_board(input_file, output_file)
            return _done(summary)

    if dry_run:
        summary['ok'] = True
        _attach_surrogate_scores(summary, input_file)
        return _done(summary)

    from kicad_writer import (add_tracks_and_vias_to_pcb, remove_segments_from_content,
                              remove_vias_from_content)
    from pcb_modification import remove_net_from_pcb_data
    from protected_nets import note_protection_candidates, persist_protected_nets
    from route import batch_route
    from rf_fence import place_rf_fence_vias

    work = os.path.abspath(output_file)
    os.makedirs(os.path.dirname(work) or '.', exist_ok=True)
    copy_board(input_file, work)
    with open(work, encoding='utf-8') as fh:
        stamped = stamp_rf_ground_pads_solid(fh.read(), pcb, census)
    with open(work, 'w', encoding='utf-8') as fh:
        fh.write(stamped)

    layers = list(pcb.board_info.copper_layers or ['F.Cu', 'B.Cu'])
    ka = keep_away_specs(census, geom_by_class, surface=layers[0])
    current = work
    class_names = list(census.by_class())
    rf_total = len(census.nets)
    rf_offset = 0
    if progress_callback:
        try:
            progress_callback(
                0, rf_total,
                f"RF: {rf_total} net(s) — {', '.join(n.name for n in census.nets)}")
        except Exception:
            pass
    for i, cname in enumerate(class_names):
        if cancel_check and cancel_check():
            summary['ok'] = False
            summary['errors'] = list(summary.get('errors') or []) + ['cancelled']
            return _done(summary)
        nets = census.by_class()[cname]
        geom = geom_by_class[cname]
        line = (nets[0].rules.line if nets else 'cpwg') or 'cpwg'
        route_layers, allow_switch = _rf_route_layers(
            pcb, nets, layers, line=line)
        if thermal_bottom:
            from thermal_bottom import drop_thermal_layer
            route_layers = drop_thermal_layer(pcb, route_layers)
            allow_switch = len(set(route_layers)) > 1
            if not route_layers:
                route_layers = [layers[0]]
                allow_switch = False
        g = (geom.get(route_layers[0])
             or geom.get(layers[0])
             or next(iter(geom.values())))
        # Prefer top face; bottom face is a usable escape. Inners (stripline)
        # sit between the reference planes — price them between top and bottom.
        costs = []
        for layer in route_layers:
            if layer == layers[0]:
                costs.append(1.0)
            elif layer == layers[-1] and layer != layers[0]:
                costs.append(2.5)
            else:
                costs.append(1.5 if line == 'stripline' else 8.0)
        if layer_cost_scale and layer_cost_scale != 1.0:
            costs = [c * float(layer_cost_scale) for c in costs]
        step_out = work if i == len(class_names) - 1 else work + f'.{cname}.kicad_pcb'
        poured = _poured_copper_layers(pcb)
        bottom = layers[-1]
        bottom_ref = layers[-2] if len(layers) >= 2 else None
        layer_note = ','.join(route_layers)
        if bottom in route_layers and bottom_ref:
            layer_note += (
                f' ({bottom}=lowest copper; ref pour on {bottom_ref}'
                + (' — not poured yet' if bottom_ref not in poured else '')
                + ')')
        print(f"\nRF: routing class {cname} ({len(nets)} net(s)) at "
              f"{g.width_mm:.3f} mm, coplanar gap {g.gap_mm:.3f} mm "
              f"on {layer_note}")
        if progress_callback:
            try:
                progress_callback(
                    rf_offset, rf_total,
                    f"RF class {cname}: {len(nets)} net(s) on {layer_note}")
            except Exception:
                pass

        def _rf_progress(cur, tot, name, _off=rf_offset, _cls=cname):
            if not progress_callback:
                return
            try:
                # batch_route uses 0-based current within this class list.
                idx = _off + max(int(cur), 0)
                label = name or f"RF class {_cls}"
                if name and not str(name).startswith('RF') and ' ' in str(name):
                    # Phase strings from batch_route ("Building…"): keep them,
                    # but scope under RF so the GUI is not confused with the
                    # Routing-tab board-wide status bar.
                    label = f"RF [{_cls}] {name}"
                elif name:
                    label = f"RF net {name}"
                progress_callback(min(idx, rf_total), rf_total, label)
            except Exception:
                pass

        # RF width is the design (impedance) width. Neck-down uses the same
        # power/impedance ladder as route.py: when the full RF width cannot
        # escape a pad or pinch, retry narrower to the fab track floor and
        # keep pad-entry necks (see docs/power-nets.md). RF nets are passed
        # as power widths so net_w > track_width even when impedance solve
        # and track_width would otherwise match and skip the ladder.
        net_names = [n.name for n in nets]
        if reverse_nets:
            net_names = list(reversed(net_names))
        neck_floor = _rf_neck_floor_mm(pcb, g.width_mm)
        if getattr(g, 'board_rule', False) and getattr(g, 'neck_min_mm', 0):
            neck_floor = float(g.neck_min_mm)
        use_neck = g.width_mm > neck_floor + 1e-9
        if use_neck:
            print(f"RF: neck-down on for {cname} "
                  f"(design {g.width_mm:.3f} mm → floor {neck_floor:.3f} mm)")
        route_grid = _rf_grid_step(pcb, nets, neck_floor if use_neck else g.width_mm,
                                   grid_step)
        if route_grid < float(grid_step) - 1e-12:
            print(f"RF: grid {float(grid_step):g} mm -> {route_grid:g} mm "
                  f"so a {neck_floor if use_neck else g.width_mm:.3f} mm neck "
                  f"can land on the RF pads")
        batch_route(
            current, step_out, net_names,
            track_width=neck_floor if use_neck else g.width_mm,
            impedance=nets[0].rules.impedance,
            coplanar_gap=g.gap_mm if g.line == 'cpwg' else 0.0,
            coplanar_nets=net_names if g.line == 'cpwg' else None,
            power_nets=net_names if use_neck else None,
            power_nets_widths=([g.width_mm] * len(net_names)) if use_neck else None,
            keep_away=ka,
            keep_away_cost=max(defaults.KEEP_AWAY_COST, 50.0),
            # Prefer F.Cu; allow a bottom (B.Cu) hop when the top is boxed.
            via_cost=(float(via_cost) if via_cost is not None
                      else max(defaults.VIA_COST, 500)),
            via_size=via_size if via_size is not None else defaults.VIA_SIZE,
            via_drill=via_drill if via_drill is not None else defaults.VIA_DRILL,
            clearance=clearance if clearance is not None else defaults.CLEARANCE,
            same_net_pad_clearance=0.1,
            grid_step=route_grid,
            layers=route_layers,
            layer_costs=costs,
            power_tap_neckdown=True,
            neckdown_length=defaults.NECKDOWN_LENGTH,
            neckdown_taper_length=defaults.NECKDOWN_TAPER_LENGTH,
            enable_layer_switch=allow_switch,
            # Pre-existing copper (GND vias / foreign tracks on RF pads) boxes
            # fine-pitch RF escapes; rip and re-route blockers in this run.
            rip_existing_nets=['*'],
            force_reroute=True,
            verbose=verbose,
            progress_callback=_rf_progress,
            cancel_check=cancel_check,
        )
        rf_offset += len(nets)
        current = step_out
    if progress_callback:
        try:
            progress_callback(rf_total, rf_total, "RF: fences and return vias")
        except Exception:
            pass
    if current != work:
        copy_board(current, work)

    pcb2 = parse_kicad_pcb(work)
    if thermal_bottom and not board_decisions:
        from rf_board_route import ensure_gnd_plane, refill_zones
        from thermal_bottom import thermal_layer
        gnd_id_pre = _gnd_net_id(pcb2)
        therm = thermal_layer(pcb2)
        if gnd_id_pre is not None and therm:
            gnd_name = pcb2.nets[gnd_id_pre].name if pcb2.nets.get(gnd_id_pre) else 'GND'
            ensure_gnd_plane(work, pcb2, therm, gnd_id_pre, gnd_name)
            try:
                refill_zones(work)
            except Exception as exc:
                print(f"RF: zone refill failed: {exc}")
            pcb2 = parse_kicad_pcb(work)
    if board_decisions:
        from rf_board_route import (
            clear_between_layers, ensure_gnd_plane, fence_cleared_strips,
            refill_zones)
        from thermal_bottom import thermal_layer
        gnd_id_pre = _gnd_net_id(pcb2)
        gnd_name = 'GND'
        if gnd_id_pre is not None and pcb2.nets.get(gnd_id_pre):
            gnd_name = pcb2.nets[gnd_id_pre].name
        refs = {d['reference'] for d in board_decisions.values() if d.get('reference')}
        if gnd_id_pre is not None:
            for ref in sorted(refs):
                ensure_gnd_plane(work, pcb2, ref, gnd_id_pre, gnd_name)
                pcb2 = parse_kicad_pcb(work)
            if thermal_bottom:
                therm = thermal_layer(pcb2)
                if therm:
                    ensure_gnd_plane(work, pcb2, therm, gnd_id_pre, gnd_name)
                    pcb2 = parse_kicad_pcb(work)
        strips = clear_between_layers(
            work, pcb2, work, census, board_decisions, thermal_bottom)
        try:
            refill_zones(work)
        except Exception as exc:
            print(f"RF: zone refill failed: {exc}")
        pcb2 = parse_kicad_pcb(work)
        summary['cleared_strips'] = len(strips)
    else:
        strips = []
    vs_repair = via_size if via_size is not None else defaults.VIA_SIZE
    vd_repair = via_drill if via_drill is not None else defaults.VIA_DRILL
    cl_repair = clearance if clearance is not None else defaults.CLEARANCE
    vc_repair = (float(via_cost) if via_cost is not None
                 else max(defaults.VIA_COST, 500))
    repaired = _repair_failing_rf_nets(
        work, pcb2, census, geom_by_class,
        grid_step=grid_step, clearance=cl_repair,
        via_size=vs_repair, via_drill=vd_repair, via_cost=vc_repair,
        thermal_bottom=thermal_bottom)
    if repaired:
        summary['topology_repaired'] = repaired
        pcb2 = parse_kicad_pcb(work)
    failures = grade_rf_board(pcb2, census, geom_by_class)
    if summary.get('failures'):
        failures = list(summary['failures']) + list(failures)
    if failures:
        with open(work, encoding='utf-8') as fh:
            text = fh.read()
        names = getattr(pcb2, 'net_id_to_name', None) or {
            nid: n.name for nid, n in pcb2.nets.items()}
        for row in failures:
            print(f"RF: cannot meet rules for {row['net']}:")
            for r in row['reasons']:
                print(f"  - {r}")
            rf = next((n for n in census.nets if n.name == row['net']), None)
            if rf is None:
                continue
            segs, vias = remove_net_from_pcb_data(pcb2, rf.net_id)
            text, _ = remove_segments_from_content(text, segs, net_id_to_name=names)
            text, _ = remove_vias_from_content(text, vias, net_id_to_name=names)
        with open(work, 'w', encoding='utf-8') as fh:
            fh.write(text)
        pcb2 = parse_kicad_pcb(work)
    summary['failures'] = failures

    # Return vias: two GND vias within one trace width of each RF via.
    gnd_id = _gnd_net_id(pcb2)
    rf_ids = [n.net_id for n in census.nets]
    from routing_config import GridRouteConfig, GridCoord
    from obstacle_map import build_base_obstacle_map
    from add_gnd_vias import add_gnd_vias_to_existing_board
    from list_nets import net_clearance_map_by_id
    vs = via_size if via_size is not None else defaults.VIA_SIZE
    vd = via_drill if via_drill is not None else defaults.VIA_DRILL
    cl = clearance if clearance is not None else defaults.CLEARANCE
    cfg = GridRouteConfig(
        via_size=vs, via_drill=vd, track_width=g.width_mm if 'g' in dir() else 0.3,
        clearance=cl, grid_step=grid_step,
        layers=list(pcb2.board_info.copper_layers),
        hole_to_hole_clearance=defaults.HOLE_TO_HOLE_CLEARANCE,
        board_edge_clearance=0.2,
    )
    coord = GridCoord(cfg.grid_step)
    nc = net_clearance_map_by_id(work, {nid: n.name for nid, n in pcb2.nets.items()})
    obs = build_base_obstacle_map(pcb2, cfg, [], net_clearances=nc)
    surface = layers[0]
    g_s = None
    for _c, gm in geom_by_class.items():
        g_s = gm.get(surface) or g_s
    track_w = g_s.width_mm if g_s else 0.3
    # Search radius must leave a legal site next to the signal via. 1.05× the
    # DRC via pitch left no free cells; use a few track-widths and a multiple
    # of the via pitch floor so returns actually land.
    import fab_tiers
    min_d = fab_tiers.min_via_center_distance(vs, cl, vd, cfg.hole_to_hole_clearance)
    ret_dist = max(3.0 * track_w, min_d * 3.0, vs + cl + track_w)
    ret = []
    if s.get('return_vias', True):
        ret = add_gnd_vias_to_existing_board(
            pcb2, 'GND', ret_dist, cfg, obs, coord,
            net_clearances=nc, signal_net_ids=rf_ids, min_returns=2)
    pcb2.vias.extend(ret)
    summary['return_vias'] = len(ret)

    # Fence.
    pitch = 0.0
    offset = 0.0
    for cname, nets in census.by_class().items():
        gm = geom_by_class[cname]
        g = gm.get(surface) or next(iter(gm.values()))
        lam = lambda_for_class(pcb2, nets[0].rules, gm, surface)
        p = (lam / 20.0) if lam else 5.0
        pitch = min(pitch, p) if pitch else p
        off = g.gap_mm + vs / 2.0 + cl
        offset = max(offset, off)
    fence = []
    if s.get('via_fence', True) and pitch > 0 and gnd_id is not None:
        # Rebuild map after return vias.
        obs = build_base_obstacle_map(pcb2, cfg, [], net_clearances=nc)
        fence = place_rf_fence_vias(
            pcb2, rf_ids, offset, pitch, cfg, coord, obs, gnd_id, nc)
    summary['fenced_vias'] = len(fence)
    strip_fence = []
    live_ids = {s.net_id for s in pcb2.segments}
    strips = [st for st in strips if st['seg'].net_id in live_ids]
    if strips and gnd_id is not None:
        strip_fence = fence_cleared_strips(
            pcb2, strips, gnd_id, vs, vd, cl)
        summary['strip_fence_vias'] = len(strip_fence)

    extra = ret + fence + strip_fence
    if extra:
        add_tracks_and_vias_to_pcb(
            work, work, [],
            vias=[{'x': v.x, 'y': v.y, 'size': v.size, 'drill': v.drill,
                   'layers': v.layers, 'net_id': v.net_id,
                   'via_type': getattr(v, 'via_type', 'through')}
                  for v in extra],
            net_id_to_name=getattr(pcb2, 'net_id_to_name', None) or {
                nid: n.name for nid, n in pcb2.nets.items()})

    if s.get('lock_first', True):
        note_protection_candidates({n.name: 'rf' for n in census.nets})
        persist_protected_nets(
            work[:-len('.kicad_pcb')] + '.kicad_pro',
            {n.name: 'rf' for n in census.nets},
            verbose=verbose, board=work)

    src_rules = census.rules_path
    if src_rules:
        import shutil
        dst_rules = os.path.join(os.path.dirname(work), 'rf_rules.toml')
        if os.path.abspath(src_rules) != os.path.abspath(dst_rules):
            shutil.copy2(src_rules, dst_rules)

    summary['ok'] = not failures
    if failures:
        print(f"\nRF: {len(failures)} net(s) did not meet RF rules (left unrouted)")
    else:
        print(f"\nRF: {len(census.nets)} net(s) routed, locked; "
              f"{summary['return_vias']} return via(s), {summary['fenced_vias']} fence via(s)")
    if not rf_surrogate:
        _attach_surrogate_scores(summary, work if os.path.isfile(work) else input_file)
    return _done(summary)


def _attach_surrogate_scores(summary: dict, board_path: str) -> None:
    """Print published-model dS11/dS21 when the local models are present.

    Missing models leave routing unchanged. A class frequency with no
    published model is reported and not extrapolated. Scores are dB
    deltas from a family anchor.
    """
    try:
        from extract_rf_features import score_board
        from kicad_parser import parse_kicad_pcb
        from rf_surrogate import load_surrogate
    except Exception as exc:
        print(f"RF surrogate: scoring skipped ({exc})")
        return
    surrogate = load_surrogate(download=False)
    if surrogate is None:
        return
    try:
        pcb = parse_kicad_pcb(board_path)
        report = score_board(pcb, board_path, band=None, surrogate=surrogate)
    except Exception as exc:
        print(f"RF surrogate: scoring skipped ({exc})")
        return
    summary['rf_surrogate'] = report
    print("RF surrogate: dB delta from the family anchor; "
          "compare only layouts of the same RF path")
    print("RF surrogate: no band string on this board; "
          "band_covers_* and abs_S11_ideal_* stay unset and score as 0.0")
    for row in report.get('nets') or []:
        for pred in row.get('predictions') or []:
            freq = pred.get('freq_hz')
            if pred.get('ok'):
                print(f"  {row['net']} {freq:g} Hz: "
                      f"dS11={pred['dS11_dB']:.4f} dB  "
                      f"dS21={pred['dS21_dB']:.4f} dB")
            else:
                print(f"  {row['net']} {freq}: {pred.get('reason')}")


_VARIANT_VIA = (500.0, 300.0, 800.0, 500.0, 200.0, 1000.0, 400.0, 650.0)
# Layer costs must stay at least 1.0. Variants only raise the existing costs.
_VARIANT_LAYER = (1.0, 1.2, 1.5, 1.0, 2.0, 1.3, 1.1, 1.8)


def _variant_knobs(index: int):
    n = len(_VARIANT_VIA)
    return {
        'via_cost': _VARIANT_VIA[index % n],
        'layer_cost_scale': _VARIANT_LAYER[index % n],
        'reverse_nets': bool(index % 2),
    }


def _route_rf_variants(input_file, output_file, *, rf_variants, explicit_rf,
                       clearance, json_out=None, **kwargs):
    """Route several legal RF variants and keep the best scored one."""
    import shutil
    import tempfile
    from copy_board import copy_board
    from check_connected import run_connectivity_check
    from check_drc import run_drc
    from kicad_parser import parse_kicad_pcb
    from rf_score import ScoreSession, require_model, score_real_copper

    try:
        session = ScoreSession(require_model())
    except Exception as exc:
        print(f"RF surrogate: model could not load: {exc}", file=sys.stderr)
        return {'ok': False, 'errors': [f'RF model could not load: {exc}'],
                'failures': []}

    nvar = max(1, int(rf_variants or 8))
    grade_clearance = clearance if clearance is not None else defaults.CLEARANCE
    tmp = tempfile.mkdtemp(prefix='route_rf_var_')
    survivors = []
    first_summary = None
    try:
        for i in range(nvar):
            knobs = _variant_knobs(i)
            out_i = os.path.join(tmp, f'v{i}.kicad_pcb')
            print(f"RF surrogate: variant {i + 1}/{nvar} "
                  f"via_cost={knobs['via_cost']:g} "
                  f"layer_cost_scale={knobs['layer_cost_scale']:g} "
                  f"reverse_nets={knobs['reverse_nets']}")
            try:
                summary = batch_route_rf(
                    input_file, out_i, json_out=None, clearance=clearance,
                    explicit_rf=explicit_rf, rf_surrogate=True, _inner=True,
                    **knobs, **kwargs)
            except Exception as exc:
                print(f"RF surrogate: variant {i + 1} failed: {exc}")
                continue
            if first_summary is None:
                first_summary = summary
            if summary.get('errors'):
                print(f"RF surrogate: variant {i + 1} refused: "
                      + '; '.join(summary['errors']))
                continue
            if not os.path.isfile(out_i):
                print(f"RF surrogate: variant {i + 1} wrote no board")
                continue
            viol = run_drc(out_i, clearance=grade_clearance, quiet=True,
                           print_summary=False)
            pcb = parse_kicad_pcb(out_i)
            census = collect_rf_nets(
                pcb, out_i, net_pattern=kwargs.get('net_pattern'),
                class_overrides=kwargs.get('class_overrides'),
                explicit=explicit_rf)
            names = [n.name for n in census.nets]
            issues = run_connectivity_check(
                out_i, net_patterns=names, quiet=True) if names else []
            geom = {}
            for cname, nets in census.by_class().items():
                geom[cname] = geometry_for_rules(pcb, nets[0].rules)
            from rf_board_route import apply_board_geometry
            apply_board_geometry(pcb, out_i, census, geom)
            rf_fail = grade_rf_board(pcb, census, geom)
            reasons = []
            if viol:
                reasons.append(f'{len(viol)} DRC violation(s)')
                for row in viol[:8]:
                    kind = row.get('type') or row.get('rule') or 'drc'
                    reasons.append(f'DRC {kind}: {row.get("message") or row}')
            if issues:
                reasons.append(f'{len(issues)} connectivity issue(s)')
                for row in issues[:8]:
                    reasons.append(
                        f"connectivity {row.get('net') or row.get('net_name') or row}")
            fails = summary.get('failures') or rf_fail
            if fails:
                reasons.append('RF rule grading failed')
                for row in fails:
                    for why in row.get('reasons') or []:
                        reasons.append(f"{row.get('net')}: {why}")
            if reasons:
                print(f"RF surrogate: variant {i + 1} dropped:")
                for why in reasons:
                    print(f"  {why}")
                continue
            survivors.append((i, out_i, summary, pcb, census))

        if not survivors:
            print("RF surrogate: no variant passed DRC, connectivity and RF rule grading")
            session.print_summary()
            if first_summary is not None:
                first_summary['ok'] = False
                first_summary['errors'] = list(first_summary.get('errors') or []) + [
                    'no RF variant passed DRC, connectivity and RF rule grading']
                return first_summary
            return {'ok': False, 'errors': ['no RF variant passed'], 'failures': []}

        scored = []
        for i, path, summary, pcb, census in survivors:
            total = 0.0
            any_ok = False
            by_freq = {}
            for rf in census.nets:
                freq = float((rf.rules.frequencies_hz or (rf.rules.f_max_hz,))[0])
                by_freq.setdefault(freq, []).append(rf)
            for freq, nets in by_freq.items():
                preds = []
                for rf in nets:
                    preds.append(score_real_copper(
                        session, pcb, rf.net_id, rf.name, freq))
                for pred in preds:
                    if pred.get('ok'):
                        any_ok = True
                        total += float(pred['dS11_dB']) - float(pred['dS21_dB'])
            scored.append((0 if any_ok else 1, total, i, path, summary))
        scored.sort()
        _rank, _total, best_i, best_path, best_summary = scored[0]
        if best_i != survivors[0][0]:
            session.changed += 1
        if not any(row[0] == 0 for row in scored):
            print("RF surrogate: no surviving variant had a net the model can score; "
                  "kept the first legal variant")
        else:
            print(f"RF surrogate: kept variant {best_i + 1}")
        copy_board(best_path, output_file)
        session.print_summary()
        best_summary = dict(best_summary)
        best_summary['rf_surrogate'] = {
            'variant': best_i,
            'candidates': session.candidates,
            'changed': session.changed,
        }
        if json_out:
            parent = os.path.dirname(os.path.abspath(json_out))
            if parent:
                os.makedirs(parent, exist_ok=True)
            with open(json_out, 'w', encoding='utf-8') as fh:
                json.dump(best_summary, fh, indent=2)
        return best_summary
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def _parse_rf_freq(text: str) -> float:
    """Hz from ``450``, ``450M``, ``450MHz`` or ``2.4G``."""
    raw = str(text).strip()
    if not raw:
        raise ValueError('empty RF frequency')
    up = raw.upper().replace('HZ', '')
    mult = 1.0
    if up.endswith('G'):
        mult, up = 1e9, up[:-1]
    elif up.endswith('M'):
        mult, up = 1e6, up[:-1]
    elif up.endswith('K'):
        mult, up = 1e3, up[:-1]
    try:
        value = float(up) * mult
    except ValueError as exc:
        raise ValueError(f'RF frequency {text!r} is not a number') from exc
    if value <= 0:
        raise ValueError(f'RF frequency {text!r} must be positive')
    # A bare number below 10000 is MHz, matching the class names.
    if mult == 1.0 and value < 10000:
        value *= 1e6
    return value


def _parse_rf_cli(nets, freq):
    if not nets and not freq:
        return None
    if not nets:
        raise ValueError('--rf-freq needs at least one --rf-net')
    shared = _parse_rf_freq(freq) if freq else None
    out = []
    for item in nets:
        if '=' in item:
            name, text = item.split('=', 1)
            out.append((name, _parse_rf_freq(text)))
        elif shared is not None:
            out.append((item, shared))
        else:
            raise ValueError(
                f'--rf-net {item!r} needs a frequency, as NAME=FREQ or --rf-freq')
    return out


def main(argv=None) -> int:
    from redo_record import record_invocation
    try:
        record_invocation()
    except Exception:
        pass
    ap = argparse.ArgumentParser(
        description='Route RF_* nets from RF_<freq> net classes, then via-fence.')
    ap.add_argument('input_file')
    ap.add_argument('output_file')
    ap.add_argument('--dry-run', action='store_true',
                    help='print geometry and nets; write nothing')
    ap.add_argument('--grid-step', type=float, default=0.1)
    ap.add_argument('--via-size', type=float, default=None)
    ap.add_argument('--via-drill', type=float, default=None)
    ap.add_argument('--clearance', type=float, default=None)
    ap.add_argument('--json-out', default=None)
    ap.add_argument('--verbose', action='store_true')
    ap.add_argument('--net-pattern', default=None,
                    help='nets to treat as RF (default RF_* or rf_rules.toml)')
    ap.add_argument('--no-via-fence', action='store_true',
                    help='do not place the ground via fence after routing')
    ap.add_argument('--no-return-vias', action='store_true',
                    help='do not add ground return vias at RF layer changes')
    ap.add_argument('--no-lock', action='store_true',
                    help='do not record RF nets as protected after routing')
    ap.add_argument('--material', default=None,
                    help='laminate for RF geometry (board, fr4, ro4350b, tlx, '
                         'fr408hr, rt5880, ro3003, ro4003, aln; default board '
                         f'stackup or rf_rules.toml). Known: {known_names()}')
    ap.add_argument('--force-material', action='store_true', default=False,
                    help='allow --material even when the board stackup '
                         'declares a different laminate (otherwise refused)')
    ap.add_argument('--rf-surrogate', action='store_true',
                    help='route several RF variants and keep the best model '
                         'score; refuse to run if the model cannot load')
    ap.add_argument('--rf-variants', type=int, default=8,
                    help='RF route variants when --rf-surrogate is on (default 8)')
    ap.add_argument('--rf-net', action='append', default=[],
                    help='RF net and frequency, NAME or NAME=FREQ; repeatable. '
                         'Use when the net is not named RF_* or has no RF_<freq> class')
    ap.add_argument('--rf-freq', default=None,
                    help='frequency for every --rf-net that does not name its own')
    ap.add_argument('--thermal-bottom', action='store_true',
                    help='lowest copper layer is a solid GND plane: no RF tracks '
                         'and no RF strip cuts on it (default off)')
    args = ap.parse_args(argv)
    if not os.path.isfile(args.input_file):
        print(f"board not found: {args.input_file}", file=sys.stderr)
        return 3
    try:
        explicit = _parse_rf_cli(args.rf_net, args.rf_freq)
    except ValueError as exc:
        print(f"route_rf: {exc}", file=sys.stderr)
        return 2
    summary = batch_route_rf(
        args.input_file, args.output_file,
        json_out=args.json_out, dry_run=args.dry_run,
        grid_step=args.grid_step, via_size=args.via_size,
        via_drill=args.via_drill, clearance=args.clearance,
        verbose=args.verbose, net_pattern=args.net_pattern,
        via_fence=False if args.no_via_fence else None,
        return_vias=False if args.no_return_vias else None,
        lock_first=False if args.no_lock else None,
        material=args.material,
        force_material=bool(args.force_material),
        rf_surrogate=bool(args.rf_surrogate),
        rf_variants=int(args.rf_variants),
        explicit_rf=explicit,
        thermal_bottom=bool(args.thermal_bottom))
    if summary.get('errors'):
        return 2
    if summary.get('failures'):
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
