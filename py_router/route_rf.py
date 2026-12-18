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
                   cancel_check=None) -> dict:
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

    pcb = parse_kicad_pcb(input_file)
    census = collect_rf_nets(pcb, input_file, net_pattern=net_pattern,
                            class_overrides=class_overrides)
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

    if dry_run:
        summary['ok'] = True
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
        neck_floor = _rf_neck_floor_mm(pcb, g.width_mm)
        use_neck = g.width_mm > neck_floor + 1e-9
        if use_neck:
            print(f"RF: neck-down on for {cname} "
                  f"(design {g.width_mm:.3f} mm → floor {neck_floor:.3f} mm)")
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
            via_cost=max(defaults.VIA_COST, 500),
            via_size=via_size if via_size is not None else defaults.VIA_SIZE,
            via_drill=via_drill if via_drill is not None else defaults.VIA_DRILL,
            clearance=clearance if clearance is not None else defaults.CLEARANCE,
            grid_step=grid_step,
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
    failures = grade_rf_board(pcb2, census, geom_by_class)
    if failures:
        with open(work, encoding='utf-8') as fh:
            text = fh.read()
        names = getattr(pcb2, 'net_id_to_name', None) or {
            nid: n.name for nid, n in pcb2.nets.items()}
        for row in failures:
            print(f"RF: cannot meet rules for {row['net']}:")
            for r in row['reasons']:
                print(f"  - {r}")
            rf = next(n for n in census.nets if n.name == row['net'])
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

    extra = ret + fence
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
    return _done(summary)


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
    args = ap.parse_args(argv)
    if not os.path.isfile(args.input_file):
        print(f"board not found: {args.input_file}", file=sys.stderr)
        return 3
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
        force_material=bool(args.force_material))
    if summary.get('errors'):
        return 2
    if summary.get('failures'):
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
