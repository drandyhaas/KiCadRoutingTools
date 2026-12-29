"""
GND via placement for single-ended routing.

Adds GND vias near signal vias for return current paths.
"""
from __future__ import annotations

import math
from typing import List, Dict

import fab_tiers
from kicad_parser import PCBData, Via, Zone, pour_zones
from progress_stages import a_run, ticking
from routing_config import GridRouteConfig


def _zones_after_pour(pcb_data: PCBData, poured_now) -> List[Zone]:
    """The board's zones with this call's pours applied: `poured_now` is
    create_plane's zone records, for the caller whose pcb_data does not hold
    them yet (the Planes tab applies them later; the CLI parses the written
    file, so it has them already). A record marked `replace_existing` takes
    the place of that net's pour on that layer, as the written file does."""
    fresh = [z for z in (poured_now or ()) if not z.get('keepout')]
    replaced = {(z['net_name'], z['layer']) for z in fresh if z.get('replace_existing')}
    return ([z for z in (pcb_data.zones or ()) if (z.net_name, z.layer) not in replaced]
            + [Zone(net_id=z['net_id'], net_name=z['net_name'], layer=z['layer'], polygon=list(z['polygon_points']),
                    clearance=z.get('clearance'), min_thickness=z.get('min_thickness')) for z in fresh])


@a_run
def add_gnd_vias_to_existing_board(
    pcb_data: PCBData,
    gnd_net_name: str,
    gnd_via_distance: float,
    config: GridRouteConfig,
    net_clearances: Dict[int, float] = None,
    poured_now: List[dict] = None,
    warnings: List[str] = None,
    board_file: str = None,
    progress_callback=None,
    cancel_check=None
) -> List[Via]:
    """
    Add GND vias near existing signal vias in a PCB that don't already have a nearby GND via.

    This function works with existing board vias, not routing results.

    A return via has to join two layers of its net, or it connects nothing and
    the chain's closing route.py removes it (#1166,
    pcb_modification.sweep_dangling_via_branches). A net poured on fewer than
    two layers gets no return via and a warning, and on a net poured on more, a
    site must reach the net on two layers by the sweep's own test
    (check_weird.via_support_parts), a pour counting where its fill is and no
    farther (plane_fill_model.trusted_zone_model): in a pocket between tracks
    the outline of a pour holds no copper, and a via there joins nothing.

    Args:
        pcb_data: PCB data with existing vias and pads
        gnd_net_name: Net name for GND (e.g., "GND")
        gnd_via_distance: Maximum distance to place GND via from signal via (mm)
        config: Routing config with via size, drill, clearance, edge, and the
            board's own rules installed (kicad_dru.install_layer_clearances)
        net_clearances: The net-class map (net_id -> mm)
        poured_now: This call's zone records, when pcb_data does not hold them
            yet (see _zones_after_pour)
        warnings: A list that collects what is printed as a warning, for a
            front-end whose user does not read the console
        board_file: The file whose project and rules hold, where that is not
            the one pcb_data was read from

    Returns:
        List of new GND Via objects to add
    """
    # The ground resolution, the signal vias and the return copper are the
    # coverage check's own (return_vias, #1816), so the step and the check
    # cannot drift. An empty gnd_net_name is AUTO: resolve per signal from its
    # own ground domain (the default, #489 §5). A NAMED net pins every return
    # via to it.
    from net_queries import describe_ground_domains
    from return_vias import ReturnViaModel
    _zones = _zones_after_pour(pcb_data, poured_now)
    model = ReturnViaModel(pcb_data, gnd_net_name, zones=_zones)
    explicit_name = model.explicit_name
    if model.inexact_name:
        print(f"GND net '{explicit_name}' not matched exactly; using "
              f"'{model.inexact_name}' for return vias")

    if not model.found:
        target = explicit_name or "GND family"
        print(f"Warning: GND net '{target}' not found, skipping GND via placement")
        return []
    gnd_net_id = model.gnd_net_id

    # Split-ground boards (#489 §5): every signal via used to be stitched to ONE
    # board-global ground, which can bridge the very domains the split exists to
    # separate. Each via now returns to its OWN net's domain; single-domain boards
    # resolve exactly as before.
    domains = model.domains
    note = describe_ground_domains(pcb_data, explicit_name)
    if note:
        print(note)
    _return_net_for = model.return_net_for

    # The signal vias: neither ground (every domain) nor power (a supply, or a
    # net with a pour -- list_nets.power_net_evidence). A supply's via needs
    # no return via of its own.
    signal_vias, without = model.signal_vias(), model.without_ground()
    if without:
        names = sorted({pcb_data.nets[v.net_id].name for v in without})
        print(f"  {len(without)} signal vias get none: their side of the board's barriers has no ground "
              f"({', '.join(names[:5])}{', ..' if len(names) > 5 else ''})")

    if not signal_vias:
        if without:
            return []
        print("No signal vias found in board -- nothing needs a return via yet; a chain pours its planes before any "
              "fanout or routing (#562), so run the GND return vias after routing")
        return []

    n_power = sum(1 for v in pcb_data.vias if v.net_id in model.power_ids)
    print(f"Checking {len(signal_vias)} signal vias for GND via placement"
          + (f" ({n_power} power-rail vias need none)" if n_power else ""))

    # Minimum distance from signal via center to GND via center: larger of the
    # copper ring clearance (via_size + clearance) and the drill hole-to-hole
    # minimum (via_drill + hole_to_hole_clearance), so the paired GND via clears
    # the signal via on both measures (issue #125). ONE kernel, in fab_tiers,
    # shared with diff_pair_routing._min_via_center_distance and the placement
    # escape ledger -- three open-coded copies of one rule is how they drift.
    min_distance = fab_tiers.min_via_center_distance(
        config.via_size, config.clearance, config.via_drill,
        config.hole_to_hole_clearance)

    # Debug: Print clearance parameters
    print(f"GND via placement parameters:")
    print(f"  via_size={config.via_size}mm, via_drill={config.via_drill}mm, clearance={config.clearance}mm")
    print(f"  grid_step={config.grid_step}mm")
    print(f"  min_distance (center-to-center)={min_distance:.3f}mm")

    new_gnd_vias = []
    # Where a return via may stand is asked where every step that lays vias by
    # a place asks it (via_places): the copper of other nets by the clearance
    # of the pair, their holes, the edge, the areas closed to vias, the bands
    # of the design brief; and a return via laid counts for the next. It is an
    # extra, so its hole keeps the distance the board has now: what a step lays
    # nearer, its writeback writes into the project.
    from dataclasses import replace
    from plane_fill_model import kicad_fill_hole_clearance
    from protected_nets import read_snpc_for_pcb_data
    from via_places import ViaPlaces
    config = replace(config, via_hole_clearance=max(config.via_hole_clearance, kicad_fill_hole_clearance(pcb_data, board_file)))
    places = ViaPlaces(pcb_data, config, config.via_size, config.via_drill,
                       max(read_snpc_for_pcb_data(pcb_data, board_file), config.clearance),
                       classes=net_clearances or {}, board=board_file)

    # What a return via can join: the sweep's model, on the zones as the board
    # will hold them once this call's pours are in (`_zones`, above).
    from check_weird import via_support_parts
    from plane_fill_model import trusted_zone_model
    _copper = list(pcb_data.board_info.copper_layers or ['F.Cu', 'B.Cu'])
    _poured: Dict[int, list] = {}
    for _z in pour_zones(_zones):
        if _z.layer in _copper:
            _poured.setdefault(_z.net_id, []).append(_z)
    _poured_layers = {nid: {z.layer for z in zs} for nid, zs in _poured.items()}
    _models: dict = {}

    def _joins_two_layers(x_mm: float, y_mm: float, net_id: int) -> bool:
        via = Via(x=x_mm, y=y_mm, size=config.via_size, drill=config.via_drill,
                  layers=["F.Cu", "B.Cu"], net_id=net_id)
        # (the pours that are filled there, and whether one of them is by its main piece: two pockets one over the other join nothing either)
        filled = {}
        for z in _poured.get(net_id, ()):
            model = trusted_zone_model(pcb_data, z, _models, net_clearances)
            piece = model.query_component(x_mm, y_mm)
            if piece is not None:
                filled[id(z)] = (z, piece == model.largest_component())
        _span, fixed, by_seg = via_support_parts(
            via, [s for s in pcb_data.segments if s.net_id == net_id],
            pcb_data.pads_by_net.get(net_id, []),
            [z for z, _main in filled.values()], _copper)
        return len(set(fixed) | set(by_seg.values())) >= 2 and (bool(by_seg) or any(main for _z, main in filled.values()))

    # Try many angles for better coverage (every 15 degrees = 24 directions)
    angles_deg = list(range(0, 360, 15))

    skipped_has_gnd = 0
    skipped_no_space = 0
    skipped_outside_pours = 0
    skipped_too_few_pours: Dict[int, int] = {}
    placement_distances = []  # Track distances where GND vias were placed

    if progress_callback:
        progress_callback(0, 0, "GND vias beside the signals' vias...")
    for sig_via in ticking(signal_vias):
        sx, sy = sig_via.x, sig_via.y
        via_gnd_net_id = _return_net_for(sig_via)

        # Check if there's already a same-domain GND via/pad within
        # gnd_via_distance (the vias placed so far included). Ground copper of
        # ANOTHER domain is not a return path for this signal, so it must not
        # satisfy the coverage test (#489 §5).
        if model.nearest_return(sig_via) <= gnd_via_distance:
            skipped_has_gnd += 1
            continue

        if len(_poured_layers.get(via_gnd_net_id, ())) < 2:
            skipped_too_few_pours[via_gnd_net_id] = (
                skipped_too_few_pours.get(via_gnd_net_id, 0) + 1)
            continue

        # Try to place a GND via as close as possible to signal via
        best_pos = None
        clear_site_seen = False
        distance_step = config.grid_step / 2  # Finer step for better placement

        distance = min_distance
        while distance <= gnd_via_distance:
            # Try all angles at this distance
            for angle_deg in angles_deg:
                angle_rad = math.radians(angle_deg)
                # (on the routing grid, whose points the map is exact at)
                gnd_x = round((sx + distance * math.cos(angle_rad))
                              / config.grid_step) * config.grid_step
                gnd_y = round((sy + distance * math.sin(angle_rad))
                              / config.grid_step) * config.grid_step

                if (places.open(via_gnd_net_id, gnd_x, gnd_y)
                        and not places.in_band(via_gnd_net_id, gnd_x, gnd_y)):
                    clear_site_seen = True
                    if _joins_two_layers(gnd_x, gnd_y, via_gnd_net_id):
                        # Found a valid position at closest possible distance
                        best_pos = (gnd_x, gnd_y)
                        break

            if best_pos is not None:
                break  # Found a position, stop searching

            distance += distance_step

        if best_pos is None:
            if clear_site_seen:
                skipped_outside_pours += 1
            else:
                skipped_no_space += 1
        else:
            actual_dist = math.sqrt((best_pos[0] - sx)**2 + (best_pos[1] - sy)**2)
            placement_distances.append(actual_dist)

            gnd_via = Via(
                x=best_pos[0],
                y=best_pos[1],
                size=config.via_size,
                drill=config.via_drill,
                # Through-hole span like every other routed via (see above).
                layers=["F.Cu", "B.Cu"],
                # This signal's OWN ground domain (#489 §5), not one board-global net.
                net_id=via_gnd_net_id,
                free=True
            )
            new_gnd_vias.append(gnd_via)
            places.take(*best_pos, via_gnd_net_id)
            model.existing_by_net.setdefault(via_gnd_net_id, []).append(best_pos)

    # Summary
    if new_gnd_vias:
        print(f"\nAdded {len(new_gnd_vias)} GND vias near signal vias")
        if len(domains) > 1:
            per_net: Dict[int, int] = {}
            for v in new_gnd_vias:
                per_net[v.net_id] = per_net.get(v.net_id, 0) + 1
            breakdown = ", ".join(
                f"{(pcb_data.nets.get(nid).name if pcb_data.nets.get(nid) else nid)}: {n}"
                for nid, n in sorted(per_net.items(), key=lambda kv: -kv[1]))
            print(f"  Per ground domain -- {breakdown}")
        if placement_distances:
            # fsum for consistency with the rest of the codebase (#493); this
            # one only feeds the printed summary, so no board depends on it.
            avg_dist = math.fsum(placement_distances) / len(placement_distances)
            min_placed = min(placement_distances)
            max_placed = max(placement_distances)
            print(f"  Placement distances: min={min_placed:.3f}mm, avg={avg_dist:.3f}mm, max={max_placed:.3f}mm")
            print(f"  (min_distance theoretical={min_distance:.3f}mm)")
    if skipped_has_gnd > 0:
        print(f"  {skipped_has_gnd} signal vias already had nearby GND via/pad")
    if skipped_no_space > 0:
        print(f"  {skipped_no_space} signal vias had no clear space for GND via within {gnd_via_distance}mm")
    if skipped_outside_pours > 0:
        print(f"  {skipped_outside_pours} signal vias had no clear site within {gnd_via_distance}mm "
              f"inside their ground net's pours on two layers")
    for nid, count in sorted(skipped_too_few_pours.items()):
        net = pcb_data.nets.get(nid)
        name = net.name if net else nid
        layers = sorted(_poured_layers.get(nid, ()))
        poured = f"poured only on {layers[0]}" if layers else "not poured on any layer"
        text = (f"No return vias on {name} for {count} signal via(s): the net is {poured}. "
                f"A return via needs {name} on a second layer: with fewer than two layers "
                f"it joins nothing, and the closing route.py removes it. "
                f"Pour {name} on a second layer to have return vias.")
        print(f"Warning: {text}")
        if warnings is not None:
            warnings.append(text)
    if not new_gnd_vias and skipped_has_gnd == len(signal_vias):
        print("All signal vias already have nearby GND vias/pads")

    return new_gnd_vias
