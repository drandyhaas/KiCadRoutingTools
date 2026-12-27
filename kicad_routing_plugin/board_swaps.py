"""
Apply routing swap results to a live pcbnew board.

When routing runs inside the KiCad plugin (return_results=True), the results
must be applied to the open board the same way write_routed_output applies
them to an output file:
  - diff pair target swaps (pad + stub nets swapped between two pairs)
  - segment layer modifications (stub layer switching)
  - polarity fix swaps (P/N pad + stub nets swapped within a pair)

Without these, routed tracks point at pads that still carry the old nets,
producing shorts/clearance errors at the swapped pads.

This module deliberately avoids wx so it can be used headless.
"""

from routing_utils import pos_key
from kicad_parser import mm_to_iu


def _to_mm_key(pcbnew, point):
    """Convert a pcbnew VECTOR2I to a pos_key in mm."""
    return pos_key(pcbnew.ToMM(point.x), pcbnew.ToMM(point.y))


def _find_pads(board, component_ref, pad_number):
    """The pads of that number on one footprint that have a net. There may be
    several (a connector's shield, an exposed pad in panes), and a swap moves
    them all, as the file writer does (kicad_writer.swap_pad_nets_in_content).

    `component_ref` comes from a `kicad_parser.Pad`, so it is the PCBData key
    (#726) -- which for a duplicated reference is `TP4~2`, a name
    `FindFootprintByReference` cannot see. It would return None and the caller
    would warn that it could not find the pads to swap: disclosed rather than
    silent, but still a swap that quietly does not happen. Resolve by key
    first, and keep the old lookup as the fallback.
    """
    from .gui_utils import live_footprints_by_key
    footprint = (live_footprints_by_key(board).get(component_ref)
                 or board.FindFootprintByReference(component_ref))
    if footprint is None:
        return []
    return [pad for pad in footprint.Pads()
            if str(pad.GetNumber()) == str(pad_number) and pad.GetNetCode()]


def _swap_pad_nets(board, pad_info1, pad_info2):
    """Swap the net assignments of two pads (given as kicad_parser Pad objects)."""
    pads1 = _find_pads(board, pad_info1.component_ref, pad_info1.pad_number)
    pads2 = _find_pads(board, pad_info2.component_ref, pad_info2.pad_number)
    if not pads1 or not pads2:
        print(f"  WARNING: could not find pads to swap: "
              f"{pad_info1.component_ref}:{pad_info1.pad_number} <-> "
              f"{pad_info2.component_ref}:{pad_info2.pad_number}")
        return False
    net1, net2 = pads1[0].GetNetCode(), pads2[0].GetNetCode()
    for pads, net in ((pads1, net2), (pads2, net1)):
        for pad in pads:
            pad.SetNetCode(net)
    return True


def _collect_items_at(pcbnew, board, positions, net_id, want_via, layer_name=None):
    """Collect tracks (or vias) of net_id with an endpoint at one of the positions."""
    if not positions:
        return []
    layer_id = board.GetLayerID(layer_name) if layer_name else None
    matches = []
    for item in board.GetTracks():
        is_via = item.Type() == pcbnew.PCB_VIA_T
        if is_via != want_via:
            continue
        if item.GetNetCode() != net_id:
            continue
        if is_via:
            keys = [_to_mm_key(pcbnew, item.GetPosition())]
        else:
            if layer_id is not None and item.GetLayer() != layer_id:
                continue
            keys = [_to_mm_key(pcbnew, item.GetStart()), _to_mm_key(pcbnew, item.GetEnd())]
        if any(k in positions for k in keys):
            matches.append(item)
    return matches


def _apply_target_swaps(pcbnew, board, target_swap_info):
    """Apply diff pair target swaps: stub segments/vias and pads between two pairs."""
    for swap in target_swap_info:
        p1_layer = swap.get('p1_layer')
        p2_layer = swap.get('p2_layer')

        # Collect all matches BEFORE mutating so the two swap directions
        # cannot double-swap the same item
        moves = []
        for positions, old_net, new_net, layer in (
                (swap['p1_p_positions'], swap['p1_p_net_id'], swap['p2_p_net_id'], p1_layer),
                (swap['p1_n_positions'], swap['p1_n_net_id'], swap['p2_n_net_id'], p1_layer),
                (swap['p2_p_positions'], swap['p2_p_net_id'], swap['p1_p_net_id'], p2_layer),
                (swap['p2_n_positions'], swap['p2_n_net_id'], swap['p1_n_net_id'], p2_layer)):
            for item in _collect_items_at(pcbnew, board, positions, old_net, want_via=False,
                                          layer_name=layer):
                moves.append((item, new_net))
            for item in _collect_items_at(pcbnew, board, positions, old_net, want_via=True):
                moves.append((item, new_net))
        for item, new_net in moves:
            item.SetNetCode(new_net)

        if swap.get('p1_p_pad') and swap.get('p2_p_pad'):
            _swap_pad_nets(board, swap['p1_p_pad'], swap['p2_p_pad'])
        if swap.get('p1_n_pad') and swap.get('p2_n_pad'):
            _swap_pad_nets(board, swap['p1_n_pad'], swap['p2_n_pad'])
        print(f"  Target swap applied: {swap.get('p1_name', '?')} <-> {swap.get('p2_name', '?')}"
              f" ({len(moves)} items)")


def _apply_single_ended_target_swaps(pcbnew, board, single_ended_target_swap_info):
    """Apply single-ended target swaps: stub segments/vias and pads between two nets."""
    for swap in single_ended_target_swap_info:
        moves = []
        for positions, old_net, new_net in (
                (swap['n1_positions'], swap['n1_net_id'], swap['n2_net_id']),
                (swap['n2_positions'], swap['n2_net_id'], swap['n1_net_id'])):
            for item in _collect_items_at(pcbnew, board, positions, old_net, want_via=False):
                moves.append((item, new_net))
            for item in _collect_items_at(pcbnew, board, positions, old_net, want_via=True):
                moves.append((item, new_net))
        for item, new_net in moves:
            item.SetNetCode(new_net)

        if swap.get('n1_pad') and swap.get('n2_pad'):
            _swap_pad_nets(board, swap['n1_pad'], swap['n2_pad'])
        print(f"  Target swap applied: {swap.get('n1_name', '?')} <-> {swap.get('n2_name', '?')}"
              f" ({len(moves)} items)")


def _apply_segment_layer_mods(pcbnew, board, segment_mods):
    """Apply stub layer-switch modifications to existing board tracks."""
    count = 0
    for mod in segment_mods:
        # #340 via-reuse connector: an ADDED segment, not a layer change --
        # the engine's writer path skips these records and emits the copper;
        # the GUI must CREATE the track (indexing mod['start'] raised
        # KeyError('start') and aborted the apply midway, leaving the live
        # board half-modified).
        seg = mod.get('added_seg')
        if seg is not None:
            track = pcbnew.PCB_TRACK(board)
            track.SetStart(pcbnew.VECTOR2I(
                mm_to_iu(seg.start_x), mm_to_iu(seg.start_y)))
            track.SetEnd(pcbnew.VECTOR2I(
                mm_to_iu(seg.end_x), mm_to_iu(seg.end_y)))
            track.SetWidth(mm_to_iu(seg.width))
            track.SetLayer(board.GetLayerID(seg.layer))
            track.SetNetCode(mod.get('net_id', seg.net_id))
            board.Add(track)
            count += 1
            continue
        start_key = pos_key(mod['start'][0], mod['start'][1])
        end_key = pos_key(mod['end'][0], mod['end'][1])
        net_id = mod['net_id']
        old_layer_id = board.GetLayerID(mod['old_layer']) if mod.get('old_layer') else None
        new_layer_id = board.GetLayerID(mod['new_layer'])

        def matches(item, require_net):
            if item.Type() == pcbnew.PCB_VIA_T:
                return False
            if require_net and item.GetNetCode() != net_id:
                return False
            if old_layer_id is not None and item.GetLayer() != old_layer_id:
                return False
            s = _to_mm_key(pcbnew, item.GetStart())
            e = _to_mm_key(pcbnew, item.GetEnd())
            return (s, e) == (start_key, end_key) or (s, e) == (end_key, start_key)

        # Prefer a net-matched segment; fall back to coordinates only (net IDs
        # may have changed due to target/polarity swaps, matching file writer)
        target = next((t for t in board.GetTracks() if matches(t, require_net=True)), None)
        if target is None:
            target = next((t for t in board.GetTracks() if matches(t, require_net=False)), None)
        if target is not None:
            target.SetLayer(new_layer_id)
            # A move under a per-layer width rule re-widths the copper
            # (#2084), as kicad_writer.modify_segment_layers rewrites the
            # file's width. Mods apply in order, so a chain ends at its last
            # re-width, the writer's rule.
            if 'new_width' in mod:
                target.SetWidth(mm_to_iu(mod['new_width']))
            count += 1
    if segment_mods:
        print(f"  Applied {count}/{len(segment_mods)} segment layer modifications")
    return count


def _apply_polarity_swaps(pcbnew, board, pad_swaps):
    """Apply polarity fixes: swap P/N pad nets and their stub segment/via nets."""
    for swap in pad_swaps:
        pad_p = swap['pad_p']
        pad_n = swap['pad_n']
        p_net_id = swap['p_net_id']
        n_net_id = swap['n_net_id']

        _swap_pad_nets(board, pad_p, pad_n)
        print(f"  Polarity swap applied: {pad_p.component_ref}:{pad_p.pad_number} <-> "
              f"{pad_n.component_ref}:{pad_n.pad_number}")

        p_positions = swap.get('p_stub_positions') or set()
        n_positions = swap.get('n_stub_positions') or set()

        # Collect both directions before mutating to avoid double-swapping
        moves = []
        for positions, old_net, new_net in ((p_positions, p_net_id, n_net_id),
                                            (n_positions, n_net_id, p_net_id)):
            for item in _collect_items_at(pcbnew, board, positions, old_net, want_via=False):
                moves.append((item, new_net))
            for item in _collect_items_at(pcbnew, board, positions, old_net, want_via=True):
                moves.append((item, new_net))
        for item, new_net in moves:
            item.SetNetCode(new_net)
        if moves:
            print(f"    Stubs: swapped {len(moves)} segments/vias")


def apply_swaps_to_board(board, results_data):
    """Apply target swaps, segment layer modifications, and polarity swaps to
    the live pcbnew board. Mirrors write_routed_output's order of operations."""
    import pcbnew

    target_swap_info = results_data.get('target_swap_info') or []
    single_ended_swaps = results_data.get('single_ended_target_swap_info') or []
    segment_mods = results_data.get('all_segment_modifications') or []
    pad_swaps = results_data.get('pad_swaps') or []

    if target_swap_info:
        _apply_target_swaps(pcbnew, board, target_swap_info)
    if single_ended_swaps:
        _apply_single_ended_target_swaps(pcbnew, board, single_ended_swaps)
    if segment_mods:
        _apply_segment_layer_mods(pcbnew, board, segment_mods)
    if pad_swaps:
        _apply_polarity_swaps(pcbnew, board, pad_swaps)

    return bool(target_swap_info or single_ended_swaps or segment_mods or pad_swaps)
