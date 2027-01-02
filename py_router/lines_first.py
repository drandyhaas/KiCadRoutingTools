"""THE LINES LAID BEFORE THEIR CHIP'S FAN-OUT: a crystal's, and those from a radio's pin to its antenna.

A fan-out leads every pin of a chip out to a boundary round it, all lanes together, each to the place its destination asks for. A crystal stands inside that boundary, as near its
two pins as its designer could bring it: its lanes went past it, the lanes of the pins beside them dived in front of it, and the router then had to bring the two lines back across
one another. Of 92 crystal lines with a via where the designer has none, 81 began at a chip that had been fanned out. A radio line was led out as thin as any other pin's.

So both fan-outs (qfn_fanout, bga_fanout) ask here first (with_them). `lay` finds the lines of the part, each whole, through its matching parts to the antenna, on the chip's own side and
with no via, by the plan of the route step (plan_together, in a box round the lines: box_plan) on the board as it stands, and the fan-out finds their copper there: a pin with its way
out gets no lane, and the others' lanes keep off it. A radio line is as wide as its ohms ask where there is room (crystals_and_antennas.feed_widths).

THE OTHER PINS KEEP THEIR WAY OUT: the ground straight ahead of every pin that goes somewhere, two vias deep, is shut to the lines; for a line with no way so, one via deep. (A line
along the row of pins, a track's width before them, shut two of them in.) So it is at both ends of a line that goes from one chip to another: a radio line as wide as three pins covered
the ways out beside its own there. A pin that this fan-out leaves alone and that stands beside the part's own thermal pad, of the same net, joins that and needs no way.

WHO LAYS WHAT. A line with no such way, or only one that goes farther round than the route step pays for a via (99 of a hundred of the designers' lines go no farther), is not laid
here, nor one with pads on both faces of the board. The fan-out leads its pin out as any other, and the route step, which asks for the lines of its own nets, holds its ground before
any other net is routed (held_first). A line laid here is joined when that step begins, and none of its nets. An oscillator drives its line, often all over the board: that one is a net
like any other, here and there (crystals_and_antennas.swinging).
"""
import copy
import math


#: {chip: [net names]}: the lines its last fan-out laid whole, for the step's summary (`whole_lines`)
LAID = {}


def _mouths(footprint, pcb_data, mine, layer, track, deep, keep, asked):
    """a track straight out of each pin of the part that goes somewhere and is none of the nets MINE, DEEP mm past its end, shorter where a pad of those nets stands within KEEP of it.
    None of a pin that the fan-out leaves alone (ASKED(net) False) and that joins the part's own thermal pad"""
    from check_drc import point_to_pad_distance
    from kicad_parser import Segment
    from plan_together import LARGE
    ends, out = [q for n in mine for q in pcb_data.pads_by_net.get(n, ())], []
    for p in footprint.pads:
        long, short = max(p.size_x, p.size_y), min(p.size_x, p.size_y)
        if not asked(p.net_id) and any(q.net_id == p.net_id and q.size_x * q.size_y >= LARGE * long * short for q in footprint.pads):
            continue
        if p.net_id in mine or len(pcb_data.pads_by_net.get(p.net_id, ())) < 2 or not p.net_id or long < 1.2 * short or layer not in p.layers and '*.Cu' not in p.layers:
            continue
        turn = math.radians(-(getattr(p, 'rect_rotation', 0) or 0) + (0 if p.size_x > p.size_y else 90))
        dx, dy = math.cos(turn), math.sin(turn)
        if (p.global_x - footprint.x) * dx + (p.global_y - footprint.y) * dy < 0:
            dx, dy = -dx, -dy
        far, step = long / 2 + deep, track / 2
        while far > long / 2 and any(point_to_pad_distance(p.global_x + dx * far, p.global_y + dy * far, q) < keep for q in ends):
            far -= step
        if far > long / 2:
            out.append(Segment(start_x=p.global_x, start_y=p.global_y, end_x=p.global_x + dx * far, end_y=p.global_y + dy * far, width=track, layer=layer, net_id=p.net_id))
    return out


def lines_of(footprint, pcb_data, radio=True):
    """[net ids]: the lines of the crystals that swing on this chip -- no oscillator's: a part with a supply --, and with RADIO of the radio lines that end at a pin of it, whole, through
    their matching parts to the antenna (crystals_and_antennas: the board's record first)"""
    from crystals_and_antennas import antennas, swinging
    ids, own = {n.name: i for i, n in pcb_data.nets.items() if n.name}, {p.net_name for p in footprint.pads}
    rows = [r for r in swinging(pcb_data) if own.intersection(r.get('nets') or ())]
    rows += [r for r in antennas(pcb_data) if own.intersection(r.get('nets') or ())] if radio else []
    return [ids[n] for n in dict.fromkeys(n for r in rows for n in r['nets']) if n in ids]


def with_no_fanout(pcb_data, fanned=()):
    """{chip: [net names]}: the lines of the crystals at the chips that no step fans out (none of FANNED), those with all their pads on the chip's own face. A chain asks such a chip's
    fan-out for these nets alone before it lays differential pairs: a pair went between the crystal and its chip, and the crystal's lines dived under it"""
    from crystals_and_antennas import swinging
    out = {}
    for ref in sorted({r['chip'] for r in swinging(pcb_data) if r.get('chip') in pcb_data.footprints} - set(fanned)):
        side = pcb_data.footprints[ref].layer
        nets = [pcb_data.nets[n].name for n in lines_of(pcb_data.footprints[ref], pcb_data, radio=False) if len(pcb_data.pads_by_net.get(n, ())) > 1
                and all(side in p.layers or '*.Cu' in p.layers for p in pcb_data.pads_by_net[n])]
        if nets:
            out[ref] = nets
    return out


def lay(footprint, pcb_data, track_width, clearance, via_size, via_drill, grid_step=0.0, classes=dict, asked=lambda net: True, edge=0.0):
    """[the tracks (kicad_parser.Segment) of the lines of this chip that go before its fan-out], each line whole, none of a net that has copper already or that ASKED(net) leaves
    out; PCB_DATA is left as it is. CLASSES() -> {net id: its class's clearance}; EDGE: how far copper keeps from the board's edge, 0 as far as the board asks"""
    lines = lines_of(footprint, pcb_data)
    if not lines:
        return []
    from box_plan import draw_wide, replan_in_box
    from check_drc import laid_copper_edge_clearance
    from connectivity import get_net_mst_segments
    from crystals_and_antennas import a_coax_socket, copper_pads, feed_widths
    from kicad_dru import install_layer_clearances, install_track_clearances
    from kicad_parser import plane_net_ids
    from net_keepouts import attach
    from plan_together import WIN_MM, net_pieces
    from routing_config import REFERENCE_GRID_STEP, GridRouteConfig
    import rules_said
    side, poured = footprint.layer, plane_net_ids(pcb_data)
    had = {s.net_id for s in pcb_data.segments} | {v.net_id for v in pcb_data.vias}
    nets = [n for n in lines if n not in had and n not in poured and asked(n) and len(pcb_data.pads_by_net.get(n, ())) > 1
            and all(side in p.layers or '*.Cu' in p.layers for p in pcb_data.pads_by_net[n])]
    if not nets:
        return []
    config = GridRouteConfig(layers=[side], track_width=track_width, clearance=clearance, via_size=via_size, via_drill=via_drill, grid_step=grid_step or 0.1,
                             board_edge_clearance=edge or laid_copper_edge_clearance(pcb_data, clearance))
    config.net_clearances = {int(n): float(c) for n, c in classes().items()}
    config.net_track_widths = feed_widths(pcb_data, nets)
    config.feed_nets = frozenset(config.net_track_widths)
    pads = [p for n in nets for p in pcb_data.pads_by_net[n]]
    # (the chips at the lines' other ends: what their fan-outs will leave alone nobody knows yet, but the pins beside a thermal pad of their net)
    ends = {ref: pcb_data.footprints[ref] for ref in sorted({p.component_ref for p in pads} - {footprint.reference}) if ref in pcb_data.footprints}
    ends = [fp for ref, fp in ends.items() if fp.layer == side and len(copper_pads(fp)) > 4 and not a_coax_socket(ref, fp)]
    box = (min(p.global_x for p in pads) - WIN_MM, min(p.global_y for p in pads) - WIN_MM, max(p.global_x for p in pads) + WIN_MM, max(p.global_y for p in pads) + WIN_MM)
    laid = {}
    for vias in (2, 1):
        left = [n for n in nets if n not in laid]
        if not left:
            break
        view = copy.copy(pcb_data)
        kept = [s for fp in [footprint, *ends] for s in _mouths(fp, pcb_data, set(nets), side, track_width, vias * (via_size + clearance), clearance + track_width,
                                                                asked if fp is footprint else lambda net: False)]
        view.segments = list(pcb_data.segments) + [s for its in laid.values() for s in its] + kept
        view._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + vias
        with rules_said.quietly():
            install_layer_clearances(config, None, None, view, net_keepouts=True)
            install_track_clearances(config, None, None, view, routed_net_ids=left)
        attach(view, getattr(config.rules, 'net_keepouts', None))
        old = {id(s) for s in view.segments}
        replan_in_box(view, config, left, box, config.net_clearances, lambda item: False)
        draw_wide(view, config, left, lambda s: id(s) not in old)
        for n in left:
            its = [s for s in view.segments if s.net_id == n and id(s) not in old]
            farthest = sum(math.dist(*q) for q in get_net_mst_segments(pcb_data, n)) + config.via_cost * REFERENCE_GRID_STEP
            if its and len(net_pieces(pcb_data, n, [side], its, [])) == 1 and sum(math.dist((s.start_x, s.start_y), (s.end_x, s.end_y)) for s in its) <= farthest:
                laid[n] = its
    whole = [n for n in nets if n in laid]
    if whole:
        print(f"  {len(whole)} of {len(nets)} line(s) of a crystal or a radio laid before the pins are led out, on {side} and with no via: "
              + ', '.join(pcb_data.nets[n].name for n in whole))
    return [s for n in whole for s in laid[n]]


def with_them(footprint, pcb_data, sizes, fan):
    """FAN(the board, the nets whose lines are on it), a fan-out of the chip -> (tracks, vias, ..), asked on the board with these lines laid, their tracks among those it returns.
    SIZES: the fan-out's arguments by name. None is laid of a net its filter leaves out, nor on a via span"""
    from area_clearance import part_region_floors
    from list_nets import fab_floors
    from net_queries import board_net_names, matches_net_filter
    from qfn_fanout import resolve_class_clearances
    asked, names = sizes.get('net_filter'), board_net_names(pcb_data)
    # (no track narrower than the fab draws one, as the fan-outs hold their own)
    track = max(sizes['track_width'], fab_floors(len(pcb_data.board_info.copper_layers) or 2).get('track_width', 0.0))
    # (...and none nearer or narrower than a rule of the board lets copper be in the chip's courtyard, as its escape is drawn)
    clearance, track, _said = part_region_floors(pcb_data, footprint, [footprint.layer], sizes['clearance'], track)
    first = [] if sizes.get('via_span') else lay(
        footprint, pcb_data, track, clearance, sizes['via_size'], sizes['via_drill'], sizes.get('grid_step') or 0.0,
        lambda: resolve_class_clearances(pcb_data, sizes.get('net_clearances'), sizes.get('clearance_ceiling'))[0],
        lambda net: not asked or net in pcb_data.nets and matches_net_filter(pcb_data.nets[net].name, asked, names), sizes.get('board_edge_clearance') or 0.0)
    LAID[footprint.reference] = sorted({pcb_data.nets[s.net_id].name for s in first})
    if not first:
        return fan(pcb_data, set())
    board = copy.copy(pcb_data)
    board.segments = list(pcb_data.segments) + first
    board._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
    tracks, *rest = fan(board, {s.net_id for s in first})
    return ([{'start': (s.start_x, s.start_y), 'end': (s.end_x, s.end_y), 'width': s.width, 'layer': s.layer, 'net_id': s.net_id} for s in first] + list(tracks), *rest)
