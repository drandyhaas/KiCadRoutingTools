"""THE RULES THAT A STEP ON THE FINISHED BOARD HOLDS TO, read off the board in one place: `rules_of`.

The last steps -- supplies poured beneath (supply_blocks), tracks pulled straight, lengths matched, patches at a converter, the ground poured last with the vias
in its pads, the ties between its layers -- lay copper that no step looks at again, and none of them writes the project: KiCad grades it by the project as it stands
beside the board. Each had put its rules together by itself, and each had left out another one. What a rule asks belongs here, and a step asks no other place:

- the CLEARANCE of the Default net class, of every other class (`net_clearances`), and of the board's own rules file (.kicad_dru) by layer, by class and by kind;
- COPPER TO A HOLE, the board's min_hole_clearance (KiCad's own 0.25 mm where the project is silent). A ring narrower than that less the clearance leaves its hole nearer
  to other copper than KiCad lets pass, where the copper itself keeps its distance: `via_hole_clearance` for the via that is laid, `plated_hole_clearance` for the holes that are there;
- HOLE TO HOLE, and copper to the EDGE of the board (`board_edge`);
- how far a via stays from the PADS OF ITS OWN NET, where the board has that on record (`same_net_pad_clearance`): then none goes into a pad;
- what is closed to tracks, to vias or to one net (net_keepouts), and the design brief's bands (keep_away).

A BOARD THAT KEEPS ITS OWN RULES (autoroute.py --board-rules) ships with its project untouched. There the project may not say what KiCad grades: where it is silent on the
edge KiCad asks 0.5 mm. So such a step is told the clearance (`CLEARANCE_HELP`), and with it that the board's rules hold as KiCad has them (fab_tiers.keep_board_rules).
"""
import routing_defaults as RD

#: What `--clearance` is to a step on the finished board
CLEARANCE_HELP = ("the Default net class's clearance (default: the project's, which a step before that narrowed one net has written down to "
                  "that net's): for a board that keeps its own rules, theirs, Board Setup's copper-to-hole distance with it")


def board_edge(board):
    """(mm) how far copper stays from the edge of the board in the file BOARD: by its project and the fab, or as KiCad grades it where the board keeps its own rules"""
    from fix_kicad_drc_settings import effective_board_edge_clearance
    return effective_board_edge_clearance(board, 0.0) if board else 0.0


def rules_of(pcb, board, clearance=None):
    """The config that holds copper on the finished board PCB, read from the file BOARD, to all that the route step holds it to. CLEARANCE: the Default
    class's, where the project may say less: a step before that narrowed one net has written it down for all (#1160). Given, the board
    keeps its own rules, all of them (fab_tiers.keeps_board_rules)"""
    from fab_tiers import keep_board_rules, own_rule_floor
    from keep_away import normalize_keep_away_specs, resolve_keep_away
    from kicad_dru import install_layer_clearances, install_track_clearances
    from list_nets import board_default_netclass_clearance, board_floor, net_clearance_map_by_id, read_design_rules
    from net_keepouts import attach
    from plane_fill_model import kicad_fill_hole_clearance
    from protected_nets import read_snpc_for_pcb_data
    from routing_config import GridRouteConfig
    if clearance:
        clearance = keep_board_rules(board, clearance)
    config = GridRouteConfig(
        clearance=clearance or own_rule_floor('clearance') or board_default_netclass_clearance(board) or RD.CLEARANCE, layers=list(pcb.board_info.copper_layers),
        board_edge_clearance=board_edge(board), hole_to_hole_clearance=board_floor(board, 'hole_to_hole', None, RD.HOLE_TO_HOLE_CLEARANCE)[0])
    config.net_clearances = net_clearance_map_by_id(board, {i: n.name for i, n in pcb.nets.items() if n.name}) or {}
    rules = read_design_rules(board) or {}
    config.plated_hole_clearance = (rules.get('constraints') or {}).get('min_hole_clearance') or 0.0
    config.via_hole_clearance = kicad_fill_hole_clearance(pcb, board)
    config.same_net_pad_clearance = read_snpc_for_pcb_data(pcb, board)
    # (what a way out of a pad that still waits takes)
    stock = (rules.get('classes') or {}).get('Default') or {}
    config.track_width, config.via_size = stock.get('track_width') or RD.TRACK_WIDTH, stock.get('via_diameter') or RD.VIA_SIZE
    config.keep_away = normalize_keep_away_specs(resolve_keep_away(None, board, pcb, announce=False) or ())
    config.keep_away_free, config.keep_away_cost = RD.KEEP_AWAY_FREE, RD.KEEP_AWAY_COST
    install_layer_clearances(config, None, board, pcb, net_keepouts=True)
    install_track_clearances(config, None, board, pcb)          # (and the rules between classes and kinds of copper)
    attach(pcb, getattr(getattr(config, 'rules', None), 'net_keepouts', None))
    return config
