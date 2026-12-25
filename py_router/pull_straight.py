"""The stairs taken out of a finished board's tracks.

    python3 py_router/pull_straight.py IN.kicad_pcb OUT.kicad_pcb [--given BOARD]

A lane that goes along and aside is drawn in small steps wherever others lie beside it: each kept to the room there was when it
was laid, and stepped where its neighbour stepped. A straight run and a diagonal are as long, and that is how a designer draws
it. The route step's smoothing (pcb_modification.smooth_octolinear_chains) takes such steps out of the tracks it has laid
itself, asking each once: the neighbour that stood in the way may move after it was asked, and what a step before it laid, the
bus step's lanes above all, is never asked. Here every net is laid and none needs the room any more:

- every track of a signal net is asked, again and again until none moves: the outermost lane of a bus has room first, then
  the next;
- a way is changed for one that is shorter, or as long with fewer corners, at 0, 45 and 90 degrees, clear of all that the
  router keeps clear of (pcb_modification.track_clears_fn), and that parts no other net's pour from a pad;
- vias, pads and joints stay where they are, and so does the copper whose shape was asked for: the tracks of the board the run
  was GIVEN, locked or held ones among them, both nets of a pair, matched groups and nets of a declared impedance
  (protected_nets), a net with a pour, and one that a length or skew rule of the board holds and that keeps to it now. A lock
  the GIVEN board has not is the run's own, on a lane the later steps are to leave where it is: the lane is pulled, and what
  comes for it is locked as it was. Without --given every lock is the user's.
"""
import json
import math
import os
import sys

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: Times every track is asked at most. (Until none moves took 4 to 9 on boards of up to 460 nets.)
ROUNDS = 12

#: Why protected_nets holds a net whose way is to be kept but whose shape nobody asked for: a lane of the bus step
LANES = ('bus', 'router bus')


def rules_of(pcb, board):
    """The config that holds a track of PCB, read from the file BOARD, to all that the route step holds it to"""
    import routing_defaults as RD
    from fix_kicad_drc_settings import fab_edge_floor, read_project_edge_clearance
    from kicad_dru import install_layer_clearances
    from keep_away import normalize_keep_away_specs, resolve_keep_away
    from list_nets import board_default_netclass_clearance, net_clearance_map_by_id
    from net_keepouts import attach
    from routing_config import GridRouteConfig
    config = GridRouteConfig(
        clearance=board_default_netclass_clearance(board) or RD.CLEARANCE, layers=list(pcb.board_info.copper_layers),
        board_edge_clearance=max(read_project_edge_clearance(board) or 0.0, fab_edge_floor(board)))
    config.net_clearances = net_clearance_map_by_id(board, {i: n.name for i, n in pcb.nets.items() if n.name}) or {}
    config.keep_away = normalize_keep_away_specs(resolve_keep_away(None, board, pcb, announce=False) or ())
    config.keep_away_free, config.keep_away_cost = RD.KEEP_AWAY_FREE, RD.KEEP_AWAY_COST
    install_layer_clearances(config, None, board, pcb, net_keepouts=True)
    attach(pcb, getattr(getattr(config, 'rules', None), 'net_keepouts', None))
    return config


def left_alone(pcb, board):
    """{net id: why its tracks stay as they are} (the module's text)"""
    from check_drc import _length_rule_pass, _pair_rule_pass
    from cleanup_pipeline import _length_window_net_ids, _skew_bound_net_ids
    from kicad_parser import pour_zones
    from net_queries import find_differential_pairs
    from protected_nets import impedance_reapplies, read_for_pcb_data, read_impedance_for_pcb_data
    out = {z.net_id: 'a pour' for z in pour_zones(pcb.zones)}
    broken = []
    for grade in (_length_rule_pass, _pair_rule_pass):
        grade(board, pcb, None, broken, True)
    broken = {v.get('net1') for v in broken}
    out.update((i, 'a length or skew rule') for i in _skew_bound_net_ids(pcb) | _length_window_net_ids(pcb)
               if pcb.nets[i].name not in broken)
    out.update((i, 'a pair') for q in find_differential_pairs(pcb, ['*']).values() for i in (q.p_net_id, q.n_net_id))
    kept = {n for n, why in read_for_pcb_data(pcb, board).items() if why not in LANES}
    kept |= {n for n, spec in read_impedance_for_pcb_data(pcb, board).items() if impedance_reapplies(spec)}
    out.update((i, 'matched or of a declared impedance') for i, n in pcb.nets.items() if n.name in kept)
    return out


def corners(segments):
    """How many corners the tracks SEGMENTS have: two that meet end to end on a layer, no third one there, in different directions"""
    at = {}
    for s in segments:
        for x, y, u, v in ((s.start_x, s.start_y, s.end_x, s.end_y), (s.end_x, s.end_y, s.start_x, s.start_y)):
            if math.hypot(u - x, v - y) > 1e-6:
                at.setdefault((s.net_id, s.layer, round(x, 3), round(y, 3)), []).append(math.atan2(v - y, u - x))
    return sum(len(a) == 2 and abs(math.pi - abs(a[0] - a[1]) % (2 * math.pi)) > math.radians(3) for a in at.values())


def pull(pcb, board, given=None):
    """(the tracks of PCB, read from the file BOARD, that go; those that come for them; what was done), the tracks that the
    board GIVEN has as well left as they are"""
    from collections import Counter
    from improvement_gate import copper_item_key
    from pcb_modification import smooth_octolinear_chains
    config, alone = rules_of(pcb, board), left_alone(pcb, board)
    name = lambda b, s: b.nets[s.net_id].name if s.net_id in b.nets else ''                                 # noqa: E731
    drawn = Counter((name(given, s), copper_item_key(s)) for s in given.segments) if given else Counter()
    free = []
    for s in pcb.segments:
        key = name(pcb, s), copper_item_key(s)
        if drawn[key] > 0:
            drawn[key] -= 1
        elif s.net_id and s.net_id not in alone and not s.graphic and not getattr(s, 'arc', 0) and not s.held_by \
                and (given or not s.locked):
            free.append(s)
    was, nets = list(pcb.segments), {s.net_id for s in free}
    before, laid = corners(was), [{'new_segments': free}]
    spans, rounds = 0, 0
    while rounds < ROUNDS:
        _n, _nets, _gone, _new, said = smooth_octolinear_chains(
            laid, pcb, nets, clearance=config.clearance, keep_input_copper=True, net_clearances=config.net_clearances,
            board_edge_clearance=config.board_edge_clearance, config=config)
        rounds += 1
        spans += said['spans']
        if not said['spans']:
            break
    old, now = {id(s) for s in was}, {id(s) for s in pcb.segments}
    gone, new = [s for s in was if id(s) not in now], [s for s in pcb.segments if id(s) not in old]
    fast = {(s.net_id, s.layer) for s in gone if s.locked}
    for s in new:
        s.locked = (s.net_id, s.layer) in fast
    mm = lambda ss: sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in ss)                   # noqa: E731
    return gone, new, {'nets': len({s.net_id for s in new}), 'of': len(nets), 'corners': [before, corners(pcb.segments)],
                       'saved_mm': round(mm(gone) - mm(new), 2) + 0.0, 'rounds': rounds, 'spans': spans,
                       'left': dict(sorted(Counter(alone.values()).items()))}


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    import shutil
    from copy_board import copy_siblings
    from kicad_parser import board_uses_name_nets, parse_kicad_pcb
    from kicad_writer import generate_segment_sexpr
    from route import _strip_written_copper
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--given', metavar='BOARD', help='the board the run was given: a track it has as well stays as it is')
    args = p.parse_args()
    pcb = parse_kicad_pcb(args.input)
    gone, new, said = pull(pcb, args.input, parse_kicad_pcb(args.given) if args.given else None)
    if os.path.abspath(args.output) != os.path.abspath(args.input):
        shutil.copyfile(args.input, args.output)
        copy_siblings(args.input, args.output)
    if gone:
        names, missed = {i: n.name for i, n in pcb.nets.items()}, []
        _strip_written_copper(args.output, gone, [], names, match_width=True, unmatched_out=missed)
        if missed:
            print(f'ERROR: {len(missed)} track(s) to take out are not in the file', file=sys.stderr)
            return 1
        with open(args.output, encoding='utf-8', newline='') as f:
            text = f.read()
        named = board_uses_name_nets(text)
        add = '\n'.join(generate_segment_sexpr((s.start_x, s.start_y), (s.end_x, s.end_y), s.width, s.layer, s.net_id,
                                               names[s.net_id] if named else None).replace(
                                                   '(layer ', '(locked yes)\n\t\t(layer ' if s.locked else '(layer ', 1) for s in new)
        end = text.rstrip().rindex(')')
        with open(args.output, 'w', encoding='utf-8', newline='') as f:
            f.write(text[:end].rstrip() + '\n' + add + '\n' + text[end:])
    a, b = said['corners']
    print(f"  Pulled straight: {said['nets']} of {said['of']} net(s), corners {a} -> {b}, {said['saved_mm']:g} mm less track, in "
          f"{said['rounds']} round(s)" + ('; left alone: ' + ', '.join(f'{n} net(s) with {w}' for w, n in said['left'].items())
                                          if said['left'] else ''))
    print('JSON_SUMMARY: ' + json.dumps(said), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
