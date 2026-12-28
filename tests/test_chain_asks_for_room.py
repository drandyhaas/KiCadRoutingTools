#!/usr/bin/env python3
"""A pair of several terminals takes up the laid pair that shuts it in.

A pair of two terminals whose way is blocked takes up the net in its way, is
laid, and the other is laid again (route_diff_pairs). A pair of three and more
-- a connector, an ESD part, a chip: HDMI, USB -- goes through
route_multipoint_diff_pair, which had no such step: one HDMI pair, laid second,
stood shut in behind its neighbour and was left for two single lines, though
both have a way when it is laid first.

A synthetic board, one routing layer: the pair CHAIN runs from U1 through D1 to
J1, the pair ACROSS from the upper edge of the board to the lower one, either
straight across the other's way, or round J1. ACROSS is laid first, straight.

  1. ACROSS is taken up for CHAIN and laid again round J1: both coupled, both
     whole.
  2. The same with a wall between D1 and J1 that no step may move: CHAIN has no
     way without ACROSS either, whose copper is back exactly as it was laid.
  3. The same without the wall, J1 much further off: ACROSS would have to go
     round by far more than CHAIN gains, so it keeps its way as well.
  4. It asks when every pair has had its turn: at its own, the room it made was
     the ground of the pairs after it. What has a way by then is laid with
     nothing taken up, if that asks for less than two single lines. Each is asked
     once, and none after a cancel.
  5. What was taken up is laid again as if no net had contested the ground: with
     that price it went round its own row, still free.
  6. Only a leg whose search ended for want of room asks: one that ran out of
     steps has no single neighbour to blame.

    python3 -X utf8 tests/test_chain_asks_for_room.py
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile
import types

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path[:0] = [os.path.join(REPO, 'py_router'), os.path.join(REPO, 'rust_router')]
from kicad_parser import parse_kicad_pcb  # noqa: E402

NETS = ['', 'ACROSS_P', 'ACROSS_N', 'CHAIN_P', 'CHAIN_N', 'W', 'LAST_P', 'LAST_N']
FAILS = []


def check(name, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def board(path, wall, end=34):
    """END: where J1 stands, in x"""
    out = ['(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")',
           ' (general (thickness 1.6)) (paper "A4")',
           ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))',
           ' (setup (pad_to_mask_clearance 0))'] + [f' (net {i} "{n}")' for i, n in enumerate(NETS)]
    # (each part two pads, P and N: one above the other for CHAIN, side by side for ACROSS)
    for ref, x, y, pair, turned in (('U1', 0.8, 18, 'CHAIN', 0), ('D1', 20, 18, 'CHAIN', 0), ('J1', end, 18, 'CHAIN', 0),
                                    ('U2', 27, 0.7, 'ACROSS', 1), ('J2', 27, 35.3, 'ACROSS', 1),
                                    ('U3', 4, 30, 'LAST', 0), ('J3', 16, 30, 'LAST', 0)):
        pads = ''.join(f'  (pad "{i}" smd rect (at {q * turned} {q * (1 - turned)}) (size 0.4 0.4) (layers "F.Cu" "F.Mask") '
                       f'(net {NETS.index(n)} "{n}"))\n' for i, q, n in ((1, -0.4, pair + '_P'), (2, 0.4, pair + '_N')))
        out.append(f' (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y})\n'
                   f'  (property "Reference" "{ref}" (at 0 -2) (layer "F.Mask"))\n{pads})')
    if wall:
        out.append(f' (segment (start 31 0.4) (end 31 35.6) (width 0.3) (layer "F.Cu") (net {NETS.index("W")}) (uuid "w"))')
    out.append(f' (gr_rect (start 0 0) (end {end + 10} 36) (stroke (width 0.1) (type solid)) (fill no) (layer "Edge.Cuts") (uuid "e")))')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('\n'.join(out) + '\n')
    return path


def laid(td, tag, wall, *nets, **more):
    """(what the step says of each pair, the copper of each net, its log)"""
    out = os.path.join(td, f'{tag}.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route_diff.py'),
                        board(os.path.join(td, f'{tag}_in.kicad_pcb'), wall, **more), out, '--nets', *nets,
                        '--ordering', 'original', '--layers', 'F.Cu', '--track-width', '0.15', '--diff-pair-gap', '0.15',
                        '--clearance', '0.15', '--via-size', '0.5', '--via-drill', '0.3', '--no-gnd-vias'],
                       capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=REPO)
    said = re.findall(r'^JSON_SUMMARY: (\{.*\})', r.stdout, re.M)
    if r.returncode or not said:
        raise SystemExit(f'route_diff failed ({r.returncode}):\n{(r.stdout + r.stderr)[-1500:]}')
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(out if os.path.exists(out) else os.path.join(td, f'{tag}_in.kicad_pcb'))
    copper = {}
    for s in pcb.segments:
        copper.setdefault(pcb.nets[s.net_id].name, set()).add(
            tuple(sorted(((round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))))))
    return {q['pair']: q for q in json.loads(said[-1])['pair_reports']}, copper, r.stdout


def with_a_way(asks, lines):
    """(what a pair gets that has a way of ASKS mm at once when it is asked again, two single lines asking for LINES; the nets taken up)"""
    import diff_pair_loop as L
    real, taken = {n: getattr(L, n) for n in ('_route_chain', 'way_asked_mm', 'two_single_lines_mm', 'pair_frame', 'rip_up_net')}, []
    pair = types.SimpleNamespace(p_net_id=3, n_net_id=4)
    state = types.SimpleNamespace(
        pcb_data=None, config=types.SimpleNamespace(max_rip_up_count=3), pair_diagnostics={}, diff_pair_single_ended_nets={3: 'CHAIN_P'},
        polarity_swapped_pairs=set(), pad_swaps=[], chain_blocked=None, routed_results={}, ripup_success_pairs=set(), **dict.fromkeys(
            ('routed_net_ids', 'routed_net_paths', 'diff_pair_by_net_id', 'remaining_net_ids', 'results', 'track_proximity_cache', 'working_obstacles',
             'net_obstacles_cache', 'ripped_route_layer_costs', 'ripped_route_via_positions', 'layer_map')))
    L._route_chain = lambda *a: (['leg'], {'laid': True}, [])
    L.way_asked_mm, L.two_single_lines_mm = lambda *a: asks, lambda *a: lines
    L.pair_frame = lambda state, pair: types.SimpleNamespace(config=state.config)
    L.rip_up_net = lambda net_id, *a, **k: taken.append(net_id)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            got = L._room_for_chain(state, pair, 'CHAIN', [])
    finally:
        for n, f in real.items():
            setattr(L, n, f)
    check('...the pair\'s own record as it was where it is left', got or state.diff_pair_single_ended_nets == {3: 'CHAIN_P'}, state.diff_pair_single_ended_nets)
    return got, taken


def asked_of(cancelled):
    """the pairs that are asked, of one recorded twice, one that has its copper by then and one more"""
    import diff_pair_loop as L
    real, asked = (L._room_for_chain, L.get_diff_pair_terminals), []
    pairs = [(n, types.SimpleNamespace(p_net_id=i, n_net_id=i + 1)) for n, i in (('CHAIN', 1), ('CHAIN', 1), ('LAID', 3), ('MORE', 5))]
    L._room_for_chain, L.get_diff_pair_terminals = lambda state, pair, name, terminals: asked.append(name), lambda *a: []
    try:
        got = L.make_room(types.SimpleNamespace(shut_in_pairs=pairs, routed_results={3: {}}, pcb_data=None, cancel_check=lambda: cancelled))
    finally:
        L._room_for_chain, L.get_diff_pair_terminals = real
    return asked, got


def prices(shut_in=1):
    """the number of cells priced as contested: before; at each search of the pair that asks, SHUT_IN of them finding none; as what was taken
    up is laid again; afterwards"""
    import diff_pair_loop as L
    import history_congestion as H
    names = ('_route_chain', 'way_asked_mm', 'two_single_lines_mm', 'pair_frame', 'rip_up_net', 'analyze_frontier_blocking', 'rip_refusal', 'route_diff_pairs')
    real, cells, config = {n: getattr(L, n) for n in names}, [], types.SimpleNamespace(max_rip_up_count=3, diff_pair_gap=0.1)
    pair, other = (types.SimpleNamespace(p_net_id=i, n_net_id=i + 1) for i in (3, 1))
    state = types.SimpleNamespace(
        pcb_data=None, config=config, pair_diagnostics={}, diff_pair_single_ended_nets={}, polarity_swapped_pairs=set(), pad_swaps=[], chain_blocked=None,
        routed_results={1: {}}, diff_pair_by_net_id={1: ('ACROSS', other)}, ripup_success_pairs=set(), **dict.fromkeys(
            ('routed_net_ids', 'routed_net_paths', 'remaining_net_ids', 'results', 'track_proximity_cache', 'working_obstacles', 'net_obstacles_cache',
             'ripped_route_layer_costs', 'ripped_route_via_positions', 'layer_map')))
    def note():
        rows = H.history_rows(config)
        cells.append(0 if rows is None else len(rows))

    def search(*_a):
        note()
        found = len(cells) > shut_in + 1
        state.chain_blocked = None if found else ([(1, 1, 0)], (0, 0), (1, 1))
        return ['leg'], {'laid': True} if found else None, []

    def lay_again(_state, _pairs):
        note()
        H.record_contested(config, [(9, 9, 0)])
    L._route_chain, L.route_diff_pairs = search, lay_again
    L.way_asked_mm, L.two_single_lines_mm = lambda *a: 10.0, lambda *a: 40.0
    L.pair_frame, L.rip_refusal = lambda state, pair: types.SimpleNamespace(config=config), lambda *a: None
    L.analyze_frontier_blocking = lambda *a, **k: [types.SimpleNamespace(net_id=1, blocked_count=1)]
    L.rip_up_net = lambda net_id, *a, **k: H.record_contested(config, [(7, 7, 0)])
    H.record_contested(config, [(5, 5, 0)])
    note()
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            L._room_for_chain(state, pair, 'CHAIN', [])
    finally:
        for n, f in real.items():
            setattr(L, n, f)
    note()
    return cells


def main():
    with tempfile.TemporaryDirectory() as td:
        print('1. the pair in the way is laid again round the other')
        said, copper, log = laid(td, 'room', False, 'ACROSS_P', 'ACROSS_N', 'CHAIN_P', 'CHAIN_N')
        check('ACROSS is laid first', -1 < log.find('diff pair ACROSS') < log.find('diff pair CHAIN'))
        for name in ('CHAIN', 'ACROSS'):
            q = said.get(name, {})
            share = (q.get('copper') or {}).get('coupled_share') or 0.0
            # Mutation: no taking up (main before this) -- CHAIN 'deferred', no copper of its own.
            check(f'{name} is laid coupled', q.get('outcome') == 'coupled' and share > 0.8, f"{q.get('outcome')}, {share}")
            check('...and joins all its pads', q.get('incomplete_members') == [], q.get('incomplete_members'))
        check('ACROSS goes round J1', max((x for n in ('ACROSS_P', 'ACROSS_N') for t in copper.get(n, ()) for x, _y in t), default=0) > 34)
        print('2. where that does not help either, it is put back')
        _said, before, _log = laid(td, 'alone', True, 'ACROSS_P', 'ACROSS_N')
        said, after, log = laid(td, 'wall', True, 'ACROSS_P', 'ACROSS_N', 'CHAIN_P', 'CHAIN_N')
        check('the pair in the way was taken up for a try', 'ACROSS taken up' in log)
        # Mutation: no putting back -- ACROSS without copper.
        check('...and its copper is what it was',
              all(after.get(n) and after.get(n) == before.get(n) for n in ('ACROSS_P', 'ACROSS_N')))
        check('...and it still counts as laid', said.get('ACROSS', {}).get('outcome') == 'coupled')
        print('3. where it would cost the other more than it gains, it is put back')
        _said, before, _log = laid(td, 'far_alone', False, 'ACROSS_P', 'ACROSS_N', end=80)
        said, after, log = laid(td, 'far', False, 'ACROSS_P', 'ACROSS_N', 'CHAIN_P', 'CHAIN_N', end=80)
        check('the pair in the way was taken up for a try', 'ACROSS taken up' in log)
        # Mutation: any exchange that lays both -- ACROSS round J1, three times as long.
        check('...and its copper is what it was',
              all(after.get(n) and after.get(n) == before.get(n) for n in ('ACROSS_P', 'ACROSS_N')))
        check('...and CHAIN is left to the steps after this one', said.get('CHAIN', {}).get('outcome') == 'deferred',
              said.get('CHAIN', {}).get('outcome'))
        print('4. when every pair has had its turn')
        said, _copper, log = laid(td, 'turns', False, 'ACROSS_P', 'ACROSS_N', 'CHAIN_P', 'CHAIN_N', 'LAST_P', 'LAST_N')
        # Mutation: asked at its own turn -- before LAST is begun.
        check('CHAIN asks after the last pair\'s turn, and is laid', -1 < log.find('diff pair CHAIN') < log.find('diff pair LAST') < log.find(
            'CHAIN, shut in at its turn') and all(q.get('outcome') == 'coupled' for q in said.values()), {n: q.get('outcome') for n, q in said.items()})
    for asks, lines, stays in ((30.0, 40.0, True), (50.0, 40.0, False)):
        got, taken = with_a_way(asks, lines)
        check(f'with a way by then of {asks:.0f} mm for {lines:.0f} it is {"laid" if stays else "left"}, nothing else taken up',
              bool(got) == stays and taken == ([] if stays else [3]), f'{got}, {taken}')
    check('each that has no copper yet is asked once', asked_of(False) == (['CHAIN', 'MORE'], 0), asked_of(False))
    check('...and none after a cancel', asked_of(True) == ([], 0), asked_of(True))
    print('5. laid again at no price of contested ground')
    # Mutation: at the run's prices -- [1, 1, 2, 2, 3].
    check('one cell contested before, two when it is taken up, none as it is laid again, two after', prices() == [1, 1, 2, 0, 2], prices())
    print('6. shut in, or out of steps')
    from diff_pair_multipoint import _shut_in_at
    asks = types.SimpleNamespace(max_iterations=1000)
    ended = {'failed': True, 'iterations_forward': 8010, 'iterations_backward': 900,
             'blocked_cells_forward': [(1, 1, 0)], 'blocked_cells_backward': [(2, 2, 0)]}
    check('the end whose search ran out of room names its cells', _shut_in_at(ended, asks) == [(2, 2, 0)], _shut_in_at(ended, asks))
    check('...as a blocked probe does', _shut_in_at({'probe_blocked': True, 'blocked_cells': [(3, 3, 1)]}, asks) == [(3, 3, 1)])
    # Mutation: the cells of every failed search -- (1, 1, 0) and (2, 2, 0).
    check('a search out of steps from both ends names none', _shut_in_at({**ended, 'iterations_backward': 8001}, asks) == [])
    print('FAILED ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
