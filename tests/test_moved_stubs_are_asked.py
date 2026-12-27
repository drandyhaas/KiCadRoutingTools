#!/usr/bin/env python3
"""A stub laid or moved without a search is asked about ALL the copper on its layer: what is on the board, and what a retry has in flight.

  python3 tests/test_moved_stubs_are_asked.py

A search asks the obstacle map about every cell. Two stubs are laid by geometry instead, and were asked about half of what stands there:

1. THE FAN OF A RELOCATED TERMINAL. A pair whose pads' own layer is jammed is launched from another: a via on each pad and a 0.6 mm stub on that
   layer, straight towards the rest of the chain. The vias were judged, the stubs by nobody: one ran across another net's track. (The layer
   swap lays the same via and stub at a bare pad and asked both; the two share the question now.)
2. THE STUB SWITCH WHILE COPPER IS IN FLIGHT. A phase-3 retry re-routes the nets it ripped before its own new tracks are on the board: they stand
   in the map and in pcb_data._inflight_copper alone. A ripped net whose main edge is boxed in moves its escape stub to another layer, and every
   check of that move reads the board: the stub landed on the retry's track, a short once that is committed.
3. A SECOND VIA IN A LONG PAD. A pad with a via of its own at its centre, that via boxed in: the unblock finds room for another one farther along
   the pad. A route that ends on it on another layer was joined to the pad's centre there too, under a pad that has no copper on that layer: a
   straight piece from via to via that joins what the pad joins already, across whatever stands between.
"""
import contextlib
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'rust_router', 'tests', os.path.join('tests', 'oracle'))]

import constraint_agreement as ca                                                          # noqa: E402
import diff_pair_multipoint as mp                                                          # noqa: E402
import fab_tiers                                                                           # noqa: E402
import single_ended_routing as ser                                                         # noqa: E402
from connectivity import get_multipoint_net_pads                                           # noqa: E402
from geometry_utils import segment_to_segment_distance                                     # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb                                     # noqa: E402
from obstacle_map import build_base_obstacle_map                                           # noqa: E402
from plane_pad_tap import pop_inflight_copper, push_inflight_copper                        # noqa: E402
from routing_config import DiffPairNet, GridRouteConfig                                    # noqa: E402
from stub_layer_switching import switch_boxed_stub_near                                    # noqa: E402
from test_terminal_gate_uncommits_unblock_via import FAILS, check, quiet, section, written_connects  # noqa: E402

A, P, N = 1, 2, 3
CLR = 0.1


def board(segments, pads):
    """[(x1, y1, x2, y2, width, layer, net)], [(ref, x, y, net, layer)] -> (the board, its config)"""
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        ca.write_board(path, segments=segments, footprints=[
            dict(ref=r, x=x, y=y, net_id=n, net_name=ca.NETS[n], size=0.3, **({'layer': la} if la != 'F.Cu' else {})) for r, x, y, n, la in pads])
        pcb = parse_kicad_pcb(path)
    cfg = GridRouteConfig()
    cfg.layers, cfg.grid_step, cfg.track_width, cfg.clearance, cfg.via_size, cfg.via_drill = ['F.Cu', 'B.Cu'], 0.1, 0.15, CLR, 0.45, 0.2
    cfg.diff_pair_gap, cfg.hole_to_hole_clearance = 0.15, 0.2
    return pcb, cfg


def gap(s, segs):
    """the least edge-to-edge distance of `s` to other nets' tracks among `segs` on its layer"""
    return min((segment_to_segment_distance(s.start_x, s.start_y, s.end_x, s.end_y, o.start_x, o.start_y, o.end_x, o.end_y) - (s.width + o.width) / 2
                for o in segs if o.net_id != s.net_id and o.layer == s.layer), default=9.0)


def relocation():
    section('1. the fan of a relocated terminal')
    pads = [('U1', 10, 10, P, 'F.Cu'), ('U2', 10, 11.2, N, 'F.Cu'), ('U3', 25, 10, P, 'F.Cu'), ('U4', 25, 11.2, N, 'F.Cu')]
    # (net A's tracks jam the first terminal's own layer: every 0.35 mm but where the pads and their vias stand)
    jam = [(8, y, 12, y, 0.15, 'F.Cu', A) for y in (8.8, 9.15, 9.5, 10.6, 11.7, 12.05, 12.4)]
    line = (10.5, 6, 10.5, 15, 0.15, 'B.Cu', A)
    for what, more, extra_pad, kept in (('a free layer', [], [], True), ("another net's track across the stubs", [line], [], False),
                                        ("another net's pad before one of them", [], [('U5', 10.6, 10, A, 'B.Cu')], False)):
        pcb, cfg = board(jam + more, pads + extra_pad)
        terms = [tuple(pcb.footprints[r].pads[0] for r in two) for two in (('U1', 'U2'), ('U3', 'U4'))]
        before = len(pcb.segments), len(pcb.vias)
        state = types.SimpleNamespace(config=cfg, pcb_data=pcb)
        pair = DiffPairNet(base_name='X', p_net_id=P, n_net_id=N, p_net_name=ca.NETS[P], n_net_name=ca.NETS[N])
        (terms2, fans), log = quiet(mp._relocate_blocked_terminals, state, pair, terms, build_base_obstacle_map(pcb, cfg, [P, N]), 'B.Cu')
        check(f'fixture, {what}: the first terminal is jammed and the vias fit', 'Relocated terminal U1' in log and 'Relocated terminal U3' not in log, log[-300:])
        near = min((gap(s, pcb.segments) for _v, s in fans), default=9.0)
        if kept:
            check(f'{what}: relocated, a via and a stub for each pad', len(fans) == 2 and all(s.layer == 'B.Cu' for _v, s in fans) and near >= CLR - 1e-6, f'{len(fans)} {near:.3f}')
        else:
            check(f'{what}: not relocated, and nothing of it left on the board', not fans and terms2 == terms and (len(pcb.segments), len(pcb.vias)) == before,
                  f'{len(fans)} stub(s) laid, the nearest track {near:.3f} mm off')


def switch():
    section('2. the stub switch while copper is in flight')
    # (an escape stub at each of the net's pads: one alone is not read as a net's stub end)
    stub, other = [(10, 10, 11.2, 10, 0.15, 'F.Cu', P), (25, 10, 24, 10, 0.15, 'F.Cu', P)], (10.7, 7, 10.7, 13, 0.15, 'B.Cu', A)
    pads = [('U1', 10, 10, P, 'F.Cu'), ('U2', 25, 10, P, 'F.Cu')]
    line = Segment(*other[:5], other[5], other[6])
    barrel = Via(11.2, 10, 0.45, 0.2, ['F.Cu', 'B.Cu'], A)
    for what, on_board, flight, moved in (('nothing there', [], None, True), ("another net's track on the board", [other], None, False),
                                          ("another net's track in flight", [], ([line], []), False), ("another net's via in flight", [], ([], [barrel]), False),
                                          ("the net's own track in flight", [], ([Segment(*other[:5], other[5], P)], []), True)):
        pcb, cfg = board(stub + on_board, pads)
        token = push_inflight_copper(pcb, *flight) if flight else None
        ids = {id(o) for o in [*pcb.segments, *pcb.vias]}
        got, _log = quiet(switch_boxed_stub_near, pcb, P, cfg, 11.2, 10)
        mine = [s for s in pcb.segments if s.net_id == P and s.start_x < 20]
        near = min(gap(s, pcb.segments + (flight[0] if flight else [])) for s in mine)
        check(f'{what}: the stub is {"moved" if moved else "left on its layer"}', (got is not None) == moved and {s.layer for s in mine} == ({'B.Cu'} if moved else {'F.Cu'}),
              f'{"moved" if got else "left"}, {near:.3f} mm off the nearest track')
        added = [o for o in [*pcb.segments, *pcb.vias] if id(o) not in ids]
        check('   ...and the board holds nothing that was only in flight', all(o.net_id == P for o in added) and not (flight and any(o is q for o in added for q in [*flight[0], *flight[1]])))
        if token:
            pop_inflight_copper(pcb, token)
    # (the next layer it asks about after the window: the same stub moves)
    pcb, cfg = board(stub, pads)
    token = push_inflight_copper(pcb, [line], [])
    first, _log = quiet(switch_boxed_stub_near, pcb, P, cfg, 11.2, 10)
    pop_inflight_copper(pcb, token)
    then, _log = quiet(switch_boxed_stub_near, pcb, P, cfg, 11.2, 10)
    check('the window closed, the same stub moves', first is None and then is not None)


def second_via():
    section('3. a second via in a long pad')
    X, Y = 20.0, 20.0
    # (P's long pad, 0.3 by 3 mm, with its via; round that via a ring of net A on the back; along the pad's sides net A on the front)
    ring = [(X - .5, Y - .5, X + .5, Y - .5), (X + .5, Y - .5, X + .5, Y + .5), (X + .5, Y + .5, X - .5, Y + .5), (X - .5, Y + .5, X - .5, Y - .5)]
    # (room for the least via between them, not for the run's)
    sides = [(X - .35, Y - 1.9, X - .35, Y + 1.9), (X + .35, Y - 1.9, X + .35, Y + 1.9), (X - .35, Y - 1.9, X + .35, Y - 1.9), (X - .35, Y + 1.9, X + .35, Y + 1.9)]
    far = [('P2', X, 32, P, 'F.Cu')]
    for part, others in (('the main route', [far[0], ('P3', X + 1, 33, P, 'F.Cu')]), ('a tap', [far[0], ('P3', 3, 33, P, 'F.Cu')])):
        pcb, cfg = board([(*q, .15, 'F.Cu', A) for q in sides] + [(*q, .15, 'B.Cu', A) for q in ring], [('U1', X, Y, P, 'F.Cu')] + others)
        pcb.footprints['U1'].pads[0].size_y = 3.0
        pcb.vias.append(Via(X, Y, .25, .15, ['F.Cu', 'B.Cu'], P))
        obstacles = build_base_obstacle_map(pcb, cfg, [P])
        got, log = quiet(ser.route_multipoint_main, pcb, P, cfg, obstacles, get_multipoint_net_pads(pcb, P, cfg))
        check(f'fixture, {part}: the pad is reached by this part of the route, through a second via in it',
              ('Via-in-pad unblock' in log) == (part == 'the main route') and 'off-pad' not in log, log[-300:])
        if got and not got.get('failed'):
            got, more = quiet(ser.route_multipoint_taps, pcb, P, cfg, obstacles, got)
            log += more
        segs = list((got or {}).get('new_segments') or ())
        near = min((gap(q, pcb.segments) for q in segs), default=9.0)
        check(f'{part}: not refused for a piece nobody needs', 'rather than' not in log, next((x.strip()[:110] for x in log.split(chr(10)) if 'rather than' in x), ''))
        # (5 um: a diagonal on the grid past a corner)
        check(f'{part}: every pad joined, no piece nearer other copper than the clearance', bool(got) and not got.get('failed') and written_connects(pcb, got)[0]
              and not got.get('failed_pads_info') and near >= CLR - 5e-3, f"failed edges {(got or {}).get('tap_edges_failed')}, {near:.3f} mm off the nearest track")


def main():
    fab_tiers.set_escalation_policy('fab')
    relocation()
    switch()
    second_via()
    if FAILS:
        print(f'\nFAIL: {len(FAILS)} check(s): ' + '; '.join(FAILS))
        return 1
    print('\nALL CHECKS PASSED')
    return 0


if __name__ == '__main__':
    with contextlib.suppress(BrokenPipeError):
        raise SystemExit(main())
