#!/usr/bin/env python3
"""The rescue tells the two parts of a net apart where they stand at one point on two layers.

A supply ball on the top, a capacitor on the back whose track ends right under it: the gap is 0.00 mm and its join is one via
and no track. The parts were told apart by x and y alone, so the end of the capacitor's track stood on the ball's side of the
gap too: the search arrived on the copper it had left, laid two hairs of track there, joined nothing and was undone, on every
rung and in every pass, and the net shipped open.

  1. get_net_endpoints_anchor_split: the ball alone is on its side, the track's end under it on the other; an island given
     without layers is read as before, on every layer;
  2. the gap's way is one via in the ball and no track, and with it the net is one part; the via keeps the clearance to what
     stands beside the ball on an inner layer;
  3. another net's track under the ball: no via is laid on it, the gap has another way or none, never one that joins nothing;
  4. the whole rescue closes the net with that via;
  5. a net of one part with a via in the ball: the island's points name every layer.

    python3 tests/test_rescue_sides_by_layer.py
"""
import contextlib
import io
import math
import os
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from connectivity import get_net_endpoints_anchor_split                                          # noqa: E402
from geometry_utils import point_to_segment_distance                                             # noqa: E402
from kicad_parser import BoardInfo                                                               # noqa: E402
from net_rescue import _attempt_edge, _closest_pair, _net_component_info, rescue_failed_nets     # noqa: E402
from pcb_modification import add_route_to_pcb_data                                               # noqa: E402
from routing_config import GridRouteConfig                                                       # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via                               # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
RAIL, OTHER = 1, 2
BALL = (5.0, 5.0)
FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def config():
    return GridRouteConfig(clearance=0.1, track_width=0.1, via_size=0.45, via_drill=0.2, layers=LAYERS, grid_step=0.1)


def board(*more, vias=()):
    """the ball, eight balls of the other net round it, the capacitor on the back with its track to right under the ball"""
    pads = [make_pad(RAIL, *BALL, ref='U1', num='A1', net_name='RAIL', size_x=0.35, size_y=0.35, shape='circle', layers=['F.Cu'], pad_type='smd'),
            make_pad(RAIL, 7.0, 5.0, ref='C1', num='1', net_name='RAIL', size_x=0.5, size_y=0.5, layers=['B.Cu'], pad_type='smd')]
    round_it = [make_pad(OTHER, BALL[0] + dx * 0.8, BALL[1] + dy * 0.8, ref='U1', num=f'B{dx}{dy}', net_name='OTHER', size_x=0.35, size_y=0.35,
                         shape='circle', layers=['F.Cu'], pad_type='smd') for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]
    return make_pcb(segments=[make_seg(7.0, 5.0, *BALL, layer='B.Cu', width=0.1, net_id=RAIL), *more], vias=list(vias),
                    pads_by_net={RAIL: pads, OTHER: round_it}, nets={RAIL: make_net(RAIL, 'RAIL'), OTHER: make_net(OTHER, 'OTHER')},
                    board_info=BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 2: 'In2.Cu', 31: 'B.Cu'}, copper_layers=LAYERS, board_bounds=(0.0, 0.0, 12.0, 10.0)))


def gap_of(pcb):
    """(the gap between the net's two parts, the ball's part's id, the parts' points)"""
    _n, points, pads = _net_component_info(pcb, RAIL)
    ball = next(c for c, ps in pads.items() if any(p.component_ref == 'U1' for p in ps))
    return _closest_pair(points[next(c for c in pads if c != ball)], points[ball]), ball, points


def ask(pcb):
    gap, ball, points = gap_of(pcb)
    with contextlib.redirect_stdout(io.StringIO()):
        result, _cfg = _attempt_edge(pcb, RAIL, gap, config(), None, island_points=points.island(ball))
    return gap, result


def main():
    print('1. the two sides of the gap')
    pcb = board()
    gap, ball, points = gap_of(pcb)
    rest, mine, err = get_net_endpoints_anchor_split(pcb, RAIL, config(), gap[1:3], gap[3:5], island_points=points.island(ball))
    expect(gap[0] < 1e-9 and not err and {r[2] for r in mine} == {0} and {(r[3], r[4]) for r in mine} == {BALL},
           f"a gap of {gap[0]:.2f} mm: the ball's side stands on the top alone ({sorted({LAYERS[r[2]] for r in mine})})")
    expect(any(r[2] == 3 and (r[3], r[4]) == BALL for r in rest), "the end of the capacitor's track under it is on the other side")
    old = get_net_endpoints_anchor_split(pcb, RAIL, config(), gap[1:3], gap[3:5], island_points={BALL})[1]
    expect({r[2] for r in old} == {0, 3}, 'an island given without layers: every layer, as before')

    print('2. its way')
    gap, result = ask(pcb)
    vias = (result or {}).get('new_vias') or []
    expect(bool(result) and len(vias) == 1 and math.hypot(vias[0].x - BALL[0], vias[0].y - BALL[1]) < 0.175 and not result['new_segments'],
           f"one via in the ball, no track ({[(v.x, v.y, v.size) for v in vias]}, {len((result or {}).get('new_segments') or [])} track(s))")
    if result:
        add_route_to_pcb_data(pcb, result)
    expect(_net_component_info(pcb, RAIL)[0] == 1, 'the net is one part with it')
    beside = make_seg(4.0, 5.32, 6.0, 5.32, layer='In1.Cu', width=0.1, net_id=OTHER)
    _g, result = ask(board(beside))
    vias = (result or {}).get('new_vias') or []
    room = min((point_to_segment_distance(v.x, v.y, 4.0, 5.32, 6.0, 5.32) - 0.05 - v.size / 2 for v in vias), default=None)
    expect(bool(vias) and room >= 0.1 - 1e-4, f"beside another net's track on an inner layer it stands clear of it ({room if room is None else round(room, 3)} mm)")

    print("3. another net's track right under the ball")
    pcb = board(make_seg(4.0, 5.0, 6.0, 5.0, layer='In2.Cu', width=0.1, net_id=OTHER))
    _g, result = ask(pcb)
    touch = [v for v in (result or {}).get('new_vias') or [] if point_to_segment_distance(v.x, v.y, 4.0, 5.0, 6.0, 5.0) - 0.05 - v.size / 2 < 0.0888]
    if result:
        add_route_to_pcb_data(pcb, result)
    expect(not touch and (result is None or _net_component_info(pcb, RAIL)[0] == 1), f"no via on it, and {'no way' if result is None else 'a way that joins'}")

    print('4. the whole rescue')
    pcb = board()
    state = SimpleNamespace(pcb_data=pcb, config=config(), routed_results={}, results=[], remaining_net_ids=[RAIL], routed_net_ids=[], net_history={}, route_index=0)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        got = rescue_failed_nets(state, [('RAIL', RAIL)])
    expect(_net_component_info(pcb, RAIL)[0] == 1 and got and got['recovered'] == ['RAIL'] and 'joined nothing' not in out.getvalue(),
           f"the net closed, by {sum(v.net_id == RAIL for v in pcb.vias)} via and {sum(s.net_id == RAIL for s in pcb.segments) - 1} new track(s)")

    print('5. a part whose ball has its via')
    pcb = board(vias=[make_via(*BALL, size=0.3, drill=0.15, net_id=RAIL)])
    n, points, _pads = _net_component_info(pcb, RAIL)
    expect(n == 1 and (*BALL, None) in points.island(next(iter(points))), 'one part, its via named on every layer')

    print('\nPASS' if not FAILS else f'\n{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
