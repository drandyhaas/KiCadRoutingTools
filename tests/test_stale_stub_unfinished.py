"""A 'stub' terminal restore stops protecting a net once the net is routed.

When a rip-up victim's re-route fails, its escape stub is restored and
`state.terminal_restores[nid] = 'stub'` is recorded (phase3_routing /
reroute_loop). Nothing removes the entry when a later pass re-routes the net,
so `_unfinished_net_ids` kept counting it as unfinished and
run_post_route_cleanup took it out of scope: no cycle prune, no dangle trim and
no octolinear smoothing for that net (topside board: /SCL_H and /PHY_MDC shipped
122- and 28-segment grid staircases; smoothing the finished board takes them to
24 and 12).

Given the board, a 'stub' net counts as finished only when its result has no
failed pads AND its own track/via/pad copper joins every pad. Routed-but-open
copper and pour-only joins stay protected; without the board the answer is the
old one.
"""
import os
import sys

REPO = os.path.join(os.path.dirname(__file__), '..')
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, os.path.join(REPO, 'py_tools'))

from kicad_parser import Pad, Net, PCBData, BoardInfo, Segment
from route import _unfinished_net_ids

FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


def _pad(ref, x, y, nid):
    return Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y,
               local_x=0.0, local_y=0.0, size_x=0.5, size_y=0.5, shape='rect',
               layers=['F.Cu'], net_id=nid, net_name=f'N{nid}', drill=0)


def _seg(x1, y1, x2, y2, nid):
    return Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2, width=0.2,
                   layer='F.Cu', net_id=nid)


def main():
    pads = {7: [_pad('A', 10, 10, 7), _pad('B', 20, 10, 7)],      # stub, then routed
            8: [_pad('C', 10, 20, 8), _pad('D', 20, 20, 8)],      # stub, routed but open
            9: [_pad('E', 10, 30, 9), _pad('F', 20, 30, 9)]}      # stub, no result
    segs = [_seg(10, 10, 15, 10, 7), _seg(15, 10, 20, 10, 7),     # joins A-B
            _seg(10, 20, 14, 20, 8)]                              # stops short of D
    pcb = PCBData(footprints={}, nets={n: Net(n, f'N{n}') for n in (7, 8, 9)},
                  segments=segs, vias=[],
                  board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'],
                                       board_bounds=(0.0, 0.0, 50.0, 50.0)),
                  pads_by_net=pads)
    routed = {7: {'new_segments': segs[:2]}, 8: {'new_segments': segs[2:]}}
    scoped = [('N7', 7), ('N8', 8), ('N9', 9)]
    tr = {7: 'stub', 8: 'stub', 9: 'stub'}

    got = _unfinished_net_ids(routed, scoped, tr, pcb_data=pcb)
    check("a 'stub' net later routed to completion is finished", 7 not in got, got)
    check("a 'stub' net with a routed-but-open result stays unfinished", 8 in got, got)
    check("a 'stub' net with no result stays unfinished", 9 in got, got)
    check('without the board: every stub is unfinished, as before',
          _unfinished_net_ids(routed, scoped, tr) == {7, 8, 9},
          _unfinished_net_ids(routed, scoped, tr))
    routed_fp = {7: {'new_segments': segs[:2], 'failed_pads_info': [('B', '1')]}, 8: routed[8]}
    check('failed pads on the result keep it unfinished',
          7 in _unfinished_net_ids(routed_fp, scoped, tr, pcb_data=pcb))

    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'ALL OK')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
