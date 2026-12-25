#!/usr/bin/env python3
"""A net put back on its old route comes back whole, or with a gap that is one.

A net is ripped, its reroute fails, and its old route is laid again if nothing
stands in its way. The router's grid lays copper a few um inside a clearance: a
slanted step between two free cells passes nearer to a track's end than either
cell. Held to the clearance, the old route was refused for a stub it had stood
beside all along. The last resort then laid it piece by piece without the two
corners there, 0.14 mm each: the round caps of their neighbours still overlap by
9 um, so the net graded joined, and the board shipped with two tracks touching.

  1. a pair that stood so when the route was ripped is no collision, for the
     whole-route test and the piece test (rip_up_reroute) and for the stub
     restore (rip_restore), be the other one handed to the step or laid by it
  2. it is one when the other was laid since the rip, was moved since, or came
     back on the board by a way that leaves no mark
  3. a corner that must stay off takes the shorter of its neighbours with it, so
     the net grades open there; a wide gap takes nothing more, nor does a route
     put back whole

    python3 tests/test_restored_route_keeps_its_joints.py
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

import rip_restore                                                              # noqa: E402
import rip_up_reroute as rr                                                     # noqa: E402
from check_connected import check_net_connectivity                              # noqa: E402
from pcb_modification import (_soft_joint_pairs, add_route_to_pcb_data,          # noqa: E402
                              drop_orphan_restore_pieces, remove_route_from_pcb_data)
from routing_config import GridRouteConfig                                      # noqa: E402
from synth import make_pad, make_pcb, make_seg                                  # noqa: E402

OWN, OTHER = 1, 9
CFG = GridRouteConfig(clearance=0.1, track_width=0.15, via_size=0.6, via_drill=0.3, layers=['F.Cu', 'B.Cu'],
                      grid_step=0.1)
got = {}


def route():
    """OWN's route round the end of OTHER's stub: its corner passes 0.0975 from the stub at 0.1."""
    pts = [(0.8, 3.0), (0.8, 0.7), (0.4, 0.3), (0.3, 0.2), (0.3, -2.0)]
    return [make_seg(*a, *b, net_id=OWN, width=0.15) for a, b in zip(pts, pts[1:])]


def stub():
    return make_seg(-0.251, 0.851, 0.175, 0.425, net_id=OTHER, width=0.15)


PADS = {OWN: [make_pad(OWN, 0.8, 3.0, ref='U1', num='1'), make_pad(OWN, 0.3, -2.0, ref='U2', num='1')]}


def verdicts(pcb, segs):
    whole = rr._saved_route_collides({'new_segments': segs, 'new_vias': []}, pcb, [OWN], 0.1, config=CFG)
    pieces = [s for s in segs if rr._saved_route_collides({'new_segments': [s], 'new_vias': []}, pcb, [OWN], 0.1,
                                                          config=CFG)]
    return whole, len(pieces), rip_restore._copper_conflicts(pcb, CFG, {OWN}, segs, [])


def lay(pcb, segs, event='route'):
    res = {'new_segments': segs, 'new_vias': []}
    add_route_to_pcb_data(pcb, res, trace_event=event)
    return res


FREE, REFUSED = (False, 0, False), (True, 1, True)
for how in ('handed to the step', 'laid by this run'):
    s = stub()
    pcb = make_pcb(segments=[s] if how.startswith('handed') else [], pads_by_net=PADS)
    rr.mark_input_copper(pcb)
    if s not in pcb.segments:
        lay(pcb, [s], 'restore')
    mine = lay(pcb, route(), 'restore')
    remove_route_from_pcb_data(pcb, mine)
    got[f'1. the other {how}: no collision'] = verdicts(pcb, mine['new_segments']) == FREE

s = stub()
pcb = make_pcb(segments=[], pads_by_net=PADS)
rr.mark_input_copper(pcb)
mine = lay(pcb, route(), 'restore')
remove_route_from_pcb_data(pcb, mine)
theirs = lay(pcb, [s], 'restore')
got['2. laid since the rip: a collision'] = verdicts(pcb, mine['new_segments']) == REFUSED

pcb = make_pcb(segments=[stub()], pads_by_net=PADS)
rr.mark_input_copper(pcb)
mine = lay(pcb, route(), 'restore')
remove_route_from_pcb_data(pcb, mine)
for o in pcb.segments:
    o.start_x, o.end_x = o.start_x + 1e-4, o.end_x + 1e-4
got['2. moved since: a collision'] = verdicts(pcb, mine['new_segments']) == REFUSED

s = stub()
pcb = make_pcb(segments=[s], pads_by_net=PADS)
rr.mark_input_copper(pcb)
remove_route_from_pcb_data(pcb, {'new_segments': [s], 'new_vias': []})
mine = lay(pcb, route(), 'restore')
remove_route_from_pcb_data(pcb, mine)
pcb.segments.append(s)
got['2. back on the board without a mark: a collision'] = verdicts(pcb, mine['new_segments']) == REFUSED


def left(gone, whole):
    segs = route()
    keep, pcb = [x for i, x in enumerate(segs) if i not in gone], make_pcb(segments=[], pads_by_net=PADS)
    n = drop_orphan_restore_pieces(keep, [], OWN, pcb, whole=segs if whole else ())
    joined = check_net_connectivity(OWN, keep, [], PADS[OWN], [])['connected']
    return n, len(keep), bool(_soft_joint_pairs(keep, [], PADS[OWN])), joined


got['3. (without it: two tracks touching by their caps, graded joined)'] = left({2}, False) == (0, 3, True, True)
got['3. a corner off: the shorter neighbour too, and the net is open'] = left({2}, True) == (1, 2, False, False)
got['3. a wide gap: nothing more'] = left({1}, True)[:3] == (0, 3, False)
got['3. put back whole: nothing'] = left(set(), True) == (0, 4, False, True)

for what, ok in got.items():
    print(f'  {"PASS" if ok else "FAIL"}: {what}')
sys.exit(0 if all(got.values()) else 1)
