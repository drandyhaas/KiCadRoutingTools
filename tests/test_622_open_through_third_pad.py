#!/usr/bin/env python3
"""A bus net is one piece of copper by way of any pad of its own, a part's the bus does not run to included
(awx/field_ties.py: one_piece; awx/route_bus.py: open_on, _one_piece).

  python3 tests/test_622_open_through_third_pad.py

The bus step's grade asks of each bus net whether its pads on the bus's own parts are joined. It gave the connectivity
check those pads alone, so a pad of the net on another part -- a pull-up's -- was no copper to it. A router round joined
a connector's pad by a via that stood in it and in the pull-up's pad beneath, on the other face, the track to the array
leaving from the pull-up's pad: whole, and graded open; the round was thrown away and the whole group routed again.

J1's pad on F.Cu, R1's beneath it on B.Cu, a via standing in both; the track to U1 from R1's pad on B.Cu:

1. guard: with J1's and U1's pads alone the check reads two pieces, with R1's too it reads one (else BROKEN TEST);
2. the grade reads the net joined;
3. without the via it is open;
4. R1's pad joined to nothing, J1 and U1 joined past it: not asked, the net joined;
5. R1's pad on another net joins nothing: open;
6. the walls' question of a pad and its nearest (_one_piece) reads the same way.
"""
import contextlib
import io
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d_ in ('awx', 'py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, d_))
import check_connected as cc  # noqa: E402
import route_bus as rb  # noqa: E402
from kicad_parser import BoardInfo  # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via  # noqa: E402

fails = []


def check(ok, msg):
    print(('ok   ' if ok else 'FAIL ') + msg)
    if not ok:
        fails.append(msg)


N, OTHER = 1, 2
INFO = BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, 30.0, 20.0))


def board(via=True, past=False, r1_net=N):
    """U1's pad (5, 10) and J1's (20, 10) on F.Cu, R1's (20, 9.4) on B.Cu; `via`: one of 0.3 mm at (20, 9.7), in J1's
    pad and in R1's; the track from R1's pad to U1's via on B.Cu. `past`: J1 joined to U1 on F.Cu, no copper at R1"""
    name = {N: 'NET', OTHER: 'ELSE'}
    pads = {'U1': make_pad(N, 5.0, 10.0, ref='U1', num='1', net_name='NET', size_x=0.5, size_y=0.5),
            'J1': make_pad(N, 20.0, 10.0, ref='J1', num='1', net_name='NET', size_x=0.25, size_y=0.7),
            'R1': make_pad(r1_net, 20.0, 9.4, ref='R1', num='1', net_name=name[r1_net], size_x=0.6, size_y=0.6,
                           layers=['B.Cu'])}
    if past:
        segs, vias = [make_seg(5.0, 10.0, 20.0, 10.0, net_id=N, layer='F.Cu', width=0.1)], []
    else:
        segs = [make_seg(20.0, 9.4, 5.0, 9.4, net_id=N, layer='B.Cu', width=0.1),
                make_seg(5.0, 9.4, 5.0, 10.0, net_id=N, layer='B.Cu', width=0.1)]
        vias = [make_via(5.0, 10.0, net_id=N, size=0.45, drill=0.2)] + \
            ([make_via(20.0, 9.7, net_id=N, size=0.3, drill=0.15)] if via else [])
    nets = {i: make_net(i, name[i], pads=[p for p in pads.values() if p.net_id == i]) for i in {N, r1_net}}
    fps = {r: types.SimpleNamespace(reference=r, pads=[p]) for r, p in pads.items()}
    return make_pcb(nets=nets, footprints=fps, segments=segs, vias=vias, board_info=INFO, zones=[],
                    pads_by_net={i: list(n.pads) for i, n in nets.items()})


def joined(pcb, refs):
    pads = [p for r in refs for p in pcb.footprints[r].pads]
    with contextlib.redirect_stdout(io.StringIO()):
        return cc.check_net_connectivity(N, pcb.segments, pcb.vias, pads, [], pcb_data=pcb)['connected']


BUS = [('U1', ['J1'], ['NET'])]
whole = board()
if joined(whole, ['U1', 'J1']) or not joined(whole, ['U1', 'J1', 'R1']):
    print('BROKEN TEST: the way from J1 to U1 should run through R1\'s pad, and only there')
    sys.exit(2)
check(True, '1. guard: J1 and U1 are one piece by way of R1\'s pad alone')
check(rb.open_on(whole, BUS) == [], f'2. the grade reads the net joined -- open {rb.open_on(whole, BUS)}')
check(rb.open_on(board(via=False), BUS) == ['NET'], '3. without the via in the two pads it is open')
past = board(past=True)
check(rb.open_on(past, BUS) == [] and not joined(past, ['U1', 'J1', 'R1']),
      '4. R1\'s pad joined to nothing is not asked: the bus\'s own two are joined past it')
check(rb.open_on(board(r1_net=OTHER), BUS) == ['NET'], '5. a pad of another net under the via joins nothing: open')
a, b = whole.footprints['J1'].pads[0], whole.footprints['U1'].pads[0]
check(rb._one_piece(whole, a, b) is True, '6. a pad and its nearest are one piece by way of the net\'s third pad')
check(rb._one_piece(board(via=False), a, b) is False, '6. ...and are not without the via')
print(f'FAILED: {len(fails)}' if fails else 'PASSED')
sys.exit(1 if fails else 0)
