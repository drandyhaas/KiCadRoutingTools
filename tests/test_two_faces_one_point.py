#!/usr/bin/env python3
"""Two pads of one net at one point, one on either face, are two pads.

The fingers of a double-sided connector, a switch for either side of a board, a capacitor under a ball: a net's pads stand at the
same x and y on two layers. Two places told them apart by x and y alone:

  1. plane_pad_tap.find_unconnected_plane_pads: with one finger joined to the plane and the other bare it asked for the tap of
     whichever came first in the file, the joined one half the time, and the open one stayed open. The bare one is asked for now,
     in either order, and both where both are bare;
  2. the rescue remembered a gap it had asked in vain by its middle: with one of two such pads walled in, the other, whose way is
     free, was never asked. It is joined now, whichever face is walled.

    python3 tests/test_two_faces_one_point.py
"""
import contextlib
import io
import os
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from kicad_parser import BoardInfo, Zone                                     # noqa: E402
from net_rescue import _net_component_info, rescue_failed_nets               # noqa: E402
from plane_pad_tap import find_unconnected_plane_pads                        # noqa: E402
from routing_config import GridRouteConfig                                   # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via           # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def finger(num, layer, x=5.0, y=5.0, ref='J1'):
    return make_pad(1, x, y, ref=ref, num=num, net_name='RAIL', size_x=0.6, size_y=0.6, layers=[layer], pad_type='smd')


def board(pads, segments=(), vias=(), zones=()):
    pcb = make_pcb(segments=list(segments), vias=list(vias), pads_by_net={1: list(pads)}, nets={1: make_net(1, 'RAIL'), 2: make_net(2, 'OTHER')},
                   board_info=BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 2: 'In2.Cu', 31: 'B.Cu'}, copper_layers=LAYERS, board_bounds=(0.0, 0.0, 20.0, 12.0)))
    pcb.zones = list(zones)
    return pcb


def taps():
    print('1. the tap goes to the open one')
    plane = Zone(net_id=1, net_name='RAIL', layer='In1.Cu', polygon=[(0.3, 0.3), (19.7, 0.3), (19.7, 11.7), (0.3, 11.7)])
    for joined, bare in (('F.Cu', 'B.Cu'), ('B.Cu', 'F.Cu')):
        for order in (1, -1):
            pads = [finger('1', joined), finger('2', bare)][::order] + [finger('1', 'F.Cu', x=12.0, ref='U1')]
            pcb = board(pads, [make_seg(5.0, 5.0, 7.0, 5.0, layer=joined, width=0.2), make_seg(12.0, 5.0, 14.0, 5.0, layer='F.Cu', width=0.2)],
                        [make_via(7.0, 5.0), make_via(14.0, 5.0)], [plane])
            with contextlib.redirect_stdout(io.StringIO()):
                got = [(f'{p.component_ref}.{p.pad_number}', layer) for p, layer in find_unconnected_plane_pads(pcb, 1, {'In1.Cu'})]
            expect(got == [('J1.2', bare)], f"joined on {joined}, bare on {bare}, {'the joined' if order == 1 else 'the bare'} one first in the file: {got}")
    pcb = board([finger('1', 'F.Cu'), finger('2', 'B.Cu'), finger('1', 'F.Cu', x=12.0, ref='U1'), finger('2', 'F.Cu', x=14.0, ref='U1')],
                [make_seg(12.0, 5.0, 14.0, 5.0, layer='F.Cu', width=0.2)], [make_via(14.0, 5.0)], [plane])
    with contextlib.redirect_stdout(io.StringIO()):
        got = sorted((f'{p.component_ref}.{p.pad_number}', layer) for p, layer in find_unconnected_plane_pads(pcb, 1, {'In1.Cu'}))
    expect(got == [('J1.1', 'F.Cu'), ('J1.2', 'B.Cu')], f'both bare: {got}')


def rescue():
    print('2. the second of two gaps at one point is asked')
    config = GridRouteConfig(clearance=0.1, track_width=0.15, via_size=0.45, via_drill=0.2, layers=LAYERS, grid_step=0.1)
    for walled in ('F.Cu', 'B.Cu'):
        ring = [(4.0, 4.0, 6.0, 4.0), (6.0, 4.0, 6.0, 6.0), (6.0, 6.0, 4.0, 6.0), (4.0, 6.0, 4.0, 4.0)]
        wall = [make_seg(*r, layer=walled, width=0.2, net_id=2) for r in ring]
        # (no via beside the pads either: another net's tracks right under them)
        wall += [make_seg(3.4, 3.4 + 0.3 * i, 6.6, 3.4 + 0.3 * i, layer='In1.Cu', width=0.1, net_id=2) for i in range(12)]
        trunk = [make_pad(1, x, 5.0, ref='P1', num=str(x), net_name='RAIL', size_x=1.6, size_y=1.6, layers=['*.Cu'], drill=0.8, pad_type='thru_hole')
                 for x in (12.0, 15.0)]
        wall.append(make_seg(12.0, 5.0, 15.0, 5.0, layer='F.Cu', width=0.2))
        pcb = board([finger('1', 'F.Cu'), finger('2', 'B.Cu'), *trunk], wall)
        before = _net_component_info(pcb, 1)[0]
        state = SimpleNamespace(pcb_data=pcb, config=config, routed_results={}, results=[], remaining_net_ids=[1], routed_net_ids=[], net_history={}, route_index=0)
        with contextlib.redirect_stdout(io.StringIO()):
            rescue_failed_nets(state, [('RAIL', 1)])
        parts, _points, pads = _net_component_info(pcb, 1)
        alone = [p.layers[0] for ps in pads.values() if len(ps) == 1 for p in ps]
        expect(before == 3 and parts == 2 and alone == [walled], f'walled in on {walled}: {before} parts, then {parts}; left: {alone}')


if __name__ == '__main__':
    taps()
    rescue()
    print('\nPASS' if not FAILS else f'\n{len(FAILS)} FAILED')
    sys.exit(1 if FAILS else 0)
