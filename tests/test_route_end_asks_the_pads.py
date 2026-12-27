#!/usr/bin/env python3
"""The last bit of a route, from the grid to the exact end of its net, is asked of the pads too, and is no more than a last bit.

  python3 tests/test_route_end_asks_the_pads.py

A route is searched on the grid and joined to its net's exact end by a line. The gate on that line asked other nets' tracks and
vias, and only narrowed the track where a pad stood in its way; and the line was drawn however long it was. A supply shipped a
2.9 mm line across a capacitor's other pad.

1. A net whose start stands off the grid beside another net's pad: a line over the pad fails the route, as one over a track does,
   and so does one that at its narrowest still runs inside the pad's clearance, nearer than the start itself stands; not one that
   is as near where it starts, as the board has it, nor one inside its own pad, whatever stands beside that. A caller that reads no
   verdict still gets the narrower track. A sense pad in the corner of the current pad its footprint ties it to: the line straight
   out of it fails no route, though it leaves the one pad where it leaves the other -- before, two such nets of a board were found
   a way again and again, each thrown away, and shipped open --; one that runs on over the current pad fails it, and so does one
   that is no tied pad's. A line over the mask opening round an unplated hole, where there is no copper, fails none, nor one
   beside it; over the hole itself it does.
2. A path whose end stands farther from its terminal than the corners of a grid square: the line between is a failure, as long as
   it lies in no pad of the net and is laid at all; the terminal on the path's last leg is none. A path that ends in the net's own
   pad is joined to that pad where it ends.
3. The boxed pad of a side is one its cells lie in on a layer the pad has copper on: a cell of the side's pour under a pad of the
   other face is not in it.
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import single_ended_routing as S                                      # noqa: E402
from kicad_parser import BoardInfo, Footprint, Net, PCBData, Pad, Segment        # noqa: E402
from routing_config import GridCoord, GridRouteConfig                 # noqa: E402

BAD, N = [], [0]
LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']
CFG = GridRouteConfig(layers=LAYERS, track_width=0.15, clearance=0.1, grid_step=0.1)
AT = GridCoord(0.1)


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def pad(net, x, y, sx=0.9, sy=0.9, layer='F.Cu', ref='C1', number='1'):
    return Pad(pad_number=number, net_id=net, net_name='GV'[net - 1], shape='rect', global_x=x, global_y=y, local_x=0.0, local_y=0.0,
               size_x=sx, size_y=sy, layers=[layer], drill=0.0, pad_type='smd', component_ref=ref)


def board(*pads):
    by = {1: [], 2: []}
    for p in pads:
        by[p.net_id].append(p)
    return PCBData(footprints={}, nets={1: Net(1, 'G'), 2: Net(2, 'V')}, segments=[], vias=[], pads_by_net=by,
                   board_info=BoardInfo(layers={}, copper_layers=LAYERS))


def line(a, b, w=0.15, layer='F.Cu'):
    return Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=w, layer=layer, net_id=1)


def gate(pcb, seg, ends):
    necked, hard = S._neck_terminal_grazes([seg], ends, pcb, 1, CFG, floor=0.1)
    return necked, [h[2:] for h in hard], round(seg.width, 4)


def main():
    # ---- 1. (the start at (0.03, 0.04), its first grid point 0.5 mm on)
    start, cell = (0.03, 0.04), (0.5, 0.0)
    got = gate(board(pad(2, 0.3, 0.0, 0.1, 0.4)), line(start, cell), [start, cell])
    check("1. a line from the start over another net's pad fails the route", [h[0] for h in got[1]] == [None], got)
    got = gate(board(pad(2, 0.3, 0.27, 0.1, 0.3)), line(start, cell), [start, cell])
    check("1. ...and one that at its narrowest runs inside the pad's clearance", [h[1:] for h in got[1]] == [('narrowest',)] and got[2] == 0.1, got)
    got = gate(board(pad(2, 0.3, 0.33, 0.1, 0.3)), line(start, cell), [start, cell])
    check('1. ...not where a narrower track clears it: narrowed', got[0] == 1 and not got[1] and 0.1 <= got[2] < 0.15, got)
    got = gate(board(pad(2, 0.03, 0.29, 0.1, 0.3)), line(start, cell), [start, cell])
    check('1. ...nor where the start stands as near itself', not got[1] and got[2] == 0.1, got)
    got = gate(board(pad(1, 0.0, 0.0, 0.4, 0.4), pad(2, 0.0, 0.26, 0.4, 0.1)), line((0.0, 0.18), (0.0, 0.0)), [(0.0, 0.18), (0.0, 0.0)])
    check('1. ...nor inside its own pad, whatever stands beside that', not got[1], got)
    # (the sense pad 0.5 x 0.15 at the edge of the current pad, both ending at y = 0.075)
    def shunt(tied):
        two = pad(1, 0.0, 0.0, 0.5, 0.15, ref='R1', number='3'), pad(2, 0.0, -0.325, 0.95, 0.8, ref='R1', number='4')
        pcb = board(*two)
        pcb.footprints['R1'] = Footprint(reference='R1', footprint_name='shunt', x=0.0, y=0.0, rotation=0.0, layer='F.Cu',
                                         pads=list(two), net_tie_groups=[['3', '4']] if tied else [])
        return pcb
    out, along = ((0.0, 0.0), (-0.45, 0.45)), ((0.0, 0.0), (-0.45, 0.0))
    got = gate(shunt(True), line(*out), out)
    check('1. a sense pad inside the current pad it is tied to: the line straight out of it fails no route', not got[1], got)
    got = gate(shunt(True), line(*along), along)
    check('1. ...one that runs on over the current pad does', [h[0] for h in got[1]] == [None], got)
    got = gate(shunt(False), line(*out), out)
    check('1. ...and so does the first, where no footprint ties the two', [h[0] for h in got[1]] == [None], got)
    peg = lambda y: Pad(pad_number='', net_id=0, net_name='', shape='circle', global_x=0.3, global_y=y, local_x=0.0, local_y=0.0,  # noqa: E731
                        size_x=0.6, size_y=0.6, layers=['*.Cu', '*.Mask'], drill=0.3, pad_type='np_thru_hole', component_ref='J1')

    def pegged(y):
        pcb = board()
        pcb.pads_by_net[0] = [peg(y)]
        pcb.footprints['J1'] = Footprint(reference='J1', footprint_name='plug', x=0.0, y=0.0, rotation=0.0, layer='F.Cu', pads=[peg(y)])
        return pcb
    got = [gate(pegged(y), line(start, cell), [start, cell])[1] for y in (0.28, 0.45)]
    check('1. a line over or beside the mask opening round an unplated hole fails no route', got == [[], []], got)
    got = gate(pegged(0.1), line(start, cell), [start, cell])
    check('1. ...over the hole itself it does', [h[0] for h in got[1]] == [None], got)
    pcb = board()
    pcb.segments = [Segment(start_x=0.3, start_y=-1.0, end_x=0.3, end_y=1.0, width=0.1, layer='F.Cu', net_id=2)]
    got = gate(pcb, line(start, cell), [start, cell])
    check('1. a track in the way fails it as before', [h[0] for h in got[1]] == [None], got)

    # ---- 2
    def far(pcb, exact, path, laid=True, end=0):
        x, y = AT.to_float(path[end][0], path[end][1])
        segs = [line(exact, (x, y))] if laid else []
        return [h[1] for h in S._neck_route_terminal_grazes(segs, path, AT, *((exact, None) if end == 0 else (None, exact)), pcb, 1, CFG) if h[3:] == ('far',)]
    path = [(30, 2, 0), (30, 1, 0), (34, -3, 0)]
    got = far(board(), (0.1, 0.0), path)
    check("2. a path that begins 2.9 mm from its terminal: the line there is no last bit", len(got) == 1 and abs(got[0] - math.dist((0.1, 0.0), (3.0, 0.2))) < 1e-9, got)
    check('2. ...at its other end too', len(far(board(), (0.1, 0.0), path[::-1], end=-1)) == 1)
    check("2. ...not to a corner of the grid square the terminal stands in", far(board(), (2.95, 0.12), path) == [] and far(board(), (2.91, 0.11), path) == [])
    check('2. ...nor where the line was not laid', far(board(), (0.1, 0.0), path, laid=False) == [])
    check("2. ...nor inside the net's own pad", far(board(pad(1, 2.8, 0.2, 0.9, 0.9)), (2.6, 0.0), path) == [])
    check('2. ...nor where the terminal lies on the last leg', far(board(), (3.0, -0.15), [(30, 2, 0), (30, 1, 0), (30, -8, 0)]) == [])
    own, names = board(pad(1, 3.2, 0.3, 0.9, 0.9)), LAYERS
    check("2. a path that ends in the net's own pad, far from the terminal, is joined there",
          S._weld_point((30, 2, 0), (0.1, 0.0, 'F.Cu'), own, 1, AT, names) == (3.0, 0.2, 'F.Cu'), S._weld_point((30, 2, 0), (0.1, 0.0, 'F.Cu'), own, 1, AT, names))
    check('2. ...to the terminal where it is near, or the cell in no pad on its layer',
          S._weld_point((30, 2, 0), (3.02, 0.21, 'F.Cu'), own, 1, AT, names) == (3.02, 0.21, 'F.Cu')
          and S._weld_point((30, 2, 1), (0.1, 0.0, 'In1.Cu'), own, 1, AT, names) == (0.1, 0.0, 'In1.Cu'))

    # ---- 3
    here, there = pad(1, 0.0, 0.0, ref='C1'), pad(1, 3.0, 0.0, ref='C2')
    pcb = board(here, there)
    cells = [(2, 3, 0), (30, 0, 1)]            # (in C1 on its own layer; the pour's, under C2)
    got = [p.component_ref for p in S._net_pads_near(pcb, 1, cells, AT, LAYERS)]
    check("3. a side's pour under another side's pad does not make it this side's", got == ['C1'] and S._net_pad_near(pcb, 1, cells, AT, LAYERS) is here, got)
    got = [p.component_ref for p in S._net_pads_near(pcb, 1, [(30, 0, 0)], AT, LAYERS)]
    check('3. ...a cell in it on its own layer does', got == ['C2'], got)

    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
