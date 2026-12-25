#!/usr/bin/env python3
"""A blind via cuts the pours of the layers it reaches, and no other.

The router's picture of a pour (plane_fill_model) took every via of another net for a hole in every pour. A row of blind
vias from the front to the first inner layer then parted the ground on the back, which KiCad pours whole, and the route
step laid tracks to join it.

A row of vias of another net stands across a strip of ground on the first inner layer and across one on the back:

1. blind vias: the inner strip is in two pieces, the back's is one;
2. through vias: both are in two;
3. blind vias laid once the picture stands: it is mended to the same;
4. a blind via of the ground's own keeps an island of its own layer (KiCad leaves out what nothing stands on), none of the
   back.

    python3 tests/test_blind_via_cuts_the_pours_it_reaches.py
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

from synth import make_net, make_pad, make_pcb, make_via            # noqa: E402
from kicad_parser import BoardInfo, Zone                            # noqa: E402
from plane_fill_model import get_fill_models, kept_fill             # noqa: E402

FAILS = []
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']


def ok(what, got, want):
    print(('  ok    ' if got == want else '  FAIL  ') + what + ('' if got == want else f': {got}, not {want}'))
    if got != want:
        FAILS.append(what)


def board(vias=()):
    pads = [make_pad(1, x, 10.0, ref=f'J{x:.0f}', net_name='GND', size_x=1.0, size_y=1.0, layers=('*.Cu',), drill=0.6,
                     pad_type='thru_hole') for x in (4.0, 26.0)]
    zones = [Zone(net_id=1, net_name='GND', layer=l, polygon=[(0.5, 8), (29.5, 8), (29.5, 12), (0.5, 12)], clearance=0.2,
                  min_thickness=0.2) for l in ('In1.Cu', 'B.Cu')]
    return make_pcb(nets={1: make_net(1, 'GND'), 2: make_net(2, 'S')}, pads_by_net={1: pads}, vias=list(vias), zones=zones,
                    board_info=BoardInfo(layers={0: 'F.Cu', 4: 'In1.Cu', 6: 'In2.Cu', 31: 'B.Cu'}, copper_layers=LAYERS,
                                         board_bounds=(0.0, 0.0, 30.0, 20.0)))


def row(kind, x=15.0, net=2):
    return [make_via(x, 8.0 + 0.5 * k, net_id=net, size=0.45, drill=0.2, via_type=kind,
                     layers=('F.Cu', 'In1.Cu') if kind == 'blind' else ('F.Cu', 'B.Cu')) for k in range(9)]


def pieces(pcb):
    """{layer: the pieces the ground's strip is in}, by the pads at its two ends"""
    models = get_fill_models(pcb, 1)
    return {l: len({models[l][0].query_component(x, 9.0) for x in (5.0, 25.0)}) for l in ('In1.Cu', 'B.Cu')}


def main():
    ok('no via: whole', pieces(board()), {'In1.Cu': 1, 'B.Cu': 1})
    ok('blind vias: the inner strip alone is cut', pieces(board(row('blind'))), {'In1.Cu': 2, 'B.Cu': 1})
    ok('through vias: both', pieces(board(row('through'))), {'In1.Cu': 2, 'B.Cu': 2})
    pcb = board()
    pieces(pcb)
    pcb.vias.extend(row('blind'))
    ok('blind vias laid once the picture stands', pieces(pcb), {'In1.Cu': 2, 'B.Cu': 1})
    # an island between two rows: of 9.5 .. 14.5 on the layers cut, with a blind via of the ground's own on it
    for own, want in (((), {'In1.Cu': False, 'B.Cu': False}), (row('blind', x=12.0, net=1)[4:5], {'In1.Cu': True, 'B.Cu': False})):
        pcb = board([*row('through', x=9.0), *row('through', x=15.0), *own])
        models = get_fill_models(pcb, 1)
        got = {}
        for z in pcb.zones:
            m = models[z.layer][0]
            fill = kept_fill(pcb, z, m)
            i, j = int((12.6 - m.x0) / m.cell), int((9.0 - m.y0) / m.cell)
            got[z.layer] = bool(fill[i, j]) if fill is not None else None
        ok(f"an island {'with a blind via of its own' if own else 'with nothing on it'}: kept on", got, want)
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
