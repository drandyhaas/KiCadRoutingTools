#!/usr/bin/env python3
"""The exact fill's clusters join what touches, as KiCad joins it.

KiCad joins two pieces of a net's copper on a layer where their shapes overlap.
The clusters the oracle takes its links from asked for less: the centre of a via
or the end of a track inside a fill, a track's end on a pad. So on a net with one
real gap a weld was laid as well for each place that KiCad had already:

  1. a via whose ring laps the edge of the pour, its centre just outside;
  2. a track that crosses a piece of pour and ends on neither side in it;
  3. a track over a pad's corner that ends beyond it on both sides;
  4. a pad inside a filled square of the net's own, drawn on the board.

And a blind via joins no pour of a layer it does not reach (5).

    python3 tests/test_exact_clusters_what_touches.py
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

from synth import make_net, make_pad, make_pcb, make_seg, make_via   # noqa: E402

FAILS = []


def box(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def clusters(islands, segs=(), vias=(), pads=()):
    from kicad_exact_fill import exact_clusters
    from kicad_parser import BoardInfo
    pcb = make_pcb(nets={1: make_net(1, 'GND')}, pads_by_net={1: list(pads)}, segments=list(segs), vias=list(vias),
                   board_info=BoardInfo(layers={0: 'F.Cu', 4: 'In1.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'In1.Cu', 'B.Cu'],
                                        board_bounds=(0, 0, 40, 40)))
    return len(exact_clusters(pcb, 1, islands))


def ok(what, got, want):
    print(('  ok    ' if got == want else '  FAIL  ') + what + ('' if got == want else f': {got} pieces, not {want}'))
    if got != want:
        FAILS.append(what)


def main():
    pour, pad = [('F.Cu', box(0, 0, 10, 10))], make_pad(1, 20, 5, ref='R1')
    for dx, want in ((0.25, 1), (0.35, 2)):
        ok(f'a via of 0.6 mm, its centre {dx} mm outside the pour, a track to a pad',
           clusters(pour, [make_seg(10 + dx, 5, 20, 5)], [make_via(10 + dx, 5, size=0.6, net_id=1)], [pad]), want)
    across = [('F.Cu', box(0, 0, 10, 10)), ('F.Cu', box(12, 0, 14, 10))]
    ok('a track across a piece of pour', clusters(across, [make_seg(5, 5, 20, 5)], pads=[pad]), 1)
    # (the pad reaches 0.25 mm from its centre: a track of 0.2 mm, 0.3 mm off it, laps it by 0.05)
    ends = [make_pad(1, 15, 5.3, ref='R2'), make_pad(1, 25, 5.3, ref='R3')]
    ok("a track over a pad's side", clusters([], [make_seg(15, 5.3, 25, 5.3)], pads=[pad] + ends), 1)
    ends = [make_pad(1, 15, 5.4, ref='R2'), make_pad(1, 25, 5.4, ref='R3')]
    ok('and one that passes it by', clusters([], [make_seg(15, 5.4, 25, 5.4)], pads=[pad] + ends), 2)
    square = box(18, 3, 22, 7)
    drawn = [make_seg(*square[k - 1], *square[k], width=0.1) for k in range(4)]
    for s in drawn:
        s.graphic, s.graphic_ring, s.graphic_filled = True, square, True
    ok("two pads in a filled square of the net's own", clusters([], drawn, pads=[pad, make_pad(1, 21, 6, ref='R4', size_x=.5, size_y=.5)]), 1)
    blind = make_via(5, 5, size=0.6, net_id=1)
    blind.via_type, blind.layers = 'blind', ['F.Cu', 'In1.Cu']
    ok('a blind via over a pour it does not reach',
       clusters([('F.Cu', box(0, 0, 10, 10)), ('B.Cu', box(0, 0, 10, 10))], vias=[blind]), 2)
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
