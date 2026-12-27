#!/usr/bin/env python3
"""A net drawn in small arcs is whole, and as long as it is drawn (net_queries._net_track_graph).

  python3 tests/test_arc_pieces_measured.py

An arc is read as sixteen chords or more, so those of a small one are shorter than the 0.02 mm within which two ends of copper count as one place. Taken
for one place, the two ends of such a chord lose its length, and a chord between two of them, read after both, leaves them parted: the nets that designers
drew with round corners read as "not joined by tracks", or as up to 70 ps too early for the strobe they are drawn to.

1. a way of ten half circles of 0.1 mm between two pads: joined, in whatever order the file has them, and as long as it is drawn;
2. the same way in chords, each a track of its own;
3. two ends 0.015 mm apart are still one place, and two that stand 0.13 mm apart are not;
4. one short piece alone, the link from a track's end to its pad's centre, is no curve: the pair step's estimate of what its clean-up leaves reads the
   net as without it (counted, it had the run end at the pad's centre and measured from the pad's edge straight there, short by what the track bends);
5. a curve that lies in a pad goes on there as a straight piece does: its points, each within 0.02 mm of the next but one, are no branches, which would join the
   pad where they stand and leave out what the net runs in it. An arc, and the smallest bump a meander can be left with.
"""
import contextlib
import io
import math
import os
import random
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
N, BAD = [0], []


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def board(path, items):
    """a net from U1's pad at (10, 10) to U2's at (20, 10), its copper the ITEMS"""
    head = ('(kicad_pcb (version 20241229) (generator "t") (generator_version "9.0")\n  (general (thickness 1.6))\n  (paper "A4")\n'
            '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n  (net 0 "")\n  (net 1 "A")\n')
    pads = ''.join(f'  (footprint "t:P" (layer "F.Cu") (uuid "f{r}") (at {x} 10)\n    (property "Reference" "{r}" (at 0 -2 0) (layer "F.SilkS") (uuid "r{r}"))\n'
                   f'    (pad "1" smd rect (at 0 0) (size 0.3 0.3) (layers "F.Cu") (net 1 "A") (uuid "p{r}"))\n  )\n' for r, x in (('U1', 10), ('U2', 20)))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(head + pads + '\n'.join(items) + '\n  (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) (uuid "e"))\n)\n')
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def track(k, x1, y1, x2, y2):
    return f'  (segment (start {x1:.6f} {y1:.6f}) (end {x2:.6f} {y2:.6f}) (width 0.1) (layer "F.Cu") (net 1) (uuid "s{k}"))'


def measured(pcb):
    """(mm of the way between the two pads, None where there is none; mm of its pieces)"""
    from net_queries import net_match_length, way_between
    a, b = (next(p for p in pcb.pads_by_net[1] if p.component_ref == r) for r in ('U1', 'U2'))
    way = way_between(pcb, 1, a, b)
    return net_match_length(pcb, 1, mode='pin_pair', pads=('U1.1', 'U2.1')), way and math.fsum(p[6] for p in way)


def main():
    r, left, tail = 0.1, 13.0, 15.0                                        # (ten half circles from x = 13 to x = 15)
    arcs = [f'  (arc (start {left + 2 * r * k:.6f} 10) (mid {left + 2 * r * k + r:.6f} {10 - r * (-1) ** k:.6f}) (end {left + 2 * r * (k + 1):.6f} 10) (width 0.1) '
            f'(layer "F.Cu") (net 1) (uuid "a{k}"))' for k in range(10)]
    ends = [track('l', 10, 10, left, 10), track('r', tail, 10, 20, 10)]
    want = 3 + 5 + 10 * math.pi * r
    with tempfile.TemporaryDirectory(prefix='arc_pieces_') as td:
        path = os.path.join(td, 'b.kicad_pcb')
        for seed in range(3):
            its = [*ends, *arcs]
            random.Random(seed).shuffle(its)
            pcb = board(path, its)
            chord = max(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in pcb.segments if getattr(s, 'arc', 0) or len(pcb.segments) > 100
                        and abs(s.start_x - s.end_x) < 1)
            mm, pieces = measured(pcb)
            check(f'1. arcs, order {seed}: whole, and as long as drawn', chord < 0.02 and mm is not None and pieces is not None and abs(mm - want) < 0.02 and abs(pieces - want) < 0.02,
                  f'{mm} {pieces} for {want:.3f}, chords of {chord:.4f}')
        turn = [(left + r * (2 * k + 1) - r * math.cos(math.pi * j / 16), 10 - (-1) ** k * r * math.sin(math.pi * j / 16)) for k in range(10) for j in range(16)] + [(tail, 10)]
        its = ends + [track(k, *a, *b) for k, (a, b) in enumerate(zip(turn, turn[1:]))]
        for seed in range(3):
            random.Random(seed).shuffle(its)
            mm, pieces = measured(board(path, its))
            check(f'2. chords, order {seed}: whole, and as long as drawn', mm is not None and pieces is not None and abs(mm - want) < 0.02 and abs(pieces - want) < 0.02,
                  f'{mm} {pieces} for {want:.3f}')
        for off, whole in ((0.015, True), (0.13, False)):
            mm, _p = measured(board(path, [track('l', 10, 10, 14, 10), track('r', 14 + off, 10, 20, 10)]))
            check(f"3. two ends {off} mm apart: {'one place' if whole else 'two'}", (mm is not None) == whole, str(mm))
        from net_queries import net_signal_length
        run = [track('a', 10, 10, 10.1, 10.1), track('b', 10.1, 10.1, 20.01, 10.1), track('c', 20.01, 10.1, 20.01, 10)]
        bare, linked = (net_signal_length(board(path, its), 1) for its in (run, [*run, track('d', 20.01, 10, 20, 10)]))
        check('4. the link to a pad\'s centre leaves the length as it was', bare is not None and abs(linked - bare) < 1e-6, f'{bare} without it, {linked} with it')
        on = [track('u', 10.1, 10.1, 10.1, 12), track('o', 10.1, 12, 20, 12), track('d', 20, 12, 20, 10)]
        c = 0.1 * math.sqrt(0.5)
        turned = f'  (arc (start 10 10) (mid {10 + c:.6f} {10.1 - c:.6f}) (end 10.1 10.1) (width 0.1) (layer "F.Cu") (net 1) (uuid "q"))'
        bump = [track('a', 10, 10, 10.1, 10), track('b', 10.1, 10, 10.10075, 10.00075), track('c', 10.10075, 10.00075, 10.1015, 10), track('e', 10.1015, 10, 20, 10)]
        for what, its, plain in (('an arc', [turned, *on], [track('s', 10, 10, 10.1, 10.1), *on]), ('a bump', bump, [track('s', 10, 10, 20, 10)])):
            (mm, pieces), (want, whole) = measured(board(path, its)), measured(board(path, plain))
            check(f'5. {what} in a pad: as long as with a straight piece there', want is not None and mm is not None and abs(mm - want) < 0.002 and abs(pieces - whole) < 0.002,
                  f'{mm} {pieces} for {want} {whole}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
