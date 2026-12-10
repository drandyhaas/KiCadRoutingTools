#!/usr/bin/env python3
"""The side of a part a lane's own fixed end holds it to (awx/corridor.py: end_side; awx/whole_geo.py's static sides).

  python3 tests/test_622_end_side.py

The whole route's geometry holds every lane to ONE side of each island (a part's pads) it passes, and a lane whose own
tooth or berth lies in the island's span is PINNED to the side its end stands on: it cannot move there. Read off the
island's box alone, an end INSIDE the box -- between the part's pads, as a source array between a shield footprint's
two header rows -- was pinned by which half of the box it stood in: every tooth on the source's far half was held to
the far end of a 36 mm header and its lane went round it and back, three times its length. On a spine of its own
(east along y = 0: the offset is y, the column at s the line x = s) this pins:

1. an end beside the part's box, in its span, is on that side of it (as before);
2. an end inside the box whose column meets none of the part's pads is on no side (None) -- wherever it stands in the
   box, the far half included;
3. an end inside the box with a pad of the part across its column is on the side of that pad it stands on;
4. ...and on no side when that pad is farther than the reach `win` from it;
5. an end ON the part's copper (another lane's stub or via where this lane's end stands) keeps the box's middle;
6. an end outside the part's span, or no fixed end, pins nothing;
7. whole_geo pins every lane end through end_side -- no pin read off an island's box middle is left.
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import corridor as cor  # noqa: E402

BAD = []


def check(what, got, want):
    if got != want:
        BAD.append(what)
    print(('ok   ' if got == want else 'FAIL ') + what + ('' if got == want else f': {got!r}, wanted {want!r}'))


def main():
    print('=' * 60)
    print("a lane's fixed end and the side of a part it holds the lane to")
    print('=' * 60)
    if not hasattr(cor, 'end_side'):
        print('FAIL: corridor.end_side is missing -- a fixed end inside a part\'s box is pinned by the box\'s middle')
        return 1
    sp = cor.Spine([(0.0, 0.0), (60.0, 0.0)])
    # a shield footprint: two rows of 1.6 mm through-hole pads, 2.54 apart, at x = -5 and x = 40, from y = -10 to 26
    rows = [(x - 0.8, y - 0.8, x + 0.8, y + 0.8) for x in (-5.0, 40.0) for y in [-10.0 + 2.54 * i for i in range(15)]]
    box = (min(r[0] for r in rows), max(r[2] for r in rows), min(r[1] for r in rows), max(r[3] for r in rows))
    g, win = 0.146, 3.5
    mid = (box[2] + box[3]) / 2
    check('1. beside the box, below it: below', cor.end_side(sp, 10.0, box[2] - 1.0, box, rows, g, win), -1)
    check('1. ...above it: above', cor.end_side(sp, 10.0, box[3] + 1.0, box, rows, g, win), 1)
    check('2. inside the box, between the rows, its far half: no side',
          cor.end_side(sp, 10.0, mid + 6.0, box, rows, g, win), None)
    check('2. ...its near half: no side', cor.end_side(sp, 10.0, mid - 6.0, box, rows, g, win), None)
    # a pad of the part across the end's own column (a third row's pin at x = 10, y = 3)
    pin = rows + [(9.2, 2.2, 10.8, 3.8)]
    check('3. inside the box, a pad across its column below it: above that pad',
          cor.end_side(sp, 10.0, 5.0, box, pin, g, win), 1)
    check('3. ...above it: below that pad', cor.end_side(sp, 10.0, 1.0, box, pin, g, win), -1)
    check('4. that pad farther than the reach: no side', cor.end_side(sp, 10.0, 12.0, box, pin, g, win), None)
    # (the end on that pad: below the box's middle, and a second one above it)
    check("5. on the part's copper below the box's middle: below", cor.end_side(sp, 10.0, 3.0, box, pin, g, win), -1)
    hi = rows + [(9.2, 11.2, 10.8, 12.8)]
    check("5. ...above it: above", cor.end_side(sp, 10.0, 12.0, box, hi, g, win), 1)
    check('6. outside the span: nothing', cor.end_side(sp, 45.0, mid + 6.0, box, rows, g, win), None)
    check('6. no fixed end: nothing', cor.end_side(sp, 10.0, None, box, rows, g, win), None)

    geo = open(os.path.join(ROOT, 'awx', 'whole_geo.py'), encoding='utf-8').read()
    body = geo[geo.index('def static_sides('):geo.index("log('pass 1')")]
    check('7. whole_geo pins through corridor.end_side', '_cor.end_side(' in body, True)
    left = re.findall(r'ot_\w* < \(oa\w* \+ ob\w*\) / 2', body)
    check("7. ...no end pinned by an island box's middle left", left, [])
    uses = len(re.findall(r'\bend_pin\(', body)) - 1
    check('7. ...the split, the push along a row, the rows and the forced side all read it', uses, 4)
    if BAD:
        print(f'FAIL: {len(BAD)} check(s)')
        return 1
    print("PASS: a fixed end holds its lane to a part's side only where it stands beside it or beside its pads")
    return 0


if __name__ == '__main__':
    sys.exit(main())
