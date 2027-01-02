"""#1540: the anneal prices a zone member's escape from its containment zone
as an AREA -- the mm outside times the courtyard's half-perimeter -- the
way it prices a part off the board.

In plain mm the pull home lost to the mm2 of overlap a member would cost to
get back in, so the anneal left zone members outside their zones and every
seed ended illegal. Keep-out and exclusive-zone terms are already mm2 and
keep their price.

Rows (what the overlap charges a part by itself, on a placement made by hand):
  - a member 2 mm past its zone's tolerance costs 2 x (w + h);
  - a keep-out intrusion of 3 mm2 still costs 3, beside it;
  - a member inside its zone (at or under the tolerance) costs nothing;
  - a part with no claims costs nothing.

    python3 tests/test_1540_zone_escape_priced_as_area.py
"""

import sys

from placement_rig import part, placement

W, H = 6.0, 2.0     # the member's courtyard, at (10, 5): x 7 to 13, y 4 to 6
BOX = (-W / 2, -H / 2, W / 2, H / 2)
OWN_ZONE, KEEPOUT = 3, 0


def main():
    fails = []

    def ok(label, intent, want):
        pl = placement([part(BOX, intent=intent)], [(10.0, 5.0, 0.0)])
        got = pl.overlap([0])
        good = abs(got - want) < 1e-9
        print(f"  [{'ok' if good else 'FAIL'}] {label}: {got:g}"
              f"{'' if good else f' (want {want:g})'}")
        if not good:
            fails.append(label)

    # the zone ends at x = 10.5, 2.5 mm short of the part, 0.5 mm allowed; the
    # keep-out takes 1.5 x 2 mm of its west end
    zone, ko = (OWN_ZONE, (0.0, 0.0, 10.5, 20.0), 0.5, False), (KEEPOUT, (0.0, 0.0, 8.5, 20.0), 0.0, False)
    ok('2 mm past the zone costs 2 x (w + h), a 3 mm2 keep-out costs 3', [zone, ko], 2.0 * (W + H) + 3.0)
    ok('a member at its tolerance costs nothing', [(OWN_ZONE, (0.0, 0.0, 12.5, 20.0), 0.5, False)], 0.0)
    ok('a part with no claims costs nothing', [], 0.0)

    print('ALL PASS' if not fails else f'{len(fails)} FAILED')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
