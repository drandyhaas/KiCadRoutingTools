#!/usr/bin/env python3
"""The bus chain's grade counts KiCad's violations its input board already carried apart from the ones the routing
made (awx/chain_after_bus.split_preexisting, the corpus grader's baseline subtraction).

  python3 tests/test_622_chain_grade_preexisting.py

A part placed with a pad inside the board's edge rule is flagged by KiCad on the input and on every board routed from
it; no routing step can fix it, and the chain's grade counted it as a copper violation of the run. KiCad's JSON
violations here are built by hand (no kicad-cli needed):

1. a violation the input carries -- same type, same items, same places -- is pre-existing, not new;
2. a violation the input does not carry is new;
3. occurrences count one by one: two alike on the routed board and one on the input leave one new;
4. the same items at another place (a part a step moved) are new;
5. the witness: with no baseline every violation is new.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
import chain_after_bus as cab                                 # noqa: E402

fails = []


def check(ok, what):
    print(('PASS: ' if ok else 'FAIL: ') + what)
    if not ok:
        fails.append(what)


def v(type_, *items):
    return {'type': type_, 'description': f'{type_} (actual differs board to board)',
            'items': [{'description': d, 'pos': {'x': x, 'y': y}, 'uuid': f'u{i}'}
                      for i, (d, x, y) in enumerate(items)]}


EDGE_A = v('copper_edge_clearance', ('Segment on Edge.Cuts', 10.0, 0.0), ('Pad 1 [n1] of P1 on TOP', 10.1, 0.2))
EDGE_B = v('copper_edge_clearance', ('Segment on Edge.Cuts', 20.0, 0.0), ('Pad 1 [n2] of P2 on TOP', 20.1, 0.2))
CLR = v('clearance', ('Track [n3] on F.Cu', 5.0, 5.0), ('Via [n4] on F.Cu - B.Cu', 5.1, 5.0))


def main():
    new, old = cab.split_preexisting([EDGE_A, EDGE_B, CLR], [EDGE_A, EDGE_B])
    check(old == [EDGE_A, EDGE_B], f'1: the two edge flags the input carries are pre-existing ({len(old)})')
    check(new == [CLR], f'2: the clearance violation the input does not carry is new ({len(new)})')
    new, old = cab.split_preexisting([EDGE_A, EDGE_A], [EDGE_A])
    check(len(new) == 1 and len(old) == 1, f'3: two alike against one on the input: 1 new ({len(new)}), '
                                           f'1 pre-existing ({len(old)})')
    moved = v('copper_edge_clearance', ('Segment on Edge.Cuts', 10.0, 0.0), ('Pad 1 [n1] of P1 on TOP', 10.6, 0.2))
    new, old = cab.split_preexisting([moved], [EDGE_A])
    check(new == [moved] and not old, '4: the same pad flagged at another place is new')
    new, old = cab.split_preexisting([EDGE_A, CLR], [])
    check(new == [EDGE_A, CLR] and not old, '5: the witness -- with no baseline every violation is new')
    print('chain grade pre-existing: ' + ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
