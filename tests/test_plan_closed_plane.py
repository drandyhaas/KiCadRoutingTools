#!/usr/bin/env python3
"""A route run's plan gives the pads of a net poured on a CLOSED plane their vias (py_router/plan_together.py, `shut`, with
KICAD_PLAN_TOGETHER=1).

  python3 tests/test_plan_closed_plane.py

The autorouter's first pass keeps every signal off the ground planes: those layers have a cost below 0. The plan read such a
layer as none at all, so a ground pad had no pour to reach and no via of the plan's: the most numerous supply pads of a board
were left to the plane step, after every signal lay, and of the nets a planned pass left open most were that ground.

1. Two ground pads, the plane on a closed layer: each has its via from the plan, no track runs on the closed layer, and the
   signals are planned as before.
2. A ground pad whose one way to a place for a via the signals would take: every net is planned, and the pad has its via.
3. A closed layer two nets pour on, side by side: each pad's via stands in its own net's pour.
"""
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import test_plan_keepouts as K                                              # noqa: E402  (its board and its plan)

CLOSED = (1.0, -1.0, 1.0, 1.0)      # (the layers' costs: In1.Cu closed to the routes)


def tracks(results, layer):
    return [s for r in results for s in r['new_segments'] if s.layer == layer]


def main():
    tmp = tempfile.mkdtemp(prefix='plan_closed_')

    path = os.path.join(tmp, 'two.kicad_pcb')
    K.write_board(path, K.SIGNALS + [('G1', 10.0, 6.0, 'G', 'F.Cu', 0.4, 0.4), ('G2', 14.0, 14.0, 'G', 'B.Cu', 0.4, 0.4)],
                  [('G', 'In1.Cu', K.FULL)])
    taps, routes, lines, _pcb = K.plan(path, ['S', 'T', 'U'], costs=CLOSED)
    K.check('1. each ground pad has its via from the plan', sorted(taps) == ['G at G1.1', 'G at G2.1'] and
            all(len(r['new_vias']) == 1 for r in taps.values()), f'{sorted(taps)}; {lines[1:2]}')
    K.check('1. no track runs on the closed layer', not tracks([*taps.values(), *routes.values()], 'In1.Cu'))
    K.check('1. the signals are planned', sorted(routes) == ['S', 'T', 'U'], f'{sorted(routes)}')

    # 2. a pad between two walls, its one way out upward, and two signals that would pass before it
    path = os.path.join(tmp, 'gap.kicad_pcb')
    wall = [(f'W{k}', x, 10.0, f'W{k}', layer, 0.4, 8.0) for k, (x, layer) in enumerate(
        ((9.5, 'F.Cu'), (10.5, 'F.Cu'), (9.5, 'B.Cu'), (10.5, 'B.Cu'), (10.0, 'B.Cu')))]
    pads = wall + [('G1', 10.0, 13.6, 'G', 'F.Cu', 0.3, 0.6), ('G2', 4.0, 4.0, 'G', 'F.Cu', 0.4, 0.4)]
    pads += [(f'{n}{k}', x, y, n, 'F.Cu', 0.3, 0.3) for n, y in (('S', 14.4), ('T', 14.8)) for k, x in enumerate((8.0, 12.0))]
    K.write_board(path, pads, [('G', 'In1.Cu', K.FULL)])
    taps, routes, lines, _pcb = K.plan(path, ['S', 'T'], costs=CLOSED)
    K.check('2. the pad behind the signals has its via, and the signals their ways', 'G at G1.1' in taps and
            sorted(routes) == ['S', 'T'], f'{sorted(taps)}, {sorted(routes)}; {lines[:2]}')

    path = os.path.join(tmp, 'split.kicad_pcb')
    halves = [('G', 'In1.Cu', [(0.5, 0.5), (9.8, 0.5), (9.8, 19.5), (0.5, 19.5)]),
              ('P', 'In1.Cu', [(10.2, 0.5), (19.5, 0.5), (19.5, 19.5), (10.2, 19.5)])]
    K.write_board(path, K.SIGNALS + [('G1', 9.4, 6.0, 'G', 'F.Cu', 0.4, 0.4), ('P1', 10.6, 6.0, 'P', 'F.Cu', 0.4, 0.4)], halves)
    taps, routes, lines, _pcb = K.plan(path, ['S', 'T', 'U'], costs=CLOSED)
    at = {n: [v.x for v in r['new_vias']] for n, r in taps.items()}
    K.check("3. each pad's via stands in its own net's pour", len(at) == 2 and all(x < 9.8 for x in at.get('G at G1.1', [99])) and
            all(x > 10.2 for x in at.get('P at P1.1', [0])), f'{at}')

    print(f'\n{K.N[0] - len(K.BAD)} of {K.N[0]} checks hold' + (': FAIL ' + '; '.join(K.BAD) if K.BAD else ''))
    return 1 if K.BAD else 0


if __name__ == '__main__':
    sys.exit(main())
