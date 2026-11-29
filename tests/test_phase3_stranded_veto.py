#!/usr/bin/env python3
"""A tap retry that leaves a ripped net with no route at all is abandoned, whatever its own net gained
(py_router/phase3_routing.py: `_phase3_abandon_retry`, the default `stranded` metric).

  python3 tests/test_phase3_stranded_veto.py

When a multipoint net's tap route fails the route step rips blockers and retries; the ripped nets are then routed
again round the retry's copper. The default rule weighed pads -- keep the retry unless the nets left with no route
lost more pads than the retried net gained -- and so kept a retry that joined three more pads of a rail that stayed
open at the price of a routed two-pad net: one more open net on a board graded by its open nets first. Now a net
left with no route vetoes the retry.

1. A retry that gained three pads and stranded a two-pad net is abandoned. (The old rule kept it.)
2. A retry that gained two pads and stranded a four-pad net is abandoned (the control: so it was).
3. A retry that stranded nothing is kept (the control: so it was).
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

BAD = []
N = [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def judge(failed_before, failed_after, stranded_pads):
    """the default metric's verdict on a retry that took the net from `failed_before` unjoined pads to
    `failed_after`, leaving nets of `stranded_pads` joined pads each with no route: (abandon, what it says)"""
    from phase3_routing import _phase3_abandon_retry
    pads = lambda n: [{'x': float(k), 'y': 0.0} for k in range(n)]  # noqa: E731
    stranded = [((100 + k, None, [100 + k], True), lost) for k, lost in enumerate(stranded_pads)]
    return _phase3_abandon_retry('stranded', None, None, None, 1, {'failed_pads_info': pads(failed_before)},
                                 {'failed_pads_info': pads(failed_after)}, stranded, {}, {}, [], [], {})


def main():
    abandon, said = judge(27, 24, [2])
    check('1. a retry that joined three pads and left a routed two-pad net with no route is abandoned', abandon,
          said)
    abandon, said = judge(10, 8, [4])
    check('2. a retry that joined two pads and left a four-pad net with no route is abandoned (the control)',
          abandon, said)
    abandon, said = judge(27, 24, [])
    check('3. a retry that left no net without a route is kept (the control)', not abandon, said)
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
