#!/usr/bin/env python3
"""A bus's lay on the other buses' copper that leaves only SINGLE lanes open, and no violation, leaves them to the
group's router -- no loop again on that copper (awx/whole_route.py: router_left; route_bus.bus_leftovers).

  python3 tests/test_622_router_left.py

The loop again on the other buses' copper re-solves the whole bus for the few lanes a lay left open. A single net
left open is the group's router's once every bus has laid: route.py lays it on the group's board, every lane held,
narrowing that net alone where it must. A pair's lane is not: route.py lays a net, not a coupled pair.

1. a lay with single lanes open and no violation: those lanes, named;
2. ...not where one open lane is a pair's (either leg open);
3. ...not where the lay made a violation;
4. ...not a lay with nothing open, nor no lay at all.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import whole_route as wr  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


LEGS = {'A0': ('A0',), 'A1': ('A1',), 'A2': ('A2',), 'CLK': ('CLK_P', 'CLK_N')}
lay = lambda open_, drc=0: dict(open=len(open_), open_nets=list(open_), drc=drc)  # noqa: E731

check('1. single lanes open, no violation: the router\'s, named', wr.router_left(lay(['A0', 'A2']), LEGS) == ['A0', 'A2'],
      wr.router_left(lay(['A0', 'A2']), LEGS))
check('2. ...not with a pair\'s leg open', wr.router_left(lay(['A0', 'CLK_N']), LEGS) is None)
check('2. ...nor with both legs open', wr.router_left(lay(['CLK_P', 'CLK_N']), LEGS) is None)
check('3. ...not where the lay made a violation', wr.router_left(lay(['A0'], drc=1), LEGS) is None)
check('4. ...not a lay with nothing open, nor none at all',
      wr.router_left(lay([]), LEGS) is None and wr.router_left(None, LEGS) is None)

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
