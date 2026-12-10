#!/usr/bin/env python3
"""The key a bus step's router round is judged by (awx/route_bus.py, router_round_key).

  python3 tests/test_622_router_round_key.py

After a group's lanes are laid, the step routes its leftovers and router buses with route.py, a round at a time, and
the round that stands is the least by this key. route.py may take up the escape of a signal outside those nets and
route that whole net to its far pad, among signals that have only their escapes: such a round can connect its own
net and leave others no way in the route step's plan. Those nets count with the open ones.

1. a round with one net fewer open that left two nets no way is NOT better than the round before it;
2. with no net left without a way the key is the open nets, the violations and the walled balls, as it was;
3. the nets left no way count with the open nets, before the violations and the walled balls;
4. a round whose violations could not be counted ranks after one with any count;
5. two rounds alike have the same key (the earlier stands: the loop takes a round only when it is less).
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import route_bus as rb  # noqa: E402

n_ok = n_all = 0


def check(ok, what):
    global n_ok, n_all
    n_all += 1
    n_ok += bool(ok)
    print(('ok   ' if ok else 'FAIL ') + what)


def grade(bus_open=(), router_open=(), drc=0, walled=()):
    """a board_grade as a router round reads it"""
    return {'open': list(bus_open), 'router': {'open': list(router_open)}, 'drc': {'n': drc},
            'walled': {'walled': list(walled)}}


# ---- 1. one net fewer open, two left no way
before = rb.router_round_key(grade(bus_open=['B1'], router_open=['R1']))
after = rb.router_round_key(grade(bus_open=['B1']), boxed=['S1', 'S2'])
check(not after < before, f"1. a round that connected its net and left two others no way is not the better one -- "
      f"{after} against {before}")
check(rb.router_round_key(grade(bus_open=['B1'])) < before,
      "1. ...and the same round with a way left for every net is")

# ---- 2. nothing left without a way: the key as it was
g = grade(bus_open=['B1', 'B2'], router_open=['R1'], drc=4, walled=['U1.A1'])
check(rb.router_round_key(g) == (3, 4, 1) == rb.router_round_key(g, boxed=[]),
      f"2. open nets (the buses' and the router buses'), violations, walled balls -- {rb.router_round_key(g)}")

# ---- 3. the order of the key
check(rb.router_round_key(grade(drc=9, walled=['a', 'b'])) < rb.router_round_key(grade(), boxed=['S1']),
      '3. a net left no way outweighs violations and walled balls, as an open net does')
check(rb.router_round_key(grade(), boxed=['S1']) == rb.router_round_key(grade(router_open=['R1'])),
      '3. ...and counts as one open net counts')
check(rb.router_round_key(grade(drc=1)) < rb.router_round_key(grade(drc=2))
      and rb.router_round_key(grade(drc=1, walled=['a'])) > rb.router_round_key(grade(drc=1)),
      '3. then the violations, then the walled balls')

# ---- 4. violations not counted
k = rb.router_round_key(grade(drc=None))
check(k[1] == math.inf and rb.router_round_key(grade(drc=10 ** 6)) < k,
      '4. a round whose violations could not be counted ranks after any count')

# ---- 5. alike
check(rb.router_round_key(grade(bus_open=['B1']), boxed=['S1']) == rb.router_round_key(grade(bus_open=['B1']),
                                                                                         boxed=['S2']),
      '5. two rounds alike have the same key')

print(f'{n_ok}/{n_all} checks passed')
sys.exit(0 if n_ok == n_all else 1)
