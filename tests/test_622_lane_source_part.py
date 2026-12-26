#!/usr/bin/env python3
"""The part a lane starts at (awx/braid.py: sources): the one the bus's nets come from, whatever pad of its net stands nearest its tooth.

  python3 tests/test_622_lane_source_part.py

1. nets of two pads: the pad that is not where the lane ends;
2. a termination right at the tooth, nearer than the ball: the ball's part all the same -- and with one on every net, or on both legs of a pair;
3. a tooth that ends nearer a ball of the destination than its own: never the destination;
4. a net alone with a resistor: the larger part;
5. a net the common part has no pad of starts at a part of its own.
"""
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import braid  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'))
    if not ok:
        BAD.append(what)


pad = lambda ref, x, y: types.SimpleNamespace(component_ref=ref, global_x=x, global_y=y)           # noqa: E731


def run(nets, sizes):
    """`nets` {name: ([pads], tooth, the part it ends at)}"""
    pcb = types.SimpleNamespace(footprints={r: types.SimpleNamespace(pads=[None] * n) for r, n in sizes.items()})
    return braid.sources(pcb, list(nets), {n: (i, types.SimpleNamespace(pads=ps)) for i, (n, (ps, _t, _d)) in enumerate(nets.items())},
                         {n: (t, (20.0, 0.0), d) for n, (_ps, t, d) in nets.items()})


N = {f'n{i}': ([pad('A', 0, i), pad('B', 20, i)], (3.0, float(i)), 'B') for i in range(4)}
SIZE = {'A': 100, 'B': 60, 'R1': 2, 'R2': 2, 'C': 80}
got = run(N, SIZE)
check('1. two pads: the one it does not end at', set(got.values()) == {'A'}, got)
M = dict(N, t=([pad('A', 0, 9), pad('R1', 3.1, 9), pad('B', 20, 9)], (3.0, 9.0), 'B'))
got = run(M, SIZE)
check('2. a termination at the tooth: the array it comes from all the same', set(got.values()) == {'A'}, got)
got = run({n: ([*ps, pad('R1' if i % 2 else 'R2', t[0] + 0.1, t[1])], t, d) for i, (n, (ps, t, d)) in enumerate(N.items())}, SIZE)
check('2. ...one on every net', set(got.values()) == {'A'}, got)
got = run({n: ([*ps, pad('R1', t[0] + 0.1, t[1])], t, d) for n, (ps, t, d) in list(N.items())[:2]}, SIZE)
check('2. ...one resistor across both legs of a pair alone: the larger part', set(got.values()) == {'A'}, got)
got = run({n: (ps, (19.0, t[1]), d) for n, (ps, t, d) in N.items()}, SIZE)
check('3. a tooth beside a ball of the destination: never that', set(got.values()) == {'A'}, got)
got = run({'t': M['t']}, SIZE)
check('4. a net alone: the larger of its two parts', got == {'t': 'A'}, got)
got = run(dict(N, t=([pad('A', 0, 9), pad('C', 3.1, 9), pad('B', 20, 9)], (3.0, 9.0), 'B')), {**SIZE, 'C': 300})
check('4. ...of one with a pad on a larger part the others have none on: the part they all come from', set(got.values()) == {'A'}, got)
got = run(dict(N, o=([pad('C', 0, 12), pad('B', 20, 12)], (3.0, 12.0), 'B')), SIZE)
check('5. a net from another part starts there', got == {**{n: 'A' for n in N}, 'o': 'C'}, got)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
