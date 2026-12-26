#!/usr/bin/env python3
"""The lanes' own neighbourhood search solves several calls at the same time and gives one plan (awx/lane_lns.py: THE
ROUNDS).

  python3 tests/test_622_lane_lns_rounds.py

A small model of the kind the search reads -- lanes in a row, each at one of a few places, a unit where it is off its
target and a tie-break by how far, a crossing between every two neighbours that keeps them apart -- searched from a
plan far from its best:
1. the plan it returns is a plan of the whole model (CP-SAT, every variable held) and its objective the whole
   model's reading of it, below the start's by whole units;
2. some round held several calls, or the rounds are not tested here;
3. the same model, start and seed give the same plan again, variable for variable;
4. and the same plan with one thread for four: nothing depends on which call ends first;
5. it tells whoever asks how far it is before every round, the plan's cost never higher than before, and gives the
   same plan for it.
"""
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if os.path.basename(
    os.path.dirname(os.path.abspath(__file__))) == 'tests' else os.getcwd()
sys.path.insert(0, os.path.join(ROOT, 'awx'))
try:
    import numpy as np
    from ortools.sat.python import cp_model
except ImportError:
    print('SKIP: numpy / ortools are not installed')
    sys.exit(77)
import lane_lns  # noqa: E402

FAILS = []


def check(name, ok, detail=''):
    print(f'  {"ok  " if ok else "FAIL"} {name}' + (f' -- {detail}' if detail and not ok else ''))
    if not ok:
        FAILS.append(name)


N, P, UNIT = 80, 10, 1000


def model():
    """(the model, its start, the lanes' map): N lanes, each at one of P places; neighbours at different places, which
    of the two is before a crossing's bit; a lane off its target costs a unit, and its distance a tie-break"""
    rng = random.Random(4)
    m = cp_model.CpModel()
    tgt = [rng.randrange(P) for _ in range(N)]
    x, start, own, cross, cost = [], {}, {}, [], []
    for i in range(N):
        xi, ui, di = m.new_int_var(0, P - 1, f'x{i}'), m.new_bool_var(f'u{i}'), m.new_int_var(0, P - 1, f'd{i}')
        m.add(xi == tgt[i]).only_enforce_if(ui.Not())
        m.add_abs_equality(di, xi - tgt[i])
        x.append(xi)
        own[f'L{i}'] = [xi.index, ui.index, di.index]
        at = (3 * i) % P                # (the start: every lane somewhere, no two neighbours at one place)
        start.update({xi.index: at, ui.index: int(at != tgt[i]), di.index: abs(at - tgt[i])})
        cost.append(UNIT * ui + di)
    for i in range(N - 1):
        ci = m.new_bool_var(f'c{i}')
        m.add(x[i] < x[i + 1]).only_enforce_if(ci)
        m.add(x[i] > x[i + 1]).only_enforce_if(ci.Not())
        cross.append((f'L{i}', f'L{i + 1}', [ci.index]))
        start[ci.index] = int((3 * i) % P < (3 * i + 3) % P)
    m.minimize(sum(cost))
    maps = {'': {'lanes': [f'L{i}' for i in range(N)], 'own': own, 'cross': cross}}
    return m, [start[i] for i in range(len(start))], maps


def main():
    m, start, maps = model()
    a1, s1 = lane_lns.search(m, start, maps, seed=3, unit=float(UNIT))
    M = s1.M
    v1 = np.asarray(a1.values, dtype=np.int64)
    o0 = M.value_obj(np.asarray(start, dtype=np.int64))
    print(f'{N} lanes: {s1.calls} calls in {s1.rounds} rounds, {s1.solved - s1.calls} solved again, '
          f'{o0:.0f} -> {s1.obj:.0f}')
    check('1. the plan returned is a plan of the whole model', M.is_plan(v1))
    check('1. its objective is the whole model\'s reading of it', abs(M.value_obj(v1) - a1.ObjectiveValue()) < 0.5)
    check('1. it is below the start by whole units', a1.ObjectiveValue() <= o0 - UNIT, f'{o0} -> {a1.ObjectiveValue()}')
    check('2. some round held several calls', s1.rounds < s1.solved, f'{s1.rounds} rounds, {s1.solved} calls')
    a2, s2 = lane_lns.search(m, start, maps, seed=3, unit=float(UNIT))
    same = (s1.calls, s1.rounds, s1.solved)
    check('3. the same plan again', a2.values == a1.values and (s2.calls, s2.rounds, s2.solved) == same)
    four, lane_lns.AT_ONCE = lane_lns.AT_ONCE, 1
    try:
        a3, s3 = lane_lns.search(m, start, maps, seed=3, unit=float(UNIT))
    finally:
        lane_lns.AT_ONCE = four
    check('4. the same plan on one thread', a3.values == a1.values and (s3.calls, s3.rounds, s3.solved) == same)
    told = []
    a4, s4 = lane_lns.search(m, start, maps, seed=3, unit=float(UNIT), bound=-5.0, tell=lambda best, bound: told.append((best, bound)))
    check('5. told before every round, from the start\'s cost down', len(told) == s4.rounds and told[0] == (o0, -5.0)
          and all(b[0] <= a[0] for a, b in zip(told, told[1:])), f'{len(told)} of {s4.rounds}: {told[:3]}')
    check('5. the same plan for it', a4.values == a1.values and (s4.calls, s4.rounds, s4.solved) == same)
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'all checks passed')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
