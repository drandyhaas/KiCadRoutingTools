#!/usr/bin/env python3
"""#622 `awx/whole_solve.core_minimal`: the rules core of a check minimized in NO MORE WORK THAN THE VERDICT'S OWN.

A check with no plan names a sufficient set of its rules (CP-SAT's assumptions); the minimization drops each in turn
and keeps it out when the rest still has no plan. It used to spend up to a fixed work a probe on every rule, so the
check ran many times as long as the search it checks. Now the probes' deterministic work in all is at most the
verdict's, and a rule it does not get to -- or one a probe could not decide -- is kept: the verdict's core holds as it
stands.

On a synthetic model (no board): pigeons that must each sit in one of fewer holes, each pigeon's rule its own
assumption, and rules that bind nothing. What this asserts:

  1. det_work reads the solve's deterministic work off its response;
  2. a budget of nothing asks nothing: the verdict's core kept whole;
  3. an ample budget: the minimal core, the pigeons' rules alone;
  4. the verdict's own work as the budget: the probes spend no more (past it only by CP-SAT's own check of a work
     limit), every rule unasked is kept, the minimal core is inside what is kept, and what is kept still has no plan;
  5. the same answer and the same work on a second run (deterministic work, never a clock);
  6. the small cores sought after the first (cores_after) share what the budget leaves: found with room, not sought
     with none, and never past it.
"""
import os
import sys
try:
    import ortools  # noqa: F401  (the bus step plans with CP-SAT)
except ImportError as exc:
    # ipc-migration's requirements.txt leaves OR-Tools out (its protobuf
    # cannot share the plugin's venv with kicad-python's), as its siblings
    # say: a declared SKIP, not a failure
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'awx'))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))

from ortools.sat.python import cp_model  # noqa: E402
import whole_solve as ws  # noqa: E402

failures = []


def check(ok, what):
    print(f'  [{"ok" if ok else "FAIL"}] {what}')
    if not ok:
        failures.append(what)


def model(n=8, free=4):
    """n + 1 pigeons and n holes, each pigeon's rule (it sits somewhere) an assumption; `free` rules binding nothing"""
    m = cp_model.CpModel()
    lits = {}
    x = [[m.NewBoolVar('') for _h in range(n)] for _p in range(n + 1)]
    for p in range(n + 1):
        a = m.NewBoolVar(f'sit{p}')
        lits[(f'P{p}', 'room')] = a
        m.AddBoolOr(x[p]).OnlyEnforceIf(a)
    for h in range(n):
        m.AddAtMostOne([x[p][h] for p in range(n + 1)])
    for q in range(free):
        b = m.NewBoolVar(f'free{q}')
        lits[(f'F{q}', 'space')] = b
        y = m.NewIntVar(0, 10, '')
        m.Add(y >= q).OnlyEnforceIf(b)
    return m, lits


def verdict(m, lits):
    """the check's verdict as whole_solve asks it: one worker, every rule assumed, its first answer"""
    keys = sorted(lits)
    m.ClearAssumptions()
    m.AddAssumptions([lits[k] for k in keys])
    s = ws.cp_seed.solver()
    s.parameters.num_workers = 1
    s.parameters.stop_after_first_solution = True
    s.parameters.max_deterministic_time = ws.CHECK_WORK
    r = s.Solve(m)
    return s, r, keys


def still_infeasible(m, lits, kept):
    m.ClearAssumptions()
    m.AddAssumptions([lits[k] for k in kept])
    s = ws.cp_seed.solver()
    s.parameters.num_workers = 1
    return s.Solve(m) == cp_model.INFEASIBLE


def main():
    m, lits = model()
    s, r, keys = verdict(m, lits)
    check(r == cp_model.INFEASIBLE, 'the model has no plan with every rule held')
    w_v = ws.det_work(s)
    check(w_v == s.response_proto.deterministic_time and w_v > 0,
          f'det_work is the response\'s deterministic work ({w_v:.4f})')
    pigeons = sorted(k for k in keys if k[0].startswith('P'))

    kept, st, spent, unasked = ws.core_minimal(m, keys, lits, [], 0.0)
    check(kept == keys and not st and spent == 0 and unasked == len(keys),
          f'a budget of nothing asks nothing: the core kept whole ({len(kept)} rules, {unasked} unasked)')

    kept, st, spent, unasked = ws.core_minimal(m, keys, lits, [], float('inf'))
    check(sorted(kept) == pigeons and unasked == 0,
          f'an ample budget: the minimal core, the pigeons\' rules alone ({len(kept)} of {len(keys)}, {dict(st)})')
    full_work = spent

    kept, st, spent, unasked = ws.core_minimal(m, keys, lits, [], w_v)
    # (past it only by CP-SAT's own check of a work limit: a ten-thousandth of a unit on this model)
    check(spent <= w_v + 1e-3, f'bounded by the verdict: the probes spend {spent:.4f}, the verdict {w_v:.4f} '
          f'(unbounded {full_work:.4f})')
    check(unasked > 0 and set(pigeons) <= set(kept) and len(kept) >= len(pigeons),
          f'every rule unasked or undecided is kept: {len(kept)} kept, {unasked} unasked, {dict(st)}')
    check(still_infeasible(m, lits, kept), 'what is kept still has no plan: the core is valid')

    again = ws.core_minimal(m, keys, lits, [], w_v)
    check(again[0] == kept and again[1] == st and again[2] == spent,
          'the same rules, statuses and work on a second run')

    # 6. the small cores after the first, in what the budget leaves: two cores of two rules each, the first set free
    m2 = cp_model.CpModel()
    x, y = m2.NewBoolVar('x'), m2.NewBoolVar('y')
    l2 = {(n, 'layers'): m2.NewBoolVar(n) for n in ('a', 'b', 'c', 'd', 'e')}
    m2.Add(x == 1).OnlyEnforceIf(l2[('a', 'layers')])
    m2.Add(x == 0).OnlyEnforceIf(l2[('b', 'layers')])
    m2.Add(y == 1).OnlyEnforceIf(l2[('c', 'layers')])
    m2.Add(y == 0).OnlyEnforceIf(l2[('d', 'layers')])
    inv = {v.Index(): k for k, v in l2.items()}
    first = [('a', 'layers'), ('b', 'layers')]
    got, w_a = ws.cores_after(m2, first, l2, inv, [], float('inf'))
    check(sorted(got) == sorted(first + [('c', 'layers'), ('d', 'layers')]),
          f'an ample budget: the second small core found after the first ({sorted(got)})')
    got, w_a = ws.cores_after(m2, first, l2, inv, [], 0.0)
    check(got == first and w_a == 0, 'no budget left after the minimization: no core sought, nothing spent')
    got, w_a = ws.cores_after(m, sorted(pigeons), lits, {v.Index(): k for k, v in lits.items()}, [], 0.05)
    check(w_a <= 0.05 + 1e-3, f'the search spends no more than it is left ({w_a:.4f} of 0.05)')

    if failures:
        print(f'FAIL test_622_core_minimization_bound: {len(failures)} problem(s)')
        for f in failures:
            print('  ' + f)
        sys.exit(1)
    print('PASS test_622_core_minimization_bound: the core minimized in no more work than its verdict, the rules it '
          'does not reach kept, the core still valid, the same on every run')


if __name__ == '__main__':
    main()
