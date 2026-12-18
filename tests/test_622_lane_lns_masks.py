#!/usr/bin/env python3
"""A neighbourhood's model is put together by masks, the same model as one variable and one constraint at a time
(awx/lane_lns.py: Model.kept, Model.build).

  python3 tests/test_622_lane_lns_masks.py

Each call of the lanes' own search sends CP-SAT the whole model with every variable outside its neighbourhood held at
the plan's value and every constraint that reads none of its free variables left empty. Read one variable and one
constraint at a time in Python, a call of a coupled solve of four buses (10^5 variables, 5 x 10^5 constraints) spent
the solver's threads' waiting time on that; it is now put together from arrays read once, and the held variables' bytes
are made again only where the plan has moved. The bytes must be the very ones -- the search is the same call for call
only if every call's model is.

A model of the kind the search reads -- lanes in a row, each with a place, crossings between neighbours, an aux shared
by several lanes, and intervals with a no-overlap and a cumulative over them:
1. the constraints a neighbourhood keeps are those a one-at-a-time reading keeps, for single lanes, runs of lanes
   and random sets;
2. its model's bytes are those a one-at-a-time reading puts together, for the first call and for calls after the
   plan moved (in a few variables, and in all);
3. a search from a start gives the same plan twice.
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


N, P, UNIT = 24, 8, 1000


def model():
    """(the model, its start, the lanes' map): N lanes at P places, neighbours apart, a crossing bit each pair; each
    lane an interval at its place, no two of a lane's three neighbours' overlapping, a cumulative over all; an aux
    read by four lanes"""
    m = cp_model.CpModel()
    rng = random.Random(7)
    tgt = [rng.randrange(P) for _ in range(N)]
    x, own, cross, cost, ivs = [], {}, [], [], []
    for i in range(N):
        xi, ui = m.new_int_var(0, P - 1, f'x{i}'), m.new_bool_var(f'u{i}')
        m.add(xi == tgt[i]).only_enforce_if(ui.Not())
        iv = m.new_interval_var(xi, 1, xi + 1, f'iv{i}')
        x.append(xi)
        ivs.append(iv)
        own[f'L{i}'] = [xi.index, ui.index]
        cost.append(UNIT * ui)
    for i in range(N - 1):
        ci = m.new_bool_var(f'c{i}')
        m.add(x[i] < x[i + 1]).only_enforce_if(ci)
        m.add(x[i] > x[i + 1]).only_enforce_if(ci.Not())
        cross.append((f'L{i}', f'L{i + 1}', [ci.index]))
    for i in range(0, N - 2, 3):
        m.add_no_overlap([ivs[i], ivs[i + 2]])
    m.add_cumulative(ivs, [1] * N, 4)
    for i in range(0, N - 3, 4):
        s = m.new_int_var(0, 4 * P, f's{i}')         # (an aux shared by four lanes)
        m.add(s == sum(x[i:i + 4]))
        d = m.new_int_var(0, 4 * P, f'd{i}')
        m.add(d >= s - 2 * P)
        cost.append(d)
    m.minimize(sum(cost))
    maps = {'': {'lanes': [f'L{i}' for i in range(N)], 'own': own, 'cross': cross}}
    # a start: the plan of a solve with every lane at a place no neighbour shares
    s_ = cp_model.CpSolver()
    s_.parameters.num_workers = 1
    s_.parameters.max_deterministic_time = 5.0
    st = s_.solve(m)
    assert st in (cp_model.OPTIMAL, cp_model.FEASIBLE), 'the test model has no plan'
    start = [s_.value(m.get_int_var_from_proto_index(i)) for i in range(len(m.proto.variables))]
    return m, start, maps


def kept_ref(M, free):
    inc = np.zeros(M.nc, dtype=bool)
    for v in np.nonzero(free)[0].tolist():
        inc[M.vc[v]] = True
    for c in np.nonzero(inc)[0].tolist():
        for j in M.civ.get(c, ()):
            inc[j] = True
        for u in M.iv_users.get(c, ()):
            inc[u] = True
            for j in M.civ[u]:
                inc[j] = True
    return inc


def build_ref(M, val, free, inc):
    vl, fl, il = val.tolist(), free.tolist(), inc.tolist()
    parts = [M.vbytes[i] if fl[i] else M._fx(vl[i]) for i in range(M.nv)]
    parts += [M.cbytes[i] if il[i] else M.EMPTY for i in range(M.nc)]
    return b''.join(parts)


def main():
    m, start, maps = model()
    M = lane_lns.Model(lane_lns.model_bytes(m), maps)
    check('0. the model has scheduling constraints and intervals', bool(M.civ) and bool(M.iv_users))
    rng = random.Random(11)
    frees = []
    for k in M.lanes:
        frees.append(M.free_of([k]))
    for i in range(0, N - 5, 5):
        frees.append(M.free_of(M.lanes[i:i + 5]))
    for _ in range(12):
        frees.append(M.free_of(rng.sample(M.lanes, rng.randrange(1, N))))
    frees.append(np.zeros(M.nv, dtype=bool))
    frees.append(np.ones(M.nv, dtype=bool))
    bad = [i for i, f in enumerate(frees) if not np.array_equal(M.kept(f), kept_ref(M, f))]
    check(f'1. the kept constraints of {len(frees)} neighbourhoods are the one-at-a-time reading\'s', not bad,
          f'differ at {bad[:5]}')
    val = np.asarray(start, dtype=np.int64)
    plans = [val]
    v2 = val.copy()
    for i in rng.sample(range(M.nv), 5):      # (a plan moved in a few variables: each within its domain)
        lo, hi = M.dom[i][0], M.dom[i][-1]
        v2[i] = lo if v2[i] != lo else hi
    plans.append(v2)
    plans.append(np.array([M.dom[i][-1] for i in range(M.nv)], dtype=np.int64))   # (and in nearly all)
    plans.append(val)
    bad = []
    for j, pv in enumerate(plans):
        for i, f in enumerate(frees):
            inc = M.kept(f)
            data, nf = M.build(pv, f, inc)
            ref = build_ref(M, pv, f, inc)
            if data[:len(ref)] != ref or nf != int(f.sum()):
                bad.append((j, i))
    check(f'2. the bytes of {len(plans) * len(frees)} calls\' models (four plans in turn) are the one-at-a-time '
          f'reading\'s', not bad, f'differ at {bad[:5]}')
    a1, s1 = lane_lns.search(m, start, maps, seed=5, unit=float(UNIT))
    a2, s2 = lane_lns.search(m, start, maps, seed=5, unit=float(UNIT))
    check('3. the same plan twice', a1.values == a2.values and (s1.calls, s1.rounds) == (s2.calls, s2.rounds)
          and s1.M.is_plan(np.asarray(a1.values)))
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'all checks passed')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
