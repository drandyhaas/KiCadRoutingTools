"""lane_lns.py -- THE LANES' OWN NEIGHBOURHOOD SEARCH: a lanes-stage plan model (whole_solve's, whole_joint's coupled
one) improved from a plan of it by solving the small model of a NEIGHBOURHOOD OF LANES -- every other variable a
constant at the plan's value -- on one CP-SAT worker, and keeping a better answer; one such call at a time while
calls find, several at the same time where they do not (THE ROUNDS).

Why: CP-SAT's own neighbourhood workers build each of theirs from the WHOLE presolved model (60k variables, 81k
constraints on a coupled solve of four buses); a call there costs about a second and a half of a worker, and a search
of 100 batches was still descending when its batches ran out. A neighbourhood of lanes read straight off the model is
one to a few thousand variables: solved in tens to hundreds of milliseconds, most of them to their optimum.

THE NEIGHBOURHOOD of lanes Ls at the plan val. Each variable has an OWNER: a lane (its changes, their activity, its
runs' layers and layer literals) or a crossing (its place, its mover bit, its lanes' before-bits and layer literals at
it) -- the plan model's own map (whole_solve's lane_map) -- and an aux variable every small constraint (8 variables at
most, not a scheduling one) of which reads one owner alone is that owner's too (adopted, to a fixpoint). Free: every
variable of the lanes of Ls and of every crossing with one of them, and every SHARED aux (owned by none) met from those
through small constraints without passing a variable another owner holds. Every other variable is a constant at val.
The model: every constraint with a free variable, the intervals its scheduling constraints name, as written in the
whole model (the same variable indices); every other constraint EMPTY (its index kept: intervals are named by index);
each variable's domain its own if free, else [val, val]; the objective the free variables' terms with the constants'
as its offset; val the hint. EXACT: an answer keeps every constraint of the whole model (a constraint left out reads
constants only, which val kept), and its objective is the whole model's.

THE SEARCH: GRAPH neighbourhoods (a seed lane -- by its share of the objective half the time, else any -- and the
lanes met breadth first in the lanes' graph, two lanes adjacent where a crossing, a shared aux or a scheduling
constraint joins them, in a random order) and WINDOWS (K lanes in a row of a bus's entry order), in turn; once
STALL_MIN calls in a row have gained no unit, each round a lane least seen since the last such gain. K adapts per
kind: a call proved optimal within its work grows it, one stopped by its work shrinks it. Each call a deterministic
work limit (DET) on one worker with its own seed, the draw seeded: the same model and start give the same plan on any
machine at any load. It ENDS -- on events of the search, never a clock -- where STALL_MIN calls in a row gained less
than a unit (a via) and every lane was in COVER neighbourhoods since the last such gain; or where a call that freed
every variable proved its answer optimal (the model's optimum); or where the plan is within a unit of a bound the
caller's own search proved on this model (the stop CP-SAT's plan-finders make, absolute_gap_limit a unit less one).

THE ROUNDS. A call is CP-SAT's time (97% of the search's), and one after another on one thread they left the solve's
other threads waiting: the calls of a ROUND are drawn together from the plan as it stands and solved at the same time,
AT_ONCE on a thread each -- every call still one worker under its own work limit, its seed its number. Their answers
are taken in a fixed order, never the order they ended in: first those that FOUND NOTHING, each the look at the plan
that a call alone is; then those that found a better plan, in the order drawn. One of these goes on the plan where
every variable its model held constant still has the value it was solved with (the round's first always): the
constraints it kept read its own variables and those constants, every other constraint none of its variables, so the
plan with it keeps them all, and its objective is read off the whole model. Where an answer before it changed one of
its constants, it is not taken: its neighbourhood is solved again, first in the next round, and the search does not
end while one waits. A round is one call, and one more for every two in a row that last found nothing, ROUND at most:
while calls find, the search is the one it was, each call from the plan the one before left; where they stop finding
-- the STALL_MIN calls its end waits for most of all -- the round fills the threads. Each answer taken is a CALL,
counted as it is taken (the calls, the stall count, the lanes' cover): a round's calls that found nothing are counted
before the one that found, as made first -- where that one gains a unit they are wiped with every count before it,
having looked at the plan before the gain; where it gains less they stand, as any call before a tie-break's gain does.
K: a kind's draws of one round are at its K and at the size a step beside it in turn -- the two sizes it moves
between, one call at a time, where it has found its place -- and the round's answers move it as they would have one at
a time, each from the size it was drawn at: proved at K or above, K goes a step above that size; stopped by its work
at K or below, a step below it.
The finds stay one after another because a found answer does change what the others read: in a bus's own model every
two lanes are joined by a constraint that reads a free variable of each (three buses of 47 to 53 lanes: all pairs),
and every one of 208 found answers changed a constant of the neighbourhood drawn next; in two coupled models of four
buses 16 of 29 and 29 of 29 did. The rounds carry the calls that find nothing."""
import ctypes
import math
import os
import random
import tempfile
import threading
import time

import numpy as np

DET = 1.0               # a call's deterministic work limit (CP-SAT's deterministic seconds, one worker)...
# ...and in a COUPLED model (several buses: whole_joint) a call's work grows with its model: DET x its free variables /
# COUPLED_PER where that is more, at most DET_MAX. Its broken couplings need many lanes of a bus moved at once, and a
# call that frees them needs the work: a four-bus coupled solve stalled at 5554.7 vias-worth on calls of work 1
# (CP-SAT's search: 3765.3), and reached 3765.3 with the work scaled; on one bus's own model the scaling only cost (a
# 52-lane bus's own solve: 3x the CPU for the same plan)
COUPLED_PER = 3000
DET_MAX = 16.0
K0 = 6                  # a kind's first neighbourhood: this many lanes
STALL_MIN = 40          # the search ends where this many calls in a row gained less than a UNIT (a via, the callers')...
COVER = 3               # ...and every lane was in this many neighbourhoods since the last such gain
AT_ONCE = 4             # a round's calls are solved this many at the same time, a thread each -- the solve's own
#                         count of workers: its other stages' (the step's other threads wait for the search)
ROUND = 2 * AT_ONCE     # a round's calls, at most: twice the threads -- three calls in five end proved within a
#                         fraction of their work, and a thread that ends one takes the round's next
STACK = 64 << 20        # a solving thread's stack: each call ran on the main thread's before; a thread's can be 512 kB
ARITY = 64              # the shared aux are met through constraints of at most this many variables
ADOPT = 8               # ...and adopted through those of at most this many
DEG_MAX = 64            # a shared aux read by more constraints than this is freed, never walked through
# a call's CP-SAT parameters beyond one worker, its work limit and its seed: ONE presolve pass -- the model is small,
# and its constants are what presolve would find (measured, a 52-lane bus's first solve and its coupled solve: the
# same CPU reached 238.1 against 239.2 and 1218.3 against 1221.6 vias-worth with it)
CALL = {'max_presolve_iterations': 1}

_VARINT = None


def _enc():
    global _VARINT
    if _VARINT is None:
        from google.protobuf.internal import encoder
        _VARINT = encoder._VarintBytes
    return _VARINT


def _sv(x):
    return _enc()(x & 0xFFFFFFFFFFFFFFFF)


def _ld(field, payload):
    v = _enc()
    return v((field << 3) | 2) + v(len(payload)) + payload


# ---------------------------------------------------------------------------------------------- CP-SAT on bytes
_LIB = []


def _lib():
    """libortools' C entry SolveCpModelWithParameters (model and parameter bytes in, response bytes out -- the C API
    ortools' own Go and C wrappers call); the Python API takes a model only as an object or as text"""
    if not _LIB:
        import ortools
        d = os.path.join(os.path.dirname(ortools.__file__), '.libs')
        names = sorted(f for f in os.listdir(d) if f.startswith('libortools') and ('.so' in f or f.endswith('.dylib')))
        if not names:
            raise RuntimeError(f'lane_lns: no libortools in {d} -- the own neighbourhood search needs its C entry')
        lib = ctypes.CDLL(os.path.join(d, names[0]))
        lib.SolveCpModelWithParameters.restype = None
        lib.SolveCpModelWithParameters.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_int,
                                                   ctypes.POINTER(ctypes.c_void_p), ctypes.POINTER(ctypes.c_int)]
        libc = ctypes.CDLL(None)
        libc.free.argtypes = [ctypes.c_void_p]
        _LIB[:] = [lib, libc]
    return _LIB


def solve_bytes(model_bytes, **params):
    """a CpSolverResponse: the model's bytes solved under `params` (SatParameters fields)"""
    from ortools.sat import cp_model_pb2, sat_parameters_pb2
    lib, libc = _lib()
    pb = sat_parameters_pb2.SatParameters(**params).SerializeToString()
    res, n = ctypes.c_void_p(), ctypes.c_int()
    lib.SolveCpModelWithParameters(model_bytes, len(model_bytes), pb, len(pb), ctypes.byref(res), ctypes.byref(n))
    try:
        return cp_model_pb2.CpSolverResponse.FromString(ctypes.string_at(res, n.value))
    finally:
        libc.free(res)


def solve_many(jobs):
    """the responses of `jobs` [(model bytes, params)], in their order, solved AT_ONCE at a time, each on a thread
    (the C entry runs outside the interpreter's lock); a thread takes the next job as it ends one. Every job is waited
    for: nothing read here depends on which ended first"""
    _lib()                              # (loaded once, here, before two threads would each load it)
    out, nxt, lock = [None] * len(jobs), [0], threading.Lock()

    def run():
        while True:
            with lock:
                i = nxt[0]
                nxt[0] += 1
            if i >= len(jobs):
                return
            try:
                out[i] = solve_bytes(jobs[i][0], **jobs[i][1])
            except BaseException as e:      # (raised again below, on the caller's thread)
                out[i] = e

    old = threading.stack_size(STACK)
    try:
        ts = [threading.Thread(target=run) for _ in range(min(AT_ONCE, len(jobs)) - 1)]
        for t in ts:
            t.start()
    finally:
        threading.stack_size(old)
    run()
    for t in ts:
        t.join()
    for r in out:
        if isinstance(r, BaseException):
            raise r
    return out


# ---------------------------------------------------------------------------------------------- the model read
def _var_refs(c):
    """every variable a ConstraintProto reads (a literal as its variable), and the intervals (constraints) it names"""
    vs, iv = [], []
    for x in c.enforcement_literal:
        vs.append(x if x >= 0 else -x - 1)
    k = c.WhichOneof('constraint')
    if k is None:
        return vs, iv
    a = getattr(c, k)
    if k in ('bool_or', 'bool_and', 'at_most_one', 'exactly_one', 'bool_xor'):
        vs.extend(x if x >= 0 else -x - 1 for x in a.literals)
    elif k == 'linear':
        vs.extend(a.vars)
    elif k in ('lin_max', 'int_prod', 'int_div', 'int_mod'):
        vs.extend(a.target.vars)
        for e in a.exprs:
            vs.extend(e.vars)
    elif k == 'element':
        if a.HasField('linear_index'):
            vs.extend(a.linear_index.vars)
        if a.HasField('linear_target'):
            vs.extend(a.linear_target.vars)
        for e in a.exprs:
            vs.extend(e.vars)
        if a.index or a.target or len(a.vars):
            vs.extend([a.index, a.target] + list(a.vars))
    elif k == 'interval':
        for f in ('start', 'end', 'size'):
            vs.extend(getattr(a, f).vars)
    elif k == 'no_overlap':
        iv.extend(a.intervals)
    elif k == 'cumulative':
        vs.extend(a.capacity.vars)
        iv.extend(a.intervals)
        for e in a.demands:
            vs.extend(e.vars)
    elif k == 'all_diff':
        for e in a.exprs:
            vs.extend(e.vars)
    elif k == 'table':
        vs.extend(a.vars)
        for e in a.exprs:
            vs.extend(e.vars)
    else:
        raise ValueError(f'lane_lns: a {k} constraint is not read here')
    return vs, iv


class Model:
    """the plan model read once: its constraints' variables, their bytes, the owners (lanes, crossings, adopted aux)"""

    def __init__(self, raw, maps):
        from ortools.sat import cp_model_pb2
        P = self.P = cp_model_pb2.CpModelProto.FromString(raw)
        self.nv, self.nc = len(P.variables), len(P.constraints)
        cv_p, cv_v, self.civ, self.cbytes, self.kind = [0], [], {}, [], []
        for i, c in enumerate(P.constraints):
            vs, iv = _var_refs(c)
            self.kind.append(c.WhichOneof('constraint') or '')
            if iv:
                self.civ[i] = list(iv)
            cv_v.extend(sorted(set(vs)))
            cv_p.append(len(cv_v))
            self.cbytes.append(_ld(3, c.SerializeToString()))
        self.cv_p = np.array(cv_p, dtype=np.int64)
        self.cv_v = np.array(cv_v, dtype=np.int64)
        self.cv_n = np.diff(self.cv_p)
        self.sched_vars = {}
        for i, iv in self.civ.items():
            s = set()
            for j in iv:
                s.update(self.cv_v[self.cv_p[j]:self.cv_p[j + 1]].tolist())
            self.sched_vars[i] = sorted(s)
        self.arity = np.diff(self.cv_p)
        for i, s in self.sched_vars.items():
            self.arity[i] += len(s)
        self.walk = np.array([k_ != 'interval' for k_ in self.kind]) & (self.arity <= ARITY)
        for i in self.sched_vars:
            self.walk[i] = False
        vc = [[] for _ in range(self.nv)]
        for i in range(self.nc):
            for v in self.cv_v[self.cv_p[i]:self.cv_p[i + 1]].tolist():
                vc[v].append(i)
        for i, s in self.sched_vars.items():
            for v in s:
                vc[v].append(i)
        self.vc = vc
        self.deg = np.array([len(x) for x in vc])
        self.iv_users = {}
        for i, iv in self.civ.items():
            for j in iv:
                self.iv_users.setdefault(j, []).append(i)
        self.dom = [list(v.domain) for v in P.variables]
        self.vbytes = [_ld(2, v.SerializeToString()) for v in P.variables]
        o = P.objective
        if len(o.domain):
            raise ValueError('lane_lns: an objective with a domain is not read here')
        self.obj_v = np.array(list(o.vars), dtype=np.int64)
        self.obj_c = np.array(list(o.coeffs), dtype=np.int64)
        self.obj_off = o.offset
        self.obj_scale = o.scaling_factor or 1.0
        self.ocoef = np.zeros(self.nv, dtype=np.int64)
        self.ocoef[self.obj_v] = self.obj_c
        # the owners
        self.lanes, self.own, self.cross, self.lane_cross = [], {}, {}, {}
        for b, mp in maps.items():
            for n in mp['lanes']:
                self.lanes.append((b, n))
                self.own[(b, n)] = mp['own'][n]
                self.lane_cross[(b, n)] = []
            for a_, b_, vs in mp['cross']:
                self.cross[(b, a_, b_)] = vs
                self.lane_cross[(b, a_)].append((b, a_, b_))
                self.lane_cross[(b, b_)].append((b, a_, b_))
        self.owner = np.full(self.nv, -1, dtype=np.int64)
        self.owners = list(self.own) + list(self.cross)
        self.oid = {k: i for i, k in enumerate(self.owners)}
        for k, vs in list(self.own.items()) + list(self.cross.items()):
            self.owner[vs] = self.oid[k]
        self._adopt()
        self._fixed = {}
        self.EMPTY = _ld(3, b'')
        # (A CALL'S MODEL PUT TOGETHER BY MASKS: each variable's bytes and each constraint's, every variable's
        # constraints flat, the scheduling constraints and the intervals as arrays -- read here once. Put together one
        # variable and one constraint at a time in Python, a call's model of a coupled solve of four buses -- 10^5
        # variables, 5 x 10^5 constraints -- cost its search 9 s of 650, the solver's threads waiting; the bytes are
        # the same)
        self.vb_arr = np.empty(self.nv, dtype=object)
        self.vb_arr[:] = self.vbytes
        self.cb_arr = np.empty(self.nc, dtype=object)
        self.cb_arr[:] = self.cbytes
        self.vc_n = np.array([len(x) for x in vc], dtype=np.int64)
        self.vc_v = np.array([c for x in vc for c in x], dtype=np.int64)
        self.sched_c = np.array(sorted(self.civ), dtype=np.int64)
        self.iv_c = np.array(sorted(self.iv_users), dtype=np.int64)
        # (every constraint left out, EMPTY -- filled, never np.full: that reads a bytes value as a fixed-width string
        # and drops its trailing zero bytes, and EMPTY ends in one)
        self.empty_c = np.empty(self.nc, dtype=object)
        self.empty_c.fill(self.EMPTY)
        self._held = None               # (the plan the held variables' bytes were put together for, and those bytes)

    def _adopt(self):
        """an aux variable whose small constraints (ADOPT variables at most, not scheduling ones) reach ONE owner
        alone -- directly, or through other aux -- is that owner's. Order-independent: each aux's label rises from
        none to one owner to MANY (the absorbing top) as its neighbours' labels do, to a fixpoint"""
        MANY = -2
        own = self.owner
        lab = own.copy()                         # (-1 none yet; an owner; MANY)
        small = np.zeros(self.nc, dtype=bool)
        small[[i for i in range(self.nc) if self.arity[i] <= ADOPT and self.walk[i]]] = True
        aux = np.nonzero(own < 0)[0].tolist()
        nbr = {}
        for v in aux:
            us = set()
            for c in self.vc[v]:
                if small[c]:
                    us.update(self.cv_v[self.cv_p[c]:self.cv_p[c + 1]].tolist())
            us.discard(v)
            nbr[v] = sorted(us)
        changed = True
        while changed:
            changed = False
            for v in aux:
                if lab[v] == MANY:
                    continue
                x = lab[v]
                for u in nbr[v]:
                    y = lab[u]
                    if y == -1 or y == x:
                        continue
                    if x == -1 and y != MANY:
                        x = y
                    else:
                        x = MANY
                        break
                if x != lab[v]:
                    lab[v] = x
                    changed = True
        for v in aux:
            if lab[v] >= 0:
                own[v] = lab[v]
        self.owned_by = [[] for _ in self.owners]
        for v in np.nonzero(own >= 0)[0].tolist():
            self.owned_by[own[v]].append(v)

    def domain_bound(self):
        """a lower bound of the objective no search proved: each term at its least over its variable's domain"""
        lo = np.array([self.dom[v][0] for v in self.obj_v.tolist()], dtype=np.int64)
        hi = np.array([self.dom[v][-1] for v in self.obj_v.tolist()], dtype=np.int64)
        return float(self.obj_scale * (self.obj_off + int(np.minimum(self.obj_c * lo, self.obj_c * hi).sum())))

    def is_plan(self, val):
        """is `val` a plan of the whole model: every variable held at its value, every constraint, one worker"""
        vl = np.asarray(val, dtype=np.int64).tolist()
        r = solve_bytes(b''.join([self._fx(vl[i]) for i in range(self.nv)] + self.cbytes), num_workers=1)
        return r.status in (2, 4)

    def value_obj(self, val):
        return float(self.obj_scale * (self.obj_off + int(np.dot(self.ocoef, val))))

    def free_of(self, lanes):
        free = np.zeros(self.nv, dtype=bool)
        oids = set()
        for k in lanes:
            oids.add(self.oid[k])
            for x in self.lane_cross[k]:
                oids.add(self.oid[x])
        seed = [v for o in sorted(oids) for v in self.owned_by[o]]
        free[seed] = True
        st = list(seed)
        while st:
            v = st.pop()
            if self.deg[v] > DEG_MAX and self.owner[v] < 0:
                continue
            for c in self.vc[v]:
                if not self.walk[c]:
                    continue
                for u in self.cv_v[self.cv_p[c]:self.cv_p[c + 1]].tolist():
                    if not free[u] and self.owner[u] < 0:
                        free[u] = True
                        st.append(u)
        return free

    def _fx(self, x):
        b = self._fixed.get(x)
        if b is None:
            b = self._fixed[x] = _ld(2, _ld(2, _sv(x) + _sv(x)))
        return b

    def kept(self, free):
        """the constraints a neighbourhood's model keeps (a mask): every one with a free variable, the intervals its
        scheduling ones name, the scheduling ones that name its intervals"""
        inc = np.zeros(self.nc, dtype=bool)
        inc[self.vc_v[np.repeat(free, self.vc_n)]] = True
        with_free = inc.copy()
        for c in self.sched_c[with_free[self.sched_c]].tolist():
            inc[self.civ[c]] = True
        for c in self.iv_c[with_free[self.iv_c]].tolist():
            for u in self.iv_users[c]:
                inc[u] = True
                inc[self.civ[u]] = True
        return inc

    def reads(self, free, inc):
        """the variables a neighbourhood's model READS (a mask): its free ones, and every variable of a constraint it
        keeps (`inc`) -- a scheduling constraint's through its intervals, which are kept with it. Two plans that agree
        on these give the same model but for the objective's offset"""
        m = free.copy()
        m[self.cv_v[np.repeat(inc, self.cv_n)]] = True
        return m

    def build(self, val, free, inc=None):
        """(the neighbourhood model's bytes, its free variables' count)"""
        fv = np.nonzero(free)[0]
        if inc is None:
            inc = self.kept(free)
        vl = val.tolist()
        # (each variable held: its bytes at the plan's value -- put together again only where the plan moved since)
        if self._held is None:
            held = np.empty(self.nv, dtype=object)
            held[:] = [self._fx(x) for x in vl]
        else:
            was, held = self._held
            for i in np.nonzero(val != was)[0].tolist():
                held[i] = self._fx(vl[i])
        self._held = (val.copy(), held)
        vp = held.copy()
        vp[free] = self.vb_arr[free]
        cp = self.empty_c.copy()
        cp[inc] = self.cb_arr[inc]
        parts = vp.tolist() + cp.tolist()
        om = free[self.obj_v]
        V = _enc()
        off = self.obj_off + float(np.dot(self.obj_c[~om], val[self.obj_v[~om]]))
        ob = _ld(1, b''.join(V(int(x)) for x in self.obj_v[om].tolist())) + \
            _ld(4, b''.join(_sv(int(x)) for x in self.obj_c[om].tolist()))
        ob += b'\x11' + np.array([off], dtype='<f8').tobytes()
        if self.obj_scale != 1.0:
            ob += b'\x19' + np.array([self.obj_scale], dtype='<f8').tobytes()
        parts.append(_ld(4, ob))
        parts.append(_ld(6, _ld(1, b''.join(V(int(x)) for x in fv.tolist()))
                         + _ld(2, b''.join(_sv(vl[x]) for x in fv.tolist()))))
        return b''.join(parts), len(fv)


# ---------------------------------------------------------------------------------------------- the search
def _sane(r):
    """a neighbourhood's answer: never INVALID or INFEASIBLE -- the plan itself keeps every constraint of the model it
    was built from, so either would be a defect of the build, and no answer of it is taken"""
    if r.status in (1, 3):
        raise RuntimeError(f'lane_lns: a neighbourhood model answered {("", "MODEL_INVALID", "", "INFEASIBLE")[r.status]}'
                           f' -- a defect of its build ({r.solution_info[:200]})')


class Answer:
    """the search's plan, read as a solver's is: Value(a variable or linear expression), ObjectiveValue,
    BestObjectiveBound (the caller's: the search proves none), StatusName, WallTime"""

    def __init__(self, values, obj, bound, wall):
        self.values, self.obj, self.bound, self.wall = values, obj, bound, wall

    def Value(self, e):
        from ortools.sat.python import cp_model_helper
        f = cp_model_helper.FlatIntExpr(e)
        return int(f.offset + sum(c * self.values[v.index] for v, c in zip(f.vars, f.coeffs)))

    def ObjectiveValue(self):
        return self.obj

    def BestObjectiveBound(self):
        return self.bound

    def StatusName(self, status=None):
        return 'FEASIBLE' if status is None else status.name

    def WallTime(self):
        return self.wall


class Search:
    def __init__(self, M, val, seed=0, unit=1.0, bound=None, det_per=0):
        self.M = M
        self.val = np.asarray(val, dtype=np.int64).copy()
        self.obj = M.value_obj(self.val)
        self.rng = random.Random(seed)
        self.seed = seed
        self.kinds = ['graph', 'window']
        self.K = {k: float(K0) for k in self.kinds}
        self.grew = {k: False for k in self.kinds}      # (a kind's K last GREW: the size beside it is the one below)
        self.calls, self.stall, self.gains = 0, 0, 0
        # (the rounds: the CP-SAT calls made, each call's seed its number; the calls in a row that found no better
        # plan; the neighbourhoods drawn; those to solve again, first in the next round)
        self.rounds, self.solved, self.quiet, self.drawn, self.again = 0, 0, 0, 0, []
        self.proved = False             # (a call that freed EVERY variable proved its answer optimal: the model's)
        # (a bound the caller's own search PROVED on this model -- the probe's: the plan within a unit of it is proved
        # in whole units, the stop CP-SAT's own plan-finders make, absolute_gap_limit = W_V - 1)
        self.bound = bound if bound is not None and bound > -math.inf else None
        self.det_per = det_per          # (a coupled model: a call's work scaled with its size -- COUPLED_PER)
        self.unit, self.ref = float(unit), self.obj      # (the objective at the last gain of a unit or more)
        self.t0, self.last = time.time(), (0, 0.0)          # (the call and the seconds of that gain)
        self.cover = {k: 0 for k in M.lanes}        # each lane's neighbourhoods since the last gain
        self.lfree = {k: np.nonzero(M.free_of([k]))[0] for k in M.lanes}
        self.bus_lanes = {}
        for k in M.lanes:
            self.bus_lanes.setdefault(k[0], []).append(k)
        self._graph()

    def _graph(self):
        M = self.M
        lanes_of = [[k] if len(k) == 2 else [(k[0], k[1]), (k[0], k[2])] for k in M.owners]
        adj = {k: set() for k in M.lanes}
        for x in M.cross:
            adj[(x[0], x[1])].add((x[0], x[2]))
            adj[(x[0], x[2])].add((x[0], x[1]))
        for c in range(M.nc):
            if M.kind[c] == 'interval':
                continue
            vs = M.sched_vars.get(c) or M.cv_v[M.cv_p[c]:M.cv_p[c + 1]].tolist()
            if len(vs) > ARITY:
                continue
            ls = set()
            for v in vs:
                o = M.owner[v]
                if o >= 0:
                    ls.update(lanes_of[o])
            if 1 < len(ls) <= 8:
                for a in ls:
                    adj[a].update(ls - {a})
        self.adj = {k: sorted(v) for k, v in adj.items()}

    def _pick(self, kind, K, stall, cover):
        rng, lanes = self.rng, self.M.lanes
        # (ONCE STALL_MIN CALLS IN A ROW HAVE GAINED NO UNIT the search only waits for every lane to have been in COVER
        # neighbourhoods since its last such gain -- and drawn blind, the last lane of a few hundred took four times
        # the calls its turn would have: a coupled search of four buses made its last gain of a unit at call 35 and
        # ended at call 216. From there each neighbourhood is drawn ROUND A LANE LEAST SEEN since that gain, any of
        # them; until there the draws are what they were, call for call)
        least = None
        if stall >= STALL_MIN:
            low = min(cover.values())
            least = rng.choice([k for k in lanes if cover[k] == low])
        if kind == 'window':
            ls = self.bus_lanes[least[0] if least is not None else rng.choice(sorted(self.bus_lanes))]
            K = min(K, len(ls))
            if least is not None:
                at = ls.index(least)
                i = rng.randrange(max(0, at - K + 1), min(at, len(ls) - K) + 1)
            else:
                i = rng.randrange(0, len(ls) - K + 1)
            return ls[i:i + K]
        if least is not None:
            seed = least
        elif rng.random() < 0.5:
            oc = self.M.ocoef
            w = np.array([max(float(np.dot(oc[self.lfree[k]], self.val[self.lfree[k]])), 0.0) for k in lanes]) + 1e-9
            seed = lanes[min(len(lanes) - 1, int(np.searchsorted(np.cumsum(w) / w.sum(), rng.random())))]
        else:
            seed = rng.choice(lanes)
        out, seen, fr = [seed], {seed}, [seed]
        while fr and len(out) < K:
            nxt = []
            for a in fr:
                nb = [b for b in self.adj[a] if b not in seen]
                rng.shuffle(nb)
                for b in nb:
                    if len(out) >= K:
                        break
                    seen.add(b)
                    out.append(b)
                    nxt.append(b)
            fr = nxt
        return out

    def step(self):
        """ONE ROUND (the module docstring's): its calls drawn, solved at the same time from the plan as it stands,
        and their answers taken in a fixed order; the round's gain"""
        M, base, base_obj = self.M, self.val, self.obj
        # one call, and one more for every two in a row that last found nothing: while calls find, one at a time --
        # each from the plan the one before left, the search it was --; where they stop finding, a round the threads
        # are all at work on. (A find follows a find: over 17 recorded searches of five models a call found a better
        # plan 28 to 67% of the time right after one that found nothing, 10 to 33% after two, 1 to 8% after twelve
        # -- and each call drawn behind a find in its round looked at the plan before it, or is solved again)
        n = min(ROUND, 1 + self.quiet // 2)
        picks, rest = self.again[:n], self.again[n:]
        # (each new neighbourhood is drawn as if every call before it gained no unit: the stall count and the cover
        # the draw reads, and the round is no longer than the calls the end still asks for if none of them gains)
        stall, cover = self.stall, dict(self.cover)
        for _kind, picked, _size in self.again:
            stall += 1
            for k in picked:
                cover[k] += 1
        seen = {k: 0 for k in self.kinds}
        while len(picks) < n and not (stall >= STALL_MIN and min(cover.values()) >= COVER):
            kind = self.kinds[self.drawn % len(self.kinds)]
            self.drawn += 1
            # (K ADAPTS BY EACH ANSWER, and a round's are not in yet: where K rests, a call at it is proved and
            # the next, a step up, is stopped by its work, turn about -- so a kind's draws of one round are at K
            # and at the size beside it in turn, the one a step back the way K last moved: the sizes it would
            # have taken one call at a time, never four calls at one size and four steps at once after them)
            size = self.K[kind] if seen[kind] % 2 == 0 else self._shrunk(self.K[kind]) if self.grew[kind] \
                else self._grown(self.K[kind])
            seen[kind] += 1
            picked = self._pick(kind, max(1, min(len(M.lanes), int(round(size)))), stall, cover)
            picks.append((kind, picked, size))
            stall += 1
            for k in picked:
                cover[k] += 1
        models, jobs = [], []
        for kind, picked, _size in picks:
            # (what its lanes free: Model.free_of of them together, which is what each frees alone, all of it --
            # the walk to the shared aux from many lanes reaches what the walks from each do -- without the walk)
            free = np.zeros(M.nv, dtype=bool)
            for k in picked:
                free[self.lfree[k]] = True
            inc = M.kept(free)
            data, nf = M.build(base, free, inc)
            models.append((free, M.reads(free, inc) & ~free if len(picks) > 1 else None))
            jobs.append((data, dict(num_workers=1, max_deterministic_time=self.det(nf),
                                    random_seed=self.seed * 100003 + self.solved + len(jobs), **CALL)))
        self.rounds += 1
        self.solved += len(jobs)
        rs = solve_many(jobs)
        for r in rs:
            _sane(r)
        found = [r.status in (2, 4) and r.objective_value < base_obj - 0.5 for r in rs]
        total, self.again = 0.0, rest
        # THE ANSWERS THAT FOUND NOTHING FIRST, each the look at the plan as it stands that a call alone is; then those
        # that found a better plan, in the order drawn
        for i in sorted(range(len(rs)), key=lambda i: found[i]):
            (kind, picked, size), (free, const), r = picks[i], models[i], rs[i]
            gain = 0.0
            if found[i]:
                # (an answer goes on the plan where every variable its model held CONSTANT is what it was solved
                # with -- the round's first always, a later one where those before it changed nothing its model
                # reads: every constraint it kept reads its own variables and those constants, every other none of
                # its variables. Else its neighbourhood is solved again from the plan as it now stands)
                if self.val is not base and not np.array_equal(self.val[const], base[const]):
                    self.again.append((kind, picked, size))
                    self.quiet = 0
                    continue
                sol = np.array(r.solution, dtype=np.int64)
                new = self.val.copy()
                new[free] = sol[free]
                o2 = M.value_obj(new)
                # (what its answer says of the plan as it stands: its own objective, the gains taken since it was
                # solved, less the terms of its own variables those gains had already moved)
                want = r.objective_value + (self.obj - base_obj) \
                    - float(M.obj_scale * int(np.dot(M.ocoef[free], self.val[free] - base[free])))
                if abs(o2 - want) > 0.5:
                    raise RuntimeError(f'lane_lns: a neighbourhood answered {r.objective_value} from {base_obj}, the '
                                       f'whole model reads {o2} from {self.obj} where that gives {want}')
                if o2 < self.obj - 0.5:
                    gain, self.val, self.obj = self.obj - o2, new, o2
            if r.status == 4 and free.all():
                self.proved = True
            self.calls += 1
            self.gains += gain > 0
            self.quiet = 0 if found[i] else self.quiet + 1
            total += gain
            # (a gain below a unit -- a tie-break's -- is kept, and counts as none towards the end)
            if self.obj <= self.ref - self.unit:
                self.ref, self.stall = self.obj, 0
                self.cover = {k: 0 for k in self.cover}
                self.last = (self.calls, time.time() - self.t0)
            else:
                self.stall += 1
                for k in picked:
                    self.cover[k] += 1
        # K, by the round's answers as they would have moved it one at a time, each from the size it was drawn at: a
        # call proved at K or above it puts K a step above that size, one stopped by its work at K or below it a step
        # below; proved below K or stopped above it, it says nothing K has not already moved on (a round of one call:
        # the step that call always made)
        for (kind, _picked, size), r in zip(picks, rs):
            if r.status == 4 and size >= self.K[kind]:
                self.K[kind], self.grew[kind] = self._grown(size), True
            elif r.status in (0, 2) and size <= self.K[kind]:
                self.K[kind], self.grew[kind] = self._shrunk(size), False
        return total

    def _grown(self, K):
        return min(len(self.M.lanes), K * 1.15 + 0.2)

    @staticmethod
    def _shrunk(K):
        return max(1.0, K / 1.15)

    def det(self, nfree):
        """a call's work: DET; in a coupled model scaled with its free variables (COUPLED_PER), to DET_MAX"""
        return DET if not self.det_per else min(DET_MAX, max(DET, DET * nfree / self.det_per))

    def done(self):
        """the plan proved optimal (a call freed every variable), or within a unit of the caller's proved bound, or
        STALL_MIN calls in a row gained less than a unit and every lane was in COVER neighbourhoods since -- and no
        neighbourhood waits to be solved again: its answer had found a better plan"""
        return self.proved or self.met() or (self.stall >= STALL_MIN and min(self.cover.values()) >= COVER
                                             and not self.again)

    def met(self):
        """the plan within a unit of the caller's proved bound (its whole units proved)"""
        return self.bound is not None and self.obj - self.bound <= self.unit - 1

    def run(self, tell=None):
        while not self.done():
            if tell:
                tell(self.obj, self.bound)
            self.step()
        return self


def model_bytes(m):
    """a pybind CpModel's bytes (its binary export)"""
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, 'model.pb')
        if not m.export_to_file(f):
            raise RuntimeError('lane_lns: the model was not written')
        return open(f, 'rb').read()


def search(m, start, maps, seed=0, bound=None, say=None, label='the lanes\' own search', unit=1.0, det_per=0, tell=None):
    """(an Answer, the Search): `m` (a pybind CpModel, its objective set) improved from `start` (every variable's
    value, a plan of m) by the own neighbourhood search; `maps` {bus: whole_solve's lane map}; `bound` the caller's
    (reported, never proved here); `tell` (bus_events.plan_progress) is given the plan's cost and that bound before
    every round"""
    t0 = time.time()
    M = Model(model_bytes(m), maps)
    if not M.is_plan(start):
        raise RuntimeError(f'lane_lns: {label}: its start is not a plan of the model')
    S = Search(M, start, seed=seed, unit=unit, bound=bound, det_per=det_per)
    o0 = S.obj
    S.run(tell)
    w = time.time() - t0
    if say:
        say(f'   {label}: {S.calls} neighbourhoods of lanes in {S.rounds} rounds ({S.solved - S.calls} solved again), '
            f'{S.gains} gaining, {o0:.0f} -> {S.obj:.0f} in {w:.0f}s '
            f'(K {", ".join(f"{k} {v:.0f}" for k, v in S.K.items())}; the last gain of a unit at call {S.last[0]}, '
            f'{S.last[1]:.0f}s' + ('; PROVED optimal, every variable free' if S.proved else '')
            + ('; within a unit of the proved bound' if S.met() else '') + ')')
    # (the bound reported: the caller's, proved by its own search; else the objective's domain bound -- the search
    # proves none, and its plan is never called proved on its account)
    b_ = bound if bound is not None and bound > -math.inf else M.domain_bound()
    if S.proved:
        b_ = S.obj                      # (proved: its own bound)
    return Answer(S.val.tolist(), S.obj, b_, w), S
