"""ends_lns.py -- THE ENDS' OWN-MODEL LNS (group_ends' search; GROUP_ENDS_LNS=0 for CP-SAT's own instead): every
tier_search call answered by a search of the model's own, ITS STATE A VALUE PER VARIABLE -- each round's
neighbourhood model built by the compiled builder (ends_nbhd, rust_router's EndsNbhd: the freed units' options, every aux whose definitions read them,
the rows any of those is in, every other variable a constant at the state's value) and solved on one CP-SAT worker on
its bytes; a better answer written back over exactly the model's variables (the state stays one the whole model's
every rule holds: every row of a changed variable is in the model that changed it). Reproducible: a seeded draw, one
worker, each solve bounded by deterministic work -- never by a clock.

THE STEPS, small to large:
  ball      a costly ball (a plane ball fanned out, a pad untied, a walled ball, an end on a far face) and the BALL_N
            other balls nearest it
  ball+2    ...and the 2 lanes nearest it
  block     the ball, the units in its way wherever they stand (blockers), the BALL_N balls nearest it
  round     the LNS_K lanes nearest it and every other ball within LNS_NEAR of their balls
  wide      LNS_K * LNS_HOT lanes and the balls within LNS_NEAR (a far end's widest)
  ask       THE BALL'S OWN QUESTION over the LNS_K * LNS_HOT lanes nearest it: a state with the top rank lower, the
            fewest freed units moved; found, its region's round polishes it ('ask48': twice as wide, a stretch's)
  tie       an untied supply pad's ties and the units in their way (tie_way), the pad and the BALL_N balls nearest
            it ('tie2': ...and those units' lanes' LNS_K - 1 nearest lanes)
  lane8     a lane, the LNS_K - 1 nearest, the balls within LNS_NEAR
  layers    every lane's two layers, every option held
  side      one bus's lanes at one end and the balls within LNS_NEAR of those ends, every other end held
  fix       (a search after rules were added that the state breaks) their lanes and the BALL_N balls nearest; 'fix8',
            'fix24' the LNS_K, LNS_K * LNS_HOT lanes nearest; 'fixbus' every lane of their buses -- the first that
            holds them all taken, whatever its price; a row none holds taken back
THE SCHEDULE: the aux at their least; a layer pass and a pass of the buses' sides (a fix search: the rules' fix first,
no side pass, and no ladder of its own where the fix left the top rank where it stood); then the costly balls, each
up its ladder (ball, ball+2, block, round, ask -- an untied supply pad's tie steps first, a stretch's ask48 last; an
end on a far face ball+2, block, round, wide) until it is cleared or the ladder ends; then lane rounds over the lanes
(a stretch's: its pool) in a random order; the costly balls again whenever the top rank falls; a layer pass and a side
pass again after every SIDE_EVERY lane rounds that gained (the start's); it ends where STALL lane rounds in a row
gained less than a via and the last side and layer passes and the ladder gained less than a via.

THE MODEL IT READS: group_ends' own, made on a TaggedModel (below) -- each variable's and each row's MAKER, the
innermost frame of the ends model's own files that made it, gives each aux its direction (ends_model.directions2), and
the row builders' calls the regions' and straps' families (ends_model.find_special). A run's Search answers each call
and keeps BUILD_ONCE's superset -- its LNS, its state -- from one stretch to the next."""
import collections
import hashlib
import linecache
import math
import os
import random
import sys
import time

import numpy as np

import ends_model
import ends_nbhd    # (the builder: rust_router's EndsNbhd; the solve: libortools' C entry)
from ortools.sat import cp_model_pb2
from ortools.sat.python import cp_model

LNS_K = 8
LNS_HOT = 3
LNS_NEAR = 2.5
BALL_N = 14
STALL = 24
RUNGS = ('ball', 'ball+2', 'block', 'round', 'ask')
SIDE_EVERY = 24
# (each step's deterministic seconds, one worker; a step not named: 4)
DET = {'fixbus': 16.0, 'ask48': 16.0, 'tie': 2.0, 'tie2': 4.0, 'fix': 4.0, 'ask': 8.0, 'block': 4.0, 'ball': 1.0,
       'ball+2': 2.0, 'round': 4.0, 'wide': 8.0, 'lane8': 4.0, 'layers': 4.0, 'side': 8.0, 'aux': 10.0}
PARAMS = dict(num_workers=1, max_presolve_iterations=1)
# A BUS'S WHOLE SIDE ('side') is solved as group_ends' bus's ends in turn are (tier_search.end_turns, its run()): the
# solver's workers interleaved -- reproducibly, by batches --, its two full strategies (group_ends.SEARCH) and its own
# neighbourhood searches, END_BATCHES batches (whole_solve.SOLVE_WORKERS workers). Such a model is tens of thousands of
# variables that no one strategy settles in its work, and the solver's neighbourhood searches are what find its state
# (group_ends.run's own record). On one worker, its presolve cut to a pass, a four-bus group's start left eleven balls
# walled that the bus-at-a-time solves cleared in their first pass -- and with four times the work, six
BIG = {'side': dict(num_workers=4, interleave_search=True, max_num_deterministic_batches=24,
                   share_glue_clauses=False, share_binary_clauses=False, subsolvers=['no_lp', 'core'])}
# (ACROSS THE SEARCH'S CALLS of one run -- the start, each stretch, each search after a repair, each its own model:
# a costly ball by its array and key (an other ball's): NO_WAY its own question proved no state with it served and
# the top rank lower; FAILED the top rank it stood at when its ladder last cleared nothing -- asked again only once
# the top rank is lower)
NO_WAY = set()
FAILED = {}
REDUCE = True


class FastLNS:
    def __init__(self, model_pb, meta, calls, vsite, csite, sites, log=print):
        t0 = time.time()
        self.log = log
        self.meta = meta
        M = self.M = ends_model.load(model_pb, meta, lambda *a: None)
        S = self.S = ends_model.find_special(M, meta, [c[:6] for c in calls])
        self.gen = M.alive & ~S.drop_rows
        fid = {}

        def fun(s):
            k = sites[s][2] if 0 <= s < len(sites) else '?'
            return fid.setdefault(k, len(fid))
        vs = list(vsite) + [-1] * (M.nv - len(vsite))
        cs = list(csite) + [-1] * (len(M.orig_first) - len(csite))
        ends_model.directions2(M, self.gen, S.drop_vars, [fun(s) for s in vs], [fun(cs[o]) for o in M.orig_of.tolist()],
                             vs, lambda *a: None)
        fw = [[] for _ in range(M.nv)]
        rp, rv, eo, ev = M.rp, M.rv, M.eo, M.ev
        for r, ds in M.row_defs.items():
            us = set(rv[rp[r]:rp[r + 1]].tolist()) | set(ev[eo[r]:eo[r + 1]].tolist())
            for d in ds:
                for u in us:
                    if u != d:
                        fw[u].append(d)
        self.fw = [sorted(set(x)) for x in fw]
        self.B = ends_nbhd.Builder(M, self.fw, self.gen)
        self.extra = []             # (the rows added since it was read: RULES FIRST's, each still held)
        self.lane_units = collections.defaultdict(list)
        self.oth_units = collections.defaultdict(list)
        for ui, nm in enumerate(M.uname):
            (self.lane_units if nm[0] == 'lane' else self.oth_units)[nm[1]].append(ui)
        self.lane_pts = [[tuple(p) for k_ in (0, 1) for p in e['at'][k_]] for e in meta['lanes']]
        self.lane_end_pts = [[[tuple(p) for p in e['at'][k_]] for k_ in (0, 1)] for e in meta['lanes']]
        self.oth_pt = np.array([o['at'] for o in meta['others']], dtype=float) if meta['others'] else np.zeros((0, 2))
        self.reg_lanes = [{p['lane'] for p in R['places']} for R in S.regions]
        self.strap_vars = [{e[0] for e in St['edges']} for St in S.straps]
        self.W = meta['W_TOP']
        self.top_vars = np.nonzero(M.obj >= self.W)[0]
        # each costly variable's place: an other ball's own; a walled ball's literal, the lanes' its definitions read
        self.top_pt = {}
        defrows = collections.defaultdict(list)
        for r, ds in M.row_defs.items():
            for d in ds:
                defrows[d].append(r)
        self.defrows = defrows
        for v in self.top_vars.tolist():
            u = M.unit_of[v]
            if u >= 0 and M.uname[u][0] == 'other':
                self.top_pt[v] = [tuple(self.oth_pt[M.uname[u][1]])]
                continue
            ps, seen, st = [], {v}, [v]
            for _ in range(6):
                nxt = []
                for x in st:
                    for r in defrows.get(x, ()):
                        for w in rv[rp[r]:rp[r + 1]].tolist() + ev[eo[r]:eo[r + 1]].tolist():
                            if w in seen:
                                continue
                            seen.add(w)
                            uu = M.unit_of[w]
                            if uu >= 0:
                                nm = M.uname[uu]
                                ps += self.lane_pts[nm[1]] if nm[0] == 'lane' else [tuple(self.oth_pt[nm[1]])]
                            else:
                                nxt.append(w)
                st = nxt
            self.top_pt[v] = ps[:8]
        # (...and a lane's end on a FAR FACE -- a tooth on the source's far face, a pair's berth on its destination's: the
        # lane goes the long way round. Priced by the objective's own weight (FAR_TOOTH), below a walled ball's; costly
        # to the search all the same, as tier_search's own `top` takes them: each its lane's places, and asked its
        # ladder as a costly ball is)
        self.far = sorted({int(v) for v in meta.get('far') or () if 0 <= int(v) < M.nv})
        self.far_set = set(self.far)
        self.far_failed = {}
        for v in self.far:
            u = M.unit_of[v]
            if u >= 0 and M.uname[u][0] == 'lane':
                self.top_pt[v] = list(self.lane_pts[M.uname[u][1]])
        self.bus_of = [e['bus'] for e in meta['lanes']]
        self.stats = collections.defaultdict(lambda: [0, 0, 0.0, 0.0, 0.0, 0, 0])   # kind -> n, applied, build, solve, gain, cpu, vars
        # (THE NEIGHBOURHOODS SOLVED TO NO GAIN, by what decides their answer -- the model's bytes as built, the
        # values held fixed, the freed variables' values now, and the step's work: one worker under a deterministic
        # limit answers the same bytes the same way, so such a model asked again is not solved again. A stretch's
        # ladder asked each costly ball again from the same state in every call, its regions untouched -- 100 to 200 s
        # a call of a six-bus group's, for the answer it had)
        self.nogain = {}
        self.memo_hits = collections.Counter()
        # (the variables HELD AT 0 for this search -- a stretch's offer on a model built once: never freed)
        self.blocked = np.zeros(M.nv, dtype=bool)
        self.fresh = True
        # (each supply pad's "no tie" -> its ties' variables; what stands in each tie's way, the arrays' rows' own)
        self.ties = {int(u): [int(d) for d in ds] for u, ds in (meta.get('ties') or {}).items()}
        self.way = meta.get('way') or {}
        log(f'  own-model LNS: {M.nv} variables, {M.nr} rows, {len(M.units)} units, read in {time.time() - t0:.1f} s')

    # ------------------------------------------------------------ the state
    def set_state(self, vals):
        self.val = np.asarray(vals, dtype=np.int64).copy()
        self.objv = int((self.M.obj * self.val).sum()) + self.M.obj_off

    def set_off(self, off):
        """the variables held at 0 from here (a stretch's offer on the superset) -- less those the state sets: an offer
        never takes away what the state holds. A run FROM another's end (a group's next round, group_ends --from)
        starts its first stretch on the state the last one ended on, its ends on options the later stretches had
        offered, and refused that state outright"""
        self.blocked[:] = False
        off = np.asarray(sorted(off), dtype=np.int64)
        if len(off):
            on_ = int(np.count_nonzero(self.val[off]))
            if on_:
                self.log(f'  the offer keeps {on_} variable(s) the state sets')
                off = off[self.val[off] == 0]
            self.blocked[off] = True

    def add_rows(self, rows):
        """RULES FIRST: rows added to the model -- [(variables, coefficients, low, high)], unconditional checks (no aux
        defined by them) -- the builder made again on them. Returns the ones the state breaks"""
        M = self.M
        if not rows:
            return []
        t0 = time.time()
        nr0 = M.nr
        rp, rv, rc = [M.rp], [M.rv], [M.rc]
        n = int(M.rp[-1])
        add_p = []
        for vs, cs, lo, hi in rows:
            n += len(vs)
            add_p.append(n)
            rv.append(np.asarray(vs, dtype=np.int32))
            rc.append(np.asarray(cs, dtype=np.int64))
        M.rp = np.concatenate([M.rp, np.asarray(add_p, dtype=np.int64)])
        M.rv = np.concatenate(rv)
        M.rc = np.concatenate(rc)
        M.eo = np.concatenate([M.eo, np.full(len(rows), M.eo[-1], dtype=np.int64)])
        M.lb = np.concatenate([M.lb, np.asarray([max(-(1 << 60), int(r[2])) for r in rows], dtype=np.int64)])
        M.ub = np.concatenate([M.ub, np.asarray([min(1 << 60, int(r[3])) for r in rows], dtype=np.int64)])
        M.kind = np.concatenate([M.kind, np.zeros(len(rows), dtype=np.int8)])
        M.alive = np.concatenate([M.alive, np.ones(len(rows), dtype=bool)])
        M.nr = len(M.lb)
        ends_model._transpose(M)
        self.gen = np.concatenate([self.gen, np.ones(len(rows), dtype=bool)])
        new = list(range(nr0, M.nr))
        self.extra += new
        self.B = ends_nbhd.Builder(M, self.fw, self.gen)
        broken = [r for r in new if self.broken(r)]
        self.log(f'  own-model LNS: {len(rows)} row(s) added, {len(broken)} of them broken by the state; the builder '
                 f'made again ({time.time() - t0:.1f} s)')
        return broken

    def broken(self, r):
        M = self.M
        a, b = M.rp[r], M.rp[r + 1]
        x = int((M.rc[a:b] * self.val[M.rv[a:b]]).sum())
        return not (M.lb[r] <= x <= M.ub[r])

    def lanes_of(self, vs):
        """the lanes and other balls a row's variables are of: a unit's own; an aux's -- a crossing's, a change's, a
        crossover's literal -- through its definitions down to the units they read"""
        M = self.M
        lanes, own, st = set(), set(), []
        for v in vs:
            u = M.unit_of[v]
            if u >= 0:
                nm = M.uname[u]
                (lanes if nm[0] == 'lane' else own).add(nm[1])
            else:
                st.append(v)
        seen = set(st)
        for _ in range(6):
            nxt = []
            for x in st:
                for r in self.defrows.get(x, ()):
                    for w in M.rv[M.rp[r]:M.rp[r + 1]].tolist() + M.ev[M.eo[r]:M.eo[r + 1]].tolist():
                        if w in seen:
                            continue
                        seen.add(w)
                        uu = M.unit_of[w]
                        if uu >= 0:
                            if M.uname[uu][0] == 'lane':
                                lanes.add(M.uname[uu][1])
                        else:
                            nxt.append(w)
            st = nxt
            if not st:
                break
        return sorted(lanes), sorted(own)

    def fix_ladder(self, rows):
        """the rows `rows` (each broken by the state) answered by one neighbourhood of their own -- their lanes and the
        BALL_N balls nearest them ('fix'); those lanes' LNS_K - 1 nearest and the balls near them ('fix8'); the
        LNS_K * LNS_HOT nearest ('fix24'); every lane of their buses ('fixbus') -- the first that holds them all taken,
        whatever its price (the state before broke them). Returns whether one did, and its rungs"""
        M = self.M
        lanes, own = set(), set()
        for r in rows:
            ln_, ob_ = self.lanes_of(M.rv[M.rp[r]:M.rp[r + 1]].tolist())
            lanes |= set(ln_)
            own |= set(ob_)
        lanes, own = sorted(lanes), sorted(own)
        pts = [p for j in lanes for p in self.lane_pts[j]] + [tuple(self.oth_pt[i]) for i in own]
        rungs = []
        if not pts:
            return False, rungs
        for kind in ('fix', 'fix8', 'fix24', 'fixbus'):
            if kind == 'fixbus':
                bs = {self.bus_of[j] for j in lanes}
                if not bs:
                    continue
                ln = sorted({j for j, b in enumerate(self.bus_of) if b in bs} | set(lanes))
                ob = sorted(set(self.balls_near([p for j in ln for p in self.lane_pts[j]] + pts)) | set(own))
            elif kind == 'fix':
                ln = lanes or self.nearest_lanes(pts, 2)
                ob = sorted(set(self.nearest_balls(pts, BALL_N)) | set(own))
            else:
                k = LNS_K if kind == 'fix8' else LNS_K * LNS_HOT
                ln = sorted(set(lanes) | set(self.nearest_lanes(pts, k)))
                ob = sorted(set(self.balls_near([p for j in ln for p in self.lane_pts[j]] + pts)) | set(own))
            r_ = self.round(kind, ln, ob, accept_any=True)
            rungs.append(f'{kind} {r_["status"]} {r_["vars"]}v')
            if r_['status'] in ('OPTIMAL', 'FEASIBLE') and not any(self.broken(r) for r in rows):
                if r_['status'] == 'FEASIBLE':
                    # (an answer not proved leaves its aux where the solver found them, above their least -- a
                    # crossing's literal set on lanes that do not cross: every aux at its least, no unit moved)
                    a_ = self.step_aux()
                    rungs.append(f'aux {a_["gain"] / 1000:.1f}')
                return True, rungs
        return False, rungs

    def fix_rules(self):
        """RULES FIRST: the rows added that the state breaks answered by neighbourhoods of their own (fix_ladder) --
        all of them at once first (a check's lessons are of one refusal: a core's crossings, its lanes' ends, their
        layers -- answered one at a time, each one's neighbourhood held the others' lanes where they broke theirs),
        then each one alone where that holds them not all, the others' rows set aside while it is asked. A row no
        neighbourhood holds is taken back, as a lesson that cannot be held is (main's 'taken back')"""
        M = self.M
        out = {'fixed': 0, 'taken back': 0, 'held already': 0}
        broken = [r for r in self.extra if self.broken(r)]
        out['held already'] = len(self.extra) - len(broken)
        if not broken:
            return out
        if len(broken) > 1:
            ok, rungs = self.fix_ladder(broken)
            out.setdefault('rungs', []).extend(f'all {x}' for x in rungs)
            if ok:
                out['fixed'] += len(broken)
                self.objv = int((M.obj * self.val).sum()) + M.obj_off
                return out
        for r in broken:
            if not self.broken(r):
                out['fixed'] += 1          # (held by another's answer)
                continue
            aside = [x for x in broken if x != r and self.broken(x) and self.gen[x]]
            for x in aside:
                self.gen[x] = False
            if aside:
                self.B = ends_nbhd.Builder(M, self.fw, self.gen)
            ok, rungs = self.fix_ladder([r])
            out.setdefault('rungs', []).extend(rungs)
            for x in aside:
                self.gen[x] = True
            if ok:
                out['fixed'] += 1
            else:
                self.gen[r] = False
                self.extra.remove(r)
                out['taken back'] += 1
            self.B = ends_nbhd.Builder(M, self.fw, self.gen)
        self.objv = int((M.obj * self.val).sum()) + M.obj_off
        return out

    def show(self, v=None):
        v = self.objv if v is None else v
        return f'{v // self.W} top + {(v % self.W) / 1000:.1f}'

    # ------------------------------------------------------------ one round
    def round(self, kind, lanes=(), others=(), units=None, off=(), question=False, accept_any=False):
        """one neighbourhood; `off`: variables held at 0 in it (a costly choice the step asks the state without);
        `accept_any`: a state that breaks a rule (one added since) takes any answer -- the model holds every rule"""
        M, S = self.M, self.S
        c0, t0 = time.process_time(), time.time()
        if units is None:
            units = [u for j in lanes for u in self.lane_units.get(j, ())] + \
                [u for i in others for u in self.oth_units.get(i, ())]
        free = set()
        bl_ = self.blocked
        val = self.val
        for u in units:
            free.update(v for v in M.units[u] if not bl_[v])
        was = {v: int(val[v]) for v in off}
        for v in off:
            free.discard(v)
            val[v] = 0
        xv, xr = [], []
        lset = set(lanes) | {M.uname[u][1] for u in units if M.uname[u][0] == 'lane'}
        for ri, R in enumerate(S.regions):
            if self.reg_lanes[ri] & lset:
                xr += R['rows']
                xv += R['xvars']
        qrow = None
        if question:
            # (THE QUESTION: a state with the top rank lower -- the costly variables' sum below what it is -- the
            # fewest freed units moved; no other price)
            tv = self.top_vars
            qrow = (tv, (M.obj[tv] // self.W), -(1 << 62), int(((M.obj[tv] // self.W) * val[tv]).sum()) - 1)
        data, vmap, fixed, nvar, nrow, nopen = self.B.build(val, free, xv, xr, reduce=REDUCE, full=True, question=qrow)
        vs = set(vmap.tolist())
        sx = [si for si in range(len(S.straps)) if self.strap_vars[si] & vs]
        if sx:
            for si in sx:
                xr += S.straps[si]['rows']
                xv += S.straps[si]['lvl']
            data, vmap, fixed, nvar, nrow, nopen = self.B.build(val, free, xv, xr, reduce=REDUCE, full=True,
                                                                question=qrow)
        t_build = time.time() - t0
        cur = int((M.obj[vmap] * val[vmap]).sum())
        key = None
        if not accept_any:
            h_ = hashlib.blake2b(digest_size=20)
            for x_ in (kind.encode(), repr(BIG.get(kind) or DET.get(kind, 4.0)).encode(), bytes(data), vmap.tobytes(),
                       fixed.tobytes(), val[vmap].tobytes(), repr(sorted((v, x) for v, x in was.items())).encode()):
                h_.update(len(x_).to_bytes(8, 'little'))
                h_.update(x_)
            key = h_.digest()
            if key in self.nogain:
                # (this very model, solved before to no gain: the same answer, its status too -- not asked again)
                for v, x in was.items():
                    val[v] = x
                self.memo_hits[kind] += 1
                st = self.stats[kind]
                st[0] += 1
                st[2] += t_build
                st[5] += time.process_time() - c0
                return {'kind': kind, 'gain': 0, 'status': self.nogain[key], 'memo': True, 'vars': nvar, 'rows': nrow,
                        'build_s': t_build, 'solve_s': 0.0, 'open': nopen}
        t1 = time.time()
        r = ends_nbhd.solve(data, ends_nbhd.params(**BIG[kind]) if kind in BIG else
                            ends_nbhd.params(max_deterministic_time=DET.get(kind, 4.0), **PARAMS))
        t_solve = time.time() - t1
        stn = cp_model_pb2.CpSolverStatus.Name(r.status)
        gain = 0
        if stn in ('OPTIMAL', 'FEASIBLE'):
            openi = fixed == np.iinfo(np.int64).min
            nv_ = vmap.copy()
            newv = fixed.copy()
            newv[openi] = np.asarray(r.solution, dtype=np.int64)[:int(openi.sum())]
            new = int((M.obj[vmap] * newv).sum())
            cur_ = cur + sum(int(M.obj[v]) * (x - 0) for v, x in was.items() if v not in vs)
            if new < cur_ or accept_any:
                val[vmap] = newv
                gain = cur_ - new
                self.objv -= gain
                was = {}
        for v, x in was.items():
            val[v] = x
        if key is not None and gain == 0:
            self.nogain[key] = stn
        st = self.stats[kind]
        st[0] += 1
        st[1] += gain > 0
        st[2] += t_build
        st[3] += t_solve
        st[4] += gain
        st[5] += time.process_time() - c0
        st[6] += nvar
        return {'kind': kind, 'gain': gain, 'status': stn, 'vars': nvar, 'rows': nrow, 'build_s': t_build,
                'solve_s': t_solve, 'open': nopen}

    # ------------------------------------------------------------ the steps
    def nearest_lanes(self, pts, k, but=()):
        d = []
        for j, ps in enumerate(self.lane_pts):
            if j in but or not ps:
                continue
            d.append((min(math.dist(p, q) for p in ps for q in pts), j))
        d.sort()
        return [j for _d, j in d[:k]]

    def nearest_balls(self, pts, n):
        if not len(self.oth_pt):
            return []
        P = np.array(pts, dtype=float)
        d = np.sqrt(((self.oth_pt[:, None, :] - P[None, :, :]) ** 2).sum(-1)).min(1)
        return np.argsort(d, kind='stable')[:n].tolist()

    def balls_near(self, pts, r=LNS_NEAR):
        if not len(self.oth_pt) or not pts:
            return []
        P = np.array(pts, dtype=float)
        d = np.sqrt(((self.oth_pt[:, None, :] - P[None, :, :]) ** 2).sum(-1)).min(1)
        return np.nonzero(d <= r)[0].tolist()

    def costly(self):
        return [v for v in self.top_vars.tolist() if self.val[v] and self.top_pt.get(v)] + \
            [v for v in self.far if self.val[v] and self.top_pt.get(v)]

    def tie_way(self, v):
        """THE UNITS IN AN UNTIED PAD'S WAY (`v` its "no tie"): each of its ties' way as the arrays' rows say it
        (meta 'way': the variables any one of which a tie cannot stand with, those it cannot stand with all of, those one
        of which it needs) read on the state -- the units whose chosen option stands in a tie's way, and the units one
        of which a tie needs where none is chosen -- each lane end with its layers, each ball whole"""
        M, val = self.M, self.val
        hit = set()
        for d in self.ties.get(v, ()):
            if self.blocked[d]:
                continue
            for kind, ws in self.way.get(d, ()):
                ws = [int(w) for w in ws]
                if kind == 'any':
                    hit.update(w for w in ws if val[w])
                elif kind == 'all':
                    if all(val[w] for w in ws):
                        hit.update(ws)
                elif kind == 'need' and not any(val[w] for w in ws):
                    hit.update(ws)
        full = set()
        for w in hit:
            uu = M.unit_of[w]
            if uu < 0:
                continue
            nm = M.uname[uu]
            if nm[0] == 'lane':
                full.update(x for x in self.lane_units.get(nm[1], ()) if M.uname[x][2] == nm[2])
            else:
                full.update(self.oth_units.get(nm[1], ()))
        return full

    def step_tie(self, v, rung):
        """THE TIE STEP, an untied supply pad's: its ties and the units in their way (tie_way), the pad's own unit and
        the BALL_N balls nearest it ('tie'); and those units' lanes' LNS_K - 1 nearest lanes too, with the balls near
        them ('tie2')"""
        M = self.M
        pts = self.top_pt[v]
        units = set(self.tie_way(v)) | set(self._own_units(v))
        ob = self.nearest_balls(pts, BALL_N + 1)
        units.update(x for i in ob for x in self.oth_units.get(i, ()))
        lanes_ = sorted({M.uname[x][1] for x in units if M.uname[x][0] == 'lane'})
        if rung == 'tie2':
            more = set(lanes_)
            for j in lanes_:
                more.update(self.nearest_lanes(self.lane_pts[j], LNS_K - 1, but={j}))
            lanes_ = sorted(more)
            units.update(x for j in lanes_ for x in self.lane_units.get(j, ()))
            units.update(x for i in self.balls_near([p for j in lanes_ for p in self.lane_pts[j]] + pts)
                         for x in self.oth_units.get(i, ()))
        return self.round(rung, lanes_, [], units=sorted(units))

    def _own_units(self, v):
        u = self.M.unit_of[v]
        if u < 0:
            return []
        nm = self.M.uname[u]
        return list(self.oth_units.get(nm[1], ())) if nm[0] == 'other' else [u]

    def step_ball(self, v, rung):
        pts = self.top_pt[v]
        if rung in ('tie', 'tie2'):
            return self.step_tie(v, rung)
        if rung == 'ball':
            return self.round('ball', [], self.nearest_balls(pts, BALL_N + 1) + self._own(v))
        if rung == 'ball+2':
            ln = self.nearest_lanes(pts, 2)
            return self.round('ball+2', ln, self.nearest_balls(pts, BALL_N + 1) + self._own(v))
        k = LNS_K if rung == 'round' else LNS_K * LNS_HOT
        ln = self.nearest_lanes(pts, k)
        ob = self.balls_near([p for j in ln for p in self.lane_pts[j]] + pts) + self._own(v)
        if rung == 'block':
            # (the ball, the units in its way wherever they stand, the balls nearest it)
            u = self.M.unit_of[v]
            if u < 0:
                return {'kind': 'block', 'gain': 0}
            own = list(self.oth_units.get(self.M.uname[u][1], ())) if self.M.uname[u][0] == 'other' else [u]
            ob = self.nearest_balls(pts, BALL_N + 1)
            units = own + self.blockers(v) + [x for i in ob for x in self.oth_units.get(i, ())]
            lanes_ = sorted({self.M.uname[x][1] for x in units if self.M.uname[x][0] == 'lane'})
            return self.round('block', lanes_, [], units=sorted(set(units)))
        if rung in ('ask', 'ask48'):
            # (A COSTLY BALL'S OWN QUESTION: its widest region, the state with the top rank lower and the fewest
            # units moved; found, its region's round polishes it)
            k = {'ask': LNS_K * LNS_HOT, 'ask48': 2 * LNS_K * LNS_HOT}[rung]
            ln = self.nearest_lanes(pts, k)
            ob = self.balls_near([p for j in ln for p in self.lane_pts[j]] + pts) + self._own(v)
            u = self.M.unit_of[v]
            units = [x for j in ln for x in self.lane_units.get(j, ())] + \
                [x for i in ob for x in self.oth_units.get(i, ())] + (self.blockers(v) if u >= 0 else [])
            r_ = self.round(rung, ln, [], units=sorted(set(units)), question=True)
            if r_['gain'] > 0:
                r2 = self.round('round', ln, ob)
                r_['gain'] += r2['gain']
            return r_
        return self.round(rung, ln, ob)

    def blockers(self, v):
        """the units in the way of costly variable v's ball: every unit with an option in a row with one of the ball's
        own options (a drop against an escape, a drop against a drop, a tie across a run), held off by it now"""
        M = self.M
        u = M.unit_of[v]
        if u < 0:
            return []
        out = set()
        for o in M.units[u]:
            for k in range(M.vp[o], M.vp[o + 1]):
                r = int(M.vr[k])
                if not self.gen[r]:
                    continue
                for w in M.rv[M.rp[r]:M.rp[r + 1]].tolist() + M.ev[M.eo[r]:M.eo[r + 1]].tolist():
                    uu = M.unit_of[w]
                    if uu >= 0 and uu != u and self.val[w]:
                        out.add(int(uu))
        # (each unit with its pair: a lane end's options with its layers, a ball's choice with its layer)
        full = set()
        for uu in out:
            nm = M.uname[uu]
            if nm[0] == 'lane':
                full.update(x for x in self.lane_units.get(nm[1], ()) if M.uname[x][2] == nm[2])
            else:
                full.update(self.oth_units.get(nm[1], ()))
        return sorted(full)

    def ball_key(self, v):
        u = self.M.unit_of[v]
        if u >= 0 and self.M.uname[u][0] == 'other':
            o = self.meta['others'][self.M.uname[u][1]]
            return (o.get('ref'), o.get('ball'))
        return None

    def _own(self, v):
        u = self.M.unit_of[v]
        return [self.M.uname[u][1]] if u >= 0 and self.M.uname[u][0] == 'other' else []

    def step_lane(self, j):
        """a LANE ROUND ('lane8'): lane j and its LNS_K - 1 nearest, the balls within LNS_NEAR of theirs"""
        ln = [j] + self.nearest_lanes(self.lane_pts[j], LNS_K - 1, but={j})
        return self.round('lane8', ln, self.balls_near([p for i in ln for p in self.lane_pts[i]]))

    def step_layers(self):
        units = [u for j in range(len(self.lane_pts)) for u in self.lane_units.get(j, ())
                 if self.M.uname[u][3] == 'y']
        return self.round('layers', [], [], units=units)

    def step_side(self, bus, k_):
        M = self.M
        mine = [j for j, b in enumerate(self.bus_of) if b == bus]
        # (...and EVERY lane's layers, every bus's: as group_ends' bus's ends in turn holds only the other ends and the
        # far balls. The balls a source array's lanes wall in are walled by its OTHER buses' teeth's layers as much as by
        # this one's -- held, a four-bus group's start left eleven walled that the turns, every layer free, cleared)
        units = [u for j in mine for u in self.lane_units.get(j, ()) if M.uname[u][2] == k_] + \
            [u for j in range(len(self.lane_pts)) for u in self.lane_units.get(j, ()) if M.uname[u][3] == 'y']
        pts = [p for j in mine for p in self.lane_end_pts[j][k_]]
        ob = self.balls_near(pts)
        units += [u for i in ob for u in self.oth_units.get(i, ())]
        return self.round('side', mine, [], units=units)

    def step_aux(self):
        """every aux at its least for the units as they stand: no unit freed, every aux free"""
        M = self.M
        isaux = np.ones(M.nv, dtype=bool)
        isaux[M.unit_of >= 0] = False
        for v in M.fixed:
            isaux[v] = False
        isaux &= ~self.S.drop_vars
        # (the builder frees what it is handed and what follows from it: the aux themselves, handed as 'units')
        free = np.nonzero(isaux)[0].tolist()
        c0, t0 = time.process_time(), time.time()
        data, vmap, nvar, nrow = self.B.build(self.val, free, [], [])
        cur = int((M.obj[vmap] * self.val[vmap]).sum())
        r = ends_nbhd.solve(data, ends_nbhd.params(max_deterministic_time=DET['aux'], **PARAMS))
        stn = cp_model_pb2.CpSolverStatus.Name(r.status)
        gain = 0
        if stn in ('OPTIMAL', 'FEASIBLE') and int(round(r.objective_value)) < cur:
            gain = cur - int(round(r.objective_value))
            self.val[vmap] = np.asarray(r.solution, dtype=np.int64)[:len(vmap)]
            self.objv -= gain
        return {'kind': 'aux', 'gain': gain, 'status': stn, 'vars': nvar, 'rows': nrow,
                'secs': time.time() - t0, 'cpu': time.process_time() - c0}

    # ------------------------------------------------------------ the schedule
    def search(self, pool=None, seed=1, report=None, fix=False, side=True):
        """the schedule above; `pool` (a stretch's lanes): its lane rounds among those lanes. `fix` (RULES FIRST's own
        search): the rows added answered first (fix_rules), no side pass -- the costly balls' ladder and the pool's
        lane rounds after. `side`: the first side and layer pass asked (a stretch's: the last of its sweep, or the
        first on a model built anew -- asked at every stretch's start, it gained less than a via in nine calls of
        ten on every board, and was 1,574 s of a four-bus group's 2,397 s of stretches). Returns its record"""
        rng = random.Random(seed)
        t0, c0 = time.time(), time.process_time()
        o0 = self.objv
        start_ = not pool           # (the start: every lane, no stretch)
        top_was = self.objv // self.W
        fixrec = self.fix_rules() if fix else None
        # (a fix that left the top rank where it stood asks no ladder of its own -- the same costly balls, the same
        # offer, the stretch after it asks them; one that raised it asks it, as ever)
        skip_ladder = fix and self.objv // self.W <= top_was
        # (a ladder that failed in a model before may not here: each call's model has its own menus -- a stretch's
        # balls on their whole menus. Only a ball its own question PROVED has no way is let be across calls)
        FAILED.clear()
        # (the aux at their least for the units as they stand: a state handed in from elsewhere; a state of this LNS's
        # own -- a stretch after another on one model -- has them there already, each round's model having solved
        # every aux its freed units reach)
        rec = {'aux': self.step_aux() if self.fresh else {'gain': 0}}
        lanes_all = list(pool) if pool else list(range(len(self.lane_pts)))
        buses = list(dict.fromkeys(self.bus_of))

        def side_pass():
            g = self.step_layers()['gain']
            for b in buses:
                for k_ in (0, 1):
                    g += self.step_side(b, k_)['gain']
            return g

        asked = set()
        no_way = set()      # (a costly ball its own question PROVED has no state served in its region: let be)

        def ladder():
            """every costly ball not asked since the top rank last fell, up its ladder until cleared"""
            g = 0
            while True:
                top0 = self.objv // self.W
                for v in self.costly():
                    key = self.ball_key(v)
                    if v in asked or v in no_way or (key is not None and (key in NO_WAY or
                                                                          FAILED.get(key, 1 << 62) <= top0)):
                        continue
                    asked.add(v)
                    # (an untied pad, with the tie step: its ties' own steps first, and last ITS OWN QUESTION over
                    # twice the widest region -- a pad whose way out runs through many lanes was tied there and in no
                    # narrower one)
                    # (...both in a stretch's search only: the start's costly balls are many, its lane rounds clear
                    # most, and those questions there cost twice its CPU for the same end)
                    if v in self.far_set:
                        # (...asked again only once the state below the top rank stands a via lower than where its
                        # ladder last cleared nothing: from the same state it is the same answer)
                        if start_ or self.objv > self.far_failed.get(v, 1 << 62) - 1000:
                            continue
                        rungs = ('ball+2', 'block', 'round', 'wide')
                    else:
                        rungs = (('tie', 'tie2') + RUNGS + (() if start_ else ('ask48',))) if v in self.ties \
                            else RUNGS
                    # (PROVED by its widest question in this ladder alone: the start asks no wider than 'ask', and a
                    # pad that question finds no way for may have one in a stretch's wider question)
                    last_q = next((q for q in ('ask48', 'ask') if q in rungs), None)
                    proved = False
                    for rung in rungs:
                        if not self.val[v]:
                            break
                        r_ = self.step_ball(v, rung)
                        g += r_['gain']
                        proved = proved or (rung == last_q and r_.get('status') == 'INFEASIBLE' and not start_)
                    if v in self.far_set and self.val[v]:
                        self.far_failed[v] = self.objv
                    if self.val[v] and proved:
                        # (its own question PROVED no state with it served in its region: let be)
                        no_way.add(v)
                        if key is not None:
                            NO_WAY.add(key)
                    if self.val[v] and key is not None:
                        FAILED[key] = self.objv // self.W
                if self.objv // self.W >= top0:
                    return g
                asked.clear()

        sg = side_pass() if not fix and side else 0
        if report:
            report(self, time.time() - t0, time.process_time() - c0, 'after the first side pass' if not fix
                   else f'after the rules\' fix {fixrec}')
        if not skip_ladder:
            ladder()
        if report:
            report(self, time.time() - t0, time.process_time() - c0, 'after the costly balls\' ladder')
        stall, since_side, n = 0, 0, 0
        window = collections.deque(maxlen=STALL)
        n_gain_since_side = 0
        order = []
        while True:
            if not order:
                order = lanes_all[:]
                rng.shuffle(order)
            j = order.pop()
            n += 1
            top0 = self.objv // self.W
            g = self.step_lane(j)['gain']
            if self.objv // self.W < top0:
                asked.clear()
                ladder()
            window.append(g)
            since_side += g > 0
            n_gain_since_side += g
            if report and n % 20 == 0:
                report(self, time.time() - t0, time.process_time() - c0, f'{n} lane rounds')
            if since_side >= SIDE_EVERY and not pool:
                since_side = 0
                n_gain_since_side = 0
                if side_pass() >= 1000:
                    window.clear()
            if len(window) == STALL and sum(window) < 1000:
                # (a last side and layer pass, and the costly balls not asked since the top rank last fell: it ends
                # where those gain nothing either -- the side pass asked again only where the lane rounds since the
                # last one gained: from the same ends it is the same solve)
                sg = side_pass() if (since_side or n_gain_since_side) and not pool else 0
                n_gain_since_side = 0
                g2 = ladder()
                if sg + g2 < 1000:
                    break
                stall = 0
                window.clear()
        rec['no_way'] = len(no_way)
        rec.update({'wall': time.time() - t0, 'cpu': time.process_time() - c0, 'from': o0, 'to': self.objv,
                    'rounds': n, 'stats': {k: list(v) for k, v in self.stats.items()}})
        return rec


# ---------------------------------------------------------------------------------------------- the model it reads
# (the files whose frames MAKE a variable or a row: the ends model's own -- the innermost such frame that made it)
OURS = ('group_ends.py', 'whole_ends.py', 'joint_escape.py', 'field_ties.py')
# (CpModel's makers of variables, and of rows: every `add...` but the hints', assumptions' and strategies')
VAR_MAKERS = ('new_bool_var', 'new_int_var', 'new_int_var_from_domain', 'new_constant')
ROW_MAKERS = tuple(n for n in dir(cp_model.CpModel) if n.startswith('add')
                   and n not in ('add_hint', 'add_assumption', 'add_assumptions', 'add_decision_strategy'))


class TaggedModel(cp_model.CpModel):
    """the ends model as the own-model LNS reads it: a CpModel that records each variable's and each row's MAKER --
    the innermost frame of the ends model's own files (OURS) that made it, (file, line, function, its text), an index
    into `sites`: `vsite` a variable's, `csite` a row's (a row made inside another maker's call is that call's), -1
    where no such frame made it -- and its row builders' calls (`row_calls`, group_ends.lns_rows: the builder's name,
    its array, the ranges of the variables and rows it made). Its pre-PEP8 names (Add, NewBoolVar, ...) are bound to
    these makers when it is made, as CpModel binds them to its own"""

    def __init__(self, *a, **k):
        self.vsite, self.csite, self.row_calls, self.sites, self.site_of, self.depth = [], [], [], [], {}, 0
        super().__init__(*a, **k)

    def site(self):
        """the maker of what the caller of the caller of this is making"""
        f = sys._getframe(2)
        while f is not None and os.path.basename(f.f_code.co_filename) not in OURS:
            f = f.f_back
        if f is None:
            k = ('?', 0, '?', '')
        else:
            fn = f.f_code.co_filename
            k = (os.path.basename(fn), f.f_lineno, f.f_code.co_name, linecache.getline(fn, f.f_lineno).strip()[:120])
        if k not in self.site_of:
            self.site_of[k] = len(self.sites)
            self.sites.append(k)
        return self.site_of[k]


def _var_maker(name):
    f0 = getattr(cp_model.CpModel, name)

    def f(self, *a, **k):
        r = f0(self, *a, **k)
        i = r.Index()
        if len(self.vsite) <= i:
            self.vsite.extend([-1] * (i + 1 - len(self.vsite)))
        if self.vsite[i] < 0:
            self.vsite[i] = self.site()
        return r
    f.__name__ = name
    setattr(TaggedModel, name, f)


def _row_maker(name):
    f0 = getattr(cp_model.CpModel, name)

    def f(self, *a, **k):
        P = self.Proto()
        n0 = len(P.constraints)
        self.depth += 1
        try:
            r = f0(self, *a, **k)
        finally:
            self.depth -= 1
        if self.depth == 0:
            n1 = len(P.constraints)
            if n1 > n0:
                if len(self.csite) < n0:
                    self.csite.extend([-1] * (n0 - len(self.csite)))
                del self.csite[n0:]
                self.csite.extend([self.site()] * (n1 - n0))
        return r
    f.__name__ = name
    setattr(TaggedModel, name, f)


for _n in VAR_MAKERS:
    _var_maker(_n)
for _n in ROW_MAKERS:
    _row_maker(_n)


# ---------------------------------------------------------------------------------------------- a run's search
class Search:
    """THE OWN-MODEL SEARCH OF ONE group_ends RUN: called as tier_search is (main's: the start, each stretch, each search
    after a repair or a rule) on the model main built (new_model, a TaggedModel), from `hint`, its state -- answered by
    the LNS. BUILD_ONCE's superset ('super': 'new') is read once and KEPT, its LNS answering every stretch on it
    ('again': that same model, from the state that LNS left); the stretch's offer held at 0 ('off'), the rules added
    since its last search the model's too ('rows+'), and a search of their own first where the state breaks them
    ('fix'). Any other call: its model read anew. Returns (the state, a value per variable; a line for the log)"""

    def __init__(self, out, log):
        self.out, self.log, self.n, self.kept = out, log, 0, None

    @staticmethod
    def new_model():
        return TaggedModel()

    def read(self, m, meta, i):
        """the LNS on model `m` as it stands: its proto written beside the run's output and read back"""
        t0, c0 = time.time(), time.process_time()
        pb = os.path.join(self.out, 'ends_lns_model.pb')
        if not m.export_to_file(pb):
            raise SystemExit(f'ends_lns: the model could not be written to {pb}')
        try:
            L = FastLNS(pb, {k: v for k, v in meta.items() if not callable(v)}, m.row_calls, m.vsite, m.csite, m.sites,
                        log=self.log)
        finally:
            os.remove(pb)
        self.log(f'  the own-model LNS, call {i}: the model read in {time.time() - t0:.1f} s / '
                 f'{time.process_time() - c0:.1f} CPU s')
        return L

    def __call__(self, m, meta, hint=None, pool=None):
        i = self.n
        self.n += 1
        t0, c0 = time.time(), time.process_time()
        if hint is None:
            raise SystemExit('ends_lns: a search with no state to start from -- the own-model LNS searches from one')
        sup = meta.get('super')
        if sup == 'again':
            L, m0 = self.kept
            if m0 is not m:
                raise SystemExit('ends_lns: a stretch on the superset, but the model is another')
            if list(L.val) != [int(x) for x in hint]:
                raise SystemExit('ends_lns: a stretch on the superset, but its state is not the LNS\'s own')
            L.fresh = False
        else:
            L = self.read(m, meta, i)
            L.set_state(hint)
            L.fresh = True
            if sup == 'new':
                self.kept = (L, m)
        L.set_off(meta.get('off') or ())
        if meta.get('rows+'):
            L.add_rows(meta['rows+'])
        o0 = L.objv

        def rep(L_, w, c, what=''):
            self.log(f'  the own-model LNS, {what}: {L_.show()} ({w:.0f} s, {c:.0f} CPU s)')
        rec = L.search(pool=pool, report=rep, fix=bool(meta.get('fix')), side=meta.get('side', True))
        st = {k: f'{v[0]} rounds, {v[1]} gained ({v[4] // L.W} top + {(v[4] % L.W) / 1000:.1f}), build {v[2]:.1f} s, '
                 f'solve {v[3]:.1f} s, {v[5]:.1f} CPU s, {v[6] // max(1, v[0])} vars a round'
              for k, v in rec['stats'].items()}
        L.stats.clear()
        memo_ = sum(L.memo_hits.values())
        L.memo_hits.clear()
        self.log(f'  the own-model LNS, call {i} ({sup or "own model"}): {L.show(o0)} -> {L.show()} in '
                 f'{time.time() - t0:.0f} s / {time.process_time() - c0:.0f} CPU s (pool '
                 f'{None if pool is None else len(pool)}' + (f', {memo_} round(s) answered before' if memo_ else '')
                 + '); ' + '; '.join(f'{k}: {v}' for k, v in sorted(st.items())))
        return [int(x) for x in L.val.tolist()], f'the own-model LNS: {L.show()} ({time.time() - t0:.0f} s)'
