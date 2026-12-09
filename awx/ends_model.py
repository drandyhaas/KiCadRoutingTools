"""ends_model.py -- THE ENDS MODEL'S PROTO READ for the own-model LNS (ends_lns): every row a linear row over
variables (bool_or / bool_and / exactly_one / at_most_one / lin_max said as linear rows), each row's enforcement
literals kept; the UNITS (one option chosen each: a lane's tooth options, its berth options, each end's layer, another
ball's choice) read from the meta; the fixed variables (the gates == 1) constants; every other variable an AUX whose
value follows from the units. Each aux's DIRECTION and DEFINITIONS (directions2): the rows that can push it off its
default, every other row a check. And the two families no generic row is (find_special): THE REGIONS (each bus's exits
one stretch a layer at an array several buses leave) and THE STRAPS' ORDER (a chain of straps climbs to a dropped
ball), read off the row builders' calls. Nothing here is a rule of its own: the rows are the model's"""
import collections
import time

import numpy as np
import ortools.sat.cp_model_pb2 as pb

INF = 1 << 60


def _clip(v):
    return max(-INF, min(INF, int(v)))


class Model:
    pass


def load(model_pb, meta, log=print):
    t0 = time.time()
    P = pb.CpModelProto()
    with open(model_pb, 'rb') as fh:
        P.ParseFromString(fh.read())
    nv = len(P.variables)
    M = Model()
    M.nv = nv
    M.lo = np.array([v.domain[0] for v in P.variables], dtype=np.int64)
    M.hi = np.array([v.domain[-1] for v in P.variables], dtype=np.int64)
    M.isbool = (M.lo >= 0) & (M.hi <= 1)
    rv, rc, rp = [], [], [0]          # linear part
    ev, ep, eo = [], [], [0]          # enforcement literals (var, positive?)
    lb, ub, kind = [], [], []
    orig_of, orig_first = [], []
    ci_ = [0]

    def add(vars_, coefs, lo, hi, enf, k):
        orig_of.append(ci_[0])
        rv.extend(vars_)
        rc.extend(coefs)
        rp.append(len(rv))
        for l_ in enf:
            ev.append(l_ if l_ >= 0 else -l_ - 1)
            ep.append(l_ >= 0)
        eo.append(len(ev))
        lb.append(_clip(lo))
        ub.append(_clip(hi))
        kind.append(k)

    def lits_lin(lits):
        vs, cs, neg = [], [], 0
        for l_ in lits:
            if l_ >= 0:
                vs.append(l_)
                cs.append(1)
            else:
                vs.append(-l_ - 1)
                cs.append(-1)
                neg += 1
        return vs, cs, neg
    nk = collections.Counter()
    for ci, c in enumerate(P.constraints):
        ci_[0] = ci
        orig_first.append(len(lb))
        k = c.WhichOneof('constraint')
        enf = list(c.enforcement_literal)
        nk[k] += 1
        if k == 'linear':
            L = c.linear
            d = list(L.domain)
            if len(d) != 2:
                raise ValueError(f'a linear row with a domain of holes: {d}')
            for v in L.vars:
                assert v >= 0
            add(list(L.vars), list(L.coeffs), d[0], d[1], enf, 0)
        elif k == 'bool_or':
            vs, cs, neg = lits_lin(c.bool_or.literals)
            add(vs, cs, 1 - neg, INF, enf, 1)
        elif k == 'bool_and':
            vs, cs, neg = lits_lin(c.bool_and.literals)
            add(vs, cs, len(vs) - neg, INF, enf, 2)
        elif k == 'exactly_one':
            vs, cs, neg = lits_lin(c.exactly_one.literals)
            add(vs, cs, 1 - neg, 1 - neg, enf, 3)
        elif k == 'at_most_one':
            vs, cs, neg = lits_lin(c.at_most_one.literals)
            add(vs, cs, -INF, 1 - neg, enf, 4)
        elif k == 'lin_max':
            t = c.lin_max.target
            assert len(t.vars) == 1 and t.coeffs[0] == 1 and t.offset == 0, c
            tv = t.vars[0]
            xs = []
            for e in c.lin_max.exprs:
                assert len(e.vars) == 1 and e.coeffs[0] == 1 and e.offset == 0, c
                xs.append(e.vars[0])
            assert M.isbool[tv] and all(M.isbool[x] for x in xs), c
            for x in xs:
                add([tv, x], [1, -1], 0, INF, enf, 5)
            add([tv] + xs, [1] + [-1] * len(xs), -INF, 0, enf, 5)
        else:
            raise ValueError(f'a row of kind {k}')
    M.kinds = nk
    orig_first.append(len(lb))
    M.orig_of = np.array(orig_of, dtype=np.int64)
    M.orig_first = np.array(orig_first, dtype=np.int64)
    M.rp = np.array(rp, dtype=np.int64)
    M.rv = np.array(rv, dtype=np.int32)
    M.rc = np.array(rc, dtype=np.int64)
    M.eo = np.array(eo, dtype=np.int64)
    M.ev = np.array(ev, dtype=np.int32)
    M.ep = np.array(ep, dtype=bool)
    M.lb = np.array(lb, dtype=np.int64)
    M.ub = np.array(ub, dtype=np.int64)
    M.kind = np.array(kind, dtype=np.int8)
    M.nr = len(lb)
    # the objective
    o = P.objective if P.HasField('objective') else None
    M.obj = np.zeros(nv, dtype=np.int64)
    M.obj_off = 0
    if o is not None:
        M.obj_off = int(round(o.offset))
        for v, c_ in zip(o.vars, o.coeffs):
            if v >= 0:
                M.obj[v] += c_
            else:
                M.obj[-v - 1] -= c_
                M.obj_off += c_
    M.hint = None
    if P.HasField('solution_hint'):
        M.hint = (list(P.solution_hint.vars), list(P.solution_hint.values))
    log(f'  model read: {nv} variables, {M.nr} rows ({dict(nk)}) in {time.time() - t0:.1f} s')
    _fixed(M, log)
    _transpose(M)
    _units(M, meta, log)
    return M


def _transpose(M):
    nv = M.nv
    rows_of = np.repeat(np.arange(M.nr, dtype=np.int32), np.diff(M.rp))
    order = np.argsort(M.rv, kind='stable')
    M.vr = rows_of[order]                 # var -> rows (linear part)
    M.vc = M.rc[order]
    M.vp = np.zeros(nv + 1, dtype=np.int64)
    np.add.at(M.vp, M.rv.astype(np.int64) + 1, 1)
    M.vp = np.cumsum(M.vp)
    erows = np.repeat(np.arange(M.nr, dtype=np.int32), np.diff(M.eo))
    order = np.argsort(M.ev, kind='stable')
    M.er = erows[order]                   # var -> rows where it is an enforcement literal
    M.epos = M.ep[order]
    M.evp = np.zeros(nv + 1, dtype=np.int64)
    np.add.at(M.evp, M.ev.astype(np.int64) + 1, 1)
    M.evp = np.cumsum(M.evp)


def _fixed(M, log):
    """the fixed variables (a domain of one value; a row of one variable, unconditional, allowing one value) and the
    rows' EFFECTIVE enforcement: a literal fixed true dropped from it, a row with a literal fixed false dead"""
    fixed = {}
    for v in np.nonzero(M.lo == M.hi)[0]:
        fixed[int(v)] = int(M.lo[v])
    alive = np.ones(M.nr, dtype=bool)
    for _it in range(4):
        # (the enforcement as it stands: count of literals not fixed true; any fixed false -> the row dead)
        fv = np.full(M.nv, -1, dtype=np.int64)
        for v, x in fixed.items():
            if M.isbool[v]:
                fv[v] = x
        lit_val = np.where(fv[M.ev] < 0, -1, np.where(M.ep, fv[M.ev], 1 - fv[M.ev]))   # -1 unknown, 0 false, 1 true
        erows = np.repeat(np.arange(M.nr, dtype=np.int64), np.diff(M.eo))
        dead_ = np.zeros(M.nr, dtype=bool)
        np.logical_or.at(dead_, erows, lit_val == 0)
        alive = ~dead_
        open_ = np.zeros(M.nr, dtype=np.int64)
        np.add.at(open_, erows, lit_val != 1)
        one = np.nonzero((np.diff(M.rp) == 1) & (open_ == 0) & alive)[0]
        n0 = len(fixed)
        for r in one:
            v = int(M.rv[M.rp[r]])
            c_ = int(M.rc[M.rp[r]])
            if not M.isbool[v] or v in fixed:
                continue
            cand = [x for x in (0, 1) if M.lb[r] <= c_ * x <= M.ub[r]]
            if len(cand) == 1:
                fixed[v] = cand[0]
        if len(fixed) == n0:
            break
    M.fixed = fixed
    M.alive = alive
    # the effective enforcement: literals not fixed true
    keep = lit_val != 1
    erows = np.repeat(np.arange(M.nr, dtype=np.int64), np.diff(M.eo))
    M.ev, M.ep = M.ev[keep], M.ep[keep]
    cnt = np.zeros(M.nr, dtype=np.int64)
    np.add.at(cnt, erows[keep], 1)
    M.eo = np.concatenate([[0], np.cumsum(cnt)])
    log(f'  {len(fixed)} variables fixed; {int((~alive).sum())} rows dead (an enforcement literal fixed false)')


def _units(M, meta, log):
    """the UNITS, each (its option variables, whether none may be chosen): each lane end's options and its layer (meta);
    each other ball's choice -- the row of at most one over its variables, the widest -- and its layer (the rest of
    its variables: none chosen where it is not fanned out)"""
    nv = M.nv
    unit_of = np.full(nv, -1, dtype=np.int32)
    units, uname, unone = [], [], []
    for j, e in enumerate(meta['lanes']):
        for k_ in (0, 1):
            for key, xs in (('x', e['x'][k_]), ('y', e['y'][k_])):
                vs = [v for v in xs if v >= 0 and v not in M.fixed]
                if not vs:
                    continue
                for v in vs:
                    unit_of[v] = len(units)
                units.append(vs)
                unone.append(False)
                uname.append(('lane', j, k_, key))
    uncond = M.alive & (np.diff(M.eo) == 0)
    n_o, loose = 0, []
    for i, o in enumerate(meta['others']):
        vs0 = [v for v in o['vars'] if v not in M.fixed]
        S = set(vs0)
        if not S:
            continue
        cand = set()
        for v in vs0:
            cand.update(M.vr[M.vp[v]:M.vp[v + 1]].tolist())
        best = None
        for r in sorted(cand):
            if not M.alive[r]:
                continue
            a, b = M.rp[r], M.rp[r + 1]
            rv = M.rv[a:b].tolist()
            rc = M.rc[a:b].tolist()
            rv_ = [v for v in rv if v not in M.fixed]
            if not rv_ or not set(rv_) <= S or any(c_ != 1 for v, c_ in zip(rv, rc) if v not in M.fixed):
                continue
            if M.ub[r] - sum(c_ * M.fixed[v] for v, c_ in zip(rv, rc) if v in M.fixed) != 1:
                continue
            if best is None or len(rv_) > len(best[1]):
                best = (r, rv_)
        if best is None:
            loose.append(i)
            continue
        r, opt = best
        # none allowed? where no row (effectively unconditional) says at least one of them
        lo_ok = False
        for r2 in sorted(cand):
            if not M.alive[r2] or not uncond[r2]:
                continue
            rv = M.rv[M.rp[r2]:M.rp[r2 + 1]].tolist()
            rv_ = [v for v in rv if v not in M.fixed]
            if set(rv_) == set(opt) and M.lb[r2] - sum(M.fixed[v] for v in rv if v in M.fixed) >= 1 and \
                    all(c_ == 1 for c_ in M.rc[M.rp[r2]:M.rp[r2 + 1]].tolist()):
                lo_ok = True
                break
        for v in opt:
            unit_of[v] = len(units)
        units.append(opt)
        unone.append(not lo_ok)
        uname.append(('other', i, 'x'))
        rest = [v for v in vs0 if v not in set(opt)]
        if rest:
            for v in rest:
                unit_of[v] = len(units)
            units.append(rest)
            unone.append(True)
            uname.append(('other', i, 'y'))
        n_o += 1
    M.units, M.uname, M.unone, M.unit_of = units, uname, unone, unit_of
    log(f'  units: {len(units)} ({sum(1 for u in uname if u[0] == "lane")} lane ends\' options and layers, {n_o} other '
        f'balls, {sum(1 for u in uname if u[0] == "other")} groups; {sum(unone)} may choose none); {len(loose)} other '
        f'balls with no group')
    M.others_loose = loose


UP, DOWN, EXACT = 1, 2, 3


def directions2(M, row_ok, skip_vars, vfun, rfun, vfam, log=print):
    """EACH AUX's DIRECTION AND DEFINITIONS. A row's OWNER: of its variables made in the FUNCTION that made the row
    (`vfun` per variable, `rfun` per row), the last-made; none such -- its last-made aux. (A literal made, then
    a union made on first use inside the call that adds the literal's row: the union is the row's last-made, the
    literal its owner.) An aux pushed both ways by its own rows, or fixed by an equality of its own, is EXACT; else
    its DEFAULT is its price's (priced up: 0; down: 1) and, unpriced, its own rows' (rows that can only push it
    down: 1); with no own row, its family's. Its DEFINITIONS: its own rows that can push it off its default (an EXACT
    one: all its own rows); every other row a check"""
    t0 = time.time()
    nv, nr = M.nv, M.nr
    isfix = np.zeros(nv, dtype=bool)
    for v in M.fixed:
        isfix[v] = True
    isaux = ~isfix & (M.unit_of < 0) & ~skip_vars
    vfun = np.asarray(vfun)
    rfun = np.asarray(rfun)
    rp, rv, rc, eo, ev, ep = M.rp, M.rv, M.rc, M.eo, M.ev, M.ep
    BIGB = 1 << 59
    owner = np.full(nr, -1, dtype=np.int64)
    rvl, evl = rv.tolist(), ev.tolist()
    rpl, eol = rp.tolist(), eo.tolist()
    vfl, rfl = vfun.tolist(), rfun.tolist()
    fixl = isfix.tolist()
    okl = row_ok.tolist()
    for r in range(nr):
        if not okl[r]:
            continue
        vs = [u for u in rvl[rpl[r]:rpl[r + 1]] if not fixl[u]] + [u for u in evl[eol[r]:eol[r + 1]] if not fixl[u]]
        if not vs:
            continue
        f = rfl[r]
        same = [u for u in vs if vfl[u] == f]
        owner[r] = max(same) if same else max(vs)
    owner[owner >= 0] = np.where(isaux[owner[owner >= 0]], owner[owner >= 0], -1)
    rows_of = np.repeat(np.arange(nr, dtype=np.int64), np.diff(rp))
    erows = np.repeat(np.arange(nr, dtype=np.int64), np.diff(eo))
    lbf = (M.lb > -BIGB)[rows_of]
    ubf = (M.ub < BIGB)[rows_of]
    pos = rc > 0
    lin_up = (pos & lbf) | (~pos & ubf)
    lin_dn = (pos & ubf) | (~pos & lbf)
    eq = (M.lb == M.ub)[rows_of]
    cost = M.obj
    fam = np.asarray(vfam, dtype=np.int64)

    def dirs(owner):
        own_l = owner[rows_of] == rv
        own_e = owner[erows] == ev
        v_up = np.zeros(nv, dtype=bool)
        v_dn = np.zeros(nv, dtype=bool)
        v_eq = np.zeros(nv, dtype=bool)
        v_own = np.zeros(nv, dtype=bool)
        np.logical_or.at(v_eq, rv[own_l & eq], True)
        np.logical_or.at(v_up, rv[own_l & lin_up], True)
        np.logical_or.at(v_dn, rv[own_l & lin_dn], True)
        np.logical_or.at(v_up, ev[own_e & ~ep], True)
        np.logical_or.at(v_dn, ev[own_e & ep], True)
        v_own[rv[own_l]] = True
        v_own[ev[own_e]] = True
        d = np.zeros(nv, dtype=np.int8)
        ex = isaux & (v_eq | (v_up & v_dn))
        d[ex] = EXACT
        rest = isaux & ~ex
        d[rest & (cost > 0)] = UP
        d[rest & (cost < 0)] = DOWN
        z = rest & (cost == 0) & v_own
        d[z & v_dn & ~v_up] = DOWN
        d[z & (d == 0)] = UP
        lone = np.nonzero(isaux & (d == 0))[0]
        if len(lone):
            votes = collections.defaultdict(collections.Counter)
            for v in np.nonzero(isaux & (d != 0) & v_own)[0]:
                votes[int(fam[v])][int(d[v])] += 1
            for v in lone:
                c_ = votes.get(int(fam[v]))
                d[v] = c_.most_common(1)[0][0] if c_ else UP
                if d[v] == EXACT:
                    d[v] = UP
        def_l = own_l & isaux[rv] & (((d[rv] == UP) & lin_up) | ((d[rv] == DOWN) & lin_dn) | (d[rv] == EXACT))
        def_e = own_e & isaux[ev] & (((d[ev] == UP) & ~ep) | ((d[ev] == DOWN) & ep) | (d[ev] == EXACT))
        return d, def_l, def_e, own_l, own_e
    # THE REPAIR: an aux no own row defines takes a row of a variable made after it in its function -- one that can
    # push it off its default (a literal made before the pieces of its own row: a drop's d_ before its e_'s)
    nrep = 0
    for _pass in range(3):
        d, def_l, def_e, own_l, own_e = dirs(owner)
        hasdef = np.zeros(nv, dtype=bool)
        hasdef[rv[def_l]] = True
        hasdef[ev[def_e]] = True
        nown = np.zeros(nv, dtype=np.int64)
        np.add.at(nown, owner[owner >= 0], 1)
        can_l = isaux[rv] & (((d[rv] == UP) & lin_up) | ((d[rv] == DOWN) & lin_dn))
        can_e = isaux[ev] & (((d[ev] == UP) & ~ep) | ((d[ev] == DOWN) & ep))
        lonely = isaux & ~hasdef
        moved = 0
        for k in np.nonzero(lonely[rv] & can_l & ~own_l)[0]:
            r, v = int(rows_of[k]), int(rv[k])
            u = int(owner[r])
            if u >= 0 and u != v and nown[u] >= 2 and vfl[u] == vfl[v]:
                owner[r] = v
                nown[u] -= 1
                nown[v] += 1
                moved += 1
        for k in np.nonzero(lonely[ev] & can_e & ~own_e)[0]:
            r, v = int(erows[k]), int(ev[k])
            u = int(owner[r])
            if u >= 0 and u != v and nown[u] >= 2 and vfl[u] == vfl[v]:
                owner[r] = v
                nown[u] -= 1
                nown[v] += 1
                moved += 1
        nrep += moved
        if not moved:
            break
    d, def_l, def_e, own_l, own_e = dirs(owner)
    row_defs = {}
    for r, v in zip(rows_of[def_l].tolist(), rv[def_l].tolist()):
        row_defs.setdefault(r, []).append(v)
    for r, v in zip(erows[def_e].tolist(), ev[def_e].tolist()):
        row_defs.setdefault(r, []).append(v)
    ndef = np.zeros(nv, dtype=np.int64)
    deps = collections.defaultdict(set)
    for r, vs in row_defs.items():
        others = [int(u) for u in rv[rp[r]:rp[r + 1]] if isaux[u]] + [int(u) for u in ev[eo[r]:eo[r + 1]] if isaux[u]]
        for v in vs:
            ndef[v] += 1
            deps[v].update(u for u in others if u != v)
    lvl = np.full(nv, -1, dtype=np.int64)
    lvl[~isaux] = 0
    indeg = np.zeros(nv, dtype=np.int64)
    rdeps = collections.defaultdict(list)
    for v, ds in deps.items():
        indeg[v] = len(ds)
        for u in ds:
            rdeps[u].append(v)
    from collections import deque
    q = deque(int(v) for v in np.nonzero(isaux & (indeg == 0))[0])
    while q:
        v = q.popleft()
        lvl[v] = 1 + max((lvl[u] for u in deps.get(v, ())), default=0)
        for w in rdeps.get(v, ()):
            indeg[w] -= 1
            if indeg[w] == 0:
                q.append(w)
    cyc = np.nonzero(isaux & (lvl < 0))[0]
    if len(cyc):
        cs = set(cyc.tolist())
        lvl[cyc] = int(lvl.max()) + 1
        for r in list(row_defs):
            row_defs[r] = [v for v in row_defs[r] if v not in cs]
            if not row_defs[r]:
                del row_defs[r]
    M.dirn, M.row_defs, M.level, M.cyc, M.owner = d, row_defs, lvl.astype(np.int32), cyc, owner
    n = collections.Counter(d[isaux].tolist())
    log(f'  directions: {n.get(UP, 0)} up, {n.get(DOWN, 0)} down, {n.get(EXACT, 0)} exact; {len(row_defs)} rows define '
        f'({nrep} rows given to an aux made before their owner); '
        f'{int((isaux & (ndef == 0)).sum())} aux with no definition, {len(cyc)} on a cycle (their default); '
        f'{int(lvl.max())} levels ({time.time() - t0:.1f} s)')


class Special:
    """the region and strap families of a model: from its row builders' ranges (TaggedModel's `row_calls`)"""
    pass


def find_special(M, meta, calls):
    """regions: per call of region_rows, its places (int variables, each defined by an equality over one lane end's
    options) -- the lane, its bus, its layer variables; every other variable and row of the call left out of the
    generic rows. Straps: per call of array_rows, its int variables (the levels) and the rows that read them"""
    S = Special()
    S.regions = []
    S.straps = []
    drop_rows = np.zeros(M.nr, dtype=bool)
    drop_vars = np.zeros(M.nv, dtype=bool)
    lane_of = {}
    for j, e in enumerate(meta['lanes']):
        for k_ in (0, 1):
            for v in e['x'][k_]:
                if v >= 0:
                    lane_of[v] = (j, k_)
    # rows of the original model -> our row indices (one row each, but lin_max: several; neither occurs in ranges)
    for name, ref, nv0, nv1, nc0, nc1, *_ in calls:
        if name == 'region_rows':
            places = []
            vr = range(nv0, nv1)
            rows = range(M.orig_first[nc0], M.orig_first[nc1])
            keep = set()
            for v in vr:
                if M.isbool[v]:
                    continue
                # its definition: an equality row (unconditional) "v - sum pv x == 0"
                for k in range(M.vp[v], M.vp[v + 1]):
                    r = M.vr[k]
                    if not (nc0 <= M.orig_of[r] < nc1) or M.lb[r] != M.ub[r] or M.eo[r + 1] != M.eo[r]:
                        continue
                    a, b = M.rp[r], M.rp[r + 1]
                    xs = [(int(x), int(c_)) for x, c_ in zip(M.rv[a:b], M.rc[a:b]) if x != v]
                    if xs and all(x in lane_of for x, _c in xs):
                        cv = int(M.rc[(k_ := a + list(M.rv[a:b]).index(v))])
                        j, k_end = lane_of[xs[0][0]]
                        places.append({'var': v, 'lane': j, 'end': k_end, 'bus': meta['lanes'][j]['bus'],
                                       'y': [y for y in meta['lanes'][j]['y'][k_end]],
                                       'pv': {x: -c_ // cv for x, c_ in xs}, 'row': r})
                        keep.add(r)
                        break
            for r in rows:
                if r not in keep:
                    drop_rows[r] = True
            pv_ = {p['var'] for p in places}
            xv_ = []
            for v in vr:
                if v not in pv_:
                    drop_vars[v] = True
                    xv_.append(v)
            S.regions.append({'ref': ref, 'places': places, 'rows': [r for r in rows if r not in keep], 'xvars': xv_})
        elif name == 'array_rows':
            lv = [v for v in range(nv0, nv1) if not M.isbool[v]]
            if not lv:
                continue
            L = set(lv)
            edges = []          # (strap literal var, its polarity, from level var, to level var or None)
            srows = []
            for v in lv:
                drop_vars[v] = True
                for k in range(M.vp[v], M.vp[v + 1]):
                    r = int(M.vr[k])
                    if drop_rows[r]:
                        continue
                    a, b = M.rp[r], M.rp[r + 1]
                    vs = M.rv[a:b].tolist()
                    cs = M.rc[a:b].tolist()
                    e = M.ev[M.eo[r]:M.eo[r + 1]].tolist()
                    ep = M.ep[M.eo[r]:M.eo[r + 1]].tolist()
                    drop_rows[r] = True
                    srows.append(r)
                    fr_ = [x for x, c_ in zip(vs, cs) if c_ == 1 and x in L]
                    to_ = [x for x, c_ in zip(vs, cs) if c_ == -1 and x in L]
                    if len(fr_) == 1 and len(to_) <= 1 and len(vs) == 1 + len(to_) and len(e) == 1 and M.lb[r] == 1:
                        edges.append((e[0], ep[0], fr_[0], to_[0] if to_ else None))
                    else:
                        raise ValueError(f'a strap level row of another shape: {vs} {cs} {M.lb[r]} {M.ub[r]} {e}')
            S.straps.append({'ref': ref, 'edges': edges, 'rows': srows, 'lvl': lv})
    S.drop_rows, S.drop_vars = drop_rows, drop_vars
    return S
