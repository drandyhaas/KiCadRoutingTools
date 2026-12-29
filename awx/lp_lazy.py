"""lp_lazy.py -- the geometry's linear program (whole_geo.py): solved as its DUAL, its rows taken AS THEY COME TO BIND, from where the one before ended.

  lp_lazy     the whole program's one optimum, solved on the rows near binding at a start, then with those its answer breaks, until it breaks none
  _End        where a program ended, told by what its rows say and not by their place: a loop's round asks nearly the program of the round before
  _sketch     where one begins that none before it ended near: its lanes standing at every fourth column alone
  lp_by_dual  a program solved as its dual, from an earlier solve's basis where there is one"""
import math
from types import SimpleNamespace

import numpy as np
from scipy.optimize import linprog
from scipy.sparse import coo_matrix, csr_matrix, hstack, vstack

import detmath
import lp_memo

try:
    import scipy.optimize._highspy._core as _hs      # (scipy's own HiGHS, as linprog runs it, with its basis: lp_by_dual)
    if not all(hasattr(_hs, a) for a in ('_Highs', 'HighsLp', 'HighsBasis', 'HighsBasisStatus', 'HighsModelStatus',
                                         'MatrixFormat')):
        _hs = None                                    # (a scipy whose binding lacks them: linprog, as before)
except Exception:
    _hs = None

IPM_ITERS = 500      # the interior point's iterations before the dual simplex takes over (it ends in 58-103 here)
NEAR = 0.05          # mm: a row is taken from the start where the start stands this near its bar
LAZY_TOL = 1e-7      # a row broken by more than this (relative to its bar) is added
EVERY = 4            # columns: at every so many'th alone the lanes stand in a program's sketch (2 took the widest bus's first program 69 s in all, 4 41, 8 58)


def lp_lazy(c, A, b, bnd, near, nv, xo, name=None, keys=None):
    """_lp_lazy (below), THE WHOLE LP ANSWERED ONCE IN THIS PROCESS (lp_memo): the same cost, rows, bars and bounds
    asked again are given the answer they had, whatever the start `xo` -- the start chooses which rows are
    taken first, never the optimum, which the tie-break makes one point. The last bus of a negotiated group asked its
    loop's first pass, the very LP of its coupled plan's layout a minute before, from other reference offsets (the
    other buses' lanes on its bench by then: 871 of 150 543 differed): other rows were taken first, no solve of the
    two was the same to the solves' own memo, and 20 to 33 s were spent on an answer already held. (Solved again,
    two coordinates of it came a rounding step, 6e-8 mm, from the first answer's: the geometry written was the same
    file.) An answer the solver did not finish is not kept.
    `keys` [nv] what each offset is of, (.. whose, its column) (any two programs' the same: the same offset); `name` the pass it is: where a program ended is where the next may begin (_End)"""
    A = A.tocsr()
    c, b, bounds = np.asarray(c, float), np.asarray(b, float), _bounds(bnd)
    k = lp_memo.key('lp_lazy', IPM_ITERS, LAZY_TOL, c, A, b, *bounds, np.asarray(near, float), int(nv))
    # (each offset between two bounds, as _carried takes it)
    says = _says(c, A, b, nv, keys) if keys is not None and _hs is not None and np.isfinite(np.array(bounds)[:, :nv]).all() else None
    out = lp_memo.solved(k, None, 'lp_lazy') if lp_memo.held(k, 'lp_lazy') else None
    if out is None:
        out = _lp_lazy(c, A, b, bnd, near, nv, xo, says, keys)
        if out[0].status == 0:
            lp_memo.solved(k, lambda: out, 'lp_lazy')
    if says is not None and out[0].status == 0 and out[0].end[2] is not None:
        _ENDS[name] = _End(says, out[0].x[:nv], *out[0].end)
    return out


def _bounds(bnd):
    """([the least], [the most]) of each column, a None none"""
    return np.array([-np.inf if l_ is None else l_ for l_, _h in bnd], float), np.array([np.inf if h_ is None else h_ for _l, h_ in bnd], float)


_ENDS = {}              # {a pass's name: the _End of its last program in this process}


def _mixed(v):
    """[uint64] of [uint64]: numbers in which nothing of theirs is left to see (splitmix's last step)"""
    v = (v ^ (v >> np.uint64(30))) * np.uint64(0xbf58476d1ce4e5b9)
    v = (v ^ (v >> np.uint64(27))) * np.uint64(0x94d049bb133111eb)
    return v ^ (v >> np.uint64(31))


def _says(c, A, b, nv, keys):
    """([offset], [row], [further column]): a number each, the same in another program for one that says the same. A row says which offsets it is about, their factors, its bar and what its further
    columns cost; a further column which rows ask it and what it costs (but the tie-break's share of it, which goes by its place). Several that say the same are told apart by their order. (Two that
    differ and come to one number would make a worse start, and nothing else)"""
    def told(v):
        o = np.argsort(v, kind='stable')
        w = v[o]
        nth = np.arange(len(w)) - np.maximum.accumulate(np.where(np.r_[True, w[1:] != w[:-1]], np.arange(len(w)), 0)) if len(w) else np.zeros(0, np.int64)
        got = np.empty(len(v), np.uint64)
        got[o] = _mixed(w + nth.astype(np.uint64) * np.uint64(0x9e3779b97f4a7c15))
        return got

    def summed(v, ptr):
        return np.add.reduceat(np.append(v, np.uint64(0)), ptr[:-1]) * (np.diff(ptr) > 0).astype(np.uint64)
    bits = lambda a: _mixed(np.ascontiguousarray(np.asarray(a, float) + 0.0).view(np.uint64))           # noqa: E731
    of = np.array([hash(k) for k in keys], np.int64).view(np.uint64)
    price = _mixed(np.round(c * 1e3).astype(np.int64).view(np.uint64))
    who = np.where(A.indices < nv, of[np.minimum(A.indices, nv - 1)], price[A.indices])
    row = told(summed(_mixed(who + bits(A.data)), A.indptr) + bits(b))
    C = A[:, nv:].tocsc()
    return of, row, told(summed(_mixed(row[C.indices]), C.indptr) + price[nv:])


def _where(old, new):
    """[new]: which of `old` each is, -1 none"""
    if not len(old):
        return np.full(len(new), -1)
    o = np.argsort(old)
    at = np.minimum(np.searchsorted(old[o], new), len(old) - 1)
    return np.where(old[o][at] == new, o[at], -1)


class _End:
    """WHERE A PROGRAM ENDED, for the next to begin at: the round of a loop whose plan was repaired, or whose lanes were told to pass a thing on its other side, asks nearly the same as the round before,
    and the second pass much of what the first did. `says` what its offsets, rows and further columns say, `x` the offsets, the `rows` and `more` columns taken, the `basis`"""

    def __init__(self, says, x, rows, more, basis):
        self.says, self.x, self.rows, self.more, self.basis = says, x, rows, more, basis

    def offsets(self, says, xo):
        """`xo` with the offsets that this one had; None: it had none of them, it is another bus's"""
        o = _where(self.says[0], says[0])
        return np.where(o >= 0, self.x[np.maximum(o, 0)], xo) if (o >= 0).any() else None

    def taken(self, says):
        """[row]: one that says what a row taken here said; how many of those that bound here are there no more"""
        at, was, here = _where(self.says[1], says[1]), np.zeros(len(self.says[1]) + 1, bool), np.zeros(len(self.says[1]) + 1, bool)
        was[self.rows], here[at] = True, True
        was[-1] = False             # (-1: the last, none)
        return was[at], int((~here[self.rows[self.basis[0][:len(self.rows)] == int(_hs.HighsBasisStatus.kBasic)]]).sum())

    def basis_for(self, says, nv, rows, more):
        """lp_by_dual's basis to begin from in the program on `rows` and `more`. Not whole, as a rule: the solver mends it"""
        col = _where(self.says[2], says[2])[more - nv]
        return _carried(self.basis, (self.rows, self.more), (_where(self.says[1], says[1])[rows], np.where(col >= 0, col + len(self.x), -1), _where(self.says[0], says[0])))


def _carried(basis, was, at):
    """lp_by_dual's basis of a program out of an earlier one's: `was` (its rows, its columns after the offsets), `at` ([row], [further column], [offset]: which of the earlier program's each is, -1
    none). The dual's columns are the rows taken, in their order, then the offsets' lower and upper bounds' multipliers: one that was there keeps its status, a new one starts nonbasic at zero; its
    rows are the further columns, then the offsets: in a new one's nothing stands yet, so its own slack is basic"""
    (cs, rs), (rows, more), (row, col, off) = basis, was, at
    n0, m0 = len(rows), len(more)
    n1 = n0 + (len(cs) - n0) // 2
    low, own = int(_hs.HighsBasisStatus.kLower), int(_hs.HighsBasisStatus.kBasic)

    def kept(its, q, fresh):
        return np.where(q >= 0, its[np.maximum(q, 0)], fresh) if len(its) else np.full(len(q), fresh)
    return (np.concatenate([kept(cs[:n0], _where(rows, row), low), kept(cs[n0:n1], off, low), kept(cs[n1:], off, low)]),
            np.concatenate([kept(rs[:m0], _where(more, col), own), kept(rs[m0:], off, own)]))


def _sketch(c, A, b, bnd, near, nv, xo, keys):
    """[offset] A PROGRAM'S ANSWER WERE EACH LANE TO STAND at every fourth of its columns alone, and at its two ends, AND TO RUN STRAIGHT BETWEEN: most of a lane is straight, so it says which rows of
    the whole one come to bind, where the lanes' reference lines, millimetres off, do not (the first program of a bus of 69 lanes, 517,000 rows: solved on those near its lines in 28 s, and in 100 more
    with the 77,000 that its answer broke), and it is there in a tenth of the time.
    A row is asked with each offset read off the two that it lies between. Those of the columns between say what the ones beside them do and are left out: what a row costs counts for its four columns
    -- but a bend's, which is one bend. Those at a lane's end and those about one offset, a wall's, are all asked. `xo`, where it has no answer"""
    lanes = {}
    lane, k = np.array([lanes.setdefault(q[:-1], len(lanes)) for q in keys]), np.array([q[-1] for q in keys])
    o = np.lexsort((k, lane))
    first = np.append(True, lane[o][1:] != lane[o][:-1])
    tip = np.zeros(nv, bool)
    tip[o] = first | np.append(first[1:], True)
    on = tip[o] | (k[o] % EVERY == 0)
    at, lo = o[on], np.cumsum(on) - 1               # (the offsets that stand; of each in turn, which of them is the last not past it)
    hi = lo + ~on
    w = (k[o] - k[at[lo]]) / np.maximum(k[at[hi]] - k[at[lo]], 1)
    P = csr_matrix((np.concatenate([1 - w, w]), (np.concatenate([o, o]), np.concatenate([lo, hi]))), shape=(nv, len(at)))
    P.eliminate_zeros()

    Ao, n = A[:, :nv], np.diff(A[:, :nv].indptr)
    its, some = Ao.indices, np.flatnonzero(n)
    begin = Ao.indptr[some]
    mid = k[its[np.lexsort((k[its], np.repeat(np.arange(len(b)), n)))]][begin + (n[some] - 1) // 2]
    each = (n[some] == 1) | np.logical_or.reduceat(tip[its], begin)
    bend = (n[some] == 3) & (np.minimum.reduceat(lane[its], begin) == np.maximum.reduceat(lane[its], begin))
    rows = some[each | (mid % EVERY == 0)]
    times = np.where(each | bend, 1.0, EVERY)[each | (mid % EVERY == 0)]
    Ae = A[rows][:, nv:].tocsc()
    more = np.flatnonzero(np.diff(Ae.indptr))       # (the further columns that those rows ask; a column's rows are all of one kind)
    cost = np.concatenate([P.T @ c[:nv], c[nv + more] * times[Ae.indices[Ae.indptr[more]]]])
    got = _lp_lazy(cost, hstack([Ao[rows] @ P, Ae[:, more]]), b[rows], [bnd[j] for j in np.concatenate([at, nv + more])], near[rows], len(at), xo[at])[0]
    return np.clip(P @ got.x[:len(at)], *_bounds(bnd[:nv])) if got.status == 0 else xo


def _lp_lazy(c, A, b, bnd, near, nv, xo, says=None, keys=None):
    """THE WHOLE PROGRAM'S OPTIMUM, SOLVED ON THE ROWS THAT COME NEAR BINDING: on those within `near` (one for each row) of it at the start `xo` (the first nv columns; every further one
    at the least its rows there ask), then again with every row its answer breaks, and those near binding beside them, until it breaks none: then it is the whole program's, its
    tie-break making that one point. The columns after the first nv are the rows' own, at least 0 and each at a price: one that no row taken asks for anything is 0, and is left out.
    Each solve after the first goes on from the one before's basis (lp_by_dual's `warm`): the rows it adds are columns of the dual, so the answer before stays feasible there, and the
    primal simplex comes from it to the same optimum, within the solver's tolerances. (res, solves, rows taken)
    IT BEGINS WHERE A PROGRAM BEFORE IT ENDED (`says`: _End), with that one's offsets, rows and basis: at the end that has most of the rows to take here, unless it lacks more than it has: then at its
    sketch (`keys`: _sketch), or at `xo`. In a
    loop that settles most lanes stand as they did, and a round's programs are some steps from the last one's: each row that is new, or bound there and is gone, is a few. What a start costs says less:
    a second pass began at the first's answer, cheaper than at the round before's, and took 28,000 steps where from there it is 9,700
    With its tangents alone lazy a bus of 10 lanes took 88,000 of 102,000 rows and 101,000 of 157,000, for some 12,000 that bind"""
    A = A.tocsr()
    n = A.shape[1]
    tol = LAZY_TOL * (1.0 + np.abs(b))
    Ao, Ae = A[:, :nv], A[:, nv:].tocoo()
    m = Ae.data < 0

    def whole(x_):
        ex = np.zeros(n - nv)
        np.maximum.at(ex, Ae.col[m], (Ao @ x_ - b)[Ae.row[m]] / -Ae.data[m])
        return np.concatenate([x_, ex])
    close = lambda x_: (A @ x_ - b) > -near - tol
    active, end, least = None, None, math.inf
    for e in _ENDS.values() if says is not None else ():
        at = e.offsets(says, xo)
        if at is not None:
            near_, (had, gone) = close(whole(np.clip(at, *_bounds(bnd[:nv])))), e.taken(says)
            new = int((near_ & ~had).sum()) + gone
            if new < min(least, (near_ | had).sum() / 2):
                active, end, least = near_ | had, e, new
    if end is None:
        active = close(whole(xo if says is None else _sketch(c, A, b, bnd, near, nv, xo, keys)))
    n_, warm, took = 0, None, None
    while True:
        n_ += 1
        rows = np.flatnonzero(active)
        on = A[rows]
        asked = np.zeros(n, bool)
        asked[on.indices] = True
        more = nv + np.flatnonzero(asked[nv:])
        cols = np.concatenate([np.arange(nv), more])
        if took is not None:
            warm = _carried(res.basis, took, (rows, more, np.arange(nv))) if res.basis is not None else None
        elif end is not None:
            warm = *end.basis_for(says, nv, rows, more), 'mend'
        res = lp_by_dual(c[cols], on[:, cols], b[rows], [bnd[j] for j in cols], warm=warm)
        if res.status != 0:
            return res, n_, len(rows)
        x = np.zeros(n)
        x[cols] = res.x
        new = ((A @ x - b) > tol) & ~active
        if not new.any():
            return SimpleNamespace(status=0, message='', x=x, fun=res.fun, end=(rows, more, res.basis)), n_, len(rows)
        # (with no basis to go on from -- a scipy that lacks HiGHS's binding -- every solve is a whole one: the second takes all rows)
        active |= close(x) if res.basis is not None else True
        took = rows, more


def _highs_dual(cd, Aub, bub, Aeq, beq, warm=None):
    """(the row duals of Aub's rows, of Aeq's, the basis (column, row statuses)) of min cd'y, Aub y <= bub, Aeq y = beq,
    y >= 0 -- by HiGHS's interior point and crossover with linprog's own settings for 'highs-ipm' (the same answer bit
    for bit), or, from the basis `warm`, by its primal simplex -- a third in `warm`: it is another model's, for the solver to mend; None where it does not end optimal.
    An LP solved before in this process on the same arrays is answered as it was (lp_memo)"""
    A = vstack([Aub, Aeq]).tocsc()
    return lp_memo.solved(lp_memo.key('highs_dual', IPM_ITERS, np.asarray(cd, float), A, bub, beq, Aub.shape[0],
                                      None if warm is None else tuple(warm)),
                          lambda: _highs_dual_run(cd, Aub, bub, Aeq, beq, A, warm), 'highs_dual')


def _highs_dual_run(cd, Aub, bub, Aeq, beq, A, warm):
    lp = _hs.HighsLp()
    lp.num_col_, lp.num_row_ = A.shape[1], A.shape[0]
    lp.col_cost_ = np.asarray(cd, float)
    lp.col_lower_, lp.col_upper_ = np.zeros(A.shape[1]), np.full(A.shape[1], np.inf)
    lp.row_lower_ = np.concatenate([np.full(Aub.shape[0], -np.inf), beq])
    lp.row_upper_ = np.concatenate([bub, beq])
    am = lp.a_matrix_
    am.format_ = _hs.MatrixFormat.kColwise
    am.num_col_, am.num_row_ = A.shape[1], A.shape[0]
    am.start_, am.index_, am.value_ = A.indptr.astype(np.int32), A.indices.astype(np.int32), A.data.astype(float)
    h = _hs._Highs()
    h.setOptionValue('output_flag', False)
    if warm is None:
        h.setOptionValue('solver', 'ipm')
        h.setOptionValue('ipm_iteration_limit', IPM_ITERS)
        h.setOptionValue('simplex_iteration_limit', IPM_ITERS)
    else:
        h.setOptionValue('solver', 'simplex')
        # (primal: rows added are columns of the dual and bars moved its prices, so where the solve before ended is feasible still, or nearly, and not yet optimal. The dual simplex forgets most of
        # it: 34,700 steps for 7,600, 10,200 for 360)
        h.setOptionValue('simplex_strategy', 4)
    h.passModel(lp)
    if warm is not None:
        st_ = {int(s): s for s in (_hs.HighsBasisStatus.kLower, _hs.HighsBasisStatus.kBasic, _hs.HighsBasisStatus.kUpper,
                                    _hs.HighsBasisStatus.kZero, _hs.HighsBasisStatus.kNonbasic)}
        b_ = _hs.HighsBasis()
        b_.col_status = [st_[v] for v in warm[0].tolist()]
        b_.row_status = [st_[v] for v in warm[1].tolist()]
        b_.valid, b_.alien = True, len(warm) > 2
        h.setBasis(b_)
    h.run()
    if h.getModelStatus() != _hs.HighsModelStatus.kOptimal:
        return None
    y = np.asarray(h.getSolution().row_dual)
    b_ = h.getBasis()
    return (y[:Aub.shape[0]], y[Aub.shape[0]:],
            (np.array([int(s) for s in b_.col_status], np.int8), np.array([int(s) for s in b_.row_status], np.int8)))


def lp_by_dual(c, A, b, bnd, warm=None):
    """min c'x subject to A x <= b and the column bounds bnd, solved as its DUAL by the same solver (scipy's HiGHS
    interior point) and x read back from the dual's multipliers: the same optimum. This LP has more rows than columns
    and an elastic slack on most rows; its dual has a row per column, and every slack's is a plain inequality --
    HiGHS's interior point takes it six times faster (a second pass of a wide bus: 31 s, not 188). The LP has many optima; the dual
    lands on one of them, as the primal does. `warm`: the basis of an earlier solve (_carried), started from by the
    simplex; the answer carries `basis`, its own (None off scipy's HiGHS)"""
    lo, hi = _bounds(bnd)
    A = A.tocsc()
    n = A.shape[1]
    plain = (lo == 0) & ~np.isfinite(hi)                    # x >= 0 alone: its dual row an inequality
    bj = np.flatnonzero(~plain)                             # the rest: an equality, a multiplier per finite bound
    fl, fh = bj[np.isfinite(lo[bj])], bj[np.isfinite(hi[bj])]
    AT = (-A.T).tocsr()
    pos = np.full(n, -1)
    pos[bj] = np.arange(len(bj))
    U = coo_matrix((np.ones(len(fl)), (pos[fl], np.arange(len(fl)))), shape=(len(bj), len(fl)))
    W = coo_matrix((-np.ones(len(fh)), (pos[fh], np.arange(len(fh)))), shape=(len(bj), len(fh)))
    args = (np.concatenate([b, -lo[fl], hi[fh]]),)
    kw = dict(A_ub=hstack([AT[plain], csr_matrix((int(plain.sum()), len(fl) + len(fh)))]).tocsr(), b_ub=c[plain],
              A_eq=hstack([AT[bj], U, W]).tocsr(), b_eq=c[bj], bounds=(0, None))
    x = np.zeros(n)
    r = None
    if _hs is not None and warm is not None:
        r = _highs_dual(args[0], kw['A_ub'], kw['b_ub'], kw['A_eq'], kw['b_eq'], warm)
    if _hs is not None and r is None:
        r = _highs_dual(args[0], kw['A_ub'], kw['b_ub'], kw['A_eq'], kw['b_eq'])
    if r is not None:
        x[plain], x[bj] = -r[0], -r[1]
        x = detmath.lp_round(x)
        return SimpleNamespace(status=0, message='', x=x, fun=math.fsum(c * x), basis=r[2])
    res = linprog(*args, **kw, method='highs-ipm', options={'maxiter': IPM_ITERS}) if _hs is None else None
    if res is None or res.status != 0:
        # ...an interior point that does not end -- one ran 2329 iterations in a minute and on for half an hour,
        # residuals at 1e-15 and never declared optimal -- by the dual simplex: the same LP, one optimum
        # (detmath.lp_tie_break), the same point after lp_round
        res = linprog(*args, **kw, method='highs-ds')
    if res.status == 0:
        x[plain] = -res.ineqlin.marginals
        x[bj] = -res.eqlin.marginals
    x = detmath.lp_round(x)
    return SimpleNamespace(status=res.status, message=res.message, x=x, fun=math.fsum(c * x), basis=None)
