"""lp_memo -- an LP the whole route solves again on the very same data in this process, answered from its first solve.

The geometry (whole_geo), the embedding (whole_embed) and the polish (whole_polish) each solve LPs, and a bus's loop
asks the same LP again and again: the geometry's first pass of a round's plan is the first pass of the coupled plan's
geometry laid out before the loop (joint_sync's g1), a repair that gave the plan back asks the round before's every LP,
and the stage memo (stage_memo) does not answer such a stage where anything else it read differs -- a bench's other
buses' lanes the first pass does not read. A memory bus's loop asked its first-pass LP four times (5 s each), and a
44-lane bus's 37 s LP twice.

Same LP, judged by the very arrays the solver is handed -- every value bit for bit, in their dtype, shape and sparse
format, the method and its options, a warm basis -- so the answer is the one the solver gives them: HiGHS on the same
input is deterministic. Kept in this process only (the whole route's stages run in it: whole_route INPROC), the last
MAX answers of EACH KIND (FEW of the geometry's, which are megabytes each), each handed back as a copy: in one queue the forty small LPs that a round's embedding asks drove
out the geometry's, and a 69-lane bus's loop solved its first pass of 100 s again."""
import collections
import copy
import hashlib

import numpy as np

MAX = 64
FEW = {'lp_lazy': 16, 'highs_dual': 16}
_MEMO = collections.defaultdict(collections.OrderedDict)
STATS = {'hits': 0, 'misses': 0}


def _plain(q):
    """a number, a string or None -- or a short tuple of them: what repr writes exactly"""
    if q is None or isinstance(q, (bool, int, float, str, np.integer, np.floating)):
        return True
    return isinstance(q, tuple) and len(q) <= 4 and all(
        x is None or isinstance(x, (bool, int, float, str, np.integer, np.floating)) for x in q)


def _feed(h, p):
    """the hash `h` fed a value: an array by its dtype, shape and bytes, a sparse matrix by its format and arrays,
    a sequence item by item, anything else by its repr"""
    if p is None:
        h.update(b'\x00N')
    elif isinstance(p, np.ndarray):
        a = np.ascontiguousarray(p)
        h.update(b'\x00A' + str(a.dtype).encode() + repr(a.shape).encode())
        h.update(a.tobytes())
    elif hasattr(p, 'format') and hasattr(p, 'shape') and hasattr(p, 'nnz'):
        h.update(b'\x00S' + p.format.encode() + repr(p.shape).encode())
        if p.format == 'coo':
            parts = (p.row, p.col, p.data)
        elif p.format in ('csr', 'csc'):
            parts = (p.indptr, p.indices, p.data, bool(p.has_sorted_indices))
        else:
            parts = (p.toarray(),)
        for q in parts:
            _feed(h, q)
    elif isinstance(p, (list, tuple)):
        if not all(_plain(q) for q in p):
            h.update(b'\x00L' + str(len(p)).encode())
            for q in p:
                _feed(h, q)
        else:
            h.update(b'\x00R' + repr(p).encode())       # (numbers and None: repr is exact)
    elif isinstance(p, dict):
        h.update(b'\x00D')
        for k in sorted(p):
            _feed(h, k)
            _feed(h, p[k])
    else:
        h.update(b'\x00V' + repr(p).encode())


def key(*parts):
    h = hashlib.sha256()
    for p in parts:
        _feed(h, p)
    return h.digest()


def held(k, kind=None):
    """whether an answer of key `k`, of that kind, is kept"""
    return k in _MEMO[kind]


def solved(k, solve, kind=None):
    """solve() -- or, where an LP of key `k` was solved before in this process, its answer again (a copy)"""
    memo = _MEMO[kind]
    if k in memo:
        memo.move_to_end(k)
        STATS['hits'] += 1
        return copy.deepcopy(memo[k])
    STATS['misses'] += 1
    out = solve()
    memo[k] = copy.deepcopy(out)
    while len(memo) > FEW.get(kind, MAX):
        memo.popitem(last=False)
    return out


def linprog(c, **kw):
    """scipy.optimize.linprog(c, **kw), answered from an earlier solve of the same arguments"""
    from scipy.optimize import linprog as _lp
    return solved(key('linprog', c, kw), lambda: _lp(c, **kw))
