"""ghit.py -- joint_escape._hit COMPILED, for the group's arrays: can two options' copper not both be laid, each item at
its own size. The test is the Python's, arithmetic and all (CPython's own hypot where the Python takes math.hypot, the C
library's where it takes np.hypot), so every answer is the Python's: a model built with it is the model built without.

A store per array (`Hits`, kept in the array's drop_hits cache) holds each piece once -- an option's copper, as
joint_escape.Piece -- and answers many pairs in one call. The store is grid_router's PrepHits (rust_router/src/
prep_geom.rs): the project's own compiled module, as ends_kernel's EndsKernel is."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router')))
try:
    from grid_router import PrepHits as _PrepHits
except ImportError as exc:
    raise SystemExit(f'ghit: grid_router has no PrepHits ({exc}) -- rebuild it: python3 build_router.py')


class Hits:
    """one array's pieces, at its sizes `sz` (joint_escape._sizes')"""

    def __init__(self, sz):
        import joint_escape as je
        self.K = _PrepHits(float(sz['tw']), float(sz['cl']), float(sz['h2h']), float(sz['d_seg']), float(sz['r_home']),
                           0)
        self.layer = {je.RUN: 0}        # (a layer's code; a run on no one layer yet is 0)
        self.ids = {}                   # id(piece) -> (the piece, its id in the store)

    def code(self, L):
        c = self.layer.get(L)
        if c is None:
            c = self.layer[L] = len(self.layer)
        return c

    def pid(self, pc):
        g = self.ids.get(id(pc))
        if g is not None and g[0] is pc:
            return g[1]
        legs = np.array([[a[0], a[1], b[0], b[1]] for a, b, _L in pc.legs], dtype=np.float64).reshape(-1, 4)
        lay = np.array([self.code(L) for _a, _b, L in pc.legs], dtype=np.int32)
        vias = np.array([[c[0], c[1], r, dr] for c, r, dr in pc.vias], dtype=np.float64).reshape(-1, 4)
        balls = np.array([[o[0], o[1]] for o in pc.balls], dtype=np.float64).reshape(-1, 2)
        i = self.K.add(legs, lay, vias, balls)
        self.ids[id(pc)] = (pc, i)
        return i

    def hits(self, pairs):
        """[(P, Q, same, layer Q's runs are read on or None)] -> [bool]: joint_escape._hit(P, Q, same, sz) each"""
        n = len(pairs)
        if not n:
            return []
        ps = np.fromiter((self.pid(p) for p, _q, _s, _l in pairs), dtype=np.int32, count=n)
        qs = np.fromiter((self.pid(q) for _p, q, _s, _l in pairs), dtype=np.int32, count=n)
        sm = np.fromiter((1 if s else 0 for _p, _q, s, _l in pairs), dtype=np.uint8, count=n)
        ra = np.fromiter((-1 if L is None else self.code(L) for _p, _q, _s, L in pairs), dtype=np.int32, count=n)
        return [bool(v) for v in self.K.hits(ps, qs, sm, ra)]
