"""ends_nbhd.py -- the own-model LNS's NEIGHBOURHOOD MODELS (ends_lns): built compiled by rust_router's
grid_router.EndsNbhd (pyo3 + numpy) -- Builder(M, fw, gen).build(val, free, xvars, xrows, reduce, full, question) --
and solved by CP-SAT on their bytes: libortools' exported C entry SolveCpModelWithParameters (model bytes and
SatParameters bytes in, CpSolverResponse bytes out; an ortools-internal ABI -- the Python API takes a model only as an
object or as text); params(**kw) the SatParameters' bytes"""
import ctypes
import os
import sys

import numpy as np
from ortools.sat import cp_model_pb2, sat_parameters_pb2

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router')))
import grid_router  # noqa: E402


def _ortools_lib():
    import ortools
    d = os.path.join(os.path.dirname(ortools.__file__), '.libs')
    names = sorted(f for f in os.listdir(d) if f.startswith('libortools') and ('.so' in f or f.endswith('.dylib')))
    if not names:
        raise RuntimeError(f'ends_nbhd: no libortools in {d} -- the own-model LNS needs its C entry')
    return ctypes.CDLL(os.path.join(d, names[0]))


_ort = _ortools_lib()
_ort.SolveCpModelWithParameters.restype = None
_ort.SolveCpModelWithParameters.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_int,
                                            ctypes.POINTER(ctypes.c_void_p), ctypes.POINTER(ctypes.c_int)]
_libc = ctypes.CDLL(None)
_libc.free.argtypes = [ctypes.c_void_p]


def params(**kw):
    return sat_parameters_pb2.SatParameters(**kw).SerializeToString()


def solve(model_bytes, param_bytes):
    """the C entry: the response (a CpSolverResponse message)"""
    res = ctypes.c_void_p()
    n = ctypes.c_int()
    _ort.SolveCpModelWithParameters(model_bytes, len(model_bytes), param_bytes, len(param_bytes),
                                    ctypes.byref(res), ctypes.byref(n))
    try:
        r = cp_model_pb2.CpSolverResponse.FromString(ctypes.string_at(res, n.value))
    finally:
        _libc.free(res)
    return r


class Builder:
    def __init__(self, M, fw, gen):
        fwp = np.zeros(M.nv + 1, dtype=np.int64)
        fwp[1:] = np.cumsum([len(x) for x in fw])
        fwv = np.array([d for x in fw for d in x], dtype=np.int32)
        c = lambda a, dt: np.ascontiguousarray(a, dtype=dt)   # noqa: E731
        self.k = grid_router.EndsNbhd(
            c(M.rp, np.int64), c(M.rv, np.int32), c(M.rc, np.int64), c(M.eo, np.int64), c(M.ev, np.int32),
            c(M.ep, np.uint8), c(M.lb, np.int64), c(M.ub, np.int64), c(gen, np.uint8), c(M.vp, np.int64),
            c(M.vr, np.int32), c(M.evp, np.int64), c(M.er, np.int32), fwp, fwv, c(M.lo, np.int64),
            c(M.hi, np.int64), c(M.obj, np.int64))

    def build(self, val, free, xvars=(), xrows=(), reduce=False, full=False, question=None):
        val = np.ascontiguousarray(val, dtype=np.int64)
        fr = np.ascontiguousarray(np.asarray(sorted(free), dtype=np.int32))
        xv = np.ascontiguousarray(np.asarray(list(xvars), dtype=np.int32))
        xr = np.ascontiguousarray(np.asarray(list(xrows), dtype=np.int32))
        if question is not None:
            qv = np.ascontiguousarray(np.asarray(question[0], dtype=np.int32))
            qc = np.ascontiguousarray(np.asarray(question[1], dtype=np.int64))
            data, vmap, fixed, nrow, nopen = self.k.build(val, fr, xv, xr, False, qv, qc, int(question[2]),
                                                          int(question[3]))
        else:
            data, vmap, fixed, nrow, nopen = self.k.build(val, fr, xv, xr, bool(reduce))
        if full:
            return data, vmap, fixed, len(vmap), nrow, nopen
        return data, vmap, len(vmap), nrow
