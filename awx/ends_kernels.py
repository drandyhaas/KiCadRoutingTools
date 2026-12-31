"""ends_kernels.py -- the innermost loops of the search for the ends, compiled: `settle_rows` (one_search.Side._relax) and `walk_pairs`
(one_pairs.Walk.walked) of the installed router (rust_router/src/ends_kernels.rs), or None where it was built before them: numpy then, the same
answers to the last bit, slower. SAYS is what a run says of it, once."""
import os
import sys

import numpy as np

sys.path += [os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', d) for d in ('rust_router', 'py_router')]
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
try:
    from grid_router import settle_rows, walk_pairs
    SAYS = 'the ends are searched compiled'
except ImportError:
    settle_rows = walk_pairs = None
    SAYS = 'the ends are searched by numpy: the installed router has not their loops compiled (python3 build_router.py)'


class SomeRows(dict):
    """A TABLE [row, c] OF WHICH A FEW ROWS ARE READ: {row: [c]}, the others not there. A question for a way that keeps to one row reads that one and the pads' (0): with all of them made and
    filled for each, a pair on a board of twenty layers wrote ten times what it read"""

    def __getitem__(self, at):
        return dict.__getitem__(self, at[0])[at[1]] if isinstance(at, tuple) else dict.__getitem__(self, at)


def rows_of(A, rows, shape):
    """[one of `rows`, i, j] of a table [row, c], whole or SomeRows, each row of `shape`: no copy of a single one"""
    if len(rows) == 1:
        return A[rows[0]].reshape(1, *shape) if isinstance(A, SomeRows) else A.reshape(-1, *shape)[rows[0]:rows[0] + 1]
    return np.stack([A[r].reshape(shape) for r in rows]) if isinstance(A, SomeRows) else A.reshape(-1, *shape)[rows]
