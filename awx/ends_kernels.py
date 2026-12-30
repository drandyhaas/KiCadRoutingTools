"""ends_kernels.py -- the innermost loops of the search for the ends, compiled: `settle_rows` (one_search.Side._relax) and `walk_pairs`
(one_pairs.Walk.walked) of the installed router (rust_router/src/ends_kernels.rs), or None where it was built before them: numpy then, the same
answers to the last bit, slower. SAYS is what a run says of it, once."""
import os
import sys

sys.path += [os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', d) for d in ('rust_router', 'py_router')]
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
try:
    from grid_router import settle_rows, walk_pairs
    SAYS = 'the ends are searched compiled'
except ImportError:
    settle_rows = walk_pairs = None
    SAYS = 'the ends are searched by numpy: the installed router has not their loops compiled (python3 build_router.py)'
