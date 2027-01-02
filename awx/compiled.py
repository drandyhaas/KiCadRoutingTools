"""compiled.py -- what the bus step asks of the compiled router (rust_router/src/standing.rs, lane_ways.rs, ends_tables.rs, pair_walk.rs, ends_choice.rs, way_book.rs, way_out.rs,
ends_kernels.rs): found and loaded in one place; where the installed one was built before them, what to do is said."""
import os
import sys

sys.path += [os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', d) for d in ('rust_router', 'py_router')]
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads
try:
    from grid_router import BareRow, EndsChoice, Footing, LaneGround, LanePassages, LaneTree, PairWalk, SideCounts, Standing, WayBook, WayOut, cast, distinct, gone_over, lanes_crossed, lines_across, owed_by_length, settle_rows, stood_on, ways_cost  # noqa: E402,F401
except ImportError as exc:
    raise SystemExit(f'the bus step: the installed router lacks a part of it ({exc}) -- rebuild it: python3 build_router.py')
