"""Whether two groups of cells of an obstacle map have a way between them at all.

A search that finds nothing goes through all the ground it can reach before it
says so, a cell at a time: of the steps the single-track search took on 47
boards 87 in 100 were spent that way. `grid_router.ground_between` tells the
same from the map in one go: its free cells as runs, runs that touch or that a
via may join as one piece of ground.
"""
import math


def between(obstacles, sources, targets, layer_costs, track_margin=0.0, via_rung=0):
    """(whether a search between the two groups of cells (gx, gy, layer) would find a way, with no end to its steps; how many cells of ground the
    first can come to; the second): the moves of GridRouter's own search, off the layers whose cost is negative"""
    try:
        import rust_alloc  # noqa: F401  # issue #419: before grid_router loads
        from grid_router import ground_between
    except ImportError as e:
        raise ImportError('the compiled router in rust_router/ is older than this checkout: run python3 build_router.py') from e
    said = ground_between(obstacles, sources, targets, [c < 0 for c in layer_costs], track_margin, via_rung)
    return said or (True, math.inf, math.inf)               # (a map that cannot tell: the search will)
