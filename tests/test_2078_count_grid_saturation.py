#!/usr/bin/env python3
"""Obstacle-map refcounts saturate at the top of their u16 range.

The counts are u16. A cell, via or via rung stamped 65,536 times must not
wrap to "absent" and read as free:
  1. a via stamped 65,536 times is still blocked;
  2. a cell stamped 65,536 times is still blocked, and its stats count is 1;
  3. a small-via rung stamped 65,536 times is still blocked;
  4. merge_blocked_from of two maps whose counts sum past the range leaves the
     cell and the via blocked, and they stay blocked when one map's stamps are
     removed again (the other map's references are still there);
  5. a saturated count is sticky: the number of references is no longer
     known, so removals leave it blocked;
  6. counts below the top of the range still balance: 65,534 stamps and
     65,534 removals leave the map empty;
  7. via stamps at the opposite corners of the i32 coordinate range are
     stored and read back;
  8. has_saturated_counts reports a saturated cell, via or via rung, survives
     clone_fresh and merge_blocked_from, and is false one stamp below;
  9. incremental_net_map and rebase_no_net_map refuse a base with a saturated
     count (DeltaIneligible, base untouched), so the caller builds in full.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'rust_router'))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))

import grid_router  # noqa: E402

FULL = 65536
I32_MIN = -2147483648
I32_MAX = 2147483647


def _vias(n, gx=0, gy=0):
    a = np.empty((n, 2), dtype=np.int32)
    a[:, 0] = gx
    a[:, 1] = gy
    return a


def _cells(n, gx=3, gy=4, layer=0):
    a = np.empty((n, 3), dtype=np.int32)
    a[:, 0] = gx
    a[:, 1] = gy
    a[:, 2] = layer
    return a


def test_via_stamped_past_range_stays_blocked():
    m = grid_router.GridObstacleMap(1)
    m.add_blocked_vias_batch(_vias(FULL))
    assert m.is_via_blocked(0, 0)
    assert m.get_stats()[1] == 1


def test_cell_stamped_past_range_stays_blocked():
    m = grid_router.GridObstacleMap(1)
    m.add_blocked_cells_batch(_cells(FULL))
    assert m.is_blocked(3, 4, 0)
    assert m.get_stats()[0] == 1


def test_via_rung_stamped_past_range_stays_blocked():
    m = grid_router.GridObstacleMap(1)
    m.add_blocked_vias_small_batch(_vias(FULL, 7, -9))
    assert m.is_via_blocked_rung(7, -9, 1)


def test_merge_past_range_stays_blocked():
    a = grid_router.GridObstacleMap(1)
    b = grid_router.GridObstacleMap(1)
    for m in (a, b):
        m.add_blocked_vias_batch(_vias(40000))
        m.add_blocked_cells_batch(_cells(40000))
    a.merge_blocked_from(b)
    assert a.is_via_blocked(0, 0)
    assert a.is_blocked(3, 4, 0)
    # 80,000 references merged, 40,000 removed: 40,000 remain.
    a.remove_blocked_vias_batch(_vias(40000))
    a.remove_blocked_cells_batch(_cells(40000))
    assert a.is_via_blocked(0, 0)
    assert a.is_blocked(3, 4, 0)
    a.subtract_counts(b)
    assert a.is_via_blocked(0, 0)
    assert a.is_blocked(3, 4, 0)


def test_saturated_count_survives_removals():
    m = grid_router.GridObstacleMap(1)
    m.add_blocked_vias_batch(_vias(FULL))
    m.add_blocked_cells_batch(_cells(FULL))
    m.remove_blocked_vias_batch(_vias(FULL))
    m.remove_blocked_cells_batch(_cells(FULL))
    assert m.is_via_blocked(0, 0)
    assert m.is_blocked(3, 4, 0)
    c = m.clone_fresh()
    assert c.is_via_blocked(0, 0)
    assert c.is_blocked(3, 4, 0)
    assert c.content_digest() == m.content_digest()
    assert c.has_saturated_counts()


def test_counts_below_range_still_balance():
    m = grid_router.GridObstacleMap(1)
    empty = m.content_digest()
    m.add_blocked_vias_batch(_vias(FULL - 2))
    m.add_blocked_cells_batch(_cells(FULL - 2))
    m.remove_blocked_vias_batch(_vias(FULL - 2))
    m.remove_blocked_cells_batch(_cells(FULL - 2))
    assert not m.is_via_blocked(0, 0)
    assert not m.is_blocked(3, 4, 0)
    assert m.get_stats()[:2] == (0, 0)
    assert m.content_digest() == empty


def test_opposite_i32_corners():
    m = grid_router.GridObstacleMap(1)
    m.add_blocked_via(I32_MIN, I32_MIN)
    m.add_blocked_via(I32_MAX, I32_MAX)
    assert m.is_via_blocked(I32_MIN, I32_MIN)
    assert m.is_via_blocked(I32_MAX, I32_MAX)
    assert not m.is_via_blocked(I32_MIN, I32_MAX)
    assert not m.is_via_blocked(I32_MAX, I32_MIN)
    assert m.get_stats()[1] == 2
    m.remove_blocked_vias_batch(_vias(1, I32_MAX, I32_MAX))
    assert not m.is_via_blocked(I32_MAX, I32_MAX)
    assert m.is_via_blocked(I32_MIN, I32_MIN)


def test_has_saturated_counts():
    for stamp in (lambda m, n: m.add_blocked_vias_batch(_vias(n)),
                  lambda m, n: m.add_blocked_cells_batch(_cells(n)),
                  lambda m, n: m.add_blocked_vias_small_batch(_vias(n))):
        m = grid_router.GridObstacleMap(1)
        assert not m.has_saturated_counts()
        stamp(m, FULL - 2)
        assert not m.has_saturated_counts()
        stamp(m, 1)
        assert m.has_saturated_counts()
        assert m.clone_fresh().has_saturated_counts()
    a = grid_router.GridObstacleMap(1)
    b = grid_router.GridObstacleMap(1)
    a.add_blocked_vias_batch(_vias(40000))
    b.add_blocked_vias_batch(_vias(40000))
    assert not a.has_saturated_counts() and not b.has_saturated_counts()
    a.merge_blocked_from(b)
    assert a.has_saturated_counts()


def test_incremental_maps_refuse_a_saturated_base():
    import obstacle_map as om
    base = grid_router.GridObstacleMap(1)
    base.add_blocked_vias_batch(_vias(FULL - 1))
    digest = base.content_digest()
    # The guard comes before any board access: no board is needed to hit it.
    for call in (lambda: om.incremental_net_map(base, None, None, 1),
                 lambda: om.rebase_no_net_map(base, None, None, None)):
        try:
            call()
        except om.DeltaIneligible:
            pass
        else:
            raise AssertionError('a saturated base was accepted')
    assert base.content_digest() == digest


TESTS = [
    test_via_stamped_past_range_stays_blocked,
    test_cell_stamped_past_range_stays_blocked,
    test_via_rung_stamped_past_range_stays_blocked,
    test_merge_past_range_stays_blocked,
    test_saturated_count_survives_removals,
    test_counts_below_range_still_balance,
    test_opposite_i32_corners,
    test_has_saturated_counts,
    test_incremental_maps_refuse_a_saturated_base,
]


if __name__ == '__main__':
    failed = 0
    for t in TESTS:
        try:
            t()
            print(f'ok   {t.__name__}')
        except BaseException as e:  # a Rust panic is not an Exception
            failed += 1
            print(f'FAIL {t.__name__}: {type(e).__name__}: {e}')
    print('PASS' if not failed else f'{failed} FAILED')
    sys.exit(1 if failed else 0)
