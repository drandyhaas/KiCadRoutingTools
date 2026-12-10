#!/usr/bin/env python3
"""The under-pad grid's shared span memo (_SPAN_MEMOS) changes no cell.

Every _Occ on one lattice (origin, extent, res, size, CELL_EPS) shares the
column spans of its capsules, rings and polygon keep-outs, so the shrink
rescue's per-ball rebuild reuses the previous grid's work. Pinned here:

  1. Through the memo, a second grid on the same lattice comes out byte for
     byte equal to a grid built with the memo emptied before every stamp
     (block_segment, block_poly per layer and on all layers, block_off_board,
     ring_keep_spans, mark_soft_layer), on random shapes.
  2. Memoised spans equal the raw computations.
  3. ring_keep_spans copies the shared ring spans: extending its result
     leaves the memo entry as it was.
  4. A different lattice or CELL_EPS gets its own memo.
  5. mark_soft_layer marks the cells and owners of the per-cell _disk loop,
     in the same dict order.
"""
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import bga_fanout.underpad as up  # noqa: E402
from bga_fanout.underpad import _Occ  # noqa: E402

BOUNDS = (10.0, 20.0, 14.0, 23.5)
RES = 0.8 / 32
LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']


def _pt(rng):
    x0, y0, x1, y1 = BOUNDS
    return (round(rng.uniform(x0 - 0.3, x1 + 0.3), 4),
            round(rng.uniform(y0 - 0.3, y1 + 0.3), 4))


def _ring(rng):
    cx, cy = _pt(rng)
    w, h = rng.uniform(0.1, 0.8), rng.uniform(0.1, 0.8)
    return [(cx - w, cy - h), (cx + w, cy - h), (cx + w * 0.4, cy + h),
            (cx - w, cy + h * 0.6)]


def _shapes(seed):
    rng = random.Random(seed)
    segs = [(rng.randrange(3), _pt(rng), _pt(rng), rng.uniform(0.05, 0.3))
            for _ in range(60)]
    polys = [([_ring(rng) for _ in range(rng.randint(1, 2))],
              rng.uniform(0.0, 0.2), rng.choice([None, 0, 2]))
             for _ in range(12)]
    rings = [_ring(rng) for _ in range(4)]
    soft = [(rng.randrange(3), *_pt(rng), rng.uniform(0.05, 0.4),
             rng.randrange(4)) for _ in range(30)]
    return segs, polys, rings, soft


def _build(shapes, clear_each):
    segs, polys, rings, soft = shapes
    occ = _Occ(BOUNDS, RES, LAYERS)

    def fresh():
        if clear_each:
            up._SPAN_MEMOS.clear()

    for li, p, q, r in segs:
        fresh()
        occ.block_segment(li, p, q, r)
    for ps, r, li in polys:
        fresh()
        occ.block_poly(ps, r, li)
    fresh()
    occ.block_off_board(rings[:1])
    for ring in rings:
        fresh()
        occ.block_all_spans(occ.ring_keep_spans(ring, 0.1), edge=True)
    for li, x, y, r, net in soft:
        fresh()
        occ.mark_soft_layer(li, x, y, r, net)
    return occ


def _state(occ):
    return ([bytes(g) for g in occ.grid], bytes(occ.edge or b''),
            [bytes(g) for g in occ.soft], list(occ.soft_owner.items()))


def test_memo_grids_equal_fresh_grids():
    for seed in range(3):
        shapes = _shapes(seed)
        ref = _state(_build(shapes, clear_each=True))
        up._SPAN_MEMOS.clear()
        first = _state(_build(shapes, clear_each=False))
        second = _state(_build(shapes, clear_each=False))   # all hits
        assert first == ref
        assert second == ref
        assert any(any(g) for g in ref[0])


def test_memo_spans_equal_raw():
    up._SPAN_MEMOS.clear()
    segs, polys, rings, _ = _shapes(7)
    occ = _Occ(BOUNDS, RES, LAYERS)
    for _, p, q, r in segs:
        assert occ._capsule_spans(p, q, r) == occ._capsule_spans_raw(p, q, r)
        assert occ._capsule_spans(p, q, r) == occ._capsule_spans_raw(p, q, r)
    for ring in rings:
        assert occ.ring_spans(ring) == occ._ring_spans_raw(ring)


def test_ring_keep_spans_leaves_memo_intact():
    up._SPAN_MEMOS.clear()
    ring = _shapes(3)[2][0]
    occ = _Occ(BOUNDS, RES, LAYERS)
    inside = list(occ.ring_spans(ring))
    keep = occ.ring_keep_spans(ring, 0.2)
    assert len(keep) > len(inside)
    assert occ.ring_spans(ring) == inside
    assert occ.ring_keep_spans(ring, 0.2) == keep


def test_lattice_and_cell_eps_key_the_memo():
    up._SPAN_MEMOS.clear()
    a = _Occ(BOUNDS, RES, LAYERS)
    b = _Occ(BOUNDS, RES, LAYERS)
    c = _Occ((10.0, 20.0, 14.0, 23.6), RES, LAYERS)
    assert a.span_memo() is b.span_memo()
    assert c.span_memo() is not a.span_memo()
    b.CELL_EPS = _Occ.JOINT_CELL_EPS
    assert b.span_memo() is not a.span_memo()


def test_mark_soft_layer_matches_per_cell_loop():
    _, _, _, soft = _shapes(5)
    occ = _Occ(BOUNDS, RES, LAYERS)
    g = [bytearray(occ.nx * occ.ny) for _ in LAYERS]
    owner = {}
    for li, x, y, r, net in soft:
        occ.mark_soft_layer(li, x, y, r, net)
        for a, b in occ._disk(x, y, r):
            idx = a * occ.ny + b
            g[li][idx] = 1
            o = owner.get((li, idx))
            if o is None:
                owner[(li, idx)] = net
            elif o != net:
                owner[(li, idx)] = -1
    assert [bytes(x) for x in occ.soft] == [bytes(x) for x in g]
    assert list(occ.soft_owner.items()) == list(owner.items())


def test_memo_is_bounded():
    up._SPAN_MEMOS.clear()
    for k in range(up._SPAN_LATTICES + 3):
        _Occ((10.0, 20.0, 14.0 + k * RES, 23.5), RES, LAYERS).span_memo()
    assert len(up._SPAN_MEMOS) == up._SPAN_LATTICES


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok', name)
