"""_Occ._disk_spans serves spans from a cache keyed by the centre's sub-cell
offset; the cells must be bit-identical to the direct per-column form it
replaced (kept below as the reference), on and off the grid's edges."""
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))

from bga_fanout import underpad  # noqa: E402
from bga_fanout.underpad import _Occ  # noqa: E402


def _reference_disk_spans(occ, x, y, r):
    """The pre-cache _Occ._disk_spans, verbatim."""
    fx = round((x - occ.x0) / occ.res, 9)
    fy = round((y - occ.y0) / occ.res, 9)
    cx, cy = int(fx), int(fy)
    rc = int(r / occ.res) + 2
    thr = (r / occ.res) ** 2
    a0 = cx - rc
    if a0 < 0:
        a0 = 0
    a1 = cx + rc
    if a1 > occ.nx - 1:
        a1 = occ.nx - 1
    blo_lim = cy - rc
    if blo_lim < 0:
        blo_lim = 0
    bhi_lim = cy + rc
    if bhi_lim > occ.ny - 1:
        bhi_lim = occ.ny - 1
    spans = []
    for a in range(a0, a1 + 1):
        adx2 = (a - fx) ** 2
        rem = thr - adx2
        if rem < 0:
            continue
        half = rem ** 0.5
        b0 = int(fy - half) - 1
        b1 = int(fy + half) + 1
        if b0 < blo_lim:
            b0 = blo_lim
        if b1 > bhi_lim:
            b1 = bhi_lim
        while b0 <= b1 and (a - fx) ** 2 + (b0 - fy) ** 2 > thr:
            b0 += 1
        while b1 >= b0 and (a - fx) ** 2 + (b1 - fy) ** 2 > thr:
            b1 -= 1
        if b0 > b1:
            continue
        while b0 - 1 >= blo_lim and \
                (a - fx) ** 2 + (b0 - 1 - fy) ** 2 <= thr:
            b0 -= 1
        while b1 + 1 <= bhi_lim and \
                (a - fx) ** 2 + (b1 + 1 - fy) ** 2 <= thr:
            b1 += 1
        spans.append((a, b0, b1))
    return spans


def _occs():
    return [_Occ((10.0, 20.0, 14.0, 23.0), 0.025, ['F.Cu', 'B.Cu']),
            _Occ((-3.3, -1.7, -0.1, 1.9), 0.05, ['F.Cu']),
            _Occ((101.234567, 55.5, 104.0, 58.25), 0.0125, ['F.Cu'])]


def test_random_centres_match_reference():
    rng = random.Random(1234)
    for occ in _occs():
        w = occ.x1 - occ.x0
        h = occ.y1 - occ.y0
        for _ in range(3000):
            # centres inside, on the edges and off the window
            x = occ.x0 + rng.uniform(-0.3, 1.3) * w
            y = occ.y0 + rng.uniform(-0.3, 1.3) * h
            r = rng.uniform(0.0, 0.6)
            assert occ._disk_spans(x, y, r) == _reference_disk_spans(occ, x, y, r)


def test_lattice_centres_and_integer_radii_match_reference():
    # balls on nodes (whole-cell offsets) and 3-4-5 boundary cells, the
    # cases where one rounding bit decides a cell
    for occ in _occs():
        for i in range(0, occ.nx, 7):
            for j in range(0, occ.ny, 5):
                x = occ.x0 + i * occ.res
                y = occ.y0 + j * occ.res
                for k in (1, 3, 5, 10, 13):
                    r = k * occ.res
                    assert occ._disk_spans(x, y, r) == _reference_disk_spans(occ, x, y, r)
                    r2 = 0.5 * occ.res * k + 0.1234
                    assert occ._disk_spans(x + 0.3 * occ.res, y - 0.7 * occ.res, r2) == \
                        _reference_disk_spans(occ, x + 0.3 * occ.res, y - 0.7 * occ.res, r2)


def test_bga_pitch_field_shares_cache_entries():
    underpad._REL_DISK_SPANS.clear()
    occ = _Occ((0.0, 0.0, 8.0, 8.0), 0.025, ['F.Cu'])
    for i in range(16):
        for j in range(16):
            x, y = 0.25 + 0.5 * i, 0.25 + 0.5 * j
            assert occ._disk_spans(x, y, 0.2) == _reference_disk_spans(occ, x, y, 0.2)
    # every ball on a whole-cell node: one relative span list for the field
    assert len(underpad._REL_DISK_SPANS) == 1


if __name__ == '__main__':
    for _name, _fn in sorted(globals().items()):
        if _name.startswith('test_') and callable(_fn):
            _fn()
            print(f"PASS: {_name}")
