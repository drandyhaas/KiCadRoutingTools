#!/usr/bin/env python3
"""A zone fill model stamps its foreign vias and tracks in batches, and is
the model the one-by-one stamping makes, array for array.

`ZoneFillModel` knocks every foreign via and track out of its rasters, each
a capsule kept its clearance away. It used to measure each knock-out's
distances in a small numpy round of its own; on a board of 10^5 tracks and
vias that round was most of a build, and a build is paid every time a board
is read and a pour graded. Knock-outs whose windows have one shape are now
measured together (`_seg_d2_many`) and each window is ANDed in after: an AND
does not care what order the stamps land in, and the distances are the same
arithmetic element for element.

Fewer knock-outs than `_CARVE_BATCH_MIN` are carved one by one (`_carve`, as
they always were); set past any board's count, every build takes that path,
which is the reference here. On two in-repo boards with a few hundred
random tracks and vias added (so the groups are large), for the default
model, a conservative one (no core: `free` only), and a core sampled at the
fill grid's own resolution (`_CORE_SUB` 1, where one distance array stamps
both masks), this test requires equal:
  A. labels and component count, and every raster the updater keeps
     (dilated core, free mask, clip mask, pre-inflate labels, first cells)
  B. the knock-outs recorded for the pinch bridge and the updater, in order
     (the updater's static ops, and what each copper item was stamped at)
  C. a conservative model's labels
and that the batched path ran (D).

    python3 tests/test_fill_model_batched_carve.py
"""
import math
import os
import random
import sys

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from run_utils import evidence                          # noqa: E402
from kicad_parser import parse_kicad_pcb, Segment, Via   # noqa: E402
import plane_fill_model as pfm                          # noqa: E402

FAILS = []
BOARDS = [('kit-dev-coldfire-xilinx_5213.kicad_pcb', 'In2.Cu'),
          ('flat_hierarchy.kicad_pcb', 'B.Cu')]
ARRAYS = ('links', 'free', 'c', 'first', 'clip')


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name
          + (f'  {detail}' if detail else ''))


def stamped(m):
    """The values of the vias and tracks the model is held to, by layer."""
    return {p: [k for _it, k in its] for p, its in m._copper._parts.items()}


def differences(m, ref):
    out = []
    if m.ok != ref.ok:
        return ['ok %s vs %s' % (m.ok, ref.ok)]
    if getattr(m, '_n', None) != getattr(ref, '_n', None):
        out.append('n')
    if not np.array_equal(m.labels, ref.labels):
        out.append('labels (%d cells)' % int((m.labels != ref.labels).sum()))
    if m._test_carves != ref._test_carves:
        out.append('recorded knock-outs')
    a, b = getattr(m, '_inc', None), getattr(ref, '_inc', None)
    if (a is None) != (b is None):
        out.append('update state')
    if a is None or b is None:
        return out
    for k in ARRAYS:
        x, y = getattr(a, k), getattr(b, k)
        x, y = getattr(x, 'p', x), getattr(y, 'p', y)
        if x.dtype != y.dtype or x.shape != y.shape or not np.array_equal(x, y):
            out.append(k)
    if a.static_ops != b.static_ops:
        out.append('static ops')
    if stamped(m) != stamped(ref):
        out.append('stamped values')
    return out


def build(pcb, zone, batch_min, **kw):
    """The model, with the knock-outs it handed the pinch bridge (all it
    recorded, in order) as `_test_carves`."""
    keep, bridge = pfm._CARVE_BATCH_MIN, pfm._bridge_round_pinches
    seen = []

    def spy(links, carves, *a, **k):
        seen.append(list(carves))
        return bridge(links, carves, *a, **k)
    pfm._CARVE_BATCH_MIN = batch_min
    pfm._bridge_round_pinches = spy
    try:
        m = pfm.ZoneFillModel(pcb, zone, **kw)
    finally:
        pfm._CARVE_BATCH_MIN = keep
        pfm._bridge_round_pinches = bridge
    m._test_carves = seen
    return m


def run_board(name, layer, batched):
    print(f'{name} {layer}')
    pcb = parse_kicad_pcb(evidence(os.path.join(ROOT, 'kicad_files', name)))
    zone = next(z for z in pcb.zones
                if z.layer == layer and z.net_id and z.polygon)
    foreign = [n for n in pcb.nets if n and n != zone.net_id][:6]
    xs = [p[0] for p in zone.polygon]
    ys = [p[1] for p in zone.polygon]
    bx0, bx1, by0, by1 = min(xs), max(xs), min(ys), max(ys)
    rng = random.Random(11)
    for _ in range(300):
        x = round(rng.uniform(bx0, bx1), 3)
        y = round(rng.uniform(by0, by1), 3)
        if rng.random() < 0.35:
            pcb.vias.append(Via(x=x, y=y, size=rng.choice([0.5, 0.6]),
                                drill=0.25, layers=['F.Cu', 'B.Cu'],
                                net_id=rng.choice(foreign)))
            continue
        a = rng.choice([0.0, math.pi / 2, math.pi / 4, rng.uniform(0, 6.283)])
        ln = rng.choice([0.0, 0.5, 1.0, rng.uniform(0.2, 5.0)])
        pcb.segments.append(Segment(
            start_x=x, start_y=y, end_x=round(x + ln * math.cos(a), 3),
            end_y=round(y + ln * math.sin(a), 3),
            width=rng.choice([0.15, 0.2, 0.5]), layer=layer,
            net_id=rng.choice(foreign)))
    for label, kw in (('default', {}), ('conservative', {'conservative': True})):
        ref = build(pcb, zone, 10 ** 9, **kw)
        for bmin in (1, pfm._CARVE_BATCH_MIN):
            got = build(pcb, zone, bmin, **kw)
            d = differences(got, ref)
            check(f"{label} model, batched from {bmin} knock-outs, equals the "
                  f'one-by-one stamping', ref.ok and not d, ', '.join(d))
    keep = pfm._CORE_SUB
    pfm._CORE_SUB = 1
    try:
        ref = build(pcb, zone, 10 ** 9)
        got = build(pcb, zone, 1)
        d = differences(got, ref)
        check('core at the fill grid (one array stamps both masks)',
              ref.ok and not d, ', '.join(d))
    finally:
        pfm._CORE_SUB = keep


def main():
    batched = []
    real = pfm._seg_d2_many

    def spy(*a, **k):
        batched.append(np.ndim(a[0]))
        return real(*a, **k)
    pfm._seg_d2_many = spy
    try:
        for name, layer in BOARDS:
            run_board(name, layer, batched)
    finally:
        pfm._seg_d2_many = real
    check('D. the batched path ran', any(n == 3 for n in batched),
          f'{sum(1 for n in batched if n == 3)} batch(es)')
    if FAILS:
        print(f'FAILED: {FAILS}')
        sys.exit(1)
    print('test_fill_model_batched_carve: OK')


if __name__ == '__main__':
    main()
