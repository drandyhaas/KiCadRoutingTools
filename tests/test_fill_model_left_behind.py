#!/usr/bin/env python3
"""A zone fill model left behind by a board that is gone serves the next
reading of that board, and is the model a fresh build makes.

A route step reads its board many times over: every pass at the end of a run
parses the written file, and a grade of "before" and "after" copper takes a
view of each. Each reading built every plane's fill model from nothing --
every pad, every track and via on the layer stamped again -- though the
copper was the last reading's but for a few tracks. `ZoneFillModel.updated`
makes a model for the board it is handed from one whose static inputs are
that board's; it compared copper by object, so another reading's objects all
read as changed. It now also pairs copper that left with copper of the same
values that came, and `_cached_model` hands a board with no model of a zone
the one a dead board (or the board itself, its cache dropped) left behind.

Checks, on two in-repo boards with pours (a four-layer board with inner
planes, a two-layer one):
  A. the same file read again, the first board gone: the second gets its
     model without a build, and every raster equals a fresh build's
  B. read again with copper added, removed and moved: likewise, stamped only
     where the copper differs
  C. a board still alive keeps its model: a second reading beside it is
     updated from that very model, which stays as it is, and both equal fresh builds,
     the live board's after its own copper has moved too; so do two views of
     one board, and
     once both are gone two more readings each take the model of their own
     copper
  D. a reading whose pads differ (one pad moved) is built, not updated, and
     leaves the model it could not use for a reading that can
  E. a board whose cache was dropped gets its own model back, equal to a
     fresh build, after copper changed in between
  F. copper replaced by equal copper (other objects, the same values) on a
     live board stamps nothing

    python3 tests/test_fill_model_left_behind.py
"""
import contextlib
import copy
import gc
import io
import os
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from run_utils import evidence                          # noqa: E402
from kicad_parser import parse_kicad_pcb, Segment, Via   # noqa: E402
import plane_fill_model as pfm                          # noqa: E402
from pcb_modification import bump_copper_epoch          # noqa: E402
from test_fill_model_update_exact import differences    # noqa: E402

FAILS = []
BOARDS = [('kit-dev-coldfire-xilinx_5213.kicad_pcb', 'In2.Cu'),
          ('flat_hierarchy.kicad_pcb', 'B.Cu')]


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(f"  {'PASS' if cond else 'FAIL'} {name}" + (f'  [{detail}]' if detail and not cond else ''))


class Builds:
    """Counts fresh builds (ZoneFillModel.__init__) and models made anew in part (ZoneFillModel._lay)."""

    def __init__(self):
        self.builds = self.parts = 0

    def __enter__(self):
        self._init = pfm.ZoneFillModel.__init__
        self._lay = pfm.ZoneFillModel._lay

        def init(model, *a, **kw):
            self.builds += 1
            return self._init(model, *a, **kw)

        def lay(model, made, moving, where=None):
            self.parts += where is not None
            return self._lay(model, made, moving, where)
        pfm.ZoneFillModel.__init__ = init
        pfm.ZoneFillModel._lay = lay
        return self

    def __exit__(self, *exc):
        pfm.ZoneFillModel.__init__ = self._init
        pfm.ZoneFillModel._lay = self._lay


def read(path, layer):
    """The board, with the same foreign vias and tracks laid across the pour
    at every reading (the in-repo boards carry none on their plane layers):
    other objects each time, the same values."""
    import math
    import random
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    zone = zone_of(pcb, layer)
    foreign = next(n for n in pcb.nets if n and n != zone.net_id)
    xs = [p[0] for p in zone.polygon]
    ys = [p[1] for p in zone.polygon]
    rng = random.Random(11)

    def pt():
        return (round(rng.uniform(min(xs) + 2, max(xs) - 2), 3),
                round(rng.uniform(min(ys) + 2, max(ys) - 2), 3))
    for _ in range(40):
        x, y = pt()
        pcb.vias.append(Via(x=x, y=y, size=0.6, drill=0.3,
                            layers=['F.Cu', 'B.Cu'], net_id=foreign))
        x, y = pt()
        a, ln = rng.uniform(0, 6.283), rng.uniform(0.3, 6.0)
        pcb.segments.append(Segment(
            start_x=x, start_y=y, end_x=round(x + ln * math.cos(a), 3),
            end_y=round(y + ln * math.sin(a), 3),
            width=rng.choice([0.15, 0.2, 0.5]), layer=layer, net_id=foreign))
    # two alike, so a pairing by value has to count
    pcb.vias.append(copy.copy(pcb.vias[-1]))
    return pcb


def zone_of(pcb, layer):
    return next(z for z in pcb.zones if z.layer == layer and z.net_id and z.polygon)


def fresh_differences(pcb, layer, got):
    """What differs between `got` and a build from nothing for `pcb`."""
    return differences(got, pfm.ZoneFillModel(pcb, zone_of(pcb, layer)))


def run_board(name, layer):
    print(f'{name} {layer}')
    path = evidence(os.path.join(ROOT, 'kicad_files', name))
    pfm._LEFT_BEHIND.clear()

    # A. the same file, read twice; the first reading is gone
    a = read(path, layer)
    with Builds() as b:
        pfm.get_zone_model(a, zone_of(a, layer))
    check('A. the first reading builds its model', b.builds == 1, f'{b.builds}')
    del a
    gc.collect()
    c = read(path, layer)
    with Builds() as b:
        m = pfm.get_zone_model(c, zone_of(c, layer))
    check('A. the second reading gets its model without a build, nothing stamped',
          b.builds == 0 and b.parts == 0, f'{b.builds} builds, {b.parts} made anew in part')
    n_foreign = m._copper.foreign(zone_of(c, layer).net_id, layer)
    check('A. the board carries foreign copper on the pour\'s layer (the pairing '
          'has work to do)', n_foreign > 80, f'{n_foreign}')
    d = fresh_differences(c, layer, m)
    check('A. ...and it equals a fresh build', not d, '; '.join(d))

    # B. read again, with copper that differs
    zone = zone_of(c, layer)
    foreign = next(n for n in c.nets if n and n != zone.net_id)
    xs = [p[0] for p in zone.polygon]
    ys = [p[1] for p in zone.polygon]
    # a spot with fill all round it, so copper laid there cuts fill
    cx, cy = next((x, y)
                  for x in [min(xs) + 3 + 2.5 * i for i in range(int((max(xs) - min(xs) - 6) / 2.5))]
                  for y in [min(ys) + 3 + 2.5 * j for j in range(int((max(ys) - min(ys) - 6) / 2.5))]
                  if all((m.query_component(x + dx, y + dy) or 0) > 0
                         for dx in (-2, 0, 2, 3) for dy in (-3, -2, 0, 1)))
    del c, m
    gc.collect()
    e = read(path, layer)
    on_layer = [s for s in e.segments if s.layer == layer
                and s.net_id != zone_of(e, layer).net_id]
    for s in on_layer[:2]:
        e.segments.remove(s)
    e.vias[-1].x += 0.4            # one of the two alike moves
    e.vias[3].x += 0.4
    e.segments.append(Segment(start_x=cx - 2, start_y=cy, end_x=cx + 2, end_y=cy + 1,
                              width=0.25, layer=layer, net_id=foreign))
    e.vias.append(Via(x=cx + 3, y=cy - 3, size=0.6, drill=0.3,
                      layers=['F.Cu', 'B.Cu'], net_id=foreign))
    with Builds() as b:
        m = pfm.get_zone_model(e, zone_of(e, layer))
    check('B. a reading with other copper is updated, not built, where it differs',
          b.builds == 0 and b.parts > 0, f'{b.builds} builds, {b.parts} made anew in part')
    d = fresh_differences(e, layer, m)
    check('B. ...and it equals a fresh build', not d, '; '.join(d))

    # C. a board still alive keeps its model
    f = read(path, layer)
    with Builds() as b:
        mf = pfm.get_zone_model(f, zone_of(f, layer))
    check('C. a reading beside a live board is lent its model', b.builds == 0 and mf is not m, f'{b.builds}')
    d1, d2 = fresh_differences(f, layer, mf), fresh_differences(e, layer, m)
    check('C. both models equal fresh builds', not d1 and not d2, '; '.join(d1 + d2))
    check('C. the live board\'s model can still be updated', m.can_update(e, zone_of(e, layer)))
    v1 = pfm.CopperView(f, f.segments, f.vias)
    v2 = pfm.CopperView(f, f.segments[:-1], f.vias)
    with Builds() as b:
        m1 = pfm.get_zone_model(v1, zone_of(f, layer))
        m2 = pfm.get_zone_model(v2, zone_of(f, layer))
    d1, d2 = fresh_differences(v1, layer, m1), fresh_differences(v2, layer, m2)
    check('C. two views of one board alive together: each its own model, each '
          'equal to a fresh build', m1 is not m2 and not d1 and not d2,
          '; '.join(d1 + d2))
    # ...and both gone: a reading of each copper finds its own, whichever
    # was left last, and stamps nothing
    seg_last = f.segments[-1]
    del v1, v2, m1, m2
    gc.collect()
    w2 = pfm.CopperView(f, f.segments[:-1], f.vias)
    w1 = pfm.CopperView(f, f.segments, f.vias)
    with Builds() as b:
        n2 = pfm.get_zone_model(w2, zone_of(f, layer))
        n1 = pfm.get_zone_model(w1, zone_of(f, layer))
    d1, d2 = fresh_differences(w1, layer, n1), fresh_differences(w2, layer, n2)
    check('C. two readings after two that are gone: each takes the model of its '
          'own copper, no build, nothing stamped',
          b.builds == 0 and b.parts == 0 and seg_last.layer == layer,
          f'{b.builds} builds, {b.parts} made anew in part')
    check('C. ...and each equals a fresh build', not d1 and not d2, '; '.join(d1 + d2))
    del w1, w2, n1, n2

    # D. a reading whose pads differ is built
    del e, m, f, mf
    gc.collect()
    pfm._LEFT_BEHIND.clear()        # (one model left behind, g's)
    g = read(path, layer)
    pfm.get_zone_model(g, zone_of(g, layer))
    del g
    gc.collect()
    h = read(path, layer)
    pad = next(p for plist in h.pads_by_net.values() for p in plist)
    pad.global_x += 0.5
    with Builds() as b:
        m = pfm.get_zone_model(h, zone_of(h, layer))
    check('D. a reading with a pad moved is built', b.builds == 1, f'{b.builds}')
    d = fresh_differences(h, layer, m)
    check('D. ...and equals a fresh build', not d, '; '.join(d))
    r = read(path, layer)
    with Builds() as b:
        mr = pfm.get_zone_model(r, zone_of(r, layer))
    d = fresh_differences(r, layer, mr)
    check('D. the model it could not use was left for a reading that can',
          b.builds == 0 and not d, f'{b.builds} builds; ' + '; '.join(d))
    del r, mr

    # E. a cache dropped on a live board
    h.segments.append(Segment(start_x=cx - 1, start_y=cy - 2, end_x=cx + 1, end_y=cy - 2,
                              width=0.2, layer=layer, net_id=foreign))
    bump_copper_epoch(h)
    delattr(h, pfm._CACHE_ATTR)
    with Builds() as b:
        m = pfm.get_zone_model(h, zone_of(h, layer))
    check('E. a board whose cache was dropped gets its own model back, updated',
          b.builds == 0 and b.parts > 0, f'{b.builds} builds, {b.parts} made anew in part')
    d = fresh_differences(h, layer, m)
    check('E. ...and it equals a fresh build', not d, '; '.join(d))

    # F. copper replaced by equal copper, on a live board
    swapped = [copy.copy(s) for s in h.segments]
    h.segments[:] = swapped
    h.vias[:] = [copy.copy(v) for v in h.vias]
    bump_copper_epoch(h)
    with Builds() as b:
        m = pfm.get_zone_model(h, zone_of(h, layer))
    check('F. copper replaced by copper of the same values stamps nothing',
          b.builds == 0 and b.parts == 0, f'{b.builds} builds, {b.parts} made anew in part')
    d = fresh_differences(h, layer, m)
    check('F. ...and the model equals a fresh build', not d, '; '.join(d))


def main():
    for name, layer in BOARDS:
        run_board(name, layer)
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}): ' + '; '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
