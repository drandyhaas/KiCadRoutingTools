#!/usr/bin/env python3
"""A zone fill model brought up to later copper is the model a fresh build
makes, run for run.

A route step asks a plane net's fill model again and again while it lays and
rips copper for the other nets, and a model whose foreign copper has moved on
used to be built again from nothing: every pad, every track and via on the
layer stamped again, for the sake of the few that changed.

`ZoneFillModel.updated` makes the new model from the old one: the rasters
are made again only in the boxes the changed vias and tracks reach, and the
labels are found over the whole of them.
The claim is exactness, so this test holds it to a fresh build after every
step of a sequence of added, removed and moved copper:

  A. every raster a reader or a later update reads (`labels`, the component
     count, the grown core, the free cells, the clip) equals the fresh
     build's
  B. a step that changes one via or track makes a small part anew
  C. the model a reader held before the change keeps the labels it had (one
     no change reaches is lent on as it is)
  D. the shared cache (get_zone_model) hands out the updated model, and it
     too equals a fresh build
  E. a pinch between two round knock-outs that KiCad's fill keeps open is
     joined, and unjoined when a third comes between them, as in a fresh
     build; and so is the neck the end of a thin track leaves open when a
     via lands a nanometre off that end
  H. a neck narrower than min_thickness between a track and a via, on the
     border of the part made anew. Then a fixed-seed run of adds, rips and moves in
     place crowded round three spots
  I. a pad moved between two updates (nothing the updater stamps again)
     ends in a model that equals a fresh build: the model is built anew
  J. the largest component, kept per model once counted, is counted on
     each updated model's own labels and never carried from the model it
     was made from
  K. a small pour on the same board: copper laid, moved and ripped out of its
     reach leaves it the very labels it had, copper within its reach does not,
     and each time it equals a fresh build

    python3 tests/test_fill_model_update_exact.py
"""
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
from pcb_modification import bump_copper_epoch          # noqa: E402

FAILS = []
# (board, zone layer, minimum width; None = the zone's own, 0.3 mm on both): a
# four-layer board with inner planes among through-hole parts, and a two-layer
# board with one pour; that one at the 0.1 mm of our own pours too, whose pieces
# too small to pour are not looked for
BOARDS = [('kit-dev-coldfire-xilinx_5213.kicad_pcb', 'In2.Cu', None),
          ('flat_hierarchy.kicad_pcb', 'B.Cu', None),
          ('flat_hierarchy.kicad_pcb', 'B.Cu', 0.1)]
RASTERS = ('links', 'free', 'clip')


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name
          + (f'  {detail}' if detail else ''))


def stamped(m):
    """The values of the vias and tracks the model is held to, by layer."""
    return {p: [k for _it, k in its] for p, its in m._copper._parts.items()}


def differences(m, fresh):
    """The names of what differs between an updated model and a fresh one."""
    out = []
    if m._n != fresh._n:
        out.append('n %d vs %d' % (m._n, fresh._n))
    if not m.labels.same(fresh.labels):
        out.append('labels (%d cells)'
                   % int((m.labels.all() != fresh.labels.all()).sum()))
    a, b = m._made, fresh._made
    if a is None or b is None:
        out.append('nothing to bring it up from')
        return out
    for k in RASTERS:
        x, y = getattr(a, k), getattr(b, k)
        if x.shape != y.shape:
            out.append('%s (%s vs %s)' % (k, x.shape, y.shape))
        elif not x.same(y):
            out.append('%s (%d cells)' % (k, int((x.all() != y.all()).sum())))
    if stamped(m) != stamped(fresh):
        out.append('stamped values')
    return out


class Made:
    """The shares of the raster the models made meanwhile were made anew in, 1.0 a whole one (ZoneFillModel._lay)."""

    def __enter__(self):
        self.shares, self._orig = [], pfm.ZoneFillModel._lay

        def lay(model, made, moving, where=None):
            self.shares.append(1.0 if where is None else int(where.sizes(1)[1]) / (model.nx * model.ny))
            return self._orig(model, made, moving, where)
        pfm.ZoneFillModel._lay = lay
        return self

    def __exit__(self, *exc):
        pfm.ZoneFillModel._lay = self._orig


def run_board(name, layer, width=None):
    print(f'{name} {layer}' + (f', {width} mm' if width else ''))
    path = evidence(os.path.join(ROOT, 'kicad_files', name))
    pcb = parse_kicad_pcb(path)
    zone = next(z for z in pcb.zones
                if z.layer == layer and z.net_id and z.polygon)
    if width:
        zone.min_thickness = width
    foreign = next(n for n in pcb.nets if n and n != zone.net_id)
    xs = [p[0] for p in zone.polygon]
    ys = [p[1] for p in zone.polygon]
    bx0, bx1, by0, by1 = min(xs), max(xs), min(ys), max(ys)
    rng = random.Random(7)

    def pt():
        return (round(rng.uniform(bx0 + 2, bx1 - 2), 3),
                round(rng.uniform(by0 + 2, by1 - 2), 3))

    def via(x, y, size=0.6, drill=0.3):
        return Via(x=x, y=y, size=size, drill=drill,
                   layers=['F.Cu', 'B.Cu'], net_id=foreign)

    def seg(x1, y1, x2, y2, w=0.2):
        return Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2, width=w,
                       layer=layer, net_id=foreign)

    def short_track():
        x, y = pt()
        a = rng.uniform(0, 6.283)
        ln = rng.uniform(0.3, 6.0)
        import math
        return seg(x, y, round(x + ln * math.cos(a), 3),
                   round(y + ln * math.sin(a), 3),
                   rng.choice([0.15, 0.2, 0.5]))

    model = pfm.ZoneFillModel(pcb, zone)
    check('the model can be updated', model.can_update(pcb, zone))
    if not model.can_update(pcb, zone):
        return
    shares = {}

    def step(label, fn):
        """Change the copper with fn(), update, compare with a fresh build."""
        nonlocal model
        fn()
        bump_copper_epoch(pcb)
        held = model
        held_labels = model.labels.all()
        held.largest_component()        # (J: the held model's count is kept)
        with Made() as c:
            new = model.updated(pcb, zone)
        if new is None:
            check(f'{label}: updated in place of a rebuild', False)
            model = pfm.ZoneFillModel(pcb, zone)
            return
        shares[label] = sum(c.shares)
        fresh = pfm.ZoneFillModel(pcb, zone)
        d = differences(new, fresh)
        check(f'A. {label}: equals a fresh build', not d, '; '.join(d))
        check(f'C. {label}: the held model keeps its labels',
              np.array_equal(held.labels.all(), held_labels))
        counts = np.bincount(new.labels.all().ravel())
        counts[0] = 0
        big = new.largest_component()
        check(f'J. {label}: the largest component is counted on the new '
              f'model\'s own labels',
              big == int(counts.argmax()) == fresh.largest_component()
              and new.largest_component() == big)
        model = new

    # K. a small pour: what lies out of its reach is none of its business
    import copy
    cx, cy = round(bx0 + 0.3 * (bx1 - bx0), 3), round(by0 + 0.3 * (by1 - by0), 3)
    small = copy.copy(zone)
    small.polygon = [(cx - 4, cy - 4), (cx + 4, cy - 4), (cx + 4, cy + 4), (cx - 4, cy + 4)]
    small.holes = []
    sm = pfm.ZoneFillModel(pcb, small)
    far = [via(round(bx1 - 3.0, 3), round(by1 - 3.0, 3)), seg(bx1 - 9.0, by1 - 4.0, bx1 - 4.0, by1 - 4.0)]
    near = [via(round(cx + 4.3, 3), cy), seg(cx - 6.0, cy + 1.0, cx + 1.0, cy + 1.0)]

    def shifted():
        far[1].end_x -= 0.4
        far[0].x -= 0.3
    for label, fn, same in (
            ('copper far off laid', lambda: (pcb.vias.append(far[0]), pcb.segments.append(far[1])), True),
            ('...moved in place', shifted, True),
            ('a via beside it', lambda: pcb.vias.append(near[0]), False),
            ('a track into it', lambda: pcb.segments.append(near[1]), False),
            ('the copper far off ripped', lambda: (pcb.vias.remove(far[0]), pcb.segments.remove(far[1])), True),
            ('the copper beside it ripped', lambda: (pcb.vias.remove(near[0]), pcb.segments.remove(near[1])), False)):
        fn()
        bump_copper_epoch(pcb)
        new = sm.updated(pcb, small) or pfm.ZoneFillModel(pcb, small)
        d = differences(new, pfm.ZoneFillModel(pcb, small))
        check(f'K. {label}: ' + ('the same labels' if same else 'other labels') + ', equal to a fresh build',
              (new.labels is sm.labels) == same and not d, '; '.join(d))
        sm = new

    vias = [via(*pt()) for _ in range(30)]
    tracks = [short_track() for _ in range(30)]
    step('30 vias added', lambda: pcb.vias.extend(vias))
    step('30 tracks added', lambda: pcb.segments.extend(tracks))
    # one via and one track at a time, as a route commit lays them
    for k in range(6):
        v, t = via(*pt()), short_track()
        vias.append(v)
        tracks.append(t)
        step(f'via {k} added', lambda: pcb.vias.append(v))
        step(f'track {k} added', lambda: pcb.segments.append(t))
    # tracks that meet at a via's centre (a pinch pair's two ends are one
    # track's, or a track's end lies under a larger disc)
    hx, hy = pt()
    hub = via(hx, hy, 0.8, 0.4)
    spokes = [seg(hx, hy, round(hx + dx, 3), round(hy + dy, 3))
              for dx, dy in ((0.9, 0.0), (0.0, 1.1), (-0.7, -0.7))]
    step('a via with three tracks from its centre',
         lambda: (pcb.vias.append(hub), pcb.segments.extend(spokes)))
    step('one of them removed', lambda: pcb.segments.remove(spokes[1]))

    def rip(n):
        def fn():
            for v in rng.sample(vias, n):
                vias.remove(v)
                pcb.vias.remove(v)
            for t in rng.sample(tracks, n):
                tracks.remove(t)
                pcb.segments.remove(t)
        return fn
    step('10 vias and 10 tracks ripped', rip(10))

    def moved():
        t = tracks[0]
        t.end_x, t.end_y = round(t.end_x + 0.4, 3), round(t.end_y - 0.3, 3)
        v = vias[0]
        v.x = round(v.x + 0.25, 3)
    step('a track and a via moved in place', moved)

    def moved_far():
        v = vias[1]
        v.x, v.y = pt()
    step('a via moved in place to quite another spot', moved_far)
    # a track right across the pour: the fill is cut in two
    ym = round((by0 + by1) / 2.0, 3)
    cut = seg(bx0 - 1.0, ym, bx1 + 1.0, ym, 0.3)
    step('a track across the whole pour', lambda: pcb.segments.append(cut))
    step('the lists replaced by copies',
         lambda: (setattr(pcb, 'segments', list(pcb.segments)),
                  setattr(pcb, 'vias', list(pcb.vias))))
    step('the cut ripped', lambda: pcb.segments.remove(cut))
    step('everything else ripped', lambda: (
        [pcb.vias.remove(v) for v in vias + [hub]],
        [pcb.segments.remove(t) for t in tracks + spokes[:1] + spokes[2:]]))

    # E. a pinch pair: two vias whose knock-outs leave a neck KiCad's fill
    # keeps open (within the band above min_thickness), then a third via
    # that closes it
    mth = zone.min_thickness if zone.min_thickness is not None else 0.2
    zc = zone.clearance if zone.clearance is not None else 0.2
    hc = pfm.kicad_fill_hole_clearance(pcb)
    r = max(0.3 + zc, 0.15 + hc)
    px, py = None, None
    for _ in range(400):
        x, y = pt()
        c0 = model.query_component(x, y)
        c1 = model.query_component(x + 2 * r + mth + 2.0, y)
        if c0 and c0 == c1 and all(
                model.query_component(x + dx, y + dy) == c0
                for dx in (-1.5, 0.0, 1.5, 3.0) for dy in (-1.5, 0.0, 1.5)):
            px, py = x, y
            break
    check('E. open fill found for the pinch pair', px is not None)
    if px is not None:
        gap = mth + 0.02
        va = via(px, py)
        vb = via(round(px + 2 * r + gap, 4), py)
        step('E. two vias a neck apart',
             lambda: pcb.vias.extend([va, vb]))
        vc = via(round(px + r + gap / 2.0, 4), round(py + 2 * r + 0.1, 4))
        step('E. a third beside the neck', lambda: pcb.vias.append(vc))
        step('E. the pair ripped',
             lambda: (pcb.vias.remove(va), pcb.vias.remove(vb)))
        step('E. the third ripped', lambda: pcb.vias.remove(vc))
        # the end of a thinner track in the first one's place, and that via
        # come back a nanometre off it
        rt = r - 0.075
        end = seg(px, py, round(px - 1.2, 4), py, round(2 * (rt - zc), 4))
        vd = via(round(px + rt + gap + r, 4), py)
        on = via(px, round(py + 1e-6, 6))

        def held_open():
            f = model._made.fine
            return bool(model._made.links[
                int((px + rt + gap / 2.0 - f.x0) / f.step), int((py - f.y0) / f.step)])
        step('E. a track end and a via a neck apart',
             lambda: (pcb.segments.append(end), pcb.vias.append(vd)))
        check('E. the neck between them is open', held_open())
        step('E. a via a nanometre off the track end', lambda: pcb.vias.append(on))
        check('E. it closes the neck', not held_open())
        step('E. that via ripped', lambda: pcb.vias.remove(on))
        check('E. the neck is open again', held_open())
        step('E. the track and the other via ripped',
             lambda: (pcb.segments.remove(end), pcb.vias.remove(vd)))

    # H. a neck on the border of the part made anew
    big = model.largest_component()

    def is_open(x, y, r=2.0):
        k = int(r / 0.5)
        return all(model.query_component(x + 0.5 * a, y + 0.5 * b) == big
                   for a in range(-k, k + 1) for b in range(-k, k + 1))
    spot = next(((x, y) for x in np.arange(bx0 + 4.0, bx1 - 4.0, 1.7) for y in np.arange(by0 + 4.0, by1 - 4.0, 1.7) if is_open(x, y)), None)
    check('H. open fill found', spot is not None)
    if spot is not None:
        xb, yt = (round(float(v), 3) for v in spot)
        tr = seg(xb - 1.5, yt, xb + 1.5, yt)
        step('H. a track', lambda: pcb.segments.append(tr))
        # (the box a via makes anew ends some 0.8 mm off it: the neck's far side moves through that border)
        for gap in (0.06, 0.1, 0.14, 0.4, 0.7, 0.9):
            nv = via(round(xb + 0.02, 4),
                     round(yt + (0.1 + zc) + r + gap, 4))
            step(f'H. a via {gap} mm from it',
                 lambda: pcb.vias.append(nv))
            step(f'H. the via {gap} mm from it ripped', lambda: pcb.vias.remove(nv))
        step('H. the track ripped', lambda: pcb.segments.remove(tr))
    # H. crowded round three spots
    import math
    frng = random.Random(3)
    corners = [(frng.uniform(bx0 + 5, bx1 - 5), frng.uniform(by0 + 5, by1 - 5)) for _ in range(3)]
    fv, fs = [], []

    def near():
        cx, cy = frng.choice(corners)
        return (round(cx + frng.uniform(-1.6, 1.6), 3),
                round(cy + frng.uniform(-1.6, 1.6), 3))
    for k in range(40):
        q = frng.random()
        if q < 0.35 or not fv:
            nv = via(*near(), frng.choice([0.45, 0.6, 0.8]),
                     frng.choice([0.2, 0.3, 0.4]))
            fv.append(nv)
            step(f'H. crowd {k}: via added', lambda: pcb.vias.append(nv))
        elif q < 0.6:
            x, y = near()
            a, ln = frng.uniform(0, 6.283), frng.choice([0.0, 0.4, 1.3, 3.0])
            ns = seg(x, y, round(x + ln * math.cos(a), 3),
                     round(y + ln * math.sin(a), 3),
                     frng.choice([0.127, 0.2, 0.4]))
            fs.append(ns)
            step(f'H. crowd {k}: track added',
                 lambda: pcb.segments.append(ns))
        elif q < 0.75:
            ov = fv.pop(frng.randrange(len(fv)))
            step(f'H. crowd {k}: via ripped', lambda: pcb.vias.remove(ov))
        elif q < 0.85 and fs:
            os_ = fs.pop(frng.randrange(len(fs)))
            step(f'H. crowd {k}: track ripped',
                 lambda: pcb.segments.remove(os_))
        elif q < 0.93:
            mv = frng.choice(fv)
            step(f'H. crowd {k}: via moved in place', lambda: setattr(
                mv, 'x', round(mv.x + frng.uniform(-0.3, 0.3), 3)))
        elif fs:
            ms = frng.choice(fs)
            step(f'H. crowd {k}: track moved in place', lambda: (
                setattr(ms, 'end_x',
                        round(ms.end_x + frng.uniform(-0.3, 0.3), 3)),
                setattr(ms, 'width', frng.choice([0.127, 0.2, 0.4]))))
    step('H. the crowd ripped', lambda: (
        [pcb.vias.remove(x) for x in fv],
        [pcb.segments.remove(x) for x in fs]))

    one = {k: v for k, v in shares.items() if k.startswith(('via ', 'track ')) or ' via ' in k and 'crowd' in k}
    check('B. one via or one short track: a small part made anew, never the whole',
          len(one) > 20 and all(0 < v < 0.05 for v in one.values()), f'{max(one.values()):.3f} at most of {len(one)}')

    # D. the shared cache
    held = pfm.get_zone_model(pcb, zone)
    v = via(*pt())
    pcb.vias.append(v)
    bump_copper_epoch(pcb)
    built = []
    orig = pfm.ZoneFillModel.__init__

    def counting(self, *a, **kw):
        built.append(1)
        return orig(self, *a, **kw)
    pfm.ZoneFillModel.__init__ = counting
    try:
        got = pfm.get_zone_model(pcb, zone)
    finally:
        pfm.ZoneFillModel.__init__ = orig
    fresh = pfm.ZoneFillModel(pcb, zone)
    d = differences(got, fresh)
    check('D. the cache hands out an updated model, not a rebuilt one',
          got is not held and not built, f'{len(built)} build(s)')
    check('D. and it equals a fresh build', not d, '; '.join(d))
    pcb.vias.remove(v)
    bump_copper_epoch(pcb)
    got = pfm.get_zone_model(pcb, zone)
    d = differences(got, pfm.ZoneFillModel(pcb, zone))
    check('D. and again after the via is ripped', not d, '; '.join(d))

    # I. a pad of another net moved, then a via laid: the pad is not
    # something the updater stamps again
    pad = next(p for plist in pcb.pads_by_net.values() for p in plist
               if p.net_id != zone.net_id
               and (layer in p.layers or '*.Cu' in p.layers)
               and bx0 + 3 < p.global_x < bx1 - 3
               and by0 + 3 < p.global_y < by1 - 3)
    pad.global_x += 0.7
    v = via(*pt())
    pcb.vias.append(v)
    bump_copper_epoch(pcb)
    got = pfm.get_zone_model(pcb, zone)
    d = differences(got, pfm.ZoneFillModel(pcb, zone))
    check('I. a pad moved before the update: equals a fresh build', not d,
          '; '.join(d))
    pad.global_x -= 0.7
    pcb.vias.remove(v)
    bump_copper_epoch(pcb)


def main():
    for row in BOARDS:
        run_board(*row)
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}): ' + '; '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
