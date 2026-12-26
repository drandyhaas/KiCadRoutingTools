#!/usr/bin/env python3
"""A zone fill model brought up to later copper is the model a fresh build
makes, array for array.

A route step asks a plane net's fill model again and again while it lays and
rips copper for the other nets, and a model whose foreign copper has moved on
used to be built again from nothing: every pad, every track and via on the
layer stamped again, for the sake of the few that changed. On a large board
with tens of thousands of copper art strokes on one layer that was most of a
power-nets step's model time.

`ZoneFillModel.updated` makes the new model from the old one: the rasters
are stamped again only in the tiles the changed vias and tracks reach, and
the labels follow from the rim of each tile where its components and their
first cells are as they were, else from one labelling of the whole raster.
The claim is exactness, so this test holds it to a fresh build after every
step of a sequence of added, removed and moved copper:

  A. every array a reader or a later update reads (`labels`, the component
     count, the dilated core, the free mask, the pre-inflate labels, the
     first cells) equals the fresh build's
  B. both label paths ran: steps that left the components alone were
     labelled from the tile rims, and a step that cut the pour in two took
     the whole-raster labelling
  C. the model a reader held before the change keeps the labels it had (one
     no change reaches is that very model still)
  D. the shared cache (get_zone_model) hands out the updated model, and it
     too equals a fresh build
  E. a pinch between two round knock-outs that KiCad's fill keeps open is
     joined, and unjoined when a third comes between them, as in a fresh
     build; and so is the neck the end of a thin track leaves open when a
     via lands a nanometre off that end
  F. the rim labelling refuses what it cannot show from one window: a
     piece cut in two, pieces joined to the rim differently (two of one
     component, and two of two), and a component whose first cell goes;
     and takes a plain hole
  G. all of A-E, H and I again on the scipy-free labeller, the one KiCad's
     bundled Python has
  H. a neck narrower than min_thickness between a track and a via, lying
     across the border of two update tiles: the inflate of one tile reads
     the pre-inflate labels of the next, so it must wait until both hold
     their final ones. Then a fixed-seed run of adds, rips and moves in
     place crowded round tile corners
  I. a pad moved between two updates (nothing the updater stamps again)
     ends in a model that equals a fresh build: the model is built anew
  J. the largest component, kept per model once counted, is counted on
     each updated model's own labels and never carried from the model it
     was made from
  K. a small pour on the same board: copper laid, moved and ripped out of its
     reach leaves it the very model it had, copper within its reach does not,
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
# too small to pour are not looked for, so each window is made with no more of a
# rim than the dilation and the inflate ask for
BOARDS = [('kit-dev-coldfire-xilinx_5213.kicad_pcb', 'In2.Cu', None),
          ('flat_hierarchy.kicad_pcb', 'B.Cu', None),
          ('flat_hierarchy.kicad_pcb', 'B.Cu', 0.1)]
ARRAYS = ('links', 'free', 'c', 'first', 'clip')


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
    if not np.array_equal(m.labels, fresh.labels):
        out.append('labels (%d cells)'
                   % int((m.labels != fresh.labels).sum()))
    a, b = getattr(m, '_inc', None), getattr(fresh, '_inc', None)
    if a is None or b is None:
        out.append('no update state')
        return out
    for k in ARRAYS:
        x, y = getattr(a, k), getattr(b, k)
        x, y = getattr(x, 'p', x), getattr(y, 'p', y)   # (a packed raster)
        if x.dtype != y.dtype or x.shape != y.shape:
            out.append('%s (%s %s vs %s %s)'
                       % (k, x.dtype, x.shape, y.dtype, y.shape))
        elif not np.array_equal(x, y):
            out.append('%s (%d cells)' % (k, int((x != y).sum())))
    if stamped(m) != stamped(fresh):
        out.append('stamped values')
    return out


class Counter:
    """Counts the whole-raster labellings (ZoneFillModel._label)."""

    def __init__(self):
        self.n = 0
        self._orig = pfm.ZoneFillModel._label

    def __enter__(self):
        def _label(model, *a, **kw):
            self.n += 1
            return self._orig(model, *a, **kw)
        pfm.ZoneFillModel._label = _label
        return self

    def __exit__(self, *exc):
        pfm.ZoneFillModel._label = self._orig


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
    check('the model can be updated', getattr(model, '_inc', None) is not None)
    if getattr(model, '_inc', None) is None:
        return
    step_paths = []

    def step(label, fn):
        """Change the copper with fn(), update, compare with a fresh build."""
        nonlocal model
        fn()
        bump_copper_epoch(pcb)
        held = model
        held_labels = model.labels.copy()
        held.largest_component()        # (J: the held model's count is kept)
        with Counter() as c:
            new = model.updated(pcb, zone)
        if new is None:
            check(f'{label}: updated in place of a rebuild', False)
            model = pfm.ZoneFillModel(pcb, zone)
            return
        step_paths.append(c.n)
        fresh = pfm.ZoneFillModel(pcb, zone)
        d = differences(new, fresh)
        check(f'A. {label}: equals a fresh build', not d, '; '.join(d))
        check(f'C. {label}: the held model keeps its labels',
              np.array_equal(held.labels, held_labels)
              and (new is not held or np.array_equal(new.labels, held_labels)))
        counts = np.bincount(new.labels.ravel())
        counts[0] = 0
        big = new.largest_component()
        check(f'J. {label}: the largest component is counted on the new '
              f'model\'s own labels',
              big == int(counts.argmax()) == fresh.largest_component()
              and new.largest_component() == big
              and new._largest_memo[0] is new.labels
              and held._largest_memo[0] is held.labels)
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
        check(f'K. {label}: ' + ('the same model' if same else 'another model') + ', equal to a fresh build',
              (new is sm) == same and not d, '; '.join(d))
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
    # a track right across the pour: the fill is cut in two
    ym = round((by0 + by1) / 2.0, 3)
    cut = seg(bx0 - 1.0, ym, bx1 + 1.0, ym, 0.3)
    n_before = len(step_paths)
    step('a track across the whole pour', lambda: pcb.segments.append(cut))
    cut_path = step_paths[n_before:]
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
            f = model._inc.fc
            return bool(model._inc.links.all()[
                int((px + rt + gap / 2.0 - model.x0) / f), int((py - model.y0) / f)])
        step('E. a track end and a via a neck apart',
             lambda: (pcb.segments.append(end), pcb.vias.append(vd)))
        check('E. the neck between them is open', held_open())
        step('E. a via a nanometre off the track end', lambda: pcb.vias.append(on))
        check('E. it closes the neck', not held_open())
        step('E. that via ripped', lambda: pcb.vias.remove(on))
        check('E. the neck is open again', held_open())
        step('E. the track and the other via ripped',
             lambda: (pcb.segments.remove(end), pcb.vias.remove(vd)))

    # H. a neck across a tile border
    fc = model._inc.fc
    tile = pfm._UPDATE_TILE
    big = model.largest_component()

    def is_open(x, y, r=2.0):
        k = int(r / 0.5)
        return all(model.query_component(x + 0.5 * a, y + 0.5 * b) == big
                   for a in range(-k, k + 1) for b in range(-k, k + 1))
    spot = next(((model.x0 + ti * tile * fc, model.y0 + tj * tile * fc)
                 for ti in range(2, model.nx * model._sub // tile - 1)
                 for tj in range(2, model.ny * model._sub // tile - 1)
                 if is_open(model.x0 + ti * tile * fc,
                            model.y0 + tj * tile * fc + 1.0)), None)
    check('H. open fill found on a tile border', spot is not None)
    if spot is not None:
        xb, yt = spot[0], spot[1] + 1.0
        tr = seg(xb - 1.5, yt, xb + 1.5, yt)
        step('H. a track across a tile border',
             lambda: pcb.segments.append(tr))
        for gap in (0.06, 0.1, 0.14):
            nv = via(round(xb + 0.02, 4),
                     round(yt + (0.1 + zc) + r + gap, 4))
            step(f'H. a via {gap} mm from it, on the border',
                 lambda: pcb.vias.append(nv))
            step('H. the via ripped', lambda: pcb.vias.remove(nv))
        step('H. the track ripped', lambda: pcb.segments.remove(tr))
    # H. crowded round three tile corners
    import math
    frng = random.Random(3)
    nti = model.nx * model._sub // tile
    ntj = model.ny * model._sub // tile
    corners = [(model.x0 + frng.randrange(3, nti - 3) * tile * fc,
                model.y0 + frng.randrange(3, ntj - 3) * tile * fc)
               for _ in range(3)]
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

    check('B. some steps were labelled from the tile rims alone',
          step_paths.count(0) >= 5, f'whole-raster labellings per step: '
          f'{step_paths}')
    check('B. the cut took one whole-raster labelling', cut_path == [1],
          f'{cut_path}')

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
    check('D. it is the one the zone lookup answers',
          pfm.lookup_zone_model(zone) is got)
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


def rim_guards():
    print('rim labelling')
    m = object.__new__(pfm.ZoneFillModel)
    m._sub, m.nx, m.ny, m._eight = 1, 12, 12, True

    def relabel(before, after, c=None):
        """The window is the 12 x 12 raster less its outer cells; `c` the
        labels the raster has (its own components when not given)."""
        if c is None:
            c, n = pfm._label_components(before, eight=True)
        else:
            n = int(c.max())
        inc = pfm._Inc(c=c, first=pfm._first_cells(c, n))
        return m._relabel_window(inc, before, after, 0, 0, 1, 11, 1, 11), inc
    # one piece cut in two, both halves on the rim
    before = np.ones((12, 12), dtype=bool)
    before[5:7, 0] = before[5:7, 11] = False
    after = before.copy()
    after[5:7, :] = False
    check('F. a piece cut in two: refused', not relabel(before, after)[0])
    # top | bottom becomes left | right: two pieces both times, every one
    # on the rim, the rim's cells as they were
    before = np.ones((12, 12), dtype=bool)
    before[5:7, :] = False
    before[0, 5:7] = before[11, 5:7] = False
    after = np.ones((12, 12), dtype=bool)
    after[:, 5:7] = False
    after[5:7, 0] = after[5:7, 11] = False
    check('F. two components joined to the rim differently: refused',
          not relabel(before, after)[0])
    # left | right, one component outside the window; the left piece is
    # cut in two and its lower half joined to the right piece: two pieces
    # both times, one label on every rim cell
    before = np.ones((12, 12), dtype=bool)
    before[:, 5:7] = False
    before[5, 0] = False
    after = before.copy()
    after[5, 1:5] = False
    after[8:10, 5:7] = True
    check('F. two pieces of one component joined differently: refused',
          not relabel(before, after, before.astype(np.int32))[0])
    # the component's first cell goes
    before = np.ones((12, 12), dtype=bool)
    before[0, :] = before[:, 0] = False
    after = before.copy()
    after[1, 1] = False
    check('F. a first cell removed: refused', not relabel(before, after)[0])
    # a hole in the middle changes nothing else
    after = before.copy()
    after[5, 5] = False
    ok, inc = relabel(before, after)
    check('F. a hole inside one piece: labelled from the rim',
          ok and inc.c[5, 5] == 0 and inc.c[4, 4] == 1)


def main():
    for row in BOARDS:
        run_board(*row)
    rim_guards()
    if pfm._HAS_SCIPY:
        print('G. without scipy')
        pfm._HAS_SCIPY = False
        try:
            run_board(*BOARDS[2])
        finally:
            pfm._HAS_SCIPY = True
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}): ' + '; '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
