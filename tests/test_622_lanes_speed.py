#!/usr/bin/env python3
"""The lanes stage's exact speedups give the answers they replace (awx/route_bus.py: _caged, grid_router.cage_test;
awx/lp_memo.py: the LPs of whole_geo, whole_embed and whole_polish).

  python3 tests/test_622_lanes_speed.py

1. THE CAGE TEST compiled: every verdict the Python raster gave (placement.reachability's slack field per layer, the
   own copper's islands and the free room's labelled and joined -- the test keeps that code as its reference, each
   pad stamped as check_drc grades its copper: `true_shape`) is the compiled one's. On a bus fixture's largest array, with copper strewn over it from a fixed seed (tracks of every
   width on every layer, vias, a rule area no track crosses, the board's own tilted pads and drills): each ball against
   three wall sets and three rungs, by _caged on the crop's arrays built once (_caged_on's near test) and by _caged on
   a _walls copy, and some
   balls must come out caged and some free, or the test proves nothing.
2. THE FAR CAGE TEST compiled (grid_router.far_cage_test): the question asked of a ball free in its own view whose
   net has a pad on another part -- no way to any of its net's pads off its part, over the box of them all --
   answered as the Python raster answered it (each layer's free room labelled, the labels joined at the via sites,
   the far pads' windows the targets: kept here as the reference), each via site measured at the tap grid's points
   on the walls' own shapes, held to the route step's keep-outs at its finest grid (via_sites_ref) -- the raster's
   verdicts, before _far_caged asks each free ball again on the route step's own grid (test_622_far_cage_route_grid).
   On the same strewn board, balls of the array whose nets have pads off it, against two wall sets and three rungs;
   the balls of one net asked in one call answered as one by one (the grid's question with it); and both verdicts
   must appear. THE ROOM ROUND A BALL LOOKED AT FIRST (_sealed) changes no verdict: each ball answered as with that look
   left out, some of them shut in by it, and for those no raster larger than its box is read.
3. THE LP MEMO: the same LP asked again in a process is answered as it was -- a hit, the very values -- and a copy (the
   caller may write to it); one value changed by an ulp is a miss; an answer of arrays in a tuple (whole_geo's duals
   and basis) is kept and handed back alike.

`run_all` runs it as RUN_ALL_PARTS units (`--part I/3`): 1 and 3; 2 on its first wall set; 2 on its second, with the
balls of one net in one call. Each far part holds its own verdicts to both ways (the whole file holds the two wall
sets' verdicts together).
"""
import contextlib
import gzip
import io
import math
import os
import random
import shutil
import sys
import tempfile

#: 1 and 3 | 2, the first wall set | 2, the second wall set and one net's balls in one call
RUN_ALL_PARTS = 3

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if os.path.basename(
    os.path.dirname(os.path.abspath(__file__))) == 'tests' else os.getcwd()
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'py_placer'))
os.environ.pop('AWX_RULES', None)
try:
    import numpy as np
    from scipy import ndimage
except ImportError:
    print('SKIP: numpy / scipy are not installed')
    sys.exit(77)

import route_bus as rb  # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb, is_immutable_copper  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


@contextlib.contextmanager
def true_shape(pcb):
    """the reference's slack field with each pad stamped as the cage test stamps it -- its copper as check_drc grades
    it (point_to_pad_distance): the rectangle with its corners rounded at check_drc.pad_corner_radius, a custom pad
    by its outlines -- where reachability._rect stamps the rectangle"""
    from placement import reachability as rch
    from check_drc import pad_corner_radius
    by_key = {(p.global_x, p.global_y, p.size_x, p.size_y): p for f in pcb.footprints.values() for p in f.pads}
    plain = rch._rect

    def stamp(occ, cx, cy, sx, sy, view, step, rot_deg=0.0):
        p = by_key.get((cx, cy, sx, sy))
        if p is not None and getattr(p, 'polygons', None):
            for poly in p.polygons:
                if len(poly) >= 3:
                    rch._region(occ, poly, [], view, step)
            return
        r = min(pad_corner_radius(p), sx / 2.0, sy / 2.0) if p is not None else 0.0
        if r <= 0:
            plain(occ, cx, cy, sx, sy, view, step, rot_deg)
            return
        vx0, vy0 = view[0], view[1]
        h, w = occ.shape
        reach = math.hypot(sx, sy) / 2.0
        gx0 = max(0, int((cx - reach - vx0) / step))
        gx1 = min(w, int((cx + reach - vx0) / step) + 2)
        gy0 = max(0, int((cy - reach - vy0) / step))
        gy1 = min(h, int((cy + reach - vy0) / step) + 2)
        if gx0 >= gx1 or gy0 >= gy1:
            return
        ys, xs = np.mgrid[gy0:gy1, gx0:gx1]
        px = vx0 + (xs + 0.5) * step - cx
        py = vy0 + (ys + 0.5) * step - cy
        if abs(rot_deg) > 1e-9:
            th = math.radians(-rot_deg)
            px, py = (px * math.cos(th) - py * math.sin(th),
                      px * math.sin(th) + py * math.cos(th))
        ax, ay = np.abs(px) - (sx / 2.0 - r), np.abs(py) - (sy / 2.0 - r)
        corner = (ax > 0) & (ay > 0) & (np.hypot(ax, ay) > r)
        occ[gy0:gy1, gx0:gx1] |= (np.abs(px) <= sx / 2) & (np.abs(py) <= sy / 2) & ~corner
    rch._rect = stamp
    try:
        yield
    finally:
        rch._rect = plain


def caged_ref(pcb, pad, track, via, clearance):
    """the cage test as the Python ran it before it was compiled (route_bus._caged, word for word; the pads stamped
    by their true shape: true_shape)"""
    with true_shape(pcb):
        return _caged_ref(pcb, pad, track, via, clearance)


def _caged_ref(pcb, pad, track, via, clearance):
    from placement.reachability import slack_field
    nid, step = pad.net_id, rb.CAGE_STEP
    view = (pad.global_x - rb.CAGE_VIEW, pad.global_y - rb.CAGE_VIEW, pad.global_x + rb.CAGE_VIEW,
            pad.global_y + rb.CAGE_VIEW)
    layers = list(pcb.board_info.copper_layers)
    home = next((L for L in layers if L in pad.layers), layers[0])
    layers = [home] + [L for L in layers if L != home]
    frees, owns, room = [], [], []
    for L in layers:
        s, o, D = slack_field(pcb, nid, L, view, clearance, None, step)
        frees.append(s >= track + 2 * step)
        owns.append(o)
        room.append(D)
    h, w = frees[0].shape
    via_ok = np.logical_and.reduce([D >= via / 2.0 + step for D in room]) & rb._tap_cells(view, w, h, step)
    own_via = []
    for v in pcb.vias:
        cx, cy = int((v.x - view[0]) / step), int((v.y - view[1]) / step)
        if v.net_id == nid and 0 <= cx < w and 0 <= cy < h:
            own_via.append((cy, cx))

    def joined(masks, extra, vias):
        labs, n = [], 0
        for m in masks:
            lab, k = ndimage.label(m)
            labs.append(np.where(lab > 0, lab + n, 0))
            n += k
        par = np.arange(n + 1)

        def find(a):
            while par[a] != a:
                par[a] = par[par[a]]
                a = par[a]
            return a

        def union(ids):
            ids = [int(i) for i in ids if i]
            for a in ids[1:]:
                ra, rb_ = find(a), find(ids[0])
                if ra != rb_:
                    par[ra] = rb_
        if vias:
            for i in range(len(labs)):
                for j in range(i + 1, len(labs)):
                    a, b = labs[i][via_ok], labs[j][via_ok]
                    m = (a > 0) & (b > 0)
                    for x, y in set(zip(a[m].tolist(), b[m].tolist())):
                        union((x, y))
        for cy, cx in extra:
            union([lab[cy, cx] for lab in labs])
        return labs, find, n
    olabs, ofind, on = joined(owns, own_via, False)
    sy, sx = int((pad.global_y - view[1]) / step), int((pad.global_x - view[0]) / step)
    if not olabs[0][sy, sx]:
        return False
    sroot = ofind(int(olabs[0][sy, sx]))
    roots = np.array([ofind(i) for i in range(on + 1)])

    def joined_pad(q):
        qx, qy = int((q.global_x - view[0]) / step), int((q.global_y - view[1]) / step)
        if not (0 <= qx < w and 0 <= qy < h):
            return False
        thru = '*.Cu' in q.layers or (q.drill or 0) > 0
        return any(ol[qy, qx] and roots[ol[qy, qx]] == sroot
                   for ol, L in zip(olabs, layers) if thru or L in q.layers)
    net_ = pcb.nets.get(nid)
    if net_ is not None and len(net_.pads) > 1 and all(joined_pad(q) for q in net_.pads):
        return False
    edge = np.zeros((h, w), dtype=bool)
    edge[0, :] = edge[-1, :] = edge[:, 0] = edge[:, -1] = True
    tgt = [(o & (roots[ol] != sroot)) | edge for o, ol in zip(owns, olabs)]
    flabs, ffind, _n = joined(frees, own_via, True)
    if not flabs[0][sy, sx]:
        return True
    root = ffind(int(flabs[0][sy, sx]))
    return not any(ffind(int(i)) == root for lab, t in zip(flabs, tgt) for i in np.unique(lab[t & (lab > 0)]))


def via_sites_ref(walls, own, view, step, via, clearance, cand):
    """of the raster's cells `cand` (rows, cols), those where a via of `via` fits at a point of the route step's tap
    grid (routing_defaults.FINE_TAP_GRID_STEP) in the cell, measured on the walls' own shapes (`walls`: the ball's
    _walls; the copper of net `own` no wall): each wall's distance less `clearance` at least via / 2 -- a pad's (its
    rectangle with corners rounded at check_drc.pad_corner_radius, tilted; a custom pad by its outlines), a via's from
    its centre, as the route step's map measures both for a via"""
    from routing_defaults import FINE_TAP_GRID_STEP as g
    a = rb._CageCrop(walls, lambda o: True)
    nl = len(a.layers)
    full = (1 << nl) - 1
    rows, cols = cand
    if not len(rows):
        return np.zeros(0, dtype=bool)
    col_mm, row_mm = {}, {}
    for i in range(int(math.ceil(view[0] / g)), int(math.floor(view[2] / g)) + 1):
        col_mm.setdefault(int((i * g - view[0]) / step), []).append(i * g)
    for j in range(int(math.ceil(view[1] / g)), int(math.floor(view[3] / g)) + 1):
        row_mm.setdefault(int((j * g - view[1]) / step), []).append(j * g)
    owner, px, py = [], [], []
    for k, (r, c) in enumerate(zip(rows.tolist(), cols.tolist())):
        for x in col_mm.get(c, ()):
            for y in row_mm.get(r, ()):
                owner.append(k)
                px.append(x)
                py.append(y)
    owner, px, py = np.array(owner, dtype=np.int64), np.array(px), np.array(py)
    room = np.full(len(px), np.inf)
    grow = via / 2.0 + clearance + 1e-6

    def near(x0, y0, x1, y1):
        return np.nonzero((px >= x0 - grow) & (px <= x1 + grow) & (py >= y0 - grow) & (py <= y1 + grow))[0]

    def seg_d(ix, x0, y0, x1, y1):
        dx, dy = x1 - x0, y1 - y0
        l2 = dx * dx + dy * dy
        t = np.zeros(len(ix)) if l2 < 1e-12 else np.clip(((px[ix] - x0) * dx + (py[ix] - y0) * dy) / l2, 0.0, 1.0)
        return np.hypot(px[ix] - (x0 + t * dx), py[ix] - (y0 + t * dy))

    def poly_d(ix, poly, holes):
        d = np.full(len(ix), np.inf)
        inside = np.zeros(len(ix), dtype=bool)
        for ring_, sign in [(poly, True)] + [(h_, False) for h_ in holes if len(h_) >= 3]:
            n_ = len(ring_)
            ins = np.zeros(len(ix), dtype=bool)
            for i_ in range(n_):
                (ax, ay), (bx, by) = ring_[i_], ring_[(i_ + n_ - 1) % n_]
                d = np.minimum(d, seg_d(ix, ax, ay, bx, by))
                cross = ((ay > py[ix]) != (by > py[ix])) & (
                    px[ix] < (bx - ax) * (py[ix] - ay) / np.where(by - ay == 0, 1e-300, by - ay) + ax)
                ins ^= cross
            inside = (inside | ins) if sign else (inside & ~ins)
        return np.where(inside, -d, d)

    for i in range(a.segs.shape[0]):
        if a.seg_layer[i] < 0 or a.seg_layer[i] >= nl or a.seg_net[i] == own:
            continue
        x0, y0, x1, y1, r = a.segs[i]
        ix = near(min(x0, x1) - r, min(y0, y1) - r, max(x0, x1) + r, max(y0, y1) + r)
        room[ix] = np.minimum(room[ix], seg_d(ix, x0, y0, x1, y1) - r)
    for i in range(a.vias.shape[0]):
        if a.via_net[i] == own:
            continue
        x, y, r = a.vias[i]
        ix = near(x - r, y - r, x + r, y + r)
        room[ix] = np.minimum(room[ix], np.hypot(px[ix] - x, py[ix] - y) - r)
    for i in range(a.holes.shape[0]):
        x0, y0, x1, y1, r = a.holes[i]
        ix = near(min(x0, x1) - r, min(y0, y1) - r, max(x0, x1) + r, max(y0, y1) + r)
        room[ix] = np.minimum(room[ix], seg_d(ix, x0, y0, x1, y1) - r)
    polys = {}
    for i_, poly in a.pad_polys:
        polys.setdefault(i_, []).append(poly)
    for i in range(a.pads.shape[0]):
        if not (int(a.pad_mask[i]) & full) or a.pad_net[i] == own:
            continue
        cx, cy, sx, sy, reach, tilt, c, s_, r = a.pads[i]
        ix = near(cx - reach, cy - reach, cx + reach, cy + reach)
        if i in polys:
            d = np.min([poly_d(ix, P, []) for P in polys[i] if len(P) >= 3], axis=0)
        else:
            qx, qy = px[ix] - cx, py[ix] - cy
            if tilt:
                qx, qy = qx * c - qy * s_, qx * s_ + qy * c
            r = max(0.0, min(r, min(sx, sy) / 2.0))
            ax, ay = np.abs(qx) - (sx / 2.0 - r), np.abs(qy) - (sy / 2.0 - r)
            d = np.hypot(np.maximum(ax, 0.0), np.maximum(ay, 0.0)) + np.minimum(np.maximum(ax, ay), 0.0) - r
        room[ix] = np.minimum(room[ix], d)
    for mask, poly, hs in a.keepouts:
        if not (int(mask) & full) or len(poly) < 3:
            continue
        xs_, ys_ = [q[0] for q in poly], [q[1] for q in poly]
        ix = near(min(xs_), min(ys_), max(xs_), max(ys_))
        room[ix] = np.minimum(room[ix], poly_d(ix, poly, hs))
    fits = room - clearance >= via / 2.0
    out = np.zeros(len(rows), dtype=bool)
    out[owner[fits]] = True
    return out


def far_caged_ref(pcb, pad, fixed, rung, to):
    """the far cage test as the Python ran it before it was compiled (route_bus._far_field and _far_caged, word for
    word; the pads stamped by their true shape: true_shape)"""
    with true_shape(pcb):
        return _far_caged_ref(pcb, pad, fixed, rung, to)


def _far_caged_ref(pcb, pad, fixed, rung, to):
    from placement.reachability import slack_field
    track, via, clearance = rung
    g = rb.CAGE_VIEW
    part_ = pcb.footprints[pad.component_ref].pads
    xs_ = [pad.global_x] + [o.global_x for o in to] + [p_.global_x for p_ in part_]
    ys_ = [pad.global_y] + [o.global_y for o in to] + [p_.global_y for p_ in part_]
    view = (min(xs_) - g, min(ys_) - g, max(xs_) + g, max(ys_) + g)
    step = max(rb.CAGE_STEP, max(view[2] - view[0], view[3] - view[1]) / rb.CAGE_FAR_CELLS)
    walls = rb._walls(pcb, fixed, pad.net_id, is_immutable_copper)
    layers = list(pcb.board_info.copper_layers)
    labs, via_ok, nlab = [], None, 0
    for L in layers:
        s, _o, D = slack_field(walls, pad.net_id, L, view, clearance, None, step)
        lab, n = ndimage.label(s >= track)
        labs.append(np.where(lab > 0, lab + nlab, 0))
        nlab += n
        # (the raster's sites at the need less half a cell's diagonal, each then asked on the walls' shapes)
        pre = D >= via / 2.0 - step * math.sqrt(0.5) - 1e-9
        via_ok = pre if via_ok is None else via_ok & pre
    H, W = via_ok.shape
    via_ok &= rb._tap_cells(view, W, H, step)
    cand = np.nonzero(via_ok)
    via_ok[cand] = via_sites_ref(walls, pad.net_id, view, step, via, clearance, cand)
    parent = list(range(nlab + 1))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    ys, xs = np.nonzero(via_ok)
    if len(ys):
        rows = np.unique(np.stack([lb[ys, xs] for lb in labs], axis=1), axis=0)
        for row in rows:
            row = [int(v) for v in row if v]
            for a, b in zip(row, row[1:]):
                parent[find(a)] = find(b)
    cell = lambda x, y: (min(H - 1, max(0, int((y - view[1]) / step))), min(W - 1, max(0, int((x - view[0]) / step))))   # noqa: E731
    tgt = set()
    for o in to:
        oy, ox = cell(o.global_x, o.global_y)
        r_ = max(1, int(min(o.size_x, o.size_y) / 2 / step))
        for i, L in enumerate(layers):
            if L in o.layers or '*.Cu' in o.layers or (o.drill or 0) > 0:
                win = labs[i][max(0, oy - r_):oy + r_ + 1, max(0, ox - r_):ox + r_ + 1]
                tgt |= {find(int(v)) for v in np.unique(win) if v}
    sy, sx = cell(pad.global_x, pad.global_y)
    start = {find(int(labs[i][sy, sx])) for i, L in enumerate(layers) if labs[i][sy, sx]
             and (L in pad.layers or '*.Cu' in pad.layers)}
    return not (start & tgt)


def strewn_board():
    """a bus fixture with copper strewn over its largest array from a fixed seed: (board, the array's reference)"""
    d = tempfile.mkdtemp()
    p = os.path.join(d, 'board.kicad_pcb')
    with gzip.open(os.path.join(ROOT, 'tests', 'fixtures', 'bus_boards', 'kintex.kicad_pcb.gz'), 'rb') as fi, \
            open(p, 'wb') as fo:
        shutil.copyfileobj(fi, fo)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(p)
    shutil.rmtree(d, ignore_errors=True)
    ref = max(pcb.footprints, key=lambda r: len(pcb.footprints[r].pads))
    pads = pcb.footprints[ref].pads
    xs, ys = [q.global_x for q in pads], [q.global_y for q in pads]
    x0, y0, x1, y1 = min(xs) - 2, min(ys) - 2, max(xs) + 2, max(ys) + 2
    nets = sorted({q.net_id for q in pads if q.net_id})
    layers = list(pcb.board_info.copper_layers)
    rnd = random.Random(622)
    for _ in range(900):
        x, y = rnd.uniform(x0, x1), rnd.uniform(y0, y1)
        a, L_ = rnd.uniform(0, 2 * math.pi), rnd.choice([0.0, 0.2, 0.6, 1.5])
        pcb.segments.append(Segment(start_x=x, start_y=y, end_x=x + L_ * math.cos(a), end_y=y + L_ * math.sin(a),
                                    width=rnd.choice([0.05, 0.09, 0.1, 0.127, 0.2]), layer=rnd.choice(layers),
                                    net_id=rnd.choice(nets)))
    for _ in range(250):
        pcb.vias.append(Via(x=rnd.uniform(x0, x1), y=rnd.uniform(y0, y1), size=rnd.choice([0.25, 0.3, 0.45]),
                            drill=0.15, layers=['F.Cu', 'B.Cu'], net_id=rnd.choice(nets)))
    # (a rule area no track crosses, with a hole, on the first inner layer and the back)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    pcb.board_info.keepouts = list(pcb.board_info.keepouts or []) + [dict(
        polygon=[(cx - 3, cy - 2), (cx + 2.5, cy - 2.4), (cx + 3.1, cy + 2.2), (cx - 2.7, cy + 1.9)],
        holes=[[(cx - 1, cy - 0.5), (cx + 1, cy - 0.5), (cx, cy + 0.8)]],
        layers=[layers[1], layers[-1]], tracks_allowed=False, vias_allowed=True)]
    return pcb, ref


def test_cage():
    pcb, ref = strewn_board()
    foot = pcb.footprints[ref]
    asked = [q for q in foot.pads if q.net_id][::7]
    walls = {'every net': set(pcb.nets), 'the pours': {z.net_id for z in (pcb.zones or []) if z.net_id},
             'half the nets': {i for i in pcb.nets if i % 2 == 0}}
    rungs = [rb._cage_rung(pcb), (0.2, 0.6, 0.15), (0.05, 0.2, 0.05)]
    crop = rb._cropped(pcb, foot)
    caged = free = 0
    for wn, fixed in walls.items():
        for rung in rungs:
            ref_ = {f'{ref}.{q.pad_number}' for q in asked
                    if caged_ref(rb._walls(crop, fixed, q.net_id, is_immutable_copper), q, *rung)}
            # (the near test as _caged_on asks it -- the crop's arrays built once; the far question it asks after,
            # of a ball whose net has a pad on another part, is test_far_cage's)
            arr = rb._CageCrop(crop, lambda o, fixed=fixed: o.net_id in fixed or is_immutable_copper(o) or rb._peer(o))
            got = {f'{ref}.{q.pad_number}' for q in asked if rb._caged(crop, q, *rung, arrays=arr)}
            check(f'{wn}, rung {rung}: {len(asked)} balls, {len(ref_)} caged -- the compiled verdicts the Python\'s',
                  got == ref_, sorted(got ^ ref_)[:6])
            caged += len(ref_)
            free += len(asked) - len(ref_)
    one = {f'{ref}.{q.pad_number}' for q in asked[::4]
           if rb._caged(rb._walls(crop, walls['half the nets'], q.net_id, is_immutable_copper), q, *rungs[1])}
    one_ref = {f'{ref}.{q.pad_number}' for q in asked[::4]
               if caged_ref(rb._walls(crop, walls['half the nets'], q.net_id, is_immutable_copper), q, *rungs[1])}
    check('_caged on a _walls copy: the Python\'s verdicts', one == one_ref, sorted(one ^ one_ref)[:6])
    check(f'the cases both ways: {caged} caged, {free} free', caged >= 20 and free >= 20)


def test_far_cage(wall_sets=None, one_call=True):
    """2, on WALL_SETS (names of `walls` below; None: both), and with ONE_CALL the balls of one net asked in one
    call; the verdicts of the wall sets asked must come out both ways."""
    pcb, ref = strewn_board()
    foot = pcb.footprints[ref]
    # (the balls whose nets have pads off the array, by net: the far question's)
    by_net = {}
    for q in foot.pads:
        if q.net_id and q.net_id in pcb.nets and any(o.component_ref != ref for o in pcb.nets[q.net_id].pads):
            by_net.setdefault(q.net_id, []).append(q)
    nets = sorted(by_net, key=lambda i: (-len(by_net[i]), i))
    asked = [by_net[i][0] for i in nets[2::9]][:6]
    walls = {'every net': set(pcb.nets), 'half the nets': {i for i in pcb.nets if i % 2 == 0}}
    rungs = [rb._cage_rung(pcb), (0.2, 0.6, 0.15), (0.4, 1.0, 0.25)]
    caged = free = 0
    # (the raster's verdicts alone: `grid` False)
    for wn, fixed in walls.items():
        if wall_sets is not None and wn not in wall_sets:
            continue
        whole = rb._CageCrop(pcb, lambda o, fixed=fixed: o.net_id in fixed or is_immutable_copper(o) or rb._peer(o))
        for rung in rungs:
            ref_, got = [], []
            for q in asked:
                to = [o for o in pcb.nets[q.net_id].pads if o.component_ref != ref]
                ref_.append(far_caged_ref(pcb, q, fixed, rung, to))
                got.append(bool(rb._far_caged(whole, [q], rung, to, grid=False)[0]))
            check(f'far, {wn}, rung {rung}: {len(asked)} balls, {sum(ref_)} caged -- the compiled verdicts the '
                  f'Python\'s', got == ref_, [q.pad_number for q, a, b in zip(asked, got, ref_) if a != b][:6])
            caged += sum(ref_)
            free += len(ref_) - sum(ref_)
    # (the balls of one net and part in one call: each answered as alone)
    fixed = walls['half the nets']
    whole = rb._CageCrop(pcb, lambda o: o.net_id in fixed or is_immutable_copper(o) or rb._peer(o))
    many = [by_net[i] for i in nets[:3] if i not in fixed][:2] if one_call else []
    for qs in many:
        to = [o for o in pcb.nets[qs[0].net_id].pads if o.component_ref != ref]
        qs = qs[::max(1, len(qs) // 8)][:8]
        one = [bool(rb._far_caged(whole, [q], rungs[0], to)[0]) for q in qs]
        check(f'far: {len(qs)} balls of one net in one call, {sum(one)} caged: each answered as alone',
              [bool(v) for v in rb._far_caged(whole, qs, rungs[0], to)] == one)
    if one_call:
        # (the room round a ball looked at first, whatever the size of the box)
        import grid_router
        far, sealed, asked_, size = grid_router.far_cage_test, rb._sealed, [], []
        its = [by_net[i][0] for i in nets if i not in fixed][:40]
        to = lambda q: [o for o in pcb.nets[q.net_id].pads if o.component_ref != ref]              # noqa: E731
        try:
            rb._sealed = lambda args, i: False
            plain = [bool(rb._far_caged(whole, [q], rungs[1], to(q))[0]) for q in its]
            rb._sealed = lambda args, i: asked_.append(sealed(args, i)) or asked_[-1]
            grid_router.far_cage_test = lambda *a: size.append(a[1] * a[2]) or far(*a)
            got, near = [], []
            for q in its:
                size.clear()
                got.append(rb._far_caged(whole, [q], rungs[1], to(q))[0])
                near.append(max(size[1:] or size))                    # (the first is the screen's, read round the ball and its nearest pad)
        finally:
            grid_router.far_cage_test, rb._sealed = far, sealed
        n = sum(g == rb.SEALED for g in got)
        check(f'far: {len(its)} balls, {n} shut in close by: each answered as without that look', [bool(g) for g in got] == plain and 2 <= n < len(its), (n, sum(plain), sum(map(bool, got))))
        room = (2 * rb.SEAL_BOX / rb.CAGE_STEP + 1) ** 2
        check('far: ...and of those no larger raster is read', all(s <= room for g, s in zip(got, near) if g == rb.SEALED), sorted(s for g, s in zip(got, near) if g == rb.SEALED)[-3:])
    check(f'far: the cases both ways: {caged} caged, {free} free', caged >= 4 and free >= 4)


def test_lp_memo():
    import lp_memo
    from scipy.sparse import random as sprandom
    rng = np.random.default_rng(622)
    A = sprandom(60, 40, density=0.2, random_state=622, format='csr')
    c = rng.uniform(-1, 1, 40)
    kw = dict(A_ub=A, b_ub=rng.uniform(1, 2, 60), bounds=[(0, 1)] * 40, method='highs')
    h0 = lp_memo.STATS['hits']
    r1 = lp_memo.linprog(c, **kw)
    r2 = lp_memo.linprog(c.copy(), **dict(kw, A_ub=A.copy()))
    check('the same LP asked again: a hit, the same answer', lp_memo.STATS['hits'] == h0 + 1
          and np.array_equal(r1.x, r2.x) and r1.fun == r2.fun)
    r2.x[:] = -7
    r3 = lp_memo.linprog(c, **kw)
    check('the answer handed back is a copy', np.array_equal(r3.x, r1.x))
    c2 = c.copy()
    c2[3] = np.nextafter(c2[3], 2.0)
    lp_memo.linprog(c2, **kw)
    check('one value changed by an ulp: a miss', lp_memo.STATS['hits'] == h0 + 2)
    # (whole_geo's solve of the dual: its answer -- duals and a basis, arrays in a tuple -- kept and handed back alike)
    h1 = lp_memo.STATS['hits']
    k = lp_memo.key('highs_dual', c, A, kw['b_ub'], None)
    a = lp_memo.solved(k, lambda: (c * 2, c * 3, (np.arange(4), np.arange(3))))
    b = lp_memo.solved(lp_memo.key('highs_dual', c.copy(), A.copy(), kw['b_ub'].copy(), None), lambda: None)
    check('an answer of arrays in a tuple: a hit, the same arrays', lp_memo.STATS['hits'] == h1 + 1 and b is not None
          and np.array_equal(a[0], b[0]) and np.array_equal(a[2][0], b[2][0]))
    # (the many small ones of the stages after it drive none of another kind out)
    lp_memo.solved('dear', lambda: 7, 'lp_lazy')
    for i in range(2 * lp_memo.MAX):
        lp_memo.linprog(np.array([1.0 + i, 1.0]), A_ub=np.array([[-1.0, -1.0]]), b_ub=[-1.0], bounds=[(0, None)] * 2, method='highs')
    check(f'an answer of one kind stands after {2 * lp_memo.MAX} of another', lp_memo.held('dear', 'lp_lazy') and lp_memo.solved('dear', None, 'lp_lazy') == 7 and not lp_memo.held('dear')
          and len(lp_memo._MEMO[None]) == lp_memo.MAX)

def _part(text):
    i, _, n = text.partition('/')
    try:
        i, n = int(i), int(n)
    except ValueError:
        raise SystemExit(f'--part wants I/N, got {text!r}')
    if not 0 <= i < n:
        raise SystemExit(f'--part {text}: need 0 <= I < N')
    return i, n


#: the units `--part I/N` deals out, every N-th from the I-th
UNITS = [lambda: (test_cage(), test_lp_memo()),
         lambda: test_far_cage(['every net'], one_call=False),
         lambda: test_far_cage(['half the nets'], one_call=True)]

if __name__ == '__main__':
    if '--part' in sys.argv:
        i, n = _part(sys.argv[sys.argv.index('--part') + 1])
        units = UNITS[i::n]
        if not units:
            print('part is EMPTY -- nothing to run, asserting nothing')
            sys.exit(0)
        for unit in units:
            unit()
    else:
        test_cage()
        test_far_cage()
        test_lp_memo()
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
    if BAD:
        print('FAILED: ' + str(len(BAD)))
        sys.exit(1)
