#!/usr/bin/env python3
"""The lanes stage's exact speedups give the answers they replace (awx/route_bus.py: _caged, grid_router.cage_test;
awx/lp_memo.py: the LPs of whole_geo, whole_embed and whole_polish).

  python3 tests/test_622_lanes_speed.py

1. THE CAGE TEST compiled: every verdict the Python raster gave (placement.reachability's slack field per layer, the
   own copper's islands and the free room's labelled and joined -- the test keeps that code as its reference) is the
   compiled one's. On a bus fixture's largest array, with copper strewn over it from a fixed seed (tracks of every
   width on every layer, vias, a rule area no track crosses, the board's own tilted pads and drills): each ball against
   three wall sets and three rungs, by _caged_on (a crop's arrays built once) and by _caged on a _walls copy, and some
   balls must come out caged and some free, or the test proves nothing.
2. THE LP MEMO: the same LP asked again in a process is answered as it was -- a hit, the very values -- and a copy (the
   caller may write to it); one value changed by an ulp is a miss; an answer of arrays in a tuple (whole_geo's duals
   and basis) is kept and handed back alike.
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


def caged_ref(pcb, pad, track, via, clearance):
    """the cage test as the Python ran it before it was compiled (route_bus._caged, word for word)"""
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
            got = set(rb._caged_on(pcb, {ref: [q.pad_number for q in asked]}, fixed, rung))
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

if __name__ == '__main__':
    test_cage()
    test_lp_memo()
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
    if BAD:
        print('FAILED: ' + str(len(BAD)))
        sys.exit(1)
