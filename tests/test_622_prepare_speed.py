#!/usr/bin/env python3
"""The group's ends model is built and prepared faster with the same answers (awx/ghit.py + its compiled library,
awx/group_ends.py: drop_hits, array_rows, the prepare's questions; awx/relayer.py: clashes).

  python3 tests/test_622_prepare_speed.py

1. joint_escape._hit COMPILED (ghit over grid_router's PrepHits, rust_router/src/prep_geom.rs): two options' copper
   that cannot both be laid, asked of a store of pieces many at a time. Every answer must be the Python's -- the
   module takes CPython's own hypot where the Python takes math.hypot and the C library's where it takes np.hypot --
   on pieces of two nets and of one (shared vias, own balls' disks), and with a run on no one layer yet read on a
   tie's layer;
2. CPython's math.hypot, as the module computes it (grid_router.prep_hypot), bit for bit;
3. relayer.clashes asks a run only of the copper within the rule of its box: its ban, its sep and the copper its `why`
   names first are the ones asking every segment and pad gives (a reference here, the whole layer each time);
4. the prepare asks the whole model's question AFTER the first tiers' (no thread beside it): a state on the first
   tiers asks nothing more, and a refusal there is named by the same question as before.
"""
import ast
import math
import os
import random
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)
try:
    import numpy as np
except ImportError:
    print('SKIP: numpy is not installed')
    sys.exit(77)

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


import ghit  # noqa: E402  (grid_router's PrepHits: a module without it stops here, naming it)
import joint_escape as je  # noqa: E402

rng = random.Random(622)
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
SZ = {'tw': 0.0889, 'cl': 0.09, 'h2h': 0.25, 'd_seg': 0.0889 + 0.09, 'r_home': 0.3, 'grow': 0.5}


def pt(q=None):
    if q:       # (on a grid, where the ties are)
        return (round(rng.uniform(0, 3) / q) * q, round(rng.uniform(0, 3) / q) * q)
    return (rng.uniform(0, 3), rng.uniform(0, 3))


def piece(net, q=None):
    legs = []
    for _ in range(rng.randint(0, 4)):
        a = pt(q)
        b = (a[0] + rng.uniform(-0.8, 0.8), a[1] + rng.uniform(-0.8, 0.8)) if not q else \
            (a[0] + rng.choice([-1, 0, 1]) * 0.4, a[1] + rng.choice([-1, 0, 1]) * 0.4)
        legs.append((a, b, rng.choice(LAYERS + [je.RUN])))
    vias = [(pt(q), rng.choice([0.15, 0.2]), rng.choice([0.075, 0.1])) for _ in range(rng.randint(0, 2))]
    balls = [pt(q) for _ in range(rng.randint(0, 2))]
    return je.Piece(net, legs, vias, balls)


# ---- 1. the compiled copper test against the Python's
H = ghit.Hits(SZ)
pairs = []
for n in range(6000):
    q = 0.05 if n % 3 == 0 else None
    P, Q = piece(1, q), piece(rng.choice([1, 2]), q)
    if n % 7 == 0 and P.vias:
        # (one net's two vias at one site and size: one via, shared)
        Q = je.Piece(Q.net, Q.legs, list(Q.vias) + [P.vias[0]], Q.balls)
    pairs.append((P, Q, P.net == Q.net, rng.choice([None, None, 'F.Cu', 'In1.Cu'])))
got = H.hits(pairs)
want = []
for P, Q, same, L_ in pairs:
    if L_ is not None:
        Q = je.Piece(Q.net, [(a_, b_, L_ if Lg == je.RUN else Lg) for a_, b_, Lg in Q.legs], Q.vias, Q.balls)
    want.append(je._hit(P, Q, same, SZ))
nd = sum(1 for g, w in zip(got, want) if g != w)
check(f'the compiled copper test answers as the Python does on {len(pairs)} pairs (two nets and one, shared vias, '
      f'runs read on a tie\'s layer)', nd == 0, f'{nd} differ')
check('...and the pairs asked are of both answers (some hit, some clear)', 0 < sum(want) < len(want),
      f'{sum(want)} of {len(want)} hit')
check('...one net\'s pairs among them, both answers', len({w for (_P, _Q, s, _L), w in zip(pairs, want) if s}) == 2)

# ---- 2. CPython's hypot, bit for bit
import grid_router  # noqa: E402  (on the path ghit put it on)
nh = 0
for _ in range(200000):
    x, y = rng.uniform(-5, 5), rng.uniform(-5, 5)
    if rng.random() < 0.3:
        x, y = round(x / 0.05) * 0.05 - round(y / 0.05) * 0.05, round(y / 0.025) * 0.025
    if grid_router.prep_hypot(x, y) != math.hypot(x, y):
        nh += 1
check('the module\'s hypot is CPython\'s math.hypot, bit for bit, on 200000 pairs', nh == 0, f'{nh} differ')

# ---- 3. relayer.clashes against asking every segment and pad of the layer
import relayer  # noqa: E402
import pairs as _pairs  # noqa: E402


def clashes_all(pcb, runs, layers, clear, why=None):
    """relayer.clashes as it was: every run against every segment and pad of each layer"""
    from net_queries import KICAD_DRC_EPSILON_MM
    SLACK, seg_seg_dist = relayer.SLACK, relayer.seg_seg_dist
    home = {k: {s.layer for s in segs} for k, (_n, segs) in runs.items()}
    moving = {id(s) for _nids, segs in runs.values() for s in segs}
    arr = lambda segs: (np.array([(s.start_x, s.start_y) for s in segs], float).reshape(-1, 2),   # noqa: E731
                        np.array([(s.end_x, s.end_y) for s in segs], float).reshape(-1, 2),
                        np.array([s.width / 2 for s in segs], float))
    R = {k: arr(segs) for k, (_n, segs) in runs.items()}
    RN = {k: np.array([s.net_id for s in segs]) for k, (_n, segs) in runs.items()}
    ban, sep = {}, []
    for L in layers:
        fixed = [s for s in pcb.segments if s.layer == L and id(s) not in moving]
        pads = [p for fp in pcb.footprints.values() for p in fp.pads
                if (L in p.layers or '*.Cu' in p.layers) and p.pad_type != 'np_thru_hole']
        for k, (nids, _segs) in runs.items():
            a0, a1, ah = R[k]
            an = RN[k]
            sl_ = SLACK if L in home[k] else KICAD_DRC_EPSILON_MM
            oth = [s for s in fixed if not (len(nids) == 1 and s.net_id in nids)]
            b0, b1, bh = arr(oth)
            foreign = an[:, None] != np.array([s.net_id for s in oth])[None, :]
            close_ = ((seg_seg_dist(a0, a1, b0, b1) < ah[:, None] + bh[None, :] + clear - sl_) & foreign) \
                if len(oth) else None
            hit = close_ is not None and bool(close_.any())
            if hit and why is not None:
                i_, j_ = (int(v_) for v_ in np.argwhere(close_)[0])
                o_ = oth[j_]
                g_ = float(seg_seg_dist(a0[i_:i_ + 1], a1[i_:i_ + 1], b0[j_:j_ + 1], b1[j_:j_ + 1])[0][0])
                why[(k, L)] = (f'segment {getattr(pcb.nets.get(o_.net_id), "name", None) or o_.net_id} '
                               f'({o_.start_x:.2f},{o_.start_y:.2f})-({o_.end_x:.2f},{o_.end_y:.2f}) w {o_.width:.3f}; '
                               f'run ({a0[i_][0]:.2f},{a0[i_][1]:.2f})-({a1[i_][0]:.2f},{a1[i_][1]:.2f}); centre gap '
                               f'{g_:.3f} < {ah[i_] + bh[j_] + clear - sl_:.3f}')
            for p in pads:
                if hit:
                    break
                own = an == p.net_id
                if own.all():
                    continue
                hx, hy, t_ = p.size_x / 2, p.size_y / 2, _pairs.pad_tilt(p)
                cr = min(_pairs.pad_corner_radius(p), hx, hy)
                r0 = np.stack(_pairs.into_pad(a0[:, 0] - p.global_x, a0[:, 1] - p.global_y, t_), axis=1)
                r1 = np.stack(_pairs.into_pad(a1[:, 0] - p.global_x, a1[:, 1] - p.global_y, t_), axis=1)
                c = [(-hx + cr, -hy + cr), (hx - cr, -hy + cr), (hx - cr, hy - cr), (-hx + cr, hy - cr)]
                e0, e1 = np.array(c, float), np.array(c[1:] + c[:1], float)
                inside = ((_pairs.pad_distance(r0[:, 0], r0[:, 1], hx, hy, cr) <= 0) & ~own).any()
                hit = bool(inside or ((seg_seg_dist(r0, r1, e0, e1) - cr < ah[:, None] + clear - sl_).any(axis=1)
                                      & ~own).any())
                if hit and why is not None:
                    why[(k, L)] = (f'pad {p.component_ref}.{p.pad_number} {p.net_name or ""}'.rstrip()
                                   + f' at ({p.global_x:.2f},{p.global_y:.2f}) {p.size_x:.2f}x{p.size_y:.2f}'
                                   + ('; the run ends inside it' if inside else ''))
            if hit:
                ban.setdefault(k, set()).add(L)
    ks = sorted(runs)
    for i, k1 in enumerate(ks):
        for k2 in ks[i + 1:]:
            if runs[k1][0] & runs[k2][0]:
                continue
            (a0, a1, ah), (b0, b1, bh) = R[k1], R[k2]
            sl_ = SLACK if home[k1] & home[k2] else KICAD_DRC_EPSILON_MM
            if (seg_seg_dist(a0, a1, b0, b1) < ah[:, None] + bh[None, :] + clear - sl_).any():
                sep.append((k1, k2))
    return ban, sep


def seg(x0, y0, x1, y1, L, nid, w=0.1):
    return types.SimpleNamespace(start_x=x0, start_y=y0, end_x=x1, end_y=y1, layer=L, net_id=nid, width=w)


nb = nw = 0
for t in range(40):
    W = rng.uniform(3, 30)          # (boards small and large: a run near some copper, far from the rest)
    segs = [seg(*(rng.uniform(0, W) for _ in range(2)), *(rng.uniform(0, W) for _ in range(2)),
                rng.choice(LAYERS[:2]), rng.randint(1, 8), rng.choice([0.1, 0.127, 0.2])) for _ in range(150)]
    fps = {}
    for f in range(30):
        x, y = rng.uniform(0, W), rng.uniform(0, W)
        fps[f'P{f}'] = types.SimpleNamespace(pads=[types.SimpleNamespace(
            global_x=x + 0.5 * j, global_y=y, size_x=rng.uniform(0.2, 0.8), size_y=rng.uniform(0.2, 0.8),
            layers=[rng.choice(LAYERS[:2] + ['*.Cu'])], pad_type=rng.choice(['smd', 'thru_hole', 'np_thru_hole']),
            net_id=rng.randint(0, 8), rect_rotation=rng.choice([0.0, 0.0, 45.0, 30.0]), component_ref=f'P{f}',
            pad_number=str(j), net_name=f'N{j}', shape=rng.choice(['rect', 'roundrect', 'circle', 'oval']),
            roundrect_rratio=0.25) for j in range(2)])
    runs = {}
    for k in range(8):
        x, y = rng.uniform(0, W), rng.uniform(0, W)
        ss = [seg(x, y, x + rng.uniform(-1, 1), y + rng.uniform(-1, 1), rng.choice(LAYERS[:2]), 20 + k, 0.1)]
        if k % 3 == 0:          # (a pair's two legs)
            ss.append(seg(x + 0.2, y, x + 0.2 + rng.uniform(-1, 1), y + rng.uniform(-1, 1), ss[0].layer, 40 + k, 0.1))
        runs[f'r{k}'] = ({s.net_id for s in ss}, ss)
    pcb = types.SimpleNamespace(segments=segs + [s for _n, ss in runs.values() for s in ss], footprints=fps,
                                nets={i: types.SimpleNamespace(name=f'N{i}') for i in range(50)})
    w1, w2 = {}, {}
    a = relayer.clashes(pcb, runs, LAYERS[:2], 0.09, why=w1)
    b = clashes_all(pcb, runs, LAYERS[:2], 0.09, why=w2)
    nb += sum(len(v) for v in b[0].values())
    nw += len(w2)
    if a != b or w1 != w2:
        check(f'clashes on board {t}: as asking every segment and pad', False, (a, b))
        break
else:
    check('relayer.clashes answers as asking every segment and pad does (ban, sep, the copper `why` names) on 40 '
          'boards', True)
check('...and the boards asked hold bans (the question is not empty)', nb > 0 and nw > 0, (nb, nw))

# ---- 4. the whole model's question after the first tiers', not beside
src = open(os.path.join(ROOT, 'awx', 'group_ends.py'), encoding='utf-8').read()
tree = ast.parse(src)
threads = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and getattr(n.func, 'attr', '') == 'Thread'
           and any(getattr(kw.value, 'id', '') == 'ask_whole' for kw in n.keywords)]
check('the prepare starts no thread for the whole model\'s question (asked in turn)', not threads)
check('...and asks it only where the first tiers have no state',
      "if narrow_vals is None:\n                # (THE WHOLE MODEL'S QUESTION, after the first tiers'" in src)

print(f'{N[0] - len(BAD)} of {N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
sys.exit(1 if BAD else 0)
