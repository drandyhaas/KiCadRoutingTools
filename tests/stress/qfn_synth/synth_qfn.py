#!/usr/bin/env python3
"""synth_qfn.py OUT.kicad_pcb --family F --order MODE [--seed N] [--multi M] [--fill X]

A DIVERSE QFN escape bench: one QFN of family F in the middle of a 60 mm board, every signal pin
going to a destination round it in an ORDER that is the dial, its supply pins decoupled by 0402s,
the board's layers and sizes from the family. Families vary everything a QFN lattice fanout must
read off the part rather than assume:

  pitch 0.4 / 0.5 / 0.65; pins per face (square and RECTANGULAR bodies); pad length and width;
  exposed pad large / small / none, its net ground or none; supply-pin layout (scattered, at the
  corners, adjacent pairs, clustered on one face, many); a rail net with its own cap; no-connect
  pins; decaps near or far; 2 / 4 / 6 / 8 copper layers (every family also as '<family>L4', 'L6' and 'L8');
  rules fine / standard / coarse. (Pours are laid by qfn_bench.py's planes step, from the family's `pours`.)

ORDER modes (where each signal's destination stands):
  same       each destination straight out of its pin, on two square rings round the part
  reverse    each face's destinations in the reverse of its pins' order
  shuffle    each face's destinations shuffled among its own pins (seed)
  wrap:F     a fraction F of the nets go to another face than their pin's (seed)
  random     every destination anywhere round the part (seed)
  conn:K     the destinations are the pins of K fine-pitch connectors on random sides (seed), the
             nets dealt to them at random: nets from every face meet on one side
  mixed      half the nets to one connector (seed), the rest on the rings in shuffle order

Writes OUT, a sibling .kicad_pro at the family's sizes, and OUT.json (the bench spec: supply nets,
pour plan, route sizes and layers, the QFN's ref) for the runner (qfn_bench.py). Prints crossings_asked: the
fewest pin-pair order flips between the pins round the part and the destinations round it.
"""
import argparse, json, math, random

CX, CY = 30.0, 30.0
W, H = 60.0, 60.0
LAYER_IDS = {2: [('F.Cu', 0), ('B.Cu', 2)],
             4: [('F.Cu', 0), ('In1.Cu', 4), ('In2.Cu', 6), ('B.Cu', 2)],
             6: [('F.Cu', 0), ('In1.Cu', 4), ('In2.Cu', 6), ('In3.Cu', 8), ('In4.Cu', 10), ('B.Cu', 2)],
             8: [('F.Cu', 0), ('In1.Cu', 4), ('In2.Cu', 6), ('In3.Cu', 8), ('In4.Cu', 10), ('In5.Cu', 12), ('In6.Cu', 14), ('B.Cu', 2)]}
RULES = {  # clearance, track, via, drill, edge
    'fine': (0.1, 0.1, 0.4, 0.2),
    'std': (0.15, 0.2, 0.5, 0.2),
    'coarse': (0.2, 0.25, 0.6, 0.3),
}
# --- the families. nx: pins on the north and south faces, ny: on the west and east faces; body bx x by;
# pad (len, width, overhang past the body); ep (w, h) or None; ep_net; supply: layout name; layers; rules;
# pours: [(net, layer)]; rail: a second supply net with 2 pins on the part and no pour
FAMILIES = {
    # a 0.4 mm QFN-56 7x7 with a 3.2 EP, its supply pins laid by a generic pattern
    'q56p4': dict(nx=14, ny=14, bx=7.0, by=7.0, p=0.4, pad=(0.875, 0.2, 0.375), ep=(3.2, 3.2), ep_net='GND',
                  supply='scatter', n_supply=8, rail=True, nc=1, layers=4, rules='std',
                  pours=[('GND', 'In1.Cu'), ('+3V3', 'In2.Cu')], caps='near'),
    # a 0.5 mm QFN-32 5x5, supply at the faces' ends, two layers with ground poured on the far side
    'q32p5': dict(nx=8, ny=8, bx=5.0, by=5.0, p=0.5, pad=(0.8, 0.25, 0.4), ep=(3.45, 3.45), ep_net='GND',
                  supply='corners', n_supply=4, rail=False, nc=0, layers=2, rules='std',
                  pours=[('GND', 'B.Cu')], caps='near'),
    # a 0.5 mm QFN-48 7x7 with a LARGE 5.6 EP: the inner ring is too narrow for a via
    'q48p5bigep': dict(nx=12, ny=12, bx=7.0, by=7.0, p=0.5, pad=(0.8, 0.25, 0.4), ep=(5.6, 5.6), ep_net='GND',
                       supply='pairs', n_supply=8, rail=True, nc=2, layers=4, rules='std',
                       pours=[('GND', 'In1.Cu'), ('+3V3', 'In2.Cu')], caps='far'),
    # a 0.5 mm QFN-64 9x9, supply pairs on every face, ground on one inner layer only
    'q64p5': dict(nx=16, ny=16, bx=9.0, by=9.0, p=0.5, pad=(0.8, 0.25, 0.4), ep=(7.15, 7.15), ep_net='GND',
                  supply='pairs', n_supply=8, rail=True, nc=0, layers=4, rules='std',
                  pours=[('GND', 'In1.Cu')], caps='near'),
    # a 0.65 mm QFN-20 5x5, coarse rules, two layers, no pour at all
    'q20p65': dict(nx=5, ny=5, bx=5.0, by=5.0, p=0.65, pad=(0.75, 0.3, 0.375), ep=(3.1, 3.1), ep_net='GND',
                   supply='corners', n_supply=3, rail=False, nc=0, layers=2, rules='coarse', pours=[], caps='near'),
    # a RECTANGULAR 0.5 mm QFN-38 5x7 (9 a long face... 10 / 9), supply clustered on one face
    'q38rect': dict(nx=9, ny=10, bx=5.0, by=7.0, p=0.5, pad=(0.75, 0.25, 0.375), ep=(3.1, 5.1), ep_net='GND',
                    supply='cluster', n_supply=6, rail=True, nc=1, layers=4, rules='std',
                    pours=[('GND', 'In1.Cu'), ('+3V3', 'In2.Cu')], caps='near'),
    # a 0.4 mm QFN-68 8x8, many supply pins, six layers, two ground pours and a power pour
    'q68p4': dict(nx=17, ny=17, bx=8.0, by=8.0, p=0.4, pad=(0.8, 0.2, 0.35), ep=(5.2, 5.2), ep_net='GND',
                  supply='many', n_supply=14, rail=True, nc=2, layers=6, rules='fine',
                  pours=[('GND', 'In1.Cu'), ('+3V3', 'In2.Cu'), ('GND', 'In4.Cu')], caps='near'),
    # a 0.4 mm QFN-40 5x5, tight, fine rules, ground poured on one inner layer
    'q40p4': dict(nx=10, ny=10, bx=5.0, by=5.0, p=0.4, pad=(0.8, 0.2, 0.4), ep=(3.5, 3.5), ep_net='GND',
                  supply='scatter', n_supply=6, rail=False, nc=1, layers=4, rules='fine',
                  pours=[('GND', 'In1.Cu')], caps='far'),
    # a 0.5 mm QFN-20 4x4 with NO exposed pad, two layers
    'q20noep': dict(nx=5, ny=5, bx=4.0, by=4.0, p=0.5, pad=(0.8, 0.25, 0.4), ep=None, ep_net=None,
                    supply='pairs', n_supply=4, rail=False, nc=0, layers=2, rules='std',
                    pours=[('GND', 'B.Cu')], caps='near'),
    # a 0.5 mm QFN-48 7x7 whose EP carries NO net (thermal only): ground comes on pins
    'q48epnc': dict(nx=12, ny=12, bx=7.0, by=7.0, p=0.5, pad=(0.8, 0.25, 0.4), ep=(4.1, 4.1), ep_net=None,
                    supply='pairs', n_supply=10, rail=False, nc=0, layers=4, rules='std',
                    pours=[('GND', 'In1.Cu'), ('+3V3', 'In2.Cu')], caps='near'),
    # --- more diversity ---
    # a tiny 0.4 mm QFN-28 4x4, fine rules, two layers, no pour
    'q28p4': dict(nx=7, ny=7, bx=4.0, by=4.0, p=0.4, pad=(0.7, 0.2, 0.35), ep=(2.6, 2.6), ep_net='GND',
                  supply='corners', n_supply=4, rail=False, nc=0, layers=2, rules='fine', pours=[], caps='near'),
    # a big 0.4 mm QFN-76 9x9 at STANDARD rules (a long fan at a fine pitch), scattered supply, a rail
    'q76p4': dict(nx=19, ny=19, bx=9.0, by=9.0, p=0.4, pad=(0.8, 0.2, 0.4), ep=(6.2, 6.2), ep_net='GND',
                  supply='scatter', n_supply=12, rail=True, nc=2, layers=4, rules='std',
                  pours=[('GND', 'In1.Cu'), ('+3V3', 'In2.Cu')], caps='near'),
    # a 0.5 mm QFN-36 6x6 whose EP has no net, six layers, ground and power poured apart, caps far
    'q36p5': dict(nx=9, ny=9, bx=6.0, by=6.0, p=0.5, pad=(0.8, 0.25, 0.4), ep=(4.1, 4.1), ep_net=None,
                  supply='pairs', n_supply=8, rail=False, nc=0, layers=6, rules='std',
                  pours=[('GND', 'In1.Cu'), ('+3V3', 'In3.Cu')], caps='far'),
    # a 0.65 mm QFN-32 7x7, coarse rules, supply clustered on one face, ground poured on one inner layer
    'q32p65': dict(nx=8, ny=8, bx=7.0, by=7.0, p=0.65, pad=(0.75, 0.35, 0.375), ep=(4.7, 4.7), ep_net='GND',
                   supply='cluster', n_supply=5, rail=True, nc=1, layers=4, rules='coarse',
                   pours=[('GND', 'In1.Cu')], caps='near'),
    # a 0.4 mm QFN-48 6x6 on TWO layers (ground poured on the far side), many supply pins, fine rules
    'q48p4': dict(nx=12, ny=12, bx=6.0, by=6.0, p=0.4, pad=(0.8, 0.2, 0.4), ep=(4.2, 4.2), ep_net='GND',
                  supply='many', n_supply=10, rail=True, nc=0, layers=2, rules='fine',
                  pours=[('GND', 'B.Cu')], caps='near'),
}
# LAYER VARIANTS: every family again on 4, 6 and 8 copper layers (name + 'L<n>'), its pours moved inside: ground on
# the first inner layer where the family pours ground, power on the second-to-last inner where it pours power
for _n, _f in list(FAMILIES.items()):
    for _L in (4, 6, 8):
        if _L == _f['layers']:
            continue
        _nets = {n_ for n_, _l in _f['pours']}
        _p = ([('GND', 'In1.Cu')] if 'GND' in _nets else []) + ([('+3V3', f'In{_L - 2}.Cu')] if '+3V3' in _nets else [])
        FAMILIES[f'{_n}L{_L}'] = dict(_f, layers=_L, pours=_p)
# PAIR FAMILIES: a family again with `pairs` differential pairs (name + 'dp'): each two signal pins side by side, named
# DP<i>_P / DP<i>_N, going together to one destination -- a part of two pads on the rings or two pads of one connector
# row -- in an order of their own, of a net class (DIFF) with its own width and gap (PAIR_RULES). The rest of the bench
# is the family's own (its generator seeded by the family's name)
PAIR_RULES = {'fine': (0.1, 0.12), 'std': (0.15, 0.2), 'coarse': (0.25, 0.25)}     # (width, gap)
for _n, _k in (('q32p5', 3), ('q56p4', 4), ('q20p65', 2), ('q32p65', 3), ('q36p5', 3), ('q68p4', 5), ('q40p4', 3),
               ('q48p4', 4), ('q64p5', 4), ('q56p4L6', 4)):
    FAMILIES[_n + 'dp'] = dict(FAMILIES[_n], pairs=_k, rng=_n)


class B:
    def __init__(self, layers):
        self.nets = ['']; self.items = []; self.n = 0; self.layers = layers
        self.rects = []      # every pad placed: (x0, y0, x1, y1) on the board

    def uid(self):
        self.n += 1; return '00000000-0000-4000-8000-%012d' % self.n

    def net(self, name):
        if name not in self.nets: self.nets.append(name)
        return self.nets.index(name)

    def fp(self, ref, name, x, y, pads):
        """pads: (num, lx, ly, sx, sy, net) SMD on F.Cu"""
        out = ['  (footprint "%s" (layer "F.Cu") (uuid "%s") (at %s %s)' % (name, self.uid(), r(x), r(y)),
               '    (property "Reference" "%s" (at 0 -2 0) (layer "F.SilkS") (uuid "%s")\n'
               '      (effects (font (size 0.5 0.5) (thickness 0.1))))' % (ref, self.uid())]
        for num, lx, ly, sx, sy, net in pads:
            if ref != 'U1':
                self.rects.append((x + lx - sx / 2, y + ly - sy / 2, x + lx + sx / 2, y + ly + sy / 2))
            nn = ('(net %d "%s") ' % (self.net(net), net)) if net else ''
            out.append('    (pad "%s" smd rect (at %s %s) (size %s %s) (layers "F.Cu" "F.Mask" "F.Paste") %s(uuid "%s"))'
                       % (num, r(lx), r(ly), r(sx), r(sy), nn, self.uid()))
        out.append('  )')
        self.items.append('\n'.join(out))

    def text(self):
        lay = ' '.join('(%d "%s" signal)' % (i, l) for l, i in self.layers)
        out = ['(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n'
               '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
               '  (layers %s (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (13 "F.Paste" user) (25 "Edge.Cuts" user))\n'
               '  (setup (pad_to_mask_clearance 0))' % lay]
        out += ['  (net %d "%s")' % (i, n) for i, n in enumerate(self.nets)]
        out += self.items
        out.append('  (gr_rect (start 0 0) (end %s %s) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) (uuid "%s"))'
                   % (W, H, self.uid()))
        return '\n'.join(out) + '\n)\n'


def r(v): return ('%.4f' % v).rstrip('0').rstrip('.')


def perim_xy(x, y, D):
    """arc length along a square of half-size D, clockwise from its NE corner (y down: east side first), of
    the point where the ray from the centre through (x, y) meets it"""
    t = D / max(abs(x), abs(y), 1e-9); px, py = x * t, y * t
    if px >= D - 1e-9 and abs(py) <= D: return py + D
    if py >= D - 1e-9: return 2 * D + (D - px)
    if px <= -D + 1e-9: return 4 * D + (D - py)
    return 6 * D + (px + D)


def at(s, D):
    """(x, y, outward unit) of arc length s on the square of half-size D"""
    s %= 8 * D
    if s < 2 * D: return D, s - D, (1, 0)
    if s < 4 * D: return D - (s - 2 * D), D, (0, 1)
    if s < 6 * D: return -D, D - (s - 4 * D), (-1, 0)
    return (s - 6 * D) - D, -D, (0, -1)


def qfn_pins(f):
    """[(num, x, y, sx, sy, face)] in KiCad's order: pin 1 at the top of the west face going down (counter-
    clockwise round the part, y down), then the south face west to east, the east face south to north, the
    north face east to west"""
    plen, pw, over = f['pad']
    out = []; k = 0
    hx, hy = f['bx'] / 2, f['by'] / 2
    cw = hx + over - plen / 2; ch = hy + over - plen / 2
    for face, n, along in (('W', f['ny'], 'y'), ('S', f['nx'], 'x'), ('E', f['ny'], 'y'), ('N', f['nx'], 'x')):
        offs = [(i - (n - 1) / 2) * f['p'] for i in range(n)]
        if face in ('E', 'N'): offs = offs[::-1]
        for o in offs:
            k += 1
            if face == 'W': out.append((k, -cw, o, plen, pw, face))
            elif face == 'E': out.append((k, cw, o, plen, pw, face))
            elif face == 'S': out.append((k, o, ch, pw, plen, face))
            else: out.append((k, o, -ch, pw, plen, face))
    return out


def supply_layout(f, pins, rnd):
    """{pin number: kind} for the supply pins ('pwr', 'gnd', 'rail', 'nc'); the rest are signals"""
    n = len(pins); kind = {}
    faces = {}
    for p in pins: faces.setdefault(p[5], []).append(p[0])
    gnd_on_pins = f['ep_net'] != 'GND'
    want = f['n_supply']
    L = f['supply']
    if L == 'scatter':
        cand = rnd.sample(range(1, n + 1), want)
        picks = [(c, 'pwr') for c in cand]
        if gnd_on_pins: picks = [(c, 'pwr' if i % 2 else 'gnd') for i, c in enumerate(cand)]
    elif L == 'corners':
        ends = []
        for fc in 'WSEN': ends += [faces[fc][0], faces[fc][-1]]
        picks = [(c, 'pwr' if (i % 2 == 0 or not gnd_on_pins) else 'gnd') for i, c in enumerate(ends[:want])]
    elif L == 'pairs':
        picks = []
        per = max(1, want // 4 // 2)
        for fc in 'WSEN':
            pins_f = faces[fc]; m = len(pins_f)
            for j in range(per):
                c = pins_f[(m // 2 - per + 2 * j) % m]
                picks += [(c, 'pwr'), (c + 1 if c + 1 <= n else c - 1, 'gnd' if gnd_on_pins else 'pwr')]
        picks = picks[:max(want, 2)]
    elif L == 'cluster':
        fc = rnd.choice('WSEN'); pins_f = faces[fc]; s = rnd.randrange(0, max(1, len(pins_f) - want))
        picks = [(c, 'pwr' if (i % 2 == 0 or not gnd_on_pins) else 'gnd') for i, c in enumerate(pins_f[s:s + want])]
    elif L == 'many':
        step = max(2, n // want)
        picks = [(c, 'pwr' if (i % 2 == 0 or not gnd_on_pins) else 'gnd')
                 for i, c in enumerate(range(1 + rnd.randrange(step), n + 1, step))][:want]
    else:
        raise SystemExit('unknown supply layout ' + L)
    for c, k in picks: kind[c] = k
    free = [p[0] for p in pins if p[0] not in kind]
    if f['rail']:
        a = rnd.choice(free); b = rnd.choice([c for c in free if abs(c - a) > n // 4] or free)
        kind[a] = kind[b] = 'rail'
    free = [p[0] for p in pins if p[0] not in kind]
    for c in rnd.sample(free, f['nc']): kind[c] = 'nc'
    return kind


def choose_pairs(f, pins, kind, prnd):
    """DIFF PAIRS: f['pairs'] of them, each two signal pins side by side on one face (no two pairs abutting), its P on
    either pin -- [(leader pin, follower pin, the leader is P)], the leader the lower pin"""
    face = {p[0]: p[5] for p in pins}
    sig = [p[0] for p in pins if kind.get(p[0], 'sig') == 'sig']
    cand = [(a, b_) for a, b_ in zip(sig, sig[1:]) if b_ == a + 1 and face[a] == face[b_]]
    prnd.shuffle(cand)
    out, used = [], set()
    for a, b_ in cand:
        if len(out) >= f.get('pairs', 0):
            break
        if {a - 1, a, b_, b_ + 1} & used:
            continue
        used |= {a, b_}
        out.append((a, b_, prnd.random() < 0.5))
    return sorted(out)


def build(family, order, seed=0, multi=0, fill=0.0):
    f = FAMILIES[family]
    rnd = random.Random(seed * 1000 + sum(map(ord, f.get('rng', family))))
    layers = LAYER_IDS[f['layers']]
    clr, trk, via, drill = RULES[f['rules']]
    b = B(layers)
    pins = qfn_pins(f)
    kind = supply_layout(f, pins, rnd)
    NET = {'pwr': '+3V3', 'gnd': 'GND', 'rail': 'VCORE', 'nc': ''}
    # (the pairs, chosen on a generator of their own: the rest of the bench is its sibling's without pairs)
    prnd = random.Random(seed * 7919 + sum(map(ord, family)) + 1)
    pairs = choose_pairs(f, pins, kind, prnd) if f.get('pairs') else []
    rename = {}
    for i_, (a, b_, a_p) in enumerate(pairs):
        rename[a], rename[b_] = (f'DP{i_}_P', f'DP{i_}_N') if a_p else (f'DP{i_}_N', f'DP{i_}_P')
    qpads = []; sig = []
    for num, x, y, sx, sy, face in pins:
        k = kind.get(num, 'sig')
        net = rename.get(num) or NET.get(k, 'S%02d' % num)
        qpads.append((str(num), x, y, sx, sy, net))
        if k == 'sig': sig.append(dict(num=num, x=x, y=y, face=face, net=net, a=math.atan2(y, x)))
    if f['ep']:
        qpads.append((str(len(pins) + 1), 0, 0, f['ep'][0], f['ep'][1], f['ep_net'] or ''))
    b.fp('U1', 'Package_DFN_QFN:QFN-%d_synth' % len(pins), CX, CY, qpads)
    # --- destination rings, scaled to the part: the inner ring a few mm past the body, the outer one past that
    # (past the pads' outer ends, the decaps' band, then a 0603 standing radially)
    half = max(f['bx'], f['by']) / 2
    cap_out = 2.2 if f['caps'] == 'near' else 3.6
    d1 = half + f['pad'][2] + cap_out + 1.9 + rnd.uniform(0, 0.4); d2 = d1 + 2.8
    gap = 1.8
    for q in sig: q['t'] = q['a']
    sides = {}
    for q in sig: sides.setdefault(q['face'], []).append(q)
    conn = []          # nets going to connectors: [(side, [nets])]
    ring_sig = sig
    if order == 'reverse':
        for qs in sides.values():
            angs = [q['a'] for q in qs]
            for q, t in zip(qs, angs[::-1]): q['t'] = t
    elif order == 'shuffle':
        for qs in sides.values():
            angs = [q['a'] for q in qs]; rnd.shuffle(angs)
            for q, t in zip(qs, angs): q['t'] = t
    elif order.startswith('wrap:'):
        fr = float(order[5:])
        for q in sig:
            if rnd.random() < fr:
                other = rnd.choice([s for s in 'ESWN' if s != q['face']])
                c = {'E': 0, 'S': 90, 'W': 180, 'N': 270}[other]
                q['t'] = math.radians(c + rnd.uniform(-35, 35))
    elif order == 'random':
        angs = [q['a'] for q in sig]; rnd.shuffle(angs)
        for q, t in zip(sig, angs): q['t'] = t
    elif order.startswith('conn:') or order == 'mixed':
        K = int(order[5:]) if order.startswith('conn:') else 1
        pool = sig[:]; rnd.shuffle(pool)
        if order == 'mixed':
            ring_sig = pool[len(pool) // 2:]; pool = pool[:len(pool) // 2]
            sides_r = {}
            for q in ring_sig: sides_r.setdefault(q['face'], []).append(q)
            for qs in sides_r.values():
                angs = [q['a'] for q in qs]; rnd.shuffle(angs)
                for q, t in zip(qs, angs): q['t'] = t
        else:
            ring_sig = []
        cs = rnd.sample('ESWN', K)
        for i, s in enumerate(cs):
            conn.append((s, pool[i::K]))
    elif order != 'same':
        raise SystemExit('unknown order ' + order)
    # --- a PAIR goes where its leader (its lower pin) goes: one destination for both nets -- a part of two pads side by
    # side on the rings, or two pads side by side in one row of a connector -- the two in an order of their own
    by_num = {q['num']: q for q in sig}
    for a, b_, a_p in pairs:
        lead, fol = by_num[a], by_num[b_]
        fol['lead'], fol['t'] = lead, lead['t']
        pq, nq = (lead, fol) if a_p else (fol, lead)
        lead['unit'] = [pq, nq] if prnd.random() < 0.5 else [nq, pq]
    if pairs:
        ring_sig = [q for q in ring_sig if 'lead' not in q]
        conn = [(s, [q for q in nets if 'lead' not in q]) for s, nets in conn]
        for s, nets in conn:
            # (each row filled in the dealt order, a pair kept within one row)
            units = [q['unit'] if 'unit' in q else [q] for q in nets]
            per_row = (sum(len(u_) for u_ in units) + 1) // 2
            rows = [[], []]
            for u_ in units:
                rows[0 if len(rows[0]) + len(u_) <= per_row else 1].extend(u_)
            nets[:] = rows[0] + rows[1]
            for row, qs in enumerate(rows):
                for j, q in enumerate(qs):
                    q['slot'] = (row, j, per_row)
    # --- ring destinations: along the inner ring in order of the wanted position, sliding past a taken slot or
    # a corner; what slides too far goes to the outer ring
    def corner_free(s, D):
        return min(abs((s % (2 * D))), abs((s % (2 * D)) - 2 * D)) > 2.3   # two radial 0603s clear at a corner
    # connector sides keep their middle clear of ring parts
    def conn_free(x, y):
        for s, nets in conn:
            span = 0.5 * (len(nets) + 2) / 2 + 1.0
            if s in 'EW' and (x > 0) == (s == 'E') and abs(x) > half + 2 and abs(y) < span: return False
            if s in 'NS' and (y > 0) == (s == 'S') and abs(y) > half + 2 and abs(x) < span: return False
        return True
    want = sorted(ring_sig, key=lambda q: perim_xy(math.cos(q['t']), math.sin(q['t']), d1))
    rings = {d1: [], d2: []}
    for q in want:
        for D, slack in ((d1, 2.5), (d2, 8 * d2)):
            s0 = perim_xy(math.cos(q['t']), math.sin(q['t']), D); s = s0
            while s - s0 <= slack:
                x, y, _ = at(s, D)
                if corner_free(s, D) and conn_free(x, y) and \
                        all(min(abs(s - u) % (8 * D), 8 * D - abs(s - u) % (8 * D)) >= gap for u in rings[D]):
                    break
                s += 0.1
            else:
                continue
            rings[D].append(s); q['pos'] = at(s, D); break
        else:
            raise SystemExit('no room on the rings for ' + q['net'])
    rn = 0
    dn = 0
    for q in ring_sig:
        x, y, (ox, oy) = q['pos']
        if 'unit' in q:
            # (a pair's part: its two pads side by side along the ring, in the pair's order)
            dn += 1
            tx, ty = abs(oy), abs(ox)
            pads = []
            for i_, (m_, o_) in enumerate(zip(q['unit'], (-0.45, 0.45))):
                pads.append((str(i_ + 1), tx * o_, ty * o_, 0.5 if tx else 0.8, 0.8 if tx else 0.5, m_['net']))
                m_['pos'] = (x + tx * o_, y + ty * o_, (ox, oy))
            b.fp('D%d' % dn, 'Package_TO_SOT_SMD:pair_synth', CX + x, CY + y, pads)
            continue
        rn += 1
        if ox == 0: pads = [('1', 0, -oy * 0.8, 0.9, 0.8, q['net']), ('2', 0, oy * 0.8, 0.9, 0.8, '')]
        else: pads = [('1', -ox * 0.8, 0, 0.8, 0.9, q['net']), ('2', ox * 0.8, 0, 0.8, 0.9, '')]
        b.fp('R%d' % rn, 'Resistor_SMD:R_0603_1608Metric', CX + x, CY + y, pads)
    # --- connectors: a two-row 0.5 mm FPC-style land, its long axis along the side, at the outer ring's distance;
    # the nets in their dealt order, one row then the other
    for ci, (s, nets) in enumerate(conn):
        m = len(nets); per_row = (m + 1) // 2
        D = d2 + 1.0
        pads = []
        for i, q in enumerate(nets):
            row, j = divmod(i, per_row)
            if 'slot' in q:
                row, j, per_row = q['slot']
            u = (j - (per_row - 1) / 2) * 0.5
            v = -0.9 if row == 0 else 0.9            # row 0 toward the part
            if s == 'E': pads.append((str(i + 1), v, u, 1.2, 0.3, q['net'])); q['pos'] = (D + v, u, (1, 0))
            elif s == 'W': pads.append((str(i + 1), -v, u, 1.2, 0.3, q['net'])); q['pos'] = (-D - v, u, (-1, 0))
            elif s == 'S': pads.append((str(i + 1), u, v, 0.3, 1.2, q['net'])); q['pos'] = (u, D + v, (0, 1))
            else: pads.append((str(i + 1), u, -v, 0.3, 1.2, q['net'])); q['pos'] = (u, -D - v, (0, -1))
        ox, oy = {'E': (D, 0), 'W': (-D, 0), 'S': (0, D), 'N': (0, -D)}[s]
        b.fp('J%d' % (ci + 1), 'Connector:FPC_synth_%d' % m, CX + ox, CY + oy, pads)
    # --- filler 0603s (unconnected) in a fraction `fill` of the free ring slots
    for D in (d1, d2):
        s = 0.7
        while s < 8 * D:
            x, y, (ox, oy) = at(s, D)
            if corner_free(s, D) and conn_free(x, y) and \
                    all(min(abs(s - u) % (8 * D), 8 * D - abs(s - u) % (8 * D)) >= gap for u in rings[D]):
                rings[D].append(s)
                if rnd.random() < fill:
                    rn += 1
                    if ox == 0: pads = [('1', 0, -0.8, 0.9, 0.8, ''), ('2', 0, 0.8, 0.9, 0.8, '')]
                    else: pads = [('1', -0.8, 0, 0.8, 0.9, ''), ('2', 0.8, 0, 0.8, 0.9, '')]
                    b.fp('R%d' % rn, 'Resistor_SMD:R_0603_1608Metric', CX + x, CY + y, pads)
            s += 0.1
    # --- decaps: one 0402 per supply pin of a pour-less net or a rail, else per pair of supply pins on one face;
    # standing just past the pad row ('near', 1.6-2.2 mm out) or further ('far', 3-3.6 mm), along the face
    plen, pw, over = f['pad']
    hx, hy = f['bx'] / 2 + over, f['by'] / 2 + over
    supply = sorted([(num, kind[num]) for num in kind if kind[num] in ('pwr', 'rail')])
    cap_n = 0; taken = []
    pinxy = {p[0]: p for p in pins}
    for num, k in supply:
        _, x, y, _, _, face = pinxy[num]
        out = (1.6 if f['caps'] == 'near' else 3.0) + rnd.uniform(0, 0.6)
        if face == 'W': cx_, cy_, horiz = -hx - out, y, False
        elif face == 'E': cx_, cy_, horiz = hx + out, y, False
        elif face == 'S': cx_, cy_, horiz = x, hy + out, True
        else: cx_, cy_, horiz = x, -hy - out, True
        def clash(x_, y_, h_):
            ex, ey = (0.775, 0.3) if h_ else (0.3, 0.775)
            for a_, c_, g_ in taken:
                fx, fy = (0.775, 0.3) if g_ else (0.3, 0.775)
                if abs(x_ - a_) < ex + fx + 0.3 and abs(y_ - c_) < ey + fy + 0.3: return True
            X, Y = CX + x_, CY + y_
            for x0, y0, x1, y1 in b.rects:
                if X - ex - 0.3 < x1 and x0 < X + ex + 0.3 and Y - ey - 0.3 < y1 and y0 < Y + ey + 0.3: return True
            return False
        if clash(cx_, cy_, horiz):
            # slide along the face to a free spot
            for dd in (0.5, -0.5, 1.0, -1.0, 1.5, -1.5, 2.0, -2.0, 2.5, -2.5, 3.0, -3.0, 4.0, -4.0, 5.0, -5.0):
                tx, ty = (cx_ + dd, cy_) if horiz else (cx_, cy_ + dd)
                if not clash(tx, ty, horiz):
                    cx_, cy_ = tx, ty; break
            else:
                continue                 # no room: a neighbour's cap serves this pin too (as boards do)
        taken.append((cx_, cy_, horiz)); cap_n += 1
        net = NET[k]
        if horiz: pads = [('1', -0.5, 0, 0.55, 0.6, net), ('2', 0.5, 0, 0.55, 0.6, 'GND')]
        else: pads = [('1', 0, -0.5, 0.6, 0.55, net), ('2', 0, 0.5, 0.6, 0.55, 'GND')]
        b.fp('C%d' % cap_n, 'Capacitor_SMD:C_0402_1005Metric', CX + cx_, CY + cy_, pads)
    # --- multi-pad nets on a row of SOIC-16s along the bottom edge
    if multi:
        mnets = rnd.sample([q['net'] for q in sig], min(multi, len(sig)))
        for j in range(4):
            x0 = 9.0 + j * 14.0; y0 = 54.0
            take = [m for m in mnets if rnd.random() < 0.6][:8]
            take += [''] * (16 - len(take)); rnd.shuffle(take)
            pads = []
            for k in range(8):
                pads.append((str(k + 1), -4.445 + 1.27 * k, 2.7, 0.6, 1.5, take[k]))
                pads.append((str(16 - k), -4.445 + 1.27 * k, -2.7, 0.6, 1.5, take[8 + k]))
            b.fp('U%d' % (j + 2), 'Package_SO:SOIC-16_3.9x9.9mm_P1.27mm', x0, y0, pads)
    # --- the crossings the order asks for
    rank = {q['net']: i for i, q in enumerate(sorted(sig, key=lambda q: perim_xy(q['x'], q['y'], 1.0)))}
    dest = sorted(sig, key=lambda q: perim_xy(q['pos'][0], q['pos'][1], 1.0))
    seq = [rank[q['net']] for q in dest]
    n = len(seq)
    best = min(sum(1 for i in range(n) for j in range(i + 1, n) if seq[(i + k) % n] > seq[(j + k) % n]) for k in range(n))
    nets_used = set(b.nets)
    spec = dict(family=family, order=order, seed=seed, multi=multi, fill=fill, ref='U1', pitch=f['p'],
                layers=[l for l, _ in layers], clearance=clr, track=trk, via=via, drill=drill,
                pours=[[n_, l] for n_, l in f['pours'] if n_ in nets_used],
                supply_nets=sorted(n_ for n_ in ('GND', '+3V3', 'VCORE') if n_ in nets_used),
                signals=len(sig), pins=len(pins), crossings_asked=best)
    if pairs:
        pw, pg = PAIR_RULES[f['rules']]
        spec.update(pairs=[sorted((by_num[a]['net'], by_num[b_]['net']), key=lambda n_: not n_.endswith('_P')) for a, b_, _ap in pairs],
                    pair_width=pw, pair_gap=pg)
    return b, spec


def project(spec):
    clr, trk, via, drill = spec['clearance'], spec['track'], spec['via'], spec['drill']
    pro = {"board": {"design_settings": {"rules": {
        "min_clearance": clr, "min_copper_edge_clearance": 0.3, "min_hole_clearance": 0.2,
        "min_hole_to_hole": 0.25, "min_through_hole_diameter": drill, "min_track_width": min(trk, 0.1),
        "min_via_annular_width": 0.1, "min_via_diameter": via}}},
        "net_settings": {"classes": [{"name": "Default", "clearance": clr, "track_width": trk,
                                      "via_diameter": via, "via_drill": drill, "diff_pair_gap": 0.25,
                                      "diff_pair_width": trk, "microvia_diameter": 0.3, "microvia_drill": 0.1}],
                         "netclass_patterns": []},
        "meta": {"filename": "synth.kicad_pro", "version": 3}}
    if spec.get('pairs'):
        ns = pro['net_settings']
        ns['classes'].append(dict(ns['classes'][0], name='DIFF', diff_pair_width=spec['pair_width'], diff_pair_gap=spec['pair_gap']))
        ns['netclass_patterns'].append({'netclass': 'DIFF', 'pattern': 'DP*'})
    return pro


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--family', required=True, choices=sorted(FAMILIES))
    ap.add_argument('--order', default='same'); ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--multi', type=int, default=0); ap.add_argument('--fill', type=float, default=0.0)
    a = ap.parse_args()
    b, spec = build(a.family, a.order, a.seed, a.multi, a.fill)
    open(a.out, 'w').write(b.text())
    json.dump(project(spec), open(a.out[:-10] + '.kicad_pro', 'w'), indent=1)
    json.dump(spec, open(a.out[:-10] + '.json', 'w'), indent=1)
    print(f"wrote {a.out} family={a.family} order={a.order} seed={a.seed} pins={spec['pins']} "
          f"signals={spec['signals']} crossings_asked={spec['crossings_asked']}")
