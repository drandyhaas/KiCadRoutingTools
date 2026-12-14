#!/usr/bin/env python3
"""synth_qfn.py OUT.kicad_pcb --family F --order MODE [--seed N] [--multi M] [--fill X]
                [--near] [--row2] [--multipad] [--class-via] [--kinds]          (planned:X orders)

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
  planned:X  a REAL board's planned pinout (build_planned): every destination stands in its pin's order round the
             part, on the pin's ray from the parts' spine, so a crossing-free way exists on the pads' layer by
             construction; then round(X * lanes / 2) pairs of one part's lane pins 1-3 apart swap nets (crossings).
             A 76 mm board; far destinations by the corpus's distances (6-12 / 12-25 / 25-33 mm): a two-row
             single-layer connector (front row in order, back row reached round its ends), a SOIC (back row through
             the front row's gaps), single 0603s; --fill: 0402/0603s where every lane keeps its room, some of them
             in pairs on a net of their own across the lanes' way out (TRANSIT traffic, spec `transit`).

REAL-BOARD DIALS (planned orders only; every one off by default, and no other order reads them, so the old lists'
boards are byte-identical). Their distributions are read off 48 real QFN parts on human-routed boards (1,789 lanes):
  --near      NEAR PARTS on the pins' rays: 45% of the lanes have their nearest pad under 6 mm (<1.5 7%, 1.5-3 17%,
              3-6 21%) -- a series resistor (its far pad a net going on outward), a cap to ground, a pull-up, a
              crystal with its two caps; a part closer than 1.5 mm stands first and BLOCKS the lanes it stands across
  --row2      a SECOND ROW PART U2, a smaller QFN 0.5-3 mm from one face, fanned too: the facing pins a BUNDLE in
              mirrored order (left-over facing pins no-connect), the rest of its pins lanes of their own; and a small
              ROW PART (MSOP-8 / SOT-23-6) in the room in front of another face, its front row on a run of pins in order
  --multipad  NETS WITH MORE THAN TWO PADS: a pull-up or cap's lane goes on to a far destination; a far SOIC group a BUS
              (its nets on the front rows of a chain of 2-6 SOICs out along one ray), a far single a chain of singles
  --class-via the RULES dial: the Default net class's via (CLASS_VIA, 0.6-0.9 mm) larger than the room in front of the
              faces, and the fan-out step given no via size (spec fan_via False); the route keeps the family's via
  --kinds     DESTINATION KINDS by corpus shares: plated-hole 2.54 mm headers (17% of lanes), a part on the other side
              (2%), EDGE connectors (a single row against the board's edge) among the furthest; without it every far
              pad is an SMD pad on the pads' layer

A planned bench's spec (OUT.json) also records: lane_nets (the signal pins' nets with a pad on another part),
flat_nets (lanes with a crossing-free way on the pads' layer in the construction: not swapped, not blocked, a pad
layer in common), min_vias (a SOUND lower bound on the lanes' vias, min_vias_rule: one for each lane whose pads share
no copper layer and no plated hole -- the only layer changes are vias and plated holes; plus, where U1 is a HOLE the
route cannot cross -- its pad gaps and the ring round its exposed pad narrower than the fab floor's track and two
clearances -- the U1 lanes to edge-connector pads less the longest set of them in one cyclic order: the board less U1
is then an annulus with U1's pins on its inner edge and the edge pads on its outer one, and disjoint copper on one
layer across an annulus keeps both cyclic orders, so each lane outside that set needs a via), swapped, blocked,
bundle, fan_refs (the parts to fan), class_via / fan_via, crossings_asked (the flips of the lanes' pin order against
the order the construction stood their destinations in), and dropped (lanes no destination fitted: no net).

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
# HOLE FAMILIES (the planned benches' edge-crossing bound): an exposed pad grown until the ring between it and the pads is
# narrower than the route's floor can pass, so the part is a hole no track crosses -- a 2-layer 0.5 mm QFN-32 and a
# 4-layer 0.5 mm QFN-48 (pad gaps 0.25, already walls)
FAMILIES['q32p5hole'] = dict(FAMILIES['q32p5'], ep=(3.9, 3.9))
FAMILIES['q48p5hole'] = dict(FAMILIES['q48p5bigep'], ep=(5.85, 5.85))


class B:
    def __init__(self, layers):
        self.nets = ['']; self.items = []; self.n = 0; self.layers = layers
        self.rects = []      # every pad placed: (x0, y0, x1, y1) on the board
        self.w, self.h = W, H

    def uid(self):
        self.n += 1; return '00000000-0000-4000-8000-%012d' % self.n

    def net(self, name):
        if name not in self.nets: self.nets.append(name)
        return self.nets.index(name)

    def fp(self, ref, name, x, y, pads, side='F', kind=None):
        """pads: (num, lx, ly, sx, sy, net) SMD on F.Cu -- or, given `side` 'B', SMD on B.Cu; given `kind` 'tht'
        (drill, all copper) or 'circle', every pad so"""
        out = ['  (footprint "%s" (layer "%s.Cu") (uuid "%s") (at %s %s)' % (name, side, self.uid(), r(x), r(y)),
               '    (property "Reference" "%s" (at 0 -2 0) (layer "F.SilkS") (uuid "%s")\n'
               '      (effects (font (size 0.5 0.5) (thickness 0.1))))' % (ref, self.uid())]
        for num, lx, ly, sx, sy, net in pads:
            if ref != 'U1':
                self.rects.append((x + lx - sx / 2, y + ly - sy / 2, x + lx + sx / 2, y + ly + sy / 2))
            nn = ('(net %d "%s") ' % (self.net(net), net)) if net else ''
            if kind == 'tht':
                out.append('    (pad "%s" thru_hole circle (at %s %s) (size %s %s) (drill %s) (layers "*.Cu" "*.Mask") %s(uuid "%s"))'
                           % (num, r(lx), r(ly), r(sx), r(sy), r(THT_DRILL), nn, self.uid()))
                continue
            out.append('    (pad "%s" smd %s (at %s %s) (size %s %s) (layers "%s.Cu" "%s.Mask"%s) %s(uuid "%s"))'
                       % (num, 'circle' if kind == 'circle' else 'rect', r(lx), r(ly), r(sx), r(sy), side, side,
                          ' "F.Paste"' if side == 'F' else '', nn, self.uid()))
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
                   % (self.w, self.h, self.uid()))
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
    cvia, cdrill = spec.get('class_via') or (via, drill)       # (the RULES dial: the Default class's via, not the route's)
    pro = {"board": {"design_settings": {"rules": {
        "min_clearance": clr, "min_copper_edge_clearance": 0.3, "min_hole_clearance": 0.2,
        "min_hole_to_hole": 0.25, "min_through_hole_diameter": drill, "min_track_width": min(trk, 0.1),
        "min_via_annular_width": 0.1, "min_via_diameter": via}}},
        "net_settings": {"classes": [{"name": "Default", "clearance": clr, "track_width": trk,
                                      "via_diameter": cvia, "via_drill": cdrill, "diff_pair_gap": 0.25,
                                      "diff_pair_width": trk, "microvia_diameter": 0.3, "microvia_drill": 0.1}],
                         "netclass_patterns": []},
        "meta": {"filename": "synth.kicad_pro", "version": 3}}
    if spec.get('pairs'):
        ns = pro['net_settings']
        ns['classes'].append(dict(ns['classes'][0], name='DIFF', diff_pair_width=spec['pair_width'], diff_pair_gap=spec['pair_gap']))
        ns['netclass_patterns'].append({'netclass': 'DIFF', 'pattern': 'DP*'})
    return pro


# =====================================================================================================================
# PLANNED ORDER and the REAL-BOARD DIALS (every dial off by default; the orders above never read any of this, so their
# boards are byte-identical). The distributions are read off 48 real QFN parts on human-routed boards (1,789 lanes: a
# signal pin of the part whose net has a pad on another part) -- general shares over many boards, no one board's:
#   pin -> the nearest other pad of its net: <1.5 mm 7%, 1.5-3 17%, 3-6 21%, 6-12 20%, 12-25 20%, further 15%;
#   that pad on the pads' layer 81%, a plated hole 17%, the other side only 2% (median 3.6 mm away);
#   other pads on the net: one 55%, two 18%, three 8%, more 19%; the parts in front of a face 0.1-10 mm out (per-part
#   medians), many 1-2 mm; the destinations: other ICs 25%, caps 20%, resistors 20%, connectors 18%.
PW = 76.0                    # a planned board's side (mm): room for the far destinations
THT_DRILL = 1.0
NEAR_D = ((0.9, 1.5, .07), (1.5, 3.0, .17), (3.0, 6.0, .21))      # (lo, hi, share of all lanes)
FAR_D = ((6.0, 12.0, .22), (12.0, 25.0, .20), (25.0, 33.0, .12))
P_NEAR = sum(w for _a, _b, w in NEAR_D)
NEAR_KINDS = (('series', .45), ('pullup', .25), ('cap', .25), ('back', .05))
# (multipad) the near part more often one of a net that goes on: a pull-up or a cap, the lane going on past it to a far
# destination (the corpus: of the lanes whose nearest pad is under 6 mm away, 60% have more pads)
NEAR_KINDS_MULTI = (('series', .30), ('pullup', .35), ('cap', .30), ('back', .05))
FAR_KINDS = {0: (('conn2', .30), ('soic', .30), ('single', .25), ('header', .15)),          # with the kinds dial
             1: (('header', .35), ('conn2', .25), ('soic', .20), ('single', .20)),
             2: (('edge', .50), ('header', .30), ('single', .20))}
FAR_KINDS_PLAIN = {0: (('conn2', .40), ('soic', .35), ('single', .25)),                     # without: one layer's pads
                   1: (('conn2', .45), ('soic', .30), ('single', .25)),
                   2: (('conn2', .70), ('single', .30))}
GROUP_N = {'conn2': (4, 12), 'soic': (3, 8), 'bus': (2, 8), 'header': (4, 12), 'edge': (6, 14), 'single': (1, 1)}
# (multipad) a far SOIC group is a BUS this often: its nets on the front row of a chain of 2-6 like parts out along one
# ray, each net passing the gaps of the rows before; a far single part as often a chain of like singles (the corpus: 28%
# of lanes have three other pads or more, 15% six or more)
P_BUS, BUS_CHAIN = 0.9, ((1, .35), (2, .25), (3, .2), (4, .1), (5, .1))
P_CONN_BUS = 0.4             # (multipad) a near-band connector group as often a bus instead
FILL_TRIES = 4               # (--fill) filler tries a lane, times fill
P_TRANSIT = 0.6              # (--fill) of them a transit pair: two fillers on a net across the lanes' way
CLASS_VIA = {'fine': (0.6, 0.3), 'std': (0.8, 0.4), 'coarse': (0.9, 0.45)}    # the RULES dial's Default-class via
U2_FAMILIES = ('q20p65', 'q20noep', 'q28p4', 'q32p5')
# the floor the route may descend to (fab_tiers' advanced tier, which --escalation fab reaches): a gap narrower than its
# track + two clearances is a WALL no track passes; FLOOR_EDGE its copper-to-edge. An edge connector's pads stand
# EDGE_SET in from the edge (the project's own edge rule is 0.3), at EDGE_PITCH, EDGE_W wide.
FLOOR_TC = {2: (0.10, 0.10), 4: (0.0762, 0.09)}        # (track, clearance) by 1-2 / more layers
EDGE_PITCH, EDGE_W = 0.5, 0.3
FLOOR_EDGE = 0.20
EDGE_SET = 0.32


def _pick(rnd, table):
    x = rnd.random() * sum(w for *_k, w in table)
    for row in table:
        x -= row[-1]
        if x <= 0:
            return row
    return table[-1]


def _bbox(pads):
    return (min(x - sx / 2 for x, y, sx, sy in pads), min(y - sy / 2 for x, y, sx, sy in pads),
            max(x + sx / 2 for x, y, sx, sy in pads), max(y + sy / 2 for x, y, sx, sy in pads))


def _rdist(a, b):
    dx = max(a[0] - b[2], b[0] - a[2], 0.0)
    dy = max(a[1] - b[3], b[1] - a[3], 0.0)
    return math.hypot(dx, dy)


def _seg_rect(p, q, rc):
    """the distance from segment p-q to rectangle rc (0 where they meet)"""
    def inside(x, y):
        return rc[0] <= x <= rc[2] and rc[1] <= y <= rc[3]
    if inside(*p) or inside(*q):
        return 0.0
    n = max(2, int(math.hypot(q[0] - p[0], q[1] - p[1]) / 0.1))
    best = 1e9
    for i in range(n + 1):
        x, y = p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n
        best = min(best, _rdist((x, y, x, y), rc))
    return best


def _cyc_lis(seq):
    """the most of seq kept in one cyclic increasing order: the longest increasing run of any rotation"""
    import bisect
    best = 0
    for k in range(len(seq)):
        t = []
        for v in seq[k:] + seq[:k]:
            i = bisect.bisect_left(t, v)
            t[i:i + 1] = [v]
        best = max(best, len(t))
    return best


def _cyc_cross(seq):
    """the fewest pin-pair order flips of seq over every rotation (as crossings_asked above)"""
    n = len(seq)
    return min((sum(1 for i in range(n) for j in range(i + 1, n) if seq[(i + k) % n] > seq[(j + k) % n]) for k in range(n)),
               default=0)


def build_planned(family, order, seed=0, near=False, row2=False, multipad=False, class_via=False, kinds=False, fill=0.0):
    """A PLANNED board (order 'planned:X'): every destination stands in its pin's order round the part(s), on a ray from
    their middle, so a crossing-free way exists on the pads' layer by construction; then a fraction X of the lane nets
    is swapped pairwise between pins of one part a few places apart. See the module docstring for the dials."""
    X = float(order.split(':', 1)[1])
    f = FAMILIES[family]
    rnd = random.Random(seed * 1000 + sum(map(ord, family)) + 7)
    layers = LAYER_IDS[f['layers']]
    clr, trk, via, drill = RULES[f['rules']]
    b = B(layers)
    b.w = b.h = PW
    pitch_t = trk + clr                         # one more track beside another
    marg = max(0.35, 2 * clr)                   # pad to pad between two parts
    NET = {'pwr': '+3V3', 'gnd': 'GND', 'rail': 'VCORE'}
    # --- the parts: U1, and (row2) a smaller QFN U2 beside one face, its pads `gap` from U1's
    parts = {'U1': dict(f=f, ref='U1', pre='S')}
    side = None
    if row2:
        f2 = FAMILIES[rnd.choice([n_ for n_ in U2_FAMILIES if FAMILIES[n_]['p'] >= f['p'] - 1e-9] or ['q20p65'])]
        side = rnd.choice('ESWN')
        gap = rnd.uniform(0.5, 3.0)
        n_ = {'E': (1, 0), 'W': (-1, 0), 'S': (0, 1), 'N': (0, -1)}[side]
        h1 = (f['bx'] if side in 'EW' else f['by']) / 2 + f['pad'][2]
        h2 = (f2['bx'] if side in 'EW' else f2['by']) / 2 + f2['pad'][2]
        off = h1 + gap + h2
        parts['U2'] = dict(f=dict(f2, rail=False, nc=0), ref='U2', pre='T')
        parts['U1']['c'] = (PW / 2 - n_[0] * off / 2, PW / 2 - n_[1] * off / 2)
        parts['U2']['c'] = (PW / 2 + n_[0] * off / 2, PW / 2 + n_[1] * off / 2)
    else:
        parts['U1']['c'] = (PW / 2, PW / 2)
    cg = (PW / 2, PW / 2)
    pins = []                                    # every pin of the fanned parts
    for ref, pt in parts.items():
        fq = pt['f']
        loc = qfn_pins(fq)
        kd = supply_layout(fq, loc, rnd)
        for num, x, y, sx, sy, face in loc:
            k = kd.get(num, 'sig')
            pins.append(dict(part=ref, num=num, x=pt['c'][0] + x, y=pt['c'][1] + y, sx=sx, sy=sy, face=face, kind=k,
                             net=(NET.get(k, '') if k != 'sig' else '%s%02d' % (pt['pre'], num)), fanned=True))
        pt['box'] = _bbox([(p['x'], p['y'], p['sx'], p['sy']) for p in pins if p['part'] == ref])
        if fq['ep']:
            pt['ep'] = (str(len(loc) + 1), fq['ep'][0], fq['ep'][1], fq['ep_net'] or '')
    for p in pins:
        if p['kind'] == 'nc':
            p['net'] = ''
    # --- the BUNDLE (row2): U1's pins facing U2 paired with U2's facing pins in one lateral order (mirrored round the
    # pair); a signal pin in the facing span left over (unequal counts) has no net
    bundle = []
    if row2:
        opp = {'E': 'W', 'W': 'E', 'N': 'S', 'S': 'N'}[side]
        lat = (lambda p: p['y']) if side in 'EW' else (lambda p: p['x'])
        f2p = [p for p in pins if p['part'] == 'U2' and p['face'] == opp]
        lo = min(map(lat, f2p)) - parts['U2']['f']['p'] / 2 - 0.3
        hi = max(map(lat, f2p)) + parts['U2']['f']['p'] / 2 + 0.3
        s1 = sorted([p for p in pins if p['part'] == 'U1' and p['face'] == side and lo <= lat(p) <= hi and p['kind'] == 'sig'], key=lat)
        s2 = sorted([p for p in f2p if p['kind'] == 'sig'], key=lat)
        k = min(len(s1), len(s2))
        o1, o2 = (len(s1) - k) // 2, (len(s2) - k) // 2
        for a_, b_ in zip(s1[o1:o1 + k], s2[o2:o2 + k]):
            b_['net'] = a_['net']
            a_['bundle'] = b_['bundle'] = True
            bundle.append(a_['net'])
        for p in s1[:o1] + s1[o1 + k:] + s2[:o2] + s2[o2 + k:]:
            p['kind'], p['net'] = 'nc', ''
        for p in pins:          # (the rest of the facing faces: in the channel, never a lane)
            if p['part'] == 'U1' and p['face'] == side and lo <= lat(p) <= hi or p['part'] == 'U2' and p['face'] == opp:
                p['channel'] = True
    # --- the SPINE: the segment between the fanned parts' centres (a point for one part). Each outer pin's RAY leaves
    # from its nearest point on the spine, through the pin: rays so drawn are the normals of a capsule round the spine
    # and never cross, so destinations stood on them, at any distances, keep the pins' order. Its rank is its place
    # round the capsule; `rexit` how far out along its ray the parts' box is left behind
    ub = (min(pt['box'][0] for pt in parts.values()), min(pt['box'][1] for pt in parts.values()),
          max(pt['box'][2] for pt in parts.values()), max(pt['box'][3] for pt in parts.values()))
    sa, sb = parts['U1']['c'], parts.get('U2', parts['U1'])['c']

    def foot(x, y):
        vx, vy = sb[0] - sa[0], sb[1] - sa[1]
        L2 = vx * vx + vy * vy
        t_ = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((x - sa[0]) * vx + (y - sa[1]) * vy) / L2))
        return sa[0] + t_ * vx, sa[1] + t_ * vy

    def sdist(x, y):
        fx, fy = foot(x, y)
        return math.hypot(x - fx, y - fy)

    def ray_exit(o, d):
        ts = []
        for k_ in (0, 1):
            if d[k_] > 1e-12:
                ts.append((ub[2 + k_] - o[k_]) / d[k_])
            elif d[k_] < -1e-12:
                ts.append((ub[k_] - o[k_]) / d[k_])
        return min(ts)
    outer = [p for p in pins if not p.get('channel') and p['kind'] in ('sig', 'pwr', 'rail', 'gnd')]
    for p in outer:
        p['o'] = foot(p['x'], p['y'])
        L_ = math.hypot(p['x'] - p['o'][0], p['y'] - p['o'][1])
        p['dir'] = ((p['x'] - p['o'][0]) / L_, (p['y'] - p['o'][1]) / L_)
        p['ang'] = math.atan2(p['o'][1] + 1000 * p['dir'][1] - cg[1], p['o'][0] + 1000 * p['dir'][0] - cg[0])
        p['rexit'] = ray_exit(p['o'], p['dir']) + 0.05
        p['pr'] = L_                             # (the pin's own distance out along its ray)
    outer.sort(key=lambda p: p['ang'])
    for i, p in enumerate(outer):
        p['rank'] = i
    NR = len(outer)
    lanes = [p for p in outer if p['kind'] == 'sig']
    occ = [_bbox([(p['x'], p['y'], p['sx'], p['sy'])]) for p in pins]
    for ref, pt in parts.items():
        if 'ep' in pt:
            occ.append(_bbox([(pt['c'][0], pt['c'][1], pt['ep'][1], pt['ep'][2])]))
    n_fixed = len(occ)                          # (the fanned parts' own pads: the first n_fixed of occ)
    blocked = set()                             # lanes a too-close part stands across: no flat way by construction
    objs_b = []                                 # placed on the other side (they block nothing on the pads' layer)
    objs = []                                   # placed: dict(lo, ln, band, rect, pads=[(x, y, sx, sy, net)], ...)
    extent = {}                                 # rank -> how far from the middle its copper must reach (planned)

    def in_board(rc, m=1.0):
        return rc[0] >= m and rc[1] >= m and rc[2] <= PW - m and rc[3] <= PW - m

    def band_of(rc):
        cs = [(rc[0], rc[1]), (rc[2], rc[1]), (rc[0], rc[3]), (rc[2], rc[3])]
        return (_seg_rect(sa, sb, rc), max(sdist(x, y) for x, y in cs))

    def ranks(lo, ln):
        return [(lo + i) % NR for i in range(ln)]

    def shadowed(o, bd):
        """the lanes (not its own) whose way out runs within a track's room of it: [(rank, side)]"""
        rc, mine, out = o['rect'], set(ranks(o['lo'], o['ln'])), []
        for p in outer:
            if p['rank'] in mine or p['kind'] != 'sig' or extent.get(p['rank'], 0) <= bd[0]:
                continue
            p0 = (p['o'][0] + p['dir'][0] * p['rexit'], p['o'][1] + p['dir'][1] * p['rexit'])
            p1 = (p['o'][0] + p['dir'][0] * extent[p['rank']], p['o'][1] + p['dir'][1] * extent[p['rank']])
            if _seg_rect(p0, p1, rc) < trk / 2 + clr:
                fw = (p['rank'] - o['lo']) % NR
                out.append((p['rank'], 0 if fw < o['ln'] else (1 if fw - o['ln'] < NR - fw else -1)))
        return out

    def fits(o, relax=False):
        """no pad within `marg` of another part's, inside the board, and room for every lane that must pass: between
        it and its nearest neighbour each way round (the objects whose band it shares), and -- for a lane whose ray it
        stands on -- between it and the part the lane leaves. RELAXED (a part closer than 1.5 mm to its pin, as 7% of
        real lanes have): only a clearance from the fanned parts' pads, and every lane it shadows BLOCKED (not flat)"""
        rc = o['rect']
        if any(_rdist(rc, q) < (clr + 0.05 if relax and i_q < n_fixed else marg) for i_q, q in enumerate(occ)):
            return False
        if relax:
            return True
        bd = band_of(rc)
        mine = set(ranks(o['lo'], o['ln']))
        # (the lanes whose straight way it stands across, and the side each passes on)
        sides = {1: 0, -1: 0}
        for r_, sd in shadowed(o, bd):
            if not sd:
                return False                     # (between two of its own pins)
            sides[sd] += 1
        if sides[1] or sides[-1]:
            have = min(_rdist(rc, pt['box']) for pt in parts.values())
            if have < max(sides.values()) * pitch_t + clr:
                return False
        for sgn in (1, -1):
            best = None
            for q in objs:
                qb = q['band']
                if min(bd[1], qb[1]) <= max(bd[0], qb[0]):
                    continue
                if set(ranks(q['lo'], q['ln'])) & mine:
                    continue
                fw = (q['lo'] - (o['lo'] + o['ln'])) % NR if sgn > 0 else (o['lo'] - (q['lo'] + q['ln'])) % NR
                if best is None or fw < best[0]:
                    best = (fw, q)
            if best is None:
                continue
            fw, q = best
            lo_b = max(bd[0], q['band'][0])
            start = (o['lo'] + o['ln']) if sgn > 0 else (q['lo'] + q['ln'])
            cnt = sum(1 for r_ in ranks(start % NR, fw) if outer[r_]['kind'] == 'sig' and extent.get(r_, 0) > lo_b)
            if _rdist(rc, q['rect']) < cnt * pitch_t + clr:
                return False
        return True

    def place(o, relax=False):
        o['rect'] = _bbox([(x, y, sx, sy) for x, y, sx, sy, _n in o['pads']])
        if not in_board(o['rect']) or not fits(o, relax):
            return False
        o['band'] = band_of(o['rect'])
        if relax:
            blocked.update(outer[r_]['net'] for r_, _s in shadowed(o, o['band']))
        objs.append(o)
        occ.append(o['rect'])
        return True

    def axis_of(d):
        return (1.0 if d[0] >= 0 else -1.0, 0.0) if abs(d[0]) >= abs(d[1]) else (0.0, 1.0 if d[1] >= 0 else -1.0)

    def radial2(cx_, cy_, d, n1, n2, half=0.5, along=0.55, across=0.6):
        """a two-pad part along the axis nearest d, centred at (cx_, cy_): pad 1 (net n1) toward the middle"""
        ax = axis_of(d)
        sx, sy = (along, across) if ax[0] else (across, along)
        return [(cx_ - ax[0] * half, cy_ - ax[1] * half, sx, sy, n1), (cx_ + ax[0] * half, cy_ + ax[1] * half, sx, sy, n2)]
    # --- the plan: each lane's destinations (near and far) drawn first, so every placement knows what must pass it
    plan = {}
    far_req = []                                 # (rank, net, tp)
    xn = [0]

    def xnet():
        xn[0] += 1
        return 'X%02d' % xn[0]
    def face_xy(nrm, s, u):
        """the board point at s along a face's outward normal nrm and u along the face"""
        tan = (abs(nrm[1]), abs(nrm[0]))
        return s * nrm[0] + u * tan[0], s * nrm[1] + u * tan[1]
    NRM = {'E': (1, 0), 'W': (-1, 0), 'S': (0, 1), 'N': (0, -1)}
    # --- (row2) a small ROW PART in the room in front of a face of U1 (not U2's): its front row on a run of the face's
    # signal pins in their order, its back row two nets going on outward and a supply pair
    small = None
    if row2:
        fc = rnd.choice([c_ for c_ in 'WSEN' if c_ != side])
        nrm = NRM[fc]
        tan = (abs(nrm[1]), abs(nrm[0]))
        fpins = sorted([p for p in outer if p['part'] == 'U1' and p['face'] == fc], key=lambda p: p['x'] * tan[0] + p['y'] * tan[1])
        kk, pp, plen_s, pw_s, rowh = (4, 0.65, 1.0, 0.42, 2.0) if f['p'] <= 0.5 + 1e-9 else (3, 0.95, 1.1, 0.6, 1.1)
        runs = [fpins[i:i + kk] for i in range(len(fpins) - kk + 1) if all(q['kind'] == 'sig' for q in fpins[i:i + kk])]
        if runs:
            run = runs[min(len(runs) - 1, max(0, len(runs) // 2 + rnd.randrange(-2, 3)))]
            mlat = sum(q['x'] * tan[0] + q['y'] * tan[1] for q in run) / kk
            base = run[0]['x'] * nrm[0] + run[0]['y'] * nrm[1]
            xs = [xnet(), xnet()]
            back = xs + ['GND', '+3V3'] if kk == 4 else [xs[0], 'GND', xs[1]]
            small = dict(run=run, xs=xs, back=back, nrm=nrm, mlat=mlat, base=base, kk=kk, pp=pp, plen=plen_s, pw=pw_s, rowh=rowh)
            for q in run:
                plan[q['net']] = dict(near='row')
            for j_, xn_ in ((0, xs[0]), (kk - 1, xs[1])):
                far_req.append(dict(rank=run[j_]['rank'], net=xn_, tp=False))
    # --- each lane's plan: a NEAR destination (near dial: P_NEAR of the lanes, at a distance by NEAR_D, of a kind by
    # NEAR_KINDS) and/or a FAR one (every lane without a near one; with the multipad dial a pull-up's lane and half the
    # caps' too)
    crystal = None
    free = [p for p in lanes if p['net'] not in plan]
    if near and len(free) > 8 and rnd.random() < 0.7:
        cands = [(p, q) for p, q in zip(outer, outer[1:]) if p['kind'] == q['kind'] == 'sig' and p['part'] == q['part'] == 'U1'
                 and p['face'] == q['face'] and p['net'] not in plan and q['net'] not in plan]
        if cands:
            crystal = cands[rnd.randrange(len(cands))]
            for p in crystal:
                plan[p['net']] = dict(near='crystal', d=rnd.uniform(2.0, 4.0))
    # (the near share counted over every lane, a bundle's both ends and the row part's and crystal's lanes among them)
    free_n = sum(1 for p in lanes if p['net'] not in plan)
    p_near = max(0.0, min(1.0, (P_NEAR * (len(lanes) + 2 * len(bundle)) - (len(lanes) - free_n) - 2 * len(bundle)) / max(1, free_n)))
    for p in lanes:
        if p['net'] in plan:
            continue
        pl = {}
        if near and rnd.random() < p_near:
            lo_, hi_, _w = _pick(rnd, NEAR_D)
            pl['d'] = rnd.uniform(lo_, hi_)
            k = _pick(rnd, NEAR_KINDS_MULTI if multipad else NEAR_KINDS)[0]
            if k == 'back' and not kinds:
                k = 'series'
            if k == 'pullup' and not multipad:
                k = 'series'
            pl['near'] = k
            pl['far'] = k == 'pullup' or (k == 'cap' and multipad)
        else:
            pl['far'] = True
        plan[p['net']] = pl
        if pl['far']:
            far_req.append(dict(rank=p['rank'], net=p['net'], tp=False))
        if pl.get('near') == 'series':
            pl['x'] = xnet()
            far_req.append(dict(rank=p['rank'], net=pl['x'], tp=False))
    # (the far requests grouped in their round order: a group's kind and distance drawn, its size from the kind, no
    # group wider than 60 degrees round the middle)
    far_req.sort(key=lambda r_: (r_['rank'], r_['net']))
    groups = []
    if far_req:
        st0 = rnd.randrange(len(far_req))
        seq = far_req[st0:] + far_req[:st0]
        i = 0
        while i < len(seq):
            band = FAR_D.index(_pick(rnd, FAR_D))
            kind = _pick(rnd, (FAR_KINDS if kinds else FAR_KINDS_PLAIN)[band])[0]
            chain = 0
            if multipad and (kind in ('soic', 'single') and rnd.random() < P_BUS or kind == 'conn2' and band < 2 and rnd.random() < P_CONN_BUS):
                kind, chain = 'bus' if kind in ('soic', 'conn2') else kind, _pick(rnd, BUS_CHAIN)[0]
                band = min(band, 1)                  # (a chain needs room out past it)
            n_ = rnd.randint(*GROUP_N[kind])
            g = [seq[i]]
            a0 = outer[seq[i]['rank']]['ang']
            while len(g) < n_ and i + len(g) < len(seq):
                a1 = outer[seq[i + len(g)]['rank']]['ang']
                if (a1 - a0) % (2 * math.pi) > math.radians(60):
                    break
                g.append(seq[i + len(g)])
            i += len(g)
            lo_, hi_, _w = FAR_D[band]
            groups.append(dict(kind=kind, mem=g, d=rnd.uniform(lo_, hi_), chain=chain))
    for g in groups:
        for r_ in g['mem']:
            p = outer[r_['rank']]
            extent[r_['rank']] = max(extent.get(r_['rank'], 0), p['pr'] + g['d'] + (7.9 if g['kind'] == 'bus' else 3.0) * g.get('chain', 0))
    for p in lanes:
        pl = plan.get(p['net'], {})
        if 'd' in pl and pl.get('near') not in ('row',):
            extent[p['rank']] = max(extent.get(p['rank'], 0), p['pr'] + pl['d'])
    def drop_far(net):
        far_req[:] = [r_ for r_ in far_req if r_['net'] != net]
        for g in groups:
            g['mem'] = [r_ for r_ in g['mem'] if r_['net'] != net]

    def go_far(p):
        """a lane whose near destination found no room: a single far part instead"""
        plan[p['net']] = dict(near=None, far=True, tp=False)
        r_ = dict(rank=p['rank'], net=p['net'], tp=False)
        groups.append(dict(kind='single', mem=[r_], d=rnd.uniform(6.0, 12.0)))
        extent[p['rank']] = p['rexit'] + groups[-1]['d']
    # --- (row2) the small row part placed: pushed out a quarter mm at a time to fit, 1.5-4.5 mm out
    if small:
        sp, ok = small, False
        for q in sp['run']:
            extent[q['rank']] = 0.0
        for i_ in range(13):
            dd = 1.5 + 0.25 * i_ + rnd.uniform(0, 0.2)
            pads = []
            for j_, q in enumerate(sp['run']):
                u = (j_ - (sp['kk'] - 1) / 2) * sp['pp'] + sp['mlat']
                for s_, net in ((sp['base'] + dd, q['net']), (sp['base'] + dd + 2 * sp['rowh'], sp['back'][j_])):
                    x_, y_ = face_xy(sp['nrm'], s_, u)
                    pads.append((x_, y_, sp['plen'] if sp['nrm'][0] else sp['pw'], sp['pw'] if sp['nrm'][0] else sp['plen'], net))
            o = dict(lo=min(q['rank'] for q in sp['run']), ln=sp['kk'], pads=pads, ref='U',
                     name='Package_SO:%s_synth' % ('MSOP-8' if sp['kk'] == 4 else 'SOT-23-6'))
            if place(o):
                ok = True
                break
        if ok:
            small = o
            for q in sp['run']:
                extent[q['rank']] = o['band'][0]
        else:
            small = None
            for xn_ in sp['xs']:
                drop_far(xn_)
            for q in sp['run']:
                go_far(q)
    # --- NEAR PARTS, each on its pin's ray at its distance (pushed out a quarter mm at a time to fit, to 6.5 mm): a
    # series resistor (its far pad a net going on outward), a pull-up to the rail, a cap to ground, or (kinds) a part on
    # the other side. The ones closer than 1.5 mm stand first, before the decaps take the room
    nears = []

    def place_near(p):
        pl = plan[p['net']]
        k = pl['near']
        n2 = {'series': pl.get('x'), 'pullup': '+3V3', 'cap': 'GND', 'back': 'GND'}[k]
        ok = False
        for i_ in range(int((6.5 - pl['d']) / 0.25) + 1):
            dd = max(p['pr'] + pl['d'], p['rexit'] + 0.3 + clr) + 0.25 * i_      # (pad 1's centre out along the ray)
            c0 = (p['o'][0] + p['dir'][0] * (dd + 0.5), p['o'][1] + p['dir'][1] * (dd + 0.5))
            o = dict(lo=p['rank'], ln=1, pads=radial2(c0[0], c0[1], p['dir'], p['net'], n2), ref='C' if k == 'cap' else 'R',
                     name='Capacitor_SMD:C_0402_1005Metric' if k == 'cap' else 'Resistor_SMD:R_0402_1005Metric', side='B' if k == 'back' else 'F')
            if k == 'back':      # (the other side: it shares no layer with the pin, and blocks none of the pads' layer)
                o['rect'] = _bbox([(x, y, sx, sy) for x, y, sx, sy, _n in o['pads']])
                if in_board(o['rect']) and not any(_rdist(o['rect'], q['rect']) < marg for q in objs_b):
                    o['band'] = band_of(o['rect'])
                    objs_b.append(o)
                    ok = True
                    break
                continue
            if place(o, relax=pl['d'] < 1.5 and i_ == 0):
                ok = True
                break
        if ok:
            nears.append(o)
            if not pl['far']:
                extent[p['rank']] = o['band'][0]
        else:
            # (no room near: the lane goes far instead; a series resistor's onward net goes with it)
            if k == 'series':
                drop_far(pl.get('x'))
            if pl.get('far'):
                pl['near'] = None
            else:
                go_far(p)
    order_ = [p for p in lanes if plan.get(p['net'], {}).get('near') in ('series', 'pullup', 'cap', 'back')]
    rnd.shuffle(order_)
    for p in order_:
        if plan[p['net']]['d'] < 1.5:
            place_near(p)
    # --- DECAPS: one 0402 per supply pin of a pour-less net or a rail, just past the pad row, along the face
    decaps = []
    for p in outer:
        if p['kind'] not in ('pwr', 'rail'):
            continue
        nrm = NRM[p['face']]
        tan = (abs(nrm[1]), abs(nrm[0]))
        out = rnd.uniform(0.8, 2.2) if p['part'] == 'U2' or f['caps'] == 'near' else rnd.uniform(3.0, 3.6)
        s0 = p['x'] * nrm[0] + p['y'] * nrm[1] + p['sx' if nrm[0] else 'sy'] / 2 + out
        u0 = p['x'] * tan[0] + p['y'] * tan[1]
        for du in (0, 0.5, -0.5, 1.0, -1.0, 1.5, -1.5, 2.0, -2.0, 2.5, -2.5, 3.0, -3.0):
            cx_, cy_ = face_xy(nrm, s0, u0 + du)
            pads = [(cx_ - tan[0] * 0.5, cy_ - tan[1] * 0.5, 0.55 if tan[0] else 0.6, 0.6 if tan[0] else 0.55, p['net']),
                    (cx_ + tan[0] * 0.5, cy_ + tan[1] * 0.5, 0.55 if tan[0] else 0.6, 0.6 if tan[0] else 0.55, 'GND')]
            o = dict(lo=p['rank'], ln=1, pads=pads, ref='C', name='Capacitor_SMD:C_0402_1005Metric')
            if place(o):
                decaps.append(o)
                break
    # --- the CRYSTAL: two neighbouring pins' nets to its two pads across their bisector, a cap from each to ground
    # beyond it
    if crystal:
        p, q = crystal
        a = math.atan2(p['dir'][1] + q['dir'][1], p['dir'][0] + q['dir'][0])
        dv = (math.cos(a), math.sin(a))
        nn = axis_of(dv)
        tt = (-nn[1], nn[0])
        lo_p, hi_p = (p, q) if (p['ang'] - a + math.pi) % (2 * math.pi) < (q['ang'] - a + math.pi) % (2 * math.pi) else (q, p)
        rr = (p['pr'] + q['pr']) / 2
        om = ((p['o'][0] + q['o'][0]) / 2, (p['o'][1] + q['o'][1]) / 2)
        ok = False
        for i_ in range(16):
            dd = max(plan[p['net']]['d'], (p['rexit'] + q['rexit']) / 2 - rr + 0.9) + 0.25 * i_
            c0 = (om[0] + dv[0] * (rr + dd), om[1] + dv[1] * (rr + dd))
            pads = []
            for uu, pin_ in ((-0.75, lo_p), (0.75, hi_p)):
                px, py = c0[0] + tt[0] * uu, c0[1] + tt[1] * uu
                pads.append((px, py, 0.8 if tt[0] else 1.0, 1.0 if tt[0] else 0.8, pin_['net']))
            o = dict(lo=p['rank'], ln=2,
                     pads=pads, ref='Y', name='Crystal:Crystal_SMD_2016_synth')
            caps = []
            for uu, pin_ in ((-0.75, lo_p), (0.75, hi_p)):
                cx_, cy_ = c0[0] + tt[0] * uu * 1.2 + nn[0] * 1.9, c0[1] + tt[1] * uu * 1.2 + nn[1] * 1.9
                caps.append(radial2(cx_, cy_, nn, pin_['net'], 'GND'))
            o['pads'] = pads + caps[0] + caps[1]
            o['split'] = [(2, 'Y', 'Crystal:Crystal_SMD_2016_synth'), (2, 'C', 'Capacitor_SMD:C_0402_1005Metric'),
                          (2, 'C', 'Capacitor_SMD:C_0402_1005Metric')]
            for pin_ in (p, q):
                extent[pin_['rank']] = 0.0
            if place(o):
                ok = True
                for pin_ in (p, q):
                    extent[pin_['rank']] = o['band'][0]
                break
        if not ok:
            crystal = None
            for pin_ in (p, q):
                go_far(pin_)
    for p in order_:
        if plan[p['net']].get('near') and plan[p['net']]['d'] >= 1.5:
            place_near(p)
    # --- FAR GROUPS, nearest first, each on the middle ray of its members at its distance (out, then in, then a few
    # degrees round, to fit): its pads in its members' round order -- a two-row connector's front row in order and its
    # back row reached round its ends; a SOIC's or a header's back pads through the gaps of its front row; an EDGE
    # connector's single row against the board's edge; a single 0603
    def g_pads(kind, mem, c, nn, tt):
        n_ = len(mem)
        slots = []                       # (u, v, sx_t, sy_n) in member order
        if kind == 'conn2':
            F = min(n_, max(1, round(n_ * 0.6)))
            L = (n_ - F) // 2
            R = n_ - F - L
            m = max(F, L + R, 2)
            fo = (m - F) // 2
            pos = {}
            for i in range(F):
                pos[L + i] = (fo + i, -0.9)
            for j in range(L):
                pos[L - 1 - j] = (j, 0.9)
            for j in range(R):
                pos[L + F + j] = (m - 1 - j, 0.9)
            allp = [(j, v) for v in (-0.9, 0.9) for j in range(m)]
            used = {pos[i]: i for i in range(n_)}
            out = []
            for j, v in allp:
                u = (j - (m - 1) / 2) * 0.5
                out.append((u, v, 0.3, 1.2, mem[used[(j, v)]]['net'] if (j, v) in used else ''))
            return out, None
        if kind == 'bus':
            P = 4 if n_ <= 4 else 8
            s0 = (P - n_) // 2
            return [((j - (P - 1) / 2) * 1.27, v, 0.6, 1.5, mem[j - s0]['net'] if v < 0 and 0 <= j - s0 < n_ else '')
                    for j in range(P) for v in (-2.7, 2.7)], None
        if kind in ('soic', 'header'):
            pt, rv, st, sn = (1.27, 2.7, 0.6, 1.5) if kind == 'soic' else (2.54, 1.27, 1.7, 1.7)
            P = (4 if n_ <= 8 else 8) if kind == 'soic' else (n_ + 1) // 2 + 1
            s0 = (2 * P - n_) // 2
            used = {s0 + i: mem[i]['net'] for i in range(n_)}
            out = []
            for j in range(P):
                for k_, v in ((0, -rv), (1, rv)):
                    out.append(((j - (P - 1) / 2) * pt, v, st, sn, used.get(2 * j + k_, '')))
            return out, 'tht' if kind == 'header' else None
        if kind == 'edge':
            P = n_ + 2
            return [((j - (P - 1) / 2) * EDGE_PITCH, 0.0, EDGE_W, 1.2, mem[j - 1]['net'] if 1 <= j <= n_ else '') for j in range(P)], None
        return [(0.0, -0.8, 0.9, 0.8, mem[0]['net']), (0.0, 0.8, 0.9, 0.8, '')], None

    def to_board(sl, c, nn, tt):
        return [(c[0] + u * tt[0] + v * nn[0], c[1] + u * tt[1] + v * nn[1], st if tt[0] else sn, sn if tt[0] else st, net)
                for u, v, st, sn, net in sl]
    FRONT = {'conn2': 0.9, 'soic': 2.7, 'bus': 2.7, 'header': 1.27, 'single': 0.8}      # (the front row's offset)
    REFP = {'conn2': 'J', 'soic': 'U', 'bus': 'U', 'header': 'J', 'edge': 'J', 'single': 'R'}
    FPN = {'conn2': 'Connector:FPC_synth_%d', 'soic': 'Package_SO:SOIC-%d_synth', 'header': 'Connector_PinHeader_2.54mm:PinHeader_2x%d_synth',
           'edge': 'Connector_FFC-FPC:Edge_synth_%d', 'single': 'Resistor_SMD:R_0603_1608Metric', 'bus': 'Package_SO:SOIC-%d_synth'}
    placed_g = []
    dropped = []

    def place_group(g):
        mem = g['mem']
        a_ref = outer[mem[0]['rank']]['ang']
        mem.sort(key=lambda r_: ((outer[r_['rank']]['ang'] - a_ref + math.pi / 6) % (2 * math.pi), r_['net']))
        sx_ = sum(outer[r_['rank']]['dir'][0] for r_ in mem)
        sy_ = sum(outer[r_['rank']]['dir'][1] for r_ in mem)
        phi = math.atan2(sy_, sx_)
        om = (sum(outer[r_['rank']]['o'][0] for r_ in mem) / len(mem), sum(outer[r_['rank']]['o'][1] for r_ in mem) / len(mem))
        r0 = sum(outer[r_['rank']]['pr'] for r_ in mem) / len(mem) + g['d']
        rmin = sum(outer[r_['rank']]['rexit'] for r_ in mem) / len(mem) + 1.0
        lo = mem[0]['rank']
        ln = (mem[-1]['rank'] - lo) % NR + 1
        kind = g['kind']
        if kind == 'edge':
            dv = (math.cos(phi), math.sin(phi))
            ts = [(((PW if dv[0] > 0 else 0) - om[0]) / dv[0], (1 if dv[0] > 0 else -1, 0)) if abs(dv[0]) > 1e-9 else (1e9, None),
                  (((PW if dv[1] > 0 else 0) - om[1]) / dv[1], (0, 1 if dv[1] > 0 else -1)) if abs(dv[1]) > 1e-9 else (1e9, None)]
            tt_, nn = min(ts)
            tt = (-nn[1], nn[0])
            hit = (om[0] + dv[0] * tt_, om[1] + dv[1] * tt_)
            s_edge = (PW if (nn[0] > 0 or nn[1] > 0) else 0.0)
            depth = EDGE_SET + 0.6
            for du in [0] + [s_ * 0.5 * k_ for k_ in range(1, 41) for s_ in (1, -1)]:
                # (the centre: `depth` in from the edge, along it by du)
                if nn[0]:
                    cxy = (s_edge - nn[0] * depth, hit[1] + du * tt[1])
                else:
                    cxy = (hit[0] + du * tt[0], s_edge - nn[1] * depth)
                pads = to_board(g_pads('edge', mem, cxy, nn, tt)[0], cxy, nn, tt)
                rc = _bbox([(x, y, sx, sy) for x, y, sx, sy, _n in pads])
                if not in_board(rc, EDGE_SET - 1e-6) or any(_rdist(rc, q) < marg for q in occ):
                    continue
                o = dict(lo=lo, ln=ln, pads=pads, kind='edge', ref='J', name=FPN['edge'] % len(pads), edge=dict(nn=nn))
                if place_edge(o):
                    return o
            return None
        cands = []
        for dr in [0.5 * k_ for k_ in range(0, 25)] + [-0.5 * k_ for k_ in range(1, 13)]:
            for da in (0, 2, -2, 4, -4, 7, -7):
                cands.append((abs(dr) + abs(da) * 0.15, dr, da))
        cands.sort()
        for _c, dr, da in cands:
            a = phi + math.radians(da)
            dv = (math.cos(a), math.sin(a))
            nn = axis_of(dv)
            tt = (-nn[1], nn[0])
            if r0 + dr < rmin:
                continue
            rr = r0 + dr + FRONT[kind]
            c = (om[0] + dv[0] * rr, om[1] + dv[1] * rr)
            if kind == 'single':
                pads = radial2(c[0], c[1], dv, mem[0]['net'], '', half=0.8, along=0.8, across=0.9)
                tht = None
            else:
                sl, tht = g_pads(kind, mem, c, nn, tt)
                pads = to_board(sl, c, nn, tt)
            o = dict(lo=lo, ln=ln, pads=pads, kind=kind, ref=REFP[kind],
                     name=FPN[kind] % (len(pads) if kind != 'header' else len(pads) // 2) if '%d' in FPN[kind] else FPN[kind], tht=tht)
            if place(o):
                o['chain_objs'] = []
                for k_ in range(1, g.get('chain', 0) + 1):          # (a bus's chain, each part out past the last)
                    step = 7.9 if kind == 'bus' else 3.0
                    c2 = (c[0] + dv[0] * step * k_, c[1] + dv[1] * step * k_)
                    pads2 = radial2(c2[0], c2[1], dv, mem[0]['net'], '', half=0.8, along=0.8, across=0.9) if kind == 'single' else \
                        to_board(g_pads(kind, mem, c2, nn, tt)[0], c2, nn, tt)
                    o2 = dict(lo=lo, ln=ln, pads=pads2, kind=kind, ref=REFP[kind], name=o['name'])
                    if not place(o2):
                        break
                    o['chain_objs'].append(o2)
                return o
        return None

    def place_edge(o):
        o['rect'] = _bbox([(x, y, sx, sy) for x, y, sx, sy, _n in o['pads']])
        if not fits(o):
            return False
        o['band'] = band_of(o['rect'])
        objs.append(o)
        occ.append(o['rect'])
        return True
    groups.sort(key=lambda g: (g['kind'] == 'edge', g['d']))
    for g in groups:
        if not g['mem']:
            continue
        o = place_group(g)
        if o is not None:
            placed_g.append(o)
            continue
        for r_ in g['mem']:          # (no room as one: each member alone, as a single)
            o = place_group(dict(kind='single', mem=[r_], d=g['d']))
            if o is None:
                o = place_group(dict(kind='single', mem=[r_], d=rnd.uniform(6.0, 12.0)))
            if o is not None:
                placed_g.append(o)
            else:
                dropped.append(r_['net'])
    # (a dropped onward net leaves its series resistor's far pad bare; a dropped lane with no near pad has no net)
    for o in nears:
        o['pads'] = [pd if pd[4] not in dropped else pd[:4] + ('',) for pd in o['pads']]
    for p in lanes:
        pl = plan.get(p['net'], {})
        if p['net'] in dropped and not pl.get('near'):
            p['net'] = ''
    # --- FILLERS (--fill): 0402s and 0603s where they leave every lane its room, 2-15 mm out, as many as fill x
    # FILL_TRIES tries a lane -- the other parts a real board has round a part; a P_TRANSIT share of the tries a PAIR of
    # them 15-50 degrees apart round the part on a net of their own (Z..), TRANSIT traffic across the lanes' way out:
    # the lanes keep their flat way (the transit net can go round or dive), but someone pays for the crossing
    fillers = []
    transit = []
    angs = [p['ang'] for p in outer]
    import bisect

    def filler(a, rr, net):
        om = foot(cg[0] + 1000 * math.cos(a), cg[1] + 1000 * math.sin(a))
        dv = (math.cos(a), math.sin(a))
        c0 = (om[0] + dv[0] * (ray_exit(om, dv) + rr), om[1] + dv[1] * (ray_exit(om, dv) + rr))
        big = rnd.random() < 0.5
        o = dict(lo=bisect.bisect_left(angs, a) % NR, ln=0, ref='R' if big else 'C',
                 pads=radial2(c0[0], c0[1], (dv[1], -dv[0]) if rnd.random() < 0.5 else dv, net, '', half=0.8 if big else 0.5,
                              along=0.8 if big else 0.55, across=0.9 if big else 0.6),
                 name='Resistor_SMD:R_0603_1608Metric' if big else 'Capacitor_SMD:C_0402_1005Metric')
        return o if place(o) else None
    for _i in range(int(fill * FILL_TRIES * len(lanes))):
        a = rnd.uniform(-math.pi, math.pi)
        if rnd.random() < P_TRANSIT:
            zn = 'Z%02d' % (len(transit) + 1)
            o1 = filler(a, rnd.uniform(2.0, 15.0), zn)
            if o1 is None:
                continue
            a2 = a + math.radians(rnd.uniform(15, 50)) * rnd.choice((1, -1))
            o2 = filler((a2 + math.pi) % (2 * math.pi) - math.pi, rnd.uniform(2.0, 15.0), zn)
            if o2 is None:
                o1['pads'] = [pd[:4] + ('',) for pd in o1['pads']]
                fillers.append(o1)
                continue
            fillers += [o1, o2]
            transit.append(zn)
            continue
        o = filler(a, rnd.uniform(2.0, 15.0), '')
        if o is not None:
            fillers.append(o)
    # --- SWAPS (planned:X): round(X * lanes / 2) pairs of lane pins of one part, 1-3 places apart in its pin order,
    # exchange their nets -- each now crosses the other on the way to its destination
    lane_pins = {}
    for p in pins:
        if p['kind'] == 'sig' and p['net'] and (p['part'] == 'U1' or not p.get('bundle')):
            lane_pins.setdefault(p['part'], []).append(p)
    for v in lane_pins.values():
        v.sort(key=lambda p: p['num'])
    owner = {p['net']: (p['part'], i) for ref, v in lane_pins.items() for i, p in enumerate(v)}
    nl = sum(len(v) for v in lane_pins.values())
    swapped = []
    done = set()
    want = int(round(X * nl / 2))
    tries = 0
    while len(swapped) < want and tries < 2000:
        tries += 1
        ref = rnd.choice(sorted(lane_pins))
        v = lane_pins[ref]
        i = rnd.randrange(len(v))
        j = i + rnd.choice((1, 2, 3, -1, -2, -3))
        if not 0 <= j < len(v) or (ref, j) in done or (ref, i) in done:
            continue
        a_, b_ = v[i], v[j]
        a_['net'], b_['net'] = b_['net'], a_['net']
        done |= {(ref, i), (ref, j)}
        swapped.append(sorted([a_['net'], b_['net']]))
    swapped_nets = sorted({n_ for s_ in swapped for n_ in s_})
    # --- emit: the fanned parts, then every placed part, refs numbered per prefix
    count = {}

    def ref_of(pre):
        count[pre] = count.get(pre, 0) + 1
        return '%s%d' % (pre, count[pre] + (3 if pre == 'U' else 0))
    for ref, pt in parts.items():
        qp = [(str(p['num']), p['x'] - pt['c'][0], p['y'] - pt['c'][1], p['sx'], p['sy'], p['net']) for p in pins if p['part'] == ref]
        if 'ep' in pt:
            qp.append((pt['ep'][0], 0, 0, pt['ep'][1], pt['ep'][2], pt['ep'][3]))
        b.fp(ref, 'Package_DFN_QFN:QFN-%d_synth' % sum(1 for p in pins if p['part'] == ref), pt['c'][0], pt['c'][1], qp)

    def emit(o, pads=None, ref=None, name=None, side='F', kind=None):
        pads = pads or o['pads']
        bx = _bbox([(x, y, sx, sy) for x, y, sx, sy, _n in pads])
        cx_, cy_ = (bx[0] + bx[2]) / 2, (bx[1] + bx[3]) / 2
        b.fp(ref or ref_of(o['ref']), name or o['name'], cx_, cy_,
             [(str(i + 1), x - cx_, y - cy_, sx, sy, n_) for i, (x, y, sx, sy, n_) in enumerate(pads)], side=side, kind=kind)
    if small:
        emit(small)
    for o in decaps:
        emit(o)
    if crystal:
        o = [q for q in objs if q.get('split')][0]
        emit(o, pads=o['pads'][:2], ref=ref_of('Y'), name='Crystal:Crystal_SMD_2016_synth')
        emit(o, pads=o['pads'][2:4], ref=ref_of('C'), name='Capacitor_SMD:C_0402_1005Metric')
        emit(o, pads=o['pads'][4:6], ref=ref_of('C'), name='Capacitor_SMD:C_0402_1005Metric')
    for o in nears:
        emit(o, side=o.get('side', 'F'))
    for o in fillers:
        emit(o)
    for o in placed_g:
        emit(o, kind=o.get('tht'))
        for o2 in o.get('chain_objs', ()):
            emit(o2)
    # --- what the bench asks: the lanes, the FLAT nets (a crossing-free way on the pads' layer by construction: every
    # lane not swapped whose pads share a layer), and MIN_VIAS, a sound lower bound on the vias the lanes need
    allpads = []                                 # (net, layer set or None for a plated hole, x, y, ref, footprint name)
    for p in pins:
        allpads.append((p['net'], ('F',), p['x'], p['y'], p['part'], 'QFN'))
    for o in ([small] if small else []) + decaps + [q for q in objs if q.get('split')] + nears + placed_g + \
            [o2 for o in placed_g for o2 in o.get('chain_objs', ())]:
        for x, y, sx, sy, n_ in o['pads']:
            allpads.append((n_, None if o.get('tht') == 'tht' else (o.get('side', 'F'),), x, y, o['ref'], o.get('kind') or o['name']))
    bynet = {}
    for n_, ly, x, y, ref, kn in allpads:
        if n_:
            bynet.setdefault(n_, []).append((ly, x, y, ref, kn))
    lane_nets = sorted({p['net'] for p in pins if p['kind'] == 'sig' and p['net'] and
                        any(q[3] != p['part'] for q in bynet.get(p['net'], ()))})
    other_side = sorted(n_ for n_ in lane_nets if all(ly is not None for ly, *_r in bynet[n_]) and
                        not set.intersection(*[set(ly) for ly, *_r in bynet[n_]]))
    # (EDGE CROSSINGS: U1 is a hole the route cannot pass -- its pad gaps and the ring between its pads and its exposed
    # pad narrower than the floor's track + two clearances -- and an edge connector's pads stand on the board's edge with no way past them, so the
    # board less U1 is an ANNULUS with U1's pins on its inner boundary and the edge pads on its outer one. Disjoint
    # copper on one layer from the inner boundary to the outer keeps the two cyclic orders, so of the U1 lanes to edge
    # pads (pads all on the pads' layer) at most the longest cyclically ordered set can go with no via: each other one
    # needs one at least)
    f1 = f
    nl_ = f1['layers']
    plen, pw, over = f1['pad']
    ring = None
    if f1['ep']:
        ring = min(f1['bx'] / 2 + over - plen - f1['ep'][0] / 2, f1['by'] / 2 + over - plen - f1['ep'][1] / 2)
    ft, fc_ = FLOOR_TC[2 if nl_ == 2 else 4]
    hole = (f1['p'] - pw < ft + 2 * fc_) and ring is not None and ring < ft + 2 * fc_ and \
        EDGE_PITCH - EDGE_W < ft + 2 * fc_ and EDGE_SET < FLOOR_EDGE + ft + fc_
    c1 = parts['U1']['c']
    G = []
    for n_ in lane_nets:
        if n_ in other_side:
            continue
        pp_ = bynet[n_]
        u1 = [q for q in pp_ if q[3] == 'U1']
        ed = [q for q in pp_ if q[4] == 'edge']
        if len(u1) == 1 and ed and all(q[0] is not None and q[0] == ('F',) for q in pp_):
            G.append((math.atan2(ed[0][2] - c1[1], ed[0][1] - c1[0]), math.atan2(u1[0][2] - c1[1], u1[0][1] - c1[0]), n_))
    edge_bound = 0
    if hole and G:
        G.sort()
        rk = {a: i for i, a in enumerate(sorted(g_[1] for g_ in G))}
        edge_bound = len(G) - _cyc_lis([rk[g_[1]] for g_ in G])
    flat = sorted(n_ for n_ in lane_nets if n_ not in other_side and n_ not in swapped_nets and n_ not in blocked)
    # (crossings asked: per part, the lanes in pin order against the order the construction stood their destinations
    # in -- every swap's -- as crossings_asked above)
    cross = 0
    for ref, v in lane_pins.items():
        seq = [owner[p['net']][1] for p in v if p['net'] in owner and owner[p['net']][0] == ref]
        cross += _cyc_cross(seq)
    nets_used = set(b.nets)
    spec = dict(family=family, order=order, seed=seed, multi=0, fill=0.0, ref='U1', pitch=f['p'],
                layers=[l_ for l_, _ in layers], clearance=clr, track=trk, via=via, drill=drill,
                pours=[[n_, l_] for n_, l_ in f['pours'] if n_ in nets_used],
                supply_nets=sorted(n_ for n_ in ('GND', '+3V3', 'VCORE') if n_ in nets_used),
                signals=len(lane_nets), pins=sum(1 for p in pins if p['part'] == 'U1'), crossings_asked=cross,
                dials=sorted(k_ for k_, v_ in (('near', near), ('row2', row2), ('multipad', multipad), ('class_via', class_via), ('kinds', kinds)) if v_),
                board=[PW, PW], fan_refs=sorted(parts), lane_nets=lane_nets, flat_nets=flat, swapped=swapped,
                min_vias=len(other_side) + edge_bound,
                min_vias_rule=dict(other_side=other_side, edge_lanes=sorted(g_[2] for g_ in G), edge_bound=edge_bound, u1_hole=hole,
                                   ring=None if ring is None else round(ring, 4), floor_pass=round(ft + 2 * fc_, 4)),
                bundle=sorted(bundle), dropped=sorted(dropped), transit=transit, blocked=sorted(n_ for n_ in blocked if n_ in lane_nets), class_via=list(CLASS_VIA[f['rules']]) if class_via else None,
                fan_via=not class_via)
    return b, spec


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('--family', required=True, choices=sorted(FAMILIES))
    ap.add_argument('--order', default='same'); ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--multi', type=int, default=0); ap.add_argument('--fill', type=float, default=0.0)
    for d_ in ('near', 'row2', 'multipad', 'class-via', 'kinds'):
        ap.add_argument('--' + d_, action='store_true', help='a real-board dial (planned orders only; see the docstring)')
    a = ap.parse_args()
    dials = dict(near=a.near, row2=a.row2, multipad=a.multipad, class_via=a.class_via, kinds=a.kinds)
    if a.order.startswith('planned:'):
        b, spec = build_planned(a.family, a.order, a.seed, fill=a.fill, **dials)
    elif any(dials.values()):
        raise SystemExit('the real-board dials go with a planned order (planned:X)')
    else:
        b, spec = build(a.family, a.order, a.seed, a.multi, a.fill)
    open(a.out, 'w').write(b.text())
    json.dump(project(spec), open(a.out[:-10] + '.kicad_pro', 'w'), indent=1)
    json.dump(spec, open(a.out[:-10] + '.json', 'w'), indent=1)
    print(f"wrote {a.out} family={a.family} order={a.order} seed={a.seed} pins={spec['pins']} "
          f"signals={spec['signals']} crossings_asked={spec['crossings_asked']}")
