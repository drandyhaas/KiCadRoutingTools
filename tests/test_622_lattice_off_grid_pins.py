#!/usr/bin/env python3
"""A ball array's lattice stands on the grid its pins stand on (awx/lattice_array.py: Array, grid_span).

  python3 tests/test_622_lattice_off_grid_pins.py

The bus step reads a through-hole connector whose pins stand on a grid as a ball array: its lanes leave it on a
lattice of half-pitch points, each pin's lane from its pin's point. The lattice took its pitch from every pad of the
part and its origin from the first pad's place. A connector's mounting pins stand off its signal pins' grid, and its
locating holes (non-plated: no copper, no net) nearer one pin than any two pins stand: the origin came off a mounting
pin, every signal pin stood a quarter pitch off its point, and the lattice's lines between two columns of pins ran
through the pins' copper instead of the gap. A pin standing behind a pin of the next column -- its straight way out
blocked, its way round through that gap -- had no way out of the array at all, on any layer, and the group's ends
dropped its whole bus to the chain for it. On a staggered two-column connector with a third column of larger pins,
two mounting pins off the grid and two locating holes:

1. the pitch is read off the pads with copper: the locating holes' spacing to a pin is not the array's pitch;
2. every pin on the grid most pins share stands exactly on its lattice point; the mounting pins off it within a
   quarter pitch of theirs;
3. every bus pin -- the two behind a pin of the next column too -- has a way out of the bare array on the pads'
   layer, with no via;
4. the witness: on the first pad's grid (the reading before) the bus pins stand off their points and the two behind
   have no way out on any layer;
5. the bus's frame (group.json, which the bus's own step checks its board against by two of the source's pads, found
   by number) is placed by pads a number names alone: the first pad by number was a locating hole, '', the reader
   found the other hole under that number, and the bus stopped before its lanes were laid;
6. a through-hole pin's drill keeps every via's hole off by the hole-to-hole rule, its own net's too: no via site in
   or beside a pin's drill (a pin took its own net's via in its pad, in the pin's drill: a violation, and a rung);
7. a through-hole pin is its own via: the plan of the array's other balls gives the connector's other pins no copper
   (it gave every one a via beside it);
8. the witness for 6-7: the same connector with surface pins -- the plan serves its other pins, and a pin's own
   point is a via site of its net;
9. grid_span: an array whose values all stand on one grid reads as it did -- the least value, the half pitches across.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.1, track=0.1, via_size=0.45, via_drill=0.2, fan_track=0.1, hole_to_hole=0.25,
                            source='test'))
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
RULES = {'clearance': 0.1, 'track': 0.1, 'via_size': 0.45, 'via_drill': 0.2, 'fan_track': 0.1, 'hole_to_hole': 0.25,
         'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
COL, ROW = 2.54, 2.032          # (the pins' columns apart; a column's pins apart, the next column's half a row off)
# (pad number, x, y, net, size, drill): two staggered columns of signal pins, a third column of larger pins -- a
# supply pin standing just past each of two signal pins, its way out blocked -- two mounting pins off the grid in
# both axes, two locating holes nearer a pin than any two pins stand
A, B, C = 10.0, 10.0 + COL, 10.0 + 2 * COL
PINS = [('1', A, 4.22, 'CT', 1.6, 0.9), ('2', A, 4.22 + ROW, 'D0', 1.6, 0.9), ('3', A, 4.22 + 2 * ROW, 'D1', 1.6, 0.9),
        ('4', A, 4.22 + 3 * ROW, 'D2', 1.6, 0.9), ('5', A, 4.22 + 4 * ROW, 'D3', 1.6, 0.9), ('6', A, 4.22 + 5 * ROW, 'CT', 1.6, 0.9),
        ('7', B, 3.204, 'CT', 1.6, 0.9), ('8', B, 3.204 + ROW, 'D4', 1.6, 0.9), ('9', B, 3.204 + 2 * ROW, 'D5', 1.6, 0.9),
        ('10', B, 3.204 + 4 * ROW, 'D6', 1.6, 0.9), ('11', B, 3.204 + 5 * ROW, 'D7', 1.6, 0.9), ('12', B, 3.204 + 6 * ROW, 'CT', 1.6, 0.9),
        ('13', C, 3.204, 'L0', 1.8, 1.1), ('14', C, 5.744, 'GND', 1.8, 1.1), ('15', C, 12.856, 'L1', 1.8, 1.1),
        ('16', C, 15.396, 'GND', 1.8, 1.1),
        ('17', A - 18.415, 1.235, 'GND', 2.3, 1.6), ('18', A - 18.415, 17.365, 'GND', 2.3, 1.6)]
HOLES = [(A - 15.24, 2.95), (A - 15.24, 15.65)]
BUS = ['D0', 'D1', 'D2', 'D3', 'D4', 'D5', 'D6', 'D7']
BEHIND = ('8', '11')            # (the signal pins standing just behind a pin of the next column)


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(smd=False):
    names = ['GND', 'CT', 'L0', 'L1'] + BUS
    num = {nm: i + 1 for i, nm in enumerate(names)}
    pads = '\n'.join((f'    (pad "{n}" smd circle (at {x:.4f} {y:.4f}) (size {s} {s}) (layers "F.Cu" "F.Mask") ' if smd else
                      f'    (pad "{n}" thru_hole circle (at {x:.4f} {y:.4f}) (size {s} {s}) (drill {d}) (layers "*.Cu" "*.Mask") ')
                     + f'(net {num[nm]} "{nm}"))' for n, x, y, nm, s, d in PINS)
    holes = '\n'.join(f'    (pad "" np_thru_hole circle (at {x:.4f} {y:.4f}) (size 3.2 3.2) (drill 3.2) '
                      f'(layers "*.Cu" "*.Mask"))' for x, y in HOLES)
    # (each bus net's other pad: a row of test points east of the connector)
    tps = '\n'.join(f'''  (footprint "t:TP" (layer "F.Cu") (at {30 + j * 1.5} 9)
    (property "Reference" "TP{j}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num[nm]} "{nm}"))
  )''' for j, nm in enumerate(BUS + ['L0', 'L1', 'CT']))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:CONN" (layer "F.Cu") (at 0 0)
    (property "Reference" "J1" (at 0 -2) (layer "F.SilkS"))
{pads}
{holes}
  )
{tps}
  (gr_rect (start -12 -3) (end 50 22) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def array(pcb):
    R = RE.Array(pcb, 'J1', LAYERS, RULES, (35.0, 9.0))
    bus_pads = {('J1', p.pad_number) for p in pcb.footprints['J1'].pads if p.net_name in BUS}
    with contextlib.redirect_stdout(io.StringIO()):
        FL.prepare(R, pcb, LAYERS, RULES, bus_pads, set(), 1.0)
    return R


def ways(R, pcb, n, inner):
    p = next(q for q in pcb.footprints['J1'].pads if q.pad_number == n)
    return FL.route(R, f'J1:{p.net_name}', p, p.net_id, LAYERS, R.pad_layer, inner, lambda L, q: 0.0, set())


def first_grid(vals, pitch, h, tol=0.02):
    """the reading before: the grid the least value stands on"""
    lo, hi = min(vals), max(vals)
    return lo, int(round((hi - lo) / h))


with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w') as f:
        f.write(board())
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    fp = pcb.footprints['J1']
    if sum(1 for p in fp.pads if p.pad_type == 'np_thru_hole') != 2 or len(fp.pads) != len(PINS) + 2:
        raise SystemExit('BROKEN TEST: the connector is not the 18 pins and 2 locating holes this test is about')
    R = array(pcb)
    least = min(b_ - a_ for a_, b_ in zip(sorted({round(p[2], 4) for p in PINS}), sorted({round(p[2], 4) for p in PINS})[1:]))
    check(f'1. the pitch is the pins\' own ({COL} x {least:.3f}), not the locating holes\' spacing to a pin',
          abs(R.ptx - COL) < 1e-6 and abs(R.pty - least) < 1e-6, (R.ptx, R.pty))
    by = {p.pad_number: p for p in fp.pads}
    off = {n: max(abs(R.xy(R.ball[n])[0] - by[n].global_x), abs(R.xy(R.ball[n])[1] - by[n].global_y)) for n, *_r in PINS}
    on_grid = [n for n, *_r in PINS if n not in ('17', '18')]
    check('2. every pin on the shared grid stands on its lattice point; the mounting pins within a quarter pitch of theirs',
          all(off[n] < 1e-6 for n in on_grid) and all(off[n] <= R.ptx / 4 + 1e-6 for n in ('17', '18')),
          {n: round(v, 4) for n, v in off.items() if v > 1e-6})
    out = {n: ways(R, pcb, n, []) for n, _x, _y, nm, *_r in PINS if nm in BUS}
    check('3. every bus pin has a way out of the bare array on the pads\' layer, with no via -- the two behind too',
          all(r is not None and r['via'] is None for r in out.values()),
          sorted(n for n, r in out.items() if r is None or r['via'] is not None))

    was = RE.grid_span
    RE.grid_span = first_grid
    try:
        R0 = array(pcb)
    finally:
        RE.grid_span = was
    off0 = {n: max(abs(R0.xy(R0.ball[n])[0] - by[n].global_x), abs(R0.xy(R0.ball[n])[1] - by[n].global_y)) for n in on_grid}
    inner = [l_ for l_ in LAYERS if l_ != R0.pad_layer]
    none0 = [n for n in BEHIND if ways(R0, pcb, n, inner) is None]
    check('4. the witness: on the first pad\'s grid the pins stand off their points, and the two behind have no way out',
          min(off0.values()) > 0.1 and sorted(none0) == sorted(BEHIND), (round(min(off0.values()), 4), none0))

    import lattice_group as LG
    two = LG.frame_pads(fp)
    num = {p.pad_number: p for p in fp.pads}           # (a reader that finds a pad by its number)
    first = sorted(fp.pads, key=lambda p: p.pad_number)[0]
    check('5. the frame\'s two pads are numbered pads the reader finds again -- the first by number was a locating '
          'hole, and the reader found the other one there',
          all(p.pad_number and num[p.pad_number] is p for p in two) and first.pad_number == '' and num[''] is not first,
          [(p.pad_number, num.get(p.pad_number) is p) for p in two])

    hh = RULES['hole_to_hole'] + RULES['via_drill'] / 2
    near_ = [(n, nm) for n, *_r in PINS for nm in [by[n].net_name]
             for s_ in R.site_ok | set(R.site_nets) if R.valid(s_, by[n].net_id)
             and ((R.xy(s_)[0] - by[n].global_x) ** 2 + (R.xy(s_)[1] - by[n].global_y) ** 2) ** 0.5 < by[n].drill / 2 + hh - 1e-6]
    check('6. no via site within the hole-to-hole rule of a pin\'s drill, its own net\'s neither', not near_, near_[:6])
    plan_ = sorted({it_[0] for it_ in R.resv.items} | set(R.sup.values()))
    check('7. a through-hole pin is its own via: the plan gives the connector\'s other pins no copper',
          not plan_ and not R.others, (plan_, sorted(R.others)))
    with open(path, 'w') as f:
        f.write(board(smd=True))
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb_s = parse_kicad_pcb(path)
    R_s = array(pcb_s)
    by_s = {p.pad_number: p for p in pcb_s.footprints['J1'].pads}
    own_s = [n for n, *_r in PINS if by_s[n].net_name not in BUS and R_s.valid(R_s.ball[n], by_s[n].net_id)]
    check('8. the witness: with surface pins the plan serves the other pins, and a pin\'s own point is a via site of '
          'its net', bool(R_s.resv.items) and bool(own_s), (len(R_s.resv.items), own_s))

    g, n_ = RE.grid_span([1.0, 1.8, 2.6, 4.2, 5.0], 0.8, 0.4)
    g2, n2 = RE.grid_span([0.3, 1.0, 1.8, 2.6, 4.2], 0.8, 0.4)
    check('9. grid_span: values on one grid read as before (the least, the half pitches across); one value off it '
          'leaves the grid the rest share',
          abs(g - 1.0) < 1e-9 and n_ == 10 and abs((1.0 - g2) / 0.8 - round((1.0 - g2) / 0.8)) < 1e-9 and g2 <= 0.3
          and (4.2 - g2) / 0.4 <= n2 + 1e-9, (g, n_, g2, n2))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
