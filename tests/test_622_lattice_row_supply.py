#!/usr/bin/env python3
"""Every supply pin of a row part has a via of its net, its place chosen with the pins beside it in mind
(awx/lattice_array.py: RowArray.pins_together, _choose_balls, rails; awx/lattice_ends.py: prepare, together).

  python3 tests/test_622_lattice_row_supply.py

A two-row connector is a lattice of its own at a bus's end, and a supply pin is served there by a track straight off its
pad and a via beside it, in the strip between the rows, no lane may take the last place of. On a connector 0.4 mm in pitch
two vias side by side stand too near each other for the board's hole-to-hole rule, and small parts stand under it on the
other face. Four kinds of pin had no via at all, though each had room for one. On a connector made with each of them, far
enough apart that none touches another:

1. TWO PINS OF ONE NET SIDE BY SIDE, the net on no pour: one via serves both, on a place the two have in common -- asked
   for as one, each kept a place of its own nearer the other's than two holes may stand, and one pin was cut off;
2. A PAD OF ANOTHER NET ON THE OTHER FACE, across the pin's line: the pin's track passes over it, its via stands past it --
   the pad was read as a wall on the pins' own face, and the pin was given no place;
3. A PLACE STRAIGHT BEHIND THE PIN, where pads of the other face shut the places on both sides: a via on the pin's own line;
4. TWO PINS OF TWO NETS SIDE BY SIDE, one with a place on one side only: the second pin's place is chosen so that the
   first keeps its own -- given the first place that fits each, the two stood nearer than two holes may;
5. A RAIL WITH ONE PIN HERE, known by its pins on another part: a supply pin here too, not a lane's; a net of the bus never;
6. the plan of the supply copper as drawn: a via for every supply pin, on its pin's net, no two holes nearer than the rule,
   no via or track of it nearer another net's copper than the clearance;
7. the spare place straight behind a pin is priced to no lane passing it (R.pat_of holds none of them);
8. the witness: with the pins read one by one, as before, each of the pins of 1 to 4 is cut off, by its own cause.
"""
import contextlib
import io
import itertools
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

RULES = {'clearance': 0.09, 'track': 0.1, 'via_size': 0.45, 'via_drill': 0.2, 'fan_track': 0.1, 'hole_to_hole': 0.5,
         'grid': 0.025}
_rules.install(_rules.Rules(**{k: v for k, v in RULES.items() if k != 'grid'}, source='test'))
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
RP, ROWS, PAD_L, PAD_W, GAP = 0.4, 30, 0.7, 0.2, 3.08   # the connector: its pitch, pins a row, a pad, the rows' middles apart
JX, JY = 20.0, 15.0
# the pins (row, place in it) that are supply, and their nets: every other pin of both rows is a bus lane's
TWINS, FACE, BEHIND, FIRST, SECOND, LONE = ((1, 3), (1, 4)), (0, 9), (0, 14), (0, 20), (0, 21), (0, 26)
SUPPLY = {**{p_: 'RAIL' for p_ in TWINS}, (1, 5): 'GND', FACE: 'GND', BEHIND: 'GND', FIRST: 'VA', SECOND: 'GND', LONE: 'LONE'}
SPARE = [(1, 13), (1, 14), (1, 15), (0, 13), (0, 15)]   # (pins of no net beside the pin whose sides are shut)


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def pin_xy(row, i):
    return JX + (-1 if row == 0 else 1) * GAP / 2, JY + (i - (ROWS - 1) / 2) * RP


def number(row, i):
    return str(2 * i + 1 + row)


def net_of(row, i):
    return SUPPLY.get((row, i)) or (None if (row, i) in SPARE else f'B{row}_{i}')


# the pads on the other face: (x, y, width, height, net), each where its case needs it (the near row's inward is +x)
def far_pads():
    out = []
    x, y = pin_xy(*FACE)
    out.append((x + 0.03, y + 0.05, 0.56, 0.62, 'X'))                                  # across the pin's line
    x, y = pin_xy(*BEHIND)
    out += [(x, y + s * (0.33 + 0.15), 4.8, 0.3, 'X') for s in (-1, 1)]          # along both sides of the pin's line
    x, y = pin_xy(*FIRST)
    out.append((x + 1.2, y - 0.36, 3.0, 0.3, 'X'))                                     # the first pin's one side shut
    return out


def board():
    nets = ['GND', 'RAIL', 'VA', 'LONE', 'X'] + [net_of(r, i) for r in (0, 1) for i in range(ROWS)
                                                 if net_of(r, i) and net_of(r, i).startswith('B')]
    num = {nm: i + 1 for i, nm in enumerate(nets)}
    net = lambda nm: f'(net {num[nm]} "{nm}")' if nm else ''                # noqa: E731
    pins = '\n'.join(f'    (pad "{number(r, i)}" smd rect (at {pin_xy(r, i)[0] - JX:.3f} {pin_xy(r, i)[1] - JY:.3f}) '
                     f'(size {PAD_L} {PAD_W}) (layers "B.Cu" "B.Mask") {net(net_of(r, i))})' for r in (0, 1) for i in range(ROWS))
    caps = '\n'.join(f'''  (footprint "t:C" (layer "F.Cu") (at {x:.3f} {y:.3f})
    (property "Reference" "C{k}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size {w} {h}) (layers "F.Cu" "F.Mask") {net(nm)}))''' for k, (x, y, w, h, nm) in enumerate(far_pads()))
    # (every net's other pads: a test point each off the connector; the two rails with one pin here on one part, two pins each)
    tps = '\n'.join(f'''  (footprint "t:TP" (layer "F.Cu") (at {2 + (j % 20) * 0.9:.2f} {2 + (j // 20) * 0.9:.2f})
    (property "Reference" "TP{j}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") {net(nm)}))''' for j, nm in enumerate(n for n in nets if n not in ('LONE', 'VA')))
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{chr(10).join(f'  (net {i} "{nm}")' for nm, i in num.items())}
  (footprint "t:CONN" (layer "B.Cu") (at {JX} {JY})
    (property "Reference" "J1" (at 0 -4) (layer "B.SilkS"))
{pins}
  )
{caps}
{tps}
  (footprint "t:REG" (layer "F.Cu") (at 34 4)
    (property "Reference" "U2" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") {net('LONE')})
    (pad "2" smd rect (at 1 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") {net('LONE')})
    (pad "3" smd rect (at 2 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") {net('VA')})
    (pad "4" smd rect (at 3 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") {net('VA')}))
  (gr_rect (start 0 0) (end 40 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
  (zone (net {num['GND']}) (net_name "GND") (layer "In1.Cu") (uuid "z-gnd")
    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))
    (polygon (pts (xy 1 1) (xy 39 1) (xy 39 29) (xy 1 29))))
)
"""


def array(pcb):
    bus = {p.net_id for p in pcb.footprints['J1'].pads if p.net_name.startswith('B')}
    with contextlib.redirect_stdout(io.StringIO()):
        R = RE.lattice_of(pcb, 'J1', LAYERS, RULES, (4.0, JY), bus=bus)
        R.inner = [l_ for l_ in LAYERS if l_ not in (R.pad_layer, 'In1.Cu')]
        FL.prepare(R, pcb, LAYERS, RULES, {('J1', p.pad_number) for p in pcb.footprints['J1'].pads if p.net_id in bus},
                   {z.net_id for z in pcb.zones}, 1.0)
    return R


def said(R):
    """{each supply pin: (its way, its via's place off its pad's middle, inward and along the row; or None)}"""
    vnet, own, _left = FL.serve(R)
    out = {}
    for i in SUPPLY:
        b, (x, y) = R.ball[number(*i)], pin_xy(*i)
        t = own.get(b)
        q = R.xy(t) if t is not None else None
        out[i] = (R.way[number(*i)], None if q is None else (round((q[0] - x) * (1 if i[0] == 0 else -1), 3), round(q[1] - y, 3)))
    return out


def gap(q, s):
    """the least distance of point q from track s"""
    (ax, ay), (bx, by) = s['start'], s['end']
    L2 = (bx - ax) ** 2 + (by - ay) ** 2
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((q[0] - ax) * (bx - ax) + (q[1] - ay) * (by - ay)) / L2))
    return math.hypot(q[0] - ax - t * (bx - ax), q[1] - ay - t * (by - ay))


with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w') as f:
        f.write(board())
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    if len(pcb.footprints['J1'].pads) != 2 * ROWS or RE.qfn_geometry(pcb.footprints['J1']) is None:
        raise SystemExit('BROKEN TEST: the connector is not the two-row part this test is about')
    R = array(pcb)
    if R.kind != 'row' or 2 * R.m * R.sy > RULES['via_drill'] + RULES['hole_to_hole'] - 1e-6:
        raise SystemExit('BROKEN TEST: not a row part\'s lattice whose neighbouring places are nearer than two holes may stand')
    at, cut_off = said(R), {n for n in (number(*i) for i in SUPPLY) if R.ball[n] in R.un0}
    name = {p.net_id: p.net_name for p in pcb.footprints['J1'].pads}
    items = {}
    for (net_, b_), ss_ in R.resv.items.items():
        items.setdefault(name[net_], []).append((b_, ss_))

    a, b = TWINS
    mid = (pin_xy(*a)[1] + pin_xy(*b)[1]) / 2
    check('1. two pins side by side of one net on no pour ask for one via, on a place both have',
          len(items['RAIL']) == 1 and {s_ for s_ in items['RAIL'][0][1]} <= set(FL.sites_of(R, R.ball[number(*a)])) & set(FL.sites_of(R, R.ball[number(*b)])),
          [(b_, len(ss_)) for b_, ss_ in items['RAIL']])
    check('1. ...and both are served by it, between their two lines',
          at[a][1] and at[b][1] and abs(pin_xy(*a)[1] + at[a][1][1] - mid) < 1e-3 and abs(pin_xy(*b)[1] + at[b][1][1] - mid) < 1e-3
          and at[a][1][0] == at[b][1][0], (at[a], at[b]))
    pad = far_pads()[0]
    check('2. a pad of the other face across a pin\'s line is no wall to its track: its via stands past the pad',
          at[FACE][0] == 'in' and at[FACE][1] and pin_xy(*FACE)[0] + at[FACE][1][0] > pad[0] + pad[2] / 2, (at[FACE], cut_off))
    check('3. a pin whose places on both sides are shut has its via straight behind it, on its own line',
          at[BEHIND][1] and at[BEHIND][1][1] == 0.0 and at[BEHIND][1][0] > 0, at[BEHIND])
    qa, qb = ((pin_xy(*i)[0] + at[i][1][0], pin_xy(*i)[1] + at[i][1][1]) if at[i][1] else None for i in (FIRST, SECOND))
    check('4. of two pins side by side of two nets each has its via, two holes apart',
          qa and qb and math.dist(qa, qb) >= RULES['via_drill'] + RULES['hole_to_hole'] - 1e-6, (at[FIRST], at[SECOND]))
    check('5. a rail with one pin here and two on another part is a supply net here: its pin has a via and no lane',
          number(*LONE) not in R.lane_pins and at[LONE][0] in ('in', 'out') and at[LONE][1] is not None, at[LONE])
    check('5. ...and every pin of the bus stays a lane\'s', R.lane_pins == {number(r, i) for r in (0, 1) for i in range(ROWS)
                                                                          if (net_of(r, i) or '').startswith('B')}, len(R.lane_pins))
    check('6. no supply pin is cut off on the bare part', not cut_off, sorted(cut_off))
    with contextlib.redirect_stdout(io.StringIO()):
        tracks, vias, _left = FL.supply_copper(R, RULES)
    near_ = [(round(math.dist((u['x'], u['y']), (v['x'], v['y'])), 3), name[u['net_id']], name[v['net_id']])
             for u, v in itertools.combinations(vias, 2)
             if math.dist((u['x'], u['y']), (v['x'], v['y'])) < RULES['via_drill'] + RULES['hole_to_hole'] - 1e-6]
    check('6. ...the vias drawn, one for the two pins of a net: no two holes nearer than the board\'s rule',
          sorted(name[v['net_id']] for v in vias) == ['GND', 'GND', 'GND', 'GND', 'LONE', 'RAIL', 'VA'] and not near_,
          (sorted(name[v['net_id']] for v in vias), near_))
    from check_drc import point_to_pad_distance
    clr, foul = RULES['clearance'], []
    for v in vias:
        q = (v['x'], v['y'])
        foul += [('pad', name[v['net_id']], p.component_ref, p.pad_number) for fp in pcb.footprints.values() for p in fp.pads
                 if p.net_id != v['net_id'] and point_to_pad_distance(*q, p) < v['size'] / 2 + clr - 1e-6]
        foul += [('track', name[v['net_id']], name[s['net_id']]) for s in tracks
                 if s['net_id'] != v['net_id'] and gap(q, s) < v['size'] / 2 + s['width'] / 2 + clr - 1e-6]
    for s in tracks:
        foul += [('track to pad', name[s['net_id']], p.component_ref, p.pad_number) for fp in pcb.footprints.values() for p in fp.pads
                 if p.net_id != s['net_id'] and s['layer'] in p.layers
                 and any(point_to_pad_distance(s['start'][0] + t * (s['end'][0] - s['start'][0]) / 20, s['start'][1] + t * (s['end'][1] - s['start'][1]) / 20, p)
                         < s['width'] / 2 + clr - 1e-6 for t in range(21))]
    check('6. ...and none of its copper nearer another net\'s than the clearance', not foul, foul[:5])
    on_pin = [number(*i) for i in SUPPLY if R.ball[number(*i)] in R.pat_of]
    check('7. the place straight behind a supply pin is no price to a lane passing it', not on_pin, on_pin)

    # 8. THE WITNESS: the pins read one by one, as before
    RE.RowArray.pins_together = False
    try:
        R0 = array(pcb)
    finally:
        RE.RowArray.pins_together = True
    at0 = said(R0)
    un = {i for i in SUPPLY if R0.ball[number(*i)] in R0.un0}
    kept = {it_: s_ for s_, it_ in R0.resv.match.items()}
    two = lambda i, j: math.dist(*(R0.xy(next(s_ for it_, s_ in kept.items() if it_[1] == R0.ball[number(*k)])) for k in (i, j)))   # noqa: E731
    check('8. the witness, one by one: the two pins of a net were kept two places nearer than two holes may stand, one cut off',
          len(un & set(TWINS)) == 1 and two(*TWINS) < RULES['via_drill'] + RULES['hole_to_hole'] - 1e-6, sorted(un))
    check('8. ...the pin with the pad across its line on the other face had no way in at all', FACE in un and at0[FACE][0] != 'in', at0[FACE])
    check('8. ...the pin with both sides shut no place', BEHIND in un, at0[BEHIND])
    check('8. ...and of the two pins of two nets one was cut off, the places kept for them too near',
          len(un & {FIRST, SECOND}) == 1 and two(FIRST, SECOND) < RULES['via_drill'] + RULES['hole_to_hole'] - 1e-6, sorted(un))

print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
