#!/usr/bin/env python3
"""A row part read plainly for the one search: nothing of a pin's laid, nothing kept for it (awx/lattice_array.py: RowArray's
`searched`, pad_line; awx/one_sides.py: read_array, agents_of, shut_in, write_back; awx/one_search.py: Side.joins, apart).

  python3 tests/test_622_lattice_row_searched.py

For the search before this one a row part's supply pins were laid beforehand: a point past each pad was chosen, a track to it
drawn, the places round it kept, and a strip straight out of every lane's pin shut to other nets' vias. Each kind of pin that had
no place beside its one point then needed a rule of its own. Read plainly, a pin starts anywhere in its pad and walks to a via of
its net, and the rules are one. On a connector with every such pin -- two of a net side by side, one with another net's pad across
its line on the other face, one with the places on both its sides shut, two of two nets side by side, a rail with one pin here,
and one the board's own copper shuts in:

1. the reading: every supply pin starts in its pad, at either end of it; no point and no via place the other reading has is lost,
   and there are more of both;
2. the points only one pin's pad shuts are that pin's, a supply pin's as a lane's;
3. searched, every pin gets to a via of its net but the one shut in, by no rule of its own;
4. ...that one, shut in before anything is laid, named by shut_in, and no party that is waited for;
5. ...no two holes nearer than the board's rule, one net's neither; no copper nearer another net's than the clearance;
6. in the end each has a via of its own where there is room for one (apart); two pins between which one place is left share it;
7. written back, today's arrays read each pin's way as one of its own, their audit clean.
"""
import contextlib
import io
import itertools
import math
import os
import sys
import tempfile

import numpy as np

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
import one_search as OS  # noqa: E402
import one_sides as SI  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
RP, ROWS, PAD_L, PAD_W, GAP = 0.4, 30, 0.7, 0.2, 3.08   # the connector: its pitch, pins a row, a pad, the rows' middles apart
JX, JY = 20.0, 15.0
# the pins (row, place in it) that are supply, and their nets: every other pin of both rows is a bus lane's
TWINS, FACE, BEHIND, FIRST, SECOND, LONE, SHUT = ((1, 3), (1, 4)), (0, 9), (0, 14), (0, 20), (0, 21), (0, 26), (1, 20)
SUPPLY = {**{p_: 'RAIL' for p_ in TWINS}, (1, 5): 'GND', FACE: 'GND', BEHIND: 'GND', FIRST: 'VA', SECOND: 'GND', LONE: 'LONE', SHUT: 'GND'}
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


WALL = []


# the pads on the other face: (x, y, width, height, net), each where its case needs it (the near row's inward is +x)
def far_pads():
    out = []
    x, y = pin_xy(*SHUT)
    WALL[:] = [(x - 0.35 - 0.2, y, 0.16, 0.75), (x + 0.35 + 0.2, y, 0.16, 0.75)]     # (on the pins' own face, across both ends of a pin)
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
    caps += '\n' + '\n'.join(f'''  (footprint "t:W" (layer "B.Cu") (at {x:.3f} {y:.3f})
    (property "Reference" "W{k}" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size {w} {h}) (layers "B.Cu" "B.Mask") {net('X')}))''' for k, (x, y, w, h) in enumerate(WALL))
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


def array(pcb, searched):
    bus = {p.net_id for p in pcb.footprints['J1'].pads if p.net_name.startswith('B')}
    with contextlib.redirect_stdout(io.StringIO()):
        R = RE.lattice_of(pcb, 'J1', LAYERS, RULES, (4.0, JY), bus=bus, searched=searched)
        R.inner = [l_ for l_ in LAYERS if l_ not in (R.pad_layer, 'In1.Cu')]
        FL.prepare(R, pcb, LAYERS, RULES, {('J1', p.pad_number) for p in pcb.footprints['J1'].pads if p.net_id in bus},
                   {z.net_id for z in pcb.zones}, 1.0)
    return R


with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w') as f:
        f.write(board())
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
by = {p.pad_number: p for p in pcb.footprints['J1'].pads}
sup = {number(*i): by[number(*i)] for i in SUPPLY}
old, R = array(pcb, False), array(pcb, True)
pl = R.pad_layer
off = {n: FL.RE.pad_gap(p, R.xy(q)) for n, p in sup.items() for q in R.pad_line(n)}
ends = {n: (R.xy(R.pad_line(n)[0])[0], R.xy(R.pad_line(n)[-1])[0]) for n in sup}
check('1. every supply pin starts in its pad, at either end of it', all(v <= 1e-9 for v in off.values())
      and all(abs(b - a) > PAD_L - 3 * R.sx for a, b in ends.values()), ends)
free = [(len(old.free[pl] - R.free[pl]), len(R.free[pl] - old.free[pl]))]
place = {nm: (len({s for s in old.site_ok | set(old.site_nets) if old.valid(s, nid)} - {s for s in R.site_ok | set(R.site_nets) if R.valid(s, nid)}),
              len({s for s in R.site_ok | set(R.site_nets) if R.valid(s, nid)}) - len({s for s in old.site_ok | set(old.site_nets) if old.valid(s, nid)}))
         for nm, nid in (('GND', sup[number(*FACE)].net_id), ('another', -1))}
check('1. no point and no via place lost by it, more of both', free[0][0] == 0 and free[0][1] > 0 and all(a == 0 and b > 0 for a, b in place.values()), (free, place))
lane = next(p for p in pcb.footprints['J1'].pads if p.net_name == 'B0_11')
out = R._start_seg(R.ball[lane.pad_number], R._dir[lane.pad_number], R.pin_face[lane.pad_number])
strip = lambda A: {s for s in A.site_ok if FL.seg_dist(A.xy(s), *out) < RULES['via_size'] / 2 + RULES['clearance'] + RULES['track'] / 2 - 1e-9}      # noqa: E731
check('1. ...the strip straight out of a lane\'s pin open to every net\'s via', len(strip(R)) > 0 and not strip(old), (len(strip(R)), len(strip(old))))
S = SI.read_array(R, LAYERS)
SI.agents_of(S)
num = {}
for i, a in enumerate(S.agents):
    a.num = num[a.key[1]] = i + 1
SI.whose(S, num)
own = {n: int((S.whose == num[R.ball[n]]).sum()) for n in sup}
check('2. the points only its pad shuts are the pin\'s own', all(v >= len(R.pad_line(n)) for n, v in own.items()), own)
shut = SI.shut_in(S)
S.agents = [a for a in S.agents if a not in shut]
said = io.StringIO()
s = OS.Search([S], [], {}, [], log=lambda *a, **k: print(*a, file=said))
ok = s.rounds() or s.turns(lim=2000)
pin = {R.ball[n]: n for n in by}
way = {pin[k[1]]: w for k, w in s.way.items()}
check('4. the pin the board shuts in is named, and it alone', [pin[a.key[1]] for a in shut] == [number(*SHUT)], [pin[a.key[1]] for a in shut])
check('3. every other supply pin gets to a via of its net', ok and all(way.get(n) is not None and (way[n][2] is not None or way[n][3] is not None)
      for n in sup if n != number(*SHUT)), {n: way.get(n) and (way[n][2], way[n][3]) for n in sup})
away = lambda q, n: min(abs(q[0] - R.xy(c)[0]) + abs(q[1] - R.xy(c)[1]) for c in R.pad_line(n))      # noqa: E731
paid = {n: (round(w[0] - FL.VIA, 3), round(FL.STEP_MM * away(R.xy(divmod(int(w[2]), S.nj)), n), 3)) for n, w in way.items() if n in sup and w[2] is not None}
check('3. ...paying the track beyond its pad alone, whichever end it leaves by: some by the one, some by the other',
      len(paid) >= 5 and all(abs(a - b) < 0.03 for a, b in paid.values())
      and {(R.xy(divmod(int(way[n][2]), S.nj))[0] - by[n].global_x > 0) == (by[n].global_x < JX) for n in paid} == {True, False}, paid)
# (written back where one pin ends on another's copper: the two side by side, one place left to both)
R1 = array(pcb, True)
S.R = R1
two = [('J1', R.ball[number(*i)]) for i in TWINS]
mid = (pin_xy(*TWINS[0])[1] + pin_xy(*TWINS[1])[1]) / 2
for k in two:
    s.off(k)
get = [S.reach(s.others[k].start, s.maps(S, s.others[k].num, s.others[k].net)[0][:1], None, one=True)[0] for k in two]
one = min((c for c in np.nonzero(S.place(s.others[two[0]].net))[0] if abs(R.xy(divmod(int(c), S.nj))[1] - mid) < 1e-6), key=lambda c: get[0][c] + get[1][c])
full = [s.others[k].walk for k in two]
for k in two:
    s.others[k].walk = np.arange(S.n) == one
wait = list(two)
for _n in range(40):                    # (who stands in the way is put off and laid again)
    if wait:
        k = wait.pop(0)
        wait += s.place(k, s.other(k))
with contextlib.redirect_stdout(io.StringIO()):
    SI.write_back(S, s, {})
hang = {pin[k[1]]: pin[w_[3][1]] for k, w_ in s.way.items() if w_[3] is not None}
got = {k_.split('.')[1]: r_ for k_, r_ in R1.routes.items()}
check('7. a pin that ends on another\'s copper: its way stops there, the other\'s keeps its via', hang and not FL.audit(R1)
      and all(got[a]['via'] is None and len(got[a]['on']) == 1 and (got[b]['via'] is not None or b in hang) for a, b in hang.items())
      and sum(r_['via'] is not None for r_ in got.values()) == len({w_[2] for w_ in s.way.values() if w_[2] is not None}), (hang, FL.audit(R1)[:2]))
S.R = R
for k, w_ in zip(two, full):
    s.others[k].walk = w_
s.apart()
way = {pin[k[1]]: w for k, w in s.way.items()}
at = lambda c: R.xy(divmod(int(c), S.nj))          # noqa: E731
vias = {(w[2], s.others[k].net) for k, w in s.way.items() if w[2] is not None}
near = [(round(math.dist(at(a), at(b)), 3)) for (a, _n), (b, _m) in itertools.combinations(sorted(vias), 2) if math.dist(at(a), at(b)) < RULES['via_drill'] + RULES['hole_to_hole'] - 1e-6]
check('5. no two holes nearer than the board\'s rule, one net\'s neither', len(vias) >= 6 and not near, near)
from check_drc import point_to_pad_distance  # noqa: E402
foul = []
for k, w in s.way.items():
    a, n = s.others[k], pin[k[1]]
    pts = [(at(c), S.rows[r]) for r, c in w[4]]
    for p in (p for fp in pcb.footprints.values() for p in fp.pads if p.net_id != a.net):
        foul += [('track', n, p.component_ref, p.pad_number) for q, L in pts if L in p.layers and point_to_pad_distance(*q, p) < RULES['fan_track'] / 2 + RULES['clearance'] - 1e-6]
        if w[2] is not None and point_to_pad_distance(*at(w[2]), p) < RULES['via_size'] / 2 + RULES['clearance'] - 1e-6:
            foul.append(('via', n, p.component_ref, p.pad_number))
    for k2, w2 in s.way.items():
        if s.others[k2].net != a.net:
            foul += [('ways', n, pin[k2[1]]) for q, L in pts for c in [w2[2]] if c is not None and math.dist(q, at(c)) < RULES['via_size'] / 2 + RULES['fan_track'] / 2 + RULES['clearance'] - 1e-6]
            foul += [('tracks', n, pin[k2[1]]) for q, L in pts for r2, c2 in w2[4] if S.rows[r2] == L and math.dist(q, at(c2)) < RULES['fan_track'] + RULES['clearance'] - 1e-6]
check('5. ...no copper nearer another net\'s than the clearance', not foul, foul[:5])
a, b = (number(*i) for i in TWINS)
check('6. each supply pin a via of its own where there is room', sum(way[n][2] is not None for n in sup if n != number(*SHUT)) >= len(sup) - 2,
      {n: way[n][2] is not None for n in sup if n in way})
with contextlib.redirect_stdout(io.StringIO()):
    SI.write_back(S, s, {})
    audit = FL.audit(R)
mine = {k_.split('.')[1]: r for k_, r in R.routes.items()}
check('7. written back: a way of its own for each pin, one owner a point, the audit clean', not audit and set(sup) - {number(*SHUT)} <= set(mine)
      and all(r['via'] is not None or r['on'] for n, r in mine.items() if n in sup), (audit[:2], sorted(set(sup) - set(mine))))

print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
