#!/usr/bin/env python3
"""What a part at a bus's end is read as before a lane is laid (awx/lattice_array.py: pin_rows, lattice_of, Array; awx/escape_moves.py: mounting_tabs;
awx/whole_ctx.py: part_islands; awx/part_rows.py: faces_of, split; awx/lattice_group.py: rows_shown, dests_of_bus).

  python3 tests/test_622_lattice_part_readings.py

A SOCKET whose two rows of pins stand between two mounting tabs: the tabs, long across like a pin's pad and outermost, were taken for
one of its rows, the pins of that side for pads inside the rows -- on many nets, no row part's: the bus's end was laid on a ball
array's lattice, its lines a row's distance apart; on one, a part of a false row. And that lattice took the part's locating holes for balls: one that stands off the
lattice stopped the step. On such a socket, its tabs on no net and on the ground:

1. it is a row part of its two rows, the tabs set aside; its lattice is a row part's, its pins and its locating holes the lattice's pads, no tab;
2. every bus pin has a way out on the pads' layer, no via; none of them passes over a tab;
3. today's step gives the bus to the lattices (lattice_group.on_lattices), as it does that of a socket without tabs;
4. the witness: with its tabs read as pins its far row is not found, whether that row's pins are on one net or on many;
5. a ribbon connector, one row of pins opposite its two tabs, is a row part of one face, the side its bus goes on to, whichever that is; every bus
   pin has a way out that way with no via; and its bus is the lattices';
6. a ball array with a locating hole outside its balls is read, the hole no ball of it.

ANOTHER PART'S PADS are an island the lanes go round, one box a part, so that none weaves through a row of pins. A header whose two rows stand
either side of the bus's own array was one box round that array: no lane had a way out of it. On a header 24 mm wide round the array:

7. it is two islands, a row each, no array's pad in the box of either; its pins stay one wall along the row;
8. the witness: the same header beside the array, its box holding no end of the bus, is one island as it was, and so is a part with small parts
   between its pins; and an array's far-face pads are no end on the island's layer.

A CARD EDGE has a finger on either face of the board at each place, on two nets, and a lattice's point is one pin's: the one read later took the
place, the points before its finger were nobody's, and neither finger had a way out. On a card edge whose lanes end on its front face:

9. it is two parts to the group's model, a row each: the lanes' face under the part's own name, the other's fingers another part's, on their nets;
   every bus finger has a way out with no via;
10. the witness: read as one part none has; a part with lanes on both faces, and one with pins on one alone, are left as they are;
11. a destination no lane ends on keeps no bus from the lattices.

A LANE'S END IN ANOTHER PART'S BOX (lattice_ends.RoundWays.shut_in) is shut in on the layers that part's own pads stand on:

12. a pad on the back beneath a part on the front is come to on the back and on an inner layer, not on the front; beneath one whose pins go
    through the board on no layer; outside the box it is shut in on none.
"""
import contextlib
import io
import os
import sys
import tempfile
import types

ROOT = os.environ.get('PART_READINGS_ROOT') or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d_) for d_ in ('awx', 'py_router', 'rust_router')]
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

RULES = {'clearance': 0.1, 'track': 0.1, 'via_size': 0.45, 'via_drill': 0.2, 'fan_track': 0.1, 'hole_to_hole': 0.25, 'grid': 0.025}
_rules.install(_rules.Rules(**{k: v for k, v in RULES.items() if k != 'grid'}, source='test'))
import awx_settings  # noqa: E402
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
import lattice_group as LG  # noqa: E402
import part_rows as PT  # noqa: E402
import whole_ctx  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
LAYERS = ['F.Cu', 'B.Cu', 'In1.Cu', 'In2.Cu']
PINS, STEP, ROW = 16, 0.6, 4.1          # pins a row, their pitch, a row's distance from the middle
BUS = [f'D{i}' for i in range(PINS)]    # (the row turned to the bus's other end; the other row's pins are the ground's)


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def smd(n, x, y, w, h, net, num):
    return f'    (pad "{n}" smd rect (at {x:.4f} {y:.4f}) (size {w} {h}) (layers "F.Cu" "F.Mask") (net {num[net]} "{net}"))' if net else \
        f'    (pad "{n}" smd rect (at {x:.4f} {y:.4f}) (size {w} {h}) (layers "F.Cu" "F.Mask"))'


def hole(x, y, d=1.6):
    return f'    (pad "" np_thru_hole circle (at {x:.4f} {y:.4f}) (size {d} {d}) (drill {d}) (layers "*.Cu" "*.Mask"))'


def board(pads, more=''):
    """one part J1 at (20, 20) with `pads` (a function of the nets' numbers), a row of small parts' pads the bus's nets go on to, and `more`"""
    num = {nm: i + 1 for i, nm in enumerate(['GND'] + BUS)}
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    there = '\n'.join(f'''  (footprint "t:TP" (layer "F.Cu") (at {15 + 0.8 * i} 34)
    (property "Reference" "TP{i}" (at 0 1) (layer "F.SilkS"))
{smd('1', 0, 0, 0.5, 0.5, nm, num)}
  )''' for i, nm in enumerate(BUS))
    text = f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:CONN" (layer "F.Cu") (at 20 20)
    (property "Reference" "J1" (at 0 -2) (layer "F.SilkS"))
{pads(num)}
  )
{there}
{more}
  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        with open(path, 'w') as f:
            f.write(text)
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return parse_kicad_pcb(path)


def at(i):
    return (i - (PINS - 1) / 2) * STEP


def socket(tab='', tabs=True, many=False):
    """two rows of pins, long across; `tabs`: two mounting tabs past the far row, on net `tab`; two locating holes past the rows' ends; `many`: the
    far row's pins on many nets"""
    def pads(num):
        out = [smd(str(2 * i + 1), at(i), ROW, 0.35, 2.0, BUS[i], num) for i in range(PINS)]
        out += [smd(str(2 * i + 2), at(i) + STEP / 2, -ROW, 0.35, 2.0, BUS[i] if many else 'GND', num) for i in range(PINS)]
        if tabs:
            out += [smd('T1', at(0) - 1.0, -12.0, 3.5, 4.6, tab, num), smd('T2', at(PINS - 1) + 1.0, -12.0, 3.5, 4.6, tab, num)]
        return '\n'.join(out + [hole(at(0) - 1.75, 0.0), hole(at(PINS - 1) + 1.75, 0.0)])
    return pads


def ribbon(num):
    """one row of pins and the two tabs that hold the connector on its other side"""
    return '\n'.join([smd(str(i + 1), at(i), 2.0, 0.35, 1.5, BUS[i], num) for i in range(PINS)]
                     + [smd('M', at(0) - 1.5, -1.5, 2.0, 3.0, '', num), smd('M', at(PINS - 1) + 1.5, -1.5, 2.0, 3.0, '', num)])


def balls(num):
    """a ball array four balls deep, with a locating hole off either end of it"""
    return '\n'.join([f'    (pad "{"ABCD"[r]}{c}" smd circle (at {c * 0.8 - 1.2:.4f} {r * 0.8 - 1.2:.4f}) (size 0.4 0.4) (layers "F.Cu" "F.Mask") '
                      f'(net {num[BUS[4 * r + c]]} "{BUS[4 * r + c]}"))' for r in range(4) for c in range(4)] + [hole(-3.6, 0.0), hole(3.6, 0.0)])


def shape(g):
    return None if g is None else {f_: len(ps) for f_, ps in g['faces'].items()}


pin_rows = getattr(RE, 'pin_rows', lambda fp, toward=None: RE.qfn_geometry(fp))         # (the tree before had qfn_geometry alone)


def bus_ways(pcb, toward=(20.0, 34.0)):
    """(the lattice of J1, {bus net: its way out on the bare lattice's pads' layer, no via, or None})"""
    pads = [p for p in pcb.footprints['J1'].pads if p.net_name in BUS]
    with contextlib.redirect_stdout(io.StringIO()):
        R = RE.lattice_of(pcb, 'J1', LAYERS, RULES, toward, bus={p.net_id for p in pads}, searched=True)
        FL.prepare(R, pcb, LAYERS, RULES, {('J1', p.pad_number) for p in pads}, set(), 1.0)
    return R, {p.net_name: FL.route(R, f'J1:{p.net_name}', p, p.net_id, LAYERS, R.pad_layer, [], lambda L, q: 0.0, set()) for p in pads}


def flat(got):
    return len(got) == PINS and all(r and r['via'] is None for r in got.values())


for tab in ('', 'GND'):
    said = f'(tabs on {tab or "no net"})'
    pcb = board(socket(tab))
    fp = pcb.footprints['J1']
    if sum(p.pad_type == 'np_thru_hole' for p in fp.pads) != 2 or len(fp.pads) != 2 * PINS + 4:
        raise SystemExit('BROKEN TEST: the socket is not two rows, two tabs and two locating holes')
    R, got = bus_ways(pcb)
    pins = {p.pad_number for p in fp.pads if not p.pad_number.startswith('T')}
    check(f'1. {said} a row part of its two rows, no tab among its lattice\'s pads, and every pad on it',
          shape(pin_rows(fp)) == {'N': PINS, 'S': PINS} and isinstance(R, RE.RowArray) and {p.pad_number for p in R.pads} == pins
          and all(0 <= i < R.ni and 0 <= j < R.nj for i, j in R.ball.values()), (type(R).__name__, shape(pin_rows(fp)), len(R.pads)))
    held = [p for p in fp.pads if p.pad_number.startswith('T')]
    over = [n for n, r in got.items() if r for _L, q in r['pts'] for t in held if abs(R.xy(q)[0] - t.global_x) < t.size_x / 2 and abs(R.xy(q)[1] - t.global_y) < t.size_y / 2]
    check(f'2. {said} every bus pin has a way out with no via, none over a tab', flat(got) and not over,
          ([n for n, r in got.items() if not r], over))
    check(f'3. {said} its bus is the lattices\' as that of the socket without tabs is',
          [LG.on_lattices(b_, {'J1': ['J1']})[0]['J1'] for b_ in (pcb, board(socket(tabs=False)))] == [True, True])
was = [shape(RE.qfn_geometry(board(socket(tab, many=m_)).footprints['J1'])) for m_ in (False, True)]
check('4. the witness: its tabs read as pins, its far row is not found', was == [{'N': 2, 'S': PINS}, None], was)
check('4. ...without them it is, on one net and on many', all(shape(pin_rows(board(socket(tab, many=m_)).footprints['J1'])) == {'N': PINS, 'S': PINS} for m_ in (False, True)))
rib = board(ribbon)
shapes = [shape(pin_rows(rib.footprints['J1'], (20.0, y))) for y in (34.0, 6.0)]
check('5. a ribbon connector is a row part of one face, the side its bus goes on to', shapes == [{'S': PINS}, {'N': PINS}], shapes)
try:
    R, got = bus_ways(rib)
    check('5. ...every bus pin with a way out, no via, the pins its lattice\'s pads', isinstance(R, RE.RowArray) and flat(got) and len(R.pads) == PINS, (type(R).__name__, len(R.pads)))
except Exception as e:                      # (the tree before: two tabs for a row, whatever comes of it)
    check('5. ...every bus pin with a way out, no via, the pins its lattice\'s pads', False, repr(e)[:120])
check('5. ...its bus the lattices\'', LG.on_lattices(rib, {'J1': ['J1']})[0]['J1'])
pcb = board(balls)
try:
    R = RE.lattice_of(pcb, 'J1', LAYERS, RULES, (20.0, 34.0))
    off = [n for n, (i, j) in R.ball.items() if not (0 <= i < R.ni and 0 <= j < R.nj)]
    check('6. a ball array with a locating hole outside its balls: read, the hole no ball of it', type(R) is RE.Array and len(R.pads) == 16 and not off and '' not in R.ball, (len(R.pads), off))
except IndexError as e:
    check('6. a ball array with a locating hole outside its balls: read, the hole no ball of it', False, e)



def header(cx, thru=True, small=False):
    """a header of two rows of ten pins, 24 mm apart, its middle at (cx, 20); `thru`: its pins through the board, else on the back face alone;
    `small`: a small part's pad between its rows"""
    kind = (lambda x, y, n: f'    (pad "{n}" thru_hole circle (at {x} {y}) (size 1.6 1.6) (drill 1.0) (layers "*.Cu" "*.Mask"))') if thru else \
        (lambda x, y, n: f'    (pad "{n}" smd rect (at {x} {y}) (size 1.6 1.6) (layers "B.Cu" "B.Mask"))')
    pins = '\n'.join(kind(sx * 12.0, (i - 4.5) * 2.54, i + 1 + 10 * (sx > 0)) for sx in (-1, 1) for i in range(10))
    chip = f'''  (footprint "t:C" (layer "F.Cu") (at {cx} 10)
    (property "Reference" "C1" (at 0 1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask"))
  )''' if small else ''
    return f'''  (footprint "t:HDR" (layer "F.Cu") (at {cx} 20)
    (property "Reference" "A1" (at 0 1) (layer "F.SilkS"))
{pins}
  )
{chip}'''


def islands(pcb):
    """{label: its pads' numbers} of the header's islands, the bus between the array J1 and nobody"""
    ctx = types.SimpleNamespace(pcb=pcb, cfg=types.SimpleNamespace(track_width=0.1, clearance=0.1, grid_step=0.025))
    out = {}
    with awx_settings.given({'ROUTE_LAYERS': ','.join(LAYERS)}):
        labels = whole_ctx.part_islands(ctx, skip=('J1',))
    for (ref, i), lab in labels.items():
        if ref == 'A1':
            out.setdefault(lab, set()).add(int(pcb.footprints[ref].pads[i].pad_number))
    return out


rows = [set(range(1, 11)), set(range(11, 21))]
got = islands(board(balls, header(20)))
check('7. a header round the array is two islands, a row each', sorted(got.values(), key=min) == rows, got)
for what, there in (('beside the array', header(60)), ('beside it, a small part between its rows', header(60, small=True)),
                    ('round it, on the other face alone', header(20, thru=False))):
    got = islands(board(balls, there))
    check(f'8. the witness: a header {what} is one island as it was', list(got.values()) == [rows[0] | rows[1]], got)


def edge(num):
    """a card edge: at each place a finger on the front, the bus's, and one on the back, the ground's or no net's in turn"""
    return '\n'.join(f'    (pad "{f}{i + 1}" smd rect (at {(i - (PINS - 1) / 2):.2f} 0) (size 0.7 4.3) (layers "{L}.Cu" "{L}.Mask")'
                     + (f' (net {num[n]} "{n}"))' if n else ')') for i in range(PINS) for f, L, n in (('A', 'B', '' if i % 3 == 0 else 'GND'), ('B', 'F', BUS[i])))


def capture(pcb, ends):
    """the least a bus's capture says of its destinations: `ends` [its lanes' pads there], J1 and a part no lane ends on its destinations"""
    return {'bus': {'st': {'pcb': pcb, 'dref': 'J1', 'dests': ['J1', 'TP0'], 'dst_pad': {p.net_name: p for p in ends}}}}


pcb = board(edge)
fp = pcb.footprints['J1']
front = [p for p in fp.pads if p.pad_number[0] == 'B']
with contextlib.redirect_stdout(io.StringIO()):
    view, caps, _rows = LG.rows_shown(pcb, capture(pcb, front))
    both = LG.rows_shown(pcb, capture(pcb, front + [p for p in fp.pads if p.pad_number == 'A2']))[0]
    one = LG.rows_shown(rib, capture(rib, [p for p in rib.footprints['J1'].pads if p.net_name]))[0]
far = view.footprints.get('J1~far')
check('9. a card edge is two parts, a row each, the lanes\' face under its own name',
      len(view.footprints['J1'].pads) == PINS == len(far.pads if far else ()) and all('F.Cu' in p.layers for p in view.footprints['J1'].pads)
      and all(p.component_ref == 'J1~far' and PT.part_of(p) == 'J1' for p in far.pads)
      and sum(p.component_ref == 'J1~far' for n in view.nets.values() for p in n.pads if p.net_id) == sum(bool(p.net_id) for p in far.pads)
      and len(caps['bus']['st']['pcb'].footprints['J1'].pads) == PINS, sorted(r for r in view.footprints if r.startswith('J1')))
R, got = bus_ways(view)
check('9. ...every bus finger with a way out, no via', isinstance(R, RE.RowArray) and flat(got) and R.pad_layer == 'F.Cu', (type(R).__name__, R.pad_layer, sum(bool(r) for r in got.values())))
R, got = bus_ways(pcb)
taken = sum(1 for p in front if any(q is not p and R.ball.get(q.pad_number) == R.ball[p.pad_number] for q in fp.pads))
check('10. the witness: read as one part, every place is held by two fingers', taken == PINS, taken)
check('10. ...lanes on both faces, or pins on one alone: left as they are', both.footprints['J1'] is fp and one.footprints['J1'] is rib.footprints['J1'])
check('11. a destination no lane ends on keeps no bus from the lattices',
      hasattr(LG, 'dests_of_bus') and LG.dests_of_bus(caps['bus']) == ['J1'] and LG.on_lattices(view, {'bus': ['J1']})[0]['bus'] and not LG.on_lattices(view, {'bus': ['J1', 'TP0']})[0]['bus'])


def shut_on(kind, y):
    """the layers on which an end at (20, y) of part R is shut in by J1, its pins `kind`, the real group's own boxes and layers"""
    import whole_frame as wf
    pcb = board(ribbon if kind == 'front' else lambda num: header(0).split('(layer "F.SilkS"))')[1].rsplit('  )', 1)[0])
    with awx_settings.given({'ROUTE_LAYERS': ','.join(LAYERS)}):
        RW = types.SimpleNamespace(G=types.SimpleNamespace(own={r: wf.own_layers(pcb, r) for r in ('J1', 'TP0')}))
    b = {r: wf.copper_box(pcb, r) for r in ('J1', 'TP0')}
    return [L for L in LAYERS if FL.RoundWays.shut_in(RW, b, (0.0, 0, (20.0, y), 'TP0'), L)]


try:
    got = shut_on('front', 20.0), shut_on('through', 20.0), shut_on('front', 30.0)
except TypeError as e:                      # (the tree before asked for no layer)
    got = repr(e)[:120]
check('12. an end in another part\'s box is shut in on that part\'s own layers alone', got == (['F.Cu'], LAYERS, []), got)

print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks pass')
sys.exit(1 if BAD else 0)
