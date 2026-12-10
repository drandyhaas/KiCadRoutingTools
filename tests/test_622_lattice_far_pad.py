#!/usr/bin/env python3
"""The lattice ends keep a via place for a pad beneath an array that the field walled in (awx/lattice_ends.py
prepare, FARPAD; awx/lattice_group.py solve's lesson).

  python3 tests/test_622_lattice_far_pad.py

A decoupling capacitor's pad under an array, on the other face, is reached by a via of its own net on it or a
clearance beside it. Where the laid field walls such a pad in and no other net's vias are there to move, the pad is
named to the next laying (R.far_keep, 'REF.PAD'), and prepare keeps it a place:

1. unnamed, a pad keeps nothing: the array's kept items are its balls' alone;
2. named, the ball group of its net that reaches one of its places is held to the places that serve them both --
   every one within a via's reach of the pad and its net's alone -- and no pad item is added beside it;
3. a named pad no ball group reaches keeps an item of its own, on its own places;
4. the bare array still gives a site to every item it gave one before (nothing kept takes another's only site);
5. only the pads named: the capacitor's other pad, unnamed, keeps nothing.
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

_rules.install(_rules.Rules(clearance=0.09, track=0.15, via_size=0.45, via_drill=0.3, fan_track=0.12, hole_to_hole=0.25,
                            source='test'))
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
RULES = {'clearance': 0.09, 'track': 0.15, 'via_size': 0.45, 'via_drill': 0.3, 'fan_track': 0.12, 'hole_to_hole': 0.25,
         'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH = 8, 0.8
REACH = RULES['via_size'] / 2 + RULES['clearance']


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board():
    """an 8 x 8 ball array (GND on a diagonal lattice of balls, its pour on In1.Cu; sixteen bus nets; the rest a net
    each) and, on the back under it, two capacitors: C1 with its GND pad on the via site beside a GND ball, C2 with
    its pad of a net no ball of the array carries (AUX) on a site between four other balls"""
    names = ['GND', 'VDD', 'AUX'] + [f'B{i}' for i in range(16)]
    net_of, k = {}, 0
    for i in range(N * N):
        r, c = divmod(i, N)
        if (r + 2 * c) % 5 == 0:
            net_of[i] = 'GND'
        elif k < 16 and 1 <= r < N - 1 and (r + c) % 2:
            net_of[i] = f'B{k}'
            k += 1
        else:
            names.append(f'U1_{i}')
            net_of[i] = names[-1]
    num = {nm: i + 1 for i, nm in enumerate(names)}
    balls = '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size 0.4 0.4) '
                      f'(layers "F.Cu" "F.Mask") (net {num[net_of[i]]} "{net_of[i]}"))' for i in range(N * N))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())

    def cap(ref, x, y, n1, n2):
        return f'''  (footprint "t:C0201" (layer "B.Cu") (at {x} {y})
    (property "Reference" "{ref}" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at -0.8 0) (size 0.4 0.46) (layers "B.Cu" "B.Mask") (net {num[n1]} "{n1}"))
    (pad "2" smd rect (at 0 0) (size 0.4 0.46) (layers "B.Cu" "B.Mask") (net {num[n2]} "{n2}"))
  )'''
    # (ball 0 is GND at (10, 10): its via site (10.4, 10.4). Ball 44 = row 5, col 4 at (13.2, 14.0): the site
    # (13.6, 14.4) stands between four balls of other nets)
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "F.Cu") (at 10 10)
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{balls}
  )
{cap('C1', 10.4, 10.4, 'VDD', 'GND')}
{cap('C2', 13.6, 14.4, 'VDD', 'AUX')}
  (footprint "t:TP" (layer "F.Cu") (at 30 20)
    (property "Reference" "TP1" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num['AUX']} "AUX"))
    (pad "2" smd rect (at 1 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num['VDD']} "VDD"))
  )
  (zone (net {num['GND']}) (net_name "GND") (layer "In1.Cu") (uuid "z-gnd")
    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))
    (polygon (pts (xy 2 2) (xy 40 2) (xy 40 26) (xy 2 26))))
  (gr_rect (start 0 0) (end 42 28) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
""", [f'B{i}' for i in range(16)]


def array(pcb, far):
    by_name = {n.name: i for i, n in pcb.nets.items()}
    R = RE.Array(pcb, 'U1', LAYERS, RULES, (30.0, 12.8))
    R.far_keep = frozenset(far)
    bus_pads = {('U1', p.pad_number) for p in pcb.footprints['U1'].pads if pcb.nets[p.net_id].name.startswith('B')}
    with contextlib.redirect_stdout(io.StringIO()):
        FL.prepare(R, pcb, LAYERS, RULES, bus_pads, {z.net_id for z in pcb.zones}, 1.0)
    return R, by_name


with tempfile.TemporaryDirectory() as td:
    text, _bus = board()
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    pad = {f'{fp.reference}.{p.pad_number}': p for fp in pcb.footprints.values() for p in fp.pads if fp.reference[0] == 'C'}
    gap = lambda key, R, s: RE.pad_gap(pad[key], R.xy(s))     # noqa: E731
    is_pad = lambda it: isinstance(it[1], tuple) and it[1][:1] == ('pad',)    # noqa: E731

    R0, ids = array(pcb, ())
    check('1. unnamed, a pad keeps nothing: every kept item is a ball\'s', not any(is_pad(it) for it in R0.resv.items),
          [it for it in R0.resv.items if is_pad(it)])
    reach0 = [it for it, ss in R0.resv.items.items() if it[0] == ids['GND'] and any(gap('C1.2', R0, s) < REACH for s in ss)]
    check('1. ...and a GND ball group reaches the capacitor\'s GND pad with other places beside',
          bool(reach0) and any(gap('C1.2', R0, s) >= REACH for s in R0.resv.items[reach0[0]]), reach0)

    R1, _ = array(pcb, {'C1.2', 'C2.2'})
    held = [it for it in reach0 if it in R1.resv.items and R1.resv.items[it]
            and all(gap('C1.2', R1, s) < REACH and R1.site_nets.get(s) == ids['GND'] for s in R1.resv.items[it])]
    check('2. named, a ball group of its net that reaches it is held to the places that serve them both',
          len(held) == 1, [(it, R1.resv.items.get(it)) for it in reach0])
    check('2. ...and the pad has no item of its own beside that group\'s',
          (ids['GND'], ('pad', 'C1', '2')) not in R1.resv.items)
    own = R1.resv.items.get((ids['AUX'], ('pad', 'C2', '2')))
    check('3. a named pad no ball group reaches keeps an item of its own, on its own places',
          bool(own) and all(gap('C2.2', R1, s) < REACH and R1.site_nets.get(s) == ids['AUX'] for s in own), own)
    check('4. the bare array gives a site to every item it gave one before',
          len(R1.unserved0) <= len(R0.unserved0) and (ids['AUX'], ('pad', 'C2', '2')) not in R1.unserved0,
          (len(R0.unserved0), len(R1.unserved0)))
    R2, _ = array(pcb, {'C2.2'})
    check('5. only the pads named: the other capacitor\'s pad, unnamed, changes no ball group and keeps nothing',
          all(R2.resv.items.get(it) == R0.resv.items[it] for it in R0.resv.items)
          and [it for it in R2.resv.items if is_pad(it)] == [(ids['AUX'], ('pad', 'C2', '2'))],
          [it for it in R2.resv.items if is_pad(it)])

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
