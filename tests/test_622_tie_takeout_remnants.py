#!/usr/bin/env python3
"""The bus step's tie take-out: what it leaves joined to nothing, and the count of the pads its ties still join
(awx/field_ties.py, route_bus._tie_gate, route_bus._supply_ties).

  python3 tests/test_622_tie_takeout_remnants.py

After the supply ties are laid, a tie that walls a pad in or stands on a way the route step needs is taken out by the
span between pads (field_ties.pieces_of); what that leaves of the copper it met is then measured
(field_ties.left_joining_nothing), and the pads still tied are counted on the board as it ends
(field_ties.tied_by_copper).

1. left_joining_nothing: a stub to a test point -- a run from the lane, a run on, a via it ends 0.18 mm off, a run to
   the pad -- whose run from the lane was taken out leaves the rest standing on the pad joined to nothing: all of it is
   named. A tie of a capacitor to its plane -- a run to a via in the plane, a run on beyond the via -- whose run
   beyond was taken out still joins the capacitor to its net: nothing is named. A piece the take-out did not touch is
   never named. The board is read as the pass that laid the ties read it: without an outer pour (the supply ties) a
   remnant joining a pad that pour also joins still matters; with every pour read (the cut ties' pass) it does not.
2. tied_by_copper: a pad is tied where the copper joins it to a pad of its net that is none of the pads being tied
   (check_connected's test, as the grade reads a net) -- not where copper of its net merely touches it (joined): a
   stub that stops short is no tie, a via whose barrel overlaps the pad off its centre is one, two pads joined only to
   each other are not, and a pad an OUTER pour alone joins is not (the pass reads the board without the outer pour of
   a net poured on an inner layer too).
"""
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import field_ties as ft  # noqa: E402
from synth import board_text, footprint_text  # noqa: E402

fails = []


def check(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


# TP1's pad at (10.5, 10) and U1's at (20.5, 10), both on N1; R1's two pads at (30.5, 10) and (31.5, 10) on N2;
# C1's at (40.5, 10) and U2's at (50.5, 10) on N3, poured on F.Cu and on In1.Cu
LAYERS = ('\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(4 "In1.Cu" signal)\n\t\t(2 "B.Cu" signal)\n'
          '\t\t(25 "Edge.Cuts" user)\n\t)\n')
FPS = (footprint_text('TP1', 10, 10, pad_net=1) + footprint_text('U1', 20, 10, pad_net=1)
       + footprint_text('R1', 30, 10, pads=2, pad_net=2) + footprint_text('C1', 40, 10, pad_net=3)
       + footprint_text('U2', 50, 10, pad_net=3))
_n = [0]


def T(x1, y1, x2, y2, net, layer='F.Cu'):
    return {'start': (x1, y1), 'end': (x2, y2), 'width': 0.2, 'layer': layer, 'net_id': net}


def V(x, y, net):
    return {'x': x, 'y': y, 'size': 0.45, 'drill': 0.2, 'layers': ['F.Cu', 'B.Cu'], 'net_id': net}


def text_of(items):
    out = []
    for o in items:
        _n[0] += 1
        if 'start' in o:
            out.append(f'\t(segment\n\t\t(start {o["start"][0]} {o["start"][1]})\n\t\t(end {o["end"][0]} {o["end"][1]})\n'
                       f'\t\t(width {o["width"]})\n\t\t(layer "{o["layer"]}")\n\t\t(net {o["net_id"]})\n'
                       f'\t\t(uuid "i{_n[0]}")\n\t)\n')
        else:
            out.append(f'\t(via\n\t\t(at {o["x"]} {o["y"]})\n\t\t(size {o["size"]})\n\t\t(drill {o["drill"]})\n'
                       f'\t\t(layers "F.Cu" "B.Cu")\n\t\t(net {o["net_id"]})\n\t\t(uuid "i{_n[0]}")\n\t)\n')
    return ''.join(out)


def zone(net, layer, x0, y0, x1, y1):
    return (f'\t(zone\n\t\t(net {net})\n\t\t(net_name "N{net}")\n\t\t(layer "{layer}")\n\t\t(uuid "z{net}{layer}")\n'
            f'\t\t(connect_pads yes (clearance 0.2))\n\t\t(min_thickness 0.2)\n'
            f'\t\t(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))\n'
            f'\t\t(polygon\n\t\t\t(pts\n\t\t\t\t(xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1})\n'
            f'\t\t\t)\n\t\t)\n\t)\n')


def board(copper, td, name):
    text = board_text(FPS + copper, nets=(0, 1, 2, 3)).replace('\t(generator "synth")\n',
                                                                 '\t(generator "synth")\n' + LAYERS, 1)
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    return path


def pad(pcb, ref, num='1'):
    return next(p for p in pcb.footprints[ref].pads if p.pad_number == num)


td = tempfile.mkdtemp(prefix='tie_remnants.')
try:
    # ---- 1. left_joining_nothing
    # the lane: U1's pad to (16, 12) on F.Cu, the board's own copper. The stub the ties laid: a run from the lane's
    # end to (13, 12), a run on to (11.0, 11.0), a via at (10.9, 10.85) the run ends 0.18 mm off, a run to TP1's pad
    lane = [T(20.5, 10, 20.5, 12, 1), T(20.5, 12, 16, 12, 1)]
    a, b = T(16, 12, 13, 12, 1), T(13, 12, 11.0, 11.0, 1)
    via, c = V(10.9, 10.85, 1), T(10.9, 10.85, 10.5, 10, 1)
    other = T(30.5, 10, 31.5, 10, 2)                     # another net's tie, untouched
    tracks, vs = [a, b, c, other], [via]
    p = board(text_of(lane + [b, c, other, via]), td, 'stub')     # the board after the run from the lane went
    got = ft.left_joining_nothing(p, tracks, vs, {id(a)}, [])
    check(sorted(map(id, got)) == sorted(map(id, [b, via, c])),
          f'1. a stub whose run from the lane was taken out: the rest on the test point is joined to nothing and named, '
          f'run, via and run -- {len(got)} item(s)')
    check(not any(o is other for o in got), '1. ...a piece the take-out did not touch is never named')
    # the board as the stub was laid: nothing taken out, nothing named
    p = board(text_of(lane + [a, b, c, other, via]), td, 'whole')
    check(ft.left_joining_nothing(p, tracks, vs, set(), []) == [], '1. with nothing taken out nothing is named')
    # C1's tie to its plane: a run from its pad to a via in the In1.Cu pour, and a run on beyond the via; U2's pad has a
    # via of its own in the same pour (the plane joins the two)
    t1, v1, beyond = T(40.5, 10, 41.5, 11, 3), V(41.5, 11, 3), T(41.5, 11, 44, 11, 3)
    anchor = V(50.5, 10, 3)
    p = board(text_of([t1, v1, anchor]) + zone(3, 'In1.Cu', 35, 5, 55, 15), td, 'plane')
    got = ft.left_joining_nothing(p, [t1, beyond], [v1], {id(beyond)}, [])
    check(got == [], f'1. a tie whose run beyond its via was taken out still joins the capacitor to its plane: nothing '
                     f'named -- {len(got)} item(s)')
    # the same remnant, C1 also in an F.Cu pour of its net: read without that outer pour (the supply ties' pass) the
    # remnant is what joins C1 to its net; read with every pour (the cut ties' pass) the pour joins C1 already
    p = board(text_of([t1, v1, anchor]) + zone(3, 'In1.Cu', 35, 5, 55, 15) + zone(3, 'F.Cu', 35, 5, 55, 15), td,
              'outer')
    check(ft.left_joining_nothing(p, [t1, beyond], [v1], {id(beyond)}, []) == [],
          '1. read without the outer pour, a remnant joining the pad to its plane stands')
    check(sorted(map(id, ft.left_joining_nothing(p, [t1, beyond], [v1], {id(beyond)}, None))) == sorted(map(id, [t1, v1])),
          '1. ...read with every pour, the pour joins the pad already and the remnant is named')

    # ---- 2. tied_by_copper
    cases = [
        ('a track from the other pad of its net to it', text_of([T(20.5, 10, 10.5, 10, 1)]), 'TP1', True, True),
        ('a stub from it that stops short, joined to nothing else', text_of([T(10.5, 10, 14, 10, 1)]), 'TP1', False,
         True),
        ('a via whose barrel overlaps it off its centre, joined to the other pad',
         text_of([V(10.5, 10.6, 1), T(10.5, 10.6, 20.5, 10.6, 1), T(20.5, 10.6, 20.5, 10, 1)]), 'TP1', True, False),
    ]
    for k, (what, copper, ref, want, was) in enumerate(cases):
        b_ = board(copper, td, f'tied{k}')
        pcb = ft._load(b_)
        p_ = pad(pcb, ref)
        got = ft.tied_by_copper(b_, [p_])
        check(((ref, '1') in got) == want and ft.joined(pcb, p_) == was,
              f'2. {what}: tied {want} (joined() reads {was}) -- got {sorted(got)}')
    b_ = board(text_of([T(30.5, 10, 31.5, 10, 2)]), td, 'pair')
    pcb = ft._load(b_)
    got = ft.tied_by_copper(b_, [pad(pcb, 'R1', '1'), pad(pcb, 'R1', '2')])
    check(got == set(), f'2. two pads of the set joined only to each other are not tied -- got {sorted(got)}')
    b_ = board(zone(3, 'F.Cu', 35, 5, 55, 15) + zone(3, 'In1.Cu', 35, 5, 55, 15), td, 'pour')
    pcb = ft._load(b_)
    got = ft.tied_by_copper(b_, [pad(pcb, 'C1')])
    check(got == set(), f'2. a pad an outer pour alone joins is not tied -- got {sorted(got)}')
    b_ = board(zone(3, 'F.Cu', 35, 5, 55, 15) + zone(3, 'In1.Cu', 35, 5, 55, 15) + text_of([V(40.5, 10, 3),
                                                                                            V(50.5, 10, 3)]),
               td, 'pour_vias')
    pcb = ft._load(b_)
    got = ft.tied_by_copper(b_, [pad(pcb, 'C1')])
    check(got == {('C1', '1')}, f'2. ...and is tied by a via in it to the inner pour, which joins the other pad\'s '
                                f'via -- got {sorted(got)}')
finally:
    shutil.rmtree(td, ignore_errors=True)

if fails:
    print(f'\n{len(fails)} FAILED')
    sys.exit(1)
print('\nall passed')
