#!/usr/bin/env python3
"""A place kept for a walled pad's own via holds for the tracks between two parts too (awx/lattice_ends.py places_kept, awx/pad_agents.py _Copper).

  python3 tests/test_622_place_kept_off_arrays.py

A field that walls in a pad is laid again with a place kept for a via of the pad's own. Beneath an array of the group its lattice keeps the place. A pad of a part that is none of the group's had it
in name only: a net joined between two parts ran straight beneath a row of a memory's pads, two tracks on the pads' own layer either side of the row, and was laid the same again.

U1 an array of the group, U2 another part with a row of three pads, C1 a pad beneath U1 on the back; four layers:
1. of the pads named, those off the array get a via in their middle, of their own net, as wide as the pad and no wider than the run's; the one beneath the array none, nor one not named;
2. a track beneath the row on an inner layer is clear with no place kept, and not with the row's: on that layer it goes a bar beside it;
3. a pad's own net still comes to it, and the board handed in is as it was."""
import contextlib
import copy
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d in ('awx', 'py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(ROOT, d))
os.environ.pop('AWX_RULES', None)
import lattice_ends as LE  # noqa: E402
import pad_agents as PA  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD = []


def check(what, ok, got=None):
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def part(ref, x, y, pads, side='F'):
    its = '\n'.join(f'    (pad "{n}" smd rect (at {a} {b}) (size 0.4 0.4) (layers "{side}.Cu" "{side}.Mask") (net {i} "{nm}"))' for n, a, b, i, nm in pads)
    return f'  (footprint "t:{ref}" (layer "{side}.Cu") (at {x} {y}) (property "Reference" "{ref}" (at 0 -3) (layer "{side}.SilkS"))\n{its}\n  )\n'


NETS = ['', 'A', 'B', 'C', 'OVER']
TEXT = '''(kicad_pcb (version 20240108) (generator "test") (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
''' + '\n'.join(f'  (net {i} "{n}")' for i, n in enumerate(NETS)) + '\n' \
    + part('U1', 10, 10, [('1', 0, 0, 1, 'A'), ('2', 3, 0, 2, 'B'), ('3', 0, 3, 3, 'C'), ('4', 3, 3, 4, 'OVER')]) \
    + part('U2', 20, 10, [('1', 0, 0, 1, 'A'), ('2', 0.8, 0, 2, 'B'), ('3', 1.6, 0, 3, 'C')]) \
    + part('C1', 11.5, 11.5, [('1', 0, 0, 2, 'B')], 'B') \
    + '  (gr_rect (start 0 0) (end 40 25) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))\n)\n'
with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w') as f:
        f.write(TEXT)
    with contextlib.redirect_stdout(io.StringIO()):
        bare = parse_kicad_pcb(path)
rules = {'fan_track': 0.1, 'clearance': 0.1, 'via_size': 0.45}
got = LE.places_kept(bare, {'U2.1', 'U2.2', 'C1.1'}, {'U1'}, rules['via_size'])
check('1. a via in the middle of each pad named off the array, of its own net, as wide as the pad',
      sorted((round(v.x, 3), round(v.y, 3), v.size, v.net_id) for v in got) == [(20.0, 10.0, 0.4, 1), (20.8, 10.0, 0.4, 2)], got)
check('1. ...no wider than the run\'s', {v.size for v in LE.places_kept(bare, {'U2.1'}, {'U1'}, 0.3)} == {0.3})
check('1. nothing named: none', LE.places_kept(bare, (), {'U1'}, 0.45) == [])
pcb = copy.copy(bare)
pcb.places = LE.places_kept(bare, {'U2.1', 'U2.2', 'U2.3'}, {'U1'}, rules['via_size'])
box = (8, 8, 30, 15)
free, held = PA._Copper(bare, rules, box), PA._Copper(pcb, rules, box)
line = lambda c, y, net=4, L='In1.Cu': (c.clear((18, y), (24, y), net, L), bool(c.seen((18, y), [(24, y)], net, L)[0]))       # noqa: E731
check('2. beneath the row: clear with no place kept', line(free, 10) == (True, True), line(free, 10))
check('2. ...not with the row\'s kept', line(held, 10) == (False, False), line(held, 10))
check('2. ...clear a bar beside it', line(held, 10.36) == (True, True), line(held, 10.36))
check('3. the pad\'s own net comes to it', held.clear((18, 10), (20, 10), 1, 'In1.Cu'))
check('3. the board handed in is as it was', not hasattr(bare, 'places') and not bare.vias)
print('PASS' if not BAD else f'{len(BAD)} FAILURE(S)')
sys.exit(1 if BAD else 0)
