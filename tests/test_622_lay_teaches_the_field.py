#!/usr/bin/env python3
"""A ball let out flat that the lanes shut in has a via of its own in the next field (awx/route_bus.py let_out_flat, _lay_taught; awx/one_sides.py via_of_own).

  python3 tests/test_622_lay_teaches_the_field.py

The field lets a supply ball out on its own layer, to its part's rim, and sees it free: the lanes are not laid yet. They went on past two such balls on either side, four more beneath them; no remedy
of the lay found a way, no rung was left, and both nets shipped open. What the lay finds goes back to the field, once.

1. let_out_flat names, of the pads the group's grade has walled in, the ball of a group's part whose stub comes to no via; not one with a via on its stub, not a poured net's, not another part's
   pad, not one the board has not; where there is one, with it those that hang by a spot: let out flat too, room for the finest via alone;
2. the group is laid again with those balls named to the field (OWN_VIA) and nothing else: the better grade stands, the first where the second is no better; never a third time;
3. a lay that walls nothing in, or nothing let out flat, is laid once, and one with nothing but a pocket's lesson as before;
4. the field's search lets none of the named balls out on its own layer, not one that hangs together with others of its net either, and a way it had so before is not kept
   (the round they are given in: test_622_lattice_round_choice, 6)."""
import contextlib
import io
import json
import os
import sys
import tempfile
import types

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d in ('awx', 'py_router', 'rust_router'):
    sys.path.insert(0, os.path.join(ROOT, d))
for k in ('AWX_RULES', 'OWN_VIA', 'TIES_FIRST'):
    os.environ.pop(k, None)
import awx_settings  # noqa: E402
import one_sides as SI  # noqa: E402
import route_bus as rb  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD = []


def check(what, ok, got=None):
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


NETS = ['', 'FLAT', 'VIA', 'POUR', 'CAP']
pads = '\n'.join(f'    (pad "{i}" smd circle (at 0 {i}) (size 0.4 0.4) (layers "F.Cu" "F.Mask") (net {i} "{NETS[i]}"))' for i in (1, 2, 3))
TEXT = '''(kicad_pcb (version 20240108) (generator "test") (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
''' + '\n'.join(f'  (net {i} "{n}")' for i, n in enumerate(NETS)) + f'''
  (footprint "t:A" (layer "F.Cu") (at 10 10) (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{pads}
  )
  (footprint "t:C" (layer "F.Cu") (at 25 12) (property "Reference" "C1" (at 0 -2) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net 4 "CAP"))
    (pad "2" smd rect (at 0 2) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net 1 "FLAT"))
    (pad "3" smd rect (at 0 4) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net 2 "VIA"))
  )
''' + ''.join(f'  (segment (start 10 {10 + i}) (end 12 {10 + i}) (width 0.1) (layer "F.Cu") (net {i}))\n' for i in (1, 2, 3)) + '''  (via (at 12 12) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net 2))
  (zone (net 3) (net_name "POUR") (layer "In2.Cu") (hatch edge 0.5) (connect_pads yes (clearance 0.1)) (min_thickness 0.1) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))
    (polygon (pts (xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19))))
  (gr_rect (start 0 0) (end 30 20) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
'''
td = tempfile.mkdtemp()
board = os.path.join(td, 'b.kicad_pcb')
with open(board, 'w') as f:
    f.write(TEXT)
EVERY = ['U1.1', 'U1.2', 'U1.3', 'C1.1', 'U1.99', 'U9.1']
flat = getattr(rb, 'let_out_flat', lambda *a: None)
check('1. of the walled pads the one let out flat with no via', flat(board, EVERY, {'U1'}) == ['U1.1'], flat(board, EVERY, {'U1'}))
check('1. nothing walled: nothing named, the board not read', flat('no such board', [], {'U1'}) == [], None)


def corridors(D=0.35):
    """two balls of U1, each let out flat into a corridor closed at both ends between two lanes D mm off its middle; beneath the first a lane on every other layer, beneath the second none"""
    seg = lambda a, b, L, n: f'  (segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width 0.1) (layer "{L}") (net {n}))\n'       # noqa: E731
    ring = lambda y: ''.join(seg(a, b, 'F.Cu', 4) for a, b in (((9, y - D), (16, y - D)), ((16, y - D), (16, y + D)), ((16, y + D), (9, y + D)), ((9, y + D), (9, y - D))))       # noqa: E731
    beneath = ''.join(seg((8, 10), (17, 10), L, 4) for L in ('In1.Cu', 'In2.Cu', 'B.Cu'))
    part = lambda ref, x: f'  (footprint "t:{ref}" (layer "F.Cu") (at {x} 10) (property "Reference" "{ref}" (at 0 -2) (layer "F.SilkS"))\n' + ''.join(        # noqa: E731
        f'    (pad "{n}" smd rect (at 0 {dy}) (size 0.2 0.2) (layers "F.Cu" "F.Mask") (net {n} "{nm}"))\n' for n, dy, nm in ((1, 0, 'A'), (2, 4, 'B'))) + '  )\n'
    return ('(kicad_pcb (version 20240108) (generator "test") (general (thickness 1.6))\n  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n'
            '  (setup (pad_to_mask_clearance 0))\n  (net 0 "") (net 1 "A") (net 2 "B") (net 4 "LANE")\n' + part('U1', 10) + part('R1', 30) + ring(10) + ring(14) + beneath
            + seg((10, 10), (11, 10), 'F.Cu', 1) + seg((10, 14), (11, 14), 'F.Cu', 2)
            + '  (gr_rect (start 0 0) (end 40 20) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))\n)\n')


spot = os.path.join(td, 'spot.kicad_pcb')
with open(spot, 'w') as f:
    f.write(corridors())
if hasattr(rb, 'let_out_flat'):
    alone, both = rb.let_out_flat(spot, ['U1.1'], {'U1'}), rb.let_out_flat(spot, ['U1.1'], {'U1'}, {'LANE'})
    check('1. ...and with it the one that hangs by a spot, room for the finest via and none for the standard one', alone == ['U1.1'] and both == ['U1.1', 'U1.2'], (alone, both))
    with contextlib.redirect_stdout(io.StringIO()):
        b_ = parse_kicad_pcb(spot)
    check('1. LIVENESS: at the finest it has a way', rb._caged_on(b_, {'U1': ['1', '2']}, {4}, rb._cage_rung(b_)) == ['U1.1'], rb._caged_on(b_, {'U1': ['1', '2']}, {4}, rb._cage_rung(b_)))
else:
    check('1. ...and with it the one that hangs by a spot', False)


def group(walled, ties=()):
    """a group's lay stood in for: the n-th lay hands on the board with walled[n] walled in"""
    seen = []

    def lay(tag):
        n, given = len(seen), {k: json.load(open(awx_settings.get(k))) if awx_settings.get(k) else None for k in ('OWN_VIA', 'TIES_FIRST')}
        seen.append((tag, given['OWN_VIA'], given['TIES_FIRST']))
        out = os.path.join(td, f'{tag}.kicad_pcb')
        with open(out, 'w') as f:
            f.write(TEXT)
        return out, out[:-len('.kicad_pcb')] + '.summary.json', 0, dict(grade=dict(open=[], drc=dict(n=0), walled=dict(walled=list(walled[n]))),
                                                                        pocket_ties=dict(first=list(ties) if n == 0 else [])), [], []
    return lay, seen


said = []
try:
    lay, seen = group([['U1.1', 'U1.2'], []])
    got = rb._lay_taught(lay, td, 'a', {}, said.append, ['U1'])
    check('2. laid again, once, with that ball named and nothing else', seen == [('a', None, None), ('a.again', ['U1.1'], None)] and awx_settings.get('OWN_VIA') is None, seen)
    check('2. ...the better grade stands, and the summary says so', os.path.basename(got[0]) == 'a.again.kicad_pcb' and got[3].get('own_via') == dict(pads=['U1.1'], first=[0, 0, 2], again=[0, 0, 0], kept=True)
          and json.load(open(got[1]))['own_via']['kept'] is True, got[3])
    check('2. ...the console names the ball', any('U1.1' in ln and 'laid again' in ln for ln in said), said)
    lay, seen = group([['U1.1'], ['U1.1']])
    got = rb._lay_taught(lay, td, 'b', {}, said.append, ['U1'])
    check('2. no better: the first stands, nothing laid a third time', os.path.basename(got[0]) == 'b.kicad_pcb' and got[3]['own_via']['kept'] is False and len(seen) == 2, seen)
    for tag, walled in (('c', []), ('d', ['U1.2', 'C1.1'])):
        lay, seen = group([walled])
        got = rb._lay_taught(lay, td, tag, {}, said.append, ['U1'])
        check(f'3. walled in: {walled or "none"}: laid once', len(seen) == 1 and 'own_via' not in got[3], seen)
    lay, seen = group([['C1.1'], []], ties=['C1.1'])
    got = rb._lay_taught(lay, td, 'e', {}, said.append, ['U1'])
    check('3. a pocket\'s lesson alone, as before', seen == [('e', None, None), ('e.again', None, ['C1.1'])] and 'own_via' not in got[3] and got[3]['ties_first']['kept'] is True, seen)
except TypeError as err:
    check(f'2. the group is laid again with what its lay found of its own balls ({err})', False)
with contextlib.redirect_stdout(io.StringIO()):
    pcb = parse_kicad_pcb(board)


class Side(types.SimpleNamespace):
    __hash__ = object.__hash__


def tied(named):
    """{ball of U1: whether it may go out on its own layer} of a net no pour joins, two balls of it on U1, as the search ties them (one_sides.tie_net)"""
    ball = {'1': (0, 0), '2': (0, 2)}
    R = types.SimpleNamespace(ref='U1', pads=pcb.footprints['U1'].pads, ball={**ball, '3': (0, 4)}, far_keep=frozenset(named))
    side = Side(R=R, name='U1', joins=False, nl=2, edge=np.array([0, 1]), xy=lambda c: (10.0, 11.0 + c), pitch=0.8,
                                 agents=[types.SimpleNamespace(net=1, key=('U1', b), tie=None, flat=False) for b in ball.values()])
    x = types.SimpleNamespace(pcb=pcb, rims={'U1': np.zeros((2, 2))})
    SI.tie_net(x, {'U1': side}, 1, [])
    return {n: a.flat for n, a in zip(ball, side.agents)}


check('4. the balls of a net tied together go out on their own layer', tied(()) == {'1': True, '2': True}, tied(()))
check('4. ...the one the lanes shut in no more, a pad of another part named beside it no matter', tied({'U1.1', 'C1.2'}) == {'1': False, '2': True}, tied({'U1.1', 'C1.2'}))
print('PASS' if not BAD else f'{len(BAD)} FAILURE(S)')
sys.exit(1 if BAD else 0)
