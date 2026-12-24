#!/usr/bin/env python3
"""A walled ball's remedy only where its way out asks a lane to move (awx/route_bus.py: lanes_to_move; its three
remedies, awx/kept_ways.py: find, awx/route_lanes.py: lift_walls, and the router step's ways_for).

  python3 tests/test_622_remedy_asks_a_lane.py

The grade asks a ball over the whole way to its net (the far question) on the route step's own grid, and the
remedies ask with it which balls the lanes wall in. But a remedy answers with the ball's way out between the lanes
in its view (route_bus.ball_channel): the lanes a track along it is short of room to are moved off it (kept_ways'
way kept on the plan's bench, lift_walls' lanes lifted and routed again). A way that asks no lane to move is room
the lanes already leave: kept, it adds none, and a lane lifted and routed again round the ball's via site leaves
the wall where it stood. Asked so of every wall, nine of a memory bus's balls had such ways kept, the plan's loop
ran again on them and the lay routed each walling lane again round six via sites -- 135 s, the same seven balls
walled, and every lane of the bus moved by the plan those ways changed. So such a ball is named, and no plan is made
again for it. But the grade is right about it: past its view's edge the way comes to nothing. Once the others have
their remedy the lay asks for it once more, by its whole way to its net: left walled it cost a whole lay of the group
at a finer fab's sizes.

On a synthetic two-layer board -- U1's ball 1 (net NA) and ball 2 (net NB), each in a corridor a fixed net's copper
(W0) walls on both layers, each ball's net's other pad 15 mm along its corridor on a part of its own:
  * lane L0 runs across ball 1's corridor 1 mm off it, short of a track's room at one end, and the corridor is closed
    behind the ball: ball 1's way out goes through that gap, SHORT OF ROOM TO L0 -- the lane's wall, which moving
    it answers;
  * lane L1 runs across ball 2's corridor 1 mm off it, and the corridor runs on behind the ball past its view's
    edge: ball 2 is walled from its net (the far question), and its way out, to its view's edge behind it, asks NO
    lane to move.
1. (the fixture) both balls walled in (the grade's question); ball 1's way names L0, ball 2's way names no lane;
   lanes_to_move: none for no way, and only lanes a remedy can lay again.
2. kept_ways.find, the plan's lanes L0 and L1 on the bench: ball 1's way kept, naming L0; ball 2 none, said so.
3. lift_walls: L0 routed again in its band (a stand-in route_lane), ball 1 reached, the remedy kept; ball 2 named, L1
   not asked beside it; then ball 2 asked again past its view's edge, L1 routed again, ball 2 reached.
4. the router step's ways_for (a closure of the step, read in its source): a way that asks no route to move is not
   kept for the round, and the round's log names the ball.
"""
import contextlib
import inspect
import io
import os
import shutil
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)
try:
    import scipy  # noqa: F401
except ImportError:
    print('SKIP: scipy is not installed (the cage test labels its raster with it)')
    sys.exit(77)

import rules as _rules  # noqa: E402
_rules.install_defaults()
import route_bus as rb  # noqa: E402
import route_lanes as rl  # noqa: E402
import kept_ways as kw  # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


HEAD = ('(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n'
        '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
        '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (37 "F.SilkS" user) (39 "F.Mask" user) '
        '(38 "B.Mask" user) (44 "Edge.Cuts" user))\n  (setup (pad_to_mask_clearance 0))')
EDGE = ('  (gr_rect (start 0 0) (end 50 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) '
        '(fill none) (uuid "edge"))')
NETS = ['', 'L0', 'W0', 'NA', 'NB', 'L1']
LAYERS = ('F.Cu', 'B.Cu')
GAP_AT = 8.45           # L0's end across ball 1's corridor: its copper 0.25 mm off the wall's, short of a track's room
L0_X, L1_X = 11.0, 11.0


def footprint(ref, x, y, pads):
    return (f'  (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 -3 0) (layer "F.SilkS") (uuid "{ref}-ref")\n'
            f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + '\n'.join(pads) + '\n  )')


def pad(num, x, y, net):
    return (f'    (pad "{num}" smd rect (at {x} {y}) (size 0.5 0.5) (layers "F.Cu" "F.Mask") '
            f'(net {net} "{NETS[net]}") (uuid "p-{num}-{x}-{y}"))')


def seg(x1, y1, x2, y2, net, layer, uid):
    return (f'  (segment (start {x1} {y1}) (end {x2} {y2}) (width 0.2) (layer "{layer}") (net {net}) '
            f'(uuid "{uid}"))')


def walls():
    """W0 on both layers: ball 1's corridor y 8-12 closed at x 9 behind the ball (its way out is ahead of it), ball
    2's corridor y 12-16 open behind the ball to x 5, past its view's edge; both closed at x 30"""
    out = []
    for L in LAYERS:
        for y in (8, 12, 16):
            out.append(seg(5, y, 30, y, 2, L, f'w-{L}-{y}'))
        out += [seg(9, 8, 9, 12, 2, L, f'w-{L}-x9'), seg(5, 12, 5, 16, 2, L, f'w-{L}-x5'),
                seg(30, 8, 30, 16, 2, L, f'w-{L}-x30')]
    return out


def l0(y_end=GAP_AT):
    return [seg(L0_X, y_end, L0_X, 12, 1, L, f'l0-{L}') for L in LAYERS]


def l1():
    return [seg(L1_X, 12, L1_X, 16, 5, L, f'l1-{L}') for L in LAYERS]


def board(lanes):
    items = [footprint('U1', 10, 12, [pad('1', 0, -2, 3), pad('2', 0, 2, 4)]),
             footprint('R1', 25, 10, [pad('1', 0, 0, 3)]),
             footprint('R2', 25, 14, [pad('1', 0, 0, 4)])] + walls() + lanes
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(NETS)] + items + [EDGE]
    return HEAD + '\n' + '\n'.join(body) + '\n)\n'


def load(text, tmp, name):
    p = os.path.join(tmp, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        return p, parse_kicad_pcb(p)


def walled(pcb, key):
    r, n = key.split('.', 1)
    return bool(rb._caged_on(pcb, {r: [n]}, {1, 2, 5}, rb._cage_rung(pcb),
                             reach=rb._cage_reach(pcb, ['L0', 'L1', 'W0'])))


def channel(pcb, key):
    r, n = key.split('.', 1)
    p = next(q for q in pcb.footprints[r].pads if q.pad_number == n)
    soft = {id(o): pcb.nets[o.net_id].name for o in pcb.segments + pcb.vias if o.net_id in (1, 5)}
    with contextlib.redirect_stdout(io.StringIO()):
        return rb.ball_channel(pcb, p, {1, 2, 5}, rb._cage_rung(pcb), soft)


tmp = tempfile.mkdtemp()
try:
    path, pcb = load(board(l0() + l1()), tmp, 'laid.kicad_pcb')

    # 1. the fixture
    check('1. (the fixture) both balls walled in as laid (the grade\'s question)',
          walled(pcb, 'U1.1') and walled(pcb, 'U1.2'), (walled(pcb, 'U1.1'), walled(pcb, 'U1.2')))
    _p, wide = load(board(l0(10.0) + l1()), tmp, 'wide.kicad_pcb')
    check('1. (the fixture) L0 short of its end, ball 1 free: its wall is L0\'s', not walled(wide, 'U1.1'))
    _p, open2 = load(board(l0()), tmp, 'open2.kicad_pcb')
    check('1. (the fixture) without L1, ball 2 free: its wall is L1\'s', not walled(open2, 'U1.2'))
    c1, c2 = channel(pcb, 'U1.1'), channel(pcb, 'U1.2')
    check('1. ball 1\'s way out goes by L0\'s end, short of room to it: it asks L0 to move',
          c1 is not None and c1['lanes'] == ['L0'], c1 and c1['lanes'])
    check('1. ball 2\'s way out (to its view\'s edge, behind it) asks no lane to move',
          c2 is not None and c2['lanes'] == [], c2 and c2['lanes'])
    check('1. lanes_to_move: the lanes the way names', rb.lanes_to_move(c1) == ['L0'] and rb.lanes_to_move(c2) == [])
    check('1. lanes_to_move: none where there is no way', rb.lanes_to_move(None) == [])
    check('1. lanes_to_move: only lanes a remedy can lay again', rb.lanes_to_move(c1, {'L9': 1}) == []
          and rb.lanes_to_move(c1, {'L0': 1}) == ['L0'])

    # 2. kept_ways.find: the plan's lanes on the bench
    bench, _b = load(board([]), tmp, 'bench.kicad_pcb')
    plan = {'lanes': {'L0': {'pieces': [[L0_X, GAP_AT, L0_X, 12, L] for L in LAYERS]},
                      'L1': {'pieces': [[L1_X, 12, L1_X, 16, L] for L in LAYERS]}}}
    with contextlib.redirect_stdout(io.StringIO()):
        ways, none = kw.find(bench, plan, ['L0', 'L1', 'W0'], 'U1')
    got = {w['ball']: w['lanes'] for w in ways}
    check('2. kept_ways: ball 1\'s way kept, naming L0', got.get('U1.1') == ['L0'], got)
    check('2. kept_ways: no way kept for ball 2', 'U1.2' not in got, got)
    why = dict(none).get('U1.2') or ''
    check('2. kept_ways: ball 2 said walled with a way that asks no lane to move', 'asks no lane' in why, none)

    # 3. lift_walls: L0 routed again (in its band, its end off the gap), L1 asked last
    calls = []

    class Lanes:
        """route_lane's stand-in: L0 in its band laid again 1.55 mm shorter, as braid's route_lane lays it; L1 laid
        again half across ball 2's corridor -- were it asked, ball 2 would be reached"""
        def __init__(self, nm):
            self.members = [nm]

        def virtual_of(self, later):
            return []

        def virtual_vias_of(self, later):
            return []

        def route_lane(self, nm, virt, virt_vias=None, free=False, slack=0.0, layers=None):
            calls.append((nm, free, slack))
            if nm == 'L0':
                segs = [Segment(start_x=L0_X, start_y=10.0, end_x=L0_X, end_y=12.0, width=0.2, layer=L, net_id=1)
                        for L in LAYERS]
            else:
                segs = [Segment(start_x=L1_X, start_y=12.0, end_x=L1_X, end_y=14.0, width=0.2, layer=L, net_id=5)
                        for L in LAYERS]
            ctx.pcb.segments.extend(segs)
            return segs, []
    ctx = types.SimpleNamespace(pcb=pcb, src_ref={'L0': 'U1', 'L1': 'U1'})
    lane0 = [s for s in pcb.segments if s.net_id == 1]
    lane1 = [s for s in pcb.segments if s.net_id == 5]
    laid = {'L0': (Lanes('L0'), list(lane0), []), 'L1': (Lanes('L1'), list(lane1), [])}
    base_s = [s for s in pcb.segments if s.net_id not in (1, 5)]
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        rl.lift_walls(ctx, laid, {'L0', 'L1'}, path, ['L0', 'L1', 'W0'], 'U1', base_s, list(pcb.vias))
    said = out.getvalue()
    check('3. L0 routed again (the remedy let through for a way that asks it to move)',
          any(nm == 'L0' for nm, _f, _s in calls), calls)
    check('3. ...ball 1 reached, the remedy kept', not walled(ctx.pcb, 'U1.1')
          and 'U1.1 WALLED IN by L0: lifted and routed again' in said, said[-500:])
    check('3. L1 routed again after every other, once', [nm for nm, _f, _s in calls].count('L1') == 1 and calls[-1][0] == 'L1', calls)
    first, again = said.find('U1.2 WALLED IN by L1: its way out between the lanes asks none of them to move'), said.find('U1.2 WALLED IN past its view\'s edge')
    check('3. ...ball 2 named and left as laid beside the others, then asked past its view\'s edge', 0 <= first < again, said[-700:])
    check('3. ...reached, its remedy kept', not walled(ctx.pcb, 'U1.2') and 'U1.2 WALLED IN by L1: lifted and routed again' in said[again:]
          and not {id(s) for s in laid['L1'][1]} & {id(s) for s in lane1}, said[-700:])
finally:
    shutil.rmtree(tmp, ignore_errors=True)

# 4. the router step's ways_for
src = inspect.getsource(rb)
body = src[src.index('    def ways_for('):src.index('    def boxed_ways(')]
check('4. ways_for: a way that asks no route to move is not kept for the round',
      'if not lanes_to_move(ch):\n                idle.append(k_)\n                continue' in body
      and body.index('lanes_to_move(ch)') < body.index('found.append('))
check('4. ...and the round names the ball, handed on',
      "asks no route to move -- handed on' if idle_w" in src and 'got_w, none_w, idle_w, grid_w = ways_for(' in src)

print(f'{N[0] - len(BAD)}/{N[0]} passed' + (f' -- FAILED: {len(BAD)}' if BAD else ''))
sys.exit(1 if BAD else 0)
