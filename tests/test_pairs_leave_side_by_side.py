#!/usr/bin/env python3
"""The differential pairs of a ball array leave it side by side, by the cheapest way for the two of them.

The fan-out led P and N out one by one unless the call named the pairs, and then
kept every pair with an inner ball off the balls' own layer. So the two of most
pairs left on different layers, or apart, and the pair step found no two ends to go
on from. Now the pairs are found by the names of their nets and laid before all
other balls (bga_fanout.pair_ways): vias, length on to the far end, order of P and N,
other pairs to cross.

On 8 x 8 arrays built here, 0.8 mm pitch, 0.35 mm balls (but for 6), tracks and clearances 0.1:

1. The pairs are found by name; `[]` is no pair; a pair with a ball this call does
   not fan out, or that goes nowhere, is none, nor is a + of four balls and a - of one.
2. A pair two rows deep whose far pads stand on the balls' layer leaves there, no via,
   each track in the gap on its side of the row; past the array the two run at the
   pair's gap, in the order of their far pads, whichever that is.
3. Far pads on the back: it leaves there, a via in each ball.
4. Two pairs whose ways have to cross do not leave on one layer; two that need not do.
   Nor does a pair right behind another: its two tracks would close in front of it.
5. A ball of the outer ring between a pair's two tracks leaves on another layer.
6. Balls smaller than their vias, 0.5 mm apart: a pair's track leaves the vias to come
   their room, that of a plane's ball in the outer ring too.
7. `no_inner_top_layer` keeps an inner pair off the balls' layer.
8. Twelve pairs among 64 balls, each method: every ball out, no two nets nearer than
   the clearance, every pair side by side on one layer.
9. Without a net filter a net of six balls and more is left to its plane by the
   under-pad method, whether there are pairs or not.
10. Dog-bone, where a via stands in the gap between balls: two tracks do not shut in
   more balls than there are gaps between them.
11. The board's own rules: the two run as far apart as they are graded at, by the
   clearance of the run or their class or, below it, their class's own pair gap; a
   diff_pair_gap rule sets it on its layer. An outer ball whose net a rule allows no
   via is not shut in between them.
12. A pair one of whose two gaps another holds, which would find the next one held by a
   third: these two move over, all three are laid.
13. The command line: with nothing said the pairs are laid, with a bare `--diff-pairs`
   none is.
14. The middle between the ends of a pair stands on the router's grid, on every side and
   at every pitch, where the pair step sets out without a jog of 45 degrees; also where
   both lines have to shift one way to get there they stay at their gap.

    python3 tests/test_pairs_leave_side_by_side.py
"""
import contextlib
import io
import json
import math
import os
import shutil
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

from bga_fanout import generate_bga_fanout                               # noqa: E402
from bga_fanout.diff_pair import own_pairs                               # noqa: E402
from bga_fanout.pair_ways import SIDES, Room                             # noqa: E402
from geometry_utils import segment_to_segment_distance as piece_gap      # noqa: E402
from kicad_parser import BoardInfo, Footprint                            # noqa: E402
from run_utils import check as run_check                                 # noqa: E402
from synth import make_net, make_pad, make_pcb                           # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH, AT = 8, 0.8, (20.0, 20.0)
SIZE = dict(track_width=0.1, clearance=0.1, diff_pair_gap=0.12, via_size=0.35, via_drill=0.2)
failures = []


def ok(name, cond, detail=''):
    print(f"  {'PASS' if cond else 'FAIL'}: {name}" + (f' -- {str(detail)[:400]}' if not cond else ''))
    if not cond:
        failures.append(name)


def array(pairs, ball=0.35, ground=(), bare=(), pitch=PITCH):
    """The array; PAIRS: {name: ((column, row) of P's ball, of N's, where P's far pad stands, where N's does, their layer)}.
    The other balls go to pads below it, one net each; those of GROUND are one net, those BARE have none."""
    ends = {at: ('GND', None, 'F.Cu') for at in ground}
    for name, (p, n, at_p, at_n, layer) in pairs.items():
        ends[p], ends[n] = (name + '_P', at_p, layer), (name + '_N', at_n, layer)
    balls, far, nets = [], [], {}
    for j in range(N):
        for i in range(N):
            net = 0 if (i, j) in bare else 100 if (i, j) in ground else 1 + j * N + i
            label, at, layer = ends.get((i, j), (f'S{net}', (AT[0] - 8 + 0.35 * net, AT[1] + 25), 'F.Cu')) if net else ('', None, 'F.Cu')
            balls.append(make_pad(net, AT[0] + i * pitch, AT[1] + j * pitch, num=f'{chr(65 + j)}{i + 1}', net_name=label, size_x=ball,
                                  size_y=ball, shape='circle', local_x=i * pitch, local_y=j * pitch))
            nets.setdefault(net, make_net(net, label)).pads.append(balls[-1])
            if at:
                far.append(make_pad(net, *at, ref='J1', num=str(net), net_name=label, layers=(layer,), size_x=0.2, size_y=0.2,
                                    local_x=at[0] - AT[0], local_y=at[1] - AT[1]))
                nets[net].pads.append(far[-1])
    fps = {ref: Footprint(reference=ref, footprint_name='test:' + ref, x=AT[0], y=AT[1], rotation=0.0, layer='F.Cu', pads=pads)
           for ref, pads in (('U1', balls), ('J1', far))}
    info = BoardInfo(layers=dict(enumerate(LAYERS)), copper_layers=list(LAYERS), board_bounds=(0, 0, 70, 70))
    return make_pcb(nets=nets, footprints=fps, board_info=info, pads_by_net={k: v.pads for k, v in nets.items()})


class Fan:
    def __init__(self, pairs, ball=0.35, ground=(), bare=(), pitch=PITCH, rules=None, **kw):
        self.pcb = array(pairs, ball, ground, bare, pitch)
        if rules:                                       # (a folder, the board's own rules)
            self.pcb.source_path = os.path.join(rules[0], 'b.kicad_pcb')
            for kind, text in (('dru', '(version 1)\n' + rules[1] + '\n'), ('pro', json.dumps({'net_settings': {'classes': [
                    dict(name='Default', **(rules[2] if len(rules) > 2 else {}))]}}))):
                with open(os.path.join(rules[0], 'b.kicad_' + kind), 'w', encoding='utf-8') as fh:
                    fh.write(text)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.tracks, self.vias, _, self.failed = generate_bga_fanout(
                self.pcb.footprints['U1'], self.pcb, **dict(dict(layers=LAYERS, escape_method='channel', plane_drop='off', **SIZE), **kw))
        self.log = out.getvalue()
        self.name = {i: n.name for i, n in self.pcb.nets.items()}

    def on(self, net):
        return {t['layer'] for t in self.tracks if self.name[t['net_id']] == net}

    def n_vias(self, *nets):
        return sum(self.name[v['net_id']] in nets for v in self.vias)

    def end(self, net):
        """Where the net's way ends, farthest from its ball"""
        its = [q for t in self.tracks if self.name[t['net_id']] == net for q in (t['start'], t['end'])]
        ball = next(p for p in self.pcb.footprints['U1'].pads if p.net_name == net)
        return max(its, key=lambda q: math.dist(q, (ball.global_x, ball.global_y))) if its else None

    def apart(self, pair):
        """mm between the ends of a pair's two ways, None if they end on two layers"""
        a, b = self.end(pair + '_P'), self.end(pair + '_N')
        return round(math.dist(a, b), 3) if a and b and self.on(pair + '_P') == self.on(pair + '_N') and len(self.on(pair + '_P')) == 1 else None

    def close(self):
        """Tracks of two nets nearer than they may be"""
        pair = {i: n[:-2] if n[:1] == 'D' else n for i, n in self.name.items()}
        return [(self.name[t['net_id']], self.name[u['net_id']]) for i, t in enumerate(self.tracks) for u in self.tracks[:i]
                if t['layer'] == u['layer'] and t['net_id'] != u['net_id'] and piece_gap(*t['start'], *t['end'], *u['start'], *u['end'])
                < SIZE['track_width'] + (SIZE['diff_pair_gap'] if pair[t['net_id']] == pair[u['net_id']] else SIZE['clearance']) - 1e-4]


BESIDE = SIZE['track_width'] + SIZE['diff_pair_gap']
RIGHT = AT[0] + 7 * PITCH + 20


def deep(first='P', layer='F.Cu', row=3):
    """A pair two columns in from the right edge, its far pads to the right, FIRST the upper one"""
    y = AT[1] + row * PITCH
    up, down = (RIGHT, y - 0.25), (RIGHT, y + 0.25)
    return {'D': ((5, row), (4, row), *((up, down) if first == 'P' else (down, up)), layer)}


def test_names():
    print('1. the pairs, by name')
    ok('with nothing said they leave side by side', Fan(deep()).apart('D') == BESIDE, Fan(deep()).apart('D'))
    ok('`[]`: no pair is laid', 'laid first' not in Fan(deep(), diff_pair_patterns=[]).log)
    ok('a pair with a ball this call leaves out is none', 'laid first' not in Fan(deep(), net_filter=['*', '!D_N']).log)
    p, n, at_p, _at_n, layer = deep()['D']
    ok('nor is one that goes nowhere', 'laid first' not in Fan({'D': (p, n, at_p, None, layer)}).log)
    pcb, poles = array(deep()), {}
    for pad in pcb.footprints['U1'].pads[:3]:
        poles[pad.net_id], pad.net_id = pad.pad_number, next(i for i, m in pcb.nets.items() if m.name == 'D_P')
        pad.net_name = 'D_P'
    ok('nor one of whose lines has three balls more than the other', own_pairs(pcb.footprints['U1'], pcb) == [] and own_pairs(array(deep()).footprints['U1'], array(deep())) == ['D_P', 'D_N'],
       own_pairs(pcb.footprints['U1'], pcb))


def test_own_layer():
    print("2. on the balls' own layer")
    for first in 'PN':
        f = Fan(deep(first))
        ok(f'{first} above: on the front, no via', f.on('D_P') == f.on('D_N') == {'F.Cu'} and not f.n_vias('D_P', 'D_N'), (f.on('D_P'), f.on('D_N')))
        ok(f"{first} above: at the pair's gap past the array", f.apart('D') == BESIDE, f.apart('D'))
        a, b = f.end('D_P'), f.end('D_N')
        ok(f'{first} above: in the order of the far pads', a and b and (a[1] < b[1]) == (first == 'P'), (a, b))
        ok(f'{first} above: no net too near another, every ball out', not f.close() and not f.failed, (f.close()[:3], f.failed))


def test_back():
    print('3. far pads on the back')
    f = Fan(deep(layer='B.Cu'))
    ok('it leaves there, a via in each ball', f.on('D_P') == f.on('D_N') == {'B.Cu'} and f.n_vias('D_P', 'D_N') == 2, (f.on('D_P'), f.n_vias('D_P', 'D_N')))


def test_crossing():
    print('4. two pairs')
    x, y = RIGHT, AT[1]
    for crossing in (False, True):
        rows = (1, 5)
        far = [y + r * PITCH for r in (rows[::-1] if crossing else rows)]
        f = Fan({f'D{k}': ((7, r), (7, r + 1), (x, far[k] - 0.25), (x, far[k] + 0.25), 'F.Cu') for k, r in enumerate(rows)})
        one = f.on('D0_P') == f.on('D1_P')
        ok('that have to cross: not on one layer' if crossing else 'that need not cross: both on the front',
           not one if crossing else one and f.on('D0_P') == {'F.Cu'}, (f.on('D0_P'), f.on('D1_P')))
        ok('...each side by side', f.apart('D0') == f.apart('D1') == BESIDE, (f.apart('D0'), f.apart('D1')))
    # (one right behind the other: its two tracks pass the outer one's on both sides)
    mid = y + 3.5 * PITCH
    for turn in (0, -6, 6):
        f = Fan({f'D{k}': ((7 - k, 3), (7 - k, 4), (x, mid + k * turn - 0.25), (x + k, mid + k * turn + 0.25), 'F.Cu') for k in (0, 1)})
        (px, py), (qx, qy) = f.end('D1_P'), f.end('D1_N')
        shut = f.on('D0_P') & f.on('D1_P') and min(px, qx) > f.end('D0_P')[0] and min(py, qy) < f.end('D0_P')[1] + 0.2 and max(py, qy) > f.end('D0_N')[1] - 0.2
        ok(f'one behind the other, its far pads {turn} mm across: they do not close in front of the outer pair, both side by side, every ball out',
           not shut and f.apart('D0') == f.apart('D1') == BESIDE and not f.failed and not f.close(),
           (f.on('D0_P'), f.on('D1_P'), f.end('D0_P'), f.end('D1_P'), f.apart('D0'), f.apart('D1'), f.failed))


def test_shut_in():
    print("5. an outer ball between a pair's two tracks")
    f = Fan(deep())
    between = f"S{3 * N + 8}"
    ok('it leaves on another layer', f.on(between) and 'F.Cu' not in f.on(between) and between not in f.failed, (f.on(between), f.failed))


def test_vias_to_come():
    print('6. balls smaller than their vias, 0.5 mm apart')
    gap = lambda t, x, y, size: piece_gap(*t['start'], *t['end'], x, y, x, y) - t['width'] / 2 - size / 2                          # noqa: E731
    small, y = dict(ball=0.2, pitch=0.5, via_size=0.6, via_drill=0.3), AT[1] + 3 * 0.5
    at = lambda i, n, **kw: Fan({'D': ((i, 3), (n, 3), (RIGHT, y - 0.25), (RIGHT, y + 0.25), 'F.Cu')}, **small, **kw)               # noqa: E731
    f = at(6, 7)
    size = max(v['size'] for v in f.vias)
    ok("past an outer ball, which leaves straight ahead: laid on the balls' layer", size > 0.2 and 'laid first' in f.log and f.on('D_P') == {'F.Cu'}
       and f.apart('D') == BESIDE, (size, f.on('D_P'), f.apart('D')))
    ok('past inner balls, each with a via to come: not', 'laid first' not in at(5, 4).log)
    f = at(6, 7, ground=[(7, 2), (7, 4)], net_filter=['*', '!GND'])
    near = [(f.name[t['net_id']], p.pad_number) for t in f.tracks if f.name[t['net_id']][0] == 'D' for p in f.pcb.footprints['U1'].pads
            if p.net_name == 'GND' and gap(t, p.global_x, p.global_y, size) < SIZE['clearance'] - 1e-4]
    ok("nor past a plane's outer ball, which gets a via as well", not near, near)


def test_kept_off():
    print('7. inner balls kept off their own layer')
    f = Fan(deep(), no_inner_top_layer=True)
    ok('the pair leaves on another', f.on('D_P') == f.on('D_N') and f.on('D_P') and 'F.Cu' not in f.on('D_P'), (f.on('D_P'), f.on('D_N')))
    ok('...side by side', f.apart('D') == BESIDE, f.apart('D'))


def test_many():
    print('8. twelve pairs among 64 balls')
    x, y = AT
    pairs = {}
    for k, (i, j) in enumerate(((0, 1), (2, 1), (4, 1), (6, 1), (0, 3), (2, 3), (4, 3), (6, 3), (0, 6), (2, 6), (4, 6), (6, 6))):
        side = -1 if i < 4 else 1
        at = (x + 2.8 + side * 22, y - 6 + 3 * (k % 4) + 6 * (k // 4))
        pairs[f'D{k}'] = ((i, j), (i + 1, j), (at[0], at[1]), (at[0], at[1] + 0.5), 'F.Cu')
    for method in ('channel', 'underpad', 'dogbone'):
        f = Fan(pairs, escape_method=method)
        ok(f'{method}: every ball out', not f.failed and len({t['net_id'] for t in f.tracks}) == 64, f.failed)
        ok(f'{method}: no two nets nearer than the clearance', not f.close(), f.close()[:4])
        if method != 'dogbone':
            ok(f'{method}: every pair side by side on one layer', all(f.apart(p) == BESIDE for p in pairs), {p: f.apart(p) for p in pairs})


def test_no_filter():
    print('9. a ground among them, no net filter')
    for pairs in (None, []):
        f = Fan(deep(), ground=[(i, j) for i in (1, 2) for j in (1, 2, 3)], escape_method='underpad', diff_pair_patterns=pairs)
        ok(f"{'no pair' if pairs == [] else 'the pair laid first'}: its balls are left to their plane, every other ball out",
           ('laid first' in f.log) == (pairs is None) and not f.on('GND') and not f.failed, (f.on('GND'), f.failed))


def test_dog_bone():
    print('10. dog-bone')
    for i in (5, 4):
        y = AT[1] + 3.5 * PITCH
        f = Fan({'D': ((i, 3), (i, 4), (RIGHT, y - 0.25), (RIGHT, y + 0.25), 'F.Cu')}, bare=((7, 3), (7, 4)), escape_method='dogbone')
        between = 2 * (6 - i)
        inside = [v for v in f.vias if min(math.dist((v['x'], v['y']), (p.global_x, p.global_y)) for p in f.pcb.footprints['U1'].pads) < 0.1]
        ok(f"{between} balls and {7 - i} gaps between its two tracks: {'it is laid' if between <= 7 - i else 'it is not'}",
           ('laid first' in f.log) == (between <= 7 - i), f.log[-300:])
        ok('...no via in a ball, every ball out', not inside and not f.failed, (len(inside), f.failed))


def test_rules(work):
    print("11. the board's own rules")
    f = Fan(deep(), clearance=0.15)
    ok("the run's clearance, above the gap asked for", f.apart('D') == 0.25, f.apart('D'))
    f = Fan(deep(), net_clearances={i: 0.16 for i, n in array(deep()).nets.items() if n.name[0] == 'D'})
    ok("the pair's class's", f.apart('D') == 0.26, f.apart('D'))
    f = Fan(deep(), clearance=0.15, rules=(work, '', dict(clearance=0.15, diff_pair_gap=0.12)))
    ok('the gap of a class below its clearance', f.apart('D') == BESIDE, f.apart('D'))
    gap = lambda layer, mm: f'(rule "g{layer[0]}" (layer "{layer}") (constraint diff_pair_gap (min {mm}mm) (max {mm + 0.05}mm)))\n'   # noqa: E731
    both = gap('F.Cu', 0.2) + gap('B.Cu', 0.3)
    for layer, mm in (('F.Cu', 0.2), ('B.Cu', 0.3)):
        f = Fan(deep(layer=layer), rules=(work, both))
        ok(f'a gap of {mm} mm asked on {layer}: the pair leaves at it', f.on('D_P') == {layer} and f.apart('D') == round(SIZE['track_width'] + mm, 3),
           (f.on('D_P'), f.apart('D')))
    f = Fan(deep(), rules=(work, gap('B.Cu', 0.3)))
    ok("asked on another layer: at the call's", f.on('D_P') == {'F.Cu'} and f.apart('D') == BESIDE, (f.on('D_P'), f.apart('D')))
    between = f"S{3 * N + 8}"
    f = Fan(deep(), rules=(work, f'(rule "v" (condition "A.NetName == \'{between}\'") (constraint disallow via))'), escape_method='underpad')
    ok('the ball that may have no via leaves on its own layer', f.on(between) == {'F.Cu'} and between not in f.failed, (f.on(between), f.failed))
    ok('...the pair side by side elsewhere', f.apart('D') == BESIDE and not f.close() and not f.failed, (f.apart('D'), f.close()[:3], f.failed))


def test_give_way():
    print('12. three pairs beside each other, one layer')
    up = lambda i: ((AT[0] + i * PITCH, AT[1] - 20), (AT[0] + i * PITCH + 0.5, AT[1] - 20), 'F.Cu')                  # noqa: E731
    f = Fan({'D0': ((1, 0), (1, 1), *up(1)), 'D1': ((2, 0), (2, 1), *up(2)), 'D2': ((3, 1), (3, 2), *up(3))}, bare=((3, 0),), layers=['F.Cu'])
    ok('all three side by side', all(f.apart(f'D{k}') == BESIDE for k in range(3)) and '3 of 3 differential pair(s) laid first' in f.log,
       [f.apart(f'D{k}') for k in range(3)])
    ok('...no net too near another', not f.close(), f.close()[:3])


def test_command_line(work):
    print('13. the command line')
    sys.path.insert(0, os.path.join(ROOT, 'tests'))
    from test_1684_pair_escape_crossing import ARGS, board
    src = board(work, 'cli')
    for extra, laid in ((), True), (('--diff-pairs',), False):
        r = run_check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'bga_fanout.py'), src, '--output',
                       os.path.join(work, f'o{len(extra)}.kicad_pcb'), *ARGS, *extra], accept=True)
        ok(('nothing said: the pair is laid' if laid else 'a bare --diff-pairs: none is'),
           ('1 of 1 differential pair(s) laid first' in r.stdout) == laid, r.stdout[-600:])


def test_on_the_grid():
    print("14. the router's grid")
    off, near, bent, laid = [], [], [], 0
    for pitch in (0.8, 1.0, 1.27):
        for step in (0.1, 0.15):
            for side in range(4):
                there = lambda across, k: [(RIGHT + 5, AT[1] + across), (AT[0] + across, AT[1] - 20), (AT[0] - 20, AT[1] + across),           # noqa: E731
                                           (AT[0] + across, AT[1] + 30)][k]
                a = 3 * pitch
                balls = [((5, 3), (4, 3)), ((3, 2), (3, 3)), ((2, 3), (3, 3)), ((3, 5), (3, 4))][side]
                f = Fan({'D': (*balls, there(a - 0.25, side), there(a + 0.25, side), 'F.Cu')}, pitch=pitch, grid_step=step)
                p, n = f.end('D_P'), f.end('D_N')
                if '1 of 1 differential pair(s) laid first' not in f.log or f.apart('D') != BESIDE:
                    off.append((pitch, step, side, 'not laid'))
                    continue
                laid += 1
                its = {who: [t for t in f.tracks if f.name[t['net_id']] == who] for who in ('D_P', 'D_N')}
                if any(abs(q / step - round(q / step)) > 1e-6 for q in ((p[0] + n[0]) / 2, (p[1] + n[1]) / 2)):
                    off.append((pitch, step, side, p, n))
                gap = min(piece_gap(*t['start'], *t['end'], *u['start'], *u['end']) for t in its['D_P'] for u in its['D_N'])
                if gap < BESIDE - 1e-6:
                    near.append((pitch, step, side, round(gap, 4)))
                bent += [t for one in its.values() for t in one for x, y in [(abs(t['end'][0] - t['start'][0]), abs(t['end'][1] - t['start'][1]))]
                         if min(x, y, abs(x - y)) > 1e-6]
    ok('the middle between the two ends stands on it, in all 24', not off and laid == 24, (laid, off[:3]))
    ok('...no piece of the one nearer to the other than their gap', not near, near[:4])
    ok('...every track at 0, 45 or 90 degrees', not bent, bent[:3])
    # (two tracks at their gap in one gap between balls, whose middle is 0.05 mm off the grid to either side)
    room = SimpleNamespace(grid=SimpleNamespace(min_x=20.0, min_y=20.0, max_x=27.0, max_y=27.0), margin=0.5, step=0.15)
    nearest = [min(piece_gap(*a, *b, *c, *d) for a, b in zip(p, p[1:]) for c, d in zip(n, n[1:]))
               for side in SIDES for mid in (23.5, 23.6) for lanes in ((mid - BESIDE / 2, mid + BESIDE / 2), (mid + BESIDE / 2, mid - BESIDE / 2))
               for p, n in [Room.drawn(room, side, lanes, [(24.0, 23.0), (24.0, 24.0)] if lanes[0] < lanes[1] else [(24.0, 24.0), (24.0, 23.0)], 25.0, BESIDE)]]
    ok('two lines that both shift one way to get there keep their gap', nearest and min(nearest) > BESIDE - 1e-6, nearest)


def main():
    work = tempfile.mkdtemp(prefix='krt_pair_ways_')
    try:
        for t in (test_names, test_own_layer, test_back, test_crossing, test_shut_in, test_vias_to_come, test_kept_off, test_many,
                  test_no_filter, test_dog_bone, test_give_way, test_on_the_grid):
            t()
        test_rules(work)
        test_command_line(work)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print(f'FAILED: {len(failures)}' if failures else 'PASS')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
