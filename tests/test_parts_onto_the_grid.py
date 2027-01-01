#!/usr/bin/env python3
"""Every part that needs a line of the routing grid is shifted onto one by itself, by half a step at the most (autoroute.room_moves, lattice_plan).

A track out of a 0.2 mm pin at 0.4 mm pitch, 0.2 mm wide at 0.2 mm clearance, has the pin's own middle and nothing beside it: a part
that stands 0.0145 mm off the grid with such pins has no way out on any line of it. And the channels between the escape vias of a
ball array leave a track some hundredths of a millimetre, so an array that far off the grid closes its whole field to it.

1. pin_ways: the inner pins of a row, each its middle and its spare; an end pin and one whose neighbour is of its own net have
   none on that side; a clearance the neighbour asks for itself counts; where the run's track does not fit, the narrowest it may
   neck to; and no way where not even that fits.
2. The shift: onto the grid, none for pins with half a step to either side, two parts that stand apart each by its own, a locked one
   not at all; as far inside the room of them all as they go; with no shift that serves all of them, the one that serves most.
3. THE WITNESS for an array 0.064285 / 0.058 mm off the 0.1 mm grid, a via beside every ball: on the map the plan reads, no cell is free
   in the channel between two of them; shifted by (0.035715, 0.042), the smaller of the two ways, the cell of its middle is. An array
   whose channels no track passes has no say; the field's own via counts, not the one it is asked with.
4. analyze, by the board's own rules: one part and two apart, all shifted, the coarse grid. Under --keep-placement, and with one of them locked,
   the fine grid, and why; what may move is then shifted onto that. With tracks that lie closer on the fine grid: the coarse one for
   the first pass, the fine one for those after it.
5. On the grid: pins a nanometre below their line, or a micrometre or two off their pitch, are on it; five more are not.
6. End to end: every net of the shipped board joined, the part shifted and no other; with --keep-placement some stay open. And where
   another part stands so near that its shift is refused, it goes to the line on its other side. A ball array the same.
7. What stands beneath a shifted array, in whole or in part, goes along with it, and so does a small part beside it that it would touch; a locked one does not,
   and the array goes to the line on its other side.
8. THE BUS STEP reads the grids of the chain's route passes off the board it is given (awx/route_bus.py: chain_grids, _route_grid), as autoroute decides them: the fine one where a part
   stands off the coarse one, else that; on a board of many nets the coarse one for the first pass alone. Its plan of all nets is asked on the first pass's, a pad's way out on the later ones'.
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
from collections import Counter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import autoroute as AP                                        # noqa: E402
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence                                # noqa: E402

FAILS = []
RULES = dict(clearance=0.2, track=0.2, via=0.6, drill=0.3)


def check(what, good, got=''):
    print(('ok   ' if good else 'FAIL ') + what + (f' -- {got}' if got != '' else ''))
    if not good:
        FAILS.append(what)


def quiet(fn, *a, **kw):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return fn(*a, **kw)


def chip(ref, x, y, first, side=8, pitch=0.4, wide=0.2):
    """a four-sided part of 4 x SIDE pins, its nets N<first> and on"""
    out, k = [], first
    for s in range(side):
        o = -(side - 1) * pitch / 2 + s * pitch
        for px, py, w, h in ((o, -2.4, wide, 0.8), (2.4, o, 0.8, wide), (-o, 2.4, wide, 0.8), (-2.4, -o, 0.8, wide)):
            out.append(f'(pad "{len(out) + 1}" smd rect (at {px:.6f} {py:.6f}) (size {w} {h}) (layers "F.Cu" "F.Paste" "F.Mask") (net {k} "N{k}"))')
            k += 1
    return (f'(footprint "t:QFN" (layer "F.Cu") (at {x} {y})\n    (property "Reference" "{ref}" (at 0 -4 0) (layer "F.SilkS"))\n    '
            + '\n    '.join(out) + ')'), k


def rows(ref, x, y, nets, pitch=1.27):
    """two rows of large pads the NETS end on"""
    out = [f'(pad "{i + 1}" smd rect (at {i // 2 * pitch:.4f} {i % 2 * 4.0:.4f}) (size 0.7 1.6) (layers "F.Cu" "F.Paste" "F.Mask") (net {n} "N{n}"))' for i, n in enumerate(nets)]
    return (f'(footprint "t:Pads" (layer "F.Cu") (at {x} {y})\n    (property "Reference" "{ref}" (at 0 -2 0) (layer "F.SilkS"))\n    ' + '\n    '.join(out) + ')')


def board(path, chips, wide=40):
    """A two-layer board of the class sizes RULES, which are its least too: CHIPS [(x, y)] four-sided parts, each with two rows of pads above and below it"""
    k, fps = 1, []
    for i, (x, y) in enumerate(chips):
        text, last = chip(f'U{i + 1}', x, y, k)
        its = list(range(k, last))
        # (the pins of the upper half to the row above, those of the lower one below)
        up, down = [n for j, n in enumerate(its) if j % 4 in (0, 1)], [n for j, n in enumerate(its) if j % 4 in (2, 3)]
        fps += [text, rows(f'J{2 * i + 1}', float(x) - 4.5, float(y) - 12, up), rows(f'J{2 * i + 2}', float(x) - 4.5, float(y) + 8, down)]
        k = last
    nets = ' '.join(['(net 0 "")'] + [f'(net {n} "N{n}")' for n in range(1, k)])
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20240108) (generator "t") (generator_version "8.0")\n  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
                '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (35 "F.Paste" user) (37 "F.SilkS" user) (39 "F.Mask" user) (44 "Edge.Cuts" user))\n'
                f'  (setup (pad_to_mask_clearance 0))\n  {nets}\n  ' + '\n  '.join(fps)
                + f'\n  (gr_rect (start 0 0) (end {wide} 40) (stroke (width 0.05) (type default)) (fill none) (layer "Edge.Cuts"))\n)\n')
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.2, 'min_track_width': 0.2, 'min_via_diameter': 0.6, 'min_through_hole_diameter': 0.3}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3}]}}, f)
    return path


def parsed(path):
    from kicad_parser import parse_kicad_pcb
    return quiet(parse_kicad_pcb, path)


def test_ways(pcb):
    ways = [q for q in AP.pin_ways(pcb, 0.2, 0.2) if q[0] == 'U1']
    n = {ax: [(round(at, 6), round(s, 6)) for _r, a, at, s in ways if a == ax] for ax in 'xy'}
    check('1. the inner pins of the four rows, each its own middle, no spare', len(ways) == 4 * 6 and all(s == 0 for ax in n for _at, s in n[ax])
          and (19.2145, 0.0) in n['x'] and (21.207, 0.0) in n['y'] and (18.8145, 0.0) not in n['x'], (len(ways), n['x'][:2], n['y'][:2]))
    at = AP.pin_ways(pcb, 0.1, 0.1)
    check('   at 0.1 mm the pin itself bounds the way', {round(s, 4) for r, _a, _at, s in at if r == 'U1'} == {0.1}, {round(s, 4) for r, _a, _at, s in at if r == 'U1'})
    u = pcb.footprints['U1'].pads
    row = sorted((p for p in u if abs(p.global_y - min(q.global_y for q in u)) < 1e-6), key=lambda p: p.global_x)
    was, row[2].net_id = row[2].net_id, row[1].net_id
    row[4].local_clearance = 0.23
    got = Counter((round(at, 4), round(s, 4)) for r, a, at, s in AP.pin_ways(pcb, 0.2, 0.2) if r == 'U1' and a == 'x')
    row[2].net_id, row[4].local_clearance = was, 0.0
    x = [round(p.global_x, 4) for p in row]                 # (the row across the part stands at the same places, as it was)
    check('   beside a pin of its own net a way runs as far as the pin does; a pin that asks for more takes it from its neighbours',
          got == {**{(x[i], 0.0): 1 for i in (1, 2, 3, 5)}, (x[4], 0.0): 2, (x[6], 0.0): 2, (round(x[1] + 0.05, 4), 0.05): 1, (round(x[2] - 0.05, 4), 0.05): 1}, dict(got))
    over = AP.pin_ways(pcb, 0.25, 0.2)
    neck = AP.pin_ways(pcb, 0.25, 0.2, least=0.2)
    check('   a track too wide has no way, and the one it may neck to has', not [q for q in over if q[0] == 'U1'] and len([q for q in neck if q[0] == 'U1']) == 24
          and not [q for q in AP.pin_ways(pcb, 0.25, 0.2, least=0.22) if q[0] == 'U1'], (len(over), len(neck)))


def test_shift(one, two):
    U1, U2 = [-0.0145, -0.007], [-0.03, -0.02]
    ways = lambda pcb, t=0.2, c=0.2: AP.pin_ways(pcb, t, c)                                          # noqa: E731
    check('2. the shift that brings them onto the grid', AP.room_moves(one, {}, ways(one), 0.1) == ({'U1': U1}, {}), AP.room_moves(one, {}, ways(one), 0.1))
    check('   none for pins with half a step to either side', AP.room_moves(one, {}, ways(one, 0.1, 0.1), 0.1) == ({}, {}))
    check('   two parts that stand apart, each by its own', AP.room_moves(two, {}, ways(two), 0.1)[0] == {'U1': U1, 'U2': U2}, AP.room_moves(two, {}, ways(two), 0.1))
    two.footprints['U2'].locked = True
    check('   a locked one stays, and none moves where none may', AP.room_moves(two, {}, ways(two), 0.1)[0] == {'U1': U1} and AP.room_moves(two, {}, ways(two), 0.1, may_move=False)[0] == {})
    two.footprints['U2'].locked = False
    on = AP._onto_lines
    check('   as far inside the room of them all as they go, and none where all have a line', on([(1.02, 0.015), (1.05, 0.045)], 0.1) == (-0.02, 2)
          and on([(2.0, 0.0), (2.03, 0.03)], 0.1) == (0.0, 2) and on([], 0.1) == (0.0, 0), (on([(1.02, 0.015), (1.05, 0.045)], 0.1), on([(2.0, 0.0), (2.03, 0.03)], 0.1)))
    check('   with none that serves them all, the one for the most', on([(1.03, 0.0), (2.03, 0.0), (3.07, 0.0)], 0.1) == (-0.03, 2), on([(1.03, 0.0), (2.03, 0.0), (3.07, 0.0)], 0.1))


X0, Y0, PITCH, N = 10.064285, 10.058, 0.8, 5               # an array's first ball, its pitch, N x N balls
TRACK, CLR, VIA, DRILL = 0.1, 0.1, 0.45, 0.2


def field(path, dx=0.0, dy=0.0, locked=''):
    """An array U1 of N x N balls, each its net, shifted by DX, DY, and the field a bus step or a fan-out lays round it: a via beside every ball, a half
    pitch off on each axis"""
    x0, y0 = X0 + dx, Y0 + dy
    nets, balls = ['(net 0 "")'] + [f'(net {k + 1} "B{k}")' for k in range(N * N)], [(i, j, i * N + j) for i in range(N) for j in range(N)]
    pads = [f'(pad "{k}" smd circle (at {i * PITCH:.6f} {j * PITCH:.6f}) (size 0.4 0.4) (layers "F.Cu" "F.Mask") (net {k + 1} "B{k}"))' for i, j, k in balls]
    vias = [f'(via (at {x0 + (i + .5) * PITCH:.6f} {y0 + (j + .5) * PITCH:.6f}) (size {VIA}) (drill {DRILL}) (layers "F.Cu" "B.Cu") (net {k + 1}))' for i, j, k in balls]
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20240108) (generator "t") (generator_version "8.0")\n  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
                '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n  (setup (pad_to_mask_clearance 0))\n  ' + ' '.join(nets)
                + f'\n  (footprint "t:BGA" {locked} (layer "F.Cu") (at {x0:.6f} {y0:.6f})\n    (property "Reference" "U1" (at 0 -2 0) (layer "F.SilkS"))\n    ' + '\n    '.join(pads)
                + ')\n  ' + '\n  '.join(vias) + '\n  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.05) (type default)) (fill none) (layer "Edge.Cuts"))\n)\n')
    return parsed(path)


def free_between(pcb, grid):
    """the cells of GRID free for a net of neither in the channel between the vias of balls (1, 2) and (2, 2), which runs along ball column 2, and that column's x"""
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map
    col = next(p for p in pcb.footprints['U1'].pads if p.pad_number == str(2 * N + 2)).global_x
    vy = next(v for v in pcb.vias if v.net_id == N + 3).y
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=TRACK, clearance=CLR, grid_step=grid, via_size=VIA, via_drill=DRILL)
    om = quiet(build_base_obstacle_map, pcb, cfg, [1], via_exact=True)
    return [gx for gx in range(round((col - PITCH / 2) / grid), round((col + PITCH / 2) / grid) + 1) if not om.is_blocked(gx, round(vy / grid), 1)], col


def test_array(tmp):
    at = lambda name: os.path.join(tmp, name + '.kicad_pcb')                                       # noqa: E731
    pcb = field(at('field'))
    free, col = free_between(pcb, 0.1)
    rooms = AP.channel_rooms(pcb, {'U1': 0.8}, TRACK, CLR)
    check('3. an array off the grid: no cell of it is free between two of its vias', not free and abs(col - round(col, 1)) > rooms.get('U1', 9) and abs(rooms['U1'] - 0.025) < 1e-9, (free, col, rooms))
    moves, held = AP.room_moves(pcb, rooms, [], 0.1)
    check('   the shift that brings its rows and columns onto it, the smaller one', moves == {'U1': [0.035715, 0.042]} and not held, (moves, held))
    free, col = free_between(field(at('moved'), *moves['U1']), 0.1)
    check('   ...and the middle of the channel is a line then, its cell free', round(col / 0.1) in free and abs(col - round(col, 1)) < 1e-6, (free, col))
    check('   no say where no track passes', AP.channel_rooms(pcb, {'U1': VIA}, 0.16, CLR) == {})
    held = AP.room_moves(field(at('held'), locked='(locked yes)'), rooms, [], 0.1)
    check('   a locked one is named', held == ({}, {'U1': 'it is locked'}), held)
    odd = parsed(at('field'))
    for p in odd.footprints['U1'].pads:                     # (0.65 mm apart: every second row)
        p.global_x, p.global_y = X0 + (p.global_x - X0) / PITCH * 0.65, Y0 + (p.global_y - Y0) / PITCH * 0.65
    got = [AP.room_moves(odd, {'U1': 0.005}, [], g) for g in (0.1, 0.05)]
    check('   a pitch of 0.65 mm: no shift brings every row onto the coarse grid, one does onto the fine', 'all its rows' in got[0][1].get('U1', '') and got[1] == ({'U1': [-0.014285, -0.008]}, {}), got)
    fv = AP.field_vias(['A'], 0.3, [('A', 'bga', 0.8), ('B', 'bga', 0.8), ('C', 'bga', 0.5), ('D', 'qfn', 0.4)], 0.45, 0.25)
    check('   the via asked with: the bus step\'s of an array it serves, the fan-out\'s of another', fv == {'A': 0.3, 'B': 0.45, 'C': 0.25}, fv)


def wired_array(pitch=PITCH):
    """The text of a 4-layer board with no bus: U1, 7 x 7 balls at PITCH from (X0, Y0), each ball of its inner rings wired to a pad of J1, two rows that nothing fans out"""
    nets, u1, j1, n = ['(net 0 "")'], [], [], 7
    for i in range(n):
        for j in range(n):
            net = ''
            if min(i, j, n - 1 - i, n - 1 - j) > 0:
                k = len(nets)
                nets.append(f'(net {k} "S{k}")')
                net = f' (net {k} "S{k}")'
                j1.append(f'(pad "{k}" smd rect (at {(k - 1) % 2 * 2.0:.4f} {(k - 1) // 2 * 1.0:.4f}) (size 1.2 0.6) (layers "F.Cu" "F.Paste" "F.Mask"){net})')
            u1.append(f'(pad "{chr(65 + j)}{i + 1}" smd circle (at {i * pitch:.4f} {j * pitch:.4f}) (size {pitch / 2:g} {pitch / 2:g}) (layers "F.Cu" "F.Paste" "F.Mask"){net})')
    part = lambda ref, x, y, pads: f'(footprint "t:{ref}" (layer "F.Cu") (at {x} {y})\n    (property "Reference" "{ref}" (at 0 -2 0) (layer "F.SilkS"))\n    ' + '\n    '.join(pads) + ')'   # noqa: E731
    return ('(kicad_pcb (version 20240108) (generator "t") (generator_version "8.0")\n  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
            '  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (35 "F.Paste" user) (37 "F.SilkS" user) (39 "F.Mask" user) (44 "Edge.Cuts" user))\n'
            '  (setup (pad_to_mask_clearance 0))\n  ' + '\n  '.join(nets + [part('U1', X0, Y0, u1), part('J1', 30.1, 8.1, j1)])
            + '\n  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.05) (type default)) (fill none) (layer "Edge.Cuts"))\n)\n')


def test_analyze(tmp, one, two):
    rules = dict(board_rules=True, bus_step=False)
    at = lambda a: {r: m[:2] for r, m in a['moves'].items()}                                        # noqa: E731
    a = quiet(AP.analyze, one, **rules)
    check('4. a part off the grid: shifted, on the coarse grid', a['grid'] == AP.GRID_COARSE and a['lattice_parts'] == ['U1'] and at(a) == {'U1': [-0.0145, -0.007]}, (a['grid'], a['moves'], a['fine_why']))
    tags = [(r['tag'], r['what']) for r in AP.plan_steps(a)['steps']]
    check('   the plan shifts it first', tags[0][0] == 'align' and 'U1 by (-0.0145, -0.007) mm' in tags[0][1], tags[:2])
    b = quiet(AP.analyze, two, **rules)
    check('   two that stand apart: both, on the coarse grid', b['grid'] == AP.GRID_COARSE and at(b) == {'U1': [-0.0145, -0.007], 'U2': [-0.03, -0.02]}, (b['grid'], b['moves']))
    k = quiet(AP.analyze, two, keep_placement=True, **rules)
    check('   --keep-placement: the fine grid, nothing moved, and why', k['grid'] == AP.GRID_FINE and not k['moves'] and '--keep-placement holds it' in k['fine_why'], (k['grid'], k['moves'], k['fine_why']))
    lock = os.path.join(tmp, 'lock.kicad_pcb')
    with open(two, encoding='utf-8') as f, open(lock, 'w', encoding='utf-8') as g:
        g.write(f.read().replace('(footprint "t:QFN" (layer "F.Cu")', '(footprint "t:QFN" (locked yes) (layer "F.Cu")', 1))
    with open(two[:-3] + 'pro', encoding='utf-8') as f, open(lock[:-3] + 'pro', 'w', encoding='utf-8') as g:
        g.write(f.read())
    c = quiet(AP.analyze, lock, **rules)
    check('   one of them locked: the fine grid, the other shifted onto that', c['grid'] == AP.GRID_FINE and at(c) == {'U2': [0.02, -0.02]} and 'U1' in c['fine_why'] and 'locked' in c['fine_why'], (c['grid'], c['moves'], c['fine_why']))
    # (0.25 mm at 0.2: a track every 0.45 mm on the fine grid, 0.5 on the coarse one)
    wide = os.path.join(tmp, 'wide.kicad_pcb')
    with open(one, encoding='utf-8') as f, open(wide, 'w', encoding='utf-8') as g:
        g.write(f.read())
    with open(one[:-3] + 'pro', encoding='utf-8') as f, open(wide[:-3] + 'pro', 'w', encoding='utf-8') as g:
        rules_ = json.load(f)
        rules_['net_settings']['classes'][0]['track_width'] = 0.25
        json.dump(rules_, g)
    d = quiet(AP.analyze, wide, **rules)
    route = next(r for r in AP.plan_steps(d)['steps'] if r['tag'] == 'route')
    check('   tracks that lie closer on the fine grid: that one from the second pass on', (d['grid'], AP.later_grid(d)) == (AP.GRID_COARSE, AP.GRID_FINE) and 'passes after the first' in route['why']
          and AP.later_grid(a) == AP.GRID_COARSE and 'later_grid' not in a, (d['grid'], d.get('later_grid'), route['why'][:120]))
    most, balls, AP.COARSE_FIRST_NETS = AP.COARSE_FIRST_NETS, AP.CLOSE_BALLS, 0
    try:
        many, close = quiet(AP.analyze, two, keep_placement=True, **rules), None
        route = next(r for r in AP.plan_steps(many)['steps'] if r['tag'] == 'route')
        got = many['grid'], many.get('first_grid'), AP.first_grid(many), AP.later_grid(many)
        array = os.path.join(tmp, 'array.kicad_pcb')
        with open(array, 'w', encoding='utf-8') as f:
            f.write(wired_array(0.5))
        close = [quiet(AP.analyze, array, **rules).get('first_grid')]
        AP.CLOSE_BALLS = 0.5, 16
        close.append(quiet(AP.analyze, array, **rules).get('first_grid'))
    finally:
        AP.COARSE_FIRST_NETS, AP.CLOSE_BALLS = most, balls
    check('   many nets on the fine grid: the first pass takes the coarse one', got == (AP.GRID_FINE, AP.GRID_COARSE, AP.GRID_COARSE, AP.GRID_FINE) and 'in the first pass' in route['why'], (got, route['why'][:200]))
    check('   ...not with fewer', 'first_grid' not in k and AP.first_grid(k) == AP.GRID_FINE, k.get('first_grid'))
    check('   ...nor with an array of balls closer than that', close == [None, AP.GRID_COARSE], close)


def test_on_grid():
    from qfn_fanout import on_grid, ON_GRID_MM
    off = lambda vals: AP._onto_lines([(v, ON_GRID_MM) for v in vals], 0.1)                           # noqa: E731
    check('5. a nanometre below a line, and a micrometre or two off the pitch: on the grid', off([1.0, 1.499999, 2.000001]) == (0.0, 3) and off([1.002, 1.498, 2.0]) == (0.0, 3))
    check('   such a row 0.03 off it: one shift, to the middle of them', off([1.031, 1.529, 2.03]) == (-0.03, 3), off([1.031, 1.529, 2.03]))
    check('   and to the nearer side', off([1.069, 1.571]) == (0.03, 2), off([1.069, 1.571]))
    check('   more than that apart: not all of them', off([1.0, 1.512])[1] == 1 and off([1.03, 1.545])[1] == 1, (off([1.0, 1.512]), off([1.03, 1.545])))
    check('   the end of a stub likewise', on_grid((1.0, 2.004), 0.1, mm=ON_GRID_MM) and not on_grid((1.0, 2.006), 0.1, mm=ON_GRID_MM) and not on_grid((1.0, 2.004), 0.1))


def run(src, out, *extra):
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'autoroute.py'), src, out, *extra],
                       capture_output=True, text=True, timeout=1800)
    end = [ln for ln in r.stdout.splitlines() if ln.startswith('AUTOROUTE_OUTPUT: ')]
    return r, json.loads(end[-1].split(': ', 1)[1]) if end else {}


def moved(src, out):
    """{part: its shift} between two boards"""
    a, b = parsed(src), parsed(out)
    d = {k: (round(b.footprints[k].x - f.x, 6), round(b.footprints[k].y - f.y, 6)) for k, f in a.footprints.items()}
    return {k: v for k, v in d.items() if any(v)}


def small(ref, x, y, side, n=1, more=''):
    """a capacitor REF of two pads, 1 mm apart, with its courtyard"""
    cu, yard = ('F', 'F.CrtYd') if side == 'F' else ('B', 'B.CrtYd')
    return (f'  (footprint "t:C" {more} (layer "{cu}.Cu") (at {x} {y})\n    (property "Reference" "{ref}" (at 0 -2 0) (layer "{cu}.SilkS"))\n'
            f'    (fp_rect (start -0.9 -0.4) (end 0.9 0.4) (stroke (width 0.05) (type solid)) (fill none) (layer "{yard}"))\n'
            + ''.join(f'    (pad "{i}" smd rect (at {dx} 0) (size 0.4 0.4) (layers "{cu}.Cu" "{cu}.Mask"))\n' for i, dx in ((1, -0.5), (2, 0.5))) + '  )\n')


def test_along(tmp):
    """what goes along with a shifted part"""
    def given(name, *parts):
        # (U1's courtyard half a millimetre round its balls; the project holds two that overlap for an error, as KiCad's own do)
        p, s = os.path.join(tmp, name + '.kicad_pcb'), wired_array().replace('(39 "F.Mask" user)', '(39 "F.Mask" user) (46 "B.CrtYd" user) (47 "F.CrtYd" user)').replace(
            '(property "Reference" "U1" (at 0 -2 0) (layer "F.SilkS"))', '(property "Reference" "U1" (at 0 -2 0) (layer "F.SilkS"))\n'
            '    (fp_rect (start -0.5 -0.5) (end 5.3 5.3) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))', 1)
        with open(p, 'w', encoding='utf-8') as f:
            f.write(s.replace('  (gr_rect ', ''.join(parts) + '  (gr_rect ', 1))
        with open(p[:-3] + 'pro', 'w', encoding='utf-8') as f:
            json.dump({'board': {'design_settings': {'rule_severities': {'courtyards_overlap': 'error'}}}}, f)
        return p

    def shifted(path):
        """(the plan, {part: its shift} once the parts are, the steps that took)"""
        a, work = quiet(AP.analyze, path), os.path.join(tmp, 'w_' + os.path.basename(path)[:-10])
        os.makedirs(work)
        ch = AP.Chain(path, work, clearance=a['clearance'], baseline=path)
        plan = AP.plan_steps(a)['steps'][0]['what']
        quiet(AP.shift_parts, ch, a)
        return a, plan, moved(path, ch.cur), [s['tag'] for s in ch.steps]
    one, far = (0.035715, 0.042), (30.0, 20.0)
    a, plan, got, steps = shifted(given('under', small('C1', 12.0, 12.0, 'B'), small('C2', 9.8, 12.0, 'B'), small('C3', 7.0, 12.0, 'B'), small('C4', *far, 'F'), small('C5', 12.0, 14.0, 'B', more='(locked yes)')))
    check('7. what stands beneath a shifted array goes along with it, in whole or in part, and nothing else; a locked part stays', got == {'U1': one, 'C1': one, 'C2': one} and steps == ['align'], (got, steps))
    check('   the plan says with how many', 'U1 by (0.035715, 0.042) mm and with it the 2 part(s)' in plan and a['along'] == {'C1': 'U1', 'C2': 'U1'}, (plan, a['along']))
    # (U1's courtyard ends at y = 15.358; C6's begins 0.02 mm further down)
    a, plan, got, steps = shifted(given('beside', small('C6', 12.0, 15.778, 'F'), small('C7', *far, 'F')))
    check('   a small part beside one that it would touch goes along too, in one call more', got == {'U1': one, 'C6': one} and steps == ['align', 'align_2'], (got, steps))
    a, plan, got, steps = shifted(given('held_beside', small('C6', 12.0, 15.778, 'F', more='(locked yes)')))
    check('   ...a locked one does not: the array goes to the line on its other side', got == {'U1': (0.035715, -0.058)} and steps[0] == 'align' and 'align_2' not in steps, (got, steps))


def test_run(src, tmp):
    out = os.path.join(tmp, 'routed.kicad_pcb')
    r, end = run(src, out, '--board-rules')
    if r.returncode:
        print(r.stdout[-2000:], r.stderr[-2000:])
    evidence(out, 'routed board')
    check('6. every net joined', r.returncode == 0 and end.get('open') == 0 and end.get('drc') == 0, {k: end.get(k) for k in ('open', 'drc', 'open_nets')})
    check('   the part shifted, and no other', moved(src, out) == {'U1': (-0.0145, -0.007)}, moved(src, out))
    held = os.path.join(tmp, 'held.kicad_pcb')
    _r, end = run(src, held, '--board-rules', '--keep-placement')
    check('   held where it is, some stay open (the shift is needed)', end.get('open', 0) > 0 and not moved(src, held), (end.get('open'), moved(src, held)))
    # (a pad just the clearance away from the part's first pin, on the side it would go to)
    near = os.path.join(tmp, 'near.kicad_pcb')
    with open(src, encoding='utf-8') as f, open(near, 'w', encoding='utf-8') as g:
        g.write(f.read().replace('  (gr_rect ', '  (footprint "t:Pad" (layer "F.Cu") (at 18.2145 17.607)\n    (property "Reference" "TP1" (at 0 -2 0) (layer "F.SilkS"))\n'
                                 '    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask")))\n  (gr_rect ', 1))
    with open(src[:-3] + 'pro', encoding='utf-8') as f, open(near[:-3] + 'pro', 'w', encoding='utf-8') as g:
        g.write(f.read())
    out = os.path.join(tmp, 'other_side.kicad_pcb')
    r, end = run(near, out, '--board-rules')
    check('   refused on that side, it goes to the line on the other', moved(near, out) == {'U1': (0.0855, -0.007)} and end.get('open') == 0, (moved(near, out), end.get('open')))
    src, out = os.path.join(tmp, 'array.kicad_pcb'), os.path.join(tmp, 'array_routed.kicad_pcb')
    with open(src, 'w', encoding='utf-8') as f:
        f.write(wired_array())
    r, end = run(src, out)
    evidence(out, 'routed board')
    check('   a ball array, fanned out and routed: shifted too, every net joined', moved(src, out) == {'U1': (0.035715, 0.042)} and (end.get('open'), end.get('drc')) == (0, 0), (moved(src, out), end.get('open'), end.get('drc')))


def test_bus_step(tmp, off):
    sys.path.insert(0, os.path.join(ROOT, 'awx'))
    import awx_settings
    import route_bus as rb
    on = board(os.path.join(tmp, 'on.kicad_pcb'), [('20.2', '20.2')])
    got = [quiet(rb.chain_grids, b) for b in (off, on)]
    most, AP.COARSE_FIRST_NETS = AP.COARSE_FIRST_NETS, 0
    try:
        got.append(quiet(rb.chain_grids, off))
    finally:
        AP.COARSE_FIRST_NETS = most
    check('8. the grids as the board stands: a part off the coarse one, the same part on it, and off it on a board of many nets', got == ['0.05 0.05', '0.1 0.1', '0.1 0.05'], got)
    pcb, given = parsed(on), {**os.environ, rb.GRIDS_SETTING: '0.1 0.05'}
    with awx_settings.given(given):
        told = rb._route_grid(pcb, first=True), rb._route_grid(pcb)
    with awx_settings.given({k: v for k, v in given.items() if k != rb.GRIDS_SETTING}):
        alone = rb._route_grid(pcb, first=True), rb._route_grid(pcb)
    check('   the plan is asked on the first one, a pad\'s way out on the later; a stage that is told nothing goes by the pitch', (told, alone) == ((0.1, 0.05), (0.05, 0.05)), (told, alone))
    import startup_checks
    saved, said = (rb.route_buses, startup_checks.check_bus_dependencies, sys.argv, os.environ.pop(rb.GRIDS_SETTING, None)), []
    rb.route_buses, startup_checks.check_bus_dependencies = lambda *_a, **_k: (said.append(os.environ.get(rb.GRIDS_SETTING)), (0, []))[1], lambda: None
    sys.argv = ['route_bus.py', on, os.path.join(tmp, 'bus.kicad_pcb')]
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            rb.main()
    except SystemExit:
        pass
    finally:
        rb.route_buses, startup_checks.check_bus_dependencies, sys.argv, was = saved
        os.environ.pop(rb.GRIDS_SETTING, None)
        if was is not None:
            os.environ[rb.GRIDS_SETTING] = was
    check('   the step reads them once, for every process of it', said == ['0.1 0.1'], said)


def main():
    with tempfile.TemporaryDirectory() as tmp:
        one, two = board(os.path.join(tmp, 'one.kicad_pcb'), [('20.2145', '20.207')]), board(os.path.join(tmp, 'two.kicad_pcb'), [('20.2145', '20.207'), ('50.23', '20.22')], wide=70)
        test_ways(parsed(one))
        test_shift(parsed(one), parsed(two))
        test_array(tmp)
        test_analyze(tmp, one, two)
        test_on_grid()
        test_along(tmp)
        test_bus_step(tmp, one)
        test_run(one, tmp)
    print(f'{len(FAILS)} failed' if FAILS else 'All checks passed')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
