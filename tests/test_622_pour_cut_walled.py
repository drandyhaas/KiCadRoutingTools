#!/usr/bin/env python3
"""A plane ball the lanes cut off its pour is walled, and a ball the route grid walls in is asked again as the grid asks
it (awx/route_bus.py: walls_made's `pour`, _pour_pieces, pour_cut, pour_channel, plane_balls_of, ball_channel's `far`
and `spare`, _grid_spare, board_grade; awx/kept_ways.py: find; awx/route_lanes.py: lift_walls).

  python3 tests/test_622_pour_cut_walled.py

A bus step's lanes on a poured layer can ring part of the pour round an array's plane balls: each ball keeps its via,
so no cage test walls it in, but its piece of pour no longer joins the rest of its net, and the step's grade only told
it. Such a ball is now walled, by the grade (plane_balls_grade's `cut`, counted with the walled) and by the remedies'
own question on the raster (walls_made's `pour`), which keep its piece a way back to the main pour between the lanes.
And a remedy selects its balls on the raster, where a way through an exact fit no grid point lies in reads open: the
grade's own question (on the route grid) then walls in balls no remedy was asked about. A second pass asks those,
their way asked as the grid asks it -- to the rest of the ball's net, a grid's room to spare.

On synthetic two-layer boards, no routing:
1. THE POUR CUT: an 8x8 ball array, a ground ball's via on the back layer's ground pour, locked walls round the via on
   three sides and a bundle of two lanes down the fourth, a clearance off the walls' ends: walls_made with `pour`
   names the ball (and gives its key to `cut`), the lane bordering its piece its net; without `pour` it names nothing;
   the board without the lanes cuts nothing;
2. ITS WAY: pour_channel gives the piece a way on the poured layer to the main pour, between a wall's end and the
   bundle, naming its lane the lane to move (lanes_to_move); its width the pour's minimum width;
3. THE REMEDY: kept_ways.find, the bundle as a plan's lanes on a bench without them, keeps that way (a track of the
   pour's net on the poured layer), said as its piece's way;
4. AN UNCUT POUR: the walls' bottom side left out: nothing named, no way;
5. THE GRID'S SECOND PASS: a ball in a pocket whose one gap two lanes leave with 0.01 mm to spare, half-way between two
   rows of the route step's 0.1 mm grid and of its rescue's 0.025 mm one (a looser gap the rescue joins: no wall):
   walls_made on the raster names nothing, on the grid names it. The pocket a corridor between the two lanes, its gap
   past the cage's view: ball_channel as the grid asks it (`far`, `spare` the grid's screen margin) names both lanes to
   move, asked as before -- the way to the view's edge, down the corridor -- it names none, and the plan leaves the way
   to the lay. The gap and the net's pad inside the view: kept_ways.find keeps the way, said as the grid's;
6. A FREE BALL: a gap with 0.04 mm to spare on a grid row -- named by neither question, no way;
7. WHERE IT IS WIRED: lift_walls selects with `pour` and answers a cut ball by its piece's way, then asks the grid's
   balls a second time with the far way; its check (walls_elsewhere) asks `pour` too; the step's grade counts the
   plane balls its runs cut off its pour as walled.
"""
import contextlib
import inspect
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)
try:
    import scipy  # noqa: F401
except ImportError:
    print('SKIP: scipy is not installed (the cage test labels its raster with it)')
    sys.exit(77)

import dataclasses  # noqa: E402
import rules as _rules  # noqa: E402
_rules.install(dataclasses.replace(_rules.DEFAULT, track=0.1))        # (the run's own track is the finest a later step draws here: route_bus._cage_rung)
import route_bus as rb  # noqa: E402
import kept_ways as kw  # noqa: E402
import route_lanes as rl  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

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
TRACK, VIA, CLEAR = _rules.active().track, 0.25, 0.1
RUNG = (TRACK, VIA, CLEAR)


def seg(x1, y1, x2, y2, net, layer, w=TRACK, uid='s', locked=False):
    """a track; `locked`: copper no later step moves (a wall of every cage test, as a fixed net's is)"""
    return (f'  (segment (start {x1:.4f} {y1:.4f}) (end {x2:.4f} {y2:.4f}) (width {w}) (layer "{layer}") '
            + ('(locked yes) ' if locked else '') + f'(net {net}) (uuid "{uid}"))')


def via(x, y, net, uid):
    return f'  (via (at {x:.4f} {y:.4f}) (size {VIA}) (drill 0.15) (layers "F.Cu" "B.Cu") (net {net}) (uuid "{uid}"))'


def footprint(ref, x, y, pads):
    return (f'  (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 -6 0) (layer "F.SilkS") (uuid "{ref}-ref")\n'
            f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + '\n'.join(pads) + '\n  )')


def load(text, tmp, name):
    p = os.path.join(tmp, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        return p, parse_kicad_pcb(p)


# ---- 1-4: the pour board ----
AX, AY, P = 20.0, 14.0, 1.0         # the array's first ball, its pitch (8 x 8)
GND, SIGA, SIGB, FENCE = 1, 2, 3, 4
LANES = ['LA', 'LB']                # nets 5, 6: a bundle down the ring's right side, a lane's pitch apart
BALL = (1, 1)                       # (column, row) of the ground ball
VX, VY = AX + 1.5 * P, AY + 1.5 * P     # its via, a dogbone between four balls
RING = (17.0, 11.0, 28.0, 21.6)     # the ring round the via: past the array, wider than a cage's view either way
CORNER = 0.2 + TRACK                # a wall's end to the bundle's line: 0.2 mm copper to copper, no fill passes


def pour_board(lanes=None, closed=True, front=True, corner=CORNER):
    """an 8x8 ball array, its ground ball's via on the back layer's ground pour; round the via on that layer FENCE's
    locked walls on three sides -- top, left, bottom (`closed` False: the bottom left out) -- each stopping `corner`
    short of the right side, and down the right side, where `lanes`, LA at its line and LB a lane's pitch outside it,
    both running 5 mm on past the ring's top and bottom; on the front layer (`front`) FENCE's locked square round the
    same place, so the piece has no way out on any layer"""
    nets = ['', 'GND', 'SA', 'SB', 'FENCE'] + LANES
    pads = []
    for i in range(8):
        for j in range(8):
            k = 8 * i + j + 1
            net = (GND, 'GND') if (j, i) == BALL else (SIGA, 'SA') if (i + j) % 2 else (SIGB, 'SB')
            pads.append(f'    (pad "{k}" smd circle (at {j * P} {i * P}) (size 0.4 0.4) (layers "F.Cu" "F.Mask") '
                        f'(net {net[0]} "{net[1]}") (uuid "u1-{k}"))')
    x0, y0, x1, y1 = RING
    items = [footprint('U1', AX, AY, pads),
             footprint('C1', 40, 30, ['    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") '
                                      '(net 1 "GND") (uuid "c1-1"))',
                                      '    (pad "2" smd rect (at 1.5 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") '
                                      '(net 2 "SA") (uuid "c1-2"))']),
             seg(AX + BALL[0] * P, AY + BALL[1] * P, VX, VY, GND, 'F.Cu', uid='stub'), via(VX, VY, GND, 'gv'),
             seg(40, 30, 40, 32, GND, 'F.Cu', uid='cstub'), via(40, 32, GND, 'cv'),
             seg(x0, y0, x1 - corner, y0, FENCE, 'B.Cu', uid='ftop', locked=True),
             seg(x0, y0, x0, y1, FENCE, 'B.Cu', uid='fleft', locked=True)]
    if closed:
        items.append(seg(x0, y1, x1 - corner, y1, FENCE, 'B.Cu', uid='fbot', locked=True))
    if front:
        items += [seg(x0, y0, x1, y0, FENCE, 'F.Cu', uid='gtop', locked=True),
                  seg(x1, y0, x1, y1, FENCE, 'F.Cu', uid='gright', locked=True),
                  seg(x1, y1, x0, y1, FENCE, 'F.Cu', uid='gbot', locked=True),
                  seg(x0, y1, x0, y0, FENCE, 'F.Cu', uid='gleft', locked=True)]
    if lanes:
        pitch = TRACK + 0.2
        items += [seg(x1, y0 - 5, x1, y1 + 5, 5, 'B.Cu', uid='la'),
                  seg(x1 + pitch, y0 - 5, x1 + pitch, y1 + 5, 6, 'B.Cu', uid='lb')]
    items.append('  (zone (net 1) (net_name "GND") (layer "B.Cu") (uuid "z1") (hatch edge 0.5)\n'
                 '    (connect_pads (clearance 0.1)) (min_thickness 0.1)\n'
                 '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.2))\n'
                 '    (polygon (pts (xy 2 2) (xy 48 2) (xy 48 38) (xy 2 38))))')
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(nets)] + items + [EDGE]
    return HEAD + '\n' + '\n'.join(body) + '\n)\n'


# ---- 5-6: the grid's board ----
BX, BY, D, WF = 20.0, 16.35, 1.0, 0.1       # the ball, the ring's half side, its width
LOOSE, TIGHT = 0.04, 0.01                   # room either side of a track's centre in the gap
OFF = BY + 0.0125                           # a gap's middle between two rows of the 0.1 mm grid, and of the 0.025 mm one
HALL = 5.0                                  # the corridor's gap off the ball: past the cage's view
WL = _rules.active().track                  # the lanes' width: the run's, as the plan's are drawn (kept_ways.lanes_copper)


def grid_board(gap_y, lanes=True, near=False, spare=LOOSE, hall=False):
    """a ball on SIG inside FENCE's square ring on both layers, its front right side LA above `gap_y` and LB below it
    (`lanes` False: neither), a track's room and `spare` between them, each turning right off the gap, side by side for
    2 mm, then away; SIG's other pad 6 mm off (`near`: 3.6 mm off, past the lanes' turn, inside the cage's view). With
    `hall` the ring is a corridor, its right side HALL off the ball and its front long sides the lanes' own, SIG's
    other pad past the lanes' turn"""
    x0, y0, x1, y1 = BX - D, BY - D, BX + (HALL if hall else D), BY + D
    half = spare + CLEAR + TRACK / 2        # the gap's half width to the copper either side of it
    items = [footprint('U1', BX, BY, ['    (pad "1" smd circle (at 0 0) (size 0.4 0.4) (layers "F.Cu" "F.Mask") '
                                      '(net 1 "SIG") (uuid "u1-p1"))']),
             footprint('R1', BX + (3.6 if near else HALL + 4 if hall else 6), BY + (0 if near or hall else 3),
                       ['    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") '
                        '(net 1 "SIG") (uuid "r1-p1"))'])]
    for L in ('F.Cu', 'B.Cu'):
        t = L[0]
        if not (hall and L == 'F.Cu'):
            items += [seg(x0, y0, x1, y0, 2, L, WF, f'{t}top', True), seg(x0, y1, x1, y1, 2, L, WF, f'{t}bot', True)]
        items.append(seg(x0, y0, x0, y1, 2, L, WF, f'{t}left', True))
    items.append(seg(x1, y0, x1, y1, 2, 'B.Cu', WF, 'Br', True))
    ya, yb = gap_y - half - WL / 2, gap_y + half + WL / 2
    if lanes:
        items += [seg(x1, y0, x1, ya, 3, 'F.Cu', WL, 'a1'), seg(x1, ya, x1 + 2, ya, 3, 'F.Cu', WL, 'a2'),
                  seg(x1 + 2, ya, x1 + 2, ya - 3, 3, 'F.Cu', WL, 'a3'),
                  seg(x1, y1, x1, yb, 4, 'F.Cu', WL, 'b1'), seg(x1, yb, x1 + 2, yb, 4, 'F.Cu', WL, 'b2'),
                  seg(x1 + 2, yb, x1 + 2, yb + 3, 4, 'F.Cu', WL, 'b3')]
        if hall:
            items += [seg(x0, y0, x1, y0, 3, 'F.Cu', WL, 'a0'), seg(x0, y1, x1, y1, 4, 'F.Cu', WL, 'b0')]
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(['', 'SIG', 'FENCE', 'LA', 'LB'])] + items + [EDGE]
    return HEAD + '\n' + '\n'.join(body) + '\n)\n'


def plan_of(pcb, names, layer=None):
    """the lanes `names` of `pcb` as a whole-route plan's (kept_ways.lanes_copper reads its pieces)"""
    lanes = {}
    for s in pcb.segments:
        nm = pcb.nets[s.net_id].name
        if nm in names:
            lanes.setdefault(nm, {'pieces': [], 'vias': []})['pieces'].append(
                [s.start_x, s.start_y, s.end_x, s.end_y, layer or s.layer])
    return {'lanes': lanes}


def strip(path, names, out):
    """the board at `path` without the copper of `names`, written to `out`"""
    from kicad_writer import remove_segments_from_content
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    txt = open(path, encoding='utf-8').read()
    gone = [s for s in pcb.segments if pcb.nets[s.net_id].name in names]
    txt, _n = remove_segments_from_content(txt, gone, net_id_to_name={i: n.name for i, n in pcb.nets.items()})
    with open(out, 'w', encoding='utf-8') as f:
        f.write(txt)
    return out


tmp = tempfile.mkdtemp()
try:
    # 1. the pour cut
    p_bare, bare = load(pour_board(), tmp, 'bare.kicad_pcb')
    p_ring, ring = load(pour_board(lanes=True), tmp, 'ring.kicad_pcb')
    full = [n for n in LANES]
    check('1. the array is a ball array, its ground ball a plane ball',
          rb.is_array(ring.footprints['U1']) and [p.pad_number for p in rb.plane_balls_of(ring, ['U1'], full).get(GND, ())]
          == [str(8 * BALL[1] + BALL[0] + 1)], rb.plane_balls_of(ring, ['U1'], full))
    key = f'U1.{8 * BALL[1] + BALL[0] + 1}'
    cut = set()
    w = rb.walls_made(bare, ring, ['U1'], full, full, project=p_ring, pads=True, grid=False, pour=True, cut=cut)
    check('1. the lanes cut the ball off its pour, no way back on any layer: walled', key in w and cut == {key}, (w, cut))
    check('1. ...named with the lane that borders its piece', w.get(key) == ['LA'], w.get(key))
    w0 = rb.walls_made(bare, ring, ['U1'], full, full, project=p_ring, pads=True, grid=False)
    check('1. without `pour`: nothing named', key not in w0, w0)
    view, step = rb._pour_view(ring, full, ['U1'])
    check('1. the board without the lanes cuts nothing',
          rb.pour_cut(bare, rb.plane_balls_of(bare, ['U1'], full), view, step, RUNG)[0] == {})
    check('1. the step\'s grade counts it walled (pour_cut_walled)', rb.pour_cut_walled(p_ring, [key], full) == [key],
          rb.pour_cut_walled(p_ring, [key], full))
    # ...and the piece the front layer still joins: cut on the poured layer, the route step's to join -- no wall
    p_bo, bo = load(pour_board(front=False), tmp, 'bo.kicad_pcb')
    p_o, o_ = load(pour_board(lanes=True, front=False), tmp, 'o.kicad_pcb')
    view_o, step_o = rb._pour_view(o_, full, ['U1'])
    check('1. the front open: the piece is cut on the poured layer ...',
          key in rb.pour_cut(o_, rb.plane_balls_of(o_, ['U1'], full), view_o, step_o, RUNG)[0])
    cut = set()
    w = rb.walls_made(bo, o_, ['U1'], full, full, project=p_o, pads=True, grid=False, pour=True, cut=cut)
    check('1. ...with a way back on the front layer: not walled', key not in w and not cut, (w, cut))
    check('1. ...nor counted by the step\'s grade', rb.pour_cut_walled(p_o, [key], full) == [])

    # 2. its way: between a wall's end and the bundle where there is room, across the fewest lanes where not
    fixed = rb._fixed_nets(ring, p_ring, full)
    soft = {id(s): ring.nets[s.net_id].name for s in ring.segments if ring.nets[s.net_id].name in LANES}
    pad = next(p for p in ring.footprints['U1'].pads if f'U1.{p.pad_number}' == key)
    ch = rb.pour_channel(ring, pad, fixed, RUNG, soft, full)
    check('2. the piece has a way to the main pour', ch is not None)
    if ch:
        check('2. ...on the poured layer, no via of its own', all(L == 'B.Cu' for _a, _b, L in ch['lines'])
              and not ch['vias'], ch)
        check('2. ...between a wall\'s end and the bundle: its lane to move', rb.lanes_to_move(ch) == ['LA'],
              ch['lanes'])
        check('2. ...a strip of the pour\'s minimum width', abs(ch['width'] - 0.1) < 1e-9, ch['width'])
    p_x, x_ = load(pour_board(lanes=True, corner=0.15), tmp, 'x.kicad_pcb')
    soft_x = {id(s): x_.nets[s.net_id].name for s in x_.segments if x_.nets[s.net_id].name in LANES}
    pad_x = next(p for p in x_.footprints['U1'].pads if f'U1.{p.pad_number}' == key)
    ch = rb.pour_channel(x_, pad_x, rb._fixed_nets(x_, p_x, full), RUNG, soft_x, full)
    check('2. no room between the walls\' ends and the bundle: a way across it', ch is not None
          and sorted(rb.lanes_to_move(ch)) == sorted(LANES), ch and ch['lanes'])

    # 3. the plan keeps no pour way: the lay makes it (route_lanes.lift_walls)
    p_bench = strip(p_ring, LANES, os.path.join(tmp, 'bench.kicad_pcb'))
    with contextlib.redirect_stdout(io.StringIO()):
        ways, none = kw.find(p_bench, plan_of(ring, LANES), LANES, 'U1')
    check('3. kept_ways keeps the piece no way', not [w_ for w_ in ways if w_['ball'] == key], ways)

    # 4. an uncut pour
    p_u0, u0 = load(pour_board(closed=False), tmp, 'u0.kicad_pcb')
    p_u, u = load(pour_board(lanes=True, closed=False), tmp, 'u.kicad_pcb')
    cut = set()
    w = rb.walls_made(u0, u, ['U1'], full, full, project=p_u, pads=True, grid=False, pour=True, cut=cut)
    check('4. the ring\'s bottom open: nothing cut', key not in w and not cut, (w, cut))
    pad_u = next(p for p in u.footprints['U1'].pads if f'U1.{p.pad_number}' == key)
    check('4. ...no way asked', rb.pour_channel(u, pad_u, rb._fixed_nets(u, p_u, full), RUNG,
                                                {id(s): 'L' for s in u.segments if not s.locked}, full) is None)

    # 5. the grid's second pass
    p_g0, g0 = load(grid_board(OFF, lanes=False, spare=TIGHT, hall=True), tmp, 'g0.kicad_pcb')
    p_g, g = load(grid_board(OFF, spare=TIGHT, hall=True), tmp, 'g.kicad_pcb')
    lanes2 = ['LA', 'LB']
    raster = rb.walls_made(g0, g, ['U1'], lanes2, lanes2, project=p_g, pads=True, grid=False)
    grid = rb.walls_made(g0, g, ['U1'], lanes2, lanes2, project=p_g, pads=True)
    check('5. off the grid: the raster names nothing', 'U1.1' not in raster, raster)
    check('5. ...the grid walls the ball in', 'U1.1' in grid, grid)
    ball = g.footprints['U1'].pads[0]
    fixed_g = rb._fixed_nets(g, p_g, lanes2)
    soft_g = {id(s): g.nets[s.net_id].name for s in g.segments if g.nets[s.net_id].name in lanes2}
    far = [o for o in g.nets[ball.net_id].pads if o.component_ref != 'U1']
    spare = rb._grid_spare(g)
    check('5. the grid\'s spare: the screen margin on 0.1 mm', abs(spare - rb._screen_margin(0.1, rb.CAGE_STEP)) < 1e-9,
          spare)
    as_grid = rb.ball_channel(g, ball, fixed_g, RUNG, soft_g, far=far, spare=spare)
    as_raster = rb.ball_channel(g, ball, fixed_g, RUNG, soft_g)
    check('5. asked as the grid asks it: both lanes to move', as_grid is not None
          and sorted(rb.lanes_to_move(as_grid)) == lanes2, as_grid and as_grid['lanes'])
    check('5. ...to the rest of its net, not the view\'s edge', as_grid is not None and as_grid['end'] == 'net',
          as_grid and as_grid['end'])
    check('5. asked as before: no lane to move', as_raster is not None and not rb.lanes_to_move(as_raster),
          as_raster and as_raster['lanes'])
    p_gb = strip(p_g, lanes2, os.path.join(tmp, 'gbench.kicad_pcb'))
    with contextlib.redirect_stdout(io.StringIO()):
        ways, none = kw.find(p_gb, plan_of(g, lanes2), lanes2, 'U1')
    check('5. its way runs past the cage\'s view: the plan keeps none, left to the lay',
          not [w_ for w_ in ways if w_['ball'] == 'U1.1'] and any(k_ == 'U1.1' and 'left to the lay' in why_
                                                                  for k_, why_ in none), (ways, none))
    p_n0, n0 = load(grid_board(OFF, lanes=False, near=True, spare=TIGHT), tmp, 'n0.kicad_pcb')
    p_n, n_ = load(grid_board(OFF, near=True, spare=TIGHT), tmp, 'n.kicad_pcb')
    check('5. its net\'s pad inside the view: the grid walls it in too',
          'U1.1' in rb.walls_made(n0, n_, ['U1'], lanes2, lanes2, project=p_n, pads=True)
          and 'U1.1' not in rb.walls_made(n0, n_, ['U1'], lanes2, lanes2, project=p_n, pads=True, grid=False))
    p_nb = strip(p_n, lanes2, os.path.join(tmp, 'nbench.kicad_pcb'))
    with contextlib.redirect_stdout(io.StringIO()):
        ways, none = kw.find(p_nb, plan_of(n_, lanes2), lanes2, 'U1')
    wg = [w_ for w_ in ways if w_['ball'] == 'U1.1']
    check('5. ...its way inside the view: kept by the plan in its second pass', len(wg) == 1
          and wg[0].get('why') == 'grid', (ways, none))
    if wg:
        check('5. ...a grid\'s room wide', abs(wg[0]['tracks'][0]['width'] - round(TRACK + 2 * spare, 4)) < 1e-6,
              wg[0]['tracks'][0]['width'])
        check('5. ...said as the grid\'s', 'on the route grid' in kw.said(wg[0]), kw.said(wg[0]))

    # 6. a free ball
    p_f0, f0 = load(grid_board(16.3, lanes=False), tmp, 'f0.kicad_pcb')
    p_f, f_ = load(grid_board(16.3), tmp, 'f.kicad_pcb')
    check('6. the gap on a grid row: named by neither question',
          'U1.1' not in rb.walls_made(f0, f_, ['U1'], lanes2, lanes2, project=p_f, pads=True, grid=False)
          and 'U1.1' not in rb.walls_made(f0, f_, ['U1'], lanes2, lanes2, project=p_f, pads=True))
    p_fb = strip(p_f, lanes2, os.path.join(tmp, 'fbench.kicad_pcb'))
    with contextlib.redirect_stdout(io.StringIO()):
        ways, none = kw.find(p_fb, plan_of(f_, lanes2), lanes2, 'U1')
    check('6. ...no way kept', not [w_ for w_ in ways if w_['ball'] == 'U1.1'], ways)
finally:
    shutil.rmtree(tmp, ignore_errors=True)

# 7. where it is wired
src_lw = inspect.getsource(rl.lift_walls)
sel = src_lw[src_lw.index('    walls = rb.walls_made('):]
sel = sel[:sel.index('\n    rung =')]
check('7. lift_walls selects on the raster with `pour`', 'grid=False' in sel and 'pour=True' in sel, sel[-160:])
els = src_lw[src_lw.index('    def walls_elsewhere('):src_lw.index('    def cut_off(')]
check('7. ...its check asks `pour` too', 'pour=True' in els)
check('7. ...a cut ball answered by its piece\'s way, once a piece', "parted(k, pad, 'pour')" in src_lw
      and 'rb.pour_channel(' in src_lw and 'tried_' in src_lw)
check('7. ...a lane it crosses routed again off the layer or round, in no band where its band has no room, the other buses\' plans kept if they can be',
      "tries=((False, 0.0, True), (False, bd.TRACK + bd.CLEAR, True), (True, 0.0, True), *([(True, 0.0, False)] if planned()[0] else ()))" in src_lw)
check('7. ...the grid\'s balls asked a second time, the far way', 'answer(k, who, far_chan)' in src_lw
      and 'far=far_' in src_lw and 'spare=spare' in src_lw)
src_g = inspect.getsource(rb.board_grade)
check('7. the step\'s grade counts a plane ball its runs cut off its pour, with no way back, as walled',
      "plane_balls.get('cut')" in src_g and 'pour_cut_walled(' in src_g and 'pour_cut=' in src_g)
src_kw = inspect.getsource(kw.find)
check('7. kept_ways asks no pour question: a pour\'s way is the lay\'s', 'pour=' not in src_kw)

print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
sys.exit(1 if BAD else 0)
