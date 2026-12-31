#!/usr/bin/env python3
"""The far cage question is asked on the route step's own grids (awx/route_bus.py: _far_caged, _on_route_grid,
_shut_on_grid, _route_grid, _screen_edge_walls).

  python3 tests/test_622_far_cage_route_grid.py

A synthetic two-layer board: a ball on SIG inside a fixed net's square ring on both layers, the front ring's right
side parted by a gap a track fits through with 0.01 mm to spare either side, SIG's other pad 6 mm off. The board has
no fine-pitch part, so its route step routes on the 0.1 mm grid.
1. THE GRID: the gap's middle half-way between two rows of the route step's 0.1 mm grid and of its rescue's 0.025 mm
   one -- no point of either in the 0.02 mm band a track's centre may take: the far raster reads the ball FREE, the far
   question CAGED. The gap's middle on a grid row: FREE.
2. THE NET'S COPPER: the off-grid gap with the ball's own escape laid out through it: FREE (the route step starts from
   the net's copper).
3. THE SCREEN: with the screen and without it (its raster walled everywhere) the answers are the same; an open ball is
   answered without the route step's map (none built), the off-grid gap's ball is asked of it.
4. THE GRID'S RULE: _route_grid reads 0.1 here, and 0.05 on the same board with a 0.5 mm pitch ball array on it, where
   a gap with 0.04 mm to spare half-way between two 0.1 mm rows is a way.
5. THE BOARD'S EDGE: the ring's right side closed, its left side left out and its arms run 1 mm past the board's edge:
   the far raster (it has no edge) reads the ball FREE, the far question CAGED, asked of the map -- the screen walls
   off what is off the board.
6. THE BOX: the ring's top, bottom and left sides 5.5-6 mm off, past the far box (and the walls its map is given), on
   a board whose outline is not a rectangle (where the map stamps no edge at its window's side): CAGED, as on a
   rectangle -- the search stays in the box, as the raster's walk does.
7. A REMEDY'S SELECTION ASKS NO GRID QUESTION (_caged_on's and _far_caged's `grid`): the off-grid gap's ball, CAGED
   to the grade's question (_caged_on), is FREE to a selection's (grid False) -- the far raster's answer, no map
   built -- since no remedy's way, measured on the raster, adds a point of the grid.
9. THE RESCUE'S GRID: the same gap with 0.04 mm to spare on the 0.1 mm board: shut on the route grid, and FREE -- the
   route step's rescue retries the gap on its 0.025 mm grid and joins it. Read as walled in, such a pad, its net joined
   past every lane by the chain, sent its whole bus down a rung.
   a. ONLY IN THE RESCUE'S WINDOW: the way out a corridor whose door, as loose, stands 12 mm off, past the window
      net_rescue.gap_window gives the gap: CAGED, though the 0.025 mm grid has the way in a box that holds the door.
   b. ONLY WITHIN ITS BUDGET: the rescue's steps cut short of the way, the loose gap reads CAGED.
   c. THE WINDOW, THE GRID AND THE BUDGET ARE THE ROUTE STEP'S OWN: _attempt_edge calls the same gap_window, and what
      the budget is set to is what is asked.
10. NEAR THE BALL FIRST: on strewn walls and pads, each ball asked first round itself and its nearest far pad reads as it does
   asked of the whole box alone, to a grade and to a selection; some of them are answered there, some have their way
   farther out, some none; and on a board with a pad that asks more clearance than a map of a part of it knows of.
8. WHERE IT IS ASKED: every selection asks the raster alone (kept_ways.find, route_lanes.lift_walls' walls, the ends
   model's walled_on, the router step's ways_for, which hands a wall of the grid's alone on); every check asks the
   grid too (walls_elsewhere, lift_walls' `freed`, the field's lessons, the grade).
"""
import collections
import contextlib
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

import route_bus as rb  # noqa: E402
import obstacle_map  # noqa: E402
from kicad_parser import parse_kicad_pcb, is_immutable_copper  # noqa: E402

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
TRACK, VIA, CLEAR = 0.1, 0.25, 0.1
BX, BY, D, WF = 20.0, 16.35, 1.0, 0.1       # the ball, the ring's half side (its right side on the grid), its width
SPARE, LOOSE = 0.01, 0.04                       # room either side of a track's centre in the gap
OFF = BY + 0.0125       # (BY: half-way between two rows of the 0.1 mm grid; OFF: of the rescue's 0.025 mm one too)


def footprint(ref, x, y, pads):
    return (f'  (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 -3 0) (layer "F.SilkS") (uuid "{ref}-ref")\n'
            f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + '\n'.join(pads) + '\n  )')


def seg(x1, y1, x2, y2, net, layer='F.Cu', w=WF, uid='s'):
    return (f'  (segment (start {x1:.4f} {y1:.4f}) (end {x2:.4f} {y2:.4f}) (width {w}) (layer "{layer}") '
            f'(net {net}) (uuid "{uid}"))')


OCT = ('  (gr_poly (pts (xy 3 0) (xy 47 0) (xy 50 3) (xy 50 37) (xy 47 40) (xy 3 40) (xy 0 37) (xy 0 3)) '
       '(stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts") (uuid "edge"))')
NEAR = ('  (gr_rect (start 18.5 0) (end 50 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) '
        '(fill none) (uuid "edge"))')


def board(gap_y, escape=False, array=False, ring=None, left=True, edge=EDGE, spare=SPARE, door='right'):
    """the ring round the ball (`ring` its (x0, y0, x1, y1)), its front right side parted at `gap_y` (None: closed),
    its left side drawn where `left`; `escape`: SIG's own track out through it; `array`: a 4x4 ball array at a 0.5 mm
    pitch far off; `edge` the board's outline; `spare` the gap's room; `door` 'left': the left side parted instead"""
    half = spare + CLEAR + TRACK / 2           # the gap's half width to the copper of its two ends
    x0, y0, x1, y1 = ring or (BX - D, BY - D, BX + D, BY + D)
    items = [footprint('U1', BX, BY, ['    (pad "1" smd circle (at 0 0) (size 0.4 0.4) (layers "F.Cu" "F.Mask") '
                                      '(net 1 "SIG") (uuid "u1-p1"))']),
             footprint('R1', BX + 6, BY, ['    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") '
                                          '(net 1 "SIG") (uuid "r1-p1"))'])]
    for L in ('F.Cu', 'B.Cu'):
        t = L[0]
        items += [seg(x0, y0, x1, y0, 2, L, uid=f'{t}top'), seg(x0, y1, x1, y1, 2, L, uid=f'{t}bot')]
        if left and not (door == 'left' and L == 'F.Cu'):
            items.append(seg(x0, y0, x0, y1, 2, L, uid=f'{t}left'))
    if door == 'left':
        items.append(seg(x1, y0, x1, y1, 2, uid='Fr'))
    xd = x0 if door == 'left' else x1
    items += ([seg(xd, y0, xd, gap_y - half - WF / 2, 2, uid='Fd1'),
               seg(xd, gap_y + half + WF / 2, xd, y1, 2, uid='Fd2')]
              if gap_y is not None else [seg(x1, y0, x1, y1, 2, uid='Fr')]) + [seg(x1, y0, x1, y1, 2, 'B.Cu', uid='Br')]
    if escape:
        items += [seg(BX, BY, BX + 0.6, gap_y, 1, w=TRACK, uid='e1'),
                  seg(BX + 0.6, gap_y, BX + 2.5, gap_y, 1, w=TRACK, uid='e2')]
    if array:
        items.append(footprint('U9', 40, 30, [
            f'    (pad "{4 * i + j + 1}" smd circle (at {0.5 * j} {0.5 * i}) (size 0.25 0.25) (layers "F.Cu" "F.Mask") '
            f'(net 0 "") (uuid "u9-{4 * i + j}"))' for i in range(4) for j in range(4)]))
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(['', 'SIG', 'FENCE'])] + items + [edge]
    return HEAD + '\n' + '\n'.join(body) + '\n)\n'


def load(text, tmp, name):
    p = os.path.join(tmp, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(p)


MAPS = [0]
_build = obstacle_map.build_base_obstacle_map


def counting(*a, **k):
    MAPS[0] += 1
    return _build(*a, **k)


obstacle_map.build_base_obstacle_map = counting
_org = rb._on_route_grid


def ask(pcb, screen=True, walls=True, reach=None):
    """(the far raster's answer, the far question's, maps built) for the ball; `walls` False: the ring no wall; `reach`:
    the box is to hold it too"""
    ball = pcb.footprints['U1'].pads[0]
    fixed = {i for i, nn in pcb.nets.items() if nn.name == 'FENCE'} if walls else set()
    a = rb._CageCrop(pcb, lambda o: o.net_id in fixed or is_immutable_copper(o))
    to = [p for p in pcb.nets[ball.net_id].pads if p.component_ref != 'U1']
    keep = rb._screen_edge_walls
    if not screen:
        rb._screen_edge_walls = lambda a_, b_, f_, t_: [((1 << len(a_.layers)) - 1, [
            (b_[0] - f_, b_[1] - f_), (b_[2] + f_, b_[1] - f_), (b_[2] + f_, b_[3] + f_),
            (b_[0] - f_, b_[3] + f_)], [])]
    raster = rb._far_caged(a, [ball], (TRACK, VIA, CLEAR), to, reach, grid=False)
    MAPS[0] = 0
    try:
        got = rb._far_caged(a, [ball], (TRACK, VIA, CLEAR), to, reach)
    finally:
        rb._screen_edge_walls = keep
    return bool(raster[0]), bool(got[0]), MAPS[0]


tmp = tempfile.mkdtemp()
try:
    off = load(board(OFF), tmp, 'off.kicad_pcb')
    on = load(board(16.3), tmp, 'on.kicad_pcb')
    esc = load(board(OFF, escape=True), tmp, 'esc.kicad_pcb')
    arr = load(board(BY, array=True, spare=LOOSE), tmp, 'arr.kicad_pcb')
    check('4. the board routes on 0.1 mm', abs(rb._route_grid(off) - 0.1) < 1e-9, rb._route_grid(off))
    check('4. with a 0.5 mm pitch ball array on it, on 0.05 mm', abs(rb._route_grid(arr) - 0.05) < 1e-9,
          rb._route_grid(arr))
    r, g, maps = ask(off)
    check('1. off the grid: the far raster reads the ball FREE', r is False, r)
    check('1. off the grid: the far question reads it CAGED', g is True, g)
    check('3. ... asked of the route step\'s map', maps >= 1, maps)
    check('3. ... the same without the screen', ask(off, screen=False)[1] is True)
    r, g, maps = ask(on)
    check('1. the gap\'s middle on a grid row: FREE', r is False and g is False, (r, g))
    check('3. ... the same without the screen', ask(on, screen=False)[1] is False)
    r, g, maps = ask(esc)
    check('2. off the grid with the ball\'s own escape out through the gap: FREE', g is False, g)
    check('3. ... the same without the screen', ask(esc, screen=False)[1] is False)
    r, g, maps = ask(arr)
    check('4. on 0.05 mm the loose gap off the 0.1 mm grid is a way: FREE', g is False, g)
    r, g, maps = ask(load(board(None, ring=(17.5, BY - D, BX + D, BY + D), left=False, edge=NEAR), tmp,
                          'edge.kicad_pcb'))
    check('5. walled in against the board\'s edge: the far raster reads the ball FREE', r is False, r)
    check('5. ... the far question CAGED, asked of the map', g is True and maps >= 1, (g, maps))
    far = (BX - 6.0, BY - 5.5, BX + D, BY + 5.5)
    for nm, edge in (('a rectangle', EDGE), ('not a rectangle', OCT)):
        r, g, maps = ask(load(board(OFF, ring=far, edge=edge), tmp, 'box.kicad_pcb'))
        check(f'6. the ring past the far box, an outline {nm}: the far raster reads FREE', r is False, r)
        check(f'6. ... the far question CAGED', g is True, g)
    r, g, maps = ask(off, walls=False)                  # (the ring copper a later step may take up: no wall)
    check('3. an open ball: FREE, no map built', g is False and maps == 0, (g, maps))

    # 9. the rescue's grid, window and budget
    import inspect
    import net_rescue
    import routing_defaults
    rung = (TRACK, VIA, CLEAR)

    def shut(pcb, g_, box):
        """whether the route step's search is shut in on the grid `g_` in `box`"""
        a = rb._CageCrop(pcb, lambda o: pcb.nets[o.net_id].name == 'FENCE')
        return rb._shut_on_grid(a, [pcb.footprints['U1'].pads[0]], rung, pcb.footprints['R1'].pads, [0], g_, box) == [0]
    loose = load(board(BY, spare=LOOSE), tmp, 'loose.kicad_pcb')
    check('9. LIVENESS: the loose gap is shut on the route grid', shut(loose, 0.1, (BX - 5, BY - 5, BX + 11, BY + 5)))
    r, g, maps = ask(loose)
    check('9. ... and FREE: the rescue\'s grid has a way', r is False and g is False, (r, g))
    check('9. ... to the grade\'s question too', rb._caged_on(
        loose, {'U1': ['1']}, {i for i, nn in loose.nets.items() if nn.name == 'FENCE'}, rung) == [])
    hall = load(board(BY, ring=(BX - 12, BY - D, BX + D, BY + D), spare=LOOSE, door='left'), tmp, 'hall.kicad_pcb')
    all_ = (BX - 16, BY - 6, BX + 10, BY + 6)
    check('9a. LIVENESS: the far door is a way on the rescue\'s grid in a box that holds it', not shut(hall, 0.025, all_))
    r, g, maps = ask(hall, reach=all_)
    check('9a. the door past the rescue\'s window: the far raster reads FREE', r is False, r)
    check('9a. ... the far question CAGED', g is True, g)
    keep = routing_defaults.RESCUE_MAX_ITERATIONS
    routing_defaults.RESCUE_MAX_ITERATIONS = 50
    try:
        got = ask(loose)[1]
    finally:
        routing_defaults.RESCUE_MAX_ITERATIONS = keep
    check('9b. the rescue\'s budget cut short of the way: CAGED', got is True, got)
    check('9c. the rescue asks its gaps in the same window', 'gap_window(gap, config, fit_gap)' in
          inspect.getsource(net_rescue._attempt_edge) and 'gap_window(gap' in inspect.getsource(_org))

    # 7. a remedy's selection: the raster alone
    fence = {i for i, nn in off.nets.items() if nn.name == 'FENCE'}
    graded = rb._caged_on(off, {'U1': ['1']}, fence, rung)
    MAPS[0] = 0
    chosen = rb._caged_on(off, {'U1': ['1']}, fence, rung, grid=False)
    check('7. the off-grid gap\'s ball: CAGED to the grade\'s question', graded == ['U1.1'], graded)
    check('7. ...FREE to a selection\'s (the far raster\'s answer), no map built', chosen == [] and MAPS[0] == 0,
          (chosen, MAPS[0]))
    a_ = rb._CageCrop(off, lambda o: o.net_id in fence or is_immutable_copper(o))
    to_ = [p for p in off.nets[1].pads if p.component_ref != 'U1']
    check('7. _far_caged with no grid: the raster\'s answer',
          [bool(c_) for c_ in rb._far_caged(a_, [off.footprints['U1'].pads[0]], rung, to_, grid=False)] == [False])

    # 10. near the ball first
    import random
    rng, kinds, wrong = random.Random(7), collections.Counter(), []
    asked, whole = [], []
    ask_grid, keep = rb._shut_on_grid, rb.SCREEN_NEAR
    rb._shut_on_grid = lambda a, balls, rung_, to, ask_, g_, box, steps=None: (asked.append(box), ask_grid(a, balls, rung_, to, ask_, g_, box, steps))[1]
    for turn in range(40):
        items = [footprint('U1', 10, 20, [f'    (pad "{i}" smd circle (at {0.8 * (i % 3)} {0.8 * (i // 3)}) (size 0.4 0.4) (layers "F.Cu" "F.Mask") '
                                          f'(net {1 if i in (0, 4, 8) else 2} "") (uuid "u{i}"))' for i in range(9)]),
                 *(footprint(f'R{j}', rng.uniform(13, 22), rng.uniform(12, 30), [
                     '    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") (net 1 "SIG") (uuid "r"))']) for j in range(2))]
        for i in range(60):
            x, y, d = rng.uniform(7, 24), rng.uniform(10, 32), rng.choice(((0, 1), (1, 0), (1, 1), (1, -1)))
            n_ = rng.uniform(0.5, 3)
            items.append(seg(x, y, x + d[0] * n_, y + d[1] * n_, 2, rng.choice(('F.Cu', 'B.Cu')), uid=f's{i}'))
        r_, side = rng.uniform(1.6, 5), rng.randrange(6)                    # (a fence round the array, a door in one of its sides, or none)
        for L in ('F.Cu', 'B.Cu'):
            for k_, (dx, dy) in enumerate(((1, 0), (0, 1), (-1, 0), (0, -1))):
                at_, wide = rng.uniform(-r_ + 0.6, r_ - 0.6), rng.choice((0.13, 0.17, 0.3)) if L == 'F.Cu' and k_ == side else 0.0
                for lo_, hi_ in ((-r_, at_ - wide - WF / 2), (at_ + wide + WF / 2, r_)) if wide else ((-r_, r_),):
                    items.append(seg(10.8 + dx * r_ - dy * lo_, 20.8 + dy * r_ + dx * lo_, 10.8 + dx * r_ - dy * hi_, 20.8 + dy * r_ + dx * hi_, 2, L, uid='r'))
        pcb = load(HEAD + '\n' + '\n'.join([f'  (net {i} "{nm}")' for i, nm in enumerate(['', 'SIG', 'FENCE'])] + items + [EDGE]) + '\n)\n', tmp, f'n{turn}.kicad_pcb')
        a_ = rb._CageCrop(pcb, lambda o: o.net_id == 2)
        balls = [q for q in pcb.footprints['U1'].pads if q.net_id == 1]
        to_ = [q for q in pcb.nets[1].pads if q.component_ref != 'U1']
        for grid in (True, False):
            asked.clear()
            got = rb._far_caged(a_, balls, rung, to_, grid=grid)
            rb.SCREEN_NEAR = 1e3
            want = rb._far_caged(a_, balls, rung, to_, grid=grid)
            rb.SCREEN_NEAR = keep
            wrong += [(turn, grid, got, want)] if got != want else []
            if grid:
                near_ = [b for b in asked if b[2] - b[0] < 14]
                kinds.update('none' if c_ else 'a way' for c_ in want)
                kinds['the map asked near'] += bool(near_)
                kinds['...and of the whole box'] += bool(near_) and len(near_) < len(asked)
    rb._shut_on_grid = ask_grid
    check('10. near the ball first: as the whole box alone answers', not wrong, wrong[:3])
    far_ = board(BY, array=True, spare=LOOSE).replace(EDGE, footprint('H1', BX + 2, BY - 6.2, [
        '    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") (net 2 "FENCE") (clearance 7) (uuid "h"))']) + '\n' + EDGE)
    check('10. a pad that asks more clearance than a map of a part of the board knows of: CAGED', ask(load(far_, tmp, 'far.kicad_pcb'))[1] is True)
    check('10. ...ways, none, and maps of both', all(kinds[k] > 3 for k in ('none', 'a way', 'the map asked near', '...and of the whole box')), dict(kinds))
finally:
    shutil.rmtree(tmp, ignore_errors=True)

# 8. where the grid is asked
import inspect  # noqa: E402
import kept_ways as kw  # noqa: E402
import route_lanes as rl  # noqa: E402
import group_ends as ge  # noqa: E402
src_kw = inspect.getsource(kw.find)
check('8. kept_ways.find selects on the raster',
      'rb.walls_made(pcb, board, refs, full, full, project=bench, pads=True, grid=False' in src_kw)
src_lw = inspect.getsource(rl.lift_walls)
sel = src_lw[src_lw.index('    walls = rb.walls_made('):]
sel = sel[:sel.index('\n    rung =')]
els = src_lw[src_lw.index('    def walls_elsewhere('):src_lw.index('    def parted(')]
check('8. lift_walls selects on the raster ...', 'grid=False' in sel, sel[-120:])
check('8. ...and its checks ask the grid: walls_elsewhere, freed',
      'grid=' not in els and 'freed = ok_ and not rb._caged_on(' in src_lw
      and all('grid=' not in ln for ln in src_lw.splitlines() if 'freed = ok_ and not rb._caged_on(' in ln))
src_wo = inspect.getsource(ge.walled_on)
check('8. the ends\' walled_on selects on the raster', src_wo.count('grid=False') == 2,
      src_wo.count('grid=False'))
src_fw = inspect.getsource(ge.field_walls)
check('8. ...the field\'s lessons\' own test asks the grid',
      'drop=gone, far=far):' in src_fw and 'grid=False' not in src_fw)
src_rb = inspect.getsource(rb)
wf = src_rb[src_rb.index('    def ways_for('):src_rb.index('    def boxed_ways(')]
check('8. the router step\'s ways_for hands a wall of the grid\'s alone on, before a way is sought',
      'grid=False' in wf and 'grid_.append(k_)' in wf
      and wf.index('grid_.append(k_)') < wf.index('ball_channel(po, pad'))
check('8. ...said in the round\'s line', "walled on the route grid alone -- handed on' if grid_w" in src_rb)
src_wg = inspect.getsource(rb.walled_grade)
check('8. the grade asks the grid', 'grid=' not in src_wg)
print(f'{N[0] - len(BAD)}/{N[0]} passed')
sys.exit(1 if BAD else 0)
