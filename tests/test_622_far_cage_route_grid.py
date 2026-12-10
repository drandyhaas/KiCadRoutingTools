#!/usr/bin/env python3
"""The far cage question is asked on the route step's own grid (awx/route_bus.py: _far_caged, _on_route_grid,
_route_grid, _screen_edge_walls).

  python3 tests/test_622_far_cage_route_grid.py

A synthetic two-layer board: a ball on SIG inside a fixed net's square ring on both layers, the front ring's right
side parted by a gap a track fits through with 0.04 mm to spare either side, SIG's other pad 6 mm off. The board has
no fine-pitch part, so its route step routes on the 0.1 mm grid.
1. THE GRID: the gap's middle half-way between two grid rows -- no grid point in the 0.08 mm band a track's centre
   may take: the far raster reads the ball FREE, the far question CAGED. The gap's middle on a grid row: FREE.
2. THE NET'S COPPER: the off-grid gap with the ball's own escape laid out through it: FREE (the route step starts from
   the net's copper).
3. THE SCREEN: with the screen and without it (its raster walled everywhere) the answers are the same; an open ball is
   answered without the route step's map (none built), the off-grid gap's ball is asked of it.
4. THE GRID'S RULE: _route_grid reads 0.1 here, and 0.05 on the same board with a 0.5 mm pitch ball array on it.
5. THE BOARD'S EDGE: the ring's right side closed, its left side left out and its arms run 1 mm past the board's edge:
   the far raster (it has no edge) reads the ball FREE, the far question CAGED, asked of the map -- the screen walls
   off what is off the board.
6. THE BOX: the ring's top, bottom and left sides 5.5-6 mm off, past the far box (and the walls its map is given), on
   a board whose outline is not a rectangle (where the map stamps no edge at its window's side): CAGED, as on a
   rectangle -- the search stays in the box, as the raster's walk does.
7. A REMEDY'S SELECTION ASKS NO GRID QUESTION (_caged_on's and _far_caged's `grid`): the off-grid gap's ball, CAGED
   to the grade's question (_caged_on), is FREE to a selection's (grid False) -- the far raster's answer, no map
   built -- since no remedy's way, measured on the raster, adds a point of the grid.
8. WHERE IT IS ASKED: every selection asks the raster alone (kept_ways.find, route_lanes.lift_walls' walls, the ends
   model's walled_on, the router step's ways_for, which hands a wall of the grid's alone on); every check asks the
   grid too (walls_elsewhere, lift_walls' `freed`, the field's lessons, the grade).
"""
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
SPARE = 0.04                                   # room either side of a track's centre in the gap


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


def board(gap_y, escape=False, array=False, ring=None, left=True, edge=EDGE):
    """the ring round the ball (`ring` its (x0, y0, x1, y1)), its front right side parted at `gap_y` (None: closed),
    its left side drawn where `left`; `escape`: SIG's own track out through it; `array`: a 4x4 ball array at a 0.5 mm
    pitch far off; `edge` the board's outline"""
    half = SPARE + CLEAR + TRACK / 2           # the gap's half width to the copper of its two ends
    x0, y0, x1, y1 = ring or (BX - D, BY - D, BX + D, BY + D)
    items = [footprint('U1', BX, BY, ['    (pad "1" smd circle (at 0 0) (size 0.4 0.4) (layers "F.Cu" "F.Mask") '
                                      '(net 1 "SIG") (uuid "u1-p1"))']),
             footprint('R1', BX + 6, BY, ['    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") '
                                          '(net 1 "SIG") (uuid "r1-p1"))'])]
    for L in ('F.Cu', 'B.Cu'):
        t = L[0]
        items += [seg(x0, y0, x1, y0, 2, L, uid=f'{t}top'), seg(x0, y1, x1, y1, 2, L, uid=f'{t}bot')]
        if left:
            items.append(seg(x0, y0, x0, y1, 2, L, uid=f'{t}left'))
    items += ([seg(x1, y0, x1, gap_y - half - WF / 2, 2, uid='Fr1'),
               seg(x1, gap_y + half + WF / 2, x1, y1, 2, uid='Fr2')]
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
_raster = []
_org = rb._on_route_grid


def spy(a, balls, rung, to, view, caged, args):
    _raster.append(list(caged))
    return _org(a, balls, rung, to, view, caged, args)


rb._on_route_grid = spy


def ask(pcb, screen=True, walls=True):
    """(the far raster's answer, the far question's, maps built) for the ball; `walls` False: the ring no wall"""
    ball = pcb.footprints['U1'].pads[0]
    fixed = {i for i, nn in pcb.nets.items() if nn.name == 'FENCE'} if walls else set()
    a = rb._CageCrop(pcb, lambda o: o.net_id in fixed or is_immutable_copper(o))
    to = [p for p in pcb.nets[ball.net_id].pads if p.component_ref != 'U1']
    keep = rb._screen_edge_walls
    if not screen:
        rb._screen_edge_walls = lambda a_, b_, f_, t_: [((1 << len(a_.layers)) - 1, [
            (b_[0] - f_, b_[1] - f_), (b_[2] + f_, b_[1] - f_), (b_[2] + f_, b_[3] + f_),
            (b_[0] - f_, b_[3] + f_)], [])]
    del _raster[:]
    MAPS[0] = 0
    try:
        got = rb._far_caged(a, [ball], (TRACK, VIA, CLEAR), to)
    finally:
        rb._screen_edge_walls = keep
    return bool(_raster[0][0]), bool(got[0]), MAPS[0]


tmp = tempfile.mkdtemp()
try:
    off = load(board(BY), tmp, 'off.kicad_pcb')          # (BY: half-way between the 0.1 mm grid's rows)
    on = load(board(16.3), tmp, 'on.kicad_pcb')
    esc = load(board(BY, escape=True), tmp, 'esc.kicad_pcb')
    arr = load(board(BY, array=True), tmp, 'arr.kicad_pcb')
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
    check('4. on 0.05 mm the off-grid gap is a way: FREE', g is False, g)
    r, g, maps = ask(load(board(None, ring=(17.5, BY - D, BX + D, BY + D), left=False, edge=NEAR), tmp,
                          'edge.kicad_pcb'))
    check('5. walled in against the board\'s edge: the far raster reads the ball FREE', r is False, r)
    check('5. ... the far question CAGED, asked of the map', g is True and maps >= 1, (g, maps))
    far = (BX - 6.0, BY - 5.5, BX + D, BY + 5.5)
    for nm, edge in (('a rectangle', EDGE), ('not a rectangle', OCT)):
        r, g, maps = ask(load(board(BY, ring=far, edge=edge), tmp, 'box.kicad_pcb'))
        check(f'6. the ring past the far box, an outline {nm}: the far raster reads FREE', r is False, r)
        check(f'6. ... the far question CAGED', g is True, g)
    r, g, maps = ask(off, walls=False)                  # (the ring copper a later step may take up: no wall)
    check('3. an open ball: FREE, no map built', g is False and maps == 0, (g, maps))

    # 7. a remedy's selection: the raster alone
    fence = {i for i, nn in off.nets.items() if nn.name == 'FENCE'}
    rung = (TRACK, VIA, CLEAR)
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
finally:
    shutil.rmtree(tmp, ignore_errors=True)

# 8. where the grid is asked
import inspect  # noqa: E402
import kept_ways as kw  # noqa: E402
import route_lanes as rl  # noqa: E402
import group_ends as ge  # noqa: E402
src_kw = inspect.getsource(kw.find)
check('8. kept_ways.find selects on the raster',
      'rb.walls_made(pcb, board, refs, full, full, project=bench, pads=True, grid=False)' in src_kw)
src_lw = inspect.getsource(rl.lift_walls)
sel = src_lw[src_lw.index('    walls = rb.walls_made('):]
sel = sel[:sel.index('\n    rung =')]
els = src_lw[src_lw.index('    def walls_elsewhere('):src_lw.index('    def parted(')]
check('8. lift_walls selects on the raster ...', 'grid=False' in sel, sel[-120:])
check('8. ...and its checks ask the grid: walls_elsewhere, freed',
      'grid=' not in els and 'freed = ok_ and not rb._caged_on(' in src_lw
      and all('grid=' not in ln for ln in src_lw.splitlines() if 'freed = ok_ and not rb._caged_on(' in ln))
src_wo = inspect.getsource(ge.walled_on)
check('8. the ends model\'s walled_on selects on the raster', src_wo.count('grid=False') == 2,
      src_wo.count('grid=False'))
src_fw = inspect.getsource(ge.field_walls)
check('8. ...the field\'s lessons\' own test asks the grid',
      'drop=gone):' in src_fw and 'grid=False' not in src_fw)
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
