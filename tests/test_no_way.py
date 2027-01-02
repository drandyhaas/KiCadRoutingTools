#!/usr/bin/env python3
"""Before the autorouter routes the board once more it asks whether a net still open has a way at all (ways_on.no_way).

  python3 tests/test_no_way.py

A designer sets a resistor into the no-tracks area of a radio module's antenna, a pair runs past both ends of a pin: such a net stays open
whatever is routed first, and the route step ran up to eight passes over the whole board for it. On small made-up boards:

1. A POCKET: a pad shut in by what no pass moves -- protected copper, locked copper, a net with a pour, a keep-out -- has no way; the same
   walls of an ordinary net are none, a later pass may lay them elsewhere; a stub in the pocket is of its pad's piece; a gap in the wall is
   a way;
2. THE FINER GRID has the last word: a via that fits only off the run's grid is a way, one that fits nowhere is not;
2b. TWO ROOMS with a wall across the whole board between them never meet, however large they are: copper no pass moves on every layer, or a
   slot; not where one layer is left, a gap is in the wall on either grid, or a pass may move the wall. Of a net with a pour it is not
   asked;
3. WHAT IS NO WALL TO THE NET: what its own part draws round its pad;
4. A POUR: the pads it joins are one piece, one it does not reach is asked;
4b. WHERE A SEARCH ENDS TOO SOON TO TELL, the pads are taken for joined, but not one that stands in a pocket of its own: of a ground with a
   hundred loose pads "it has a way" was said of all, two in a no-tracks area with them, and eight passes were run for these;
5. THE WORDS: the area a pad stands in, by its part or its name; else the walls, those that close the most first, a few of them;
6. A BOARD FILE: the nets asked for alone, each with why; by the board's own rules where the run keeps them (#2244), its holes too;
6b. ...WITH RULES OF ITS OWN (#865), which bind a net while it is asked, as they do while it routes: one that may have no via, with pads on
   two layers and nothing of its own between them, has no way; with a drilled pad it has; one kept off a layer, or an area, none out of it;
   nor one whose pad stands nearer to a part than that part's rule lets it come;
7. THE ROUTE PASSES stop where no open net has a way, and go on while one has; asked of the board the step starts from, at its finest sizes;
   with --finish before the first pass; a question that fails stops nothing; no net is asked twice. A net with a pad that nothing reaches
   may have others apart: the passes go on for those. Nor is every net routed again at finer sizes where the pass from the best board has
   joined all that has a way (ten minutes of one board's hour went into that);
8. THE SUPPLIES' STEP asks for no net once more of which such pads alone are left, nor takes another start's board through it.
"""
import contextlib
import io
import json
import os
import sys
import tempfile
from dataclasses import replace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import autoroute as AP  # noqa: E402
import fab_tiers  # noqa: E402
import ways_on as WO  # noqa: E402
from kicad_parser import BoardInfo, Footprint, Net, Pad, PCBData, Segment, Via, Zone, parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

BAD, N = [], [0]
F, B = 'F.Cu', 'B.Cu'
NAMES = {0: '', 1: 'ASKED', 2: 'WALL', 3: 'LEFT', 4: 'RIGHT'}


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def pad(ref, x, y, net, number='1', layers=(F,), drill=0.0, size=(0.15, 0.15)):
    return Pad(component_ref=ref, pad_number=number, global_x=x, global_y=y, local_x=0, local_y=0, size_x=size[0], size_y=size[1], shape='rect',
               layers=list(layers), net_id=net, net_name=NAMES[net], drill=drill, pad_type='thru_hole' if drill else 'smd')


def ring(x, y, r, net, layer=F, gap=0.0, **kw):
    """four tracks round (x, y), its east side open by `gap`"""
    at = [(x - r, y - r, x + r, y - r), (x - r, y + r, x + r, y + r), (x - r, y - r, x - r, y + r)]
    at += [(x + r, y - r, x + r, y - gap / 2), (x + r, y + gap / 2, x + r, y + r)] if gap else [(x + r, y - r, x + r, y + r)]
    return [Segment(*a, 0.1, layer, net, **kw) for a in at]


def board(segments=(), vias=(), more=(), zones=(), keepouts=(), protected=()):
    """net 1 on U1.1 at (5, 5) and, far off, on J1.1"""
    pads = [pad('U1', 5, 5, 1), pad('J1', 15, 15, 1), pad('J2', 2, 17, 2), pad('J2', 4, 17, 2, '2'), *more]
    by, nets, parts = {}, {n: Net(n, name) for n, name in NAMES.items()}, {}
    for p in pads:
        by.setdefault(p.net_id, []).append(p)
        nets[p.net_id].pads.append(p)
        parts.setdefault(p.component_ref, Footprint(p.component_ref, 'made:up', p.global_x, p.global_y, 0.0, F)).pads.append(p)
    info = BoardInfo(layers={0: F, 31: B}, copper_layers=[F, B], board_bounds=(0, 0, 20, 20), board_outline=[(0, 0), (20, 0), (20, 20), (0, 20)],
                     keepouts=list(keepouts))
    pcb = PCBData(board_info=info, nets=nets, footprints=parts, vias=list(vias), segments=list(segments), pads_by_net=by, zones=list(zones))
    pcb._protection_map_memo = {NAMES[n]: 'pair' for n in protected}
    return pcb


def asked(pcb, net=1, grid=0.1, edge=0.0):
    """(the pads of its pieces in a pocket, what is said of them)"""
    ways, shut, _rooms = last_word(pcb, net, grid, edge)
    return [[f'{q.component_ref}.{q.pad_number}' for q, _on in p.pads] for p, _closed in shut], [WO._said(*WO.walls(ways, net, p, closed)) for p, closed in shut]


def rooms(pcb, net=1, grid=0.1, edge=0.0):
    """(a pad in each of two rooms that never meet, what stands between), None where there are none"""
    ways, shut, got = last_word(pcb, net, grid, edge)
    return ('a pocket', shut) if shut else got and ({got[k].pads[0][0].component_ref for k in (0, 1)}, WO.walls(ways, net, got[0], got[2] or [])[1])


def last_word(pcb, net, grid, edge):
    c = GridRouteConfig()
    c.layers, c.grid_step, c.track_width, c.clearance, c.via_size, c.via_drill, c.board_edge_clearance = [F, B], grid, 0.1, 0.1, 0.45, 0.2, edge
    ways = WO.WaysOn(pcb, c)
    return ways, *ways.good.last_word(net)


def area(x0, y0, x1, y1, layers=(F, B), **kw):
    return dict(polygon=[(x0, y0), (x1, y0), (x1, y1), (x0, y1)], holes=[], layers=set(layers), tracks_allowed=False, vias_allowed=False,
                copper_pour_allowed=False, **{'owner': '', 'name': '', **kw})


# ---- 1  (the ring stands so near its pad that no via of the finest size fits in it)
R = 0.24
check('1. nothing round it: no pocket', asked(board()) == ([], []), asked(board()))
its, words = asked(board(ring(5, 5, R, 2), protected=[2]))
check('1. a protected net round the pad: a pocket', its == [['U1.1']], its)
check('1. ...of an ordinary net: none', asked(board(ring(5, 5, R, 2)))[0] == [])
check('1. ...locked: a pocket', asked(board(ring(5, 5, R, 2, locked=True)))[0] == [['U1.1']])
check('1. ...of a net with a pour: a pocket', asked(board(ring(5, 5, R, 2), zones=[Zone(2, 'WALL', B, [(1, 16), (6, 16), (6, 19), (1, 19)])]))[0] == [['U1.1']])
check('1. ...with a gap a track goes through: none', asked(board(ring(5, 5, 0.6, 2, gap=0.5), protected=[2]))[0] == [])
check('1. ...wide enough for a via: none', asked(board(ring(5, 5, 0.6, 2), protected=[2]))[0] == [])
two = asked(board([*ring(5, 5, R, 2), *ring(15, 15, R, 2)], protected=[2]))
check('1. both ends of the net in pockets: both', two[0] == [['U1.1'], ['J1.1']], two[0])
stub = asked(board([Segment(5, 5, 5.1, 5, 0.1, F, 1), *ring(5, 5, R, 2)], protected=[2]))
check('1. a stub in the pocket with its pad: the same pocket', stub[0] == [['U1.1']], stub[0])

# ---- 2  (a pin between two of its row, shut at both its ends on its layer: out by a via in the pin alone. The row stands 0.03 off the grid)
def row(pitch):                                                              # noqa: E302
    pins = [pad('U1', 8.03 + k * pitch, 8, n, str(k + 5), size=(0.23, 0.66)) for k, n in ((-1, 3), (0, 1), (1, 4))]
    return board([Segment(6, 8 + y, 10, 8 + y, 0.1, F, 2) for y in (-0.55, 0.55)], more=[*pins, pad('J3', 12, 3, 3), pad('J3', 14, 3, 4, '2')], protected=[2])


check('2. a via fits between the pins, off the run\'s grid alone: a way', asked(row(0.40))[0] == [], asked(row(0.40)))
near = asked(row(0.34))
check('2. ...pins closer still: none', near[0] == [['U1.5']], near[0])

# ---- 2b  (net 1's pads stand at (5, 5) and (15, 15): the wall runs from edge to edge between them)
across = lambda *layers, gap=0.0, at=9.0, **kw: [Segment(*a, 0.3, L, 2, **kw) for L in layers                                          # noqa: E731
                                                 for a in ([(-0.2, 10, at, 10), (at + gap, 10, 20.2, 10)] if gap else [(-0.2, 10, 20.2, 10)])]
r = rooms(board(across(F, B), protected=[2]))
check('2b. a wall of protected copper across the board on both layers: two rooms', r == ({'U1', 'J1'}, 'WALL (protected)'), r)
check('2b. ...on one of them: none', rooms(board(across(F), protected=[2])) is None)
check('2b. ...of an ordinary net: none', rooms(board(across(F, B))) is None)
check('2b. ...with a gap a track goes through: none', rooms(board(across(F, B, gap=0.9), protected=[2])) is None)
for gap, way in ((0.60, True), (0.56, False)):          # (0.3 for the wall's own ends, 0.269 for the finest track with its clearance on both sides)
    r = rooms(board(across(F, B, gap=gap, at=9.05), protected=[2]))
    check(f"2b. ...a gap of {gap} between the wall's middles, half a step off the run's grid: {'a way on the finer one' if way else 'none'}", (r is None) == way, r)
slot = board()
slot.board_info.board_cutouts = [[(-1, 9.5), (21, 9.5), (21, 10.5), (-1, 10.5)]]
r = rooms(slot, edge=0.3)
check('2b. a slot across the board', r == ({'U1', 'J1'}, "the board's edge"), r)
kept, WO.FAR, WO.ROOM = (WO.FAR, WO.ROOM), 6000, 7000
r = rooms(board(across(F, B), protected=[2]))
WO.FAR, WO.ROOM = kept
check('2b. ...two rooms too large to be searched through: told all the same, not what closes them', r == ({'U1', 'J1'}, ''), r)
r = rooms(board(across(F, B), zones=[Zone(1, 'ASKED', B, [(2, 2), (8, 2), (8, 8), (2, 8)])], protected=[2]))
check('2b. not asked of a net with a pour', r is None, r)
few, many = [(3, y, 0) for y in range(9)], [(5, y, 0) for y in range(4, 6)] + [(9, 0, 1)]
check('2b. the closed cells where two rooms come nearest', sorted(WO._nearest(few, many)) == [(3, y, 0) for y in range(2, 8)], sorted(WO._nearest(few, many)))

# ---- 3
own = board(ring(5, 5, 0.1, 0, graphic=True, owner_ref='U1'))
check('3. what its own part draws on the pad\'s edge is no wall', asked(own)[0] == [], asked(own))
other = board(ring(5, 5, R, 0, graphic=True, owner_ref='U9'))
check('3. ...what another part draws is', asked(other)[0] == [['U1.1']] and asked(other)[1] == ['is walled in by the drawn copper of U9'], asked(other))

# ---- 4
poured = [Zone(1, 'ASKED', B, [(8, 8), (18, 8), (18, 18), (8, 18)])]
tht = [pad('J5', 10, 10, 1, layers=('*.Cu',), drill=0.4, size=(0.8, 0.8)), pad('J6', 12, 16, 1, layers=('*.Cu',), drill=0.4, size=(0.8, 0.8))]
p4 = board(ring(5, 5, R, 2), more=tht, zones=poured, protected=[2])
c4 = GridRouteConfig()
c4.layers, c4.grid_step = [F, B], 0.1
pieces = WO.WaysOn(p4, c4).pieces(1)
check('4. the pads a pour joins are one piece', sorted(len(p.pads) for p in pieces) == [1, 1, 2], [[q.component_ref for q, _on in p.pads] for p in pieces])
check('4. ...one shut away from it is named', asked(p4)[0] == [['U1.1']], asked(p4)[0])


# ---- 4b  (a search that sees 90 cells is not yet at J3, 100 of them from U1: too far to tell)
def together(pcb, good=False):
    """the pads that can still meet on the board as it stands, a search told to end early"""
    kept, WO.LOOK, WO.FAR = (WO.LOOK, WO.FAR), 60, 90
    try:
        return sorted(sorted(q.component_ref for p in g for q, _on in p.pads) for g in WO.WaysOn(pcb, replace(c4, track_width=0.1, clearance=0.1, via_size=0.45, via_drill=0.2)).apart(1, good=good))
    finally:
        WO.LOOK, WO.FAR = kept


third = [pad('J3', 15, 5, 1)]
check('4b. pads too far apart for a search to tell are taken for joined', together(board(more=third)) == [['J1', 'J3', 'U1']], together(board(more=third)))
for what, stays in (('that no pass moves', [2]), ('of an ordinary net, on the board as it stands', [])):
    got = together(board(ring(15, 15, R, 2), more=third, protected=stays))
    check(f'4b. ...but for one in a pocket of its own, its walls copper {what}', got == [['J1'], ['J3', 'U1']], got)
got = together(board(ring(15, 15, R, 2), more=third), good=True)
check('4b. ...past what no pass moves walls that one may move are none', got == [['J1', 'J3', 'U1']], got)

# ---- 5
check('5. walls: the net and why it stays', words == ['is walled in by WALL (protected)'], words)
check('5. ...the pins of a row in one word, before other walls', near[1] == ['is walled in by the pads U1.4, U1.6 and WALL (protected)']
      or near[1] == ['is walled in by the pads U1.6, U1.4 and WALL (protected)'], near[1])
k = asked(board(keepouts=[area(3, 3, 7, 7, owner='U7')]))
check('5. a pad in a part\'s no-tracks area', k == ([['U1.1']], ['stands in the no-tracks area of U7']), k)
k = asked(board(keepouts=[area(3, 3, 7, 7, name='antenna')]))
check('5. ...in one the board names', k == ([['U1.1']], ["stands in the no-tracks area 'antenna'"]), k)
k = asked(board(keepouts=[area(3, 3, 7, 7, layers=(B,), owner='U7')]))
check('5. ...an area of the other layer alone shuts nothing in', k == ([], []), k)
bare = asked(board(more=[pad('H1', 5, 5, 3, '', size=(3.0, 3.0), layers=('*.Cu',), drill=2.0), pad('H2', 18, 3, 3)]))
check('5. a pad without a number', bare[1] == ['is walled in by the pad H1 without a number'], bare[1])
bare = asked(board(more=[pad('H1', 5, 5, 0, '', size=(3.0, 3.0), layers=('*.Cu',), drill=2.0)]))
check('5. ...one of no net, lying on the pad as the board is given, is no wall: a track may cross it', bare == ([], []), bare)

# ---- 6
TEXT = '''(kicad_pcb (version 20241229) (generator "made_up")
  (general (thickness 1.6)) (paper "A4")
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "SHUT") (net 2 "FREE")
  (footprint "made:up" (layer "F.Cu") (at 5 5) (property "Reference" "R1" (at 0 0) (layer "F.SilkS"))
    (pad "1" smd rect (at -0.5 0) (size 0.4 0.4) (layers "F.Cu") (net 1 "SHUT"))
    (pad "2" smd rect (at 8 0) (size 0.4 0.4) (layers "F.Cu") (net 2 "FREE")))
  (footprint "made:up" (layer "F.Cu") (at 15 15) (property "Reference" "R2" (at 0 0) (layer "F.SilkS"))
    (pad "1" smd rect (at -0.5 0) (size 0.4 0.4) (layers "F.Cu") (net 1 "SHUT"))
    (pad "2" smd rect (at 0.5 0) (size 0.4 0.4) (layers "F.Cu") (net 2 "FREE")))
  (footprint "made:radio" (layer "F.Cu") (at 4 4) (property "Reference" "U3" (at 0 0) (layer "F.SilkS"))
    (zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (name "") (hatch full 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)
      (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour not_allowed) (footprints allowed))
      (fill (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon (pts (xy 2 2) (xy 8 2) (xy 8 8) (xy 2 8)))))
  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
'''
SIZES = dict(track=0.1, via=0.45, drill=0.2, clearance=0.1, grid=0.1)
SAID = {'SHUT': 'R1.1 at (4.50, 5.00) stands in the no-tracks area of U3'}
with tempfile.TemporaryDirectory() as tmp:
    at = os.path.join(tmp, 'board.kicad_pcb')
    with open(at, 'w') as fh:
        fh.write(TEXT)
    with contextlib.redirect_stdout(io.StringIO()):
        got, free = WO.no_way(at, ['SHUT', 'FREE'], **SIZES), WO.no_way(at, ['FREE'], **SIZES)
    check('6. of a board file\'s nets those with no way, and why', got == SAID and free == {}, (got, free))
    # (SHUT with a third pad and a fourth, no way for the first: two pieces more than that, then one with a track between them)
    more = TEXT.replace('(pad "2" smd rect (at 0.5 0) (size 0.4 0.4) (layers "F.Cu") (net 2 "FREE")))\n  (footprint "made:radio"',
                        '(pad "2" smd rect (at 0.5 0) (size 0.4 0.4) (layers "F.Cu") (net 2 "FREE")) (pad "3" smd rect (at -4.5 0) (size 0.4 0.4) (layers "F.Cu") (net 1 "SHUT")))\n  (footprint "made:radio"')
    pieces = []
    for text in (TEXT, more, more.replace('  (gr_rect', '  (segment (start 10.5 15) (end 14.5 15) (width 0.2) (layer "F.Cu") (net 1) (uuid "t"))\n  (gr_rect')):
        third = os.path.join(tmp, 'third.kicad_pcb')
        with open(third, 'w') as fh:
            fh.write(text)
        with contextlib.redirect_stdout(io.StringIO()):
            pieces.append(WO.still_apart(third, ['SHUT', 'FREE'], **SIZES))
    check('6. ...and how many pieces of them a pass may still join, a pad with no way not counted', [q['SHUT'] for q in pieces] == [1, 2, 1] and pieces[0]['FREE'] == 2, pieces)

    # (a pad with eight of another net round it: a track passes between two of them, and none between their mask openings)
    wall = ''.join(f'(pad "{k + 2}" smd rect (at {x} {y}) (size 0.3 0.3) (layers "F.Cu" "F.Mask") (net 2 "FREE"))'
                   for k, (x, y) in enumerate((x, y) for x in (-0.6, 0, 0.6) for y in (-0.6, 0, 0.6) if x or y))
    opened = os.path.join(tmp, 'openings.kicad_pcb')
    with open(opened, 'w') as fh:
        fh.write('''(kicad_pcb (version 20241229) (generator "made_up") (general (thickness 1.6)) (paper "A4")
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user)) (setup (pad_to_mask_clearance 0.35))
  (net 0 "") (net 1 "SHUT") (net 2 "FREE")
  (footprint "made:up" (layer "F.Cu") (at 10 10) (property "Reference" "R1" (at 0 0) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.3 0.3) (layers "F.Cu" "F.Mask") (net 1 "SHUT")) ''' + wall + ''')
  (footprint "made:up" (layer "F.Cu") (at 15 15) (property "Reference" "R2" (at 0 0) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu" "F.Mask") (net 1 "SHUT")))
  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
''')
    with contextlib.redirect_stdout(io.StringIO()):
        routed, asked_so = asked(parse_kicad_pcb(opened))[0], WO.no_way(opened, ['SHUT'], **SIZES)
    check('6. a pad shut in by the mask openings round it has a way: the last a gap is asked goes through them',
          routed == [['R1.1']] and asked_so == {}, (routed, asked_so))

    # (...eight with a hole in each, 0.7 mm apart: a track passes between two of them, but not 0.25 mm from their holes, as this board asks)
    holed = os.path.join(tmp, 'holes.kicad_pcb')
    with open(opened) as fh, open(holed, 'w') as to:
        to.write(fh.read().replace(wall, wall.replace('0.6', '0.7').replace(' smd rect ', ' thru_hole circle ').replace(
            '(layers "F.Cu" "F.Mask")', '(drill 0.2) (layers "*.Cu")')))
    with open(holed[:-3] + 'pro', 'w') as fh:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_track_width': 0.1, 'min_hole_clearance': 0.25, 'min_via_diameter': 0.4,
                                                           'min_through_hole_diameter': 0.2, 'min_via_annular_width': 0.05, 'min_copper_edge_clearance': 0.1}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.1, 'via_diameter': 0.45, 'via_drill': 0.2}]}}, fh)
    kept = fab_tiers.get_escalation_policy(), fab_tiers.project_writeback()
    with contextlib.redirect_stdout(io.StringIO()):
        may, may_not = WO.no_way(holed, ['SHUT'], **SIZES), WO.no_way(holed, ['SHUT'], own_rules=True, **SIZES)
    fab_tiers.set_escalation_policy(*kept[0], writeback=kept[1])
    check('6. a run that keeps the board\'s own rules counts its distance of copper from holes', may == {} and 'the pads R1.' in may_not.get('SHUT', ''), (may, may_not))

    # (each net a pad of R1 on F.Cu; FLIP's other end is on B.Cu, LINK's too, with a drilled pad of its own between; FLAT's is on F.Cu)
    part = lambda ref, layer, x, y, *pads: (f'(footprint "made:up" (layer "{layer}") (at {x} {y}) (property "Reference" "{ref}" (at 0 0)'    # noqa: E731
                                            f' (layer "F.SilkS"))' + ''.join(pads) + ')\n')
    own = {1: 'FLIP', 2: 'LINK', 3: 'FLAT'}
    smd = lambda n, y, net, layer='F.Cu': f'(pad "{n}" smd rect (at 0 {y}) (size 0.4 0.4) (layers "{layer}") (net {net} "{own[net]}"))'     # noqa: E731
    ruled = os.path.join(tmp, 'ruled.kicad_pcb')
    with open(ruled, 'w') as fh:
        fh.write('''(kicad_pcb (version 20241229) (generator "made_up") (general (thickness 1.6)) (paper "A4")
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "FLIP") (net 2 "LINK") (net 3 "FLAT")
''' + part('R1', F, 5, 5, smd(1, 0, 1), smd(2, 2, 2), smd(3, 4, 3)) + part('R2', B, 15, 5, smd(1, 0, 1, B), smd(2, 2, 2, B)) + part(
            'R3', F, 15, 9, smd(1, 0, 3)) + part('J1', F, 10, 12, '(pad "1" thru_hole circle (at 0 0) (size 1.2 1.2) (drill 0.7) (layers "*.Cu") (net 2 "LINK"))')
                 + '''  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
''')

    def by_rule(rule):
        with open(ruled[:-len('.kicad_pcb')] + '.kicad_dru', 'w') as fh:
            fh.write('(version 1)\n' + rule)
        with contextlib.redirect_stdout(io.StringIO()):
            return WO.no_way(ruled, ['FLIP', 'LINK', 'FLAT'], **SIZES)
    got = by_rule('')
    check('6b. no rule: each has a way', got == {}, got)
    got = by_rule('(rule "flat" (constraint disallow via))')
    check('6b. no net may have a via: the one with a pad on either side and nothing between has none', got == {
        'FLIP': "R1.1 at (5.00, 5.00) and R2.1 at (15.00, 5.00) have no layer in common, and the rule 'flat' allows the net no via"}, got)
    got = by_rule('''(rule "flat" (condition "A.NetName == 'FL*'") (constraint disallow via))
(rule "off" (layer "F.Cu") (condition "A.NetName == 'FLAT'") (constraint disallow track))''')
    check('6b. ...nor a track on the layer its pads are on', got.get('FLAT', '').startswith("R1.3 at (5.00, 9.00) stands in the ground the rule 'off' keeps")
          and got['FLAT'].endswith("and the rule 'flat' allows the net no via") and set(got) == {'FLIP', 'FLAT'}, got)

    got = by_rule('(rule "off" (layer "F.Cu") (condition "A.NetName == \'FLAT\'") (constraint disallow track))')
    check('6b. ...which alone shuts it in as well: the router ends no via on a layer the net is kept off', got == {
        'FLAT': "R1.3 at (5.00, 9.00) stands in the ground the rule 'off' keeps the net off"}, got)
    got = by_rule('(rule "guard" (condition "B.Reference == \'R3\'") (constraint clearance (min 13mm)))')
    check('6b. a part whose rule keeps other nets farther off its pads than theirs stand from them', set(got) == {'FLIP', 'LINK'} and
          "is walled in by the 13 mm of the rule 'guard'" in got['FLIP'], got)

    # ---- 7
    ch = AP.Chain(at, tmp)
    first, ran = ch.no_way(at, ['SHUT', 'FREE'], SIZES), AP.subprocess.run
    AP.subprocess.run = lambda *_a, **_k: 1 / 0
    try:
        again = ch.no_way(at, ['FREE', 'SHUT'], SIZES)
    finally:
        AP.subprocess.run = ran
    check('7. the chain asks a child, each net once', first == again == SAID, (first, again))
    # (whether a net has a way on the best board is asked before each of the last passes, and that board is mostly the same one)
    from kicad_parser import shared_parses
    with shared_parses(os.path.join(tmp, 'kept')):
        once, way = AP.Chain(at, tmp).ways_from(at, ['SHUT', 'FREE'], [], SIZES, last=True), None
        AP.subprocess.run = lambda *_a, **_k: 1 / 0
        try:
            way = AP.Chain(at, tmp).ways_from(at, ['SHUT', 'FREE'], [], SIZES)
        except ZeroDivisionError:
            pass
        finally:
            AP.subprocess.run = ran
    check('7. a question about a board asked again in the same run is not asked again', way == once and once['way'], (once, way))
    own = AP.Chain(at, tmp).no_way(at, ['SHUT'], dict(SIZES, own_rules=True))
    check('7. ...and where it keeps the board\'s own rules the words name what they allow', own == {
        'SHUT': SAID['SHUT'] + ", at the least the board's own rules allow (0.1 mm clearance, 0.1 mm track, via 0.45/0.2)"}, own)
    with contextlib.redirect_stdout(io.StringIO()) as said:
        none = AP.Chain(at, tmp).no_way(os.path.join(tmp, 'no such board'), ['SHUT'], SIZES)
    check('7. a question that fails answers nothing and says so', none == {} and 'could not be asked' in said.getvalue(), said.getvalue())


class Scripted(AP.ChainEvents):
    """each pass's open nets by its tag (a pass no one planned leaves '?'); `ways`: the nets no order closes"""

    way_on = ()          # ((board, net): it has a way there)

    def __init__(self, leaves, ways):
        self.leaves, self.ways, self.cur, self.steps, self.last_iterations, self.asked = leaves, ways, 'start', [], 10, []

    def grade(self, board, **_kw):
        nets = self.leaves.get(board, ['?'])
        return {'open': len(nets), 'open_nets': list(nets), 'drc': 0, 'joins': sum(self.pieces.get((board, n), 1) for n in nets)}

    def run(self, kind, args, tag, **kw):
        self.steps.append({'tag': tag, 'ok': True})
        return tag, {}, {}

    def accept(self, out):
        self.cur = out

    def no_way(self, board, nets, sizes):
        self.asked.append((board, list(nets), sizes))
        return {n: 'shut in' for n in nets if n in self.ways}

    def still_apart(self, board, nets, sizes):
        return {n: self.pieces.get((board, n), 1) for n in nets}

    def ways_from(self, board, nets, pairs, sizes, last=False, since=None, tried=False):
        return {'way': [n for n in nets if (board, n) in self.way_on], 'without': [], 'ground': {}}


def passes(leaves, ways, pieces=None, way_on=(), **kw):
    a = dict(clearance=0.12, track=0.12, via=0.45, drill=0.2, grid=0.1, power_nets=[], congested=False, globs={},
             size_rungs=[dict(name='standard', clearance=0.12, track=0.12), dict(name='floor', clearance=0.09, track=0.1)])
    ch = Scripted(leaves, ways)
    ch.pieces, ch.way_on = pieces or {}, way_on
    with contextlib.redirect_stdout(io.StringIO()) as said:
        _, best, _grade = AP.route_passes(ch, a, [F, B], ['1', '1'], **kw)
    return ch, [s['tag'] for s in ch.steps if s['tag'] != 'input'], best, said.getvalue()


ch, ran, best, said = passes({'route': ['A', 'B']}, 'AB')
check('7. no open net has a way: one pass', ran == ['route'] and best == 'route', (ran, best))
check('7. ...each named with why, and the passes not run say so', 'no order of routing closes A: shut in' in said
      and all('A, B' in ch.skipped.get(t, '') for t in ('route_p2', 'route_floor', 'route_floor_p2')), (said, ch.skipped))
check('7. asked of the board the step starts from, at the finest sizes of its rungs', ch.asked == [('start', ['A', 'B'], dict(
    track=0.1, clearance=0.09, via=0.45, drill=0.2, grid=0.1))], ch.asked)
ch, ran, best, said = passes({'route': ['A'], 'route_p2': ['A']}, 'A', {('route', 'A'): 2})
check('7. ...but where other pieces of such a net are apart that a pass may join they go on until these are joined', ran == ['route', 'route_p2'], ran)
some = {'route': ['A', 'B'], 'route_p2': ['A', 'B'], 'route_floor': ['A'], 'route_floor_p2': ['A']}
ch, ran, best, said = passes(some, 'A')
check('7. one has a way: the passes go on until the others alone are left', ran == ['route', 'route_p2', 'route_floor'] and best == 'route_floor', (ran, best))
check('7. ...and a net is named once', said.count('closes A:') == 1, said)
on = {'route': ['A', 'B'], 'route_p2': ['A', 'B'], 'route_floor_on': ['A'], 'route_floor': ['A']}
ch, ran, best, said = passes(on, 'A', way_on=[('route', 'B')])
check('7. a pass from the best board joins the one that has a way: every net is not routed again for the other', ran == ['route', 'route_p2', 'route_floor_on']
      and best == 'route_floor_on' and all('closes what is open: A' in ch.skipped.get(t, '') for t in ('route_floor', 'route_floor_p2')), (ran, best, ch.skipped))
ch, ran, best, said = passes({'start': ['A']}, 'A', finish=True)
check('7. --finish on a board whose open nets have none: no pass', ran == [] and best == 'start' and 'A' in ch.skipped.get('route', ''), (ran, best))
ch, ran, best, said = passes({'start': ['A', 'B'], 'route': ['A']}, 'A', finish=True)
check('7. ...one has: the pass runs', ran == ['route'] and best == 'route', (ran, best))

# ---- 8
def supplies(open_nets, shut, pieces=None, starts=()):
    """[the tags of the steps run] by lay_supplies' last look and by the choice among the starts, with those nets open after the supplies' step"""
    ch, ran = Scripted({'laid': open_nets, 'more': open_nets}, ()), []
    ch.pieces, ch.starts, ch.__dict__['_asked_ways'] = pieces or {}, list(starts), {n: 'shut in' for n in shut}
    ch.run = lambda kind, args, tag, **_kw: (ran.append((tag, args[args.index('--nets') + 1:args.index('--no-bga-zones')])), ('more', {}, {}))[1]
    a = dict(clearance=0.12, track=0.12, via=0.45, drill=0.2, grid=0.1, layers=[F, B], layer_costs=['1', '1'], power_widths={},
             size_rungs=[dict(name='standard', clearance=0.12, track=0.12)])
    kept = AP._rules_args, AP.rail_width, AP.lay_supplies, AP.supplies_reach
    AP._rules_args, AP.rail_width = lambda _a: [], lambda _a, _n: 0.5
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            AP._join_supplies(ch, a, 'laid', ch.grade('laid'), ['P', 'Q'], '')
            AP.lay_supplies = lambda _ch, _a, board, grade, nth='', leave=(): (ran.append((f'supplies{nth}', board)), (board, grade))[1]
            AP.supplies_reach = lambda *_a: {'P', 'Q'}
            AP.ship_by_supplies(ch, a, 'laid', ch.grade('laid'))
    finally:
        AP._rules_args, AP.rail_width, AP.lay_supplies, AP.supplies_reach = kept
    return ran


other = [({'open': 1, 'open_nets': ['P'], 'drc': 0}, 'second')]
got = supplies(['P', 'Q'], '', starts=other)
check('8. two supplies open: asked once more, and the other start goes through the step', [t for t, _n in got] == ['route_supplies_open', 'supplies', 'supplies_2'] and len(got[0][1]) == 2, got)
got = supplies(['P', 'Q'], 'P', starts=other)
check('8. ...one of them for a pad nothing reaches: the other alone', got[0][0] == 'route_supplies_open' and len(got[0][1]) == 1 and 'supplies_2' in [t for t, _n in got], got)
check('8. ...both: neither', [t for t, _n in supplies(['P', 'Q'], 'PQ', starts=other)] == ['supplies'], supplies(['P', 'Q'], 'PQ', starts=other))
got = supplies(['P'], 'P', {('laid', 'P'): 2}, starts=other)
check('8. ...with another piece of it apart it is asked for', [t for t, _n in got] == ['route_supplies_open', 'supplies'], got)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
