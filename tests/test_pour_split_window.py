#!/usr/bin/env python3
"""pour_guard.PourSplitCheck reads a change in a window round it, and takes
the rest of the fill piece outside the window as one node. That node is the
piece AS FILLED; copper laid since the fill may have split it out there. A
change that cuts a part of the window off from the edge must then be read in
a wider window, or the check answers from a piece that no longer exists.

The board: net A pours F.Cu over (0,0)-(40,10), filled as ONE piece. A's
pads PM (3,5), PX (18,5) and PE (25,5) are plated through; an A track on
B.Cu joins PX to PE. Net W's track, laid after the fill, crosses the whole
pour at x = 20 on F.Cu: in the board as it stands, PE's side of the pour is
cut off, and PE reaches the rest of A only through PX. The change is net
J's track on F.Cu, a bracket (19.6,3) -> (16,3) -> (16,7) -> (19.6,7): with
W's track it walls PX in, so PX and PE fall off the pour. Read in the first
window, the walled part holds PX and reaches no edge, but PE's side reaches
the window's east edge and counts as joined to the rest -- the check used
to answer "no split". The fill is handed in as KiCad's own (the exact-fill
provider), so the test needs no KiCad.

What must hold:
  1. the bracket splits A's pour, read on the fill as filled (before W);
  2. the same, read on the fill as it stands (two pieces, W between) --
     the two readings agree;
  3. control: the bracket with no W track -- PE's side is the pour's own,
     nothing splits;
  4. control: only the bracket's lower leg, W standing -- PX still reaches
     the pour round it, nothing splits;
  5. a fill of two pieces apart, one with a hole, keeps both with a rim
     taken off (two pieces of a real fill, brought down to a few corners:
     the geometry library loses the second when it is asked of both at
     once, and what it left of the whole fill ended a route pass);
  6. a sliver beside a neck -- three points all but on one line, as cuts
     taken from a fill leave -- does not end the run (shapely.clip_by_rect
     raises at it), and the neck is found as without it;
  7. what a window holds of a piece with an edge through the window's
     corner is that piece's (clip_by_rect gives back the notch, 0.01 mm2,
     where 0.99 is right);
  8. a piece that only touches the window leaves nothing in it;
  9. a cut-out of the pour that crosses itself (a bow-tie, which KiCad keeps
     as drawn) is taken out with both its lobes, as the fill model reads it
     (KiCad 10 fills one of the two: this is the smaller pour, the safe side
     here), and the bracket's answer is that of check 1, as with a plain
     cut-out. Subtracted as it stands, the geometry library refuses it and
     the route pass ends;
 10. the pieces of a fill are made valid once a board, though each check is
     handed a copy of its own of the fill; another fill is read anew;
 11. asked layer by layer (`by_layer`, the last look at the tracks), the
     bracket splits the pour also where the net's pour on the back joins the
     same pads, which the plain check lets pass; and nothing is split that
     the net's own track joins;
 12. the pour's one way from PU to PL runs by the corner a round pad has not,
     0.3 mm wide between the pad and a track, and through a passage that the
     change closes: split, whatever name the pad's round shape has, and not
     by a change that leaves the passage. (Read with square corners the pad
     closes the way before the change and after it, and the change splits
     nothing: a board shipped without its last look for that.);
 13. a change that leaves the pour a neck of 0.0915 mm where its least width
     is 0.1 passes the plain check, which reads to 0.01 mm below that width;
     asked layer by layer it is refused: KiCad's fill has no such neck. One
     of 0.12 mm passes both;
 14. KiCad itself (where kicad-cli is installed), least width 0.1 and 0.2, a
     short neck at a track's round end and one 4 mm long, 8 um and 3 um below
     the least width and 12 above it: asked layer by layer the check passes no
     neck that KiCad's fill has not, and those 12 um above it both have;
 15. a custom pad whose outline crosses itself -- a power transistor's drain
     tab, by some um where the outline runs into a round corner -- is read
     whole, with its second shape. The union of the two as drawn is refused by
     the geometry library, and the route pass ended with nothing laid.
Check 1 fails on a check without the wider read (it answers no split).

    python3 tests/test_pour_split_window.py
"""
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

from kicad_parser import Footprint, Pad, Net, PCBData, BoardInfo, Segment, Zone
from pour_guard import PourSplitCheck, _eroded, _in_box

CLR = 0.1
POUR = [(0.0, 0.0), (40.0, 0.0), (40.0, 10.0), (0.0, 10.0)]
PM, PX, PE = (3.0, 5.0), (18.0, 5.0), (25.0, 5.0)
WALL_X, WALL_W = 20.0, 0.25
BRACKET = [(19.6, 3.0), (16.0, 3.0), (16.0, 7.0), (19.6, 7.0)]
J_W = 0.2
fails = []


def check(name, cond, detail=""):
    print(("ok   " if cond else "FAIL ") + name + (f" -- {detail}" if detail else ""))
    if not cond:
        fails.append(name)


def _pad(ref, xy):
    return Pad(component_ref=ref, pad_number='1', global_x=xy[0], global_y=xy[1],
               local_x=0.0, local_y=0.0, size_x=0.6, size_y=0.6, shape='circle',
               layers=['F.Cu', 'B.Cu'], net_id=2, net_name='A', drill=0.3,
               pad_type='thru_hole')


def board(wall=True, fill_as_it_stands=False):
    segs = [Segment(start_x=PX[0], start_y=PX[1], end_x=PE[0], end_y=PE[1],
                    width=0.2, layer='B.Cu', net_id=2)]
    if wall:
        segs.append(Segment(start_x=WALL_X, start_y=-0.5, end_x=WALL_X, end_y=10.5,
                            width=WALL_W, layer='F.Cu', net_id=3))
    fill = [list(POUR)]
    if fill_as_it_stands:
        gap = WALL_W / 2 + CLR
        fill = [[(0.0, 0.0), (WALL_X - gap, 0.0), (WALL_X - gap, 10.0), (0.0, 10.0)],
                [(WALL_X + gap, 0.0), (40.0, 0.0), (40.0, 10.0), (WALL_X + gap, 10.0)]]
    pcb = PCBData(footprints={}, nets={1: Net(1, 'J'), 2: Net(2, 'A'), 3: Net(3, 'W')},
                  segments=segs, vias=[],
                  board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'],
                                       board_bounds=(-1.0, -1.0, 41.0, 11.0)),
                  pads_by_net={2: [_pad('PM', PM), _pad('PX', PX), _pad('PE', PE)]},
                  zones=[Zone(net_id=2, net_name='A', layer='F.Cu', polygon=list(POUR),
                              clearance=CLR, min_thickness=0.25)])
    pcb.exact_fill_provider = lambda: {('A', 'F.Cu'): fill}
    return pcb


def cut(pcb, path, chk=None):
    chk = chk or PourSplitCheck(pcb, lambda _n, _L: CLR)
    segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=J_W,
                    layer='F.Cu', net_id=1) for a, b in zip(path, path[1:])]
    return chk.cut(1, 'F.Cu', J_W, [], segs)


PASSAGE = [(19.05, 5.2), (19.75, 5.2)]


def round_pad(shape):
    """Net W's round pad, 2 mm across at (21,5), tied to the pour's right edge by a track; its other track runs aslant from edge to edge 0.3 mm (and
    the clearances) off the pad's upper left. The fill as KiCad leaves it: PU's part above and PL's below hang together between the two alone"""
    from shapely.geometry import LineString, Point, Polygon
    pad = _pad('W1', (21.0, 5.0))
    pad.size_x, pad.size_y, pad.shape, pad.net_id, pad.net_name, pad.roundrect_rratio = 2.0, 2.0, shape, 3, 'W', 0.5
    aslant, tie = [(23.9524, -0.25), (13.4524, 10.25)], [(21.0, 5.0), (40.5, 5.0)]
    fill = Polygon(POUR).difference(LineString(aslant).buffer(0.125 + CLR)).difference(Point(21.0, 5.0).buffer(1.0 + CLR)).difference(LineString(tie).buffer(0.1 + CLR))
    fill = [list(g.exterior.coords)[:-1] for g in fill.geoms if g.area > 1]
    segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=w, layer='F.Cu', net_id=3) for (a, b), w in ((aslant, 0.25), (tie, 0.2))]
    own = [_pad('PU', (30.0, 2.0)), _pad('PL', (25.0, 8.0))]
    pcb = PCBData(footprints={'W1': Footprint(reference='W1', footprint_name='', x=21.0, y=5.0, rotation=0.0, layer='F.Cu', pads=[pad])},
                  nets={1: Net(1, 'J'), 2: Net(2, 'A'), 3: Net(3, 'W')}, segments=segs, vias=[],
                  board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(-1.0, -1.0, 41.0, 11.0)), pads_by_net={2: own, 3: [pad]},
                  zones=[Zone(net_id=2, net_name='A', layer='F.Cu', polygon=list(POUR), clearance=CLR, min_thickness=0.25)])
    pcb.exact_fill_provider = lambda: {('A', 'F.Cu'): fill}
    return pcb


def kicad_keeps(td, least, path, cli):
    """Does KiCad fill the pour of least width LEAST in one piece, from pad PM to pad PE, with net J's track along PATH?"""
    import json
    import subprocess
    import uuid
    uid = lambda: f'(uuid "{uuid.uuid4()}")'                                  # noqa: E731
    out = ['(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0") (general (thickness 1.6)) (paper "A4")\n'
           '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user) (31 "F.CrtYd" user) (35 "F.Fab" user))\n'
           '(setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "J") (net 2 "A")\n']
    for ref, (x, y) in (('PM', PM), ('PE', PE)):
        out.append(f'(footprint "{ref}" (layer "F.Cu") {uid()} (at {x} {y}) (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS") (hide yes) {uid()})'
                   f' (pad "1" smd circle (at 0 0) (size 0.6 0.6) (layers "F.Cu") (net 2 "A") {uid()}))\n')
    out.append(f'(gr_rect (start -5 -5) (end 45 15) (stroke (width 0.05) (type default)) (layer "Edge.Cuts") {uid()})\n')
    out += [f'(segment (start {a[0]} {a[1]:.6f}) (end {b[0]} {b[1]:.6f}) (width {J_W}) (layer "F.Cu") (net 1) {uid()})\n' for a, b in zip(path, path[1:])]
    out.append(f'(zone (net 2) (net_name "A") (layer "F.Cu") {uid()} (hatch edge 0.5) (connect_pads yes (clearance {CLR})) (min_thickness {least}) (fill yes (island_removal_mode 1))'
               f' (polygon (pts {" ".join(f"(xy {x} {y})" for x, y in POUR)}))))\n')
    f = os.path.join(td, 'neck.kicad_pcb')
    with open(f, 'w', encoding='utf-8') as fh:
        fh.write(''.join(out))
    with open(f[:-3] + 'pro', 'w', encoding='utf-8') as fh:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': CLR, 'track_width': J_W}]}, 'board': {'design_settings': {'rules': {'min_clearance': 0.05}}}}, fh)
    subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--format', 'json', '-o', f + '.json', f], capture_output=True)
    with open(f + '.json', encoding='utf-8') as fh:
        return not json.load(fh)['unconnected_items']


def main():
    hit = cut(board(), BRACKET)
    check("1. the bracket walls PX in with W's track: it splits A's pour (fill as filled)",
          hit is not None and 'PX.1' in hit, f"{hit}")
    hit2 = cut(board(fill_as_it_stands=True), BRACKET)
    check("2. read on the fill as it stands, the same answer", hit2 is not None
          and 'PX.1' in hit2 and (hit is None) == (hit2 is None), f"{hit2}")
    hit3 = cut(board(wall=False), BRACKET)
    check("3. control, no W track: nothing splits", hit3 is None, f"{hit3}")
    hit4 = cut(board(), BRACKET[:2])
    check("4. control, the lower leg alone: nothing splits", hit4 is None, f"{hit4}")
    from shapely.geometry import MultiPolygon, Polygon, box
    whole, holed = (Polygon([(3.59, -2.12), (3.875, -1.835), (3.904, -1.908), (3.916, -1.936), (3.916, -3.731)]),
                    Polygon([(0.0, 0.0), (1.901, -1.901), (1.916, -1.936), (1.807, -3.326), (-2.858, -3.818)],
                            [[(-0.135, -0.743), (-0.27, -0.769), (-1.135, -3.072)]]))
    got, want = _eroded(MultiPolygon([whole, holed]), 0.065), [p.buffer(-0.065).area for p in (whole, holed)]
    check("5. a fill of two pieces apart keeps both with a rim taken off", [round(p.area, 6) for p in got] == [round(a, 6) for a in want]
          and want[1] > 8, f"{[round(p.area, 2) for p in got]}, each by itself {[round(a, 2) for a in want]}, both at once {MultiPolygon([whole, holed]).buffer(-0.065).area:.2f}")
    # the change leaves a 0.27 mm neck of a bar; the sliver beside it stays as it is
    bar, sliver = box(0.0, 0.0, 10.0, 2.0), Polygon([(4.9, 2.8), (6.1, 2.4), (4.3, 3.0)])
    notched = bar.difference(box(4.0, 0.27, 6.0, 2.0))
    chk = PourSplitCheck(board(), lambda _n, _L: CLR)
    try:
        got = chk._narrowed(MultiPolygon([bar, sliver]), MultiPolygon([notched, sliver]), 0.25)
    except Exception as e:
        got = f"{type(e).__name__}: {e}"
    want = chk._narrowed(bar, notched, 0.25)
    check("6. a sliver on the window's edge ends nothing, and the neck is found as without it", want != [] and got == want,
          f"{got}, without it {want}")
    notch = Polygon([(2.6, -1.4), (0.6, 0.6), (-1.4, -1.4), (-1.4, 3.6), (2.6, 3.6)])
    got = _in_box(notch, 0.5, 0.5, 1.5, 1.5).area
    check("7. an edge through the window's corner: the piece, not its notch", abs(got - 0.99) < 1e-6, f"{got:.4f} mm2, 0.99 is right")
    got = _in_box(box(3.0, 0.0, 5.0, 5.0), 1.0, 1.0, 3.0, 3.0)
    check("8. a piece that only touches the window leaves nothing in it", got.is_empty, f"{got.geom_type}")
    for kind, ring, area in (('plain', [(30, 3), (34, 3), (34, 7), (30, 7)], 16.0),
                             ('self-crossing', [(30, 3), (34, 7), (34, 3), (30, 7)], 8.0)):
        pcb = board()
        pcb.zones[0].holes = [ring]
        chk = PourSplitCheck(pcb, lambda _n, _L: CLR)
        try:
            got = cut(pcb, BRACKET, chk)
            out = 400.0 - chk._outline[(pcb.zones[0].net_id, 'F.Cu')].area
        except Exception as e:
            got, out = f"{type(e).__name__}: {e}", 0.0
        check(f"9. a {kind} cut-out is taken out of the pour's outline, the split is still seen",
              got == hit and abs(out - area) < 1e-6, f"{got}; {out:g} mm2 taken out")
    import pour_guard
    pcb, real, asked, fill = board(), pour_guard._valid_polygon, [], [list(POUR)]
    pcb.exact_fill_provider = lambda: {('A', 'F.Cu'): [list(p) for p in fill]}
    try:
        pour_guard._valid_polygon = lambda ring: asked.append(1) or real(ring)
        for _ in range(3):
            PourSplitCheck(pcb, lambda _n, _L: CLR)._fill()
        once = len(asked)
        fill[0][2] = (39.0, 10.0)
        PourSplitCheck(pcb, lambda _n, _L: CLR)._fill()
    finally:
        pour_guard._valid_polygon = real
    check("10. a fill's pieces are made valid once a board, another fill's anew", (once, len(asked)) == (1, 2), f"{once}, {len(asked)}")
    pcb, two = board(), {('A', layer): [list(POUR)] for layer in ('F.Cu', 'B.Cu')}
    pcb.zones.append(Zone(net_id=2, net_name='A', layer='B.Cu', polygon=list(POUR), clearance=CLR, min_thickness=0.25))
    pcb.exact_fill_provider = lambda: two
    got = [cut(pcb, BRACKET, PourSplitCheck(pcb, lambda _n, _L: CLR, by_layer=q)) for q in (False, True)]
    check("11. the pour on the back joins the pads: split by layer, not as a whole", got[0] is None and got[1] is not None, f"{got}")
    pcb.segments.append(Segment(start_x=PM[0], start_y=PM[1], end_x=PX[0], end_y=PX[1], width=0.2, layer='B.Cu', net_id=2))
    got = cut(pcb, BRACKET, PourSplitCheck(pcb, lambda _n, _L: CLR, by_layer=True))
    check("11. nor by layer where the net's own track joins them", got is None, f"{got}")
    for shape in ('circle', 'oval', 'roundrect'):
        got = [cut(round_pad(shape), path) for path in (PASSAGE, PASSAGE[:1] + [(19.2, 5.2)])]
        check(f"12. {shape}: the way by the pad's round corner is one: closed further on, the pour is split; left, not",
              got[0] is not None and got[1] is None, f"{got}")
    pcb = board(wall=False)
    pcb.segments, pcb.zones[0].min_thickness = [], 0.1
    for neck, want in ((0.0915, True), (0.12, False)):
        up = [(20.0, -0.5), (20.0, POUR[2][1] - neck - CLR - J_W / 2)]
        got = [cut(pcb, up, PourSplitCheck(pcb, lambda _n, _L: CLR, by_layer=q)) for q in (False, True)]
        check(f"13. a neck of {neck} mm at a least width of 0.1: passed by the plain check, {'refused' if want else 'and'} by layer",
              got[0] is None and (got[1] is not None) == want, f"{got}")
    from kicad_oracle import find_kicad_cli
    cli, said = find_kicad_cli(warn=False), {}
    if cli:
        import tempfile
        with tempfile.TemporaryDirectory(prefix='neck_') as td:
            for least in (0.1, 0.2):
                for off in (-0.008, -0.003, 0.012):
                    y = POUR[2][1] - least - off - CLR - J_W / 2
                    for shape, path in (('short', [(20.0, -0.5), (20.0, y)]), ('long', [(20.0, -0.5), (20.0, y), (24.0, y)])):
                        pcb = board(wall=False)
                        pcb.segments, pcb.zones[0].min_thickness = [], least
                        said[shape, least, off] = (cut(pcb, path, PourSplitCheck(pcb, lambda _n, _L: CLR, by_layer=True)) is None, kicad_keeps(td, least, path, cli))
    else:
        print('     (no kicad-cli here: KiCad is not asked)')
    check("14. by layer the check passes no neck that KiCad's fill has not, and both have one 12 um above the least width",
          all(k or not we for we, k in said.values()) and all(v == (True, True) for q, v in said.items() if q[2] > 0), f"(the check, KiCad): {said}")
    from pour_guard import _pad_shape
    tab, dot = _pad('Q1', (0.0, 0.0)), [(0.0025, 0.0), (0.0, 0.0025), (-0.0025, 0.0), (0.0, -0.0025)]
    tab.shape, tab.size_x, tab.size_y, tab.drill, tab.pad_type = 'custom', 10.2, 8.05, 0.0, 'smd'
    tab.polygons = [[(5.05, 2.68), (5.1, 2.68), (5.1, 4.0), (-5.1, 4.0), (-5.1, 2.55), (-4.2, 2.55), (-4.2, -0.25), (-4.9, -0.25), (-4.9, -4.05), (4.9, -4.05), (4.9, -0.25),
                     (4.2, -0.25), (4.2, 2.55), (5.05, 2.55), (5.0962, 2.5807), (5.1, 2.6), (5.1, 2.58), (5.05, 2.68), (5.0147, 2.6652), (5.0, 2.63), (5.0147, 2.5945), (5.05, 2.58)], dot]
    try:
        got = _pad_shape(tab)
        said = f"{got.area:.2f} mm2, {'valid' if got.is_valid else 'not valid'}"
    except Exception as e:                                                       # noqa: BLE001  (what ended the route pass)
        got, said = None, f"{type(e).__name__}: {e}"
    # (10.2 x 1.45 of the tab's head, 8.4 x 2.8 of its neck, 9.8 x 3.8 of its foot)
    check("15. a pad whose outline crosses itself is read whole", got is not None and got.is_valid and abs(got.area - 75.55) < 0.1, said)
    print(f"{20 - len(fails)}/20 checks passed")
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
