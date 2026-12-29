#!/usr/bin/env python3
"""Where a track stood when a pour was filled and stands no longer, the pour fills again, and pour_guard.PourSplitCheck
reads it so: what a change may cut a pad off by is the pour as KiCad would fill it now.

A board's last look (pull_straight.py) takes the stairs out of its tracks one after the other. A pair beside a lane that had
just been pulled away was refused the straight way: the check knew of no pour but the strip between the two old staircases,
and the pair's new way crossed that. It kept its stairs, and the lengths step found no straight piece of it to draw out.

The board: net A pours F.Cu over (0,0)-(20,10), but for a pocket round its pad PX (10,5): the tracks of net W wall it in left,
right and below (the lower one goes on to the pour's edge), and above lies track T of net T, from wall to wall at y = 7. PX has
the rest of the pour by one way alone, a 0.6 mm gap in the left wall. The change is net J's track that closes the gap.

What must hold:
  1. with T where it was, J's track cuts PX off;
  2. with T gone since the fill was made (the board's `copper_read` has it still), PX has the pour above: nothing is cut;
  3. the same where T goes by a change that this check was told of (`commit`), and with a via in place of T's middle;
  4. T gone, and J's track laid where T was, the left gap closed by another: PX is cut off again;
  5. T itself goes from y = 7 into the gap: what it gives back joins the pour round it, though KiCad knocked it out a few
     micrometres wider than it is read here;
  6. no pour comes back where a rule area lets none in, or where another net's pour comes first: T gone, PX is cut off there;
  7. a board read from its file keeps what it was read with;
  8. a track laid since the fill was made and gone again gives nothing back: the pour was never knocked out for it. (A step that
     tries hundreds of bumps on a track asked for the shapes of all of them at every question.)
Checks 2 to 5 and 8 fail on the check without it.

    python3 tests/test_ground_given_back.py
"""
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

from kicad_parser import BoardInfo, Net, Pad, PCBData, Segment, Via, Zone, parse_kicad_pcb
from pour_guard import PourSplitCheck

CLR, W = 0.1, 0.2
POUR = [(0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 10.0)]
LEFT, RIGHT, LOW, HIGH = 8.0, 12.0, 3.0, 7.0
GAP = 4.7, 5.5                  # (the ends of the left wall's two halves)
fails = []


def check(name, cond, detail=""):
    print(("ok   " if cond else "FAIL ") + name + (f" -- {detail}" if detail else ""))
    if not cond:
        fails.append(name)


def track(a, b, net):
    return Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=W, layer='F.Cu', net_id=net)


def board(via=False):
    """(the board as read, T's tracks and vias): its fill as KiCad makes it, knocked out a few micrometres wider than asked"""
    from shapely import union_all
    from shapely.geometry import LineString, Point, Polygon
    walls = [track((LEFT, LOW), (LEFT, GAP[0]), 3), track((LEFT, GAP[1]), (LEFT, HIGH), 3), track((LEFT, LOW), (20.5, LOW), 3), track((RIGHT, LOW), (RIGHT, HIGH), 3)]
    t = [track((LEFT, HIGH), (9.7, HIGH), 4), Via(x=10.0, y=HIGH, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=4), track((10.3, HIGH), (RIGHT, HIGH), 4)] if via else [
        track((LEFT, HIGH), (RIGHT, HIGH), 4)]
    grow = CLR + 0.005
    out = union_all([Point(s.x, s.y).buffer(s.size / 2 + grow) if isinstance(s, Via) else LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(W / 2 + grow) for s in walls + t])
    fill = Polygon(POUR).difference(out)
    fill = [list(g.exterior.coords)[:-1] for g in getattr(fill, 'geoms', [fill])]
    pads = [Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y, local_x=0.0, local_y=0.0, size_x=0.6, size_y=0.6, shape='circle', layers=['F.Cu'], net_id=2, net_name='A', drill=0.0)
            for ref, x, y in (('PX', 10.0, 5.0), ('PM', 3.0, 5.0))]
    segs, vias = [s for s in walls + t if isinstance(s, Segment)], [s for s in t if isinstance(s, Via)]
    pcb = PCBData(footprints={}, nets={1: Net(1, 'J'), 2: Net(2, 'A'), 3: Net(3, 'W'), 4: Net(4, 'T')}, segments=segs, vias=vias,
                  board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(-1.0, -1.0, 21.0, 11.0)), pads_by_net={2: pads},
                  zones=[Zone(net_id=2, net_name='A', layer='F.Cu', polygon=list(POUR), clearance=CLR, min_thickness=0.25)])
    pcb.copper_read = [*segs, *vias]
    pcb.exact_fill_provider = lambda: {('A', 'F.Cu'): fill}
    return pcb, t


def without(pcb, its):
    gone = {id(s) for s in its}
    pcb.segments, pcb.vias = [s for s in pcb.segments if id(s) not in gone], [v for v in pcb.vias if id(v) not in gone]


def asks(pcb):
    return PourSplitCheck(pcb, lambda _n, _L: CLR, by_layer=True)


SHUT = [track((LEFT, GAP[0] - 0.1), (LEFT, GAP[1] + 0.1), 1)]


def main():
    pcb, t = board()
    hit = asks(pcb).cut(1, 'F.Cu', W, [], SHUT)
    check("1. T where it was: closing the gap cuts the pocket's pad off", hit is not None, f"{hit}")
    for via in (False, True):
        pcb, t = board(via)
        without(pcb, t)
        hit = asks(pcb).cut(1, 'F.Cu', W, [], SHUT)
        check(f"2. T gone since the fill was made{', a via with it' if via else ''}: the pad has the pour above", hit is None, f"{hit}")
    pcb, t = board()
    told = asks(pcb)
    shut = told.cut(1, 'F.Cu', W, [], SHUT)
    told.commit(4, t, [])
    without(pcb, t)
    hit = told.cut(1, 'F.Cu', W, [], SHUT)
    check("3. T gone by a change that the check was told of: the same", shut is not None and hit is None, f"{shut} before, {hit} after")
    pcb, t = board()
    without(pcb, t)
    pcb.segments += [track(*its, 3) for its in [((LEFT, GAP[0] - 0.1), (LEFT, GAP[1] + 0.1))]]
    hit = asks(pcb).cut(1, 'F.Cu', W, [], [track((LEFT, HIGH), (RIGHT, HIGH), 1)])
    check("4. T gone, the gap closed: a track where T was cuts the pad off", hit is not None, f"{hit}")
    pcb, t = board()
    hit = asks(pcb).cut(4, 'F.Cu', W, t, [track((s.start_x, s.start_y), (s.end_x, s.end_y), 4) for s in SHUT])
    check("5. T itself goes from there into the gap: the pad has the pour where T was", hit is None, f"{hit}")
    over = [(LEFT - 1, HIGH - 0.5), (RIGHT + 1, HIGH - 0.5), (RIGHT + 1, HIGH + 0.5), (LEFT - 1, HIGH + 0.5)]
    for name in ('a rule area without pours', "another net's pour that comes first"):
        pcb, t = board()
        without(pcb, t)
        if 'area' in name:
            pcb.board_info.keepouts = [{'polygon': over, 'holes': [], 'layers': {'F.Cu'}, 'copper_pour_allowed': False}]
        else:
            pcb.zones.append(Zone(net_id=3, net_name='W', layer='F.Cu', polygon=over, clearance=CLR, min_thickness=0.25, priority=1))
        hit = asks(pcb).cut(1, 'F.Cu', W, [], SHUT)
        check(f"6. T gone from {name}: closing the gap cuts the pad off still", hit is not None, f"{hit}")
    got = parse_kicad_pcb(os.path.join(REPO, 'kicad_files', 'routed_output.kicad_pcb'))
    check("7. a board read from its file keeps what it was read with", len(got.copper_read) == len(got.segments) + len(got.vias) > 100
          and {id(x) for x in got.copper_read} == {id(x) for x in [*got.segments, *got.vias]}, f"{len(got.copper_read)} tracks and vias")
    pcb, t = board()
    told, everywhere = asks(pcb), (0.0, 0.0, 20.0, 10.0)
    told.cut(1, 'F.Cu', W, [], SHUT)                            # (the fill is made)
    bump = [track((1.0, 1.0), (7.0, 1.0), 4)]
    told.commit(4, [], bump)
    told.commit(4, bump, [])
    since = told._given_back(2, 'F.Cu', everywhere, CLR)
    told.commit(4, t, [])
    back = told._given_back(2, 'F.Cu', everywhere, CLR)
    check("8. a track laid since and gone again gives nothing back, one that was there does", since is None and back is not None and back.bounds[1] > HIGH - 2 * W, f"{since}, {back and back.bounds}")
    print(f"\n{'all checks passed' if not fails else str(len(fails)) + ' FAILED: ' + '; '.join(fails)}")
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
