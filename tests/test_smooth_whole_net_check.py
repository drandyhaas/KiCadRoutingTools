#!/usr/bin/env python3
"""The octolinear smoother checks a net's connections once, after all its
chains are straightened, and chain by chain only where that one check finds
the net worse joined (#2285).

A check reads the whole net, so one per chain made the smoothing of a ground
of 1,611 track pieces take 14 s, against 3.6 s with one check for the net.

The board: one net, three staircases (A, B, C), each between two pads of its
own. A wrapper round check_net_connectivity reads the net as worse joined
whenever a piece of B's staircase is gone, which stands for a shortcut that loses a
connection.

What must hold:
  1. no fault: all three are straightened, with two checks for the net (before
     and after) where a check per chain made four, and no net is checked again;
  2. B's shortcut loses a connection: the net is taken back and straightened
     again chain by chain. B is kept as routed, A and C come out as in 1, the
     revert and the second pass are counted, and the board, the lists the call
     returns and the routed results agree with each other;
  3. dry_run still checks chain by chain and changes nothing;
  4. PourSplitCheck.rollback returns the fill pieces, the copper index and the
     copper the fill gets back to where they stood at mark, after a commit
     that parted the pour.

    python3 tests/test_smooth_whole_net_check.py
"""
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'py_router'))

import check_connected
from kicad_parser import Pad, Net, PCBData, BoardInfo, Segment, Zone
from pcb_modification import smooth_octolinear_chains

fails = []
W = 0.15
CLR = 0.1
STEP = 0.1
ORIGINS = {'A': (10.0, 10.0), 'B': (10.0, 20.0), 'C': (10.0, 30.0)}


def check(name, cond, detail=""):
    print(("  PASS " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ""))
    if not cond:
        fails.append(name)


def _pad(ref, x, y):
    return Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y,
               local_x=0.0, local_y=0.0, size_x=0.5, size_y=0.5, shape='rect',
               layers=['F.Cu'], net_id=1, net_name='GND', drill=0)


def staircase(x, y, n=20):
    pts = [(x, y)]
    for i in range(n):
        px, py = pts[-1]
        pts.append((px + STEP, py) if i % 2 == 0 else (px, py + STEP))
    return pts


def board():
    segs, pads, tag = [], [], {}
    for name, (x, y) in ORIGINS.items():
        pts = staircase(x, y)
        for a, b in zip(pts, pts[1:]):
            s = Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                        width=W, layer='F.Cu', net_id=1)
            tag[id(s)] = name
            segs.append(s)
        pads += [_pad(name + '1', *pts[0]), _pad(name + '2', *pts[-1])]
    pcb = PCBData(footprints={}, nets={1: Net(1, 'GND')}, segments=segs, vias=[],
                  board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'],
                                       board_bounds=(0.0, 0.0, 60.0, 60.0)),
                  pads_by_net={1: pads})
    return pcb, tag


def key(s):
    return (round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4))


def by_staircase(pcb):
    """{A|B|C: sorted copper} by where the copper lies."""
    out = {n: [] for n in ORIGINS}
    for s in pcb.segments:
        n = min(ORIGINS, key=lambda m: abs(min(s.start_y, s.end_y) - ORIGINS[m][1]))
        out[n].append(key(s))
    return {n: sorted(v) for n, v in out.items()}


class Faulty:
    """check_net_connectivity, reading the net as worse joined where a piece
    of B's staircase is gone (when `fault`), and counting the calls."""

    def __init__(self, tag, fault):
        self.real, self.tag, self.fault, self.calls = check_connected.check_net_connectivity, tag, fault, 0
        self.n_b = sum(v == 'B' for v in tag.values())

    def __call__(self, net_id, segs, *a, **k):
        self.calls += 1
        r = self.real(net_id, segs, *a, **k)
        if self.fault and sum(self.tag.get(id(s)) == 'B' for s in segs) < self.n_b:
            r = dict(r, connected=False, num_components=(r.get('num_components') or 1) + 1)
        return r

    def __enter__(self):
        check_connected.check_net_connectivity = self
        return self

    def __exit__(self, *exc):
        check_connected.check_net_connectivity = self.real


def run(fault, results=False, dry_run=False):
    pcb, tag = board()
    original = list(pcb.segments)
    res = [{'new_segments': list(pcb.segments)}] if results else []
    with Faulty(tag, fault) as f:
        out = smooth_octolinear_chains(res, pcb, clearance=CLR, dry_run=dry_run)
    return pcb, tag, original, res, out, f.calls


def main():
    print("1. no fault")
    pcb, _tag, original, _res, (_n, nets, _strip, _add, st), calls = run(False)
    clean = by_staircase(pcb)
    check("all three are straightened",
          nets == 1 and all(len(v) < 20 for v in clean.values()), f"{ {n: len(v) for n, v in clean.items()} }")
    check("two checks for the net", calls == 2, f"{calls}")
    check("no net is checked again, no chain reverted",
          st['nets_rechecked'] == 0 and st['chains_reverted'] == 0, f"{st}")

    print("2. B's shortcut loses a connection")
    for results in (False, True):
        pcb, tag, original, res, (_n, nets, strip, add, st), calls = run(True, results=results)
        got = by_staircase(pcb)
        b0 = sorted(key(s) for s in original if tag[id(s)] == 'B')
        how = 'as routed results' if results else 'as the board\'s own copper'
        check(f"B is kept as routed ({how})", got['B'] == b0, f"{len(got['B'])} pieces")
        check(f"A and C come out as with no fault ({how})",
              got['A'] == clean['A'] and got['C'] == clean['C'])
        check(f"one revert and one second pass are counted ({how})",
              st['chains_reverted'] == 1 and st['nets_rechecked'] == 1 and nets == 1, f"{st}")
        check(f"the board holds no copper twice ({how})",
              len({id(s) for s in pcb.segments}) == len(pcb.segments)
              and len({key(s) for s in pcb.segments}) == len(pcb.segments))
        if results:
            # routed copper leaves by its result, not by the list of the input's
            shipped = {id(s) for s in res[0]['new_segments']}
            check("the routed result holds exactly the board's copper",
                  shipped == {id(s) for s in pcb.segments} and not strip,
                  f"{len(shipped)} vs {len(pcb.segments)}, {len(strip)} stripped")
        else:
            kept = {id(s) for s in original} - {id(s) for s in strip}
            check("removed + added lists rebuild the board",
                  kept | {id(s) for s in add} == {id(s) for s in pcb.segments})
        check(f"the added copper is all on the board ({how})",
              {id(s) for s in add} <= {id(s) for s in pcb.segments})

    print("3. dry_run")
    pcb, tag, original, _res, (_n, nets, strip, add, st), calls = run(True, dry_run=True)
    check("nothing changes and B is reverted on its own check",
          [key(s) for s in pcb.segments] == [key(s) for s in original]
          and st['chains_reverted'] == 1 and st['nets_rechecked'] == 0, f"{st}")

    print("4. PourSplitCheck.rollback")
    pour_rollback()

    print(f"\n{'FAILED: ' + ', '.join(fails) if fails else 'ALL PASSED'}")
    return 1 if fails else 0


def pour_rollback():
    """test_smooth_pour_split's board: the L's diagonal parts a ground pour."""
    from shapely.geometry import Polygon
    from shapely import union_all
    from pour_guard import PourSplitCheck
    main_r = [(5.0, 10.4), (9.5, 10.4), (9.5, 20.0), (5.0, 20.0)]
    neck = [(9.4, 10.75), (12.7, 10.75), (12.7, 11.05), (9.4, 11.05)]
    pocket = [(12.6, 10.4), (13.6, 10.4), (13.6, 11.4), (12.6, 11.4)]
    g = union_all([Polygon(main_r), Polygon(neck), Polygon(pocket)])
    ring = [tuple(p) for p in g.exterior.coords[:-1]]
    L = [(10.0, 10.0), (14.0, 10.0), (14.0, 14.0)]
    segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=W,
                    layer='F.Cu', net_id=1) for a, b in zip(L, L[1:])]

    def pad(ref, xy, n, name, size=0.4):
        return Pad(component_ref=ref, pad_number='1', global_x=xy[0], global_y=xy[1],
                   local_x=0.0, local_y=0.0, size_x=size, size_y=size, shape='rect',
                   layers=['F.Cu'], net_id=n, net_name=name, drill=0)
    pads = {1: [pad('U1', L[0], 1, '/SIG', 0.3), pad('U2', L[-1], 1, '/SIG', 0.3)],
            2: [pad('J1', (7.0, 15.0), 2, 'GND'), pad('J2', (13.1, 10.9), 2, 'GND')]}
    pcb = PCBData(footprints={}, nets={1: Net(1, '/SIG'), 2: Net(2, 'GND')},
                  segments=segs, vias=[],
                  board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'],
                                       board_bounds=(0.0, 0.0, 30.0, 30.0)),
                  pads_by_net=pads,
                  zones=[Zone(net_id=2, net_name='GND', layer='F.Cu', polygon=list(ring),
                              clearance=CLR, min_thickness=0.1)])
    pcb.exact_fill_provider = lambda: {('GND', 'F.Cu'): [list(ring)]}
    ps = PourSplitCheck(pcb, lambda n, layer: CLR, follow=True)
    ps._build_index()

    def state():
        return ({k: [p.wkb for p in v] for k, v in ps._fill().items()},
                {L: [id(it) for k, it in enumerate(its) if rows.stands(k)]
                 for L, (rows, its, _at) in ps._index.items()},
                {L: [id(i) for i in its] for L, (its, _boxes) in (ps._gone or {}).items()})
    before = state()
    diag = [Segment(start_x=10.0, start_y=10.0, end_x=14.0, end_y=14.0, width=W,
                    layer='F.Cu', net_id=1)]
    ps.mark()
    cut = ps.cut(1, 'F.Cu', W, segs, diag)
    ps.commit(1, segs, diag)
    moved = state()
    check("the commit parts the pour and moves the index",
          bool(cut) and moved != before, f"cut={cut}")
    ps.rollback()
    check("rollback returns the pieces and the index to the mark", state() == before)
    check("and the check reads the cut again as at first",
          ps.cut(1, 'F.Cu', W, segs, diag) == cut, f"{cut}")


if __name__ == '__main__':
    sys.exit(main())
