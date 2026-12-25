#!/usr/bin/env python3
"""Every piece of a differential pair's legs runs at a multiple of 45 degrees: from the pads to the pair, beside its vias, and what a layer swap draws.

  python3 tests/test_pair_ends_at_45.py

The pose router's path runs so; what joined it to the terminals was one line from the pad's middle to the leg's first point, whatever its angle (up to 1.2 mm),
and beside a via pair each leg ran in one line from its last corner to a point a little to the side.

1. eight_ways.ways: the line itself where it is at 45 / 90, else the two ways of two pieces;
2. diff_pair_routing._end_ways: both legs' ways from two pads to the pair, against each other and the rest: the soft corner first, the other order where a foreign
   track stands in the first one's way; both legs clear of each other;
3. diff_pair_routing._process_via_positions: the legs beside a via pair, straight on and at a turn, on lanes long and short: every piece at 45 / 90, the pair's gap
   kept along the run, each track clear of the partner's via; ALIKE: the same number of points for two pitches;
4. a board routed by route_diff.py, two parts' pads off the grid and off the pair's middle, one pair on one layer and one that has to change it: no track longer
   than a grid step at another angle, connected, no violation;
5. the strict collapse (pcb_modification.StrictRemovalModel) on a net whose length is graded: the piece by which a leg turns onto its lane inside its own pad stays, as
   the pair was matched with it; it goes on any other net, and so does a piece between two tracks that both stand in the pad, on either.
"""
import contextlib
import io
import json
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import diff_pair_routing as D                                                       # noqa: E402
from eight_ways import straight, ways                                               # noqa: E402
from kicad_parser import Net, Segment, parse_kicad_pcb                              # noqa: E402
from routing_config import GridCoord, GridRouteConfig                               # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def slanted(path, tol=2e-4):
    return [(a, b) for a, b in zip(path, path[1:]) if len(a) < 3 or a[2] == b[2] if not straight(a, b, tol)]


def gap(a, b):
    """the least distance between two polylines on the layers they share"""
    return min((D._seg_seg_distance(*p[:2], *q[:2], *r[:2], *s[:2]) for p, q in zip(a, a[1:]) for r, s in zip(b, b[1:])
                if len({p[2], q[2], r[2], s[2]}) == 1), default=9.0)


class Board:
    """what _connector_grazes_foreign_copper reads of a board, by its tracks alone"""

    def __init__(self, segments=()):
        from kicad_parser import BoardInfo
        self.segments, self.vias, self.pads_by_net, self.zones, self.footprints = list(segments), [], {}, [], {}
        self.nets = {i: Net(net_id=i, name=n) for i, n in ((1, '/D_P'), (2, '/D_N'), (3, '/X'))}
        self.board_info = BoardInfo({}, ['F.Cu', 'B.Cu'], board_bounds=(0, 0, 40, 40))


CFG = GridRouteConfig(track_width=0.1, clearance=0.1, diff_pair_gap=0.1, via_size=0.45, via_drill=0.2, layers=['F.Cu', 'B.Cu'], grid_step=0.1)


def ends(pads, first, on, board=None):
    """_end_ways of two pads for a pair that starts at FIRST (P's, N's point) and goes on to ON"""
    return D._end_ways(*pads, [(*first[0], 0), (*on[0], 0)], [(*first[1], 0), (*on[1], 0)], CFG.layers, CFG, board or Board(), 1, 2)


def pcb_text():
    """two parts 12 mm apart, their pads off the grid and 0.65 apart; walls on F.Cu close the second pair's half off and part it"""
    out = ['(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")\n (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n (net 0 "")\n']
    nets = ['/A_P', '/A_N', '/B_P', '/B_N', '/W']
    out += [f' (net {i + 1} "{n}")\n' for i, n in enumerate(nets)]
    for ref, x, dy in (('U1', 10.033, 0.0), ('U2', 22.071, 0.427)):
        out.append(f' (footprint "t:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} 10.017) (property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS"))\n')
        for k, y in enumerate((-3.0, -2.35, 2.35, 3.0)):
            out.append(f'  (pad "{k + 1}" smd rect (at 0 {y + dy}) (size 0.9 0.35) (layers "F.Cu" "F.Mask") (net {k + 1} "{nets[k]}") (uuid "{ref}{k}"))\n')
        out.append(' )\n')
    out.append(' (segment (start 16 9.4) (end 16 19.4) (width 0.2) (layer "F.Cu") (net 5) (uuid "w"))\n (segment (start 5.6 9.4) (end 26.4 9.4) (width 0.2) (layer "F.Cu") (net 5) (uuid "v"))\n')
    out.append(' (gr_rect (start 5 0) (end 27 20) (stroke (width 0.1) (type solid)) (layer "Edge.Cuts") (uuid "e"))\n)\n')
    return ''.join(out)


def main():
    # ---- 1
    check('1. a line at 45 / 90 is its own way', [len(ways((0, 0), b)) for b in ((1, 0), (0, -2), (1.5, 1.5), (-1, 1))] == [1] * 4)
    two = ways((0, 0), (1.0, 0.25))
    check('1. ...any other has two, of two pieces each', len(two) == 2 and all(len(w) == 3 and not slanted(w) for w in two) and two[0][1] != two[1][1], two)

    # ---- 2 (the pair starts at x = 11, 0.2 apart, and runs along +x; its pads 0.65 apart at x = 10.033)
    pads, first, on = ((10.033, 5.017), (10.033, 5.667)), ((11.0, 5.2), (11.0, 5.4)), ((14.0, 5.2), (14.0, 5.4))
    p, n = ends(pads, first, on)
    check('2. each leg from its pad to the pair in pieces at 45 / 90', p[0] == pads[0] and p[-1] == first[0] and n[0] == pads[1] and n[-1] == first[1] and not slanted(p) + slanted(n), (p, n))
    lay = lambda w, f, o: [(*q, 0) for q in (*w, o)]                                 # noqa: E731
    check('2. ...clear of each other', gap(lay(p, first[0], on[0]), lay(n, first[1], on[1])) >= 0.2 - 1e-6)
    turns = lambda w, o: [D._turn(*q) for q in zip((*w, o), (*w, o)[1:], (*w, o)[2:])]  # noqa: E731
    check('2. ...with no corner sharper than 45', max(turns(p, on[0]) + turns(n, on[1])) <= 1, (turns(p, on[0]), turns(n, on[1])))
    # (P's two ways part at its pad: a foreign track beside the one that goes diagonally last)
    level = [w for w in ways(pads[0], first[0]) if w[1][1] == pads[0][1]][0]
    other = [w for w in ways(pads[0], first[0]) if w[1][1] != pads[0][1]][0]
    wall = Segment(10.55, 4.9, 10.9, 4.9, 0.1, 'F.Cu', 3)
    p1, _n1 = ends(pads, first, on, Board([wall]))
    near = lambda w: min(D._seg_seg_distance(*a, *b, 10.55, 4.9, 10.9, 4.9) for a, b in zip(w, w[1:])) - 0.1     # noqa: E731
    check('2. a foreign track in the way of one order: the other', near(level) < 0.1 <= near(other) + 1e-9 and near(p1) >= 0.1 - 1e-9 and not slanted(p1), (near(level), near(other), p1))

    p3, n3 = ends(((10.033, 5.205), (10.033, 5.395)), first, on)
    check('2. pads 5 um off the pair\'s lines: each leg one straight piece, no turn too short to be laid', [len(p3), len(n3)] == [2, 2] and not slanted(p3) + slanted(n3)
          and max(math.dist(p3[0], (10.033, 5.205)), math.dist(n3[0], (10.033, 5.395))) <= 0.01, (p3, n3))
    # (a track across every way of both: the pair's own legs still clear of each other, so the refusal names that track's net)
    across = Board([Segment(10.5, 4.0, 10.5, 7.0, 0.1, 'F.Cu', 3)])
    p2, n2 = ends(pads, first, on, across)
    named = D._connector_grazes_foreign_copper(D._way_segments(p2, 1, 'F.Cu', 0.1) + D._way_segments(n2, 2, 'F.Cu', 0.1), across, 1, 2, CFG)
    check('2. no way clear of a foreign track: the legs clear of each other, that track named', bool(named) and gap(lay(p2, first[0], on[0]), lay(n2, first[1], on[1])) >= 0.2 - 1e-6 and not slanted(p2) + slanted(n2), (p2, n2, named))

    # (a pose turned against two terminals 0.2 mm apart, as they stand: no way at 45 / 90 keeps the legs apart; straight on they run as they come)
    ask = D._make_offset_connector_check((0.0, 0.0), (0.0, 0.2), (), 0.1, CFG, 1, 2)
    check('2. a start straight on is offered, one turned across the terminals is not, and the check says it turned one away',
          (ask(0.4, 0.1, 1, 0, layer='F.Cu'), ask.turned_away, ask(0.2, 0.5, 0.7, 0.7, layer='F.Cu'), ask.turned_away) == (True, False, False, True))

    # ---- 3
    def beside(grid, cfg=CFG, **kw):
        c = GridCoord(cfg.grid_step)
        line = [(*c.to_float(x, y), l) for x, y, l in grid]
        half = (cfg.track_width + cfg.diff_pair_gap) / 2
        its = [D.create_parallel_path_from_float(line, s, half) for s in (1, -1)]
        return D._process_via_positions(grid, list(its[0]), list(its[1]), c, cfg, 1, -1, half, 1, 2, **kw)

    def vias(path):
        return [a[:2] for a, b in zip(path, path[1:]) if a[2] != b[2]]
    for what, grid in (('straight on', [(50, 50, 0), (100, 50, 0), (100, 50, 1), (150, 50, 1)]), ('from a diagonal run', [(50, 50, 0), (80, 80, 0), (80, 80, 1), (120, 120, 1)]),
                       ('two via pairs on one run', [(50, 50, 0), (80, 50, 0), (80, 50, 1), (130, 50, 1), (130, 50, 0), (170, 50, 0)]), ('at a turn of 45', [(50, 50, 0), (100, 50, 0), (100, 50, 1), (140, 90, 1)]),
                       ('at a turn of 90', [(50, 50, 0), (100, 50, 0), (100, 50, 1), (100, 90, 1)]), ('a short lane before it', [(97, 50, 0), (100, 50, 0), (100, 50, 1), (150, 50, 1)])):
        p, n = beside(grid)
        check(f'3. beside a via pair, {what}: every piece at 45 / 90', not slanted(p) + slanted(n), (slanted(p) + slanted(n))[:3])
        clear = min(min(D._seg_seg_distance(*a[:2], *b[:2], *v, *v) for a, b in zip(path, path[1:]) if a[2] == b[2]) for path, o in ((p, n), (n, p)) for v in vias(o))
        if 'turn' not in what:
            check(f'3. ...the pair\'s gap kept along the run, the tracks clear of the partner\'s via ({what})', gap(p, n) >= 0.2 - 1e-4 and clear >= 0.225 + 0.05 + 0.1 - 1e-4, (gap(p, n), clear))
    wide = GridRouteConfig(track_width=0.2, clearance=0.1, diff_pair_gap=0.1, via_size=0.45, via_drill=0.2, layers=['F.Cu', 'B.Cu'], grid_step=0.1)
    grid = [(50, 50, 0), (100, 50, 0), (100, 50, 1), (140, 90, 1)]
    check('3. alike: two pitches, the same points', {len(q) for c in (CFG, wide) for q in beside(grid, c, alike=True)} == {len(grid) + 2 * D._VIA_SIDE}, [len(q) for c in (CFG, wide) for q in beside(grid, c, alike=True)])

    # ---- 4
    with tempfile.TemporaryDirectory() as d:
        a, b = os.path.join(d, 'a.kicad_pcb'), os.path.join(d, 'b.kicad_pcb')
        with open(a, 'w', encoding='utf-8') as fh:
            fh.write(pcb_text())
        json.dump({'board': {'design_settings': {'rules': {}}}, 'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.1, 'via_diameter': 0.45, 'via_drill': 0.2}]}},
                  open(a[:-4] + '_pro', 'w'))
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_diff.py'), a, b, '--nets', '/A_P', '/A_N', '/B_P', '/B_N', '--track-width', '0.1', '--diff-pair-gap', '0.1',
                            '--clearance', '0.1', '--via-size', '0.45', '--via-drill', '0.2', '--layers', 'F.Cu', 'B.Cu', '--grid-step', '0.1'], capture_output=True, text=True)
        if not os.path.exists(b):
            check('4. the board is routed', False, (r.stdout + r.stderr)[-500:])
        else:
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(b)
            mine = [s for s in pcb.segments if s.net_id != 5]
            bad = [(pcb.nets[s.net_id].name, s.start_x, s.start_y, s.end_x, s.end_y) for s in mine
                   if math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) > 0.1001 and not straight((s.start_x, s.start_y), (s.end_x, s.end_y), 1.5e-3)]
            by = {pcb.nets[i].name: (sum(s.net_id == i for s in mine), {s.layer for s in mine if s.net_id == i}) for i in (1, 2, 3, 4)}
            check('4. both pairs are laid, one of them over the other layer', all(v[0] for v in by.values()) and any('B.Cu' in v[1] for v in by.values()), by)
            check('4. no track longer than a grid step at another angle', not bad, bad[:4])
            q = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_drc.py'), b, '--clearance', '0.1', '--quiet'], capture_output=True, text=True)
            c = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_connected.py'), b, '--nets', '/A_P', '/A_N', '/B_P', '/B_N'], capture_output=True, text=True)
            check('4. connected, no violation', q.returncode == 0 and 'ALL NETS' in c.stdout, (q.stdout[-300:], c.stdout[-300:]))

    # ---- 5
    from kicad_parser import Pad
    from pcb_modification import StrictRemovalModel, strict_removable_segments

    def goes(tracks, graded, at=((0, 0), (10, 0.1), (0.1, 5))):
        pads = [Pad(component_ref=f'U{i}', pad_number='1', global_x=x, global_y=y, local_x=0, local_y=0, size_x=0.6, size_y=0.6, shape='rect', layers=['F.Cu'], net_id=7,
                    net_name='/N', rotation=0.0) for i, (x, y) in enumerate(at)]
        m = StrictRemovalModel(7, [Segment(*t, 0.1, 'F.Cu', 7) for t in tracks], [], pads, ['F.Cu', 'B.Cu'], keep_centre_stubs=graded)
        assert m.valid, 'BROKEN TEST: the model does not grade this net'
        return strict_removable_segments(m)
    leg = [(0, 0, 0.1, 0.1), (0.1, 0.1, 10, 0.1), (0.1, 0.1, 0.1, 5)]
    check('5. a leg\'s turn inside its pad: kept where the length is graded, else it goes', (goes(leg[:2], True, ((0, 0), (10, 0.1))), goes(leg[:2], False, ((0, 0), (10, 0.1)))) == (set(), {0}),
          (goes(leg[:2], True, ((0, 0), (10, 0.1))), goes(leg[:2], False, ((0, 0), (10, 0.1)))))
    two = [(0.2, 0.1, 10, 0.1), (0.2, 0.1, 0.1, 0.0), (0.1, 0.0, 0.1, 5)]
    check('5. a piece between two tracks that both stand in the pad goes on either', (goes(two, True), goes(two, False)) == ({1}, {1}), (goes(two, True), goes(two, False)))

    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    raise SystemExit(main())
