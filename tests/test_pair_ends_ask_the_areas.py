#!/usr/bin/env python3
"""A differential pair's own tracks ask the areas where the board allows no track, as every other track does.

  python3 tests/test_pair_ends_ask_the_areas.py

The pair map keeps the pair's CENTRELINE out of such an area. The two legs' ways from their pads to that line, and the copper of a
crossover, are laid as given pieces: from a wide pad's edge one ran 5 mm straight through another part's area, and shipped.

1. diff_pair_routing._connector_grazes_foreign_copper names such an area: on its layers, for a track, after the copper that is in the way;
2. _end_ways: of a leg's two ways the one outside the area; where both run through it, the finished lay is what is refused;
3. diff_pair_crossover._board_clear: a crossover's track and its via;
4. a board routed by route_diff.py, two wide pads 12 mm apart, an area between one of them and the pair's start: no copper of the pair in it,
   and the pair is laid; without the area the same leg runs through that place.
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import diff_pair_routing as D                                                       # noqa: E402
from check_drc import keepout_census                                                # noqa: E402
from diff_pair_crossover import _board_clear                                        # noqa: E402
from eight_ways import ways                                                         # noqa: E402
from kicad_parser import BoardInfo, Net, Segment, Via, parse_kicad_pcb              # noqa: E402
from kicad_writer import generate_rule_area_sexpr                                   # noqa: E402
from routing_config import GridRouteConfig                                          # noqa: E402

BAD, N = [], [0]
CFG = GridRouteConfig(track_width=0.1, clearance=0.1, diff_pair_gap=0.1, via_size=0.45, via_drill=0.2, layers=['F.Cu', 'B.Cu'], grid_step=0.1)


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


class Board:
    """what the pair's own checks read of a board: its tracks, and its areas"""

    def __init__(self, areas=(), segments=()):
        self.segments, self.vias, self.pads_by_net, self.zones, self.footprints = list(segments), [], {}, [], {}
        self.nets = {i: Net(net_id=i, name=n) for i, n in ((1, '/D_P'), (2, '/D_N'), (3, '/X'))}
        self.board_info = BoardInfo({}, ['F.Cu', 'B.Cu'], board_bounds=(0, 0, 40, 40))
        self.board_info.keepouts = [dict(polygon=[(x0, y0), (x1, y0), (x1, y1), (x0, y1)], holes=[], layers=set(layers), name='A', in_footprint=True,
                                         tracks_allowed=tracks, vias_allowed=vias, copper_pour_allowed=False)
                                    for (x0, y0, x1, y1), layers, tracks, vias in areas]


def track(x0, y0, x1, y1, net=1, layer='F.Cu'):
    return Segment(x0, y0, x1, y1, 0.1, layer, net)


def pcb_text(area):
    """one part with two wide pads 12 mm apart, one with two close ones 18 mm to the right; AREA: a no-tracks area between the lower wide pad and the middle"""
    out = ['(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")\n (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n (net 0 "")\n',
           ' (net 1 "/A_P")\n (net 2 "/A_N")\n']
    for ref, x, pads in (('LS1', 10, ((-6.0, '3.2 1.8'), (6.0, '3.2 1.8'))), ('U2', 28, ((-0.25, '0.9 0.3'), (0.25, '0.9 0.3')))):
        out.append(f' (footprint "t:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} 20) (property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS"))\n')
        out += [f'  (pad "{k + 1}" smd rect (at 0 {y}) (size {s}) (layers "F.Cu" "F.Mask") (net {k + 1} "{("/A_P", "/A_N")[k]}") (uuid "{ref}{k}"))\n' for k, (y, s) in enumerate(pads)]
        out.append(' )\n')
    if area:
        out.append(generate_rule_area_sexpr(['F.Cu', 'B.Cu'], [(10.6, 21.5), (12.6, 21.5), (12.6, 23.6), (10.6, 23.6)], 'NO TRACKS'))
    out.append('\n (gr_rect (start 5 5) (end 35 35) (stroke (width 0.1) (type solid)) (layer "Edge.Cuts") (uuid "e"))\n)\n')
    return ''.join(out)


def routed(d, area):
    """the pair step's board: (the parsed board, its log)"""
    a, b = os.path.join(d, f'a{area:d}.kicad_pcb'), os.path.join(d, f'b{area:d}.kicad_pcb')
    with open(a, 'w', encoding='utf-8') as fh:
        fh.write(pcb_text(area))
    with open(a[:-3] + 'pro', 'w', encoding='utf-8') as fh:
        json.dump({'board': {'design_settings': {'rules': {}}}, 'net_settings': {'classes': [
            {'name': 'Default', 'clearance': 0.1, 'track_width': 0.1, 'via_diameter': 0.45, 'via_drill': 0.2}]}}, fh)
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_diff.py'), a, b, '--nets', '/A_P', '/A_N', '--track-width', '0.1',
                        '--diff-pair-gap', '0.1', '--clearance', '0.1', '--via-size', '0.45', '--via-drill', '0.2', '--layers', 'F.Cu', 'B.Cu', '--grid-step', '0.1'],
                       capture_output=True, text=True)
    if not os.path.exists(b):
        return None, r.stdout + r.stderr
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(b), r.stdout


def main():
    box = (10, 10, 12, 12)
    F, both = ('F.Cu',), ('F.Cu', 'B.Cu')

    # ---- 1
    graze = lambda segs, board: D._connector_grazes_foreign_copper(segs, board, 1, 2, CFG)     # noqa: E731
    got = graze([track(9, 9, 9, 13), track(11, 9, 11, 13, 2)], Board([(box, F, False, True)]))
    check('1. a leg through a no-tracks area is named, and which piece', bool(got) and got[0] == 'area' and got[2].net_id == 2 and "keep-out rule area A" in got[1].why, got)
    check('1. ...beside it, on a layer it does not cover, or in one that allows tracks: nothing',
          [graze(s, Board([a])) for s, a in (([track(9, 9, 9, 13)], (box, F, False, True)), ([track(11, 9, 11, 13, 1, 'B.Cu')], (box, F, False, True)),
                                             ([track(11, 9, 11, 13)], (box, both, True, False)))] == [None] * 3)
    got = graze([track(11, 9, 11, 13)], Board([(box, F, False, True)], [track(10, 9.5, 12, 9.5, 3)]))
    check('1. ...a foreign track in the way is named first: that one can be taken out', bool(got) and got[0] == 'track', got)

    # ---- 2 (P from its pad 3 mm below the pair's start: straight up and then over, or over and then up)
    pads, first, on = ((10.0, 8.0), (10.0, 2.0)), ((11.0, 5.1), (11.0, 4.9)), ((14.0, 5.1), (14.0, 4.9))
    ends = lambda board: D._end_ways(*pads, [(*first[0], 0), (*on[0], 0)], [(*first[1], 0), (*on[1], 0)], CFG.layers, CFG, board, 1, 2)     # noqa: E731
    free, _n = ends(Board())
    other = next(w for w in ways(pads[0], first[0]) if w[1:-1] != free[1:-1])
    # (an area round the corner of the way it takes on an empty board)
    cx, cy = free[1]
    p, _n = ends(Board([((cx - 0.15, cy - 0.15, cx + 0.15, cy + 0.15), F, False, True)]))
    check('2. of a leg\'s two ways the one outside the area', p[1:-1] == other[1:-1] and p[1:-1] != free[1:-1], (free, p))
    wall = Board([((9, 6, 12, 7), F, False, True)])
    p, n = ends(wall)
    got = graze(D._way_segments(p, 1, 'F.Cu', 0.1) + D._way_segments(n, 2, 'F.Cu', 0.1), wall)
    check('2. both through it: a lay from there is refused, by the area\'s name', bool(got) and got[0] == 'area', got)

    # ---- 3
    board = Board([(box, both, False, False)])
    via = lambda x, y: Via(x=x, y=y, size=0.45, drill=0.2, layers=['F.Cu', 'B.Cu'], net_id=1)     # noqa: E731
    check('3. a crossover\'s track and its via in the area are refused, each', all('keep-out rule area A' in _board_clear(s, v, board, CFG)
                                                                                   for s, v in (([track(11, 9, 11, 13)], []), ([], [via(11, 11)]))))
    check('3. ...beside it they stand', _board_clear([track(9, 9, 9, 13)], [via(8, 8)], board, CFG) == '')

    # ---- 4
    with tempfile.TemporaryDirectory() as d:
        (plain, log0), (pcb, log1) = routed(d, False), routed(d, True)
        if plain is None or pcb is None:
            check('4. both boards are routed', False, (log0 if plain is None else log1)[-600:])
        else:
            with contextlib.redirect_stdout(io.StringIO()):
                its = parse_kicad_pcb(os.path.join(d, 'a1.kicad_pcb')).board_info.keepouts
            assert len(its) == 1, 'BROKEN TEST: the area is not read'
            there = keepout_census(plain, both, areas=its)
            check('4. without the area a leg runs through that place (else this board shows nothing)', bool(there) and max(r['inside_mm'] for r in there) > 1.0, there)
            rows = keepout_census(pcb, both)
            check('4. with it no copper of the pair is in it', rows == [], rows)
            laid = {n: sum(s.net_id == n for s in pcb.segments) for n in (1, 2)}
            check('4. ...and both tracks are laid', min(laid.values()) > 0, (laid, log1[-900:]))

    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    raise SystemExit(main())
