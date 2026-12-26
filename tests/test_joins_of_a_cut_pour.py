#!/usr/bin/env python3
"""The straps that join a cut pour.

A ground pour on the front is cut into pieces by another net's tracks, and the
back is closed by them but for one channel.

  1. Between two halves lies a piece 3 mm wide. The strap from the left ends on
     it, and the one from the right must still find a place there: a strap is
     copper of the same net, only the holes of its vias keep others away. (Kept
     off it as from another net's, the second join found the piece closed.)
  2. Where the two halves come closest there is no way across. The strap must
     start where the short way does, not where the halves are nearest: from the
     48 points nearest that spot alone it ran 48 mm, the short way is 23.
  3. The weld of a link KiCad still misses is laid as wide as it goes without
     a via or a millimetre more than the narrow one. Between two tracks that
     let 0.2 mm through and no more, the one for 0.8 mm went round them or
     dived under. A net that is asked to carry 0.4 mm still goes round.
  4. A strap that one gate of 0.7 mm lets through at 0.2 mm is as wide as its
     net is asked to be on both sides of the gate, not 0.2 mm all the way.

    python3 tests/test_joins_of_a_cut_pour.py
"""
import contextlib
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in ('py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, p))

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + what + ('' if cond or not detail else f'  -- {detail}'))
    if not cond:
        FAILS.append(what)


def track(x1, y1, x2, y2, layer):
    return f'(segment (start {x1} {y1}) (end {x2} {y2}) (width 0.2) (layer "{layer}") (net 2))'


def walls(*points):
    return [track(*a, *b, 'F.Cu') for a, b in zip(points, points[1:])]


def bundle(free, w=40, h=30):
    """The other net's tracks on the back, 0.4 mm apart, wherever `free(x, y)` does not keep them out."""
    out, y = [], 0.6
    while y < h - 0.5:
        run = []
        for x in [0.6 + 0.2 * i for i in range(int(5 * (w - 1)))] + [None]:
            if x is not None and not free(x, y):
                run.append(x)
            else:
                if len(run) > 1:
                    out.append(track(round(run[0], 2), round(y, 2), round(run[-1], 2), round(y, 2), 'B.Cu'))
                run = []
        y += 0.4
    return out


def joins(pours, pads, tracks, asked=0.2):
    """The joins of the cut pour of a net asked to be `asked` mm wide: (straps laid, mm, vias, what was said, the straps'
    tracks)."""
    import plane_region_connector as prc
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    s = ('(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6)) (paper "A4")\n'
         '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n(net 0 "") (net 1 "GND") (net 2 "SIG")\n'
         '(gr_rect (start 0 0) (end 40 30) (stroke (width 0.05) (type solid)) (fill no) (layer "Edge.Cuts"))\n')
    for ring in pours:
        s += ('(zone (net 1) (net_name "GND") (layer "F.Cu") (hatch edge 0.5) (connect_pads yes (clearance 0.2)) '
              '(min_thickness 0.2) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts '
              + ' '.join(f'(xy {x} {y})' for x, y in ring) + ')))\n')
    for i, (x, y) in enumerate(pads):
        s += (f'(footprint "T:C" (layer "F.Cu") (at {x} {y}) (property "Reference" "C{i}" (at 0 0 0) (layer "F.SilkS"))'
              f' (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "GND")))\n')
    out = io.StringIO()
    with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(out):
        path = os.path.join(d, 'cut.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(s + '\n'.join(tracks) + '\n)\n')
        pcb = parse_kicad_pcb(path)
        cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.15, via_size=0.6, via_drill=0.3, track_width=0.2,
                              power_net_widths={1: asked})
        obstacles, layer_map = prc.build_base_obstacles({1}, cfg.layers, pcb, cfg, 0.2, 0.2, 0.25)
        segs, vias, made, _paths, _cp = prc.route_disconnected_regions(
            1, 'GND', 'F.Cu', (0, 0, 40, 30), pcb, cfg, obstacles, layer_map, zone_layers={'F.Cu'},
            max_track_width=2.0, min_track_width=0.2, hole_to_hole_clearance=0.25)
    return made, sum(math.dist(g['start'], g['end']) for g in segs), vias, out.getvalue(), segs


def weld_between(apart, asked=0.2):
    """The oracle's weld of a 20 mm link on the back between two tracks of another net, `apart` to each side of it, for a
    net asked to be `asked` mm wide: (its rows: a track's layer, width and ends, a via's place; what was said)."""
    import test_oracle_links_repeatable as links
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    plain, of_net = links._board, GridRouteConfig.get_net_track_width

    def board(path):
        plain(path)
        text = open(path, encoding='utf-8').read().rstrip()
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text[:-1] + ''.join(
                f'  (segment (start 12 {20 + d}) (end 28 {20 + d}) (width 0.2) (layer "B.Cu") (net "B"))\n'
                for d in (-apart, apart)) + ')\n')

    def cli(path, *_a, **_k):
        pcb = parse_kicad_pcb(path)
        welded = sum(1 for g in pcb.segments if pcb.nets[g.net_id].name == 'A') > len(links.TRACKS)
        return [] if welded else links.ANSWER_1[:1]
    links._board, GridRouteConfig.get_net_track_width = board, lambda _self, _net, _layer: asked
    try:
        said, rows = links._run_oracle(cli, islands={})
    finally:
        links._board, GridRouteConfig.get_net_track_width = plain, of_net
    return rows, said


def mm_of(rows):
    return sum(math.dist(r[2:4], r[4:6]) for r in rows if len(r) == 6)


def widest(rows):
    return max((r[1] for r in rows if len(r) == 6), default=0)


def main():
    print('1. two straps end on one small piece')
    whole = [(0.5, 0.5), (39.5, 0.5), (39.5, 29.5), (0.5, 29.5)]
    cuts = [track(18.5, 0.6, 18.5, 29.4, 'F.Cu'), track(21.5, 0.6, 21.5, 29.4, 'F.Cu'),
            track(18.5, 13, 21.5, 13, 'F.Cu'), track(18.5, 17, 21.5, 17, 'F.Cu')]
    made, mm, vias, said, _segs = joins([whole], [(5, 15), (20, 15), (35, 15)],
                                        cuts + bundle(lambda x, y: 15.7 < x < 24.3 and 13.1 < y < 16.9))
    ok('both halves are joined to the piece between them', made == 2 and 'FAILED' not in said, said[-600:])
    holes = [(v['x'], v['y']) for v in vias]
    apart = min((math.dist(a, b) for i, a in enumerate(holes) for b in holes[:i]), default=9)
    ok('the holes of their vias keep their distance', apart >= 0.3 + 0.25 - 1e-6, f'{apart:.3f} mm')

    print('2. no way where the halves are nearest')
    left = [(0.5, 0.5), (19.5, 0.5), (19.5, 8), (12, 8), (12, 29.5), (0.5, 29.5)]
    right = [(20.5, 0.5), (39.5, 0.5), (39.5, 29.5), (28, 29.5), (28, 8), (20.5, 8)]
    middle = [(15, 14), (25, 14), (25, 24), (15, 24)]
    ring = walls((13.5, 12.5), (26.5, 12.5), (26.5, 25.5), (13.5, 25.5), (13.5, 12.5))
    made, mm, _vias, said, _segs = joins(
        [left, right, middle], [(5, 15), (17, 22), (35, 15)],
        ring + walls((20, 0.6), (20, 12.5)) + walls((20, 25.5), (20, 29.4))
        + bundle(lambda x, y: (6 < x < 21 and 14.8 < y < 17.2) or (19 < x < 21.6 and 14.8 < y < 22.2)
                 or (19 < x < 34 and 19.8 < y < 22.2)))
    ok('all three pieces are joined', made == 2 and 'FAILED' not in said, said[-600:])
    ok('by the short way', mm < 40, f'{mm:.1f} mm of strap')
    print('3. the width is no reason for a detour')
    rows, said = weld_between(0.45)
    ok('past two tracks a wide weld does not fit between: straight on, narrow',
       [r for r in rows if len(r) == 2] == [] and mm_of(rows) < 21 and widest(rows) < 0.4, f'{rows}\n{said[-900:]}')
    rows, said = weld_between(3.0)
    ok('past two it does fit between: as wide as it goes', mm_of(rows) < 21 and widest(rows) >= 0.8, f'{rows}')
    rows, said = weld_between(0.45, asked=0.4)
    ok('past the first two for a net of 0.4 mm: round them, at 0.4', min(r[1] for r in rows if len(r) == 6) >= 0.4,
       f'{rows}\n{said[-900:]}')
    print('4. narrow at the gate only')
    left, right = ([(a, .5), (b, .5), (b, 29.5), (a, 29.5)] for a, b in ((.5, 12), (28, 39.5)))
    made, _mm, _vias, said, segs = joins(
        [left, right], [(5, 15), (35, 15)],
        [track(12.5, .6 + .4 * i, 27.5, .6 + .4 * i, 'F.Cu') for i in range(73)]
        + [track(20, 13, 20, 14.55, 'B.Cu'), track(20, 15.45, 20, 17, 'B.Cu')]
        + bundle(lambda x, y: 13.1 < y < 16.9), asked=0.5)
    thin = sum(math.dist(g['start'], g['end']) for g in segs if g['width'] < 0.5 - 1e-6)
    ok('the strap is 0.5 mm wide but for the gate', made == 1 and 0 < thin < 4 < sum(
        math.dist(g['start'], g['end']) for g in segs) - thin, f"{thin:.1f} mm thin; {[(g['width'], g['start'], g['end']) for g in segs]}\n{said[-400:]}")
    if FAILS:
        print(f'\n{len(FAILS)} FAILED: {FAILS}')
        sys.exit(1)
    print('\nall checks passed')


if __name__ == '__main__':
    main()
