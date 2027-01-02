#!/usr/bin/env python3
"""Our own fill of the pours (pour_fill, grid_router.fill_pours) gives what KiCad's does.

One board, a field of 14 mm for each question; what KiCad 10.0.6 made of it stands in KICAD. Where KiCad is installed it
is asked again and the two fills are held against each other, edge to edge.

- a via, a track, a pad and an unplated hole of other nets in a pour, each at its own distance;
- a pour that a wall of tracks parts but for a gap: one of 0.099 mm, a hair under the least width, KiCad fills, and not one
  of 0.09;
- a plated pad of the pour's net on four spokes;
- a pour over another net's: the half of the upper one that hangs on no pad goes, the lower one is filled there, and the
  lower one's pad has no spokes on that side: KiCad settled on them while the upper one's ground was still taken;
- two pours of one priority: the one with the larger uuid keeps its ground;
- a pour near a higher one is opened twice: how far it reaches into slots 1 um wider than the least width, which a via shuts;
- an outline that runs out along a line and back on it.

On a board of its own, one neck of 0.0955 mm between two pieces of a pour, at the last corner of the one in KiCad's row of outlines and the
first of the other: KiCad passes it over, joins it where a third piece that stands between them in the row lies to the right, and not where that
lies to the left.

And `fill_board` writes the board with them: read back from the file each island is there, as large, its holes cut open. A
clearance rule beside the board holds in place of the pour's own clearance, but not one of a file that KiCad refuses.

    python3 tests/test_pour_fill.py
"""
import json
import os
import sys
import tempfile

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

NETS = ['', 'GND', 'A', 'B']
#: each pour: its net, priority, the last of its uuid, its outline, how it joins pads; and KiCad's pieces and mm2
POURS = {
    'knock-outs': ('GND', 0, 1, [(0, 0), (12, 0), (12, 12), (0, 12)], ' yes'),
    'spokes': ('GND', 0, 2, [(14, 0), (26, 0), (26, 12), (14, 12)], ''),
    'lower': ('GND', 0, 3, [(28, 0), (40, 0), (40, 12), (28, 12)], ''),
    'upper': ('A', 1, 4, [(34.8, 1), (38, 1), (38, 11), (34.8, 11)], ' yes'),
    'alike, smaller uuid': ('GND', 2, 5, [(42, 0), (50, 0), (50, 12), (42, 12)], ' yes'),
    'alike, larger uuid': ('B', 2, 6, [(48, 0), (54, 0), (54, 12), (48, 12)], ' yes'),
    'there and back': ('GND', 0, 7, [(56, 0), (68, 0), (68, 12), (62, 12), (62, 15), (62, 12), (56, 12)], ' yes'),
    'gap of 0.099': ('GND', 0, 8, [(70, 0), (82, 0), (82, 12), (70, 12)], ' yes'),
    'gap of 0.090': ('GND', 0, 9, [(84, 0), (96, 0), (96, 12), (84, 12)], ' yes'),
    'opened twice': ('GND', 0, 10, [(98, 0), (110, 0), (110, 12), (98, 12)], ' yes'),
    'beside it': ('A', 1, 11, [(99, 10), (109, 10), (109, 11.5), (99, 11.5)], ' yes'),
}
KICAD = {
    'knock-outs': (1, 137.2604), 'spokes': (1, 141.3257), 'lower': (1, 123.9894),
    'upper': (1, 11.8356), 'alike, smaller uuid': (1, 69.5308), 'alike, larger uuid': (1, 71.9972),
    'there and back': (1, 143.9972), 'gap of 0.099': (1, 136.9178), 'gap of 0.090': (2, 136.9081),
    'opened twice': (1, 105.8227), 'beside it': (1, 14.9972),
}
#: each slot: its middle, how far beside that the via stands; and how far KiCad fills it
SLOTS = {100: (0, 4.6896), 102.6: (0.05, 4.6896), 105.2: (0.12, 4.7038), 107.8: (0.2, 4.7252)}


def board(folder):
    """The board and its project: clearance 0.1 mm, pours 0.2 mm, least width 0.1 mm."""
    ids = iter(range(100, 1000))

    def uid():
        return '(uuid "00000000-0000-4000-8000-%012d")' % next(ids)

    def via(x, y, net):
        return f'(via (at {x} {y}) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net {NETS.index(net)}) {uid()})'

    def pad(x, y, net, kind='smd', size=1, drill='', layers='"F.Cu" "F.Mask"'):
        net = f'(net {NETS.index(net)} "{net}")' if net else ''
        shape = 'rect' if kind == 'smd' else 'circle'
        return (f'(footprint "x:y" (layer "F.Cu") {uid()} (at {x} {y}) (attr smd) (pad "1" {kind} {shape} (at 0 0) (size {size} {size}) '
                f'{drill} (layers {layers}) {net} {uid()}))')

    every = '"*.Cu" "*.Mask"'
    parts = [
        via(3, 3, 'A'), f'(segment (start 2 6) (end 5 8) (width 0.25) (layer "F.Cu") (net 2) {uid()})', pad(8, 3, 'A'),
        pad(8, 7, '', 'np_thru_hole', 1, '(drill 1)', every),
        pad(20, 6, 'GND', 'thru_hole', 1.6, '(drill 0.8)', every),
        pad(34, 8, 'GND', 'thru_hole', 1.6, '(drill 0.8)', every),
        f'(segment (start 34.5 5) (end 38.5 5) (width 0.2) (layer "F.Cu") (net 3) {uid()})', pad(36.5, 3, 'A'),
    ]
    for x, gap in ((76, 0.099), (90, 0.09)):        # (half a track, and 0.2005 mm, are kept on each side)
        out = 0.1 + 0.2005 + gap / 2
        parts += [f'(segment (start {a:.6f} 6) (end {b:.6f} 6) (width 0.2) (layer "F.Cu") (net 2) {uid()})' for a, b in ((x - 7, x - out), (x + out, x + 7))]
        parts += [pad(x, 3, 'GND'), pad(x, 9, 'GND')]
    for x, (beside, _) in SLOTS.items():
        parts += [f'(segment (start {x + k * 0.351:.6f} 2) (end {x + k * 0.351:.6f} 5) (width 0.2) (layer "F.Cu") (net 2) {uid()})' for k in (-1, 1)]
        parts.append(via(x + beside, 5.2, 'A'))
    parts += [pad(104, 8, 'GND'), pad(104, 10.7, 'A', size=0.5)]
    for net, priority, k, outline, join in POURS.values():
        points = ' '.join(f'(xy {x} {y})' for x, y in outline)
        parts.append(f'(zone (net {NETS.index(net)}) (net_name "{net}") (layer "F.Cu") (uuid "00000000-0000-4000-8000-{k:012d}") (hatch edge 0.5) '
                     f'(priority {priority}) (connect_pads{join} (clearance 0.2)) (min_thickness 0.1) (filled_areas_thickness no) '
                     f'(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.4)) (polygon (pts {points})))')
    path = os.path.join(folder, 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0") (general (thickness 1.6) (legacy_teardrops no)) (paper "A3") '
                '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user)) (setup (pad_to_mask_clearance 0)) '
                + ' '.join(f'(net {i} "{n}")' for i, n in enumerate(NETS)) + f' (gr_rect (start -5 -5) (end 115 20) (stroke (width 0.1) (type solid)) (fill no) (layer "Edge.Cuts") {uid()}) '
                + ' '.join(parts) + ')')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_hole_clearance': 0.15, 'min_copper_edge_clearance': 0.3, 'max_error': 0.005}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3}]}, 'meta': {'version': 3}}, f)
    return path


#: the pour round one neck, and how many pieces KiCad makes of it
NECKS = {
    'alone': ([(0, 0), (7.9, 0), (7.9, 12), (0, 12)], 2),
    'a third piece to the right': ([(14, 0), (26, 0), (26, 12), (14, 12)], 2),
    'a third piece to the left': ([(28, 0), (39.9, 0), (39.9, 12), (31, 12), (31, 11), (28, 11)], 3),
}


def necks(folder):
    """A wall of a track, a via 0.0955 mm beside its clearance, and a track from that to the left: two pieces, above and below, and one neck"""
    ids = iter(range(100, 1000))

    def uid():
        return '(uuid "00000000-0000-4000-8000-%012d")' % next(ids)

    def track(x0, y0, x1, y1):
        return f'(segment (start {x0:.6f} {y0}) (end {x1:.6f} {y1}) (width 0.2) (layer "F.Cu") (net 2) {uid()})'

    def pad(x, y):
        return f'(footprint "x:y" (layer "F.Cu") {uid()} (at {x} {y}) (attr smd) (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "GND") {uid()}))'

    parts = [track(31, -1, 31, 13), pad(24.5, 6), pad(29.3, 6)]
    for wall, left in ((8, -0.5), (22, 13.5), (40, 31)):
        x = wall - 0.2005 - 0.0955 - 0.3255
        parts += [track(wall, -1, wall, 13), track(left, 6, x, 6), pad(wall - 4, 3), pad(wall - 4, 9),
                  f'(via (at {x:.6f} 6) (size 0.45) (drill 0.1) (layers "F.Cu" "B.Cu") (net 2) {uid()})']
    for outline, _ in NECKS.values():
        points = ' '.join(f'(xy {x} {y})' for x, y in outline)
        parts.append(f'(zone (net 1) (net_name "GND") (layer "F.Cu") {uid()} (hatch edge 0.5) (connect_pads yes (clearance 0.1)) (min_thickness 0.1) '
                     f'(filled_areas_thickness no) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.4)) (polygon (pts {points})))')
    path = os.path.join(folder, 'n.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0") (general (thickness 1.6) (legacy_teardrops no)) (paper "A3") '
                '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user)) (setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "GND") (net 2 "A") '
                f'(gr_rect (start -5 -5) (end 45 20) (stroke (width 0.1) (type solid)) (fill no) (layer "Edge.Cuts") {uid()}) ' + ' '.join(parts) + ')')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_hole_clearance': 0.15, 'min_copper_edge_clearance': 0.3, 'max_error': 0.0025}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.2, 'via_diameter': 0.45, 'via_drill': 0.1}]}, 'meta': {'version': 3}}, f)
    return path


def area(ring):
    return abs(sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(ring, [*ring[1:], ring[0]]))) / 2


def size(piece):
    return sum(area(r) * (1 if k == 0 else -1) for k, r in enumerate(piece))


def far(a, b):
    """How far the corners of the rings A lie from the sides of the rings B at most."""
    sides = np.array([(*p, *q) for r in b for p, q in zip(r, [*r[1:], r[0]]) if p != q])
    d = sides[:, 2:] - sides[:, :2]
    worst = 0.0
    for p in (p for r in a for p in r):
        v = np.array(p) - sides[:, :2]
        t = np.clip((v * d).sum(1) / (d * d).sum(1), 0, 1)
        worst = max(worst, float(np.hypot(*(v - t[:, None] * d).T).min()))
    return worst


def main():
    import pour_fill
    from kicad_exact_fill import _filled_by_kicad, parse_filled_islands
    from kicad_parser import parse_kicad_pcb
    with tempfile.TemporaryDirectory() as folder:
        path = board(folder)
        ours = {n: [[[(x / 1e6, y / 1e6) for x, y in r.tolist()] for r in piece] for piece in fill] for n, fill in zip(POURS, pour_fill.fill(parse_kicad_pcb(path)))}
        for n, (pieces, mm2) in KICAD.items():
            got = len(ours[n]), sum(map(size, ours[n]))
            assert got[0] == pieces and abs(got[1] - mm2) < 0.002, f'{n}: {got[0]} pieces of {got[1]:.4f} mm2, KiCad {pieces} of {mm2}'
            print(f'PASS {n}: {got[0]} pieces, {got[1]:.4f} mm2, KiCad {mm2}')
        for x, (_, end) in SLOTS.items():
            # (where the lowest side of the fill crosses the middle of the slot)
            sides = [(p, q) for r in ours['opened twice'][0] for p, q in zip(r, [*r[1:], r[0]]) if (p[0] - x) * (q[0] - x) <= 0 and p[0] != q[0]]
            got = max(y for y in (p[1] + (q[1] - p[1]) * (x - p[0]) / (q[0] - p[0]) for p, q in sides) if y < 5)
            assert abs(got - end) < 0.0015, f'the slot at {x}: filled as far as {got:.4f}, by KiCad {end}'
        print(f'PASS a pour opened twice reaches into {len(SLOTS)} slots as far as KiCad has it')
        path_n = necks(folder)
        made = [len(fill) for fill in pour_fill.fill(parse_kicad_pcb(path_n))]
        assert made == [n for _, n in NECKS.values()], f'one neck between two pieces, {", ".join(NECKS)}: {made} pieces'
        print(f'PASS one neck between two pieces, {", ".join(NECKS)}: {made} pieces as in KiCad')
        filled = os.path.join(folder, 'filled.kicad_pcb')
        islands, text = pour_fill.fill_board(path, filled)
        with open(filled, encoding='utf-8') as f:
            assert f.read() == text
        for net in {v[0] for v in POURS.values()}:
            want = [ours[n] for n, v in POURS.items() if v[0] == net]
            rings = islands[net, 'F.Cu']
            assert len(rings) == sum(map(len, want)) and abs(sum(map(area, map(np.ndarray.tolist, rings))) - sum(size(piece) for its in want for piece in its)) < 1e-4, net
        back = parse_filled_islands(text)
        for net in {v[0] for v in POURS.values()}:
            want = sorted(size(piece) for n, v in POURS.items() if v[0] == net for piece in ours[n])
            got = sorted(map(area, back[net, 'F.Cu']))
            assert len(got) == len(want) and all(abs(a - b) < 1e-4 for a, b in zip(got, want)), f'{net}: {got} in the file, {want} made'
        print(f'PASS the board written with them: {sum(map(len, back.values()))} islands in the file, as large as they were made')
        for more, kept in (('', False), (' (constraint via_hole (min 0.2mm))', True)):          # (a constraint KiCad does not know)
            with open(path[:-9] + 'kicad_dru', 'w', encoding='utf-8') as f:
                f.write(f'(version 1)\n(rule "wide" (constraint clearance (min 0.4mm)){more})\n')
            first = sum(map(size, next(iter([[[(x / 1e6, y / 1e6) for x, y in r.tolist()] for r in piece] for piece in fill] for fill in pour_fill.fill(parse_kicad_pcb(path))))))
            assert (abs(first - KICAD['knock-outs'][1]) < 0.002) == kept, f'with the rule{more}: {first:.4f} mm2'
        os.remove(path[:-9] + 'kicad_dru')
        print('PASS a clearance rule holds, and none of a file that KiCad refuses')
        theirs = _filled_by_kicad(path, path)
        if theirs is None:
            print('SKIP the edges beside those of KiCad: no KiCad here')
            return
        theirs = parse_filled_islands(theirs)
        assert len(parse_filled_islands(_filled_by_kicad(path_n, path_n))['GND', 'F.Cu']) == sum(n for _, n in NECKS.values()), 'KiCad makes other pieces round the neck now'
        for net in {v[0] for v in POURS.values()}:
            a = [r for n, v in POURS.items() if v[0] == net for piece in ours[n] for r in piece]
            b = theirs[net, 'F.Cu']
            pieces = sum(len(ours[n]) for n, v in POURS.items() if v[0] == net)
            assert len(b) == pieces, f'{net}: {pieces} pieces, KiCad {len(b)}'
            d = max(far(a, b), far(b, a))
            assert d < 0.01, f'{net}: an edge {d:.4f} mm off that of KiCad'
            print(f'PASS {net}: {pieces} pieces as in KiCad now, no edge more than {d:.4f} mm off')


if __name__ == '__main__':
    main()
