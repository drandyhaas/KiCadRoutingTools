#!/usr/bin/env python3
"""Issue 1181: the keep-out of a text on a solder mask covers what KiCad draws of it (py_router/mask_artwork.py, _text_box).

  python3 tests/test_1181_mask_text_box.py

KiCad sets a line lower than its size says, and tails ('g', '/', a bracket) hang under it. A box of the bare size left them out,
and a track laid right under the text ran over the tail of a slash: bare copper, and a solder_mask_bridge in KiCad's DRC.

1. for each justification, line count, line spacing, mirrored and turned text, the box covers every stroke kicad-cli plots,
   and is not much higher than they are;
2. under fine and under coarse rules, two nets that run under one text go round its tails (KiCad names an opening over two
   nets), and kicad-cli's DRC finds nothing of copper or mask.
"""
import json
import os
import re
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(os.path.dirname(TESTS_DIR), 'py_router'))
import run_utils                                                # noqa: E402
from synth import RoutingBoard                                  # noqa: E402
from kicad_oracle import find_kicad_cli                         # noqa: E402
from mask_artwork import extract_mask_artwork                   # noqa: E402

RULES = dict(fine=dict(track=0.127, clearance=0.15, via=0.45, drill=0.2, h2h=0.2),
             hostile=dict(track=0.2, clearance=0.2, via=0.6, drill=0.3, h2h=0.25))
KINDS = {'clearance', 'shorting_items', 'tracks_crossing', 'hole_clearance', 'track_width', 'copper_edge_clearance',
         'solder_mask_bridge'}
CLI = os.environ.get('KICAD_CLI') or find_kicad_cli(warn=False)
BAD = []


def check(ok, what):
    print(('   ok   ' if ok else '   FAIL ') + what)
    if not ok:
        BAD.append(what)


def text(s, x, y, size=1.0, pen=0.15, just='', angle=0, spacing=None, face=None):
    s = s.replace('\n', '\\n')
    sp = f' (line_spacing {spacing})' if spacing else ''
    j = f' (justify {just})' if just else ''
    face = f'(face "{face}") ' if face else ''
    return (f'  (gr_text "{s}" (at {x} {y} {angle}) (layer "F.Mask") (uuid "t{x}-{y}")\n'
            f'    (effects (font {face}(size {size} {size}) {sp} (thickness {pen})){j}))')


def plotted(path, td):
    """The strokes kicad-cli plots on F.Mask: (x1, y1, x2, y2, pen), y down as on the board (of a filled shape, its outline)"""
    out = os.path.join(td, 'plot')
    os.makedirs(out)
    subprocess.run([CLI, 'pcb', 'export', 'gerbers', '-l', 'F.Mask', '--no-x2', '-o', out + os.sep, path],
                   capture_output=True, check=True)
    [name] = [n for n in os.listdir(out) if 'F_Mask' in n]
    with open(os.path.join(out, name), encoding='utf-8') as f:
        g = f.read()
    scale = 10.0 ** -int(re.search(r'%FSLAX\d(\d)Y', g).group(1))
    pens = {n: float(w) for n, w in re.findall(r'%ADD(\d+)C,([\d.]+)', g)}
    pen, at, out, fill = 0.0, None, [], False
    for line in g.splitlines():
        if line in ('G36*', 'G37*'):
            fill = line == 'G36*'
        elif m := re.fullmatch(r'D(\d+)\*', line):
            pen = pens.get(m.group(1), 0.0)
        elif m := re.fullmatch(r'X(-?\d+)Y(-?\d+)D0([123])\*', line):
            to = int(m.group(1)) * scale, -int(m.group(2)) * scale
            if m.group(3) == '1':
                out.append((*at, *to, 1e-4 if fill else pen))
            at = to
    return out


def boxes(td):
    """1."""
    from shapely.geometry import LineString, Polygon
    cases = [dict(s=s, just=j) for s in ('AB/gQ', 'D2_P/\n(j$)', 'Mask {x}\nTWO\nyp|') for j in ('', 'top', 'bottom', 'left top')]
    cases += [dict(s='AB12'), dict(s='\u00c5\u00c9g'), dict(s='~{RST}'), dict(s='Ag\n'), dict(s='X\n\nAg'),
              dict(s='Ag\ngA', spacing=1.5), dict(s='gA\nAg', just='bottom', spacing=1.5), dict(s='AB/g', just='left mirror'),
              dict(s='AB/g', just='right bottom', angle=90), dict(s='D/g\nD/g', just='left', size=0.7, pen=0.175),
              dict(s='A\nB', spacing=2, face='Arial'), dict(s='A\nB\n', just='bottom', spacing=2, face='Arial')]
    b = RoutingBoard(w=150, h=150)
    b.pad('R1', 2, 2, 'A')
    at = [(20 + 28 * (i % 5), 20 + 28 * (i // 5)) for i in range(len(cases))]
    b.items += [text(x=x, y=y, **c) for (x, y), c in zip(at, cases)]
    path = os.path.join(td, 'texts.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    strokes = plotted(path, td)
    keep = extract_mask_artwork(b.text())
    for (x, y), c in zip(at, cases):
        mine = [LineString([s[:2], s[2:4]]).buffer(s[4] / 2) for s in strokes if abs(s[0] - x) < 13 and abs(s[1] - y) < 13]
        box = [p for p in (Polygon(k['polygon']) for k in keep) if p.centroid.distance(Polygon(
            [(x - 13, y - 13), (x + 13, y - 13), (x + 13, y + 13), (x - 13, y + 13)])) == 0]
        if len(box) != 1 or not mine:
            check(False, f'1. {c}: {len(box)} boxes, {len(mine)} strokes')
            continue
        out = max(g.difference(box[0]).area for g in mine)
        lo, hi = min(g.bounds[1] for g in mine), max(g.bounds[3] for g in mine)
        air = max(lo - box[0].bounds[1], box[0].bounds[3] - hi) if not c.get('angle') else 0
        if not c.get('face'):       # (KiCad's DRC heeds the spacing of stroke-font text, its plot does not)
            air -= (c.get('spacing', 1) - 1) * 1.68 * c['s'].count('\n')
        check(out < 1e-6 and air < 0.45, f'1. {c}: outside {out:.4f} mm2, over or under it at most {air:.2f} mm')


def routed(td, tag, r):
    """2. the straight ways of A and of B run over the tail of a slash each, 0.1 mm of it"""
    b = RoutingBoard(w=40, h=20)
    b.pad('R1', 3, 10, 'A')
    b.pad('R2', 19, 10, 'A')
    b.pad('R3', 21, 10, 'B')
    b.pad('R4', 37, 10, 'B')
    # (the slash ends 0.24 em and half a pen under the baseline, which is 1.05 - 1.17 / 2 em under the middle)
    tail = 2 * (1.05 - 1.17 / 2 + 0.24) + 0.075
    b.items.append(text('A/BBBB/C', 20, round(10 - r['track'] / 2 - tail + 0.1, 4), size=2.0))
    src, dst = (os.path.join(td, f'{tag}{e}.kicad_pcb') for e in ('', '-out'))
    with open(src, 'w', encoding='utf-8') as f:
        f.write(b.text())
    for p in (src, dst):
        with open(p[:-3] + 'pro', 'w', encoding='utf-8') as f:
            json.dump(dict(
                board=dict(design_settings=dict(rules=dict(
                    min_clearance=r['clearance'], min_track_width=r['track'], min_via_diameter=r['via'],
                    min_through_hole_diameter=r['drill'], min_hole_clearance=0.2, min_hole_to_hole=r['h2h'],
                    min_copper_edge_clearance=0.2))),
                meta=dict(filename='b.kicad_pro', version=1),
                net_settings=dict(classes=[dict(name='Default', clearance=r['clearance'], track_width=r['track'],
                                                via_diameter=r['via'], via_drill=r['drill'])], meta=dict(version=3))), f)
    run = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('route.py'), src, dst, '--nets', 'A', 'B',
                          '--escalation', 'board', '--track-width', str(r['track']), '--clearance', str(r['clearance']),
                          '--via-size', str(r['via']), '--via-drill', str(r['drill']),
                          '--hole-to-hole-clearance', str(r['h2h']), '--board-edge-clearance', '0.2'],
                         capture_output=True, text=True, encoding='utf-8')
    if run.returncode or not os.path.exists(dst):
        raise SystemExit(f'BROKEN TEST: route.py rc {run.returncode}: {run.stdout[-600:]} {run.stderr[-600:]}')
    subprocess.run([CLI, 'pcb', 'drc', '--format', 'json', '-o', dst + '.json', dst], capture_output=True)
    with open(dst + '.json', encoding='utf-8') as f:
        d = json.load(f)
    got = sorted(v['type'] for v in d['violations'] if v['type'] in KINDS), len(d['unconnected_items'])
    check(got == ([], 0), f'2. {tag}: joined and clean: {got}')


def main():
    if not CLI:
        print('SKIP: no kicad-cli')
        return 77                   # (run_all's word for a test that did not run)
    with tempfile.TemporaryDirectory() as td:
        boxes(td)
        for tag, r in RULES.items():
            routed(td, tag, r)
    print(f'{len(BAD)} failed' if BAD else 'all passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
