#!/usr/bin/env python3
"""The pour-launch ladder skips the windows that miss a fill region's box,
and offers the launch cells it offered before.

`_pour_launch_region_cells` asks, for every fill region of a plane net and
every pad not yet on it, four windows of the fill raster for that region's
cells. On a pour of many islands almost every window holds none: the region
is somewhere else. `ZoneFillModel.label_boxes` gives each region's index
box, and a window that misses it is not scanned.

Checks:
  1. on an in-repo board's pours (with copper laid across them, so they
     break into islands): each region's box is the extent of its cells,
     every region has one, and no window holding a region's cell misses the
     box (random windows);
  2. the boxes are kept per label array and not carried to an updated model;
  3. a route step over a poured board (a subprocess) writes the same board,
     tracks and vias, and the same summary with the boxes as with a model
     that has none -- and the ladder ran in both and asked for the boxes.

    python3 tests/test_pour_launch_region_boxes.py
"""
import contextlib
import io
import json
import os
import random
import re
import subprocess
import sys
import tempfile

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from run_utils import evidence                          # noqa: E402
from kicad_parser import parse_kicad_pcb, Segment, Via   # noqa: E402
import plane_fill_model as pfm                          # noqa: E402
from pcb_modification import bump_copper_epoch          # noqa: E402

FAILS = []
BOARD = os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb')


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(f"  {'PASS' if cond else 'FAIL'} {name}" + (f'  [{detail}]' if detail else ''))


def boxes_on(name, layer):
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(evidence(os.path.join(ROOT, 'kicad_files', name)))
    zone = next(z for z in pcb.zones if z.layer == layer and z.net_id and z.polygon)
    foreign = next(n for n in pcb.nets if n and n != zone.net_id)
    xs = [p[0] for p in zone.polygon]
    ys = [p[1] for p in zone.polygon]
    rng = random.Random(5)
    # long tracks across the pour cut it into islands
    for _ in range(14):
        x = rng.uniform(min(xs) + 3, max(xs) - 3)
        pcb.segments.append(Segment(start_x=x, start_y=min(ys) - 1, end_x=x + rng.uniform(-8, 8),
                                    end_y=max(ys) + 1, width=0.3, layer=layer, net_id=foreign))
    m = pfm.get_zone_model(pcb, zone)
    bx = m.label_boxes()
    labels = m.labels.all()
    n = int(labels.max())
    good = bx is not None and sorted(bx) == sorted(int(v) for v in np.unique(labels) if v > 0)
    for lb in (bx or {}):
        ii, jj = np.nonzero(labels == lb)
        good = good and bx[lb] == (ii.min(), ii.max() + 1, jj.min(), jj.max() + 1)
    check(f'1. {name} {layer}: each of {n} regions has the box of its cells', good and n >= 4)
    missed = away = 0
    nx, ny = labels.shape
    for _ in range(4000):
        i0, j0 = rng.randrange(nx), rng.randrange(ny)
        i1, j1 = min(nx, i0 + rng.randrange(1, 60)), min(ny, j0 + rng.randrange(1, 60))
        win = labels[i0:i1, j0:j1]
        for lb in np.unique(win):
            if lb > 0:
                missed += not pfm.box_meets_window(bx[int(lb)], i0, i1, j0, j1)
        # ...and a window clear of the box by one cell is told so
        b = bx[rng.choice(sorted(bx))]
        away += (pfm.box_meets_window(b, b[1], b[1] + 5, b[2], b[3])
                 or pfm.box_meets_window(b, b[0], b[1], b[2] - 7, b[2])
                 or not pfm.box_meets_window(b, b[1] - 1, b[1] + 5, b[3] - 1, b[3] + 2))
    check(f'1. {name} {layer}: no window holding a region\'s cell misses its box',
          missed == 0, f'{missed} missed')
    check(f'1. {name} {layer}: a window beside the box is told apart from one on its corner',
          away == 0, f'{away} wrong')
    check('2. the boxes are kept', m.label_boxes() is bx)
    pcb.vias.append(Via(x=(min(xs) + max(xs)) / 2, y=(min(ys) + max(ys)) / 2, size=0.8,
                        drill=0.4, layers=['F.Cu', 'B.Cu'], net_id=foreign))
    bump_copper_epoch(pcb)
    m2 = pfm.get_zone_model(pcb, zone)
    b2 = m2.label_boxes()
    ok2 = m2 is not m and b2 is not bx
    for lb in b2:
        ii, jj = np.nonzero(m2.labels.all() == lb)
        ok2 = ok2 and b2[lb] == (ii.min(), ii.max() + 1, jj.min(), jj.max() + 1)
    check('2. an updated model reads its own', ok2)


WRAP = r'''
import atexit, runpy, sys
sys.path.insert(0, sys.argv[1])
mode, script = sys.argv[2], sys.argv[3]
sys.argv = sys.argv[3:]
import plane_fill_model as pfm
import single_ended_routing as ser
real = pfm.ZoneFillModel.label_boxes
count = {'asked': 0, 'ladder': 0}
def boxes(self):
    count['asked'] += 1
    return None if mode == 'off' else real(self)
pfm.ZoneFillModel.label_boxes = boxes
real_ladder = ser._pour_launch_region_cells
def ladder(*a, **kw):
    count['ladder'] += 1
    return real_ladder(*a, **kw)
ser._pour_launch_region_cells = ladder
atexit.register(lambda: print('COUNTS', count['asked'], count['ladder']))
runpy.run_path(script, run_name='__main__')
'''


def run(td, mode, args, name):
    env = dict(os.environ, PYTHONPATH=ROOT, PYTHONIOENCODING='utf-8', KRT_NO_BANNER='1')
    wrap = os.path.join(td, 'wrap.py')
    open(wrap, 'w').write(WRAP)
    r = subprocess.run([sys.executable, '-X', 'utf8', wrap, os.path.join(ROOT, 'py_router'), mode,
                        os.path.join(ROOT, 'py_router', name), *args],
                       capture_output=True, text=True, env=env, cwd=ROOT)
    assert r.returncode == 0, f'{name} {mode} rc={r.returncode}\n{r.stdout[-1500:]}\n{r.stderr[-800:]}'
    return r.stdout


def board_text(path):
    return re.sub(r'\((uuid|tstamp) "?[0-9a-fA-F-]+"?\)', '(uuid X)',
                  open(evidence(path), encoding='utf-8').read())


def summary(path):
    d = json.load(open(evidence(path)))
    drop = re.compile(r'(time|seconds|elapsed|_s$)')

    def strip(o):
        if isinstance(o, dict):
            return {k: strip(v) for k, v in o.items() if not drop.search(k)}
        if isinstance(o, list):
            return [strip(v) for v in o]
        return o
    return strip(d)


def route_ab():
    with tempfile.TemporaryDirectory() as td:
        poured = os.path.join(td, 'poured.kicad_pcb')
        run(td, 'on', [evidence(BOARD), poured, '--nets', 'GND', '--plane-layers', 'B.Cu'],
            'route_planes.py')
        out = {}
        for mode in ('on', 'off'):
            o = os.path.join(td, f'{mode}.kicad_pcb')
            j = os.path.join(td, f'{mode}.json')
            # (a fresh output path each run: no leftover project to read back)
            log = run(td, mode, [evidence(poured), o, '--nets', '*', '--json-out', j],
                      'route.py')
            c = [int(x) for x in re.findall(r'COUNTS (\d+) (\d+)', log)[-1]]
            out[mode] = (board_text(o), summary(j), c)
        on, off = out['on'], out['off']
        check('3. the routed board is the same text with the boxes as without',
              on[0] == off[0] and len(on[0]) > 10000)
        check('3. so is the route summary', on[1] == off[1] and bool(on[1]))
        check('3. the ladder ran and asked for the boxes in both runs',
              on[2][1] > 0 and on[2][0] > 0 and off[2][0] == on[2][0],
              f'on {on[2]} off {off[2]}')


def main():
    boxes_on('kit-dev-coldfire-xilinx_5213.kicad_pcb', 'In2.Cu')
    boxes_on('flat_hierarchy.kicad_pcb', 'B.Cu')
    route_ab()
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}): ' + '; '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
