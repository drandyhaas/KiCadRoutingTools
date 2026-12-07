#!/usr/bin/env python3
"""A pour-launch weld inside a rule area forbidding tracks is turned down
before it is measured, and the launch cells come out the same.

`_pour_launch_region_cells` offers a plane net's fill cells near each pad as
launch cells, best first, each one passing `_launch_weld_test`: distance
scans against every foreign pad, track and via on the layer, then the
keep-out gate. Under a rule area forbidding tracks on the pour's layer the
gate turns every cell down, but only after the scans; a pour lying under
such an area across a long strip of parts asked them for every cell of
every rung (a GND step spent 1,700 s there).
`copper_keepout_gate(...).track_banned_at(layer, xs, ys)` says which points
lie in or on such an area; a track whose centreline passes through one is
one the gate refuses. The weld test answers no for those at once, and the
ladder drops them from its windows in one call.

Checks:
  1. soundness: on a #1777 board with areas added (one with a hole, one on
     B.Cu only, a finger column that binds some nets only), every point
     `track_banned_at` names is one the gate refuses a short track through;
     a point in the hole, off the area's layer or in the finger column is
     never named, and each plain area names some;
  2. the weld test gives the same verdict, cell by cell over the boards'
     areas and both layers, with the shortcut as without it;
  3. route.py offers the same launch cells at every ladder call, and writes
     the same board and summary, with the shortcut as without it: on two
     #1777 boards (`two` has two pads, so no ladder), and on `three` with its
     area moved to the B.Cu pour under U1 (U1 reaches that pour only by a
     via, so the ladder's windows round U1 lie under the area). There the
     shortcut fired and fewer foreign-copper scans ran.

    python3 tests/test_weld_banned_cells.py
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from run_utils import evidence                                  # noqa: E402
from kicad_parser import parse_kicad_pcb, Segment               # noqa: E402
from routing_config import GridRouteConfig, GridCoord           # noqa: E402
from check_drc import copper_keepout_gate                       # noqa: E402
import single_ended_routing as ser                              # noqa: E402

FIX = os.path.join(TESTS_DIR, 'fixtures', '1777')
FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(f"  {'PASS' if cond else 'FAIL'} {name}" + (f'  [{detail}]' if detail else ''))


def load(name):
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(evidence(os.path.join(FIX, name + '.kicad_pcb')))
    gnd = next(nid for nid, n in pcb.nets.items() if n.name == 'GND')
    return pcb, gnd


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def soundness():
    pcb, gnd = load('three')
    pcb.board_info.keepouts = list(pcb.board_info.keepouts) + [
        dict(name='holed', polygon=rect(26, 4, 34, 12), holes=[rect(28, 6, 32, 10)],
             layers=['F.Cu'], tracks_allowed=False, vias_allowed=True),
        dict(name='back only', polygon=rect(4, 14, 12, 18), holes=[],
             layers=['B.Cu'], tracks_allowed=False, vias_allowed=True),
        dict(name='finger column', polygon=rect(4, 2, 8, 6), holes=[],
             layers=['F.Cu'], tracks_allowed=False, vias_allowed=True,
             finger_band='column', nets=['GND']),
    ]
    gate = copper_keepout_gate(pcb)
    check('1. the gate carries track_banned_at', callable(getattr(gate, 'track_banned_at', None)))
    xs, ys = np.meshgrid(np.arange(2.0, 36.0, 0.137), np.arange(1.0, 20.0, 0.137))
    xs, ys = xs.ravel(), ys.ravel()
    unsound = 0
    named = {}
    for layer in ('F.Cu', 'B.Cu'):
        hit = gate.track_banned_at(layer, xs, ys)
        named[layer] = (xs[hit], ys[hit])
        for x, y in zip(xs[hit], ys[hit]):
            seg = Segment(start_x=x, start_y=y, end_x=x + 0.05, end_y=y, width=0.2,
                          layer=layer, net_id=gnd)
            unsound += not gate(segments=[seg])
    check('1. every named point is one the gate refuses a track through', unsound == 0,
          f'{unsound} not refused')
    fx, fy = named['F.Cu']
    bx, by = named['B.Cu']
    in_hole = ((fx > 28) & (fx < 32) & (fy > 6) & (fy < 10)).sum()
    in_finger = ((fx > 4) & (fx < 8) & (fy > 2) & (fy < 6)).sum()
    check('1. no point in the hole is named', in_hole == 0, str(in_hole))
    check('1. no point in the finger column is named', in_finger == 0, str(in_finger))
    check('1. the B.Cu-only area is named on B.Cu and not on F.Cu',
          ((bx > 4) & (bx < 12) & (by > 14) & (by < 18)).sum() > 0
          and ((fx > 4) & (fx < 12) & (fy > 14) & (fy < 18)).sum() == 0)
    check('1. the holed ring and the board\'s own area are named on F.Cu',
          ((fx > 26) & (fx < 34) & (fy > 4) & (fy < 12)).sum() > 0
          and ((fx > 18) & (fx < 22) & (fy > 8) & (fy < 12)).sum() > 0)


def plain_gate(real):
    """The same gate without the shortcut: what the weld test read before."""
    def wrap(pcb_data, *a, **k):
        g = real(pcb_data, *a, **k)
        if g is None:
            return None
        return lambda segments=(), vias=(): g(segments=segments, vias=vias)
    return wrap


def verdicts():
    import check_drc
    real = check_drc.copper_keepout_gate
    for name in ('three', 'two', 'bridge-ko'):
        pcb, gnd = load(name)
        cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'])
        coord = GridCoord(cfg.grid_step)
        pts = [(x, y, li) for x in np.arange(15.03, 25.0, 0.071)
               for y in np.arange(5.02, 15.0, 0.071) for li in (0, 1)]
        fast = ser._launch_weld_test(pcb, gnd, cfg, coord, cfg.layers, frozenset())
        check_drc.copper_keepout_gate = plain_gate(real)
        try:
            slow = ser._launch_weld_test(pcb, gnd, cfg, coord, cfg.layers, frozenset())
        finally:
            check_drc.copper_keepout_gate = real
        a = [fast(*p) for p in pts]
        b = [slow(*p) for p in pts]
        diff = sum(x != y for x, y in zip(a, b))
        check(f'2. {name}: the weld test says the same for {len(pts)} cells', diff == 0
              and 0 < sum(a) < len(a), f'{diff} differ, {sum(a)} pass')


WRAP = r'''
import atexit, runpy, sys
sys.path.insert(0, sys.argv[1])
mode, script = sys.argv[2], sys.argv[3]
sys.argv = sys.argv[3:]
import check_drc
import single_ended_routing as ser
count = {'scans': 0, 'banned': 0}
real_gate = check_drc.copper_keepout_gate
def gate(pcb_data, *a, **k):
    g = real_gate(pcb_data, *a, **k)
    if g is None:
        return None
    if mode == 'off':
        return lambda segments=(), vias=(): g(segments=segments, vias=vias)
    tb = g.track_banned_at
    def banned(layer, xs, ys):
        r = tb(layer, xs, ys)
        count['banned'] += int(r.sum())
        return r
    g.track_banned_at = banned
    return g
check_drc.copper_keepout_gate = gate
real_scan = ser._seg_foreign_seg_dist
def scan(*a, **k):
    count['scans'] += 1
    return real_scan(*a, **k)
ser._seg_foreign_seg_dist = scan
import hashlib
cells_seen = hashlib.sha256()
count['ladders'] = 0
real_cells = ser._pour_launch_region_cells
def cells(*a, **k):
    out = real_cells(*a, **k)
    count['ladders'] += 1
    cells_seen.update(repr(sorted((c, sorted(m.items())) for c, m in out.items())).encode())
    return out
ser._pour_launch_region_cells = cells
atexit.register(lambda: print('COUNTS', count['scans'], count['banned'], count['ladders'],
                              cells_seen.hexdigest()))
runpy.run_path(script, run_name='__main__')
'''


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


def area_to_back(td):
    """`three` with its rule area on B.Cu, under the B.Cu pour round U1."""
    t = open(evidence(os.path.join(FIX, 'three.kicad_pcb')), encoding='utf-8').read()
    k = t.find('(keepout')
    z = t.rfind('(zone', 0, k)
    head = t[z:k]
    assert head.count('(layer "F.Cu")') == 1, 'the fixture\'s rule area moved'
    path = os.path.join(td, 'three-back.kicad_pcb')
    open(path, 'w', encoding='utf-8').write(
        t[:z] + head.replace('(layer "F.Cu")', '(layer "B.Cu")') + t[k:])
    return path


def route_ab():
    env = dict(os.environ, PYTHONPATH=ROOT, PYTHONIOENCODING='utf-8', KRT_NO_BANNER='1')
    with tempfile.TemporaryDirectory() as td:
        wrap = os.path.join(td, 'wrap.py')
        open(wrap, 'w').write(WRAP)
        boards = [('three', os.path.join(FIX, 'three.kicad_pcb')),
                  ('two', os.path.join(FIX, 'two.kicad_pcb')),
                  ('three-back', area_to_back(td))]
        for name, src in boards:
            out = {}
            for mode in ('on', 'off'):
                o = os.path.join(td, f'{name}.{mode}.kicad_pcb')
                j = os.path.join(td, f'{name}.{mode}.json')
                r = subprocess.run(
                    [sys.executable, '-X', 'utf8', wrap, os.path.join(ROOT, 'py_router'), mode,
                     os.path.join(ROOT, 'py_router', 'route.py'),
                     evidence(src), o, '--nets', '*',
                     '--layers', 'F.Cu', 'B.Cu', '--escalation', 'off', '--no-fix-drc-settings',
                     '--json-out', j],
                    capture_output=True, text=True, env=env, cwd=ROOT)
                if r.returncode != 0:
                    check(f'3. {name} {mode}: route.py ran', False,
                          f'rc={r.returncode} {(r.stdout + r.stderr)[-800:]}')
                    return
                c = re.findall(r'COUNTS (\d+) (\d+) (\d+) (\w+)', r.stdout)[-1]
                c = [int(c[0]), int(c[1]), int(c[2]), c[3]]
                out[mode] = (board_text(o), summary(j), c)
            on, off = out['on'], out['off']
            check(f'3. {name}: the routed board is the same text with the shortcut as without',
                  on[0] == off[0] and len(on[0]) > 1000)
            check(f'3. {name}: so is the route summary', on[1] == off[1] and bool(on[1]))
            check(f'3. {name}: the ladder offered the same launch cells, call by call',
                  on[2][2] == off[2][2] and on[2][3] == off[2][3]
                  and (name == 'two' or on[2][2] > 0),
                  f'{on[2][2]} ladder call(s)')
            if name == 'three-back':
                check(f'3. {name}: the shortcut turned welds down and fewer scans ran',
                      on[2][1] > 0 and on[2][0] < off[2][0], f'on {on[2]} off {off[2]}')


def main():
    soundness()
    verdicts()
    route_ab()
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}): ' + '; '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
