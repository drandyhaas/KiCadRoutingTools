#!/usr/bin/env python3
"""#2089 follow-up: rule-area regions are ranked by their CLEARANCE rule's
place in the file, not by the first rule that names their area.

Every reader of the area composition (`_classify`, `pair_excess`,
`pair_value`) takes the later region in the list as KiCad's last matching
rule. `derive` made one region per area at the FIRST rule naming it, so a
track_width rule on area XR ahead of the clearance rules put XR's region
first although its clearance rule comes last:

    (rule "xw" (constraint track_width (min 0.2mm)) (condition "A.insideArea('XR')"))
    (rule "yc" (constraint clearance (min 0.1mm))   (condition "A.insideArea('YR')"))
    (rule "xc" (constraint clearance (min 0.5mm))   (condition "A.insideArea('XR')"))

The fixture (tests/fixtures/2089/width_rule_first.*) is the issue's board
with YR (12..18 x 7..13) over the 1.0 mm break in the locked W track and XR
(13..17 x 8..12) inside it, over the break and W's two ends. KiCad holds S
through the break at 'xc' (kicad-cli: two violations, 0.5 mm asked, 0.3 mm
actual, when it runs straight through); the router priced the overlap at
'yc' and ran S through.

Checks:
  1. `derive` lists the regions in clearance-rule order;
  2. the overlap is classified to XR, and `pair_value` prices it at 'xc';
  3. a width reads the later width rule, whatever the list order;
  4. route.py lays no S copper within 0.5 mm of W, and check_drc is clean.
"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace

import numpy as np

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, TESTS)
from run_utils import check, evidence  # noqa: E402

PY = [sys.executable, '-X', 'utf8']
FIX = os.path.join(TESTS, 'fixtures', '2089')
NAME = 'width_rule_first'
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def staged(td):
    for ext in ('.kicad_pcb', '.kicad_pro', '.kicad_dru'):
        shutil.copy(evidence(os.path.join(FIX, NAME + ext), 'the fixture'),
                    os.path.join(td, NAME + ext))
    return os.path.join(td, NAME + '.kicad_pcb')


def derived():
    print("1-2. the regions are ranked by their clearance rule")
    import area_clearance
    from design_rules import DesignRules
    from kicad_parser import parse_kicad_pcb
    with tempfile.TemporaryDirectory() as td:
        board = staged(td)
        pcb = parse_kicad_pcb(board)
        rules = DesignRules.from_project(pcb, board)
    cfg = SimpleNamespace(clearance=0.15, layer_clearances={}, track_width=0.2,
                          via_size=0.5, grid_step=0.05, layers=['F.Cu'])
    area = area_clearance.derive(rules, pcb, cfg)
    got = [(r.area, r.value) for r in area.regions]
    ok([a for a, _ in got] == ['YR', 'XR'], f"YR ('yc') before XR ('xc'): {got}")
    xr = [i for i, r in enumerate(area.regions) if r.area == 'XR'][0]
    # a cell at the break, in both areas
    gx, gy = int(round(15.0 / 0.05)), int(round(10.0 / 0.05))
    ok(area.keep_point('cell', gx, gy, 0, cfg, xr), "the cell at the break is XR's")
    ok(area.pair_value(xr, -1, 0.15, 'F.Cu') == 0.5
       and area.pair_value(-1, xr, 0.15, 'F.Cu') == 0.5,
       "and a pair bound by XR is priced at 'xc'")
    yr = 1 - xr
    ok(area.pair_value(yr, xr, 0.15, 'F.Cu') == 0.5,
       "a pair bound by both is priced at 'xc', the later rule")

    print("3. a width reads the later width rule")
    from shapely.geometry import box
    from area_clearance import AreaClearance, Region
    a = Region('a', 'A', 0.3, box(0, 0, 2, 2), frozenset(['F.Cu']), 0.0, width=0.12)
    b = Region('b', 'B', 0.2, box(0, 0, 2, 2), frozenset(['F.Cu']), 0.0, width=0.15)
    a.order, b.order = 1, 2            # b's clearance rule is later
    try:
        a.width_order, b.width_order = 4, 3  # a's width rule is later
    except AttributeError:
        ok(False, "a region carries its width rule's place in the file")
        return
    two = AreaClearance([a, b], ['F.Cu'])
    i = two.region_of_segment(0.5, 1.0, 1.5, 1.0, 'F.Cu', 0.1, kind='width')
    ok(i == 0, f"the width comes from A, whose width rule is later (got region {i})")
    j = two.region_of_segment(0.5, 1.0, 1.5, 1.0, 'F.Cu', 0.1, kind='clearance')
    ok(j == 1, f"the clearance from B, whose clearance rule is later (got region {j})")


def seg_gap(a, b):
    from shapely.geometry import LineString
    la = LineString([(a.start_x, a.start_y), (a.end_x, a.end_y)])
    lb = LineString([(b.start_x, b.start_y), (b.end_x, b.end_y)])
    return la.distance(lb) - a.width / 2.0 - b.width / 2.0


def routed():
    print("4. route.py holds S at 'xc' from W")
    from kicad_parser import parse_kicad_pcb
    with tempfile.TemporaryDirectory() as td:
        board = staged(td)
        out = os.path.join(td, 'out.kicad_pcb')
        summary = os.path.join(td, 'out.json')
        check(PY + [os.path.join(REPO, 'py_router', 'route.py'), board, out,
                    '--nets', 'S', '--layers', 'F.Cu', '--clearance', '0.15',
                    '--track-width', '0.2', '--json-out', summary],
              accept=True, timeout=900)
        with open(evidence(summary, 'the summary'), encoding='utf-8') as fh:
            doc = json.load(fh)
        pcb = parse_kicad_pcb(evidence(out, 'the routed board'))
        nid = {n.name: i for i, n in pcb.nets.items()}
        ws = [s for s in pcb.segments if s.net_id == nid['W']]
        ss = [s for s in pcb.segments if s.net_id == nid['S']]
        ok(len(ws) == 2, "W's two pieces are on the board")
        gap = min((seg_gap(s, w) for s in ss for w in ws), default=None)
        print(f"     S routed: {doc.get('routed_single')}, closest S copper to W: {gap}")
        ok(gap is None or gap >= 0.5 - 1e-3, f"no S copper within 0.5 mm of W (got {gap})")
        r = subprocess.run(PY + [os.path.join(REPO, 'py_router', 'check_drc.py'), out,
                                 '--clearance-margin-mm', '0.0005'],
                           capture_output=True, text=True, encoding='utf-8',
                           errors='replace', cwd=REPO, timeout=900)
        text = (r.stdout or '') + (r.stderr or '')
        graded = re.search(r'NO DRC VIOLATIONS FOUND|FOUND \d+ DRC VIOLATIONS', text)
        if graded is None:
            raise AssertionError(f"BROKEN TEST: check_drc printed no verdict\n{text[-1200:]}")
        ok(graded.group(0) == 'NO DRC VIOLATIONS FOUND' and r.returncode == 0,
           f"check_drc is clean (got: {graded.group(0)})")


def main():
    derived()
    routed()
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
