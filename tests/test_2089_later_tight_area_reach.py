#!/usr/bin/env python3
"""#2089: a later, tighter rule area's reach outranks an earlier area's core.

KiCad holds a pair at the LAST matching rule in file order. The obstacle map
composes one stamp per rule area; a TIGHT area (rule above the run's base
clearance) keeps its stamp over a ring round it and over the laid copper that
touches it, grown by the rule's reach, because KiCad binds such copper along
its whole extent. The ring used to claim only the cells NO area's core owned,
so where it overlapped an EARLIER area's core that core's (looser) stamp alone
priced the cells and the router laid copper the later rule forbids.

The fixture (tests/fixtures/2089/later_tight_area.*): 30 x 20 mm, net S pads
at (4,10) and (26,10) on F.Cu; a locked 0.2 mm net-W track at x=15 with a
1.0 mm break round y=10 (0.3 mm from a 0.2 mm S track through it to W); rule
area LOWB (12..18 x 7..13) over the break, rule area HIGHA (13..17 x
1.5..3) over the far end of W's upper piece:

    (rule "lowb"  (constraint clearance (min 0.1mm)) (condition "A.insideArea('LOWB')"))
    (rule "higha" (constraint clearance (min 0.5mm)) (condition "A.insideArea('HIGHA')"))

W's upper piece touches HIGHA, so KiCad grades it against S at 0.5 mm even in
LOWB (kicad-cli: "rule 'higha' clearance 0.5000 mm; actual 0.3365 mm" when S
runs straight through the break). With the rules in the other order the same
board grades clean (lowb is then last), so the precedence is file order, not
the tighter value.

Checks:
  1. the composition: a later tight region's ring keeps the cells an earlier
     region's core owns; an earlier tight region's ring does not keep the
     cells a later region's core owns;
  2. route.py on the fixture lays no S copper within 0.5 mm of W's upper
     piece, and check_drc grades the board clean.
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
NAME = 'later_tight_area'
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def composition():
    print("1. a later tight region's ring outranks an earlier region's core")
    from shapely.geometry import box
    from area_clearance import AreaClearance, Region
    cfg = SimpleNamespace(grid_step=0.1, layers=['F.Cu'])
    loose_core = box(1.0, 1.0, 3.0, 3.0)
    tight_core = box(3.5, 1.0, 4.5, 3.0)        # ring 1.0 reaches x 2.5
    # cells in the loose core and in the tight region's ring, not its core
    cells = np.array([[gx, gy, 0] for gx in range(26, 30) for gy in range(12, 28)],
                     dtype=np.int32)

    def regions(tight_first):
        loose = Region('lo', 'LO', 0.1, loose_core, frozenset(['F.Cu']), 0.0)
        tight = Region('hi', 'HI', 0.5, tight_core, frozenset(['F.Cu']), 1.0)
        rs = [tight, loose] if tight_first else [loose, tight]
        for k, r in enumerate(rs):
            r.order = k
        return AreaClearance(rs, ['F.Cu'])

    later = regions(tight_first=False)
    ok(len(later.keep('cells', cells, cfg, 0)) == len(cells),
       "the earlier (loose) region keeps its core")
    ok(len(later.keep('cells', cells, cfg, 1)) == len(cells),
       f"the later tight region's ring keeps the same {len(cells)} cells "
       f"(got {len(later.keep('cells', cells, cfg, 1))})")
    ok(len(later.keep('cells', cells, cfg, None)) == 0, "and the outside stamp none")
    spans = np.array([[gx, 12, 27, 0] for gx in range(26, 30)], dtype=np.int32)
    got = later.keep('cell_spans', spans, cfg, 1)
    n = int((got[:, 2] - got[:, 1] + 1).sum()) if len(got) else 0
    ok(n == len(cells), f"spans alike ({n} of {len(cells)} cells)")
    ok(later.keep_point('cell', 27, 20, 0, cfg, 1), "one cell alike")

    earlier = regions(tight_first=True)
    ok(len(earlier.keep('cells', cells, cfg, 1)) == len(cells),
       "rules in the other order: the later (loose) region keeps its core")
    ok(len(earlier.keep('cells', cells, cfg, 0)) == 0,
       "and the earlier tight region's ring does not reach into it")


def seg_gap(a, b):
    """Edge-to-edge distance between two tracks."""
    from shapely.geometry import LineString
    la = LineString([(a.start_x, a.start_y), (a.end_x, a.end_y)])
    lb = LineString([(b.start_x, b.start_y), (b.end_x, b.end_y)])
    return la.distance(lb) - a.width / 2.0 - b.width / 2.0


def routed():
    print("2. route.py keeps S at the later rule's value from W")
    from kicad_parser import parse_kicad_pcb
    with tempfile.TemporaryDirectory() as td:
        for ext in ('.kicad_pcb', '.kicad_pro', '.kicad_dru'):
            shutil.copy(evidence(os.path.join(FIX, NAME + ext), 'the fixture'),
                        os.path.join(td, NAME + ext))
        board = os.path.join(td, NAME + '.kicad_pcb')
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
        upper = [s for s in pcb.segments if s.net_id == nid['W'] and min(s.start_y, s.end_y) < 5]
        ss = [s for s in pcb.segments if s.net_id == nid['S']]
        ok(len(upper) == 1, "W's upper piece is on the board")
        gap = min((seg_gap(s, upper[0]) for s in ss), default=None)
        print(f"     S routed: {doc.get('routed_single')}, open: "
              f"{doc.get('failed_single')}{doc.get('open_single')}, "
              f"closest S copper to W's upper piece: {gap}")
        ok(gap is None or gap >= 0.5 - 1e-3,
           f"no S copper within 0.5 mm of W's upper piece (got {gap})")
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
    composition()
    routed()
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
