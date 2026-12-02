#!/usr/bin/env python3
"""#2107: kicad_drc_compare grades its --baseline at the FINAL's edge rule.

A route step may record a copper-to-edge rule the input never declared
(`--board-edge-clearance 0.5` on a board with no project). The comparator used
to stage each board at its OWN rule, so the input's pads standing between the
two values were reported by KiCad on the final only, subtracted from nothing,
and read as KICAD-ONLY copper of the run, on a board where the run laid nothing
near an edge.

The fixture is an in-repo board copied twice, with no routing: `in` has no
project, `out` sits beside a project recording a 0.2 mm Default class and a
0.5 mm edge rule. Two of the board's pads stand inside 0.5 mm of the outline.

  1. compare_board_data(out, baseline=in) reports kicad == 0 and no
     KICAD-ONLY item; the two pads are pre-existing (on main: kicad == 2);
  2. non-vacuity: a track 0.3 mm from the outline, added to `out` only, is
     still counted -- the fix does not pass by dropping edge items.

Needs kicad-cli; without it the file prints SKIP and exits 77.

    python3 tests/test_2107_baseline_edge_rule.py
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(TESTS_DIR, 'stress'))
sys.path.insert(0, TESTS_DIR)

from kicad_oracle import find_kicad_cli          # noqa: E402
from run_utils import evidence                   # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'tigard.kicad_pcb')
EDGE = 0.5
# a +3V3 track whose copper stands 0.3 mm inside the left outline (x = 30)
TRACK = ('\t(segment (start 30.4 50) (end 30.4 52) (width 0.2) (layer "F.Cu") '
         '(net "+3V3") (uuid "2107aaaa-0000-4000-8000-000000000001"))\n')
failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}"
          f"{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


def stage(d, add_track=False):
    """`in` (no project) and `out` (project with the edge rule) in `d`."""
    os.makedirs(d, exist_ok=True)
    src = evidence(BOARD, 'fixture board')
    inp, out = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'out.kicad_pcb')
    shutil.copy(src, inp)
    text = open(src, encoding='utf-8').read()
    if add_track:
        end = text.rstrip().rfind(')')
        text = text[:end] + TRACK + text[end:]
    with open(out, 'w', encoding='utf-8') as f:
        f.write(text)
    with open(os.path.join(d, 'out.kicad_pro'), 'w') as f:
        # what a route step records: its Default-class clearance and the
        # edge rule it routed at (the comparator grades at the recorded class)
        json.dump({'board': {'design_settings': {'rules': {
            'min_clearance': 0.0, 'min_copper_edge_clearance': EDGE}}},
            'net_settings': {'classes': [
                {'name': 'Default', 'clearance': 0.2, 'track_width': 0.2}]}}, f)
    return evidence(inp, 'baseline board'), evidence(out, 'final board')


def main():
    if not find_kicad_cli():
        print('SKIP: kicad-cli not found -- the comparison was not run')
        return 77
    import kicad_drc_compare as kdc
    tmp = tempfile.mkdtemp(prefix='t2107_')
    try:
        print('1: the input pads inside the final\'s edge rule cancel')
        inp, out = stage(os.path.join(tmp, 'a'))
        with contextlib.redirect_stdout(io.StringIO()):
            d = kdc.compare_board_data(out, baseline=inp)
        check('kicad-cli graded the final', d and not d.get('skip'), str(d))
        if d and not d.get('skip'):
            edge_only = [v for v in d['kicad_only_items']
                         if v['type'] == 'copper_edge_clearance']
            check('no router-attributable KiCad item (kicad == 0)',
                  d['kicad'] == 0, f"kicad={d['kicad']}")
            check('no KICAD-ONLY edge item', not edge_only, str(edge_only))
            check('the pads were graded and subtracted as pre-existing',
                  d['kicad_preexisting'] > 0, str(d['kicad_preexisting']))

        print('2: a track the final adds near the edge is still counted')
        inp, out = stage(os.path.join(tmp, 'b'), add_track=True)
        with contextlib.redirect_stdout(io.StringIO()):
            d2 = kdc.compare_board_data(out, baseline=inp)
        check('kicad-cli graded the final with the track',
              d2 and not d2.get('skip'), str(d2))
        if d2 and not d2.get('skip'):
            check('KiCad counts the added track against the run',
                  d2['kicad'] >= 1, f"kicad={d2['kicad']}")
            items, err = kdc.kicad_items_for(out, d2['graded_clearance'])
            hit = [v for v in items or []
                   if v['type'] == 'copper_edge_clearance' and '+3V3' in v['nets']]
            check('KiCad reports the track as a copper_edge_clearance item',
                  not err and bool(hit), err or str(len(items or [])))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print(f"\n{'FAIL: ' + ', '.join(failures) if failures else 'PASS'}")
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
