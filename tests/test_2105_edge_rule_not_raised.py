#!/usr/bin/env python3
"""#2105: the DRC writeback raises no declared copper-to-edge rule.

`route.py --board-edge-clearance 0.5` on a board whose project declares
`min_copper_edge_clearance` 0.3 wrote 0.5 into the output project. KiCad then
graded the board's own pads, which no step touched, at 0.5 and failed every one
between 0.3 and 0.5. The documented contract is only-loosen. (Raised to the
fab's 0.2 mm it was until #2319, with the same result for the pads between;
that distance is asked of what we lay by a rule of its own now,
test_what_we_lay_keeps_off_the_edge.py.)

  1. the project writer (apply_targets_to_project over compute_targets):
     a declared rule is kept under a stricter routed edge, loosened to a routed
     edge below it, and left where it is under the fab's minimum; a rule the
     project leaves out stays left out;
  2. the in-run floor sync's writes reach PROJECT_WRITES_JSON (they used to
     be printed once, in-run, and missing from the step's JSON line);
  3. route.py on an in-repo board declaring 0.3, at --board-edge-clearance
     0.5: the output project keeps 0.3, and check_drc at 0.5 finds no edge
     row on the routed board (the flag still kept the new copper 0.5 away).

    python3 tests/test_2105_edge_rule_not_raised.py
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
sys.path.insert(0, TESTS_DIR)

import fix_kicad_drc_settings as fk          # noqa: E402
from run_utils import evidence, run_step      # noqa: E402

BOARD = os.path.join(TESTS_DIR, 'fixtures', 'run25', 'esp_prog_placed.kicad_pcb')
SUBFAB = os.path.join(TESTS_DIR, 'fixtures', '1449', 'edge_neck.kicad_pcb')
KEY = 'min_copper_edge_clearance'
failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}"
          f"{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


def write(declared, routed):
    """(rule after the project writer, its change strings)."""
    rules = {} if declared is None else {KEY: declared}
    proj = {'board': {'design_settings': {'rules': rules}}}
    changes = fk.apply_targets_to_project(
        proj, fk.compute_targets(edge_clearance=routed), {})
    return proj['board']['design_settings']['rules'].get(KEY), changes


def part1():
    print('1: the project writer')
    v, ch = write(0.3, 0.5)
    check('a declared 0.3 is kept under a routed 0.5', v == 0.3, f'{v} {ch}')
    check('...and nothing is written for it',
          not any(KEY in c for c in ch), str(ch))
    v, _ = write(0.3, None)
    check('a declared 0.3 is kept when no edge was routed', v == 0.3, str(v))
    v, _ = write(0.5, 0.3)
    check('a declared 0.5 is loosened to a routed 0.3', v == 0.3, str(v))
    v, ch = write(0.05, 0.5)
    check("a 0.05 under the fab's minimum stays", v == 0.05 and not ch, f'{v} {ch}')
    v, _ = write(0.0, 0.2)
    check('a declared 0 stays 0', v == 0.0, str(v))
    v, ch = write(None, 0.5)
    check('a rule left out stays left out', v is None and not ch, f'{v} {ch}')


def part2(tmp):
    print('2: the in-run sync\'s writes reach PROJECT_WRITES_JSON')
    d = os.path.join(tmp, 'inrun')
    os.makedirs(d)
    src = evidence(SUBFAB, 'sub-fab edge fixture')
    out = os.path.join(d, 'out.kicad_pcb')
    shutil.copy(src, out)
    shutil.copy(evidence(os.path.splitext(src)[0] + '.kicad_pro', 'fixture project'),
                os.path.join(d, 'out.kicad_pro'))
    pin = 0.3
    pro = os.path.join(d, 'out.kicad_pro')
    with open(pro) as f:
        doc = json.load(f)
    doc['board']['design_settings']['rules'][KEY] = 0.5
    with open(pro, 'w') as f:
        json.dump(doc, f)
    for name in ('a', 'b', 'c'):
        shutil.copy(pro, os.path.join(d, name + '.kicad_pro'))
    inrun = fk.apply_routed_floors(out, edge_clearance=pin)
    check('the in-run sync loosens the declared 0.5 to the 0.3 the run lays at',
          any(KEY in c for c in inrun), str(inrun))
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        fk.fix_project_for_output(out, src, edge_clearance=pin)
    lines = [ln for ln in buf.getvalue().splitlines()
             if ln.startswith('PROJECT_WRITES_JSON: ')]
    check('the writeback prints one PROJECT_WRITES_JSON line', len(lines) == 1,
          buf.getvalue()[-600:])
    if lines:
        doc = json.loads(lines[0][len('PROJECT_WRITES_JSON: '):])
        check('its writes name the in-run edge write',
              any(KEY in c for c in doc.get('writes', [])), str(doc))
    reg = getattr(fk, '_INRUN_PROJECT_WRITES', None)
    check('the writeback took the in-run record (nothing kept after it)',
          reg == {}, str(reg))
    # a process running many steps (a GUI session) never collects records
    # nobody reads: syncs of other projects, with no writeback to take them,
    # leave at most the latest one
    for name in ('a', 'b', 'c'):
        o = os.path.join(d, name + '.kicad_pcb')
        shutil.copy(src, o)
        fk.apply_routed_floors(o, edge_clearance=pin)
    reg = getattr(fk, '_INRUN_PROJECT_WRITES', None) or {}
    check('unread in-run records do not accumulate (one project at most)',
          list(reg) == [os.path.abspath(os.path.join(d, 'c.kicad_pro'))],
          str(list(reg)))


def part3(tmp):
    print('3: route.py --board-edge-clearance 0.5 on a board declaring 0.3')
    src_in = evidence(BOARD, 'fixture board')
    d = os.path.join(tmp, 'route')
    os.makedirs(d)
    inp, out = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'out.kicad_pcb')
    run_step(['py_router/copy_board.py', src_in, inp], outputs=[inp])
    with open(evidence(os.path.splitext(inp)[0] + '.kicad_pro', 'input project')) as f:
        declared = json.load(f)['board']['design_settings']['rules'].get(KEY)
    check('the input declares 0.3 (fixture)', declared == 0.3, str(declared))
    out_pro = os.path.splitext(out)[0] + '.kicad_pro'
    run_step(['py_router/route.py', inp, out, '--nets', 'Net-(C2-Pad1)',
              '--board-edge-clearance', '0.5'], outputs=[out, out_pro])
    with open(evidence(out_pro, 'output project')) as f:
        rule = json.load(f)['board']['design_settings']['rules'].get(KEY)
    check('the output project keeps the declared 0.3', rule == 0.3, str(rule))
    _rc, text = run_step(['py_router/check_drc.py', out,
                          '--board-edge-clearance', '0.5'], findings_ok=True)
    check('check_drc at 0.5 finds no edge row on the routed board',
          'NO DRC VIOLATIONS FOUND' in text,
          text[-800:])


def main():
    tmp = tempfile.mkdtemp(prefix='t2105_')
    try:
        part1()
        part2(tmp)
        part3(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print(f"\n{'FAIL: ' + ', '.join(failures) if failures else 'PASS'}")
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
