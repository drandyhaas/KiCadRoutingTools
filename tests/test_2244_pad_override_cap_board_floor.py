#!/usr/bin/env python3
"""The #530 pad-override cap never lowers rules.min_clearance below the
minimum the step's resolver floored overrides at (#2244).

KiCad floors a pad's local clearance override at the board's
rules.min_clearance, and so does the router's rule resolver (design_rules
step 1). A part carrying a 2 mil library override on a board declaring 0.1
is therefore routed at 0.1 around that pad. The DRC writeback still capped
the output's rules.min_clearance at the 2 mil override, so the NEXT step,
loading that project, floored the override at 2 mil and laid tracks inside
the input's 0.1: a DRC under the input's own rules flags every one.

Rows:
  A. compute_targets: an override below override_floor caps at the floor;
     above it, or with no floor, the #530 cap is unchanged
  B. file writer, rule above the override: the rule stays the board's own
     and no pad-override record is written
  C. file writer, rule below the override: unchanged, the rule is kept
     (a regression guard for the path the floor does not touch)
  D. the next step's resolver reads the board's floor on the override pad
  E. live writers: live_min_clearance reads m_MinClearance in mm; under
     KiCad's python, apply_fix_to_board followed by update_live_drc_floors
     (a tab's step end) leaves the live rule at the board minimum
  F. the standalone CLI writer keeps the board minimum

    python3 tests/test_2244_pad_override_cap_board_floor.py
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
sys.path.insert(0, os.path.join(ROOT, 'tests'))

import run_utils                                                   # noqa: E402
import fix_kicad_drc_settings as fx                                # noqa: E402
import tool_records                                                # noqa: E402

# a fixture whose parts carry a 0.0508 mm pad clearance override and whose
# project declares rules.min_clearance 0.15
FIXTURE = os.path.join(ROOT, 'tests', 'fixtures', 'run25', 'esp_prog_placed.kicad_pcb')
OVERRIDE = 0.0508
DECLARED = 0.15
KEY = 'pad_override_min_clearance'
FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


def near(a, b, tol=1e-6):
    return a is not None and b is not None and abs(float(a) - float(b)) <= tol


def copy(src, dst):
    subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('copy_board.py'),
                    src, dst], check=True, capture_output=True, text=True)
    return dst


def pro(pcb):
    return os.path.splitext(pcb)[0] + '.kicad_pro'


def rules(pcb):
    with open(pro(pcb), encoding='utf-8') as f:
        return json.load(f)['board']['design_settings']['rules']


def set_rule(pcb, value):
    with open(pro(pcb), encoding='utf-8') as f:
        proj = json.load(f)
    proj['board']['design_settings']['rules']['min_clearance'] = value
    with open(pro(pcb), 'w', encoding='utf-8') as f:
        json.dump(proj, f)


def writeback(src, dst, clearance):
    copy(src, dst)
    with contextlib.redirect_stdout(io.StringIO()):
        fx.fix_project_for_output(dst, input_pcb=src, clearance=clearance)
    return dst


def test_compute_targets():
    print('\n-- A. compute_targets --')
    m = {'min_pad_clearance_override': OVERRIDE}
    t = fx.compute_targets(clearance=0.2, minima=m, override_floor=DECLARED)
    check('override below the floor: capped at the floor',
          near(t.get('min_clearance'), DECLARED), t.get('min_clearance'))
    check('...the class clearance is still the routed value',
          near(t.get('class_clearance'), 0.2), t.get('class_clearance'))
    t = fx.compute_targets(clearance=0.2, minima=m, override_floor=0.04)
    check('override above the floor: the #530 cap at the override',
          near(t.get('min_clearance'), OVERRIDE), t.get('min_clearance'))
    t = fx.compute_targets(clearance=0.2, minima=m)
    check('no floor given: the #530 cap at the override',
          near(t.get('min_clearance'), OVERRIDE), t.get('min_clearance'))
    t = fx.compute_targets(clearance=0.12, minima=m, override_floor=DECLARED)
    check('routed below the floor: the routed value, no cap',
          near(t.get('min_clearance'), 0.12), t.get('min_clearance'))


def test_file_writer():
    run_utils.evidence(FIXTURE)
    with tempfile.TemporaryDirectory() as tmp:
        src = copy(FIXTURE, os.path.join(tmp, 'in.kicad_pcb'))
        print('\n-- B. file writer, rule above the override --')
        check('the input declares 0.15', near(rules(src).get('min_clearance'), DECLARED),
              rules(src).get('min_clearance'))
        out = writeback(src, os.path.join(tmp, 'out.kicad_pcb'), 0.2)
        check('the output keeps the board minimum 0.15, not the 0.0508 override',
              near(rules(out).get('min_clearance'), DECLARED),
              rules(out).get('min_clearance'))
        rec = tool_records.effective_namespace(out).get(KEY)
        check('no pad-override record', rec is None, rec)

        print('\n-- D. the next step floors the override pad at the board minimum --')
        from design_rules import DesignRules
        from kicad_parser import parse_kicad_pcb
        dr = DesignRules.from_project(parse_kicad_pcb(out), out)
        floor = dr.board_min.get('min_clearance')
        check('the resolver floor is 0.15', near(floor, DECLARED), floor)

        print('\n-- C. file writer, rule below the override --')
        low = copy(FIXTURE, os.path.join(tmp, 'low.kicad_pcb'))
        set_rule(low, 0.04)
        out2 = writeback(low, os.path.join(tmp, 'out2.kicad_pcb'), 0.2)
        check('a rule already below the override is kept (the writer never raises it)',
              near(rules(out2).get('min_clearance'), 0.04),
              rules(out2).get('min_clearance'))


class _BDS:
    def __init__(self, nm):
        self.m_MinClearance = nm


class _Board:
    def __init__(self, nm):
        self._bds = _BDS(nm)

    def GetDesignSettings(self):
        return self._bds


def test_live_writer():
    print('\n-- E. live writers --')
    v = fx.live_min_clearance(_Board(int(DECLARED * 1e6)))
    check('live_min_clearance reads m_MinClearance in mm', near(v, DECLARED), v)
    check('...None when the rule is not positive', fx.live_min_clearance(_Board(0)) is None)
    t = fx.compute_targets(clearance=0.2, minima={'min_pad_clearance_override': OVERRIDE},
                           override_floor=fx.live_min_clearance(_Board(int(DECLARED * 1e6))))
    check('a tab passing it keeps the board minimum',
          near(t.get('min_clearance'), DECLARED), t.get('min_clearance'))
    try:
        import pcbnew                                               # noqa: F401
    except ImportError:
        print('  SKIP the pcbnew arm (no KiCad python)')
        return
    sys.path.insert(0, ROOT)
    from kicad_routing_plugin.gui_utils import (board_minima_from_live,
                                                update_live_drc_floors)
    with tempfile.TemporaryDirectory() as tmp:
        src = copy(FIXTURE, os.path.join(tmp, 'live.kicad_pcb'))
        board = pcbnew.LoadBoard(src)
        mc0 = board.GetDesignSettings().m_MinClearance / 1e6
        check('the live board declares 0.15', near(mc0, DECLARED), mc0)
        with contextlib.redirect_stdout(io.StringIO()):
            fx.apply_fix_to_board(board, minima=board_minima_from_live(board),
                                  clearance=0.2)
            update_live_drc_floors(board, clearance=0.2)
        mc = board.GetDesignSettings().m_MinClearance / 1e6
        check('after the step end the live rule is still 0.15, not the 0.0508 override',
              near(mc, DECLARED), mc)


def test_cli():
    print('\n-- F. standalone CLI writer --')
    with tempfile.TemporaryDirectory() as tmp:
        b = copy(FIXTURE, os.path.join(tmp, 'cli.kicad_pcb'))
        r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('fix_kicad_drc_settings.py'),
                            b, '--clearance', '0.2'], capture_output=True, text=True)
        check('the CLI ran', r.returncode == 0, r.stderr[-300:])
        check('the CLI keeps the board minimum 0.15',
              near(rules(b).get('min_clearance'), DECLARED), rules(b).get('min_clearance'))


if __name__ == '__main__':
    test_compute_targets()
    test_file_writer()
    test_live_writer()
    test_cli()
    print(f"\n{'FAILED: ' + ', '.join(FAILS) if FAILS else 'ALL PASS'}")
    sys.exit(1 if FAILS else 0)
