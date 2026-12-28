#!/usr/bin/env python3
"""#1853 follow-up: the GND via ring search runs under a hole_clearance rule.

The search asks `via_barrel_clear_of_foreign_copper` about its candidates on a
WINDOW of the board (`_board_window`). That check ends in
`check_drc.hole_rule_refusal`, which reads the board's footprints once the
`.kicad_dru` has a hole_clearance rule. The window carried none, so the first
differential pair to reach the search ended route_diff.py with AttributeError.

  1. on a board with the rule the search runs and gives a site;
  2. the window's answer is the whole board's, at the same points, both for
     sites the rule refuses and for sites it allows (non-vacuity: a point on
     the pad hole's edge is refused by the rule, by name);
  3. the same search with no rule still gives a site.

    python3 tests/test_1853_gnd_via_ring_window.py
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, TESTS)
from run_utils import evidence                                 # noqa: E402
from check_drc import board_design_rules, hole_rule_refusal    # noqa: E402
from diff_pair_routing import _board_window, _gnd_via_ring_site  # noqa: E402
from kicad_parser import Via, parse_kicad_pcb                  # noqa: E402
from routing_config import GridRouteConfig                     # noqa: E402

FIX = os.path.join(TESTS, 'fixtures', '1853')
NAME = 'pth_tight'
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def stage(td, dru=None):
    os.makedirs(td)
    for ext in ('.kicad_pcb', '.kicad_pro', '.kicad_dru'):
        shutil.copy(evidence(os.path.join(FIX, NAME + ext), 'the fixture'),
                    os.path.join(td, NAME + ext))
    if dru is not None:
        with open(os.path.join(td, NAME + '.kicad_dru'), 'w', encoding='utf-8') as fh:
            fh.write(dru)
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(os.path.join(td, NAME + '.kicad_pcb'))


def config(pcb):
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'])
    cfg.rules = board_design_rules(pcb)
    return cfg


def main():
    td = tempfile.mkdtemp(prefix='t1853w_')
    try:
        pcb = stage(os.path.join(td, 'rule'))
        cfg = config(pcb)
        pad = next(p for fp in pcb.footprints.values() for p in fp.pads if p.drill)
        gnd = max(pcb.nets) + 1          # a net of its own: every pad is foreign
        at = (pad.global_x + max(pad.size_x, pad.size_y) + 1.0, pad.global_y)
        site = _gnd_via_ring_site([at], at, cfg, gnd, pcb, (), [], [], [])
        ok(site is not None, f'with the rule the ring search gives a site: {site}')

        win = _board_window(pcb, [at], 4.0)
        same, refused, allowed = True, 0, 0
        for i in range(60):
            x = pad.global_x + 0.05 * i
            v = [Via(x=x, y=pad.global_y, size=cfg.via_size, drill=cfg.via_drill,
                     layers=['F.Cu', 'B.Cu'], net_id=gnd)]
            whole = hole_rule_refusal(pcb, cfg.rules, vias=v)
            same = same and hole_rule_refusal(win, cfg.rules, vias=v) == whole
            refused, allowed = refused + bool(whole), allowed + (not whole)
        ok(same, 'the window answers as the whole board at every point')
        ok(refused > 0 and allowed > 0,
           f'both answers are in the sweep: {refused} refused, {allowed} allowed')

        free = stage(os.path.join(td, 'none'), dru='(version 1)\n')
        ok(_gnd_via_ring_site([at], at, config(free), gnd, free, (), [], [], [])
           is not None, 'with no rule the ring search gives a site')
    finally:
        shutil.rmtree(td, ignore_errors=True)
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
