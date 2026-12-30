#!/usr/bin/env python3
"""#1449: the in-run audit fills the pours at the edge clearance the run routes at.

route.py routes at the fab's edge minimum (#441, 0.2 mm) on a board whose
project declares less, and the board ships with a rule that holds its tracks,
vias and pours there (fix_kicad_drc_settings.write_edge_rule). That distance once
reached the board only in main()'s writeback,
after the plane finalize's oracle had refilled the board under the INPUT's
sub-fab edge rule. A pour neck beside the board edge, wide enough there but
not at 0.2 mm, survived the audit's fill and was gone from the shipped one:
the oracle read the pour whole, strapped nothing, and the output's GND pour
was split. The in-run floor sync (#650, `apply_routed_floors`) writes the
rule too, as the writeback does.

  1. apply_routed_floors leaves a sub-fab project value as it is and puts the
     rule beside the board, keeps a board rule the run routed at, loosens one
     above the run's edge to it (#2105), and leaves the edge alone when no edge
     clearance is given;
  2. routing the fixture -- a GND pour whose only path is a neck that closes
     at 0.2 mm -- writes the rule in the in-run sync, and GND reaches the
     audit unrouted: the neck is whole at the project's rule in the fill
     model too, so the split the rule makes is the oracle's to find;
  3. (kicad-cli present) the oracle straps GND and the board ships connected.
     Without kicad-cli the file exits 77 after 1 and 2: the half that is
     #1449's own verdict did not run, which is a skip, not a pass.

The fixture's zone and class clearance are 0.1, under the pin (#1643). At
0.2 the fill model's edge gap, then max(zone clearance, edge rule) (#1564),
was 0.2 at the project's 0.05 rule as at the pin, so the model read the neck
split before routing, route.py routed GND in its main loop, and the oracle
had nothing to strap. The gap is now the edge rule alone, as KiCad's filler
keeps it, and at 0.1 the neck (0.5 mm between the wall pad's end and the
edge) is 0.5 - 0.05 - 0.1 = 0.35 at the project's rule (0.30 under the older
gap), over the 0.25 min thickness, and 0.5 - 0.2 - 0.1 = 0.20 at the pin,
under it. `make_fixture.py OUTDIR` rebuilds it.

    python3 tests/test_1449_inrun_edge_floor.py
"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from fix_kicad_drc_settings import apply_routed_floors, edge_rule_beside, fab_edge_floor  # noqa: E402
from kicad_oracle import find_kicad_cli                                 # noqa: E402
import run_utils                                                        # noqa: E402

FIXTURE = os.path.join(TESTS_DIR, 'fixtures', '1449', 'edge_neck.kicad_pcb')
failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


def edge_rule(pro):
    return json.load(open(pro))['board']['design_settings']['rules'].get(
        'min_copper_edge_clearance')


def copy_fixture(tmp, name):
    dst = os.path.join(tmp, f'{name}.kicad_pcb')
    shutil.copyfile(FIXTURE, dst)
    shutil.copyfile(FIXTURE[:-len('.kicad_pcb')] + '.kicad_pro',
                    dst[:-len('.kicad_pcb')] + '.kicad_pro')
    return dst


def set_edge(pcb, value):
    pro = pcb[:-len('.kicad_pcb')] + '.kicad_pro'
    p = json.load(open(pro))
    p['board']['design_settings']['rules']['min_copper_edge_clearance'] = value
    json.dump(p, open(pro, 'w'), indent=2)
    return pro


def unit(tmp):
    run_utils.evidence(FIXTURE, 'the #1449 fixture board')
    fab = fab_edge_floor(FIXTURE)
    check('the fab-edge pin is above the fixture rule (non-vacuity)', fab > 0.05,
          f'pin {fab}')
    pcb = copy_fixture(tmp, 'unit')
    pro = set_edge(pcb, 0.05)

    apply_routed_floors(pcb, clearance=0.2)
    check('no edge clearance given: the edge rule is left alone',
          edge_rule(pro) == 0.05 and edge_rule_beside(pcb) is None, f'{edge_rule(pro)}')

    apply_routed_floors(pcb, clearance=0.2, edge_clearance=fab)
    check("a sub-fab edge rule stays, and the rule for what we lay stands beside the board",
          (edge_rule(pro), edge_rule_beside(pcb)) == (0.05, fab), f'{edge_rule(pro)} {edge_rule_beside(pcb)}')
    check('idempotent', apply_routed_floors(pcb, clearance=0.2,
                                            edge_clearance=fab) == [])

    set_edge(pcb, 0.4)
    apply_routed_floors(pcb, clearance=0.2, edge_clearance=0.4)
    check('a board rule the run routed at is kept, and needs no other',
          (edge_rule(pro), edge_rule_beside(pcb)) == (0.4, None), f'{edge_rule(pro)} {edge_rule_beside(pcb)}')
    apply_routed_floors(pcb, clearance=0.2, edge_clearance=fab)
    check('a board rule above the routed edge is loosened to it (#2105)',
          abs(edge_rule(pro) - fab) < 1e-9, f'{edge_rule(pro)}')


def routed(tmp):
    """Returns the reason the oracle half did not run, or None."""
    cli = find_kicad_cli(warn=False)
    pcb = copy_fixture(tmp, 'in')
    out = os.path.join(tmp, 'out.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', 'py_router/route.py', pcb, out,
                        '--nets', '*'], cwd=ROOT, capture_output=True, text=True,
                       encoding='utf-8', errors='replace')
    log = r.stdout + r.stderr
    check('route.py exits 0', r.returncode == 0, log[-400:] if r.returncode else '')
    run_utils.evidence(out, 'the routed board')
    m = re.search(r'^JSON_ORACLE: (\{.*\})$', log, re.M)
    oracle = json.loads(m.group(1)) if m else {}
    if cli:
        check('the oracle ran', oracle.get('available') is True, str(oracle)[:200])
    said = "Board's edge: tracks, vias and pours keep 0.2 mm from it"
    check('the in-run sync wrote the rule before the audit, and nobody again', log.count(said) == 1 and (not m or log.index(said) < log.index('JSON_ORACLE: ')),
          f'{log.count(said)} times')
    check('the board ships with it, its project as it came',
          (edge_rule_beside(out), edge_rule(out[:-len('.kicad_pcb')] + '.kicad_pro')) == (0.2, 0.05), f'{edge_rule_beside(out)}')
    check('GND reaches the audit unrouted: the neck is whole at the project rule '
          '(non-vacuity: else the oracle has nothing to strap)',
          not re.search(r'\] Routing GND \(id=', log),
          'route.py routed GND in its main loop')
    if not cli:
        return 'kicad-cli not present: the oracle refill at the pinned edge did not run'
    check('the oracle straps the pour split at the pinned edge',
          oracle.get('links_routed', 0) >= 1 and oracle.get('remaining') == 0,
          f"links_routed {oracle.get('links_routed')}, "
          f"remaining {oracle.get('remaining')}")
    c = subprocess.run([sys.executable, '-X', 'utf8', 'py_router/check_connected.py',
                        out], cwd=ROOT, capture_output=True, text=True,
                       encoding='utf-8', errors='replace')
    check('check_connected (with its KiCad refill cross-check) passes the output',
          c.returncode == 0 and 'ALL NETS FULLY CONNECTED' in c.stdout,
          (c.stdout + c.stderr)[-300:])
    return None


def main():
    tmp = tempfile.mkdtemp(prefix='t1449_')
    try:
        unit(tmp)
        skipped = routed(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    if failures:
        print('FAILED: ' + ', '.join(failures))
        return 1
    if skipped:
        print(f'SKIP: {skipped}')
        return 77
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
