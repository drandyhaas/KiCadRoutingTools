#!/usr/bin/env python3
"""#2106: a fan-out step records the drill hole-to-hole floor it spaced its
vias at, says where the number came from, and takes --hole-to-hole-clearance.

The fan-outs spaced drills at the board's min_hole_to_hole, else at the fixed
0.2 default, and wrote no hole floor into the project. KiCad loads its factory
0.25 for a rule the project leaves out, so it graded the fanout's own output
at 0.25 (measured: 37 hole_to_hole items) while check_drc read the same absent
rule as 0.2 and reported none -- until a later route step recorded 0.25 and
the 37 pairs read as that step's.

Arms:
  A  fanout_fix_kwargs returns the hole floor only when the step placed a via
     (#1195), on both fanout kinds.
  B  list_nets.resolve_fanout_hole_to_hole: precedence, fab raise, the source
     word printed once per run, an unsaved board not read.
  C  bga_fanout.py with no flag on a board whose project declares nothing:
     the output project records the floor the JSON summary reports, the
     PROJECT_WRITES_JSON line names it, and no two vias the step laid sit
     closer than it.
  D  --hole-to-hole-clearance 0.25 (run through run_utils.check, so an
     argparse refusal is a BROKEN TEST): every drill pair >= 0.25 and the
     project says 0.25 -- a flag that parses and is not threaded fails here.
  E  controls: 0.25 declared in the input's project is still read and
     announced, and the rule stays 0.25; a stub-mode qfn_fanout.py run that
     places no via writes no hole floor.
  F  with kicad-cli: 0 hole_to_hole items on C's output, counted from the
     report (skipped, and said so, without kicad-cli).
"""
import contextlib
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS)

from run_utils import check as run_check, evidence  # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'orangecrab_ext_pll.kicad_pcb')
QFN_BOARD = os.path.join(ROOT, 'kicad_files', 'haasoscope_pro_max_test.kicad_pcb')
FAN = ['--component', 'U3', '--nets', '*', '!GND', '!VSYS', '!VTT', '!P3.3V',
       '!P1.1V', '!P1.35V', '!ECP5_VREF',
       '--layers', 'F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu',
       '--escape-method', 'dogbone', '--clearance', '0.09', '--track-width', '0.1',
       '--via-size', '0.25', '--via-drill', '0.15']

FAILS = []


def ok(name, cond, detail=''):
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail else ''))
    if not cond:
        FAILS.append(name)


def project_rule(pcb, key='min_hole_to_hole'):
    pro = os.path.splitext(pcb)[0] + '.kicad_pro'
    if not os.path.isfile(pro):
        return None
    with open(pro, encoding='utf-8') as f:
        rules = json.load(f).get('board', {}).get('design_settings', {}).get('rules', {})
    return rules.get(key)


def json_line(out, tag):
    for line in out.splitlines():
        if line.startswith(tag + ':'):
            return json.loads(line[len(tag) + 1:])
    return None


def min_drill_gap(pcb):
    from kicad_parser import parse_kicad_pcb
    vias = parse_kicad_pcb(pcb).vias
    gap = None
    for i, a in enumerate(vias):
        for b in vias[i + 1:]:
            d = math.hypot(a.x - b.x, a.y - b.y)
            if d < 1e-6:
                continue
            g = d - (a.drill + b.drill) / 2
            gap = g if gap is None else min(gap, g)
    return len(vias), gap


def run_fanout(src, out, extra=()):
    r = run_check([sys.executable, '-X', 'utf8',
                   os.path.join(ROOT, 'py_router', 'bga_fanout.py'), src,
                   *FAN, *extra, '--output', out], accept=True)
    return r.stdout + r.stderr


# --------------------------------------------------------------------- A
def arm_a():
    print("A: fanout_fix_kwargs writes the hole floor only with a via")
    from fix_kicad_drc_settings import fanout_fix_kwargs
    common = dict(clearance=0.1, track_width=0.1, via_size=0.3, via_drill=0.15)
    via, trk = [{'x': 0, 'y': 0}], [{'net_id': 1}]
    try:
        kw = fanout_fix_kwargs('bga', trk, via, hole_to_hole=0.2, **common)
    except TypeError as e:
        ok("fanout_fix_kwargs takes hole_to_hole", False, str(e))
        return
    ok("bga step with a via writes its floor", kw.get('hole_to_hole') == 0.2, kw.get('hole_to_hole'))
    kw = fanout_fix_kwargs('bga', trk, [], hole_to_hole=0.2, **common)
    ok("bga step with no via writes none", kw.get('hole_to_hole') is None, kw.get('hole_to_hole'))
    kw = fanout_fix_kwargs('qfn', trk, via, hole_to_hole=0.25, **common)
    ok("qfn step with a via writes its floor", kw.get('hole_to_hole') == 0.25, kw.get('hole_to_hole'))
    kw = fanout_fix_kwargs('qfn', trk, [], hole_to_hole=0.25, **common)
    ok("qfn stub step writes none (#1195)", kw.get('hole_to_hole') is None, kw.get('hole_to_hole'))


# --------------------------------------------------------------------- B
def arm_b(tmp):
    print("B: resolve_fanout_hole_to_hole")
    try:
        from list_nets import resolve_fanout_hole_to_hole, hole_floor_used
    except ImportError as e:
        ok("list_nets has the fan-out resolver", False, str(e))
        return

    def res(pcb, explicit, said):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            r = resolve_fanout_hole_to_hole(pcb, explicit, 4, said=said)
        return r, buf.getvalue()

    said = []
    unsaved = SimpleNamespace(source_path='')
    r, out = res(unsaved, None, said)
    ok("unsaved board: fixed default", r == (0.2, 0.2, 'fixed default'), r)
    ok("fixed default is announced with its source", '[fixed default]' in out, out.strip())
    r, out = res(unsaved, None, said)
    ok("the same floor is announced once per run", out == '', out.strip())
    ok("hole_floor_used reads the record", hole_floor_used(said) == 0.2, said)
    ok("hole_floor_used of an empty record is None", hole_floor_used([]) is None)
    r, out = res(unsaved, 0.25, [])
    ok("a caller's value wins", r[0] == 0.25 and r[2] == 'cli', r)
    ok("a caller's value is announced", 'Hole-to-hole 0.25mm' in out and '[cli]' in out, out.strip())
    r, out = res(unsaved, 0.1, [])
    ok("a caller's value below the fab floor is raised", r[0] == 0.2, r)
    ok("...and said so", 'below the 0.2mm fab' in out, out.strip())
    for declared, want, phrase in ((0.3, 0.3, "Hole-to-hole 0.3mm (from the board's own min_hole_to_hole)"),
                                   (0.1, 0.2, "Board min_hole_to_hole 0.1mm [board constraint] is below")):
        b = os.path.join(tmp, f'decl{declared}.kicad_pcb')
        open(b, 'w').close()
        with open(os.path.splitext(b)[0] + '.kicad_pro', 'w', encoding='utf-8') as f:
            json.dump({'board': {'design_settings': {'rules': {'min_hole_to_hole': declared}}}}, f)
        r, out = res(SimpleNamespace(source_path=b), None, [])
        ok(f"declared {declared} resolves to {want}", r[0] == want and r[2] == 'board constraint', r)
        ok(f"declared {declared} is announced", phrase in out, out.strip())
        r, out = res(SimpleNamespace(source_path=b), None, None)
        ok("said=None resolves silently", out == '' and r[0] == want, out.strip())


# --------------------------------------------------------------------- C..F
def arm_c_to_f(tmp):
    src = os.path.join(tmp, 'in', 'b.kicad_pcb')
    os.makedirs(os.path.dirname(src))
    subprocess.run([sys.executable, '-X', 'utf8',
                    os.path.join(ROOT, 'tests', 'stress', 'strip_copper_only.py'),
                    BOARD, src], check=True, capture_output=True)
    evidence(src, 'the stripped board')
    ok("the stripped input carries no project", project_rule(src) is None
       and not os.path.exists(os.path.splitext(src)[0] + '.kicad_pro'))

    print("C: no flag, nothing declared")
    out_c = os.path.join(tmp, 'fan', 'b.kicad_pcb')
    os.makedirs(os.path.dirname(out_c))
    log = run_fanout(src, out_c)
    evidence(out_c, 'the fanout output')
    summ = json_line(log, 'JSON_SUMMARY') or {}
    used = summ.get('hole_to_hole_used')
    rule = project_rule(out_c)
    ok("JSON_SUMMARY reports the floor used", used == 0.2, used)
    ok("the step says which floor and where from",
       'Hole-to-hole 0.2mm (the board declares no min_hole_to_hole) [fixed default]' in log)
    ok("the output project records min_hole_to_hole = the floor used",
       rule is not None and used is not None and abs(rule - used) < 1e-9, f"{rule} vs {used}")
    writes = json_line(log, 'PROJECT_WRITES_JSON') or {}
    ok("PROJECT_WRITES_JSON names min_hole_to_hole",
       any('min_hole_to_hole' in w for w in writes.get('writes', [])), writes.get('writes'))
    n, gap = min_drill_gap(out_c)
    ok("the step laid vias", n > 0, n)
    ok("no drill pair the step laid is below the recorded floor",
       gap is not None and rule is not None and gap >= rule - 1e-6, f"{gap} vs {rule}")

    print("D: --hole-to-hole-clearance 0.25")
    out_d = os.path.join(tmp, 'flag', 'b.kicad_pcb')
    os.makedirs(os.path.dirname(out_d))
    log = run_fanout(src, out_d, ['--hole-to-hole-clearance', '0.25'])
    evidence(out_d, 'the flagged fanout output')
    n, gap = min_drill_gap(out_d)
    ok("every drill pair keeps 0.25", n > 0 and gap is not None and gap >= 0.25 - 1e-6, f"{n} vias, gap {gap}")
    ok("the project says 0.25", project_rule(out_d) == 0.25, project_rule(out_d))
    ok("the step says the floor was given", 'Hole-to-hole 0.25mm (as given) [cli]' in log)

    print("E: controls")
    ctl = os.path.join(tmp, 'ctl', 'in.kicad_pcb')
    os.makedirs(os.path.dirname(ctl))
    shutil.copyfile(src, ctl)
    with open(os.path.splitext(ctl)[0] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_hole_to_hole': 0.25}}}}, f)
    out_e = os.path.join(tmp, 'ctl', 'b.kicad_pcb')
    log = run_fanout(ctl, out_e)
    ok("a declared 0.25 is read and announced",
       "Hole-to-hole 0.25mm (from the board's own min_hole_to_hole)" in log)
    ok("the declared rule stays 0.25", project_rule(out_e) == 0.25, project_rule(out_e))

    qsrc = os.path.join(tmp, 'qfn', 'in.kicad_pcb')
    os.makedirs(os.path.dirname(qsrc))
    shutil.copyfile(QFN_BOARD, qsrc)
    qout = os.path.join(tmp, 'qfn', 'out.kicad_pcb')
    r = run_check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'qfn_fanout.py'),
                   qsrc, '--component', 'U2', '--method', 'stubs', '--output', qout], accept=True)
    qsum = json_line(r.stdout, 'JSON_SUMMARY') or {}
    qrule = project_rule(qout)
    ok("the qfn stub run placed no via (the control's premise)",
       not re.search(r'Adding \d+ vias', r.stdout) and qsum.get('hole_to_hole_used') is None,
       qsum.get('hole_to_hole_used'))
    ok("a qfn stub run writes no hole floor", qrule is None, qrule)

    print("F: KiCad on C's output")
    try:
        from kicad_oracle import find_kicad_cli
        kc = find_kicad_cli()
    except Exception:                                          # noqa: BLE001
        kc = None
    if not kc:
        print("  [SKIP] kicad-cli not found: KiCad's hole_to_hole count not taken")
        return
    rep = os.path.join(tmp, 'fan', 'drc.json')
    subprocess.run([kc, 'pcb', 'drc', '--format', 'json', '--severity-all',
                    '-o', rep, out_c], capture_output=True, timeout=600)
    evidence(rep, 'the kicad-cli report')
    with open(rep, encoding='utf-8') as f:
        doc = json.load(f)
    h2h = [v for v in doc.get('violations', []) if v.get('type') == 'hole_to_hole']
    ok("KiCad reports 0 hole_to_hole on the fanout's own output", not h2h,
       f"{len(h2h)}: " + (h2h[0].get('description', '') if h2h else ''))


def main():
    print("=" * 60)
    print("#2106: a fan-out records the hole-to-hole floor it drilled at")
    print("=" * 60)
    with tempfile.TemporaryDirectory() as tmp:
        arm_a()
        arm_b(tmp)
        arm_c_to_f(tmp)
    print()
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s)")
        for f in FAILS:
            print(f"  - {f}")
        return 1
    print("ALL PASSED")
    return 0


if __name__ == '__main__':
    sys.exit(main())
