#!/usr/bin/env python3
"""The QFN under-pad escape chooses a side's via sites JOINTLY when the
greedy configurations leave a pad without one.

Each pad's candidates are the outward ladder base + k * step (base = pad
length/2 + via/2 + clearance, step = the inter-net stagger). Two adjacent
0.5 mm-pitch pads conflict only on the same rung. Other-net SMD pads on the
OPPOSITE copper layer, over the pin row, leave each pad a short interval of
legal rungs. The greedy configurations (forward, reverse) give every pad its
first legal rung in one fixed order. In the fixture, pad SIG7 may take rung 1
or 2, SIG8 only rung 1 and SIG9 only rung 2. Forward greedy puts SIG7 on rung
1 and SIG8 is dropped; reverse greedy puts SIG9 on rung 2 and SIG7 still
takes rung 1. The clearance ladder cannot help, because every rung the
blockers leave open is already taken. Escaping all 24 pads needs SIG7 on
rung 2 and SIG8 on rung 1.

Every limit comes from the board: the Default net class (clearance, track,
via, drill), its minimum clearance, via and drill (equal to the class, so
`--escalation board` allows no descent) and min hole-to-hole, declared in
the .kicad_pro and resolved by qfn_fanout.py (no --clearance/--via-size on the command line).
Under the default `fab` escalation main escapes SIG8 by descending below the
class clearance (disclosed), which KiCad's DRC then reports as clearance
violations; the joint search escapes it at the board's own clearance.
The blockers are placed from the same rules, so the fixture keeps its
geometry under the hostile rule set (wider clearance, larger via).

Checks per rule set (base and hostile):
  1. qfn_fanout.py escapes all 24 pads (main: 23, SIG8 dropped as
     `no clear via offset`).
  2. check_drc.py at margin 0 finds no clearance row.
  3. kicad-cli DRC finds no clearance, hole or short violation (skipped
     when kicad-cli is missing).
A third case boxes SIG10 as well: no assignment escapes the whole side,
the greedy stagger already reaches the best count, and the output must
equal main's (23 escaped, no joint search).

    python3 tests/test_NNNN_qfn_joint_escape.py
"""
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

from run_utils import check as run_check, evidence                 # noqa: E402

PITCH, PAD_W, PAD_L = 0.5, 0.25, 0.8
CX, CY = 10.0, 10.0
GRID = 0.05
# Allowed rung interval (lo, hi) per bottom-side pad (SIG6..SIG11).
ALLOWED = {0: (0, 0), 1: (1, 2), 2: (1, 1), 3: (2, 2), 4: (2, 3), 5: (0, 0)}
# Same side with SIG10 boxed too: no assignment escapes all four, the
# greedy stagger already reaches the best count (3), and the joint search
# must not replace it with a tied assignment.
ALLOWED_TIE = {0: (0, 0), 1: (1, 2), 2: (1, 1), 3: (2, 2), 4: (0, 0), 5: (0, 0)}
RULE_SETS = {
    'base':    dict(clearance=0.12, track=0.12, via=0.45, drill=0.2, h2h=0.25),
    'hostile': dict(clearance=0.15, track=0.15, via=0.5, drill=0.25, h2h=0.3),
}
ROWS = ('SEGMENT-SEGMENT', 'VIA-SEGMENT', 'PAD-SEGMENT', 'PAD-VIA', 'VIA-VIA')
KICAD_BAD = ('clearance', 'hole_clearance', 'hole_to_hole', 'shorting_items',
             'tracks_crossing', 'copper_edge_clearance', 'drill_out_of_range',
             'via_diameter', 'annular_width')
failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail else ''}")
    if not ok:
        failures.append(label)


def rungs(r):
    """The outward ladder the escape offers, from the rules the board
    declares (same formula as the escape; snapped to the grid)."""
    need_cc = max(r['via'] + r['clearance'], r['drill'] + r['h2h'])
    step = math.sqrt(need_cc * need_cc - PITCH * PITCH) + 0.05
    base = PAD_L / 2 + r['via'] / 2 + r['clearance']
    return [round((base + k * step) / GRID) * GRID for k in range(9)], step


def blockers(r, allowed=ALLOWED):
    """F.Cu GND pads over each bottom-side column leaving only its allowed
    rungs: a via keeps via/2 + clearance from a foreign pad edge, so a pad
    edge `margin` beyond a free rung blocks the rung one step further."""
    R, step = rungs(r)
    margin = r['via'] / 2 + r['clearance'] + step / 2
    width = 0.1
    out = []
    for col, (lo, hi) in allowed.items():
        x = (col - 2.5) * PITCH
        if lo > 0:
            a, b = 0.0, R[lo] - margin
            out.append((x, 2.0 + (a + b) / 2, width, b - a))
        if hi < 8:
            a, b = R[hi] + margin, R[8] + 0.35
            out.append((x, 2.0 + (a + b) / 2, width, b - a))
    return out


def board_text(blk):
    nets = [''] + ['SIG%d' % i for i in range(24)] + ['GND']
    nid = {n: i for i, n in enumerate(nets)}
    pads = []
    for i in range(24):
        side, k = divmod(i, 6)
        o = (k - 2.5) * PITCH
        if side == 0:
            x, y, sx, sy = -2.0, o, PAD_L, PAD_W
        elif side == 1:
            x, y, sx, sy = o, 2.0, PAD_W, PAD_L
        elif side == 2:
            x, y, sx, sy = 2.0, -o, PAD_L, PAD_W
        else:
            x, y, sx, sy = -o, -2.0, PAD_W, PAD_L
        pads.append('\t\t(pad "%d" smd rect (at %.4f %.4f) (size %s %s) '
                    '(layers "B.Cu" "B.Mask") (net %d "SIG%d") (uuid "u1-p%d"))\n'
                    % (i + 1, x, y, sx, sy, nid['SIG%d' % i], i, i + 1))
    fp = ('\t(footprint "synth:QFN24" (layer "B.Cu") (uuid "u1") (at %s %s)\n'
          '\t\t(property "Reference" "U1" (at 0 0) (layer "B.SilkS") (uuid "u1-ref"))\n'
          % (CX, CY)) + ''.join(pads) + '\t)\n'
    part = ['\t(footprint "synth:PARTNER" (layer "F.Cu") (uuid "pp") (at 30 5)\n'
            '\t\t(property "Reference" "J1" (at 0 0) (layer "F.SilkS") (uuid "pp-ref"))\n']
    for i in range(24):
        part.append('\t\t(pad "%d" smd rect (at 0 %.2f) (size 0.6 0.6) '
                    '(layers "F.Cu" "F.Mask") (net %d "SIG%d") (uuid "pp-%d"))\n'
                    % (i + 1, i * 1.0, nid['SIG%d' % i], i, i))
    part.append('\t)\n')
    bl = []
    for j, (x, y, sx, sy) in enumerate(blk):
        bl.append('\t(footprint "synth:BLK" (layer "F.Cu") (uuid "b%d") (at %.4f %.4f)\n'
                  '\t\t(property "Reference" "R%d" (at 0 0) (layer "F.SilkS") (uuid "b%d-ref"))\n'
                  '\t\t(pad "1" smd rect (at 0 0) (size %.4f %.4f) (layers "F.Cu" "F.Mask") '
                  '(net %d "GND") (uuid "b%d-p"))\n\t)\n'
                  % (j, CX + x, CY + y, j + 2, j, sx, sy, nid['GND'], j))
    head = ('(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n'
            '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
            '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (37 "F.SilkS" user) '
            '(36 "B.SilkS" user) (39 "F.Mask" user) (38 "B.Mask" user) (44 "Edge.Cuts" user))\n'
            '  (setup (pad_to_mask_clearance 0))\n'
            + ''.join('  (net %d "%s")\n' % (i, n) for i, n in enumerate(nets)))
    return (head + ''.join(bl) + fp + ''.join(part) +
            '  (gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts") (stroke (width 0.1) '
            '(type solid)) (fill none) (uuid "edge"))\n)\n')


def stage(dst, r, allowed=ALLOWED):
    with open(dst, 'w', encoding='utf-8', newline='\n') as f:
        f.write(board_text(blockers(r, allowed)))
    default = {'name': 'Default', 'clearance': r['clearance'], 'track_width': r['track'],
               'via_diameter': r['via'], 'via_drill': r['drill'],
               'priority': 2147483647}
    proj = {'board': {'design_settings': {'rules': {
                'min_clearance': r['clearance'], 'min_track_width': 0.1,
                'min_via_diameter': r['via'], 'min_through_hole_diameter': r['drill'],
                'min_hole_to_hole': r['h2h'], 'min_copper_edge_clearance': 0.3}}},
            'net_settings': {'meta': {'version': 4}, 'classes': [default]}}
    with open(os.path.splitext(dst)[0] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump(proj, f, indent=2)
    return evidence(dst)


def fan(inp, out, r):
    pro = os.path.splitext(inp)[0] + '.kicad_pro'
    shutil.copy(pro, os.path.splitext(out)[0] + '.kicad_pro')
    res = run_check([sys.executable, '-X', 'utf8', 'py_router/qfn_fanout.py', inp,
                     '--output', out, '--component', 'U1', '--nets', 'SIG*',
                     '--escape-method', 'underpad', '--layer', 'B.Cu',
                     '--width', str(r['track']), '--grid-step', str(GRID),
                     '--escalation', 'board', '--no-fix-drc-settings'], accept=True)
    evidence(out, 'qfn_fanout.py output')
    m = re.search(r'^JSON_SUMMARY: (\{.*\})$', res.stdout, re.M)
    if not m:
        raise AssertionError(f"BROKEN TEST: no JSON_SUMMARY\n{res.stdout[-1500:]}")
    log = [ln for ln in res.stdout.splitlines() if 'Underpad via-drop' in ln]
    return json.loads(m.group(1)), (log[-1].strip() if log else '')


def drc(board):
    r = subprocess.run([sys.executable, '-X', 'utf8', 'py_router/check_drc.py', board,
                        '--no-size-checks', '--clearance-margin', '0', '--max-print', '0'],
                       cwd=ROOT, capture_output=True, text=True, encoding='utf-8',
                       errors='replace', timeout=600)
    out = r.stdout + r.stderr
    if 'Traceback' in out or not ('NO DRC VIOLATIONS' in out or 'DRC VIOLATION' in out):
        raise AssertionError(f"BROKEN TEST: no verdict from check_drc.py\n{out[-1500:]}")
    return {k: int(m.group(1)) for k in ROWS
            for m in [re.search(rf'^{k} violations \((\d+)\)', out, re.M)] if m}


def kicad_drc(board):
    """kicad-cli DRC violations of the clearance/hole/short kinds:
    {type: count}, or None when kicad-cli is missing."""
    try:
        from kicad_oracle import find_kicad_cli
        cli = find_kicad_cli()
    except Exception:
        cli = None
    if not cli:
        return None
    rep = os.path.splitext(board)[0] + '_drc.json'
    kw = {}
    if os.name == 'nt':
        kw['creationflags'] = 0x08000000                       # CREATE_NO_WINDOW
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all',
                    '-o', rep, board], capture_output=True, timeout=600, **kw)
    with open(rep, encoding='utf-8') as f:
        data = json.load(f)
    if not data.get('unconnected_items'):
        raise AssertionError("BROKEN TEST: kicad-cli reported no unconnected items "
                             "on an unrouted board")
    got = {}
    for v in data.get('violations', []):
        if v.get('type') in KICAD_BAD:
            got[v['type']] = got.get(v['type'], 0) + 1
    return got


def main():
    tmp = tempfile.mkdtemp(prefix='tqfnjoint_')
    try:
        for i, (name, r) in enumerate(RULE_SETS.items(), 1):
            print(f"{i}. {name} rules from the board: clearance {r['clearance']}, "
                  f"via {r['via']}/{r['drill']}, hole-to-hole {r['h2h']}")
            inp = stage(os.path.join(tmp, f'{name}.kicad_pcb'), r)
            out = os.path.join(tmp, f'{name}_fan.kicad_pcb')
            js, log = fan(inp, out, r)
            print(f"     {log}")
            check("all 24 pads escaped (upstream main escapes 23 and drops SIG8)",
                  js.get('escaped') == 24 and js.get('failed') == 0,
                  f"escaped={js.get('escaped')} failed={js.get('failed')}")
            rows = drc(out)
            check("check_drc at margin 0 finds no clearance row", not rows, f"{rows}")
            kd = kicad_drc(out)
            if kd is None:
                print("  [skip] kicad-cli DRC: kicad-cli not found")
            else:
                check("kicad-cli DRC finds no clearance/hole/short violation",
                      not kd, f"{kd}")
        r = RULE_SETS['base']
        print(f"{len(RULE_SETS) + 1}. tie: SIG10 also boxed, base rules")
        inp = stage(os.path.join(tmp, 'tie.kicad_pcb'), r, ALLOWED_TIE)
        out = os.path.join(tmp, 'tie_fan.kicad_pcb')
        js, log = fan(inp, out, r)
        print(f"     {log}")
        check("23 pads escaped, 1 failed (as upstream main)",
              js.get('escaped') == 23 and js.get('failed') == 1,
              f"escaped={js.get('escaped')} failed={js.get('failed')}")
        check("joint search does not replace a greedy result it only ties",
              'joint search' not in log, log)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print()
    if failures:
        print(f"FAILED: {len(failures)} check(s): " + '; '.join(failures))
        return 1
    print("PASSED")
    return 0


if __name__ == '__main__':
    sys.exit(main())
