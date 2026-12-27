#!/usr/bin/env python3
"""The QFN LATTICE fans a part out at the rule regions its pads stand in, as
the stub fanout does (#1843).

A `.kicad_dru` clearance / track_width rule conditioned on a part's
courtyard (`A.insideCourtyard('U1')`) is a region of the rule-area reader,
and the fan-out engines floor their one clearance and one width at the
regions the part's pads stand in (`area_clearance.part_region_floors`). The
stub engine did; the lattice (`--method lattice`, and `--method auto` on a
board with inner layers, the default) only bound the stub engine's
signature and laid its lanes at the step's raw sizes, so its copper shipped
under the rule: a track_width error per track in the courtyard and
clearance errors between its lanes. Its own ladder of rungs also stepped
the track down below the rule's minimum.

On a generated four-layer 0.5 mm QFN-64 bench (tests/stress/qfn_synth/
synth_qfn.py; the step at 0.15 mm clearance and 0.2 mm track) with a
courtyard drawn round the QFN and a rule there of clearance 0.2 mm and
track_width min 0.25 mm:

  1. `--method lattice`: the lattice lays the part (not the stub fanout's
     fallback), every track it lays is at least 0.25 mm, check_drc finds no
     track_width or clearance row, and the step names the rule for both
     values; every rung the ladder kept draws its track at 0.25 mm or more;
     the step's rules report names the rule as routed to in the courtyard,
     not as NOT honoured, and the RULE GUARD does not list it;
  2. `--method auto` on the same four-layer board: the same;
  3. the ladder itself: the rungs the policy gives below the step's sizes
     step the track under the minimum without a floor and never below it
     with one, and so does the finest rung a face's fan is sized for
     ('fan_rung');
  4. INERT: a .kicad_dru with no region (a track_width rule below the run's
     width) lays the very copper of the run with no .kicad_dru;
  5. the step's reads of the regions take no announcement from its own
     install: a per-layer rule is still announced on the console.

    python3 tests/test_dru_region_qfn_lattice.py
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

QFN = os.path.join(ROOT, 'py_router', 'qfn_fanout.py')
RULE = ('(rule "fan" (constraint track_width (min 0.25mm)) (constraint clearance (min 0.2mm)) '
        '(condition "A.insideCourtyard(\'U1\')"))\n')
ROWS = ('TRACK-WIDTH', 'SEGMENT-SEGMENT', 'VIA-SEGMENT', 'PAD-SEGMENT', 'PAD-VIA', 'VIA-VIA',
        'SEGMENT-CROSSING')
FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def bench(td):
    """The generated bench with a courtyard drawn round its QFN (U1), and its spec."""
    raw = os.path.join(td, 'bench.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                    '--family', 'q64p5', '--order', 'shuffle', '--seed', '0', '--fill', '0.5'], check=True,
                   capture_output=True)
    run_utils.evidence(raw, 'the generated bench')
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        spec = json.load(fh)
    with open(raw, encoding='utf-8') as fh:
        text = fh.read()
    head = '(25 "Edge.Cuts" user))'
    fp = re.search(r'\(footprint "[^"]*" \(layer "F\.Cu"\) \(uuid "[^"]*"\) \(at 30 30\)\n', text)
    if head not in text or fp is None or spec.get('ref') != 'U1':
        raise AssertionError('BROKEN TEST: the bench is not the one this test draws a courtyard on')
    text = text.replace(head, '(25 "Edge.Cuts" user) (31 "F.CrtYd" user "F.Courtyard"))', 1)
    text = (text[:fp.end()] + '    (fp_rect (start -5.25 -5.25) (end 5.25 5.25) (stroke (width 0.05) '
            '(type solid)) (fill no) (layer "F.CrtYd") (uuid "00000000-0000-4000-8000-0000000c0001"))\n'
            + text[fp.end():])
    with open(raw, 'w', encoding='utf-8') as fh:
        fh.write(text)
    return raw, spec


def stage(raw, dst, dru):
    """`raw` with its siblings as `dst`, and a .kicad_dru holding `dru` (None: no .kicad_dru)."""
    from copy_board import copy_board
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(raw, dst)
    path = dst[:-len('.kicad_pcb')] + '.kicad_dru'
    if dru is not None:
        with open(path, 'w') as fh:
            fh.write('(version 1)\n' + dru)
    elif os.path.exists(path):
        os.remove(path)
    return run_utils.evidence(dst, 'the staged board')


def fanout(board, out, spec, method):
    argv = [sys.executable, '-X', 'utf8', QFN, board, '--output', out, '--component', spec['ref'],
            '--clearance', str(spec['clearance']), '--width', str(spec['track']), '--via-size', str(spec['via']),
            '--via-drill', str(spec['drill']), '--no-fix-drc-settings']
    if method is not None:
        argv += ['--method', method]
    r = run_utils.check(argv, accept=True)
    run_utils.evidence(out, "the fanout's board")
    m = re.search(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    if not m:
        raise AssertionError(f'BROKEN TEST: no JSON_SUMMARY\n{r.stdout[-1500:]}')
    return json.loads(m.group(1)), r.stdout


def drc(board):
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_drc.py'), board,
                        '--max-print', '0'], cwd=ROOT, capture_output=True, text=True, encoding='utf-8',
                       errors='replace', timeout=600)
    out = r.stdout + r.stderr
    if 'Traceback' in out or not ('NO DRC VIOLATIONS' in out or 'DRC VIOLATION' in out):
        raise AssertionError(f'BROKEN TEST: no verdict from check_drc.py\n{out[-1500:]}')
    return {k: int(m.group(1)) for k in ROWS for m in [re.search(rf'^{k} violations \((\d+)\)', out, re.M)] if m}


def copper(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(path)
    return (sorted((round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4), round(s.width, 4),
                    s.layer, s.net_id) for s in p.segments if not getattr(s, 'graphic', False)),
            sorted((round(v.x, 4), round(v.y, 4), round(v.size, 4), v.net_id) for v in p.vias))


def floored(td, raw, spec, n, method):
    label = method or 'auto (no --method)'
    print(f'{n}. {label}: the lattice lays the part at the rule\'s sizes')
    inp = stage(raw, os.path.join(td, f'r{n}.kicad_pcb'), RULE)
    out = os.path.join(td, f'r{n}_fan.kicad_pcb')
    js, log = fanout(inp, out, spec, method)
    r = (js.get('fanout_paths') or {}).get(spec['ref']) or {}
    ok(f'{label}: the lattice lays the part', r.get('path') in ('lattice', 'lattice+stubs'),
       f"path {r.get('path')} ({r.get('fallback')}: {r.get('why')})")
    sizes = r.get('sizes') or {}
    ok(f'{label}: at the rule\'s clearance and track', abs(sizes.get('clearance', 0) - 0.2) < 1e-9
       and abs(sizes.get('track_width', 0) - 0.25) < 1e-9, f'sizes {sizes}')
    widths = sorted({w for _a, _b, _c, _d, w, _l, _n in copper(out)[0]})
    ok(f'{label}: every track it lays is at least the rule\'s 0.25 mm minimum',
       widths and widths[0] >= 0.25 - 1e-9, f'widths {widths}')
    rungs = r.get('rungs') or []
    ok(f'{label}: every rung the ladder kept draws its track at the minimum or wider',
       all(float((g.get('sizes') or g).get('track_width', 0)) >= 0.25 - 1e-9 for g in rungs), f'rungs {rungs}')
    rows = drc(out)
    ok(f'{label}: check_drc finds no track_width or clearance row', not rows, f'{rows}')
    ok(f"{label}: the rules report names rule 'fan' routed to in the courtyard",
       ".kicad_dru rule 'fan': in the courtyard of U1, clearance min 0.2 mm: tracks and vias are "
       "routed to it there" in log, 'not on the console')
    ok(f"{label}: and not as NOT honoured, nor in the RULE GUARD",
       "rule 'fan': NOT honoured" not in log and 'insideCourtyard() not modelled' not in log,
       [ln for ln in log.splitlines() if 'NOT honoured' in ln or 'not modelled' in ln][:3])
    for kind, what in (('clearance', "U1's escape is spaced at its clearance in the courtyard of U1, 0.15 -> 0.2 mm"),
                       ('track', "U1's escape is drawn at its track_width minimum in the courtyard of U1, "
                                 "0.2 -> 0.25 mm")):
        ok(f"{label}: the step names rule 'fan' and the courtyard for its {kind}",
           f".kicad_dru rule 'fan': {what}" in log, 'not on the console')
    return rungs


def ladder():
    print("3. the ladder's rungs hold the minimum")
    from qfn_fanout import lattice_method as LM
    step = dict(clearance=0.2, track_width=0.25, via_diameter=0.5, via_drill=0.2)
    import inspect
    takes = 'track_floor' in inspect.signature(LM._rungs).parameters
    ok('the rungs take a track floor', takes)
    bare = LM._rungs(4, step, 0.2)
    ok('without a floor, a rung steps the track below 0.25 mm (what the ladder did)',
       any(g['track_width'] < 0.25 - 1e-9 for g in bare), f'{bare}')
    if not takes:
        return
    held = LM._rungs(4, step, 0.2, 0.25)
    ok('with the floor, no rung does, and the vias still step down',
       held and all(g['track_width'] >= 0.25 - 1e-9 for g in held)
       and any(g['via_diameter'] < step['via_diameter'] - 1e-9 for g in held), f'{held}')
    QL, _RE = LM._lattice_modules()
    ctx = types.SimpleNamespace(QL=QL, n_cu=4, ext=0.0, nc={}, track_floor=0.25,
                                board_rules={'min_hole_to_hole': 0.25, 'min_copper_edge_clearance': 0.3})
    fan = LM._rules_for(ctx, 0.1)(step).get('fan_rung') or {}
    ok("and the finest rung a face's fan is sized for draws its track at the minimum",
       fan and fan['track'] >= 0.25 - 1e-9 and fan['fan_track'] >= 0.25 - 1e-9, f'{fan}')


def inert(td, raw, spec):
    print('4. INERT: a .kicad_dru with no region lays the copper of a run with none')
    a = stage(raw, os.path.join(td, 'i_none.kicad_pcb'), None)
    b = stage(raw, os.path.join(td, 'i_rule.kicad_pcb'), '(rule "thin" (constraint track_width (min 0.1mm)))\n')
    oa, ob = os.path.join(td, 'i_none_fan.kicad_pcb'), os.path.join(td, 'i_rule_fan.kicad_pcb')
    _js_a, log_a = fanout(a, oa, spec, 'lattice')
    _js_b, log_b = fanout(b, ob, spec, 'lattice')
    ca, cb = copper(oa), copper(ob)
    ok('the same tracks and vias', ca == cb and ca[0], f'{len(ca[0])}/{len(ca[1])} vs {len(cb[0])}/{len(cb[1])}')
    ok('and no rule raises the step', 'U1\'s escape is' not in log_a + log_b)


def announced(td, raw, spec):
    print("5. a per-layer rule is announced by the lattice's step")
    a = stage(raw, os.path.join(td, 'p_layer.kicad_pcb'), '(rule "inner" (layer inner) (constraint clearance (min 0.2mm)))\n')
    _js, log = fanout(a, os.path.join(td, 'p_layer_fan.kicad_pcb'), spec, 'lattice')
    ok('the per-layer map is said on the console',
       "Per-layer clearance rules from the board's .kicad_dru (#498" in log, 'not on the console')


def main():
    with tempfile.TemporaryDirectory() as td:
        raw, spec = bench(td)
        if (spec['clearance'], spec['track'], len(spec['layers'])) != (0.15, 0.2, 4):
            raise AssertionError(f'BROKEN TEST: the bench\'s sizes moved: {spec}')
        rungs = floored(td, raw, spec, 1, 'lattice')
        ok('the bench takes a rung (the ladder is exercised)', bool(rungs), 'no rung kept')
        floored(td, raw, spec, 2, None)
        ladder()
        inert(td, raw, spec)
        announced(td, raw, spec)
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}):')
        for f in FAILS:
            print(f'  - {f}')
        return 1
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
