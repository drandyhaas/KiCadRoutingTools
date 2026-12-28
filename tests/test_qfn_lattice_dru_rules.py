#!/usr/bin/env python3
"""The QFN LATTICE holds the board's .kicad_dru clearance rules, as the stub fanout does (#1565) and check_drc grades
them: a rule scoped by net class or by item type (#1491), a per-layer rule (#498), a rule bound to one part (#2071).

The lattice prices every pair at its net classes; its guard (lattice_method.clearance_refusals) used to as well, so a
rule raising a pair above the classes went unseen and the lattice laid copper below it. Its guard now prices each pair
of items through the route steps' own resolver (lattice_method.PairRules), and the clearance ladder lays the lanes it
names again at the value the rule sets -- the lattice plans round the rule -- or leaves them to the stub fanout.

On a generated four-layer 0.5 mm QFN-64 bench (tests/stress/qfn_synth/synth_qfn.py) with the nets of its first faces
in a class HV at the Default class's clearance, and a .kicad_dru rule at the step's clearance and half a track more
(each a qfn_fanout --method lattice run, graded by check_drc.py, which grades every one of these rules):

  1. NET CLASS: `A.NetClass == 'HV' && B.NetClass == 'HV'`;
  2. ITEM TYPE: `A.Type == 'Via' && B.Type == 'Track'`;
  3. A PER-LAYER rule on the inner layers;
  4. A PART: `A.NetClass == 'HV' && B.Reference == '<the QFN>'`, at twice the step's clearance -- and no lane of an HV
     net takes a rung: the net class a rung declares on its net would take the net out of the class the rule names.

Each: the lattice lays the part (path lattice or lattice+stubs, not the stub fanout's fallback), check_drc finds no
clearance row the rule adds (the output graded with the .kicad_dru and without it agree), and the step names the rules
its guard holds. Before the change the lattice laid rows below each rule (9, 76, 27 and 61 on this bench).

  6. THE HOLE OF A VIA: `A.isPlated() && B.Type == 'track'`, a hole_clearance rule 0.1 mm beyond what a via's ring and the
     step's clearance hold (a manufacturer's template asks 0.33 mm so). The lattice spaced a via by its ring alone and laid
     84 rows inside the rule; a run that keeps the board's rules then took those lanes off again. Now it spaces each via
     by the ring the rule needs, its own and those it finds on the board (a row of another net's stands before the pins).

  7. BY LAYER AND BY KIND OF ITEM: `(layer outer)` with `A.Type == 'track'`, and its like for the inner layers, 0.1 mm above
     the step's clearance. It is no net's class and set between no two nets, so the ladder knew no wider clearance to try
     and gave the whole part to the stub fanout. Now the part is laid at the clearance the check names.

  5. INERT: a .kicad_dru with only a track-width rule lays the very copper of the run with no .kicad_dru, and names no
     rule held; PairRules.for_step is None for both.

    python3 tests/test_qfn_lattice_dru_rules.py
"""
import contextlib
import copy
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

QFN = os.path.join(ROOT, 'py_router', 'qfn_fanout.py')
ROWS = ('SEGMENT-SEGMENT', 'SEGMENT-SEGMENT-TRACK-RULE', 'VIA-SEGMENT', 'PAD-SEGMENT', 'PAD-VIA', 'VIA-VIA',
        'SEGMENT-CROSSING')
HELD = "clearance rules held by the lattice's guard"
FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def bench(td):
    raw = os.path.join(td, 'bench.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                    '--family', 'q64p5', '--order', 'shuffle', '--seed', '0', '--fill', '0.5'], check=True,
                   capture_output=True)
    run_utils.evidence(raw, 'the generated bench')
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        return raw, json.load(fh)


def stage(raw, dst, dru):
    """`raw` with its siblings as `dst`: a class HV, at the Default class's clearance, holding the nets of the bench's
    first faces; and a .kicad_dru holding `dru` (an s-expression body; None: no .kicad_dru)"""
    from copy_board import copy_board
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(raw, dst)
    pro = dst[:-len('.kicad_pcb')] + '.kicad_pro'
    with open(pro) as fh:
        proj = json.load(fh)
    ns = proj['net_settings']
    base = next(c for c in ns['classes'] if c['name'] == 'Default')
    hv = copy.deepcopy(base)
    hv.update(name='HV', priority=0)
    ns['classes'] = [base, hv]
    ns['netclass_patterns'] = [{'netclass': 'HV', 'pattern': 'S[0-3]*'}]
    with open(pro, 'w') as fh:
        json.dump(proj, fh, indent=2)
    path = dst[:-len('.kicad_pcb')] + '.kicad_dru'
    if dru is not None:
        with open(path, 'w') as fh:
            fh.write('(version 1)\n' + dru + '\n')
    elif os.path.exists(path):
        os.remove(path)
    return run_utils.evidence(dst, 'the staged board')


def fanout(board, out, spec):
    argv = [sys.executable, '-X', 'utf8', QFN, board, '--output', out, '--component', spec['ref'],
            '--clearance', str(spec['clearance']), '--width', str(spec['track']), '--via-size', str(spec['via']),
            '--via-drill', str(spec['drill']), '--method', 'lattice', '--no-fix-drc-settings']
    r = run_utils.check(argv, accept=True)
    run_utils.evidence(out, "the fanout's board")
    m = re.search(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    if not m:
        raise AssertionError(f'BROKEN TEST: no JSON_SUMMARY\n{r.stdout[-1500:]}')
    return json.loads(m.group(1)), r.stdout


def drc(board):
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_drc.py'), board,
                        '--no-size-checks', '--max-print', '0'], cwd=ROOT, capture_output=True, text=True,
                       encoding='utf-8', errors='replace', timeout=600)
    out = r.stdout + r.stderr
    if 'Traceback' in out or not ('NO DRC VIOLATIONS' in out or 'DRC VIOLATION' in out):
        raise AssertionError(f'BROKEN TEST: no verdict from check_drc.py\n{out[-1500:]}')
    return {k: int(m.group(1)) for k in ROWS for m in [re.search(rf'^{k} violations \((\d+)\)', out, re.M)] if m}


def added_rows(out):
    """the clearance rows check_drc grades on `out` that it does not grade on the same copper with no .kicad_dru"""
    from copy_board import copy_board
    bare = out[:-len('.kicad_pcb')] + '_bare.kicad_pcb'
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(out, bare)
    os.remove(bare[:-len('.kicad_pcb')] + '.kicad_dru')
    ruled, unruled = drc(out), drc(bare)
    return {k: ruled.get(k, 0) - unruled.get(k, 0) for k in ROWS if ruled.get(k, 0) != unruled.get(k, 0)}, ruled


def copper(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(path)
    return (sorted((round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4), round(s.width, 4),
                    s.layer, s.net_id) for s in p.segments if not getattr(s, 'graphic', False)),
            sorted((round(v.x, 4), round(v.y, 4), round(v.size, 4), v.net_id) for v in p.vias))


def held(td, raw, spec, n, label, dru, hv_no_rung=False):
    print(f'{n}. the lattice holds {label}')
    inp = stage(raw, os.path.join(td, f'r{n}.kicad_pcb'), dru)
    out = os.path.join(td, f'r{n}_fan.kicad_pcb')
    js, log = fanout(inp, out, spec)
    r = (js.get('fanout_paths') or {}).get(spec['ref']) or {}
    ok('the lattice lays the part', r.get('path') in ('lattice', 'lattice+stubs'), r)
    added, ruled = added_rows(out)
    ok('check_drc finds no clearance row the rule adds', not added, f'added {added}; graded {ruled}')
    ok("...and the step names the rules its guard holds", HELD in log)
    if hv_no_rung:
        hv = sorted(m for g in (r.get('rungs') or []) for m in (g.get('members') or []) if re.match(r'S[0-3]', m))
        ok('no lane of an HV net takes a rung', not hv, hv)


def add_vias(board, spec):
    """a via of the ground's in front of every eighth pin of the part, between it and the next"""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    fp = pcb.footprints[spec['ref']]
    gnd = next(i for i, n in pcb.nets.items() if n.name == 'GND')
    out, seen = [], 0
    for p in fp.pads:
        dx, dy = p.global_x - fp.x, p.global_y - fp.y
        if max(abs(dx), abs(dy)) < 2 or p.net_id == gnd:
            continue
        seen += 1
        if seen % 8:
            continue
        side = (1 if dx > 0 else -1, 0) if abs(dx) > abs(dy) else (0, 1 if dy > 0 else -1)
        x, y = p.global_x + 1.6 * side[0] + 0.25 * abs(side[1]), p.global_y + 1.6 * side[1] + 0.25 * abs(side[0])
        out.append(f'  (via (at {x:.3f} {y:.3f}) (size {spec["via"]}) (drill {spec["drill"]}) (layers "F.Cu" "B.Cu") (net {gnd})'
                   f' (uuid "00000000-0000-4000-8000-{seen:012d}"))\n')
    with open(board, encoding='utf-8') as fh:
        text = fh.read().rstrip()
    with open(board, 'w', encoding='utf-8') as fh:
        fh.write(text[:-1] + ''.join(out) + ')\n')
    return len(out)


def holes(td, raw, spec):
    print("6. a rule for the distance from a hole to a track")
    least = round((spec['via'] - spec['drill']) / 2 + spec['clearance'] + 0.1, 4)
    dru = f'(rule "holes" (constraint hole_clearance (min {least}mm)) (condition "A.isPlated() && B.Type == \'track\'"))'
    for name, given in (('of its own vias', False), ('of the vias it finds on the board', True)):
        inp = stage(raw, os.path.join(td, f'holes{given:d}.kicad_pcb'), dru)
        n = add_vias(inp, spec) if given else 0
        out = os.path.join(td, f'holes{given:d}_fan.kicad_pcb')
        js, _log = fanout(inp, out, spec)
        r = (js.get('fanout_paths') or {}).get(spec['ref']) or {}
        found = os.path.join(td, 'holes.json')
        subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_drc.py'), out, '--quiet',
                        '--no-size-checks', '--json', found], capture_output=True, text=True)
        # (a lane with no way has the stub fanout's stub, straight past what stands before its pin: not the lattice's)
        with open(found, encoding='utf-8') as fh:
            near = [x for x in json.load(fh)['items'] if x['type'] == 'track-hole' and x['net2'] not in (r.get('stubbed') or ())]
        ok(f'the lattice lays the part, clear of the holes {name}' + (f' ({n})' if n else ''),
           r.get('path') in ('lattice', 'lattice+stubs') and not near and (n > 4 or not given), (r.get('path'), len(near), near[:2], n))
        ok('...and leaves few of its lanes behind', r.get('out', 0) >= r.get('lanes', 99) - (n or 2), r)


def by_kind(td, raw, spec):
    print('7. the lattice is laid at the clearance a rule by layer and by kind of item asks')
    wide = round(spec['clearance'] + 0.1, 4)
    dru = '\n'.join(f'(rule "{l_}" (layer {l_}) (constraint clearance (min {wide}mm)) (condition "A.Type == \'track\'"))'
                    for l_ in ('outer', 'inner'))
    out = os.path.join(td, 'kind_fan.kicad_pcb')
    js, _log = fanout(stage(raw, os.path.join(td, 'kind.kicad_pcb'), dru), out, spec)
    r = (js.get('fanout_paths') or {}).get(spec['ref']) or {}
    ok('every lane of the part is out', r.get('path') == 'lattice' and r.get('clearance') == 'rule' and r['out'] == r['lanes'] > 50, r)
    added, ruled = added_rows(out)
    ok('check_drc finds no clearance row the rule adds', not added, f'added {added}; graded {ruled}')


def inert(td, raw, spec):
    print('5. a .kicad_dru with no clearance rule: inert')
    from kicad_parser import parse_kicad_pcb
    import qfn_fanout as QF
    from qfn_fanout import lattice_method as LM
    a = stage(raw, os.path.join(td, 'nodru.kicad_pcb'), None)
    b = stage(raw, os.path.join(td, 'width.kicad_pcb'), '(rule "width" (constraint track_width (min 0.1mm)))')
    step = dict(clearance=spec['clearance'], track_width=spec['track'], via_diameter=spec['via'],
                via_drill=spec['drill'])
    for p_ in (a, b):
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(p_)
            nc, _l = QF.resolve_class_clearances(pcb)
            got = LM.PairRules.for_step(pcb, step, nc)
        ok(f'PairRules.for_step is None ({os.path.basename(p_)})', got is None, got and got.describe())
    fanout(a, os.path.join(td, 'nodru_fan.kicad_pcb'), spec)
    _js, log = fanout(b, os.path.join(td, 'width_fan.kicad_pcb'), spec)
    ok('the very copper of the run with no .kicad_dru',
       copper(os.path.join(td, 'nodru_fan.kicad_pcb')) == copper(os.path.join(td, 'width_fan.kicad_pcb')))
    ok('...and no rule named held', HELD not in log)


def main():
    td = tempfile.mkdtemp(prefix='qfn_lattice_dru_')
    try:
        raw, spec = bench(td)
        # (the rules' values from the bench's own sizes: the step's clearance and half a track more; the part's rule at
        # twice the step's clearance)
        c1 = round(spec['clearance'] + spec['track'] / 2, 4)
        c2 = round(2 * spec['clearance'], 4)
        rule = '(rule "R" (constraint clearance (min {c}mm)) (condition "{cond}"))'
        held(td, raw, spec, 1, 'a rule scoped by net class',
             rule.format(c=c1, cond="A.NetClass == 'HV' && B.NetClass == 'HV'"))
        held(td, raw, spec, 2, 'a rule scoped by item type',
             rule.format(c=c1, cond="A.Type == 'Via' && B.Type == 'Track'"))
        held(td, raw, spec, 3, 'a per-layer rule', f'(rule "inner" (layer inner) (constraint clearance (min {c1}mm)))')
        held(td, raw, spec, 4, 'a rule bound to one part',
             rule.format(c=c2, cond=f"A.NetClass == 'HV' && B.Reference == '{spec['ref']}'"), hv_no_rung=True)
        inert(td, raw, spec)
        holes(td, raw, spec)
        by_kind(td, raw, spec)
    finally:
        shutil.rmtree(td, ignore_errors=True)
    print()
    if FAILS:
        print(f'FAILED: {len(FAILS)} check(s): ' + '; '.join(FAILS))
        return 1
    print('PASSED')
    return 0


if __name__ == '__main__':
    sys.exit(main())
