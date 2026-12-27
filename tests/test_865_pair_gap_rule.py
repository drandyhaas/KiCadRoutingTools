#!/usr/bin/env python3
"""#865: a pair is built at a gap the board's `diff_pair_gap` rule allows.

    (rule "gap" (constraint diff_pair_gap (min 0.3mm)))

was read only beside a clearance rule that binds the pair: a pair asked 0.3 mm
apart was built at 0.25, without a word, and KiCad flagged every coupled run
(diff_pair_gap_out_of_range).

  1. the gap is raised to the rule's minimum, for every pair or for the one its
     condition names;
  2. it is lowered to the rule's maximum, whatever was asked;
  3. but not below what the pair's clearance allows: that rule is named NOT
     honoured, and refused under KICAD_RULES_STRICT=1;
  4. a rule of one layer is asked of that layer alone: the pair is built at the
     gap its own layer's rule allows, whatever the other's; --impedance, which
     solves one gap for all, names the rule it cannot hold;
  5. with no gap given the pair is built at the one the rule prefers (`opt`);
  and, with KiCad at hand, it finds no gap out of range but in the third case.

    python3 tests/test_865_pair_gap_rule.py
"""
import collections
import contextlib
import io
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS = []
PAIRS = os.path.join(ROOT, 'kicad_files', 'lvds_converter_dualclk.kicad_pcb')


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def built_at(path, leg='/CLK'):
    """The gap (mm) most of a pair's coupled length stands at."""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    ids = [next(i for i, n in pcb.nets.items() if n.name == leg + x) for x in '+-']
    p, n = ([s for s in pcb.segments if s.net_id == i and math.dist((s.start_x, s.start_y), (s.end_x, s.end_y)) > 0.5]
            for i in ids)
    length = collections.Counter()
    for a in p:
        ux, uy = a.end_x - a.start_x, a.end_y - a.start_y
        ln = math.hypot(ux, uy)
        for b in n:
            vx, vy = b.end_x - b.start_x, b.end_y - b.start_y
            if a.layer == b.layer and abs(ux * vy - uy * vx) < 1e-3 * ln * math.hypot(vx, vy):
                off = abs((b.start_x - a.start_x) * uy - (b.start_y - a.start_y) * ux) / ln
                gap = off - (a.width + b.width) / 2
                if 0 < gap < 0.6:
                    length[round(gap, 2)] += ln
    return length.most_common(1)[0][0] if length else None


def step(td, name, dru, *args, strict=False):
    src, out = (os.path.join(td, f'{name}{x}.kicad_pcb') for x in ('', '_out'))
    shutil.copyfile(PAIRS, src)
    if dru:
        with open(src[:-len('.kicad_pcb')] + '.kicad_dru', 'w', encoding='utf-8') as fh:
            fh.write('(version 1)\n' + dru + '\n')
    env = dict(os.environ, KICAD_RULES_STRICT='1' if strict else '0')
    r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('route_diff.py'), src, out, '--nets', '/CLK*',
                        '/DATA*', *args], capture_output=True, text=True, encoding='utf-8', errors='replace',
                       timeout=600, env=env)
    return r, r.stdout + r.stderr, out


def out_of_range(path):
    """How many gaps KiCad finds out of range, None without it."""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    rep = path + '.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '-o', rep, path], capture_output=True)
    with open(run_utils.evidence(rep, "KiCad's report"), encoding='utf-8') as fh:
        return sum(1 for v in json.load(fh)['violations'] if v['type'] == 'diff_pair_gap_out_of_range')


def rule(bounds, where=''):
    return f'(rule "gap" (constraint diff_pair_gap {bounds}){where})'


def pairs(td):
    _r, _log, out = step(td, 'plain', None)
    ok('(without a rule the pair is built at its clearance, 0.25 mm)', built_at(out) == 0.25, built_at(out))
    named = "NOT honoured (diff_pair_gap max 0.12 mm: 2 pair(s) built at 0.25 mm, the least their clearance allows"
    of_layer = lambda name, layer, mm: (f'(rule "{name}" (layer "{layer}") (constraint diff_pair_gap '       # noqa: E731
                                        f'(min {mm}mm) (opt {mm}mm) (max {mm}mm)))')
    for name, dru, args, gap, said in (
            ('1. a minimum of 0.3', rule('(min 0.3mm)'), (), 0.3, "raised to 0.3 mm by the .kicad_dru diff_pair_gap rule 'gap'"),
            ('1. one of the pair /CLK', rule('(min 0.3mm)', ' (condition "A.inDiffPair(\'/CLK\')")'), (), 0.3,
             "/CLK: coupling gap 0.25 mm raised to 0.3 mm by the .kicad_dru diff_pair_gap rule 'gap'"),
            ('2. a maximum of 0.2', rule('(max 0.2mm)'), ('--clearance', '0.15', '--diff-pair-gap', '0.3'), 0.2,
             "lowered to 0.2 mm by the .kicad_dru diff_pair_gap rule 'gap'"),
            ('2. a window of two rules', rule('(max 0.2mm)') + '\n(rule "least" (constraint diff_pair_gap (min 0.18mm)))',
             ('--clearance', '0.15', '--diff-pair-gap', '0.3'), 0.2,
             "lowered to 0.2 mm by the .kicad_dru diff_pair_gap rule 'gap'"),
            ('3. a maximum below the clearance', rule('(max 0.12mm)'), (), 0.25, named),
            ('4. a gap for each layer', of_layer('gap', 'F.Cu', 0.3) + '\n' + of_layer('back', 'B.Cu', 0.4), (), 0.3,
             'F.Cu=0.3mm/gap 0.3mm, B.Cu=0.3mm/gap 0.4mm'),
            ('4. ...of a layer the pair is not on', of_layer('back', 'B.Cu', 0.4), (), 0.25,
             'F.Cu=0.3mm/gap 0.25mm, B.Cu=0.3mm/gap 0.4mm'),
            ('5. a gap it prefers', rule('(min 0.28mm) (opt 0.32mm) (max 0.4mm)'), (), 0.32,
             "coupling gap 0.32 mm, the value the .kicad_dru diff_pair_gap rule 'gap' prefers")):
        r, log, out = step(td, 'b' + str(sum(map(ord, name))), dru, *args)
        if r.returncode or not os.path.isfile(out):
            raise AssertionError(f'BROKEN TEST: route_diff exit {r.returncode}\n{log[-1500:]}')
        ok(f'{name}: the pair is built at {gap} mm', built_at(out) == gap, built_at(out))
        ok('... which the step says', said in log, [ln.strip() for ln in log.splitlines() if 'gap ' in ln])
        n = out_of_range(out)
        if n is not None:
            ok(f'... and KiCad finds {"the gaps too wide" if said is named else "no gap out of range"}',
               (n > 0) == (said is named), n)
    _r, log, out = step(td, 'solved', of_layer('gap', 'F.Cu', 0.3) + '\n' + of_layer('back', 'B.Cu', 0.4), '--impedance', '100')
    ok('4. --impedance: one gap, and the rule it leaves is named', built_at(out) == 0.4 and "rule 'gap': NOT honoured "
       "(diff_pair_gap max 0.3 mm: 2 pair(s) built at 0.4 mm, one gap on every layer" in log,
       (built_at(out), [ln.strip() for ln in log.splitlines() if 'NOT honoured' in ln]))
    r, log, _out = step(td, 'strict', rule('(max 0.12mm)'), strict=True)
    ok('strict, the rule that cannot be held refuses the step', r.returncode == 1 and 'RULE GUARD' in log
       and "'gap'" in log, f'exit {r.returncode}: {log[-200:]}')
    r, log, _out = step(td, 'strict_held', rule('(min 0.3mm)'), strict=True)
    ok('... and the one that is held does not', r.returncode == 0, f'exit {r.returncode}: {log[-200:]}')


def main():
    with tempfile.TemporaryDirectory() as td:
        pairs(td)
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
