#!/usr/bin/env python3
"""The chain starts every step at sizes that meet the board's own .kicad_dru,
and check_drc grades the clearance rule a condition of `A.Net != B.Net` only.

1. A clearance rule whose condition reads nothing but `A.Net != B.Net` is the
   unconditioned rule to KiCad (clearance is tested only between items of
   different nets): the layer channel every routing step installs
   (kicad_dru.read_board_layer_clearances) holds it on every copper layer, or
   on its `(layer ...)` clause's, and it is no longer an unmodelled rule. A
   condition with any other term stays where it was.
2. check_drc grades it: on a routed board, the rule graded exactly as the same
   rule with no condition, every added row at its value, and nothing NOT
   GRADED; without the rules file the grade is the board's own.
3. autoroute.analyze: a track_width minimum every net is held to and such a
   clearance rule raise the first size rung (named 'rules'), the pair width
   and gap; the narrower floor rung stays as it was; the floors are disclosed
   (custom_floors) and pair_step_sizes agrees. A rule that binds only some
   nets, or one below the chain's sizes, changes nothing; neither does a board
   with no rules file. --floor-first's one rung is raised in place, and
   --board-rules' via meets a via rule above the class via.

    python3 tests/test_chain_custom_rules.py
"""
import collections
import contextlib
import io
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

from run_utils import evidence                                  # noqa: E402

ROUTED = os.path.join(ROOT, 'kicad_files', 'routed_output.kicad_pcb')
FOUR = os.path.join(ROOT, 'kicad_files', 'tigard.kicad_pcb')
FAILS = []


def check(name, cond, detail=''):
    print(('  PASS  ' if cond else '  FAIL  ') + name + (f'  [{detail}]' if detail else ''))
    if not cond:
        FAILS.append(name)


def _board(td, src, label, dru=None):
    """SRC copied into TD/LABEL with its siblings, and DRU (text) beside it."""
    from copy_board import copy_board
    d = os.path.join(td, label)
    os.makedirs(d)
    dst = os.path.join(d, 'b.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(src, dst)
    if dru is not None:
        with open(os.path.join(d, 'b.kicad_dru'), 'w', encoding='utf-8') as fh:
            fh.write('(version 1)\n' + dru)
    return evidence(dst)


def test_reader():
    print('1. the layer channel reads a condition of A.Net != B.Net only')
    from kicad_dru import parse_dru_layer_clearances, read_board_unmodelled_clearance_rules
    L4 = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
    m, n = parse_dru_layer_clearances(
        '(rule g (constraint clearance (min 0.2mm)) (condition "A.Net != B.Net"))', L4)
    check('every copper layer', m == {l: 0.2 for l in L4}, str(m))
    check('no skip note', not n, str(n))
    m, _ = parse_dru_layer_clearances(
        '(rule g (constraint clearance (min 0.2mm)) (condition "A.Net != B.Net && B.Net != A.Net"))', L4)
    check('the term twice: every copper layer', m == {l: 0.2 for l in L4}, str(m))
    m, _ = parse_dru_layer_clearances(
        '(rule g (layer outer) (constraint clearance (min 0.2mm)) (condition "A.Net != B.Net"))', L4)
    check('with a layer clause: its layers', m == {'F.Cu': 0.2, 'B.Cu': 0.2}, str(m))
    for cond in ("A.Net != B.Net && A.NetClass == 'HV'", "A.Net != B.Net || A.Type == 'Via'",
                 "A.Net == B.Net"):
        m, n = parse_dru_layer_clearances(
            f'(rule g (constraint clearance (min 0.2mm)) (condition "{cond}"))', L4)
        check(f'"{cond}": not a layer rule', m == {} and len(n) == 1, f'{m} {n}')
    with tempfile.TemporaryDirectory() as td:
        b = _board(td, FOUR, 'u', '(rule g (constraint clearance (min 0.2mm)) (condition "A.Net != B.Net"))\n')
        check('not an unmodelled rule', read_board_unmodelled_clearance_rules(b, L4) == [])


def _grade(board):
    from check_drc import run_drc
    ng = []
    with contextlib.redirect_stdout(io.StringIO()):
        rows = run_drc(board, clearance=0.1, quiet=True, print_summary=False,
                       check_sizes=False, clearance_margin=0.0, not_graded=ng)
    return [r for r in rows if not r.get('accepted')], ng


def test_grader():
    print('2. check_drc grades the rule')
    with tempfile.TemporaryDirectory() as td:
        plain = _board(td, ROUTED, 'plain')
        distinct = _board(td, ROUTED, 'distinct',
                          '(rule g (constraint clearance (min 0.3mm)) (condition "A.Net != B.Net"))\n')
        uncond = _board(td, ROUTED, 'uncond', '(rule g (constraint clearance (min 0.3mm)))\n')
        r0, _ = _grade(plain)
        rd, ngd = _grade(distinct)
        ru, _ = _grade(uncond)
        by = lambda rows: collections.Counter(r['type'] for r in rows)
        check('the rule adds clearance rows', len(rd) > len(r0), f'{len(r0)} -> {len(rd)}')
        check('graded as the unconditioned rule', by(rd) == by(ru), f'{by(rd)} vs {by(ru)}')
        req = {round(r['required_mm'], 4) for r in rd if 'required_mm' in r}
        check('every clearance row at the rule', req == {0.3}, str(req))
        check('nothing NOT GRADED for it',
              not any(row.get('rule') == 'g' for row in ngd), str(ngd))


def _analyze(board, **kw):
    import autoroute as AP
    with contextlib.redirect_stdout(io.StringIO()):
        return AP.analyze(board, **kw)


SIZES = ('clearance', 'track', 'via', 'drill', 'fine_via', 'fine_drill', 'pair_gap', 'pair_width',
         'size_rungs')


def test_analyze():
    print('3. autoroute starts every step at the custom floors')
    import autoroute as AP
    with tempfile.TemporaryDirectory() as td:
        plain = _board(td, FOUR, 'plain')
        a0 = _analyze(plain)
        check('no rules file: no floors', a0['custom_floors'] == {} and
              AP.custom_rule_floors(plain, None, a0['layers']) == {})
        base = {k: a0[k] for k in SIZES}
        rungs0 = a0['size_rungs']
        check('the plain chain starts below 0.15', a0['track'] < 0.15 and a0['clearance'] < 0.15,
              str(base))

        ruled = _board(td, FOUR, 'ruled',
                       '(rule w (constraint track_width (min 0.15mm)))\n'
                       '(rule c (constraint clearance (min 0.15mm)) (condition "A.Net != B.Net"))\n')
        a = _analyze(ruled)
        check('track and pair width at the track_width rule',
              a['track'] == 0.15 and a['pair_width'] == 0.15, f"{a['track']} {a['pair_width']}")
        check('clearance and pair gap at the clearance rule',
              a['clearance'] == 0.15 and a['pair_gap'] == 0.15, f"{a['clearance']} {a['pair_gap']}")
        r = a['size_rungs']
        check("the first rung is 'rules' at both",
              r[0] == {'name': 'rules', 'clearance': 0.15, 'track': 0.15}, str(r))
        check('the floor rung below it stays as it was', r[1:] == rungs0[-1:], f'{r} vs {rungs0}')
        check('the floors are disclosed', a['custom_floors'] == {'track': [0.15, 'w'],
                                                                'clearance': [0.15, None]},
              str(a['custom_floors']))
        check('the vias are as before', (a['via'], a['drill'], a['fine_via'], a['fine_drill']) ==
              (a0['via'], a0['drill'], a0['fine_via'], a0['fine_drill']))
        with contextlib.redirect_stdout(io.StringIO()):
            ps = AP.pair_step_sizes(ruled)
        check('pair_step_sizes agrees', ps == (0.15, 0.15), str(ps))
        why = AP.plan_steps(a)['rules_why']
        check('the plan names the floors', "track 0.15 mm by 'w'" in why and 'clearance 0.15' in why,
              why[-160:])
        check('the plain plan does not', '.kicad_dru' not in AP.plan_steps(a0)['rules_why'])

        some = _board(td, FOUR, 'some',
                      "(rule w (constraint track_width (min 0.15mm)) (condition \"A.NetName == 'GND'\"))\n")
        a1 = _analyze(some)
        check('a rule that binds some nets only: no change', {k: a1[k] for k in SIZES} == base,
              str({k: a1[k] for k in SIZES}))
        low = _board(td, FOUR, 'low',
                     '(rule w (constraint track_width (min 0.05mm)))\n'
                     '(rule c (constraint clearance (min 0.05mm)) (condition "A.Net != B.Net"))\n')
        a2 = _analyze(low)
        check('a rule below the chain\'s sizes: no change', {k: a2[k] for k in SIZES} == base,
              str({k: a2[k] for k in SIZES}))

        f = _analyze(ruled, floor_first=True)
        check('--floor-first: its one rung raised in place',
              f['size_rungs'] == [{'name': 'rules', 'clearance': 0.15, 'track': 0.15}],
              str(f['size_rungs']))
        via = _board(td, FOUR, 'via', '(rule v (constraint via_diameter (min 0.9mm)) '
                                      '(condition "A.Type == \'Via\'"))\n')
        br = _analyze(via, board_rules=True)
        check('--board-rules: the via meets a via rule above the class via',
              br['via'] >= 0.9 and br['fine_via'] == br['via'], f"{br['via']} {br['fine_via']}")


def main():
    test_reader()
    test_grader()
    test_analyze()
    if FAILS:
        print(f'\nFAIL: {len(FAILS)} check(s): ' + '; '.join(FAILS))
        return 1
    print('\nALL CHECKS PASSED')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
