#!/usr/bin/env python3
"""#1363: the groups the board's length and skew rules hold together, net by net.

The bus step lays its lanes with no length target and used to say how many
rows of those rules its nets break, no more. check_drc.length_groups reads each
group whole -- how long its nets are, where the rule wants them, what each
lacks or has too much -- and the step says it on its console and in its
summary's `length_groups` (tests/test_1316_bus_out_siblings.py runs the step).

A small board of three groups, each net a straight track between two pads:
  1. a length window: one net short of it, one past it, one inside;
  2. a skew rule: every net against the longest of its group. A pair that a
     later rule matches within itself is that rule's (KiCad's last match), so
     it is in no group;
  3. a skew group with one net no track joins: it has no longest net, so
     nothing in it is graded.
Rows: the figures of each group; `lacks` and `over` together are exactly the
nets check_drc's own two passes flag, by the same amounts; the scope keeps a
group with one net in it whole and leaves the others out; a board with no
rules file has no groups.

    python3 tests/test_1363_length_groups.py
"""
import contextlib
import io
import os
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from synth import RoutingBoard                                   # noqa: E402

DRU = '''(version 1)
(rule "window"
  (condition "A.NetName == 'WIN*'")
  (constraint length (min 10mm) (max 12mm)))
(rule "together"
  (condition "A.NetName == 'SKEW*'")
  (constraint skew (max 3mm)))
(rule "a pair's own"
  (condition "A.NetName == 'SKEW_X*'")
  (constraint skew (max 1mm) (within_diff_pairs)))
(rule "not yet"
  (condition "A.NetName == 'HALF*'")
  (constraint skew (max 1mm)))
'''
#: {net: the length of its track}; None: its two pads and no track
NETS = {'WIN_A': 8.0, 'WIN_B': 11.0, 'WIN_C': 14.5,
        'SKEW_A': 20.0, 'SKEW_B': 18.0, 'SKEW_C': 15.5, 'SKEW_X_P': 8.0, 'SKEW_X_N': 8.4,
        'HALF_A': 9.0, 'HALF_B': None, 'FREE': 5.0}
FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


def board(path, dru=DRU):
    b = RoutingBoard(w=40, h=34)
    for k, (net, mm) in enumerate(NETS.items()):
        y = 2.0 + 2.5 * k
        for side, x in (('L', 3.0), ('R', 3.0 + (mm or 9.0))):
            b.pad(f'{side}{k}', x, y, net)
        if mm:
            b.seg(3.0, y, 3.0 + mm, y, net, w=0.2)
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    if dru:
        with open(path[:-len('.kicad_pcb')] + '.kicad_dru', 'w', encoding='utf-8') as fh:
            fh.write(dru)
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def main():
    from check_drc import _length_rule_pass, _pair_rule_pass, length_groups
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, 'b.kicad_pcb')
        pcb = board(path)
        got = {g['rule']: g for g in length_groups(pcb, path)}
        check('three groups, one a rule', set(got) == {'window', 'together', 'not yet'}, sorted(got))
        near = lambda a, b: set(a) == set(b) and all(abs(a[k] - b[k]) < 1e-6 for k in a)          # noqa: E731
        w = got['window']
        check('a length rule: its own window, one net short and one past it',
              w['kind'] == 'length' and w['window'] == (10.0, 12.0) and near(w['lacks'], {'WIN_A': 2.0})
              and near(w['over'], {'WIN_C': 2.5}) and near(w['lengths'], {n: v for n, v in NETS.items() if n.startswith('WIN')}),
              str(w))
        s = got['together']
        check('a skew rule: from the longest less its max up to the longest',
              s['kind'] == 'skew' and s['window'] == (17.0, 20.0) and near(s['lacks'], {'SKEW_C': 1.5}) and not s['over'], str(s))
        check('...without the pair a later rule matches within itself', set(s['lengths']) == {'SKEW_A', 'SKEW_B', 'SKEW_C'}, str(s['lengths']))
        h = got['not yet']
        check('a skew group with a net no track joins: no window, and nobody lacks anything',
              h['window'] is None and h['unmeasured'] == ['HALF_B'] and not h['lacks'] and not h['over']
              and near(h['lengths'], {'HALF_A': 9.0}), str(h))
        rows = []
        for grade in (_length_rule_pass, _pair_rule_pass):
            grade(path, pcb, None, rows, True)
        flagged = {(r['rule'], r['net1']): r.get('excess_mm', round(r.get('skew_mm', 0) - (r.get('max_mm') or 0), 4)) for r in rows}
        said = {(g['rule'], n): v for g in got.values() for n, v in {**g['lacks'], **g['over']}.items()}
        check("the nets check_drc flags, by as much", len(flagged) == 3 and near(flagged, said), f'{flagged} {said}')
        ids = {n.name: i for i, n in pcb.nets.items()}
        part = length_groups(pcb, path, {ids['SKEW_B'], ids['FREE']})
        check('a scope with one net of a group: that group whole, no other',
              [g['rule'] for g in part] == ['together'] and len(part[0]['lengths']) == 3, str(part))
        bare = os.path.join(tmp, 'c.kicad_pcb')
        check('no rules file: no groups', length_groups(board(bare, dru=None), bare) == [])
    print(f'{len(FAILS)} failure(s)' if FAILS else 'ok')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
