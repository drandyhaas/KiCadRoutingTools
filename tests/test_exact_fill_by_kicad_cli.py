#!/usr/bin/env python3
"""What our own fill does not read is filled by KiCad's check (kicad_exact_fill.filled, pour_fill.unread).

A board is filled by our own fill. One that holds something this does not read, a hatched pour or a rule for spokes, is filled by
`kicad-cli pcb drc --refill-zones --save-board` (KiCad 10 and later) where there is one, and the run says so.

  1. each kind of thing that is not read is found in a board's text or its rules, and named; what is drawn is none
     (test_pour_fill_drawn.py), nor are an outline's round corners;
  2. on a scripted KiCad: a board without such a thing is not shown to it; one with a rule for spokes is, as a copy without the
     stored fills, with the board's rules and only the check for open links on; the fills alone are taken from what it saves, and the
     answer is kept; where it fails, or there is none, our own fill is taken, and that is said;
  3. with kicad-cli: the pour keeps off a text

    python3 tests/test_exact_fill_by_kicad_cli.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools'), TESTS_DIR]

import kicad_exact_fill as kef                                   # noqa: E402
import kicad_oracle                                              # noqa: E402
from pour_fill import unread                                     # noqa: E402
from test_plane_tap_transaction import FULL, write_board         # noqa: E402

FAILS = []
G = ('G', 'B.Cu')
STORED = ('\t\t(filled_polygon (layer "B.Cu") (pts ' + ' '.join(f'(xy {x} {y})' for x, y in FULL) + '))\n')
RULE = '(version 1)\n(rule "r" (constraint thermal_spoke_width (opt 0.5mm)))\n'
TEXT = '\t(gr_text "AB" (at 8 15) (layer "B.Cu") (uuid "00000000-0000-0000-0000-00000000000a") (effects (font (size 1.5 1.5) (thickness 0.3))))\n'


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def board(tmp, name='b', more='', rule=''):
    """a pour of G on the back with a fill stored over a via of S that was drilled later; MORE: what is on the board besides; RULE: its rules"""
    path = os.path.join(tmp, name + '.kicad_pcb')
    write_board(path, [('J1', 3, 3, 'G', 'th', 1.6, 1.6), ('J2', 16, 16, 'G', 'th', 1.6, 1.6), ('V', 10, 6, 'S', 'F.Cu', .5, .5)],
                [('G', 'B.Cu', FULL)], [])
    with open(path) as f:
        head, tail = f.read().split('\t\t(polygon ', 1)
    line, rest = tail.split('\n', 1)
    via = '\t(via (at 10 10) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 2) (uuid "00000000-0000-0000-0000-000000000001"))\n'
    with open(path, 'w') as f:
        f.write(head + '\t\t(polygon ' + line + '\n' + STORED + rest.rstrip()[:-1] + via + more + ')\n')
    with open(os.path.join(tmp, name + '.kicad_pro'), 'w') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.17}, 'rule_severities': {'clearance': 'error'}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.22}]}}, f)
    if rule:
        with open(os.path.join(tmp, name + '.kicad_dru'), 'w') as f:
            f.write(rule)
    return path


def quiet(call, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()) as said:
        got = call(*a, **k)
    return got, said.getvalue()


def kinds():
    zone = '(zone (net 1) (net_name "G") (layer "F.Cu") (uuid "u") (connect_pads (clearance 0.2)) (min_thickness 0.1) (fill yes %s(thermal_gap 0.3)) (polygon (pts (xy 0 0) (xy 9 0) (xy 9 9))))'
    text = '(gr_text "a (layer) b" (at 1 2 90) %s(layer "%s") (uuid "t") %s(effects (font (size 1 1))))'
    for what, its, rules, want in (
            ('a plain pour', zone % '', '', []), ('a hatched one', zone % '(mode hatch) ', '', ['a hatched pour']),
            ('one with round corners', zone % '(smoothing fillet) (radius 1) ', '', []),
            ('a text on the copper', text % ('', 'F.Cu', ''), '', []), ('a text on the edge', text % ('', 'Edge.Cuts', ''), '', []),
            ('a hidden text', text % ('', 'F.Cu', '(hide yes) '), '', []), ('a text on the silkscreen', text % ('', 'F.SilkS', ''), '', []),
            ("a part's name on the copper", '(footprint "x" (layer "F.Cu") (property "Reference" "U1" (at 0 0 0) (unlocked yes) (layer "B.Cu") (uuid "p") (effects (font (size 1 1)))) (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu")))', '', []),
            ('a dimension on Margin', '(dimension (type aligned) (layer "Margin") (uuid "d") (pts (xy 0 0) (xy 1 0)))', '', []),
            ('a curve on the copper', '(gr_curve (pts (xy 0 0) (xy 1 1) (xy 2 1) (xy 3 0)) (stroke (width 0.1) (type solid)) (layer "F.Cu") (uuid "c"))', '', []),
            ('a curve of the edge', '(gr_curve (pts (xy 0 0) (xy 1 1) (xy 2 1) (xy 3 0)) (stroke (width 0.1) (type solid)) (layer "Edge.Cuts") (uuid "c"))', '', []),
            ('a rule for spokes', zone % '', '(version 1)\n(rule "r" (constraint thermal_spoke_width (opt 0.5mm)))', ['a rule for spokes']),
            ('a clearance rule', zone % '', '(version 1)\n(rule "r" (constraint clearance (min 0.5mm)))', [])):
        got = unread(f'(kicad_pcb (version 20241229)\n\t{its}\n)\n', rules)
        check(f'1. {what}: {", ".join(want) or "nothing"}', got == want, got)


def scripted(tmp):
    asked, ok = [], [True]
    poured = STORED.replace('(xy 0.5 0.5)', '(xy 1.5 1.5)')

    def child(argv, **_k):
        staged = argv[-1]
        with open(staged, encoding='utf-8') as f:
            text = f.read()
        with open(os.path.splitext(staged)[0] + '.kicad_pro', encoding='utf-8') as f:
            asked.append((argv, text, json.load(f)))
        if ok[0]:                       # (saved in a file format of its own, the pour's uuid another)
            with open(staged, 'w', encoding='utf-8') as f:
                f.write(text.replace('\t\t(polygon ', poured + '\t\t(polygon ').replace('(version ', '(version 9999').replace('(generator', '(generator_of_another'))
        return subprocess.CompletedProcess(argv, 0 if ok[0] else 3, '', '' if ok[0] else 'Failed to load board')
    was = kicad_oracle.find_kicad_cli, kef.run_child
    try:
        kef.run_child, kicad_oracle.find_kicad_cli = child, lambda warn=True: 'KICAD-CLI'
        (isl, st), said = quiet(kef.refill_islands_ex, board(tmp))
        check('2. a board with nothing of the kind: KiCad is not asked, and the pour keeps off the via', st.ok and len(isl[G]) == 1 and not asked and not said
              and not kef.point_in_poly(10.1, 10.1, isl[G][0]), (st, asked, said))
        path = board(tmp, 't', rule=RULE)
        (isl, st), said = quiet(kef.refill_islands_ex, path)
        argv, text, proj = asked[0] if asked else ([], '', {})
        check('   with a rule for spokes: kicad-cli refills and saves a copy of the board, and that is said',
              st.ok and argv[:3] == ['KICAD-CLI', 'pcb', 'drc'] and {'--refill-zones', '--save-board'} <= set(argv) and argv[-1] != path and 'a rule for spokes' in said and "KiCad's check" in said, (st, argv, said))
        with open(path) as f:
            given = f.read()
        check('   the copy has the board without its stored fill', text == given.replace(STORED.strip('\t\n'), '') != given, text[-900:])
        ds = proj.get('board', {}).get('design_settings', {})
        check('   its rules and classes, and only the check for open links on',
              ds.get('rules') == {'min_clearance': 0.17} and proj['net_settings']['classes'][0]['clearance'] == 0.22
              and ds['rule_severities']['clearance'] == 'ignore' and ds['rule_severities']['unconnected_items'] == 'error', ds)
        check('   the pieces are those of the saved copy', isl == {G: [[(1.5, 1.5), *FULL[1:]]]}, isl)
        (again, st), said = quiet(kef.refill_islands_ex, path)
        check('   asked again: the same without a run', again == isl and st.ok and len(asked) == 1 and not said, (st, len(asked), said))
        out = os.path.join(tmp, 'out.kicad_pcb')
        st, _said = quiet(kef.write_filled_board, path, out)
        with open(out) as f:
            text = f.read()
        same = lambda t: ''.join(kef._without_fills(t).split())                                                                            # noqa: E731
        check('   written to a file: the fill is its own, all else the board as it was', st.ok and kef.parse_filled_islands(text) == isl and same(text) == same(given), (st, text[-700:]))
        for what, cli, fine in (('a kicad-cli that cannot', 'KICAD-CLI', False), ('no kicad-cli', None, True)):
            kef._SAID.clear()
            kicad_oracle.find_kicad_cli, ok[0] = (lambda warn=True, cli=cli: cli), fine
            with open(path, 'a') as f:
                f.write('\n')
            (isl, st), said = quiet(kef.refill_islands_ex, path)
            check(f'   {what}: our own fill, and it is said', st.ok and len(isl[G]) == 1 and not kef.point_in_poly(10.1, 10.1, isl[G][0]) and 'counts for nothing' in said, (st, said))
    finally:
        kicad_oracle.find_kicad_cli, kef.run_child = was


def with_kicad(tmp):
    cli = kicad_oracle.find_kicad_cli(warn=False)
    version = kicad_oracle.kicad_cli_version(cli) if cli else None
    if not version or int(version.split('.')[0]) < 10:
        print(f'3. not run: no kicad-cli of KiCad 10 or later here ({version})')
        return
    (isl, st), _said = quiet(kef.refill_islands_ex, board(tmp, 'k', TEXT, RULE))
    check(f'3. kicad-cli {version}: the pour keeps off the text and off the via', st.ok and len(isl.get(G, ())) == 1
          and not any(kef.point_in_poly(x, y, isl[G][0]) for x, y in ((8, 15), (10.1, 10.1))) and kef.point_in_poly(8, 12, isl[G][0]), (st, isl))


def main():
    with tempfile.TemporaryDirectory() as tmp:
        kinds()
        scripted(tmp)
        with_kicad(tmp)
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
