#!/usr/bin/env python3
"""A pour of ours stands as far off as KiCad's check asks, in two cases where KiCad's own fill does not.

  python3 tests/test_a_pour_stands_as_far_off_as_the_check_asks.py

At a few clearances the fill cuts a pour back from another by some nanometres less than asked, at the corners, and the check, which
compares two pours to the nanometre, names it (kicad_writer.clearance_the_fill_holds): nine findings on four boards whose pours kept
0.107 mm, the reach of a mask opening. And the fill takes two pads on one spot for one, the first (pour_last.alike_on_one_spot): a
jumper drawn so, its first pad with a small clearance of its own, had the pour 0.05 mm from it, three findings on two boards.

1. the clearances: one just under a change in the number of a corner's sides is raised to the next that holds, every other stays;
2. the file's pours are written with it, and the plugin sets it on its own;
3. KiCad finds nothing between two pours written so, at each of the raised ones (where kicad-cli is installed);
4. of the pads on one spot that ask for different clearances the pour is cut out round one, by the most asked; not round two that
   ask for the same, nor round the pour's own net's;
5. KiCad finds nothing beside them on a board whose last pour was laid so, and the one on it where there is no cut-out.
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import parse_kicad_pcb  # noqa: E402
from kicad_writer import clearance_the_fill_holds, generate_zone_sexpr  # noqa: E402
import pour_last  # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + what + (f'   [{detail}]' if detail and not ok else ''))
    if not ok:
        FAILS.append(what)


def pad(net, uid, own=None, at='0 0', name='B'):
    return (f'(pad "1" smd rect (at {at}) (size 1.2 1.6) (layers "F.Cu" "F.Mask") (net {net} "{name}") ' + (f'(clearance {own}) ' if own else '')
            + f'(uuid "0000000{uid}-0000-4000-8000-000000000000"))')


def jumper(work, name, *pads):
    """a board with a part of these pads in its middle, and one pad of A for the pour to stand on"""
    board = os.path.join(work, name + '.kicad_pcb')
    parts = [('J1', '20 15', pads), ('R1', '5 5', [pad(1, 7, name='A')])]
    with open(board, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6)) (paper "A4") (layers (0 "F.Cu" signal) (2 "B.Cu" signal) '
                '(5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user)) (setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "A") (net 2 "B")\n'
                + '\n'.join(f'(footprint "x:{ref}" (layer "F.Cu") (uuid "000000{i}a-0000-4000-8000-000000000000") (at {at}) (property "Reference" "{ref}" '
                            f'(at 0 0 0) (layer "F.SilkS") (uuid "000000{i}b-0000-4000-8000-000000000000")) {" ".join(its)})' for i, (ref, at, its) in enumerate(parts))
                + '\n(gr_rect (start 0 0) (end 40 30) (stroke (width 0.1) (type solid)) (fill no) (layer "Edge.Cuts") (uuid "0000000e-0000-4000-8000-000000000000")))')
    with open(board[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.0}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.05}]}}, f)
    return board


def main():
    # 1
    raised = {v: clearance_the_fill_holds(v) for v in (0.067, 0.086, 0.1069, 0.107)}
    check('1. raised to the next that holds', raised == {0.067: 0.0686, 0.086: 0.0868, 0.1069: 0.1071, 0.107: 0.1071}, raised)
    usual = (0, 0.05, 0.0508, 0.0762, 0.08, 0.0889, 0.09, 0.1, 0.1016, 0.12, 0.127, 0.15, 0.1524, 0.2, 0.25, 0.254, 0.3, 0.5, 1.0)
    check('1. ...every usual one stays', [clearance_the_fill_holds(v) for v in usual] == list(usual))

    # 2
    square = lambda a, b: [(a, a), (b, a), (b, b), (a, b)]                                                 # noqa: E731
    text = generate_zone_sexpr(1, 'A', 'F.Cu', square(10, 20), clearance=0.107, priority=1)
    check('2. a pour in the file', '(clearance 0.1071)' in text, re.findall(r'\(clearance [^)]*\)', text))
    with open(os.path.join(ROOT, 'kicad_routing_plugin', 'planes_gui.py'), encoding='utf-8') as f:
        sets = re.findall(r'\.SetLocalClearance\((.*)\)', f.read())
    check('2. ...and one the plugin sets', len(sets) == 1 and 'clearance_the_fill_holds(' in sets[0], sets)

    # 3
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        print('SKIP 3. no kicad-cli here')
    else:
        with tempfile.TemporaryDirectory(prefix='krt_pours_') as work:
            def named(asked, write=clearance_the_fill_holds):
                board, doc = os.path.join(work, 'b.kicad_pcb'), os.path.join(work, 'k.json')
                pours = [generate_zone_sexpr(n, name, 'F.Cu', square(*at), clearance=asked, priority=2 - n) for n, name, at in (
                    (1, 'A', (10, 20)), (2, 'B', (2, 28)))]
                if write is None:
                    pours = [re.sub(r'\(clearance [^)]*\)', f'(clearance {asked})', p) for p in pours]
                with open(board, 'w', encoding='utf-8') as f:
                    f.write('(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6)) (paper "A4") (layers (0 "F.Cu" signal) '
                            '(2 "B.Cu" signal) (25 "Edge.Cuts" user)) (setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "A") (net 2 "B")\n'
                            + '\n'.join(pours) + '\n(gr_rect (start 0 0) (end 30 30) (stroke (width 0.1) (type solid)) (fill no) '
                            '(layer "Edge.Cuts") (uuid "00000009-0000-4000-8000-000000000000")))')
                with open(board[:-3] + 'pro', 'w', encoding='utf-8') as f:
                    json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.0}}},
                               'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.05}]}}, f)
                if os.path.exists(doc):
                    os.remove(doc)
                subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--severity-error', '--format', 'json', '-o', doc, board], capture_output=True)
                with open(doc, encoding='utf-8') as f:
                    return [v['description'] for v in json.load(f)['violations'] if v['type'] == 'clearance']
            print('     as asked, 0.107:', named(0.107, None) or 'nothing found (a KiCad that holds it)')
            got = {v: named(v) for v in raised}
            check('3. KiCad finds nothing between two pours written so', not any(got.values()), got)

    # 4
    with tempfile.TemporaryDirectory(prefix='krt_twins_') as work:
        def cut(name, *pads, net=1):
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(jumper(work, name, *pads))
            return [(p.local_clearance, need) for p, need in pour_last.mask_needs(pcb, 'F.Cu', net, 0.2)[1]]
        got = [cut('small', pad(2, 1, 0.05), pad(2, 2)), cut('other', pad(2, 1), pad(2, 2, 0.05)), cut('large', pad(2, 1, 0.4), pad(2, 2))]
        check('4. a cut-out by the most that is asked, whichever comes first', got == [[(0.0, 0.2)], [(0.0, 0.2)], [(0.4, 0.4)]], got)
        got = [cut('same', pad(2, 1, 0.05), pad(2, 2, 0.05)), cut('aside', pad(2, 1, 0.05), pad(2, 2, at='0.1 0')), cut('own', pad(2, 1, 0.05), pad(2, 2), net=2)]
        check('4. ...none round two that ask the same, two side by side, the pour\'s own', got == [[], [], []], got)

        # 5
        if not cli:
            print('SKIP 5. no kicad-cli here')
        else:
            def laid(name):
                board, out, doc = jumper(work, name, pad(2, 1, 0.05), pad(2, 2)), os.path.join(work, name + '_out.kicad_pcb'), os.path.join(work, name + '.json')
                argv, sys.argv = sys.argv, ['pour_last.py', board, out, '--net', 'A']
                try:
                    with contextlib.redirect_stdout(io.StringIO()):
                        pour_last.main()
                finally:
                    sys.argv = argv
                subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--severity-error', '--format', 'json', '-o', doc, out], capture_output=True)
                with open(doc, encoding='utf-8') as f:
                    return [v['description'] for v in json.load(f)['violations'] if v['type'] == 'clearance']
            ours = laid('cut')
            real, pour_last.alike_on_one_spot = pour_last.alike_on_one_spot, lambda *a: []
            try:
                print('     without the cut-out:', laid('uncut') or 'nothing found (a KiCad that holds it)')
            finally:
                pour_last.alike_on_one_spot = real
            check('5. KiCad finds nothing beside the jumper', ours == [], ours)
    print('\n' + ('ALL PASS' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
