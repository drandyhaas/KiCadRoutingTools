#!/usr/bin/env python3
"""#2102: a ``netclass_patterns`` entry is matched as KiCad matches it.

KiCad reads every pattern two ways and either one puts the net in the
class: an anchored regular expression ('^' prepended unless the pattern
starts with one, '$' appended unless it ends with one, matched at the START
of the name) and an anchored wildcard whose only metacharacters are '*' and
'?'. The three membership readers (DesignRules._load_project_file,
list_nets.net_class_memberships, list_nets.resolve_net_class) used
fnmatch.fnmatchcase, so a regular-expression pattern ('/LED_.') put no net in
its class -- the router and check_drc then treated KiCad's class members as
Default -- and fnmatch's '[...]' set put nets in a class KiCad keeps them out
of ('DP[12]_?').

The expected members below were MEASURED with pcbnew 10.0.6
(``NETINFO_ITEM.GetNetClassName()``), one pattern per project, on two
in-repo boards; tests/gui_parity/test_2102_netclass_pattern_pcbnew_parity.py
re-measures them against the installed KiCad.

Checks:
  1. every row, through net_class_memberships and resolve_net_class (the
     list_nets readers);
  2. every row through design_rules.netclass_pattern_matches, the one matcher;
     a pattern whose regular-expression reading this tool cannot evaluate
     (a flag group past the start, an escape Python's re lacks) is NAMED,
     and still matched by its wildcard reading; every other row has no note;
  3. DesignRules.from_project on a board with a written project: the
     regular-expression pattern puts its nets in the class, and the
     unevaluable one lands in DesignRules.notes.

    python3 tests/test_2102_netclass_pattern_regex.py
"""
import json
import os
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

import list_nets                                               # noqa: E402
from run_utils import evidence                                 # noqa: E402

# The nets of the two boards the rows were measured on (the second board's
# rows were measured over all its nets; these are the ones they touch).
BOARDS = {
    'qfn': os.path.join(ROOT, 'kicad_files', 'qfn_diffpair_escape.kicad_pcb'),
    'hier': os.path.join(ROOT, 'kicad_files', 'haasoscope_pro_max_test.kicad_pcb'),
}
NAMES = {
    'qfn': ['DP1_N', 'DP1_P', 'DP2_N', 'DP2_P', 'FOREIGN'],
    'hier': ['/fpga_adc/lvds_rx1_1_N', '/fpga_adc/lvds_rx1_1_P',
             '/fpga_adc/lvds_rx1_11_N', '/fpga_adc/lvds_rx2_1_N',
             'Net-(U1A-DQ0_A)', 'Net-(U1A-DQ1_A)', 'Net-(U1A-DQ0_B)',
             'unconnected-(R2-Pad2)'],
}

# (board, pattern, KiCad's members, ours when we cannot match KiCad or None).
# A row with a value in the last column is a pattern whose regular-expression
# reading this tool cannot evaluate: it must be named, and is matched by its
# wildcard reading only.
ROWS = [
    ('qfn', 'DP2_(P|N)', {'DP2_N', 'DP2_P'}, None),
    ('qfn', r'DP\d_N', {'DP1_N', 'DP2_N'}, None),
    ('qfn', 'DP2|FOREIGN', {'DP2_N', 'DP2_P', 'FOREIGN'}, None),  # ^DP2|FOREIGN$
    ('qfn', 'FOREIGN|DP1', {'FOREIGN'}, None),
    ('qfn', 'DP|OREIGN', {'DP1_N', 'DP1_P', 'DP2_N', 'DP2_P'}, None),
    ('qfn', 'X|_N', set(), None),                  # matched at the start only
    ('qfn', '(DP2|FOREIGN)', {'FOREIGN'}, None),
    ('qfn', 'DP2_N|', {'DP2_N'}, None),
    ('qfn', '*_N', {'DP1_N', 'DP2_N'}, None),
    ('qfn', 'D*N', {'DP1_N', 'DP2_N'}, None),
    ('qfn', 'DP?_N', {'DP1_N', 'DP2_N'}, None),
    ('qfn', 'DP2_.', {'DP2_N', 'DP2_P'}, None),
    ('qfn', 'DP.', set(), None),
    ('qfn', 'DP[12]_N', {'DP1_N', 'DP2_N'}, None),
    ('qfn', 'DP[12]_?', set(), None),              # fnmatch: all four
    ('qfn', 'DP2_[NP', set(), None),
    ('qfn', 'DP2_[^N]', {'DP2_P'}, None),
    ('qfn', r'DP2_\w', {'DP2_N', 'DP2_P'}, None),
    ('qfn', r'DP2_[\w]', {'DP2_N', 'DP2_P'}, None),
    ('qfn', r'DP\D_N', set(), None),
    ('qfn', 'DP2_[[:alpha:]]', {'DP2_N', 'DP2_P'}, None),
    ('qfn', '[[:upper:]]P2_N', {'DP2_N'}, None),
    ('qfn', 'DP2_[[:upper:][:digit:]]', {'DP2_N', 'DP2_P'}, None),
    ('qfn', '(?i)dp2_p', {'DP2_P'}, None),
    ('qfn', '(?i)(?i)dp2_n', {'DP2_N'}, None),
    ('qfn', '(?i)dp2_p|foreign', {'DP2_P', 'FOREIGN'}, None),
    ('qfn', '(?i:dp)2_P', {'DP2_P'}, None),
    ('qfn', '(?x)DP2_ N', {'DP2_N'}, None),
    ('qfn', '(?i)DP2_?', set(), None),
    ('qfn', '(?i)*_n', set(), None),
    ('qfn', 'dp2_p', set(), None),
    ('qfn', 'dp2_?', set(), None),
    ('qfn', '^DP2', set(), None),                  # '$' appended: ^DP2$
    ('qfn', 'DP2_N$', {'DP2_N'}, None),
    ('qfn', '^DP2_N$', {'DP2_N'}, None),
    ('qfn', r'\ADP2_N', {'DP2_N'}, None),
    ('qfn', r'DP2_N\Z', {'DP2_N'}, None),
    ('qfn', 'DP(?=2)2_N', {'DP2_N'}, None),
    ('qfn', 'DP2_(', set(), None),
    ('qfn', 'DP2_N{', set(), None),
    ('qfn', '***=DP2_N', set(), None),
    # flag groups past the start and KiCad-only escapes: named, wildcard only
    ('qfn', 'DP(?i)2_p', {'DP2_P'}, set()),
    ('qfn', 'DP2_(?i)p', {'DP2_P'}, set()),
    ('qfn', 'dp(?i)2_p', set(), set()),
    ('qfn', 'dp2_n(?i)', set(), set()),
    ('qfn', '(?I)dp2_n', set(), set()),
    ('qfn', '(?c)DP2_N', set(), set()),
    ('qfn', r'\mDP2_N', {'DP2_N'}, set()),
    ('hier', '/*1_1_N', {'/fpga_adc/lvds_rx1_1_N'}, None),  # '*' crosses '/'
    ('hier', '/fpga_adc/lvds_rx1_1_*',
     {'/fpga_adc/lvds_rx1_1_N', '/fpga_adc/lvds_rx1_1_P'}, None),
    ('hier', 'Net-(U1A-DQ0_A', set(), None),
    ('hier', 'Net-(U1A-DQ0_A)', {'Net-(U1A-DQ0_A)'}, None),
    ('hier', r'Net-\(U1A-DQ0_A\)', {'Net-(U1A-DQ0_A)'}, None),
    ('hier', 'Net-(U1A-DQ?_A)', {'Net-(U1A-DQ0_A)', 'Net-(U1A-DQ1_A)'}, None),
    ('hier', 'unconnected-(R2-Pad2', set(), None),
]


def check_rows():
    bad = []
    for board, pat, kicad, ours in ROWS:
        want = kicad if ours is None else ours
        nets = dict(enumerate(NAMES[board], start=1))
        dr = {'assignments': {}, 'patterns': [(pat, 'HS')]}
        got = {nets[i] for i in list_nets.net_class_memberships(
            None, nets, design_rules=dr)}
        got_r = {n for n in nets.values()
                 if list_nets.resolve_net_class(n, dr) == 'HS'}
        if got != want or got_r != want:
            bad.append(f'{pat!r}: memberships {sorted(got)}, resolve_net_class '
                       f'{sorted(got_r)}, want {sorted(want)} (KiCad {sorted(kicad)})')
    print(f'1. {len(ROWS)} measured patterns through the list_nets readers: '
          f'{len(bad)} wrong')
    for b in bad:
        print('     ', b)
    return not bad


def check_matcher():
    try:
        from design_rules import netclass_pattern_matches, netclass_pattern_problem
    except ImportError as e:
        print(f'2. the shared matcher is missing ({e})')
        return False
    bad = []
    for board, pat, kicad, ours in ROWS:
        want = kicad if ours is None else ours
        got = {n for n in NAMES[board] if netclass_pattern_matches(pat, n)}
        note = netclass_pattern_problem(pat)
        if got != want:
            bad.append(f'{pat!r}: netclass_pattern_matches {sorted(got)}, '
                       f'want {sorted(want)}')
        if (note is None) != (ours is None):
            bad.append(f'{pat!r}: note {note!r}, want '
                       f'{"none" if ours is None else "a note"}')
    print(f'2. design_rules.netclass_pattern_matches / _problem: {len(bad)} wrong')
    for b in bad:
        print('     ', b)
    return not bad


def check_design_rules(tmp):
    from kicad_parser import parse_kicad_pcb
    from design_rules import DesignRules
    src = evidence(BOARDS['qfn'])
    ok = True
    for pat, want, noted in (('DP2_.', {'DP2_N', 'DP2_P'}, False),
                             ('DP[12]_?', set(), False),
                             ('DP2_(?i)p', set(), True)):
        d = tempfile.mkdtemp(dir=tmp)
        b = os.path.join(d, 'b.kicad_pcb')
        shutil.copy(src, b)
        cls = lambda n, c: {'name': n, 'clearance': c, 'track_width': 0.2,
                            'via_diameter': 0.6, 'via_drill': 0.3}
        with open(os.path.join(d, 'b.kicad_pro'), 'w') as f:
            json.dump({'board': {'design_settings': {'rules': {}}},
                       'meta': {'filename': 'b.kicad_pro', 'version': 3},
                       'net_settings': {'meta': {'version': 4},
                                        'classes': [cls('Default', 0.2), cls('HS', 0.3)],
                                        'netclass_patterns': [{'netclass': 'HS',
                                                               'pattern': pat}]}}, f)
        pcb = parse_kicad_pcb(b)
        rules = DesignRules.from_project(pcb, b)
        got = {n.name for nid, n in pcb.nets.items()
               if n.name and rules.effective_class(nid) == 'HS'}
        named = any(pat in note for note in rules.notes)
        good = got == want and named == noted
        ok &= good
        print(f'3. DesignRules {pat!r}: HS {sorted(got)} (want {sorted(want)}), '
              f'named in notes {named} (want {noted}) -> {"ok" if good else "WRONG"}')
    return ok


def main():
    tmp = tempfile.mkdtemp()
    try:
        ok = check_rows() & check_matcher() & check_design_rules(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
