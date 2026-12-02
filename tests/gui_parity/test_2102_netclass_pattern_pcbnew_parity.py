#!/usr/bin/env python3
"""#2102 gate: netclass pattern membership, this tool vs pcbnew.

For every pattern in tests/test_2102_netclass_pattern_regex.py's measured
table, writes a project holding that ONE pattern beside a copy of the board
it was measured on, loads it with pcbnew and asks each net for its class
(``NETINFO_ITEM.GetNetClassName()``), then compares the members with
``design_rules.netclass_pattern_matches`` over EVERY net on the board:

  * a pattern this tool evaluates must give exactly KiCad's members;
  * a pattern it names as unevaluable (``netclass_pattern_problem``) must
    give a subset of them -- its wildcard reading -- and still be named;
  * the table's own recorded members must still be what KiCad says, so a
    KiCad release that changes the rule fails here rather than leaving the
    unit test pinned to an old answer.

Needs pcbnew; re-execs into KiCad's python, exits 77 when there is none.

    python3 tests/gui_parity/test_2102_netclass_pattern_pcbnew_parity.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, os.path.join(REPO, 'tests'))


def _reexec_into_kicad():
    from kicad_exact_fill import kicad_python_candidates
    for cand in kicad_python_candidates():
        if cand == sys.executable or not os.path.exists(cand):
            continue
        if subprocess.run([cand, '-c', 'import pcbnew'],
                          capture_output=True).returncode == 0:
            argv = [cand, os.path.abspath(__file__)] + sys.argv[1:]
            if os.name == 'nt':
                # os.execv re-splits argv on spaces on Windows ("Program Files")
                sys.exit(subprocess.run(argv).returncode)
            os.execv(cand, argv)
    print("SKIP: needs KiCad's python (pcbnew); none found")
    sys.exit(77)


def kicad_members(pcbnew, src, pattern, tmp):
    d = tempfile.mkdtemp(dir=tmp)
    b = os.path.join(d, 'b.kicad_pcb')
    shutil.copy(src, b)
    cls = lambda n, c: {'name': n, 'clearance': c, 'track_width': 0.2,
                        'via_diameter': 0.6, 'via_drill': 0.3}
    with open(os.path.join(d, 'b.kicad_pro'), 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {}}},
                   'meta': {'filename': 'b.kicad_pro', 'version': 3},
                   'net_settings': {'meta': {'version': 4},
                                    'classes': [cls('Default', 0.2), cls('HS', 0.3)],
                                    'netclass_patterns': [{'netclass': 'HS',
                                                           'pattern': pattern}]}}, f)
    brd = pcbnew.LoadBoard(b)
    names, members = [], set()
    for name, net in brd.GetNetsByName().items():
        n = str(name)
        if not n:
            continue
        names.append(n)
        # a net in several classes reports them joined ('HS,Default')
        if 'HS' in str(net.GetNetClassName()).split(','):
            members.add(n)
    shutil.rmtree(d, ignore_errors=True)
    return names, members


def main():
    try:
        import pcbnew
    except ImportError:
        _reexec_into_kicad()
        return 2
    from design_rules import netclass_pattern_matches, netclass_pattern_problem
    from test_2102_netclass_pattern_regex import BOARDS, NAMES, ROWS
    print(f'pcbnew {pcbnew.GetBuildVersion()}')
    fails = []
    tmp = tempfile.mkdtemp()
    try:
        for board, pat, recorded, ours_recorded in ROWS:
            names, kicad = kicad_members(pcbnew, BOARDS[board], pat, tmp)
            ours = {n for n in names if netclass_pattern_matches(pat, n)}
            note = netclass_pattern_problem(pat)
            table = kicad & set(NAMES[board])
            why = []
            if note is None and ours != kicad:
                why.append(f'ours {sorted(ours - kicad)[:4]} not KiCad, KiCad '
                           f'{sorted(kicad - ours)[:4]} not ours')
            if note is not None and not ours <= kicad:
                why.append(f'wildcard reading {sorted(ours - kicad)[:4]} not KiCad')
            if (note is None) != (ours_recorded is None):
                why.append(f'note {note!r} disagrees with the table')
            if table != recorded:
                why.append(f'KiCad now gives {sorted(table)}, the table records '
                           f'{sorted(recorded)}')
            state = 'FAIL' if why else ('ok, named' if note else 'ok')
            print(f'  [{state}] {pat!r}: KiCad {len(kicad)} net(s), ours {len(ours)}'
                  + (f' -- {"; ".join(why)}' if why else ''))
            if why:
                fails.append(pat)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print(f'{len(ROWS) - len(fails)}/{len(ROWS)} patterns agree with pcbnew')
    print('PASS' if not fails else f'FAIL: {fails}')
    return 0 if not fails else 1


if __name__ == '__main__':
    sys.exit(main())
