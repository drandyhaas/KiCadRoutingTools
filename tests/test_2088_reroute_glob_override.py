#!/usr/bin/env python3
"""#2088: autoroute's single-net globs lift a protected net like its exact name.

autoroute names every net through `_glob` ('D_P' -> 'D_[P/]') so each pattern
selects that one net and no other. Its reroute_pairs step passes those names to
route.py with `--force-reroute`, but `protected_nets.exact_names` kept only
patterns with no glob character, so the override never fired: a diff pair
route_diff had recorded as protected was left in place, while the same pair
named 'D_P D_N' was stripped.

Checks:
  1. `exact_names` reads every `_glob` spelling back to its one name, and
     still refuses real globs ('D_*', 'D_[PN]', '[!X]Y').
  2. `filter_rippable_names` lifts a protected net named by its `_glob`.
  3. A net the board spells 'D[3]' is lifted by that name, and 'D3' is not
     (#1641, #2284).
  4. The issue's chain: route_diff records D_P/D_N as protected, then
     `route.py --nets 'D_[P/]' 'D_[N/]' --force-reroute` strips their copper,
     as `--nets D_P D_N` does.

    python3 tests/test_2088_reroute_glob_override.py
"""
import os
import re
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

from autoroute import _glob                                    # noqa: E402
from protected_nets import (exact_names, filter_rippable_names,  # noqa: E402
                            clear_skipped, stash_rip_overrides,
                            PROTECTED_SKIPPED)
from synth import RoutingBoard                                  # noqa: E402

NAMES = ['D_P', 'GND', '-BATT', '!RESET', 'X]', 'A*B', 'D[3]', 'Q',
         '/Analog/GND', '/A[*]', '+3V3', 'a b']


def test_exact_names_reads_glob_spelling():
    for n in NAMES:
        g = _glob(n)
        assert exact_names([g]) == {n}, (n, g, exact_names([g]))
        if not set('*?[') & set(n):
            assert exact_names([n]) == {n}, n
    for glob in ('D_*', 'D_?', 'D_[PN]', '[!X]Y', 'D_[P-Z]', '[DE]_P'):
        assert exact_names([glob]) == set(), (glob, exact_names([glob]))
    # A literal name keeps its old reading, even one ending in '/'.
    assert exact_names(['FOO/', 'A[']) == {'FOO/', 'A['}
    print("  PASS: exact_names reads autoroute's _glob names; real globs stay globs")


def test_filter_lifts_glob_named_pair():
    prot = {'D_P': 'diff-pair', 'D_N': 'diff-pair', 'L': 'locked'}
    clear_skipped()
    kept = filter_rippable_names(['D_P', 'D_N', 'L'], prot,
                                 override_patterns=[_glob('D_P'), _glob('D_N'),
                                                    _glob('L')],
                                 context='--force-reroute')
    assert kept == ['D_P', 'D_N'], kept
    assert PROTECTED_SKIPPED.get('--force-reroute') == {'L': 'locked'}, \
        PROTECTED_SKIPPED
    clear_skipped()
    kept = filter_rippable_names(['D_P', 'D_N'], prot,
                                 override_patterns=['D_[PN]'],
                                 context='--force-reroute')
    assert kept == [], kept
    clear_skipped()
    print("  PASS: a _glob-named protected net is lifted; a real glob is not")


def test_bracket_name_lifts_itself():
    """A bus member named as the board spells it, 'D[3]', is that net (#1641),
    not 'D3'."""
    both = ['D3', 'D[3]']
    prot = {n: 'user' for n in both}
    assert exact_names(['D[3]'], both) == {'D[3]'}
    assert exact_names([_glob('D[3]')], both) == {'D[3]'}
    assert exact_names(['D[3]'], ['D3']) == {'D3'}
    assert exact_names(['D_[PN]'], ['D_P', 'D_N']) == set()
    clear_skipped()
    for n in both:
        assert filter_rippable_names(both, prot, override_patterns=[n],
                                     context='--force-reroute') == [n], n
    # the board has 'D[3]' though this call is not asked about it
    assert filter_rippable_names(['D3'], {'D3': 'user'},
                                 override_patterns=['D[3]'],
                                 context='--force-reroute',
                                 known_names=both) == []
    clear_skipped()
    pcb = SimpleNamespace(nets={i: SimpleNamespace(name=n)
                                for i, n in enumerate(both, 1)})
    assert stash_rip_overrides(pcb, ['D[3]']) == {'D[3]'}
    print("  PASS: a net named 'D[3]' is lifted by its own name, and 'D3' is not")


def _uuids(path):
    with open(path, encoding='utf-8') as f:
        return set(re.findall(r'\(segment\b.*?\(uuid "?([^")]+)', f.read(), re.S))


def test_issue_chain():
    with tempfile.TemporaryDirectory(prefix='t2088_') as td:
        _issue_chain(td)


def _issue_chain(td):
    b = RoutingBoard(w=30, h=20)
    b.pad('J1', 4, 9.65, 'D_P', sx=0.6, sy=0.3)
    b.pad('J2', 4, 10.35, 'D_N', sx=0.6, sy=0.3)
    b.pad('J3', 26, 9.65, 'D_P', sx=0.6, sy=0.3)
    b.pad('J4', 26, 10.35, 'D_N', sx=0.6, sy=0.3)
    src = os.path.join(td, 'pair.kicad_pcb')
    with open(src, 'w', encoding='utf-8') as f:
        f.write(b.text())
    routed = os.path.join(td, 'pair_routed.kicad_pcb')
    r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route_diff.py'),
                        src, routed, 'D_[PN]'],
                       capture_output=True, text=True, cwd=td)
    assert r.returncode == 0 and os.path.isfile(routed), r.stdout[-2000:] + r.stderr[-2000:]
    before = _uuids(routed)
    assert before, 'route_diff laid no segment'
    for i, nets in enumerate((['D_[P/]', 'D_[N/]'], ['D_P', 'D_N'])):
        out = os.path.join(td, 'out%d.kicad_pcb' % i)
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route.py'),
                            routed, out, '--nets', *nets, '--force-reroute'],
                           capture_output=True, text=True, cwd=td)
        log = r.stdout + r.stderr
        assert r.returncode == 0 and os.path.isfile(out), log[-3000:]
        assert 'PROTECTED' not in log, (nets, log[-3000:])
        assert 'stripped %d segment' % len(before) in log, (nets, log[-3000:])
        kept = before & _uuids(out)
        assert not kept, (nets, sorted(kept))
    print("  PASS: --force-reroute strips the protected pair named by its _glob")


if __name__ == '__main__':
    test_exact_names_reads_glob_spelling()
    test_filter_lifts_glob_named_pair()
    test_bracket_name_lifts_itself()
    test_issue_chain()
    print("ALL PASS")
