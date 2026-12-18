"""Preserve return paths and declared coplanar gaps across a guarded retry."""
from pathlib import Path
import json
import tempfile
from unittest.mock import patch

from test_1799_ac_chain_graded import ROOT
from test_1582_coplanar_own_pad import build, NETS
from kicad_exact_fill import find_kicad_python
from kicad_parser import parse_kicad_pcb
from pair_retry import compare_planes


def compare(first, second, selected):
    a, b = [parse_kicad_pcb(str(p)) for p in (first, second)]
    return compare_planes(first, second, a, b, selected)


def test_reference():
    with tempfile.TemporaryDirectory() as d:
        src = Path(ROOT) / 'tests/fixtures/595/split.kicad_pcb'
        plain, trial = Path(d) / 'a.kicad_pcb', Path(d) / 'b.kicad_pcb'
        plain.write_text(src.read_text().replace('(end 8 5)', '(end 8 2.3)'))
        trial.write_text(src.read_text())
        problem, = compare(plain, trial, {'SIG_D'})
        assert problem['net'] == 'SIG_D'
        assert problem['before']['crossings'] == 0 < problem['after']['crossings']
        assert not compare(trial, plain, {'SIG_D'})
        assert not compare(plain, trial, {'SIG_B'})
        # The retry need not name the victim of its cut.
        for path in (plain, trial):
            path.with_suffix('.kicad_pro').write_text(json.dumps({
                'kicad_routing_tools': {'net_impedance': {
                    'SIG_D': {'ohms': 50, 'applied': False, 'declare_only': True}}}}))
        assert compare(plain, trial, {'SIG_B'}) == [problem]
        # Wildcards also name tracks on plane nets, skipped by the audit.
        plain.write_text(src.read_text().replace('(net "SLOT")', '(net "GND")'))
        assert not compare(plain, plain, {'SIG_D', 'GND'})


def test_selection():
    from route_diff import _retry_members
    with tempfile.TemporaryDirectory() as d:
        src = Path(ROOT) / 'tests/fixtures/595/split.kicad_pcb'
        plain, trial = Path(d) / 'a.kicad_pcb', Path(d) / 'b.kicad_pcb'
        pair = src.read_text().replace('SIG_B', 'SER_P').replace('SIG_D', 'SER_N')
        plain.write_text(pair.replace('(end 8 5)', '(end 8 2.3)'))
        trial.write_text(pair)
        for selector in ('SER_P', 'SER'):
            names = _retry_members(parse_kicad_pcb(str(plain)), [selector])
            problem, = compare(plain, trial, names)
            assert problem['net'] == 'SER_N'


def test_gap():
    with tempfile.TemporaryDirectory() as d:
        a, b = Path(d) / 'a.kicad_pcb', Path(d) / 'b.kicad_pcb'
        build(str(a), [(100.2, 100.2, 139.8, 129.8)])
        build(str(b), [(100.2, 100.2, 118, 129.8), (122, 100.2, 139.8, 129.8)])
        with patch('kicad_exact_fill.write_filled_board') as refill:
            refill.return_value.ok = False
            refill.return_value.reason = 'offline'
            try:
                compare(a, b, set())
            except ValueError as exc:
                assert 'offline' in str(exc)
            else:
                raise AssertionError('missing KiCad evidence must not pass')
        if not find_kicad_python():
            print('SKIP fresh fill (KiCad Python unavailable)')
            return
        problems = compare(a, b, set())
        assert {p['net'] for p in problems} == {n for n, _, _ in NETS}, problems
        for p in problems:
            assert 'coplanar gap regressed' in p['reasons']
            assert p['before']['no_ground_mm'] == 0 < p['after']['no_ground_mm']
        assert not compare(b, a, set())
        # The back still has stored polygons. The front pour disappears
        # under this project rule, which the fill model does not read.
        b.write_bytes(a.read_bytes())
        b.with_suffix('.kicad_dru').write_text(
            '(version 1)\n(rule "empty" (layer "F.Cu") '
            '(condition "A.Type == \'Zone\' && B.Type == \'Track\'") '
            '(constraint clearance (min 20mm)))\n')
        missing = compare(a, b, set())
        assert len(missing) == len(NETS), missing
        assert all(p['after']['no_ground_mm'] > 25 for p in missing)


if __name__ == '__main__':
    test_reference()
    test_selection()
    test_gap()
    print('ALL PASS')
