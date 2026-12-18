"""#2200. Locate the samples already charged to the coplanar gap audit."""
import json
from pathlib import Path
import sys
import tempfile

import test_1582_coplanar_own_pad as fixture
import test_1624_coplanar_gap_kicad_fill as filled
from run_utils import check, tool
from check_impedance import report_to_dict


def test_locations():
    with tempfile.TemporaryDirectory() as d:
        for x in (118, 112):
            board = fixture.build(str(Path(d) / 'line.kicad_pcb'),
                                  [(100.2, 100.2, x, 129.8), (x + 4, 100.2, 139.8, 129.8)])
            dst = Path(d) / 'audit.json'
            cli = check([sys.executable, tool('check_impedance.py'), board,
                         '--top', '1', '--json', dst], code=1)
            doc = json.loads(dst.read_text(encoding='utf-8'))
            assert len(doc['nets']) == 4
            for net in doc['nets']:
                run, = net['gap_runs']
                assert run['kind'] == 'no_ground' and run['layer'] == 'F.Cu'
                assert run['length_mm'] == net['length_no_ground_mm'] == 4.05
                assert run['min_gap_mm'] is run['max_gap_mm'] is None
                assert abs(run['start_mm'][0] - x) <= doc['sample_step_mm']
                assert abs(run['end_mm'][0] - x - 4) <= doc['sample_step_mm']
            assert cli.stdout.count('longest gap failure') == 1


def test_multiple_and_reversed():
    with tempfile.TemporaryDirectory() as d:
        path = str(Path(d) / 'line.kicad_pcb')
        fixture.build(path, [(100.2, 100.2, 112, 129.8), (116, 100.2, 122, 129.8),
                             (126, 100.2, 139.8, 129.8)])
        p = Path(path)
        p.write_text(p.read_text(encoding='utf-8').replace(
            '(start 105 106) (end 135 106)', '(start 135 106) (end 105 106)'), encoding='utf-8')
        net = fixture.measure(path)[fixture.NETS[0][0]]
        a, b = net.gap_runs
        assert a['start_mm'][0] > a['end_mm'][0] > b['start_mm'][0] > b['end_mm'][0]
        assert abs(a['length_mm'] + b['length_mm'] - net.length_no_ground_mm) < 1e-6
        fixture.build(path, [])
        for net in fixture.measure(path).values():
            run, = net.gap_runs
            assert run['length_mm'] == 30 and run['kind'] == 'no_ground'
        fixture.build(path, [(100.2, 100.2, 139.8, 129.8)])
        assert not any(n.gap_runs for n in fixture.measure(path).values())


def test_stored():
    with tempfile.TemporaryDirectory() as d:
        board = filled.build(str(Path(d) / 'wrong'), stored_gap=0.1)
        report, net = filled.measure(board)
        doc = report_to_dict(report)
        assert doc['gap_source'] == 'stored'
        run, = doc['nets'][0]['gap_runs']
        assert run['kind'] == 'wrong_gap' and run['length_mm'] == 29.25
        assert abs(run['length_mm'] + net.length_at_own_pad_mm - 30) < 1e-6
        assert run['min_gap_mm'] == run['max_gap_mm'] == 0.1


if __name__ == '__main__':
    test_locations()
    test_multiple_and_reversed()
    test_stored()
    print('ALL PASS')
