"""#2179. Text and JSON use the full set of declared nets at every --top."""
import json
from pathlib import Path
import sys
import tempfile

from test_1630_declare_only_impedance import run
from run_utils import check, evidence, tool
from check_impedance import BoardImpedanceReport, NetImpedance, format_report, report_to_dict


def test_disclosure():
    report = BoardImpedanceReport('example', nets=[
        NetImpedance(1, 'high', declared_ohms=100, shipped_ohms=110, ohms_length_mm=1),
        NetImpedance(2, 'low', declared_ohms=100, shipped_ohms=90, ohms_length_mm=1,
                     declare_only=True),
        NetImpedance(3, 'unread', declared_ohms=100),
        NetImpedance(4, 'outside', declared_ohms=100, shipped_ohms=89, ohms_length_mm=1),
        NetImpedance(5, 'undeclared'),
    ])
    assert report_to_dict(report)['totals']['nets_ohms_off_target'] == ['outside', 'unread']
    for top in (0, 1, 4):
        text = format_report(report, top=top)
        assert '2 of 4 declared net(s) off target or unread' in text, text
        assert ('nothing to read' in text) == (top > 0)
        assert ('OFF TARGET' in text) == (top == 4)


def test_cli_totals():
    with tempfile.TemporaryDirectory() as d:
        for target, expected in (('75', ['/X_N', '/X_P']), ('92', [])):
            board, _ = run('route_diff.py', d, target, '--nets', '/X_*',
                           '--layers', 'F.Cu', 'B.Cu', '--impedance', target,
                           '--impedance-declare-only')
            for top in (1, 20):
                out = Path(d) / target / f'report-{top}.json'
                r = check([sys.executable, '-X', 'utf8', tool('check_impedance.py'),
                           board, '--json', out, '--top', top], accept=True)
                report = json.loads(evidence(out).read_text(encoding='utf-8'))
                names = report['totals']['nets_ohms_off_target']
                assert names == expected
                assert f'{len(names)} of 2 declared net(s) off target or unread' in r.stdout
                assert r.stdout.count('(declare-only: the project sized it)') == min(top, 2)


if __name__ == '__main__':
    test_disclosure()
    test_cli_totals()
    print('ALL PASS')
