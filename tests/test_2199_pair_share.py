"""#2199. Enforce a declared share independently of recorded chain skew."""
import json
from pathlib import Path
import sys
import tempfile

from test_1799_ac_chain_graded import ROOT, arm, run_check, tool
sys.path.insert(0, str(Path(ROOT) / 'py_tools'))
from board_score import score_diff_pairs
from kicad_parser import parse_kicad_pcb

SPEC = [dict(p_net=n + '_P', n_net=n + '_N', min_share=0.5,
             gap_window_mm=[None, 0.375]) for n in ('DPA', 'DPB')]


def _route(d):
    src = Path(d) / 'pose.kicad_pcb'
    run_check([sys.executable, tool('place_pose.py'), Path(ROOT) / 'kicad_files/cap_chain.kicad_pcb',
               src, 'set', 'C1', '22', '18', 'set', 'C2', '22', '21'], accept=True)
    return arm(d, str(src), 'out', '--track-width', '0.2', '--ac-couple-match',
               '--length-match-tolerance', '0.2', '--meander-amplitude', '1.5',
               '--grid-step', '0.1')[0]


def test_budgets():
    with tempfile.TemporaryDirectory() as d:
        path = _route(d)
        req, dst = Path(d) / 'pairs.json', Path(d) / 'report.json'

        def score(spec, code):
            args = [sys.executable, tool('board_score.py'), path, '--quiet', '--json', dst]
            if spec is not None:
                req.write_text(json.dumps(spec), encoding='utf-8')
                args.extend(['--pair-min-shares', req])
            result = run_check(args, accept=True) if code == 0 else run_check(args, code=code)
            return json.loads(dst.read_text(encoding='utf-8')), result.stdout

        control, _ = score(None, 0)
        assert 'share_checks' not in control['components']['diff_pairs']
        doc, log = score(SPEC, 4)
        assert doc['blocking'] == doc['blocking_by']['diff_pairs'] == 1
        a, b = doc['components']['diff_pairs']['share_checks']
        assert a['status'] == 'pass' and b['status'] == 'fail' and 'DPB_P' in log
        assert abs(b['share'] - 0.172) < 0.0001 and abs(b['shortfall'] - 0.328) < 0.0001
        assert round(b['length_mm'], 4) == 6.7749 and b['gap_window_mm'] == [None, 0.375]
        ok, _ = score([dict(r, min_share=0.15) for r in SPEC], 0)
        assert ok['blocking'] == 0
        missing, _ = score([dict(SPEC[0], n_net='gone')], 4)
        assert missing['blocking'] is None and 'diff_pairs' in missing['unknown']


def test_boundaries_and_loss():
    with tempfile.TemporaryDirectory() as d:
        board = _route(d)
        pcb = parse_kicad_pcb(board)
        drc = {'count': 1, 'pair_rules': {'skew-out-of-range': 1}}

        def grade(req):
            return score_diff_pairs(board, drc, pcb=pcb, shares=req)

        value = grade(SPEC)['share_checks'][1]['share']
        assert grade([dict(SPEC[1], min_share=value)])['count'] == 1
        assert grade([dict(SPEC[1], min_share=value + 1e-8)])['count'] == 2
        for bad in ([], [SPEC[0], SPEC[0]], [dict(SPEC[0], min_share=True)],
                    [dict(SPEC[0], min_share=float('nan'))], [dict(SPEC[0], min_share=1.1)],
                    [dict(SPEC[0], gap_window_mm=[1, 0])], [dict(SPEC[0], extra=5)]):
            assert grade(bad)['count'] is None, bad
        nid = next(nid for nid, net in pcb.nets.items() if net.name == 'DPB_N')
        pcb.segments = [s for s in pcb.segments if s.net_id != nid]
        result = grade(SPEC)
        assert result['count'] is None and result['share_checks'][1]['status'] == 'incomplete'


def test_exact_fraction():
    from test_1303_pair_copper_grade import fixture_text
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / 'fraction.kicad_pcb'
        text = fixture_text().replace('20.000000 10.000000', '11.500000 10.000000')
        text = text.replace('10.000000 10.200000', '11.200000 10.200000')
        text = text.replace('20.000000 10.200000', '12.700000 10.200000')
        path.write_text(text, encoding='utf-8')
        req = dict(p_net='S_P', n_net='S_N', min_share=0.2, gap_window_mm=[None, 0.3])
        grade = score_diff_pairs(str(path), {'count': 0}, shares=[req])
        row, = grade['share_checks']
        assert row['length_mm'] == 1.5 and row['coupled_mm'] == 0.3, row
        assert row['share'] == 0.2 and grade['count'] == 0, grade
        req['min_share'] = 0.5
        assert score_diff_pairs(str(path), {'count': 0}, shares=[req])['count'] == 1
        # The same 1.2 mm uncoupled on a 3 mm route is a 60% coupled share.
        text = text.replace('11.500000 10.000000', '13.000000 10.000000')
        text = text.replace('12.700000 10.200000', '14.200000 10.200000')
        path.write_text(text, encoding='utf-8')
        longer = score_diff_pairs(str(path), {'count': 0}, shares=[req])
        assert longer['share_checks'][0]['share'] == 0.6 and longer['count'] == 0, longer


if __name__ == '__main__':
    test_exact_fraction()
    test_budgets()
    test_boundaries_and_loss()
    print('ALL PASS')
