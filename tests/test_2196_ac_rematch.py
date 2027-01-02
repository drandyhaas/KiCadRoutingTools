"""#2196. Match one more time on synchronized, post-cleanup chain copper."""
from copy import copy
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch

from test_1799_ac_chain_graded import ROOT, arm, graded, run_check, tool
from test_2177_ac_chain_lanes import GRID, _board
from ac_rematch import _lost_coupling, _pair_regression, reading, retry_chain
from diff_xnet import AcCoupledXNet
from kicad_parser import Segment, parse_kicad_pcb
from routing_config import DiffPairNet, GridRouteConfig


def test_recover():
    with tempfile.TemporaryDirectory() as d:
        src = Path(d) / 'pose.kicad_pcb'
        run_check([sys.executable, tool('place_pose.py'), Path(ROOT) / 'kicad_files/cap_chain.kicad_pcb',
                   src, 'set', 'C1', '12.5', '18.6', 'set', 'C2', '12.5', '19.9'], accept=True)
        board, _, doc, _ = arm(d, str(src), 'out', '--ac-couple-match', '--diff-pair-gap', '0.15',
                               '--length-match-tolerance', '0.15', '--meander-amplitude', '1.5',
                               '--grid-step', '0.1')
        row, = doc['ac_coupled_xnets']
        assert row['after_match']['skew_mm'] <= 0.15 < row['after_cleanup']['skew_mm']
        assert row['rematch']['kept'] and row['skew_mm'] <= 0.15, row
        assert reading(parse_kicad_pcb(board), row) == row['rematch']['final']
        assert 'NO DRC VIOLATIONS' in graded(tool('check_drc.py'), board)
        assert 'ALL NETS FULLY CONNECTED' in graded(tool('check_connected.py'), board)


def test_refuse_and_preserve():
    with tempfile.TemporaryDirectory() as d:
        src = _board(d, tail=0.1)
        path, _, doc, _ = arm(d, src, 'control', '--ac-couple-match', '--length-match-tolerance', '0.2', *GRID)
        row, = doc['ac_coupled_xnets']
        assert 'rematch' not in row
        pcb = parse_kicad_pcb(path)
        ids = {n.name: i for i, n in pcb.nets.items()}
        members = [DiffPairNet(base, ids[base + '_P'], ids[base + '_N']) for base in ('DPA', 'DPB')]
        chain = AcCoupledXNet(members, ['C1', 'C2'])
        results = {nid: {'new_segments': [s for s in pcb.segments if s.net_id == nid]}
                   for nid in chain.p_net_ids + chain.n_net_ids}
        cfg = GridRouteConfig()
        old = list(pcb.segments)
        saved = {k: list(v['new_segments']) for k, v in results.items()}

        def attempt(**kwargs):
            case = dict(row, tolerance_mm=0.1, **kwargs)
            retry_chain(case, chain, results, pcb, cfg, {}, path, [], set())
            return case

        # The named lane is already within 0.1 mm even though total copper
        # on this fixture includes an off-path stub.
        pins = {'DPA_P': ['J1.1', 'C1.1'], 'DPA_N': ['J1.2', 'C2.1'],
                'DPB_P': ['C1.2', 'J2.1'], 'DPB_N': ['C2.2', 'J2.2']}
        with patch('length_matching._lengthen_net_with_meanders',
                   side_effect=lambda segs, *a: (segs, 0, 0)) as blocked:
            assert 'rematch' not in attempt(pads=pins)
            assert not blocked.called
            report = attempt()['rematch']
            assert not report['kept'] and blocked.call_count == 2
            assert all(t['reason'] == 'no room' for t in report['attempts'])
        assert pcb.segments == old
        assert all(v['new_segments'] == saved[k] for k, v in results.items())


def test_skew_on_untouched_mate():
    pcb = parse_kicad_pcb(str(Path(ROOT) / 'kicad_files/cap_chain.kicad_pcb'))
    ids = {n.name: i for i, n in pcb.nets.items()}
    p, n = ids['DPB_P'], ids['DPB_N']
    neg = Segment(18.48, 17, 26, 17.54, 0.15, 'F.Cu', n)
    pcb.segments = [neg, Segment(18.48, 13, 26, 15, 0.15, 'F.Cu', p)]
    trial = copy(pcb)
    trial.segments = [neg, Segment(18.48, 13, 26, 13, 0.15, 'F.Cu', p),
                      Segment(26, 13, 26, 15, 0.15, 'F.Cu', p)]
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / 'pair.kicad_pcb'
        path.with_suffix('.kicad_dru').write_text(
            """(version 1)
(rule "DPB skew" (condition "A.NetName == 'DPB_P' || A.NetName == 'DPB_N'")
 (constraint skew (max 0.3mm) (within_diff_pairs)))""")
        # Only P changed, but the rule reports N for being too short.
        assert _pair_regression(pcb, trial, str(path))
        assert not _pair_regression(trial, trial, str(path))


def test_alongside_pair_obstructed():
    pcb = parse_kicad_pcb(str(Path(ROOT) / 'kicad_files/cap_chain.kicad_pcb'))
    ids = {n.name: i for i, n in pcb.nets.items()}
    p, n = ids['DPB_P'], ids['DPB_N']
    pcb.segments = [Segment(5, 2, 10, 2, 0.15, 'F.Cu', p),
                    Segment(5, 2.8, 10, 2.8, 0.15, 'F.Cu', n)]
    trial = copy(pcb)
    trial.segments = pcb.segments + [Segment(4.5, 2.4, 10.5, 2.4, 0.15, 'F.Cu', ids['DPA_P'])]
    cfg = GridRouteConfig()
    cfg.track_width = cfg.diff_pair_gap = 0.15
    pairs = [('DPB', DiffPairNet('DPB', p, n))]
    assert not _lost_coupling(pcb, pcb, pairs, {p: {}, n: {}}, cfg, {})
    assert _lost_coupling(pcb, trial, pairs, {p: {}, n: {}}, cfg, {})


if __name__ == '__main__':
    test_recover()
    test_refuse_and_preserve()
    test_skew_on_untouched_mate()
    test_alongside_pair_obstructed()
    print('ALL PASS')
