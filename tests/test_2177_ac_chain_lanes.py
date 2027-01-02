"""#2177. Match and regrade the same four pad paths through two series parts."""
import json
from pathlib import Path
import sys
import tempfile

from test_1799_ac_chain_graded import ROOT, NETS, arm, graded, run_check, tool
from chain_length import pair_chain_skew
from kicad_parser import parse_kicad_pcb

PADS = {'DPA_P': ['J1.1', 'C1.1'], 'DPA_N': ['J1.2', 'C2.1'],
        'DPB_P': ['C1.2', 'J2.1'], 'DPB_N': ['C2.2', 'J2.2']}
LANES = ['--diff-pair-intra-lane', *(f"{n}={a}:{b}" for n, (a, b) in PADS.items())]
GRID = ['--grid-step', '0.05']
TOL = 0.1
FLAGS = ['--ac-couple-match', '--length-match-tolerance', str(TOL), *GRID]
KEY = 'ac-chain:DPA+DPB'


def _board(d, tail=1.36, locked=True):
    """The chain's board with copper of its own off the lanes: a track of `tail` mm from DPB_N's last
    pad on, which leads to nothing. (The router left such an end itself once; its pairs have none now.)"""
    board = Path(d) / 'in.kicad_pcb'
    run_check([sys.executable, tool('copy_board.py'),
               Path(ROOT) / 'kicad_files/cap_chain.kicad_pcb', board], accept=True)
    text = board.read_text(encoding='utf-8').rstrip()
    net = next(i for i, n in parse_kicad_pcb(str(board)).nets.items() if n.name == 'DPB_N')
    board.write_text(f'{text[:-1]}  (segment (start 25.225 17.54) (end 25.225 {17.54 + tail:g}) (width 0.15) {"(locked yes) " if locked else ""}'
                     f'(layer "F.Cu") (net {net}))\n)\n', encoding='utf-8')
    return str(board)


def test_lanes():
    with tempfile.TemporaryDirectory() as d:
        src = _board(d)
        original, _, doc, rec = arm(d, src, 'control', *FLAGS)
        pcb = parse_kicad_pcb(original)
        sides = (rec[KEY]['p_nets'], rec[KEY]['n_nets'])
        total = pair_chain_skew(pcb, *sides)['skew_mm']
        lane = pair_chain_skew(pcb, *sides, pads=PADS)['skew_mm']
        assert lane < TOL < total and 'pads' not in rec[KEY]
        assert doc['ac_coupled_xnets'][0]['skew_mm'] == total
        assert '1 graded end to end, 1 out of tolerance' in graded(tool('check_drc.py'), original)
        assert 'ALL NETS FULLY CONNECTED' in graded(tool('check_connected.py'), original)

        path, _, doc, rec = arm(d, src, 'named', *FLAGS, *LANES)
        row, = doc['ac_coupled_xnets']
        assert row['pads'] == rec[KEY]['pads'] == PADS
        assert row['status'] in ('matched', 'within-tolerance') and row['skew_mm'] <= TOL, row
        shipped = parse_kicad_pcb(path)
        assert row['skew_mm'] == pair_chain_skew(shipped, *sides, pads=PADS)['skew_mm'], row
        assert pair_chain_skew(shipped, *sides)['skew_mm'] > TOL        # (the tail is in the sum of all copper)
        out = graded(tool('check_drc.py'), path)
        assert '1 graded end to end, 0 out of tolerance' in out and 'NO DRC VIOLATIONS' in out
        assert 'ALL NETS FULLY CONNECTED' in graded(tool('check_connected.py'), path)

        # A stale saved endpoint must not silently switch to a different path.
        pro = Path(path).with_suffix('.kicad_pro')
        project = json.loads(pro.read_text(encoding='utf-8'))
        pads = project['kicad_routing_tools']['intra_pair_tolerance'][KEY]['pads']
        pads['DPB_N'][0] = 'C2.99'
        pro.write_text(json.dumps(project), encoding='utf-8')
        out = graded(tool('check_drc.py'), path)
        assert 'DPB_N' in out and 'C2.99' in out and '0 graded end to end' in out, out[-1200:]


def test_match_lost():
    from length_matching import ac_chains_not_matched, regrade_ac_chains
    with tempfile.TemporaryDirectory() as d:
        src = _board(d)
        # Regrade a controlled matcher pass against known copper. The
        # comparison should still work if the router learns to rematch.
        path, _, doc, _ = arm(d, src, 'named', *FLAGS, *LANES)
        row, = doc['ac_coupled_xnets']
        assert not row['match_lost'] and row['skew_mm'] <= TOL, row
        before = dict(row, tolerance_mm=row['skew_mm'] / 2, status='matched', skew_mm=0.0004)
        regrade_ac_chains([before], parse_kicad_pcb(path))
        assert before['match_lost'] and before['status'] == 'unmatched', before
        message, = ac_chains_not_matched([before])
        assert "matcher=0.0004mm" in message and f"final={row['skew_mm']:.4f}mm" in message

        # Losing connectivity must keep the original measurement and show the gap.
        regrade_ac_chains([row], parse_kicad_pcb(src))
        assert row['match_lost'] and row['reason'] == 'not-measured', row
        assert 'final=not-measured' in ac_chains_not_matched([row])[0]


def test_lane_guards():
    with tempfile.TemporaryDirectory() as d:
        src = _board(d)
        cmd = [sys.executable, tool('route_diff.py'), src, Path(d) / 'out.kicad_pcb',
               '--nets', *NETS, '--layers', 'F.Cu', 'B.Cu', '--diff-pair-intra-match', *FLAGS]
        run_check([*cmd, *LANES[:3]], refuse='Missing --diff-pair-intra-lane for DPB_P', code=2)
        run_check([*cmd, *LANES[:-1], 'DPB_N=C2.99:J2.2'], refuse='C2.99 names 0', code=2)
        with tempfile.TemporaryDirectory() as free:      # (a locked net's pads are not swapped at all)
            at = cmd.index(src)
            run_check([*cmd[:at], _board(free, locked=False), *cmd[at + 1:], *LANES, '--polarity-swap-nets', 'DPB*'],
                      refuse='overlaps the named AC lane on DPB', code=2)
        assert not (Path(d) / 'out.kicad_pcb').exists()
        Path(src).with_suffix('.kicad_dru').write_text(
            '(version 1)\n(rule "data skew" (condition "A.inDiffPair(\'DPA*\')") '
            '(constraint skew (max 0.1mm) (within_diff_pairs)))\n', encoding='utf-8')
        _, log, doc, rec = arm(d, src, 'rule', *FLAGS, *LANES)
        assert 'using total copper for the chain' in log and 'pads' not in rec[KEY]
        assert doc['ac_coupled_xnets'][0]['skew_mm'] > 0.1
        dru = Path(src).with_suffix('.kicad_dru')
        dru.write_text(dru.read_text(encoding='utf-8').replace('(within_diff_pairs)', ''),
                       encoding='utf-8')
        _, log, doc, rec = arm(d, src, 'group', *FLAGS, *LANES)
        assert 'using total copper for the chain' in log and 'pads' not in rec[KEY]
        assert doc['ac_coupled_xnets'][0]['skew_mm'] > 0.1


def test_named_single_ended_fallback():
    with tempfile.TemporaryDirectory() as d:
        board, _, doc, rec = arm(d, _board(d), 'short', *FLAGS, *LANES,
                                 '--diff-pair-centerline-setback', '2.0')
        row, = doc['ac_coupled_xnets']
        assert rec[KEY]['pads'] == PADS
        assert row['matcher_status'] == 'matched' and row['skew_mm'] <= TOL, row
        assert 'NO DRC VIOLATIONS' in graded(tool('check_drc.py'), board)
        assert 'ALL NETS FULLY CONNECTED' in graded(tool('check_connected.py'), board)


if __name__ == '__main__':
    test_lanes()
    test_match_lost()
    test_lane_guards()
    test_named_single_ended_fallback()
    print('ALL PASS')
