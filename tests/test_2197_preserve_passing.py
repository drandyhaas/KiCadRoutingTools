"""#2197. A finer grid is allowed to retry but cannot lose a protected pass."""
import json
from pathlib import Path
import sys
import tempfile

from test_1799_ac_chain_graded import ROOT, arm, graded, run_check, tool

KEY = 'ac-chain:DPA+DPB'
FLAGS = ['--track-width', '0.12', '--diff-pair-gap', '0.15', '--ac-couple-match',
         '--length-match-tolerance', '0.05', '--meander-amplitude', '1']


def _first(d, grid='0.1'):
    src = Path(d) / 'pose.kicad_pcb'
    run_check([sys.executable, tool('place_pose.py'), Path(ROOT) / 'kicad_files/cap_chain.kicad_pcb',
               src, 'set', 'C1', '20', '15.6', 'set', 'C2', '20', '16.9'], accept=True)
    return arm(d, str(src), 'first', *FLAGS, '--grid-step', grid)[0]


def test_retry():
    with tempfile.TemporaryDirectory() as d:
        src = _first(d)
        Path(src).with_suffix('.kicad_dru').write_text('(version 1)\n', encoding='utf-8')
        original = {p.suffix: p.read_bytes() for p in Path(d).glob('first.kicad_*')}
        assert 'NO DRC VIOLATIONS' in graded(tool('check_drc.py'), src)
        args = [*FLAGS, '--force-reroute', '--grid-step', '0.05']
        bad, _, doc, _ = arm(d, src, 'plain', *args)
        assert doc['ac_coupled_xnets'][0]['skew_mm'] > 0.05
        assert '1 out of tolerance' in graded(tool('check_drc.py'), bad)

        kept, log, doc, _ = arm(d, src, 'guarded', *args, '--preserve-passing')
        gate = doc['improvement_gate']
        assert gate['verdict'] == 'reject' and doc['shipped'] == 'input board'
        assert 'JSON_IMPROVEMENT_GATE:' in log and gate['selected'] == kept
        row, = gate['protected']
        assert row['key'] == KEY and row['before_mm'] <= 0.05 < row['after_mm']
        assert 'NO DRC VIOLATIONS' in graded(tool('check_drc.py'), kept)
        assert 'ALL NETS FULLY CONNECTED' in graded(tool('check_connected.py'), kept)
        for suffix, data in original.items():
            assert Path(src).with_suffix(suffix).read_bytes() == data
            assert Path(kept).with_suffix(suffix).read_bytes() == data

        good, _, doc, _ = arm(d, bad, 'improved', *FLAGS, '--force-reroute',
                              '--grid-step', '0.1', '--preserve-passing')
        assert doc['improvement_gate']['verdict'] == 'accept', doc['improvement_gate']
        assert 'NO DRC VIOLATIONS' in graded(tool('check_drc.py'), good)


def test_records():
    from kicad_parser import parse_kicad_pcb
    from pair_retry import _records, compare_records
    with tempfile.TemporaryDirectory() as d:
        path = _first(d)
        pcb = parse_kicad_pcb(path)
        records = _records(Path(path))
        names = {'DPA_P'}   # selecting just one member still protects all four
        missing, = compare_records(pcb, pcb, records, {}, names)
        assert missing['reason'] == 'record removed'
        assert compare_records(pcb, pcb, records, {}, {'unrelated'}) == []
        relaxed = {KEY: dict(records[KEY], tolerance_mm=5)}
        changed, = compare_records(pcb, pcb, records, relaxed, names)
        assert changed['reason'] == 'requirement changed'
        opened = parse_kicad_pcb(path)
        nid = next(i for i, n in opened.nets.items() if n.name == 'DPB_N')
        opened.segments = [s for s in opened.segments if s.net_id != nid]
        lost, = compare_records(pcb, opened, records, records, names)
        assert lost['reason'] == 'measurement lost' and lost['after_mm'] is None
        pair = {'DPA_P': dict(n='DPA_N', tolerance_mm=0.1,
                              lane={'p': ['J1.1', 'C1.1'], 'n': ['J1.2', 'C2.1']})}
        row, = compare_records(pcb, pcb, pair, pair, names)
        assert row['reason'] is None and row['pads']['DPA_P'] == ['J1.1', 'C1.1']
        alias = Path(d) / 'alias.kicad_pcb'
        alias.hardlink_to(path)
        for out in (path, Path(d) / 'FIRST.kicad_pcb', alias):
            run_check([sys.executable, tool('route_diff.py'), path, out, '--force-reroute',
                       '--nets', 'DPA_P', 'DPA_N', '--preserve-passing'],
                      code=2, refuse='separate paths')
        from tool_records import effective_namespace, write_board_namespace
        ns = effective_namespace(path)
        write_board_namespace(path, ns)
        Path(path).with_suffix('.kicad_pro').unlink()
        assert _records(Path(path)) == records


def test_precision_and_failing_records():
    from kicad_parser import parse_kicad_pcb
    from pair_retry import compare_records
    from test_1303_pair_copper_grade import fixture_text
    with tempfile.TemporaryDirectory() as d:
        src = Path(d) / 'pair.kicad_pcb'
        text = fixture_text().replace('20.000000 10.000000', '20.050057 10.000000')
        text = text.replace('20.000000 10.200000', '20.000049 10.200000')
        src.write_text(text, encoding='utf-8')
        original = parse_kicad_pcb(str(src))
        src.write_text(text.replace('20.050057', '20.06'), encoding='utf-8')
        longer = parse_kicad_pcb(str(src))
        rec = {'S_P': dict(n='S_N', tolerance_mm=0.05001)}
        lost, = compare_records(original, longer, rec, rec, {'S_N'})
        assert lost['reason'] == 'pass lost' and abs(lost['before_mm'] - 0.050008) < 1e-7
        relaxed = {'S_P': dict(n='S_N', tolerance_mm=0.2)}
        changed, = compare_records(longer, longer, rec, relaxed, {'S_P'})
        assert changed['reason'] == 'requirement changed'


def test_strict_sizes_publishes():
    """--strict-sizes exits 3 on a narrowed run AFTER the board is written.
    The guarded retry must publish its selection before that exit too."""
    # A narrowed run, on a board too small to narrow: the child answers
    # exit 3 from finish_design_rules, as a narrowed run does.
    child = ("import runpy, sys; sys.path.insert(0, sys.argv[1]); import fab_tiers; "
             "fab_tiers.finish_design_rules = lambda args, rc=0, **kw: 3; "
             "sys.argv = sys.argv[2:]; runpy.run_path(sys.argv[0], run_name='__main__')")
    with tempfile.TemporaryDirectory() as d:
        src = _first(d)
        out, js = Path(d) / 'strict.kicad_pcb', Path(d) / 'strict.json'
        run_check([sys.executable, '-c', child, Path(ROOT) / 'py_router', tool('route_diff.py'),
                   src, out, '--nets', 'DPA_P', 'DPA_N', 'DPB_P', 'DPB_N', '--layers', 'F.Cu', 'B.Cu',
                   '--diff-pair-intra-match', *FLAGS, '--force-reroute', '--grid-step', '0.05',
                   '--preserve-passing', '--strict-sizes', '--json-out', js],
                  code=3, refuse='Guarded pair retry reject')
        assert out.is_file(), 'the guarded retry published no board'
        gate = json.loads(js.read_text(encoding='utf-8'))['improvement_gate']
        assert gate['verdict'] == 'reject' and gate['selected'] == str(out)


if __name__ == '__main__':
    test_precision_and_failing_records()
    test_records()
    test_retry()
    test_strict_sizes_publishes()
    print('ALL PASS')
