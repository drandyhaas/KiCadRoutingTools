"""#2181. Opening one track hides two length failures while a third group runs."""
import json
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'py_placer'))
import converge
from run_utils import check, evidence, tool
from test_1246_score_length_unmeasured import _seg, synthetic_board


def test_record_loses_two_groups():
    with tempfile.TemporaryDirectory() as d:
        src = Path(synthetic_board(d)).read_text(encoding='utf-8').rstrip()[:-1]
        src += (_seg(10, 30, 20, 30, 3) + _seg(12, 40, 20, 40, 4)
                + _seg(20, 50, 30, 50, 5) + ')')
        track = _seg(10, 10, 20, 10, 1)
        assert src.count(track) == 1
        spec, ledger = Path(d) / 'groups.json', Path(d) / 'history.jsonl'
        spec.write_text(json.dumps({
            'pair': {'nets': ['/A', '/B'], 'tolerance_mm': 0.1},
            'limit': {'nets': ['/A'], 'max_mm': 9},
            'control': {'nets': ['/C', '/D'], 'tolerance_mm': 0.1},
        }), encoding='utf-8')

        def score(name, board_text, expected):
            board, out = Path(d) / (name + '.kicad_pcb'), Path(d) / (name + '.json')
            board.write_text(board_text, encoding='utf-8')
            check([sys.executable, tool('board_score.py'), board, '--length-groups',
                   spec, '--json', out], code=4)
            doc = json.loads(evidence(out).read_text(encoding='utf-8'))
            length = doc['components']['length']
            assert length['ran'] and length['groups']['control']['pass']
            assert (doc['blocking'], length['count'], length['unmeasured_groups']) == expected
            return [sys.executable, tool('converge.py'), 'record', '--ledger', ledger,
                    '--board', board, '--kind', 'completion', '--lever', name, '--score-file', out]

        joined = score('joined', src, (2, 2, 0))
        opened = score('open', src.replace(track, ''), (1, 0, 2))
        check(joined, accept=True)
        before = evidence(ledger).read_bytes()
        result = check(opened, refuse='length.groups[limit]', code=2)
        assert 'length.groups[pair]' in result.stderr and ledger.read_bytes() == before
        check(opened + ['--rejected'], accept=True)
        rows = [json.loads(line) for line in ledger.read_text(encoding='utf-8').splitlines()]
        assert [row['accepted'] for row in rows] == [True, False]


def test_compare_measured_names():
    def doc(blocking, *skipped):
        groups = {name: ({'skipped': 'unjoined'} if name in skipped else {'pass': False})
                  for name in ('clock', 'data', 'control')}
        return {'blocking': blocking, 'ungraded': [],
                'components': {'length': {'ran': True, 'groups': groups}}}

    full, less = doc(4), doc(3, 'clock')
    compare = converge.commensurability
    assert compare(full, doc(3)) is None
    assert compare(full, less)[2]
    # Custom score files may omit whole-component metadata on either row.
    minimal = doc(3, 'clock')
    del minimal['ungraded']
    assert compare(full, minimal)[2]
    assert compare(None, minimal) is None
    # score_length grades the remaining nets if enough are present.
    partial = doc(4)
    partial['components']['length']['groups']['clock'].update(
        missing_nets=['/absent'], spread_mm=0.4)
    assert compare(partial, less)[2]
    assert not compare(less, doc(2))[2]  # reconnected
    assert compare(less, doc(2, 'clock')) is None
    diff, hint, refuse = compare(less, doc(2, 'data'))
    assert len(diff) == 2 and 'clock' in hint and 'data' in hint and not refuse
    assert not compare(dict(full, ungraded=['impedance']), less)[2]
    assert compare(full, {'blocking': 2, 'ungraded': []}) is None  # legacy
    omitted = doc(3)
    del omitted['components']['length']['groups']['clock']
    assert compare(full, omitted)[2]

    def lap(score):
        return {'kind': 'completion', 'accepted': True, 'score': score}

    state = converge._half_state([lap(full)] * 4 + [lap(less)], 'routing', 5)
    assert state['incommensurable'] and state['why'] != 'improving'


if __name__ == '__main__':
    test_record_loses_two_groups()
    test_compare_measured_names()
    print('ALL PASS')
