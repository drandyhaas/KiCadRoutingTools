"""#2182. Rank full routes by declared lengths before copper economy."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'py_placer'))
import judge_seeds
from run_utils import check, evidence, tool
from test_1246_score_length_unmeasured import _fp, _seg, synthetic_board


def _setup(d):
    # Both placements are connected. Moving P1 left balances /A with /B.
    src = Path(synthetic_board(d)).read_text(encoding='utf-8').rstrip()[:-1]
    src += (_seg(10, 30, 20, 30, 3) + _seg(12, 40, 20, 40, 4)
            + _seg(20, 50, 30, 50, 5) + ')')
    for seed, x in enumerate((10, 9.6)):
        text = src.replace(_fp('P1', 10, 10, 1, '/A'), _fp('P1', x, 10, 1, '/A'))
        text = text.replace(_seg(10, 10, 20, 10, 1), _seg(x, 10, 20, 10, 1))
        (d / f's{seed}.kicad_pcb').write_text(text, encoding='utf-8')
    judge, chain, groups = d / 'judge.json', d / 'chain.txt', d / 'groups.json'
    judge.write_text('{"judge":[0,1]}', encoding='utf-8')
    chain.write_text('py_router/copy_board.py {in} {out}\n', encoding='utf-8')
    groups.write_text(json.dumps({'pair': {'nets': ['/A', '/B'], 'tolerance_mm': 0.1}}),
                      encoding='utf-8')
    return [sys.executable, tool('judge_seeds.py'), judge, '--chain', chain, '--jobs', '2'], groups


def _run(cmd):
    r = check(cmd, accept=True)
    return json.loads(next(line.split('JSON_SUMMARY: ', 1)[1] for line in r.stdout.splitlines()
                           if line.startswith('JSON_SUMMARY: ')))


def test_confirm_and_full():
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        cmd, spec = _setup(d)
        old = _run(cmd + ['--full'])
        assert old['ranking'] == [0, 1] and 'length' not in old
        for mode in (['--full'], ['--confirm', '2']):
            doc = _run(cmd + mode + ['--length-groups', spec])
            assert doc['best'] == 1, doc
            if mode == ['--full']:
                assert doc['ranking'] == [1, 0]
            else:
                assert doc['ranking'] == [0, 1] and doc['confirmed'] == [1, 0]
                assert not (d / 's0_route' / 'length.json').exists()
            assert doc['length']['0']['failed'] == ['pair']
            assert doc['length']['1']['failed'] == []
            result = evidence(d / 's0_full_route' / 'length.json')
            saved = json.loads(result.read_text(encoding='utf-8'))
            assert saved['spec_sha256'] == hashlib.sha256(spec.read_bytes()).hexdigest()
            assert saved['groups']['pair']['spread_mm'] == 0.4
            assert '0.3' in doc['length']['0']['reason']

        spec.write_text('{"pair":{"nets":["/A","/B"],"tolerance_mm":0.5}}', encoding='utf-8')
        assert _run(cmd + ['--full', '--length-groups', spec])['ranking'] == [0, 1]
        # With one finalist --confirm close must still grade the requested spec.
        doc = _run(cmd + ['--seeds', '0', '--confirm', 'close', '--length-groups', spec])
        assert doc['confirmed'] == [0] and doc['length']['0']['unmeasured'] == []


def test_open_and_invalid():
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        cmd, spec = _setup(d)
        check(cmd + ['--length-groups', spec], refuse='--full or --confirm', code=2)
        b = d / 's0.kicad_pcb'
        b.write_text(b.read_text(encoding='utf-8').replace(_seg(10, 10, 20, 10, 1), ''),
                     encoding='utf-8')
        doc = _run(cmd + ['--full', '--length-groups', spec])
        assert doc['best'] == 1 and doc['seeds']['0']['blocking'] == 1
        assert doc['length']['0']['unmeasured'] == ['pair']
        assert doc['length']['0']['failed'] == []
        assert 'unmeasured' in doc['length']['0']['reason']
        for bad in ('{}', '{"g":{"nets":["/A"],"max_mm":"oops"}}',
                    '{"g":{"nets":["/A","/A"]}}', '{"g":{"nets":["/A"]}}',
                    '{"g":{"chains":[["/A"],["/A"]]}}',
                    '{"g":{"nets":["/A","/B"],"pads":42}}'):
            spec.write_text(bad, encoding='utf-8')
            check(cmd + ['--full', '--length-groups', spec], refuse='cannot read --length-groups', code=2)


def test_ranking_tiers():
    def seed(n, failed=(), skipped=(), assembly=0, joins=0):
        return {'seed': n, 'score': {'blocking': 1, 'joins_needed': joins,
                                     'blocking_by': {'assembly': assembly},
                                     'quality': {'vias': n}},
                'length': {'failed': failed, 'unmeasured': skipped}}

    def order(*results):
        return [r['seed'] for r in judge_seeds._rank(results)]

    bad = seed(2, failed=['pair'])
    assert order(seed(0, assembly=1), seed(1, joins=1), bad) == [2, 1, 0]
    assert order(seed(0, skipped=['pair']), bad) == [2, 0]
    # At an equal number of unmeasured groups the measured failures break
    # the tie, whichever groups are unmeasured: partial fails 1 or 2 groups
    # in the end, the others 0 or 1.
    partial = seed(0, failed=['data'], skipped=['pair'])
    assert order(partial, seed(1, skipped=['pair'])) == [1, 0]
    assert order(partial, seed(1, skipped=['data'])) == [1, 0]
    assert order(partial, seed(1, skipped=['pair']), seed(2, skipped=['data'])) == [1, 2, 0]
    # The order of two seeds never depends on a third (it once did: with
    # failures compared only between seeds missing the same groups, x beat z,
    # y beat x and z beat y, so adding y turned the best from x to z).
    x = seed(1, failed=['data'], skipped=['pair'])
    y = seed(9, skipped=['pair'])
    z = seed(5, skipped=['data'])
    trio = order(x, y, z)
    for a, b in ((x, y), (x, z), (y, z)):
        pair = order(a, b)
        assert [s for s in trio if s in pair] == pair, (pair, trio)


def test_partial_and_precision():
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        cmd, spec = _setup(d)
        # A partial net list can still have a real measured skew.
        spec.write_text('{"pair":{"nets":["/A","/B","/absent"],"tolerance_mm":0.1}}',
                        encoding='utf-8')
        doc = _run(cmd + ['--full', '--length-groups', spec])
        assert doc['best'] == 1
        assert doc['length']['0']['failed'] == ['pair']
        assert doc['length']['0']['unmeasured'] == ['pair']
        assert '/absent' in doc['length']['1']['reason']
        # The grader decides on unrounded values, then reports four decimals.
        # A negative or zero margin from the displayed values is misleading.
        spec.write_text('{"pair":{"nets":["/A","/B"],"tolerance_mm":0.399999}}',
                        encoding='utf-8')
        got = judge_seeds._grade_lengths(str(d / 's0.kicad_pcb'), d, spec.read_bytes())
        assert got['failed'] == ['pair'] and 'precision' in got['reason'], got
        spec.write_text('{"limit":{"nets":["/A"],"min_mm":null,"max_mm":10.5}}',
                        encoding='utf-8')
        assert judge_seeds._length_spec(spec) == spec.read_bytes()


def test_named_chain_limit():
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        _setup(d)
        spec = (b'{"lane":{"chains":[["/A"]],"mode":"pin_pair",'
                b'"pads":{"/A":["P1.1","P2.1"]},"max_mm":9}}')
        got = judge_seeds._grade_lengths(str(d / 's0.kicad_pcb'), d, spec)
        assert got['failed'] == ['lane'] and 'misses max by 1 mm' in got['reason'], got


if __name__ == '__main__':
    test_confirm_and_full()
    test_open_and_invalid()
    test_ranking_tiers()
    test_named_chain_limit()
    test_partial_and_precision()
    print('ALL PASS')
