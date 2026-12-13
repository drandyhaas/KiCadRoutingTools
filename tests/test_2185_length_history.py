"""#2185. Keep the first loss of a passing length group across a routing chain."""
import hashlib
import json
from pathlib import Path
import shlex
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'py_placer'))
from length_history import LengthHistory
from test_1246_score_length_unmeasured import _seg, synthetic_board
from run_utils import check, evidence, tool


def _setup(d):
    src = Path(synthetic_board(d)).read_text(encoding='utf-8').rstrip()[:-1]
    src += (_seg(10, 30, 20, 30, 3) + _seg(12, 40, 20, 40, 4)
            + _seg(20, 50, 30, 50, 5) + ')')
    for name, jog in (('s1', 0.15), ('later', 0.20), ('open', 0.15)):
        board = d / (name + '.kicad_pcb')
        text = src.replace('20.2)', f'{20 + jog})')
        if name == 'open':
            text = text.replace(_seg(10, 10, 20, 10, 1), '')
        board.write_text(text, encoding='utf-8')
        board.with_suffix('.kicad_pro').write_text('{}', encoding='utf-8')
        board.with_suffix('.kicad_dru').write_text('(version 1)\n', encoding='utf-8')
    (d / 'judge.json').write_text('{"judge":[1]}', encoding='utf-8')
    (d / 'spec.json').write_text(
        '{"pair":{"nets":["/A","/B"],"max_mm":10.35,"tolerance_mm":0.5}}', encoding='utf-8')


def _run(d, *steps, watch=True):
    lines = [f'py_router/copy_board.py {s} {{out}}' for s in steps]
    return _judge(d, lines, watch=watch)


def _judge(d, lines, *, watch=True, failed=False):
    chain = d / 'chain.txt'
    chain.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    cmd = [sys.executable, tool('judge_seeds.py'), d / 'judge.json', '--chain', chain, '--full']
    if watch:
        cmd += ['--watch-length-groups', d / 'spec.json']
    r = check(cmd, refuse='wrote no board', code=4) if failed else check(cmd, accept=True)
    return json.loads(next(line.split('JSON_SUMMARY: ', 1)[1] for line in r.stdout.splitlines()
                           if line.startswith('JSON_SUMMARY: ')))


def test_lost_and_recovered():
    with tempfile.TemporaryDirectory(prefix='watch lengths ') as td:
        d = Path(td)
        _setup(d)
        later = '{run}/later.kicad_pcb'
        plain = _run(d, '{in}', later, watch=False)
        assert 'length_history' not in plain
        doc = _run(d, '{in}', later)
        assert doc['best'] == plain['best'] == 1
        assert doc['seeds']['1']['blocking'] == 0
        summary = doc['length_history']['s1_full']
        assert summary['last_passing_step'] == 1 and summary['final'] == 'fail'
        event, = summary['events']
        assert (event['step'], event['group'], event['to']) == (2, 'pair', 'fail')
        assert event['before']['lengths_mm']['/B'] == 10.3
        assert event['after']['lengths_mm']['/B'] == 10.4
        assert event['after']['max_margin_mm']['/B'] == -0.05
        assert event['after']['skew_margin_mm'] == 0.1
        report = json.loads(evidence(Path(summary['report'])).read_text(encoding='utf-8'))
        assert report['spec_sha256'] == hashlib.sha256((d / 'spec.json').read_bytes()).hexdigest()
        assert 'later.kicad_pcb' in report['steps'][-1]['command']
        # Re-running the same seed must not overwrite the old checkpoint.
        doc = _run(d, '{in}', later, '{run}/s1.kicad_pcb', '{in}')
        recovered = doc['length_history']['s1_full']
        assert recovered['final'] == 'pass' and recovered['last_passing_step'] == 4
        event, = recovered['events']
        assert event['recovered_at'] == 3
        cmd = shlex.split(summary['retry'])
        check([sys.executable, *cmd[1:]], accept=True)
        for ext in ('.kicad_pcb', '.kicad_pro', '.kicad_dru'):
            assert (d / ('s1' + ext)).read_bytes() == Path(cmd[-1]).with_suffix(ext).read_bytes()


def test_coverage_and_no_joint_checkpoint():
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        _setup(d)
        doc = _run(d, '{in}', '{run}/open.kicad_pcb', '{run}/later.kicad_pcb',
                   '{run}/s1.kicad_pcb')
        event, failure = doc['length_history']['s1_full']['events']
        assert failure['to'] == 'fail' and failure['step'] == 3
        assert event['recovered_at'] == failure['recovered_at'] == 4
        assert event['to'] == 'unmeasured' and 'lengths_mm' not in event['after']
        assert event['after']['unjoined_nets'] == ['/A']
        # The second requirement passes only after the first fails.
        (d / 'spec.json').write_text(
            '{"short":{"nets":["/B"],"max_mm":10.35},"long":{"nets":["/B"],"min_mm":10.35}}',
            encoding='utf-8')
        doc = _run(d, '{in}', '{run}/later.kicad_pcb')
        history = doc['length_history']['s1_full']
        assert history['last_passing_step'] is None and history['retry'] is None
        assert {k: v['step'] for k, v in history['last_passing_by_group'].items()} == {
            'short': 1, 'long': 2}


def test_coverage_loss_before_first_pass():
    with tempfile.TemporaryDirectory(prefix='watch group history ') as td:
        d = Path(td)
        _setup(d)
        # One lane is over budget throughout. The other passes independently.
        (d / 'spec.json').write_text(
            '{"slow":{"nets":["/A","/B"],"max_mm":9},"ok":{"nets":["/B"],"max_mm":11}}',
            encoding='utf-8')
        history = _run(d, '{in}', '{in}', '{run}/open.kicad_pcb',
                       '{run}/open.kicad_pcb', '{run}/later.kicad_pcb',
                       '{run}/open.kicad_pcb')['length_history']['s1_full']
        assert history['events'] == [] and history['retry'] is None
        first, last = history['measurement_gaps']
        assert first['group'] == 'slow' and first['step'] == 3
        assert first['last_measured_step'] == 2 and first['previous_status'] == 'fail'
        assert first['measured_again_at'] == 5 and first['new_status'] == 'fail'
        assert last['step'] == 6 and 'measured_again_at' not in last
        good = history['last_passing_by_group']
        assert list(good) == ['ok'] and good['ok']['step'] == 6
        assert Path(good['ok']['board']).is_file()
        assert 'step_6.kicad_pcb' == Path(good['ok']['board']).name


def test_unbounded_and_changed_spec():
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        _setup(d)
        spec = d / 'spec.json'
        spec.write_text('{"pair":{"nets":["/A","/B"],"tolerance_mm":0.35}}', encoding='utf-8')
        history = LengthHistory(d, spec)
        boards = [history.snapshot('seed', i, str(d / (name + '.kicad_pcb')), [name], {})
                  for i, name in enumerate(('open', 's1', 'later'), 1)]
        out = history.trace('seed', boards)
        event, = out['events']
        assert event['step'] == 3 and event['after']['lengths_mm']['/B'] == 10.4
        assert event['after']['skew_margin_mm'] == -0.05
        history.spec.write_text('{}', encoding='utf-8')
        try:
            history.trace('seed', boards)
        except ValueError as exc:
            assert 'spec changed' in str(exc)
        else:
            raise AssertionError('history compared measurements from a changed spec')


def test_edit_in_place_then_stop():
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        _setup(d)
        doc = _judge(d, [
            'KICAD_SMOOTH_ROUTE=1 LOCAL_ONLY=example py_router/copy_board.py {in} {out}',
            'py_router/copy_board.py {run}/later.kicad_pcb {in}',
            'py_router/copy_board.py {in} {out}',
            'py_router/copy_board.py --help {out}',
        ], failed=True)
        summary = doc['length_history']['s1_full']
        assert summary['final'] == 'incomplete' and 'step 4' in summary['error']
        assert summary['last_verdict'] == 'fail' and summary['last_passing_step'] == 1
        event, = summary['events']
        assert event['step'] == 3 and event['before']['lengths_mm']['/B'] == 10.3
        path = Path(summary['report'])
        first, last = json.loads(path.read_text(encoding='utf-8'))['steps']
        assert 'KICAD_SMOOTH_ROUTE=1' in first['command'] and 'LOCAL_ONLY' not in first['command']
        assert (path.parent / first['board']).read_bytes() == (d / 's1.kicad_pcb').read_bytes()
        assert (path.parent / last['board']).read_bytes() == (d / 'later.kicad_pcb').read_bytes()
        assert shlex.split(summary['retry'])[-2] == str(path.parent / first['board'])


def test_partial_failure():
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        _setup(d)
        (d / 'spec.json').write_text(
            '{"pair":{"nets":["/A","/B","/absent"],"max_mm":10.35,"tolerance_mm":0.5}}',
            encoding='utf-8')
        history = _run(d, '{in}', '{run}/later.kicad_pcb')['length_history']['s1_full']
        assert history['final'] == 'fail' and history['retry'] is None
        report = json.loads(Path(history['report']).read_text(encoding='utf-8'))
        first, last = [s['groups']['pair'] for s in report['steps']]
        assert first['status'] == 'unmeasured' and last['status'] == 'fail'
        assert last['missing_nets'] == ['/absent'] and last['max_margin_mm']['/B'] == -0.05


def test_reject_malformed_groups():
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        _setup(d)
        spec = d / 'spec.json'
        chain = d / 'chain.txt'
        chain.write_text('py_router/copy_board.py {in} {out}\n', encoding='utf-8')
        for bad in ('{"":{"nets":["/A","/B"]}}',
                    '{"g":{"nets":["/A","/B"],"mode":"pin_pair","pads":42}}'):
            spec.write_text(bad, encoding='utf-8')
            check([sys.executable, tool('judge_seeds.py'), d / 'judge.json', '--chain', chain,
                   '--watch-length-groups', spec], refuse='cannot read --watch-length-groups',
                  code=2)
            assert not (d / 's1_route').exists()


if __name__ == '__main__':
    test_lost_and_recovered()
    test_coverage_and_no_joint_checkpoint()
    test_coverage_loss_before_first_pass()
    test_unbounded_and_changed_spec()
    test_edit_in_place_then_stop()
    test_partial_failure()
    test_reject_malformed_groups()
    print('ALL PASS')
