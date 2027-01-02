"""#2183. Two equally aligned poses on opposite sides of a length limit."""
import json
import os
from pathlib import Path
import shlex
import sys
import tempfile

from test_1820_pair_series import PY, check, parse, ps, tool

TRIAL = tool('py_placer', 'trial_pair_series.py')
POSE = tool('py_placer', 'place_pose.py')
GROUP = {'chains': [['DPA_P', 'DPB_P'], ['DPA_N', 'DPB_N']],
         'max_mm': 17.5, 'tolerance_mm': 0.1}


def _fixture(d, lock=False):
    src = d / 'input.kicad_pcb'
    args = ['lock', 'C1'] if lock else []
    check(PY + [POSE, tool('kicad_files', 'cap_chain.kicad_pcb'), src,
                'set', 'C1', '18', '15.6', 'set', 'C2', '18', '16.9'] + args, accept=True)
    (d / 'groups.json').write_text(json.dumps({'pair': GROUP}), encoding='utf-8')
    return src


def _run(src, *args, fail=False, env=None):
    d = src.parent
    before = src.read_bytes()
    cmd = PY + [TRIAL, src, d / 'trials', '--length-groups', d / 'groups.json',
                '--group', 'pair', '--layers', 'F.Cu', 'B.Cu', '--track-width', '0.15',
                '--diff-pair-gap', '0.25', '--offset', '0', '2', *args]
    if fail:
        check(cmd, refuse='no verified pose', code=4)
    else:
        check(cmd, accept=True, env=env)
    assert src.read_bytes() == before
    return json.loads((d / 'trials/report.json').read_text(encoding='utf-8'))


def test_route_both_poses():
    with tempfile.TemporaryDirectory(prefix='two poses ') as tmp:
        d = Path(tmp)
        src = _fixture(d)
        result = _run(src)
        assert result['decision'] == 'suggest' and result['best'] == 1
        before, after = result['trials']
        assert before['reason'] == 'length groups did not pass'
        assert min(before['remaining_mm'].values()) < -0.3
        assert min(after['remaining_mm'].values()) > 0.15
        for row in (before, after):
            assert row['skew_to_remove_mm'] == 0
            assert row['project_rules'] == 'trial'
            pro = Path(row['board']).with_suffix('.kicad_pro')
            settings = json.loads(pro.read_text(encoding='utf-8'))['board']['design_settings']
            assert settings['rules']['min_track_width'] == 0.15
            assert row['checks']['check_drc'] == row['checks']['check_connected'] == 0
            pcb = parse(row['board'])
            j, = ps.pair_junctions(pcb)[0]
            assert not ps.split_reasons(ps.junction_geometry(pcb, j))
        check([sys.executable, *shlex.split(result['replay'])[1:]], accept=True)
        moved = parse(str(d / 'trials/retry.kicad_pcb'))
        assert [moved.footprints[r].y for r in result['refs']] == [17.6, 18.9]


PADS = {'DPA_P': ['J1.1', 'C1.1'], 'DPA_N': ['J1.2', 'C2.1'],
        'DPB_P': ['C1.2', 'J2.1'], 'DPB_N': ['C2.2', 'J2.2']}


def test_named_chains():
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        src = _fixture(d)
        named = dict(GROUP, mode='pin_pair', pads=PADS, max_mm=25)
        (d / 'groups.json').write_text(json.dumps({'pair': named}), encoding='utf-8')
        result = _run(src)
        assert result['decision'] == 'keep'
        for row in result['trials']:
            chains = row['groups']['pair']['chains']
            assert {k: v for leg in chains.values()
                    for k, v in leg['measured_pads'].items()} == PADS
            cmd = next(shlex.split(s) for s in row['commands'] if 'route_diff.py' in s)
            assert '--diff-pair-intra-lane' in cmd
            assert all(f'{net}={a}:{b}' in cmd for net, (a, b) in PADS.items())
            assert row['checks']['check_drc'] == row['checks']['check_connected'] == 0


def test_bad_named_chains():
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        src = _fixture(d)
        partial = dict(PADS)
        del partial['DPA_N']
        for pads, why in [(partial, 'all four'), (dict(PADS, extra=['A.1', 'B.1']), 'all four'),
                          (dict(PADS, DPB_N=['C2.99', 'J2.2']), 'C2.99 names 0'),
                          (dict(PADS, DPB_N=['C2.2', 'C2.2']), 'named twice')]:
            named = dict(GROUP, mode='pin_pair', pads=pads)
            (d / 'groups.json').write_text(json.dumps({'pair': named}), encoding='utf-8')
            check(PY + [TRIAL, src, d / 'trials', '--length-groups', d / 'groups.json',
                        '--group', 'pair', '--layers', 'F.Cu', 'B.Cu', '--track-width', '0.15',
                        '--diff-pair-gap', '0.25'], code=2, refuse=why)
            assert not (d / 'trials').exists()


def test_project_width_floor():
    with tempfile.TemporaryDirectory() as tmp:
        src = _fixture(Path(tmp))
        # The shorter pose fits the length budget but both routes use 0.15 mm.
        rules = {'min_track_width': 0.2, 'min_clearance': 0.2}
        src.with_suffix('.kicad_pro').write_text(json.dumps(
            {'board': {'design_settings': {'rules': rules}}}), encoding='utf-8')
        result = _run(src, fail=True)
        assert not result['replay'] and len(result['trials']) == 2
        for row in result['trials']:
            assert row['checks']['check_drc'] == 1 and not row['eligible']
            assert row['project_rules'] == 'input'
            pro = Path(row['board']).with_suffix('.kicad_pro')
            settings = json.loads(pro.read_text(encoding='utf-8'))['board']['design_settings']
            assert settings['rules']['min_track_width'] == 0.2


def test_lock_and_budget():
    with tempfile.TemporaryDirectory() as tmp:
        result = _run(_fixture(Path(tmp), lock=True), fail=True)
        assert result['locked'] == ['C1'] and len(result['trials']) == 1
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        src = _fixture(d)
        (d / 'groups.json').write_text(json.dumps({'pair': dict(GROUP, max_mm=18)}),
                                        encoding='utf-8')
        result = _run(src, '--offset', '0', '100')
        assert result['best'] == 0 and result['replay'] is None
        assert result['trials'][2]['reason'] == 'pose refused'


def test_other_group_and_reference():
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        src = _fixture(d)
        (d / 'groups.json').write_text(json.dumps(
            {'pair': GROUP, 'other': dict(GROUP, max_mm=None, min_mm=17.5)}), encoding='utf-8')
        result = _run(src, fail=True)
        assert result['trials'][1]['failed'] == ['other'] and result['replay'] is None
    with tempfile.TemporaryDirectory() as tmp:
        result = _run(_fixture(Path(tmp)), '--require-reference', fail=True)
        assert result['trials'][1]['reason'] == 'reference continuity unproven'


def test_tuning_obstacle():
    with tempfile.TemporaryDirectory() as tmp:
        src = _fixture(Path(tmp))
        # Close the short corridor beside the pair on both routing layers.
        text = src.read_text(encoding='utf-8').rstrip()[:-1] + """
          (zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (hatch edge 0.5)
            (keepout (tracks not_allowed) (vias not_allowed) (pads allowed)
            (copperpour allowed) (footprints allowed))
            (polygon (pts (xy 13 13) (xy 16 13) (xy 16 21) (xy 13 21))))
        )"""
        src.write_text(text, encoding='utf-8')
        result = _run(src, fail=True)
        assert not result['replay'] and all(not row['eligible'] for row in result['trials'])
        assert all('route_diff' in row['checks'] for row in result['trials'])


def test_placement_scope():
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        src = _fixture(d)
        (d / 'mechanical.json').write_text(json.dumps({'fixed': [
            {'ref': 'C1', 'x': 18, 'y': 15.6, 'reason': 'held by housing'}]}), encoding='utf-8')
        result = _run(src, fail=True)
        assert result['mechanical'] == ['C1'] and len(result['trials']) == 1
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        src = _fixture(d)
        text = src.read_text(encoding='utf-8').rstrip()[:-1] + '(net "OTHER")'
        for ref, x in [('R1', 8), ('R2', 25)]:
            text += f"""
              (footprint "t:PAD" (layer "F.Cu") (at {x} 7)
                (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))
                (pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu") (net "OTHER")))
            """
        # On the checker's glob channel, brackets must stay literal.
        spec = d / 'groups.json'
        groups = spec.read_text(encoding='utf-8')
        for prefix in ('DPA', 'DPB'):
            text = text.replace(prefix + '_', prefix + '[0]_')
            groups = groups.replace(prefix + '_', prefix + '[0]_')
        src.write_text(text + ')', encoding='utf-8')
        spec.write_text(groups, encoding='utf-8')
        log = d / 'manifest.sh'
        log.write_text('original', encoding='utf-8')
        env = dict(os.environ, REDO_MANIFEST=str(log), PLACEMENT_MANIFEST=str(log))
        result = _run(src, env=env)
        assert result['best'] == 1 and log.read_text(encoding='utf-8') == 'original'
        assert len([p for f in parse(result['trials'][1]['board']).footprints.values()
                    for p in f.pads if p.net_name == 'OTHER']) == 2


def test_deferred_leg():
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        src = _fixture(d)
        (d / 'groups.json').write_text(json.dumps(
            {'pair': dict(GROUP, max_mm=50, tolerance_mm=1.5)}), encoding='utf-8')
        result = _run(src, '--offset', '-5.5', '2')
        trial = result['trials'][-1]
        assert not trial['eligible'] and 'no verified coupled route' in trial['reason']


def test_duplicate_group():
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        src = _fixture(d)
        (d / 'groups.json').write_text(json.dumps(
            {'pair': GROUP, 'other': {'chains': [GROUP['chains'][0]] * 2}}), encoding='utf-8')
        check(PY + [TRIAL, src, d / 'trials', '--length-groups', d / 'groups.json',
                    '--group', 'pair', '--layers', 'F.Cu', 'B.Cu', '--track-width', '0.15',
                    '--diff-pair-gap', '0.25'], code=2, refuse='other: repeated chain')
        assert not (d / 'trials').exists()


if __name__ == '__main__':
    test_route_both_poses()
    test_named_chains()
    test_bad_named_chains()
    test_project_width_floor()
    test_lock_and_budget()
    test_other_group_and_reference()
    test_tuning_obstacle()
    test_placement_scope()
    test_deferred_leg()
    test_duplicate_group()
    print('ALL PASS')
