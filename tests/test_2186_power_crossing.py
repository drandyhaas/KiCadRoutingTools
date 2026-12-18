"""#2186. Two connected routes through the same endpoints can give different drops."""
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile

import test_2069_power_drop_fill_gap as t
from run_utils import check, tool

sys.path.insert(0, str(Path(t.ROOT) / 'py_tools'))
from trial_power_crossing import measure, _loads, _regressions


def _model(amps=1):
    return {'VDD': {'sources': ['C1.1'], 'loads': dict(t.LOADS, **{'U3.1': amps}),
                    'max_drop_mv': 2.0}}


def _board(d, x=None, endpoints=False):
    b = d / 'power.kicad_pcb'
    src = Path(t.BOARD).read_text(encoding='utf-8').replace(t.SEG, t.SPLIT)
    src = src.replace('(net 0 "")', '(net 0 "") (net 2 "SIG")', 1)
    extra = ''
    if endpoints:
        for ref, py in [('J1', 5.8), ('J2', 14)]:
            extra += f"""
  (footprint "T:SIG" (layer "F.Cu") (at 10 {py})
    (property "Reference" "{ref}" (at 0 -2 0) (layer "F.SilkS") (effects (font (size 1 1))))
    (pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu" "F.Paste" "F.Mask") (net 2 "SIG")))
"""
    if x is not None:
        extra += (f'  (segment (start {x} 5.6) (end {x} 12.5) (width 0.2) '
                  '(layer "F.Cu") (net 2))\n')
    b.write_text(src.replace('  (gr_rect', t._zone(1.0) + extra + '  (gr_rect'), encoding='utf-8')
    shutil.copy(t.PRO, b.with_suffix('.kicad_pro'))
    return b


def test_recompute():
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        for mesh in (0.25, 0.125):
            rows = []
            for x in (None, 10, 24, 10):
                r = measure(_board(d, x), _model(), mesh)['rails']['VDD']
                assert r['solve']['complete'] and r['worst_load'] == 'U3.1'
                assert {u['pad'] for u in r['solve']['loads']} == set(t.LOADS)
                rows.append(r)
            assert [r['status'] for r in rows] == ['pass', 'fail', 'pass', 'fail']
            assert rows[1]['drop_mv'] == rows[3]['drop_mv'] > 2.2
            assert rows[2]['drop_mv'] < 1.6
            lighter = measure(d / 'power.kicad_pcb', _model(0.25), mesh)
            assert lighter['rails']['VDD']['drop_mv'] < rows[1]['drop_mv']


def test_checked_retry():
    with tempfile.TemporaryDirectory(prefix='power crossing ') as tmp:
        d = Path(tmp)
        b = _board(d, endpoints=True)
        # A bus net, unrelated bare pads and a no-net via must be harmless.
        text = b.read_text(encoding='utf-8').replace('"SIG"', '"!SIG[0]"')
        text = text.replace('(net 0 "")', '(net 3 "OTHER")', 1)
        extra = '(via (at 26 16) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 0))'
        for ref, x in [('R1', 8), ('R2', 25)]:
            extra += f"""
  (footprint "T:PAD" (layer "F.Cu") (at {x} 17)
    (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu") (net 3 "OTHER")))
"""
        b.write_text(text.replace('  (gr_rect', extra + '  (gr_rect'), encoding='utf-8')
        pro = b.with_suffix('.kicad_pro')
        before = b.read_bytes(), pro.read_bytes()
        loads = d / 'loads.json'
        loads.write_text(json.dumps({'nets': _model()}), encoding='utf-8')
        dest = d / 'trials'
        cmd = [sys.executable, tool('trial_power_crossing.py'), b, dest,
               '--loads', loads, '--signal', '!SIG[0]', '--layers', 'F.Cu', 'B.Cu',
               '--track-width', '0.2', '--via-size', '0.6', '--via-drill', '0.3',
               '--same-net-pad-clearance', '0.1']
        log = d / 'manifest.sh'
        check(cmd, accept=True, env=dict(os.environ, REDO_MANIFEST=str(log)))
        assert (b.read_bytes(), pro.read_bytes()) == before and not log.exists()
        report = json.loads((dest / 'report.json').read_text(encoding='utf-8'))
        assert report['solves'] == 3 and report['power']['rails']['VDD']['status'] == 'pass'
        direct, retry = report['trials']
        assert all(r['connected'] and r['drc'] and r['elapsed_seconds'] > 0
                   for r in (direct, retry))
        assert not direct['eligible'] and direct['drop_increase_mv']['VDD'] > 0.5
        assert retry['eligible'] and retry['rails']['VDD']['margin_mv'] > 0.3
        assert retry['signal_vias'] > direct['signal_vias']
        assert retry['avoid_layers'] == ['F.Cu'] and report['selected'] == retry['board']
        check(cmd, code=2, refuse='trial directory already exists')
        # A passing drop must not excuse a violation of the project's width floor.
        loose = _model()
        loose['VDD']['max_drop_mv'] = 3.0
        loads.write_text(json.dumps({'nets': loose}), encoding='utf-8')
        cmd[3] = d / 'thin'
        cmd[cmd.index('--track-width') + 1] = '0.15'
        check(cmd, code=4, refuse='direct route failed DRC or connectivity')
        thin = json.loads((cmd[3] / 'report.json').read_text(encoding='utf-8'))
        assert not thin['selected'] and not thin['trials'][0]['drc']
        assert thin['trials'][0]['connected'] and thin['trials'][0]['rails']['VDD']['status'] == 'pass'
        model = _model()
        model['VDD']['loads']['MISSING.1'] = 1.0
        loads.write_text(json.dumps({'nets': model}), encoding='utf-8')
        cmd[3] = d / 'missing'
        check(cmd, code=4, refuse='power stage already failed or unresolved')
        assert not (d / 'missing/direct.kicad_pcb').exists()


def test_solid_override():
    with tempfile.TemporaryDirectory() as tmp:
        board = _board(Path(tmp))
        dru = board.with_suffix('.kicad_dru')

        def result():
            return measure(board, _model(), 0.25)['rails']['VDD']

        control = result()
        assert control['status'] == 'pass'
        solid = """(version 1)
(rule "connector" (condition "A.NetName == 'GND' && A.memberOfFootprint('C1')")
  (constraint zone_connection solid))
"""
        dru.write_text(solid + '# (constraint zone_connection thermal)\n', encoding='utf-8')
        assert result() == control
        # A solid override cannot change an already solid connection, even
        # on the watched net. An additional override can still invalidate it.
        dru.write_text(solid.replace('GND', 'VDD'), encoding='utf-8')
        assert result() == control
        for clause in ('thermal_reliefs', 'thermal', 'none', 'solid thermal', '(min 1)', 'solid'):
            rule = f'(rule "last" (constraint zone_connection {clause}))'
            if clause == 'solid':
                rule = rule[:-1]  # malformed rule container
            dru.write_text(solid + rule, encoding='utf-8')
            row = result()
            assert row['status'] == 'unresolved' and 'custom' in row['reason']
        dru.write_text(solid, encoding='utf-8')
        board.write_text(board.read_text(encoding='utf-8').replace(
            'connect_pads yes', 'connect_pads'), encoding='utf-8')
        assert result()['status'] == 'unresolved'


def test_no_fill_or_other_rail_regression():
    r = measure(t.BOARD, _model(), 0.25)['rails']['VDD']
    assert r['status'] == 'unresolved'
    with tempfile.TemporaryDirectory() as tmp:
        b = _board(Path(tmp))
        src = b.read_text(encoding='utf-8')
        for old, new, reason in [
                ('connect_pads yes', 'connect_pads', 'solid'),
                ('(at 20 8)', '(at 20 8) (zone_connect 1)', 'solid'),
                ('(size 1 1) (layers', '(size 1 1) (zone_connect 0) (layers', 'solid'),
                ('(fill yes', '(fill yes (mode hatch) (hatch_thickness 0.3) (hatch_gap 1.5)', 'hatch')]:
            b.write_text(src.replace(old, new), encoding='utf-8')
            r = measure(b, _model(), 0.25)['rails']['VDD']
            assert r['status'] == 'unresolved' and reason in r['reason']
        b.write_text(src, encoding='utf-8')
        b.with_suffix('.kicad_dru').write_text(
            '(version 1) (rule "override" (constraint zone_connection thermal))', encoding='utf-8')
        r = measure(b, _model(), 0.25)['rails']['VDD']
        assert r['status'] == 'unresolved' and 'custom' in r['reason']
        loads = b.with_suffix('.json')
        loads.write_text(json.dumps({'nets': {'VDD': {'sources': ['C1.1'],
                                                       'loads': t.LOADS}}}), encoding='utf-8')
        try:
            _loads(loads)
        except ValueError as ex:
            assert 'max_drop_mv' in str(ex)
        else:
            raise AssertionError('missing budget was accepted')
    before = {'VDD': {'drop_mv': 2.2}, 'other': {'drop_mv': 0.2}}
    after = {'VDD': {'drop_mv': 1.5, 'status': 'pass'}, 'other': {'drop_mv': 0.3, 'status': 'pass'}}
    assert _regressions(before, after) == ['other']
    after['other'].update(status='fail', drop_mv=0.1, over=1)
    assert _regressions(before, after) == ['other']


if __name__ == '__main__':
    test_recompute()
    test_checked_retry()
    test_solid_override()
    test_no_fill_or_other_rail_regression()
    print('ALL PASS')
