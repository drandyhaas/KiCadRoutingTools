"""#2184. Probe only an allowed cut member and keep the original flow verdict."""
import json
import math
import os
from pathlib import Path
import shlex
import sys
import tempfile

import test_1817_escape_flow as grid_test
from run_utils import check, tool


def _probe(src, *flags, via=0.6, ref='C1'):
    before = src.read_bytes()
    log = src.parent / 'manifest.sh'
    env = dict(os.environ, REDO_MANIFEST=str(log), PLACEMENT_MANIFEST=str(log))
    cmd = [sys.executable, tool('check_reachability.py'), src, '--part', 'U2',
           '--track', '0.2', '--clearance', '0.2', '--via', via, '--try-move', ref,
           '--json', *flags]
    result = check(cmd, code=1, refuse='"deficit": 1', env=env)
    assert src.read_bytes() == before and not log.exists()
    return json.loads(result.stdout)['relief']


def test_recovery():
    with tempfile.TemporaryDirectory(prefix='probe move ') as tmp:
        src = Path(grid_test.grid(str(Path(tmp) / 'grid.kicad_pcb'), cap=True))
        # A different net has no copper yet. It should not veto routing U2.
        text = src.read_text(encoding='utf-8').replace('  (net 0 "")',
                                                       '  (net 0 "") (net 11 "OTHER")')
        # check_connected reads globs. Every bus member must be selected literally.
        for k in range(1, 10):
            text = text.replace(f'"G{k}"', f'"G[{k}]"')
        parts = ''.join(f'''
  (footprint "t:PAD" (layer "F.Cu") (at {x} 23)
    (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu") (net 11 "OTHER")))
''' for ref, x in [('R1', 8), ('R2', 25)])
        src.write_text(text.rstrip()[:-1] + parts + ')', encoding='utf-8')
        occupied = src.with_name('grid-relief-1.kicad_pro')
        occupied.write_text('{}', encoding='utf-8')
        before = src.read_bytes()
        reply = _probe(src, '--offset', '0.3', '0', '--offset', '0.8', '0',
                       '--retry-fanout', 'bga')
        good, bad = reply['trials']
        assert bad['offset_mm'] == [0.3, 0] and bad['after'] == 1
        assert bad['reason'] == 'no capacity recovered'
        assert reply['best'] == good and good['recovered'] == ['G[5]']
        assert good['after'] == 0 and not good['introduced']
        assert good['retry']['verified'], good['retry']
        vip = good['retry']['via_in_pad']
        assert 'U2.5' in vip['sites'] and 'Type VII' in vip['note']
        cmd = shlex.split(good['replay'])
        out = Path(cmd[3])
        assert out == Path(tmp).absolute() / 'grid-relief-2.kicad_pcb' and not out.exists()
        # The replay must not depend on the caller's working directory.
        check([sys.executable, *cmd[1:]], accept=True, cwd=tmp)
        assert grid_test.parse_kicad_pcb(str(out)).footprints['C1'].x == 10.8
        assert src.read_bytes() == before


def test_project_width_floor():
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(grid_test.grid(str(Path(tmp) / 'grid.kicad_pcb'), cap=True))
        # Both the fanout and routing steps must keep this floor above 0.2 mm.
        rules = {'min_track_width': 0.25, 'min_clearance': 0.2}
        src.with_suffix('.kicad_pro').write_text(json.dumps(
            {'board': {'design_settings': {'rules': rules}}}), encoding='utf-8')
        reply = _probe(src, '--offset', '0.8', '0', '--retry-fanout', 'bga')
        trial, = reply['trials']
        assert trial['after'] == 0 and reply['best'] is None
        retry = trial['retry']
        assert not retry['verified'] and retry['drc_exit'] == 1
        assert retry['connected_exit'] == retry['routed_only_exit'] == 0


def test_no_move():
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        src = Path(grid_test.grid(str(d / 'grid.kicad_pcb'), cap=True))
        assert 'no permitted' in _probe(src, ref='X2')['reason']
        (d / 'mechanical.json').write_text(json.dumps({'fixed': [
            {'ref': 'C1', 'x': 10, 'y': 10, 'reason': 'aligned'}]}), encoding='utf-8')
        assert 'mechanically' in _probe(src)['reason']
        (d / 'mechanical.json').unlink()
        src.write_text(src.read_text(encoding='utf-8').replace(
            '(layer "B.Cu") (at 10 10)', '(layer "B.Cu") (locked yes) (at 10 10)'),
            encoding='utf-8')
        assert 'locked' in _probe(src)['reason']
        bare = Path(grid_test.grid(str(d / 'bare.kicad_pcb')))
        assert 'itself' in _probe(bare, via=1.0)['reason']


def test_neighbor():
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(grid_test.grid(str(Path(tmp) / 'grid.kicad_pcb'), cap=True))
        text = src.read_text(encoding='utf-8')
        # A second grid occupies the proposed destination, 2.4 mm to the right.
        parts = text[text.index('  (footprint "t:GRID"'):text.index('  (footprint "t:CAP"')]
        parts = parts.replace('"U2"', '"U3"').replace('"X2"', '"X3"')
        parts = parts.replace('(at 10 10)', '(at 12.4 10)').replace('(at 30 5)', '(at 30 17)')
        for k in range(1, 10):
            parts = parts.replace(f'(net {k} "G{k}")', f'(net {k+10} "H{k}")')
            text = text.replace('  (net 10 ', f'  (net {k+10} "H{k}")\n  (net 10 ')
        src.write_text(text.rstrip()[:-1] + parts + ')', encoding='utf-8')
        result = _probe(src, '--offset', '2.4', '0')
        trial, = result['trials']
        assert result['best'] is None and trial['recovered'] == ['G5'], trial
        assert trial['neighbors']['U3']['introduced'] == ['H5']
        assert 'moves the deficit' in trial['reason']


def test_blocker_summary():
    from placement.escape_relief import _blocker_summary
    blockers = [
        {'pad': 'U1.2', 'blockers': {'via PWR(1)': 1,
                                    "the pad-to-via stub's path (via PWR(1))": 3}},
        {'pad': 'U1.1', 'blockers': {'via PWR(1)': 1, 'track SIG': 6}},
        {'pad': 'U1.3', 'blockers': {'board edge': 2, "the pad-to-via stub's path": 1}}]
    rows = _blocker_summary(blockers)
    assert rows == [
        {'blocker': 'via PWR(1)', 'pads': ['U1.1', 'U1.2'], 'sites': 5, 'stub_sites': 3},
        {'blocker': 'track SIG', 'pads': ['U1.1'], 'sites': 6, 'stub_sites': 0},
        {'blocker': 'board edge', 'pads': ['U1.3'], 'sites': 2, 'stub_sites': 0},
        {'blocker': "the pad-to-via stub's path", 'pads': ['U1.3'], 'sites': 1, 'stub_sites': 1}]
    assert rows == _blocker_summary(reversed(blockers))
    assert _blocker_summary([]) == []


def test_route_order():
    import test_1981_dropped_via_site_named as site
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        bare, out, blocked = [str(d / (n + '.kicad_pcb')) for n in ('bare', 'out', 'blocked')]
        site.strip_part_copper(bare)
        pcb = grid_test.parse_kicad_pcb(bare)
        fp = pcb.footprints[site.PART]
        pins = sorted((p for p in fp.pads if p.net_id and p.net_name != 'GND'
                       and max(p.size_x, p.size_y) < 1.0
                       and any(q.component_ref != site.PART for q in pcb.nets[p.net_id].pads)),
                      key=lambda p: int(p.pad_number) if p.pad_number.isdigit() else 0)
        pad, other = pins[0], pins[-1]
        site.fanout(bare, pad.net_name, out)
        via, = [v for v in grid_test.parse_kicad_pcb(out).vias if v.net_id == pad.net_id]
        dx, dy = via.x - pad.global_x, via.y - pad.global_y
        norm = math.hypot(dx, dy)
        dx, dy = dx / norm * 0.1, dy / norm * 0.1
        site.add_track(bare, blocked, via.x - dy, via.y + dx, via.x + dy, via.y - dx,
                       other.net_id, fp.layer)
        r = check([sys.executable, tool('check_reachability.py'), blocked, '--part', site.PART,
                   '--retry-fanout', 'qfn', '--json'], accept=True)
        doc = json.loads(r.stdout)['relief']
        assert doc['best'] is None and not doc['trials']
        assert f'track {other.net_name}' in str(doc['fanout']['dropped_blockers']), doc
        rows = doc['fanout']['blocker_summary']
        assert any(row['blocker'] == f'track {other.net_name}' and
                   f'{site.PART}.{pad.pad_number}' in row['pads'] for row in rows), rows
        text = check([sys.executable, tool('check_reachability.py'), blocked, '--part',
                      site.PART, '--retry-fanout', 'qfn'], accept=True).stdout
        assert 'Fanout on a copy' in text and f'track {other.net_name}' in text
        assert 'nets escaped' in text and 'site(s)' in text and 'No move suggested' in text


if __name__ == '__main__':
    test_recovery()
    test_project_width_floor()
    test_no_move()
    test_neighbor()
    test_blocker_summary()
    test_route_order()
    print('ALL PASS')
