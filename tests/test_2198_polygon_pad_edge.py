"""#2198. Certify the clean chamfer and reject a near-identical failing one."""
import json
from pathlib import Path
import sys
import tempfile

from run_utils import check, tool

ROOT = Path(__file__).resolve().parents[1]
LINE = '(gr_line (start 5 {y}) (end {x} 25) (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))'


def _fixture(d, x=15.45, y=14.55, extra=''):
    text = (ROOT / 'kicad_files/cap_chain.kicad_pcb').read_text(encoding='utf-8')
    text = text.replace('(start 5 25)', f'(start 5 {y})').replace('(end 5 25)', f'(end {x} 25)')
    src = Path(d) / 'in.kicad_pcb'
    src.write_text(text.rstrip()[:-1] + LINE.format(x=x, y=y) + extra + ')', encoding='utf-8')
    return src


def _trial(src, *flags, ok=False):
    out = src.with_name('out.kicad_pcb')
    result = check([sys.executable, tool('place_pose.py'), src, out, '--strict-legal',
                    '--board-edge-clearance', '0.5', 'set', 'C1', '18', '12', *flags],
                   **({'accept': True} if ok else {'code': 4}))
    assert out.exists() == ok
    return next(json.loads(l.split(': ', 1)[1])['pad_edge_after']
                for l in result.stdout.splitlines() if l.startswith('JSON_SUMMARY: '))


def test_chamfer():
    with tempfile.TemporaryDirectory() as d:
        result = _trial(_fixture(d), ok=True)
        assert result['complete'] and result['measured_pads'] == 8
        assert result['closest']['pad_ref'] == 'J1.2'
        assert 0.07 < result['closest']['margin_mm'] < 0.08
        assert result['coarse_outline']['count'] == 1
    with tempfile.TemporaryDirectory() as d:
        result = _trial(_fixture(d, 15.6, 14.4))
        finding, = result['findings']
        assert result['complete'] and finding['pad_ref'] == 'J1.2'
        assert abs(finding['gap_mm'] - 0.4652) < 0.0001, finding


def test_cutout_and_unsupported():
    with tempfile.TemporaryDirectory() as d:
        slot = '(gr_rect (start 18.9 11.6) (end 19.2 12.4) (layer "Edge.Cuts"))'
        result = _trial(_fixture(d, extra=slot), '--rot', '45')
        assert result['complete'] and any(r['pad_ref'].startswith('C1.') for r in result['findings'])
    for item in ('(gr_line (start 11 11) (end 12 12) (layer "Edge.Cuts"))',
                 '(gr_circle (center 11 11) (end 12 11) (layer "Edge.Cuts"))',
                 '(gr_rect (start 18.9 11.6) (end 19.2 12.4) (layer Edge.Cuts))',
                 '(footprint "lib:slot" (layer "F.Cu") (at 19.2 12)'
                 ' (property "Reference" "Q1" (at 0 0) (layer "F.SilkS"))'
                 ' (pad "" np_thru_hole oval (at 0 0) (size 0.2 1.0)'
                 ' (drill oval 0.2 1.0) (layers "*.Cu" "*.Mask")))',
                 LINE.format(x=15.45, y=14.55)):
        with tempfile.TemporaryDirectory() as d:
            result = _trial(_fixture(d, extra=item))
            assert not result['complete'] and result['unmeasured']


if __name__ == '__main__':
    test_chamfer()
    test_cutout_and_unsupported()
    print('ALL PASS')
