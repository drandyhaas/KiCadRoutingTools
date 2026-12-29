#!/usr/bin/env python3
"""autoroute.py --same-net-pad-clearance (#581): recorded in the run's working
copy, so every step keeps its vias off same-net pads; the input is never written.

The record is made with and without a .kicad_pro, -1 lifts a recorded value for
the run, and a value the record cannot hold is refused. The last test routes a
board that gets vias in pads by default, with and without the option.

    python3 tests/test_581_autoroute_same_net_pad_clearance.py [--quick]
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for sub in ('rust_router', 'py_tools', 'py_router', ''):
    sys.path.insert(0, os.path.join(ROOT, sub))

from autoroute import record_same_net_pad_clearance          # noqa: E402
from kicad_parser import parse_kicad_pcb                      # noqa: E402
from protected_nets import (persist_same_net_pad_clearance,   # noqa: E402
                            read_same_net_pad_clearance)

SCRIPT = os.path.join(ROOT, 'py_router', 'autoroute.py')
BOARD = os.path.join(ROOT, 'kicad_files', 'esp_prog.kicad_pcb')
PROJECT = '{\n  "board": {"design_settings": {"rules": {}}}\n}\n'


def _read(path):
    with open(path, 'rb') as f:
        return f.read()


def _stage(folder, project=True):
    """A copy of BOARD in FOLDER; its board and project paths."""
    pcb = os.path.join(folder, 'in.kicad_pcb')
    with open(pcb, 'wb') as f:
        f.write(_read(BOARD))
    pro = os.path.join(folder, 'in.kicad_pro')
    if project:
        with open(pro, 'w', encoding='utf-8') as f:
            f.write(PROJECT)
    return pcb, pro


def test_recorded_with_and_without_a_project():
    for project in (True, False):
        with tempfile.TemporaryDirectory() as d:
            pcb, pro = _stage(d, project)
            assert record_same_net_pad_clearance(pcb, 0.1)
            assert read_same_net_pad_clearance(pro) == 0.1
            assert os.path.exists(pro) == project, 'no project is created'
            assert len(parse_kicad_pcb(pcb).pads_by_net) == \
                len(parse_kicad_pcb(BOARD).pads_by_net)


def test_minus_one_lifts_a_recorded_value():
    with tempfile.TemporaryDirectory() as d:
        pcb, pro = _stage(d)
        persist_same_net_pad_clearance(pro, 0.2)
        assert read_same_net_pad_clearance(pro) == 0.2
        assert record_same_net_pad_clearance(pcb, -1.0)
        assert read_same_net_pad_clearance(pro) == -1.0
    with tempfile.TemporaryDirectory() as d:
        pcb, pro = _stage(d, project=False)
        assert record_same_net_pad_clearance(pcb, 0.2)
        assert record_same_net_pad_clearance(pcb, -1.0)
        assert read_same_net_pad_clearance(pro) == -1.0


def test_minus_one_without_a_record_writes_nothing():
    with tempfile.TemporaryDirectory() as d:
        pcb, pro = _stage(d)
        before = _read(pcb), _read(pro)
        assert record_same_net_pad_clearance(pcb, -1.0)
        assert (_read(pcb), _read(pro)) == before


def _autoroute(pcb, out, *args):
    return subprocess.run([sys.executable, '-X', 'utf8', SCRIPT, pcb, out, *args],
                          capture_output=True, text=True, encoding='utf-8')


def test_a_value_the_record_cannot_hold_is_refused():
    with tempfile.TemporaryDirectory() as d:
        pcb, _pro = _stage(d)
        out = os.path.join(d, 'out.kicad_pcb')
        for value in ('0', '-0.1', 'nan', 'inf'):
            r = _autoroute(pcb, out, f'--same-net-pad-clearance={value}')
            assert r.returncode == 2 and 'via-in-pad' in r.stderr, (value, r.stderr)
            assert not os.path.exists(out)


def _vias_in_pads(path):
    """Vias whose barrel reaches an SMD pad or a paste opening of their own net
    -- what the FAB NOTE counts."""
    from fab_notes import via_in_pad_sites, via_paste_sites
    pcb = parse_kicad_pcb(path)
    return len({id(v) for v, _pad in via_in_pad_sites(pcb.vias, pcb.pads_by_net)} |
               {id(v) for v, _ap, _pen in via_paste_sites(pcb.vias, pcb)})


def test_the_option_keeps_vias_out_of_pads():
    with tempfile.TemporaryDirectory() as d:
        pcb, pro = _stage(d)
        before = _read(pcb), _read(pro)
        counts = {}
        for name, args in (('default', ()), ('kept out', ('--same-net-pad-clearance', '0.1'))):
            out = os.path.join(d, name.replace(' ', '_') + '.kicad_pcb')
            r = _autoroute(pcb, out, *args)
            line = [s for s in r.stdout.splitlines() if s.startswith('AUTOROUTE_SUMMARY: ')][-1]
            summary = json.loads(line.split(': ', 1)[1])
            counts[name] = _vias_in_pads(out)
            print(f"{name}: {counts[name]} vias in pads, {summary['open']} open, "
                  f"{summary['drc']} DRC")
            assert r.returncode == 0 and summary['open'] == 0, r.stdout[-2000:]
            assert (_read(pcb), _read(pro)) == before, 'the input was written'
        assert counts['default'] > 0 and counts['kept out'] == 0, counts


if __name__ == '__main__':
    quick = '--quick' in sys.argv
    for name, fn in list(globals().items()):
        if name.startswith('test_') and not (quick and 'keeps_vias' in name):
            fn()
            print('ok', name)
