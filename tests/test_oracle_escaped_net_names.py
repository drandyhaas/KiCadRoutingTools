#!/usr/bin/env python3
"""KiCad's "this net is open" is matched to the net, however the net is spelled.

A net named after a pin function keeps the function's slash as `{slash}` in the
board file, apart from the slash of a sheet; KiCad's report prints both as `/`.
The report's names were compared with the file's, so an open net with such a
name was no net of the board: check_connected called the board connected and the
oracle repaired nothing.

kicad-cli's report is canned, so no KiCad is needed.

    python3 tests/test_oracle_escaped_net_names.py
"""
import json
import os
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

# (the net as the board has it, as the report prints it)
NETS = [('Net-(U1-PA0{slash}ADC)', 'Net-(U1-PA0/ADC)'),
        ('/top/D{slash}Q "x" \\ y', '/top/D/Q "x" \\ y'),
        ('/top/plain', '/top/plain')]


def main():
    import kicad_oracle as ko
    from kicad_parser import parse_kicad_pcb
    quoted = [n.replace('\\', '\\\\').replace('"', '\\"') for n, _p in NETS]
    board = '(kicad_pcb\n\t(version 20260206)\n\t(generator "pcbnew")\n' + ''.join(
        f'\t(segment\n\t\t(start 1 {i})\n\t\t(end 2 {i})\n\t\t(width 0.2)\n\t\t(layer "F.Cu")\n\t\t(net "{q}")\n'
        f'\t\t(uuid "00000000-0000-0000-0000-00000000000{i}")\n\t)\n' for i, q in enumerate(quoted)) + ')\n'
    report = {'unconnected_items': [{'items': [
        {'description': f'Track [{p}] on F.Cu, length 1 mm', 'pos': {'x': x, 'y': i}} for x in (1, 9)]}
        for i, (_n, p) in enumerate(NETS)]}

    def cli(argv, **_k):
        with open(argv[argv.index('-o') + 1], 'w', encoding='utf-8') as f:
            json.dump(report, f)
        return SimpleNamespace(returncode=0, stdout='', stderr='')
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(board)
        nets = {n.name for n in parse_kicad_pcb(path).nets.values()}
        assert {n for n, _p in NETS} <= nets, f'the board has {nets}'
        real, subprocess.run = subprocess.run, cli
        try:
            got = [link[0] for link in ko.kicad_unconnected(path, 'kicad-cli') or ()]
        finally:
            subprocess.run = real
    want = [n for n, _p in NETS]
    assert got == want, f'{got}\nwant {want}'
    print(f'PASS: {len(got)} open nets, each by the name the board has')


if __name__ == '__main__':
    main()
