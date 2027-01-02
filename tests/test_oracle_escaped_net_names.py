#!/usr/bin/env python3
"""An open net is matched to the board's, however it is spelled.

A net named after a pin function keeps the function's slash as `{slash}` in the
board file, apart from the slash of a sheet; KiCad's report prints both as `/`.
Names compared with the file's in that spelling were no nets of the board:
check_connected called the board connected and the oracle repaired nothing. So
the links (board_check.links) name a net as the file does, and the check's
report (board_check.board_check) as KiCad's.

    python3 tests/test_oracle_escaped_net_names.py
"""
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

# (the net as the board has it, as the report prints it)
NETS = [('/top/D{slash}Q "x" \\ y', '/top/D/Q "x" \\ y'),
        ('/top/plain', '/top/plain'),
        ('Net-(U1-PA0{slash}ADC)', 'Net-(U1-PA0/ADC)')]


def main():
    from board_check import board_check, links
    from kicad_parser import parse_kicad_pcb
    quoted = [n.replace('\\', '\\\\').replace('"', '\\"') for n, _p in NETS]
    board = ('(kicad_pcb\n\t(version 20260206)\n\t(generator "pcbnew")\n\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n' + ''.join(
        f'\t(segment\n\t\t(start {x} {i})\n\t\t(end {x + 1} {i})\n\t\t(width 0.2)\n\t\t(layer "F.Cu")\n\t\t(net "{q}")\n'
        f'\t\t(uuid "00000000-0000-0000-0000-00000000000{2 * i + x // 8}")\n\t)\n' for i, q in enumerate(quoted) for x in (1, 9)) + ')\n')
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(board)
        nets = {n.name for n in parse_kicad_pcb(path).nets.values()}
        assert {n for n, _p in NETS} <= nets, f'the board has {nets}'
        got = sorted(link[0] for link in links(path, refill=False))
        said = sorted(i['description'].split('[', 1)[1].split('] on', 1)[0] for v in board_check(path, refill=False)['unconnected_items'] for i in v['items'][:1])
    assert got == [n for n, _p in NETS], got
    assert said == sorted(p for _n, p in NETS), said
    print(f'PASS: {len(got)} open nets, each by the name the board has, and by KiCad\'s in the report')


if __name__ == '__main__':
    main()
