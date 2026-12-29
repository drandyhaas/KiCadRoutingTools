#!/usr/bin/env python3
"""The plane repair writes every track it laid.

A ground pour is cut by a ring of another net's track with a via in it every
millimetre, too near each other for a track of the strap's width. The strap
between the two pieces finds no way through, and the repair's last word, the
net routed as an ordinary one, does. The repair counted
straps and tapped pads before it wrote its file, found neither, and copied the
input: the join it had just reported was in no file.

    python3 tests/test_repair_writes_every_join.py
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in ('py_router', 'py_tools', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, p))


def main():
    from kicad_parser import parse_kicad_pcb
    from repair_planes import repair_planes
    from test_plane_tap_transaction import FULL, write_board
    ring = [(8, 8, 12, 8), (12, 8, 12, 12), (12, 12, 8, 12), (8, 12, 8, 8)]
    with tempfile.TemporaryDirectory() as d:
        src, dst, log = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'out.kicad_pcb'), io.StringIO()
        write_board(src, [('P', 10, 10, 'G', 'th', 1.0, 1.0), ('Y', 4, 4, 'G', 'th', 1.0, 1.0),
                          ('Z', 16, 4, 'G', 'th', 1.0, 1.0), ('S1', 8, 8, 'S', 'B.Cu', .3, .3),
                          ('S2', 12, 12, 'S', 'B.Cu', .3, .3)], [('G', 'B.Cu', FULL)],
                    [(*r, 'S', 'B.Cu') for r in ring])
        with contextlib.redirect_stdout(log):
            net = {n.name: i for i, n in parse_kicad_pcb(src).nets.items()}
            text = open(src, encoding='utf-8').read().rstrip()
            with open(src, 'w', encoding='utf-8') as f:
                f.write(text[:-1] + ''.join(
                    f'\\t(via (at {x} {y}) (size 0.6) (drill 0.2) (layers "F.Cu" "B.Cu") (net {net["S"]}))\\n'
                    for k in range(4) for x, y in ((8 + k, 8), (12, 8 + k), (12 - k, 12), (8, 12 - k))) + ')\\n')
            board = parse_kicad_pcb(src)
            repair_planes(src, dst, ['G'], ['B.Cu'], track_width=.2, clearance=.15, via_size=.4, via_drill=.2,
                          hole_to_hole_clearance=.2, board_edge_clearance=.3, routing_layers=['F.Cu', 'B.Cu'],
                          net_track_widths={}, pcb_data=board)
            written = parse_kicad_pcb(dst)
        laid = sum(1 for s in board.segments if s.net_id == net['G'])
        found = sum(1 for s in written.segments if written.nets[s.net_id].name == 'G')
        said = log.getvalue()
    assert 'net now fully connected' in said and laid, 'the fixture must need the last word:\\n' + said[-2500:]
    assert found == laid, f'{laid} track(s) of the join on the board, {found} in the file'
    print(f'PASS: the {laid} tracks of the join are in the file')


if __name__ == '__main__':
    main()
