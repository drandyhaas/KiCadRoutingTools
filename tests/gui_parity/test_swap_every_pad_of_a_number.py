#!/usr/bin/env python3
"""A pin swap in the window moves every pad of a number, as in the file.

A part may have several pads of one number: a connector's shield, an exposed pad
in panes. A swap of two pins (a pair's polarity, a target) changes the nets of
all of them in the file (kicad_writer.swap_pad_nets_in_content). In the window
only the first of each number was changed; its twin kept the old net and stood on
the other net's track.

A connector with two pads "1" of net A and one pad "2" of net B, swapped on the
live board and in the file KiCad then reads: the same nets pad by pad.

    python3 -X utf8 tests/gui_parity/test_swap_every_pad_of_a_number.py
"""
import os
import sys
import tempfile
from types import SimpleNamespace

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))

FAILURES = []


def check(cond, what, detail=''):
    print(('  ok    %s' if cond else '  FAIL  %s  -- ' + str(detail)) % what)
    if not cond:
        FAILURES.append(what)


def nets(board):
    import pcbnew
    return {(p.GetNumber(), round(pcbnew.ToMM(p.GetPosition().x), 3)): p.GetNetname()
            for fp in board.GetFootprints() for p in fp.Pads()}


def main():
    try:
        import pcbnew
    except ImportError:
        import subprocess
        from kicad_exact_fill import find_kicad_python
        kpy = find_kicad_python()
        if kpy is None or os.path.realpath(kpy) == os.path.realpath(sys.executable):
            print('SKIP: no python with pcbnew found')
            return 77
        return subprocess.run([kpy, '-X', 'utf8', os.path.abspath(__file__)]).returncode
    for p in ('', 'py_placer', 'py_tools'):
        sys.path.insert(0, os.path.join(REPO, p))
    from kicad_routing_plugin.board_swaps import _swap_pad_nets
    from kicad_writer import swap_pad_nets_in_content

    with tempfile.TemporaryDirectory(prefix='swap_twins_') as d:
        path, written = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'written.kicad_pcb')
        board = pcbnew.NewBoard(path)
        net = {}
        for name in 'AB':
            net[name] = pcbnew.NETINFO_ITEM(board, name)
            board.Add(net[name])
        fp = pcbnew.FOOTPRINT(board)
        fp.SetReference('J1')
        for x, number, name in ((0, '1', 'A'), (2, '2', 'B'), (4, '1', 'A'), (6, '3', None)):
            pad = pcbnew.PAD(fp)
            pad.SetNumber(number)
            pad.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
            pad.SetLayerSet(pcbnew.PAD.SMDMask())
            pad.SetSize(pcbnew.VECTOR2I_MM(1, 1))
            pad.SetPosition(pcbnew.VECTOR2I_MM(100 + x, 100))
            if name:
                pad.SetNet(net[name])
            fp.Add(pad)
        board.Add(fp)
        pcbnew.SaveBoard(path, board)
        one, two = (SimpleNamespace(component_ref='J1', pad_number=n) for n in '12')
        want = {('1', 100.0): 'B', ('2', 102.0): 'A', ('1', 104.0): 'B', ('3', 106.0): ''}

        with open(written, 'w', encoding='utf-8') as f:
            f.write(swap_pad_nets_in_content(open(path, encoding='utf-8').read(), one, two))
        check(nets(pcbnew.LoadBoard(written)) == want, 'in the file: both pads "1" on B, pad "2" on A', nets(pcbnew.LoadBoard(written)))
        board = pcbnew.LoadBoard(path)
        check(_swap_pad_nets(board, one, two) and nets(board) == want, 'on the live board: the same', nets(board))
        before = nets(board)
        check(not _swap_pad_nets(board, one, SimpleNamespace(component_ref='J1', pad_number='3')) and nets(board) == before,
              'a pad without a net: said, and nothing changes', nets(board))
    print(f'{len(FAILURES)} failure(s)')
    return 1 if FAILURES else 0


if __name__ == '__main__':
    sys.exit(main())
