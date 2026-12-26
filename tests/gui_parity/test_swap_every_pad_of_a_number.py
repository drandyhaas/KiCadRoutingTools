#!/usr/bin/env python3
"""A pin swap in the window moves every pad of a number, as in the file.

A part may have several pads of one number: a connector's shield, an exposed pad
in panes. A swap of two pins (a pair's polarity, a target) changes the nets of
all of them in the file (kicad_writer.swap_pad_nets_in_content). In the window
only the first of each number was changed; its twin kept the old net and stood on
the other net's track.

A connector with two pads "1" of net A and one pad "2" of net B, swapped on the
live board and in the file KiCad then reads: the same nets pad by pad.

ipc-migration: the swap is kicad_ipc_adapter.apply_routing_results', the live
board the stand-in of fake_ipc_board.py or, in the api-server lane, a REAL
KiCad 11.

    python3 -X utf8 tests/gui_parity/test_swap_every_pad_of_a_number.py
"""
import contextlib
import io
import os
import sys
import tempfile
import uuid

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), HERE]

FAILURES = []


def check(cond, what, detail=''):
    print(('  ok    %s' if cond else '  FAIL  %s  -- ' + str(detail)) % what)
    if not cond:
        FAILURES.append(what)


def board_text():
    pads = ''.join(f'\t\t(pad "{n}" smd rect (at {x} 0) (size 1 1) (layers "F.Cu" "F.Mask" "F.Paste"){net} (uuid "{uuid.uuid4()}"))\n'
                   for x, n, net in ((0, '1', ' (net "A")'), (2, '2', ' (net "B")'), (4, '1', ' (net "A")'), (6, '3', '')))
    return ('(kicad_pcb\n\t(version 20260206)\n\t(generator "pcbnew")\n\t(generator_version "10.0")\n\t(general (thickness 1.6))\n\t(paper "A4")\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(2 "B.Cu" signal)\n\t\t(13 "F.Paste" user)\n\t\t(1 "F.Mask" user)\n\t\t(5 "F.SilkS" user)\n\t\t(25 "Edge.Cuts" user)\n\t)\n'
            f'\t(setup (pad_to_mask_clearance 0))\n\t(footprint "t:J" (layer "F.Cu") (uuid "{uuid.uuid4()}") (at 100 100)\n'
            f'\t\t(property "Reference" "J1" (at 0 -2 0) (layer "F.SilkS") (uuid "{uuid.uuid4()}"))\n{pads}\t)\n)\n')


def nets(path):
    from kicad_parser import parse_kicad_pcb
    return {(p.pad_number, round(p.global_x, 3)): p.net_name for f in parse_kicad_pcb(path).footprints.values() for p in f.pads}


def main():
    try:
        import kipy                                             # noqa: F401
    except ImportError:
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(os.path.abspath(__file__))
        print('SKIP: no python with wx + kipy found (this gate drives the plugin)')
        return 77
    import fake_ipc_board
    import kicad_ipc_adapter as adapter
    import kicad_parser
    from kicad_writer import swap_pad_nets_in_content

    d = tempfile.mkdtemp(prefix='swap_twins_')
    path, written = os.path.join(d, 'in.kicad_pcb'), os.path.join(d, 'written.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(board_text())
    with contextlib.redirect_stdout(io.StringIO()):
        board = fake_ipc_board.install(path)
        pcb = kicad_parser.build_pcb_data_from_board(board)
    one, two, three = (next(p for p in pcb.footprints['J1'].pads if p.pad_number == n) for n in '123')
    want = {('1', 100.0): 'B', ('2', 102.0): 'A', ('1', 104.0): 'B', ('3', 106.0): ''}
    with open(path, encoding='utf-8') as f, open(written, 'w', encoding='utf-8') as g:
        g.write(swap_pad_nets_in_content(f.read(), one, two))
    check(nets(written) == want, 'in the file: both pads "1" on B, pad "2" on A', nets(written))

    def swapped(a, b):
        """the two pads' nets exchanged on the live board, as a polarity swap's payload asks: (its nets then, what was said)"""
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            adapter.apply_routing_results(board, {'pad_swaps': [{
                'pad_p': a, 'pad_n': b, 'p_net_id': a.net_id, 'n_net_id': b.net_id, 'p_stub_positions': [], 'n_stub_positions': []}]}, pcb_data=pcb)
        return nets(path), out.getvalue()
    now, said = swapped(one, two)
    check(now == want, 'on the live board: the same', (now, said))
    now, said = swapped(one, three)
    check(now == want and 'could not find' in said, 'a pad without a net: said, and nothing changes', (now, said))
    print(f'{len(FAILURES)} failure(s)')
    return 1 if FAILURES else 0


if __name__ == '__main__':
    sys.exit(main())
