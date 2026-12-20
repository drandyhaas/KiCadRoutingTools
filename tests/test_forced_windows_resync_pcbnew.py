#!/usr/bin/env python3
"""A pad its part's copper covers stays reachable on the GUI's second step:
the forced pad windows are dropped with the copper a live re-sync replaces.

A part whose copper shape covers one of its pads and touches a pad of another
net (a printed antenna's feed) is reached through a window of the shape: the
pieces of the shape along the covered pad are lifted for the pad's net
(check_drc.graphic_own_pad_nets, from forced_pad_windows, which the obstacle
map reads). forced_pad_windows remembers its answer on the PCBData, holding
the very piece objects it lifts. The GUI keeps one PCBData across its steps
and re-reads the copper before each (kicad_parser.resync_live_copper), which
replaces every piece with a new object; the windows were not among the memos
it drops, so from the second step on they lifted pieces that were no longer
on the board and the covered pad was sealed on the GUI only (the CLI runs
each step in a fresh process).

The live build lifts the pieces along the covered pad, as the text parser's
board does; after the live re-sync the live board still lifts as many of its
CURRENT pieces, and none it no longer holds.

ipc-migration: the GUI's live build is the KIPY builder
(`kicad_parser.build_pcb_data_from_board` over a kipy board) and its re-sync
is `routing_dialog.RoutingDialog._sync_pcb_data_from_board` -- a fresh kipy
build whose copper replaces the dialog's, then every memo in
`kicad_parser.LIVE_COPPER_MEMOS` (which holds `_forced_pad_windows`) dropped
-- where main has resync_live_copper over a pcbnew board. So the live board is
the same board built by hand from REAL kipy objects
(tests/gui_parity/kipy_hand_board.py), served as the adapter's board with the
text file as its document, and the dialog's own re-sync method runs on a host
holding the live PCBData (the method swallows its own errors, so the test
also asserts that it replaced every piece). Needs wx (the dialog module) and
kipy: re-execs into KiCad's python (headless_plan.reexec_into_kicad), and
exits 77 (SKIP) only when there is none. NOT COVERED: a live KiCad's own
serialization of the part's copper over IPC.

    python3 tests/test_forced_windows_resync_pcbnew.py
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile
import uuid

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(TESTS_DIR, 'gui_parity'))
sys.path.insert(0, ROOT)

from run_utils import evidence  # noqa: E402

RUN_ALL_TIMEOUT = 300
SKIP_EXIT = 77

#: U1 at (105, 105): a filled polygon (its frame) over pad 1, pads (number,
#: (x, y), (w, h), net id, net); the test points (ref, x, y, net id, net)
U1_AT = (105, 105)
U1_POLY = ((-0.25, -0.25), (2.55, -0.25), (2.55, 2.0), (-0.25, 2.0))
U1_PADS = (('1', (0, 0), (0.5, 0.5), 1, 'A'), ('2', (2.1, -0.2), (0.9, 0.5), 2, 'B'))
TPS = (('TP1', 105.0, 101, 1, 'A'), ('TP2', 109.5, 101, 2, 'B'))
EDGE = (((99, 99), (111, 99)), ((111, 99), (111, 110)),
        ((111, 110), (99, 110)), ((99, 110), (99, 99)))


def board_text(poly_uuid):
    """Part U1: pad 1 (net A) 0.5 x 0.5 at its origin, wholly under a filled
    polygon that also covers part of pad 2 (net B) 0.9 x 0.5; a test point of
    each net off the part. `poly_uuid`: the polygon's, shared with the kipy
    board."""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    pts = ' '.join(f'(xy {x} {y})' for x, y in U1_POLY)
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) '
         '(3 "B.Mask" user) (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")', '\t(net 1 "A")', '\t(net 2 "B")',
         f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {U1_AT[0]} {U1_AT[1]})',
         f'\t\t(property "Reference" "U1" (at 0 -2 0) (layer "F.SilkS") (uuid "{U()}") '
         '(effects (font (size 0.5 0.5) (thickness 0.08))))',
         f'\t\t(fp_poly (pts {pts}) '
         f'(stroke (width 0) (type solid)) (fill yes) (layer "F.Cu") (uuid "{poly_uuid}"))']
    for num, (px, py), (sx, sy), nid, net in U1_PADS:
        L.append(f'\t\t(pad "{num}" smd rect (at {px} {py}) (size {sx} {sy}) (layers "F.Cu" "F.Mask") '
                 f'(net {nid} "{net}") (uuid "{U()}"))')
    L.append('\t)')
    for ref, x, y, nid, net in TPS:
        L += [f'\t(footprint "synth:TP" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS") (uuid "{U()}") '
              '(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd circle (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") '
              f'(net {nid} "{net}") (uuid "{U()}"))', '\t)']
    for (a, b), (c, d) in EDGE:
        L.append(f'\t(gr_line (start {a} {b}) (end {c} {d}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    return '\n'.join(L) + '\n'


def kipy_board(poly_uuid):
    """The same board as REAL kipy objects, in the board frame."""
    import kipy_hand_board as kh
    bt = kh.bt
    b = kh.HandBoard(('A', 'B'))
    x, y = U1_AT
    u1 = b.footprint('U1', U1_AT)
    items = [kh.polygon([(x + px, y + py) for px, py in U1_POLY], bt.BL_F_Cu, 0, True, poly_uuid)]
    for num, (px, py), size, _nid, net in U1_PADS:
        items.append(kh.smd_pad(num, (x + px, y + py), b.nets[net], bt.PSS_RECTANGLE, size))
    kh.add_items(u1, items)
    for ref, tx, ty, _nid, net in TPS:
        kh.add_items(b.footprint(ref, (tx, ty)),
                     [kh.smd_pad('1', (tx, ty), b.nets[net], bt.PSS_CIRCLE, (0.6, 0.6))])
    for a, c in EDGE:
        b.edge_line(a, c)
    return b


def windowed(p):
    """(the board's current pieces the lift opens for a covered pad, the lifted ids it no longer holds)"""
    import check_drc as CD
    lift = CD.graphic_own_pad_nets(p)
    now = {id(s) for s in p.segments}
    return (sum(1 for s in p.segments if id(s) in lift.windowed),
            sum(1 for i in lift.windowed if i not in now))


def main():
    import headless_plan
    if not headless_plan.have_kicad_python():
        headless_plan.reexec_into_kicad(os.path.abspath(__file__))
        print(f"SKIP: needs a python with wx + kipy ({headless_plan.PLUGIN_IMPORTS}) for the dialog's "
              f"re-sync; KiCad's bundled python with kicad-python was not found")
        return SKIP_EXIT
    from types import SimpleNamespace
    import kicad_ipc_adapter as adapter
    from kicad_parser import parse_kicad_pcb
    from kicad_routing_plugin.routing_dialog import RoutingDialog
    import kipy_hand_board as kh
    d = tempfile.mkdtemp(prefix='tfwr_')
    try:
        poly_uuid = str(uuid.uuid4())
        src = os.path.join(d, 'covered.kicad_pcb')
        with open(src, 'w', encoding='utf-8', newline='\n') as f:
            f.write(board_text(poly_uuid))
        evidence(src, 'the covered-pad board')
        board = kipy_board(poly_uuid)
        real = adapter.get_board, adapter.get_board_full_path
        adapter.get_board = lambda *a, **k: board
        adapter.get_board_full_path = lambda *a, **k: src
        log = io.StringIO()
        try:
            with contextlib.redirect_stdout(log):
                text = parse_kicad_pcb(src)
                live = kh.build(board, src)
                t = windowed(text)
                first = windowed(live)
                before = {id(s) for s in live.segments}
                # the dialog's live re-sync, on a host holding the dialog's one PCBData
                RoutingDialog._sync_pcb_data_from_board(
                    SimpleNamespace(pcb_data=live, _connectivity_cache={}))
                second = windowed(live)
        finally:
            adapter.get_board, adapter.get_board_full_path = real
        fails = []

        def ck(name, cond, detail=''):
            print(f"  {'PASS' if cond else 'FAIL'}  {name}" + ('' if cond else f'  [{detail}]'))
            if not cond:
                fails.append(name)

        # (the method swallows its own errors: a re-sync that did nothing would
        #  leave the first build's pieces, and their windows, in place)
        kept = sum(1 for s in live.segments if id(s) in before)
        if kept or not live.segments or 'Could not sync' in log.getvalue():
            print(f"BROKEN TEST: the dialog's re-sync did not replace the copper ({kept} of "
                  f"{len(live.segments)} pieces kept):\n{log.getvalue()[-2000:]}")
            return 2
        ck('the fixture: the text path lifts the pieces along the covered pad', t[0] > 0, str(t))
        ck('the live build lifts as many, all of them on the board', first == t, f'{first} vs {t}')
        ck("after the dialog's live re-sync the live board lifts as many of its current pieces",
           second[0] == t[0], f'{second[0]} vs {t[0]}')
        ck('   ...and none it no longer holds', second[1] == 0, f'{second[1]} stale')
        print(f'{4 - len(fails)}/4 checks passed')
        return 1 if fails else 0
    finally:
        shutil.rmtree(d, ignore_errors=True)


if __name__ == '__main__':
    sys.exit(main())
