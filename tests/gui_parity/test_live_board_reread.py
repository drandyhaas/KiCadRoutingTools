#!/usr/bin/env python3
"""A step after the first sees the live board as a first step would.

The dialog holds ONE PCBData from its opening to its close, and between two
steps a part is moved, turned or flipped (Apply Placement, the decoupling-cap
step), tracks and vias are laid, pours are drawn. Each field that was re-read
for itself had a fault of its own once: pad positions (#362), two blocks of one
reference (#726), paste openings (#962), locks and arcs (#1279), and last the
size, the tilt and the side of a turned part's pads: a track was laid through a
pad that had been turned. Now `RoutingDialog._sync_pcb_data_from_board` reads
the board whole (`kicad_parser.refresh_from_board`), and this compares EVERY
field with a fresh build, on a board where two blocks share a reference.

    python3 -X utf8 tests/gui_parity/test_live_board_reread.py
"""
import contextlib
import dataclasses
import io
import os
import sys
from types import SimpleNamespace

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
BOARD = os.path.join(REPO, 'kicad_files', 'watchy.kicad_pcb')     # (two TP4, two TP5)

FAILURES = []


def check(cond, what, detail=''):
    print(('  ok    %s' if cond else '  FAIL  %s  -- ' + detail) % what)
    if not cond:
        FAILURES.append(what)


def fields(pcb):
    """{field: its value} of everything a build fills, the callables aside."""
    return {f.name: v for f in dataclasses.fields(pcb)
            for v in [getattr(pcb, f.name)] if not callable(v)}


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
    from kicad_parser import build_pcb_data_from_board
    import kicad_routing_plugin.swig_gui as swig_gui
    from kicad_routing_plugin.gui_utils import live_footprints_by_key

    with contextlib.redirect_stdout(io.StringIO()):
        board = pcbnew.LoadBoard(BOARD)
        held = build_pcb_data_from_board(board)               # the dialog's

    def sync():
        real, pcbnew.GetBoard, out = pcbnew.GetBoard, lambda: board, io.StringIO()
        try:
            with contextlib.redirect_stdout(out):
                swig_gui.RoutingDialog._sync_pcb_data_from_board(
                    SimpleNamespace(pcb_data=held, _connectivity_cache={}))
        finally:
            pcbnew.GetBoard = real
        with contextlib.redirect_stdout(io.StringIO()):
            fresh = build_pcb_data_from_board(board)
        a, b = fields(held), fields(fresh)
        return out.getvalue(), sorted(k for k in b if a[k] != b[k]), fresh

    print('1. nothing has changed')
    before = fields(held)
    said, differ, _ = sync()
    check('Warning' not in said, 'the board was read again', said[-300:])
    check(fields(held) == before and not differ, 'and every field is as it was', str(differ))

    print('2. parts moved, turned and flipped; copper and a pour drawn')
    mm = pcbnew.FromMM
    live = live_footprints_by_key(board)
    live['TP4~2'].SetPosition(live['TP4~2'].GetPosition() + pcbnew.VECTOR2I(mm(4), mm(3)))
    # two parts with oblong pads, one turned by 90 and one by 30 degrees; one flipped
    oblong = [k for k, f in sorted(held.footprints.items()) if f.layer == 'F.Cu' and f.pads
              and all(p.drill == 0 and abs(p.size_x - p.size_y) > 0.1 for p in f.pads)]
    turned, tilted, flipped = oblong[:3]
    size = (held.footprints[turned].pads[0].size_x, held.footprints[turned].pads[0].size_y)
    live[turned].SetOrientationDegrees(live[turned].GetOrientationDegrees() + 90)
    live[tilted].SetOrientationDegrees(live[tilted].GetOrientationDegrees() + 30)
    live[flipped].Flip(live[flipped].GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
    net = board.GetNetInfo().NetsByName()['GND']
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(pcbnew.VECTOR2I(mm(100), mm(100))); t.SetEnd(pcbnew.VECTOR2I(mm(103), mm(100)))
    t.SetWidth(mm(0.2)); t.SetLayer(pcbnew.F_Cu); t.SetNet(net); board.Add(t)
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(pcbnew.VECTOR2I(mm(103), mm(100))); v.SetWidth(mm(0.5)); v.SetDrill(mm(0.3)); v.SetNet(net)
    board.Add(v)
    z = pcbnew.ZONE(board)
    z.SetLayer(pcbnew.B_Cu); z.SetNet(net); o = z.Outline(); o.NewOutline()
    for x, y in ((95, 95), (105, 95), (105, 105), (95, 105)):
        o.Append(mm(x), mm(y))
    board.Add(z)
    n = {k: len(getattr(held, k)) for k in ('segments', 'vias', 'zones')}
    at = held.footprints['TP4'].x, held.footprints['TP4'].y
    held._stale_memo = 'of the board before'

    said, differ, fresh = sync()
    check('Warning' not in said, 'the board was read again', said[-300:])
    check(not differ, 'every field equals a fresh build', 'differ: %s' % differ)
    p = held.footprints[turned].pads[0]
    check(abs(p.size_x - size[1]) < 1e-6 and abs(p.size_y - size[0]) < 1e-6,
          "the turned part's pads are turned", '%s, was %s' % ((p.size_x, p.size_y), size))
    check(abs(held.footprints[tilted].pads[0].rect_rotation) > 1, "the tilted part's are tilted")
    check(held.footprints[flipped].layer == 'B.Cu' and 'B.Cu' in held.footprints[flipped].pads[0].layers,
          "the flipped part's are on the other side", str(held.footprints[flipped].pads[0].layers))
    check((held.footprints['TP4'].x, held.footprints['TP4'].y) == at,
          'of two parts with one reference only the one that was moved has moved')
    check({k: len(getattr(held, k)) for k in n} == {k: c + 1 for k, c in n.items()},
          'the new track, via and pour are there')
    pads = {id(q) for f in held.footprints.values() for q in f.pads}
    check(all(id(q) in pads for l in held.pads_by_net.values() for q in l)
          and all(id(q) in pads for m in held.nets.values() for q in m.pads),
          'the pads of the parts, of the nets and by net are the same objects')
    check(not hasattr(held, '_stale_memo'), 'nothing cached on the old board is left')

    print('\n%d failure(s)' % len(FAILURES))
    return 1 if FAILURES else 0


if __name__ == '__main__':
    sys.exit(main())
