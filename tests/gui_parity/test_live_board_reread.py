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

ipc-migration: the changes go to the board as the plugin and KiCad make them
(the adapter's own calls), on the stand-in of fake_ipc_board.py or, in the
api-server lane, on a REAL KiCad 11.

    python3 -X utf8 tests/gui_parity/test_live_board_reread.py
"""
import contextlib
import dataclasses
import io
import os
import shutil
import sys
import tempfile
from types import SimpleNamespace

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), HERE]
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
        import kipy                                             # noqa: F401
        import wx                                               # noqa: F401
    except ImportError:
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(os.path.abspath(__file__))
        print('SKIP: no python with wx + kipy found (this gate drives the plugin)')
        return 77
    import fake_ipc_board
    import kicad_ipc_adapter as adapter
    import kicad_parser
    from kicad_routing_plugin.result_apply import live_footprints_by_key
    from kicad_routing_plugin.routing_dialog import RoutingDialog

    path = os.path.join(tempfile.mkdtemp(prefix='reread_'), 'b.kicad_pcb')
    shutil.copy(BOARD, path)
    with contextlib.redirect_stdout(io.StringIO()):
        board = fake_ipc_board.install(path)
        held = kicad_parser.build_pcb_data_from_board(board)  # the dialog's

    def sync():
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            RoutingDialog._sync_pcb_data_from_board(
                SimpleNamespace(pcb_data=held, _connectivity_cache={}))
        with contextlib.redirect_stdout(io.StringIO()):
            fresh = kicad_parser.build_pcb_data_from_board(board)
        a, b = fields(held), fields(fresh)
        return out.getvalue(), sorted(k for k in b if a[k] != b[k]), fresh

    print('1. nothing has changed')
    before = fields(held)
    said, differ, _ = sync()
    check('Warning' not in said, 'the board was read again', said[-300:])
    check(fields(held) == before and not differ, 'and every field is as it was', str(differ))

    print('2. parts moved, turned and flipped; copper and a pour drawn')
    # two parts with oblong pads, one turned by 90 and one by 30 degrees; one flipped
    oblong = [k for k, f in sorted(held.footprints.items()) if f.layer == 'F.Cu' and f.pads
              and all(p.drill == 0 and abs(p.size_x - p.size_y) > 0.1 for p in f.pads)]
    turned, tilted, flipped = oblong[:3]
    size = (held.footprints[turned].pads[0].size_x, held.footprints[turned].pads[0].size_y)

    def moved(ref, dx=0, dy=0, turn=0):
        f = held.footprints[ref]
        return {'reference': ref, 'new_x': f.x + dx, 'new_y': f.y + dy, 'new_rotation': (f.rotation + turn) % 360}
    with contextlib.redirect_stdout(io.StringIO()):
        adapter.apply_footprint_moves(board, [moved('TP4~2', 4, 3), moved(turned, turn=90), moved(tilted, turn=30)],
                                      pcb_data=held)
        adapter.flip_footprints(board, [live_footprints_by_key(board)[flipped]], 'the other side')
        with adapter.begin_commit(board, 'drawn') as c:
            c.add(adapter.make_track(c.net_map, 100, 100, 103, 100, 0.2, 'F.Cu', net_name='GND'))
            c.add(adapter.make_via(c.net_map, 103, 100, 0.5, 0.3, net_name='GND'))
            c.add(adapter.make_zone(c.net_map, [(95, 95), (105, 95), (105, 105), (95, 105)], 'B.Cu', net_name='GND'))
    n = {k: len(getattr(held, k)) for k in ('segments', 'vias', 'zones')}
    # (by their own uuids: a part KiCad has changed stands elsewhere in its list, and which of two TP4 is "~2" goes by that)
    place = lambda: {f.uuid: (round(f.x, 4), round(f.y, 4)) for f in held.footprints.values()}            # noqa: E731
    at, (stays, goes) = place(), (held.footprints[k].uuid for k in ('TP4', 'TP4~2'))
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
    now = place()
    check(now[stays] == at[stays] and now[goes] == (round(at[goes][0] + 4, 4), round(at[goes][1] + 3, 4)),
          'of two parts with one reference only the one that was moved has moved', (at[stays], now[stays], at[goes], now[goes]))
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
