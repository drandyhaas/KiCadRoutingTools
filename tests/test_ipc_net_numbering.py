#!/usr/bin/env python3
"""The live (kipy) build numbers a board's nets as parse_kicad_pcb numbers its
FILE, whatever order the server lists them in.

The engines break ties on net ids, so the ids are part of what decides a
route. The kipy builder used to number nets 2, 3, 4 ... in the order
`board.get_nets()` lists them, and KiCad 11 lists them sorted by NAME: on the
in-repo splitflap board a real KiCad 11 routed 571 of 799 segments the way
the CLI did on the same file, 843 of 843 once the ids were the file's. The
fake-board harness hid it, because it served a bare text parse instead of the
builder's numbering.

  1. `kicad_parser.kipy_net_numbering` gives every net of the board the id
     the text parse gives it, fed the names in a server's order (by name), in
     reverse, or in the file's own; a net the file does not name takes the
     next id after the file's; with no file it numbers 1, 2, 3 ... and says so.
  2. The REAL builder (`build_pcb_data_from_board`) on a stand-in board whose
     `get_nets()` answers by name, as KiCad 11 does: its nets, pads and
     net_id_to_name carry the text parse's ids.
  3. The fake-board harness (`build_pcb_data_like_ipc`) serves the builder's
     numbering: with the numbering function patched to the server's order,
     the harness's ids follow it (so a gate's GUI leg would diverge); with
     the real one they are the text parse's.

Needs kipy (the adapter's layer maps, the fake board's kipy objects); exits
77 with SKIP: without it -- there is no IPC front to test then, which is not
a pass.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router'),
                os.path.join(ROOT, 'tests', 'gui_parity')]

BOARD = os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb')

FAILS = []


def check(name, ok, detail=''):
    print(('  [ok] ' if ok else '  [FAIL] ') + name
          + ('' if ok or not detail else '  -- ' + str(detail)))
    if not ok:
        FAILS.append(name)


class _Net:
    def __init__(self, name):
        self.name = name


class _ServerOrderBoard:
    """The slice of a kipy Board the builder reads, nothing on it but its
    nets -- listed by NAME, as KiCad 11's server lists them. Every other read
    the builder makes is guarded and comes back empty."""

    def __init__(self, names):
        self._names = sorted(names)

    def get_nets(self):
        return [_Net(n) for n in self._names]

    def get_enabled_layers(self):
        return []

    def get_shapes(self):
        return []

    def get_footprints(self):
        return []

    def get_zones(self):
        return []

    def get_tracks(self):
        return []

    def get_vias(self):
        return []


def main():
    try:
        import kipy  # noqa: F401
    except ImportError:
        print("SKIP: kipy not importable -- run under a python with "
              "kicad-python (KiCad's, or the plugin's venv)")
        return 77
    import kicad_ipc_adapter as A
    import kicad_parser as KP

    text = KP.parse_kicad_pcb(BOARD)
    want = {n.name: i for i, n in text.nets.items() if n.name}
    names = list(want)
    by_name = sorted(names)
    check('the board lists its nets in an order that is not by name '
          '(else this test proves nothing)', by_name != names)

    print('1. kipy_net_numbering')
    for label, order in (('by name (KiCad 11)', by_name),
                         ('reversed', list(reversed(names))),
                         ("the file's own", names)):
        got = KP.kipy_net_numbering(order, BOARD)
        check(f'server order {label}: every net has the text parse id',
              {k: v for k, v in got.items() if k} == want,
              sorted((k, got.get(k), v) for k, v in want.items()
                     if got.get(k) != v)[:4])
    got = KP.kipy_net_numbering(by_name + ['/NEW_SINCE_SAVE'], BOARD)
    check('a net the file does not name: the next id after the file\'s',
          got['/NEW_SINCE_SAVE'] == max(want.values()) + 1, got.get('/NEW_SINCE_SAVE'))
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        got = KP.kipy_net_numbering(['b', 'a'], '')
    check('no file: 1, 2 in the server\'s order, and said',
          got == {'': 0, 'b': 1, 'a': 2} and 'numbered in KiCad' in out.getvalue(),
          (got, out.getvalue()))

    print('2. the real builder, nets listed by name')
    A.get_board_full_path = lambda *a, **k: BOARD
    with contextlib.redirect_stdout(io.StringIO()):
        live = KP.build_pcb_data_from_board(_ServerOrderBoard(names))
    got = {n.name: i for i, n in live.nets.items() if n.name}
    check('every net carries the text parse id', got == want,
          sorted((k, got.get(k), v) for k, v in want.items() if got.get(k) != v)[:4])
    check('net_id_to_name the same map',
          {v: k for k, v in want.items()} == {i: nm for i, nm in live.net_id_to_name.items() if nm})

    print('3. the fake-board harness serves the builder\'s numbering')
    import fake_ipc_board as F
    with contextlib.redirect_stdout(io.StringIO()):
        board = F.install(BOARD)
        served = KP.build_pcb_data_from_board(board)
    got = {n.name: i for i, n in served.nets.items() if n.name}
    check('with the builder right: the text parse ids', got == want)
    real = KP.kipy_net_numbering

    def server_order(live_names, board_path=''):
        ids = {'': 0}
        for nm in live_names:
            if nm and nm not in ids:
                ids[nm] = len(ids)
        return ids
    KP.kipy_net_numbering = server_order
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            stray = KP.build_pcb_data_from_board(board)
    finally:
        KP.kipy_net_numbering = real
    got = {n.name: i for i, n in stray.nets.items() if n.name}
    check('with a numbering in the server\'s order: the harness serves it too',
          got == {nm: i + 1 for i, nm in enumerate(by_name)})
    pads_ok = all(p.net_id == stray.nets[p.net_id].net_id and
                  stray.nets[p.net_id].name == p.net_name
                  for fp in stray.footprints.values() for p in fp.pads if p.net_id)
    segs_ok = all(stray.net_id_to_name.get(s.net_id) is not None
                  for s in stray.segments if s.net_id)
    check('... renumbered whole: every pad names its net, every segment\'s id is a net',
          pads_ok and segs_ok)

    print()
    print('ALL OK' if not FAILS else f'{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
