#!/usr/bin/env python3
"""A board snapshot does not cost the project file what the plugin wrote.

In KiCad 11.0.0-rc1's GUI, saving a COPY of the live board (kipy's save_as,
SaveCopyOfDocument -- with include_project=False too) rewrites the open
project's .kicad_pro from the settings KiCad loaded. Every floor, net class
and kicad_routing_tools record the plugin had written into the file since
then was gone on the next snapshot -- and the plugin snapshots the board
for the oracle's staging, the exact fill and every child run: measured, a
route step's floors (min track 0.2 -> 0.127, ...) were back at 0.2 five
seconds after the step wrote them. (kicad-cli's headless api-server leaves
the file alone, which is why no gate saw it.)

`kicad_ipc_adapter.save_board_snapshot` now holds the project's bytes across
the save and writes them back when KiCad changed them, saying so. On a
stand-in KiCad whose save_as rewrites the project as the GUI does: the
snapshot is written, the project keeps the plugin's value, and a note says
it was restored; with a KiCad that leaves it alone nothing is written.
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router')]
FAILS = []


def check(name, ok, detail=''):
    print(('  [ok] ' if ok else '  [FAIL] ') + name
          + ('' if ok or not detail else '  -- ' + str(detail)))
    if not ok:
        FAILS.append(name)


class _Board:
    def __init__(self, pro, rewrites):
        self.pro, self.rewrites = pro, rewrites

    def save_as(self, path, overwrite=False, include_project=True):
        with open(path, 'w') as fh:
            fh.write('(kicad_pcb)')
        if self.rewrites:       # what the GUI does: the project as it loaded it
            with open(self.pro, 'w') as fh:
                json.dump({'board': {'design_settings': {'rules': {'min_track_width': 0.2}}}}, fh)


class _KiCad:
    def __init__(self, board):
        self.board = board

    def get_board(self):
        return self.board


def main():
    import kicad_ipc_adapter as A
    d = tempfile.mkdtemp(prefix='krt_snap_pro_')
    board_path = os.path.join(d, 'b.kicad_pcb')
    pro = os.path.join(d, 'b.kicad_pro')
    A.get_board_full_path = lambda *a, **k: board_path
    for rewrites in (True, False):
        with open(pro, 'w') as fh:
            json.dump({'board': {'design_settings': {'rules': {'min_track_width': 0.127}}}}, fh)
        snap = os.path.join(d, f'snap_{rewrites}.kicad_pcb')
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            A.save_board_snapshot(snap, kicad=_KiCad(_Board(pro, rewrites)))
        kept = json.load(open(pro))['board']['design_settings']['rules']['min_track_width']
        what = 'a KiCad that rewrites the project' if rewrites else 'a KiCad that leaves it'
        check(f'{what}: the snapshot is written', os.path.isfile(snap))
        check(f'{what}: the project keeps the plugin\'s 0.127', kept == 0.127, kept)
        check(f'{what}: ' + ('a note says it was restored' if rewrites else 'nothing said'),
              ('restored' in out.getvalue()) == rewrites, out.getvalue())
    print('ALL OK' if not FAILS else f'{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
