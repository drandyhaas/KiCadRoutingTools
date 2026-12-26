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
the save and writes them back when KiCad changed them. On a stand-in KiCad
whose save_as rewrites the project as the GUI does: the snapshot is written,
the project keeps the plugin's value, and a note says it was restored where
KiCad was not given a step's rules (set_live_rules); with one that has them,
and drops the plugin's records alone, the project is whole again and nothing is
said; nor with one that leaves it.

And a second copy to one name is written: KiCad 11 puts the board's .kicad_dru
beside each, and 11.0.0-rc1 fails a save where one lies there already.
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
    def __init__(self, pro, has=None):
        self.pro, self.has, self.said = pro, has, 0

    def save_as(self, path, overwrite=False, include_project=True):
        rules = os.path.splitext(path)[0] + '.kicad_dru'
        if os.path.exists(rules):
            raise RuntimeError(f"KiCad returned error: board could not be saved to '{path}'")
        self.said += 1
        with open(path, 'w') as fh:
            fh.write(f'(kicad_pcb {self.said})')
        with open(rules, 'w') as fh:
            fh.write('(version 1)')
        if self.has is not None:       # what the GUI does: the project as it has it, without the records
            with open(self.pro, 'w') as fh:
                json.dump(project(self.has), fh)


class _KiCad:
    def __init__(self, board):
        self.board = board

    def get_board(self):
        return self.board


def project(track, **more):
    return {'board': {'design_settings': {'rules': {'min_track_width': track}}}, **more}


def main():
    import kicad_ipc_adapter as A
    d = tempfile.mkdtemp(prefix='krt_snap_pro_')
    board_path = os.path.join(d, 'b.kicad_pcb')
    pro = os.path.join(d, 'b.kicad_pro')
    A.get_board_full_path = lambda *a, **k: board_path
    ours = project(0.127, kicad_routing_tools={'protected_nets': ['A']})
    for i, (what, has) in enumerate((('a KiCad that rewrites the project with its own rules', 0.2),
                                     ('a KiCad that has the rules, not the records', 0.127),
                                     ('a KiCad that leaves it', None))):
        with open(pro, 'w') as fh:
            json.dump(ours, fh)
        snap = os.path.join(d, f'snap_{i}.kicad_pcb')
        A._RULES_LEFT[0] = has == 0.2           # (as set_live_rules leaves it)
        out, live = io.StringIO(), _KiCad(_Board(pro, has))
        with contextlib.redirect_stdout(out):
            A.save_board_snapshot(snap, kicad=live)
        kept = json.load(open(pro))
        check(f'{what}: the snapshot is written', os.path.isfile(snap))
        check(f'{what}: the project keeps the plugin\'s 0.127 and its records', kept == ours, kept)
        check(f'{what}: ' + ('a note says it was restored' if has == 0.2 else 'nothing said'),
              ('restored' in out.getvalue()) == (has == 0.2), out.getvalue())
        with contextlib.redirect_stdout(out):
            A.save_board_snapshot(snap, kicad=live)
        check(f'{what}: a second one to the same name too', open(snap).read() == '(kicad_pcb 2)', open(snap).read())
    print('ALL OK' if not FAILS else f'{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
