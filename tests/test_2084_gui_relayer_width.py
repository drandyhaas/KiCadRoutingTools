#!/usr/bin/env python3
"""#2084 CLI/GUI parity: a stub layer switch that re-widths the copper lands
at the same width on the live board as in the written file.

`stub_layer_switching.apply_stub_layer_switch` records `new_width` in a
segment mod when the destination layer's rule width differs. The CLI writer
(`kicad_writer.modify_segment_layers`) rewrites the file's `(width ...)`; the
GUI applies the same mods to the open board -- on this branch through the IPC
adapter, `kicad_ipc_adapter._apply_board_swaps` (step 3, "Stub layer
modifications"; main's twin is the SWIG `board_swaps._apply_segment_layer_mods`,
which this branch deleted). A move that set only the layer left a stub moved
under a per-layer width rule at its old width in KiCad.

The live track is a REAL kipy Track built through the adapter's own
`make_track`; the board and commit are the slice `_apply_board_swaps` calls
(the adapter's real `_Commit` / `NetMap` over a stand-in board that records
`begin_commit`). Each case applies the same mods through both fronts and
compares the layer and width:
  1. one move with a re-width;
  2. a chain F -> In1 -> B, re-width on both moves (ends at the last);
  3. a chain whose second move has no re-width (keeps the first's);
  4. a move with no re-width (keeps the track's own width).
Each moved track must also be queued on the commit (`commit.update`), or the
change never reaches KiCad.

What this does NOT prove: that a running KiCad accepts the commit -- nothing
here talks to KiCad.

Needs kipy; re-execs into KiCad's bundled python when this interpreter lacks
it, and exits 77 (SKIP) only when no such python is found.

    python3 tests/test_2084_gui_relayer_width.py
"""
import os
import re
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

try:
    from kipy.board_types import Net  # noqa: E402
except Exception as _e:                                          # noqa: BLE001
    import headless_plan
    headless_plan.reexec_into_kicad(os.path.abspath(__file__))
    print(f"SKIP: needs kipy (KiCad's python; none found): {type(_e).__name__}: {_e}")
    sys.exit(77)

import kicad_ipc_adapter as A  # noqa: E402
from kicad_writer import modify_segment_layers  # noqa: E402

NET = 7
NET_NAME = 'ADDR0'
FILE = """(kicad_pcb
\t(segment
\t\t(start 2 0)
\t\t(end 6 0)
\t\t(width 0.18)
\t\t(layer "F.Cu")
\t\t(net "ADDR0")
\t\t(uuid "a")
\t)
)"""
fails = []


def check(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


def _net(name):
    n = Net()
    n.proto.name = name
    return n


class _Board:
    """The kipy Board calls `_apply_board_swaps` and `_Commit` make."""

    def __init__(self):
        self.nets = [_net(NET_NAME)]
        self.track = A.make_track(A.NetMap(self), 2, 0, 6, 0, 0.18, 'F.Cu', NET_NAME)

    def get_nets(self):
        return self.nets

    def get_tracks(self):
        return [self.track]

    def get_vias(self):
        return []

    def get_pads(self):
        return []

    def begin_commit(self):
        return 'handle'


PCB_DATA = SimpleNamespace(nets={NET: SimpleNamespace(name=NET_NAME)})


def _mod(old, new, width=None):
    m = {'start': (2, 0), 'end': (6, 0), 'net_id': NET, 'net_name': NET_NAME,
         'old_layer': old, 'new_layer': new}
    if width is not None:
        m['old_width'], m['new_width'] = 0.18, width
    return m


def _cli(mods):
    out, _ = modify_segment_layers(FILE, [dict(m) for m in mods])
    layer = re.search(r'[(]layer "([^"]+)"[)]', out).group(1)
    width = float(re.search(r'[(]width ([0-9.]+)[)]', out).group(1))
    return layer, round(width, 6)


def _gui(mods):
    board = _Board()
    commit = A._Commit(board, A.NetMap(board))
    n = A._apply_board_swaps(commit, board,
                             {'all_segment_modifications': [dict(m) for m in mods]},
                             PCB_DATA)
    t = board.track
    queued = any(u is t for u in commit._updated)
    return (A.layer_name_for(t.layer), round(t.width / 1e6, 6)), n, queued


CASES = [
    ('1 one move with a re-width', [_mod('F.Cu', 'In1.Cu', 0.102)], ('In1.Cu', 0.102)),
    ('2 chain, re-width on both moves',
     [_mod('F.Cu', 'In1.Cu', 0.102), _mod('In1.Cu', 'B.Cu', 0.25)], ('B.Cu', 0.25)),
    ('3 chain, second move without a re-width',
     [_mod('F.Cu', 'In1.Cu', 0.102), _mod('In1.Cu', 'B.Cu')], ('B.Cu', 0.102)),
    ('4 a move without a re-width', [_mod('F.Cu', 'B.Cu')], ('B.Cu', 0.18)),
]

for name, mods, want in CASES:
    cli = _cli(mods)
    gui, n, queued = _gui(mods)
    check(f'{name}: CLI file {want}', cli == want, repr(cli))
    check(f'{name}: GUI board equals the file', gui == cli, f'gui={gui} cli={cli}')
    check(f'{name}: every mod matched the live track and queued it',
          n == len(mods) and queued, f'modified={n} queued={queued}')

print(f'\n{len(fails)} failure(s)' if fails else '\nall passed')
sys.exit(1 if fails else 0)
