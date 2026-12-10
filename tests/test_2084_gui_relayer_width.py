#!/usr/bin/env python3
"""#2084 CLI/GUI parity: a stub layer switch that re-widths the copper lands
at the same width on the live board as in the written file.

`stub_layer_switching.apply_stub_layer_switch` records `new_width` in a
segment mod when the destination layer's rule width differs. The CLI writer
(`kicad_writer.modify_segment_layers`) rewrites the file's `(width ...)`; the
GUI applies the same mods to the open board through
`board_swaps._apply_segment_layer_mods`, which used to set only the layer, so
a stub moved under a per-layer width rule kept its old width in KiCad.

A fake pcbnew board (no wx, no KiCad) carries one track; each case applies
the same mods through both fronts and compares the layer and width:
  1. one move with a re-width;
  2. a chain F -> In1 -> B, re-width on both moves (ends at the last);
  3. a chain whose second move has no re-width (keeps the first's);
  4. a move with no re-width (keeps the track's own width).

    python3 tests/test_2084_gui_relayer_width.py
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import mm_to_iu  # noqa: E402
from kicad_writer import modify_segment_layers  # noqa: E402
from kicad_routing_plugin.board_swaps import _apply_segment_layer_mods  # noqa: E402

LAYERS = {'F.Cu': 0, 'In1.Cu': 1, 'In2.Cu': 2, 'B.Cu': 31}
NET = 7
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


class _Pt:
    def __init__(self, x, y):
        self.x, self.y = x, y


class _Track:
    def __init__(self):
        self.layer = LAYERS['F.Cu']
        self.width = mm_to_iu(0.18)

    def Type(self):
        return 'track'

    def GetNetCode(self):
        return NET

    def GetLayer(self):
        return self.layer

    def SetLayer(self, layer):
        self.layer = layer

    def SetWidth(self, width):
        self.width = width

    def GetStart(self):
        return _Pt(mm_to_iu(2), 0)

    def GetEnd(self):
        return _Pt(mm_to_iu(6), 0)


class _Board:
    def __init__(self):
        self.track = _Track()

    def GetLayerID(self, name):
        return LAYERS[name]

    def GetTracks(self):
        return [self.track]


class _Pcbnew:
    PCB_VIA_T = 'via'

    @staticmethod
    def ToMM(v):
        return v / 1e6


def _mod(old, new, width=None):
    m = {'start': (2, 0), 'end': (6, 0), 'net_id': NET, 'net_name': 'ADDR0',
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
    _apply_segment_layer_mods(_Pcbnew, board, [dict(m) for m in mods])
    name = {v: k for k, v in LAYERS.items()}[board.track.layer]
    return name, round(board.track.width / 1e6, 6)


CASES = [
    ('1 one move with a re-width', [_mod('F.Cu', 'In1.Cu', 0.102)], ('In1.Cu', 0.102)),
    ('2 chain, re-width on both moves',
     [_mod('F.Cu', 'In1.Cu', 0.102), _mod('In1.Cu', 'B.Cu', 0.25)], ('B.Cu', 0.25)),
    ('3 chain, second move without a re-width',
     [_mod('F.Cu', 'In1.Cu', 0.102), _mod('In1.Cu', 'B.Cu')], ('B.Cu', 0.102)),
    ('4 a move without a re-width', [_mod('F.Cu', 'B.Cu')], ('B.Cu', 0.18)),
]

for name, mods, want in CASES:
    cli, gui = _cli(mods), _gui(mods)
    check(f'{name}: CLI file {want}', cli == want, repr(cli))
    check(f'{name}: GUI board equals the file', gui == cli, f'gui={gui} cli={cli}')

print(f'\n{len(fails)} failure(s)' if fails else '\nall passed')
sys.exit(1 if fails else 0)
