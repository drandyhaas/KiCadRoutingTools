#!/usr/bin/env python3
"""A window in the solder paste is no copper: the pad it lies on keeps its vias.

A library draws the paste of an exposed pad as windows, each a pad of the part without a number, a net or copper, on F.Paste alone.
The via map of the planes step (plane_obstacle_builder.build_via_obstacle_map) read them as another net's copper, and so shut the whole
pad to its own net's vias: the array under it "did not fit", and a chip whose only ground is that pad hung on one via. Its other
readers are the vias that join a pour's pads and stitch two pours.

A 4 mm GND pad under a chip, as test_2063 draws it, its ground plane on the other side:

1. four windows over nearly all of it, as a library draws them: as many vias as without windows, and no word that they did not fit;
2. they carry the mark of a via under solder, filled and capped;
3. the same shape as copper of another net's pad does shut its ground: the map has not lost what it is for;
4. in the maps of the route step, the one built at once and the one built net by net, a window blocks no via and no track, a pad of copper
   blocks both.

    python3 tests/test_vias_under_paste_windows.py
"""
import contextlib
import io
import os
import re
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import test_2063_thermal_array_same_net_pad_clearance as T                 # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + name + ('' if cond or not detail else f'  -- {detail}'))
    if not cond:
        FAILS.append(name)


def board(layers=None, net=None):
    """the chip, its exposed pad with four windows of 1.7 mm on LAYERS over it (None: no windows)"""
    text = T.board('none')
    if layers is None:
        return text
    win = ''.join(T._pad('' if net is None else '9', net, 0.95 * sx, 0.95 * sy, 1.7, 1.7, layers) for sx in (-1, 1) for sy in (-1, 1))
    at = text.index('\t)\n', text.index('"Package_DFN_QFN'))
    return text[:at] + win + text[at:]


def main():
    from obstacle_cache import _Columns, _collect_pad_obstacles
    from obstacle_map import GridObstacleMap, _add_pad_obstacle
    from routing_config import GridCoord, GridRouteConfig
    d = tempfile.mkdtemp(prefix='paste_windows_')
    try:
        bare, _log, _pcb, _gnd = T.plane(d, 'bare', board(), None)
        vias, log, pcb, _gnd = T.plane(d, 'windows', board(['F.Paste']), None)
        check('1. as many vias under the windows as without them', len(bare) >= 4 and len(vias) == len(bare), f'{len(vias)} v {len(bare)}: ' + ' '.join(re.findall(r'Pad U1.17.*', log)))
        check('1. and no word that they did not fit', 'did not fit' not in log, ' '.join(re.findall(r'.*did not fit.*', log)))
        text = open(os.path.join(d, 'windows_out.kicad_pcb'), encoding='utf-8').read()
        marked = [v for v in re.findall(r'\n\t\(via\b.*?\n\t\)', text, re.S) if '(capping yes)' in v and '(filling yes)' in v]
        check('2. filled and capped, each under solder', len(marked) == len(vias) > 0, f'{len(marked)} of {len(vias)}')
        shut, log, _pcb, _gnd = T.plane(d, 'copper', board(['F.Cu', 'F.Mask'], 'SIGB'), None)
        check("3. another net's copper there shuts the ground", len(shut) < len(bare) and 'did not fit' in log, f'{len(shut)} via(s)')

        c, co = GridRouteConfig(clearance=0.2, via_size=T.VIA, via_drill=T.DRILL, track_width=0.2, grid_step=T.GRID, layers=['F.Cu', 'B.Cu']), GridCoord(T.GRID)
        chip, of = pcb.footprints['U1'].pads, {'F.Cu': 0, 'B.Cu': 1}
        got = {}
        for what, pad in (('window', next(p for p in chip if not p.net_id)), ('copper', next(p for p in chip if p.pad_number == '2'))):
            m, cells, vias_ = GridObstacleMap(2), _Columns(4), _Columns(3)
            with contextlib.redirect_stdout(io.StringIO()):
                _add_pad_obstacle(m, pad, co, of, c)
                _collect_pad_obstacles(pad, co, of, c, 0.0, cells, vias_)
            x, y = co.to_grid(pad.global_x, pad.global_y)
            got[what] = (m.is_via_blocked(x, y), m.is_blocked(x, y, 0), sum(map(len, vias_)) > 0, sum(map(len, cells)) > 0)
        check('4. the route step\'s maps read a window as nothing, a pad as copper', got == {'window': (False,) * 4, 'copper': (True,) * 4}, f'{got}')
    finally:
        shutil.rmtree(d, ignore_errors=True)
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
