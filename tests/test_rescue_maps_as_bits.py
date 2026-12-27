#!/usr/bin/env python3
"""The rescue's map of a window, held as a bit a cell, answers as one that counts who blocks each.

  python3 tests/test_rescue_maps_as_bits.py

The rescue makes a map for every window and size it asks a gap at and throws it away. Counting how many pieces of copper block a cell serves
the maps nets are taken off and put back on; here only what is lifted for the net afterwards is taken off (a part's own copper drawn round
its pad, the pad of another part that one of the net's lies on), and that is counted still. So, for windows round the pads of several nets:

1. every cell of every layer and every via place answers the same as in a map that counts all, on boards where such copper is lifted and
   where none is, at two clearances;
2. so it does at every size of via the board's nets have;
3. the lifts do lift: without them the maps hold more.
"""
import contextlib
import io
import os
import sys
import tempfile
from dataclasses import replace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

import net_rescue as NR                                                                         # noqa: E402
import obstacle_cache as OC                                                                     # noqa: E402
import obstacle_map as OM                                                                       # noqa: E402
from kicad_parser import parse_kicad_pcb                                                        # noqa: E402
from plane_pad_tap import make_local_window                                                     # noqa: E402
from routing_config import GridRouteConfig                                                      # noqa: E402
from test_pad_on_a_foreign_pad import LINE, OTHER, POWER, track, via, write                     # noqa: E402

BAD, N = [], [0]
real = OM.build_base_obstacle_map


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def the_map(pcb, window, cfg, net, counted, lift=True):
    """the rescue's own map of the window, or the same with every cell counted"""
    pcb._rescue_map_cache = None
    built = []

    def build(*a, static_base=False, **k):
        built.append(static_base)
        return real(*a, static_base=False if counted else static_base, **k)
    opens = OC.open_overlaid_cells
    OM.build_base_obstacle_map, OC.open_overlaid_cells = build, opens if lift else lambda *a: None
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            m = NR._pristine_rescue_map(window, pcb, cfg, net, {}, ('win', *window.board_info.board_bounds))
    finally:
        OM.build_base_obstacle_map, OC.open_overlaid_cells = real, opens
    return m, built


def answers(m):
    """what every cell and via place answers, whoever holds it"""
    held = m.clone_fresh()
    held.freeze_dynamic_to_static()
    return held.get_static_stats(), held.content_digest()


def main():
    base = GridRouteConfig(grid_step=0.05, clearance=0.2, track_width=0.2, via_size=0.6, via_drill=0.3, layers=['F.Cu', 'B.Cu'])
    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
        laid = [track(12, 12, 28, 12, OTHER), track(9, 8, 16, 8, POWER, 'B.Cu'), via(16, 8, POWER), track(8, 15, 13, 15, LINE)]
        boards = {'a pad on another part\'s': parse_kicad_pcb(write(tmp, 'pads', laid))}
        for name in ('esp_prog', 'watchy', 'splitflap_driver'):
            boards[name] = parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', name + '.kicad_pcb'))
    wrong, rungs, lifted, bits, maps = [], [], 0, 0, 0
    for name, pcb in boards.items():
        nets = [n for n in sorted(pcb.nets) if n and len(pcb.pads_by_net.get(n, ())) > 1]
        with contextlib.redirect_stdout(io.StringIO()):
            real(pcb, base, [])
        own = [n for n in nets if (getattr(pcb, '_graphic_own_pad_lift', None) or {}).get(n) is not None or pcb.overlaid_pads(n)]
        for net in dict.fromkeys(own + nets[:: max(1, len(nets) // 6)]):
            pad = pcb.pads_by_net[net][0]
            window = make_local_window(pcb, pad.global_x, pad.global_y, 4.0)
            for cfg in (base, replace(base, clearance=0.1, track_width=0.127, via_size=0.45),
                        replace(base, net_via_sizes={n: (0.8, 0.4) for n in nets[1::3]})):
                (got, asked), (want, _a) = the_map(pcb, window, cfg, net, False), the_map(pcb, window, cfg, net, True)
                maps, bits = maps + 1, bits + sum(asked)
                if answers(got) != answers(want):
                    wrong.append((name, pcb.nets[net].name))
                if cfg.net_via_sizes:
                    x0, y0, x1, y1 = (int(round(v / cfg.grid_step)) for v in window.board_info.board_bounds)
                    cells = [(x, y, r) for r in range(1, want.rung_count()) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1)]
                    if want.rung_count() != got.rung_count() or not cells or any(
                            got.is_via_blocked_rung(*c) != want.is_via_blocked_rung(*c) for c in cells):
                        rungs.append((name, pcb.nets[net].name, want.rung_count()))
                elif pcb.overlaid_pads(net) and cfg is base:
                    lifted += answers(got)[0] != answers(the_map(pcb, window, cfg, net, False, lift=False)[0])[0]
    check(f'1. {maps} maps of windows on {len(boards)} boards answer as the counted ones', not wrong and bits >= maps, wrong[:4] or '')
    check('2. at every size of via', not rungs, rungs[:4] or '')
    check('3. a pad of another part that ours lies on is off the map', lifted > 0, lifted)
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
