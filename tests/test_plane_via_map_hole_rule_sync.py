#!/usr/bin/env python3
"""The plane repair's shared via map stays exact on a board with a
.kicad_dru hole_clearance rule.

The shared whole-board via map (plane_pad_tap.SharedViaMaps) is built by
plane_obstacle_builder.build_via_obstacle_map and updated incrementally: a
rip takes a net's stamps off with the per-net mirror
(obstacle_cache.precompute_via_placement_obstacles). The maps are reference
counted, so the two must stamp the same cells (#208). Under a hole_clearance
rule the mirror grew each keep-out by config.via_hole_extra (#1853) and the
builder did not: a rip took off cells the map never held, and the map read
via sites as open on the copper of the nets still there. A plane tap then
placed its via on another net's track.

Invariant: after a rip and after an added via, the shared map equals a fresh
build of the board as it stands, with the rule and without it.

    python3 tests/test_plane_via_map_hole_rule_sync.py
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

from kicad_parser import parse_kicad_pcb, Via                    # noqa: E402
from routing_config import GridRouteConfig, GridCoord            # noqa: E402
from plane_obstacle_builder import build_via_obstacle_map         # noqa: E402
from plane_pad_tap import SharedViaMaps                           # noqa: E402
from design_rules import install_design_rules                     # noqa: E402
from synth import RoutingBoard                                    # noqa: E402

HOLE_RULE = ('(version 1)\n(rule "holes"\n'
             '  (constraint hole_clearance (min 0.4mm)))\n')
FAILS = []


def check(name, cond, detail=''):
    print(('  PASS  ' if cond else '  FAIL  ') + name + (f'  [{detail}]' if detail else ''))
    if not cond:
        FAILS.append(name)


def _board(td, label, dru):
    """A plane net P (one pad) and two foreign nets whose tracks run 0.4 mm
    apart, so their via keep-outs share cells; A carries a via beside B."""
    d = os.path.join(td, label)
    os.makedirs(d)
    b = RoutingBoard(w=20, h=12)
    b.pad('P1', 3, 9, 'P', sx=0.8, sy=0.8)
    b.pad('A1', 2, 5.0, 'A', sx=0.6, sy=0.6)
    b.pad('A2', 16, 5.0, 'A', sx=0.6, sy=0.6)
    b.pad('B1', 2, 5.4, 'B', sx=0.3, sy=0.3)
    b.pad('B2', 16, 5.4, 'B', sx=0.3, sy=0.3)
    b.seg(2, 5.0, 16, 5.0, 'A', w=0.1)
    b.seg(2, 5.4, 16, 5.4, 'B', w=0.1)
    b.via(9.0, 4.6, 'A', size=0.45, drill=0.2)
    path = os.path.join(d, 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    if dru:
        with open(os.path.join(d, 'b.kicad_dru'), 'w', encoding='utf-8') as f:
            f.write(dru)
    return path


def _diff(m, pcb, cfg, plane):
    """(open in the shared map only, open in a fresh build only), over the board."""
    fresh = build_via_obstacle_map(pcb, cfg, plane, verbose=False, keepout_track_cells=False)
    c = GridCoord(cfg.grid_step)
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    cx, cy = c.to_grid((x0 + x1) / 2, (y0 + y1) / 2)
    r = int(max(x1 - x0, y1 - y0) / cfg.grid_step / 2) + 20
    a = set(m.open_via_cells_within(cx, cy, r))
    b = set(fresh.open_via_cells_within(cx, cy, r))
    return len(a - b), len(b - a)


def run(td, label, dru):
    path = _board(td, label, dru)
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    cu = list(pcb.board_info.copper_layers)
    cfg = GridRouteConfig(layers=cu, grid_step=0.05, clearance=0.1, track_width=0.1,
                          via_size=0.45, via_drill=0.2, hole_to_hole_clearance=0.25)
    with contextlib.redirect_stdout(io.StringIO()):
        install_design_rules(cfg, path, pcb)
    ids = {n.name: i for i, n in pcb.nets.items()}
    check(f'{label}: the hole rule is {"live" if dru else "absent"}',
          (cfg.hole_rules is not None) == bool(dru), str(cfg.hole_rules))
    shared = SharedViaMaps(pcb, ids['P'])
    m = None
    for _ in range(SharedViaMaps._REUSE_THRESHOLD):
        m = shared.get(cfg)
    check(f'{label}: the shared map is built', m is not None)
    if m is None:
        return
    check(f'{label}: as built, it equals a fresh build', _diff(m, pcb, cfg, ids['P']) == (0, 0))

    shared.note_net_ripped(ids['A'])
    pcb.segments[:] = [s for s in pcb.segments if s.net_id != ids['A']]
    pcb.vias[:] = [v for v in pcb.vias if v.net_id != ids['A']]
    shared.resync()
    d = _diff(m, pcb, cfg, ids['P'])
    check(f'{label}: after a rip, no site opened on the copper still there, none left shut',
          d == (0, 0), f'open only in the shared map {d[0]}, only in a fresh build {d[1]}')

    pcb.vias.append(Via(x=12.0, y=5.8, size=0.45, drill=0.2, layers=[cu[0], cu[-1]],
                        net_id=ids['B']))
    shared.note_pass_copper([])
    d = _diff(m, pcb, cfg, ids['P'])
    check(f'{label}: after an added via, it equals a fresh build',
          d == (0, 0), f'open only in the shared map {d[0]}, only in a fresh build {d[1]}')


def main():
    with tempfile.TemporaryDirectory() as td:
        run(td, 'hole rule', HOLE_RULE)
        run(td, 'no rules file', None)
    if FAILS:
        print(f'\nFAIL: {len(FAILS)} check(s): ' + '; '.join(FAILS))
        return 1
    print('\nALL CHECKS PASSED')
    return 0


if __name__ == '__main__':
    sys.exit(main())
