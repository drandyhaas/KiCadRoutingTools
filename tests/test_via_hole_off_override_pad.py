#!/usr/bin/env python3
"""A via's own hole keeps the shipped board's hole rule off another net's pad whose clearance OVERRIDE is smaller.

A pad's override (`(clearance 0.02)`, a tight library part) lets a via's COPPER within 0.02 mm of it, and KiCad agrees.
It grades the HOLE apart, at `min_hole_clearance`: a 0.25/0.15 via, whose ring is 0.05, so stood 0.09 mm from such a
pad on a board whose rule was 0.1. The maps held that rule (obstacle_map._via_hole_copper_floor) only where the run
promises the declared rules (--escalation off, or no project written); by default nothing was held, on the ground that
the writeback records what was routed -- but it never records less than the clearance the run routed at.

1. The floor by default: the map's clearance, or the declared rule where that is smaller, less the via's ring; a rung
   that descends to a smaller clearance asks no more than that clearance; a run that promises the rules holds them.
2. install_layer_clearances, which every config a via map is built from passes through, gives it the board's rule.
3. The four places a pad's via keep-out is stamped (the base map, the per-net cache's, the pair partner's, the plane
   steps' own map: taps, stitching, last-resort vias): the nearest free via centre leaves the drill at the rule.
   Controls: with a rule of next to nothing each leaves it nearer (the fault); a pad with no override has the same
   cells either way, at the run's clearance and at a rung's; so has a via whose ring is as wide as the rule.
4. The writeback's measure (fix_kicad_drc_settings.step_copper_to_hole): between the run's clearance and the declared
   rule a hole may stand, and the shipped rule is then the distance. A via whose copper stood nearer such a pad than the
   run's clearance was left out as a copper violation, which it is not: the declared rule was shipped and KiCad failed
   the board on it. Controls: nearer than the pad's own clearance, or a pad with no override, it is left out.
5. The pair step's exact check of a via it lands (diff_pair_routing._via_item_shortfall) falls short by what the hole
   lacks to the same rule. Controls: a via at the rule, and one of a wide ring, do not.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from synth import RoutingBoard, make_pad                      # noqa: E402

STEP = 0.025
X = 9.985
NIL = 1e-6          # a declared rule that holds nothing
FAILS = []


def check(what, ok, got=''):
    print(('  ok   ' if ok else '  FAIL ') + what + ('' if ok else f'  [{got}]'))
    if not ok:
        FAILS.append(what)


def _cfg(via=(0.25, 0.15), rule=0.0, clearance=0.1):
    """a run's config on a board whose own hole rule is `rule` (0: it declares none)"""
    from routing_config import GridRouteConfig
    cfg = GridRouteConfig(clearance=clearance, via_size=via[0], via_drill=via[1], grid_step=STEP,
                          layers=['F.Cu', 'B.Cu'])
    cfg.board_hole_rule = rule
    return cfg


def _board(tmp, name, rule=None):
    path = os.path.join(tmp, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(RoutingBoard(w=20, h=20).text())
    if rule is not None:
        import json
        with open(path[:-4] + '_pro', 'w', encoding='utf-8') as f:
            json.dump({'board': {'design_settings': {'rules': {'min_hole_clearance': rule}}}}, f)
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return path, parse_kicad_pcb(path)


def t_value():
    print('1. the value')
    from obstacle_map import _via_hole_copper_floor
    for what, rule, clearance, want in (('no rule declared: the clearance', 0.0, 0.1, 0.1),
                                        ('a rule above the clearance: the clearance', 0.25, 0.1, 0.1),
                                        ('a rule under the clearance: the rule', 0.08, 0.1, 0.08),
                                        ('a rung at a smaller clearance: the rung\'s', 0.25, 0.09, 0.09)):
        got = _via_hole_copper_floor(_cfg(rule=rule, clearance=clearance)) + 0.05
        check(what, abs(got - want) < 1e-9, got)
    cfg = _cfg(rule=0.25)
    cfg.via_hole_clearance = 0.25
    got = _via_hole_copper_floor(cfg) + 0.05
    check('a run that promises the declared rules: the rule', abs(got - 0.25) < 1e-9, got)


def t_install(tmp):
    print('2. every config')
    from kicad_dru import install_layer_clearances
    path, pcb = _board(tmp, 'inst', 0.25)
    for what, args in (('from the input file', (None, path, pcb)), ('from the board\'s own path', (None, None, pcb)),
                       ('with a layer map given', ({'F.Cu': 0.1}, path, pcb)), ('with no board', (None, path, None))):
        cfg = _cfg()
        with contextlib.redirect_stdout(io.StringIO()):
            install_layer_clearances(cfg, *args)
        check(what, abs(cfg.board_hole_rule - 0.25) < 1e-9, cfg.board_hole_rule)


class _Spy:
    """an obstacle map that keeps the via cells it is given"""

    def __init__(self):
        self.vias = set()

    def add_blocked_vias_batch(self, a):
        self.vias |= {(int(x), int(y)) for x, y in a}

    def add_blocked_via(self, x, y):
        self.vias.add((int(x), int(y)))

    def __getattr__(self, name):
        return lambda *a, **k: None


def _cells(where, pad, cfg):
    from routing_config import GridCoord
    coord = GridCoord(STEP)
    if where == 'pair partner':
        from obstacle_map import _pad_via_keepout_cells
        return {(int(x), int(y)) for x, y in _pad_via_keepout_cells(pad, coord, cfg)}
    spy = _Spy()
    if where == 'plane steps':
        from plane_obstacle_builder import _add_pad_via_obstacle
        _add_pad_via_obstacle(spy, pad, coord, cfg)
    elif where == 'base map':
        from obstacle_map import _add_pad_obstacle
        _add_pad_obstacle(spy, pad, coord, {'F.Cu': 0, 'B.Cu': 1}, cfg)
    else:
        from obstacle_cache import _Columns, _collect_pad_obstacles
        from routing_utils import cells_of
        cells, vias = _Columns(4), _Columns(3)
        _collect_pad_obstacles(pad, coord, {'F.Cu': 0, 'B.Cu': 1}, cfg, 0.0, cells, vias)
        return {(int(x), int(y)) for a in vias for x, y in cells_of(a)}
    return spy.vias


def t_maps():
    print('3. the maps')
    # (off the grid, as a placed part stands: on it, half a grid step of cushion in two of the maps covers the hole)
    override = make_pad(1, X, 10.0, size_x=0.3, size_y=0.3)
    override.local_clearance = 0.02
    plain = make_pad(1, X, 10.0, size_x=0.3, size_y=0.3)
    row = round(10.0 / STEP)

    def hole_gap(cells, drill):
        """the drill's gap to the pad at the nearest free via centre on the pad's row"""
        x = row
        while (x, row) in cells:
            x += 1
        return x * STEP - (X + 0.15) - drill / 2.0
    for where in ('base map', 'per-net cache', 'pair partner', 'plane steps'):
        on, off = (hole_gap(_cells(where, override, _cfg(rule=r)), 0.15) for r in (0.0, NIL))
        check(f'{where}: the drill 0.1 mm off the pad', on >= 0.1 - 1e-6, f'{on:.3f}')
        check(f'{where}: control, nearer without the rule', off < 0.1 - 1e-6, f'{off:.3f}')
        check(f'{where}: a pad with no override, the same cells',
              all(_cells(where, plain, _cfg(rule=0.25, clearance=c)) == _cells(where, plain, _cfg(rule=NIL, clearance=c))
                  for c in (0.25, 0.1)))
        check(f'{where}: a ring as wide as the rule, the same cells',
              _cells(where, override, _cfg((0.45, 0.2))) == _cells(where, override, _cfg((0.45, 0.2), NIL)))


def t_writeback():
    print('4. the writeback')
    from fix_kicad_drc_settings import held_hole_clearance, step_copper_to_hole
    from synth import make_pcb, make_via
    from types import SimpleNamespace

    def measured(own, gap):
        """what the step's one via, its copper `gap` off the pad, makes of a declared rule of 0.25 at clearance 0.2"""
        pad = make_pad(1, 10.0, 10.0, size_x=0.3, size_y=0.3)
        pad.local_clearance = own
        via = make_via(10.0 + 0.15 + gap + 0.225, 10.0, net_id=2, size=0.45, drill=0.3)
        pcb = make_pcb(footprints={'U1': SimpleNamespace(reference='U1', pads=[pad])}, vias=[via])
        return held_hole_clearance(0.25, 0.2, step_copper_to_hole(pcb, [], [via], 0.25, 0.2))
    for what, own, gap, want in (('an override of 0.1, the hole 0.23 off: 0.23', 0.1, 0.155, 0.23),
                                 ('the hole at the rule: the rule', 0.1, 0.175, 0.25),
                                 ('nearer than the override: a copper violation, the rule', 0.1, 0.09, 0.25),
                                 ('no override: a copper violation, the rule', 0.0, 0.155, 0.25)):
        got = measured(own, gap)
        check(what, abs(got - want) < 1e-6, got)


def t_pair_landing():
    print('5. the pair step')
    from diff_pair_routing import _via_item_shortfall
    from synth import make_via
    pad = make_pad(1, 10.0, 10.0, size_x=0.3, size_y=0.3)
    pad.local_clearance = 0.02
    for what, via, gap, want in (('the hole 0.09 off: 0.01 short', (0.25, 0.15), 0.09, 0.01),
                                 ('the hole at the rule: none', (0.25, 0.15), 0.1, 0.0),
                                 ('a ring of 0.125, its copper 0.03 off: none', (0.45, 0.2), 0.155, 0.0)):
        x = 10.0 + 0.15 + gap + via[1] / 2.0
        got = _via_item_shortfall(x, 10.0, make_via(x, 10.0, net_id=2, size=via[0], drill=via[1]), 'pad', pad,
                                  _cfg(via), ['F.Cu', 'B.Cu'])
        check(what, abs(got - want) < 1e-6, got)


def main():
    with tempfile.TemporaryDirectory(prefix='via_hole_override_') as tmp:
        t_value()
        t_install(tmp)
        t_maps()
        t_writeback()
        t_pair_landing()
    print(f'\n{len(FAILS)} failure(s)' if FAILS else '\nPASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
