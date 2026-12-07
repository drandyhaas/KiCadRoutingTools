#!/usr/bin/env python3
"""A grade of a board "before" and "after" a run builds each plane's fill
model once, not once per state.

The end of a route step grades its input copper and its shipped copper
through a fill model of each (the pour-cut audit, then the improvement gate).
A model left behind by one reading serves the next (`ZoneFillModel.updated`),
but only once its board is gone: both states of one grade are referenced
together, so the second state's models were built from nothing, every pad and
track of the layer stamped again. `release_fill_models` says a state has been
read for the last time, and both grades call it between their two states.

Checks, on two in-repo boards with pours:
  A. audit_pour_cuts builds each of the audited net's zones once, and its rows
     are those of two gradings that share nothing
  B. net_connectivity_map of the "after" board, the "before" board released
     and still referenced, builds nothing, and equals a map that shares
     nothing
  C. a released board still reads its own models, and a model whose update
     state was taken is rebuilt when that board's copper then moves

    python3 tests/test_pour_grade_one_build.py
"""
import contextlib
import io
import os
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from run_utils import evidence                          # noqa: E402
from kicad_parser import Segment                        # noqa: E402
import plane_fill_model as pfm                          # noqa: E402
import pour_guard                                       # noqa: E402
from improvement_gate import net_connectivity_map       # noqa: E402
from pcb_modification import bump_copper_epoch          # noqa: E402
from test_fill_model_left_behind import (Builds, read, zone_of,     # noqa: E402
                                         fresh_differences, BOARDS)

FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(f"  {'PASS' if cond else 'FAIL'} {name}" + (f'  [{detail}]' if detail and not cond else ''))


def cut_copper(pcb, layer):
    """Foreign tracks boxing in a few pads the pour on `layer` serves: a small
    cut, so the fill differs in a few places only."""
    zone = zone_of(pcb, layer)
    foreign = next(n for n in pcb.nets if n and n != zone.net_id)
    xs = [p[0] for p in zone.polygon]
    ys = [p[1] for p in zone.polygon]
    pads = [p for p in pcb.pads_by_net.get(zone.net_id, [])
            if (p.drill or 0) > 0
            and min(xs) + 3 < p.global_x < max(xs) - 3
            and min(ys) + 3 < p.global_y < max(ys) - 3]
    out = []
    for p in pads[:3]:
        x, y, h = p.global_x, p.global_y, max(p.size_x, p.size_y) / 2 + 0.6
        c = [(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h)]
        for (x1, y1), (x2, y2) in zip(c, c[1:] + c[:1]):
            out.append(Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2,
                               width=0.2, layer=layer, net_id=foreign))
    return out


def run_board(name, layer):
    print(f'{name} {layer}')
    path = evidence(os.path.join(ROOT, 'kicad_files', name))
    pcb = read(path, layer)
    zone = zone_of(pcb, layer)
    net = pcb.nets[zone.net_id].name
    n_zones = len([z for z in pcb.zones if z.net_id == zone.net_id and z.polygon])
    before = (list(pcb.segments), list(pcb.vias))
    after = (list(pcb.segments) + cut_copper(pcb, layer), list(pcb.vias))

    # the reference: each state graded with nothing to share
    def alone(copper):
        pfm._LEFT_BEHIND.clear()
        view = pfm.CopperView(pcb, *copper)
        n = pour_guard._open_pads(view, zone.net_id)
        del view
        pfm._LEFT_BEHIND.clear()
        return n
    ob, oa = alone(before), alone(after)
    check('the cut copper strands pads of the pour net (the audit has a row to '
          'report)', oa > ob, f'{ob} -> {oa}')

    # A. the audit
    pfm._LEFT_BEHIND.clear()
    with Builds() as b:
        rows = pour_guard.audit_pour_cuts(pcb, before, pcb, after, [net])
    check('A. the audit builds each zone of the net once',
          b.builds == n_zones, f'{b.builds} builds for {n_zones} zone(s)')
    check('A. ...and stamps only where the copper differs', b.windows > 0, f'{b.windows}')
    check('A. its row is that of two gradings that share nothing',
          rows == [{'net': net, 'open_pads_before': ob, 'open_pads_after': oa}], f'{rows}')

    # B. the gate's two maps
    pfm._LEFT_BEHIND.clear()
    b_board = read(path, layer)
    a_board = read(path, layer)
    a_board.segments.extend(cut_copper(a_board, layer))
    with Builds() as b:
        b_map = net_connectivity_map(b_board)
    built_before = b.builds
    pfm.release_fill_models(b_board)
    with Builds() as b:
        a_map = net_connectivity_map(a_board, reuse=(b_board, b_map))
    check('B. the "after" map builds nothing once "before" is released',
          built_before > 0 and b.builds == 0, f'{built_before} then {b.builds}')
    pfm._LEFT_BEHIND.clear()
    lone = read(path, layer)
    lone.segments.extend(cut_copper(lone, layer))
    check('B. ...and equals a map that shares nothing', a_map == net_connectivity_map(lone))
    d = fresh_differences(a_board, layer, pfm.get_zone_model(a_board, zone_of(a_board, layer)))
    check('B. ...its model a fresh build\'s', not d, '; '.join(d))

    # C. the released board
    with Builds() as b:
        again = net_connectivity_map(b_board)
    check('C. a released board reads its own models again, no build',
          b.builds == 0 and again == b_map, f'{b.builds}')
    b_board.segments.extend(cut_copper(b_board, layer)[:3])
    bump_copper_epoch(b_board)
    with Builds() as b:
        m = pfm.get_zone_model(b_board, zone_of(b_board, layer))
    d = fresh_differences(b_board, layer, m)
    check('C. its copper moved: the model is one of the new copper',
          not d, '; '.join(d))
    del b_board, a_board, lone


def main():
    for name, layer in BOARDS:
        with contextlib.redirect_stderr(io.StringIO()):
            run_board(name, layer)
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}): ' + '; '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
