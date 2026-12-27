#!/usr/bin/env python3
"""The plan of all nets together keeps each net class's clearance: two nets the larger of their two (py_router/plan_together.py,
plan_run's `net_clearances`).

  python3 tests/test_plan_net_classes.py      (about 3 s)

It read the run's clearance for every net. So the via it gave a pad of a poured supply stood at the run's clearance from the
signals planned beside it, and a signal at the run's from the supply's pads, where the supply's class asks more: clearance
violations in KiCad. And its map held every other net's copper as far off a signal as that supply keeps. A net of such a class
that is routed as tracks was left out of the plan, for the search to find a way among the planned routes.

One board, 20 mm square: G poured on an inner layer, one of its pads between two bundles of six signals 0.3 mm apart; the
run's clearance is 0.15 mm.
1. G in a class of 0.4 mm: its pads' vias and tracks stand 0.4 mm from every signal, and the signals from its pads.
2. ...every signal is planned, and beside one another they stand at the run's clearance, not at G's.
3. ...and a signal goes through a gap between two pads of other nets that has room for it at 0.15 mm and not at 0.4.
4. Two supplies in the class, routed as tracks through the bundles: planned with the others, 0.4 mm from every other net and
   from one another, the signals as in 2.
5. Control: with no class of its own a via of G stands nearer than that."""
import contextlib
import io
import itertools
import os
import sys
import tempfile

import shapely
from shapely.geometry import LineString, Point, box

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'rust_router', 'tests')]
import env_knobs                                                         # noqa: E402
import plan_together as pt                                               # noqa: E402
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from routing_config import GridRouteConfig                               # noqa: E402
from test_plan_every_net import writer                                   # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
BAD = []


def check(what, ok, detail=''):
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))
    if not ok:
        BAD.append(what)


def smd(ref, net, x, y, sx=0.4, sy=0.4, layer='F.Cu'):
    return ref, x, y, net, layer, sx, sy


def plan(path, nets, poured, classes):
    """the plan of `nets`, `classes` {net name: its class's clearance} -> (the board, {net name: a net planned whole}, the copper
    {(net name, layer): what the board and the plan have there}, the supply pads given a via)"""
    pcb = parse_kicad_pcb(path)
    ids = {n.name: i for i, n in pcb.nets.items() if n.name}
    cfg = GridRouteConfig(layers=list(LAYERS), clearance=0.15, track_width=0.15, via_size=0.5, via_drill=0.3, grid_step=0.1)
    ncl = {ids[n]: c for n, c in classes.items()}
    cfg.set_net_clearances(ncl, [ids[n] for n in [*nets, *poured]])
    pt.plan_run(pcb, cfg, [(n, ids[n]) for n in nets], net_clearances=ncl, tap_ids=[ids[n] for n in poured])
    whole, taps = getattr(cfg, '_planned_routes', None) or {}, getattr(cfg, '_planned_taps', None) or []
    name, cu = {i: n for n, i in ids.items()}, {}

    def lay(net, layer, shape):
        cu.setdefault((net, layer), []).append(shape)
    for p in (p for fp in pcb.footprints.values() for p in fp.pads):
        for L in LAYERS if '*.Cu' in p.layers else [L for L in p.layers if L in LAYERS]:
            lay(p.net_name, L, box(p.global_x - p.size_x / 2, p.global_y - p.size_y / 2, p.global_x + p.size_x / 2, p.global_y + p.size_y / 2))
    for r in [*whole.values(), *taps]:
        for s in r['new_segments']:
            lay(name[s.net_id], s.layer, LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(s.width / 2, 32))
        for v, L in itertools.product(r['new_vias'], LAYERS):
            lay(name[v.net_id], L, Point(v.x, v.y).buffer(v.size / 2, 32))
    return pcb, {name[i] for i in whole}, cu, taps


def least(cu, one, others):
    """the least distance between the copper of a net of `one` and that of another net of `others`"""
    return min((shapely.union_all(a).distance(shapely.union_all(b)) for (n, L), a in cu.items() for (m, K), b in cu.items()
                if L == K and n in one and m in others and n != m), default=float('inf'))


def main():
    write = writer()
    rows = [f'{c}{k}' for c in 'SU' for k in range(6)]
    pads = [smd('G1', 'G', 10, 10), smd('G3', 'G', 4, 15), smd('G4', 'G', 16, 15)]
    for k, n in enumerate(rows):
        y = 10.6 + 0.3 * k if n[0] == 'S' else 9.4 - 0.3 * (k - 6)
        pads += [smd(f'A{k}', n, 5, y, 0.3, 0.15), smd(f'B{k}', n, 15, y, 0.3, 0.15)]
    # (T: through a gap of 0.6 mm between two bars that stand on every layer)
    pads += [smd('T1', 'T', 8, 3), smd('T2', 'T', 12, 3)]
    pads += [smd(f'W{k}{L[:-3]}', 'W', 10, y, 0.4, h, L) for L in LAYERS for k, (y, h) in enumerate(((1.35, 2.7), (4.8, 3.0)))]
    # (V and X: side by side at the bundles' ends, on either side)
    pads += [smd('V1', 'V', 2.5, 10.4), smd('V2', 'V', 17.5, 10.4), smd('X1', 'X', 2.5, 9.6), smd('X2', 'X', 17.5, 9.6)]
    pour = [('G', 'In1.Cu', [(0.5, 0.5), (19.5, 0.5), (19.5, 19.5), (0.5, 19.5)])]
    with tempfile.TemporaryDirectory(prefix='classes_') as td:
        b = os.path.join(td, 'b.kicad_pcb')
        write(b, pads, pour)
        for own in (0.4, None):
            with contextlib.redirect_stdout(io.StringIO()):
                _pcb, whole, cu, taps = plan(b, [*rows, 'T'], ['G'], {'G': own} if own else {})
            near = least(cu, {'G'}, {*rows, 'T'})
            if own is None:
                check('5. control: with no class of its own G stands nearer than 0.4 mm to a signal', near < 0.39, f'{near:.4f} mm')
                continue
            check('1. the vias, tracks and pads of a poured supply keep its class\'s 0.4 mm from every signal',
                  near >= 0.4 - 1e-4 and len(taps) == 3, f'{near:.4f} mm, {len(taps)} of 3 pads given a via')
            apart = least(cu, set(rows), set(rows))
            check('2. the signals beside it are planned, at the run\'s clearance from one another', whole >= set(rows)
                  and 0.15 - 1e-4 <= apart < 0.2, f'{len(whole & set(rows))} of {len(rows)} planned, {apart:.4f} mm apart')
            check('3. a signal goes through a gap with room for it at the run\'s clearance and none at the supply\'s', 'T' in whole
                  and 0.15 - 1e-4 <= least(cu, {'T'}, {'W'}) < 0.4, f"{least(cu, {'T'}, {'W'}):.4f} mm" if 'T' in whole else 'not planned')
            with contextlib.redirect_stdout(io.StringIO()):
                _pcb, whole, cu, taps = plan(b, [*rows, 'T', 'V', 'X'], ['G'], dict.fromkeys('GVX', own))
            near = least(cu, {'G', 'V', 'X'}, {*rows, 'T', 'W', 'G', 'V', 'X'})
            apart = least(cu, set(rows), set(rows))
            check('4. two supplies of the class routed as tracks are planned with the signals, all at their clearances',
                  whole >= {*rows, 'V', 'X'} and near >= 0.4 - 1e-4 and 0.15 - 1e-4 <= apart < 0.2,
                  f'{len(whole & {*rows, "V", "X"})} of 14 planned, {near:.4f} mm off, the signals {apart:.4f} mm apart')
    print(f'FAILED: {len(BAD)}' if BAD else 'PASS')
    return 1 if BAD else 0


if __name__ == '__main__':
    os.environ['KICAD_PLAN_TOGETHER'] = '1'
    env_knobs.refresh()
    sys.exit(main())
