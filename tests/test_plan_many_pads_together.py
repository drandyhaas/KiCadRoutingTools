#!/usr/bin/env python3
"""The signals of many pads give way to one another in the plan, every other route a wall to them
(py_router/plan_together.py: plan_routes' `late`, with KICAD_PLAN_TOGETHER=1).

  python3 tests/test_plan_many_pads_together.py

THE ROW OF THREES. Two layers. Seven parts in a row, each with a pad of the seven-pad signals P, Q and R side by side
on the front, 0.65 mm apart, a wall bar under the row: the one way off a pad on the front is up. X and Y are two-pad
signals clear of them. Any one of the three alone takes the row on the pads' own layer, no via -- and shuts every pad of the
other two in. Together one goes by the front, the others by vias of their own and the back.

1. the control: any one of them, planned with X and Y and without its two neighbours, is whole with no via.
2. the three together: all three whole, X and Y too, and no piece of one nearer another's copper than the clearance.
   Asked in turn, the first took the row and the other two were left to the search -- and the middle pads' signal had
   no way in any order: each such net's ground was read off a reach wider than its copper's, and a cell in the wider
   reach of two of them was nobody's, a pad between two such pads closed to its centre.
3. X's and Y's routes are those of the plan made without the three (KICAD_PLAN_MAX_PADS=6), to the cell: they give way to one
   another alone.
"""
import contextlib
import io
import math
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import env_knobs                                                        # noqa: E402
import plan_together as pt                                              # noqa: E402
from kicad_parser import parse_kicad_pcb                                # noqa: E402
from routing_config import GridRouteConfig                              # noqa: E402

TRACK = CLEAR = 0.15
VIA, DRILL, STEP = 0.5, 0.3, 0.1
BAD = []


def check(what, ok, detail=''):
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def write_board(path):
    U = lambda: str(uuid.uuid4())                                       # noqa: E731
    pads = [(f'{n}{k}', round(1.0 + 2.6 * k + 0.65 * i, 2), 12.0, n, 0.4, 0.4) for k in range(7)
            for i, n in enumerate('PQR')]
    pads += [('W1', 10.0, 12.65, 'W', 19.0, 0.4), ('X1', 4.0, 3.0, 'X', 0.4, 0.4), ('X2', 9.0, 3.0, 'X', 0.4, 0.4),
             ('Y1', 4.0, 5.0, 'Y', 0.4, 0.4), ('Y2', 9.0, 5.0, 'Y', 0.4, 0.4)]
    nid = {n: i + 1 for i, n in enumerate('PQRWXY')}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user) (35 "F.Fab" user))', '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, x, y, net, sx, sy in pads:
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}")'
              ' (effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd rect (at 0 0) (size {sx} {sy}) (layers "F.Cu" "F.Mask") (net {nid[net]} "{net}")'
              f' (uuid "{U()}"))', '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 20)), ((20, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default))'
                 f' (layer "Edge.Cuts") (uuid "{U()}"))')
    with open(path, 'w') as f:
        f.write('\n'.join(L + [')']) + '\n')


def planned(board, nets, **knobs):
    """plan_run on the board for `nets` -> {net: (whole, tracks, vias)}"""
    old = {k: os.environ.pop(k) for k in list(os.environ) if k.startswith('KICAD_PLAN')}
    os.environ.update({'KICAD_PLAN_TOGETHER': '1', **{k: str(v) for k, v in knobs.items()}})
    env_knobs.refresh()
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(board)
            cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=CLEAR, track_width=TRACK, via_size=VIA,
                                  via_drill=DRILL, grid_step=STEP)
            ids = {n.name: i for i, n in pcb.nets.items()}
            pt.plan_run(pcb, cfg, [(n, ids[n]) for n in nets])
        out = {}
        for whole, got in ((True, getattr(cfg, '_planned_routes', None)), (False, getattr(cfg, '_planned_parts', None))):
            for n in nets:
                if ids[n] in (got or {}):
                    out[n] = (whole, got[ids[n]]['new_segments'], got[ids[n]]['new_vias'])
        return out, pcb
    finally:
        for k in [k for k in os.environ if k.startswith('KICAD_PLAN')]:
            os.environ.pop(k)
        os.environ.update(old)
        env_knobs.refresh()


def nearest(a, b, pcb, names):
    """the least gap between the copper of two planned nets (tracks, vias, pads), mm"""
    def items(n):
        _w, segs, vias = a if n == names[0] else b
        got = [((s.start_x, s.start_y), (s.end_x, s.end_y), {s.layer}, s.width / 2.0) for s in segs]
        got += [((v.x, v.y), (v.x, v.y), {'F.Cu', 'B.Cu'}, v.size / 2.0) for v in vias]
        for q in next(x for x in pcb.nets.values() if x.name == n).pads:       # (a pad: its square's own strokes)
            r = q.size_x / 2.0
            got += [((q.global_x - r + 0.05, y), (q.global_x + r - 0.05, y), {'F.Cu'}, 0.05)
                    for y in (q.global_y - r + 0.05, q.global_y, q.global_y + r - 0.05)]
        return got
    return min(pt._seg_dist(p, q, r, s) - w1 - w2 for p, q, l1, w1 in items(names[0]) for r, s, l2, w2 in items(names[1])
               if l1 & l2)


with tempfile.TemporaryDirectory() as td:
    b = os.path.join(td, 'threes.kicad_pcb')
    write_board(b)
    say = lambda got: {n: ('whole' if g[0] else 'in part') + f', {len(g[2])} via(s)' for n, g in sorted(got.items())}  # noqa: E731

    one = {n: planned(b, [n, 'X', 'Y'])[0].get(n) for n in 'PQR'}
    check('1. the control: each of the three, planned without the other two, is whole with no via',
          all(g and g[0] and not g[2] for g in one.values()), str(say({n: g for n, g in one.items() if g})))
    got, pcb = planned(b, ['P', 'Q', 'R', 'X', 'Y'])
    ok = all(got.get(n, (False,))[0] for n in 'PQRXY')
    gaps = {f'{m}-{n}': round(nearest(got[m], got[n], pcb, (m, n)), 3) for m, n in ('PQ', 'PR', 'QR')} if ok else {}
    check('2. the three together: all whole with the other signals, none nearer another than the clearance',
          ok and all(math.isfinite(g) and g >= CLEAR - 1e-3 for g in gaps.values()), f'{say(got)}; gaps {gaps}')
    without, _pcb = planned(b, ['P', 'Q', 'R', 'X', 'Y'], KICAD_PLAN_MAX_PADS=6)
    way = lambda g: [sorted((s.start_x, s.start_y, s.end_x, s.end_y, s.layer) for s in g[n][1]) for n in 'XY' if n in g]  # noqa: E731
    check('3. the other signals\' routes are those of the plan made without the three', way(got) == way(without)
          and set(without) == {'X', 'Y'}, f'planned without them: {say(without)}')

print(f'{len(BAD)} failed' if BAD else 'all passed')
sys.exit(1 if BAD else 0)
