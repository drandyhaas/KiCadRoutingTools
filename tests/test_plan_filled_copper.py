#!/usr/bin/env python3
"""A net's drawn, filled copper is copper inside for the route step's plan (py_router/plan_together.py: _paint, plan_routes).

  python3 tests/test_plan_filled_copper.py

The plan takes the copper of the nets it plans out of the run's base map and paints it on tables of its own, open to its net
alone. It painted a drawn area (a board-level polygon with a net) by its outline's strokes, so the ground inside it was open to
every other planned net: a via of one supply was laid inside the area of another, and the board shipped a short. The boards are
drawn here, four copper layers, and the plan is the route step's own, run in this process.

1. Every cell of the plan's tables inside the area is its net's: for a track on the area's layer, for a via on any; and no cell
   of another layer is for a track.
2. A signal whose pad is walled in on the front over the area, and whose only near place for a via is over it: no copper of its
   route in or within the clearance of the area, by check_drc of the board with the plan laid. (Control: with the area of the
   signal's own net the same place has its via.)
3. Two pads of the area's net that stand in it are joined by it: the plan gives that net no route.
4. A run that does not route the area's layer keeps its vias off it too, and off a track there.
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
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
import env_knobs                                                         # noqa: E402
import plan_together as pt                                               # noqa: E402
from check_drc import filled_graphic_shapes                              # noqa: E402
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from routing_config import GridRouteConfig                               # noqa: E402

BAD, N = [], [0]
LAYERS = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')
TRACK = CLEAR = 0.15
STEP = 0.1
VIA, DRILL = 0.5, 0.3
AREA = [(4.0, 7.0), (9.0, 7.0), (9.0, 13.0), (4.0, 13.0)]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def write(path, pads, areas=(), tracks=()):
    """a 20 x 20 mm board: `pads` [(ref, x, y, net, layer, size x, size y)], `areas` [(net, layer, outline)] drawn and filled,
    `tracks` [(net, layer, x1, y1, x2, y2)]"""
    U = lambda: str(uuid.uuid4())                                        # noqa: E731
    nid = {n: i + 1 for i, n in enumerate(sorted({p[3] for p in pads} | {a[0] for a in areas} | {t[0] for t in tracks}))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user)'
         ' (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))', '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, x, y, net, layer, sx, sy in pads:
        L += [f'\t(footprint "synth:P" (layer "{"B.Cu" if layer == "B.Cu" else "F.Cu"}") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd rect (at 0 0) (size {sx} {sy}) (layers "{layer}") (net {nid[net]} "{net}") (uuid "{U()}"))', '\t)']
    for net, layer, pts in areas:
        L.append('\t(gr_poly (pts ' + ' '.join(f'(xy {x} {y})' for x, y in pts) + f') (stroke (width 0.2) (type solid)) (fill yes)'
                 f' (layer "{layer}") (net {nid[net]}) (uuid "{U()}"))')
    for net, layer, x1, y1, x2, y2 in tracks:
        L.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {TRACK}) (layer "{layer}") (net {nid[net]}) (uuid "{U()}"))')
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 20)), ((20, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(L + [')']) + '\n')


def plan(path, nets, layers=LAYERS):
    """the plan of `nets` on the board -> (the board, {net: its result})"""
    old = {k: os.environ.pop(k) for k in list(os.environ) if k.startswith('KICAD_PLAN')}
    os.environ['KICAD_PLAN_TOGETHER'] = '1'
    env_knobs.refresh()
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            ids = {n.name: i for i, n in pcb.nets.items()}
            cfg = GridRouteConfig(layers=list(layers), clearance=CLEAR, track_width=TRACK, via_size=VIA, via_drill=DRILL, grid_step=STEP)
            pt.plan_run(pcb, cfg, [(n, ids[n]) for n in nets])
        return pcb, {n: r for n in nets for src in ('_planned_routes', '_planned_parts')
                     for r in [(getattr(cfg, src, None) or {}).get(ids[n])] if r}
    finally:
        for k in [k for k in os.environ if k.startswith('KICAD_PLAN')]:
            os.environ.pop(k)
        os.environ.update(old)
        env_knobs.refresh()


def too_near(pcb, result, own):
    """the vias and tracks of a planned result that stand in, or nearer than the clearance to, another net's drawn area"""
    out = []
    for sh in filled_graphic_shapes(pcb):
        if pcb.nets[sh.net_id].name == own:
            continue
        gap = lambda x, y: -1.0 if sh.contains(x, y) else sh.boundary_distance(x, y) - 0.1             # noqa: E731
        out += [('via', round(v.x, 2), round(v.y, 2)) for v in result['new_vias'] if gap(v.x, v.y) < v.size / 2 + CLEAR - 1e-6]
        for s in result['new_segments']:
            k = max(1, int(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / 0.05))
            if s.layer == sh.layer and any(gap(s.start_x + (s.end_x - s.start_x) * t / k, s.start_y + (s.end_y - s.start_y) * t / k)
                                           < s.width / 2 + CLEAR - 1e-6 for t in range(k + 1)):
                out.append(('track', s.start_x, s.start_y, s.end_x, s.end_y))
    return out


def main():
    smd = lambda ref, net, x, y, sx=0.4, sy=0.4, layer='F.Cu': (ref, x, y, net, layer, sx, sy)          # noqa: E731
    # S1 in a pocket of W on the front, 2.4 mm wide, over the area: its way out is a via there or none
    pocket = [smd('WL', 'W', 4.6, 10, 0.4, 3.6), smd('WR', 'W', 8.4, 10, 0.4, 3.6), smd('WU', 'W', 6.5, 8.2, 4.2, 0.4),
              smd('WD', 'W', 6.5, 11.8, 4.2, 0.4)]
    ends = [smd('S1', 'S', 6.5, 10), smd('S2', 'S', 15, 10), smd('Z1', 'Z', 13, 3), smd('Z2', 'Z', 16, 3)]
    with tempfile.TemporaryDirectory() as td:
        b = os.path.join(td, 'b.kicad_pcb')
        # 1. the tables
        write(b, [*ends, smd('P1', 'P', 15, 15), smd('P2', 'P', 17, 15)], [('P', 'B.Cu', AREA)])
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(b)
        pid = next(i for i, n in pcb.nets.items() if n.name == 'P')
        n = int(20 / STEP) + 1
        inside = [(i, j) for i in range(n) for j in range(n) if 4.0 < i * STEP < 9.0 and 7.0 < j * STEP < 13.0]
        t = pt._paint(pcb, {pid}, list(LAYERS), TRACK, CLEAR, STEP, 0, 0, n, n)
        v = (pt._paint(pcb, {pid}, list(LAYERS), VIA, CLEAR, STEP, 0, 0, n, n, via_mover=True) == pid).any(axis=0)
        open_t = sum(t[3, j, i] != pid for i, j in inside)
        open_v = sum(not v[j, i] for i, j in inside)
        check('1. every cell inside the area is its net\'s, for a track on its layer and for a via', not open_t and not open_v,
              f'{open_t} of {len(inside)} open to a track, {open_v} to a via')
        check('1. ...and none of another layer is, for a track', not any(t[li, j, i] for li in (0, 1, 2) for i, j in inside))

        # 2. the signal over it; and over an area of its own net
        for net in ('P', 'S'):
            write(b, [*ends, *pocket, smd('P1', 'P', 15, 15), smd('P2', 'P', 17, 15)], [(net, 'B.Cu', AREA)])
            pcb, got = plan(b, ['S', 'P', 'Z'])
            r = got.get('S') or {'new_vias': [], 'new_segments': []}
            if net == 'P':
                bad = too_near(pcb, r, 'S')
                check('2. a signal over another net\'s area: none of its copper in it', not bad and 'Z' in got, f'too near: {bad[:3]}')
            else:
                over = [(round(q.x, 2), round(q.y, 2)) for q in r['new_vias'] if 4 < q.x < 9 and 7 < q.y < 13]
                check('2. ...over its own net\'s: its via stands there', bool(over), f'vias over it {over}')

        # 3. two pads of the area's net in it, on its layer
        write(b, [*ends, smd('P1', 'P', 5, 8, layer='B.Cu'), smd('P2', 'P', 8, 12, layer='B.Cu')], [('P', 'B.Cu', AREA)])
        _pcb, got = plan(b, ['S', 'P', 'Z'])
        check('3. two pads of the net standing in its area: joined by it, no route of the plan', 'P' not in got and {'S', 'Z'} <= set(got),
              f'planned {sorted(got)}')

        # 4. a run on the two outer layers, the area, then a track, on an inner one
        for what, kw in (('area', dict(areas=[('P', 'In1.Cu', AREA)])),
                         ('track', dict(tracks=[('P', 'In1.Cu', 5.0, 10.0 + d, 8.2, 10.0 + d) for d in (-1.0, -0.5, 0.0, 0.5, 1.0)]))):
            write(b, [*ends, *pocket, smd('P1', 'P', 15, 15), smd('P2', 'P', 17, 15)], **kw)
            pcb, got = plan(b, ['S', 'P', 'Z'], layers=('F.Cu', 'B.Cu'))
            r = got.get('S') or {'new_vias': [], 'new_segments': []}
            bad = too_near(pcb, r, 'S') if what == 'area' else [
                (round(q.x, 2), round(q.y, 2)) for q in r['new_vias'] for s in pcb.segments if s.layer == 'In1.Cu'
                and 4.9 < q.x < 8.3 and abs(q.y - s.start_y) < VIA / 2 + CLEAR + TRACK / 2 - 1e-6]
            check(f'4. ...the {what} on a layer the run does not route: no via of the signal at it', not bad and 'Z' in got, f'{bad[:3]}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
