#!/usr/bin/env python3
"""The route step's plan reads a via's reach ONE way, whichever of its tables holds the via, and a cell at exactly the
reach is open (py_router/plan_together.py: _paint, plan_base; obstacle_map.build_base_obstacle_map's `via_exact`).

  python3 tests/test_plan_one_reach.py

A planned net's via was painted by the plan at its exact reach -- half the via, the clearance, half a track -- and any
other net's via was read off the run's base map, which rounds that reach up to whole cells and adds a quarter cell for
the router's own search. Between two vias two reaches apart the way of one track, standing exactly the clearance off
both, was open or closed by which nets the plan happened to plan: finish a neighbour's net and a net beside it had no
way, with no copper laid anywhere near it. And the painted reach, compared `<=` on cell centres counted from the
board's origin, closed the cell at exactly the reach on one side of a via and left it open on the other.

1. the paint: the four cells at exactly the reach of one via, east, west, north and south, are free -- and the cells
   one nearer are the via's net's;
2. the same via painted (its net planned) and stamped in the plan's base map (its net not planned) closes the same
   cells to a track, and the same places to a via;
3. a net whose only way is between two vias two reaches apart -- a fence of vias from edge to edge of the board, on
   every layer -- has that way whether the fence's nets are planned, are not, or are some of each, and its route
   stands exactly the clearance off the two vias it passes.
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

BAD = []
N = [0]
H_, TRACK, CLR, VIA, DRILL = 0.05, 0.15, 0.1, 0.45, 0.2
REACH = VIA / 2 + CLR + TRACK / 2          # 0.4 mm: eight cells, exactly
X0, Y0, X1, Y1 = 120.0, 118.0, 132.0, 128.0
FX = 126.0                                  # the fence's line
FENCE = [round(Y0 + 0.3 + 0.8 * k, 4) for k in range(13)]      # 118.3 ... 127.9: a via 0.8 mm from the next


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path, fence=True):
    """(120, 118)-(132, 128), F.Cu and B.Cu. Net V: one via at (123.1, 122.7), no pad. With `fence`: nets F0..F12, each
    one via on the line x 126 (a via 0.3 mm inside the lower edge, the next 0.8 mm on, the last 0.1 mm inside the
    upper edge), and net A: a pad on F.Cu at (129, 123.1) and one at (131, 123.1) -- west of the fence nothing of A,
    its other pad at (122, 125)"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    names = ['V', 'A'] + [f'F{k}' for k in range(len(FENCE))]
    nets = {n: i + 1 for i, n in enumerate(names)}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user)'
         ' (25 "Edge.Cuts" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")'] + [f'\t(net {i} "{n}")' for n, i in nets.items()]

    def pad(ref, x, y, net):
        return [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
                f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
                f'\t\t(pad "1" smd circle (at 0 0) (size 0.35 0.35) (layers "F.Cu" "F.Mask") (net {nets[net]} "{net}") (uuid "{U()}"))',
                '\t)']

    def via(x, y, net):
        return f'\t(via (at {x} {y}) (size {VIA}) (drill {DRILL}) (layers "F.Cu" "B.Cu") (net {nets[net]}) (uuid "{U()}"))'
    L.append(via(123.1, 122.7, 'V'))
    if fence:
        L += pad('P1', 122, 125, 'A') + pad('P2', 130, 123.1, 'A')
        L += [via(FX, y, f'F{k}') for k, y in enumerate(FENCE)]
    for (x1, y1), (x2, y2) in (((X0, Y0), (X1, Y0)), ((X1, Y0), (X1, Y1)), ((X1, Y1), (X0, Y1)), ((X0, Y1), (X0, Y0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


with tempfile.TemporaryDirectory() as td:
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map
    import plan_together as pt
    G = lambda v: int(round(v / H_))  # noqa: E731
    layers = ['F.Cu', 'B.Cu']
    cfg = GridRouteConfig(layers=layers, clearance=CLR, track_width=TRACK, via_size=VIA, via_drill=DRILL, grid_step=H_)

    def plan_map(pcb, planned):
        """the plan's own base map, as plan_run makes it"""
        if hasattr(pt, 'plan_base'):
            return quiet(pt.plan_base, pcb, cfg, planned)
        return quiet(build_base_obstacle_map, pcb, cfg, planned)

    # ---- 1 and 2: one via, alone on the board
    b1 = os.path.join(td, 'one_via.kicad_pcb')
    board(b1, fence=False)
    pcb = quiet(parse_kicad_pcb, b1)
    ids = {n.name: i for i, n in pcb.nets.items()}
    v = next(q for q in pcb.vias if q.net_id == ids['V'])
    I0, J0 = G(X0), G(Y0)
    Wn, Hn = G(X1) - I0 + 1, G(Y1) - J0 + 1
    own = pt._paint(pcb, {ids['V']}, layers, TRACK, CLR, H_, I0, J0, Wn, Hn)
    vi, vj = G(v.x) - I0, G(v.y) - J0
    k = int(round(REACH / H_))
    at = {'east': (vi + k, vj), 'west': (vi - k, vj), 'south': (vi, vj + k), 'north': (vi, vj - k)}
    shut = sorted(d for d, (i, j) in at.items() if own[0, j, i] != 0)
    check('1. the paint leaves the four cells at exactly a via\'s reach free', not shut,
          f'closed to a track standing exactly the clearance off the via: {", ".join(shut)}' if shut else '')
    inner = {'east': (vi + k - 1, vj), 'west': (vi - k + 1, vj), 'south': (vi, vj + k - 1), 'north': (vi, vj - k + 1)}
    check('   ...and the cells one nearer are the via\'s net\'s',
          all(own[0, j, i] == ids['V'] for i, j in inner.values()), str({d: int(own[0, j, i]) for d, (i, j) in inner.items()}))
    base = plan_map(pcb, [])
    r = k + 4
    win = [(i, j) for i in range(vi - r, vi + r + 1) for j in range(vj - r, vj + r + 1)]
    more = [(i, j) for i, j in win if base.is_blocked(I0 + i, J0 + j, 0) and own[0, j, i] == 0]
    less = [(i, j) for i, j in win if not base.is_blocked(I0 + i, J0 + j, 0) and own[0, j, i] != 0]
    far = max((math.hypot(i - vi, j - vj) for i, j in more), default=0.0)
    check('2. a via closes the same cells to a track, painted or read off the plan\'s base map', not more and not less,
          f'the base map alone closes {len(more)} cell(s), out to {far:.2f} cells from the via against a reach of '
          f'{REACH / H_:g}; the paint alone {len(less)}' if more or less else '')
    pv = pt._paint(pcb, {ids['V']}, layers, VIA, CLR, H_, I0, J0, Wn, Hn)
    r = int(round((VIA + CLR) / H_)) + 4
    win = [(i, j) for i in range(vi - r, vi + r + 1) for j in range(vj - r, vj + r + 1)]
    more = [(i, j) for i, j in win if base.is_via_blocked(I0 + i, J0 + j) and pv[0, j, i] == 0]
    less = [(i, j) for i, j in win if not base.is_via_blocked(I0 + i, J0 + j) and pv[0, j, i] != 0]
    check('   ...and the same places to another via', not more and not less,
          f'the base map alone closes {len(more)} place(s), the paint alone {len(less)}' if more or less else '')

    # ---- 3: the fence
    b3 = os.path.join(td, 'fence.kicad_pcb')
    board(b3)
    pcb = quiet(parse_kicad_pcb, b3)
    ids = {n.name: i for i, n in pcb.nets.items()}
    fnets = [ids[f'F{k_}'] for k_ in range(len(FENCE))]
    for label, planned in (('every net of the fence planned', fnets), ('none of them planned', []),
                           ('every other one planned', fnets[::2])):
        nets = [ids['A']] + planned
        routes, rep = pt.plan_routes(pcb, cfg, nets, plan_map(pcb, nets))
        way = [(gx * H_, gy * H_) for w, *_e in routes.get(ids['A']) or [] for gx, gy, _li in w]
        gap = min((math.hypot(x - FX, y - fy) for x, y in way for fy in FENCE), default=None)
        boxed = 'A' in set(rep['boxed'])
        check(f'3. the way between two vias two reaches apart, {label}: the net has it', not boxed and bool(way),
              'NO WAY: a track standing exactly the clearance off both vias is read closed' if boxed else '')
        check('   ...and its route stands exactly the clearance off the vias it passes',
              gap is not None and abs(gap - REACH) < 1e-6,
              f'its centre comes {gap:.6f} mm from a via\'s, the reach {REACH:g}' if gap is not None else 'no route')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
