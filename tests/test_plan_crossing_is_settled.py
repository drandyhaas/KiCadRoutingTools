#!/usr/bin/env python3
"""Which of two routes goes under the other is settled by what it costs, not by which was found first (py_router/plan_together.py:
CROSSING).

  python3 tests/test_plan_crossing_is_settled.py

The board: two columns of pads, joined straight across, and one net more, from above the one column to below the other. Its
shortest way runs across all the straight ones; a few millimetres longer, it goes round the end of a column and crosses none.
Found last, it finds them standing and goes round. Found FIRST, it lies across them; and where a route may cross another at no
price, not even for a round, nobody asks it again: the others dive under it, two vias each, up to 16 on this board.

1. The net across listed last: every net planned, no via (the control: there is such a way).
2. Listed first: the same, no via."""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import env_knobs  # noqa: E402
import plan_together as pt  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def write(path, n, first):
    """`n` nets straight across and the net X from above the left column to below the right one, X the `first` net or the last
    -> the nets' names in their order"""
    straight = [f'N{i}' for i in range(n)]
    nets = ['X'] + straight if first else straight + ['X']
    w, h = 22.0, 8 + 0.5 * n
    pads = [(f'A{i}', 3.0, 4 + 0.5 * i, m) for i, m in enumerate(straight)] + [(f'B{i}', w - 3.0, 4 + 0.5 * i, m) for i, m in enumerate(straight)]
    pads += [('AX', 3.0, 3.5, 'X'), ('BX', w - 3.0, 4 + 0.5 * n, 'X')]
    with open(path, 'w') as f:
        f.write('(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))\n'
                '  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n  (net 0 "")\n'
                + ''.join(f'  (net {i + 1} "{m}")\n' for i, m in enumerate(nets))
                + ''.join(f'  (footprint "P" (layer "F.Cu") (at {x} {y:.2f})\n    (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))\n'
                          f'    (pad "1" smd rect (at 0 0) (size 0.4 0.25) (layers "F.Cu") (net {nets.index(m) + 1} "{m}")))\n' for ref, x, y, m in pads)
                + f'  (gr_rect (start 0 0) (end {w} {h}) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts")))\n')
    return nets


def plan(path, nets):
    """the route step's plan of the board, the nets asked in their order -> its report"""
    got, real, old = {}, pt.plan_routes, os.environ.get('KICAD_PLAN_TOGETHER')
    os.environ['KICAD_PLAN_TOGETHER'] = '1'
    env_knobs.refresh()

    def seen(*a, **k):
        out = real(*a, **k)
        got['rep'] = out[1]
        return out
    pt.plan_routes = seen
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.15, track_width=0.15, via_size=0.5, via_drill=0.3, grid_step=0.1)
            ids = {m.name: i for i, m in pcb.nets.items()}
            pt.plan_run(pcb, cfg, [(m, ids[m]) for m in nets], tap_ids=[])
    finally:
        pt.plan_routes = real
        os.environ.pop('KICAD_PLAN_TOGETHER')
        if old is not None:
            os.environ['KICAD_PLAN_TOGETHER'] = old
        env_knobs.refresh()
    if 'rep' not in got:
        raise SystemExit('BROKEN TEST: no plan was made')
    return got['rep']


def main():
    with tempfile.TemporaryDirectory() as td:
        for n in (4, 8, 12):
            for k, (first, word) in enumerate(((False, 'last'), (True, 'first'))):
                path = os.path.join(td, f'{n}_{word}.kicad_pcb')
                rep = plan(path, write(path, n, first))
                check(f'{k + 1}. {n} nets straight across, the one across them found {word}: every net planned, no via',
                      rep['planned'] == n + 1 and rep['vias'] == 0, f"{rep['planned']} of {n + 1} net(s), {rep['vias']} via(s)")
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
