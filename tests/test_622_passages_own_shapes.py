#!/usr/bin/env python3
"""The solve's PASSAGES: how many lanes one layer holds where they pass what stands on it (awx/whole_passages.py:
passage_rows; awx/whole_frame.py: lane_room; awx/whole_solve.py).

  python3 tests/test_622_passages_own_shapes.py

The solve prices a lane too many in a gap at a hundred vias. It read what stands there by boxes and put every lane in the
gap nearest its line: eight of 62 plans that were laid clean had been charged so, five lanes in one gap between two vias
with open board on either side. Now each thing stands by its own shape, and a lane is held to a gap only near its own end,
where it runs in it; elsewhere it passes on either side. This pins:

1. the rows are sound: whatever way the lanes of a layer can stand in its gaps -- near its end a lane in its own, any
   other in any -- no row says they cannot; and where the lanes near the ends or all together are too many, one does;
2. on a made board, five lanes on one layer pass two vias of another net that leave one lane's room between them: they stay
   on their layer, no via, nothing over;
3. where a wall of pads on that layer leaves room for two of them, no more than two stay on it.
(What each thing covers by its own shape: tests/test_622_round_room.py.)"""
import itertools
import json
import math
import os
import random
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
RULES = ('clearance=0.1 track=0.1 via_size=0.45 via_drill=0.2 grid=0.025 hole_to_hole=0.2 edge_clearance=0.2 fan_track=0.1 '
         'lane_pitch=0.3 exit_pitch=0.32 track_floor=0.0 via_floor=0.0 drill_floor=0.0 ring_floor=0.0')
BAR, PITCH = 0.05 + 0.105 + 0.0125, 0.23
BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def rows():
    """1: against every way the lanes can stand in the gaps"""
    import whole_passages as wp
    if not hasattr(wp, 'passage_rows'):
        check('1. what a layer\'s gaps hold is one rule (passage_rows)', False, 'none')
        return
    rng, unsound, blind = random.Random(3), [], 0
    for _ in range(400):
        runs, x = [], -3.0
        for _r in range(rng.randint(1, 3)):
            x += rng.uniform(0.3, 1.0)
            w = rng.choice((0.0, 0.1, 0.24, 0.5, 0.8))
            runs.append((x, x + w, 'a', 'b'))
            x += w
        pair = rng.random() < 0.4
        lanes = [(f'l{i}', rng.uniform(-3, x + 0.5), PITCH * (rng.choice((1, 1, 2)) if pair else 1), rng.random() < 0.5) for i in range(rng.randint(1, 5))]
        own = [next((j for j, r in enumerate(runs) if r[0] <= o <= r[1]), None) if e else None for _n, o, _w, e in lanes]
        whole = all(w == PITCH for _n, _o, w, _e in lanes)
        room = [(int((r[1] - r[0]) / PITCH + 1e-6) + 1) * PITCH if whole else r[1] - r[0] + PITCH for r in runs]
        got = wp.passage_rows(runs, lanes, PITCH)
        # (single lanes: whole ones to a gap; with a pair among them, by width)
        for k in range(1, len(lanes) + 1):
            for on in itertools.combinations(range(len(lanes)), k):
                fits = all(sum(lanes[i][2] for i in on if own[i] == j) <= room[j] + 1e-9 for j in range(len(runs))) \
                    and sum(lanes[i][2] for i in on) <= sum(room) + 1e-9
                names = {lanes[i][0] for i in on}
                says = all(sum(w for n, _o, w, _e in lanes if n in names and n in ns) <= rm + 1e-9 for ns, _ab, rm in got)
                if fits and not says:
                    unsound.append((runs, lanes, on))
                blind += says and not fits
    check('1. no row forbids what the gaps hold, in 400 made columns, every choice of lanes', not unsound, unsound[:1])
    check('1. ...and every choice that is too many is forbidden by one', blind == 0, blind)
    check('1. a layer shut across the way is no row\'s (a layer wall\'s)', wp.passage_rows([], [('a', 0.0, PITCH, True)], PITCH) == [])


def solved(td, name, things, lanes=5, step=0.3, way=9.0, x_tooth=1.0):
    """the solve of `lanes` lanes `step` apart, all of them on F.Cu at both ends, past the board text `things`: (its plan, what
    it printed)"""
    path, X, names = os.path.join(td, f'{name}.kicad_pcb'), x_tooth + way + 1.0, [f'L{i + 1}' for i in range(lanes)]
    ys = [step * (i - (lanes - 1) / 2) for i in range(lanes)]
    pads = ''.join(f'    (pad "{i + 1}" smd rect (at 0 {y:.3f}) (size 0.4 {min(0.2, step - 0.1):.3f}) (layers "F.Cu") (net {i + 1} "{n}"))\n'
                   for i, (n, y) in enumerate(zip(names, ys)))
    with open(path, 'w') as f:
        f.write('(kicad_pcb (version 20240108) (generator "test")\n  (general (thickness 1.6))\n  (layers (0 "F.Cu" signal) '
                '(1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n  (net 0 "")\n'
                + ''.join(f'  (net {i + 1} "{n}")\n' for i, n in enumerate(names)) + f'  (net {lanes + 1} "OTHER")\n'
                + f'  (footprint "S" (layer "F.Cu") (at 0 0)\n    (property "Reference" "S1" (at 0 0) (layer "F.SilkS"))\n{pads}  )\n'
                + f'  (footprint "D" (layer "F.Cu") (at {X} 0)\n    (property "Reference" "D1" (at 0 0) (layer "F.SilkS"))\n{pads}  )\n'
                + ''.join(f'  (segment (start 0 {y:.3f}) (end {x_tooth} {y:.3f}) (width 0.1) (layer "F.Cu") (net {i + 1}))\n'
                          f'  (segment (start {X} {y:.3f}) (end {X - 1} {y:.3f}) (width 0.1) (layer "F.Cu") (net {i + 1}))\n' for i, y in enumerate(ys))
                + things.format(other=f'(net {lanes + 1})') + f'  (gr_rect (start -6 -8) (end {X + 6} 8) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))\n)\n')
    with open(path[:-len('.kicad_pcb')] + '.plan.json', 'w') as f:
        json.dump({'escape': True, 'ends': {n: [[x_tooth, y], [X - 1, y]] for n, y in zip(names, ys)}, 'tooth_layer': {n: 'F.Cu' for n in names},
                   'dest_layer': {n: 'F.Cu' for n in names}, 'tooth_dir': {n: [1, 0] for n in names}, 'stub_dir': {n: [-1, 0] for n in names}}, f)
    out = os.path.join(td, f'{name}.json')
    env = dict(os.environ, BENCH=path, NETS=','.join(names), DEST='D1', AWX_RULES=RULES, STAGE_CACHE='0', ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu',
               SOLVE_UNPROVED='1', SOLVE_CROWD='1')
    p = subprocess.run([sys.executable, 'whole_solve.py', out], cwd=os.path.join(ROOT, 'awx'), env=env, capture_output=True, text=True)
    if 'ortools' in p.stderr and 'ModuleNotFoundError' in p.stderr:
        print('SKIP: no ortools')
        raise SystemExit(77)
    if p.returncode:
        raise SystemExit(f'BROKEN TEST: whole_solve ended {p.returncode} on {name}: {(p.stderr or p.stdout)[-700:]}')
    with open(out) as f:
        return json.load(f), p.stdout


def wall(x, ys, layer='F.Cu', w=0.4):
    """a part's pads in a column at x, one at each of `ys`"""
    return (f'  (footprint "W" (layer "F.Cu") (at {x} 0)\n    (property "Reference" "W{x:g}" (at 0 0) (layer "F.SilkS"))\n'
            + ''.join(f'    (pad "{i + 1}" smd rect (at 0 {y}) (size {w} {h}) (layers "{layer}") {{other}})\n' for i, (y, h) in enumerate(ys)) + '  )\n')


def main():
    rows()
    with tempfile.TemporaryDirectory() as td:
        said = lambda J: (sum(len(c) for c in J['changes'].values()), [(g[1], g[2], g[5]) for g in J.get('pass_over') or []])        # noqa: E731
        via = lambda y: f'  (via (at 5.5 {y}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") {{other}})\n'     # noqa: E731
        J, log = solved(td, 'vias', via(0.41) + via(-0.41))
        check('2. five lanes past two vias with one lane\'s room between: all on their layer, no via, nothing over', said(J) == (0, []), said(J))
        # (pads on the lanes' layer across the board but for a gap of `g` in the middle: two lanes' room)
        g = 2 * BAR + PITCH + 0.05
        rest = lambda a, b: [(sg * (a + 0.2 + 0.45 * i), 0.4) for sg in (1, -1) for i in range(int((b - a) / 0.45))]        # noqa: E731
        J, log = solved(td, 'wall', wall(5.5, rest(g / 2, 7.9)))
        stay = [n for n in J['layers'] if 'F.Cu' == J['layers'][n][sum(1 for c in sorted(J['changes'][n]) if c - J['entry'][n] < 4.5)]]
        check('3. a wall of pads with room for two: no more than two stay on the layer, nothing over', len(stay) <= 2 and not said(J)[1], (stay, said(J)))
    print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
