"""The placer's moves are weighed in the compiled library (`grid_router.Placement`).

A move is refused as soon as what has been weighed of it is dearer than the draw
allows, with a least value standing for the rest. So: a step with a limit is
taken just when the whole of what it changes is below the limit, and the steps
taken add up to the sums of a fresh placement at the same poses.

And what it is for: sixty thousand moves of a small board take a tenth of a
second. Weighed in Python they took six.
"""

import json
import os
import random
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BOARD = os.path.join(ROOT, 'kicad_files', 'esp_prog.kicad_pcb')
GROUPS = {'schema': 1, 'groups': [
    {'name': 'power', 'refs': ['U2', 'C1', 'C3'], 'anchor': 'U2'},
    {'name': 'core', 'refs': ['U1', 'Y1', 'C2', 'C4', 'R3', 'R4'], 'anchor': 'U1'}]}
FAILS = []


def ok(name, cond, detail=''):
    print(f"  {'PASS' if cond else 'FAIL'}  {name}"
          + (f"  ({detail})" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def steps():
    from placement_rig import part, placement
    rng = random.Random(4)
    parts = [part((-1.2, -0.8, 1.2, 0.8), [(-0.8, 0.0, k % 7), (0.8, 0.0, (3 * k + 1) % 7)])
             for k in range(14)]
    parts.append(part((-3, -3, 3, 3), [(x, y, (x + 2 * y) % 7) for x in (-2, 0, 2) for y in (-2, 2)]))
    where = lambda: (round(rng.uniform(2, 18), 2), round(rng.uniform(2, 18), 2), 90.0 * rng.randrange(4))
    poses = [where() for _ in parts]
    # tracks 3 mm apart: the grid is overfull in places, and some steps pay only by what they relieve it of
    make = lambda: placement(parts, poses, nets=[(1.0, True, True, True)] * 7, board=(0.0, 0.0, 20.0, 20.0),
                             weights=(2.0, 2.0, 1.0, 10.0, 2.0, 10.0, 5.0, 100.0, 500.0, 10.0, 5.0),
                             grid=(0.0, 0.0, 0.5, 40, 40, 3.0, 2))
    live = make()
    lam = live.weight(3.0)
    cost, over, wrong, taken, refused = live.totals()['cost'], live.overlap(), [], 0, 0
    for k in range(1500):
        new = [(i, *where()) for i in rng.sample(range(len(parts)), rng.choice((1, 1, 2)))]
        d, o = live.weigh(new)
        most = rng.uniform(-20.0, 30.0)
        got = live.step(new, most)
        if (got is not None) != (d + lam * o < most or d + lam * o <= 0.0):
            wrong.append((k, d + lam * o, most, got))
        if got is None:
            refused += 1
            continue
        taken += 1
        cost, over = cost + got[0], over + got[1]
        for i, *at in new:
            poses[i] = tuple(at)
    terms = live.totals()
    ok('every dear term is live', min(terms[k] for k in ('crossings', 'pad_hits', 'congestion')) > 0, terms)
    ok('steps were taken and refused', taken > 100 and refused > 100, (taken, refused))
    ok('a step is taken just when the whole of it is below the limit', not wrong, wrong[:3])
    fresh = make()
    ok('the steps add up to the sums of a fresh placement',
       abs(fresh.totals()['cost'] - cost) < 1e-6 and abs(fresh.overlap() - over) < 1e-6,
       (fresh.totals()['cost'], cost, fresh.overlap(), over))


def seconds():
    with tempfile.TemporaryDirectory() as td:
        run = lambda *a: subprocess.run([sys.executable, '-X', 'utf8', *a], capture_output=True, text=True, cwd=ROOT)
        intent, groups, js = (os.path.join(td, n) for n in ('intent.json', 'groups.json', 's.json'))
        run(os.path.join(ROOT, 'py_tools', 'check_floorplan.py'), BOARD, '--emit-intent', intent)
        with open(groups, 'w') as f:
            json.dump(GROUPS, f)
        r = run(os.path.join(ROOT, 'py_placer', 'place_simple.py'), BOARD, os.path.join(td, 's.kicad_pcb'),
                '--groups', groups, '--intent', intent, '--seed', '0', '--moves', '60000', '--json', js)
        ok('place_simple ran', os.path.exists(js), (r.stdout + r.stderr)[-400:])
        if os.path.exists(js):
            with open(js) as f:
                j = json.load(f)
            took = j['seconds']['anneal'] * 60000 / j['moves_total']
            ok('sixty thousand moves take less than three seconds', took < 3.0, f'{took:.1f} s')


if __name__ == '__main__':
    try:
        seconds()
        steps()
    finally:
        print('ALL PASS' if not FAILS else f'FAILED: {FAILS}')
    sys.exit(1 if FAILS else 0)
