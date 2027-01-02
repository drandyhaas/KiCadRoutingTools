#!/usr/bin/env python3
"""Where the placing leaves nets in others' way, the rounds of the plan go on from where they ended (plan_together.plan_routes).

  python3 tests/test_plan_rounds_go_on.py

The rounds end when three in a row found no fewer routes on shared ground, and who is left is placed one at a time. On a crowded board some still need another's ground then. The rounds go on from there,
with ten times the patience, and who is left is placed again: what the placing did (the routes, their ground on the tables, what each cell was fought over) is undone first.

1. that is the plan with so much patience from the start, to the cell, on boards where it leaves fewer nets without a whole way;
2. where it does not, the plan is the one without it, to the cell;
3. a board whose placing leaves nobody in others' way is planned as before;
4. they end once a good half of the work of all rounds before (the routes found) has brought none better: on a board whose nets have not the room they need they took
   nine times what the plan had taken till then, and brought nothing;
5. nor do they in a route run that one at finer sizes follows (KICAD_PLAN_LEAVES): who is left has its room there."""
import contextlib
import io
import os
import random
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'py_router'), os.path.join(HERE, '..', 'rust_router')]
from test_plan_asks_neighbours import BAD, N, board, check  # noqa: E402


def crowded(seed, nets, wide, high):
    """a board of `wide` by `high` mm with `nets` nets of two pads each, anywhere: (it, the nets)"""
    rnd, names, pads, taken = random.Random(seed), [f'N{i}' for i in range(nets)], [], []
    for n in names:
        for e in 'AB':
            for _ in range(2000):
                x, y = rnd.randint(3, wide - 3) + 0.05, rnd.randint(3, high - 3) + 0.05
                if all(abs(x - a) >= 2 or abs(y - b) >= 2 for a, b in taken):
                    break
            taken.append((x, y))
            pads.append((n + e, n, x, y, 0.8, 0.8, 0))
    pcb, ids = board(names, pads, (wide, high))
    return pcb, [ids[n] for n in names]


def main():
    import plan_together as pt
    from obstacle_map import build_base_obstacle_map
    from routing_config import GridRouteConfig
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.25, track_width=0.25, via_size=0.6, via_drill=0.3, grid_step=0.1, via_cost=75)
    far = pt.STALL_ON

    def plan(at, **k):
        """the plan of the board `at`"""
        pcb, want = at
        with contextlib.redirect_stdout(io.StringIO()):
            return pt.plan_routes(pcb, cfg, want, build_base_obstacle_map(pcb, cfg, want), **k)
    taken, left, seen = [], [], []
    for at in (crowded(8, 56, 26, 22), crowded(4, 70, 30, 24)):
        without, whole = plan(at), plan(at, patience=far)
        for on in (far, pt.STALL + 1):
            got = plan(at, on=on)
            shut, begun, more, lack, now = got[1]['on']
            seen.append((on, got[1]['on']))
            if now < lack and on == far:
                taken.append(got[0] == whole[0] and got[1]['planned'] == whole[1]['planned'] > without[1]['planned'] and got[1]['rounds'] == whole[1]['rounds'] == begun + more)
            elif now >= lack:
                left.append(got[0] == without[0] and got[1]['shared'] == without[1]['shared'])
    check('1. the plan with so much patience from the start, to the cell, and more nets have a way', len(taken) >= 2 and all(taken), (taken, seen))
    check('2. where it brings nothing: the plan without it', left and all(left), (left, seen))
    # (what the log says of each round: how many routes it found again, how many are on shared ground after it)
    said = []
    shut, begun, more, lack, now = plan(crowded(8, 90, 28, 24), on=far, log=said.append)[1]['on']
    rounds = [tuple(map(int, m.groups())) for l in said for m in [re.match(r'  plan round \d+: (\d+) route\(s\) found, \d+ shared cell\(s\), (\d+) route', l)] if m][:begun + more]
    low = min(range(len(rounds)), key=lambda k: (rounds[k][1], k))
    before, idle = sum(f for f, _on in rounds[:begun]), sum(f for f, _on in rounds[max(low + 1, begun):])
    check('4. where nothing better comes they end after so much of the work of the rounds before', more < far and pt.IDLE_ON * before <= idle < pt.IDLE_ON * before + max(f for f, _on in rounds[begun:]),
          ((shut, begun, more, lack, now), before, idle, low))
    import env_knobs
    was, out = env_knobs.PLAN_LEAVES, {}
    for share in (0.0, 0.1):
        pcb, want = crowded(11, 70, 30, 24)
        env_knobs.PLAN_LEAVES = share
        with contextlib.redirect_stdout(io.StringIO()) as text:
            pt.plan_run(pcb, cfg, [(pcb.nets[n].name, n) for n in want])
        out[share] = text.getvalue()
    env_knobs.PLAN_LEAVES = was
    rounds = {share: int(re.search(r'made of them together \((\d+) round', text).group(1)) for share, text in out.items()}
    check('5. ...and not in a run that one at finer sizes follows', 'so the rounds went on' in out[0.0] and 'so the rounds went on' not in out[0.1] and rounds[0.1] < rounds[0.0], (rounds, out))
    at = crowded(0, 26, 18, 16)
    a, b = plan(at, on=far), plan(at)
    check("3. nobody in others' way: as before", 'on' not in a[1] and a[0] == b[0] and a[0], a[1].get('on'))


if __name__ == '__main__':
    try:
        import grid_router
        grid_router.plan_search
    except (ImportError, AttributeError):
        print('SKIP: the crate has no plan_search')
        sys.exit(77)
    main()
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    sys.exit(1 if BAD else 0)
