#!/usr/bin/env python3
"""The #103 blocker hint counts each frontier once.

`preexisting_blocker_hint` names up to six blockers per frontier, protecting
each as it is named. It used to call `find_route_blocker_from_frontier` for
every name, and each call re-tallied every board segment against the
frontier -- up to 16 whole-board tallies per hint, identical but for the
protected set, which the tally never reads. It now counts once per frontier
(`frontier_block_counts`) and picks each name from that tally
(`pick_frontier_blocker`). The names become rip authority (#103), so they
must come out identical, in the same order.

Pinned here, on random boards and frontiers built to tie and to put
protected nets on top:
  1. the hint's names equal the names the old loop -- one
     find_route_blocker_from_frontier call per name -- gives, in order;
  2. find_route_blocker_from_frontier equals tally + pick;
  3. the hint tallies at most once per frontier.

    python3 tests/test_blocker_hint_tally_once.py
"""
import os
import random
import sys
from types import SimpleNamespace

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
for p in (ROOT, TESTS_DIR, os.path.join(ROOT, 'py_router')):
    if p not in sys.path:
        sys.path.insert(0, p)

import io                                                      # noqa: E402
from contextlib import redirect_stdout                         # noqa: E402

import plane_blocker_detection as pbd                          # noqa: E402
from blocking_analysis import Cells                            # noqa: E402
from kicad_parser import Segment, Via                          # noqa: E402
from routing_config import GridRouteConfig                     # noqa: E402
from routing_diagnostics import preexisting_blocker_hint       # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name
          + (f'  {detail}' if detail else ''))


def board(rng, n_nets=14, n_segs=90, n_vias=12):
    """Copper crowded into a 6 x 6 mm square, many nets, short and long
    segments (some zero-length), so tallies tie and overlap."""
    nets = {i: SimpleNamespace(name=f'N{i}', pads=[])
            for i in range(1, n_nets + 1)}
    nets[n_nets + 1] = SimpleNamespace(name='', pads=[])   # a nameless net

    def pt():
        return round(rng.uniform(0, 6), 2), round(rng.uniform(0, 6), 2)
    segs = []
    for _ in range(n_segs):
        x1, y1 = pt()
        if rng.random() < 0.15:
            x2, y2 = x1, y1
        elif rng.random() < 0.5:
            x2, y2 = (round(min(6, x1 + rng.uniform(0, 0.6)), 2),
                      round(min(6, y1 + rng.uniform(0, 0.6)), 2))
        else:
            x2, y2 = pt()
        segs.append(Segment(x1, y1, x2, y2,
                            rng.choice([0.1, 0.2, 0.25, 0.5, 0.0]),
                            'F.Cu', rng.randint(1, n_nets + 1)))
    vias = [Via(*pt(), rng.choice([0.4, 0.6, 0.0]), 0.2, ['F.Cu', 'B.Cu'],
                rng.randint(1, n_nets + 1))
            for _ in range(n_vias)]
    return SimpleNamespace(nets=nets, segments=segs, vias=vias, zones=[],
                           source_path=None)


def frontier(rng):
    cells = set()
    for _ in range(rng.randint(1, 160)):
        cells.add((rng.randint(0, 60), rng.randint(0, 60),
                   0 if rng.random() < 0.8 else 1))
    return list(cells)


def old_tally(blocked_cells, pcb, cfg, exclude):
    """The per-segment, per-cell tally find_route_blocker_from_frontier ran
    before, as it was written: every board segment's walk, each walk
    point's whole expansion window looked up in the frontier set."""
    from bresenham_utils import walk_line
    from routing_config import GridCoord
    if not blocked_cells:
        return None
    coord = GridCoord(cfg.grid_step)
    blocked = set(blocked_cells)
    l0 = [(gx, gy) for (gx, gy, l) in blocked if l == 0]
    if not l0:
        return None
    bx0, bx1 = min(x for x, _ in l0), max(x for x, _ in l0)
    by0, by1 = min(y for _, y in l0), max(y for _, y in l0)
    counts = {}
    rh = cfg.track_width / 2
    for seg in pcb.segments:
        if seg.net_id == exclude:
            continue
        half = (seg.width if getattr(seg, 'width', 0) and seg.width > 0
                else cfg.track_width) / 2
        e = max(1, coord.to_grid_dist(half + cfg.clearance + rh))
        gx1, gy1 = coord.to_grid(seg.start_x, seg.start_y)
        gx2, gy2 = coord.to_grid(seg.end_x, seg.end_y)
        if (max(gx1, gx2) + e < bx0 or min(gx1, gx2) - e > bx1
                or max(gy1, gy2) + e < by0 or min(gy1, gy2) - e > by1):
            continue
        n = 0
        for gx, gy in walk_line(gx1, gy1, gx2, gy2):
            for ex in range(-e, e + 1):
                for ey in range(-e, e + 1):
                    if (gx + ex, gy + ey, 0) in blocked:
                        n += 1
        if n:
            counts[seg.net_id] = counts.get(seg.net_id, 0) + n
    for via in pcb.vias:
        if via.net_id == exclude:
            continue
        r = (via.size if getattr(via, 'size', 0) and via.size > 0
             else cfg.via_size) / 2
        e = max(1, coord.to_grid_dist(r + cfg.track_width / 2 + cfg.clearance))
        gx, gy = coord.to_grid(via.x, via.y)
        if (gx + e < bx0 or gx - e > bx1 or gy + e < by0 or gy - e > by1):
            continue
        n = 0
        for ex in range(-e, e + 1):
            for ey in range(-e, e + 1):
                if ex * ex + ey * ey <= e * e and (gx + ex, gy + ey, 0) in blocked:
                    n += 1
        if n:
            counts[via.net_id] = counts.get(via.net_id, 0) + n
    return counts


def old_find(blocked, pcb, cfg, exclude, protected):
    """find_route_blocker_from_frontier as written before the split."""
    counts = old_tally(blocked, pcb, cfg, exclude)
    if not counts:
        return None
    top = max(counts.keys(), key=lambda k: counts[k])
    if top in protected:
        non = {k: v for k, v in counts.items() if k not in protected}
        return max(non.keys(), key=lambda k: non[k]) if non else None
    return top


def old_hint_names(cells, near, anchors, pcb, cfg, net_id, protected):
    """The names the hint gave before: one whole-board attribution per
    name, then every net with a segment within 1 mm of an anchor."""
    from geometry_utils import point_to_segment_distance
    names = []
    for cell_set in (near, cells):
        if not cell_set:
            continue
        for _ in range(8):
            if len(names) >= 6:
                break
            b = old_find(cell_set, pcb, cfg, net_id, protected)
            if b is None:
                break
            protected.add(b)
            n = pcb.nets.get(b)
            if n and n.name:
                names.append(n.name)
    seen = set(names)
    for ax, ay in anchors:
        for s in pcb.segments:
            if s.net_id in protected or s.net_id == net_id:
                continue
            if (min(s.start_x, s.end_x) - 1.0 <= ax
                    <= max(s.start_x, s.end_x) + 1.0
                    and min(s.start_y, s.end_y) - 1.0 <= ay
                    <= max(s.start_y, s.end_y) + 1.0):
                if point_to_segment_distance(ax, ay, s.start_x, s.start_y,
                                             s.end_x, s.end_y) <= 1.0:
                    n = pcb.nets.get(s.net_id)
                    if n and n.name and n.name not in seen:
                        seen.add(n.name)
                        names.append(n.name)
                        protected.add(s.net_id)
    return names


def main():
    rng = random.Random(20261207)
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'])
    import math
    r_cells = max(4, int(2.0 / cfg.grid_step))

    print('1. the hint names what one attribution per name named, in order')
    trials = same = nonempty = 0
    for trial in range(220):
        pcb = board(rng)
        net_id = rng.randint(1, 15)
        routed = set(rng.sample(range(1, 16), rng.randint(0, 5)))
        cells = frontier(rng)
        anchors = [(rng.uniform(0, 6), rng.uniform(0, 6))
                   for _ in range(rng.randint(1, 4))]
        # the hint's near-endpoint cells, as it derives them
        near = [(gx, gy, l) for (gx, gy, l) in cells
                if any(math.hypot(gx * cfg.grid_step - ax,
                                  gy * cfg.grid_step - ay)
                       <= r_cells * cfg.grid_step for ax, ay in anchors)]
        got, held = (preexisting_blocker_hint(
            its, cfg, pcb, net_id, routed_net_ids=routed,
            return_names=True, anchors=anchors)[1] for its in (cells, Cells(cells)))
        want = old_hint_names(cells, near, anchors, pcb, cfg, net_id,
                              set(routed) | {net_id, 0})
        trials += 1
        ok = got == want == held
        same += ok
        nonempty += bool(want)
        if not ok:
            print(f'    trial {trial}: got {got} want {want}')
    check('hint names equal the one-call-per-name loop',
          same == trials, f'{same}/{trials} (with names: {nonempty})')
    check('the trials name blockers', nonempty > trials // 2,
          f'{nonempty}/{trials}')

    print('2. find_route_blocker_from_frontier is tally + pick, as before')
    agree = picks = same_tally = 0
    for trial in range(300):
        pcb = board(rng)
        cells = frontier(rng)
        exclude = rng.randint(1, 15)
        prot = set(rng.sample(range(1, 16), rng.randint(0, 8)))
        with redirect_stdout(io.StringIO()):
            got = pbd.find_route_blocker_from_frontier(cells, pcb, cfg,
                                                       exclude, prot)
        want = old_find(cells, pcb, cfg, exclude, prot)
        tally = pbd.frontier_block_counts(cells, pcb, cfg, exclude)
        fast = pbd.frontier_block_counts(cells, pcb, cfg, exclude,
                                         copper=pbd.FrontierCopper(pcb, cfg))
        old = old_tally(cells, pcb, cfg, exclude)
        held = [pbd.frontier_block_counts(Cells(cells), pcb, cfg, exclude, copper=c) for c in (None, pbd.FrontierCopper(pcb, cfg))]
        # equal counts, and the same order: ties go to the first counted
        same_tally += all(list((t or {}).items()) == list((old or {}).items()) for t in (tally, fast, *held))
        agree += (got == want == pbd.pick_frontier_blocker(tally, prot))
        picks += want is not None
    check('the tally (loop and prefix sum, of a list and of cells held as an array) is the old tally, in order',
          same_tally == 300, f'{same_tally}/300')
    check('frontier attribution = tally + pick', agree == 300,
          f'{agree}/300 ({picks} named a net)')

    print('2b. the prefix-sum tally on big frontiers and long tracks')
    same_big = 0
    for trial in range(40):
        pcb = board(rng, n_segs=200)
        for s in pcb.segments[:20]:          # long tracks across the field
            s.end_x, s.end_y = s.start_x + rng.uniform(-6, 6), s.start_y + rng.uniform(-6, 6)
        cells = list({(rng.randint(-20, 90), rng.randint(-20, 90),
                       rng.choice([0, 0, 0, 1])) for _ in range(rng.randint(50, 1500))})
        exclude = rng.randint(1, 15)
        fast = pbd.frontier_block_counts(cells, pcb, cfg, exclude,
                                         copper=pbd.FrontierCopper(pcb, cfg))
        old = old_tally(cells, pcb, cfg, exclude)
        held = pbd.frontier_block_counts(Cells(cells), pcb, cfg, exclude, copper=pbd.FrontierCopper(pcb, cfg))
        same_big += list((fast or {}).items()) == list((old or {}).items()) == list((held or {}).items())
    check('prefix-sum tally = old tally on big frontiers', same_big == 40,
          f'{same_big}/40')

    print('3. one tally per frontier')
    calls = []
    real = pbd.frontier_block_counts

    def counting(*a, **k):
        calls.append(1)
        return real(*a, **k)
    pbd.frontier_block_counts = counting
    try:
        worst = 0
        for trial in range(60):
            pcb = board(rng)
            cells = frontier(rng)
            del calls[:]
            preexisting_blocker_hint(cells, cfg, pcb, 3, return_names=True,
                                     anchors=[(3.0, 3.0)])
            worst = max(worst, len(calls))
    finally:
        pbd.frontier_block_counts = real
    check('at most one tally per frontier (two frontiers)', worst <= 2,
          f'most tallies in one hint: {worst}')

    print("4. the rings' segment lookups are the loops' tests")
    ok_near = ok_nets = 0
    for trial in range(80):
        pcb = board(rng)
        cop = pbd.FrontierCopper(pcb, cfg)
        ax, ay = rng.uniform(-1, 7), rng.uniform(-1, 7)
        want = [i for i, s in enumerate(pcb.segments)
                if min(s.start_x, s.end_x) - 1.0 <= ax <= max(s.start_x, s.end_x) + 1.0
                and min(s.start_y, s.end_y) - 1.0 <= ay <= max(s.start_y, s.end_y) + 1.0]
        ok_near += cop.near(ax, ay, 1.0) == want
        ids = set(rng.sample(range(1, 16), rng.randint(0, 6)))
        ok_nets += cop.of_nets(ids) == [i for i, s in enumerate(pcb.segments)
                                        if s.net_id in ids]
    check('near() is the anchor ring box test', ok_near == 80, f'{ok_near}/80')
    check('of_nets() is the net filter', ok_nets == 80, f'{ok_nets}/80')

    if FAILS:
        print(f'FAILED: {FAILS}')
        sys.exit(1)
    print('test_blocker_hint_tally_once: OK')


if __name__ == '__main__':
    main()
