#!/usr/bin/env python3
"""The sites of a pair's companion ground vias, looked at many at once (diff_pair_routing._gnd_vias_clear), against one by one (_gnd_via_pair_shortfall): on
pairs of tracks, vias and pads made by chance, the same sites clear.

  python3 tests/test_ground_vias_many_sites.py
"""
import os
import random
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(REPO, 'py_router'), os.path.join(REPO, 'rust_router')]
RUN_ALL_FAST_OK = True


def main():
    import numpy as np
    import diff_pair_routing as D
    from kicad_parser import Pad, Segment, Via
    from routing_config import GridRouteConfig
    config = GridRouteConfig(track_width=0.15, diff_pair_gap=0.15, clearance=0.13, via_size=0.45, via_drill=0.2)
    rng, bad, clear, all_of = random.Random(7), 0, 0, 0
    at = lambda: (rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5))                       # noqa: E731
    pad = lambda n, x, y: Pad(component_ref='U1', pad_number=str(n), global_x=x, global_y=y, local_x=x, local_y=y, size_x=0.5, size_y=0.3,      # noqa: E731
                              shape='rect', layers=['F.Cu'], net_id=n, net_name=f'N{n}')
    for _ in range(60):
        seg = lambda: Segment(*at(), *(at() if rng.random() < 0.9 else (0.0, 0.0)), rng.choice((0.1, 0.15)), 'F.Cu', rng.choice((1, 2)))        # noqa: E731
        segs, vias = [seg() for _k in range(rng.randint(0, 4))], [Via(*at(), 0.45, 0.2, ['F.Cu', 'B.Cu'], rng.choice((1, 2))) for _k in range(rng.randint(0, 2))]
        segs += [Segment(s.start_x, s.start_y, s.start_x, s.start_y, 0.15, 'F.Cu', 1) for s in segs[:1]]                # (one of no length)
        board = [('seg', seg())] * rng.randint(0, 1) + [('via', Via(*at(), 0.4, 0.2, ['F.Cu', 'B.Cu'], 2))] * rng.randint(0, 1)
        board += [('pad', pad(rng.choice((1, 2)), *at()))] * rng.randint(0, 1)
        sites = np.array([at() for _k in range(200)])
        got = D._gnd_vias_clear(config, 3, segs, vias, board)(*sites.T)
        want = [i for i, (x, y) in enumerate(sites.tolist()) if D._gnd_via_pair_shortfall(x, y, config, 3, segs, vias, board)[0] <= 1e-6]
        bad, clear, all_of = bad + (got != want), clear + len(want), all_of + len(sites)
    print(f'{clear} of {all_of} sites clear, {bad} of 60 pairs with another answer')
    ok = not bad and all_of / 10 < clear < all_of * 9 / 10
    print('ALL PASS' if ok else 'FAILED')
    return not ok


if __name__ == '__main__':
    sys.exit(main())
