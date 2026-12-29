#!/usr/bin/env python3
"""How many vias an exposed pad gets, and where (route_planes.array_sites): a grid in the middle of the pad.

1. 1.2 mm from via to via, as many as the pad holds and sixteen at most: 4 in a pad of 2.5 mm, 9 in one of 3.2, 12 in one of 4.7 by 3.8, 16 in one of
   5.6 and no more in the tab of a large regulator, there in the middle of it;
2. wider apart where two vias of the size ask for more; nearer together in a pad too narrow for two at 1.2 mm, down to two via diameters: 4 in a pad of
   1.6 mm, 2 in one of 1.0 by 1.6; one via where no second fits, none where not one does;
3. a limit of its own: the fullest grid within it, its longer row along the pad's longer side;
4. the planes step lays it: 16 in a pad of 5.6 mm, where a grid of 1.0 mm laid 36;
5. on the metal alone: in a pad with an outline of its own, L-shaped here, no via beside it; a turned pad and a round one keep theirs;
6. over the metal and not round the pad's own point: a transistor's tab has it at one end, and a grid round that end left 4 of 16 on the metal.

    python3 tests/test_thermal_array_grid.py
"""
import math
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import test_2063_thermal_array_same_net_pad_clearance as T                 # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + name + ('' if cond or not detail else f'  -- {detail}'))
    if not cond:
        FAILS.append(name)


def main():
    from route_planes import array_sites
    from shapely.geometry import box
    sites = lambda w, h, via=0.45, drill=0.2, **kw: array_sites(box(-w / 2, -h / 2, w / 2, h / 2), via, drill, 0.25, **kw)      # noqa: E731
    apart = lambda s: min(math.dist(a, b) for i, a in enumerate(s) for b in s[:i])                                   # noqa: E731
    got = {(w, h): len(sites(w, h)) for w, h in ((2.5, 2.5), (3.2, 3.2), (4.7, 3.8), (5.6, 5.6), (10.8, 9.4))}
    check('1. by the size of the pad', got == {(2.5, 2.5): 4, (3.2, 3.2): 9, (4.7, 3.8): 12, (5.6, 5.6): 16, (10.8, 9.4): 16}, f'{got}')
    tab = sites(10.8, 9.4)
    check('1. 1.2 mm apart, in the middle', abs(apart(tab) - 1.2) < 1e-9 and max(max(map(abs, q)) for q in tab) < 1.81 and abs(sum(x for x, _y in tab)) < 1e-9, f'{apart(tab)} {max(tab)}')
    check('2. larger vias farther apart', abs(apart(sites(5.6, 5.6, 0.8, 0.4)) - 1.6) < 1e-9)
    got = {(w, h): sites(w, h) for w, h in ((1.6, 1.6), (1.35, 1.35), (1.3, 1.3), (1.0, 1.6), (1.6, 2.9), (0.4, 0.4))}
    check('2. nearer together in a narrow pad', {k: len(s) for k, s in got.items()} == {(1.6, 1.6): 4, (1.35, 1.35): 4, (1.3, 1.3): 1, (1.0, 1.6): 2, (1.6, 2.9): 6, (0.4, 0.4): 0}
          and abs(apart(got[1.6, 1.6]) - 1.15) < 1e-9 and abs(apart(got[1.35, 1.35]) - 0.9) < 1e-9, f'{got}')
    check('2. ... wholly on it', all(max(abs(x) + 0.225 - w / 2, abs(y) + 0.225 - h / 2) < 1e-9 for (w, h), s in got.items() for x, y in s), f'{got}')
    six, eight = sites(5.6, 5.3, most=6), sites(4.5, 10.0, most=8)
    check('3. a limit of its own', len(six) == 6 and len(eight) == 8 and len({y for _x, y in eight}) == 4, f'{len(six)} {eight}')
    d, ep = tempfile.mkdtemp(prefix='array_grid_'), T.EP
    try:
        T.EP = 5.6
        text = T.board('none', ep=5.6).replace('(at 2.75 1.5)', '(at 3.6 1.5)')
        vias, _log, _pcb, _gnd = T.plane(d, 'grid', text, None)
        check('4. the planes step lays it', len(vias) == 16, f'{len(vias)}')
    finally:
        T.EP = ep
        shutil.rmtree(d, ignore_errors=True)
    from obstacle_map import point_in_polygon
    from route_planes import _OpenViaMap, compute_thermal_via_array
    from routing_config import GridCoord, GridRouteConfig
    from synth import make_pad, make_pcb
    def grid(shape='rect', outline=None, turned=0.0, size=(5.6, 5.6)):
        pad = make_pad(x=50, y=50, size_x=size[0], size_y=size[1], shape=shape, layers=('F.Cu',))
        pad.polygons, pad.rect_rotation = outline or [], turned
        return compute_thermal_via_array(pad, _OpenViaMap(), GridCoord(0.1), GridRouteConfig(), 0.45, 0.2, 0.25, make_pcb())
    ell = [(47.2, 47.2), (52.8, 47.2), (52.8, 49.6), (49.6, 49.6), (49.6, 52.8), (47.2, 52.8)]
    got = {'square': len(grid()), 'turned': len(grid(turned=30.0)), 'round': len(grid('circle')), 'L': grid('custom', [ell])}
    check('5. on the metal alone', len(got['L']) == 12 and all(point_in_polygon(x, y, ell) for x, y in got['L']), f"{got['L']}")
    check('5. ... and all of it', (got['square'], got['turned'], got['round']) == (16, 16, 16), f'{got}')
    tab = grid('custom', [[(45.4, 45.0), (50.0, 45.0), (50.0, 50.0), (45.4, 50.0)]], size=(9.2, 10.0))      # (the box the parser gives it: as far to the other sides)
    check('6. over the metal of a one-sided tab', len(tab) == 16 and all(45.6 < x < 49.8 and 45.2 < y < 49.8 for x, y in tab), f'{len(tab)}: {tab}')
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
