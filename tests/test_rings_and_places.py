#!/usr/bin/env python3
"""How near a track and a via may come to another net's VIA on the router's map, to its vias and pads on the maps of the
plane step, and to its vias on the map pieces of a pour are joined on: as near as the clearance asks, and no nearer, by
KiCad's own check.

  python3 tests/test_rings_and_places.py

The router's map closed a via's ground as a disc of whole cells about the cell its centre rounds to, the reach rounded up, a
quarter cell and the centre's way off its cell added: a track that has to stay 0.6 mm off a via's centre was kept 0.72 to
0.84 mm off it on a 0.1 mm grid. The maps the plane step taps by closed half a cell more all round everything, the joins'
map as much about the cell a via's centre rounds to, which let a via 0.015 mm too near on the other side. Now each is
measured from the true centre and reaches what the clearance asks, and what a step cuts past a point (routing_utils.
step_reach); on the joins' map a pad keeps its half a cell.

The boards: vias of three sizes and pads of three shapes, each a net of its own, off the grid by a different bit; a net T
that has to pass them. 0.1 mm tracks at 0.1 mm clearance, 0.25 mm tracks at 0.2; the grids 0.1, 0.05 and 0.025 mm.

What each check pins, for the map a net is routed on (`route`), the plane step's (`plane`) and the joins' (`join`):
  1. NEVER TOO NEAR, by KiCad's own check: the twelve steps between open cells nearest each via or pad, drawn as tracks, and
     the six open via places, drawn as vias; on the plane step's map also a via at places between cells, where the cells round
     it are open (plane_obstacle_builder.via_place_open).
  2. NOTHING GIVEN AWAY: each closed cell stands nearer than the reach, or than step_reach where a track's steps or places
     between cells ask it; and by KiCad's own check a via on one that is more than 0.6 um short of the clearance is too near.
  3. the same cells from the per-net cache as from the base map; and what a net's twin takes off the plane step's map is what
     its build stamped.
  4. HOLES, where their spacing asks more than the copper: a via between two cells that stand just as far off a hole as asked is
     too near and finds its place shut on the plane step's map; an open cell is as far off as asked, on the joins' map too.

Checks by KiCad are left out without it, and the file then exits 77 (a skip, not a pass).
"""
import contextlib
import io
import json
import math
import os
import random
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

BAD, N = [], [0]
GRIDS = (0.1, 0.05, 0.025)
VIAS, PADS = (0.3, 0.45, 0.6), {'rect': (0.6, 0.35, 0), 'roundrect': (0.5, 0.8, 0.2), 'circle': (0.45, 0.45, 0)}
SIZES = ((0.1, 0.1, 0.4), (0.25, 0.2, 0.6))     # (track, clearance, via)
u = lambda: str(uuid.uuid4())                   # noqa: E731


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''), flush=True)


def write(path, others, clearance, tracks=(), vias=()):
    """a board with OTHERS [(kind, x, y, grid)], a net P0, P1.. each, and T's TRACKS [(uuid, a, b, width)] and VIAS [(uuid, at, size)]"""
    foot = lambda i, x, y, kind, net: (                                                                # noqa: E731
        f'\t(footprint "t:P" (layer "F.Cu") (uuid "{u()}") (at {x} {y})\n'
        f'\t\t(property "Reference" "R{i}" (at 0 -1 0) (layer "F.SilkS") (hide yes) (uuid "{u()}") (effects (font (size 1 1) (thickness 0.15))))\n'
        f'\t\t(pad "1" smd {kind} (at 0 0) (size {PADS[kind][0]} {PADS[kind][1]}) (layers "F.Cu")'
        f'{f" (roundrect_rratio {PADS[kind][2]})" if PADS[kind][2] else ""} (net "{net}") (uuid "{u()}")))\n')
    via = lambda i, x, y, size, net: (f'\t(via (at {x} {y}) (size {size}) (drill {size / 2}) (layers "F.Cu" "B.Cu") (net "{net}")'      # noqa: E731
                                      f' (uuid "{i}"))\n')
    layers = ('(0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (7 "B.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) '
              '(25 "Edge.Cuts" user) (35 "F.Fab" user) (33 "B.Fab" user)')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20260206) (generator "pcbnew") (generator_version "10.0")\n'
                f'\t(general (thickness 1.6))\n\t(paper "A2")\n\t(layers {layers})\n\t(setup (pad_to_mask_clearance 0))\n'
                f'\t(gr_rect (start -4 -4) (end 64 32) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts") (uuid "{u()}"))\n'
                + ''.join(foot(i, x, y, k, f'P{i}') if k in PADS else via(u(), x, y, k, f'P{i}') for i, (k, x, y, _g) in enumerate(others))
                + foot(999, -3, 31, 'circle', 'T')
                + ''.join(f'\t(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width {w}) (layer "F.Cu") (net "T") (uuid "{i}"))\n'
                          for i, a, b, w in tracks)
                + ''.join(via(i, *at, size, 'T') for i, at, size in vias) + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.0, 'min_track_width': 0.05, 'min_via_diameter': 0.2,
                                                           'min_through_hole_diameter': 0.1, 'min_via_annular_width': 0.05}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': clearance, 'track_width': 0.1, 'via_diameter': 0.4,
                                                 'via_drill': 0.2, 'priority': 2147483647, 'tuning_profile': ''}]}}, f)


def too_near(path, others, clearance, tracks, vias, many=150):
    """the uuids of those of TRACKS and VIAS KiCad finds nearer than the clearance, laid MANY at a time (it lists 499 rows)"""
    from kicad_oracle import find_kicad_cli
    out, items, found = path[:-10] + '.json', [*tracks, *vias], set()
    for k in range(0, len(items), many):
        lot = items[k:k + many]
        write(path, others, clearance, [o for o in lot if len(o) == 4], [o for o in lot if len(o) == 3])
        subprocess.run([find_kicad_cli(warn=False), 'pcb', 'drc', '--severity-all', '--format', 'json', '-o', out, path],
                       capture_output=True, text=True)
        with open(out, encoding='utf-8') as f:
            rows = [v for v in json.load(f)['violations'] if v['type'] == 'clearance']
        assert len(rows) < 499, 'more rows than KiCad lists'
        found |= {i['uuid'] for v in rows for i in v['items']} & {o[0] for o in lot}
    return found


def gather(others, pcb, tid, track, clearance, via):
    """{'route' / 'plane': what the map leaves open nearest each of OTHERS, and what it closes, measured exactly}"""
    import numpy as np
    import shapely
    from obstacle_cache import precompute_net_obstacles, precompute_via_placement_obstacles
    from obstacle_map import build_base_obstacle_map
    from plane_obstacle_builder import build_routing_obstacle_map, build_via_obstacle_map, via_place_open
    from plane_region_connector import build_base_obstacles
    from routing_config import GridCoord, GridRouteConfig
    from routing_utils import step_reach
    out = {w: dict(tracks=[], vias=[], between=[], shut=[], past=[], near=[], same=[]) for w in ('route', 'plane', 'join')}
    rnd, name = random.Random(5), {n.name: i for i, n in pcb.nets.items()}
    for g in GRIDS:
        cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=g, clearance=clearance, track_width=track, via_size=via, via_drill=via / 2,
                              hole_to_hole_clearance=0.0)
        with contextlib.redirect_stdout(io.StringIO()):
            base = build_base_obstacle_map(pcb, cfg, [tid])
            join, _layers = build_base_obstacles({tid}, ['F.Cu', 'B.Cu'], pcb, cfg, track, 0.0, hole_to_hole_clearance=0.0)
            maps = {'route': (base, base), 'join': (join, join),
                    'plane': (build_routing_obstacle_map(pcb, cfg, tid, 'F.Cu', verbose=False), build_via_obstacle_map(pcb, cfg, tid, verbose=False))}
        for i, (kind, _x, _y, grid) in enumerate(others):
            if grid != g:
                continue
            nid = name[f'P{i}']
            if kind in PADS:
                p = pcb.pads_by_net[nid][0]
                x, y, w, h, r = p.global_x, p.global_y, p.size_x / 2, p.size_y / 2, PADS[kind][2] * min(PADS[kind][:2]) if kind != 'circle' else p.size_x / 2
            else:
                p = next(v for v in pcb.vias if v.net_id == nid)
                x, y, w, h, r = p.x, p.y, p.size / 2, p.size / 2, p.size / 2
            core = shapely.box(x - max(w - r, 1e-9), y - max(h - r, 1e-9), x + max(w - r, 1e-9), y + max(h - r, 1e-9))
            far = lambda geo: shapely.distance(core, geo) - r                                        # noqa: E731
            m = int((0.5 + clearance + via) / g) + 3
            gx, gy = (np.arange(-m, m + 1) + round(c / g) for c in (x, y))
            X, Y = np.meshgrid(gx, gy, indexing='ij')
            dist, k_ = far(shapely.points(X * g, Y * g)), (kind, g)
            for which, (tracks, places) in maps.items():
                o = out[which]
                shut = np.array([[tracks.is_blocked(int(a), int(b), 0) for b in gy] for a in gx])
                shut_v = np.array([[places.is_via_blocked(int(a), int(b)) for b in gy] for a in gx])
                need_t, need_v = track / 2 + clearance, via / 2 + clearance
                steps, n = [], 2 * m + 1
                for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
                    a, b = np.s_[0:n - dx, max(0, -dy):n - max(0, dy)], np.s_[dx:n, max(0, dy):n - max(0, -dy)]
                    d = far(shapely.linestrings(np.stack([np.stack([X[a] * g, Y[a] * g], -1), np.stack([X[b] * g, Y[b] * g], -1)], -2)))
                    ok = ~shut[a] & ~shut[b] & (d < need_t + 3 * g)
                    steps += [(float(q), (round(float(x1) * g, 6), round(float(y1) * g, 6)), (round(float(x1 + dx) * g, 6), round(float(y1 + dy) * g, 6)))
                              for q, x1, y1 in zip(d[ok], X[a][ok], Y[a][ok])]
                steps.sort()
                o['tracks'] += [(u(), a, b, track) for _q, a, b in steps[:12]]
                o['near'].append(steps[0][0] - need_t)
                best = np.argsort(np.where(shut_v, np.inf, dist), axis=None)[:6]
                o['vias'] += [(u(), (round(float(X.flat[k]) * g, 6), round(float(Y.flat[k]) * g, 6)), via) for k in best]
                o['near'].append(float(dist.flat[best[0]]) - need_v)
                if which == 'join' and kind in PADS:
                    continue
                # (a closed cell: how much farther off than what the clearance asks, and what is asked for the steps past a round one)
                past = lambda need: step_reach(need, g) if kind in PADS else step_reach(r + need, g) - r         # noqa: E731
                reach_t, reach_v = past(need_t), past(need_v) if which == 'plane' else need_v
                o['past'] += [(float(dist[shut].max()) - reach_t, k_, 'track'), (float(dist[shut_v].max()) - reach_v, k_, 'via')]
                o['shut'] += [(u(), (round(float(X.flat[k]) * g, 6), round(float(Y.flat[k]) * g, 6)), via)
                              for k in np.argsort(np.where(shut_v & (dist < need_v - 6e-4), -dist, np.inf), axis=None)[:3]]      # (three a thing)
                if which == 'plane':
                    coord, at = GridCoord(g), []
                    while len(at) < 4:
                        t, q = rnd.uniform(0, 2 * math.pi), rnd.uniform(0, 3 * g)
                        c = max(w, h) * 1.5 + need_v + q
                        pt = (x + c * math.cos(t), y + c * math.sin(t))
                        for s in range(200):            # (from there towards it, as far as the places stay open)
                            nx, ny = pt[0] - 0.002 * math.cos(t), pt[1] - 0.002 * math.sin(t)
                            if not via_place_open(places, nx, ny, coord):
                                break
                            pt = nx, ny
                        at.append((u(), (round(pt[0], 6), round(pt[1], 6)), via))
                    o['between'] += at
            held = precompute_net_obstacles(pcb, nid, cfg)
            only = build_base_obstacle_map(pcb, cfg, [j for j in pcb.nets if j != nid])
            out['route']['same'].append(
                {(a, b) for a in gx.tolist() for b in gy.tolist() if only.is_blocked(a, b, 0)} == {(int(a), int(b)) for a, b, l in held.blocked_cells if l == 0}
                and {(a, b) for a in gx.tolist() for b in gy.tolist() if only.is_via_blocked(a, b)} == {(int(a), int(b)) for a, b in held.blocked_vias})
            if kind not in PADS:
                twin = precompute_via_placement_obstacles(pcb, nid, cfg, ['F.Cu', 'B.Cu'], tid)
                near = {(a, b) for a in gx.tolist() for b in gy.tolist()}
                out['plane']['same'].append(
                    {(int(a), int(b)) for a, b in twin.blocked_vias} == {q for q in near if maps['plane'][1].is_via_blocked(*q)}
                    and {(int(a), int(b)) for a, b in twin.blocked_cells_by_layer['F.Cu']} == {q for q in near if maps['plane'][0].is_blocked(*q, 0)})
    return out


def holes(td):
    """[(map, grid, whether a via stands open where its hole is too near another, the nearest open cell's distance off the hole less
    what is asked, the farthest closed one's)]: a via half a cell off the grid, and the holes' spacing such that two neighbouring
    cells stand just as far off as asked: the middle between them does not"""
    from kicad_parser import parse_kicad_pcb
    from plane_obstacle_builder import build_via_obstacle_map, via_place_open
    from plane_region_connector import build_base_obstacles
    from routing_config import GridCoord, GridRouteConfig
    out = []
    for g in GRIDS:
        path, x, y, k = os.path.join(td, 'holes.kicad_pcb'), 8.0, 8.0 + g / 2, round(0.8 / g)
        write(path, [(0.3, x, y, g)], 0.1)
        pcb = parse_kicad_pcb(path)
        tid, need = next(i for i, n in pcb.nets.items() if n.name == 'T'), math.hypot(k * g, g / 2) - 1e-5
        cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=g, clearance=0.1, track_width=0.1, via_size=0.4, via_drill=0.2,
                              hole_to_hole_clearance=need - 0.075 - 0.1)
        for which, places in (('plane', build_via_obstacle_map(pcb, cfg, tid, verbose=False)),
                              ('join', build_base_obstacles({tid}, ['F.Cu', 'B.Cu'], pcb, cfg, 0.1, 0.0,
                                                            hole_to_hole_clearance=cfg.hole_to_hole_clearance)[0])):
            off = {(a, b): math.hypot(a * g - x, b * g - y) for a in range(round(x / g) - 2 * k, round(x / g) + 2 * k)
                   for b in range(round(y / g) - 2 * k, round(y / g) + 2 * k)}
            shut = {c for c in off if places.is_via_blocked(*c)}
            out.append((which, g, which == 'plane' and via_place_open(places, x + k * g, y, GridCoord(g)),
                        min(off[c] for c in off if c not in shut) - need, max(off[c] for c in shut) - need))
    return out


def main():
    from kicad_oracle import find_kicad_cli
    from kicad_parser import parse_kicad_pcb
    kicad = find_kicad_cli(warn=False) is not None
    rnd, others = random.Random(3), []
    for g in GRIDS:
        for kind in [*VIAS] * 4 + [*PADS] * 3:
            k = len(others)
            others.append((kind, round(4 * (k % 15) + rnd.uniform(-g, g), 6), round(4 * (k // 15) + rnd.uniform(-g, g), 6), g))
    with tempfile.TemporaryDirectory(prefix='rings_') as td, contextlib.redirect_stderr(io.StringIO()):
        for track, clearance, via in SIZES:
            given = os.path.join(td, f'given_{track}.kicad_pcb')
            write(given, others, clearance)
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(given)
                got = gather(others, pcb, next(i for i, n in pcb.nets.items() if n.name == 'T'), track, clearance, via)
            for which, o in got.items():
                what = f"{dict(route='the route step', plane='the plane step', join='the joins')[which]}, {track:g} mm tracks, {via:g} mm vias at {clearance:g} mm"
                if which != 'join':
                    check(f'3. {what}: a net alone closes what it does among the others', all(o['same']), f"{sum(o['same'])} of {len(o['same'])}")
                worst = max(o['past'])
                check(f'2. {what}: no cell closed past what is asked', worst[0] < 1e-6, f'the last {worst[0] * 1000:+.3f} um ({worst[1]}, {worst[2]})')
                if not kicad:
                    continue
                laid = os.path.join(td, f'laid_{track}_{which}.kicad_pcb')
                open_ = o['vias'] + o['between']
                bad = too_near(laid, others, clearance, o['tracks'], open_, 9999)
                check(f'1. {what}: never too near', not bad and min(o['near']) > -1e-6,
                      f"{len(o['tracks'])} tracks, {len(o['vias'])} vias on cells and {len(o['between'])} between them, {len(bad)} too near for KiCad; "
                      f"the nearest on cells {min(o['near']) * 1000:+.2f} um from what is asked")
                # (one at each via at a time: of several KiCad names the first)
                bad = too_near(laid, others, clearance, [], [v for k in range(3) for v in o['shut'][k::3]], len(o['shut']) // 3)
                check(f'2b. {what}: a via on the last of the closed cells is too near', len(bad) == len(o['shut']), f"{len(bad)} of {len(o['shut'])}")
        with contextlib.redirect_stdout(io.StringIO()):
            got = holes(td)
        for what, w in (('the plane step', 'plane'), ('the joins', 'join')):
            rows = [r[1:] for r in got if r[0] == w]
            check(f'4. holes, {what}: no via too near, on a cell or between two, and no cell closed past that',
                  all(not open_ and near >= 0 and past < g / 4 for g, open_, near, past in rows),
                  ', '.join(f'{g:g} mm: the nearest cell {near * 1000:+.2f} um, the last closed one {past * 1000:+.2f}' for g, _o, near, past in rows))
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    if not kicad:
        print('SKIP: no KiCad for checks 1 and 2b')
    return 1 if BAD else 0 if kicad else 77


if __name__ == '__main__':
    sys.exit(main())
