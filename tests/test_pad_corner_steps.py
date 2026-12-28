#!/usr/bin/env python3
"""The router's map keeps a track and a via as far off a pad's corner as the rule asks, and no further
(routing_utils.shut_by_steps, pad_blocked_cells_array; obstacle_map._add_pad_obstacle; obstacle_cache).

  python3 tests/test_pad_corner_steps.py

The search takes a step on its two end cells alone, and round a corner the middle of a step stands nearer the pad than its
ends: 0.010 mm nearer at most on a 0.1 mm grid. Half a cell more was closed round every corner for that, for vias too, which
take no step: 0.05 mm of room on every side. Now each step is measured.

The board: pads of seven kinds (square, rounded, round, oval, chamfered), each at five angles and off the grid by a
different bit, for the grids 0.1, 0.05 and 0.025 mm; a net T that has to pass them. Three boards: 0.1 mm tracks at 0.1 mm
clearance, 0.25 mm tracks at 0.2, and the first with the solder mask open 0.17 mm past the pads, further than the clearance.

What each check pins:
  1. the rule, by hand: the cells nearer than the margin are closed, and the end nearer the pad of each step between two
     others that passes nearer; the vectorized stamp and the scalar one it is held against alike.
  2. NEVER TOO NEAR, by KiCad's own check: the twelve steps between open cells that pass each pad nearest, drawn as tracks,
     and the six open via places nearest it, drawn as vias: none nearer than the clearance, none in the pad's opening in the
     mask.
  3. NOTHING GIVEN AWAY, by KiCad's own check: of each pad's closed cells beside an open one the farthest from the pad, a
     track on it (or on its step to the open cell) and a via on it: every one is a violation.
  4. the per-net cache closes the cells the base map does.
  5. on the map of the plan's search, which looks at the two cells beside a diagonal step as well, no step that search can
     take passes a pad too near.
  6. nor does one the router's search takes for a track wider than the run's, which looks round the step for closed cells.
  7. on the map of the bus step's lanes (build_base_obstacle_map with a function for the vias) half a grid step more is kept
     round the corners, as the audit of those lanes reads them (awx/pairs.pad_corner_buffer).

Checks 2 and 3 need KiCad; without it they are left out and the file exits 77 (a skip, not a pass).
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
ANGLES = (0, 90, 45, 30, 17)
#: kind -> (shape, width, height, the rest of the pad's words)
KINDS = {'square': ('rect', 0.6, 0.6, ''), 'bar': ('rect', 0.25, 0.9, ''), 'rounded': ('roundrect', 0.3, 0.9, '(roundrect_rratio 0.25)'),
         'little rounded': ('roundrect', 0.8, 0.8, '(roundrect_rratio 0.1)'), 'round': ('circle', 0.45, 0.45, ''),
         'oval': ('oval', 0.3, 0.8, ''),
         'chamfered': ('roundrect', 0.7, 0.7, '(roundrect_rratio 0) (chamfer_ratio 0.3) (chamfer top_left bottom_right)')}
SIZES = ((0.1, 0.1, 0.4, 0), (0.25, 0.2, 0.6, 0), (0.1, 0.1, 0.4, 0.17))    # (track, clearance, via, how far the pads' mask opens past them)
WIDER = 0.05, 0.1, 0.27                         # a net's own track, this much wider than the run's


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''), flush=True)


def by_hand():
    """both stamps against the rule itself, each distance measured by shapely"""
    import numpy as np
    import shapely
    from routing_utils import ALL_STEPS, AXIS_STEPS, iter_pad_blocked_cells, pad_blocked_cells_array
    rnd, wrong, more, half = random.Random(3), {'array': 0, 'scalar': 0}, 0, 0
    cases = 150
    for k in range(cases):
        g = rnd.choice(GRIDS[:2])
        w, h, margin = rnd.uniform(.1, .7), rnd.uniform(.1, .7), rnd.choice((.1, .15, .225, .3))
        if k % 10 == 0:
            w, margin = .01, .02                    # (a pad so thin that a step goes from one side of it to the other)
        cr = rnd.choice((0, min(w, h), .5 * min(w, h), .2 * min(w, h)))
        at = 5, -7, w, h, margin, g, cr
        off = rnd.uniform(-g / 2, g / 2), rnd.uniform(-g / 2, g / 2), rnd.choice((0, 0, 30, 45, 17.3))
        pad = shapely.affinity.translate(shapely.affinity.rotate(shapely.box(-max(w - cr, 1e-9), -max(h - cr, 1e-9), max(w - cr, 1e-9),
                                                                             max(h - cr, 1e-9)), off[2], origin=(0, 0)), off[0], off[1])
        n = int((max(w, h) * 1.5 + margin) / g) + 4
        X, Y = np.meshgrid(np.arange(-n, n + 1), np.arange(-n, n + 1), indexing='ij')
        dist = shapely.distance(pad, shapely.points(X * g, Y * g)) - cr
        got = {}
        for steps in ((), AXIS_STEPS, ALL_STEPS):
            shut = dist < margin - 1e-9
            for dx, dy in steps:
                for a, b in zip(X.ravel(), Y.ravel()):
                    p, q = (a + n, b + n), (a + dx + n, b + dy + n)
                    if min(q) < 0 or max(q) > 2 * n or not max(dist[p], dist[q]) < margin + 2 * g or min(dist[p], dist[q]) < margin - 1e-9:
                        continue
                    if shapely.LineString([(a * g, b * g), ((a + dx) * g, (b + dy) * g)]).distance(pad) - cr < margin - 1e-9:
                        shut[p] |= dist[p] <= dist[q] + 1e-9
                        shut[q] |= dist[q] <= dist[p] + 1e-9
            want = {(int(a) + 5, int(b) - 7) for a, b in zip(X[shut], Y[shut])}
            got[steps] = {(int(x), int(y)) for x, y in pad_blocked_cells_array(*at, 0.0, *off, steps)}
            wrong['array'] += got[steps] != want
            wrong['scalar'] += set(iter_pad_blocked_cells(*at, 0.0, *off, steps)) != want
        more += len(got[ALL_STEPS]) - len(got[()])
        half += len(pad_blocked_cells_array(*at, g / 2, *off)) - len(got[()])
    check('1. the cells nearer than the margin close, and of each step that passes nearer the end nearer the pad: both stamps', not sum(wrong.values()),
          f'{cases} pads, with every step, the axis steps or none: {wrong} wrong; past the exact reach {more / cases:.2f} cells a pad '
          f'close for a step, half a cell round the corners closed {half / cases:.1f}')


def _u():
    return str(uuid.uuid4())


def write(path, pads, clearance, tracks=(), vias=(), mask=0):
    foot = lambda i, x, y, kind, angle: (                                                              # noqa: E731
        f'\t(footprint "t:P" (layer "F.Cu") (uuid "{_u()}") (at {x} {y})\n'
        f'\t\t(property "Reference" "P{i}" (at 0 -1 0) (layer "F.SilkS") (hide yes) (uuid "{_u()}")'
        f' (effects (font (size 1 1) (thickness 0.15))))\n'
        f'\t\t(pad "1" smd {KINDS[kind][0]} (at 0 0 {angle}) (size {KINDS[kind][1]} {KINDS[kind][2]}) (layers "F.Cu"{f' "F.Mask") (solder_mask_margin {mask}' if mask else ''}) {KINDS[kind][3]}'
        f' (net "P{i}") (uuid "{_u()}")))\n')
    layers = ('(0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (7 "B.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) '
              '(25 "Edge.Cuts" user) (35 "F.Fab" user) (33 "B.Fab" user)')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20260206) (generator "pcbnew") (generator_version "10.0")\n'
                f'\t(general (thickness 1.6))\n\t(paper "A2")\n\t(layers {layers})\n\t(setup (pad_to_mask_clearance 0))\n'
                f'\t(gr_rect (start -4 -4) (end 64 32) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts") (uuid "{_u()}"))\n'
                + ''.join(foot(i, *p[:4]) for i, p in enumerate(pads)) + foot(len(pads), -3, 31, 'round', 0).replace(f'"P{len(pads)}") (uuid', '"T") (uuid')
                + ''.join(f'\t(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width {w}) (layer "F.Cu") (net "T") (uuid "{u}"))\n'
                          for u, a, b, w in tracks)
                + ''.join(f'\t(via (at {x} {y}) (size {s}) (drill {s / 2}) (layers "F.Cu" "B.Cu") (net "T") (uuid "{u}"))\n'
                          for u, (x, y), s in vias) + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.0, 'min_track_width': 0.05, 'min_via_diameter': 0.2,
                                                           'min_through_hole_diameter': 0.1, 'min_via_annular_width': 0.05}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': clearance, 'track_width': 0.1, 'via_diameter': 0.4,
                                                 'via_drill': 0.2, 'priority': 2147483647, 'tuning_profile': ''}]}}, f)


def too_near(path, pads, clearance, tracks, vias, mask, many=150):
    """the uuids of those of `tracks` and `vias` KiCad finds nearer a pad than the clearance, or in its opening in the solder
    mask, laid `many` at a time (it lists 199 rows of a kind and no more)"""
    from kicad_oracle import find_kicad_cli
    out, items, found = path[:-10] + '.json', [*tracks, *vias], set()
    for k in range(0, len(items), many):
        lot = items[k:k + many]
        write(path, pads, clearance, [o for o in lot if len(o) == 4], [o for o in lot if len(o) == 3], mask)
        subprocess.run([find_kicad_cli(warn=False), 'pcb', 'drc', '--severity-all', '--format', 'json', '-o', out, path],
                       capture_output=True, text=True)
        with open(out, encoding='utf-8') as f:
            rows = [v for v in json.load(f)['violations'] if v['type'] in ('clearance', 'solder_mask_bridge')]
        assert len(rows) < 199, 'more rows than KiCad lists'
        found |= {i['uuid'] for v in rows for i in v['items']} & {o[0] for o in lot}
    return found


def shape_of(pad):
    """(a polygon, how far the pad's copper stands past it): exact"""
    from shapely import affinity
    from shapely.geometry import Polygon, box
    if pad.polygons:
        return Polygon(pad.polygons[0]), 0.0
    w, h = pad.size_x / 2, pad.size_y / 2
    r = min(w, h) if pad.shape in ('circle', 'oval') else pad.roundrect_rratio * 2 * min(w, h) if pad.shape == 'roundrect' else 0.0
    inner = box(-max(w - r, 1e-9), -max(h - r, 1e-9), max(w - r, 1e-9), max(h - r, 1e-9))
    return affinity.translate(affinity.rotate(inner, pad.rect_rotation, origin=(0, 0)), pad.global_x, pad.global_y), r


def swept(shut, dx, dy, r):
    """the steps (dx, dy) the search refuses a track wider than the map's own, from each cell: a closed cell within `r` cells of
    the step (rust_router's segment_blocked)"""
    import numpy as np
    n, out = int(r) + 2, np.zeros_like(shut)
    round_ = np.pad(shut, n)
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            u = min(1.0, max(0.0, (i * dx + j * dy) / (dx * dx + dy * dy)))
            if math.hypot(i - u * dx, j - u * dy) <= r:
                out |= round_[n + i:n + i + shut.shape[0], n + j:n + j + shut.shape[1]]
    return out


def closest(pads, pcb, tid, track, clearance, via, keep):
    """what the maps leave open nearest each pad, which is to stay `keep` off, and what they close farthest from it, measured
    exactly -> the test's lists"""
    import numpy as np
    import shapely
    from obstacle_cache import precompute_net_obstacles
    from obstacle_map import build_base_obstacle_map
    from routing_config import GridRouteConfig
    from routing_utils import pad_blocked_cells_array
    out = dict(open_t=[], open_v=[], shut_t=[], shut_v=[], nearest=[], plan=[], own=[], wide=[], lane=[])
    reach_t, reach_v = track / 2 + keep, via / 2 + keep
    for g in GRIDS:
        cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=g, clearance=clearance, track_width=track, via_size=via, via_drill=via / 2)
        with contextlib.redirect_stdout(io.StringIO()):
            base = build_base_obstacle_map(pcb, cfg, [tid])
            plan = build_base_obstacle_map(pcb, cfg, [tid], via_exact=True)
            lane = build_base_obstacle_map(pcb, cfg, [tid], via_exact=lambda reach: math.hypot(reach, g / math.sqrt(2)))
        for i, pad in ((i, pcb.footprints[f'P{i}'].pads[0]) for i, p in enumerate(pads) if p[4] == g):
            poly, r = shape_of(pad)
            m = int((0.6 + reach_v) / g) + 3
            gx, gy = (np.arange(-m, m + 1) + round(c / g) for c in (pad.global_x, pad.global_y))
            X, Y = np.meshgrid(gx, gy, indexing='ij')
            read = lambda f: np.array([[f(int(a), int(b)) for b in gy] for a in gx])                       # noqa: E731
            shut, shut_p = read(lambda a, b: base.is_blocked(a, b, 0)), read(lambda a, b: plan.is_blocked(a, b, 0))
            shut_v, dist = read(base.is_via_blocked), shapely.distance(poly, shapely.points(X * g, Y * g)) - r
            if not pad.polygons:
                cx, cy = round(pad.global_x / g), round(pad.global_y / g)
                want = pad_blocked_cells_array(cx, cy, pad.size_x / 2, pad.size_y / 2, reach_t, g, r, g / 2, pad.global_x - cx * g,
                                               pad.global_y - cy * g, pad.rect_rotation)
                got = read(lambda a, b: lane.is_blocked(a, b, 0))
                out['lane'].append({(int(a), int(b)) for a, b in zip(X[got], Y[got])} == {tuple(c) for c in want.tolist()})
            at = lambda k: (round(float(X[k] * g), 6), round(float(Y[k] * g), 6))                         # noqa: E731
            held = precompute_net_obstacles(pcb, pad.net_id, cfg)
            cells = {(int(a), int(b)) for a, b in zip(X[shut], Y[shut])}, {(int(a), int(b)) for a, b in zip(X[shut_v], Y[shut_v])}
            out['own'].append(cells == ({(int(a), int(b)) for a, b, l in held.blocked_cells if l == 0},
                                        {(int(a), int(b)) for a, b in held.blocked_vias}))
            free, plans, last = [], [], {}
            for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
                n = 2 * m + 1
                a = np.s_[0:n - dx, max(0, -dy):n - max(0, dy)]
                b = np.s_[dx:n, max(0, dy):n - max(0, -dy)]
                step = np.full((n, n), np.inf)
                step[a] = shapely.distance(poly, shapely.linestrings(np.stack([np.stack([X[a] * g, Y[a] * g], -1),
                                                                               np.stack([X[b] * g, Y[b] * g], -1)], -2))) - r
                for w in WIDER:
                    w += track
                    ok = ~swept(shut, dx, dy, max(cfg.track_margins_for_width(w)))
                    out['wide'].append(float(step[ok].min()) - w / 2 - keep)
                other = lambda k: (k[0] + dx, k[1] + dy)                                                  # noqa: E731
                far = step < reach_t + 3 * g
                for k in zip(*np.nonzero(far)):
                    q = other(k)
                    if not shut[k] and not shut[q]:
                        free.append((step[k], k, q))
                    if not shut_p[k] and not shut_p[q] and not (dx and dy and (shut_p[k[0], q[1]] or shut_p[q[0], k[1]])):
                        plans.append(step[k])
                    if shut[k] != shut[q]:              # (a closed cell beside an open one: the nearest thing a track there does)
                        c, o = (k, q) if shut[k] else (q, k)
                        last[c] = min(last.get(c, (np.inf,)), (min(float(step[k]), float(dist[c])), c, o))
            free.sort()
            out['open_t'] += [(_u(), at(k), at(q), track) for _d, k, q in free[:12]]
            out['nearest'].append(free[0][0] - reach_t)
            out['plan'].append(min(plans) - reach_t)
            out['shut_t'] += [(_u(), at(c), at(o), track, d - reach_t) for d, c, o in sorted(last.values())[-2:]]
            places = sorted((float(dist[k]), k) for k in zip(*np.nonzero(~shut_v & (dist < reach_v + 3 * g))))
            out['open_v'] += [(_u(), at(k), via) for _d, k in places[:6]]
            pad_v = np.pad(shut_v, 1, constant_values=True)
            edge = shut_v & ~np.min([pad_v[1 + x:n + 1 + x, 1 + y:n + 1 + y] for x in (-1, 0, 1) for y in (-1, 0, 1)], axis=0)
            out['shut_v'] += [(_u(), at(k), via, d - reach_v) for d, k in sorted((float(dist[k]), k) for k in zip(*np.nonzero(edge)))[-2:]]
    return out


def main():
    from kicad_oracle import find_kicad_cli
    from kicad_parser import parse_kicad_pcb
    by_hand()
    kicad = find_kicad_cli(warn=False) is not None
    rnd = random.Random(7)
    with tempfile.TemporaryDirectory(prefix='corner_steps_') as td, contextlib.redirect_stderr(io.StringIO()):
        pads = []                                        # (x, y, kind, angle, grid)
        for g in GRIDS:
            for kind in KINDS:
                for angle in ANGLES:
                    k = len(pads)
                    pads.append((round(4 * (k % 15) + rnd.uniform(-g, g), 6), round(4 * (k // 15) + rnd.uniform(-g, g), 6), kind, angle, g))
        for track, clearance, via, mask in SIZES:
            given = os.path.join(td, f'pads_{track}_{mask}.kicad_pcb')
            write(given, pads, clearance, mask=mask)
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(given)
            got = closest(pads, pcb, next(i for i, n in pcb.nets.items() if n.name == 'T'), track, clearance, via, max(clearance, mask))
            what = f'{track:g} mm tracks, {via:g} mm vias at {clearance:g} mm' + (f', the mask open {mask:g} mm past the pads' if mask else '')
            check(f'4. the per-net cache closes the cells the base map does ({what})', all(got['own']), f"{sum(got['own'])} of {len(got['own'])} pads")
            check(f"5. no step of the plan's search between cells open on its map passes too near ({what})", min(got['plan']) > -1e-6,
                  f"nearest {min(got['plan']) * 1000:+.2f} um from the reach")
            check(f"6. no step the search takes for a wider track on the run's map passes too near ({what})", min(got['wide']) > -1e-6,
                  f"{' / '.join(f'{track + w:g}' for w in WIDER)} mm, nearest {min(got['wide']) * 1000:+.2f} um from the need")
            check(f"7. the map of the bus step's lanes keeps half a grid step more there, as they are audited ({what})", all(got['lane']),
                  f"{sum(got['lane'])} of {len(got['lane'])} pads")
            if not kicad:
                continue
            laid = os.path.join(td, f'laid_{track}_{mask}.kicad_pcb')
            found = too_near(laid, pads, clearance, got['open_t'], got['open_v'], mask, 9999)
            check(f'2. never too near: the steps and via places left open nearest each pad ({what})', not found and min(got['nearest']) > -1e-6,
                  f"{len(got['open_t'])} tracks and {len(got['open_v'])} vias, {len(found)} too near for KiCad; the nearest step "
                  f"{min(got['nearest']) * 1000:+.2f} um from the reach")
            shut = got['shut_t'] + got['shut_v']
            found = too_near(laid, pads, clearance, [t[:4] for t in got['shut_t']], [v[:3] for v in got['shut_v']], mask)
            # (KiCad passes over what is half a micrometre short and less)
            short = {t[0] for t in shut if t[-1] < -6e-4}
            check(f'3. nothing given away: each of the last cells closed is one too near ({what})',
                  short <= found and max(t[-1] for t in shut) < 1e-9,
                  f'{len(short)} of {len(shut)} are more than 0.6 um short, {len(short & found)} of these too near for KiCad; the last '
                  f'one closed {max(t[-1] for t in shut) * 1000:+.3f} um from the reach')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    if not kicad:
        print('SKIP: no KiCad for checks 2 and 3')
    return 1 if BAD else 0 if kicad else 77


if __name__ == '__main__':
    sys.exit(main())
