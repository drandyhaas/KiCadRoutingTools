#!/usr/bin/env python3
"""A NET IS KEPT FROM ANOTHER BY THE LARGER OF THEIR TWO CLASSES, not by the widest class of the call.

  python3 tests/test_classes_net_by_net.py

route.py and route_diff.py kept every net they route as far from all copper as the widest class among those nets asks: with one net of a
class of 0.75 mm in the call, two others that nothing speaks of kept 0.75 mm from each other's copper too, and found no way through gaps
that are theirs. The map the nets share holds what every one of them keeps, and a net whose class asks more has the rest closed to it
while it routes (GridRouteConfig.classes_net_by_net, obstacle_cache.class_rest).

1. The settings: the shared value is the least of the routed nets' classes, the class itself where all are in one; for_nets.
2. The map a net is routed on is the one built for it alone, cell for cell, the ordinary net's and the one of the wider class, beside tracks,
   vias, pads, a pad and a line of no net and a bare hole, for a via of the run's size and of a net's own; so is the map of a pair's middle
   line for its tracks (a build for one net rounds the ground its vias keep from a pad's corner a little further out), and the map its
   legs are laid on where it is built of a coupled middle and single legs; and after the route the shared map is as it was.
3. The pair step on a board with a slot that an ordinary pair fits through, with a pair of a wider class in the same call: both are laid,
   and the wider class is kept. Alone the ordinary pair is laid the same way.
4. The same of the route step's search, for single nets that no plan is made for: laid when their turn comes, not in the retry that a net
   left open had at its own clearance once all others lay (#1618).
5. The question whether a net can still be joined (ways_on), which a pair gives way by, is asked at the net's own distance: through a slot
   that lets an ordinary net pass one of the wider class has no way, whatever other class is in the call.
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

BAD = []


def check(what, good, detail=''):
    if not good:
        BAD.append(what)
    print(('ok   ' if good else 'FAIL ') + what + (f' -- got {str(detail)[:500]}' if detail != '' and not good else ''), flush=True)


NETS = ['', 'P_P', 'P_N', 'H_P', 'H_N', 'W1', 'W2']
WIDE = 0.6


def board(path, slot, pairs=True):
    """two walls of locked track on both layers with SLOT mm between them; the pair P, of the Default class at 0.15, has its pads on either side
    of them, the pair H, of a class at 0.6, both ends on one side, in the open"""
    out = ['(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")',
           '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))',
           '(setup (pad_to_mask_clearance 0))' + ''.join(f' (net {i} "{n}")' for i, n in enumerate(NETS)),
           '(gr_rect (start 0 0) (end 30 16) (stroke (width 0.05) (type solid)) (fill no) (layer "Edge.Cuts"))']
    for ref, x, y, a in (('R1', 3, 5, 1), ('R2', 27, 5, 1), ('R3', 16, 12, 3), ('R4', 27, 12, 3)):
        out.append(f'(footprint "p:{ref}" (layer "F.Cu") (at {x} {y}) (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))' + ''.join(
            f' (pad "{k + 1}" smd rect (at 0 {-0.4 + 0.8 * k if a == 1 else -0.8 + 1.6 * k}) (size 0.6 0.4) (layers "F.Cu" "F.Mask") (net {a + k} "{NETS[a + k]}"))' for k in (0, 1)) + ')')
    for la in ('F.Cu', 'B.Cu'):
        for y0, y1, i in ((0.6, 5 - slot / 2 - 0.1, 5), (5 + slot / 2 + 0.1, 15.4, 6)):
            out.append(f'(segment (start 10 {y0}) (end 10 {y1}) (width 0.2) (locked yes) (layer "{la}") (net {i}))')
    with open(path, 'w') as fh:
        fh.write('\n'.join(out + [')']))
    cls = {'track_width': 0.2, 'via_diameter': 0.45, 'via_drill': 0.2, 'diff_pair_width': 0.2, 'diff_pair_gap': 0.2}
    with open(path[:-9] + 'kicad_pro', 'w') as fh:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_track_width': 0.1}}}, 'net_settings': {
            'classes': [{'name': 'Default', 'clearance': 0.15, **cls}, {'name': 'HV', 'clearance': WIDE, **cls, 'diff_pair_gap': WIDE}],
            'meta': {'version': 4}, 'netclass_patterns': [{'netclass': 'HV', 'pattern': 'H_*'}]}}, fh)


def settings():
    c = GridRouteConfig(clearance=0.15)
    asked = {3: 0.6, 4: 0.6, 7: 0.3}
    c.set_net_clearances(asked, [1, 2, 3, 4], net_by_net=True)
    check('1. the shared value: what every routed net keeps', c.net_clearance_floor == 0.15 and c.obstacle_clearance(1) == 0.15 and c.obstacle_clearance(3) == 0.6)
    own = c.for_nets((3, 4))
    check('1. ...a net of the wider class at its own, an ordinary one at the shared', own.net_clearance_floor == 0.6 and own.obstacle_clearance(1) == 0.6
          and c.for_nets((1, 2)) is c and own.shared_config() is c)
    c.set_net_clearances(asked, [3, 4], net_by_net=True)
    check('1. ...all of one class: that class, nothing to close to any', c.net_clearance_floor == 0.6 and c.for_nets((3,)) is c)
    c.set_net_clearances(asked, [1, 3])
    check('1. for any other step the most, as it was', c.net_clearance_floor == 0.6 and not c.classes_net_by_net)


def maps():
    import contextlib
    import io
    from diff_pair_routing import centreline_extra_clearance
    from net_keepouts import centerline_config, stamp
    from obstacle_cache import add_net_obstacles_from_cache, precompute_net_obstacles, remove_net_obstacles_from_cache
    from obstacle_map import _per_net_rung_geometry, build_base_obstacle_map
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        board(path, 1.0)
        with open(path) as fh:
            text = fh.read()
        # (copper of all kinds: a via and a track of the ordinary pair, a pad, a line and a bare hole of no net)
        text = text[:text.rindex(')')] + '''(via (at 20 8) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net 1))
(segment (start 20 8) (end 24 8) (width 0.2) (layer "B.Cu") (net 1))
(footprint "p:X" (layer "F.Cu") (at 14 8) (property "Reference" "X1" (at 0 0) (layer "F.SilkS")) (pad "1" smd rect (at 0 0) (size 1 0.6) (layers "F.Cu" "F.Mask")))
(footprint "p:Y" (layer "F.Cu") (at 23 4) (property "Reference" "H1" (at 0 0) (layer "F.SilkS")) (pad "" np_thru_hole circle (at 0 0) (size 1 1) (drill 1) (layers "*.Cu" "*.Mask")))
(gr_line (start 13 2) (end 16 2) (stroke (width 0.3) (type solid)) (layer "B.Cu"))
)'''
        with open(path, 'w') as fh:
            fh.write(text)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        asked, routed = {3: WIDE, 4: WIDE}, [1, 2, 3, 4]

        def settings_for(nets, **how):
            c = GridRouteConfig(clearance=0.15, track_width=0.2, via_size=0.45, via_drill=0.2, layers=['F.Cu', 'B.Cu'], grid_step=0.1, diff_pair_gap=0.2,
                                net_via_sizes={2: (0.6, 0.3)})
            c.set_net_clearances(asked, nets, **how)
            return c

        def cells(m):
            # (the run's via and the net's own; the map of the fab's smaller via holds the base only where the route step froze it)
            sizes = [0, *(q for q, _d, _h in _per_net_rung_geometry(m, settings_for(routed)))]
            return {(x, y, li) for li in (0, 1) for x in range(0, 300, 2) for y in range(160) if m.is_blocked(x, y, li)}, {
                (r, x, y) for r in sizes for x in range(0, 300, 2) for y in range(160) if m.is_via_blocked_rung(x, y, r)}
        quiet = contextlib.redirect_stdout(io.StringIO())
        for what, extra in (('', 0.0), (", a pair's middle line", None)):
            c = settings_for(routed, net_by_net=True)
            extra = centreline_extra_clearance(c) if extra is None else extra
            with quiet:
                cache = {n: precompute_net_obstacles(pcb, n, c, extra) for n in routed}
                shared = build_base_obstacle_map(pcb, c, routed, extra, net_clearances=asked)
            for net, name in ((1, 'the ordinary net'), (3, 'the net of the wider class')):
                pair, others = (net, net + 1), [n for n in routed if n not in (net, net + 1)]
                for n in others:
                    add_net_obstacles_from_cache(shared, cache[n])
                was = cells(shared)
                with stamp(shared, pcb, pair, centerline_config(c) if extra else c):
                    seen = cells(shared)
                again, alone = cells(shared), settings_for(pair)
                with quiet:
                    own = cells(build_base_obstacle_map(pcb, alone, list(pair), extra, net_clearances=asked))
                check(f'2. {name} is routed on the map made for it alone{what}', len(own[1]) > 0 and seen[0] == own[0] and (seen[1] <= own[1] if extra else seen[1] == own[1]),
                      [sorted(a - b)[:6] for a, b in zip(seen, own)] + [sorted(b - a)[:6] for a, b in zip(seen, own)])
                check(f'2. ...and the shared map is as it was after it{"" if net == 1 else ", with less closed"}{what}', again == was and (seen == was) == (net == 1))
                if extra and net == 3:
                    # (a pair of a coupled middle and single legs: two maps, the legs' a net's own)
                    import diff_pair_routing as dpr
                    from types import SimpleNamespace
                    route, held = dpr._route_direct_coupled_middle.__wrapped__, []
                    kept, route.__wrapped__ = route.__wrapped__, lambda pcb_, pair_, c_, middle, layers, leg_obstacles, **_more: held.append(
                        (cells(middle), cells(leg_obstacles), c_.net_clearance_floor))
                    try:
                        with quiet:
                            legs = build_base_obstacle_map(pcb, c, list(pair), net_clearances=asked, _clearance_floor=c.clearance)
                            dpr._route_direct_coupled_middle(pcb, SimpleNamespace(p_net_id=3, n_net_id=4), c, shared, c.layers, leg_obstacles=legs)
                            alone = cells(build_base_obstacle_map(pcb, alone, list(pair), net_clearances=asked))
                    finally:
                        route.__wrapped__ = kept
                    check("2. ...and the map of its legs is a single net's of its class", len(held) == 1 and held[0][0] == seen and held[0][1] == alone and held[0][2] == WIDE,
                          ([len(a ^ b) for a, b in zip(held[0][0], seen)], [len(a ^ b) for a, b in zip(held[0][1], alone)], held[0][2]) if held else 'not asked')
                for n in others:
                    remove_net_obstacles_from_cache(shared, cache[n])


def between(pcb, mine, others):
    """the least distance, mm, from a track of the nets MINE to a track or pad of the nets OTHERS on its layer"""
    from geometry_utils import segment_to_segment_distance
    best = 9.0
    for s in pcb.segments:
        if pcb.nets[s.net_id].name in mine:
            for o in pcb.segments:
                if pcb.nets[o.net_id].name in others and o.layer == s.layer:
                    best = min(best, segment_to_segment_distance(s.start_x, s.start_y, s.end_x, s.end_y, o.start_x, o.start_y, o.end_x, o.end_y) - s.width / 2 - o.width / 2)
    return best


def step(td, name, tool, slot, nets, extra=(), **env):
    src, out = os.path.join(td, name + '.kicad_pcb'), os.path.join(td, name + '_out.kicad_pcb')
    board(src, slot)
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', tool), src, out, '--nets', *nets, '--clearance', '0.15', '--track-width', '0.2',
                        *extra], capture_output=True, text=True, cwd=ROOT, env=dict(os.environ, **env))
    said = re.findall(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    if not said or not os.path.exists(out):
        raise SystemExit(f'BROKEN TEST: {tool} ended without a board\n' + (r.stdout + r.stderr)[-2000:])
    import contextlib
    import io
    with contextlib.redirect_stdout(io.StringIO()):
        return json.loads(said[0]), parse_kicad_pcb(out), r.stdout


def pairs():
    with tempfile.TemporaryDirectory() as td:
        s, pcb, _log = step(td, 'both', 'route_diff.py', 1.0, ['P_P', 'P_N', 'H_P', 'H_N'], ['--diff-pair-gap', '0.2'])
        check('3. the ordinary pair goes through a slot that is wide enough for its class, a pair of a wider one in the same call',
              sorted(s['routed_diff_pairs']) == ['H', 'P'] and not s['failed_diff_pairs'], (s['routed_diff_pairs'], s['failed_diff_pairs']))
        near = between(pcb, ('H_P', 'H_N'), ('P_P', 'P_N', 'W1', 'W2'))
        check('3. ...and the wider class is kept', near >= WIDE - 1e-3, near)
        a, alone, _log = step(td, 'alone', 'route_diff.py', 1.0, ['P_P', 'P_N'], ['--diff-pair-gap', '0.2'])
        track = lambda p: sorted((round(q.start_x, 3), round(q.start_y, 3), round(q.end_x, 3), round(q.end_y, 3), q.layer) for q in p.segments if p.nets[q.net_id].name[0] == 'P')      # noqa: E731
        check('3. ...the ordinary pair laid as it is alone', a['routed_diff_pairs'] == ['P'] and track(alone) == track(pcb))


def singles():
    with tempfile.TemporaryDirectory() as td:
        s, pcb, log = step(td, 'singles', 'route.py', 1.0, ['P_P', 'P_N', 'H_P', 'H_N'], KICAD_PLAN_TOGETHER='0')
        check('4. single nets through the slot at the first asking', sorted(s['routed_single']) == ['H_N', 'H_P', 'P_N', 'P_P'] and 'ROUTE FAILED' not in log and 'wn-requirement retry' not in log,
              [ln for ln in log.splitlines() if 'FAILED' in ln or 'retry' in ln][:4])
        near = between(pcb, ('H_P', 'H_N'), ('P_P', 'P_N', 'W1', 'W2'))
        check('4. ...and the wider class is kept', near >= WIDE - 1e-3, near)


def ways():
    from ways_on import WaysOn
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')
        board(path, 1.0)
        with open(path) as fh:
            text = fh.read()
        with open(path, 'w') as fh:                  # (the pads near the slot: a piece of a net that reaches far stands in no pocket)
            fh.write(text.replace('(at 3 5)', '(at 7 5)').replace('(at 27 5)', '(at 13 5)'))
        import contextlib
        import io
        for wide, ways_, what in (((3, 4), 1, 'an ordinary net passes the slot'), ((1, 2), 2, 'one of the wider class does not')):
            with contextlib.redirect_stdout(io.StringIO()):
                pcb = parse_kicad_pcb(path)
                c = GridRouteConfig(clearance=0.15, track_width=0.2, via_size=0.45, via_drill=0.2, layers=['F.Cu', 'B.Cu'], grid_step=0.05, board_edge_clearance=0.5)
                c.set_net_clearances({n: WIDE for n in wide}, [1, 2, 3, 4], net_by_net=True)
                got = WaysOn(pcb, c).apart(1)
            check(f'5. {what}', max(len(got), 1) == ways_, got)


if __name__ == '__main__':
    settings()
    maps()
    pairs()
    singles()
    ways()
    print('\n' + ('FAIL: ' + '; '.join(BAD) if BAD else 'PASS: two nets keep the larger of their two classes'))
    sys.exit(1 if BAD else 0)
