#!/usr/bin/env python3
"""A net whose class asks more clearance than the rest keeps it in every step of a run that asks a map of its own (#2339).

A run's settings hold the least that the classes of its nets ask, and each net what its own asks more while it routes (GridRouteConfig.classes_net_by_net).
Two steps took the run's settings for one net's question: the escape beside a pad (plane_pad_tap.tap_pad_with_escalation, from the rescue of a net left
open) laid track and via at 0.2 mm where the class asks 0.6, under every --escalation; and the analysis of what stops a search
(blocking_analysis) looked no farther than 0.2 mm either, found nobody, and nothing was lifted.

HV, of a class that asks 0.6 mm, joins two pads. LV, of the ordinary 0.2 mm, runs in a ring round one of them, 1.1 mm from it, too near for a via of
0.5 mm that keeps 0.2 from its own pad and 0.6 from the ring. S, an ordinary net, is routed with it: the least of the two classes is 0.2.

1. the ring may be lifted: HV is joined and LV as well, all at 0.6 mm, with --escalation off, board and fab;
2. the ring is locked: with off and board HV stays open and is named, and nothing of it stands nearer than its class asks; with fab a smaller via has room;
3. the ring is locked and leaves room on one side: joined there;
4. no class asks more: the settings are the run's own, and the escape stands where it stood, nearer than 0.6;
5. whoever calls the escape, it is held: with the settings of a run, with classes and no floor at all (via_span.escape_pads), with the net's own;
6. the analysis names the ring for a search of HV, and not for one of an ordinary net.

    python3 tests/test_2339_escape_keeps_its_class.py
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

from kicad_parser import parse_kicad_pcb                                     # noqa: E402
from synth import RoutingBoard                                               # noqa: E402
from test_high_voltage import by_kicad                                       # noqa: E402

FAILS = []
X, Y = 12, 10


def ok(cond, what):
    print(f"  [{'ok' if cond else 'FAIL'}] {what}")
    if not cond:
        FAILS.append(what)


def board(folder, name, locked=False, left=1.1, asks=0.6):
    """the ring LEFT mm from the pad on its left and 1.1 on the other sides, the class of HV asking ASKS"""
    b = RoutingBoard(40, 20)
    b.pad('J1', X, Y, 'HV', sx=1.0, sy=1.0)
    b.pad('J2', 32, Y, 'HV', sx=1.0, sy=1.0)
    x0, x1, y0, y1 = X - 0.6 - left, X + 1.7, Y - 1.7, Y + 1.7
    b.ring([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], 'LV', locked=locked)
    b.pad('K1', x0, y0, 'LV', sx=0.2, sy=0.2)
    b.pad('K2', x1, y1, 'LV', sx=0.2, sy=0.2)
    b.pad('S1', 5, 3, 'S')
    b.pad('S2', 35, 3, 'S')
    path = os.path.join(folder, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    cls = dict(track_width=0.2, via_diameter=0.5, via_drill=0.3, tuning_profile='')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_copper_edge_clearance': 0.3, 'min_clearance': 0.1, 'min_track_width': 0.1, 'min_via_diameter': 0.4, 'min_through_hole_diameter': 0.2}}},
                   'net_settings': {'meta': {'version': 5}, 'classes': [dict(cls, name='Default', clearance=0.2, priority=2147483647)] + (
                       [dict(cls, name='HV', clearance=asks, priority=0)] if asks > 0.2 else []), 'netclass_patterns': [{'netclass': 'HV', 'pattern': 'HV'}] if asks > 0.2 else []}}, f)
    return path


def run(*argv):
    return subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', argv[0]), *argv[1:]], capture_output=True, text=True, encoding='utf-8', timeout=600)


def route(path, policy):
    """(the board routed, [the nets left open], [what check_drc finds], [what KiCad does or None], what the run said)"""
    out = f'{path[:-10]}_{policy}.kicad_pcb'
    r = run('route.py', path, out, '--nets', 'HV', 'S', '--class-track-widths', '--escalation', policy, '--same-net-pad-clearance', '0.2')
    assert r.returncode == 0 and os.path.isfile(out), r.stdout[-2000:] + r.stderr[-2000:]
    s = json.loads([l for l in r.stdout.splitlines() if l.startswith('JSON_SUMMARY: ')][-1][14:])
    run('check_drc.py', out, '--clearance', '0.2', '--json', out[:-9] + 'json')
    with open(out[:-9] + 'json', encoding='utf-8') as f:
        rows = [(v['type'], v.get('required_mm'), round(v['overlap_mm'], 2)) for v in json.load(f)['items'] if v.get('overlap_mm')]
    with open(path[:-3] + 'pro', encoding='utf-8') as f, open(out[:-3] + 'pro', 'w', encoding='utf-8') as g:
        g.write(f.read())                                  # (KiCad judges by the project as the designer has it)
    return out, s['failed_single'] + s['open_single'], rows, by_kicad(out), r.stdout


def nearest(path):
    """mm from HV's tracks and vias to LV's tracks, copper to copper"""
    from geometry_utils import segment_to_segment_distance
    pcb = parse_kicad_pcb(path)
    ids = {n.name: i for i, n in pcb.nets.items()}
    ring = [(s, s.width / 2) for s in pcb.segments if s.net_id == ids['LV']]
    mine = [((s.start_x, s.start_y, s.end_x, s.end_y), s.width / 2, s.layer) for s in pcb.segments if s.net_id == ids['HV']]
    mine += [((v.x, v.y, v.x, v.y), v.size / 2, None) for v in pcb.vias if v.net_id == ids['HV']]
    return min((segment_to_segment_distance(*at, s.start_x, s.start_y, s.end_x, s.end_y) - a - b for at, a, layer in mine for s, b in ring if layer in (None, s.layer)), default=99.0)


def main():
    from routing_config import GridRouteConfig
    with tempfile.TemporaryDirectory() as d:
        print('1. a ring that may be lifted')
        path = board(d, 'free')
        for policy in ('off', 'board', 'fab'):
            out, left, rows, kicad, _said = route(path, policy)
            r = run('check_connected.py', out, '--nets', 'LV')
            ok(left == [] and not rows and not kicad and nearest(out) > 0.599 and r.returncode == 0,
               f'--escalation {policy}: joined, {nearest(out):.2f} mm between the two, LV whole; check_drc {rows}, KiCad {kicad}, open {left}')
        print('2. a ring that is locked')
        path = board(d, 'locked', locked=True)
        for policy in ('off', 'board', 'fab'):
            out, left, rows, kicad, said = route(path, policy)
            ok(not rows and not kicad and nearest(out) > 0.599, f'--escalation {policy}: nothing of it nearer than its class asks, {nearest(out):.2f} mm; check_drc {rows}, KiCad {kicad}')
            ok(left == ([] if policy == 'fab' else ['HV']), f"...and it is {'joined' if policy == 'fab' else 'named as open'}: {left}")
        print('3. a locked ring with room on one side')
        out, left, rows, kicad, said = route(board(d, 'side', locked=True, left=2.0), 'off')
        ok(left == [] and not rows and not kicad and nearest(out) > 0.599, f'joined there, {nearest(out):.2f} mm between the two; check_drc {rows}, KiCad {kicad}, open {left}')
        print('4. no class that asks more')
        out, left, rows, kicad, said = route(board(d, 'plain', locked=True, asks=0.2), 'off')
        ok(left == [] and not rows and not kicad and 0.199 < nearest(out) < 0.599, f'the escape stands {nearest(out):.2f} mm from the ring, and the net is joined: {left}')
        c = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.2)
        c.set_net_clearances({}, [1, 2], net_by_net=True)
        ok(c.for_nets((1,)) is c, "the settings asked are the run's own")

        print('5. whoever calls the escape')
        from plane_pad_tap import tap_pad_with_escalation
        for left_mm, want in ((1.1, False), (2.0, True)):
            pcb = parse_kicad_pcb(board(d, f'tap{left_mm}', left=left_mm))
            ids = {n.name: i for i, n in pcb.nets.items()}
            pad = pcb.footprints['J1'].pads[0]
            took = {}
            for who in ("a run's settings", 'classes and no floor', "the net's own"):
                c = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.2, via_size=0.5, via_drill=0.3, grid_step=0.1, same_net_pad_clearance=0.2)
                c.net_clearances = {ids['HV']: 0.6}
                if who != 'classes and no floor':
                    c.set_net_clearances(c.net_clearances, [ids['HV'], ids['LV']] if who == "a run's settings" else [ids['HV']], net_by_net=True)
                from fab_tiers import get_escalation_policy, set_escalation_policy
                was = get_escalation_policy()
                set_escalation_policy('off')
                try:
                    t = tap_pad_with_escalation(pad, 'F.Cu', ids['HV'], pcb, c, max_search_radius=1.5, via_size=0.5, via_drill=0.3, fine_for_all=True)
                finally:
                    set_escalation_policy(*was)
                took[who] = (round(t.via['x'], 3), round(t.via['y'], 3)) if t.success else None
            ok(len(set(took.values())) == 1 and bool(took["the net's own"]) == want, f"{left_mm} mm on the left: {'the same place' if want else 'no place'} for each: {took}")

        print('6. the analysis of what stops a search')
        from blocking_analysis import analyze_frontier_blocking
        c = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.2, via_size=0.5, via_drill=0.3, grid_step=0.1)
        c.set_net_clearances({ids['HV']: 0.6}, [ids['HV'], ids['LV']], net_by_net=True)
        cells = [(round((X + 1.7 - 0.7) / 0.1), round((Y + k / 10) / 0.1), 0) for k in range(-5, 6)]       # (0.7 mm from the middle of the ring's right side: open at 0.2 mm, closed at 0.6)
        named = {who: [b.net_name for b in analyze_frontier_blocking(cells, pcb, c, {ids['LV']: None}, exclude_net_ids={n}, asked=(n,))] for who, n in (('HV', ids['HV']), ('GND', 0))}
        ok(named == {'HV': ['LV'], 'GND': []}, f'cells 0.5 mm from the ring stop HV by the ring, and an ordinary net by nothing: {named}')
    print(f'\nFAIL ({len(FAILS)}): {"; ".join(FAILS)}' if FAILS else '\nPASS: an escape keeps what its net\'s class asks')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
