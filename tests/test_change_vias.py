#!/usr/bin/env python3
"""A wide track changes layer through vias that together bear what it bears (change_vias.py, the end of route.py --rails-only).

  python3 tests/test_change_vias.py

A supply's line from a pad on one side to a pad through the board, 0.3 mm wide, changing its layer half way by one via with
a hole of 0.25 mm. The finishing step draws it as wide as its pads; then:

1. HOW MANY: 3 mm of track gets three vias, 1.4 mm two, 1.2 mm keeps the one; the narrower of the two sides counts;
2. WHERE: the via that was there stays, the others stand beside it, their holes as far apart as the board asks, each in the
   line's copper on both layers; at 1.4 mm there is none on one of them, so a short track leads there, at 0, 45 or 90
   degrees and as wide as the line. check_drc and check_connected find nothing;
3. another net's copper round it on an inner layer leaves no place: none is laid, and the record says so;
4. the last way of a ground's pour past the via stays open. CONTROL: without the pour a via stands there;
5. from a track into a pour of the net as from track to track (asked where KiCad can fill the pour);
6. the plugin's side gives the same vias and tracks;
7. no hole of theirs nearer to another net's copper than the board has holes stand.
"""
import contextlib
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
from run_utils import check                                             # noqa: E402
from synth import RoutingBoard                                          # noqa: E402
import route as rt                                                      # noqa: E402
from test_wider_than_asked import GAP, PY, fails, finished, ok, parsed, written  # noqa: E402

FOUR = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')


def line(across=3.0, layers=FOUR):
    b = RoutingBoard(w=40, h=30, layers=layers)
    b.pad('J1', 5, 15, 'VBUS', sx=across, sy=across)
    b.pad('F1', 25, 15, 'VBUS', sx=across, sy=across, tht=True)
    b.seg(5, 15, 15, 15, 'VBUS')
    b.seg(15, 15, 25, 15, 'VBUS', layer='B.Cu')
    b.via(15, 15, 'VBUS', drill=0.25)
    return b


def poured(b, net, layer, clearance=0.1):
    b.items.append(f'  (zone (net {b.net(net)}) (net_name "{net}") (layer "{layer}") (uuid "synth-{net}") (hatch edge 0.5) (connect_pads yes (clearance {clearance})) (min_thickness 0.2)\n'
                   '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3)) (polygon (pts (xy 1 1) (xy 39 1) (xy 39 29) (xy 1 29))))')
    return b


def vias(p):
    return sorted((round(v.x, 3), round(v.y, 3)) for v in p.vias if p.nets[v.net_id].name == 'VBUS')


def main():
    from geometry_utils import point_to_segment_distance
    clean = lambda out: (check(PY + [os.path.join(ROOT, 'py_router', 'check_connected.py'), out], accept=True).returncode == 0           # noqa: E731
                         and check(PY + [os.path.join(ROOT, 'py_router', 'check_drc.py'), out, '--clearance', str(GAP)], accept=True).returncode == 0)
    with tempfile.TemporaryDirectory(prefix='change_') as td:
        # 1, 2
        for across, many, short in ((3.0, 3, 0), (1.4, 2, 1), (1.2, 1, 0)):
            _got, rec, out = finished(line(across), td, f'w{many}')
            p = parsed(out)
            at, own = vias(p), [s for s in p.segments if p.nets[s.net_id].name == 'VBUS']
            holds = lambda q, L: any(s.layer == L and point_to_segment_distance(*q, s.start_x, s.start_y, s.end_x, s.end_y) <= s.width / 2 - 0.12 for s in own)   # noqa: E731
            ok(len(at) == many and (15.0, 15.0) in at, f'1. a line {across:g} mm wide changes layer through {many}: {at}')
            ok(all(math.dist(a, b) >= 0.25 + 0.2 for a in at for b in at if a < b) and all(holds(q, L) for q in at for L in ('F.Cu', 'B.Cu')) and clean(out),
               '2. holes apart, each in the copper of both layers, and the checks find nothing')
            extra = [s for s in own if math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) < 2]
            turn = [math.degrees(math.atan2(s.end_y - s.start_y, s.end_x - s.start_x)) % 45 for s in extra]
            ok(len(extra) == short and all(min(t, 45 - t) < 1e-3 for t in turn) and all(abs(s.width - across) < 1e-6 for s in extra),
               f'2. {short} short track(s) to them -- {[(s.layer, round(s.end_x, 2), round(s.end_y, 2), round(s.width, 2)) for s in extra]}')
            ok({n: [(q['had'], q['has'], q['of']) for q in r] for n, r in rec['change_vias'].items()} == ({'VBUS': [(1, many, many)]} if many > 1 else {}),
               f"1. the record -- {rec['change_vias']}")
        b = line()
        for y in (14.4, 15.6):                                  # (on the other side there is room for 1 mm)
            b.seg(13, y, 23, y, 'DATA', w=0.1, layer='B.Cu')
        out = finished(b, td, 'one_side')[2]
        wide = [max(s.width for s in parsed(out).segments if s.layer == L) for L in ('F.Cu', 'B.Cu')]
        ok(vias(parsed(out)) == [(15.0, 15.0)] and wide[0] == 3.0 and 0.8 <= min(s.width for s in parsed(out).segments if s.layer == 'B.Cu' and s.width > 0.1) <= 1.0,
           f'1. 3 mm on one side, room for 1 on the other: one via is enough -- {vias(parsed(out))}')

        # 3
        b = line()
        for d in (-1.2, 1.2):                                   # (a frame of copper round it, 0.4 mm off and 1.6 wide)
            b.seg(15 + d, 13.8, 15 + d, 16.2, 'DATA', w=1.6, layer='In1.Cu')
            b.seg(13.8, 15 + d, 16.2, 15 + d, 'DATA', w=1.6, layer='In1.Cu')
        _got, rec, out = finished(b, td, 'framed')
        ok(vias(parsed(out)) == [(15.0, 15.0)] and [(q['has'], q['of']) for q in rec['change_vias']['VBUS']] == [(1, 3)], f"3. no place, none laid, and said -- {rec['change_vias']}")

        # 4
        def beside_ground(pour):
            b = line()
            for x0, x1 in ((1.2, 14.0), (16.2, 38.8)):          # (a wall on the inner layer with a door 2.2 mm wide, the via in its middle)
                b.seg(x0, 15, x1, 15, 'WALL', w=0.1, layer='In1.Cu')
            b.seg(14.0, 13, 14.0, 17, 'WALL', w=0.1, layer='In1.Cu')
            b.seg(14.0, 13, 14.65, 13, 'WALL', w=0.1, layer='In1.Cu')
            b.seg(14.65, 13, 14.65, 14.6, 'WALL', w=0.1, layer='In1.Cu')        # (closed on the via's one side: the ground passes on the other alone)
            for ref, y in (('G1', 8), ('G2', 22)):
                b.pad(ref, 10, y, 'GND', tht=True)
            return poured(b, 'GND', 'In1.Cu') if pour else b
        (_g, _r, with_), (_g, _r, bare) = (finished(beside_ground(q), td, f'ground{q}') for q in (True, False))
        door = lambda out: (15.65, 15.0) in vias(parsed(out))                                                                         # noqa: E731
        whole = check(PY + [os.path.join(ROOT, 'py_router', 'check_connected.py'), with_, '--nets', 'GND'], accept=True).returncode == 0
        ok(not door(with_) and len(vias(parsed(with_))) == 3 and whole and door(bare), f'4. the way of the ground stays open -- {vias(parsed(with_))}, without it {vias(parsed(bare))}')

        # 5
        from kicad_oracle import find_kicad_cli
        if find_kicad_cli(warn=False):
            b = line()
            b.items = [i for i in b.items if '(layer "B.Cu")' not in i]
            _got, rec, out = finished(poured(b, 'VBUS', 'B.Cu'), td, 'pour')
            ok(len(vias(parsed(out))) == 3, f"5. from the track into the net's pour -- {vias(parsed(out))}, {rec['change_vias']}")
        else:
            print('     5. not asked: no KiCad here to fill a pour')

        # 6
        src, out = written(line(1.4), td, 'gui'), finished(line(1.4), td, 'cli')[2]
        with contextlib.redirect_stdout(io.StringIO()):
            p = parsed(src)
            rd = rt.batch_route(src, '', ['VBUS'], pcb_data=p, return_results=True, clearance=GAP, track_width=0.1, power_nets=['VBUS'], power_nets_widths=[0.3], rails_only=True)[3]
        new = [r for r in rd['results'] if r.get('cleanup') == 'change_vias']
        named = lambda q: sorted((s.layer, *sorted(((round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3)))), round(s.width, 3)) for s in q.segments)   # noqa: E731
        ok(len(new) == 1 and len(new[0]['new_vias']) == len(new[0]['new_segments']) == 1 and vias(p) == vias(parsed(out)) and named(p) == named(parsed(out)),
           f'6. the plugin gets what the file gets -- {vias(p)}, {named(p)}')

        # 7 (a track inside, 0.11 mm from the copper of the via that would stand first: 0.235 from its hole)
        gaps = {}
        for rule in (None, 0.25):
            b = line()
            b.seg(16.06, 12, 16.06, 18, 'DATA', w=0.1, layer='In1.Cu')
            pro = {'board': {'design_settings': {'rules': {'min_clearance': GAP, **({'min_hole_clearance': rule} if rule else {'min_hole_clearance': 0})}}}}
            at = vias(parsed(finished(b, td, f'hole{rule}', pro=pro)[2]))
            gaps[rule] = (len(at), round(min(abs(x - 16.06) - 0.05 - 0.125 for x, _y in at), 3))
        ok(gaps[None][1] < 0.25 <= gaps[0.25][1] + 1e-6 and gaps[0.25][0] == 3, f'7. (how many, how far from their holes to the track inside): {gaps}')
    print(f'{len(fails)} FAILED' if fails else 'PASSED')
    sys.exit(bool(fails))


if __name__ == '__main__':
    main()
