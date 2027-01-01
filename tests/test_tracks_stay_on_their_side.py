#!/usr/bin/env python3
"""The tracks and vias of one side of an isolation barrier keep away from the other side's copper (net_keepouts.derive_other_sides), as its pours do.

The board: 60 x 40 mm, two layers. The parts of GND at both ends, a connector at each with the lines A1 and A2 between them; in the middle above the straight
way between those the parts of GND2, behind an optocoupler, its rows 5.4 mm apart.

  1. the route step leads both lines round the other side, 5.4 mm from its pads and more, and joins them; without it they pass within a millimetre or two;
  2. it is a wish: where the other side stands right across the board, the lines are joined through it all the same, in the middle of a gap;
  3. the ground too near to the other side: 5.4 mm round its copper with borders at 0, 45 and 90 degrees, no own pad in it, no farther from these than they stand apart; none on a board of one
     side; not in what a run hands on, nor in its report;
  4. a search is closed out of nothing: it pays, 4 mm a mm in the other side's ground, 12 nearer to its copper than the distance, 48 nearer than a third of it, 192 nearer than a ninth; a pass that
     draws a track anew is closed out of what is too near;
  5. what the other side has laid closes its own layer alone; a net that was led through that ground is closed out of what lies nearer still; the plan of a run is made one side after the
     other, but a run asked for its plan's verdict alone answers for the nets of both;
  6. where a track comes nearer than the distance, the line that names the side says how near, and where;
  6b. asked again, for the same board read anew, nothing is worked out a second time; with one track more on a layer that layer alone is, and the answer is the one
     of a run that has kept nothing;
  7. a rule of the board that keeps the other side's nets 5 mm from all others' holes closes nothing to the nets of one side beside their own side's holes; where the
     rows of the part between the two are 1.5 mm apart there is no barrier, and the rule holds for every net.

    python3 tests/test_tracks_stay_on_their_side.py
"""
import contextlib
import copy
import io
import json
import os
import re
import subprocess
import sys
import tempfile
import types

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS_DIR]
from run_utils import evidence, tool                                     # noqa: E402
from test_circuit_record import pad, parse, part                          # noqa: E402
from test_pours_stay_on_their_side import board, chip, rows, two         # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


ENDS = [chip('J1', 4, 16, ['GND', 'A1', 'A2', '+5V']), chip('J9', 56, 16, ['GND', 'A1', 'A2', '+5V']), two('C1', 8, 30, '+5V', 'GND'), two('R1', 12, 8, '+5V', 'D1')]
OTHER = [rows('U3', 22, 6, ['D1', 'GND'], ['T1', 'GND2'], 6), chip('U2', 32, 14, ['+5VP', 'GND2', 'T1', 'T2']), two('C2', 34, 8, '+5VP', 'GND2'), chip('J2', 38, 14, ['GND2', '+5VP', 'T2'])]
#: ...and its parts in a row from edge to edge, 4 mm apart
ACROSS = [two(f'C{10 + k}', 32, 1.5 + 4 * k, '+5VP', 'GND2') for k in range(10)]


#: a ground pin with a hole at each end, 2 mm from the pins of A1 and A2
HOLES = [part(f'H{x}', x, 15.5, [pad(1, 0, 0, 'GND', (1.6, 1.6)).replace('smd rect', 'thru_hole circle').replace(') (layers "F.Cu" "F.Mask" "F.Paste")', ') (drill 0.8) (layers "*.Cu" "*.Mask")')])
         for x in (6, 54)]
RULE = '(version 1)\n(rule "isolation barrier, holes" (constraint hole_clearance (min 5mm)) (condition "({}) && !({})"))\n'.format(
    *(' || '.join(f"{i}.NetName == '{n}'" for n in ('GND2', '+5VP', 'T1', 'T2')) for i in 'AB'))


def routed(td, name, parts, rule=''):
    """(the board with A1 and A2 routed, what check_connected says of them)"""
    src, out = board(td, name, parts), os.path.join(td, name + '_out.kicad_pcb')
    if rule:
        open(src[:-len('pcb')] + 'dru', 'w', encoding='utf-8').write(rule)
    r = subprocess.run([sys.executable, tool('route.py'), src, out, '--nets', 'A1', 'A2', '--clearance', '0.2', '--track-width', '0.25', '--via-size', '0.6', '--via-drill', '0.3'],
                       capture_output=True, text=True, encoding='utf-8', errors='replace')
    ok(f'{name}: the route step ends well', r.returncode == 0, (r.stdout + r.stderr)[-500:])
    got = parse(evidence(out, 'the routed board'))
    from check_connected import check_net_connectivity
    ids = {n.name: i for i, n in got.nets.items()}
    whole = {}
    for n in ('A1', 'A2'):
        i = ids[n]
        with contextlib.redirect_stdout(io.StringIO()):
            c = check_net_connectivity(i, [s for s in got.segments if s.net_id == i], [v for v in got.vias if v.net_id == i], got.pads_by_net[i], [z for z in got.zones if z.net_id == i])
        whole[n] = c['connected']
    return got, whole


def nearest(pcb):
    """mm between the copper laid and the nearest pad of the other side"""
    from shapely.geometry import LineString, Point, box
    theirs = [box(p.global_x - p.size_x / 2, p.global_y - p.size_y / 2, p.global_x + p.size_x / 2, p.global_y + p.size_y / 2) for f in pcb.footprints.values()
              for p in f.pads if p.net_name in ('GND2', '+5VP', 'T1', 'T2')]
    laid = [LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(s.width / 2) for s in pcb.segments] + [Point(v.x, v.y).buffer(v.size / 2) for v in pcb.vias]
    return min((a.distance(b) for a in laid for b in theirs), default=None)


def main():
    import net_keepouts as NK
    with tempfile.TemporaryDirectory(prefix='tracks_sides_') as td:
        print('1. round the other side')
        got, whole = routed(td, 'round', ENDS + OTHER)
        ok('both lines are joined', all(whole.values()), whole)
        ok('5.4 mm from every pad of the other side', nearest(got) is not None and nearest(got) >= 5.35, nearest(got) and round(nearest(got), 2))
        print('2. where there is no way round')
        got, whole = routed(td, 'across', ENDS + OTHER + ACROSS)
        ok('both lines are joined all the same', all(whole.values()), whole)
        ok('and keep a part of the distance, in the middle of a gap 4 mm wide', nearest(got) >= 1.0, round(nearest(got), 2))
        print('3. the ground too near to the other side')
        import math
        from shapely.geometry import Point, Polygon, box
        from shapely.ops import unary_union
        from domains import domains
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse(board(td, 'regions', ENDS + OTHER + [two('R7', 32, 23.2, 'D1', 'GND')]))
            its, sides = NK.derive_other_sides(pcb), domains(pcb)
        ids = {n.name: i for i, n in pcb.nets.items()}
        near = lambda net, price=12.0: unary_union([Polygon(k['polygon']) for k in its if net in k['side'] and k['dearer'] == price])              # noqa: E731
        for d in sides:
            nets = {pcb.nets[n].name for n in d['nets']}
            shape = near(min(nets))
            pads = [(p.net_name in nets, box(p.global_x - p.size_x / 2, p.global_y - p.size_y / 2, p.global_x + p.size_x / 2, p.global_y + p.size_y / 2))
                    for f in pcb.footprints.values() for p in f.pads if p.net_id in sides.at]
            a = unary_union([g for own, g in pads if own]).bounds
            about = box(*box(*a).buffer(max(10.0, a[2] - a[0], a[3] - a[1])).bounds)
            ok(f"for {d['ground']}'s side: every pad of the other near it in it, none of its own", all((shape.covers(g) or not about.covers(g)) if not own else shape.intersection(g).area < 1e-3 for own, g in pads)
               and about.buffer(1e-3).covers(shape) and any(shape.covers(g) for own, g in pads if not own), (shape.bounds, about.bounds))
        shape = near('A1')
        ok('5.4 mm round the parts of GND2 and open beyond, with a pad of its own 5.6 mm away', shape.contains(Point(32, 17.3 + 5.35)) and not shape.contains(Point(32, 17.3 + 5.5))
           and not shape.contains(Point(38, 17.3 + 6.0)), shape.bounds)
        ok('a third and a ninth of that at the higher prices', [near('A1', p).contains(Point(32, 17.3 + d)) for p in (48.0, 192.0) for d in (1.75, 1.85, 0.55, 0.65)] == [True, False, True, True, False, False, True, False])
        bent = [round(math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) % 45, 1) for k in its if k['dearer'] > 4 for a, b in zip(k['polygon'], k['polygon'][1:]) if math.dist(a, b) > 0.05]
        ok('its border at 0, 45 and 90 degrees', bent and all(v < 0.6 or v > 44.4 for v in bent), sorted(set(bent))[:8])
        NK.attach(pcb, its)
        ok('a wish: neither handed on nor reported', its and not NK.handed_on(pcb) and not NK.graded(pcb), len(NK.handed_on(pcb)))
        ok('none on a board of one side', NK.derive_other_sides(parse(board(td, 'one', ENDS))) == [])
        print('4. what a search pays')
        from check_drc import copper_keepout_gate
        from keep_away import priced_ground
        from kicad_parser import Segment
        from routing_config import GridRouteConfig
        conf = GridRouteConfig(track_width=0.25, clearance=0.2, via_size=0.6, via_drill=0.3, layers=['F.Cu', 'B.Cu'], grid_step=0.1)

        def ask(net, *at):
            """thousandths of a mm a cell for NET at each (x, y, layer), as the router's map has it: the dearest"""
            cost = {}
            for rows in (r for its in priced_ground(conf, pcb, ids[net]).values() for r in its.once_each()):
                for l, x, y, c in rows.tolist():
                    cost[l, x, y] = max(c, cost.get((l, x, y), 0))
            return [cost.get((l, round(x * 10), round(y * 10)), 0) / 1000 for x, y, l in at]
        got = ask('A1', (6, 30, 0), (8, 8, 1), (44, 3, 0), (35, 17.3 + 4.0, 0), (32, 17.3 + 1.2, 1), (32, 17.3 + 0.3, 0))
        ok('nothing on its own side; in the other side\'s ground a little, near its copper the more the nearer, on every layer', got == [0, 0, 4, 12, 48, 192], got)
        ok('and a net of no side nothing', not priced_ground(conf, pcb, 0))
        its_map, closed = types.SimpleNamespace(add_blocked_cell_spans_batch=lambda a: closed.append(len(a)), add_blocked_via_spans_batch=lambda a: closed.append(len(a))), []
        with NK.stamp(its_map, pcb, (ids['A1'],), conf):
            pass
        gate = copper_keepout_gate(pcb)
        ok('no ground is closed to it, no route thrown out', not closed and (gate is None or gate(segments=[Segment(20, 16, 44, 16, 0.25, 'F.Cu', ids['A1'])]) == ''), closed)
        NK.block(its_map, pcb, (ids['A1'],), conf)
        ok('...but to what ties a pour or draws a track anew', closed, closed)
        print('5. what is laid')
        with contextlib.redirect_stdout(io.StringIO()):
            pcb.segments = [Segment(20, 30, 44, 30, 0.25, 'F.Cu', ids['T1']), Segment(20, 19.5, 44, 19.5, 0.25, 'B.Cu', ids['A2'])]
            its = NK.derive_other_sides(pcb, sides)
            NK.attach(pcb, its)
        got = ask('A1', (40, 34, 0), (40, 34, 1))
        ok('the other side\'s track closes its own layer alone', got == [12, got[1]] and got[1] < 12, got)
        held = lambda net: sorted({k['dearer'] for k in its if net in k['nets']})                                 # noqa: E731
        ok('a net led 2 mm past the other side: closed out of what is nearer than a third of the distance; the others of all that is too near', held('A2') == [48.0] and held('A1') == held('T1') == [12.0],
           (held('A2'), held('A1'), held('T1')))
        r = subprocess.run([sys.executable, tool('route.py'), board(td, 'asked', ENDS + OTHER), os.path.join(td, 'asked_out.kicad_pcb'), '--nets', '*', '--clearance', '0.2', '--track-width', '0.25',
                            '--via-size', '0.6', '--via-drill', '0.3'], capture_output=True, text=True, encoding='utf-8', errors='replace', env=dict(os.environ, KICAD_PLAN_FEWER='-1'))
        said = re.search(r'^JSON_PLAN: (.*)$', r.stdout, re.M)
        ok('a run asked for its plan\'s verdict alone answers for both sides', said and {'A1', 'A2', 'T1', 'T2'} <= set(json.loads(said[1])['nets']), said and said[1] or (r.stdout + r.stderr)[-300:])
        print('6. where they do come near, the run says it')
        with contextlib.redirect_stdout(io.StringIO()):
            pcb.segments = [Segment(20, 30, 44, 30, 0.25, 'F.Cu', ids['T1']), Segment(4, 31, 56, 31, 0.25, 'F.Cu', ids['A1']), Segment(4, 30.5, 56, 30.5, 0.25, 'B.Cu', ids['A2'])]
            other = copy.copy(pcb)
            other.segments = pcb.segments[1:]
            near, clear = domains(pcb), domains(other)
        ok('how near, on which layer and where', near.closest(0, 1)[:2] == (0.75, 'F.Cu') and 20 <= near.closest(0, 1)[2] <= 44 and near.closest(0, 1)[3] in (30.12, 30.13, 30.87, 30.88), near.closest(0, 1))
        ok('in the line that names the side', len(near.said('GND')) == 1 and 'LOOK' in near.said('GND')[0] and '0.75 mm, on F.Cu at (' in near.said('GND')[0], near.said('GND'))
        ok('nothing where they keep the distance', clear.closest(0, 1)[0] > 5.4 and 'LOOK' not in clear.said('GND')[0], (clear.closest(0, 1), clear.said('GND')))
        print('6b. kept from one time to the next')
        import domains as DM
        made, united, text = [], DM._united, lambda its: repr([(k['name'], k['polygon'], sorted(k['layers']), sorted(k['nets']), k['dearer']) for k in its])

        def asked(board_, fresh=False):
            """(what is asked for, how many shapes were united for it)"""
            if fresh:
                DM._KEPT.clear()
            made.clear()
            DM._united = lambda shapes: (made.append(1), united(shapes))[1]
            try:
                return text(NK.derive_other_sides(board_)), len(made)
            finally:
                DM._united = united
        with contextlib.redirect_stdout(io.StringIO()):
            first, again, more = asked(pcb, True), asked(copy.deepcopy(pcb)), copy.deepcopy(pcb)
            more.segments.append(Segment(20, 25, 44, 25, 0.25, 'B.Cu', ids['T1']))
            after, new = asked(more), asked(copy.deepcopy(more), True)
        ok('the same again, and nothing worked out', again == (first[0], 0) and first[1] > 8, (first[1], again[1], again[0] == first[0]))
        ok('one track more: its layer alone, the answer of a run that kept nothing', after[0] == new[0] != first[0] and 0 < after[1] < new[1] / 2, (after[1], new[1], after[0] == new[0]))
        print('7. a rule on the holes of the barrier\'s nets')
        from check_drc import board_design_rules
        from hole_rule_routing import RoutedHoleRules

        def kept(name, parts):
            """mm the map every net shares keeps from the pin of H6, and from a new via; mm between the pins of U3 when that part alone is fanned out"""
            path = board(td, name, parts)
            open(path[:-len('pcb')] + 'dru', 'w', encoding='utf-8').write(RULE)
            pcb = parse(path)
            holes = RoutedHoleRules(board_design_rules(pcb), pcb)
            return holes.pad_value(pcb.footprints['H6'].pads[0], 'F.Cu'), holes.new_via_value(), holes.new_via_value(among={p.net_id for p in pcb.footprints['U3'].pads})
        got = kept('barrier', ENDS + OTHER + HOLES), kept('no_barrier', ENDS + [rows('U3', 22, 6, ['D1', 'GND'], ['T1', 'GND2'], 1.5)] + OTHER[1:] + HOLES)
        ok('nothing on the board with a barrier, 5 mm on the one without; on both among the pins of the part between the sides', got == ((None, None, 5.0), (5.0, 5.0, 5.0)), got)
        got, whole = routed(td, 'holes', ENDS + OTHER + HOLES, RULE)
        ok('both lines are joined beside the ground\'s holes', all(whole.values()), whole)
        ok('and as far from the other side as without the rule', nearest(got) >= 5.35, round(nearest(got), 2))
    print(f"\n{len(FAILS)} failed" if FAILS else '\nall ok')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
