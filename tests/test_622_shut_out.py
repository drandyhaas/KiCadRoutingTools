#!/usr/bin/env python3
"""A net that a group's lanes left no way is joined inside the bus step, the lanes in its way laid again with it (awx/route_bus.py: let_out, pads_let_out, _shut_out, _lanes_aside).

  python3 tests/test_622_shut_out.py

The lanes of a bus stand between a ball of no bus and the resistor it leads to; no later step may move them, so on four of 24 boards a net or two shipped open or at a price. While the lanes
are the step's own still, the route step's last question for an open net, asked together with the routes in its way, moves them.

A chip U1 with two lanes to J1, locked as a bus's process hands them on, no via allowed about them; X, a pad between the lanes, whose other pad lies beyond the lower one:

1. X is joined, the lower lane goes round it on the other side and is whole, the upper one lies as it lay, both are locked again, and the record names what was asked, joined and moved. (Asked with
   the lanes locked, no lane gave way in any run of the step, and with lanes that this test had laid unlocked it was green);
2. where no net has lost its way the board and its summary are handed on as they came, and route.py is not asked;
3. the legs of a pair stay where they are: X stays open, and the record says so;
4. where the board grades worse the ways are not kept, and the record says why;
5. where KiCad's list of missing links is cut off, as on a board of which little is routed yet, our own check counts them;
6. the same right after a lay that left a net of the bus open, before the group is laid again: the lane in its way goes aside, the board is clean, in its own file, its summary with it, and the net
   is a lane from then on, on record and locked (it was not, and a pair joined so was taken up for a tooth: two nets of the bus shipped open);
7. a lay that broke a rule, or is clean, is left as it is, and nobody asked.

Two lanes again, with the ground poured on their layer: the strip of it between them is cut off, on it a ball of the ground and one of another rail, and one place for a
small via (8 to 10 need KiCad, which fills the pour, and are skipped without it):

8. the ground's ball is joined to the main body by that via, nothing moved for it; the other rail's ball, which that shuts in, is joined with it, the lane in its way laid again and both lanes locked as they
   were. (Whoever was joined first had the one way out, and the other net shipped open.) No clearance is less than the group's;
9. where the board grades worse for it, it stays as it was, and the record says so;
10. where the grade names no ball cut off its pour the plan is asked for the nets alone. And on a board without inner layers what the plan of all nets together leaves out at its finest sizes: nothing
    here, and no more is asked. Where it leaves something, which nets lie in pieces with no way between, and last for every pad of a poured net, whosever part it is: the ball with no place for a via
    is joined then as in 8. (The nets let out before had taken that place, and the ground shipped open.) What that plan still leaves then is what the lay is judged by. (Each net asked by itself, a rail
    of a board that ended whole read as parted, and three lays more were made for it.)

And X with a second pad between the lanes, 2.5 mm from the first:

13. each of the two has a way, to the other, and neither one to the third: X is joined as in 1, whole. (It read as a net with a way, and a rail without a pour, parted so on a board, shipped open.)
    Where it would still lie in two pieces nothing of it is laid. Asked for after the others, and on a board without inner layers alone: with them a later step pours such a rail.

15. (of 8's board, of four layers) the pad of a supply that the walls' grade names as left without a way is asked for too, whosever part it is.

14. the nearest way down to X's third pad goes between the two pads of Y, and shuts them in: asked for together with X, both are joined and whole. (A rail laid whole had the last way of a line to a
    resistor, the board graded worse for it, and the rail shipped open.)

And right after a lay that walled in a ball of a rail with many pads, none of them joined yet:

11. the ball is asked for by itself, and route.py is not asked: it is joined to the nearest of them with one lane aside, the board is clean and the rest of the rail lies as it lay. (The whole rail, laid
    for a ball or two, took the ground of so many other nets that four of them shipped open.)

12. A lane that comes back with four vias, where it had fewer, is not taken: it stays where it is and the rest is asked once more, for a net (1) and for a ball by itself (11). Neither has another way here:
    the net stays open, the ball walled in, and the lanes lie as they lay. (Of two lanes that went aside on one board one had four vias, two before.) Then alone the whole rail is asked for, and not
    kept where the board grades worse for it.
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
os.environ.pop('AWX_RULES', None)
import route_bus as RB  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from protected_nets import persist_protected_nets, pro_path_for_board, read_protected_nets  # noqa: E402
from test_622_other_pads import copper, joined  # noqa: E402
from test_circuit_record import board, pad, part  # noqa: E402

FAILS = []
SIZES = dict(track_width=0.2, fanout_track_width=0.2, via_size=0.45, via_drill=0.2, clearance=0.2)
track = lambda x0, y0, x1, y1, net, lock='': f'\t(segment (start {x0} {y0}) (end {x1} {y1}) (width 0.2) {lock}(layer "F.Cu") (net "{net}") (uuid "{uuid.uuid4()}"))\n'        # noqa: E731
lane = lambda y, net: track(5, y, 20, y, net, '(locked yes) ')        # noqa: E731
CLOSED = lambda x0, x1, n: (f'\t(zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (uuid "0e000000-0000-4000-8000-0000000000b{n}") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'      # noqa: E731
                            '\t\t(keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed)) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
                            f'\t\t(polygon (pts (xy {x0} 7) (xy {x1} 7) (xy {x1} 13) (xy {x0} 13))))\n')
NO_VIAS = ('\t(zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (uuid "0e000000-0000-4000-8000-0000000000aa") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
           '\t\t(keepout (tracks allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed)) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
           '\t\t(polygon (pts (xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19))))\n')


def handed_on(path, *nets):
    """the board at PATH with NETS its bus's lanes, as each bus's process records them"""
    persist_protected_nets(pro_path_for_board(path), dict.fromkeys(nets, 'bus'), verbose=False)
    return path


def loose(path, *nets):
    """the tracks of NETS that are not locked on the board at PATH, by their ends; None with no track of theirs"""
    with contextlib.redirect_stdout(io.StringIO()):
        b = parse_kicad_pcb(path)
    its = [s for s in b.segments if b.nets[s.net_id].name in nets]
    return sorted((b.nets[s.net_id].name, s.start_x, s.start_y, s.end_x, s.end_y) for s in its if not s.locked) if its else None


def four_vias(path, net):
    """four vias of NET more on the board at PATH, along its lane"""
    with open(path, encoding='utf-8') as f:
        text = f.read().rstrip()
    y = {'A': 9, 'B': 11}[net]
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text[:-1] + ''.join(f'\t(via (at {x} {y}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net "{net}") (uuid "{uuid.uuid4()}"))\n' for x in (9, 10, 15, 16)) + ')\n')


def ok(what, cond, detail=''):
    print(('ok   ' if cond else 'FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def stage(td, name, a='A', b='B', x=(12.5, 10.3), worse=False, asked=None, many=False, more=()):
    """_shut_out on the board with the lanes A and B laid: (the board it was given, the one it hands on, its summary, what it said). X: where the pad between them stands; MANY: B
    comes back with four vias more; MORE: parts beside those"""
    pins = [pad(1, 0, 0, a, (0.5, 0.75)), pad(2, 0, 1, 'N', (0.5, 0.75)), pad(3, 0, 2, b, (0.5, 0.75))]        # (no track between them, however fine)
    parts = [part('U1', 5, 9, pins), part('J1', 20, 9, pins), part('U2', *x, [pad(1, 0, 0, 'X', (0.5, 0.5))]), part('R2', 12.5, 14, [pad(1, 0, 0, 'X', (0.5, 0.5))]), *more, NO_VIAS]
    given, laid = board(td, name + '_given', parts), handed_on(board(td, name + '_laid', [*parts, lane(9, a), lane(11, b), track(5, 9, 5, 8, a)]), a, b)       # (a leg of A's no bus laid: not locked)
    js, work = laid[:-len('.kicad_pcb')] + '.summary.json', os.path.join(td, name)
    with open(js, 'w', encoding='utf-8') as f:
        json.dump(dict(routed=[a, b], refused={}), f)
    said, real, alone = [], RB.board_grade, RB.route_alone

    def grade(*args, **k):
        g = real(*args, **k)
        return dict(g, drc=dict(g['drc'], n=1)) if worse and k.get('tag') == 'let_out' else g

    def route(*args, **k):
        if asked is not None:
            asked.append(args[2])
        why = alone(*args, **k)
        if many and copper(args[1])['B'] != copper(laid)['B']:
            four_vias(args[1], 'B')
        return why
    RB.board_grade, RB.route_alone = grade, route
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            sj = dict(buses=[dict(src='U1', dest='J1', exit=0, summary=js)], grade=real(given, laid, [('U1', ['J1'], [a, b])], work, log=lambda *_a: None))
            with RB._installed(RB._standing_sizes(given, sj, SIZES)[0]):
                out, _js, sj_new = RB._shut_out(given, laid, js, sj, [('U1', 'J1')], said.append, SIZES)
    finally:
        RB.board_grade, RB.route_alone = real, alone
    return laid, out, sj_new, ' '.join(said)


def walled(td, name='walled'):
    """_lanes_aside after a lay that walled in the ball U1.4 of the rail 'V' between its two lanes, the rail's other pads (C1) each by itself: what lay gives"""
    pins = [pad(i, x, y, n, (0.3, 0.3)) for i, (n, x, y) in enumerate([('A', 0, 0), ('N', 0, 1), ('B', 0, 2), ('V', 3, 1)], 1)]
    parts = [part('U1', 5, 9, pins), part('J1', 20, 9, pins[:3]), part('C1', 7, 14, [pad(i + 1, 1.5 * i, 0, 'V', (0.3, 0.3)) for i in range(7)]), NO_VIAS, CLOSED(2, 4.7, 1), CLOSED(20.3, 23, 2)]
    return lay(td, name, parts=parts, own=('A', 'B'), worse=True)


def strip(td, name, worse=False, cut=True, left=None, no_way=(), inner=False):
    """_shut_out on the board with one exit for two rails, 'GND' of U1.4 and 'V' of U1.5: (the board as it was laid, the one it hands on, its summary, what it said, how the plan was asked). WORSE: a
    violation in each grade after the first; CUT False: the grade names no ball cut off; LEFT: what the plan of all nets is made to leave out, one set each time it is asked; NO_WAY: the supply pads that
    the grade names as left without a way; INNER: a board of four layers"""
    pins, dot = [('A', 0, -0.5), ('N', 0, 0), ('B', 0, 0.5)], (0.3, 0.3)
    own = lambda more=(): [pad(i, x, y, n, dot) for i, (n, x, y) in enumerate([*pins, *more], 1)]       # noqa: E731
    shut = lambda x0, x1, n: NO_VIAS.replace('00aa', f'00b{n}').replace('(xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19)', f'(xy {x0} 9) (xy {x1} 9) (xy {x1} 11) (xy {x0} 11)')        # noqa: E731
    pour = ('\t(zone (net "GND") (net_name "GND") (layer "F.Cu") (uuid "0e000000-0000-4000-8000-0000000000cc") (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.2)\n'
            '\t\t(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts (xy 0.5 0.5) (xy 29.5 0.5) (xy 29.5 19.5) (xy 0.5 19.5))))\n')
    # (the rail's other pads, more than the plan asks for as one net: C1)
    parts = [part('U1', 5, 10, own([('GND', 3, 0), ('V', 13, 0)])), part('J1', 20, 10, own()), part('C1', 7, 14, [pad(i + 1, i, 0, 'V', dot) for i in range(7)]),
             part('C2', 25, 5, [pad(1, 0, 0, 'GND'), pad(2, 0, 2, 'GND')]), pour, shut(4, 13.65, 1), shut(14.35, 21, 2), track(7, 14, 13, 14, 'V')]
    given, laid = board(td, name + '_given', parts), handed_on(board(td, name + '_laid', [*parts, lane(9.5, 'A'), lane(10.5, 'B')]), 'A', 'B')
    for path in (given, laid) if inner else ():
        with open(path, encoding='utf-8') as f:
            text = f.read()
        with open(path, 'w', encoding='utf-8', newline='\n') as f:
            f.write(text.replace('(2 "B.Cu" signal)', '(4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal)', 1))
    js = laid[:-len('.kicad_pcb')] + '.summary.json'
    with open(js, 'w', encoding='utf-8') as f:
        json.dump(dict(routed=['A', 'B'], refused={}), f)
    said, asked, real, start = [], [], RB.board_grade, RB.plan_boxed_start

    def grade(*args, **k):
        g = real(*args, **k)
        return dict(g, drc=dict(g['drc'], n=1)) if worse and str(k.get('tag')).startswith('cut_off') else g

    def plan(path, **k):
        asked.append(sorted(k))
        ask = start(path, **k)
        if left and k.get('joint'):
            its = left.pop(0)
            ask.left = lambda: set(its)
        return ask
    RB.board_grade, RB.plan_boxed_start = grade, plan
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            g = real(given, laid, [('U1', ['J1'], ['A', 'B'])], os.path.join(td, name), log=lambda *_a: None)
            sj = dict(buses=[dict(src='U1', dest='J1', exit=0, summary=js)], grade=g if cut else dict(g, plane_balls=dict(g['plane_balls'], cut=[]), walled=dict(g['walled'], no_way=[*no_way])))
            with RB._installed(RB._standing_sizes(given, sj, SIZES)[0]):
                out, _js, new = RB._shut_out(given, laid, js, sj, [('U1', 'J1')], said.append, SIZES)
    finally:
        RB.board_grade, RB.plan_boxed_start = real, start
    return laid, out, g, new, ' '.join(said), asked


def lay(td, name, spoil=None, block=(0.5, 1.4), parts=None, own=('A', 'B', 'C'), worse=False, sheet=''):
    """_lanes_aside after a lay that left C open, a pad of another net between its two ends and a lane on either side: (the board before, the lay, the summary it came with and the one after, whether it
    is clean, what was said, how often route.py was asked). SPOIL: the violations its grade names; PARTS: another board; OWN: the bus's nets; WORSE: a pad more walled in where a whole net is let out; SHEET: the path before
    their names on the board, which a bus's summary leaves out"""
    a, b, c = (sheet + n for n in 'ABC')
    pins = [pad(1, 0, 0, a, (0.5, 0.75)), pad(2, 0, 1, c, (0.5, 0.75)), pad(3, 0, 2, b, (0.5, 0.75))]
    parts = parts or [part('U1', 5, 9, pins), part('J1', 20, 9, pins), part('U2', 12.5, 10, [pad(1, 0, 0, 'N', block)]), NO_VIAS, CLOSED(2, 4.7, 1), CLOSED(20.3, 23, 2)]
    given, laid = board(td, name + '_given', parts), handed_on(board(td, name + '_laid', [*parts, lane(9, a), lane(11, b)]), a, b)
    was, js, its, asked, said, alone, real = laid.replace('_laid', '_was'), laid[:-len('.kicad_pcb')] + '.summary.json', os.path.join(td, name + '.own.json'), [], [], RB.route_alone, RB.board_grade
    shutil.copyfile(laid, was)
    with open(its, 'w', encoding='utf-8') as f:
        json.dump(dict(routed=list(own), refused={}), f)
    RB.route_alone = lambda *a, **k: asked.append(a[2]) or alone(*a, **k)

    def grade(*args, **k):
        g = real(*args, **k)
        return dict(g, walled=dict(g['walled'], walled=[*g['walled']['walled'], 'U1.1', 'U1.2'])) if worse and k.get('tag') == 'let_out' else g
    RB.board_grade = grade
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            g = RB.board_grade(given, laid, [('U1', ['J1'], list(own))], os.path.join(td, name), log=lambda *_a: None)
            sj = dict(buses=[dict(src='U1', dest='J1', exit=1, summary=its)], grade=g if spoil is None else dict(g, drc=dict(g['drc'], n=spoil)))
            with RB._installed(RB._standing_sizes(given, sj, SIZES)[0]):
                new, clean = RB._lanes_aside(given, laid, js, sj, said.append, SIZES)
    finally:
        RB.route_alone, RB.board_grade = alone, real
    return was, laid, sj, new, clean, ' '.join(said), asked


def main():
    with tempfile.TemporaryDirectory(prefix='shut_out_') as td:
        laid, out, sj, said = stage(td, 'one')
        was, now, rec = copper(laid), copper(out), sj.get('shut_out')
        ok('1. the net shut in is joined, and the lane that moved is whole', not joined(laid, 'X') and all(joined(out, n) for n in 'XAB'), (rec, said))
        ok('1. ...the other lane as it lay, the board clean', now['A'] == was['A'] and now['B'] != was['B'] and sj['grade']['open'] == [] and sj['grade']['drc']['n'] == 0, (now, sj['grade']))
        ok('1. ...both locked as they came, and what was not locked is not', loose(laid, 'A', 'B') == loose(out, 'A', 'B') == [('A', 5, 9, 5, 8)], (loose(laid, 'A', 'B'), loose(out, 'A', 'B')))
        ok('1. ...and said', rec and (rec['asked'], rec['joined'], rec['moved'], rec['left']) == (['X'], ['X'], ['B'], {}) and 'X joined, 1 net(s) laid again with them (B)' in said, (rec, said))
        asked = []
        laid, out, sj, said = stage(td, 'free', x=(12.5, 12.5), asked=asked)
        ok('2. no net shut in: handed on as it came, nobody asked', out == laid and not asked and 'shut_out' not in sj and not said, (out, asked, said))
        laid, out, sj, said = stage(td, 'pair', a='L_P', b='L_N')
        ok("3. a pair's legs stay, and the net open", out == laid and sj['shut_out']['joined'] == [] and list(sj['shut_out']['left']) == ['X'] and 'none joined; left: X' in said, (sj.get('shut_out'), said))
        laid, out, sj, said = stage(td, 'worse', worse=True)
        ok('4. a board that grades worse for it is not kept, and it says so', out == laid and sj['shut_out']['joined'] == [] and 'grades worse' in sj['shut_out']['left']['X'], (sj.get('shut_out'), said))
        import env_knobs
        import kicad_oracle
        import pour_cut_exchange as P
        real, since = (kicad_oracle.kicad_unconnected, kicad_oracle.find_kicad_cli), env_knobs.LAID_SINCE
        kicad_oracle.kicad_unconnected, kicad_oracle.find_kicad_cli = lambda *a, **k: [('X',)] * P.LISTED, lambda *a, **k: 'a kicad-cli'
        try:
            env_knobs.LAID_SINCE = ''
            cut = P._links(laid, laid)
            env_knobs.LAID_SINCE = laid
            own = P._links(laid, laid)
        finally:
            (kicad_oracle.kicad_unconnected, kicad_oracle.find_kicad_cli), env_knobs.LAID_SINCE = real, since
        ok('5. a list cut off is no answer, but for a step that asks between two of its own: there our own check counts', cut is None and own['X'] == 1 and not own['A'], (cut, own))
        two = [part('U3', 15, 10.3, [pad(1, 0, 0, 'X', (0.5, 0.5))])]
        laid, out, sj, said = stage(td, 'two', more=two)
        was, now, rec = copper(laid), copper(out), sj.get('parted')
        ok('13. a net of which two pads have a way to one another and none to the third is joined, whole, the lane in its way aside', not joined(laid, 'X') and all(joined(out, n) for n in 'XAB') and now['A'] == was['A'] and now['B'] != was['B']
           and sj['grade']['open'] == [] and sj['grade']['drc']['n'] == 0, (rec, said, sj['grade']))
        ok('13. ...and said', rec and (rec['asked'], rec['joined'], rec['moved'], rec['left']) == (['X'], ['X'], ['B'], {}) and 'left in pieces with no way between them' in said and 'shut_out' not in sj, (rec, said))
        laid, out, sj, said = stage(td, 'two_pair', a='L_P', b='L_N', more=two)
        ok('13. ...where no lane may go aside nothing of it is laid', out == laid and not copper(out).get('X') and sj['parted']['joined'] == [] and list(sj['parted']['left']) == ['X'] and RB.left_out(sj) == ['X'], (sj.get('parted'), said))
        asked, planned = [], RB.laid_as_planned
        beside = [*two, part('R3', 11.5, 12.6, [pad(1, 0, 0, 'Y', (0.5, 0.5))]), part('R4', 13.5, 12.6, [pad(1, 0, 0, 'Y', (0.5, 0.5))]), *(CLOSED(x0, x1, n).replace(' 7)', f' {y0})').replace(' 13)', f' {y1})') for n, (x0, x1, y0, y1) in enumerate([(1, 29, 14.4, 19), (1, 4.7, 1, 14.4), (20.3, 29, 1, 14.4)], 3)),
                  track(10.3, 13.4, 10.3, 14.2, 'A', '(locked yes) ')]       # (copper of the bus beside Y, by itself: the step asks after the pads near its own)
        RB.laid_as_planned = lambda *_a: {}         # (a rail's necked tracks: it lies as route.py lays it)
        try:
            laid, out, sj, said = stage(td, 'beside', more=beside, asked=asked)
        finally:
            RB.laid_as_planned = planned
        rec = sj.get('parted') or {}
        ok('14. the net whose pads its way shuts in is asked for with it, and both are whole', asked[-2:] == [['X'], ['X', 'Y']] and all(joined(out, n) for n in 'XYB') and rec.get('joined') == ['X', 'Y'] and rec['left'] == {}
           and RB._group_key(sj) == (0, 0, 0), (asked, rec, sj['grade'].get('walled'), said))
        was, laid, sj, new, clean, said, asked = lay(td, 'open')
        a, b = copper(was), copper(laid)
        moved = [n for n in 'AB' if b[n] != a[n]]           # (either lane may give way)
        ok('6. a net of the bus left open is joined, a lane in its way aside, the board clean, in its own file', sj['grade']['open'] == ['C'] and clean and all(joined(laid, n) for n in 'ABC')
           and len(moved) == 1 and new['grade']['open'] == [] and loose(laid, 'A', 'B') == [], (moved, new.get('let_out'), said))
        held = read_protected_nets(pro_path_for_board(laid))
        ok('6. ...and is a lane from then on, on record and locked as they are', held == dict.fromkeys('ABC', 'bus') and loose(laid, 'C') == [], (held, loose(laid, 'C')))
        path = lay(td, 'sheet', sheet='/S/')[1]
        held = read_protected_nets(pro_path_for_board(path))
        ok('6. ...the same where the board names its nets with the path of their sheet, and the summary without', held == {f'/S/{n}': 'bus' for n in 'ABC'} and all(joined(path, f'/S/{n}') for n in 'ABC'), held)
        with open(laid[:-len('.kicad_pcb')] + '.summary.json', encoding='utf-8') as f:
            told = json.load(f)
        ok('6. ...its summary says what gave way', told['let_out']['joined'] == ['C'] and told['let_out']['moved'] == moved and told['grade']['open'] == [] and '1 net(s) open and 0 pad(s) walled in' in said, (told.get('let_out'), said))
        was, laid, sj, new, clean, said, asked = lay(td, 'rule', spoil=1)
        ok('7. a lay that broke a rule is none of its business', new is sj and not clean and not asked and copper(laid) == copper(was), (asked, said))
        shut, sj['grade'] = sj['grade'], dict(sj['grade'], open=[], drc=dict(sj['grade']['drc'], n=0))
        ok('7. ...nor a clean one', RB._lanes_aside(laid, laid, laid + '.json', sj, said, SIZES) == (sj, False), shut)
        was, laid, sj, new, clean, said, asked = walled(td)
        a, b, rec = copper(was), copper(laid), new.get('pads_out') or {}
        ok('11. a ball of a rail walled in is joined by itself, one lane aside, the board clean', sj['grade']['walled']['walled'] == ['U1.4'] and clean and asked == [] and 'let_out' not in new and [n for n in 'AB' if a[n] != b[n]] == rec.get('moved')
           and len(rec['moved']) == 1 and rec['joined'] == ['U1.4'] and loose(laid, 'A', 'B') == [] and all(joined(laid, n) for n in 'AB'), (sj['grade']['walled'], rec, said))
        from net_rescue import _net_component_info
        with contextlib.redirect_stdout(io.StringIO()):
            hang = [sorted(len(ps) for ps in _net_component_info(q, next(i for i, n in q.nets.items() if n.name == 'V'))[2].values()) for q in map(parse_kicad_pcb, (was, laid))]
        ok('11. ...to one pad, the rest of the rail as it lay', hang == [[1] * 8, [1] * 6 + [2]], hang)
        asked = []
        laid, out, sj, said = stage(td, 'many', asked=asked, many=True)
        ok('12. a lane that comes back with four vias is not taken: asked once more with it where it is, and the net stays open', asked == [['X'], ['X']] and out == laid and sj['shut_out']['joined'] == []
           and 'grades' not in str(sj['shut_out']['left']), (asked, sj.get('shut_out'), said))
        repair, turns = P.repair_cut_pieces, []

        def more(path, links, may, *args, **k):
            had, rec = copper(path), repair(path, links, may, *args, **k)
            turns.append(sorted(set(may) & {'A', 'B'}))
            for n in 'AB':
                if copper(path)[n] != had[n]:
                    four_vias(path, n)
            return rec
        P.repair_cut_pieces = more
        try:
            was, laid, sj, new, clean, said, asked = walled(td, 'walled_many')
        finally:
            P.repair_cut_pieces = repair
        ok('12. ...nor for a ball asked for by itself', turns[:2] == [[], ['A', 'B']] and len(turns) == 3 and len(turns[2]) == 1 and not clean and new['pads_out']['joined'] == [] and copper(laid) == copper(was),
           (turns, new.get('pads_out'), said))
        ok('12. ...then the whole rail is asked for, and not kept where that grades worse', asked == [['V']] and new['rails_out']['joined'] == [] and 'grades worse' in str(new['rails_out']['left']), (asked, new.get('rails_out')))
        import kicad_exact_fill as kf
        if kf.refill_islands_ex(was)[0] is None:
            print('skip 8 to 10: no KiCad to fill the pour with')
        else:
            two_rails(td, kf)
    print(f'\n{"PASS" if not FAILS else "FAIL"}: {len(FAILS)} failure(s)')
    return 1 if FAILS else 0


def two_rails(td, kf):
    """8 to 10"""
    laid, out, g, new, said, asked = strip(td, 'strip')
    was, now, rec = copper(laid), copper(out), new.get('cut_off') or {}
    with contextlib.redirect_stdout(io.StringIO()):
        whole = max(RB._pieces(out, kf)[1]['GND'], key=lambda c: c[1])[0]
    ok('8. (the ball is cut off its pour by the lanes, and nothing else is wrong)', g['plane_balls']['cut'] == ['U1.4 (GND)'] and RB._group_key(dict(grade=g)) == (0, 0, 0), g)
    ok("8. the ground's ball is on the main body of its pour, by the one small via", 'U1.4' in whole and [v[2] for v in now.get('GND', ()) if len(v) == 3] == [0.25] * 2, (sorted(whole), now.get('GND'), said))
    ok('8. ...and the ball that shut in is joined with it, the lane in its way laid again, the other as it lay', all(joined(out, n) for n in 'ABV') and now['A'] == was['A'] and now['B'] != was['B'], (now, said))
    ok('8. ...the lanes locked as they came', loose(out, 'A', 'B') == [], said)
    ok('8. ...nothing nearer than the group lays it, nothing open, nobody walled in', RB._group_key(new) == (0, 0, 0) and new['grade']['plane_balls']['cut'] == [], new['grade'])
    ok('8. ...and said', (rec.get('asked'), rec.get('joined'), rec.get('shut'), rec.get('moved'), rec.get('left')) == (['U1.4'], ['U1.4'], ['U1.5'], ['B'], {})
       and 'U1.4 joined and with them, shut in, U1.5, 1 net(s) laid again with them (B)' in said, (rec, said))
    laid, out, g, new, said, asked = strip(td, 'strip_worse', worse=True)
    rec = new.get('cut_off') or {}
    ok('9. a board that grades worse for it is not kept, and it says so', out == laid and rec.get('joined') == [] and 'grades worse' in rec['left']['U1.4'] and new['grade'] is g, (rec, said))
    laid, out, g, new, said, asked = strip(td, 'strip_named', cut=False, no_way=['U1.4'], inner=True)
    rec = new.get('cut_off') or {}
    ok("15. no ball cut off by the fill, and a supply pad that the walls' grade names as left without a way: joined as in 8, the plan asked for the nets alone", asked == [['verdict']]
       and (rec.get('asked'), rec.get('joined'), rec.get('shut'), rec.get('left')) == (['U1.4'], ['U1.4'], ['U1.5'], {}) and all(joined(out, n) for n in 'ABV') and RB._group_key(new) == (0, 0, 0), (asked, rec, said))
    laid, out, g, new, said, asked = strip(td, 'strip_unnamed', cut=False, inner=True)
    ok('15. ...none named: handed on as it came', out == laid and asked == [['verdict']] and 'cut_off' not in new, (asked, new.get('cut_off'), said))
    laid, out, g, new, said, asked = strip(td, 'strip_none', cut=False)
    ok('10. with no ball cut off the plan is asked for the nets alone, and then whether all of them together leave anything out: nothing', out == laid and asked == [['verdict'], ['joint']] and new['plan_leaves'] == [] == RB.left_out(new)
       and not {'cut_off', 'parted', 'islands'} & set(new), (asked, said, new.get('plan_leaves')))
    laid, out, g, new, said, asked = strip(td, 'strip_left', cut=False, left=[{'GND at U1.4'}, {'GND at C2.1'}])
    rec = new.get('islands') or {}
    ok('10. ...where they do, for those in pieces, then for every pad of a poured net: the ball is joined as in 8', asked == [['verdict'], ['joint'], ['parted', 'verdict'], ['pads'], ['pads'], ['joint']]
       and 'cut_off' not in new and (rec.get('asked'), rec.get('joined'), rec.get('shut'), rec.get('left')) == (['U1.4'], ['U1.4'], ['U1.5'], {}) and all(joined(out, n) for n in 'ABV') and RB._group_key(new) == (0, 0, 0), (asked, rec, said))
    ok('10. ...and what they leave out then is what the lay is judged by', RB.left_out(new) == ['GND at C2.1'] and 'leaves out at its finest sizes: GND at C2.1' in said, (RB.left_out(new), said))


if __name__ == '__main__':
    sys.exit(main())
