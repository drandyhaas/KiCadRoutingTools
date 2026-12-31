#!/usr/bin/env python3
"""A NET CLASS THAT ASKS MORE CLEARANCE THAN THE BOARD'S ORDINARY NETS KEEPS IT THROUGH THE CHAIN, and an open net is never the price.

  python3 tests/test_autoroute_classes_apart.py

The chain routes at a fab's clearance, the board's classes capped at it: a stock class is a wish. It capped a class of its own with
them, a high voltage at 0.75 mm under a Default class of 0.3, laid its nets at 0.127 and wrote the class down, so that no checker
said a word. Such a class is a statement about its nets (fab_tiers.asks_more), and every step keeps it.

0. What the ordinary nets of a board are asked: the Default class's clearance, or what more than half of the nets to be routed are, where that
   is more. A class with most of the nets in it is capped as the Default class is, one that asks more than it is not; and a later step, which finds
   both lowered, reads the value the first one noted. What asks less than a tenth more (mils rounded) asks no more.
1. The passes of the route step: one rung more, after every finer size, which has the nets of such classes no farther off than any other
   (--net-clearances), what their classes ask a price for them (--keep-away); none on a board without such a class, nor under --board-rules.
2. What the shipped board says of them: which net stands nearer than its class asks, how near, beside what, the nearest first; two pads
   are the parts' own; a class whose nets all keep it is said to be kept.
3. The chain on a board with a slot between two walls. Wide enough: the net goes through at its class's 0.8 mm. Too narrow for that: it
   goes through all the same, nothing is open, the last lines name it, and the project keeps the class, so that KiCad shows the places.
   A FEW PLACES DO NOT COST A WHOLE RUNG: that net alone comes nearer, in one pass at the first sizes (route_nearer); another net of the class
   that has its room keeps the distance, and no finer size is tried. AND IT COMES NEARER IN THE SLOT ALONE: a net beside its straight way, with
   room to pass it at 0.8 mm, is passed so.
4. Whose distance closes an open net's way (ways_on.whose_distance): its own; that of a net beside its way, and of two such the one it passes;
   none where it has its way all the same, or none with every class near. Its own too where only THE FINER VIA of a retry joins it: that was not seen, and
   the chain let every net of every such class nearer for one pad.
5. The pass from the best board at the finest sizes, where a way is found at those only: that net alone comes nearer, and every other net of its class is held
   to the class's distance, where all of them were let near.
"""
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import autoroute as A  # noqa: E402

BAD, N = [], [0]
SIZES = dict(clearance=0.127, track=0.127, via=0.45, drill=0.2, grid=0.1, size_rungs=[dict(name='standard', clearance=0.127, track=0.127),
                                                                                       dict(name='floor', clearance=0.1, track=0.1)])
HV = {'HV': {'clearance': 0.8, 'nets': ['HV1', 'HV2']}}


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(('ok   ' if good else 'FAIL ') + what + (f' -- got {str(detail)[:500]}' if detail != '' and not good else ''), flush=True)


NAMES = ['M1', 'M2', 'M3', 'V1', 'N1', 'N2', *(f'S{k}' for k in range(6))]                     # (the S have one pad each: nothing to route)
#: (how many nets are in the class Most at 0.25, what the Default class asks, what the ordinary nets are asked, the classes that ask more)
MEASURED = ((2, 0.2, 0.2, ['HV', 'Most']), (4, 0.2, 0.25, ['HV']), (4, 0.3, 0.3, ['HV']))


def measured(folder, most, asks):
    """A board whose nets NAMES have two pads, but the S; its project with MOST of them in a class at 0.25, V1 in one at 0.6 and a Default class that ASKS"""
    out = ['(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4") (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (25 "Edge.Cuts" user))',
           '(net 0 "") ' + ' '.join(f'(net {i + 1} "{n}")' for i, n in enumerate(NAMES)), '(gr_rect (start 0 0) (end 40 40) (stroke (width 0.05) (type solid)) (fill no) (layer "Edge.Cuts"))']
    out += [f'(footprint "p:{n}{k}" (layer "F.Cu") (at {3 + 10 * k} {3 + 3 * i}) (property "Reference" "{n}{k}" (at 0 0) (layer "F.SilkS")) (pad "1" smd rect (at 0 0) (size 0.6 0.6) '
            f'(layers "F.Cu") (net {i + 1} "{n}")))' for i, n in enumerate(NAMES) for k in range(1 if n[0] == 'S' else 2)]
    path = os.path.join(folder, 'b.kicad_pcb')
    with open(path, 'w') as fh:
        fh.write('\n'.join(out + [')']))
    stock = {'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3, 'tuning_profile': ''}
    with open(path[:-9] + 'kicad_pro', 'w') as fh:
        json.dump({'board': {'design_settings': {'rules': {}}}, 'net_settings': {'meta': {'version': 4}, 'classes': [
            {'name': 'Default', 'clearance': asks, 'priority': 2147483647, **stock}, {'name': 'Most', 'clearance': 0.25, 'priority': 1, **stock},
            {'name': 'HV', 'clearance': 0.6, 'priority': 0, **stock}],
            'netclass_patterns': [{'netclass': 'Most', 'pattern': n} for n in ['M1', 'M2', 'M3', 'N1'][:most]] + [{'netclass': 'HV', 'pattern': 'V1'}]}}, fh)
    return path


def measure():
    from fab_tiers import asks_more, cap_net_clearances, ordinary_clearance
    from fix_kicad_drc_settings import fix_project_for_output
    from list_nets import board_ordinary_clearance, classes_that_ask_more, net_clearance_map_by_id
    import contextlib
    import io
    for most, asks, ordinary, apart in MEASURED:
        with tempfile.TemporaryDirectory() as td:
            path, its = measured(td, most, asks), ['M1', 'M2', 'M3', 'N1'][:most]
            nets = {i + 1: n for i, n in enumerate(NAMES)}
            routed = {i: n for i, n in nets.items() if n[0] != 'S'}
            quiet = io.StringIO()
            with contextlib.redirect_stdout(quiet):
                got = board_ordinary_clearance(path), sorted(classes_that_ask_more(path, routed))
                capped = {nets[i]: mm for i, mm in cap_net_clearances(net_clearance_map_by_id(path, nets), 0.1, net_names=nets, board_path=path).items()}
                fix_project_for_output(path, path, clearance=0.1, class_ceiling=0.1)
                later = board_ordinary_clearance(path), sorted(classes_that_ask_more(path, routed))
            with open(path[:-9] + 'kicad_pro') as fh:
                now = {c['name']: c['clearance'] for c in json.load(fh)['net_settings']['classes']}
        kept = 0.25 if 'Most' in apart else 0.1
        check(f'0. {most} of 6 nets in a class at 0.25, the Default class at {asks}: ordinary is {ordinary}, and {" and ".join(apart)} ask(s) more', got == (ordinary, apart), got)
        check('0. ...the others capped, in the map and in the project', capped == {**{n: kept for n in its}, 'V1': 0.6} and now == {'Default': 0.1, 'Most': kept, 'HV': 0.6}, (capped, now))
        check('0. ...and a later step reads the same', later == (ordinary, apart), later)
    check('0. no Default class to measure by: none', ordinary_clearance({}, [0.2] * 5) is None)
    check('0. mils rounded ask no more, a class of half as much again does', [asks_more(*q) for q in ((0.1524, 0.15), (0.127, 0.125), (0.22, 0.2), (0.15, 0.1))]
          == [False, False, False, True])


def rungs():
    plain, apart = A.route_rungs(SIZES), A.route_rungs(dict(SIZES, classes_apart=HV))
    check('1. one rung more, at the finest sizes, without those classes', apart[:2] == plain and apart[2:] == [dict(plain[-1], name='classes', cut=True)], apart)
    check('1. its passes have rows of their own', A.route_tags(dict(SIZES, classes_apart=HV))[-1][0] == 'route_classes' and len(A.route_tags(SIZES)) == 2)
    with tempfile.TemporaryDirectory() as td:
        cut, one = (A.cut_classes(dict(SIZES, classes_apart=HV), 0.1, td, nets) for nets in (True, ['HV2']))
        named = []
        for its in (cut, one):
            with open(its[1]) as fh:
                named.append(json.load(fh))
        args = [A._rules_args(dict(SIZES, **more), 0.1) for more in ({}, {'classes_cut': cut}, {'classes_cut': cut, 'board_rules': True})]
    check('1. its nets at the clearance of the pass, by name; the ceiling with it, and none of it under the board\'s own rules',
          named[0] == {'HV1': 0.1, 'HV2': 0.1} and args[0] == ['--clearance-ceiling', '0.1'] and args[1] == [*args[0], *cut] and cut[0] == '--net-clearances'
          and args[2] == ['--clearance', '0.1', '--escalation', 'board'], (named, args))
    check('1. ...with the class\'s distance as a price for the nets that come nearer, and for those alone',
          cut[2:] == ['--keep-away', 'HV[1/],HV[2/]:*:0.8'] and named[1] == {'HV1': 0.8, 'HV2': 0.1} and one[2:] == ['--keep-away', 'HV[2/]:*:0.8'], (cut, one, named))


def words():
    row = lambda kind, a, b, over, asked=0.8, **more: dict(type=kind, net1=a, net2=b, overlap_mm=over, required_mm=asked, **more)      # noqa: E731
    d = {'items': [row('segment-segment', 'A', 'HV1', 0.3, closest_pt1=[1.0, 2.0]), row('pad-segment', 'HV1', 'B', 0.5, closest_pt=[3.0, 4.0]),
                   row('pad-pad', 'HV2', 'C', 0.4), row('segment-segment', 'A', 'B', 0.02, asked=0.1), row('segment-via', 'HV2', 'C', 0.1, accepted='x')]}
    near = A.nearer_than_class(d, HV)
    check('2. the net that stands nearer, how near at the nearest, beside what, in how many places; not two pads, not what is accepted, no other shortfall',
          near == [dict(net='HV1', asks_mm=0.8, nearest_mm=0.3, places=2, beside='B', at=[3.0, 4.0], **{'class': 'HV'})], near)
    said, kept = A.said_of_classes(HV, near), A.said_of_classes(HV, [])
    check('2. ...in one line for the class', len(said) == 1 and 'HV1 0.3 mm beside B at (3, 4)' in said[0] and '1 of its 2 net(s)' in said[0], said)
    check('2. a class that is kept: said so', len(kept) == 1 and 'its 2 net(s) keep it' in kept[0] and A.said_of_classes({}, []) == [], kept)


def shut_in(path):
    """the pad of HV1 on the left, 0.3 mm square, in a pen of locked track on the front, 0.6 mm wide inside: a via of 0.45 mm finds no room there, one of 0.25 does, and none 0.8 mm off"""
    with open(path) as fh:
        text = fh.read()
    head, rest = text.split('(footprint "p:R1"', 1)
    pen = [(2.2, 3.6, 3.8, 3.6), (3.8, 3.6, 3.8, 4.4), (3.8, 4.4, 2.2, 4.4), (2.2, 4.4, 2.2, 3.6)]
    text = head + '(footprint "p:R1"' + rest.replace('(size 0.6 0.6)', '(size 0.3 0.3)', 1).rstrip()[:-1] + ''.join(
        f'(segment (start {a} {b}) (end {c} {d}) (width 0.2) (locked yes) (layer "F.Cu") (net 2))\n' for a, b, c, d in pen) + ')'
    with open(path, 'w') as fh:
        fh.write(text)


def board(path, slot, beside=False, to_the_edge=False):
    """two walls of locked track with SLOT mm between them on both layers; HV1, of a class at 0.8 mm, has a pad on either side, HV2 of that class and the others both on one.
    BESIDE: a net N4 too, 0.4 mm off the straight way of HV1 to the slot, which has 0.8 mm on the other side. TO_THE_EDGE: no way round the walls either"""
    ends = (0.1, 7.9) if to_the_edge else (0.6, 7.4)
    walls = [(ends[0], 4.0 - slot / 2 - 0.1, 2), (4.0 + slot / 2 + 0.1, ends[1], 3)]
    pads = [('R1', 3, 4, 1, 'HV1'), ('R2', 17, 4, 1, 'HV1'), ('R3', 3, 2, 4, 'N1'), ('R4', 7, 2, 4, 'N1'), ('R5', 13, 6.5, 5, 'HV2'), ('R6', 18, 6.5, 5, 'HV2'),
            ('R7', 13, 1, 6, 'N2'), ('R8', 18, 1, 6, 'N2'), ('R9', 3, 6.5, 7, 'N3'), ('R10', 7, 6.5, 7, 'N3')]
    pads += [('R11', 5.2, 4.8, 8, 'N4'), ('R12', 7.5, 4.8, 8, 'N4')] if beside else []
    out = ['(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")',
           '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))',
           '(setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "HV1") (net 2 "W1") (net 3 "W2") (net 4 "N1") (net 5 "HV2") (net 6 "N2") (net 7 "N3") (net 8 "N4")',
           '(gr_rect (start 0 0) (end 20 8) (stroke (width 0.05) (type solid)) (fill no) (layer "Edge.Cuts"))']
    out += [f'(footprint "p:{r}" (layer "F.Cu") (at {x} {y}) (property "Reference" "{r}" (at 0 0) (layer "F.SilkS"))'
            f' (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {i} "{n}")))' for r, x, y, i, n in pads]
    out += [f'(segment (start 10 {a}) (end 10 {b}) (width 0.2) (locked yes) (layer "{la}") (net {i}))' for la in ('F.Cu', 'B.Cu') for a, b, i in walls]
    with open(path, 'w') as fh:
        fh.write('\n'.join(out + [')']))
    cls = {'track_width': 0.2, 'via_diameter': 0.45, 'via_drill': 0.2}
    with open(path[:-9] + 'kicad_pro', 'w') as fh:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_track_width': 0.1}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.2, **cls}, {'name': 'HV', 'clearance': 0.8, **cls}],
                                    'meta': {'version': 4}, 'netclass_patterns': [{'netclass': 'HV', 'pattern': 'HV*'}]}}, fh)


def chain(td, name, slot, beside=False, to_the_edge=False):
    """(the run's summary, its lines, the classes of the project it ships)"""
    src, out = os.path.join(td, name + '.kicad_pcb'), os.path.join(td, name + '_out.kicad_pcb')
    board(src, slot, beside, to_the_edge)
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'autoroute.py'), src, out], capture_output=True, text=True, cwd=ROOT)
    said = re.findall(r'^AUTOROUTE_SUMMARY: (\{.*\})$', r.stdout, re.M)
    if not said or not os.path.exists(out):
        raise SystemExit('BROKEN TEST: the chain ended without a board\n' + (r.stdout + r.stderr)[-2000:])
    with open(out[:-9] + 'kicad_pro') as fh:
        project = json.load(fh)
    steps = [json.loads(ln[16:]) for ln in r.stdout.splitlines() if ln.startswith('AUTOROUTE_STEP: ')]
    # ({a pass: what it holds each net of the classes to})
    held = {}
    for q in steps:
        cmd = [str(c) for c in q.get('cmd') or ()]
        if q.get('state') == 'done' and '--net-clearances' in cmd:
            with open(cmd[cmd.index('--net-clearances') + 1]) as fh:
                held[q['tag']] = json.load(fh)
    return dict(json.loads(said[-1]), held=held, passes=[q['tag'] for q in steps if q.get('state') == 'done' and q['tag'].startswith('route')]), [
        ln for ln in r.stdout.splitlines() if ln.startswith('AUTOROUTE: net class HV asks')], {c['name']: c['clearance'] for c in project['net_settings']['classes']}


def runs():
    with tempfile.TemporaryDirectory() as td:
        s, lines, project = chain(td, 'wide', 2.0)
        check('3. a slot wide enough: nothing open, the class kept and said to be', s['open'] == 0 and s['nearer_than_class'] == [] and len(lines) == 1
              and 'keep it' in lines[0] and project['HV'] == 0.8 and project['Default'] < 0.2, (s['open'], s.get('nearer_than_class'), lines, project))
        s, lines, project = chain(td, 'narrow', 1.0, beside=True)
        near = s.get('nearer_than_class') or [{}]
        check('3. too narrow: nothing open either, the net named with how near it stands, the project keeps the class',
              s['open'] == 0 and [q.get('net') for q in near] == ['HV1'] and 0.1 <= near[0]['nearest_mm'] < 0.8 and len(lines) == 1 and 'HV1' in lines[0]
              and project['HV'] == 0.8, (s['open'], near, lines, project))
        check('3. ...in the slot alone: a net beside its straight way there is passed at the class\'s distance', near[0].get('places') == 2, near)
        check('3. ...in one pass for that net alone, no finer size tried', 'route_nearer' in s['passes'] and not [q for q in s['passes'] if q.startswith(('route_floor', 'route_classes'))], s['passes'])


def last_passes():
    with tempfile.TemporaryDirectory() as td:
        s, _lines, _project = chain(td, 'finest', 0.33, to_the_edge=True)
        near = [q.get('net') for q in s.get('nearer_than_class') or ()]
        check('5. a slot for the finest sizes alone: nothing open, and the pass from the best board at those brings the one net nearer, not the other of its class',
              s['open'] == 0 and near == ['HV1'] and s['passes'][-1] == 'route_classes_on' and s['held'].get('route_classes_on') == {'HV1': 0.1, 'HV2': 0.8}, (s['open'], near, s['held'], s['passes']))


def whose():
    import contextlib
    import io
    from ways_on import whose_distance
    sizes = dict(track=0.127, via=0.45, drill=0.2, clearance=0.127, grid=0.1)
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'b.kicad_pcb')

        def ask(slot, *more, nets=('HV1',)):
            """the answer for a board with that slot, the walls drawn on to the board's edges, N1's second pad beyond them and MORE tracks (x, y0, y1, net, layer) on it"""
            board(path, slot)
            more += tuple((10.0, a, b, i, la) for la in ('F.Cu', 'B.Cu') for a, b, i in ((0.1, 0.7, 2), (7.3, 7.9, 3)))
            with open(path) as fh:
                text = fh.read().replace('(at 7 2)', '(at 13 2)')
            with open(path, 'w') as fh:
                fh.write(text.rstrip()[:-1] + ''.join(f'(segment (start {x} {a}) (end {x} {b}) (width 0.2) (layer "{la}") (net {i}))\n' for x, a, b, i, la in more) + ')')
            with contextlib.redirect_stdout(io.StringIO()):
                return whose_distance(path, list(nets), **sizes)
        check('4. its own distance', ask(1.0) == {'HV1': ['HV1']}, ask(1.0))
        check('4. none where the net has its way at its distance, nor where it has none with every class near', ask(2.0) == {} and ask(0.2) == {}, (ask(2.0), ask(0.2)))
        # (a track of the class's other net in the middle of the slot, on both layers: room beside it, but not at 0.8 mm)
        got = ask(2.0, *((10.0, 3.9, 4.1, 5, la) for la in ('F.Cu', 'B.Cu')), nets=('N1',))
        check('4. that of a net beside the way of an ordinary one', got == {'N1': ['HV2']}, got)
        board(path, 2.0)
        shut_in(path)
        with contextlib.redirect_stdout(io.StringIO()):
            got = whose_distance(path, ['HV1'], **sizes)
        check('4. its own, for a pad that a finer via alone joins, a retry of the same pass', got == {'HV1': ['HV1']}, got)


if __name__ == '__main__':
    measure()
    rungs()
    words()
    whose()
    runs()
    last_passes()
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    sys.exit(1 if BAD else 0)
