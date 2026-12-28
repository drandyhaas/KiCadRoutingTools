#!/usr/bin/env python3
"""The whole-route film's group ends (awx/whole_movie.py: the ends' search watched, replayed and read): the parts that
need no board, no re-run and no rendering -- fast, made-up inputs only (test_622_movie_ends_rerun.py: the re-run).

  python3 tests/test_622_whole_movie_lattice.py

This pins:

1. _SearchPlay replays a traced process's events: a party takes a way, is put off it, takes one it had before by its
   serial alone, and a replay from an earlier event;
2. _SearchPlay.segments tells each search the events hold, its parts and its buses' lanes, and one whose state another
   process found (laid) from one searched;
3. load_group reads the group's record as the step wrote it: each start's worth (starts/), the start chosen and the
   starts' seconds, the pads a field walled in and their places, each bus's plan, what was drawn and read back; and
   None for a run that is no bus step's;
4. _lat_side names the side of a part, as the film draws it, that an end on its edge is on;
5. spoken_parts / spoken_bus say a list of parts by kind and count, never reading more than two references aloud: a
   kind of one or two chips or connectors by name, the rest counted (eight capacitors, a resistor), mixed kinds joined
   as speech joins them, and a bus named for its parts by its chips and connectors with the rest summed up;
6. a caption writes a name as the board does where the narration spells it (AB12, not A B 12), names a bus of small parts
   by its first and last, and leaves a name two parts are said alike by as it is said;
7. read_search: a search's parts as they ran -- turns after the whole was made cheaper are the `late` part --, no count
   before the first, the cost the least so far whatever a try read, the round each way is taken in;
8. featured_bus picks the bus a group's film follows by rule -- the most crossings its ends fix, then the most lanes,
   then the most changes of layer; one whose plan passed before one whose did not -- and group_bus_rows reads each bus of
   a negotiated group from its own last round; loop_rounds knows a plan that passed by its audit and one that, a little
   short there, passed by its lay; standing_lay follows a group laid again to the lay the step handed on;
9. load_last tells what the step laid after its buses were merged -- a net its own router joined, a pad tied, a pair's
   start, a pair's width -- on the board it hands on, turned into the bench's frame; and says so where a board is missing;
10. OF BUSES THAT SHARE LINES, one from the source to a chip and one on from there to the next, each is known by its
   step's name (group_buses, say_bus), also where two end at one part: its phases, its summary, its run in the lay handed
   on; the copper of a net both lay is told apart, each lane's to its bus and what both stand on to both, on the merged
   board and on the field; and a record from before the step named them reads as it did;
11. standing_lays: the round's lay, or -- where a lane it left open was planned again by itself and that lay is what the
   run handed on -- the two it is made of.
"""
import json
import os
import random
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))

import whole_movie as wm  # noqa: E402

fails = []


def check(ok, what):
    print(('ok   ' if ok else 'FAIL ') + what)
    if not ok:
        fails.append(what)


def write_events(path, ev):
    with open(path, 'w') as f:
        for e in ev:
            f.write(json.dumps(e) + '\n')


ST = {'ref': 'U1', 'X': [10.0 + 0.5 * i for i in range(5)], 'Y': [20.0 + 0.5 * j for j in range(5)], 'ptx': 1.0,
      'pty': 1.0, 'pad_layer': 'F.Cu', 'layers': ['F.Cu', 'B.Cu'], 'free': {'F.Cu': []}, 'site_ok': [], 'balls': []}
with tempfile.TemporaryDirectory() as td:
    # ---- 1. the replay
    p = os.path.join(td, 'a.jsonl')
    write_events(p, [
        ['B', 0, False, {'': ['N1', 'N2']}],                                      # 0
        ['A', 0, ST],                                                             # 1
        ['C', 'rounds'],                                                          # 2
        ['P', 'N1', 0, [[0, 'N1', [0, 1, 1, 0, 0, 1], None]]],                    # 3  (its copper, first seen)
        ['P', '#U1/(2, 2)', 1, [[0, '#U1/(2, 2)', [0, 2, 2, 0, 2, 1], [2, 1]]]],  # 4  (another party's)
        ['R', 'N1'],                                                              # 5
        ['P', 'N1', 2, [[0, 'N1', [0, 1, 1, 1, 1, 1, 1, 4, 1], [1, 1]]]],         # 6
        ['R', 'N1'], ['P', 'N1', 0],                                              # 7 8  (its first way, by its serial)
        ['Z', [0, 1.0, 0, 0.0]],                                                  # 9
    ])
    pl = wm._SearchPlay(p)
    check(pl.to(4) == {'N1': 0}, 'the state before event 4: the one way taken')
    check(pl.to(6) == {'#U1/(2, 2)': 1}, 'a party put off its way')
    check(pl.to(9) == {'N1': 0, '#U1/(2, 2)': 1} and pl.body[0] == [[0, 'N1', [0, 1, 1, 0, 0, 1], None]],
          'a way taken again by its serial alone has the copper it was first told with')
    check(pl.to(7) == {'N1': 2, '#U1/(2, 2)': 1}, 'a replay from an earlier event: the state as it stood then')
    # ---- 2. the searches
    q = os.path.join(td, 'b.jsonl')
    write_events(q, [
        ['B', 1, False, {'U2': ['N1'], 'U3': ['N2']}], ['A', 0, ST], ['A', 1, dict(ST, ref='U2')],     # 0 1 2
        ['P', 'N1', 0, []], ['Z', [0, 9.5, 2, 1.0]],                                                    # 3 4
        ['B', 4, True, {'U2': ['N1'], 'U3': ['N2']}], ['A', 0, ST], ['Z', [0, 8.0, 3, 1.0]],            # 5 6 7
    ])
    pl = wm._SearchPlay(q)
    sg = pl.segments()
    check([(x['start'], x['i0'], x['i1'], x['laid']) for x in sg] == [(1, 0, 4, False), (4, 5, 7, True)],
          'each search from its start to its end; one put from another process\'s state is told apart')
    check([st['ref'] for st in sg[0]['static'].values()] == ['U1', 'U2'] and sg[0]['buses'] == {'U2': ['N1'], 'U3': ['N2']},
          'its parts, and each bus\'s lanes')
    check(pl.to(7) == {}, 'a search begins with nobody standing')
    # ---- 3. the record
    g = os.path.join(td, 'G.bus', 'group')
    os.makedirs(os.path.join(g, 'starts'))
    json.dump({'status': 'the lattice\'s ends', 'buses': {}}, open(os.path.join(g, 'group.json'), 'w'))
    json.dump({'0': [0, 9.5, 2, 1.0], '4': [0, 8.0, 3, 1.0]}, open(os.path.join(g, 'starts', '0.json'), 'w'))
    json.dump({'1': [1, 12.0, 4, 1.0]}, open(os.path.join(g, 'starts', '1.json'), 'w'))
    open(os.path.join(td, 'G.bus', 'group.log'), 'w').write('\n'.join([
        'group ends: 1 buses -- U2',
        '  START 0 (by name): (what must not be, what it will cost in vias, pairs out of order on one layer) (0, 9.5, 2)',
        '  START 1 (by place across the trunk at the source): (what must not be, what it will cost in vias, pairs out of order on one layer) (1, 12.0, 4)',
        '  START 4 (by rivers): (what must not be, what it will cost in vias, pairs out of order on one layer) (0, 8.0, 3)',
        '  the best of 3 starts, searched 2 at once: 4 (by rivers)  [12.5 s]',
        '  START 4 (by rivers): (what must not be, what it will cost in vias, pairs out of order on one layer) (0, 8.0, 3)  -- its state as its own '
        'process found it, put on the arrays here',
        'PAIR OF ARRAYS U1 -> U2: 6 legs; the best of 1 start(s) 4 (by rivers), (0, 8.0, 3); not out 0; ENDS FOUND IN 0.3 s',
        '  U1: 10 supply balls -- 8 vias (0 finer, in a pad), 12 stubs and straps, 1 left unserved',
        '  U2: 6 of 6 nets with both ends; teeth by layer {\'F.Cu\': 4, \'B.Cu\': 2}, berths {\'F.Cu\': 6}, ends on two layers 2',
        '  EVERY OTHER BALL READ BACK OFF THE DRAWN COPPER: 15 of 16 joined to a via; not joined 1',
        '  drawn: 40 tracks, 9 vias -> shared_field.kicad_pcb',
        '  the field walls in 1 pad(s) later routes must reach -- C1.2 (/P1V): the site(s) (11.50, 21.00) left to no '
        'other net\'s via  [0.2 s]',
        '  ...the field laid again with 1 more site(s) left to those pads\' own nets (round 2)',
        '  START 4 (by rivers): (what must not be, what it will cost in vias, pairs out of order on one layer) (0, 7.5, 2)',
        'PAIR OF ARRAYS U1 -> U2: 6 legs; the best of 1 start(s) 4 (by rivers), (0, 7.5, 2); not out 0; ENDS FOUND IN 1.0 s',
        '  U1: 10 supply balls -- 9 vias (0 finer, in a pad), 11 stubs and straps, 0 left unserved',
        '  U2: 6 of 6 nets with both ends; teeth by layer {\'F.Cu\': 5, \'B.Cu\': 1}, berths {\'F.Cu\': 6}, ends on two layers 1',
        '  EVERY OTHER BALL READ BACK OFF THE DRAWN COPPER: 16 of 16 joined to a via; not joined 0',
        '  drawn: 41 tracks, 10 vias -> shared_field.kicad_pcb',
        '  the field walls in 0 pad(s) later routes must reach  [0.2 s]',
        'group ends: 9 s in all -> group.json (the lattice)']) + '\n')
    check(wm.load_group(td, {'src': 'U1', 'settings': {}}, None) is None, 'a run of no bus step: no group')
    G = wm.load_group(td, {'src': 'U1', 'settings': {'GROUP_ENDS': g}}, None)
    check(G is not None and G.starts == {0: [0, 9.5, 2, 1.0], 4: [0, 8.0, 3, 1.0], 1: [1, 12.0, 4, 1.0]},
          'each start\'s worth, from starts/')
    check((G.n_starts, G.at_once, G.chosen, G.starts_secs) == (3, 2, 4, 12.5), 'the starts, how many at once, the one '
          'chosen, their seconds')
    check(G.start_names == {0: 'by name', 1: 'by place across the trunk at the source', 4: 'by rivers'}, 'each start\'s name')
    check(G.walled == [{'ref': 'C1', 'pad': '2', 'net': '/P1V', 'what': 'the site(s) (11.50, 21.00) left to no other '
                        'net\'s via', 'sites': [(11.5, 21.0)]}], 'the pad the field walled in, its net and its site')
    check(G.bus_lines['U2']['two'] == 1 and G.bus_lines['U2']['with'] == 6, 'each bus\'s plan: the last laying\'s')
    check(G.drawn == (41, 10) and G.read_back == (16, 16), 'what was drawn and read back: the last laying\'s')
    # ---- 4. the side an end is on
    lat = type('L', (), {})()
    lat.pt = lambda st, i, j: (st['X'][i], st['Y'][j])
    check([wm._lat_side(lat, ST, lat.pt(ST, *n)) for n in ((4, 2), (0, 2), (2, 0), (2, 4))] == ['right', 'left', 'top', 'bottom'],
          'an end on the edge: the side it is on as drawn')
    lat.pt = lambda st, i, j: (-st['Y'][j], st['X'][i])            # (a quarter turn)
    check(wm._lat_side(lat, ST, lat.pt(ST, 4, 2)) == 'bottom', '...in a frame turned a quarter turn, the side it is drawn on')

# ---- 5. a list of parts said aloud
sp = wm.spoken_parts
check(sp(['C11', 'C12', 'C13', 'C14', 'C15', 'C16', 'C17', 'C18']) == '8 capacitors', 'one kind, many: its count and kind')
check(sp(['U3', 'U4']) == 'U 3 and U 4', 'a kind of two: both named')
check(sp(['R7']) == 'R 7', 'one part: named')
check(sp(['C1', 'C2', 'C3', 'C4', 'C5', 'C6', 'R1', 'R2']) == '6 capacitors and 2 resistors',
      'mixed kinds, many: each kind counted, joined as speech joins them')
check(sp(['U3', 'J1', 'C5']) == 'U 3, J 1 and a capacitor', 'a chip and a connector named first, a single other counted')
check(sp(['RN1', 'RP2', 'RN3', 'R4']) == '3 resistor packs and a resistor', 'RN and RP are one kind, apart from R')
check(sp(['R1', 'C3']) == 'R 1 and C 3', 'two parts of two kinds: both named')
check(sp(['Z1', 'Z2', 'Z3', 'U1']) == 'U 1 and 3 parts', 'an unknown prefix: parts')
check(sp(['L1', 'L2', 'L3', 'Q1', 'Q2', 'Q3', 'TP1', 'TP2', 'TP3', 'Y1', 'Y2', 'X3', 'FB1', 'FB2', 'FB3', 'D1', 'D2',
          'D3']) == '3 inductors, 3 transistors, 3 test points, 3 crystals, 3 ferrite beads and 3 diodes',
      'every kind named by the prefix table, Y and X one kind')
check(sp(['C1', 'C1', 'C2', 'C3']) == '3 capacitors', 'a part listed twice is counted once')
check(sp(['U1', 'U2', 'U3', 'J1']) == 'J 1 and 3 chips', 'three chips: counted, the lone connector named')
ref_ = re.compile(r'[A-Z] \d+')
rnd = random.Random(7)
most_ = 0
for _ in range(400):
    refs = [rnd.choice(['C', 'R', 'U', 'J', 'D', 'RN', 'Q', 'TP', 'ZZ']) + str(rnd.randint(1, 40))
            for _ in range(rnd.randint(1, 12))]
    most_ = max(most_, len(ref_.findall(sp(refs))), len(ref_.findall(wm.spoken_bus('+'.join(refs)))))
check(most_ <= 2, f'over 400 made-up lists, never more than two references read aloud (most {most_})')
check(wm.spoken_bus('J2+C1+C2+C3+C4+C5') == 'J 2 with 5 capacitors', 'a bus named for its parts: its connector, with '
      'the rest summed up')
check(wm.spoken_bus('D1+D2+D3+D4') == '4 diodes', '...one of many diodes: counted')
check(wm.spoken_bus('U5_U6') == 'U 5 and U 6', '...two chips, joined by _: both named')
check(wm.spoken_bus('U9') == 'U 9', 'a bus named for one part: the part')
# ---- 6. a caption's names
line = f'{wm.spoken("AB12")} to {wm.spoken_bus("C5+C6+C7+C8")}, {wm.spoken("DQ_7")} and {wm.spoken("DQ_70")}'
check(line == 'A B 12 to 4 capacitors, D Q 7 and D Q 70' and wm.written(line) == 'AB12 to C5-C8, DQ_7 and DQ_70',
      'a line as said and as written')
check([wm.bus_name(b) for b in ('U4', 'U4+U3', 'J1+C12+C9+C10+C11')] == ['U4', 'U3, U4', 'J1, C9-C12'], 'a bus by its first and last')
said = [wm.spoken(n) for n in ('A_1', 'A1')]
check(said == ['A 1', 'A 1'] and wm.written('A 1 here') == 'A 1 here', 'two names said alike are left as said')
# ---- 7. a search's parts as they ran
ev = [['B', 0, False, {}], ['C', 'rounds'], ['P', 'a', 0], ['P', 'b', 1], ['N', 2, 0, 0], ['P', 'a', 2], ['N', 0, 6, 1], ['c', 'rounds'],
      ['C', 'turns'], ['P', 'a', 2], ['D', 'a', ['b']], ['D', 'b', []], ['N', 0, 8, 0], ['c', 'turns'],
      ['C', 'again'], ['P', 'b', 3], ['N', 0, 7, 0], ['c', 'again'],
      ['C', 'better'], ['V', 50.0], ['P', 'a', 4], ['V', 60.0], ['P', 'b', 5], ['V', 40.0], ['P', 'a', 6], ['V', 45.0], ['N', 0, 4, 0], ['c', 'better'],
      ['C', 'turns'], ['D', 'c', ['a']], ['N', 0, 5, 0], ['c', 'turns'], ['C', 'better'], ['V', 70.0], ['P', 'c', 7], ['V', 71.0], ['N', 0, 5, 0], ['c', 'better'],
      ['L', '  ONE SEARCH: let out flat into a pocket between the lanes: X1.A1, X1.A2 -- by a via now'], ['Z', [0, 5.0, 0, 9.0]]]
got = wm.read_search(ev, 0, len(ev) - 1)
at = lambda *k: [ev.index(e) + 1 for e in k]                                                         # noqa: E731
m = got['marks']
check(list(m) == ['rounds', 'turns', 'cheaper', 'late'] and m['turns'] == at(['D', 'a', ['b']], ['D', 'b', []])
      and m['late'] == at(['D', 'c', ['a']], ['P', 'c', 7]), 'the parts in the order they ran, the second turns the late part')
check([q for k in m for q in m[k]] == sorted(q for k in m for q in m[k]), '...and nothing played before what came before it')
h = got['how']
check(h[m['rounds'][0]]['stand'] is None and h[m['rounds'][2]]['stand'] == [2, 0, 0] and [h[q]['round'] for q in m['rounds']] == [1, 1, 2],
      'no count before the first; the round each way is taken in')
check(got['costs'] == [50.0, 50.0, 40.0, 40.0] and got['cost'] == 70.0, 'the cost: the least so far, whatever a try read')
check(got['ends_v'] == [8, 4] and got['pocket'] == 2 and got['n_place'] == 3 and got['n_off'] == 2, 'the vias before and after, the balls let out late')
# ---- 8. the featured bus, by rule
fb = wm.featured_bus
rows = [{'bus': 'A', 'crossings': 0, 'lanes': 40, 'worth': 30}, {'bus': 'B', 'crossings': 12, 'lanes': 10, 'worth': 2},
        {'bus': 'C', 'crossings': 9, 'lanes': 50, 'worth': 40}]
check(fb(rows)['bus'] == 'B', 'the most crossings wins, whatever its lanes and vias')
rows[2]['crossings'] = 12
check(fb(rows)['bus'] == 'C', 'equal crossings: the most lanes')
rows[1]['lanes'] = 50
check(fb(rows)['bus'] == 'C', 'equal crossings and lanes: the most changes of layer')
rows[1]['worth'] = 40
check(fb(rows)['bus'] == 'B', 'equal in all three: the first in the order given')
check(fb([{'bus': 'A', 'crossings': 0, 'lanes': 3, 'worth': 1}, {'bus': 'B', 'crossings': 0, 'lanes': 5, 'worth': 0}])
      ['bus'] == 'B', 'no bus with a crossing: still a bus, by lanes (the report says none crosses)')
check(fb([]) is None, 'no buses: none')
check(fb([{'bus': 'A', 'crossings': 9, 'lanes': 9, 'worth': 1, 'passed': False}, {'bus': 'B', 'crossings': 0, 'lanes': 5, 'worth': 0,
          'passed': True}])['bus'] == 'B', 'a bus no plan of which passed is not followed where another\'s did')
with tempfile.TemporaryDirectory() as td:
    neg = os.path.join(td, 'G.bus', 'neg')

    def bus_run(name, rounds):
        run_ = os.path.join(neg, name, 'bus.bus', 'run')
        for r_, (nx, nl, nw) in rounds.items():
            os.makedirs(os.path.join(run_, f'r{r_}'))
            json.dump({'cross': {f'n{k}|m{k}': {'u': 1.0} for k in range(nx)}, 'launch': [[k] for k in range(nl)],
                       'changes': {f'n{k}': [1.0] * (1 if k < nw else 0) for k in range(nl)}},
                      open(os.path.join(run_, f'r{r_}', 'solve.json'), 'w'))
        return run_
    me = bus_run('U1', {1: (3, 8, 2)})
    bus_run('J2_C1_C2', {1: (1, 4, 0), 2: (7, 6, 5)})
    bus_run('D1_D2', {1: (0, 2, 0)})
    os.makedirs(os.path.join(neg, 'X1', 'bus.bus', 'run'))           # (a bus with no round yet: not a row)
    work = os.path.dirname(me)
    open(os.path.join(work, 'frame.kicad_pcb'), 'w').write('(kicad_pcb)')
    json.dump({'out': os.path.join(neg, 'U1', 'bus.kicad_pcb'), 'settings': {'JOINT_DIR': os.path.join(td, 'lanes')}},
              open(os.path.join(work, 'run.json'), 'w'))
    rows = wm.group_bus_rows(me)
    check([(r_['bus'], r_['crossings'], r_['lanes'], r_['worth']) for r_ in rows]
          == [('D1_D2', 0, 2, 0), ('J2_C1_C2', 7, 6, 5), ('U1', 3, 8, 2)],
          'each bus of the group from its own LAST round: its crossings, lanes and changes of layer')
    r1 = os.path.join(me, 'r1')
    says = {'loop.log': '=== round 1: geometry of solve.json\n  smooth: audit: pitch 1\n=== round 2: geometry of s2.json\n'}
    for tail, want in (('=== round 2: NOT CONVERGING -- score 9\n', (None, False)), ('=== the plan passes: /x/plan.json\n', (2, False)),
                       ('=== round 2: the snapped plan laid with no net open and no violation -- the plan passes: /x/plan.json\n', (2, True))):
        open(os.path.join(r1, 'loop.log'), 'w').write(says['loop.log'] + tail)
        got = wm.loop_rounds(r1)
        check((got[1], wm.passed_by_lay(*got)) == want, f'the round that passed, and how: {tail.split(":")[0].strip()}: {want}')
        check([r_['passed'] for r_ in wm.group_bus_rows(me) if r_['bus'] == 'U1'] == [want[0] is not None], '...and the bus so marked')
    check(fb(rows)['bus'] == 'J2_C1_C2' and os.path.basename(os.path.dirname(fb(rows)['run'])) == 'bus.bus',
          '...the rule\'s bus, with its run to film')
    json.dump({'out': os.path.join(neg, 'U1', 'bus.kicad_pcb'), 'settings': {}}, open(os.path.join(work, 'run.json'), 'w'))
    check(wm.group_bus_rows(me) == [], 'a bus not negotiated in a group: no rows, its own film')
with tempfile.TemporaryDirectory() as td:
    run = lambda lay_, bus: os.path.join(td, 'o.bus', lay_ + '.bus', 'solo', bus, 'bus.bus', 'run')      # noqa: E731
    for lay_, bus in (('U1-U2', 'U2'), ('U1-U2.again', 'U2'), ('U3-U2', 'U2')):
        os.makedirs(run(lay_, bus))
    first, again, other = run('U1-U2', 'U2'), run('U1-U2.again', 'U2'), run('U3-U2', 'U2')
    check(wm.standing_lay(first) == first, 'a step with no summary: the run as given')
    says = lambda *runs: json.dump({'buses': [{'dest': 'U2', 'summary': os.path.join(os.path.dirname(r_), 'U2.summary.json')} for r_ in runs]},   # noqa: E731
                                   open(os.path.join(td, 'o.bus', 'summary.json'), 'w'))
    says(first, other)
    check([wm.standing_lay(r_) for r_ in (first, again, other)] == [first, first, other], 'a second lay not kept: the first, and another group\'s its own')
    says(again, other)
    check([wm.standing_lay(r_) for r_ in (first, again, other)] == [again, again, other], 'a second lay handed on: that one, whichever is named')

# ---- 9. what the step lays last
HEAD = '(kicad_pcb (version 20221018) (generator test) (general (thickness 1.6))\n (layers (0 "F.Cu" signal) (31 "B.Cu" signal))\n'
NETS = ['', '/L1', '/L2', '/P', '/D_P', '/D_N', '/E_P', '/E_N']
with tempfile.TemporaryDirectory() as td:
    def pcb_file(name, tracks):
        p = os.path.join(td, name)
        os.makedirs(os.path.dirname(p), exist_ok=True)
        with open(p, 'w', encoding='utf-8') as f:
            f.write(HEAD + ''.join(f' (net {i} "{n}")\n' for i, n in enumerate(NETS)) + ''.join(
                f' (segment (start {x0} {y}) (end {x1} {y}) (width {w}) (layer "F.Cu") (net {n}))\n' for x0, x1, y, w, n in tracks) + ')\n')
        return p
    laid = [(0, 9, 1, 0.1, 1), (0, 9, 5, 0.1, 6), (0, 9, 5.3, 0.1, 7)]
    G = wm.Story()
    G.out, G.work, G.tb = os.path.join(td, 'o.bus'), os.path.join(td, 'o.bus', 'U1-U2.bus'), lambda q: (-q[1], q[0])
    G.summary = {'router': [{'buses': [{'nets': ['L2']}], 'open': []}], 'pair_teeth': [{'legs': ['/D_P', '/D_N']}], 'buses': []}
    S = type('S', (), {'G': G, 'src': 'U1', 'nets': ['L1', 'L2']})()
    pcb_file('o.kicad_pcb', laid[:1] + [(0, 9, 5, 0.2, 6), (0, 9, 5.3, 0.2, 7), (0, 9, 2, 0.1, 2), (0, 2, 3, 0.1, 3),
                                        (0, 1, 7, 0.1, 4), (0, 1, 7.3, 0.1, 5)])
    check(wm.load_last(S) is None, 'no merged board: no scene of the last stage')
    pcb_file('o.bus/U1-U2.kicad_pcb', laid)
    json.dump({'supply_ties': {'tied': ['R1.2']}}, open(os.path.join(G.out, 'U1-U2.ties.summary.json'), 'w'))
    L = wm.load_last(S)
    check([(n, w.split(',')[0]) for n, w in L.rows] == [(1, 'net its lanes left open'), (1, 'pad beside its parts tied to its net'),
                                                        (1, 'pair no bus routes'), (1, 'pair drawn as wide as its net class asks')],
          f'what was laid last, each by whose it is: {L.rows}')
    check(L.tracks == 7 and len(L.new_segs) == 6 and (-1.0, 0.0, -1.0, 9.0) in {q[:4] for q in L.segs}, 'the board handed on, in the bench\'s frame')

# ---- 10. buses that share lines
says = {'GROUP_BUSES': json.dumps([['U1', 'U2'], ['U1', 'U3'], ['U2', 'U3']]), 'JOINT_PEERS': 'U2,U3,U2-U3', 'JOINT_ORDER': 'U2,U2-U3,U3'}
step = {'src': 'U2', 'dest': 'U3', 'settings': says}
its = wm.group_buses(step)
check(its == {'U2': ('U1', 'U2'), 'U3': ('U1', 'U3'), 'U2-U3': ('U2', 'U3')} and [wm.goes_on(its, b) for b in its] == [False, False, True],
      f'each bus of a group by its step\'s name, one from chip to chip by both its parts: {its}')
many = '+'.join(f'C{k}' for k in range(100, 140))
old = {'src': 'U1', 'dest': 'U3', 'settings': {'JOINT_PEERS': f'U3,{many}'}}
check(wm.group_buses(old) == {'U3': ('U1', 'U3'), many: ('U1', many)} and wm.group_buses({'src': 'U1', 'dest': 'U3', 'settings': {}}) == {'U3': ('U1', 'U3')},
      'a record from before the step named them: each off its source, by its destination as its folder has it')
check(wm.say_bus(its, 'U2-U3') == 'U 2 to U 3' and wm.written(f'{wm.say_bus(its, "U2-U3")}, then {wm.say_bus(its, "U3")}') == 'U2-U3, then U3',
      '...said by both its parts, written as the step\'s log has it')
with tempfile.TemporaryDirectory() as td:
    lay, jd = os.path.join(td, 'o.bus', 'U1-U2_U3_U2-U3.bus'), os.path.join(td, 'jd')
    for d in [os.path.join(lay, 'group'), jd] + [os.path.join(lay, 'neg', b, 'bus.bus') for b in its]:
        os.makedirs(d)

    def lines_pcb(name, tracks):
        with open(os.path.join(lay, name), 'w', encoding='utf-8') as f:
            f.write(HEAD + ' (net 0 "")\n (net 1 "/A")\n (net 2 "/D")\n' + ''.join(
                f' (segment (start {x0} {y}) (end {x1} {y}) (width 0.1) (layer "F.Cu") (net {n}) (uuid "{u}"))\n' for u, x0, x1, y, n in tracks) + ')\n')
    # (the line A: its end at the source and its way in at the chip in the middle the first lane's; the stub at the ball both lanes'; the way on the second's)
    field = [('tooth', 0, 1, 0, 1), ('in', 8, 9, 0, 1), ('ball', 9, 9.4, 0, 1), ('on', 9.4, 10, 0, 1), ('d', 0, 1, 3, 2)]
    lines_pcb('group/prepared.kicad_pcb', [])
    lines_pcb('group/shared_field.kicad_pcb', field)
    laid = {'U2': [('way', 1, 8, 0, 1)], 'U2-U3': [('hop', 10, 19, 0, 1)], 'U3': [('wd', 1, 19, 3, 2)]}
    for b, more in laid.items():
        lines_pcb(f'neg/{b}/bus.kicad_pcb', field + more)
        json.dump({'routed': ['D'] if b == 'U3' else ['A']}, open(os.path.join(lay, 'neg', b, 'bus.bus', '-'.join(its[b]) + '.summary.json'), 'w'))
    lines_pcb('../U1-U2_U3_U2-U3.kicad_pcb', field + [q for more in laid.values() for q in more])
    json.dump({'out': lay[:-len('.bus')] + '.kicad_pcb', 'conflicts': 0}, open(lay[:-len('.bus')] + '.summary.json', 'w'))
    json.dump({'buses': {b: {'plan': {'nets': ['D'] if b == 'U3' else ['A']}} for b in its},
               'whose': {'A': {'tooth': ['U2'], 'in': ['U2'], 'ball': ['U2', 'U2-U3'], 'on': ['U2-U3']}}}, open(os.path.join(lay, 'group', 'group.json'), 'w'))
    ev = [dict(stage='step', kind='plan', group=None, bus=None, t=1, buses=[dict(src=s, dest=d, nets=1) for s, d in [*its.values(), ('U9', 'U2')]]),
          dict(stage='route', kind='start', group='U1', bus=None, t=2, negotiated=True), dict(stage='group', kind='end', group='U9', bus=None, t=9)] + [
          dict(stage='bus', kind='start', group='U1', bus=':'.join(b), t=3 + k, nets=k, bus_nets=1) for k, b in enumerate(its.values())]
    open(os.path.join(td, 'o.bus', 'events.jsonl'), 'w').write(''.join(json.dumps(e) + '\n' for e in ev))
    step['settings'] = dict(says, GROUP_ENDS=os.path.join(lay, 'group'), JOINT_DIR=jd)
    G = wm.load_group(td, step, None)
    check(G.src == 'U1' and G.group_end is None and (sorted(G.on), G.more) == (['A'], 1) and [(b['src'], b['dest']) for b in G.plan] == list(its.values()),
          'the group is its source\'s, not the followed bus\'s, and no other group\'s bus is in it; the nets two of its buses lay')
    N = wm.load_negotiation(type('S', (), {'G': G, 'name': 'U2-U3'})(), step)
    check(N.me == 'U2-U3' and {b: (N.ph[b]['start']['nets'], sorted(N.nets[b])) for b in N.buses} == {'U2': (0, ['A']), 'U3': (1, ['D']), 'U2-U3': (2, ['A'])},
          'each bus\'s events and summary its own, of the two that end at one part too')
    ends_of = lambda c: sorted((s[0], s[2]) for s in c[0])                                    # noqa: E731
    check({b: ends_of(N.copper[b]) for b in N.buses} == {'U2': [(0, 1), (1, 8), (8, 9), (9, 9.4)], 'U3': [(0, 1), (1, 19)], 'U2-U3': [(9, 9.4), (9.4, 10), (10, 19)]},
          f'the merged board: each lane of a line its own bus\'s, what both stand on both\'s: { {b: ends_of(N.copper[b]) for b in N.buses} }')
    check([ends_of(wm.field_copper(G, N.nets[b], N.theirs[b])) for b in ('U2', 'U2-U3')] == [[(0, 1), (8, 9), (9, 9.4)], [(9, 9.4), (9.4, 10)]]
          and len(wm.field_copper(G)[0]) == len(field), '...and the field')
    # (the summary's rows of two buses that end at one part: each its own run)
    run = lambda l_, b: os.path.join(td, 'o.bus', l_, 'neg', b, 'bus.bus', 'run')              # noqa: E731
    for l_ in ('U1-U2_U3_U2-U3.bus', 'U1-U2_U3_U2-U3.again.bus'):
        for b in its:
            os.makedirs(run(l_, b), exist_ok=True)
    json.dump({'buses': [{'src': s, 'dest': d, 'summary': os.path.join(os.path.dirname(run('U1-U2_U3_U2-U3.again.bus', b)), 's.json')} for b, (s, d) in its.items()]},
              open(os.path.join(td, 'o.bus', 'summary.json'), 'w'))
    check([wm.standing_lay(run('U1-U2_U3_U2-U3.bus', b)) for b in its] == [run('U1-U2_U3_U2-U3.again.bus', b) for b in its], 'laid again: each bus\'s own run of that lay')

# ---- 11. the lay that stands
with tempfile.TemporaryDirectory() as td:
    r1 = os.path.join(td, 'r1')
    os.makedirs(os.path.join(r1, 'mini'))
    put = lambda name, t: open(os.path.join(td, name), 'w').write(t)                           # noqa: E731
    put('r1/seq_pass.kicad_pcb', 'most lanes')
    check(wm.standing_lays(r1) == [], 'a lay that was only tried: no round routed')
    put('r1/mini/seqmini.kicad_pcb', 'every lane')
    put('best.kicad_pcb', 'every lane')
    check(wm.standing_lays(r1) == [(r1, '_pass'), (os.path.join(r1, 'mini'), 'mini')], 'a lane planned again on the copper of the rest: that lay, and the one it stands on')
    put('r1/seq.kicad_pcb', 'laid again whole')
    put('best.kicad_pcb', 'laid again whole')
    check(wm.standing_lays(r1) == [(r1, '')], '...tried and not kept: the round\'s own')

print(f'\n{"FAIL" if fails else "PASS"}: {len(fails)} failure(s)')
sys.exit(1 if fails else 0)
