#!/usr/bin/env python3
"""The whole-route film's lattice ends (awx/whole_movie.py, a group whose ends were found on the ball lattice): the
parts that need no board, no re-run and no rendering -- fast, made-up inputs only.

  python3 tests/test_622_whole_movie_lattice.py

This pins:

1. _LatPlay replays a traced process's events: a route put with its body and put again by its serial alone, a rip,
   a restore's difference (routes back, routes gone), and a replay from an earlier event, which keeps every body;
2. _LatPlay.segments finds a bus between two arrays (solve_pair's call to its return) and a group's starts (each
   start up to its START line), a start put on the arrays from its own process's state marked laid, not searched;
3. load_lattice reads the group's record as the step wrote it: a lattice group is told from group.json's status, each
   start's worth and its process (starts/), the start chosen and the starts' seconds, each laying of the field and
   its worth, the pads the field walled in and their sites, the supply balls, each bus's plan, what was drawn and read
   back;
4. _lat_side names the side of an array, as the film draws it, that an end on its edge is on;
5. spoken_parts / spoken_bus say a list of parts by kind and count, never reading more than two references aloud: a
   kind of one or two chips or connectors by name, the rest counted (eight capacitors, a resistor), mixed kinds joined
   as speech joins them, and a bus named for its parts by its chips and connectors with the rest summed up;
6. featured_bus picks the bus a group's film follows by rule -- the most crossings its ends fix, then the most lanes,
   then the most changes of layer -- and group_bus_rows reads each bus of a negotiated group from its own last round.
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


ST = {'ref': 'U1', 'ni': 5, 'nj': 5, 'x0': 10.0, 'y0': 20.0, 'hx': 0.5, 'hy': 0.5, 'ptx': 1.0, 'pty': 1.0,
      'pad_layer': 'F.Cu', 'layers': ['F.Cu', 'B.Cu'], 'free': {'F.Cu': []}, 'site_ok': [], 'balls': []}
with tempfile.TemporaryDirectory() as td:
    # ---- 1. the replay
    p = os.path.join(td, 'a.jsonl')
    write_events(p, [
        ['C', 'pair', 0, False],                                        # 0
        ['A', 7, ST],                                                   # 1
        ['P', 7, 'N1', 1, [[0, 1, 1, 0, 0, 1], None, 1.0]],             # 2  (a body, first seen)
        ['P', 7, '#9.A1', 2, [[0, 2, 2, 0, 2, 0], None, 0.5]],          # 3  (another net's way)
        ['D', 'N1', 0],                                                 # 4
        ['R', 7, 'N1'],                                                 # 5
        ['P', 7, 'N1', 3, [[0, 1, 1, 1, 1, 1, 1, 4, 1], [1, 1], 2.0]],  # 6
        ['S', 7, [['N1', 1]], ['#9.A1']],                               # 7  (restored: N1 back on route 1, #9.A1 gone)
        ['P', 7, '#9.A1', 2],                                           # 8  (put again by its serial alone)
        ['C', 'pair_end', [0, 1.0, 0, 0.0]],                            # 9
    ])
    pl = wm._LatPlay(p)
    pl.to(3)
    check(pl.m[7] == {'N1': 1}, 'the state before event 3: the one route put')
    pl.to(6)
    check(pl.m[7] == {'#9.A1': 2}, 'a rip takes the lane off')
    pl.to(8)
    check(pl.m[7] == {'N1': 1}, 'a restore puts routes back and takes the ones it does not hold off')
    pl.to(9)
    check(pl.m[7] == {'N1': 1, '#9.A1': 2} and pl.body[2][0] == [0, 2, 2, 0, 2, 0],
          'a route put again by its serial alone stands on the body it was first put with')
    pl.to(4)
    check(pl.m[7] == {'N1': 1, '#9.A1': 2} and 3 in pl.body,
          'a replay from an earlier event: the state as it stood then, every body kept')
    # ---- 2. segments: a bus between two arrays, and a group's starts
    sg = pl.segments()
    check(len(sg) == 1 and sg[0]['start'] == 0 and (sg[0]['i0'], sg[0]['i1']) == (0, 9) and sg[0]['aids'] == [7]
          and not sg[0]['laid'], 'a bus between two arrays: solve_pair\'s call to its return, its arrays')
    q = os.path.join(td, 'b.jsonl')
    write_events(q, [
        ['C', 'solve', [0, 4], False, True],                            # 0
        ['A', 1, dict(ST, ref='U1')], ['A', 2, dict(ST, ref='U2')],     # 1 2
        ['D', 'N1', 0],                                                 # 3
        ['L', '  START 0 (by name): (what must not be, vias + 2 x dips, crossings) (0, 9.5, 2)'],    # 4
        ['D', 'N1', 0],                                                 # 5
        ['L', '  START 4 (by rivers): (what must not be, vias + 2 x dips, crossings) (0, 8.0, 3)'],  # 6
        ['C', 'solve_end'],                                             # 7
        ['C', 'solve', [3], True, False],                               # 8
        ['L', '  START 3 (by place across the trunk at the destination): (what must not be, vias + 2 x dips, '
              'crossings) (0, 7.0, 1)  -- its state as its own process found it, put on the arrays here'],    # 9
        ['C', 'solve_end'],                                             # 10
    ])
    sg = wm._LatPlay(q).segments()
    check([(s['start'], s['i0'], s['i1'], s['laid']) for s in sg] == [(0, 0, 4, False), (4, 4, 6, False), (3, 8, 9, True)],
          'a group\'s starts: each up to its START line, the one put from its own process\'s state laid, not searched')
    check(sg[1]['aids'] == [1, 2], 'a group\'s second start in one process: the arrays its process prepared once')
    # ---- 3. the record
    g = os.path.join(td, 'G.bus', 'group')
    os.makedirs(os.path.join(g, 'starts'))
    json.dump({'status': 'the lattice\'s ends', 'buses': {}}, open(os.path.join(g, 'group.json'), 'w'))
    json.dump({'0': [0, 9.5, 2, 1.0], '4': [0, 8.0, 3, 1.0]}, open(os.path.join(g, 'starts', '0.json'), 'w'))
    json.dump({'1': [1, 12.0, 4, 1.0]}, open(os.path.join(g, 'starts', '1.json'), 'w'))
    open(os.path.join(td, 'G.bus', 'group.log'), 'w').write('\n'.join([
        'group ends: 1 buses -- U2',
        '  START 0 (by name): (what must not be, vias + 2 x dips, crossings) (0, 9.5, 2)',
        '  START 1 (by place across the trunk at the source): (what must not be, vias + 2 x dips, crossings) (1, 12.0, 4)',
        '  START 4 (by rivers): (what must not be, vias + 2 x dips, crossings) (0, 8.0, 3)',
        '  the best of 3 starts, searched 2 at once: 4 (by rivers)  [12.5 s]',
        '  START 4 (by rivers): (what must not be, vias + 2 x dips, crossings) (0, 8.0, 3)  -- its state as its own '
        'process found it, put on the arrays here',
        'PAIR OF ARRAYS U1 -> U2: 6 legs; the best of 1 start(s) 4 (by rivers), (0, 8.0, 3); not out 0; ENDS FOUND IN 0.3 s',
        '  U1: 10 supply balls -- 8 vias (0 finer, in a pad), 12 stubs and straps, 1 left unserved',
        '  U2: 6 of 6 nets with both ends; teeth by layer {\'F.Cu\': 4, \'B.Cu\': 2}, berths {\'F.Cu\': 6}, ends on two layers 2',
        '  EVERY OTHER BALL READ BACK OFF THE DRAWN COPPER: 15 of 16 joined to a via; not joined 1',
        '  drawn: 40 tracks, 9 vias -> shared_field.kicad_pcb',
        '  the field walls in 1 pad(s) later routes must reach -- C1.2 (/P1V): the site(s) (11.50, 21.00) left to no '
        'other net\'s via  [0.2 s]',
        '  ...the field laid again with 1 more site(s) left to those pads\' own nets (round 2)',
        '  START 4 (by rivers): (what must not be, vias + 2 x dips, crossings) (0, 7.5, 2)',
        'PAIR OF ARRAYS U1 -> U2: 6 legs; the best of 1 start(s) 4 (by rivers), (0, 7.5, 2); not out 0; ENDS FOUND IN 1.0 s',
        '  U1: 10 supply balls -- 9 vias (0 finer, in a pad), 11 stubs and straps, 0 left unserved',
        '  U2: 6 of 6 nets with both ends; teeth by layer {\'F.Cu\': 5, \'B.Cu\': 1}, berths {\'F.Cu\': 6}, ends on two layers 1',
        '  EVERY OTHER BALL READ BACK OFF THE DRAWN COPPER: 16 of 16 joined to a via; not joined 0',
        '  drawn: 41 tracks, 10 vias -> shared_field.kicad_pcb',
        '  the field walls in 0 pad(s) later routes must reach  [0.2 s]',
        'group ends: 9 s in all -> group.json (the lattice)']) + '\n')
    G = wm.load_group(td, {'src': 'U1', 'settings': {'GROUP_ENDS': g}}, None)
    check(G is not None and G.lattice, 'a group whose group.json says "the lattice\'s ends" (no checks.jsonl) is the lattice\'s')
    check(G.starts == {0: [0, 9.5, 2, 1.0], 4: [0, 8.0, 3, 1.0], 1: [1, 12.0, 4, 1.0]} and G.start_proc == {0: 0, 4: 0, 1: 1},
          'each start\'s worth and the process that searched it, from starts/')
    check((G.n_starts, G.at_once, G.chosen, G.starts_secs) == (3, 2, 4, 12.5), 'the starts, how many at once, the one '
          'chosen, their seconds')
    check(G.start_names == {0: 'by name', 1: 'by place across the trunk at the source', 4: 'by rivers'}, 'each start\'s name')
    check(len(G.lays) == 2 and [L_['worth'] for L_ in G.lays] == [[0, 8.0, 3], [0, 7.5, 2]]
          and G.lays[0]['walls'] and G.lays[0]['again'], 'each laying of the field, its worth, its walls and its laying again')
    check(G.walled == [{'ref': 'C1', 'pad': '2', 'net': '/P1V', 'what': 'the site(s) (11.50, 21.00) left to no other '
                        'net\'s via', 'sites': [(11.5, 21.0)]}], 'the pad the field walled in, its net and its site')
    check(G.supply == {'U1': (10, 9, 0, 11, 0)} and G.bus_lines['U2']['two'] == 1 and G.bus_lines['U2']['with'] == 6,
          'the supply balls and each bus\'s plan: the last laying\'s')
    check(G.drawn == (41, 10) and G.read_back == (16, 16), 'what was drawn and read back: the last laying\'s')
    check(G.secs_line == 'group ends: 9 s in all -> group.json (the lattice)', 'the group\'s seconds in all')
    # ---- 4. the side an end is on
    lat = type('L', (), {})()
    lat.pt = lambda st, i, j: (st['x0'] + i * st['hx'], st['y0'] + j * st['hy'])
    check([wm._lat_side(lat, ST, *n) for n in ((4, 2), (0, 2), (2, 0), (2, 4))] == ['right', 'left', 'top', 'bottom'],
          'an end on the edge: the side it is on as drawn')
    lat.pt = lambda st, i, j: (st['x0'] - (st['y0'] + j * st['hy']), st['x0'] + i * st['hx'])    # (a quarter turn)
    check(wm._lat_side(lat, ST, 4, 2) == 'bottom', '...in a frame turned a quarter turn, the side it is drawn on')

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
# ---- 6. the featured bus, by rule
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
    check(fb(rows)['bus'] == 'J2_C1_C2' and os.path.basename(os.path.dirname(fb(rows)['run'])) == 'bus.bus',
          '...the rule\'s bus, with its run to film')
    json.dump({'out': os.path.join(neg, 'U1', 'bus.kicad_pcb'), 'settings': {}}, open(os.path.join(work, 'run.json'), 'w'))
    check(wm.group_bus_rows(me) == [], 'a bus not negotiated in a group: no rows, its own film')

print(f'\n{"FAIL" if fails else "PASS"}: {len(fails)} failure(s)')
sys.exit(1 if fails else 0)
