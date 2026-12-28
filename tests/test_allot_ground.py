#!/usr/bin/env python3
"""Tracks step aside for a net that lacks the ground for its meanders (py_router/step_aside.py), and the ground is shared out to all nets before any is drawn (allot_ground.py).

  python3 tests/test_allot_ground.py

THE WAY ROUND, on tracks as lines beside a stretch, a rectangle asked for:
1. the track beside it goes round it at 45 degrees, the next follows at the pitch the two ask, one that is far enough off stays as it is;
2. where something is to stay between them, they move out as one by as much;
3. a track that begins beside the stretch climbs from there, one that comes from under the stretch climbs beside its end, and one that ends in the rectangle cannot: the
   place is said;
4. over many bundles at any distances: every new line begins and ends where the old one did, runs at 0, 45 or 90 degrees, is clear of the rectangle and of all others.

THE ROOM: 5. ground kept for a net ends the reach of another's bumps, square before it and round at its corners, is there for its own, and is back once it is let go.

A BYTE LANE OF 30 MM AT A PITCH OF 0.5 MM, nothing but clearance between its tracks, its strobe in the middle and up to 6 mm shorter than its bits:
6. by itself the strobe gets no ground and all bits come too late; now those on one side of it step aside, all arrive within the limit, and it is said who moved, for whom, and
   how far; no violation, nothing open, no via more, no track at another angle;
7. where nothing was left out of its limit, no ground is shared out and nothing moves: the board is the one of the first drawing to the piece;
8. with walls on both sides nobody can give way: the board is the one of the first drawing to the piece;
9. tracks of the board that was given, locked ones, and those of a net that is recorded as matched stay where they are;
10. a net that a length rule holds goes no farther aside than its limit lets it;
11. a second drawing that leaves a group worse is not kept: the board is the one of the first.

WHO MAY GO OUT: 12. a net that was near enough may be moved out only where its group then has fewer nets out than before and its farthest one is nearer.

THE PAIRS AND THE OTHERS: 13. a strobe whose two lines came to the step unequal has them equal after the second drawing as after the first; 14. a group of nets that a datasheet asks to be
together is no memory: none of its tracks steps aside.

NO POINTS: 15. a track that went round two places comes back between them to a point: that is cut off, of two such tracks beside each other the outer one's first; one with another net's pad in
the way stays, as does a corner that the track had before."""
import contextlib
import io
import math
import os
import random
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import test_match_lengths as M                                           # noqa: E402

N, BAD = [0], []
W, GAP = 0.2, 0.2


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def near(one, two):
    return len(one) == len(two) and all(math.dist(p, q) < 1e-3 for p, q in zip(one, two))


def straight(line):
    """whether a line runs at 0, 45 or 90 degrees"""
    return all(min(abs(c - a), abs(d - b), abs(abs(c - a) - abs(d - b))) < 1e-6 for (a, b), (c, d) in zip(line, line[1:]))


def round_it(lines, s0=5, s1=10, deep=1.0, lot=lambda inner, outer: 0.0):
    from step_aside import step_aside
    return step_aside({k: (k, W, line) for k, line in enumerate(lines)}, s0, s1, deep, W / 2, lambda net: GAP, lambda a, b: GAP, lot)


def the_way_round():
    from shapely.geometry import LineString, box
    flat = [[(-5, h), (20, h)] for h in (0.5, 0.9, 1.3, 3.0)]
    new = round_it(flat)
    t = math.sqrt(2) - 1
    check('1. the first goes round the rectangle, the others follow at their pitch, the last has room', set(new) == {0, 1, 2} and near(
        new[0], [(-5, 0.5), (5 - 0.4 * t - 0.9, 0.5), (5 - 0.4 * t, 1.4), (10 + 0.4 * t, 1.4), (10 + 0.4 * t + 0.9, 0.5), (20, 0.5)])
        and [round(max(h for _s, h in new[k]), 6) for k in range(3)] == [1.4, 1.8, 2.2] and all(map(straight, new.values())), str(new))
    lots = round_it(flat, lot=lambda inner, outer: 0.3 if inner is not None else 0.0)
    check('2. with a lot of 0.3 mm between them they move out by as much more each', [round(max(h for _s, h in lots[k]), 6) for k in sorted(lots)] == [1.4, 2.1, 2.8, 3.5], str(lots))
    via = round_it([[(4.2, 0.5), (20, 0.5)]])[0]
    check('3. one that begins at a via beside the stretch climbs from there', via[0] == (4.2, 0.5) and straight(via) and abs(max(h for _s, h in via) - 1.4) < 1e-9
          and LineString(via).distance(box(5, 0, 10, 1.0)) > W / 2 + GAP + W / 2 - 1e-6, str(via))
    under = round_it([[(2, -4), (2, -1), (3.5, 0.5), (20, 0.5)]])
    check('3. one that comes from under the stretch climbs beside its end', isinstance(under, dict) and straight(under[0]) and under[0][:2] == [(2, -4), (2, -1)]
          and LineString(under[0]).distance(box(5, 0, 10, 1.0)) > 0.4 - 1e-6, str(under))
    ends = round_it([[(-5, 0.5), (7, 0.5)]])
    check('3. one that ends where the bumps are to stand cannot: the place is said', ends == 7, str(ends))
    rng, bad, moved = random.Random(1), [], 0
    for k in range(300):
        h, lines = 0.0, []
        for _track in range(rng.randint(1, 6)):
            h += 0.4 + rng.choice([0, 0, 0.1, 0.7])
            turn = rng.uniform(12, 30)
            lines.append([(-20, h), (turn, h), (turn + 5, h + 5), (45, h + 5)] if rng.random() < 0.3 and turn + 5 < 45 else [(-20, h), (45, h)])
        # (none crosses another: those that turn off do it one after the other, the outermost first)
        if any(LineString(a).distance(LineString(b)) < 0.4 - 1e-9 for i, a in enumerate(lines) for b in lines[:i]):
            continue
        s0, deep = rng.uniform(0, 6), rng.uniform(0.2, 2.5)
        s1 = s0 + rng.uniform(1, 8)
        between = rng.choice([0.0, 0.0, 0.4])
        got = round_it(lines, s0, s1, deep, lambda inner, outer, m=between: m if inner is not None else 0.0)
        if not isinstance(got, dict):
            bad.append((k, got))
            continue
        now = [got.get(i, line) for i, line in enumerate(lines)]
        moved += len(got)
        if not all(n[0] == o[0] and n[-1] == o[-1] and straight(n) and LineString(n).distance(box(s0, 0, s1, deep)) > 0.3 + W / 2 - 1e-6 for n, o in zip(now, lines)) \
                or any(LineString(a).distance(LineString(b)) < 0.4 - 1e-6 for i, a in enumerate(now) for b in now[:i]):
            bad.append((k, lines, s0, s1, deep, got))
    check('4. any bundle: ends as they were, right angles, clear of the rectangle and of each other', moved > 300 and not bad, f'{moved} moved, {len(bad)} bad: {str(bad[:1])[:600]}')


def the_room(td):
    import meander_room
    from pull_straight import rules_of
    src = M.write(os.path.join(td, 'room.kicad_pcb'), *M.straight({'A': (20, 30), 'B': (30, 30), 'C': (40, 30)}))
    pcb = M.read(src)
    with contextlib.redirect_stdout(io.StringIO()):
        room = meander_room.Room(pcb, rules_of(pcb, src))
    a, b = (next(i for i, n in pcb.nets.items() if n.name == name) for name in 'AB')
    piece = {n: ('F.Cu', (5, y), (35, y), (n,), W / 2, 2.0, GAP, {id(s) for s in pcb.segments if s.net_id == n}) for n, y in ((a, 20), (b, 30))}
    t, left, right = room.beside(*piece[a])
    before = left.copy(), right.copy()
    # (a block of B's bumps 1.2 mm beside A's piece, on its left side seen from its start to its end)
    side = left if left[len(t) // 2] >= 2.0 else right
    room.keep((b,), [('F.Cu', W / 2, ('F.Cu', (5, 30), (35, 30)), [[(15, 30), (20, 30), (20, 21.2), (15, 21.2)]])])
    t, left, right = room.beside(*piece[a])
    one, off = max((left, right), key=lambda f: (before[0] - f).max() + (before[1] - f).max()), W + GAP + meander_room.SPARE
    want = [2.0 if s < 10 - off or s > 15 + off else 1.2 - off if 10 <= s <= 15 else 1.2 - math.sqrt(max(0.0, off ** 2 - min(abs(s - 10), abs(s - 15)) ** 2)) for s in t]
    inside = [k for k, s in enumerate(t) if 1 < s < 29]
    check('5. ground kept for another ends the reach before it, and round its corners', side is not None and max(abs(min(want[k], 2.0) - one[k]) for k in inside) < 5e-3,
          str([(round(float(t[k]), 2), round(want[k], 3), round(float(one[k]), 3)) for k in inside[::60]]))
    own = room.beside('F.Cu', (5, 30), (35, 30), (b,), W / 2, 2.0, GAP, piece[b][-1])
    check('5. it is there for its own', min(float(f[len(f) // 2]) for f in own[1:]) == 2.0, str([float(f[len(f) // 2]) for f in own[1:]]))
    room.keep((b,))
    _t, left, right = room.beside(*piece[a])
    check('5. and back once it is let go', (left == before[0]).all() and (right == before[1]).all() and not room.kept)


#: the rows of a byte lane from the top down: {net: mm that its way is longer than the strobe's}; the latest are above it
ROWS = {'DDR_DQ0': 6, 'DDR_DQ1': 5, 'DDR_DQ2': 6, 'DDR_DQ3': 4, 'DDR_DQS0_P': 0, 'DDR_DQS0_N': 0, 'DDR_DQ4': 5, 'DDR_DQ5': 4, 'DDR_DQ6': 3, 'DDR_DQ7': 4, 'DDR_DM0': 2}
BITS = [n for n in ROWS if 'DQS' not in n]
ORDERS = {n: 60 + 4 * k for k, n in enumerate(('DDR_A0', 'DDR_A1', 'DDR_BA0', 'DDR_RAS', 'DDR_CK_P', 'DDR_CK_N'))}


def lane(td, name, walls=(), pitch=0.5, lock=(), more={}, **kw):
    """the controller at x = 10, the memory at x = 40, the lane's rows PITCH apart from y = 30 down; WALLS: other nets' tracks, a part at either end; LOCK: nets whose tracks are locked; MORE {net: mm that its way is longer by}"""
    rows = {n: (30 + pitch * k, mm + more.get(n, 0)) for k, (n, mm) in enumerate(ROWS.items())} | {n: (y - 3.5 * n.endswith('_N'), 0) for n, y in ORDERS.items()}
    parts = {'U1': (10, 0, [(n, -more, y) for n, (y, more) in rows.items()] + [(f'NC{k}', -3, 5 + 0.8 * k) for k in range(20)]), 'U2': (40, 0, [(n, 0, y) for n, (y, _more) in rows.items()])}
    parts |= {f'{e}{k}': (*t[2 + 2 * (e == 'R'):4 + 2 * (e == 'R')], [(t[0], 0, 0)]) for k, t in enumerate(walls) for e in 'QR'}
    return M.write(os.path.join(td, name + '.kicad_pcb'), parts, [(n, 'F.Cu', 10 - more, y, 40, y, n in lock) for n, (y, more) in rows.items()] + list(walls), h=100, **kw)


def matched(src, given=None, again=None, patch=None):
    """(the board, what the step says of itself), done in this process: drawn once more only AGAIN times, with other methods of match_lengths._Wave or its Ground where PATCH {name: it}"""
    import match_lengths as ML
    pcb, was = M.read(src), {'AGAIN': ML.AGAIN, 'Ground': ML.Ground, 'draw_lots': ML._Wave.draw_lots}
    ML.AGAIN = was['AGAIN'] if again is None else again
    ML.Ground, ML._Wave.draw_lots = (patch or {}).get('Ground', ML.Ground), (patch or {}).get('draw_lots', ML._Wave.draw_lots)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            said = ML.match(pcb, src, M.read(given) if given else None)[2]
    finally:
        ML.AGAIN, ML.Ground, ML._Wave.draw_lots = was['AGAIN'], was['Ground'], was['draw_lots']
    return pcb, said


def byte_lane(said):
    return next(g for g in said['groups'] if g['name'].startswith('byte'))


def who_moved(said):
    return {n for g in said['groups'] for who in (g.get('aside') or {}).values() for n in who}


def of(pcb, nets):
    return {n: its for n, its in M.copper(pcb).items() if n in nets}


def the_lane(td):
    src, out = lane(td, 'tight'), os.path.join(td, 'tight_out.kicad_pcb')
    once, left = matched(src, again=0)
    pcb, said, text = M.step(src, out)
    g, now = byte_lane(said), M.arrivals(out)
    check('6. by itself the strobe gets nothing and its bits stay too late', byte_lane(left)['apart'][1] >= 8 and not who_moved(left), str(byte_lane(left))[:400])
    check('6. now all arrive with it', g['apart'][1] == 0 and M.from_lead(now, BITS, 'DDR_DQS0') <= 10, f'{now} {str(g)[:300]}')
    moved = who_moved(said)
    was, latest = M.arrivals(src), max(M.arrivals(src)[n] for n in BITS)
    check('6. for the bits below it have stepped aside, and nobody comes later than the latest did', 'DDR_DQ4' in moved and not moved & {n for n in BITS if was[n] > latest - 0.5}
          and max(now[n] for n in BITS) <= latest + 0.5 and list(g['aside'])[0].startswith('DDR_DQS0'), f'{g.get("aside")} {latest}')
    lay = 30 + 0.5 * list(ROWS).index('DDR_DQ4')
    aside = max(abs(y - lay) for layer, a, b, _w in M.copper(pcb)['DDR_DQ4'] for _x, y in (a, b))
    check('6. as far as it says, but for the bumps of their own', 0.3 < next(iter(g['aside'].values()))['DDR_DQ4'] <= aside + 0.01 and 'Stepped aside: for DDR_DQS0_' in text,
          f'{aside} {g.get("aside")}')
    kinds, broken = M.grade(out)
    check('6. no violation, nothing open, no via, no other angle', not kinds and not broken and not pcb.vias and not M.slanted(pcb), f'{kinds} {broken} {len(M.slanted(pcb))}')

    def none(*_a):
        raise AssertionError('the ground is shared out')
    wide = M.memory(td, 'wide', {**M.LANE, **M.ORDERS})
    one, two = matched(wide, again=0), matched(wide, patch={'Ground': none})
    check('7. nothing left to do: nothing shared out, nothing moved', M.copper(one[0]) == M.copper(two[0]) and byte_lane(two[1])['apart'][1] == 0 and not who_moved(two[1]))
    walls = [(f'G{k}', 'F.Cu', 2, y, 38, y) for k, y in enumerate((30 - 0.405, 30 + 0.405 * len(ROWS)))]
    shut = lane(td, 'shut', walls, 0.405)
    one, two = matched(shut, again=0), matched(shut)
    check('8. walls on both sides: nobody gives way', M.copper(one[0]) == M.copper(two[0]) and not who_moved(two[1]) and byte_lane(two[1])['apart'][1] >= 8, str(who_moved(two[1])))

    lower = BITS[4:]
    given = M.write(os.path.join(td, 'given.kicad_pcb'), {}, [(n, 'F.Cu', 10 - ROWS[n], 30 + 0.5 * list(ROWS).index(n), 40, 30 + 0.5 * list(ROWS).index(n)) for n in lower], h=100)
    for what, (pcb, said) in (('of the board that was given', matched(src, given=given)), ('that are locked', matched(lane(td, 'locked', lock=lower))),
                              ('of nets recorded as matched', matched(lane(td, 'recorded', records={n: 'length-match group' for n in lower})))):
        check(f'9. tracks {what} stay', of(pcb, lower) == of(M.read(src), lower) and not who_moved(said), str(who_moved(said)))
    most = 30 + ROWS['DDR_DQ4'] + 0.1
    rule = f'(version 1)\n(rule "own" (condition "A.NetName == \'DDR_DQ4\'") (constraint length (max {most}mm)))\n'
    pcb, said = matched(lane(td, 'ruled', rules=rule))
    check('10. one that a rule lets get 0.1 mm longer goes no farther aside than that', M.lengths(pcb)['DDR_DQ4'] <= most and max(
        [mm for g in said['groups'] for who in (g.get('aside') or {}).values() for n, mm in who.items() if n == 'DDR_DQ4'], default=0.0) < 0.13,
        f"{M.lengths(pcb)['DDR_DQ4']} {[g.get('aside') for g in said['groups']]}")
    pcb, said = matched(src, patch={'draw_lots': lambda self, ground: None})
    check('11. a second drawing that leaves a group worse is not kept', M.copper(pcb) == M.copper(once) and not who_moved(said), str(who_moved(said)))


def the_others(td):
    pcb, said = matched(lane(td, 'uneven', more={'DDR_DQS0_P': 0.6}))
    two = next(q for q in said['pairs'] if q['name'].startswith('DDR_DQS0'))
    check('13. a strobe with unequal lines: tracks stepped aside, all in time, its two lines equal', bool(who_moved(said)) and byte_lane(said)['apart'][1] == 0 and two['apart'][0] > 0.5 and two['apart'][1] <= two['limit'],
          f"{who_moved(said)} {byte_lane(said)['apart']} {two}")
    from fast_nets import save_length_groups
    names = {n: n.replace('DDR_', 'BUS_').replace('DQS0', 'CLK0') for n in ROWS}
    src = lane(td, 'told')
    text = open(src, encoding='utf-8').read()
    for old, new in sorted(names.items(), key=lambda t: -len(t[0])):
        text = text.replace(f'"{old}"', f'"{new}"')
    with open(src, 'w', encoding='utf-8') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        save_length_groups(src, {'bus': {'nets': list(names.values()), 'tolerance_ps': 10, 'by': ['BUS_CLK0_P', 'BUS_CLK0_N']}})
    pcb, said = matched(src)
    group = next(g for g in said['groups'] if g['name'].startswith('bus'))
    check('14. a group that a datasheet asks to be together: drawn out, nobody steps aside', group['told'] and group['apart'][1] >= 8 and not who_moved(said), str(group)[:300])


def who_may_go_out():
    import allot_ground
    nets, group = 'abcd', object()
    ground = SimpleNamespace(close=0.5, wave=SimpleNamespace(ddr=[group], timed=lambda _g: nets))
    of = lambda *off: {n: (d, 10.0) for n, d in zip(nets, off)}                                               # noqa: E731
    asks = lambda was, now: allot_ground.Ground.thrown(ground, of(*was), of(*now))                            # noqa: E731
    check('12. one out for two that come in, the farthest nearer: allowed', asks((0, 90, 60, 40), (-20, 15, 5, 5)) == set())
    check('12. one out for one: not', asks((0, 90, 5, 5), (-20, 5, 5, 5)) == {'a'})
    check('12. fewer out, but one of them farther than any before: not', asks((0, 30, 25, 20), (-40, 5, 5, 5)) == {'a'})
    check('12. half a picosecond is no going out', asks((9.9, 0, 0, 0), (10.4, 0, 0, 0)) == set() and asks((9.9, 0, 0, 0), (10.6, 0, 0, 0)) == {'a'})


def no_points(td):
    """two tracks beside each other that went round two places, one beside a pad, and a corner of old"""
    import match_lengths as ML
    from allot_ground import Ground
    from pull_straight import rules_of, runs_own
    from signal_time import SignalTime
    r = 0.4 * math.sqrt(2) - 0.4            # (how much farther out the point of the outer one is)
    ways = {'IN': [(5, 20), (9, 20), (10, 21), (15, 21), (15.5, 20.5), (16, 21), (21, 21), (22, 20), (30, 20)],
            'OUT': [(5, 20.4), (8.8, 20.4), (9.8, 21.4), (15.5 - 0.5 + r, 21.4), (15.5, 20.9 + r), (15.5 + 0.5 - r, 21.4), (21.2, 21.4), (22.2, 20.4), (30, 20.4)],
            'PAD': [(5, 30), (13, 30), (14, 31), (15, 31), (16, 30), (17, 31), (18, 31), (19, 30), (30, 30)], 'OLD': [(5, 40), (20, 40), (20, 45)]}
    was = {'IN': [(5, 20), (30, 20)], 'OUT': [(5, 20.4), (30, 20.4)], 'PAD': [(5, 30), (30, 30)], 'OLD': ways['OLD']}
    line = lambda its: [(n, 'F.Cu', *a, *b) for n, way in its.items() for a, b in zip(way, way[1:])]                                     # noqa: E731
    parts = {f'U{k}{e}': (*way[e], [(n, 0, 0)]) for k, (n, way) in enumerate(ways.items()) for e in (0, -1)} | {'X': (16, 31, [('NC', 0, 0)])}
    src, lay = (M.write(os.path.join(td, name + '.kicad_pcb'), parts, line(its)) for name, its in (('points', ways), ('before', was)))
    pcb, old = M.read(src), M.read(lay)
    with contextlib.redirect_stdout(io.StringIO()):
        tuner = ML._Tuner(pcb, src, rules_of(pcb, src), {id(s): s for s in runs_own(pcb, None)}, {}, SignalTime(pcb))
    ids, shared = {n.name: i for i, n in pcb.nets.items()}, []
    ground = Ground.__new__(Ground)
    ground.tuner, ground.aside, ground.near, ground.share = tuner, [SimpleNamespace(who={ids[n]: 1.0 for n in ways})], lambda its: {q[0] for q in its}, shared.append
    ground.no_points({ids[n]: [s for s in old.segments if s.net_id == ids[n]] for n in ways})
    now = {n: sorted({p for _layer, a, b, _w in its for p in (a, b)}) for n, its in M.copper(pcb).items()}
    cut = {n: [p for p in way if abs(p[0] - 15.5) > 0.55] for n, way in ways.items() if n in ('IN', 'OUT')}
    check('15. the point between two places is cut off, the outer track\'s first, and the ground shared out anew beside them', all(near(now[n], cut[n]) for n in cut)
          and shared == [{ids['IN'], ids['OUT']}], f"{now['IN']} {now['OUT']} {shared}")
    check('15. ...but not where a pad stands in the way, nor a corner of old', all(near(now[n], sorted(set(ways[n]))) for n in ('PAD', 'OLD')), f"{now['PAD']} {now['OLD']}")


if __name__ == '__main__':
    the_way_round()
    who_may_go_out()
    with tempfile.TemporaryDirectory(prefix='allot_ground_') as td_:
        the_room(td_)
        the_lane(td_)
        the_others(td_)
        no_points(td_)
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
    sys.exit(bool(BAD))
