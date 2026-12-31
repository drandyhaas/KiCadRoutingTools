#!/usr/bin/env python3
"""pull_straight.py: the two tracks of a pair pulled straight TOGETHER, the gap between them as it was.

  python3 tests/test_pairs_pulled_straight.py

The board: 60 x 80 mm, four copper layers, 0.1 mm tracks and gaps. A pair that goes along and aside in steps, each member's
corners half the pair's distance off the line between them (pull_straight.legs_beside), for each case:

1. BESIDE: three pairs, one below the other (B1, B2, B3), and a track that stays above them (W): each is two bends a member at
   the end, no longer than it was, its ends where they were, the two as near each other all along and as different in length as
   before; the board has no violation, no track at an odd angle; one round does not do it, for B1 has room only when B2 has gone;
2. THROUGH A VIA of each member (V): both parts are pulled, the vias stay; a pair whose far half stands on a pad that both
   members meet in passing (T) keeps the part before it and behind it apart;
3. IT STAYS as it is: a pair on the board as it was given (G), held as matched (M), of a declared impedance (I), in a skew
   rule of the board that it keeps (H), and, without --given, a locked one (L); with --given L is pulled and locked again;
4. ONLY ONE MEMBER STEPS (O): the other stays, and that one is pulled by itself: no longer apart than it was, no more different in
   length; not where it would be either, nor nearer than the gap of its class for longer than it was (K). Where one straight way for all
   of its steps would be, a part of them is asked (Q: a little less steep than the other, in steps, after a jog of both): it comes to run beside the other.
   ON THE GRID (R): two that wind together, 0.2 mm apart on the straights, 0.212 on the diagonals, 0.3 at the tip, as a grid lays them, are pulled together
   as well: every new piece 0.2 apart, the ends in the lines they had. A RULE OF THE BOARD on the pair's gap (S, 0.3 mm in the .kicad_dru; none for U, else the
   same): one bows towards the other round a pad and stays; the other, bowed away there, is pulled straight in U, where that is 0.2 mm off it, not in S;
5. BOTH OR NEITHER: where either may not lie, where the new way of either cuts a pour from a pad, or would part a net, or the
   pair would come out more apart than it was, both stay;
6. NO SHARP CORNER comes in, and one that is there may go; NOR DO THE TWO COME NEARER to each other than the rule lets them: a new piece
   on the line of one that stays has the distance they have along that, and where that was three microns long, at 45 degrees, the two
   tracks of a clock came to run 0.07 mm apart for 9 mm where 0.1 is asked. A pair that runs nearer already keeps its distance. Whose
   class gives it less than the clearance may have that, down to the board's minimum; a rule's gap that is less changes nothing: as
   kicad-cli 10.0.6 answered for two tracks 0.08 mm apart;
7. own_runs: a via, a pad, a third track, another width end a run, and a track that other copper of its net stands on is in none;
   stretches: found where one member is drawn the other way round, and across jogs of a few micrometres, not where the two are
   at two distances; pull_pairs: a straight piece that stays keeps its tracks; the judge of a member: it may not lie across a branch
   of the other one, however far the ends of both are;
8. NOTHING LOOSE IS LEFT, as check_weird grades the board: the bits of a pair pulled straight that lie in its pads from end
   to end, its corners well inside them (E), and a joint on the middle of a wide track that KiCad would call dangling (J): that track is cut there, its
   copper as it was.
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import pull_straight as PS                                               # noqa: E402
from run_utils import evidence, tool                                     # noqa: E402
from test_pour_last import BAD, N, check, read, writer                   # noqa: E402

W, SIDE = 0.1, 0.2
legs = lambda line, side: PS.legs_beside(line, [side] * (len(line) - 1))                                 # noqa: E731
FAR = {'V': 0.45, 'T': 0.35}                # (a pair as wide as its vias or the pads on it ask)


def line(x, y, steps, along=2.0, aside=1.0):
    """STEPS times ALONG mm to the right and ASIDE mm down to the right, and ALONG once more"""
    pts = [(x, y)]
    for _ in range(steps):
        pts += [(pts[-1][0] + along, pts[-1][1])]
        pts += [(pts[-1][0] + aside, pts[-1][1] + aside)]
    return pts + [(pts[-1][0] + along, pts[-1][1])]


def pair(name, pts, side=SIDE):
    """{net: its corners} of the pair beside that line"""
    return dict(zip((name + '_P', name + '_N'), legs(pts, side)))


def ways():
    out = {}
    for k in range(3):
        out.update(pair(f'B{k + 1}', line(2, 5 + 0.62 * k, 9)))
    for name, x, y in (('V', 5, 20), ('G', 5, 30), ('L', 30, 30), ('M', 5, 40), ('I', 30, 40), ('H', 5, 50), ('T', 30, 50)):
        out.update(pair(name, line(x, y, 4), FAR.get(name, SIDE)))
    p, n = legs(line(5, 60, 4), SIDE)
    out.update({'O_P': p, 'O_N': [(5, 64.9), (25, 64.9)]})      # (N flat below the last step of P)
    # (K: drawn at the board's clearance for four millimetres and at the wider gap of its class before and after)
    out.update({'K_P': [(30, 62), (50, 62)], 'K_N': [(30, 61.65), (34, 61.65), (34.15, 61.8), (38, 61.8), (38.15, 61.65), (50, 61.65)]})
    # (Q: P at 45 degrees down to the left, N beside it at first and then a little less steep, in steps)
    n = [(25.4, 68.5), (23.4, 70.5), (22.1, 70.5), (22, 70.6), (21.9, 70.6), (21.8, 70.7), (21.5, 70.7), (21.1, 71.1)]
    for _ in range(12):
        n += [(round(n[-1][0] - 0.1, 4), n[-1][1]), (round(n[-1][0] - 0.6, 4), round(n[-1][1] + 0.5, 4))]
    out.update({'Q_P': [(28, 70.7), (22.2, 70.7), (22.1, 70.8), (22, 70.8), (21.9, 70.9), (21.8, 70.9), (14.6, 78.1), (13.5, 78.1)], 'Q_N': [*n, (n[-1][0] - 1.5, n[-1][1])]})
    for n, y in (('S', 76.0), ('U', 78.6)):
        out[n + '_P'] = [(40, y), (45, y), (45.2, y - 0.2), (49, y - 0.2), (49.2, y), (56, y)]
        out[n + '_N'] = [(38, y - 0.5), (44.8, y - 0.5), (45.1, y - 0.8), (49.1, y - 0.8), (49.4, y - 0.5), (56, y - 0.5)]
    out['W'] = line(2, 4.55, 9)
    out['R_P'] = [(30, 73), (31, 73), (32, 74), (33, 74), (33.1, 73.9), (33.2, 73.9), (33.7, 73.4), (33.8, 73.4), (34.3, 73.9), (34.4, 73.9), (34.5, 74), (37, 74)]
    out['R_N'] = [(30, 72.8), (31.1, 72.8), (32.1, 73.8), (32.9, 73.8), (33, 73.7), (33.1, 73.7), (33.7, 73.1), (33.8, 73.1), (34.4, 73.7), (34.5, 73.7), (34.6, 73.8), (37, 73.8)]
    return out


def board(path, nets, locked=()):
    from protected_nets import persist_impedance_specs, persist_protected_nets
    its = {n: q for n, q in ways().items() if n == 'W' or n[:-2] in nets}
    pads = [(f'{n}{e}', *q, n, 'F.Cu', 0.1, 0.1) for n, pts in its.items() for e, q in (('a', pts[0]), ('b', pts[-1]))]
    pads += [(f'{n}x', 47, pts[0][1] + 0.12, 'POST', 'F.Cu', 0.3, 0.3) for n, pts in its.items() if n in ('S_P', 'U_P')]
    tracks, vias = [], []
    for n, pts in its.items():
        half = len(pts) // 2
        for k, (a, b) in enumerate(zip(pts, pts[1:])):
            tracks.append((n, 'In1.Cu' if n[0] == 'V' and k >= half else 'F.Cu', *a, *b, W))
        if n[0] == 'V':             # (goes on at the corner in the middle, on another layer, and up again at the end)
            vias += [(n, pts[half]), (n, pts[-1])]
        if n[0] == 'T':
            pads.append((n + 'm', *pts[half], n, 'F.Cu', 0.1, 0.1))
    writer()(path, pads, [], w=60, h=80, tracks=tracks)
    text = open(path, encoding='utf-8').read()
    ids = {x.name: i for i, x in read(path).nets.items()}
    lines = [l.replace('(layer ', '(locked yes) (layer ', 1) if l.startswith('\t(segment') and any(f'(net {ids[n]})' in l for n in ids if n[:-2] in locked) else l
             for l in text.rstrip().split('\n')]
    lines[-1:] = [f'\t(via (at {x} {y}) (size 0.25) (drill 0.15) (layers "F.Cu" "B.Cu") (net {ids[n]}) (uuid "00000000-0000-0000-0000-{k:012d}"))'
                  for k, (n, (x, y)) in enumerate(vias)] + [')']
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    pro = path[:-len('kicad_pcb')] + 'kicad_pro'
    with open(pro, 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': W, 'via_diameter': 0.25, 'via_drill': 0.15},
                                                {'name': 'Wide', 'clearance': 0.1, 'track_width': W, 'via_diameter': 0.25, 'via_drill': 0.15, 'diff_pair_width': W, 'diff_pair_gap': 0.25}],
                                    'netclass_patterns': [{'netclass': 'Wide', 'pattern': 'K_*'}, {'netclass': 'Wide', 'pattern': 'Q_*'}]},
                   'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_copper_edge_clearance': 0.2}}}}, f)
    with open(path[:-len('kicad_pcb')] + 'kicad_dru', 'w', encoding='utf-8') as f:
        f.write('(version 1)\n(rule "kept" (condition "A.NetName == \'H_*\'") (constraint skew (max 1mm)))\n'
                '(rule "wide" (condition "A.NetName == \'S_*\'") (constraint diff_pair_gap (min 0.3mm)))\n')
    persist_protected_nets(pro, {**{n: 'diff-pair' for n in its if n != 'W'}, 'M_P': 'matched group', 'M_N': 'matched group'}, verbose=False)
    persist_impedance_specs(pro, {n: {'ohms': 100.0, 'differential': True} for n in ('I_P', 'I_N')}, verbose=False)
    return path


def look(pcb):
    """{pair: (corners of both, their lengths, their open ends, all locked, mm of P with N at the pair's distance, the tracks)}"""
    from check_drc import segment_to_segment_distance
    by = {}
    for s in pcb.segments:
        by.setdefault(pcb.nets[s.net_id].name, []).append(s)
    out = {}
    for name in sorted({n[:-2] for n in by if n[-2:] in ('_P', '_N')}):
        its = [by[name + e] for e in ('_P', '_N')]
        mm = [sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in ss) for ss in its]
        ends = []
        for ss in its:
            pts = [(round(x, 3), round(y, 3)) for s in ss for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
            ends.append({q for q in pts if pts.count(q) == 1})
        gap = min(segment_to_segment_distance(s, o) - W for s in its[0] for o in its[1] if s.layer == o.layer)
        out[name] = NS(corners=[PS.corners(ss) for ss in its], mm=mm, ends=ends, locked=all(s.locked for ss in its for s in ss), gap=gap,
                       tracks=sorted((s.net_id, s.layer, *sorted(((round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))))) for ss in its for s in ss))
    return out


def odd(pcb):
    return [s for s in pcb.segments if math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) > 0.05
            and min(abs(s.end_x - s.start_x), abs(s.end_y - s.start_y), abs(abs(s.end_x - s.start_x) - abs(s.end_y - s.start_y))) > 1.5e-3]


def step(*argv):
    r = subprocess.run([sys.executable, tool('pull_straight.py'), *argv], capture_output=True, text=True, encoding='utf-8', errors='replace')
    check('the step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-800:])
    return read(evidence(argv[1], 'the straight board')), r.stdout


def drc(path):
    subprocess.run([sys.executable, tool('check_drc.py'), path, '--quiet', '--clearance-margin-mm', '0.0005', '--json', path + '.json'], capture_output=True)
    return json.load(open(evidence(path + '.json'), encoding='utf-8'))['by_type']


def loose(path):
    r = subprocess.run([sys.executable, tool('check_weird.py'), path], capture_output=True, text=True, encoding='utf-8', errors='replace')
    if 'WEIRD THINGS' not in r.stdout:
        raise AssertionError('BROKEN TEST: check_weird did not run\n' + (r.stdout + r.stderr)[-800:])
    return {} if 'NO WEIRD THINGS FOUND' in r.stdout else {k: int(n) for k, n in re.findall(r'^  (\S+): ([1-9]\d*)$', r.stdout, re.M)}


def nothing_loose(td):
    # (J: 0.14 mm from the wide track's middle to the way up, which bulges to the side farther on: the bulge is pulled out, the short piece stays)
    e, turn = pair('E', line(5, 20, 4), 0.3), [(18.1, 40.1), (18.1, 42.2), (19.1, 43.2), (19.1, 44.2), (18.1, 45.2), (18.1, 46.2)]
    # (each pad of the pair from a little past the track's first corner to 2.6 mm beyond its end, so that the end stands short of the middle)
    pads = [(f'{n}{k}', (x0 + x1) / 2, pts[i][1], n, 'F.Cu', x1 - x0, 0.1) for n, pts in e.items()
            for k, i, x0, x1 in (('a', 0, pts[0][0] - 2.6, pts[1][0] + 0.04), ('b', -1, pts[-2][0] - 0.04, pts[-1][0] + 2.6))]
    tracks = [(n, 'F.Cu', *a, *b, W) for n, pts in e.items() for a, b in zip(pts, pts[1:])]
    pads += [(f'J{k}', *q, 'J', 'F.Cu', 0.6, 0.6) for k, q in (('a', (5, 40)), ('b', (25, 40)))] + [('Jc', *turn[-1], 'J', 'F.Cu', 0.3, 0.3)]
    tracks += [('J', 'F.Cu', 5, 40, 25, 40, 0.4), ('J', 'F.Cu', 18, 40, 18.1, 40.1, W)] + [('J', 'F.Cu', *a, *b, W) for a, b in zip(turn, turn[1:])]
    path, out = (os.path.join(td, n + '.kicad_pcb') for n in ('loose', 'neat'))
    writer()(path, pads, [], w=60, h=80, tracks=tracks)
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': W, 'via_diameter': 0.25, 'via_drill': 0.15}]},
                   'board': {'design_settings': {'rules': {'min_clearance': 0.1}}}}, f)
    pcb, _said = step(path, out)
    trunk = sorted((min(s.start_x, s.end_x), max(s.start_x, s.end_x)) for s in pcb.segments if s.width == 0.4)
    check('8. a board with loose bits comes out with none', loose(path) == {'removable-segment': 4, 'kicad-dangling': 1} and loose(out) == {},
          f'{loose(path)} -> {loose(out)}')
    check('8. the pair ends in its pads, the wide track is cut at the joint', look(pcb)['E'].corners == [2, 2]
          and trunk == [(5.0, 18.0), (18.0, 25.0)] and drc(out) == {}, f"{look(pcb)['E'].corners} {trunk} {drc(out)}")


def main():
    with tempfile.TemporaryDirectory(prefix='pairs_straight_') as td:
        nothing_loose(td)
        every = ('B1', 'B2', 'B3', 'V', 'G', 'L', 'M', 'I', 'H', 'T', 'O', 'K', 'Q')
        done = board(os.path.join(td, 'done.kicad_pcb'), (*every, 'R', 'S', 'U'), locked=('L',))
        given = board(os.path.join(td, 'given.kicad_pcb'), ('G',))
        was = look(read(done))
        out = os.path.join(td, 'out.kicad_pcb')
        pcb, said = step(done, out, '--given', given)
        now = look(pcb)
        # ---- 1
        for n in ('B1', 'B2', 'B3'):
            check(f'1. {n}: two bends a member for eighteen', was[n].corners == [18, 18] and now[n].corners == [2, 2], f'{was[n].corners} -> {now[n].corners}')
        for n in every:
            a, b = was[n], now[n]
            check(f'1. {n}: no member longer, every end where it was, as different in length, as near each other',
                  all(y <= x + 1e-6 for x, y in zip(a.mm, b.mm)) and a.ends == b.ends and abs((a.mm[0] - a.mm[1]) - (b.mm[0] - b.mm[1])) < 1e-3
                  and abs(a.gap - b.gap) < 1e-3, f'{a.mm} -> {b.mm}, {a.gap:.4f} -> {b.gap:.4f}')
        check('1. no violation, no track at an odd angle', drc(done) == {} == drc(out) and not odd(pcb), f'{drc(done)} {drc(out)} {len(odd(pcb))}')
        check('1. the step says how many pairs', '10 of 13 pair(s)' in said, said[-400:])
        rounds, PS.ROUNDS = PS.ROUNDS, 1
        one = read(done)
        PS.pull(one, done, read(given))
        PS.ROUNDS = rounds
        check('1. one round leaves pairs in steps', max(look(one)[n].corners[0] for n in ('B1', 'B2', 'B3')) > 2, f"{[look(one)[n].corners for n in ('B1', 'B2', 'B3')]}")
        again, said = step(out, os.path.join(td, 'again.kicad_pcb'), '--given', given)
        check('1. asked again, it changes nothing', {n: v.tracks for n, v in look(again).items()} == {n: v.tracks for n, v in now.items()} and 'in 1 round(s)' in said)
        # ---- 2
        at = lambda b: sorted((v.net_id, round(v.x, 3), round(v.y, 3)) for v in b.vias)                 # noqa: E731
        layers = {l for _i, l, *_q in now['V'].tracks}
        check('2. V: pulled on both layers, its vias where they were', at(read(done)) == at(pcb) and layers == {'F.Cu', 'In1.Cu'} and max(now['V'].corners) < min(was['V'].corners),
              f"{was['V'].corners} -> {now['V'].corners}")
        spots = {n: {tuple(round(c, 3) for c in q) for q in (ways()[n][4],)} for n in ('T_P', 'T_N')}
        ids = {x.name: i for i, x in pcb.nets.items()}
        check('2. T: a corner stays on the pad it meets in passing', max(now['T'].corners) < min(was['T'].corners) and all(
            any(i == ids[n] and q & set(ends) for i, _l, *ends in now['T'].tracks) for n, q in spots.items()), f"{was['T'].corners} -> {now['T'].corners}")
        # ---- 3
        for n in ('G', 'M', 'I', 'H'):
            check(f'3. {n} stays as it is', now[n].tracks == was[n].tracks and was[n].corners == [8, 8], f'{was[n].corners} -> {now[n].corners}')
        check('3. L is straight, and locked as it was', now['L'].corners == [2, 2] and was['L'].locked and now['L'].locked, f"{now['L'].corners}")
        alone, _said = step(done, os.path.join(td, 'alone.kicad_pcb'))
        check('3. without --given L stays, G goes', look(alone)['L'].tracks == was['L'].tracks and look(alone)['G'].corners == [2, 2])
        # ---- 4
        check('4. O: the one that steps goes by itself', was['O'].corners == [8, 0] and max(now['O'].corners) <= 2 and now['O'].ends == was['O'].ends
              and abs(now['O'].mm[0] - now['O'].mm[1]) <= abs(was['O'].mm[0] - was['O'].mm[1]) + 1e-3, f"{was['O'].corners} -> {now['O'].corners}")
        check('4. K: not away from where the two ran at the least gap they may, though they stay within their class\'s', now['K'].tracks == was['K'].tracks, f"{was['K'].corners} -> {now['K'].corners}")
        from net_queries import diff_pair_coupling
        q = [i for i, x in pcb.nets.items() if x.name.startswith('Q_')]
        apart = [diff_pair_coupling(b, *q, None, 0.375, obstruction=False)['uncoupled_mm'] for b in (read(done), pcb)]
        check('4. Q: a little less steep than the other one, in steps: it runs beside it', was['Q'].corners[1] == 31 and now['Q'].corners[1] <= 8 and apart[1] < apart[0] - 5, f"{was['Q'].corners} -> {now['Q'].corners}, apart {apart}")
        check('4. R: laid on the grid, wound together, straight together', was['R'].corners == [10, 10] and now['R'].corners == [2, 2] and now['R'].ends == was['R'].ends
              and abs(now['R'].gap - (SIDE - W)) < 1e-3 and all(b < a - 0.4 for a, b in zip(was['R'].mm, now['R'].mm)) and abs(now['R'].mm[0] - now['R'].mm[1]) < 0.05,
              f"{was['R'].corners} -> {now['R'].tracks}, {was['R'].mm} -> {now['R'].mm}")
        check('4. S, U: no nearer than a rule of the board asks of the pair', [now[n].corners for n in 'SU'] == [[4, 4], [2, 0]] and now['S'].tracks == was['S'].tracks
              and abs(now['U'].gap - 0.2) < 1e-3, f"{[(was[n].corners, now[n].corners, now[n].gap) for n in 'SU']}")
        # ---- 5
        L = line(0, 0, 3)
        p, n = legs(L, SIDE)
        run = lambda pts: ('F.Cu', W, pts, [[k] for k in range(len(pts) - 1)])                          # noqa: E731
        stretch = PS.stretches([run(p)], [run(n)])[0]
        yes, no = (lambda a, b: True), (lambda a, b: False)
        got = PS.pulled(stretch, SIDE, (yes, yes))
        check('5. two legs where both may lie', got and [len(q) for q in got] == [4, 4] and [q[0] for q in got] == [p[0], n[0]] and [q[-1] for q in got] == [p[-1], n[-1]], f'{got}')
        check('5. none where P or N may not', PS.pulled(stretch, SIDE, (yes, no)) is None and PS.pulled(stretch, SIDE, (no, yes)) is None)
        import pour_guard
        real, asked = (pour_guard.PourSplitCheck.cut, pour_guard.PourSplitCheck.__init__), []
        pour_guard.PourSplitCheck.__init__ = lambda self, *a, **k: (real[1](self, *a, **k), setattr(self, 'zones', self.zones or [1]))[0]
        try:
            for what, cuts in (('P', ('_P',)), ('N', ('_N',))):
                b = read(done)
                pour_guard.PourSplitCheck.cut = lambda self, net_id, *_a, b=b, cuts=cuts, **_k: asked.append(net_id) or ('a pad' if b.nets[net_id].name.endswith(cuts) else None)
                PS.pull(b, done, read(given))
                check(f'5. none where {what} would cut a pour from a pad', {n: v.tracks for n, v in look(b).items() if n not in 'OQSU'} == {n: v.tracks for n, v in was.items() if n not in 'OQSU'} and asked)
        finally:
            pour_guard.PourSplitCheck.cut, pour_guard.PourSplitCheck.__init__ = real
        import check_connected as CC
        whole = CC.check_net_connectivity
        b, calls = read(done), []
        CC.check_net_connectivity = lambda i, its, *a, **k: calls.append(i) or {'num_components': 2 if len(its) < 19 else 1}
        try:
            moved = PS.pull_pairs(b, PS.rules_of(b, done), {tuple(sorted(i for i, x in b.nets.items() if x.name.startswith('B3_'))): 0.1}, {id(s): s for s in b.segments})
        finally:
            CC.check_net_connectivity = whole
        check('5. none that would part a net', calls and moved == (0, 0))
        import net_queries as NQ
        count = NQ.diff_pair_coupling
        NQ.diff_pair_coupling = lambda *_a, p_tracks, **_k: {'uncoupled_mm': -len(p_tracks)}
        try:
            moved = PS.pull_pairs(b, PS.rules_of(b, done), {tuple(sorted(i for i, x in b.nets.items() if x.name.startswith('B3_'))): 0.1}, {id(s): s for s in b.segments})
        finally:
            NQ.diff_pair_coupling = count
        check('5. none that would leave the pair more apart than it was', moved == (0, 0))
        # ---- 6
        square = [(0, 0), (3, 0), (3, 3), (6, 3), (6, 6)]
        p, n = legs(square, SIDE)
        got = PS.pulled(PS.stretches([run(p)], [run(n)])[0], SIDE, (yes, yes))
        sharp = lambda pts: sum(1 for a, b, c in zip(pts, pts[1:], pts[2:]) if PS._way(a, b)[0] * PS._way(b, c)[0] + PS._way(a, b)[1] * PS._way(b, c)[1] < 0.7)   # noqa: E731
        check('6. square corners go', sharp(p) == 3 and got and max(map(sharp, got)) == 0, f'{got}')
        bay = [(0, 0), (2, 2), (4, 2), (6, 0)]          # (along the bay's floor; cut off, it is a square corner deeper in)
        p, n = legs(bay, SIDE)
        only = lambda a, b: min(a[1], b[1]) > -0.5 and not (min(a[1], b[1]) < 0.5 and abs(a[0] - b[0]) > 3)          # noqa: E731
        got = PS.pulled(PS.stretches([run(p)], [run(n)])[0], SIDE, (only, only))
        check('6. ...none comes in', got is None or max(map(sharp, got)) == 0, f'{got}')
        # (a clock laid on the lattice, its pieces from the board: the second is 3.5 microns long, at 45 degrees, where the two are 0.17 apart)
        p = [(0.013661, 8.697678), (0.48, 8.697678), (0.4825, 8.695178), (0.949779, 8.695178), (3.724779, 5.920178), (3.999779, 5.920178), (6.745178, 3.174779), (6.745178, 0.200221)]
        n = [(0.155, 8.457322), (0.48, 8.457322), (0.4825, 8.454822), (0.850221, 8.454822), (3.625221, 5.679822), (3.900221, 5.679822), (6.504823, 3.075221), (6.504823, 0.299779)]
        from shapely.geometry import LineString
        off = lambda two: round(LineString(two[0]).distance(LineString(two[1])) - W, 3)                 # noqa: E731
        stretch = PS.stretches([run(p)], [run(n)])[0]
        side = max(stretch[7], key=abs)
        old, got = PS.pulled(stretch, side, (yes, yes)), PS.pulled(stretch, side, (yes, yes), W + 0.1)
        check('6. two members come no nearer to each other than they may, for a piece of three microns where they were', old and off(old) == 0.07 and got and off(got) >= 0.135
              and len(got[0]) < len(p), f'{off((p, n))}, unasked {old and off(old)}, asked {got and off(got)}: {got}')
        close = legs(line(0, 0, 3), 0.15)
        got = PS.pulled(PS.stretches([run(close[0])], [run(close[1])])[0], 0.15, (yes, yes), 0.15)
        check('6. ...a pair that runs nearer than that already is pulled at the distance it has', got and [len(q) for q in got] == [4, 4] and off(got) == off(close) == 0.05, f'{got and off(got)}')
        rule = lambda own=None: NS(pair_clearance=lambda a, b, layer, kind: own or 0.1, coupled_pair_value=lambda a, b, kind, layer: own)       # noqa: E731
        far = lambda *a, own=None, **k: round(PS.least_apart(rule(own), (1, 2), 'F.Cu', W, *a, **k) - W, 3)                                     # noqa: E731
        asks = {'the clearance': (far(-0.24, 0.25), 0.1), 'the class, where less': (far(0.24, 0.08, floor=0.05), 0.08), '...but the board\'s minimum': (far(0.24, 0.08, floor=0.09), 0.09),
                'a rule for the pair\'s clearance': (far(0.24, 0.08, own=0.12), 0.12), 'a rule for its gap, where more': (far(0.5, 0.3, ruled=True), 0.3),
                '...where less': (far(0.5, 0.08, ruled=True), 0.1), 'as they go': (far(0.15, 0.25), 0.05)}
        check('6. how near two members may come, as KiCad 10 grades them', all(a == b for a, b in asks.values()), f'{asks}')
        check('6. a line that turns back has no legs, nor one with a piece too short for a corner',
              legs([(0, 0), (2, 0), (1, 1)], SIDE) is None and legs([(0, 0), (2, 0), (2.05, 0.05), (2.05, 3)], 0.4) is None)
        # ---- 7
        from kicad_parser import Segment, Via
        S = lambda *q, w=W, layer='F.Cu', net=1: Segment(*q, w, layer, net)                             # noqa: E731
        a, b, c = S(0, 0, 2, 0), S(2, 0, 3, 1), S(3, 1, 5, 1)
        runs = lambda segs, vias=(), pads=(): PS.own_runs(NS(segments=segs, vias=list(vias), pads_by_net={1: list(pads)}), 1, {id(s): s for s in segs})     # noqa: E731
        size = lambda its: sorted(len(r[3]) for r in its)                                                # noqa: E731
        via = NS(x=2, y=0, size=0.4, net_id=1)
        pad = next(q for its in pcb.pads_by_net.values() for q in its if q.component_ref == 'B1_Pa')
        from copy import copy
        at_pad = copy(pad)
        at_pad.global_x, at_pad.global_y, at_pad.layers = 3, 1, ['F.Cu']
        check('7. one run of three pieces; two at a via, at a pad, at a third track, at another width', [size(runs([a, b, c])), size(runs([a, b, c], [via])), size(runs([a, b, c], (), [at_pad])),
              size(runs([a, b, c, S(2, 0, 2, 5)])), size(runs([a, b, S(3, 1, 5, 1, w=0.2)]))] == [[3], [1, 2], [1, 2], [1, 1, 2], [1, 2]],
              f"{size(runs([a, b, c]))} {size(runs([a, b, c], [via]))} {size(runs([a, b, c], (), [at_pad]))} {size(runs([a, b, c, S(2, 0, 2, 5)]))} {size(runs([a, b, S(3, 1, 5, 1, w=0.2)]))}")
        check('7. a track that a via of the net stands on is in none', size(runs([a, b, c], [NS(x=1, y=0.05, size=0.4, net_id=1)])) == [2])
        check('7. two pieces in one line are one', [len(r[2]) for r in runs([a, S(2, 0, 4, 0), S(4, 0, 5, 1)])] == [3])
        p, n = legs(L, SIDE)
        back = PS.stretches([run(p)], [run(n[::-1])])
        check('7. a stretch, also where one member is drawn the other way round', len(back) == 1 and back[0][6] == len(L) - 1 and back[0][4][2][0] == n[0], f'{back[0][5:]}')
        jogs = [(0, 0), (2, 0), (2.01, 0.01), (2.2, 0.01), (2.21, 0), (4, 0), (5, 1), (7, 1)]
        p_, n_ = legs(jogs, SIDE)
        check('7. ...and across a jog of 10 um, in one run though its pieces lie on each other', size(runs([S(*a, *b) for a, b in zip(p_, p_[1:])])) == [7]
              and [q[6] for q in PS.stretches([run(p_)], [run(n_)])] == [7], f'{[q[6] for q in PS.stretches([run(p_)], [run(n_)])]}')
        wide = legs(L, 0.6)[1]
        check('7. none at two distances', PS.stretches([run(p)], [run(n[:3] + wide[3:])])[0][6] < len(L) - 1)
        b = read(done)
        ids = tuple(sorted(i for i, x in b.nets.items() if x.name.startswith('B3_')))
        first = {(s.net_id, s.start_x): s for s in b.segments if s.net_id in ids and s.start_x < 3}
        flat = {k: s for k, s in first.items() if abs(s.start_y - s.end_y) < 1e-6}
        tail = [s for s in b.segments if s.net_id in ids and max(s.start_x, s.end_x) > 30.9 and abs(s.start_y - s.end_y) < 1e-6]
        half = {id(s): s for s in b.segments if min(s.start_x, s.end_x) > 11.8 or s in tail}
        PS.pull_pairs(b, PS.rules_of(b, done), {ids: 0.1}, half)
        across = Segment(45, 10, 45, 20, W, 'F.Cu', ids[1])
        b.segments = [*b.segments, across]
        ask = PS._BesidePartner(b, PS.rules_of(b, done)).of(ids[0], ids[1], 'F.Cu', W, [], [])
        check("7. no way across the other member's branch", not ask((43, 15), (47, 15)) and ask((43, 22), (47, 22)))
        b.segments = [s for s in b.segments if s is not across]
        beside = Via(45, 26, 0.6, 0.3, ['F.Cu', 'B.Cu'], ids[1])            # (0.45 mm from the middle of a track is the rule's 0.1 from its edge)
        b.vias = [*b.vias, beside]
        ask = PS._BesidePartner(b, PS.rules_of(b, done)).of(ids[0], ids[1], 'F.Cu', W, [Segment(43, 25.55 + 1e-9, 47, 25.55 + 1e-9, W, 'F.Cu', ids[0])], [])
        check("7. ...nor nearer to its via than the rule lets the two, where the track before lay at that distance but for the last digit", not ask((43, 25.5525), (47, 25.5525)) and ask((43, 25.55), (47, 25.55)))
        b.vias = [v for v in b.vias if v is not beside]
        check('7. what need not move is the track it was', len(flat) == 2 and all(any(s is t for t in b.segments) for s in flat.values()) and len([s for s in b.segments if s.net_id in ids]) < 38)
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
