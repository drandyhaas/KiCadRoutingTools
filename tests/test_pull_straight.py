#!/usr/bin/env python3
"""pull_straight.py: the stairs taken out of a finished board's signal tracks, and out of no track whose shape was asked for.

  python3 tests/test_pull_straight.py

The board: 60 x 80 mm, four copper layers, 0.1 mm tracks 0.1 mm apart. Six lanes L1..L6, one below the other and as near as
they may lie, go 55 mm along and 13 mm aside in thirteen steps; W, on the board as it was given, steps along above L1. Below
them one such stair, with room all round it, for each net named under 2 and 3.

1. each lane is two bends at the end, no longer than it was, its ends where they were, the board without a violation; one
   round does not do that: L1 has room only when L2 has moved, and so on down to L6;
2. a stair stays as it is: on the board as it was GIVEN, locked there or not (W, G, K); in its own net's pour (Z), held as matched
   (M), of a declared impedance (I), or in a length window of the board's rules that it keeps (H);
3. it goes: of a lane that the bus step has locked and the project's records hold as one (B), locked again when it is
   straight; of a net out of its length window (O), which nobody matched; of either track of a pair whose two go no way together
   (D_P, D_N; test_pairs_pulled_straight.py has those that do);
4. without --given a locked track is the user's: B stays;
5. nothing else of the file changes, and a board asked again is left as it is;
6. autoroute.pull_straight: the board with the straight tracks ships where neither open nets nor violations grow; else, or
   where the step fails, the board as it was. It stands in the plan before the power tracks are drawn wide, as well where
   another chain's board is finished;
7. autoroute.unlock_lanes: the bus step's locks come off the finished board (B), one that the given board has stays, a lane's
   (K) as well, and so does one on a net that is no lane (G, locked by hand here);
8. autoroute's grade of the straight board: a net that only our model of a pour sees open, KiCad's fill does not, and the board
   before did not have open, is joined; one that KiCad sees open too is open, and so is any without a KiCad to ask. Each step
   on the finished board asks so (the supplies poured, the tracks pulled straight, the power tracks drawn wide, the ground
   poured), and its board ships; the passes of the router do not ask;
9. on a board that the chain moved into a frame of its own no corner stands on a round coordinate: its tracks are pulled the same;
10. a way pulled straight into a pad (P) goes on in it to the middle by one piece (test_ends_in_the_middle.py has the ends), which
   check_weird does not call superfluous, and the net is as joined as it was;
11. told a larger --clearance than the project's, which a narrowed net has left of the class's, no lane goes nearer another than
   that: L1..L6, 0.25 mm apart, stay, O is straight. autoroute tells it under --board-rules alone.
"""
import json
import math
import os
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402
from test_pour_last import BAD, N, check, read, writer                   # noqa: E402

LANES = [f'L{k}' for k in range(1, 7)]
ALONE = {'G': (5, 30), 'K': (25, 30), 'D_P': (5, 40), 'D_N': (25, 40), 'Z': (45, 30), 'M': (45, 40), 'I': (5, 50), 'H': (25, 50),
         'B': (45, 50), 'O': (5, 60)}
WAS_GIVEN = ('W', 'G', 'K')


def stair(net, x, y, steps, along=3.0):
    """(its points, its tracks): STEPS times ALONG mm to the right and 1 mm down to the right, from (x, y), and ALONG once more"""
    pts = [(x, y)]
    for _ in range(steps):
        pts += [(pts[-1][0] + along, pts[-1][1])]
        pts += [(pts[-1][0] + 1.0, pts[-1][1] + 1.0)]
    pts += [(pts[-1][0] + along, pts[-1][1])]
    return pts, [(net, 'F.Cu', *a, *b, 0.1) for a, b in zip(pts, pts[1:])]


def boards(td):
    """(the finished board, the board as it was given)"""
    from protected_nets import persist_impedance_specs, persist_protected_nets
    ways = {'W': stair('W', 2, 5, 13), **{n: stair(n, 2, 5.35 + 0.35 * k, 13) for k, n in enumerate(LANES)},
            **{n: stair(n, x, y, 4, 2.0) for n, (x, y) in ALONE.items()}}
    into = [(30, 60), (32, 62), (32, 62.5), (32.7, 63.2)]
    ways['P'] = into, [('P', 'F.Cu', *a, *b, 0.1) for a, b in zip(into, into[1:])]
    pads = [(f'{n}{e}', *p, n, 'F.Cu', *((0.6, 1.95) if n + e == 'Pb' else (0.2, 0.2)))
            for n, (pts, _t) in ways.items() for e, p in (('a', pts[0]), ('b', pts[-1]))]
    zone = [('Z', 'F.Cu', [(44, 29), (59, 29), (59, 37), (44, 37)])]
    out = []
    for name, nets in (('done', ways), ('given', WAS_GIVEN)):
        path = os.path.join(td, name + '.kicad_pcb')
        writer()(path, pads, zone, w=60, h=80, tracks=[t for n in nets for t in ways[n][1]])
        text = open(path, encoding='utf-8').read()
        ids = {n: i for i, n in ((i, x.name) for i, x in read(path).nets.items())}
        with open(path, 'w', encoding='utf-8') as f:
            f.write('\n'.join(l.replace('(layer ', '(locked yes) (layer ', 1) if l.startswith('\t(segment')
                              and any(f'(net {ids[n]})' in l for n in 'KB') else l for l in text.split('\n')))
        pro = path[:-len('kicad_pcb')] + 'kicad_pro'
        with open(pro, 'w', encoding='utf-8') as f:
            json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.1, 'via_diameter': 0.45, 'via_drill': 0.2}]},
                       'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_copper_edge_clearance': 0.2}}}}, f)
        with open(path[:-len('kicad_pcb')] + 'kicad_dru', 'w', encoding='utf-8') as f:
            f.write('(version 1)\n(rule "kept" (condition "A.NetName == \'H\'") (constraint length (min 15mm) (max 16mm)))\n'
                    '(rule "missed" (condition "A.NetName == \'O\'") (constraint length (min 20mm) (max 21mm)))\n')
        persist_protected_nets(pro, {'M': 'matched group', 'B': 'bus', 'K': 'bus'}, verbose=False)
        persist_impedance_specs(pro, {'I': {'ohms': 50.0}}, verbose=False)
        out.append(path)
    return out


def ways_of(pcb):
    """{net: (corners, length, {its open ends}, whether all of it is locked, its tracks)}"""
    from pull_straight import corners
    out = {}
    for i, n in pcb.nets.items():
        ss = [s for s in pcb.segments if s.net_id == i]
        if ss:
            pts = [(round(x, 3), round(y, 3)) for s in ss for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
            out[n.name] = (corners(ss), sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in ss),
                           {p for p in pts if pts.count(p) == 1}, all(s.locked for s in ss),
                           sorted(tuple(sorted(((round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3))))) for s in ss))
    return out


def step(*argv):
    r = subprocess.run([sys.executable, tool('pull_straight.py'), *argv], capture_output=True, text=True, encoding='utf-8', errors='replace')
    check('the step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-800:])
    return read(evidence(argv[1], 'the straight board')), r.stdout


def main():
    with tempfile.TemporaryDirectory(prefix='pull_straight_') as td:
        done, given = boards(td)
        was = ways_of(read(done))
        out = os.path.join(td, 'out.kicad_pcb')
        pcb, _said = step(done, out, '--given', given)
        now = ways_of(pcb)
        check('1. two bends a lane, for twenty-six', all(was[n][0] == 26 and now[n][0] <= 2 for n in LANES), f'{[now[n][0] for n in LANES]}')
        check('1. no lane longer, every end where it was', all(now[n][1] <= was[n][1] + 1e-6 and now[n][2] == was[n][2] for n in was if n != 'P'))
        check('10. P goes straight into its pad and on to the middle', now['P'][4] == [((30, 60), (32.7, 62.7)), ((32.7, 62.7), (32.7, 63.2))], f"{now['P'][4]}")
        weird = [subprocess.run([sys.executable, tool('check_weird.py'), f], capture_output=True, text=True).stdout for f in (done, out)]
        check('10. no piece of the board joins nothing', all('NO WEIRD THINGS FOUND' in w for w in weird), weird[1][-600:])
        for f in (done, out):
            subprocess.run([sys.executable, tool('check_drc.py'), f, '--quiet', '--json', f + '.json'], capture_output=True)
        kinds = [json.load(open(evidence(f + '.json'), encoding='utf-8'))['by_type'] for f in (done, out)]
        check('1. no violation but that of O, which was there', kinds[0] == kinds[1] == {'length-out-of-range': 1}, f'{kinds}')
        import pull_straight as PS
        rounds, PS.ROUNDS = PS.ROUNDS, 1
        one = read(done)
        PS.pull(one, done, read(given))
        PS.ROUNDS = rounds
        first = ways_of(one)
        check('1. one round leaves lanes in steps', first['L6'][0] <= 2 and first['L1'][0] > 2, f'{[first[n][0] for n in LANES]}')
        for n in ('W', 'G', 'K', 'Z', 'M', 'I', 'H'):
            check(f'2. {n} stays as it is', now[n] == was[n] and was[n][0] > 5, f'{was[n][0]} -> {now[n][0]} corners')
        check('3. B is straight, and locked as it was', now['B'][0] <= 2 and was['B'][3] and now['B'][3], f"{was['B'][0]} -> {now['B'][0]}")
        check('3. D_P and D_N are straight, each by itself', now['D_P'][0] <= 2 and now['D_N'][0] <= 2, f"{was['D_P'][0]} -> {now['D_P'][0]}, {now['D_N'][0]}")
        check('3. O is straight', now['O'][0] <= 2 and not now['O'][3], f"{was['O'][0]} -> {now['O'][0]}")
        far, _said = step(done, os.path.join(td, 'far.kicad_pcb'), '--given', given, '--clearance', '0.3')
        far = ways_of(far)
        check('11. at --clearance 0.3 the lanes a quarter of a millimetre apart stay, a track with room is straight', all(far[n] == was[n] for n in LANES)
              and far['O'][0] <= 2, f"{[far[n][0] for n in LANES]}, {far['O'][0]}")
        alone, _said = step(done, os.path.join(td, 'alone.kicad_pcb'))
        alone = ways_of(alone)
        check('4. without --given B and K stay, G goes', alone['B'] == was['B'] and alone['K'] == was['K'] and alone['G'][0] <= 2)
        rest = lambda f: [l for l in open(f, encoding='utf-8').read().split('\n') if '(segment' not in l]    # noqa: E731
        new = open(out, encoding='utf-8').read()
        k = new.index('\t(segment\n')
        check('5. nothing but tracks changes', [l for l in rest(done) if l.strip()] == [l for l in (new[:k] + ')').split('\n') if '(segment' not in l and l.strip()])
        again, said = step(out, os.path.join(td, 'again.kicad_pcb'), '--given', given)
        check('5. asked again, it changes nothing', ways_of(again) == now and 'in 1 round(s)' in said, said[-300:])
        moved = [f[:-len('.kicad_pcb')] + '_moved.kicad_pcb' for f in (done, given)]
        for f, to in zip((done, given), moved):
            r = subprocess.run([sys.executable, tool('board_frame.py'), f, to, '--shift', '-0.04086', '0.02223'], capture_output=True, text=True)
            check('9. the board moves', r.returncode == 0 and 'shifted by' in r.stdout, (r.stdout + r.stderr)[-300:])
        off, _said = step(moved[0], os.path.join(td, 'off.kicad_pcb'), '--given', moved[1])
        off = {n: (w[0], round(w[1], 3)) for n, w in ways_of(off).items()}
        check('9. moved off round coordinates, every track is pulled as it is on them', off == {n: (w[0], round(w[1], 3)) for n, w in now.items()},
              f'{[(n, off[n], now[n][:2]) for n in now if off[n] != (now[n][0], round(now[n][1], 3))]}')
        import autoroute as AP
        old = {'open': 1, 'drc': 0}
        for why, made, grade, want in (
                ('as good', 'new', {'open': 1, 'drc': 0}, 'new'), ('a net more open', 'new', {'open': 2, 'drc': 0}, 'old'),
                ('a violation more', 'new', {'open': 1, 'drc': 1}, 'old'), ('not graded', 'new', None, 'old'), ('the step failed', None, None, 'old')):
            ended, asked = [], []
            ch = SimpleNamespace(cur=None, given='the given', frame=None, grade=lambda board, before=None, grade=grade: grade, end_step=lambda **kw: ended.append(kw),
                                 run=lambda kind, args, tag, hold=False, made=made: (asked.append((kind, args)), (made, None, None))[1])
            got = AP.pull_straight(ch, {}, 'old', old)
            check(f'6. {why}: {want} ships', got == (want, grade if want == 'new' else old) and len(ended) == 1
                  and asked == [('pull_straight', ['{IN}', '{OUT}', '--given', 'the given'])], f'{got} {asked}')
        check('11. autoroute tells the steps on the finished board its clearance under --board-rules', AP._finish_clearance(
            {'board_rules': True, 'clearance': 0.2}) == ['--clearance', '0.2'] and AP._finish_clearance({'clearance': 0.2}) == [])
        a = AP.analyze(done)
        tags = [r['tag'] for r in AP.plan_steps(a)['steps']]
        check('6. in the plan, before the power tracks', 'straight' in tags and (
            'rails' not in tags or tags.index('straight') < tags.index('rails')) and max(i for i, t in enumerate(tags) if t.startswith('route'))
            < tags.index('straight'), f'{tags}')
        check('6. and where another chain is finished', 'straight' in [r['tag'] for r in AP.plan_steps(a, finish=True)['steps']])
        text = open(out, encoding='utf-8').read()
        g = next(i for i, n in pcb.nets.items() if n.name == 'G')
        hand = os.path.join(td, 'hand.kicad_pcb')
        with open(hand, 'w', encoding='utf-8') as f:
            f.write('\n'.join(l.replace('(layer ', '(locked yes) (layer ', 1) if l.startswith('\t(segment') and f'(net {g})' in l else l
                              for l in text.split('\n')))
        with open(out[:-len('kicad_pcb')] + 'kicad_pro', encoding='utf-8') as f:
            pro = f.read()
        with open(hand[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
            f.write(pro)
        locked = {n for n, w in ways_of(read(hand)).items() if w[3]}
        gone = AP.unlock_lanes(hand, given)
        left = {n for n, w in ways_of(read(hand)).items() if w[3]}
        check("7. the bus step's locks alone come off", locked == {'B', 'K', 'G'} and left == {'K', 'G'} and gone == len(now['B'][4]), f'{locked} -> {left}, {gone}')
        check('7. nothing else changes', ways_of(read(hand)) == {n: (*w[:3], n in ('K', 'G'), w[4]) for n, w in now.items()})
        asked, real = [], AP.subprocess.run
        ch = AP.Chain(done, td)
        ch.child_env()                      # (KiCad's python is looked for once, before the questions are counted)
        ch.check_drc = lambda board: {'violations': 0}
        clean = {'open_nets': []}
        for what, model, kicad, before, want, times in (
                ('KiCad joins it', ['V'], [], clean, [], 2), ('KiCad has it open too', ['V'], ['V'], clean, ['V'], 2),
                ('open before as well', ['V'], [], {'open_nets': ['V']}, ['V'], 1), ('no step that pulls', ['V'], [], None, ['V'], 1),
                ('nothing open', [], [], clean, [], 1), ('no KiCad: the model speaks', ['V'], None, clean, ['V'], 2)):
            asked.clear()

            def run(argv, env=None, model=model, kicad=kicad, **_kw):
                asked.append('KICAD_NO_GRADE_RECONCILE' not in env)
                says = model if not asked[-1] or kicad is None else kicad
                return SimpleNamespace(returncode=0, stdout='AUTOROUTE_OPEN: ' + json.dumps(says) + '\n', stderr='')
            AP.subprocess.run = run
            try:
                got = ch.grade(done, before=before) if before else ch.grade(done)
            finally:
                AP.subprocess.run = real
            check(f'8. {what}', got['open_nets'] == want and got['open'] == len(want) and len(asked) == times and not asked[0], f'{got["open_nets"]} {asked}')
        was = {'open': 0, 'open_nets': [], 'drc': 0}
        a = dict(grounds=['GND'], layers=['F.Cu', 'B.Cu'], layer_costs=[1.0, 1.0], clearance=0.1, track=0.1, via=0.45, drill=0.2, grid=0.1)
        ch.end_step = ch.decide = lambda *_a, **_kw: None
        ch.run = lambda kind, args, tag, hold=False, parent=None: (done, {'rails': ['V'], 'poured': []} if kind == 'supply_blocks' else None, None)
        for what, ship in (('the supplies poured', lambda: AP.lay_supplies(ch, a, 'old', was)), ('pulled straight', lambda: AP.pull_straight(ch, a, 'old', was)),
                           ('the power tracks wide', lambda: AP.finish_rails(ch, a, 'old', was)), ('the ground poured', lambda: AP.pour_ground(ch, a, 'old', was))):
            for kicad, want in (([], (done, [])), (['V'], ('old', []))):
                AP.subprocess.run = lambda argv, env=None, kicad=kicad, **_kw: SimpleNamespace(
                    returncode=0, stderr='', stdout='AUTOROUTE_OPEN: ' + json.dumps(['V'] if 'KICAD_NO_GRADE_RECONCILE' in env else kicad) + '\n')
                try:
                    board, grade = ship()
                finally:
                    AP.subprocess.run = real
                check(f'8. {what}, a net open by our model{" and by KiCad" if kicad else " alone"}: {"the board before ships" if kicad else "it ships"}',
                      (board, grade['open_nets']) == want, f'{board} {grade}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
