#!/usr/bin/env python3
"""The last look at a finished board (pull_straight.py) leaves no square corner that has room for a cut.

  python3 tests/test_no_square_corners.py

Where the whole way across a corner is not free, a track pulled straight kept its two legs at a right angle, some ten a board; the boards
that people draw have hardly any. The board: 60 x 60 mm, 0.2 mm tracks 0.15 mm apart, a pad of another net on the inside of every corner.

1. ONE: its corner is cut by a piece at 45 degrees, as far from it as is clear, and the track is shorter, its ends where they were;
2. BUNDLE: three tracks one round the other are all cut, the inner one first, which makes the room for the next;
   TURN: a track that turns back round a pad 1.2 mm across: each of its two corners takes a third of the leg between them, no right angle is left in two steps;
3. BRANCH: another track of the net ends on one leg 0.1 mm from the corner: the cut goes no farther than that, and the branch still ends on it;
4. VIA: a corner in a via stays;
5. WIDE: where two widths meet, the cut has the wider one and each leg keeps its own; GIVEN: a corner drawn on the board as it was given stays;
6. PAIR: the two tracks of a pair that turn side by side are cut together and run as far apart on the slant as before it; PARTING: where they
   turn away from one another each is cut, no farther from the corner than the two stand apart, and they are no more different in length than
   they were; LEAVE: so is the one that turns away from the other running on, 0.35 mm of a pair that close and 0.6 of one that wide; KINDS:
   where one doubles back and the other turns square, which one length would shorten by 1.4 and by 0.8 of it, they come out no more different;
   on a board with a rule on how much of a pair may run apart (`diff_pair_uncoupled`) those of PARTING and LEAVE stay, that of PAIR goes;
7. nothing comes nearer to anything than is allowed (check_drc), and KiCad, asked by a rule of the board that no corner be sharper than 135
   degrees (`track_angle`), finds the corners of 1, 2 and 6 before and not after (where kicad-cli is installed);
8. a cut opens a straighter way beyond it, which the same look takes: a second look at a routed board (kicad_files) finds none.
"""
import json
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import evidence, tool                                     # noqa: E402
from test_ends_in_the_middle import W, tracks_of, write                  # noqa: E402
from test_pour_last import BAD, N, check, read                           # noqa: E402

RULE = '(version 1)\n(rule "no square corners" (constraint track_angle (min 135)))\n'
TOGETHER = '(rule "together" (constraint diff_pair_uncoupled (max 30mm)))\n'


def corner(net, x, y, leg=10.0, out=0.0, w=W):
    """a track to the right and down, its corner at (X, Y) moved OUT mm outward"""
    a, c, b = (x - leg, y - out), (x + out, y - out), (x + out, y + leg)
    return [(net, 'F.Cu', *a, *c, w), (net, 'F.Cu', *c, *b, w)], [(f'{net}1', *a, net, 'F.Cu', W, W), (f'{net}2', *b, net, 'F.Cu', W, W)]


def square(tracks):
    """how many corners of two tracks are at a right angle or sharper"""
    at = {}
    for layer, a, b in tracks:
        for p, q in ((a, b), (b, a)):
            at.setdefault((layer, p), []).append(math.atan2(q[1] - p[1], q[0] - p[0]))
    return sum(len(a) == 2 and abs(math.pi - abs(a[0] - a[1]) % (2 * math.pi)) > math.radians(80) for a in at.values())


def angles_found(board):
    """{net: how many rows of KiCad's track_angle}, None without a KiCad"""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    out = board[:-10] + '.angles.json'
    subprocess.run([cli, 'pcb', 'drc', '--severity-all', '--format', 'json', '-o', out, board], capture_output=True)
    rows = {}
    with open(out, encoding='utf-8') as f:
        for v in json.load(f)['violations']:
            if v['type'] == 'track_angle':
                net = v['items'][0]['description'].split('[')[1].split(']')[0]
                rows[net] = rows.get(net, 0) + 1
    return rows


def main():
    tracks, pads, given, vias = [], [], [], []

    def add(its, block, on_the_board=False):
        tracks.extend(its[0])
        pads.extend(its[1])
        pads.append((f'X{len(pads)}', *block))
        if on_the_board:
            given.extend(its[0])
    big = lambda x, y, size=8.0: (x - 5, y + 5, 'BLOCK', 'F.Cu', size, size)                                   # noqa: E731
    add(corner('ONE', 15, 5), big(15, 5, 4))
    for k in range(3):
        add(corner(f'B{k}', 15, 25, out=0.35 * k), big(15, 25))
    way = [(22, 44), (22, 52), (23.2, 52), (23.2, 44)]
    add(([('TURN', 'F.Cu', *a, *b, W) for a, b in zip(way, way[1:])], [(f'TURN{i}', *way[-i], 'TURN', 'F.Cu', W, W) for i in (0, 1)]), (22.6, 45.4, 'BLOCK', 'F.Cu', 0.7, 12.0))
    add(corner('BRANCH', 40, 5), big(40, 5))
    tracks.append(('BRANCH', 'F.Cu', 39.9, 5, 39.9, 2, W))
    pads.append(('BR', 39.9, 2, 'BRANCH', 'F.Cu', 0.3, 0.3))
    add(corner('VIA', 40, 25), big(40, 25))
    vias.append(('VIA', 40, 25, 0.3))
    wide = corner('WIDE', 15, 45)
    wide[0][1] = (*wide[0][1][:-1], 0.3)
    add(wide, big(15, 45))
    add(corner('GIVEN', 40, 45), big(40, 45), on_the_board=True)
    add(corner('PAIR_P', 55, 20, 8), big(54, 21, 6))
    add(corner('PAIR_N', 55, 20, 8, out=0.35), ('BLOCK', 58, 2, 'BLOCK', 'F.Cu', 0.4, 0.4)[1:])
    for n, x, way in (('PART_P', 50, -1), ('PART_N', 50.35, 1)):
        a, c, b = (x, 40), (x, 45), (x + 5 * way, 45)
        add(([(n, 'F.Cu', *a, *c, W), (n, 'F.Cu', *c, *b, W)], [(f'{n}1', *a, n, 'F.Cu', W, W), (f'{n}2', *b, n, 'F.Cu', W, W)]), (x + 3 * way, 42, 'BLOCK', 'F.Cu', 4, 4))
    for n, way, block in (('LEAVE_P', [(22, 3), (22, 16)], (2, 58, 0.4, 0.4)), ('LEAVE_N', [(22.35, 3), (22.35, 12), (28, 12)], (4, 58, 0.4, 0.4)),
                          ('WIDER_P', [(17, 32), (17, 43)], (2, 57, 0.4, 0.4)), ('WIDER_N', [(16.4, 32), (16.4, 41), (7, 41)], (4, 57, 0.4, 0.4)),
                          ('KINDS_P', [(20.5, 23.66), (25.37, 28.53), (25.37, 24.63)], (21.4, 32.2, 3.2, 9.6)),
                          ('KINDS_N', [(20.3, 23.955), (25.1225, 28.7775), (23.4, 30.5), (23.4, 38)], (23.75, 28.78, 0.4, 0.4))):
        add(([(n, 'F.Cu', *a, *b, 0.1) for a, b in zip(way, way[1:])], [(f'{n}{i}', *way[-i], n, 'F.Cu', 0.1, 0.1) for i in (0, 1)]), (*block[:2], 'BLOCK', 'F.Cu', *block[2:]))
    with tempfile.TemporaryDirectory(prefix='square_') as td:
        path, was_given, out = (os.path.join(td, f'{n}.kicad_pcb') for n in ('done', 'given', 'out'))
        write(path, pads, tracks, vias)
        write(was_given, pads, given)
        with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
            f.write(RULE)
        r = subprocess.run([sys.executable, tool('pull_straight.py'), path, out, '--given', was_given], capture_output=True, text=True, encoding='utf-8', errors='replace')
        check('the step ends well', r.returncode == 0, (r.stdout + r.stderr)[-800:] if r.returncode else '')
        was, now = tracks_of(read(path)), tracks_of(read(evidence(out, 'the board after the last look')))
        mm = lambda ts: sum(math.dist(a, b) for _l, a, b in ts)                                               # noqa: E731
        ends = lambda ts: {p for p in [q for _l, *ab in ts for q in ab] if [q for _l, *ab in ts for q in ab].count(p) == 1}  # noqa: E731
        check('(each corner is square before)', all(square(was[n]) for n in ('ONE', 'B0', 'B1', 'B2', 'VIA', 'GIVEN')), str({n: square(t) for n, t in was.items()}))
        check('1. a square corner is cut as far as is clear', square(now['ONE']) == 0 and mm(now['ONE']) < mm(was['ONE']) - 1.0 and ends(now['ONE']) == ends(was['ONE']), str(now['ONE']))
        check('2. three tracks one round the other are all cut', all(square(now[f'B{k}']) == 0 and mm(now[f'B{k}']) < mm(was[f'B{k}']) - 0.5 for k in range(3)),
              str([now[f'B{k}'] for k in range(3)]))
        slants = lambda ts: [abs(p[0] - q[0]) for _l, p, q in ts if abs(abs(p[0] - q[0]) - abs(p[1] - q[1])) < 1e-3]     # noqa: E731
        check('2. two corners near each other share the leg between them', square(was['TURN']) == 2 and square(now['TURN']) == 0 and [round(v, 3) for v in slants(now['TURN'])] == [0.4, 0.4]
              and ('F.Cu', (22.4, 52.0), (22.8, 52.0)) in now['TURN'], str(now['TURN']))
        on = min(abs((q[0] - p[0]) * (5 - p[1]) - (q[1] - p[1]) * (39.9 - p[0])) / math.dist(p, q) for _l, p, q in now['BRANCH']
                 if min(p[0], q[0]) - 1e-6 <= 39.9 <= max(p[0], q[0]) + 1e-6 and min(p[1], q[1]) - 1e-6 <= 5 <= max(p[1], q[1]) + 1e-6 and p[0] != q[0])
        check('3. a branch by the corner still ends on its track', on < 1e-3 and square(now['BRANCH']) == 0, str(now['BRANCH']))
        check('4. a corner in a via stays', now['VIA'] == was['VIA'], str(now['VIA']))
        after = read(out)
        wide = sorted((s.width, s.start_y == s.end_y, s.start_x == s.end_x) for s in after.segments if after.nets[s.net_id].name == 'WIDE')
        check('5. where two widths meet the cut has the wider one', square(now['WIDE']) == 0 and wide == [(W, True, False), (0.3, False, False), (0.3, False, True)], str(wide))
        check('5. a corner of the given board stays', now['GIVEN'] == was['GIVEN'], str(now['GIVEN']))
        slant = lambda ts: next(p[0] - p[1] for _l, p, q in ts if abs(abs(p[0] - q[0]) - abs(p[1] - q[1])) < 1e-3)   # noqa: E731
        two = [now['PAIR_P'], now['PAIR_N']]
        check('6. a pair that turns side by side is cut together', [square(t) for t in two] == [0, 0]
              and abs(abs(slant(two[0]) - slant(two[1])) / math.sqrt(2) - 0.35) < 1e-3, str(two))
        two = [now['PART_P'], now['PART_N']]
        check('6. ...and where it parts each is, as far as the two stand apart, as long as each other', [square(t) for t in two] == [0, 0]
              and abs(mm(two[0]) - mm(two[1])) < 2e-3 and [round(max(slants(t)), 3) for t in two] == [0.35, 0.35], str(two))
        check('6. ...one that leaves the other is cut no farther either, of a wider pair as much farther', [square(now[n]) for n in ('LEAVE_N', 'WIDER_N')] == [0, 0]
              and [[round(v, 3) for v in slants(now[n])] for n in ('LEAVE_N', 'WIDER_N')] == [[0.35], [0.6]], f"{now['LEAVE_N']} {now['WIDER_N']}")
        apart = [abs(mm(b['KINDS_P']) - mm(b['KINDS_N'])) for b in (was, now)]
        check('6. ...and corners of two kinds are cut and leave the two as unequal as they were', apart[1] <= apart[0] + 1e-3 and square(now['KINDS_N']) == 0
              and mm(now['KINDS_P']) < mm(was['KINDS_P']) - 0.2, f"{apart[0]:.3f} -> {apart[1]:.3f}, {now['KINDS_P']} {now['KINDS_N']}")
        with open(path[:-3] + 'dru', 'a', encoding='utf-8') as f:
            f.write(TOGETHER)
        ruled = os.path.join(td, 'ruled.kicad_pcb')
        subprocess.run([sys.executable, tool('pull_straight.py'), path, ruled, '--given', was_given], capture_output=True)
        with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
            f.write(RULE)
        its = tracks_of(read(evidence(ruled, 'the board with a rule on the pairs')))
        check('6. ...with a rule on how much may run apart, only side by side', [square(its[n]) for n in ('PAIR_P', 'PAIR_N', 'PART_P', 'PART_N', 'LEAVE_N', 'ONE')] == [0, 0, 1, 1, 1, 0],
              str({n: square(its[n]) for n in ('PAIR_P', 'PAIR_N', 'PART_P', 'PART_N', 'LEAVE_N', 'ONE')}))
        kinds = []
        for f in (path, out):
            subprocess.run([sys.executable, tool('check_drc.py'), f, '--quiet', '--json', f + '.json'], capture_output=True)
            with open(evidence(f + '.json'), encoding='utf-8') as fh:
                kinds.append(json.load(fh)['by_type'])
        check('7. no violation before or after', kinds == [{}, {}], str(kinds))
        found = angles_found(path), angles_found(out)
        if found[0] is None:
            print('     (no kicad-cli here: KiCad is not asked)')
        else:
            check('7. KiCad finds the corners before and not after', all(found[0].get(n) and not found[1].get(n) for n in ('ONE', 'B0', 'B1', 'B2', 'PAIR_P', 'PAIR_N')), str(found))
        its = [os.path.join(ROOT, 'kicad_files', 'routed_output.kicad_pcb'), os.path.join(td, 'once.kicad_pcb'), os.path.join(td, 'twice.kicad_pcb')]
        for a, b in zip(its, its[1:]):
            subprocess.run([sys.executable, tool('pull_straight.py'), a, b], capture_output=True)
        n = [sum(1 for s in read(evidence(f)).segments if s.net_id) for f in its]
        check('8. a second look finds no straighter way', n[0] > n[1] == n[2], f'{n} tracks')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
