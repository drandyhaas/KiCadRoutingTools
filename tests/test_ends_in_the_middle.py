#!/usr/bin/env python3
"""pull_straight.py, the last look at a finished board: every track ends in the middle of the pad or the via it goes to, and no stair is left
where nobody needs the room.

  python3 tests/test_ends_in_the_middle.py

The board: 60 x 60 mm, two copper layers, 0.2 mm tracks 0.15 mm apart. A net for each case, far from the others:

1. LINE: a track that runs at the middle of its pad and stops 0.4 mm short of it, or goes 0.2 mm past, is drawn on to it (cut back): the
   same track, no piece more;
2. SIDE: one that comes in 0.05 mm beside the middle has its corner outside the pad moved instead: as many tracks as before, none in the
   pad; where it has no corner but a via at its other end it stays, 0.05 mm being as good as the middle. BIT: from 0.07 mm it is led on
   by one bit, which lies in the pad or in the via at the other end. BOUND: it stays as well where it ends
   0.005 mm beside it, as far as is in it, wherever the last digit of the number falls;
3. KINK: one that comes in 0.5 mm beside the middle of a large pad is led on in the pad, at 45 degrees; check_weird, which the route step's
   clean-up is measured by, calls nothing of it superfluous;
4. VIA: an end anywhere in a via goes to the via's very middle, however near it was: KiCad's own check of it (ignored in a project
   unless asked for) finds each end before and none after, where there is a KiCad here. Also one a few microns off, on no line at
   45 degrees to it, and a joint of two tracks less than a micron off; and nothing is laid twice, nor taken out and laid again.
   RIM: so does one that touches the via's copper by its side alone, its end just outside of it, though KiCad has nothing against it; and
   where a piece leads such a corner on to the middle already, no clean-up takes the piece out;
5. BRANCH: an end that lies on another track of its net, in the pad, stays. PASS: a track that goes on past a narrow pad in steps, touching it
   at each, is held by it once, at the corner nearest to the middle, and is straight on both sides of that, though a bit leads from there to the middle.
   TWO: so is each of two tracks that end in one pad by themselves, one of them in its middle, the other close to it. LONG: a pad holds what
   touches its copper, not all within the circle round it: the steps 5 mm from the middle of a pad 13 mm long go;
6. POUR: of a net with a pour the bits that lie in a pad whole are taken out; its track on the pour's layer stays as it is, one on the other
   layer is pulled straight; a tail, from a pad's middle to just past its edge, is not led back to the middle, over itself; of two
   ways between one via and one pad that come to be the same, one is left;
7. FIELD: stairs that cross under a chip with pins 0.5 mm apart, on the other side and between its pins, are straight. Where a pin still
   waits for its copper those near it stay, and no others: there is the room for its via;
8. HOLE: a way pulled straight comes no nearer to another net's hole than the project asks, though its copper would let it. BARE: nor
   does one come to lie in an opening of the mask that has no copper of its own, a test point or the rim of an unplated hole. One on the
   copper of a pad of its part is that pad's own, drawn by itself, as key switches have it: a track may go to the middle there;
9. PART: where the ways of a whole run would part another net's pour, those of its parts that do not are taken; the same with that pour on
   both layers, so that what it joins here is joined there as well: no pour is cut in two. NECK: nor by a track that is moved over beside
   itself to the middle of its pad: one along the only way out of a pocket of the pour is led on in the pad instead;
10. the same tracks in another order in the file come out the same, and so do those whose coordinates differ in the last digit of a float, as
   the plugin's do from the file's: the grid lays much exactly at a bound (half a width from a pad, a clearance from a keep-out). Asked of
   the boards of this test and of one with tracks here and there on a grid of 0.05 mm (GRID);
11. BENDS: of two ways as long the one that turns less sharply into the track beside it. THROUGH: a piece that runs through a pad's middle from
   a track on either side leads both to it, as two pieces that meet there do, and nothing calls it superfluous. BY: nor two bits from the side of
   a track that goes by a via to the via's middle, the corner between them in the via's copper: one pass laid the last of them, another took it;
12. CLOSED: a net that a descent of the run closed nearer than the run's clearance (fab_tiers.closed_nearer) is pulled straight where its
    track stands so already, at the clearance it was closed at; where it stands as far off as the run asks, it stays there. Without the
    record neither moves;
13. ODD: a last bit at an odd angle that ends in a via beside its middle, where no other track of its layer ends, goes there at 45 degrees;
14. LAID: what the look has laid to end a track in the middle it does not take away again as superfluous, whatever its shape: one from a corner
   that lies just on the pad's edge, in a pad another track holds; and it comes to rest, in as many passes as change something. RIM BIT: a bit whose
   two ends touch one via and that touches nothing else of its net goes, and is not led to that via's middle, a piece more each time; nor
   does a pad on another layer, with that via in it, hold it.
"""
import json
import math
import os
import random
import re
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402
from test_pour_last import BAD, N, check, read, writer                   # noqa: E402

W = 0.2


def stair(x, y, steps, cell=0.05):
    """a one-cell staircase down to the right: STEPS times a diagonal and a step down"""
    pts = [(x, y)]
    for _ in range(steps):
        x, y = x + cell, y + cell
        pts.append((round(x, 4), round(y, 4)))
        y += cell
        pts.append((round(x, 4), round(y, 4)))
    return pts


def write(path, pads, tracks, vias=(), zones=(), rules=None, shuffle=None):
    writer()(path, pads, list(zones), w=60, h=60, tracks=tracks)
    text = open(path, encoding='utf-8').read()
    ids = {x.name: i for i, x in read(path).nets.items()}
    end = text.rstrip().rindex(')')
    text = text[:end] + ''.join(
        f'\t(via (at {x} {y}) (size 0.6) (drill {d}) (layers "F.Cu" "B.Cu") (net {ids[n]}) (uuid "00000000-0000-0000-0000-{k:012d}"))\n'
        for k, (n, x, y, d) in enumerate(vias)) + ')\n'
    if shuffle is not None:
        lines = text.split('\n')
        at = [i for i, l in enumerate(lines) if l.startswith('\t(segment')]
        its = [lines[i] for i in at]
        random.Random(shuffle).shuffle(its)
        for i, l in zip(at, its):
            lines[i] = l
        text = '\n'.join(lines)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.15, 'track_width': W, 'via_diameter': 0.6, 'via_drill': 0.3}]},
                   'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_copper_edge_clearance': 0.2, **(rules or {})},
                                                 'rule_severities': {'track_not_centered_on_via': 'error'}}}}, f)
    return path


def step(src, dst):
    r = subprocess.run([sys.executable, tool('pull_straight.py'), src, dst], capture_output=True, text=True, encoding='utf-8', errors='replace')
    check('the step ends well', r.returncode == 0, '' if r.returncode == 0 else (r.stdout + r.stderr)[-800:])
    return tracks_of(read(evidence(dst, 'the board after the last look')))


def tracks_of(pcb):
    """{net: [(layer, end, end), ..]}"""
    out = {}
    for s in pcb.segments:
        a, b = sorted(((round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4))))
        out.setdefault(pcb.nets[s.net_id].name, []).append((s.layer, a, b))
    return {n: sorted(ts) for n, ts in out.items()}


def ends_at(tracks, x, y, near=1e-3):
    return sum(math.dist(p, (x, y)) <= near for _l, *ps in tracks for p in ps)


def off_vias(path):
    """how many ends KiCad finds beside their via's middle, None without a KiCad"""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    out = path + '.drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--severity-error', '--format', 'json', '-o', out, path], capture_output=True)
    if not os.path.isfile(out):
        return None
    return sum(v['type'] == 'track_not_centered_on_via' for v in json.load(open(out, encoding='utf-8'))['violations'])


def ends(td):
    pads, tracks, vias, run = [], [], [], lambda n, *pts, layer='F.Cu': [(n, layer, *a, *b, W) for a, b in zip(pts, pts[1:])]
    far = lambda n, x, y: pads.append((f'{n}z', x, y, n, 'F.Cu', 0.4, 0.4))                                  # noqa: E731
    pads += [('L1', 5, 5, 'LINE', 'F.Cu', 1.4, 0.6), ('L2', 5, 8, 'PAST', 'F.Cu', 1.4, 0.6)]
    tracks += run('LINE', (5.4, 5), (10, 5)) + run('PAST', (4.8, 8), (10, 8))
    far('LINE', 10, 5), far('PAST', 10, 8)
    pads += [('S1', 5, 12, 'SIDE', 'F.Cu', 1.4, 0.6), ('S2', 5, 16, 'FLAT', 'F.Cu', 1.4, 0.6)]
    tracks += run('SIDE', (5, 12.05), (8, 12.05), (10, 14.05)) + run('FLAT', (5, 16.05), (9, 16.05)) + run('FLAT', (9, 16.05), (9, 18), layer='B.Cu')
    far('SIDE', 10, 14.05)
    vias += [('FLAT', 9, 16.05, 0.3), ('FLAT', 9, 18, 0.3)]
    pads.append(('S3', 11, 18, 'FLAT', 'F.Cu', 0.6, 0.6))
    tracks += run('FLAT', (9, 18), (11, 18))
    pads += [('N1', 20, 12, 'BIT', 'F.Cu', 1.4, 0.6), ('N2', 26, 14, 'BIT', 'F.Cu', 0.6, 0.6)]
    vias += [('BIT', 24, 12.07, 0.3), ('BIT', 24, 14, 0.3)]
    tracks += run('BIT', (20, 12.07), (24, 12.07)) + run('BIT', (24, 12.07), (24, 14), layer='B.Cu') + run('BIT', (24, 14), (26, 14))
    pads.append(('K1', 5, 22, 'KINK', 'F.Cu', 2.4, 2.4))
    tracks += run('KINK', (4.4, 21.5), (9, 21.5))
    vias.append(('KINK', 9, 21.5, 0.3))
    tracks += run('KINK', (9, 21.5), (9, 24), layer='B.Cu')
    vias.append(('KINK', 9, 24, 0.3))
    pads.append(('K2', 11, 24, 'KINK', 'F.Cu', 0.6, 0.6))
    tracks += run('KINK', (9, 24), (11, 24))
    for k, (dx, dy) in enumerate(((0.2, 0.0), (0.1, 0.15), (0.0, -0.03), (0.0004, 0.0))):
        n, y = f'V{k}', 28 + 2 * k
        vias.append((n, 6, y, 0.3))
        tracks += run(n, (6 + dx, y + dy), (9, y + dy), (9.5, y + dy + 0.5), (15, y + dy + 0.5)) + run(n, (6, y), (3, y), layer='B.Cu')
        pads += [(f'{n}y', 3, y, n, 'th', 0.8, 0.8), (f'{n}z', 15, y + dy + 0.5, n, 'F.Cu', 0.6, 0.6)]
    vias += [('V4', 6, 36.0004, 0.3), ('V5', 6, 38.0004, 0.3)]
    tracks += run('V4', (5.995, 35.995), (12, 35.995)) + run('V5', (6, 38), (12, 38)) + run('V5', (6, 38), (6, 41))
    far('V4', 12, 35.995), far('V5', 12, 38), far('V5', 6, 41)
    for n, y in (('V4', 36.0004), ('V5', 38.0004)):
        tracks += run(n, (6, y), (3, y), layer='B.Cu')
        pads.append((f'{n}y', 3, y, n, 'th', 0.8, 0.8))
    for k, (d, more) in enumerate(((0.22, ()), (0.25, ()), (0.22, ((24, 36),)))):
        n, y = f'RIM{k}', 32 + 2 * k
        vias.append((n, 24, y, 0.3))
        tracks += run(n, *more, (24 + d, y + d), (30, y + d)) + run(n, (24, y), (20, y), layer='B.Cu')
        pads.append((f'{n}y', 20, y, n, 'th', 0.8, 0.8))
        far(n, 30, y + d)
    pads += [('B1', 25, 5, 'BRANCH', 'F.Cu', 1.4, 0.6), ('B2', 30, 5, 'BRANCH', 'F.Cu', 0.6, 0.6), ('B3', 25.3, 9, 'BRANCH', 'F.Cu', 0.6, 0.6)]
    tracks += run('BRANCH', (25, 5), (30, 5)) + run('BRANCH', (25.3, 5), (25.3, 9))
    pads += [('T1', 40, 12, 'TAIL', 'F.Cu', 1.4, 0.4), ('T2', 36, 12.06, 'TAIL', 'F.Cu', 0.6, 0.6)]
    tracks += run('TAIL', (36, 12.06), (39.6, 12.06)) + run('TAIL', (40, 12), (40.75, 12))
    pads.append(('D1', 40, 39.305, 'BOUND', 'F.Cu', 0.6, 1.4))
    tracks += run('BOUND', (40, 39.3), (39.3, 40), (39.3, 43))
    far('BOUND', 39.3, 43)
    past = [(38.25, 19.12), (39.4, 19.12), (39.8, 19.52), (39.8, 19.62), (39.85, 19.67), (39.85, 19.87), (40, 20.02), (40.15, 20.17), (40.15, 20.42), (40.9, 21.17)]
    pads += [('Pm', 40, 20, 'PASS', 'F.Cu', 0.3, 0.65), ('Pa', *past[0], 'PASS', 'F.Cu', 0.4, 0.4), ('Pb', *past[-1], 'PASS', 'F.Cu', 0.4, 0.4)]
    tracks += [('PASS', 'F.Cu', *a, *b, 0.3) for a, b in [*zip(past, past[1:]), ((40, 20), (40, 20.02))]]
    steps = [(46, 52), (46, 48), (46.1, 47.9), (47.1, 47.9), (47.2, 47.8), (47.3, 47.8), (47.4, 47.7), (47.5, 47.7), (50, 45.2), (56, 45.2)]
    pads += [('Ga', *steps[0], 'LONG', 'F.Cu', 13, 0.5), ('Gb', *steps[-1], 'LONG', 'F.Cu', 0.4, 0.4), ('Gc', 51.6, 50, 'BESIDE', 'F.Cu', 10.4, 3.0)]
    tracks += run('LONG', *steps)
    pads += [('Wa', 50, 30, 'TWO', 'F.Cu', 0.4, 1.4), ('Wb', 50, 33, 'TWO', 'F.Cu', 0.4, 0.4), ('Wc', 51.5, 27.9, 'TWO', 'F.Cu', 0.4, 0.4)]
    tracks += run('TWO', (50, 30), (50, 33)) + run('TWO', (51.5, 27.9), (50.35, 29.05), (50.35, 29.55), (50.25, 29.65), (50.25, 29.7), (50, 29.95))
    path = write(os.path.join(td, 'ends.kicad_pcb'), pads, tracks, vias)
    was, now = tracks_of(read(path)), step(path, os.path.join(td, 'ends_out.kicad_pcb'))
    check('1. a track that stops short of the middle is drawn on to it', now['LINE'] == [('F.Cu', (5.0, 5.0), (10.0, 5.0))], f"{now['LINE']}")
    check('1. one that goes past it is cut back', now['PAST'] == [('F.Cu', (5.0, 8.0), (10.0, 8.0))], f"{now['PAST']}")
    check('2. a track beside the middle: its corner moves, no piece more', len(now['SIDE']) == 2 and ends_at(now['SIDE'], 5, 12) == 1
          and all(max(abs(p[0] - 5), abs(p[1] - 12)) > 0.6 for _l, *ps in now['SIDE'] for p in ps if math.dist(p, (5, 12)) > 1e-3), f"{now['SIDE']}")
    check('2. as near as 0.05 mm, and no corner to move: it stays', now['FLAT'] == was['FLAT'], f"{now['FLAT']}")
    check('2. from 0.07 mm it is led on, by one bit in the pad or in the via', ends_at(now['BIT'], 20, 12) == 1 and len(now['BIT']) == len(was['BIT']) + 1
          and all(abs(p[0] - 20) < 0.6 or math.dist(p, (24, 12.07)) <= 0.15 for l, *ps in now['BIT'] for p in ps if l == 'F.Cu' and p[1] < 13), f"{now['BIT']}")
    check('2. 0.005 mm beside the middle is in it', math.dist((40, 39.3), (40, 39.305)) > 0.005 and now['BOUND'] == was['BOUND'], f"{now['BOUND']}")
    check('2. a tail beyond the middle is not led back to it', ends_at(now['TAIL'], 40.75, 12) <= 1, f"{now['TAIL']}")
    check('3. an end far off is led on in the pad', ends_at(now['KINK'], 5, 22) == 1 and len(now['KINK']) == len(was['KINK']) + 1, f"{now['KINK']}")
    odd = [t for ts in now.values() for t in ts if min(abs(t[1][0] - t[2][0]), abs(t[1][1] - t[2][1]), abs(abs(t[1][0] - t[2][0]) - abs(t[1][1] - t[2][1]))) > 2.1e-3]
    check('3. every track at 0, 45 or 90 degrees', not odd, f'{odd}')
    weird = subprocess.run([sys.executable, tool('check_weird.py'), os.path.join(td, 'ends_out.kicad_pcb')], capture_output=True, text=True).stdout
    check('3. check_weird calls nothing superfluous', 'NO WEIRD THINGS FOUND' in weird, weird[-600:])
    for k in range(4):
        y = 28 + 2 * k
        check(f'4. V{k} ends in the very middle of its via', ends_at(now[f'V{k}'], 6, y, 1e-6) == 2, f"{now[f'V{k}']}")
    a, b = off_vias(path), off_vias(os.path.join(td, 'ends_out.kicad_pcb'))
    if a is None:
        print('     (no kicad-cli here: KiCad is not asked)')
    else:
        check("4. KiCad's own check", (a, b) == (7, 0), f'{a} -> {b}')
    for k in range(3):
        check(f'4. RIM{k} ends in the middle of its via on both sides', ends_at(now[f'RIM{k}'], 24, 32 + 2 * k, 1e-6) == 2, f"{now[f'RIM{k}']}")
    for n, y in (('V4', 36.0004), ('V5', 38.0004)):
        check(f'4. {n}, some microns off: all its tracks end there, each once', ends_at(now[n], 6, y, 1e-5) == len(was[n]) and len(set(now[n])) == len(now[n]), f'{now[n]}')
    import pull_straight as PS
    pcb, laid, real = read(path), [], PS.to_middles
    PS.to_middles = lambda *a, **k: laid.append(real(*a, **k)) or laid[-1]
    try:
        PS.pull(pcb, path)
    finally:
        PS.to_middles = real
    check('4. led there once, not taken out and led again', sum(map(len, laid[:2])) > 8 and not any(laid[2:]), f'{laid}')
    check('5. a pad holds a track that goes on past it once', len(was['PASS']) == 10 and len(now['PASS']) <= 6 and ends_at(now['PASS'], 40, 20.02) >= 2, f"{len(was['PASS'])} -> {now['PASS']}")
    check('5. each of two tracks that end in one pad is held there once', len(was['TWO']) == 6 and len(now['TWO']) <= 3 and ends_at(now['TWO'], 50, 30) == 1, f"{now['TWO']}")
    check('5. steps near a long pad that do not touch it go', len(was['LONG']) == 9 and len(now['LONG']) == 3 and ends_at(now['LONG'], 46, 52) == 1, f"{len(was['LONG'])} -> {now['LONG']}")
    check('5. an end on another track of its net stays', ends_at(now['BRANCH'], 25.3, 5) >= 1 and ends_at(now['BRANCH'], 25, 5) == 1, f"{now['BRANCH']}")


def pour(td):
    pads = [('P1', 10, 10, 'G', 'F.Cu', 0.8, 0.8), ('P2', 20, 10, 'G', 'F.Cu', 0.8, 0.8), ('P3', 40, 10, 'G', 'F.Cu', 0.8, 0.8)]
    s, t = stair(30, 20, 20), stair(30, 40, 20)
    pads += [('P4', *s[0], 'G', 'F.Cu', 0.2, 0.2), ('P5', *s[-1], 'G', 'F.Cu', 0.2, 0.2)]
    tracks = [('G', 'F.Cu', 10, 10, 10.06, 10.06, W), ('G', 'F.Cu', 20, 10, 20.06, 10, W)]
    tracks += [('G', 'F.Cu', *a, *b, W) for a, b in zip(s, s[1:])] + [('G', 'B.Cu', *a, *b, W) for a, b in zip(t, t[1:])]
    vias = [('G', 10.06, 10.06, 0.3), ('G', 20.06, 10, 0.3), ('G', 40, 10, 0.3), ('G', *s[0], 0.3), ('G', *t[0], 0.3), ('G', *t[-1], 0.3)]
    pads.append(('P6', 50, 30, 'G', 'F.Cu', 0.3, 1.4))
    tracks.append(('G', 'F.Cu', 50, 30, 50, 30.75, W))
    pads.append(('P7', 50, 45, 'G', 'F.Cu', 0.8, 0.8))
    vias.append(('G', 50, 40, 0.3))
    for x in (49.7, 50.3):
        tracks += [('G', 'F.Cu', *a, *b, W) for a, b in (((50, 40), (x, 40.3)), ((x, 40.3), (x, 44.7)), ((x, 44.7), (50, 45)))]
    path = write(os.path.join(td, 'pour.kicad_pcb'), pads, tracks, vias, [('G', 'B.Cu', [(1, 1), (59, 1), (59, 59), (1, 59)])])
    was, now = tracks_of(read(path))['G'], step(path, os.path.join(td, 'pour_out.kicad_pcb'))['G']
    check('6. the bits between a pad and the via in it are gone', not any(l == 'F.Cu' and p[1] < 11 for l, p, _q in now) and sum(p[1] < 11 for _l, p, _q in was) == 2, f'{now[:4]}')
    check("6. a stair on the pour's own layer stays", [t for t in now if t[0] == 'B.Cu'] == [t for t in was if t[0] == 'B.Cu'])
    check('6. one on the other layer is straight', len([t for t in now if t[0] == 'F.Cu' and t[1][0] < 45]) <= 3, f"{len([t for t in now if t[0] == 'F.Cu'])}")
    check('6. two ways that come to be the same are one', [t for t in now if t[0] == 'F.Cu' and t[1][1] > 39.9 and t[1][0] > 45] == [('F.Cu', (50.0, 40.0), (50.0, 45.0))],
          f'{[t for t in now if t[1][1] > 39.9 and t[1][0] > 45]}')
    check('6. a tail out of a pad does not go back over itself', ends_at([t for t in now if t[1][0] > 45], 50, 30) <= 1, f'{[t for t in now if t[1][0] > 45 and t[1][1] < 35]}')


def field(td):
    """a chip of 48 pins, 0.5 mm apart, its rows 5 mm from its middle (30, 30); one track to each pin but, in the second board, to one"""
    def board(name, bare):
        pads, tracks, u = [], [], 0
        for k in range(12):
            o = -2.75 + 0.5 * k
            for x, y, sx, sy, ox, oy in ((o, -5, 0.25, 1.4, 0, -1), (o, 5, 0.25, 1.4, 0, 1), (-5, o, 1.4, 0.25, -1, 0), (5, o, 1.4, 0.25, 1, 0)):
                u += 1
                n, px, py, qx, qy = f'N{u}', 30 + x, 30 + y, 30 + x + 9 * ox, 30 + y + 9 * oy
                pads += [(f'U1.{u}', px, py, n, 'F.Cu', sx, sy), (f'R{u}', qx, qy, n, 'F.Cu', 0.25, 0.25)]
                if n != bare:
                    tracks.append((n, 'F.Cu', px, py, qx, qy, 0.15))
        # (one part: the writer makes a part of each pad)
        ways = {'MID': stair(29.5, 28, 24), 'PIN': stair(28.5, 22.8, 24)}
        for n, pts in ways.items():
            pads += [(f'{n}{e}', *p, n, 'th', 0.4, 0.4) for e, p in (('a', pts[0]), ('b', pts[-1]))]
            tracks += [(n, 'B.Cu', *a, *b, W) for a, b in zip(pts, pts[1:])]
        path = write(os.path.join(td, name + '.kicad_pcb'), pads, tracks)
        text = open(path, encoding='utf-8').read()
        with open(path, 'w', encoding='utf-8') as f:
            f.write(one_part(text, 'U1.'))
        return path
    path = board('field', None)
    pcb = read(path)
    from pcb_modification import pad_field_is_corridor
    check('7. (the chip is one part, with pins that stand in a field)', len(pcb.footprints['U1'].pads) == 48 and pad_field_is_corridor(pcb.footprints['U1'], W, 0.15))
    now = step(path, os.path.join(td, 'field_out.kicad_pcb'))
    check('7. every pin has its track: both stairs are straight', len(now['MID']) <= 2 and len(now['PIN']) <= 2, f"{len(now['MID'])} {len(now['PIN'])}")
    bare = next(p.net_name for p in pcb.footprints['U1'].pads if math.dist((p.global_x, p.global_y), (29.25, 25)) < 0.01)
    now = step(board('waits', bare), os.path.join(td, 'waits_out.kicad_pcb'))
    check('7. a pin waits: the stair by it stays, the other is straight', len(now['MID']) <= 2 and len(now['PIN']) >= 24, f"{len(now['MID'])} {len(now['PIN'])}")


def one_part(text, prefix):
    """TEXT with the parts whose reference begins with PREFIX, a pad each, put together as one part at the origin"""
    out, pads, i = [], [], 0
    for m in list(re.finditer(r'\n\t\(footprint ', text)):
        k, depth = m.start() + 1, 0
        for j in range(k, len(text)):
            depth += (text[j] == '(') - (text[j] == ')')
            if text[j] == ')' and not depth:
                break
        block = text[k:j + 1]
        if f'"Reference" "{prefix}' not in block:
            continue
        x, y = map(float, re.search(r'\(at ([-\d.]+) ([-\d.]+)', block).groups())
        p = block[block.index('(pad '):block.rindex(')')].rstrip()
        px, py = map(float, re.search(r'\(at ([-\d.]+) ([-\d.]+)', p).groups())
        num = re.search(r'"Reference" "' + re.escape(prefix) + r'(\w+)"', block)[1]
        p = re.sub(r'\(pad "[^"]*"', f'(pad "{num}"', p, count=1)
        pads.append(re.sub(r'\(at [-\d.]+ [-\d.]+', f'(at {x + px:g} {y + py:g}', p, count=1))
        out.append(text[i:k])
        i = j + 1
    part = ('\t(footprint "synth:QFP" (layer "F.Cu") (uuid "00000000-0000-4000-8000-00000000abcd") (at 0 0)\n\t\t(property "Reference" "U1" (at 30 30 0) (layer "F.SilkS")'
            ' (uuid "00000000-0000-4000-8000-00000000abce") (effects (font (size 1 1) (thickness 0.15))))\n\t\t' + '\n\t\t'.join(pads) + '\n\t)')
    return out[0] + part + ''.join(out[1:]) + text[i:]


def hole_and_part(td):
    # HOLE: a stair past another net's via with a narrow ring. Its straight way has 0.16 mm to the ring, 0.21 to the hole
    s = [(10, 10), (13, 10), (13.4, 10.4), (17, 10.4), (17.4, 10), (20, 10)]
    pads = [('H1', *s[0], 'H', 'F.Cu', 0.4, 0.4), ('H2', *s[-1], 'H', 'F.Cu', 0.4, 0.4), ('O1', 15, 5, 'O', 'F.Cu', 0.6, 0.6)]
    tracks = [('H', 'F.Cu', *a, *b, W) for a, b in zip(s, s[1:])] + [('O', 'F.Cu', 15, 5, 15, 9.44, W)]
    for least, straight in ((0.2, True), (0.25, False)):
        path = write(os.path.join(td, f'hole{least}.kicad_pcb'), pads, tracks, [('O', 15, 9.44, 0.5)], rules={'min_hole_clearance': least})
        now = step(path, os.path.join(td, f'hole{least}_out.kicad_pcb'))['H']
        check(f'8. copper {least} mm off a hole: the straight way with 0.21 is {"taken" if straight else "left"}', (len(now) == 1) == straight, f'{now}')


    for bare in (None, 'test point', 'unplated hole'):
        path = write(os.path.join(td, f'bare{bare}.kicad_pcb'), pads[:2], [('H', 'F.Cu', *a, *b, W) for a, b in zip(s, s[1:])])
        if bare:
            y, pad = (9.9, 'smd circle (at 0 0) (size 0.762 0.762) (layers "F.Mask")') if bare == 'test point' else (
                9.4, 'np_thru_hole circle (at 0 0) (size 1.2 1.2) (drill 0.3) (layers "*.Cu" "*.Mask")')
            text = open(path, encoding='utf-8').read().rstrip()
            with open(path, 'w', encoding='utf-8') as f:
                f.write(text[:-1] + '\t(footprint "synth:TP" (layer "F.Cu") (uuid "00000000-0000-4000-8000-00000000ab01") ' f'(at 15 {y})\n\t\t' '(property "Reference" "TP1" (at 0 0 0)'
                        ' (layer "F.SilkS") (uuid "00000000-0000-4000-8000-00000000ab02") (effects (font (size 1 1) (thickness 0.15))))\n\t\t'
                        f'(pad "" {pad} (uuid "00000000-0000-4000-8000-00000000ab03"))\n\t)\n)\n')
        now = step(path, os.path.join(td, f'bare{bare}_out.kicad_pcb'))['H']
        check(f'8. a bare opening of the mask: {bare}', (len(now) > 1) == bool(bare) and (not bare or min(
            max(p[1] for p in q[1:]) for q in now if q[1][0] < 14.9 and q[2][0] > 15.1) > 10.38), f'{now}')
    from copy import copy
    from pcb_modification import bare_openings
    pcb, found = read(os.path.join(td, 'baretest point.kicad_pcb')), []
    pads_, ring = pcb.footprints['TP1'].pads, copy(pcb.footprints['TP1'].pads[0])
    ring.layers, ring.pad_type, ring.drill = ['*.Cu', 'B.Mask'], 'thru_hole', 0.3
    for size in (0, 0.6, 2.5):
        ring.size_x = ring.size_y = size
        pads_[1:] = [ring] if size else []
        found.append(len(bare_openings(pcb)))
    check("8. an opening on the copper of a pad of its part is that pad's own", found == [1, 1, 0], f'{found}')
    import pour_guard
    ring.global_x, (drawn, shape) = ring.global_x + 6, ([], pour_guard._pad_shape)
    pads_[1:] = [ring]
    pour_guard._pad_shape = lambda q, *more: drawn.append(q) or shape(q, *more)
    try:
        found = bare_openings(pcb)
    finally:
        pour_guard._pad_shape = shape
    check('8. of a pad of the part too far off to hold it no outline is drawn', len(found) == 1 and len(drawn) == 1 and drawn[0] is pads_[0], f'{len(found)} {len(drawn)}')
    # PART: a way past the mouth of a pocket, whose via hangs on another net's pour through that mouth alone; steps of 0.05 mm before and after it
    jogs = lambda x, n: [(round(x + 0.5 * k + d, 4), 29.5 + 0.05 * ((k + (d > 0)) % 2)) for k in range(n) for d in (0, 0.45)]       # noqa: E731
    pts = [(5, 29.5), *jogs(6, 24), (25, 29.5), (26, 28.5), (34, 28.5), (35, 29.5), *jogs(38, 24), (55, 29.5)]
    pads = [('Ta', *pts[0], 'T', 'B.Cu', 0.4, 0.4), ('Tb', *pts[-1], 'T', 'B.Cu', 0.4, 0.4), ('G1', 10, 50, 'G', 'th', 1.0, 1.0), ('G2', 30, 31, 'G', 'F.Cu', 0.8, 0.8)]
    pads += [('W1', 29.2, 31, 'WALL', 'B.Cu', 0.4, 2.4), ('W2', 30.8, 31, 'WALL', 'B.Cu', 0.4, 2.4), ('W3', 30, 32.4, 'WALL', 'B.Cu', 2.0, 0.4)]
    whole = [(1, 1), (59, 1), (59, 59), (1, 59)]
    for name, layers in ('part', ('B.Cu',)), ('part, the pour on both layers', ('B.Cu', 'F.Cu')):
        path = write(os.path.join(td, name + '.kicad_pcb'), pads, [('T', 'B.Cu', *a, *b, W) for a, b in zip(pts, pts[1:])], [('G', 30, 31, 0.3)], [('G', q, whole) for q in layers])
        now = step(path, os.path.join(td, name + '_out.kicad_pcb'))['T']
        check(f'9. {name}: the way past the mouth stays off it, the steps on both sides are gone, what lies in one line is one track',
              now == [('B.Cu', (5.0, 29.5), (6.0, 28.5)), ('B.Cu', (6.0, 28.5), (54.0, 28.5)), ('B.Cu', (54.0, 28.5), (55.0, 29.5))], f'{len(pts) - 1} -> {len(now)}: {now}')
    # NECK: a pocket with a via of the pour, open downwards, 0.3 mm above a track that ends 0.2 mm below its pad's middle
    pts = [(10, 15.2), (14, 19.2), (24, 19.2)]
    pads = [('Ma', *pts[0], 'M', 'B.Cu', 0.4, 0.4), ('Mb', 24, 19, 'M', 'B.Cu', 0.8, 0.8), ('G1', 10, 50, 'G', 'th', 1.0, 1.0), ('G2', 19, 17.3, 'G', 'F.Cu', 0.8, 0.8)]
    walls = [('W1', 17.8, 17.5, 'WALL', 'B.Cu', 0.4, 2.0), ('W2', 20.2, 17.5, 'WALL', 'B.Cu', 0.4, 2.0), ('W3', 19, 16.4, 'WALL', 'B.Cu', 2.8, 0.4)]
    for name, more, y in ('no pocket', [], 19), ('a pocket', walls, 19.2):
        path = write(os.path.join(td, name + '.kicad_pcb'), pads + more, [('M', 'B.Cu', *a, *b, W) for a, b in zip(pts, pts[1:])], [('G', 19, 17.3, 0.3)], [('G', 'B.Cu', whole), ('G', 'F.Cu', whole)])
        now = step(path, os.path.join(td, name + '_out.kicad_pcb'))['M']
        check(f'9. {name} beside a track that is moved over', any(q[1][1] == q[2][1] == y and q[1][0] < 16 and q[2][0] > 22 for q in now) and ends_at(now, 24, 19), f'{now}')


def last_digit(td):
    """every board of this test once more, with 1e-12 mm added to or taken from each coordinate, the same for the same number"""
    import contextlib
    import io
    import pull_straight as PS
    r, pads, tracks, vias = random.Random(5), [], [], []
    for k in range(64):
        x, y = 4 + 7 * (k % 8) + 0.05 * r.randrange(20), 4 + 7 * (k // 8) + 0.05 * r.randrange(20)
        for m in range(3):                      # (three nets a cell, each a walk of 4 to 12 legs, some of them through a pad or a via of their own)
            n, pts = f'G{k}{m}', [(round(x + 0.35 * m, 4), round(y + 0.05 * r.randrange(8), 4))]
            for _ in range(r.randrange(4, 13)):
                (dx, dy), mm = r.choice(((1, 0), (1, 1), (0, 1), (1, -1), (1, 0), (1, 1))), 0.05 * r.randrange(1, 8)
                pts.append((round(pts[-1][0] + dx * mm, 4), round(pts[-1][1] + dy * mm, 4)))
            tracks += [(n, 'F.Cu', *a, *b, r.choice((0.1, 0.2))) for a, b in zip(pts, pts[1:])]
            for e, q in enumerate((pts[0], pts[len(pts) // 2], pts[-1])):
                if e != 1 or r.random() < 0.5:
                    pads.append((f'{n}{e}', q[0] + 0.05 * r.randrange(-1, 2), q[1] + 0.05 * r.randrange(-2, 3), n, 'F.Cu', r.choice((0.3, 0.5)), r.choice((0.3, 0.7))))
            if r.random() < 0.3:
                vias.append((n, *r.choice(pts[1:-1]), 0.3))
    write(os.path.join(td, 'grid.kicad_pcb'), pads, tracks, vias)
    for name in ('ends', 'pour', 'field', 'waits', 'part', 'hole0.2', 'order0', 'grid'):
        path, got = os.path.join(td, name + '.kicad_pcb'), []
        for seed in range(4):
            pcb, r, memo = read(path), random.Random(seed), {}
            hair = lambda v: memo.setdefault(v, v + r.choice((-1, 1)) * 1e-12) if seed else v               # noqa: E731
            for s in pcb.segments:
                s.start_x, s.start_y, s.end_x, s.end_y = map(hair, (s.start_x, s.start_y, s.end_x, s.end_y))
            for v in pcb.vias:
                v.x, v.y = hair(v.x), hair(v.y)
            for q in [q for f in pcb.footprints.values() for q in f.pads]:
                q.global_x, q.global_y = hair(q.global_x), hair(q.global_y)
            with contextlib.redirect_stdout(io.StringIO()):
                PS.pull(pcb, path)
            for s in pcb.segments:
                s.start_x, s.start_y, s.end_x, s.end_y = (round(v + 3e-6, 4) for v in (s.start_x, s.start_y, s.end_x, s.end_y))
            got.append(tracks_of(pcb))
        check(f'10. {name}: whatever the last digits', all(g == got[0] for g in got), f'{[{n: t for n, t in g.items() if t != got[0].get(n)} for g in got[1:]]}'[:600])


def closed_nearer(td):
    """two tracks beside a pad of another net each, the one 0.1 to 0.15 mm off it in steps, the other 0.2 mm in a bow, where the straight way has 0.1"""
    import fab_tiers
    import pull_straight as PS
    from kicad_parser import Segment
    from pcb_modification import octolinear_ways
    line, on = [(0, 0), (0.27, 0), (0.27, -0.28), (0.4, -0.41)], (4, -0.41)
    ways = [octolinear_ways(line, lambda *_a: True, to_the_nm=True, beyond=(None, q)) for q in (on, None)]
    check('11. not square into the track that goes on', ways == [{0: (3, [(0, 0), (0, -0.01), (0.4, -0.41)], ways[0][0][2])}, {0: (3, [(0, 0), (0.4, -0.4), (0.4, -0.41)], ways[0][0][2])}], f'{ways}')
    its = [Segment(*a, *b, W, 'F.Cu', 1) for a, b in zip([*line, on], [*line[1:], on])][:4]
    (_gone, new), = PS._alone(('F.Cu', W, [*line, on], [[s] for s in its]), {id(its[3])}, 1, NS(clears=lambda *_a, **_k: True, config=NS()), lambda *_a: True)
    check("11. nor a pair's one track where it comes to run beside the other", [(s.end_x, s.end_y) for s in new] == [(0, -0.01), (0.4, -0.41)], f'{new}')
    from pcb_modification import pieces_to_middles
    from synth import make_pad
    thru = [(8, 11), (9.6, 9.4 + 0.6), (10.4, 10), (12, 11.6)]
    segs, pad = [Segment(*a, *b, W, 'F.Cu', 1) for a, b in zip(thru, thru[1:])], make_pad(1, 10, 10, size_x=1.4, size_y=1.0)
    lead = pieces_to_middles(segs, [], [pad], ['F.Cu'])
    check('11. a piece through the middle leads both tracks to it', {i: set(n[1:] for n in ns) for i, ns in lead.items()} == {1: {(9.6, 10.0), (10.4, 10)}}, f'{lead}')
    beside = [bool(pieces_to_middles(segs, [], [make_pad(1, 10, y, size_x=1.4, size_y=1.0)], ['F.Cu'], *w)) for y, w in ((10.05, ()), (10.05, (0.005,)), (10.15, ()))]
    check('11. ...and one that is as near to it as asked, no other', beside == [True, False, False], f'{beside}')
    from pcb_modification import collapse_strict_redundant
    from kicad_parser import BoardInfo, Net, PCBData, Via
    way = [((8, 9.71), (12, 9.71)), ((9.96, 9.73), (10, 9.77)), ((10, 9.77), (10, 10)), ((10, 10), (12, 12))]
    pcb = PCBData(footprints={}, nets={1: Net(1, 'BY')}, segments=[Segment(*a, *b, 0.1, layer, 1) for (a, b), layer in zip(way, ('F.Cu', 'F.Cu', 'F.Cu', 'B.Cu'))],
                  vias=[Via(10, 10, 0.5, 0.2, ['F.Cu', 'B.Cu'], 1)], board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu']),
                  pads_by_net={1: [make_pad(1, x, y, size_x=0.4, size_y=0.4, layers=[layer]) for x, y, layer in ((8, 9.71, 'F.Cu'), (12, 9.71, 'F.Cu'), (12, 12, 'B.Cu'))]})
    lead = pieces_to_middles(pcb.segments, pcb.vias, [], ['F.Cu', 'B.Cu'])
    collapse_strict_redundant([{'new_segments': list(pcb.segments)}], pcb, {1}, keep_middles=0.005)
    check("11. two bits from the side of a track that goes by lead it to a via's middle", {1, 2} <= set(lead) and len(pcb.segments) == 4, f'{lead}, {len(pcb.segments)} of 4 tracks left')
    bit = [Segment(10.0354, 10.0354, 12, 10.0354, 0.1, 'F.Cu', 1), Segment(10, 10, 10.0354, 10.0354, 0.1, 'F.Cu', 1)]
    check('11. ...and a bit from 0.05006 mm beside a pad\'s middle, 0.0495 to the micron', 1 in pieces_to_middles(bit, [], [make_pad(1, 10, 10)], ['F.Cu'], 0.005))
    end = [Segment(9.4, 9, 9.4, 10, 0.1, 'F.Cu', 1), Segment(9.4, 10, 10.0125, 10, 0.1, 'F.Cu', 1)]
    lead = [pieces_to_middles(end, [Via(10.0125, 10, 0.5, 0.2, ['F.Cu', 'B.Cu'], 1)] * k, [make_pad(1, 10, 10, size_x=1.4, size_y=0.6)], ['F.Cu'], 0.005) for k in (0, 1)]
    check("11. ...and a bit to the middle of a via that stands 0.0125 mm beside its pad's", [1 in v for v in lead] == [False, True], f'{lead}')
    link = [Segment(10, 10, 10.2, 10, 0.15, 'F.Cu', 1), Segment(10.2, 10, 10.3, 10.1, 0.15, 'F.Cu', 1)]
    lead = [pieces_to_middles(link, [Via(10.3, 10.1, 0.5, 0.2, ['F.Cu', 'B.Cu'], 1)], [make_pad(1, x, 10, size_x=0.4, size_y=0.6)], ['F.Cu'], 0.005) for x in (9.95, 5)]
    check('11. ...and the last bit of a track from a pad to the via beside it', [1 in v for v in lead] == [True, False], f'{lead}')
    near = [(15, 20.75), (18, 20.75), (18.05, 20.7), (19, 20.7), (19.05, 20.75), (20, 20.75), (20.05, 20.7), (21, 20.7), (21.05, 20.75), (25, 20.75)]
    bow = [(15, 30.7), (16.4, 30.7), (16.5, 30.8), (23.5, 30.8), (23.6, 30.7), (25, 30.7)]
    pads = [('O1', 20, 20, 'O', 'F.Cu', 6, 1), ('O2', 20, 30, 'O', 'F.Cu', 6, 1)]
    for n, pts in (('NEAR', near), ('BOW', bow)):
        pads += [(f'{n}{e}', *p, n, 'F.Cu', 0.2, 0.2) for e, p in (('a', pts[0]), ('b', pts[-1]))]
    path = write(os.path.join(td, 'closed.kicad_pcb'), pads, [(n, 'F.Cu', *a, *b, W) for n, pts in (('NEAR', near), ('BOW', bow)) for a, b in zip(pts, pts[1:])])
    got = []
    for noted in (False, True):
        pcb = read(path)
        config = PS.rules_of(pcb, path)
        config.clearance = 0.2
        fab_tiers.reset_ledger()
        for i, net in pcb.nets.items():
            if noted and net.name in ('NEAR', 'BOW'):
                fab_tiers.note_narrowing(i, 'clearance', 0.2, 0.15, 'a rung')
                fab_tiers.note_narrowing(i, 'clearance', 0.2, 0.1, 'the last rung')
                fab_tiers.note_narrowing(i, 'track_width', 0.2, 0.09, 'a neck')
        config.closed_nearer = fab_tiers.closed_nearer()
        PS.pull(pcb, path, config=config)
        got.append({n: len(ts) for n, ts in tracks_of(pcb).items()})
    fab_tiers.reset_ledger()
    check('12. without the record both stay', got[0] == {'NEAR': 9, 'BOW': 5}, f'{got[0]}')
    check('12. what stands nearer already is straight, what does not stays', got[1] == {'NEAR': 1, 'BOW': 5}, f'{got[1]}')


def odd_bit_in_a_via(td):
    import pull_straight as PS
    path = write(os.path.join(td, 'odd.kicad_pcb'), [('O1', 20.9, 24, 'ODD', 'F.Cu', 0.6, 0.6), ('O2', 25, 20.7, 'ODD', 'th', 0.8, 0.8)],
                 [('ODD', 'F.Cu', 20.9, 24, 20.9, 21, W), ('ODD', 'F.Cu', 20.9, 21, 20.92, 20.96, W), ('ODD', 'B.Cu', 21, 20.7, 25, 20.7, W)], [('ODD', 21, 20.7, 0.3)])
    pcb = read(path)
    mended, left = PS.odd_bits(pcb, PS.rules_of(pcb, path), list(pcb.segments))
    now = tracks_of(pcb)['ODD']
    check('13. a bit at an odd angle in a via goes to its middle at 45 degrees', not left and len(mended) == 1 and ends_at(now, 21, 20.7) == 2
          and all(abs(abs(b[0] - a[0]) - abs(b[1] - a[1])) < 1e-3 or min(abs(b[0] - a[0]), abs(b[1] - a[1])) < 1e-3 for _l, a, b in now), f'{now} {left}')


def what_it_laid_stays(td):
    import pull_straight as PS
    # (two pins of one net 0.5 mm apart, joined beside each other; the way to the one, wider than the pin, turns square 0.5 mm outside of it, and the next pin
    # lets the corner's cut go no farther than to its edge)
    pads = [('E1', 10, 50, 'EDGE', 'F.Cu', 0.95, 0.25), ('E2', 10, 50.5, 'EDGE', 'F.Cu', 0.95, 0.25), ('E3', 10.975, 45, 'EDGE', 'F.Cu', 0.6, 0.6), ('E4', 10, 49.45, 'NEXT', 'F.Cu', 0.95, 0.25),
            ('R1', 30, 30, 'RIM', 'F.Cu', 0.6, 0.6), ('R2', 36, 30, 'RIM', 'F.Cu', 0.6, 0.6), ('R3', 30, 36, 'IN', 'F.Cu', 1.0, 1.0), ('R4', 36, 36, 'IN', 'F.Cu', 0.6, 0.6), ('R5', 30, 42, 'BOTH', 'F.Cu', 0.6, 0.6), ('R6', 27, 42, 'BOTH', 'B.Cu', 0.6, 0.6)]
    tracks = [('EDGE', 'F.Cu', 10.975, 45, 10.975, 50, 0.3), ('EDGE', 'F.Cu', 10.975, 50, 10, 50, 0.25), ('EDGE', 'F.Cu', 9.975, 50, 9.975, 50.5, 0.25),
              ('RIM', 'F.Cu', 30, 30, 33, 30, W), ('RIM', 'F.Cu', 33, 30, 36, 30, W), ('RIM', 'B.Cu', 33.31, 30, 33.33, 30.02, W),
              ('IN', 'F.Cu', 30, 36, 36, 36, W), ('IN', 'B.Cu', 30.31, 36, 30.33, 36.02, W),
              ('BOTH', 'F.Cu', 30, 42, 33, 42, W), ('BOTH', 'B.Cu', 27, 42, 32.75, 42, W), ('BOTH', 'F.Cu', 33.31, 42, 33.33, 42.02, W)]
    path = write(os.path.join(td, 'laid.kicad_pcb'), pads, tracks, [('RIM', 33, 30, 0.3), ('IN', 30, 36, 0.3), ('BOTH', 33, 42, 0.3)])
    pcb, passes, real = read(path), [0], PS.to_middles

    def counted(*a, **k):
        passes[0] += k.get('over', True)
        return real(*a, **k)
    PS.to_middles = counted
    try:
        PS.pull(pcb, path)
    finally:
        PS.to_middles = real
    now = tracks_of(pcb)
    check('14. a piece from the edge of its pad to the middle stays', ends_at([t for t in now['EDGE'] if t[1][0] > 9.99 and t[2][0] > 9.99], 10, 50) == 1, f"{now['EDGE']}")
    check('14. a bit at the rim of a via that joins nothing without it stays as it is', [t for t in now['RIM'] if t[0] == 'B.Cu'] == [('B.Cu', (33.31, 30.0), (33.33, 30.02))], f"{now['RIM']}")
    check('14. ...also where a pad lies on the other side', [t for t in now['IN'] if t[0] == 'B.Cu'] == [('B.Cu', (30.31, 36.0), (30.33, 36.02))], f"{now['IN']}")
    check('14. ...and where the via joins two layers it goes', sorted({l for l, _a, _b in now['BOTH']}) == ['B.Cu', 'F.Cu'] and ends_at(now['BOTH'], 33.33, 42.02) == 0, f"{now['BOTH']}")
    check('14. ...and the look comes to rest', passes[0] <= 5, f'{passes[0]} passes of {PS.PASSES} each time')


def in_any_order(td):
    pads, tracks = [], []
    for k in range(5):
        pts = [(4 + 0.35 * k, 45)] + [(x + 0.35 * k, y) for x, y in stair(6, 46, 30)] + [(12 + 0.35 * k, 52)]
        pts = [p for i, p in enumerate(pts) if i == 0 or p != pts[i - 1]]
        pts = [pts[0], (pts[1][0], pts[0][1])] + pts[1:-1] + [(pts[-1][0], pts[-2][1])]
        pads += [(f'A{k}a', *pts[0], f'A{k}', 'F.Cu', 0.2, 0.2), (f'A{k}b', *pts[-1], f'A{k}', 'F.Cu', 0.2, 0.2)]
        tracks += [(f'A{k}', 'F.Cu', *a, *b, 0.1) for a, b in zip(pts, pts[1:]) if a != b]
    got = [step(write(os.path.join(td, f'order{i}.kicad_pcb'), pads, tracks, shuffle=i), os.path.join(td, f'order{i}_out.kicad_pcb')) for i in range(4)]
    check('10. the same tracks in four orders come out the same', all(g == got[0] for g in got), f'{[sum(map(len, g.values())) for g in got]}')
    check('10. (and were pulled)', sum(map(len, got[0].values())) < len(tracks) / 4, f'{len(tracks)} -> {sum(map(len, got[0].values()))}')


def main():
    with tempfile.TemporaryDirectory(prefix='ends_middle_') as td:
        ends(td)
        pour(td)
        field(td)
        hole_and_part(td)
        in_any_order(td)
        last_digit(td)
        closed_nearer(td)
        odd_bit_in_a_via(td)
        what_it_laid_stays(td)
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
