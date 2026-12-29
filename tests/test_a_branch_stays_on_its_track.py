#!/usr/bin/env python3
"""A track pulled straight keeps the branches that end on it: none is left beside it (#2300).

  python3 tests/test_a_branch_stays_on_its_track.py

The board: a trunk goes from where two others end, (10, 10), 0.2 mm to the right and then down to its pad; without that jog it is
0.28 mm shorter. A branch ends on the jog, nearer to the trunk's end than a track is wide. A new way that leaves (10, 10) the other
way had left it beside the trunk: joined still, by 0.05 mm or 0.01 of a track of 0.2, so that no check found anything.

1. BRANCH: it ends on the middle of the trunk afterwards, 0.15 or 0.19 mm along the jog, by the last look (pull_straight.py) and by the
   clean-up of a route step, which calls the same function;
2. ALONE: without the branch the jog goes, by both, as before;
3. AT THE END: nor does a branch that ends just where the trunk begins hold anything;
4. ON BOTH: one that ends on a trunk where the new way goes as well holds nothing either.
5. PAST IT: a trunk is drawn nearer to its pad's middle and the branch that ended on it crosses it now: it is cut back to the crossing, and
   does not run on to where the trunk was (KiCad's track_dangling), by the last look; one whose end lies on copper of its net stays as it is.
   A track that passes over a via or a pad of its net and runs on to nothing ends in it.
6. ON TO NOTHING: so does one that touches the pad by its side alone and runs on in line, piece after piece, in its middle; and a dead way of
   several pieces off a trunk goes whole. On a net with a pad that is still open both stay: they may lead there.
7. WHOSE: without --given nobody says whose the tracks are, and a way that ends loose may be meant so. An antenna drawn as a track, a line of a net
   of one pad to measure at and a spur off a joined net stay to the piece, their corners with them; with it, given as they are, too.
"""
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from pcb_modification import _pt_seg_dist, smooth_octolinear_chains      # noqa: E402
from run_utils import evidence, tool                                     # noqa: E402

N, BAD = [0], []
TRUNK = [((10, 10), (10.2, 10)), ((10.2, 10), (10.2, 13.5)), ((10.2, 13.5), (9.7, 14))]
DETOUR = [((10, 10), (10.2, 10)), ((10.2, 10), (10.2, 12)), ((10.2, 12), (10, 12)), ((10, 12), (10, 14))]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def board(path, branch=(), trunk=TRUNK, more=(), wide=0.4):
    """the trunk, the two tracks that end where it begins, and the BRANCH [(from, to)], each with a pad at its far end; MORE [(x, y)] pads, WIDE, the trunk's end in
    one of them"""
    tracks = [((5, 10), (10, 10)), ((10, 6), (10, 10)), *trunk, *branch]
    pads = [(5, 10), (10, 6), *([] if more else [trunk[-1][1]]), *(b for _a, b in branch)]
    text = ['(kicad_pcb (version 20241229) (generator "test") (general (thickness 1.6)) (paper "A4")',
            '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))', '(net 0 "") (net 1 "N")',
            '(gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts"))']
    text += [f'(footprint "p" (layer "F.Cu") (at {x} {y}) (property "Reference" "P{k}" (at 0 0) (layer "F.Fab")) '
             '(pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu") (net 1 "N")))' for k, (x, y) in enumerate(pads)]
    text += [f'(footprint "p" (layer "F.Cu") (at {x} {y}) (property "Reference" "W{k}" (at 0 0) (layer "F.Fab")) '
             f'(pad "1" smd rect (at 0 0) (size {wide} {wide}) (layers "F.Cu") (net 1 "N")))' for k, (x, y) in enumerate(more)]
    text += [f'(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width 0.2) (layer "F.Cu") (net 1))' for a, b in tracks]
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(text) + ')\n')
    return path


def with_an_open_pad(src):
    text = open(src, encoding='utf-8').read().rstrip()[:-1]
    with open(src, 'w', encoding='utf-8') as f:
        f.write(text + '(footprint "p" (layer "F.Cu") (at 18 18) (property "Reference" "O" (at 0 0) (layer "F.Fab")) '
                       '(pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu") (net 1 "N"))))\n')
    return src


def last_look(src):
    dst, bare = (src[:-len('.kicad_pcb')] + f'_{n}.kicad_pcb' for n in ('out', 'given'))
    with open(src, encoding='utf-8') as f, open(bare, 'w', encoding='utf-8') as g:
        g.write(''.join(l for l in f if '(segment' not in l))       # (the board as it was given: none of its tracks)
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('pull_straight.py'), src, dst, '--given', bare], capture_output=True, text=True, encoding='utf-8', errors='replace')
    if r.returncode or 'Traceback' in r.stderr:
        raise AssertionError(f'BROKEN TEST: pull_straight.py\n{r.stdout[-800:]}{r.stderr[-1500:]}')
    corners = re.findall(r'corners (\d+) -> (\d+)', r.stdout)
    return parse_kicad_pcb(evidence(dst, 'the last look')), int(corners[-1][0]) - int(corners[-1][1])


def clean_up(src):
    pcb = parse_kicad_pcb(src)
    before = len(pcb.segments)
    smooth_octolinear_chains([], pcb, clearance=0.1)
    return pcb, before - len(pcb.segments)


def beside(pcb, end):
    """how far the END of the branch is from the middle of the nearest other track"""
    return min((_pt_seg_dist(*end, s.start_x, s.start_y, s.end_x, s.end_y) for s in pcb.segments
                if min(math.dist(end, (s.start_x, s.start_y)), math.dist(end, (s.end_x, s.end_y))) > 1e-6), default=9.0)


def tail(pcb, x):
    """(the lower end of the branch that comes down at X, how far that is from the middle of the nearest other track)"""
    s = next(s for s in pcb.segments if abs(s.start_x - x) + abs(s.end_x - x) < 1e-6 and min(s.start_y, s.end_y) < 4)
    end = (x, max(s.start_y, s.end_y))
    return round(end[1], 4), min(_pt_seg_dist(*end, o.start_x, o.start_y, o.end_x, o.end_y) for o in pcb.segments if o is not s)


with tempfile.TemporaryDirectory(prefix='branch_') as td:
    # 5: the trunk ends in a pad of 2 mm beside its middle, (17, 13); the branch comes down on it at x = 13
    past = [((10, 10), (13.6, 13.6)), ((13.6, 13.6), (16.4, 13.6))]
    for what, at, extra in (('ends on it', 14.5, []), ('with a pad at its end, stays', 14.5, [(14.5, 13.6)])):
        pcb, _less = last_look(board(os.path.join(td, f'past_{len(extra)}.kicad_pcb'), [((at, 13.6), (at, 3))], past, [(17, 13), *extra], 2))
        y, off = tail(pcb, at)
        check(f'5. a branch past its trunk {what}', off < 0.002 and (y < 13.5) == (not extra), f'its end at y = {y}, {off:.3f} from the next track')
    for what, via, pads in (('via', (14, 5), []), ('pad', None, [(14, 5)])):
        src = board(os.path.join(td, f'over_{what}.kicad_pcb'), [((16, 5), (10.4, 5))], [((10, 10), (14, 10)), ((14, 10), (14, 5))] if what == 'pad' else TRUNK, pads, 0.8)
        text = open(src, encoding='utf-8').read()
        if via:         # (the way goes on from the via on the other side)
            text = text.rstrip()[:-1] + ''.join(f'(segment (start {a}) (end {b}) (width 0.2) (layer "B.Cu") (net 1))' for a, b in (('14 5', '14 8'), ('14 8', '10 8'))) \
                + '(via (at 14 5) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1)) (via (at 10 8) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1)))\n'
            with open(src, 'w', encoding='utf-8') as f:
                f.write(text)
        pcb, _less = last_look(src)
        far = max(max(s.start_x, s.end_x) for s in pcb.segments if s.layer == 'F.Cu' and abs(s.start_y - 5) + abs(s.end_y - 5) < 1e-6)
        check(f'5. a track that passes over its {what} ends in it', abs(far - 14) < 0.01, f'it runs to x = {far}')
    line = [((10, 10), (13, 10)), ((13, 10), (14.6, 10)), ((14.6, 10), (16.5, 10))]
    dead = [((7, 10), (7, 13)), ((7, 13), (8.5, 14.5)), ((8.5, 14.5), (8.5, 17))]
    for what, src in (('goes', board(os.path.join(td, 'line.kicad_pcb'), dead, line, [(14, 10.25)])),
                      ('stays where a pad is open', with_an_open_pad(board(os.path.join(td, 'line_open.kicad_pcb'), dead, line, [(14, 10.25)])))):
        text = open(src, encoding='utf-8').read()
        with open(src, 'w', encoding='utf-8') as f:                 # (no pad at the dead way's end, nor at the line's)
            f.write(re.sub(r'\(footprint "p" \(layer "F.Cu"\) \(at (?:7 13|8.5 14.5|8.5 17|16.5 10)\).*?\)\)\)\n', '', text))
        pcb, _less = last_look(src)
        far = max(max(s.start_x, s.end_x) for s in pcb.segments)
        ways = [s for s in pcb.segments if max(s.start_y, s.end_y) > 12 and min(s.start_x, s.end_x) < 9]
        middle = min(math.dist(e, (14, 10.25)) for s in pcb.segments for e in ((s.start_x, s.start_y), (s.end_x, s.end_y)))
        check(f'6. a track that runs on past its pad, and a dead way, {what}', (far < 14.3 and not ways and middle < 0.051) if what == 'goes' else (far > 16.4 and ways),
              f'to x = {far}, {len(ways)} pieces, {middle:.3f} from the pad')
    for by, ways in (('the last look', last_look), ("a route step's clean-up", clean_up)):
        stem = os.path.join(td, by.split()[1])
        for along in (0.15, 0.19):
            end = (10 + along, 10)
            pcb, _less = ways(board(f'{stem}_{along}.kicad_pcb', [(end, (13 + along, 7))]))
            check(f'1. {by}: a branch {along} mm along the jog ends on the trunk', beside(pcb, end) < 0.002, f'{beside(pcb, end):.3f} mm beside it')
        _pcb, less = ways(board(stem + '_alone.kicad_pcb'))
        check(f'2. {by}: without a branch the jog goes', less > 0, str(less))
        _pcb, less = ways(board(stem + '_end.kicad_pcb', [((10, 10), (13, 7))]))
        check(f'3. {by}: a branch that ends where the trunk begins holds nothing', less > 0, str(less))
        pcb, less = ways(board(stem + '_both.kicad_pcb', [((10, 13), (13, 13))], DETOUR))
        check(f'4. {by}: nor one that ends where the new way goes as well', less > 0 and beside(pcb, (10, 13)) < 0.002, f'{less} {beside(pcb, (10, 13))}')

    from synth import RoutingBoard
    b, way = RoutingBoard(60, 40), [(14, 10), (20, 10), (20, 16), (24, 16), (24, 6), (28, 6), (28, 16), (32, 16), (32, 6)]
    for ref, x, y, net in (('U1', 10, 10, 'RF'), ('L1', 14, 10, 'RF'), ('J1', 10, 30, 'SENSE'), ('A1', 40, 30, 'SIG'), ('A2', 50, 30, 'SIG')):
        b.pad(ref, x, y, net)
    for net, p, q in [('RF', p, q) for p, q in zip([(10, 10), *way], way)] + [('SENSE', (10, 30), (30, 30)), ('SIG', (40, 30), (50, 30)), ('SIG', (45, 30), (45, 36))]:
        b.seg(*p, *q, net, w=0.3)
    src, dst = (os.path.join(td, f'{n}.kicad_pcb') for n in ('loose', 'loose_out'))
    with open(src, 'w', encoding='utf-8') as f:
        f.write(b.text())
    lies = lambda path: sorted((pcb.nets[s.net_id].name, *sorted(((s.start_x, s.start_y), (s.end_x, s.end_y)))) for pcb in (parse_kicad_pcb(evidence(path)),) for s in pcb.segments)  # noqa: E731
    for what, more in (('without --given', []), ('given as they are', ['--given', src])):
        subprocess.run([sys.executable, '-X', 'utf8', tool('pull_straight.py'), src, dst, *more], capture_output=True)
        check(f'7. {what}: an antenna, a line to measure at and a spur stay to the piece', lies(dst) == lies(src), f'{len(lies(dst))} of {len(lies(src))} pieces')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
sys.exit(1 if BAD else 0)
