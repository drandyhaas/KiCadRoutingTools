#!/usr/bin/env python3
"""A row part's stubs run in the eight directions, and its rows turn like a
bundle (qfn_fanout.geometry: fan_aim, escape).

The stub fan used to slant from each pin's bend straight to its tip, 45 degrees
at a row's ends down to none in its middle, and where a pitch was too fine for
45 degrees beside a neighbour's straight escape the angle was capped. Now the
pins about a row's middle go straight out and the others turn 45 degrees
outward, the nearer the end the earlier, so that two diagonals run no closer
than their pins stand, at any pitch.

1. Rows of pins at four pitches, on and off two grids, laid with nothing else
   on the board at the widest clearance their straight escapes keep: every stub
   gets to its row's tip, every piece runs at a multiple of 45 degrees, every
   tip stands on the grid, the tips are as deep as the fan asks, the diagonals of
   two neighbours run no closer than the pins (less what the grid rounds), and a
   via fits between a tip and the next stub where it fits between two pins.
2. One pin among random obstacles, against a search of every lane and grid
   point: what it lays clears them; it stops only where the next grid point of
   its lane does not clear; and it stays at its straight escape only where no
   way past the corner does.
3. End to end on an in-repo QFN of 0.4 mm pitch at a 0.2 mm track and 0.15 mm
   clearance, which a slanted fan could not hold: every pad escapes, every tip is
   on the 0.1 mm grid and named where a 0.2 mm grid leaves it none, every piece
   runs at a multiple of 45 degrees and keeps the clearance from the others.
4. The same part turned by 0, 17.5, 30, 45 and 202.5 degrees: nothing but the
   piece out of a pad, no longer than it takes to clear the pad, stands at the
   part's own angle, and none does where that is one of the eight; DRC-clean.
5. The via-drop's stubs (--escape-method underpad) to vias on the grid beside
   the pins' own lines: no piece longer than a grid step at any other angle.

    python3 tests/test_qfn_fan_at_45.py
"""
import contextlib
import io
import json
import math
import os
import random
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

from geometry_utils import (off_eight_directions,                         # noqa: E402
                            point_to_segment_distance as point_gap,
                            segment_to_segment_distance as piece_gap)
from kicad_parser import parse_kicad_pcb                                  # noqa: E402
from qfn_fanout.geometry import escape, fan_aim                           # noqa: E402
from qfn_fanout.layout import analyze_pad                                 # noqa: E402
from qfn_fanout.types import QFNLayout                                    # noqa: E402
from run_utils import evidence                                            # noqa: E402
from synth import make_pad                                                # noqa: E402

FAILS = []
BOARD = os.path.join(ROOT, 'kicad_files', 'haasoscope_pro_max_test.kicad_pcb')
QFN = os.path.join(ROOT, 'py_router', 'qfn_fanout.py')


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def off_45(a, b):
    return off_eight_directions(b[0] - a[0], b[1] - a[1])


def pieces(way):
    return list(zip(way, way[1:]))


def on_grid(p, g):
    return all(abs(v / g - round(v / g)) < 1e-6 for v in p)


# ---- 1 and 2: rows of pins with no board
PAD_L, PAD_W, EXT = 0.8, 0.2, 0.05


def row(n, pitch, at, grid):
    """the pins of one side of a square part, their middles on y = AT[1], leaving toward +y:
    [(frame, depth, aside)] from fan_aim, and the pins' offsets from the row's middle"""
    half = pitch * (n - 1) / 2 + 1.0
    lay = QFNLayout(center_x=0, center_y=0, min_x=-half, max_x=half, min_y=-half, max_y=half,
                    width=2 * half, height=2 * half, pad_pitch=pitch, edge_tolerance=0.2 * half,
                    center_global_x=at[0], center_global_y=at[1] - half)
    aims, offs = [], []
    for k in range(n):
        x = pitch * (k - (n - 1) / 2)
        pad = make_pad(k + 1, at[0] + x, at[1], num=str(k + 1), size_x=PAD_W, size_y=PAD_L)
        pad.local_x, pad.local_y = x, half
        aims.append(fan_aim(analyze_pad(pad, lay), lay, PAD_L / 2 + EXT, 2 * half / 3,
                            pitch * (n - 1) / 2, grid))
        offs.append(x)
    return aims, offs


def lay_row(aims, offs, grid, track, need):
    """the row's stubs from its ends to its middle, as the engine lays them, each NEED off the others' centrelines"""
    laid = {}
    for k in sorted(range(len(aims)), key=lambda k: -abs(offs[k])):
        other = [q for j, a in enumerate(aims) if j != k
                 for q in pieces(laid[j][0] if j in laid else [a[0].pad_pos, a[0].corner])]
        frame, depth, aside = aims[k]
        way, whole = escape(frame, depth, aside, grid, track, EXT,
                            lambda a, b: all(piece_gap(*a, *b, *c, *d) >= need - 1e-6 for c, d in other),
                            lambda q: True)
        laid[k] = (way or [frame.pad_pos, frame.corner], whole)
    return [laid[k] for k in range(len(aims))]


def rows():
    print('1. rows of pins, the board bare')
    rnd = random.Random(5)
    for pitch, n in ((0.4, 14), (0.5, 36), (0.5, 9), (0.65, 25), (0.8, 11)):
        for grid in (0.05, 0.1):
            # (the row on the grid along itself, and off it by a random hair; its corners always off it)
            for hair in (0.0, rnd.uniform(0.01, 0.04)):
                even = abs(pitch / grid - round(pitch / grid)) < 1e-9
                # (a pin off the grid is moved onto it: the widest its neighbours' straight escapes leave room for)
                need = pitch - (0.0 if hair == 0.0 and even else grid)
                aims, offs = row(n, pitch, (100.0 + hair + (pitch / 2 if n % 2 == 0 else 0.0), 50.0123), grid)
                stubs = lay_row(aims, offs, grid, 0.1, need)
                tag = f'{n} pins, {pitch} mm pitch, grid {grid}, {hair:.3f} off it'
                short = [k for k, (_w, whole) in enumerate(stubs) if not whole]
                check(f'{tag}: every stub gets to its tip', not short, short)
                check(f'{tag}: every piece at a multiple of 45 degrees, every tip on the grid',
                      all(off_45(a, b) < 1e-6 for w, _ in stubs for a, b in pieces(w))
                      and all(on_grid(w[-1], grid) for w, _ in stubs))
                deep = [abs(f.of(w[-1])[0] - d) for (f, d, _a), (w, _) in zip(aims, stubs)]
                check(f'{tag}: the tips as deep as the fan asks', max(deep) <= 1.5 * grid + 1e-6, max(deep))
                turned = [any(abs(a[0] - b[0]) > grid + 1e-6 for a, b in pieces(w)) for w, _ in stubs]
                check(f'{tag}: the ends turn, the middle does not', turned[0] and turned[-1] and not turned[n // 2], turned)
                gap = min(piece_gap(*a, *b, *c, *d) for (v, _), (w, _) in zip(stubs, stubs[1:])
                          for a, b in pieces(v) for c, d in pieces(w))
                # (a pitch; where the row's pitch is no multiple of the grid, or the row stands off it, the grid
                # moves each stub by up to half a step)
                least = need
                check(f'{tag}: two neighbours no closer than {least:.3f} mm', gap >= least - 1e-6, gap)
                room = min(point_gap(*w[-1], *c, *d) for k, (w, _) in enumerate(stubs)
                           for j in (k - 1, k + 1) if 0 <= j < n for c, d in pieces(stubs[j][0]))
                check(f'{tag}: ...nor a tip closer to the next stub', room >= least - 1e-6, room)


def one_pin():
    print('2. one pin among obstacles, against every way there is')
    rnd = random.Random(11)
    bad, cut, bare = [], 0, 0
    for _ in range(600):
        grid = rnd.choice((0.05, 0.1))
        # (off the grid, or on it but for a nanometre, as a board's coordinates often are)
        aims, _offs = row(16, 0.5, [v + rnd.choice((rnd.uniform(0, grid), rnd.uniform(-2e-6, 2e-6)))
                                    for v in (100, 50)], grid)
        frame, depth, aside = aims[rnd.randrange(16)]
        spots = [(frame.at(rnd.uniform(0.0, 1.1 * depth + 0.3), rnd.uniform(-0.3, 1.1 * aside + 0.3)), rnd.uniform(0.05, 0.3))
                 for _k in range(rnd.randint(1, 4))]
        if rnd.random() < 0.2:
            spots.append((frame.at(rnd.uniform(0.1, 0.15), rnd.uniform(-0.05, 0.05)), 0.1))

        def clears(a, b):
            return all(point_gap(*q, *a, *b) >= r for q, r in spots)
        if not clears(frame.pad_pos, frame.corner):
            continue
        way, whole = escape(frame, depth, aside, grid, 0.1, EXT, clears, lambda q: True)
        if way is None:
            bare += 1
            # (no grid point straight ahead, on either line beside the pin's own, clears from the pad)
            for gx in range(math.floor(frame.corner[0] / grid) - 1, math.floor(frame.corner[0] / grid) + 3):
                x = gx * grid
                if abs(x - frame.corner[0]) >= grid - 1e-6:
                    continue
                gy = math.ceil((frame.corner[1] - EXT + 2e-6) / grid)       # (past the pad's end, not on it)
                if clears((x, frame.pad_pos[1] + 0.3), (x, gy * grid)) and clears(frame.pad_pos, (x, frame.pad_pos[1] + 0.3)):
                    bad.append(('bare, and a way', frame.corner, x, gy * grid, spots))
            continue
        if not all(clears(a, b) for a, b in pieces(way)):
            bad.append(('a piece does not clear', way, spots))
        if any(off_45(a, b) > 1e-6 for a, b in pieces(way)) or not on_grid(way[-1], grid):
            bad.append(('a slant, or an end off the grid', way))
        if not whole:
            cut += 1
            # (one grid point further in its last direction: shut, or past the tip the row asks for)
            (ax, ay), (bx, by) = way[-2], way[-1]
            on = (bx + math.copysign(grid, bx - ax) * (abs(bx - ax) > 1e-6), by + math.copysign(grid, by - ay) * (abs(by - ay) > 1e-6))
            d, a = frame.of(on)
            turns = abs(bx - ax) > 1e-6
            past = a > aside - 1e-6 if turns else d > (depth if aside < 0.1 else depth - aside) - 1e-6
            if clears(way[-1], on) and not past:
                bad.append(('stopped short', way, on, (depth, aside), spots))
    check('what it lays clears, runs in the eight directions and ends on the grid; it stops only where the next point is shut',
          not bad, bad[:2])
    check('...pins cut back and pins left at the straight escape among them', cut > 50 and bare > 0, (cut, bare))


# ---- 3 to 5: the engine
def fanout(board, ref, out, *args):
    r = subprocess.run([sys.executable, '-X', 'utf8', QFN, board, '--component', ref, '--output', out, *args],
                       capture_output=True, text=True)
    m = re.search(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    return r, (json.loads(m.group(1)) if m else None)


def parse(path):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def new_tracks(before, after):
    def key(p, s):
        return (s.layer, p.nets[s.net_id].name, *sorted([(round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4))]))
    a, b = parse(before), parse(evidence(after))
    had = {key(a, s) for s in a.segments}
    return b, [s for s in b.segments if key(b, s) not in had]


def ends(s):
    return (s.start_x, s.start_y), (s.end_x, s.end_y)


def fine_part():
    print('3. a 0.4 mm QFN at a 0.2 mm track and 0.15 mm clearance')
    evidence(BOARD)
    for grid in (0.1, 0.2):
        with tempfile.TemporaryDirectory() as td:
            out = os.path.join(td, 'out.kicad_pcb')
            r, s = fanout(BOARD, 'U2', out, '--width', '0.2', '--clearance', '0.15', '--grid-step', str(grid), '--method', 'stubs')
            check(f'grid {grid}: a summary printed', s is not None, r.stdout[-300:])
            if s is None:
                continue
            check(f'grid {grid}: every pad escapes', s.get('failed') == 0 and s.get('escaped') == s.get('requested'),
                  f"{s.get('escaped')}/{s.get('requested')}")
            og = s.get('off_grid_ends')
            if grid == 0.1:
                check('grid 0.1: every escape ends on the grid', og == [], str(og))
            else:
                # U2's pins are on the 0.1 mm grid at odd steps, and a stub moved half
                # a 0.2 mm step aside comes within the clearance of the next pin's
                check('grid 0.2: the escapes left off it are named', bool(og) and all(e.startswith('U2.') for e in og), str(og))
            _b, new = new_tracks(BOARD, out)
            slant = [ends(t) for t in new if off_45(*ends(t)) > 1e-3]
            check(f'grid {grid}: every piece at a multiple of 45 degrees', new and not slant, slant[:3])
            close = min(piece_gap(*sum(ends(a), ()), *sum(ends(b), ())) - (a.width + b.width) / 2
                        for i, a in enumerate(new) for b in new[i + 1:] if a.net_id != b.net_id)
            check(f'grid {grid}: every two stubs 0.15 mm apart', close >= 0.15 - 1e-3, close)
            turned = sum(1 for t in new if min(abs(t.start_x - t.end_x), abs(t.start_y - t.end_y)) > 0.15)
            check(f'grid {grid}: the rows turn (the pitch takes no 45 degree fan bent at one depth)', turned >= 16, turned)


N, PITCH, ROW = 12, 0.5, 3.6


def square_part(turn):
    """a board with one 48-pin square part TURNed by so many degrees, each of its nets with a partner pad far off"""
    pads, n = [], 0
    for side in ('L', 'B', 'R', 'T'):
        for k in range(N):
            o = PITCH * (k - (N - 1) / 2)
            px, py, sx, sy = {'L': (-ROW, o, PAD_L, PAD_W), 'R': (ROW, -o, PAD_L, PAD_W),
                              'B': (o, ROW, PAD_W, PAD_L), 'T': (-o, -ROW, PAD_W, PAD_L)}[side]
            n += 1
            pads.append(f'    (pad "{n}" smd rect (at {px} {py} {turn}) (size {sx} {sy}) (layers "F.Cu") (net {n} "/P{n}"))')
    edges = ''.join(f'  (gr_line (start {a} {b}) (end {c} {d}) (layer "Edge.Cuts") (width 0.1))\n'
                    for a, b, c, d in ((80, 80, 120, 80), (120, 80, 120, 120), (120, 120, 80, 120), (80, 120, 80, 80)))
    return ('(kicad_pcb (version 20240108) (generator test)\n'
            '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n  (net 0 "")\n'
            + '\n'.join(f'  (net {i} "/P{i}")' for i in range(1, 4 * N + 1)) + '\n' + edges
            + f'  (footprint "Package_QFP:LQFP-48_7x7mm_P0.5mm" (at 100.013 100.027 {turn}) (layer "F.Cu")\n    (attr smd)\n'
            '    (fp_text reference "U1" (at 0 -6) (layer "F.SilkS") (uuid "aaaaaaaa-0000-0000-0000-000000000001"))\n'
            + '\n'.join(pads) + '\n  )\n)\n')


def turned_parts():
    print('4. the part turned, and 5. its via-drop')
    from check_drc import run_drc
    from synth import with_partner_pads
    for turn in (0, 17.5, 30, 45, 202.5):
        with tempfile.TemporaryDirectory() as td:
            src = os.path.join(td, 'in.kicad_pcb')
            with open(src, 'w', encoding='utf-8') as fh:
                fh.write(square_part(turn))
            with_partner_pads(src, src, (81.5, 81.5), cols=4, pitch=0.8)
            own = turn % 45 != 0
            for how, extra in (('stubs', ()), ('via-drop', ('--escape-method', 'underpad', '--via-size', '0.45', '--via-drill', '0.2'))):
                out = os.path.join(td, how + '.kicad_pcb')
                r, s = fanout(src, 'U1', out, '--width', '0.12', '--clearance', '0.12', '--grid-step', '0.1', '--method', 'stubs',
                              '--escalation', 'off', *extra)
                tag = f'{turn} degrees, {how}'
                if s is None:
                    check(f'{tag}: a summary printed', False, (r.stdout + r.stderr)[-400:])
                    continue
                # (a turned part's vias, no smaller than its pins' rooms, leave some no way in the eight directions)
                all_ = 4 * N if how == 'stubs' or not own else 4 * N - 6
                check(f'{tag}: ' + ('every pad escapes' if all_ == 4 * N else f'{all_} pads and more escape'),
                      s.get('escaped', 0) >= all_, f"{s.get('escaped')}/{s.get('requested')}")
                b, new = new_tracks(src, out)
                mids = [(p.global_x, p.global_y) for p in b.footprints['U1'].pads]
                bad, first = [], 0
                for t in new:
                    a, c = ends(t)
                    if off_45(a, c) <= 1e-3 or math.dist(a, c) <= 0.1 + 1e-6:
                        continue
                    # (the piece out of a pad, along the pin, just past the pad's end)
                    if own and any(math.dist(a, m) < 1e-3 for m in mids) and math.dist(a, c) <= PAD_L / 2 + 0.06 + 5e-3:
                        first += 1
                        continue
                    bad.append((a, c))
                check(f'{tag}: ' + ('nothing but the pieces out of the pads stands at the part\'s angle' if own
                                    else 'every piece at a multiple of 45 degrees'), new and not bad and (first > 0) == own, (first, bad[:3]))
                with contextlib.redirect_stdout(io.StringIO()):
                    rows_ = [q for q in run_drc(out, clearance=0.12, quiet=True, max_print=0, print_summary=False) if not q.get('accepted')]
                check(f'{tag}: DRC-clean', not rows_, [(q.get('type'), q.get('net1'), q.get('net2')) for q in rows_[:4]])


def main():
    rows()
    one_pin()
    fine_part()
    turned_parts()
    if FAILS:
        print(f'FAIL: {len(FAILS)} check(s)')
        return 1
    print('PASS: the stub fan at 45 degrees')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
