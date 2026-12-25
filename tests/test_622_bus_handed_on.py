#!/usr/bin/env python3
"""The bus step hands its bus on: another net's copper the step laid goes back first.

  python3 tests/test_622_bus_handed_on.py

A bus step that left another net's copper in a violation refused the whole bus for it: on sdi_mipi_conv's SDI bus
14 nets laid clean were refused for one violation on no bus net. On kicad_files/flat_hierarchy, with tracks of two
nets written onto it, this pins:

1. route_bus.changed_nets: of the nets named, those whose tracks or vias differ from the board as it came -- the one
   given a new track, not the one left as it was;
2. route_bus.put_back of that net: its copper as the board had it, the step's taken out;
3. a net whose way out is met by another net's copper half way: put back up to there, the piece past it left out with
   the piece met -- it joined the net's pad through that one alone --, and a track of the net that came joined to
   nothing left as it came. Put back piece by piece, the far end of an open net's escape stood on the board joined to
   nothing (twenty tracks of one net);
4. what stands clear by the checker's own measure is put back: a via beside a pad's rounded corner, off it by the
   clearance though not off its box; a track whose gap to a via of another net is exactly the clearance, which the
   difference of two decimals misses by its last bit. A via nearer the corner than the clearance is left out.
"""
import contextlib
import io
import math
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'py_placer'))
import route_bus as rb  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

fails = []


def check(cond, msg):
    print(('PASS ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


SRC = os.path.join(ROOT, 'kicad_files', 'flat_hierarchy')


def with_tracks(src, dst, tracks):
    """`src` written to `dst` with the segments `tracks` [(net name, x0, y0, x1, y1)] on F.Cu"""
    txt = open(src, encoding='utf-8').read()
    seg = ''.join(f'  (segment (start {a} {b}) (end {c} {d}) (width 0.2) (layer "F.Cu") (net "{n}") '
                  f'(uuid "00000000-0000-0000-0000-{i:012d}"))\n' for i, (n, a, b, c, d) in enumerate(tracks))
    end = txt.rstrip().rfind(')')
    open(dst, 'w', encoding='utf-8').write(txt[:end] + seg + txt[end:])
    shutil.copy(src[:-len('.kicad_pcb')] + '.kicad_pro', dst[:-len('.kicad_pcb')] + '.kicad_pro')


with contextlib.redirect_stdout(io.StringIO()):
    pcb0 = parse_kicad_pcb(SRC + '.kicad_pcb')
nets = sorted(n.name for n in pcb0.nets.values() if n.name and not n.name.startswith('unconnected'))[:2]
if len(nets) < 2:
    raise SystemExit(f'BROKEN TEST: the board has no two nets to draw on: {nets}')
A, B = nets
short = lambda n: n.split('/')[-1]
with tempfile.TemporaryDirectory() as td:
    board, routed = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'routed.kicad_pcb')
    with_tracks(SRC + '.kicad_pcb', board, [(A, 10, 10, 12, 10), (B, 10, 20, 12, 20)])
    # (the step's board: A's track as it was, B given another)
    with_tracks(board, routed, [(B, 30, 30, 32, 30)])
    # 1.
    got = rb.changed_nets(board, routed, {short(A), short(B)})
    check(got == {short(B)}, f'1: the net the step laid copper on is changed, the other not: {sorted(got)}')
    # 2.
    with contextlib.redirect_stdout(io.StringIO()):
        pcb_in = parse_kicad_pcb(board)
    rb.put_back(routed, board, pcb_in, sorted(rb.others_full(pcb_in, got)))
    check(rb.changed_nets(board, routed, {short(A), short(B)}) == set(),
          '2: put back, the net\'s copper is the board\'s as it came')
# 3.
poured = {z.net_id for z in pcb0.zones}
pad = min((p for i, n in pcb0.nets.items() if n.name and i not in poured for p in n.pads
           if p.pad_type != 'np_thru_hole'), key=lambda p: (p.global_x, p.global_y))
N, M = pad.net_name, next(n for n in nets if n != pad.net_name)
x, y = pad.global_x, pad.global_y
with tempfile.TemporaryDirectory() as td:
    board, routed = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'routed.kicad_pcb')
    way = [(N, x, y, x - 3, y), (N, x - 3, y, x - 6, y), (N, x - 6, y, x - 9, y)]
    alone = (N, x - 9, y + 9, x - 7, y + 9)
    with_tracks(SRC + '.kicad_pcb', board, way + [alone])
    with_tracks(SRC + '.kicad_pcb', routed, [(M, x - 4.5, y - 1, x - 4.5, y + 1)])
    with contextlib.redirect_stdout(io.StringIO()):
        pcb_in = parse_kicad_pcb(board)
        left = rb.put_back(routed, board, pcb_in, [N])
        now = parse_kicad_pcb(routed)
    is_ = lambda s_, t: all(abs(u - v) < 1e-3 for u, v in zip((s_.start_x, s_.start_y, s_.end_x, s_.end_y), t[1:]))
    of = [s_ for s_ in now.segments if now.nets[s_.net_id].name == N]
    has = [any(is_(s_, t) for s_ in of) for t in way + [alone]]
    check(has[:2] == [True, False], f'3: the piece at the pad put back, the one another net stands on not: {has[:2]}')
    check(not has[2], '3: the piece past it, joined to its pad through that one alone, left out with it')
    check(has[3], '3: a track that came joined to nothing stands as it came')
    check(left == 2, f'3: two pieces said left out: {left}')
# 4.
import rules as _rules  # noqa: E402
_rules.install(_rules.Rules(clearance=0.1, track=0.1, via_size=0.5, via_drill=0.25, source='test'))
pad = next((p for fp in pcb0.footprints.values() for p in fp.pads
            if p.shape == 'roundrect' and p.net_id and not p.rect_rotation), None)
if pad is None:
    raise SystemExit('BROKEN TEST: the board has no round-cornered pad')
N, M = [n for n in nets + [n_.name for n_ in pcb0.nets.values() if n_.name] if n != pad.net_name][:2]
r = pad.roundrect_rratio * min(pad.size_x, pad.size_y)


def beside(gap):
    """a via of N on the diagonal of the pad's corner, its copper `gap` off the corner's arc"""
    t = (gap + 0.25 + r) / math.sqrt(2) - r
    return N, round(pad.global_x + pad.size_x / 2 + t, 6), round(pad.global_y + pad.size_y / 2 + t, 6)


def with_copper(src, dst, tracks=(), vias=()):
    """`src` written to `dst` with the segments [(net name, x0, y0, x1, y1)], 0.1 wide on F.Cu, and the vias [(net name, x, y)], 0.5/0.25"""
    txt = open(src, encoding='utf-8').read()
    new = [f'  (segment (start {a} {b}) (end {c} {d}) (width 0.1) (layer "F.Cu") (net "{n}") ' for n, a, b, c, d in tracks] + \
          [f'  (via (at {a} {b}) (size 0.5) (drill 0.25) (layers "F.Cu" "B.Cu") (net "{n}") ' for n, a, b in vias]
    new = ''.join(f'{q}(uuid "00000000-0000-0000-0001-{i:012d}"))\n' for i, q in enumerate(new))
    end = txt.rstrip().rfind(')')
    open(dst, 'w', encoding='utf-8').write(txt[:end] + new + txt[end:])
    shutil.copy(src[:-len('.kicad_pcb')] + '.kicad_pro', dst[:-len('.kicad_pcb')] + '.kicad_pro')


def back(tracks=(), vias=(), others=()):
    """how many pieces of N's copper (`tracks`, `vias`) put_back leaves out of a board that has the vias `others` and nothing of N"""
    with tempfile.TemporaryDirectory() as td_:
        came, now_ = os.path.join(td_, 'in.kicad_pcb'), os.path.join(td_, 'routed.kicad_pcb')
        with_copper(SRC + '.kicad_pcb', came, tracks, list(vias) + list(others))
        with_copper(SRC + '.kicad_pcb', now_, (), others)
        with contextlib.redirect_stdout(io.StringIO()):
            return rb.put_back(now_, came, parse_kicad_pcb(came), [N])


box = lambda v: math.hypot(v[1] - pad.global_x - pad.size_x / 2, v[2] - pad.global_y - pad.size_y / 2) - 0.25       # noqa: E731
if not 0.0 < box(beside(0.101)) < 0.1 or (91.8 - 91.4) >= 0.25 + 0.05 + 0.1:
    raise SystemExit(f'BROKEN TEST: neither case is one: {box(beside(0.101))}, {91.8 - 91.4!r}')
got = back(vias=[beside(0.101)])
check(got == 0, f'4: a via off a rounded corner by the clearance, nearer the pad\'s box: put back ({got} left out)')
got = back(tracks=[(N, 250.28, 91.8, 250.68, 91.8)], others=[(M, 250.68, 91.4)])
check(got == 0, f'4: a track exactly the clearance off another net\'s via: put back ({got} left out)')
got = back(vias=[beside(0.08)])
check(got == 1, f'4: a via nearer the corner than the clearance: left out ({got} left out)')
print('=' * 60)
print(f'{len(fails)} FAILED' if fails else 'ALL PASS')
sys.exit(1 if fails else 0)
