#!/usr/bin/env python3
"""How many lanes fit round a part (awx/round_room.py: Beside, Round; awx/whole_frame.py: ring_room, ring_over, short_rings).

  python3 tests/test_622_round_room.py

Lanes that come to a row part by its end or its back go round it beside its pads, in the room there is up to what stands
next to it. The frame counted that room only where it chose its own cut, and wrongly: a round keep-out by the box round it,
a strip that holds no lane at all not at all; a cut told by the ends it did not count, nor did the ends. On boards of its
own this pins:

1. THE STRIP: between a part's pads and the board's edge, a turned pad, a round one, one with a clearance of its own, a
   hole, a cut-out, a via -- each as wide as it is, a lane more exactly where one more fits;
2. on each layer what stands there: a capacitor's pads on the back leave the front's room alone, a track its layer's;
3. ROUND THE PART: the lanes that fit at every place of the walk, corners too, and what bounds them, next to
   the part and with those outside of that; the lanes a search
   sends round counted against them, on their layer or on any, and where one more still gets, each as counted by hand;
4. THE FRAME'S COUNT (the bench of test_622_row_cut_room): a strip that holds no lane is over by every lane through it;
   a round keep-out near the part's corner takes only what it covers; a cut that is TOLD is taken as it is, and where it
   sends more lanes round than fit -- on all layers together, or on the one they lie on end to end -- the frame says so,
   naming them; and says nothing where they fit."""
import contextlib
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import test_622_row_cut_room as rc  # noqa: E402  (its bench: a source, a QFN, the board's edge beside it; sets the rules)

import numpy as np  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

wf, bd = rc.wf, rc.bd
BAD, NCHK = [], [0]
TRK, CLR, GRID, EDGE = 0.1, bd.CLEAR, 0.025, 0.2
BAR, PITCH = TRK / 2 + CLR + GRID / 2, max(bd.LANE_MIN, TRK + CLR + GRID)
LAYERS = ['F.Cu', 'B.Cu', 'In1.Cu', 'In2.Cu']


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def read(text):
    td = tempfile.mkdtemp()
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def board(things='', x1=40.0):
    """a part of 4 x 2 mm of copper on the front, its corners (10, 10) (14, 12), and `things` round it"""
    return read(f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (net 0 "") (net 1 "A") (net 2 "Z")
  (footprint "t:P" (layer "F.Cu") (at 12 11) (property "Reference" "U1" (at 0 0) (layer "F.SilkS"))
    (pad "1" smd rect (at -1.5 0) (size 1 2) (layers "F.Cu") (net 1 "A")) (pad "2" smd rect (at 1.5 0) (size 1 2) (layers "F.Cu")))
{things}
  (gr_rect (start 0 0) (end {x1} 40) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
""")


def pad(shape='rect', at=(0, 0), size=(1.0, 0.6), turn=0, layer='F.Cu', kind='smd', drill='', more=''):
    return (f'  (footprint "t:Q" (layer "F.Cu") (at {at[0]} {at[1]}) (property "Reference" "Q1" (at 0 0) (layer "F.SilkS"))\n'
            f'    (pad "1" {kind} {shape} (at 0 0 {turn}) (size {size[0]} {size[1]}) {drill} (layers "{layer}") {more}))')


def strips(rr):
    """1 and 2: the count on the line out of the middle of the part's right side, (14, 11) along +x"""
    def fits(pcb, layer='F.Cu', **kw):
        B = rr.Beside(pcb, LAYERS, TRK, CLR, GRID, bd.LANE_MIN, edge=EDGE, skip=('U1',), **kw)
        runs = B.runs((14.0, 11.0), (1.0, 0.0), B.bar, 6.0)[LAYERS.index(layer)]
        return (B.fit(runs[0]) if runs and runs[0][0] <= B.bar + 1e-6 else 0), (runs[0][3] if runs else '')
    by_hand = lambda gap, off: 0 if gap - BAR - off < 0 else int((gap - BAR - off) / PITCH + 1e-6) + 1        # noqa: E731
    cut = lambda x: (f'  (gr_rect (start {x} 9) (end {x + 1} 13) (stroke (width 0.05) (type solid)) (fill none) (layer "Edge.Cuts"))')      # noqa: E731
    r2 = math.sqrt(0.5)
    # name -> (the board with its nearest copper `gap` off the part, how far a lane's middle keeps off it)
    kinds = {'the board\'s edge': (lambda g: board(x1=14 + g), EDGE + TRK / 2),
             'a pad': (lambda g: board(pad(at=(14 + g + 0.5, 11))), BAR),
             'a pad turned 45 degrees, its corner toward the part': (lambda g: board(pad(at=(14 + g + r2 * 0.6, 11), size=(0.6, 0.6), turn=45)), BAR),
             'a round pad': (lambda g: board(pad('circle', at=(14 + g + 0.5, 11), size=(1.0, 1.0))), BAR),
             'a pad with a clearance of its own': (lambda g: board(pad(at=(14 + g + 0.5, 11), more='(clearance 0.4)')), BAR + 0.4 - CLR),
             'a via': (lambda g: board(f'  (via (at {14 + g + 0.225} 11) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net 2))'), BAR),
             'a cut-out': (lambda g: board(cut(14 + g)), EDGE + TRK / 2 + GRID / 2)}
    for name, (make, off) in kinds.items():
        bad = []
        for n in (0, 1, 2, 5):              # (a hair under and over the gap where the n-th lane comes in)
            g = BAR + off + max(0, n - 1) * PITCH
            for d in ((-0.01, 0.01) if n else (-0.05,)):
                got = fits(make(g + d))[0]
                if got != by_hand(g + d, off):
                    bad.append((round(g + d, 3), got, by_hand(g + d, off)))
        check(f'1. up to {name}: as many as fit, one more exactly where it does', not bad, bad)
    cap = board(pad(at=(15.0, 11), layer='B.Cu'))
    check('2. a pad on the back bounds the back alone', fits(cap, 'B.Cu')[0] == by_hand(0.5, BAR) and fits(cap, 'F.Cu')[0] > 20 and
          fits(cap, 'In1.Cu')[0] > 20, [fits(cap, L) for L in LAYERS])
    trk = board('  (segment (start 14.8 5) (end 14.8 20) (width 0.1) (layer "In1.Cu") (net 2))')
    check('2. a track its own layer, and not where its net is the bus\'s', fits(trk, 'In1.Cu')[0] == by_hand(0.75, BAR)
          and fits(trk, 'F.Cu')[0] > 20 and fits(trk, 'In1.Cu', nets=[2])[0] > 20, [fits(trk, L) for L in LAYERS])


def rounds(rr):
    """3: the walk round the part, a wall to the right, a via off one corner, the board's edge above"""
    things = pad(at=(15.1, 11), size=(0.6, 6.0)) + '\n  (via (at 9.6 12.4) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net 2))'
    B = rr.Beside(board(things), LAYERS, TRK, CLR, GRID, bd.LANE_MIN, edge=EDGE, skip=('U1',))
    W = rr.Round(B, wf.corners_of((10.0, 10.0, 14.0, 12.0)))
    at = lambda x, y, out: int(np.argmin(np.hypot(*(W.at - (x, y)).T) + 9 * np.hypot(*(W.out - out).T)))        # noqa: E731
    right, corner, top = at(14, 11, (1, 0)), at(10, 12, (-math.sqrt(0.5), math.sqrt(0.5))), at(12, 10, (0, -1))
    want = int((0.8 - 2 * BAR) / PITCH) + 1
    check('3. beside the wall: the lanes of the gap, bounded by it, on its layer', W.near[0, right] == want and
          W.by[0][right] == 'Q1.1' and W.near[1, right] == rr.FREE, (W.near[:, right], W.by[0][right], want))
    dia = math.hypot(0.4, 0.4) - 0.225
    want_c = 0 if dia < 2 * BAR else int((dia - 2 * BAR) / PITCH) + 1
    check('3. off a corner, toward the via that stands there: what fits between the two, on every layer',
          (W.near[:, corner] == want_c).all() and W.by[2][corner] == 'via', (W.near[:, corner], want_c))
    check('3. nothing near: room without end', (W.cap[:, top] == rr.FREE).all(), W.cap[:, top])
    # (lanes that come from the left's middle, over the top -- on along this walk -- and down the right side past its middle)
    s_ = lambda x, y: float(W.s[int(np.argmin(np.hypot(*(W.at - (x, y)).T)))])       # noqa: E731
    a = s_(10, 11)
    ride = (a, s_(14, 11.75), 0)
    lanes = [ride] * (want + 2)
    over = W.over(lanes, W.near)
    check('3. next to the part, more lanes on the wall\'s layer than its gap holds: over by the rest, there and nowhere on top', over[right] == 2 and over[top] == 0, (over[right], over[top]))
    check('3. ...the same lanes free of their layer: they fit', not W.over([(r[0], r[1], None) for r in lanes], W.near).any())
    check('3. ...and where they may pass outside the wall, as the frame counts it, too', not W.over(lanes).any())
    for n in (want - 1, want):
        ok = W.still([ride] * n, a, L=0, room=W.near)
        check(f'3. one more beside {n} there: {"down the right side" if n < want else "as far as the wall, not beside it"}', ok[top] and bool(ok[right]) == (n < want), (ok[top], ok[right]))


def frames():
    S = lambda F_: sum(1 for v in F_.cls.values() if v == 'S')       # noqa: E731
    first = lambda F_: F_.group.score({n: [F_.way[n]] for n in F_.M}, {n: i for i, n in enumerate(        # noqa: E731
        sorted(F_.M, key=lambda n: (wf.perim_s(F_.tooth[n], F_.SB, None), F_.M.index(n))))}, {n: 0 for n in F_.M})[1]
    none = rc.QX + 2.45 + 0.45 + 0.35                   # (0.35 mm from the pads to the edge: not one lane)
    ctx = rc.bench(none)
    F = rc.frame(ctx, _cut=first(rc.frame(ctx)))
    north = rc.K - S(F)
    got = wf.ring_over(ctx, F)
    check('4. a strip that holds no lane: over by every lane that goes through it', got >= north - 1 > 3, (got, north))
    # (a round keep-out off the part's corner, 0.8 mm above its pads' line at its lowest: beside the part the box
    # round it leaves one lane a layer, the circle two and more)
    x0, y0, r = rc.QX + 2.9 + 1.2, rc.QY - 2.9 - 0.8 - 2.5, 2.5
    ring = ' '.join(f'(xy {x0 + r * math.cos(k * math.pi / 24):.4f} {y0 + r * math.sin(k * math.pi / 24):.4f})' for k in range(48))
    zone = ('  (zone (net 0) (net_name "") (layers "F.Cu" "In1.Cu" "In2.Cu" "B.Cu") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
            '    (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed))\n'
            f'    (polygon (pts {ring})))\n')
    plain = rc.board
    rc.board = lambda e: (plain(e)[0].rstrip().rstrip(')') + zone + ')\n', plain(e)[1])
    try:
        far = rc.bench(rc.QX + 12.0)
        Ff = rc.frame(far, _cut=first(rc.frame(far)))
        check('4. a round keep-out off the corner takes what it covers, not the box round it: the lanes fit', rc.K - S(Ff) > 3 and
              wf.ring_over(far, Ff) == 0, (rc.K - S(Ff), wf.ring_over(far, Ff)))
    finally:
        rc.board = plain
    if not hasattr(wf, 'short_rings'):
        check('4. a told cut is counted', False, 'nothing counts it')
        return
    cut = F.group.pt(F.dcut)
    told = rc.bench(none, cut=cut)
    Ft = rc.frame(told)
    said = wf.short_rings(told, Ft)
    check('4. a told cut is taken as it is, and said to send more round than fit, with the lanes and what bounds them',
          rc.K - S(Ft) == north and 'more than fit on all layers' in said and 'edge' in said and sum(n in said for n in Ft.cls) >= 4, said)
    one = rc.bench(rc.TIGHT + 0.35, cut=cut)              # (two lanes' room a layer, all of them ending on the front)
    said = wf.short_rings(one, rc.frame(one))
    check('4. ...where all fit but not on the one layer they lie on, that is said', 'on F.Cu of those' in said and 'all layers' not in said, said)
    roomy = rc.bench(rc.QX + 12.0, cut=cut)
    check('4. ...and nothing said where they fit', wf.short_rings(roomy, rc.frame(roomy)) == '', wf.short_rings(roomy, rc.frame(roomy)))


def main():
    try:
        import round_room as rr
    except ImportError as exc:
        check('1-3. the room round a part is counted (round_room)', False, exc)
    else:
        strips(rr)
        rounds(rr)
    frames()
    print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
