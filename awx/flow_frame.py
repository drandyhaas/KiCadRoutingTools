#!/usr/bin/env python3
"""The pair's FLOW FRAME: the chain runs every array pair in one pose.

The routing lattice's symmetries are the eight poses of a square --
four quarter turns, each with or without a mirror. The mirror half is
the chirality frame (braid.setup's turn-over);
this is the quarter-turn half. A board is turned, as a FILE, by the
exact quarter turn that points the pair's source-to-destination
direction along +x, every stage of the chain runs on that file
unchanged, and the result is turned back. A pair dropped at any of the
four angles is then the identical computation to the letter -- there is
nothing to hunt stage by stage, because every stage sees one board.
Measured before this (tmp/frame/rot11.out, the engine's own quarter-turn
frame on): the fanout identical in all four poses, R0 = R180 through
the chain to the segment, R90 = R270 to the segment, and the two pairs
differing from each other by the plan's compass faces and the braid's
octilinear search leaning on one axis.

Exactness: the turn is (dx, dy) -> (-dy, dx) about a point on the 0.1
mm lattice, no trigonometry, so every routing grid (0.1 / 0.05 / 0.025,
all anchored at the origin) is its own image and a turned file turned
back is the file. Coordinates are written as KiCad writes them (six
decimals). Footprints turn by their placement (the stored angle runs
the other way from the geometric turn: it goes DOWN by the turn, the
pads' absolute angles with it), everything else by its global points.
Self-verifies by re-parsing.

Which pose: the centroid of the run's source pads to the centroid of
its destination pads; the quarter turn k that makes that vector's
dominant component +x (a tie between |dx| and |dy| goes to x). Near a
diagonal a small move of a part flips k -- either frame is a legitimate
run and both are translation-invariant; it is a knife edge like K41's,
not a defect.

usage: flow_frame.py quarter BOARD DEST NET[,NET...]   -> "k cx cy"
       flow_frame.py turn IN OUT K CX CY                 (K may be negative)
"""
import os
import re
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
from kicad_parser import TRANSFORM_NODE_RE, parse_kicad_pcb  # noqa: E402

LATTICE = 0.1          # the turn's centre: a multiple of every routing grid
POINT_TOKENS = ('start', 'end', 'center', 'mid', 'xy', 'at')


def _q(dx, dy, k):
    """R(+90 k) in the parser's convention: (dx, dy) -> (-dy, dx)."""
    for _ in range(k % 4):
        dx, dy = -dy, dx
    return dx, dy


def _fmt(v):
    t = f'{v:.6f}'.rstrip('0').rstrip('.')
    return '0' if t in ('', '-0') else t


def dest_refs(dest):
    """the destination parts a run's DEST names, the frame's first: 'U2', or 'U4+U3' -- one source, two ends, taken as
    one destination (whole_frame.Group)"""
    return [r for r in str(dest).split('+') if r]


def quarter_of(pcb, dest, names):
    """(k, cx, cy): the quarter turn that points the run's source-to-
    destination centroid vector along +x, and the lattice point nearest
    the destination array's centre to turn about (DEST naming several
    parts: their pads together, about the first's centre)."""
    from coherent_nets import namer
    sn = namer(pcb)
    src, dst = [], []
    dests = set(dest_refs(dest))
    for nid, net in pcb.nets.items():
        nm = sn(net.name)
        if nm not in names:
            continue
        for p in net.pads:
            (dst if p.component_ref in dests else src).append((p.global_x, p.global_y))
    if not src or not dst:
        return 0, 0.0, 0.0
    sx = sum(p[0] for p in src) / len(src)
    sy = sum(p[1] for p in src) / len(src)
    dx = sum(p[0] for p in dst) / len(dst) - sx
    dy = sum(p[1] for p in dst) / len(dst) - sy
    # the turn k for which the turned vector has the largest x (ties: the
    # smaller k), keys to a nanometre so a diagonal is a deterministic tie
    best = max(range(4), key=lambda k: (round(_q(dx, dy, k)[0], 6), -k))
    fp = pcb.footprints[dest_refs(dest)[0]]
    cx = round(fp.x / LATTICE) * LATTICE
    cy = round(fp.y / LATTICE) * LATTICE
    return best, cx, cy


def turn_for_ends(pcb, src, dest, names):
    """(k, cx, cy): quarter_of's turn, unless it leaves the arrays' own pad boxes -- the source's centre to the trunk's
    destination's, the frame the ends plan in -- more beside each other than ahead; then the boxes' turn.
    The bus's balls off to one side of a large source can point their centroid a quarter off the arrays' line, and the
    ends refuse that bench (whole_ctx's guard reads the boxes the same way for a partial run)"""
    k, cx, cy = quarter_of(pcb, dest, names)
    boxes = []
    for ref in (src, dest_refs(dest)[0]):
        ps = pcb.footprints[ref].pads
        boxes.append((min(p.global_x for p in ps), min(p.global_y for p in ps),
                      max(p.global_x for p in ps), max(p.global_y for p in ps)))
    (s0, s1, s2, s3), (d0, d1, d2, d3) = boxes
    bx, by = (d0 + d2 - s0 - s2) / 2, (d1 + d3 - s1 - s3) / 2
    tx, ty = _q(bx, by, k)
    if tx > 0 and abs(ty) <= tx:
        return k, cx, cy
    return max(range(4), key=lambda k_: (round(_q(bx, by, k_)[0], 6), -k_)), cx, cy


def _next_list(names, deep=3):
    """the pattern that goes on, in a board's text, to the next list that may hold a point: its name in group 1, or the end of a list in group 2
    (neither: the text's end). STEPPED OVER ON THE WAY, in one stride: plain text, strings, and every list, up to `deep` lists deep, that
    neither is one of `names` nor holds one -- a segment's width and net, a part's drawing. (A string ends as this reader ends it: at the
    first quote no backslash stands before)"""
    string = r'"[^"]*(?:(?<=\\)"[^"]*)*(?<!\\)"'
    other = rf'(?!(?:{"|".join(names)})(?:[ \t\n()]|\Z))'
    still = string
    for _ in range(deep):
        still = rf'\({other}[^()"]*(?:(?:{still})[^()"]*)*\)|{string}'
    return re.compile(rf'[^()"]*(?:(?:{still})[^()"]*)*(?:\(([^ \t\n()]*)|(\))|\Z)')


# (inside a part only its own place turns, and what stands in a zone of its own)
ON_BOARD, IN_PART = _next_list(POINT_TOKENS), _next_list(('at', 'transform', 'zone'))


def turn_text(txt, k, cx, cy):
    """The board file turned by k quarter turns about (cx, cy).

    What turns, and what must not (2026-09-19, the zynq article):

    * OUTSIDE a footprint every point token turns, at ANY depth: a
      segment's `start`/`end` sit two levels down, but a `gr_poly`'s
      `xy` sit three (under `pts`) and a zone's outline four (under
      `polygon` / `pts`). The first version turned depth 2 only, so a
      board-level copper polygon (#337, the net-tagged `gr_poly`) and
      every zone stayed where they were while the pads moved -- on a
      bench with neither it was invisible, on the zynq article the
      verifier caught the polygon (its segments) and the chain refused
      the pair (README TODO 6).
    * INSIDE a footprint the `fp_*` shapes are LOCAL (they travel with
      the placement), so only the footprint's own `at` turns (KiCad 11's
      `(transform (translate x y) (rotate r) (scale 1 1))`); a stored
      angle that is ABSOLUTE -- the pad's, and the text's (`fp_text` /
      `property`), both of which KiCad stores in the board frame -- goes
      DOWN by the turn so the part keeps its geometry. A ZONE nested in
      a footprint (#478) is the one exception: its points are BOARD
      coordinates, so it turns like a board-level zone.
    """
    deg = (90.0 * k) % 360.0
    ABS_ANGLE_PARENTS = ('pad', 'fp_text', 'property')

    def rot(x, y):
        dx, dy = _q(x - cx, y - cy, k)
        return cx + dx, cy + dy

    def nums_of(j):
        kk = txt.index(')', j)
        parts = txt[j:kk].split()
        try:
            return kk, parts, [float(v) for v in parts]
        except ValueError:
            return kk, parts, None

    out, done, i = [], 0, 0             # (`done`: how far the text stands in `out`)
    stack, in_fp, in_zone = [], 0, 0    # (the lists open here, and how many of them are a footprint, a zone)
    while True:
        m = (IN_PART if in_fp and not in_zone else ON_BOARD).match(txt, i)
        if m is None or m[1] is None and m[2] is None:
            break
        i = m.end()
        if m[2]:
            if stack:
                name = stack.pop()
                in_fp, in_zone = in_fp - (name == 'footprint'), in_zone - (name == 'zone')
            continue
        name, at, j = m[1], m.start(1) - 1, m.end(1)
        parent = stack[-1] if stack else None
        turned = None
        if name == 'transform' and parent == 'footprint' and len(stack) == 2:
            pose = TRANSFORM_NODE_RE.match(txt, at)
            if pose:
                x, y = rot(float(pose[1]), float(pose[2]))
                turned = (f'(transform (translate {_fmt(x)} {_fmt(y)}) '
                          f'(rotate {(float(pose[3] or 0) - deg) % 360:g}) (scale 1 1))')
                kk = pose.end() - 1
        elif name in POINT_TOKENS:
            if in_fp and name == 'at' and parent in ABS_ANGLE_PARENTS \
                    and stack[-2] == 'footprint':
                # position LOCAL, stored angle ABSOLUTE: the angle alone
                kk, parts, nums = nums_of(j)
                if nums and len(nums) >= 2:
                    a0 = nums[2] if len(nums) > 2 else 0.0
                    turned = f'({name} {parts[0]} {parts[1]} {(a0 - deg) % 360:g})'
            elif (not in_fp) \
                    or (name == 'at' and parent == 'footprint' and len(stack) == 2) \
                    or in_zone:
                kk, parts, nums = nums_of(j)
                if nums and len(nums) >= 2:
                    x, y = rot(nums[0], nums[1])
                    rest = ''
                    if name == 'at' and parent == 'footprint' and len(nums) == 2:
                        rest = f' {(-deg) % 360:g}'
                    elif len(nums) > 2:
                        if name == 'at':
                            rest = f' {(nums[2] - deg) % 360:g}'
                        else:
                            rest = ' ' + ' '.join(f'{v:g}' for v in nums[2:])
                    turned = f'({name} {_fmt(x)} {_fmt(y)}{rest})'
        if turned is not None:
            out += (txt[done:at], turned)
            done = i = kk + 1
            continue
        # (from its bracket on: a name with a quote in it begins a string)
        i = at + 1
        stack.append(name)
        in_fp, in_zone = in_fp + (name == 'footprint'), in_zone + (name == 'zone')
    out.append(txt[done:])
    return ''.join(out)


def _canon_rect(sx, sy, tilt):
    """A pad rectangle as (long, short, angle of the long axis mod 180);
    a square is its own image under every quarter turn."""
    if abs(sx - sy) <= 1e-3:
        return sx, sy, 0.0
    if sx >= sy:
        return sx, sy, tilt % 180.0
    return sy, sx, (tilt + 90.0) % 180.0


def _same_rect(a, b):
    da = (a[2] - b[2] + 90.0) % 180.0 - 90.0
    return abs(a[0] - b[0]) <= 1e-3 and abs(a[1] - b[1]) <= 1e-3 and abs(da) <= 0.01


# (a board's every sibling, copy_board.SIBLING_EXTS -- the project, the local settings, the rules and the brief --
# and the ladder: a turned board without its brief or rules was graded and handed on without them, #1316)
from copy_board import SIBLING_EXTS as _SIBLING_EXTS  # noqa: E402
SIBLINGS = tuple(_SIBLING_EXTS) + ('.ladder.txt',)


ART_TOL = 0.05              # a drawn copper shape's box, turned, against its box on the turned board (mm)


def turn_file(src, dst, k, cx, cy):
    """Write `src` turned by k quarter turns about (cx, cy) to `dst`,
    its siblings copied, and verify the pads, segments and vias against
    the same turn of the parsed original. Returns the list of faults."""
    k %= 4
    pcb0 = parse_kicad_pcb(src)
    txt = turn_text(open(src, encoding='utf-8').read(), k, cx, cy)
    with open(dst, 'w', encoding='utf-8') as f:
        f.write(txt)
    for ext in SIBLINGS:
        side = os.path.splitext(src)[0] + ext
        if os.path.exists(side):
            shutil.copy(side, os.path.splitext(dst)[0] + ext)

    def rot(x, y):
        dx, dy = _q(x - cx, y - cy, k)
        return cx + dx, cy + dy

    def near(a, b, tol=0.002):
        return abs(a[0] - b[0]) < tol and abs(a[1] - b[1]) < tol

    pcb1 = parse_kicad_pcb(dst)
    bad = []
    for ref, f0 in pcb0.footprints.items():
        f1 = pcb1.footprints.get(ref)
        if f1 is None or len(f1.pads) != len(f0.pads):
            bad.append(f'footprint {ref} missing or pad count differs')
            continue
        for p0, p1 in zip(f0.pads, f1.pads):
            if not near(rot(p0.global_x, p0.global_y), (p1.global_x, p1.global_y)):
                bad.append(f'pad {ref}.{p0.pad_number}')
            # the pad as an ORIENTED rectangle: the parser folds an
            # orthogonal pad onto the board axes (sizes swapped at ~90)
            # and leaves a tilted one as drawn with the residual tilt,
            # so a size-swap rule is wrong for any part at 45 (C139 on
            # the zynq article); compare (long, short, long-axis angle)
            # against the original's turned by 90 k
            if not _same_rect(_canon_rect(p0.size_x, p0.size_y, p0.rect_rotation + 90.0 * k),
                              _canon_rect(p1.size_x, p1.size_y, p1.rect_rotation)):
                bad.append(f'pad {ref}.{p0.pad_number} extents')
    if len(pcb0.segments) != len(pcb1.segments) or len(pcb0.vias) != len(pcb1.vias):
        bad.append('segment/via counts differ')
    if len(pcb0.zones) != len(pcb1.zones):
        bad.append('zone counts differ')
    for z0, z1 in zip(pcb0.zones, pcb1.zones):
        if len(z0.polygon) != len(z1.polygon) or any(
                not near(rot(*q0), q1) for q0, q1 in zip(z0.polygon, z1.polygon)):
            bad.append(f'zone {z0.net_name or z0.net_id} on {z0.layer}')
            break
    # (the TRACKS one by one; a drawn copper shape's outline -- a net's art, a footprint's tab: the parser's chords of
    # it, from wherever the shape starts -- by its box on each layer and net: the same shape turned is the same copper
    # under other chords, and read chord by chord a board with a net's copper art failed every turn but none)
    tr0 = [s_ for s_ in pcb0.segments if not getattr(s_, 'graphic', False)]
    tr1 = [s_ for s_ in pcb1.segments if not getattr(s_, 'graphic', False)]
    if len(tr0) != len(tr1):
        bad.append('track counts differ')
    for s0, s1 in zip(tr0, tr1):
        if not near(rot(s0.start_x, s0.start_y), (s1.start_x, s1.start_y)) \
                or not near(rot(s0.end_x, s0.end_y), (s1.end_x, s1.end_y)):
            bad.append('segment')
            break

    def art_boxes(pcb, turned):
        out = {}
        for s_ in pcb.segments:
            if not getattr(s_, 'graphic', False):
                continue
            for x_, y_ in ((s_.start_x, s_.start_y), (s_.end_x, s_.end_y)):
                x_, y_ = rot(x_, y_) if turned else (x_, y_)
                b_ = out.setdefault((s_.layer, s_.net_id), [x_, y_, x_, y_])
                b_[0], b_[1], b_[2], b_[3] = min(b_[0], x_), min(b_[1], y_), max(b_[2], x_), max(b_[3], y_)
        return out
    a0, a1 = art_boxes(pcb0, True), art_boxes(pcb1, False)
    if set(a0) != set(a1) or any(max(abs(u_ - v_) for u_, v_ in zip(a0[k_], a1[k_])) > ART_TOL for k_ in a0):
        bad.append('drawn copper')
    for v0, v1 in zip(pcb0.vias, pcb1.vias):
        if not near(rot(v0.x, v0.y), (v1.x, v1.y)):
            bad.append('via')
            break
    if bad:
        os.remove(dst)
    return bad


def main():
    if len(sys.argv) >= 5 and sys.argv[1] == 'quarter':
        board, dest, names = sys.argv[2], sys.argv[3], set(sys.argv[4].split(','))
        k, cx, cy = quarter_of(parse_kicad_pcb(board), dest, names)
        print(f'{k} {_fmt(cx)} {_fmt(cy)}')
        return 0
    if len(sys.argv) >= 7 and sys.argv[1] == 'turn':
        src, dst = sys.argv[2], sys.argv[3]
        k, cx, cy = int(sys.argv[4]), float(sys.argv[5]), float(sys.argv[6])
        bad = turn_file(src, dst, k, cx, cy)
        if bad:
            print('TURN FAILED: ' + '; '.join(bad[:6]))
            return 2
        print(f'wrote {dst}: {k % 4} quarter turn(s) about ({_fmt(cx)}, {_fmt(cy)})')
        return 0
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(main())
