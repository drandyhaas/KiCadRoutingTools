"""whole_frame.py -- the whole route's OWN frame of a bench, read off the board's geometry alone: no other planner's
decisions (the braid's corridors, branches, launch offsets or planned paths) enter it.

  lanes      every lane from the source part to the destination part (a differential pair one lane)
  trunk      a straight spine from the source's pad box through the destination's: a lane's route coordinate u is s
             along it, from its ENTRY (its tooth on the spine)
  classes    the face of the destination's pad box a lane berths on: the near (west) face ends in the trunk (its
             END, its berth on the spine); the north and south faces ride a RING; the far (east) face is cut between
             the two rings at its widest gap
  arrival    H0: the first lane that berths on the near face (or, with none there, where the trunk meets the
             berths' box); a ring's lanes leave the trunk at its START, Hk, stepped back from the arrival line out of
             the ring's hull -- ahead of the destination's corner and whatever hugs it
  rings      one per class, round the destination: the octilinear hull of its pads and the class's berth stubs a lane
             pitch out (braid.ring_spine), passing outside the near-face berths and the other parts' pads that hug
             the destination, starting at Hk -- a lane pitch inside the ring's innermost lane on the arrival line,
             stepped back along the trunk until it clears that hull by two lane pitches -- and running round the way
             the lanes' paths sweep
  orders     the two the solve inverts, both north to south: the teeth round the source's pad box (unrolled at a cut
             on its far face, src_cut: the gap between its teeth that crosses the fewest lanes) and the berths round
             the destination's (unrolled at the far-face cut)
  lead-ins   a tooth on the source's far face (the face its escape leaves by, tooth_face) goes round the source's
             corner on its side of that cut: straight out of the face, along it and round the corner, nested in its
             side's launch order, to a START beside the side face, where the trunk takes it as a side face's lane
  reference  each lane's taut path in the trunk frame: the side of each island it passes, until the geometry flips it
  group      (DEST naming several parts, 'J1+U3+U5': one source, several ends) ONE destination: the parts' copper
             boxes joined into one outline, its order a walk round it, its front the hull's edges facing the source,
             a lane's place where it enters the group -- out of a pocket's mouth, under a part, or on the outline
             (Group); the trunk runs to the group, its rings round all of it

A far-face tooth still INSIDE the source's array (a ball's via, its lane not yet out of the field) has no way round
the source, and is refused by name."""
import collections
import math

import numpy as np

import board_rules
import braid as bd
import change_places
import corridor as cr

FACES = ('E', 'N', 'W', 'S')          # a tie between faces goes to the first
SLOPE_MAX = 8.0                       # the steepest a lane runs to its spine (whole_geo's slope cap, side_switch's)


def side_switch(SB, DB, column=0.1):
    """{(tooth face, ring): whether a lane can pass the source's box SB on its TOOTH's side ('N' or 'S': the side face
    it leaves by) and the destination's box DB on the OTHER side (its ring round it) -- along the trunk as the frame
    lays it (frame(): the straight spine from SB's centre to DB's), its offset changing at most SLOPE_MAX a unit of
    the spine from one column (`column` mm) to the next, as the geometry's (whole_geo). The offsets the lane can reach
    carried column by column from SB's centre to DB's, each box's on its own side held: none left, no geometry lays
    the lane. Two parts standing diagonally, their facing corners nearly level along the spine, leave a lane only the
    columns between those corners to change sides in"""
    ca = ((SB[0] + SB[2]) / 2, (SB[1] + SB[3]) / 2)
    cb = ((DB[0] + DB[2]) / 2, (DB[1] + DB[3]) / 2)
    L = math.hypot(cb[0] - ca[0], cb[1] - ca[1])
    if L < 1e-9:
        return {('S', 'N'): True, ('N', 'S'): True}
    d = ((cb[0] - ca[0]) / L, (cb[1] - ca[1]) / L)
    n = (d[1], -d[0])                   # (the offset's sign: positive toward the north, the smaller y)

    def across(b, s):
        # (the box's offsets on the column at s, or None where the column misses it)
        p = (ca[0] + s * d[0], ca[1] + s * d[1])
        lo, hi = -math.inf, math.inf
        for p0, nk, b0, b1 in ((p[0], n[0], b[0], b[2]), (p[1], n[1], b[1], b[3])):
            if abs(nk) < 1e-12:
                if not b0 <= p0 <= b1:
                    return None
                continue
            a_, c_ = (b0 - p0) / nk, (b1 - p0) / nk
            lo, hi = max(lo, min(a_, c_)), min(hi, max(a_, c_))
        return (lo, hi) if lo <= hi else None
    out = {}
    for f_, r_ in (('S', 'N'), ('N', 'S')):
        lo, hi, ok = -math.inf, math.inf, True
        for k in range(int(L / column) + 1):
            s = k * column
            lo, hi = lo - SLOPE_MAX * column, hi + SLOPE_MAX * column
            a, b = across(SB, s), across(DB, s)
            if a is not None:
                lo, hi = (lo, min(hi, a[0])) if f_ == 'S' else (max(lo, a[1]), hi)
            if b is not None:
                lo, hi = (max(lo, b[1]), hi) if r_ == 'N' else (lo, min(hi, b[0]))
            if lo > hi:
                ok = False
                break
        out[(f_, r_)] = ok
    return out


class PairSplit(SystemExit):
    """build's stop on a bench whose pair has another lane's end between its tips on its layer -- a SystemExit, as
    every stage's stop is, carrying `splits` [(pair, 'tooth' | 'berth', [the lanes between its tips])] for a caller
    that repairs rather than stops (fanout_from_plan: a fanout never hands back a split pair)"""

    def __init__(self, splits, msg):
        super().__init__(msg)
        self.splits = splits


class FarFace(SystemExit):
    """build's stop on a bench with a lane's tooth on the source's far face still inside the array (no lead-in round
    the source from there) -- carrying `lanes`, for a caller that repairs rather than stops (fanout_from_plan's audit:
    the next round frees those teeth)"""

    def __init__(self, lanes, msg):
        super().__init__(msg)
        self.lanes = lanes


def box_of(pcb, ref):
    ps = pcb.footprints[ref].pads
    return (min(p.global_x for p in ps), min(p.global_y for p in ps),
            max(p.global_x for p in ps), max(p.global_y for p in ps))


def grown(b, pts):
    """the pad box b grown by how far outside it the terminals pts sit: their median distance, read off the board"""
    d = [max(b[0] - x, x - b[2], b[1] - y, y - b[3]) for (x, y) in pts]
    d = sorted(v for v in d if v > 0)
    # the median (numpy's own value: the middle, or the mean of the two middles) -- in python: called for every
    # candidate the ends model scores, numpy's overhead on a few dozen values was a tenth of the search
    n = len(d)
    m = (d[n // 2] if n % 2 else (d[n // 2 - 1] + d[n // 2]) / 2) if n else 0.0
    return (b[0] - m, b[1] - m, b[2] + m, b[3] + m)


def via_in_box(v, b):
    """via `v` stands in box `b` (an array's pad box grown to its stub ends' line): its barrel reaching the box. A
    dog-bone's via at its stub's end stands ON that line, and the box is grown by the MEDIAN of the stubs' standoffs --
    a face whose stubs end a hair short of it (the board's coordinates written to a tenth of a micron) left its berths'
    vias outside by that hair, read as no via ends: the solve held those lanes to the stub's layer there, and each via
    laid joined nothing"""
    r = (getattr(v, 'size', 0.0) or 0.0) / 2
    return b[0] - r <= v.x <= b[2] + r and b[1] - r <= v.y <= b[3] + r


def face(p, b):
    x, y = p
    d = {'E': abs(x - b[2]), 'N': abs(y - b[1]), 'W': abs(x - b[0]), 'S': abs(y - b[3])}
    return min(FACES, key=d.get)


def cut(ys, lo, hi):
    """the cut on a far face: the middle of the widest gap along it, the face's two ENDS counted as gap ends -- two
    berths together near one end go round the same ring (counted between the berths alone, any two were split
    between the rings, and one crossed the whole bundle)"""
    pts = [lo] + sorted(ys) + [hi]
    i = max(range(len(pts) - 1), key=lambda i: pts[i + 1] - pts[i])
    return (pts[i] + pts[i + 1]) / 2


def in_frame(spine, path):
    """a path as (s, o) on the spine, s rising (a point that does not advance is dropped) -- its points projected at
    once (Spine.project, the same floats as one at a time)"""
    out = []
    if not len(path):
        return out
    ss, os_ = spine.project([float(p[0]) for p in path], [float(p[1]) for p in path])
    for s, o in zip(ss.tolist(), os_.tolist()):
        if not out or s > out[-1][0] + 1e-9:
            out.append((float(s), float(o)))
    return out


def _dense(path, step):
    """the polyline `path` with points no more than `step` apart"""
    out = [tuple(map(float, path[0]))]
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        k = max(1, int(math.ceil(math.hypot(bx - ax, by - ay) / step)))
        out += [(ax + (bx - ax) * i / k, ay + (by - ay) * i / k) for i in range(1, k + 1)]
    return out


def perim_d(p, DB, ycut):
    """where p lies round the destination's box DB, unrolled from the far (east) face's cut ycut: north first"""
    x0, y0, x1, y1 = DB
    W_, H_ = x1 - x0, y1 - y0
    x, y = p
    sd = face(p, DB)
    if sd == 'E' and y <= ycut:
        return ycut - y
    if sd == 'N':
        return (ycut - y0) + (x1 - x)
    if sd == 'W':
        return (ycut - y0) + W_ + (y - y0)
    if sd == 'S':
        return (ycut - y0) + W_ + H_ + (x - x0)
    return (ycut - y0) + 2 * W_ + H_ + (y1 - y)


def far_cut(cut):
    """whether `cut` stands on the far face: a far face's y (the whole frame's own), or ('E', y)"""
    return not isinstance(cut, (tuple, list)) or cut[0] == 'E'


def cut_point(cut, DB):
    """the point round box DB a cut stands at: a far-face y, or (face, its coordinate along that face -- x on the north
    and south faces, y on the far one)"""
    x0, y0, x1, y1 = DB
    if not isinstance(cut, (tuple, list)):
        return (x1, float(cut))
    f, v = cut[0], float(cut[1])
    return {'E': (x1, v), 'N': (v, y0), 'S': (v, y1)}[f]


def perim_c(p, DB, cut):
    """where p lies round the destination's box DB unrolled from a cut ANYWHERE round it but its facing face (a far-face
    y as perim_d takes it, or (face, coordinate): cut_point), north first -- perim_d's own arithmetic on the far face"""
    if far_cut(cut):
        return perim_d(p, DB, float(cut[1]) if isinstance(cut, (tuple, list)) else cut)
    W_, H_ = DB[2] - DB[0], DB[3] - DB[1]
    return (perim_d(p, DB, DB[1]) - perim_d(cut_point(cut, DB), DB, DB[1])) % (2 * (W_ + H_))


def ring_side(p, DB, cut):
    """the ring a berth at p is reached by with the destination's cut at `cut`: 'N' (round the north, before the
    facing face in the unrolling), 'S' (round the south, after it), or None on the facing face (the trunk's). With
    the cut on the far face, the far face's berths north of it go round the north, as they always have"""
    f_ = face(p, DB)
    if f_ == 'W':
        return None
    if far_cut(cut):
        if f_ == 'E':
            return 'N' if p[1] <= float(cut[1] if isinstance(cut, (tuple, list)) else cut) else 'S'
        return f_
    return 'N' if perim_c(p, DB, cut) < perim_c((DB[0], DB[1]), DB, cut) else 'S'


def cut_gaps(pts, DB, avoid=()):
    """the cuts to try round the destination's box DB: one in each gap between two neighbouring berths `pts` round it
    (a gap may turn a corner), but the facing face's -- each as cut_point takes it. A cut anywhere in one gap makes the
    same orders; a cut ANYWHERE is a lane's way round the destination for every lane past it (WINDING: a berth past the
    far face reached round the other side). Within its gap a cut stands in the middle of the widest stretch clear of
    the points `avoid` (every exit a berth could be laid at): at the gap's middle, another exit of a lane's menu stood
    there, the fanout laid that lane's berth on it, and the frame's orders were no longer the ones the ends model
    priced (s4_bulgeW: 16 crossings planned for 13)"""
    x0, y0, x1, y1 = DB
    W_, H_ = x1 - x0, y1 - y0
    P = 2 * (W_ + H_)
    us = sorted({round(perim_d(p, DB, y0), 6) for p in pts})
    av = sorted({round(perim_d(p, DB, y0), 6) for p in avoid})
    out = []
    for i, a in enumerate(us):
        b = us[(i + 1) % len(us)] + (P if i == len(us) - 1 else 0.0)
        if b - a < 1e-6:
            continue
        inner = sorted(v + (P if v < a else 0.0) for v in av if a < v < b or a < v + P < b)
        stops = [a] + inner + [b]
        j = max(range(len(stops) - 1), key=lambda j: stops[j + 1] - stops[j])
        m = ((stops[j] + stops[j + 1]) / 2) % P
        # (back to a face: unrolled from the north-east corner, north face west, facing face south, south face east,
        # far face north)
        # (...a middle AT a corner of the facing face is the facing face's: read to the micron it stands on that
        # face's own end, where no cut may -- a gap whose middle fell on the north-west corner was offered as a cut
        # on the north face and refused as one on the facing face, and the model stopped)
        if m < W_ - 1e-3:
            out.append(('N', x1 - m))
        elif m <= W_ + H_ + 1e-3:
            continue                    # (the facing face: its berths are the trunk's)
        elif m < 2 * W_ + H_:
            out.append(('S', x0 + (m - W_ - H_)))
        else:
            out.append(('E', y1 - (m - 2 * W_ - H_)))
    return out


def cut_sig(pts, DB, cut):
    """the berths `pts` (indices) in the order a cut unrolls them: two cuts with one signature make the same orders"""
    return tuple(sorted(range(len(pts)), key=lambda i: (perim_c(pts[i], DB, cut), i)))


def perim_s(p, SB, scut=None):
    """where p lies round the source's box SB, unrolled from the far (west) face's cut `scut` (a y on it; None its
    middle): north first -- a tooth on the far face north of the cut goes round the north, south of it round the
    south"""
    sx0, sy0, sx1, sy1 = SB
    sW, sH = sx1 - sx0, sy1 - sy0
    scut = (sy0 + sy1) / 2 if scut is None else float(scut)
    x, y = p
    sd = face(p, SB)
    if sd == 'W' and y <= scut:
        return scut - y
    if sd == 'N':
        return (scut - sy0) + (x - sx0)
    if sd == 'E':
        return (scut - sy0) + sW + (y - sy0)
    if sd == 'S':
        return (scut - sy0) + sW + sH + (sx1 - x)
    return (scut - sy0) + 2 * sW + sH + (sy1 - y)


TIE_MM = 0.005                         # exits nearer than this round a box are ONE exit


def tie_rank(vals):
    """{key: the index of its TIE CLUSTER} for {key: place round a box}: places within TIE_MM of the one before them
    are one exit -- two lanes leaving one point on two layers, a stack -- whose lanes may leave in either order; their
    order there is decided by the other end, so a tie never makes a crossing (broken by the lanes' index instead, a
    tie made crossings the ends model could not see: on one escape bus all ten it missed were stacks)"""
    out, k_, prev = {}, -1, None
    for key, v in sorted(vals.items(), key=lambda kv: kv[1]):
        if prev is None or v - prev > TIE_MM:
            k_ += 1
        out[key] = k_
        prev = v
    return out


def tooth_face(p, SB, d=None):
    """the face of the source's box SB a tooth at p leaves by: the one its escape `d` points out of, where the escape
    runs along an axis -- else the face nearest it. Read by nearness alone, an exit past the north face beside the far
    corner, or a ball's via whose escape runs north, was a far-face tooth"""
    if d is not None:
        dx, dy = float(d[0]), float(d[1])
        L = math.hypot(dx, dy)
        if L > 1e-9 and max(abs(dx), abs(dy)) > 0.9 * L:
            return ('E' if dx > 0 else 'W') if abs(dx) > abs(dy) else ('S' if dy > 0 else 'N')
    return face(p, SB)


def src_cut(ys, lo, hi, rank=None):
    """the cut on the source's far face (`ys` its teeth's y, the face from lo to hi): the middle of the gap that splits
    them with the fewest crossings -- `rank(cut)` the crossings a cut makes (None: the widest gap, cut's) -- the widest
    such gap on a tie. A far-face tooth north of the cut goes round the north (perim_s), outside every lane of the
    north face, so the cut decides which lanes it crosses: in the middle of the face, two far teeth whose berths both
    lie north were split, and the southern one crossed the whole bus"""
    pts = [lo] + sorted(ys) + [hi]
    gaps = [(pts[i + 1] - pts[i], (pts[i] + pts[i + 1]) / 2) for i in range(len(pts) - 1)]
    if rank is None:
        return max(gaps)[1]
    return min(gaps, key=lambda g: (rank(g[1]), -g[0], g[1]))[1]


HALF_G = 0.0125      # half the router's grid step: a lead-in's bar off the grid, as the audit's static bar adds it


def _seg_box(a, b, box):
    """the least distance between the segment a-b and the axis-aligned box (x0, y0, x1, y1): 0 where they meet"""
    x0, y0, x1, y1 = box
    inside = lambda p: x0 <= p[0] <= x1 and y0 <= p[1] <= y1
    if inside(a) or inside(b):
        return 0.0
    edges = [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]

    def pt_seg(p, q, r):
        dx, dy = r[0] - q[0], r[1] - q[1]
        l2 = dx * dx + dy * dy
        t = 0.0 if l2 < 1e-18 else max(0.0, min(1.0, ((p[0] - q[0]) * dx + (p[1] - q[1]) * dy) / l2))
        return math.hypot(p[0] - q[0] - t * dx, p[1] - q[1] - t * dy)

    def cross(p, q, r, s_):
        o = lambda u, v, w: (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0])
        return o(p, q, r) * o(p, q, s_) < 0 and o(r, s_, p) * o(r, s_, q) < 0
    if any(cross(a, b, e0, e1) for e0, e1 in edges):
        return 0.0
    return min([pt_seg(a, e0, e1) for e0, e1 in edges] + [pt_seg(b, e0, e1) for e0, e1 in edges]
               + [pt_seg(c_, a, b) for c_ in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))])


def lead_obstacles(ctx, src, dest, SB, run_ids):
    """the copper a LEAD-IN may meet outside the source's box: other parts' pads, other nets' vias and tracks -- [(box
    (x0, y0, x1, y1), its layers: None for every layer)] (lead_ins goes round it)"""
    out = []
    for ref_, fp_ in ctx.pcb.footprints.items():
        if ref_ in (src, dest):
            continue
        for p_ in fp_.pads:
            Ls = [L for L in p_.layers if L.endswith('.Cu')]
            if not Ls and not (p_.drill or 0) > 0:
                continue
            hx, hy = (p_.size_x or 0.0) / 2, (p_.size_y or 0.0) / 2
            if p_.pad_type == 'np_thru_hole':
                hx = hy = (p_.drill or 0.0) / 2
            allL = (p_.drill or 0) > 0 or '*.Cu' in p_.layers
            out.append(((p_.global_x - hx, p_.global_y - hy, p_.global_x + hx, p_.global_y + hy),
                        None if allL else set(Ls)))
    for v_ in getattr(ctx, 'base_vias', None) or ctx.pcb.vias:
        if v_.net_id not in run_ids:
            r_ = v_.size / 2
            out.append(((v_.x - r_, v_.y - r_, v_.x + r_, v_.y + r_), None))
    for s_ in getattr(ctx, 'base_segments', None) or ctx.pcb.segments:
        if s_.net_id not in run_ids and not getattr(s_, 'graphic', False):
            w_ = s_.width / 2
            out.append(((min(s_.start_x, s_.end_x) - w_, min(s_.start_y, s_.end_y) - w_,
                         max(s_.start_x, s_.end_x) + w_, max(s_.start_y, s_.end_y) + w_), {s_.layer}))
    # (inside the source's box: the array's own field, which the lead-ins leave by the far face's teeth)
    return [(b_, L_) for b_, L_ in out if not (b_[0] >= SB[0] and b_[2] <= SB[2] and b_[1] >= SB[1] and b_[3] <= SB[3])]


def _nests(mem, layer):
    """a side's far-face lanes in their NESTS: one a LAYER (`layer(n)`, a lead-in's own), each nested by itself and
    kept off its own layer's copper alone -- a hand's lead-ins round a chip are a nest a layer, close to it, the back
    layer's passives over the inner layers' lanes. As ONE nest a lane's room apart whatever their layers, nine lanes
    on three layers were pushed 4.9 mm out of the far face by pads on the back layer only, and in sight of the other
    buses 17 mm, in among another bus's lanes. All in one where no layer is told"""
    if not mem:
        return []
    if layer is None:
        return [list(mem)]
    by = {}
    for n in mem:
        by.setdefault(layer(n), []).append(n)
    return list(by.values())


def lead_ins(F, far, scut, width, SB, obst=(), layer=None):
    """{lane: [points]}: each far-face lane's LEAD-IN, from its tooth round the source's corner to its START on the
    north or south face (F.start). The trunk frame cannot carry a lane along the far face -- its columns stand across
    the spine, and that stretch runs along them -- so the lane leaves its tooth straight out of the face, runs along it
    and round its corner on a 45-degree chamfer, and starts beside the side face, where the trunk takes it as it takes a
    side face's lanes. The lanes of a side nest in the order they launch (perim_s from the cut): the tooth nearest the
    corner innermost, a lane's room apart, every lane's run a pitch out of the far face's teeth and the side face's --
    and OUTSIDE the copper standing in their way (`obst`, lead_obstacles: a part's pad, another net's via or track on a
    lead-in's layer, `layer(n)`), as the destination's rings go round the parts hugging it: its run along the face and
    its chamfer and start are moved out past it (the straight out of the tooth is the ends model's to price, its front)"""
    out = {}
    xf0 = min([SB[0]] + [F.tooth[n][0] for n in far])                 # the far face's teeth's line
    rest = [F.tooth[m][1] for m in F.M if m not in far]
    bar = bd.CLEAR + bd.TRACK / 2
    for side, mem in [(side_, mem_) for side_ in ('N', 'S') for mem_ in _nests(
            [n for n in far if (F.tooth[n][1] <= scut) == (side_ == 'N')], layer)]:
        # (innermost first: nearest the corner it rounds)
        mem.sort(key=lambda n: F.tooth[n][1] if side == 'N' else -F.tooth[n][1])
        sg = -1.0 if side == 'N' else 1.0                              # (y toward the side, out of the box)
        # (the side face's teeth's line: the box's, or past it where a side face's stub stands further out)
        xf = xf0
        yf = min([SB[1]] + rest) if side == 'N' else max([SB[3]] + rest)
        lays = {layer(n) for n in mem} if layer else None
        boxes = [b_ for b_, L_ in obst if L_ is None or lays is None or L_ & lays]
        for _pass in range(12):
            side_out, at, d0 = {}, bd.LANE_MIN, None
            for n in mem:
                d = at + (width(n) - bd.LANE_MIN) / 2
                d0 = d if d0 is None else d0
                # (concentric 45-degree chamfers a lane's room apart: two chamfer lines x +- y = const stand (2 (d -
                # d0) - (c - c0)) / sqrt 2 apart, so c grows by (2 - sqrt 2) per mm of d)
                c = 2 * bd.LANE_MIN + (2 - math.sqrt(2)) * (d - d0)
                x_, y_ = xf - d, yf + sg * d
                t = tuple(map(float, F.tooth[n]))
                y_turn = y_ - sg * c
                side_out[n] = (d, [t, (x_, t[1])] + ([(x_, y_turn)] if sg * (t[1] - y_turn) < 0 else [])
                               + [(x_ + c, y_)])
                at += width(n)
            moved = False
            for n, (d, pts) in side_out.items():
                for k_, (a, b) in enumerate(zip(pts[1:], pts[2:])):
                    need = bar + (width(n) - bd.LANE_MIN) / 2 + HALF_G     # (the audit's bar, off the grid)
                    hit = next((b_ for b_ in boxes if _seg_box(a, b, b_) < need), None)
                    if hit is None:
                        continue
                    if k_ == 0 and abs(a[0] - b[0]) < 1e-9:
                        xf_ = min(xf, hit[0] - need + d)          # (the run along the far face: out past it)
                        moved, xf = moved or xf_ < xf - 1e-6, xf_
                    else:
                        yf_ = (min(yf, hit[1] - need + d) if side == 'N'
                               else max(yf, hit[3] + need - d))           # (the chamfer and start: out past it)
                        moved, yf = moved or abs(yf_ - yf) > 1e-6, yf_
                    break
            if not moved:
                break
        out.update({n: pts for n, (d, pts) in side_out.items()})
    return out


def between(lo, hi, v, whole):
    """v lies between a pair's two tips lo <= hi, the short way round a box of perimeter `whole` (the tips either
    side of the cut: round the far way)"""
    return lo < v < hi if hi - lo <= whole / 2 else (v > hi or v < lo)


# ---- the destination GROUP: DEST naming several parts, one source and several ends, taken as ONE destination. Its
# shape is the parts' copper boxes joined into one outline -- the strips between them that must close for the parts
# to make one shape closed (POCKETS), the wider ones left open (NOTCHES) -- and its order is one WALK round that
# outline: a lane's place is where it enters the outline, a lane ending in a notch entering its mouth in its berth's
# order along the notch's walls. The FRONT is the stretch of the walk under the convex hull's edges that face the
# source (a face itself, or a notch opening to it): its lanes end from the trunk, as a single destination's facing
# face's do, and the rest ride the rings round the hull, unrolled at a cut anywhere but the front. A lane may enter
# the group more than one way -- out of either mouth of its pocket, straight under the part in front of it on a
# layer that part leaves open, or under its own part from the side turned from the source -- each way an OPTION
# with its own place; the group's orders are its lanes' options' places, chosen with the cut (Group.arrange)
GROUP_OPTIONS = 3               # each lane's ways in searched, the shortest first
FRONT_COS = math.sqrt(0.5)      # a hull edge faces the source within 45 degrees of it: its lanes reach it head on
GROUP_TOL = 0.05                # a berth this near the outline is on it
GROUP_EPS = 0.02                # mm of walk per mm of depth: lanes leaving one mouth, the shallowest nearest its wall
GROUP_LEG_PASS = 1.0            # vias for each pin a pocket lane's leg passes
                                # (berths a pin pitch apart a hundredth of a mm or more: past TIE_MM, never a stack)


def copper_box(pcb, ref):
    """the box of part `ref`'s pads' copper (an NPTH: its hole)"""
    xs0, ys0, xs1, ys1 = [], [], [], []
    for p in pcb.footprints[ref].pads:
        hx, hy = (p.size_x or 0.0) / 2, (p.size_y or 0.0) / 2
        if p.pad_type == 'np_thru_hole':
            hx = hy = (p.drill or 0.0) / 2
        xs0.append(p.global_x - hx)
        ys0.append(p.global_y - hy)
        xs1.append(p.global_x + hx)
        ys1.append(p.global_y + hy)
    return (min(xs0), min(ys0), max(xs1), max(ys1))


def open_layers(pcb, ref):
    """the routing layers no pad stands on inside part `ref`'s copper box: its own pads', and ANOTHER PART's whose copper
    reaches into that box (a drilled pad, or copper on every layer, stands on all). A lane taken under a QFN on the back
    layer, open by the QFN's own pads, met the decoupling caps placed under it there -- seven lanes to a connector's pins
    priced straight under it on that layer, through the caps, and three of them never laid"""
    import route_layers
    RL = route_layers.layers()
    used = set()
    for p in pcb.footprints[ref].pads:
        if (p.drill or 0) > 0 or '*.Cu' in p.layers:
            return frozenset()
        used |= {L for L in p.layers if L in RL}
    x0, y0, x1, y1 = copper_box(pcb, ref)
    for r, fp in pcb.footprints.items():
        if r == ref:
            continue
        for p in fp.pads:
            if p.pad_type == 'np_thru_hole':
                continue
            hx, hy = (p.size_x or 0.0) / 2, (p.size_y or 0.0) / 2
            if min(x1, p.global_x + hx) - max(x0, p.global_x - hx) <= 1e-6 or \
                    min(y1, p.global_y + hy) - max(y0, p.global_y - hy) <= 1e-6:
                continue
            if (p.drill or 0) > 0 or '*.Cu' in p.layers:
                return frozenset()
            used |= {L for L in p.layers if L in RL}
    return frozenset(L for L in RL if L not in used)


def own_layers(pcb, ref):
    """the routing layers part `ref`'s OWN pads stand on (every layer for a drilled pad, or copper on every layer): where
    its box is copper a lane goes round. Another part's pads inside the box stand there as themselves (islands), and a
    lane passes between them -- as the human runs a two-row connector's far-row lanes over its near row on the front
    layer, between the caps placed under it"""
    import route_layers
    RL = route_layers.layers()
    used = set()
    for p in pcb.footprints[ref].pads:
        if (p.drill or 0) > 0 or '*.Cu' in p.layers:
            return frozenset(RL)
        used |= {L for L in p.layers if L in RL}
    return frozenset(used)


def open_on_line(pcb, refs, boxes, a, b):
    """the routing layers open along the straight a -> b under the parts `refs` (their copper boxes `boxes`): not their
    own pads' layers (own_layers: where the census stands their boxes as copper), and no other part's pad standing in
    one of those boxes within a lane's reach of the line (a track's half width and a clearance, and half a lane's pitch
    it may stand off the line by) -- a drilled pad there, or copper on every layer, shuts every layer. open_layers
    reads the whole box: four decoupling caps on the front layer between a two-row connector's rows, each at one
    place, shut the front layer under all 19.6 mm of it, where the hand-routed board runs the far row's lanes over the
    near row on that very layer -- a lane the solve sent there, straight to its via, was held off it and taken round
    the connector's end"""
    import route_layers
    from routing_utils import into_pad_frame_point
    from shapely.geometry import LineString, box as _box
    RL = route_layers.layers()
    used = set().union(*[own_layers(pcb, r) for r in refs]) if refs else set()
    reach = bd.TRACK / 2 + bd.CLEAR + bd.LANE_MIN / 2
    for r, fp in pcb.footprints.items():
        if r in refs:
            continue
        for p in fp.pads:
            if p.pad_type == 'np_thru_hole':
                continue
            hx, hy = (p.size_x or 0.0) / 2, (p.size_y or 0.0) / 2
            if not any(min(x1, p.global_x + hx) - max(x0, p.global_x - hx) > 1e-6 and
                       min(y1, p.global_y + hy) - max(y0, p.global_y - hy) > 1e-6 for x0, y0, x1, y1 in boxes):
                continue
            # (the line in the pad's own frame, against its rectangle: exact for a pad on a tilted angle too)
            seg = LineString([into_pad_frame_point(a[0], a[1], p), into_pad_frame_point(b[0], b[1], p)])
            if seg.distance(_box(p.global_x - hx, p.global_y - hy, p.global_x + hx, p.global_y + hy)) > reach:
                continue
            if (p.drill or 0) > 0 or '*.Cu' in p.layers:
                return frozenset()
            used |= {L for L in p.layers if L in RL}
    return frozenset(L for L in RL if L not in used)


def under_open(Fr, ctx, n):
    """{part: the layers open along its line} for lane n's way under a GROUP's parts (Group.options' 'under', straight
    back along its berth's own stub, and 'straight', under the part in front of its pocket): the parts its straight
    crosses, each with the way's own layers -- open along that line under all of them (Group.open_line); {} for a
    lane whose way runs under none"""
    w_ = (getattr(Fr, 'way', None) or {}).get(n) if Fr.group is not None else None
    if not w_ or w_[0] not in ('straight', 'under') or len(w_) < 7 or w_[6] is None:
        return {}
    # (an 'under' way runs back along its berth's own stub, as Group.options lays it)
    sd_ = ctx.stub_dir.get(n) if w_[0] == 'under' else None
    k_ = math.hypot(*sd_) if sd_ else 0.0
    return {r_: frozenset(w_[6]) for r_ in
            Fr.group._straight(Fr.bend[n], (sd_[0] / k_, sd_[1] / k_) if k_ > 1e-9 else None)[1]}


def tree_edges(boxes):
    """the pairs of parts the tree that joins every part by the shortest gaps between their boxes joins (bridge_of's
    tree): [(a, b)]"""
    ks = list(boxes)
    gap = lambda a, b: math.hypot(max(0.0, b[0] - a[2], a[0] - b[2]), max(0.0, b[1] - a[3], a[1] - b[3]))
    inn, out = {ks[0]}, []
    while len(inn) < len(ks):
        _g, a, k = min((gap(boxes[a], boxes[b]), a, b) for a in inn for b in ks if b not in inn)
        inn.add(k)
        out.append((a, k))
    return out


def bridge_of(boxes, pitch):
    """the width of strip the group's outline closes: its parts joined by their nearest gaps (the longest edge of the
    tree that joins every part by the shortest gaps between their boxes), and a lane's pitch more -- a strip that
    narrow closed, its lanes entering it from its ends; any wider left open, a notch whose walls the walk follows"""
    ks = list(boxes)
    gap = lambda a, b: math.hypot(max(0.0, b[0] - a[2], a[0] - b[2]), max(0.0, b[1] - a[3], a[1] - b[3]))
    inn, far = {ks[0]}, 0.0
    while len(inn) < len(ks):
        g, k = min((gap(boxes[a], boxes[b]), b) for a in inn for b in ks if b not in inn)
        inn.add(k)
        far = max(far, g)
    return far + pitch


def group_of_one(pcb, dests, src=None):
    """a bus's ONE destination that is a row part with rows on more than one line (escape_moves._row_pads: a QFN, a
    two-row connector) -- the frame reads it as a group of one part, whose 'under' way takes a lane over its rows to a
    via at a berth on a row turned from the source. A single row of pins (an FFC) has every pin on its own face, no
    row beyond it, and stays a destination of its own: a group's lanes land on its front at one place, which a pair
    on such a part cannot. ...unless that one row is TURNED FROM the source `src` (a card socket's pins along the far
    end of its body): its face is the far one, and its lanes run under the body to vias at their pins, as a human's"""
    import escape_moves as em
    if len(dests) != 1 or dests[0] not in pcb.footprints:
        return False
    fp = pcb.footprints[dests[0]]
    rp = em._row_pads(fp)
    if rp is None:
        return False
    pads = rp[0]
    reach = sorted(max(p.size_x, p.size_y) for p in pads)[len(pads) // 2]
    if min(max(p.global_x for p in pads) - min(p.global_x for p in pads),
           max(p.global_y for p in pads) - min(p.global_y for p in pads)) > reach:
        return True
    if src not in pcb.footprints or not pcb.footprints[src].pads:
        return False
    sp = pcb.footprints[src].pads
    return em.turned_from(fp, (sum(p.global_x for p in sp) / len(sp), sum(p.global_y for p in sp) / len(sp)), pcb)


class Group:
    """the destination GROUP's shape and walk (see above): parts `refs` of `pcb`, the source's centre `sc`. The walk's
    coordinate s runs round the outline in perim_d's sense -- along the front from north to south"""

    def __init__(self, pcb, refs, sc):
        from shapely.geometry import LinearRing, MultiPoint, Polygon, box as _box
        from shapely.ops import unary_union
        self.pcb, self.refs = pcb, list(refs)
        # (the parts' boxes and the outline read to a nanometre: parts in one line share the outline's edge, and where the last digits of the two differ -- on a
        # board turned over -- the pockets between the parts were one, by a sliver along all their faces, every lane's place in it on the far side)
        near = lambda v: round(float(v), 6)             # noqa: E731
        self.boxes = {r: tuple(map(near, copper_box(pcb, r))) for r in self.refs}
        self.open = {r: open_layers(pcb, r) for r in self.refs}
        self.own = {r: own_layers(pcb, r) for r in self.refs}
        self._oline = {}
        xs = [v for b in self.boxes.values() for v in (b[0], b[2])]
        ys = [v for b in self.boxes.values() for v in (b[1], b[3])]
        self.bbox = (min(xs), min(ys), max(xs), max(ys))
        gc = ((self.bbox[0] + self.bbox[2]) / 2, (self.bbox[1] + self.bbox[3]) / 2)
        dl = math.hypot(gc[0] - sc[0], gc[1] - sc[1]) or 1.0
        self.d = ((gc[0] - sc[0]) / dl, (gc[1] - sc[1]) / dl)          # from the source toward the group
        self.bridge = bridge_of(self.boxes, bd.LPITCH)
        polys = [_box(*b) for b in self.boxes.values()]
        U = unary_union(polys).buffer(self.bridge / 2, join_style=2).buffer(-self.bridge / 2, join_style=2)
        if U.geom_type != 'Polygon':
            # (two parts DIAGONALLY apart -- a gap across both axes -- are never joined by the closing, however wide:
            # their grown boxes meet in a corner smaller than the bridge's square, which the shrink parts again. Each
            # pair the tree joins is bridged by the hull of its two boxes, and closed again)
            def corners(b):
                return [(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])]
            polys += [MultiPoint(corners(self.boxes[a]) + corners(self.boxes[c])).convex_hull
                      for a, c in tree_edges(self.boxes)]
            U = unary_union(polys).buffer(self.bridge / 2, join_style=2).buffer(-self.bridge / 2, join_style=2)
        if U.geom_type != 'Polygon':
            raise SystemExit(f'whole route: the destination group {"+".join(self.refs)} makes no one outline')
        cs = [(near(x), near(y)) for x, y in U.exterior.coords]
        if Polygon(cs).exterior.is_ccw:
            cs = cs[::-1]               # (perim_d's sense: on the board's axes, north along the far face, south the front)
        self.E = LinearRing(cs)
        self.U = Polygon(cs)            # (a hole -- copper the parts enclose -- is no lane's)
        self.L = self.E.length
        self.parts_u = unary_union([_box(*b) for b in self.boxes.values()])
        self.hull = MultiPoint([c for b in self.boxes.values()
                                for c in ((b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3]))]).convex_hull
        # the FRONT: the walk under the hull's edges facing the source, from its north end f0 to its south end f1
        hv = sorted({(round(x, 9), round(y, 9)) for x, y in self.hull.exterior.coords[:-1]}, key=self.s)
        best, front = None, []
        for i, a in enumerate(hv):
            b = hv[(i + 1) % len(hv)]
            el = math.hypot(b[0] - a[0], b[1] - a[1]) or 1.0
            nx, ny = -(b[1] - a[1]) / el, (b[0] - a[0]) / el                  # (outward, in the walk's sense)
            f = -(nx * self.d[0] + ny * self.d[1])
            if f >= FRONT_COS - 1e-9:
                front.append((self.s(a), self.s(b)))
            if best is None or f > best[0]:
                best = (f, (self.s(a), self.s(b)))
        front = front or [best[1]]
        # (the hull's front edges are consecutive round it, their stretches one: it starts at the edge no other ends at)
        ends = {round(b, 6) for _a, b in front}
        self.f0 = next((a for a, _b in front if round(a, 6) not in ends), front[0][0])
        self.f1 = max((b for _a, b in front), key=lambda b: (b - self.f0) % self.L)
        self._opt, self._pk, self._mouth, self._corner = {}, None, {}, None

    def s(self, p):
        """the walk's coordinate of the outline's point nearest p"""
        from shapely.geometry import Point
        return float(self.E.project(Point(p)))

    def pt(self, s):
        q = self.E.interpolate(s % self.L)
        return (float(q.x), float(q.y))

    def in_front(self, s):
        return (s - self.f0) % self.L <= (self.f1 - self.f0) % self.L + 1e-9

    def unroll(self, s, c):
        """s unrolled at the cut c"""
        return (s - c) % self.L

    def order(self, s, c, p=None):
        """WHERE AN END AT p STANDS IN THE LANES' ORDER, its place on the walk s, unrolled at the cut c -- each corner of the outline opened
        out by a millimetre: every end past a corner has the corner itself for its nearest point, and lanes that cross there stood in
        one place, a tie broken by the source as if they did not. In the corner's millimetre by the angle p stands at off it, in the
        walk's own sense. (An order: not a length)"""
        if self._corner is None:
            cs = [tuple(q[:2]) for q in self.E.coords[:-1]]
            self._corner = [(self.s(q), q, cs[i - 1]) for i, q in enumerate(cs)]
        u = out = self.unroll(s, c)
        for sk, q, before in self._corner:
            uk = self.unroll(sk, c)
            if min(abs(uk - u), self.L - abs(uk - u)) > 1e-6:
                out += uk < u
                continue
            d, k = (0.0, 0.0) if p is None else (p[0] - q[0], p[1] - q[1]), math.hypot(q[0] - before[0], q[1] - before[1])
            t = ((q[0] - before[0]) / k, (q[1] - before[1]) / k)
            on = d[0] * t[0] + d[1] * t[1]
            if math.hypot(*d) < 1e-6 or min((self.s(p) - sk) % self.L, (sk - self.s(p)) % self.L) > 1e-6:
                out += 0.5
            else:
                out += min(1.0, max(0.0, math.atan2(on, math.hypot(d[0] - on * t[0], d[1] - on * t[1])) / (math.pi / 2)))
        return out

    def landings(self, a, b, mem, room):
        """({lane: its landing}, {lane: its tail's points between its landing and its berth}): the lanes `mem` [(lane,
        its way, its berth, its pad or None)], in their order along the walk, leaving a pocket by
        its mouth a-b land on it in that order, `room` apart, each from the mouth's end at its own part's wall. Spread
        evenly over the whole mouth, the lanes of a wide pocket (two parts far apart) landed a pocket's depth from
        their own part, and their legs cut back across the strip on the berths' layer through whatever parts stand in
        it, which no solve sees. A lane of a part at NEITHER end lands where its wall's point stands nearest the mouth
        (the way's own, _mouth_place), between the two ends' lanes and `room` from its neighbours: from an end, its leg
        ran the pocket's width to its berth beside every other's. A mouth too short for its lanes `room` apart spreads
        them evenly over it"""
        k_ = len(mem)
        lm_ = math.hypot(b[0] - a[0], b[1] - a[1])
        at = lambda t: (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        if (k_ + 1) * room > lm_:
            return {n: at((i + 1) / (k_ + 1)) for i, (n, *_r) in enumerate(mem)}, {}
        at_a = [n for n, w, *_r in mem if w[7][3] == 'a']
        at_b = [n for n, w, *_r in mem if w[7][3] == 'b']
        # (...`room` apart ACROSS THEIR TAILS: each lane leaves its landing for its berth, and where that way runs at
        # a slant to the mouth the lanes a `room` apart along the mouth leave closer than that -- the three lanes of
        # a chip's far face, landed 0.31 mm apart on a mouth 36 degrees off their way, left 0.19 mm apart, less than
        # a track and its clearance, and the embedding parted them across the berths' own vias. Each lane after an
        # end's first takes the mouth's length that puts it `room` from the tail before it, no more than twice
        # `room` (a tail within 30 degrees of the mouth), and no more than the mouth has for them all)
        to_ = {n: bp for n, _w, bp, *_r in mem if bp is not None}

        def steps(seq, t0, sg):
            ts, t = [], t0
            for i, n in enumerate(seq):
                st = room
                if i and n in to_:
                    p0 = at(t)
                    d_ = math.dist(p0, to_[n])
                    if d_ > 1e-9:
                        sin_ = abs((b[0] - a[0]) * (to_[n][1] - p0[1]) - (b[1] - a[1]) * (to_[n][0] - p0[0])) / (lm_ * d_)
                        st = room / max(sin_, 0.5)
                t += sg * st / lm_
                ts.append(t)
            return ts
        ta, tb = steps(at_a, 0.0, 1.0), steps(at_b[::-1], 1.0, -1.0)
        if (ta[-1] if ta else 0.0) + room / lm_ > (tb[-1] if tb else 1.0) - 1e-9:
            ta = [(i + 1) * room / lm_ for i in range(len(at_a))]
            tb = [1.0 - (i + 1) * room / lm_ for i in range(len(at_b))]
        out = {n: at(t) for n, t in zip(at_a, ta)}
        out.update({n: at(t) for n, t in zip(at_b[::-1], tb)})
        # ...and each such lane's TAIL, from its landing to its berth, OVER the stub ends it passes: the lanes of a
        # row land the nearest the wall first and run down the row to their berths, each past the stubs of the ones
        # before it -- and a stub that stands further out than the lane behind it runs is crossed by that lane's
        # straight tail, on the stubs' own layer where it has no via of its own (two neighbours of a chip's row, the
        # nearer's escape the longer: one crossing in every round's audit that no solve could move). So past each
        # stub it would come within `room` of, the tail goes by a point `room` beyond that stub's end for every lane
        # between the two: the lanes over one stub's end nested as they landed
        tails = {}
        from shapely.geometry import LineString, Point
        ends_ = {n: (bp, pd) for n, _w, bp, pd in mem if bp is not None}
        for seq in (at_a, at_b[::-1]):
            seq = [n for n in seq if n in ends_]
            for k, n in enumerate(seq):
                over = {}
                for _try in range(k):
                    path = LineString([out[n]] + [over[j] for j in sorted(over)] + [ends_[n][0]])
                    hit = None
                    for j in range(k):
                        bj, pj = ends_[seq[j]]
                        stub = LineString([bj, pj]) if math.dist(bj, pj) > 1e-9 else Point(bj)
                        if j not in over and path.distance(stub) < room - 1e-6:
                            hit = j
                            break
                    if hit is None:
                        break
                    bj, pj = ends_[seq[hit]]
                    d_ = math.dist(bj, pj)
                    if d_ < 1e-9:
                        break
                    r_ = room * (k - hit)
                    over[hit] = (bj[0] + (bj[0] - pj[0]) / d_ * r_, bj[1] + (bj[1] - pj[1]) / d_ * r_)
                if over:
                    tails[n] = [over[j] for j in sorted(over)]
        mid = [(n, w[7][4]) for n, w, *_r in mem if w[7][3] is None]
        if mid:
            m = self._mouth[(a, b)]
            lo, hi = len(at_a) * room, m.length - len(at_b) * room
            ps, prev = [], lo
            for _n, t in mid:
                prev = max(t, prev + room)
                ps.append(prev)
            nxt = hi
            for i in range(len(ps) - 1, -1, -1):
                nxt = ps[i] = min(ps[i], nxt - room)
            if ps[0] < lo + room - 1e-9:
                ps = [lo + (i + 1) * (hi - lo) / (len(mid) + 1) for i in range(len(mid))]
            for (n, _t), s_ in zip(mid, ps):
                q = m.interpolate(s_)
                out[n] = (float(q.x), float(q.y))
        return out, tails

    def side(self, s, c):
        """the class of a lane entering at s with the cut at c: 'W' on the front (the trunk's), 'N' before it (round
        the north), 'S' after it"""
        if self.in_front(s):
            return 'W'
        return 'N' if self.unroll(s, c) < self.unroll(self.f0, c) else 'S'

    def far_cut(self, c):
        """the cut stands under a hull edge turned away from the source: the rings meet behind the group, each going
        round its own side, as a single destination's far-face cut"""
        from shapely.geometry import LineString, Point
        p = Point(self.pt(c))
        hc = list(self.hull.exterior.coords)
        best = min(range(len(hc) - 1), key=lambda i: LineString([hc[i], hc[i + 1]]).distance(p))
        a, b = hc[best], hc[best + 1]
        el = math.hypot(b[0] - a[0], b[1] - a[1]) or 1.0
        # (the hull ring's own sense may be either: its outward normal is the one pointing away from the hull's centre)
        nx, ny = -(b[1] - a[1]) / el, (b[0] - a[0]) / el
        c_ = self.hull.centroid
        if nx * ((a[0] + b[0]) / 2 - c_.x) + ny * ((a[1] + b[1]) / 2 - c_.y) < 0:
            nx, ny = -nx, -ny
        return nx * self.d[0] + ny * self.d[1] >= FRONT_COS - 1e-9

    def _ray(self, p, sd):
        """where a berth at p outside the outline meets it: the ray from it back along its stub `sd` (toward its pad)
        -- a berth beside a corner is on the face its stub leaves -- else its nearest point"""
        from shapely.geometry import LineString, Point
        if sd is not None and self.E.distance(Point(p)) > GROUP_TOL:        # (one that stands on it already is there: its stub's line back goes through its own part)
            k = math.hypot(*sd)
            if k > 1e-9:
                far = 4.0 * max(self.bridge, 1.0)
                hit = LineString([p, (p[0] - far * sd[0] / k, p[1] - far * sd[1] / k)]).intersection(self.E)
                pts = [hit] if hit.geom_type == 'Point' else \
                    [g for g in getattr(hit, 'geoms', []) if g.geom_type == 'Point']
                if pts:
                    q = min(pts, key=lambda g: g.distance(Point(p)))
                    return float(self.E.project(q))
        return self.s(p)

    def _crossed(self, a, b):
        """the parts the straight a-b crosses"""
        from shapely.geometry import LineString, box as _box
        seg = LineString([a, b])
        return [r for r, bx in self.boxes.items() if seg.intersection(_box(*bx)).length > 1e-6]

    def _straight(self, p, back=None):
        """(exit point, the parts crossed) of the straight from p toward the source through the outline -- or, `back` (a
        unit vector), straight back against it: a far-face berth's own stub line, square across its part -- its first
        stretch inside it -- from p, or from where it enters just past p (a berth on a far face, outside the outline) --
        out to where it leaves"""
        from shapely.geometry import LineString, Point
        far = 2.0 * math.hypot(self.bbox[2] - self.bbox[0], self.bbox[3] - self.bbox[1]) + 1.0
        d_ = self.d if back is None else back
        seg = LineString([p, (p[0] - far * d_[0], p[1] - far * d_[1])])
        ins = seg.intersection(self.U)
        parts = [ins] if ins.geom_type == 'LineString' else [g for g in getattr(ins, 'geoms', [])
                                                             if g.geom_type == 'LineString']
        P = Point(p)
        piece = min(parts, key=lambda g: g.distance(P)) if parts else None
        if piece is None or piece.length < 1e-6:
            return tuple(p), []
        cs = list(piece.coords)
        q = max(cs, key=lambda c: math.hypot(c[0] - p[0], c[1] - p[1]))
        return (float(q[0]), float(q[1])), self._crossed(p, q)

    def open_line(self, parts, a, b):
        """the layers a lane runs on along the straight a -> b under the group's parts `parts` (open_on_line): what
        stands on its own line, not anywhere in their boxes (self.open, each part's whole box)"""
        key = (tuple(sorted(parts)), round(a[0], 6), round(a[1], 6), round(b[0], 6), round(b[1], 6))
        if key not in self._oline:
            self._oline[key] = open_on_line(self.pcb, sorted(parts), [self.boxes[r] for r in parts], a, b)
        return self._oline[key]

    def _pockets(self):
        """the group's POCKETS, each (its polygon, its ring, its mouths, its key): the outline less the parts, a piece
        at a time. A MOUTH is a stretch of the pocket's ring on the outline: (a, b, sa, sb, its line from a to b, a's
        place on the ring, the ring's sense along it from a) -- a to b in the walk's sense; the pocket's WALLS are
        the rest of its ring, the parts' faces"""
        if self._pk is None:
            from shapely.geometry import LineString, Point
            from shapely.ops import linemerge
            pocket = self.U.difference(self.parts_u)
            self._pk = []
            for pk in ([pocket] if pocket.geom_type == 'Polygon' else
                       [g for g in getattr(pocket, 'geoms', []) if g.geom_type == 'Polygon']):
                ring = pk.exterior
                edge = pk.boundary.intersection(self.E.buffer(1e-6))
                segs = [edge] if edge.geom_type == 'LineString' else \
                    [g for g in getattr(edge, 'geoms', []) if g.geom_type == 'LineString']
                if len(segs) > 1:
                    m_ = linemerge(segs)
                    segs = [m_] if m_.geom_type == 'LineString' else list(m_.geoms)
                mouths = []
                for m in segs:
                    m = self._open_stretch(m)
                    if m is None or m.length < GROUP_TOL:
                        continue
                    a, b = m.coords[0], m.coords[-1]
                    sa, sb = self.s(a), self.s(b)
                    if (sb - sa) % self.L > self.L / 2:
                        a, b, sa, sb, m = b, a, sb, sa, LineString(list(m.coords)[::-1])
                    a, b = (float(a[0]), float(a[1])), (float(b[0]), float(b[1]))
                    ba, bm = float(ring.project(Point(a))), float(ring.project(m.interpolate(0.5, normalized=True)))
                    fwd, back = (bm - ba) % ring.length, (ba - bm) % ring.length
                    mouths.append((a, b, sa, sb, m, ba, 1 if abs(fwd - m.length / 2) <= abs(back - m.length / 2)
                                   else -1))
                    self._mouth[(a, b)] = m
                self._pk.append((pk, ring, mouths, tuple(sorted((mo[0], mo[1]) for mo in mouths))))
        return self._pk

    def _open_stretch(self, m):
        """a mouth's line less what of it, at either end, runs ALONG a part: the outline's edge between two parts'
        corners need not be square to them, and where it leaves a part's face at a slant it stands a hair off that
        face for millimetres -- a sliver of pocket no lane enters, yet the mouth began at its far end: a chip's
        north-face lanes landed at its SOUTH-east corner, the face's whole length from the opening, their legs drawn
        from there straight through the chip. A mouth leaving a part at once (within twice GROUP_TOL) stands as it
        is; None where nothing of it is open"""
        from shapely.ops import substring

        def leaves(g):
            # how far along g it first stands GROUP_TOL off every part
            n = max(2, int(math.ceil(g.length / GROUP_TOL)))
            for i in range(n + 1):
                if self.parts_u.distance(g.interpolate(g.length * i / n)) > GROUP_TOL:
                    return g.length * i / n
            return None
        t0 = leaves(m)
        if t0 is None:
            return None
        t1 = leaves(substring(m, m.length, 0.0))
        t0, t1 = (t0 if t0 > 2 * GROUP_TOL else 0.0), (t1 if t1 > 2 * GROUP_TOL else 0.0)
        return m if not (t0 or t1) else substring(m, t0, m.length - t1)

    def _wall_point(self, ring, part, Q):
        """the place on its own part's wall of a berth at Q in the pocket of `ring`: the wall's point nearest it (a
        part with no face on this pocket: the ring's)"""
        from shapely.geometry import box as _box
        from shapely.ops import nearest_points
        wall = ring.intersection(_box(*self.boxes[part]).exterior.buffer(1e-6))
        return nearest_points(ring if wall.is_empty else wall, Q)[0]

    def _mouth_place(self, ring, mo, part, wp):
        """(the place s on the walk, its place on the pocket's ring, the mouth's end it lands from or None, where
        along the mouth it lands) of a lane leaving a pocket by the mouth `mo`, its berth's place on its part's wall
        `wp`. The lanes of one mouth stand along it IN THE ORDER OF THEIR BERTHS ALONG THE POCKET'S WALLS, walked
        from the mouth's one end round to its other: their legs then cross nowhere in the pocket, whatever its shape.
        A part standing at an end of the mouth has its lanes there, the nearest along its wall the nearest the end
        (GROUP_EPS of walk per mm of wall), as a strip between two parts' rows asks. A part at NEITHER end -- one
        the mouth looks at across the pocket, or passes -- has its lanes where its wall's points stand nearest the
        mouth, in its wall's order: ranked by their depth from the nearer end, as a strip's are, a chip's west face
        behind a mouth eleven mm wide had its lanes at the other part's corner in the reverse of their pins' order,
        every leg across every other and across that part's own, none of it on the walk for a solve to see"""
        a, b, sa, sb, m, ba, sgn = mo
        Pn, own = float(ring.length), self.boxes[part]
        W = Pn - m.length
        w = ((ba - ring.project(wp)) * sgn) % Pn
        if w > W:
            # (a berth beside the mouth's very end: its wall's point is that end, and by the last digit it stood a whole ring on, at the walls' OTHER end -- the
            # lanes of a part's corner behind all its others or before them, by the way the board was turned)
            w = W if w - W <= Pn - w else 0.0
        dbox = lambda c: math.hypot(max(0.0, own[0] - c[0], c[0] - own[2]), max(0.0, own[1] - c[1], c[1] - own[3]))
        lo, hi = GROUP_EPS * w, m.length - GROUP_EPS * (W - w)
        da, db = dbox(a), dbox(b)
        if min(da, db) <= 2 * GROUP_TOL:                 # (an end trimmed back along its part stands just off it)
            end, t, at = ('a', None, lo) if da <= db else ('b', None, hi)
        else:
            end, t = None, float(m.project(wp))
            at = min(max(t + GROUP_EPS * (w - W / 2), lo), hi)
        at = min(max(at, 0.0), m.length)
        return sa + at, float((ba + sgn * at) % Pn), end, t

    def _on_mouth(self, s, part, Q):
        """the place of a berth ON the outline at s (Q its point): one standing at the mouth of a pocket its own part
        walls is one of that mouth's lanes, placed among them by its place on that wall (_mouth_place) -- where its
        stub meets the mouth says nothing of the lanes that land beside it from the pocket; any other, s"""
        from shapely.geometry import Point, box as _box
        q = Point(self.pt(s))
        bx = _box(*self.boxes[part])
        for _poly, ring, mouths, _key in self._pockets():
            if ring.distance(bx) > 1e-6:
                continue
            for mo in mouths:
                if mo[4].distance(q) < 1e-4:
                    return self._mouth_place(ring, mo, part, self._wall_point(ring, part, Q))[0] % self.L
        return s

    def options(self, p, sd, part, layer, via):
        """[(way, place s, its mouth (a, b) or None, its length, its pocket (its mouths) or None, the pins its leg
        passes, the layers it may run on[, its stretch in its pocket])] -- the ways a lane whose berth stands at p (its
        stub `sd` out of its pad on part `part`, on `layer`, `via` whether it carries one) enters the group, the
        shortest first, GROUP_OPTIONS of them.
        'on': its berth on the outline (s where its stub meets it); 'under': straight under its own part from the side
        turned from the source, out where that straight meets the outline; and a berth in a POCKET -- 'mouth' out of
        each of the pocket's mouths its leg reaches without going through a part, its place there by its berth's place
        along the pocket's walls (_mouth_place), and 'straight' under the part in front of it. A pocket way's STRETCH
        in the pocket: (the pocket's ring's length, its berth's wall's place on that ring, where it leaves the pocket
        on it, the mouth's end it lands from or None, where along the mouth it lands) -- two ways of one pocket whose
        stretches' ends alternate round the ring cross in it (pocket_cross). A way under parts needs a layer open on every part it passes ALONG ITS OWN LINE (open_line) -- the
        berth's layer, or any with a via at the berth, and the lane runs to its berth on such a layer: a way under
        parts carries the layers open along it under all of them (sorted names), the others None. Its length: from the berth to its place (a mouth's: the berth's depth from it);
        a mouth's leg runs along the part's row, past the pins between its berth and the mouth (GROUP_LEG_PASS each, in
        the ends model: deep in a strip a lane's leg past its neighbours' stubs and vias met them, where straight under
        the part in front -- a via at the pin, as a human takes them -- runs clear)"""
        key = (round(p[0], 6), round(p[1], 6), None if sd is None else (round(sd[0], 6), round(sd[1], 6)), part,
               layer, bool(via))
        if key in self._opt:
            return self._opt[key]
        from shapely.geometry import LineString, Point
        P = Point(p)
        out = []

        def under_ok(parts, a, b):
            if not parts:
                return True
            op = self.open_line(parts, a, b)
            return bool(op) and (via or layer in op)

        def open_on(parts, a, b):
            return tuple(sorted(self.open_line(parts, a, b))) if parts else None
        if not (self.U.contains(P) and self.E.distance(P) > GROUP_TOL):
            out.append(('on', self._on_mouth(self._ray(p, sd), part, P), None, 0.0, None, 0, None))
            if sd is not None and math.hypot(*sd) > 1e-9:
                k = math.hypot(*sd)
                if (sd[0] * self.d[0] + sd[1] * self.d[1]) / k >= FRONT_COS:
                    # (straight back along its own stub, square across its part, to the front beside its own pin:
                    # toward the source's middle instead, a far row's lane on a long part at an angle to the source
                    # would come out at the front a pin or two along, past its near-row neighbours -- crossings the
                    # pins' order never asks for, in the strip between the parts where they have no room)
                    q, crossed = self._straight(p, (sd[0] / k, sd[1] / k))
                    if part in crossed and under_ok(crossed, p, q):
                        qs = self.s(q)
                        # (out into the open: a notch's wall or the front -- not a pocket behind another part)
                        if self.E.distance(Point(q)) <= GROUP_TOL:
                            out.append(('under', qs, None, math.hypot(q[0] - p[0], q[1] - p[1]), None, 0,
                                        open_on(crossed, p, q)))
        else:
            # (a berth inside the outline: its stub ends in a pocket, or on its own part's copper -- marched out of
            # the copper along the stub to where it stands)
            q0 = p
            if self.parts_u.contains(P) and sd is not None and math.hypot(*sd) > 1e-9:
                k = math.hypot(*sd)
                for i in range(1, 200):
                    t = (sd[0] / k * 0.05 * i, sd[1] / k * 0.05 * i)
                    if not self.parts_u.contains(Point(p[0] + t[0], p[1] + t[1])):
                        q0 = (p[0] + t[0], p[1] + t[1])
                        break
            Q0 = Point(q0)
            if not (self.U.contains(Q0) and self.E.distance(Q0) > GROUP_TOL):
                out.append(('on', self._on_mouth(self.s(q0), part, Q0), None, 0.0, None, 0, None))
            else:
                pk = next((k_ for k_ in self._pockets() if k_[0].distance(Q0) < 1e-6), None)
                if pk is None:
                    out.append(('on', self.s(q0), None, 0.0, None, 0, None))
                else:
                    _poly, ring, mouths, pkey = pk
                    # (a mouth's leg runs along its part's row at the stub ends, past its neighbours' escapes: the pins
                    # it passes, each a pad within a stub's length of it -- its own the nearest. A pad of ANY of the
                    # group's parts: a pocket's walls are other parts' rows, and a leg down a wall runs through that
                    # part's stubs and vias as it does its own row's. Counted on its own part alone, a connector's
                    # lanes went down the gap between two chips in front of it along one chip's pin row for nothing,
                    # and in three lays running one or two of them met that chip's escape vias, on other lanes each
                    # time; the hand-routed board takes those lanes round the chip's far side or straight under it)
                    own_ = [(pd.global_x, pd.global_y) for pd in self.pcb.footprints[part].pads]
                    own_pad = min(own_, key=lambda c: math.hypot(c[0] - p[0], c[1] - p[1]))
                    stub_ = math.hypot(own_pad[0] - p[0], own_pad[1] - p[1])
                    pads_ = [(pd.global_x, pd.global_y) for r_ in sorted(self.boxes)
                             for pd in self.pcb.footprints[r_].pads]
                    wp = self._wall_point(ring, part, Q0)
                    bw = float(ring.project(wp))
                    ways_, through_ = [], []
                    for mo in mouths:
                        a, b, m = mo[0], mo[1], mo[4]
                        depth = float(m.distance(Q0))
                        mp = m.interpolate(m.project(Q0))
                        leg = LineString([p, (mp.x, mp.y)])
                        passes = sum(1 for c in pads_ if c != own_pad and leg.distance(Point(c)) <= stub_ + 0.05)
                        s_, bo, end_, t_ = self._mouth_place(ring, mo, part, wp)
                        way_ = ('mouth', s_ % self.L, (a, b), depth, pkey, passes, None,
                                (float(ring.length), bw, bo, end_, t_))
                        # (a leg straight through a part is no leg down a wall: it goes round that part's corner,
                        # past pins and across lanes no place on the walk shows -- a chip's west pins taken out of
                        # the strip under its south face were priced the width of the chip, laid half as long again
                        # and crossed the south face's own lanes at the corner. A way only where none other is left)
                        (through_ if self._crossed(q0, (mp.x, mp.y)) else ways_).append(way_)
                    out.extend(ways_)
                    q, crossed = self._straight(q0)
                    if crossed and under_ok(crossed, q0, q) and self.E.distance(Point(q)) <= GROUP_TOL:
                        # (its stretch in the pocket: from its berth's wall to where it goes under the part in front)
                        ins = LineString([q0, q]).intersection(_poly)
                        gs_ = [g for g in ([ins] if ins.geom_type == 'LineString' else getattr(ins, 'geoms', []))
                               if g.geom_type == 'LineString']
                        cs_ = list(min(gs_, key=lambda g: g.distance(Q0)).coords) if gs_ else [q0]
                        far_ = max(cs_, key=lambda c: math.hypot(c[0] - q0[0], c[1] - q0[1]))
                        out.append(('straight', self.s(q), None, math.hypot(q[0] - p[0], q[1] - p[1]), pkey, 0,
                                    open_on(crossed, q0, q), (float(ring.length), bw, float(ring.project(Point(far_))),
                                                       None, None)))
                    if not out:
                        out.extend(through_)
        out.sort(key=lambda o: (o[3] + 2.0 * GROUP_LEG_PASS * o[5], o[0]))
        self._opt[key] = out[:max(1, GROUP_OPTIONS)]
        return self._opt[key]

    def cuts(self, places):
        """[(index into the sorted places, the cut's s)]: for each gap between two neighbouring places round the
        walk, the middle of its longest stretch off the front (none: no cut there)"""
        vs = sorted(places)
        n, out = len(vs), []
        gl = (self.f0 - self.f1) % self.L           # (off the front: from f1 on round to f0)
        for i in range(n):
            a, b = vs[i - 1] if i else vs[-1] - self.L, vs[i]
            best = None
            for k in (-2, -1, 0, 1):
                x0, x1 = max(a, self.f1 + k * self.L), min(b, self.f1 + gl + k * self.L)
                if x1 - x0 > 1e-9 and (best is None or x1 - x0 > best[1] - best[0]):
                    best = (x0, x1)
            if best is not None:
                out.append((i, ((best[0] + best[1]) / 2) % self.L))
        return out


    def units(self, opts, lanes):
        """the units Group.arrange searches, each a list of alternatives ({lane: its option's index}): each POCKET's
        lanes together -- in their order along it, the ones nearest its first mouth out of it, the ones nearest the
        other out of that, the rest straight under, every such split (a lane leaving by a mouth past one going straight
        under would cross it in the pocket, which no place on the walk shows) -- and each other lane with more than one
        way alone"""
        pockets = collections.defaultdict(list)
        single = []
        for l_ in lanes:
            pk = next((o[4] for o in opts[l_] if o[4] is not None), None)
            if pk is not None:
                pockets[pk].append(l_)
            elif len(opts[l_]) > 1:
                single.append(l_)
        units = []
        for _key, mem in sorted(pockets.items()):
            mouths = list(_key)
            # (along the pocket: by depth from its first mouth -- a lane without a way out of it the deepest)
            dep = lambda l_: next((o[3] for o in opts[l_] if o[0] == 'mouth' and o[2] == mouths[0]), math.inf)
            mem = sorted(mem, key=lambda l_: (dep(l_), l_))
            alts, k = [], len(mem)
            for g in range(k + 1):
                for o_ in range(k - g + 1):
                    ch = {}
                    for j, l_ in enumerate(mem):
                        want = mouths[0] if j < g else (mouths[-1] if j >= k - o_ else None)
                        idx = next((i for i, o in enumerate(opts[l_]) if (o[0] == 'straight' if want is None else
                                                                          o[0] == 'mouth' and o[2] == want)), None)
                        if idx is None:
                            break
                        ch[l_] = idx
                    else:
                        alts.append(ch)
            units.append(alts)
        for l_ in single:
            units.append([{l_: i} for i in range(len(opts[l_]))])
        return units

    def cut_crossings(self, opts, rank, ch):
        """[(crossings, the gap's index, the cut s)] for every cut off the front (Group.cuts), fewest first (a tie by
        the gap's index): the lanes' places with each its option `ch` [lane] unrolled at the cut, against the launch
        order (`rank` {lane: its index in it}; a tie of places in that order). Every cut at once: moving the first lane
        of an unrolling to its end changes its crossings by the lanes launched after it less those launched before"""
        import numpy as np
        lanes = sorted(rank, key=rank.get)
        n = len(lanes)
        pl = {l_: opts[l_][ch[l_]][1] for l_ in lanes}
        order = sorted(lanes, key=lambda l_: (pl[l_], rank[l_]))
        a = np.array([rank[l_] for l_ in order])
        cuts = self.cuts([pl[l_] for l_ in order])
        if not cuts:
            return []
        inv0 = int(np.triu(a[:, None] > a[None, :], 1).sum())
        cum = np.concatenate(([0], np.cumsum(n - 1 - 2 * a)))
        return sorted((inv0 + int(cum[i]), i, s) for i, s in cuts)

    def score(self, opts, rank, ch):
        """(crossings, the cut s): the cut off the front that crosses the fewest (cut_crossings' first)"""
        xs = self.cut_crossings(opts, rank, ch)
        return (xs[0][0], xs[0][2]) if xs else (math.inf, None)

    def cut_order(self, opts, lkey, ch):
        """cut_crossings with the lanes' launch order read off `lkey` {lane: its sort key round the source}: the cuts
        build tries, fewest crossings first (room_cut)"""
        lanes = sorted(opts, key=lambda l_: lkey[l_])
        return self.cut_crossings(opts, {l_: i for i, l_ in enumerate(lanes)}, ch)

    def arrange(self, opts, lkey, start=None):
        """(choice {lane: its option's index}, the cut s, crossings): the lanes' ways in and the cut that cross the
        fewest lanes against the launch order (`lkey` {lane: its sort key round the source}) -- `opts` {lane: its
        options, Group.options}. The search: from each lane's shortest way -- a pocket's shortest split (or `start`) --
        each POCKET's lanes taken
        together (in their order along it: the ones nearest one mouth out of it, the ones nearest the other out of
        that, the rest straight under, every split) and each other lane with more than one way alone, in turn, a
        change kept when it crosses fewer, until none does"""
        lanes = sorted(opts, key=lambda l_: lkey[l_])
        rank = {l_: i for i, l_ in enumerate(lanes)}
        choice = dict(start or {l_: 0 for l_ in lanes})
        evaluate = lambda ch: self.score(opts, rank, ch)
        units = self.units(opts, lanes)
        if start is None:
            # (each pocket from its shortest split: a lane's own shortest way may cross another's in the pocket)
            for alts in units:
                if alts and len(alts[0]) > 1:
                    choice.update(min(alts, key=lambda a_: sum(opts[l_][i][3] for l_, i in a_.items())))
        best = evaluate(choice)
        for _pass in range(8):
            moved = False
            for alts in units:
                for alt in alts:
                    c2 = {**choice, **alt}
                    if c2 == choice:
                        continue
                    v = evaluate(c2)
                    if v[0] < best[0]:
                        best, choice, moved = v, c2, True
            if not moved:
                break
        return choice, best[1], best[0]


def pocket_cross(u, v):
    """two ways of one pocket CROSS in it: the ends of their stretches there (Group.options' eighth element) alternate
    round the pocket's ring -- a lane out of one mouth past the berth of one that leaves another way, which no place
    on the walk shows"""
    if u is None or v is None or abs(u[0] - v[0]) > 1e-9:
        return False
    Pn, tol = u[0], 1e-6
    span = (u[2] - u[1]) % Pn
    if span < tol or Pn - span < tol:
        return False
    da, db = (v[1] - u[1]) % Pn, (v[2] - u[1]) % Pn
    ins = lambda d: tol < d < span - tol
    outs = lambda d: span + tol < d < Pn - tol
    return (ins(da) and outs(db)) or (ins(db) and outs(da))


def build(ctx, dest, _trunk=frozenset(), _cut=None):
    """the frame (a SimpleNamespace) of the bench ctx (braid.setup's reading of the board: ends, layers, taut paths)
    round the destination part `dest`. A ring lane whose landing lies short of where its ring's lanes enter the ring
    (two lane pitches past the farthest of their handoffs onto it) ends from the TRUNK instead --
    its berth is just round the corner (K51's SDQ4, a berth on the south face beside the corner) -- and the frame is
    built again with it there, until none does. `_cut`: a GROUP's ring cut, as room_cut tries it. A group's cut is, in
    turn: the ends model's (the sidecar's dest_cut point); the cut of the plan the bench was relayed from (the
    sidecar's frame_cut, for that plan's lanes: whole_route.keep_frame_cut); else room_cut's"""
    from types import SimpleNamespace
    F = SimpleNamespace()
    pcb = ctx.pcb
    # in the NETS order (setup's own, which tooth_layer keeps): ctx.paths lists the taut memo's hits first, so a
    # lane order read off it changed with the memo's state, and the solve's model with it
    # (DEST may name several parts, one source and several ends: ONE destination, the GROUP of them -- Group)
    dests, dest_all = bd.dest_refs(dest), dest
    dest = dests[0]
    lanes = [n for n in ctx.tooth_layer if n in ctx.paths and ctx.ends[n][2] in dests]
    src = collections.Counter(ctx.src_ref[n] for n in lanes).most_common(1)[0][0]
    F.M = [n for n in lanes if ctx.src_ref[n] == src]
    F.src, F.dst = src, dest
    F.dests = dests
    F.dest_of = {n: ctx.ends[n][2] for n in F.M}
    F.tooth = {n: tuple(map(float, ctx.ends[n][0])) for n in F.M}
    F.bend = {n: tuple(map(float, ctx.ends[n][1])) for n in F.M}
    SB = grown(box_of(pcb, src), F.tooth.values())
    # (each destination part's pad box grown by its own lanes' berths; a GROUP of them, one destination: its box the
    # parts' copper's, its shape and order the group's walk -- Group)
    F.DBs = {r: grown(box_of(pcb, r), [F.bend[n] for n in F.M if F.dest_of[n] == r]) for r in dests}
    _sraw = box_of(pcb, src)
    # (...and ONE ROW PART a group of one: a lane to its far row may run UNDER it, on a layer its pads leave open,
    # to a via at its berth -- Group's 'under' way -- where the part's box alone sends it round the part's end)
    F.group = Group(pcb, dests, ((_sraw[0] + _sraw[2]) / 2, (_sraw[1] + _sraw[3]) / 2)) \
        if len(dests) > 1 or group_of_one(pcb, dests, src) else None
    DB = F.group.bbox if F.group else F.DBs[dest]
    F.SB, F.DB = SB, DB                     # the arrays' pad boxes, grown to the line their stubs end on
    F.dpads = [(p.global_x, p.global_y) for r in dests for p in pcb.footprints[r].pads]   # the destination's pads
    # ---- the source side: the face each tooth leaves by (its escape's: tooth_face). A tooth on the far (west) face
    # goes round the source on a LEAD-IN to a start beside the side face of its side of the far face's cut (lead_ins,
    # below); one standing inside the array (a ball's via whose lane has not left it) has no way round, and is refused
    td_ = getattr(ctx, 'tooth_dir', None) or {}
    tf = {n: face(F.tooth[n], SB) for n in F.M}
    for n in F.M:
        # (its escape's face decides only where the far face is in question: the other faces as they always read)
        f_ = tooth_face(F.tooth[n], SB, td_.get(n))
        if 'W' in (f_, tf[n]):
            tf[n] = f_
    far = sorted(n for n in F.M if tf[n] == 'W')
    far_in = [n for n in far if F.tooth[n][0] >= _sraw[0] - 1e-6]
    if far_in:
        raise FarFace(far_in, f'whole route: {", ".join(far_in)} launch from the source\'s far face inside the array '
                              f'-- no way round the source from there')
    # ---- the trunk: straight, from the source's pad box through the destination's
    ca = np.array([(SB[0] + SB[2]) / 2, (SB[1] + SB[3]) / 2])
    cb = np.array([(DB[0] + DB[2]) / 2, (DB[1] + DB[3]) / 2])
    d = (cb - ca) / np.hypot(*(cb - ca))
    back = change_places.trunk_back(SB, bd.LPITCH)
    fwd = math.hypot(DB[2] - DB[0], DB[3] - DB[1]) / 2 + bd.LPITCH
    if F.group:
        # (a GROUP's square to the source's face toward it: the flow frame's own axis. The group's centre stands in
        # the space between its parts, and a trunk to it leant 11 degrees off that face: the lanes from the face to
        # the parts beside the trunk then crossed it at slopes to 4.9, past the 4 a sweep may take -- square, 2.4)
        d = np.array([1.0, 0.0])
        cb = np.array([DB[2], ca[1]])
        fwd = bd.LPITCH
    F.spine = cr.Spine([tuple(ca - d * back), tuple(cb + d * fwd)])
    F.mid = {n: in_frame(F.spine, ctx.paths[n]) for n in F.M}
    # ---- the destination side: classes, the far face's cut, the berths' order
    x0, y0, x1, y1 = DB
    F.PM = PM = list(F.M)                   # (the lanes round the destination: every lane, a group's too)
    prs = getattr(ctx, 'pairs', None) or {}
    F.gland = {}                            # a group lane's landing short of its berth: the mouth of its pocket
    F.tail = {}                             # ...and the points its tail goes by from there to its berth (landings)
    if F.group:
        G = F.group

        def _via_at_berth(n_):
            B_ = F.DBs[F.dest_of[n_]]
            return all(any(v.net_id == ctx.byname[leg][0] and via_in_box(v, B_) for v in ctx.base_vias)
                       for leg in (prs[n_] if n_ in prs else (n_,)))
        opts = {n: G.options(F.bend[n], ctx.stub_dir.get(n), F.dest_of[n], ctx.dest_layer.get(n), _via_at_berth(n))
                for n in F.M}
        lkey = {n: (perim_s(F.tooth[n], SB, getattr(ctx, 'src_cut', None)), F.M.index(n)) for n in F.M}
        # the ends model's ways in and cut (braid.setup, from the plan sidecar: each lane's place, the cut's point),
        # each taken as the option nearest it; else the group's own arrangement
        ent, dc_ = getattr(ctx, 'dest_entry', None) or {}, getattr(ctx, 'dest_cut', None)
        if ent and all(n in ent for n in F.M):
            ch = {n: min(range(len(opts[n])), key=lambda i, n=n: math.dist(G.pt(opts[n][i][1]), ent[n])) for n in F.M}
        else:
            ch = G.arrange(opts, lkey)[0]
        fc_ = getattr(ctx, 'frame_cut', None)
        if isinstance(dc_, (tuple, list)) and dc_[0] == 'P':
            dcut = G.s(dc_[1:])
        elif _cut is not None:
            dcut = _cut
        elif fc_ and sorted(fc_.get('lanes') or ()) == sorted(F.M):
            # (a bench RELAYED from a plan of these lanes: the cut that plan's frame took, its sidecar's -- the room is
            # read off where the via ends stand, and the relayer moved them onto the plan's layers. Measured again
            # there, a 74-lane bus's plan was made at one cut and laid out at the next but one, its layout no LP)
            dcut = float(fc_['s'])
        else:
            # (no cut from the ends model: the cut with ROOM on the rings first, the fewest crossings among those --
            # room_cut, each cut's frame built and measured)
            order_ = G.cut_order(opts, lkey, ch)
            if len(order_) > 1:
                return room_cut(ctx, dest_all, _trunk, order_)
            dcut = order_[0][2] if order_ else None
        F.way = {n: opts[n][ch[n]] for n in F.M}
        F.dcut = dcut
        F.cls = {}
        for n in F.M:
            f_ = G.side(F.way[n][1], dcut)
            if f_ in ('N', 'S') and n not in _trunk:
                F.cls[n] = f_
        F.P = {n: G.order(F.way[n][1], dcut, F.bend[n]) for n in F.M}
        # (the lanes leaving one mouth land across it in their order along the walk: Group.landings)
        by_m = collections.defaultdict(list)
        for n in F.M:
            if F.way[n][0] == 'mouth':
                by_m[F.way[n][2]].append(n)
        def _pad_of(n_):
            # (a single lane's own pad: its part's nearest its berth -- its stub runs between the two)
            if n_ in prs:
                return None, None
            pads_ = [(p_.global_x, p_.global_y) for p_ in pcb.footprints[F.dest_of[n_]].pads]
            return tuple(F.bend[n_]), min(pads_, key=lambda c_: math.dist(c_, F.bend[n_]))
        for (a, b), mem in by_m.items():
            mem.sort(key=lambda n: (F.P[n], F.M.index(n)))
            lands_, tails_ = G.landings(a, b, [(n, F.way[n], *_pad_of(n)) for n in mem], bd.LPITCH)
            F.gland.update(lands_)
            F.tail.update(tails_)
        F.pcut = {r: cut([F.bend[n][1] for n in F.M if F.dest_of[n] == r and face(F.bend[n], F.DBs[r]) == 'E'],
                         F.DBs[r][1], F.DBs[r][3]) for r in dests}
    else:
        bf = {n: face(F.bend[n], DB) for n in PM}
        dcut = cut([F.bend[n][1] for n in PM if bf[n] == 'E'], y0, y1)
        if getattr(ctx, 'dest_cut', None) is not None:
            # the ends model's own cut (braid.setup, from the plan sidecar): recomputed here from the laid stubs, which
            # stand a hair off the menu's exits, two near-equal gaps could split the far face the other way, and the
            # solve would face crossings the model never priced (a K44 bus: 176 crossings planned, 344 solved, no plan
            # proved). A cut off the far face (whole_ends' WINDING) sends the berths past it round the other side
            dcut = ctx.dest_cut
        F.dcut = dcut
        F.cls = {}
        for n in PM:
            f_ = ring_side(F.bend[n], DB, dcut) or 'W'
            if f_ in ('N', 'S') and n not in _trunk:
                F.cls[n] = f_
        F.P = {n: perim_c(F.bend[n], DB, dcut) for n in F.M}
        F.pcut = {dest: dcut}
    near = [n for n in PM if n not in F.cls]

    def perim_berth(n_, p):
        """where berth point p of lane n_ lies round its own part's box, unrolled at that box's cut (a pair's tips
        stand on one part)"""
        b_ = F.dest_of[n_]
        return perim_c(p, F.DBs[b_], F.pcut[b_])
    # (north to south round the destination; a stack at a berth -- a tie, tie_rank -- in its lanes' order at the
    # source, round the source's box unrolled at its middle: the far face's cut is not known yet, and the order within
    # one stack is all it decides)
    _bt = tie_rank(F.P)
    F.final = sorted(F.M, key=lambda n: (_bt[n], perim_s(F.tooth[n], SB), F.M.index(n)))
    # the source's far face's CUT (src_cut): the ends model's (the plan sidecar's, as the destination's), else the gap
    # between its teeth that makes the fewest crossings with the berths' order
    fi_ = {n: i for i, n in enumerate(F.final)}

    def _xings(c_):
        _tr = tie_rank({n: perim_s(F.tooth[n], SB, c_) for n in F.M})
        k_ = sorted(F.M, key=lambda n: (_tr[n], fi_[n]))
        return sum(1 for i, a in enumerate(k_) for b in k_[i + 1:] if fi_[a] > fi_[b])
    scut = getattr(ctx, 'src_cut', None)
    if scut is None:
        scut = src_cut([F.tooth[n][1] for n in far], SB[1], SB[3], rank=_xings if far else None)
    F.scut = float(scut)
    F.far = far
    for n in far:
        tf[n] = 'N' if F.tooth[n][1] <= F.scut else 'S'            # (the side face it goes round to)
    _prs0 = getattr(ctx, 'pairs', None) or {}
    import pairs as _pairs0
    _run_ids = {ctx.byname[n][0] for n in F.M} | {ctx.byname[g][0] for n in F.M for g in _prs0.get(n, ())
                                                  if g in ctx.byname}
    F.lead = lead_ins(F, far, F.scut, lambda n: bd.LANE_MIN + (_pairs0.pitch(bd.TRACK) if n in _prs0 else 0.0), SB,
                      obst=lead_obstacles(ctx, src, dest, SB, _run_ids) if far else (),
                      layer=lambda n: ctx.tooth_layer.get(n))
    # the REFERENCE paths (the geometry picks each column's free interval nearest one): a lane's taut path, except
    # where it runs INSIDE a pad box -- a taut string has no width and threads gaps between balls no track fits --
    # where it takes the box's edge on the lane's own side (a ring's at the destination, its tooth's face's at the
    # source) a ring margin out: SA0 was bounded south of the destination's corner, its handoff north of it
    for n in F.M:
        side = {}
        path_n = ctx.paths[n]
        if n in F.lead:
            # (a far-face lane: from the end of its lead-in along its side face, at its own offset, to past the near
            # face's corner, and on from where its taut path is past it -- the taut path itself may round the source
            # the other way, and a lane started beside the north face was drawn back down the far face to it)
            st_ = F.lead[n][-1]
            cx_ = SB[2] + bd.LPITCH
            s_c = float(F.spine.project_pt((cx_, st_[1]))[0])
            path_n = [tuple(st_), (cx_, st_[1])] + [p for p in _dense(ctx.paths[n], bd.LPITCH / 2)
                                                   if float(F.spine.project_pt(p)[0]) > s_c + bd.LPITCH]
        elif tf[n] in ('N', 'S'):
            side['src'] = tf[n]
        if n in F.cls:
            side['dst'] = F.cls[n]          # (a ring's lane passes the destination on its ring's side)
        if not side and n not in F.lead:
            continue
        pts = []
        # densified first: a taut string's straight between two corners runs through a box too (K28 SCKE0 from its
        # south-face tooth straight to a corner past the source's east face), and only its points can be moved
        for (x, y) in _dense(path_n, bd.LPITCH / 2):
            for key_, b_ in (('src', SB), ('dst', DB)):
                if key_ in side and b_[0] < x < b_[2] and b_[1] < y < b_[3]:
                    y = b_[1] - bd.LPITCH if side[key_] == 'N' else b_[3] + bd.LPITCH
            pts.append((x, y))
        F.mid[n] = in_frame(F.spine, pts)
    F.se = {n: tuple(map(float, F.spine.project_pt(F.gland.get(n, F.bend[n])))) for n in near}
    F.H0 = (min(F.se[n][0] for n in near) if near else float(F.spine.project_pt((x0, (y0 + y1) / 2))[0]))
    perim_src = lambda p: perim_s(p, SB, F.scut)
    # a PAIR is one lane here: its two tips must stand together at both ends, no other lane's end between them ON
    # THE PAIR'S LAYER there (a lane ending on the other layer runs under the pair's end legs: K41's SCKE1 berths on
    # B.Cu at the midpoint of SCK's F.Cu berth tips, as a human stacks them)
    prs = getattr(ctx, 'pairs', None) or {}
    split = []
    splits = []                                         # (pair, 'tooth' | 'berth', the lanes between its tips)
    import route_layers
    _nl = len(route_layers.layers())

    def via_end(n_, k_):
        """(more routing layers than two) each leg's stub at end k_ carries a via inside its array: the lane's layer
        there is the solve's (whole_solve's via ends)"""
        if _nl == 2:
            return False
        box = F.SB if k_ == 0 else F.DBs[F.dest_of[n_]]
        for leg in (prs[n_] if n_ in prs else (n_,)):
            nid = ctx.byname[leg][0]
            if not any(v.net_id == nid and via_in_box(v, box) for v in ctx.base_vias):
                return False
        return True
    # every lane with an end between a pair's two tips, whatever its layer there: a solve that chooses ends' layers
    # (whole_solve's via ends, on more routing layers than two) keeps each off the pair's
    F.tip_between = {}
    for k_ in (0, 1):
        lay_ = ctx.tooth_layer if k_ == 0 else ctx.dest_layer
        at = []                         # (position round the box, lane, its layer there, the box: a berth's its part's)
        for n in F.M:
            tips = ctx.pair_ends[n][k_] if n in prs else (ctx.ends[n][k_],)
            g_ = None if k_ == 0 else F.dest_of[n]
            at += [((perim_src if k_ == 0 else lambda p_, n_=n: perim_berth(n_, p_))(tuple(map(float, t))), n, lay_[n],
                    g_) for t in tips if t is not None]
        for n in prs:
            vs = sorted(v for v, o, _L, _g in at if o == n)
            if n not in F.M or len(vs) < 2:
                continue
            gn = None if k_ == 0 else F.dest_of[n]
            B_ = SB if k_ == 0 else F.DBs[gn]
            whole = 2 * (B_[2] - B_[0] + B_[3] - B_[1])
            F.tip_between[(n, k_)] = sorted({o for v, o, _L, g in at if o != n and g == gn
                                             and between(vs[0], vs[-1], v, whole)})
            inside = sorted({o for v, o, L, g in at if o != n and g == gn and L == lay_[n]
                             and between(vs[0], vs[-1], v, whole) and not (via_end(n, k_) or via_end(o, k_))})
            if inside:
                split.append(f'{n} at its {("tooth", "berth")[k_]} (round {", ".join(inside)})')
                splits.append((n, ('tooth', 'berth')[k_], inside))
    if split:
        raise PairSplit(splits, f'whole route: pair(s) split by other lanes -- {"; ".join(split)} -- a pair is one lane')
    # each lane's LANDING: where its lane meets its berth -- the berth itself, or for a pair on a ring's face (its stub
    # across the ring) the end of the straight run it takes out of its berth (pairs.end_run: its end connector onto
    # the pose and the router's probe past it), which the lane then runs straight into the berth -- and past that the
    # run its turn off the ring takes: the pair turns 90 degrees there in two 45-degree bends a turning radius apart
    # (pairs.turn_straight_steps), and the diagonal between them eats that much of the straight on either side of the
    # corner; and a grid step more, as the lane's line lands between grid lines. Landed at the end run alone, the turn
    # had no room (K28 SDQS1 at DU1's north-west corner: no pose reachable from any start); at the turn's run exactly,
    # the deepest pose lay one cell past the reach of a line rounded to the grid
    import pairs as _pairs
    # The same for a pair ending from the TRUNK on a face across it (a berth just round the destination's corner): it
    # arrived along the trunk and hooked into its tips with no end run (K35 SDQS0 at DU1's south face)
    F.land = dict(F.bend)
    F.land.update(F.gland)
    td = tuple(float(v) for v in F.spine.d[-1])
    for n in [n for n in prs if n in F.M]:
        e = ctx.stub_dir.get(n)
        if e is None:
            continue
        el = math.hypot(*e)
        if n in F.cls or abs(e[0] * td[0] + e[1] * td[1]) < math.sqrt(0.5) * el:
            tips = ctx.pair_ends[n][1]
            m = _pairs.mid(tips[0], tips[1])
            r = _pairs.end_run(ctx.cfg, tips, e) + (_pairs.turn_straight_steps(ctx.cfg) + 1) * ctx.cfg.grid_step
            F.land[n] = (float(m[0] + e[0] * r), float(m[1] + e[1] * r))
    # ...and each lane's START, the same at its tooth: the tooth, or for a pair whose stub stands across the trunk (a
    # tooth on the source's side face) the end of its end run out of its tooth and the run its turn onto the trunk
    # takes -- the lanes launched farther along that face pass outside it there, as a ring's lanes pass outside a ring
    # pair's landing. Started at its tooth, the pair had no room to turn: the lanes from the face's far part passed
    # 0.36 to 0.58 mm out, and it folded between them and its own teeth (K35 and K41: SCK on the source's south face)
    F.start = dict(F.tooth)
    t0 = tuple(float(v) for v in F.spine.d[0])
    for n in [n for n in prs if n in F.M]:
        e = ctx.tooth_dir.get(n)
        if e is None:
            continue
        el = math.hypot(*e)
        if el > 1e-9 and abs(e[0] * t0[0] + e[1] * t0[1]) < math.sqrt(0.5) * el:
            tips = ctx.pair_ends[n][0]
            m = _pairs.mid(tips[0], tips[1])
            r = _pairs.end_run(ctx.cfg, tips, e) + (_pairs.turn_straight_steps(ctx.cfg) + 1) * ctx.cfg.grid_step
            F.start[n] = (float(m[0] + e[0] / el * r), float(m[1] + e[1] / el * r))
    # ...and a far-face lane's: the end of its LEAD-IN round the source's corner (lead_ins, above), drawn as it is
    for n, pts_ in F.lead.items():
        F.start[n] = tuple(map(float, pts_[-1]))
    F.st = {n: tuple(map(float, F.spine.project_pt(F.start[n]))) for n in F.M}
    # (a stack at the source in its lanes' order at their berths)
    _ti = tie_rank({n: perim_src(F.tooth[n]) for n in F.M})
    _fi = {n: i for i, n in enumerate(F.final)}
    F.launch = sorted(F.M, key=lambda n: (_ti[n], _fi[n]))
    # ---- the rings
    dpads = F.dpads
    cen = (sum(p[0] for p in dpads) / len(dpads), sum(p[1] for p in dpads) / len(dpads))
    north = 1.0 if F.spine.xy(F.H0, 1.0)[1] < F.spine.xy(F.H0, 0.0)[1] else -1.0   # the sign of o toward the north
    width = lambda n: bd.LANE_MIN + (_pairs.pitch(bd.TRACK) if n in (getattr(ctx, 'pairs', None) or {}) else 0.0)
    F.o_h = {n: F.se[n][1] for n in near}
    tails = [tuple(map(float, F.spine.xy(F.H0, F.o_h[n]))) for n in near] + [F.bend[n] for n in near]
    # the rings go outside the other parts' copper that hugs the destination too (a decoupling cap at its corner): a
    # pad within a lane pitch and two lanes' room of the hull is one more thing the ring goes round, its corners in it
    base = dpads + [F.bend[n] for n in PM] + tails
    for ref_, fp_ in pcb.footprints.items():
        if ref_ in (src, *dests):
            continue
        for p_ in fp_.pads:
            if _rings_round(p_) and _inside((p_.global_x, p_.global_y), base, bd.LPITCH + 2 * bd.LANE_MIN):
                more = board_rules.pad_more(p_, bd.CLEAR)
                hx, hy = (p_.size_x or 0.0) / 2 + more, (p_.size_y or 0.0) / 2 + more
                tails += [(p_.global_x + sx * hx, p_.global_y + sy * hy) for sx in (-1, 1) for sy in (-1, 1)]
    # a part ON a ring's stack -- the handoff line from the ring's start to its outermost lane, its copper within a
    # clearance -- though it lies past the hull's margin: stacked through it, a ring's first lane was planned on the
    # part's pad. The ring passes INSIDE it when its lanes fit between it and the destination's copper, the stack
    # packed into that gap; else the part is one more thing the ring goes round. Taken round always, a header lying
    # along the face with the ring's berths between it and the face sent the ring outside it and its lanes back in
    # (synth_handoff pth_corner); stacked through always, a cap at the corner had the ring's start on its pad
    # (s4_pathF)
    # (a ring whose spine FOLDS BACK along the trunk from its start -- started past the corner it wraps -- is stacked
    # again from the destination's near corner: near_k, _stack_rings)
    # (a part taken round for one ring is that ring's alone: its pads join the hull of the ring on whose stack it lies,
    # never the other's -- a pin header along the board's edge beside the destination, too near for one ring's stack to
    # pass inside it, ran the length of both arrays, and in a hull the two rings shared it pulled the OTHER ring's
    # start back along the trunk to the source, 0.2 mm past one of its lanes' entry: eight crossings with no room)
    tails0, near_k = list(tails), frozenset()
    td_ = tuple(float(v) for v in F.spine.d[-1])
    # (on more routing layers than two a ring's lanes pass a part beside the destination stacked across the layers they
    # run on -- every routing layer but a ground plane's, route_layers.plane_kinds: a power plane's runs are priced, a
    # ground plane's are not taken: a pin header along the memory's top face 2.4 mm off, the face's 21 lanes 4.2 mm side
    # by side, was taken round on the board's edge, every top-face lane climbing through the header's pins and back; the
    # human's lanes pass inside it on three layers)
    import route_layers
    RL_ = route_layers.layers()
    kinds_ = route_layers.plane_kinds(pcb, RL_)
    stack_layers = max(1, sum(1 for L_ in RL_ if kinds_.get(L_) != 'gnd')) if len(RL_) > 2 else 1
    while True:
        in_hull, rtails, packed, ahead = {}, {}, {}, {}
        F.ring_squeeze = {}
        for _pass in range(2 * len(pcb.footprints) + 2):
            hits, room = _stack_rings(F, ctx, pcb, src, dest, dpads, near, tails0, north, width, cen, in_hull, packed,
                                      near_k, rtails, ahead)
            acted = False
            for k in sorted(hits):
                ref_, inner = min(hits[k], key=lambda h: (h[1], h[0]))      # the nearest part on the stack
                edge_in = room_inside(*room[k], inner, bd.TRACK, bd.CLEAR, bd.LANE_MIN, layers=stack_layers)
                if edge_in is not None and packed.get(k) != edge_in:
                    packed[k] = edge_in                     # inside: the lanes packed between the destination and it
                    # (its reference stack squeezed into the gap where it fits only across its layers: the geometry
                    # spaces the lanes on each layer)
                    F.ring_squeeze[k] = min(1.0, (inner - bd.TRACK / 2 - bd.CLEAR - edge_in) / max(room[k][2], 1e-9))
                    acted = True
                elif edge_in is None and k not in ahead and \
                        (past_ := _past_part(F, pcb, ref_, k, dpads, north, room[k][2] / stack_layers)) is not None:
                    # no room inside, but the part stands BEFORE this ring's side of the destination along the trunk
                    # and a corridor between the two takes the ring's lanes: the ring leaves the trunk PAST the part
                    ahead[k] = past_
                    acted = True
                elif edge_in is None:
                    in_hull.setdefault(k, set()).add(ref_)  # no room: this ring goes round it
                    for p_ in pcb.footprints[ref_].pads:
                        hx, hy = (p_.size_x or 0.0) / 2, (p_.size_y or 0.0) / 2
                        rtails.setdefault(k, []).extend((p_.global_x + sx * hx, p_.global_y + sy * hy)
                                                        for sx in (-1, 1) for sy in (-1, 1))
                    acted = True
            if not acted:
                break
        folds = {k for k, rg_ in F.rings.items() if k not in near_k and min(
            (float(p_[0]) - float(rg_.pts[0][0])) * td_[0] + (float(p_[1]) - float(rg_.pts[0][1])) * td_[1]
            for p_ in rg_.pts) < -bd.LPITCH}
        if not folds:
            break
        near_k = near_k | folds
    short = set()
    for k, ring in F.rings.items():
        mem = [n for n in F.M if F.cls.get(n) == k]
        entry = max(ring.project_pt(F.spine.xy(F.Hk[k], F.o_h[n]))[0] for n in mem) + 2 * bd.LANE_MIN
        short |= {n for n in mem if ring.project_pt(F.land[n])[0] < entry}
    if short:
        return build(ctx, dest_all, _trunk | frozenset(short), _cut=F.dcut if F.group is not None else None)
    return F


def room_cut(ctx, dest, trunk, order):
    """a GROUP's frame at the ring cut chosen by ROOM first, crossings second: each cut of `order` [(crossings, gap,
    s)], fewest crossings first (Group.cut_order), its frame built (build, `_cut`) and its rings measured (ring_over);
    the first whose rings no stretch overfills, else the one that overfills the least -- the fewer crossings on a tie.
    Taken on crossings alone, a row part's twelve lanes were framed eleven round one side and along the strip between
    its pads and the board's edge, two parts' pads in that strip on the outer layers and no via's room past them: the
    solve priced the strip over, and six lanes laid no path in their band. The frame carries (lanes over, crossings,
    the cuts measured) as `cut_room`"""
    best, C, items, n = None, None, None, 0
    for x_, _i, s_ in order:
        F_ = build(ctx, dest, trunk, _cut=s_)
        if C is None:
            C, items = ring_room(ctx, F_), via_cut_items(ctx, F_)
        over = ring_over(ctx, F_, C, items)
        n += 1
        F_.cut_room = (over, x_, n)
        if over == 0:
            return F_
        if best is None or over < best.cut_room[0]:
            best = F_
    best.cut_room = best.cut_room[:2] + (n,)
    return best


def via_cut_items(ctx, F):
    """[((x, y), its reach)]: the copper the solve keeps a lane's changes a via's reach off (its built-in via cuts) --
    every pad of the parts other than the source and the destination, its larger half size, and the TEETH of the nets
    outside the bus (whole_ctx.foreign_teeth: their stubs' ends on the arrays' box lines)"""
    import whole_ctx
    items = [((pd_.global_x, pd_.global_y), max(pd_.size_x, pd_.size_y) / 2 + board_rules.pad_more(pd_, bd.CLEAR))
             for ref_, fp_ in ctx.pcb.footprints.items() if ref_ not in (F.src, *F.dests) for pd_ in fp_.pads
             if pd_.pad_type != 'np_thru_hole' and any(L.endswith('.Cu') for L in pd_.layers)]
    items += [((x_, y_), r_) for (x_, y_, r_, _L, _nm) in whole_ctx.foreign_teeth(ctx, list(F.M),
                                                                                  (F.SB, *F.DBs.values()))]
    return items


def ring_via_cuts(ctx, F, items, Hn, rs, end, u_ring, LD, off):
    """the solve's built-in via cuts on the RINGS ([{lane, u, w, built}]): past the handoff, on a ring lane's ring
    stretch, an item of `items` (via_cut_items) within a via's reach of the lane keeps its changes off that stretch --
    the passives hugging the destination's faces stand under the rings, and three lanes' changes were planned on two
    0402s' pads under a destination's face. A pad across the ring's stack (its lanes' pitches and a standoff out) cuts
    each lane by that lane's own place in the stack. `Hn`, `rs`, `end`,
    `u_ring` the solve's route coordinates (whole_passages.route_coords); `LD(n)` a pair's dive run either side, `off`
    {lane: a pair's barrel offset}"""
    import pairs as _pairs
    prs = getattr(ctx, 'pairs', None) or {}
    PITCH, TRK, VIA, CLR = bd.LANE_MIN, bd.TRACK, bd.VIA_SIZE, bd.CLEAR
    out = []
    _dcp = F.dpads
    _dcen = (sum(x_ for x_, _y in _dcp) / len(_dcp), sum(y_ for _x, y_ in _dcp) / len(_dcp))
    for k_, sp_ in sorted(F.rings.items()):
        mem_ = [n for n in F.M if F.cls.get(n) == k_]
        if not mem_:
            continue
        band_ = sum(PITCH + (_pairs.pitch(TRK) if n in prs else 0.0) for n in mem_) + 2 * PITCH
        wid_ = {n: PITCH + (_pairs.pitch(TRK) if n in prs else 0.0) for n in mem_}
        sbe_ = {n: end[n] - Hn[n] + rs[k_] for n in mem_}             # where on the ring each lane berths
        for (px_, py_), rp_ in items:
            sb_, ob_ = (float(v_) for v_ in sp_.project_pt((px_, py_)))
            if not (1e-6 < sb_ < float(sp_.S[-1]) - 1e-6):
                # (a pad past the ring's ends projects onto them, its offset read off the end leg's line: parts
                # 15-50 mm behind the source stood 'beside' a ring and cut its lanes at its start)
                continue
            oc_ = float(sp_.project_pt(_dcen)[1])
            out_ = (ob_ - 0.0) * (1.0 if 0.0 >= oc_ else -1.0)      # (its distance OUT from the ring spine)
            for n in mem_:
                w_ = rp_ + VIA / 2 + CLR + (LD(n) if n in prs else 0.0)
                reach_ = rp_ + VIA / 2 + CLR + off[n]
                if not (-reach_ < out_ < band_ + reach_):
                    continue
                # (by the lane's own place in the stack -- a ring's lanes peel off to their berths in order, so
                # where the pad stands the lanes still on the ring that berth before this one run inside it: its
                # offset their widths and half its own, a lane pitch either way for the geometry, as a trunk
                # lane's reference. The whole stack cut every lane of the ring: six pairs of one face with no change
                # position left in their windows)
                o_n = sum(wid_[m_] for m_ in mem_ if m_ != n and sb_ < sbe_[m_] < sbe_[n]) + wid_[n] / 2
                if abs(out_ - o_n) >= reach_ + PITCH:
                    continue
                u_ = u_ring(n, sb_)
                if Hn[n] < u_ + w_ and u_ - w_ < end[n]:
                    out.append({'lane': n, 'u': u_, 'w': w_, 'built': 1})
    return out


def corners_of(b):
    """a box's four corners, in order round it"""
    return [(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])]


def walk_of(pcb, F):
    """the outline the lanes of frame F go round, points in order: the group's walk, or the destination's copper's box"""
    return [tuple(q_[:2]) for q_ in F.group.E.coords[:-1]] if F.group else corners_of(copper_box(pcb, F.dst))


class Columns:
    """the columns of a frame, its trunk and its rings: the free runs of each layer on the line square to its spine at s
    (round_room.Beside: what stands there, each thing by its own shape), the bus's own nets left out; a ring's on its
    spine's side of the destination. `closed`: Beside's -- what is no lane's though no copper stands there"""

    def __init__(self, ctx, F, closed):
        import route_layers
        import round_room
        prs = getattr(ctx, 'pairs', None) or {}
        bus = {ctx.byname[n][0] for n in F.M} | {ctx.byname[g][0] for n in F.M for g in prs.get(n, ()) if g in ctx.byname}
        self.beside = round_room.Beside(
            ctx.pcb, route_layers.layers(), bd.TRACK, bd.CLEAR, ctx.cfg.grid_step, bd.LANE_MIN,
            edge=float(getattr(ctx.cfg, 'board_edge_clearance', 0.0) or 0.0), skip=(F.src, *F.dests), nets=bus,
            segments=ctx.base_segments, vias=ctx.base_vias, closed=closed)
        self.PMIN, self._cache = self.beside.pitch, {}
        self.DCEN = (sum(x_ for x_, _y in F.dpads) / len(F.dpads), sum(y_ for _x, y_ in F.dpads) / len(F.dpads))

    def column(self, fk, sp, s, ring=True):
        key = (fk, round(s, 4))
        if key not in self._cache:
            k_, far = sp.seg_of(s), 8.0 if ring else 15.0
            got = self.beside.runs((sp.P[k_, 0] + (s - sp.S[k_]) * sp.d[k_, 0], sp.P[k_, 1] + (s - sp.S[k_]) * sp.d[k_, 1]),
                                   (sp.nrm[k_, 0], sp.nrm[k_, 1]), -far, far)
            # (a ring's cut at the destination's middle: where the line passes the part by, before its corner, one run lies
            # on both sides of the spine, and left out by its own middle the lanes there had none)
            oc_ = float(sp.project_pt(self.DCEN)[1])
            lo_, hi_ = (-math.inf, math.inf) if not ring else (oc_, math.inf) if oc_ < 0 else (-math.inf, oc_)
            self._cache[key] = {L_: [(max(r_[0], lo_), min(r_[1], hi_), *r_[2:]) for r_ in rs_ if r_[1] > lo_ and r_[0] < hi_]
                                for L_, rs_ in got.items()}
        return self._cache[key]


def ring_room(ctx, F):
    """Columns for the ROOM ROUND THE DESTINATION: it stands on EVERY layer, by the outline of its copper (walk_of) -- a
    ring stretch's room is from the parts' copper OUT, on a layer they leave open too, where a lane may also pass under
    them. Not the boxes grown to where their lanes end (DBs): one side's ends stand off by the middle of them all, and a
    strip whose lanes end nearer was read as shut"""
    return Columns(ctx, F, [(corners_of(copper_box(ctx.pcb, F.src)), f'src {F.src}', None),
                            (walk_of(ctx.pcb, F), 'dest ' + '+'.join(F.dests), None)])


def lane_room(ctx, F):
    """Columns for a PLAN'S LANES, layer by layer, as the embedding and the geometry will hold them: the arrays' boxes grown
    to where their stubs end, the source's on every layer, a group's part on its own pads' layers alone"""
    return Columns(ctx, F, [(corners_of(F.SB), f'src {F.src}', None)] +
                   [(corners_of(B_), f'dest {r_}', F.group.own[r_] if F.group else None) for r_, B_ in F.DBs.items()])


def ring_over(ctx, F, C=None, items=None, rows=None):
    """the LANES OVER at the frame F's worst ring column: lane pitches past the room, rounded up. A column across the ring
    every quarter mm: what stands there by its own shape (ring_room), a lane's pitch -- a pair's its legs' too -- for each
    lane present (between its handoff and its landing), packed into the free runs of every layer it may take there, its
    width split among them as a flow lets it (so a column counted over is over whatever layers the lanes take), each run
    less the room of every BERTH VIA standing within a via's room of the column (on every layer: whole_passages.survey's
    via room). A lane
    whose berth is no via end -- on two routing layers every lane, on more one whose stub carries no via (build's
    via_end, the solve's VEND) -- ends on its berth's layer, and holds it back from its landing to the last place the
    solve lets it change: its end room short of its berth (the solve's VIN1: two via rooms, a pair's dive room, the
    face zone on escape ends; the first place a via stands back along a surface end), stepped back past every built-in via
    cut on its ring (ring_via_cuts, the solve's own); past that place no change brings it off that layer. 0 where every
    column fits. `C` the rings' columns (ring_room), `items` the via cuts' copper (via_cut_items): both the same for every
    cut of one frame. `rows`: a list that takes each place over, (lanes over, ring, s, its lanes, the one layer or None)
    -- the lanes that lie on one layer end to end counted against that layer besides (short_rings)"""
    import route_layers
    import whole_passages as wp
    import pairs as _pairs
    if not getattr(F, 'rings', None):
        return 0
    LAYN = route_layers.layers()
    LI = {L_: i_ for i_, L_ in enumerate(LAYN)}
    prs = getattr(ctx, 'pairs', None) or {}
    C = ring_room(ctx, F) if C is None else C
    C._cache = {}                                   # (columns keyed by the frame's name: another cut's rings)
    G_ = bd.LANE_MIN / 5                            # (the solve's grid: whole_solve.GRID)
    Hn, rs, entry, end, tend, u_ring = wp.route_coords(F, G_)
    QW = lambda v_: int(round(v_ * 1000))           # noqa: E731  (microns, as the solve's rows)
    PM = QW(C.PMIN)
    wid = {n: QW(C.PMIN + (_pairs.pitch(bd.TRACK) if n in prs else 0.0)) for n in F.M}
    VIA_R = max(bd.VIA_NEED, _pairs.via_ring(ctx.cfg) + ctx.cfg.grid_step)
    vias, free = [], set()
    for n in F.M:
        B_ = F.DBs[F.dest_of[n]]
        legs = prs[n] if n in prs else (n,)
        got = [[v for v in ctx.base_vias if v.net_id == ctx.byname[leg][0] and via_in_box(v, B_)] for leg in legs
               if leg in ctx.byname]
        vias += [(v.x, v.y, n) for vs_ in got for v in vs_]
        if len(LAYN) > 2 and got and all(got):
            free.add(n)
    vias_of = {v.net_id for v in ctx.base_vias}
    flat_ = {n: LI[ctx.dest_layer[n]] for n in F.cls if rows is not None and n not in prs and len(LAYN) > 2
             and ctx.tooth_layer.get(n) == ctx.dest_layer.get(n) in LI and ctx.byname[n][0] not in vias_of}
    STEP = 0.25                                     # (the solve's rows' columns apart)
    # (each held lane's last place to change, as the solve reads it: its end room short of its landing, back past
    # every built-in via cut on its ring)
    VNEED = bd.VIA_NEED
    esc_ = getattr(ctx, 'escape', None)
    esc_ = (getattr(ctx, 'plan', None) or {}).get('escape') if esc_ is None else esc_
    axis_ = lambda u: u if u is not None else (1.0, 0.0)     # noqa: E731
    vin1 = {n: (_pairs.dive_room(ctx.cfg, ctx.pair_ends[n][1], axis_(ctx.stub_dir.get(n))) if n in prs else 2 * VNEED)
            for n in F.M}
    if esc_:
        vin1 = {n: max(v_, 3 * VNEED + bd.LANE_MIN) for n, v_ in vin1.items()}
    if len(LAYN) > 2:
        # (...a single lane's that ends on its pads' layer with no via: the first place back along its berth where one
        # stands, as the solve lets it change there -- held a face zone back instead, two lanes were counted one over
        # in a strip each left by a change of layer beside its own pin)
        sz_ = change_places.sizes(bd.VIA_SIZE, bd.TRACK, bd.CLEAR)
        cop_ = change_places.Copper.on(ctx.pcb, board_rules.standing_holes(ctx), ctx.base_segments, ctx.base_vias)
        for n in F.M:
            if n in F.cls and n not in free and n not in prs:
                r_ = cop_.first([F.bend[n]], [ctx.stub_dir.get(n)], ctx.byname[n][0], vin1[n], sz_)[0]
                if r_ < math.inf:
                    vin1[n] = float(r_)
    l_dive = _pairs.via_straight(ctx.cfg, (math.sqrt(0.5), math.sqrt(0.5))) + ctx.cfg.grid_step
    off_ = {n: (_pairs.dive_offset(ctx.cfg, _pairs.pitch(bd.TRACK) / 2) if n in prs else 0.0) for n in F.M}
    cuts_ = collections.defaultdict(list)
    items = via_cut_items(ctx, F) if items is None else items
    # (only the copper a ring's stack can reach: the rings' box grown by their stacks and a via's reach -- the cuts
    # past it none)
    reach_ = sum(bd.LANE_MIN + (_pairs.pitch(bd.TRACK) if n in prs else 0.0) for n in F.cls) + 3 * bd.LANE_MIN + \
        bd.VIA_SIZE / 2 + bd.CLEAR + max([r_ for _p, r_ in items] + [0.0]) + max(off_.values(), default=0.0)
    rx_ = [float(p_[0]) for sp_ in F.rings.values() for p_ in sp_.pts]
    ry_ = [float(p_[1]) for sp_ in F.rings.values() for p_ in sp_.pts]
    items = [it_ for it_ in items if min(rx_) - reach_ <= it_[0][0] <= max(rx_) + reach_
             and min(ry_) - reach_ <= it_[0][1] <= max(ry_) + reach_]
    for c_ in ring_via_cuts(ctx, F, items, Hn, rs, end, u_ring, lambda _n: l_dive, off_):
        cuts_[c_['lane']].append((c_['u'] - c_['w'], c_['u'] + c_['w']))
    hold = {}
    for n in F.M:
        if n not in F.cls or n in free or ctx.dest_layer.get(n) not in LI:
            continue
        u_ = end[n] - vin1[n]
        while u_ > Hn[n] and any(a_ <= u_ <= b_ for a_, b_ in cuts_[n]):
            u_ -= G_
        hold[n] = max(u_ - Hn[n] + rs[F.cls[n]], 0.0)          # (its ring's s)

    worst = 0
    for fk, sp, ring in wp.frames(F):
        if not ring:
            continue
        vso_ = [(*(float(v_) for v_ in sp.project_pt(p_[:2])), p_[2]) for p_ in vias]
        s_ = 0.0
        while s_ <= sp.L:
            # (a lane at its own via stands in that via's room: it asks for none beside it)
            own_ = {n for sv_, _ov, n in vso_ if abs(sv_ - s_) <= VIA_R}
            pres = {n: u_ for n, u_ in wp.present(F, fk, s_, entry, tend, end, Hn, u_ring).items() if n not in own_}
            if pres:
                col = C.column(fk, sp, s_, ring)
                near_ = sorted(ov_ for sv_, ov_, _n in vso_ if abs(sv_ - s_) <= VIA_R)
                cap, groups, lost = {}, collections.defaultdict(int), 0
                pn_ = list(pres)
                for L_ in range(len(LAYN)):
                    for j_, r_ in enumerate(col[L_]):
                        lo_, hi_ = r_[0] - C.PMIN / 2, r_[1] + C.PMIN / 2
                        # (less the vias' rooms, each stretch once: two vias one after the other along the ring take the
                        # room of one -- each taken off for itself, a strip a lane passes two of them in held none)
                        room_, at_v = hi_ - lo_, lo_
                        for ov_ in near_:
                            a_, b_ = max(at_v, ov_ - VIA_R), min(hi_, ov_ + VIA_R)
                            if b_ > a_:
                                room_, at_v = room_ - (b_ - a_), b_
                        # (whole lanes: a stretch and a half beside another and a half is no third lane's)
                        cap[(L_, j_)] = max(0, QW(room_) if any(wid[n] != PM for n in pn_) else QW(room_ + 1e-6) // PM * PM)
                for n in pn_:
                    # (any stretch of the ring's side on a layer it may take there: a lane goes outside of what stands
                    # next to the part as well as inside. Held to the stretch nearest its reference, a lane that was laid
                    # round a capacitor's far side was counted one over in the strip on its near side)
                    held_ = n in hold and s_ >= hold[n] - 1e-9
                    bins = [k_ for k_ in cap if not held_ or k_[0] == LI[ctx.dest_layer[n]]]
                    if bins:
                        groups[tuple(bins)] += wid[n]
                    elif min(pres[n] - Hn[n], end[n] - pres[n]) > STEP + C.beside.bar:
                        # (no place for it on any layer it may take there, and it is not just coming onto the ring or
                        # leaving it: a strip that holds no lane is over by every lane sent through. Left out, a strip
                        # narrower than one lane counted as room for all of them)
                        lost += wid[n]
                short = lost + sum(groups.values()) - _packed(groups, cap)
                worst = max(worst, -(-short // PM) if short > 0 else 0)
                if rows is not None:
                    if short > 0:
                        rows.append((-(-short // PM), fk, s_, sorted(pn_), None))
                    # (...and of the lanes that lie on one layer end to end, no via at either: more than that layer has room
                    # for go off it and come back)
                    for L_ in {flat_[n] for n in pn_ if n in flat_}:
                        ns_ = sorted(n for n in pn_ if flat_.get(n) == L_)
                        n_ = len(ns_) - sum(C.beside.fit(r_) for r_ in col[L_])
                        if n_ > 0:
                            rows.append((n_, fk, s_, ns_, LAYN[L_]))
            s_ += STEP
    return worst


def short_rings(ctx, F):
    """A CUT THE FRAME WAS TOLD -- by the ends, or carried from the plan its ends were moved to -- is taken as it is; and
    checked here by the count the frame chooses its own by (ring_over): '' where every ring holds its lanes, else what to
    say (of one it chose itself, where no cut had the room) -- where the lanes sent round one end of the part are more than fit on all layers together, or more of those that
    lie on one layer end to end than it holds (the ends count no via for those), and what stands there. Taken unasked, two
    lanes went round a connector by a strip at the board's edge that holds one, and the solve laid both through it"""
    if (getattr(F, 'cut_room', None) or (1,))[0] == 0 or not getattr(F, 'rings', None):
        return ''
    C, rows, said = ring_room(ctx, F), [], []
    ring_over(ctx, F, C, rows=rows)
    for k_, L_ in sorted({(r_[1], r_[4] or '') for r_ in rows}):
        n_, _k, s_, lanes, _L = max((r_ for r_ in rows if (r_[1], r_[4] or '') == (k_, L_)), key=lambda r_: r_[0])
        if L_ and any(r_[1] == k_ and not r_[4] and r_[0] >= n_ for r_ in rows):
            continue                                # (said already, of all the layers together)
        sp, q_ = F.rings[k_], F.rings[k_].xy(s_, 0.0)
        by = C.beside.names(q_, sp.nrm[sp.seg_of(s_)], -1.0, 1.0, C.beside.layers.index(L_) if L_ else 0)
        said.append(f'round its {k_} side, at ({q_[0]:.2f}, {q_[1]:.2f}) in the frame' + (f' between {" and ".join(by[:3])}' if by else '')
                    + f', {n_} more than fit' + (f' on {L_} of those that lie on it end to end' if L_ else ' on all layers together')
                    + f': {" ".join(lanes[:8])}')
    return '; '.join(said)


def _packed(groups, cap):
    """the most of the demands `groups` {(bins): its width} the bins' capacities `cap` {bin: room} hold, a demand
    split among its own bins as it may (a max flow, by augmenting paths)"""
    src, snk = ('s',), ('t',)
    res = collections.defaultdict(int)
    adj = collections.defaultdict(set)

    def arc(u, v, c):
        res[(u, v)] += c
        adj[u].add(v)
        adj[v].add(u)
    BIG = sum(groups.values()) + 1
    for k_, (bins, w_) in enumerate(groups.items()):
        arc(src, ('g', k_), w_)
        for b_ in bins:
            arc(('g', k_), ('b',) + b_, BIG)
    for b_, c_ in cap.items():
        arc(('b',) + b_, snk, c_)
    flow = 0
    while True:
        prev, q = {src: None}, collections.deque([src])
        while q and snk not in prev:
            u = q.popleft()
            for v in adj[u]:
                if v not in prev and res[(u, v)] > 0:
                    prev[v] = u
                    q.append(v)
        if snk not in prev:
            return flow
        path, v = [], snk
        while prev[v] is not None:
            path.append((prev[v], v))
            v = prev[v]
        f_ = min(res[e_] for e_ in path)
        for u, v in path:
            res[(u, v)] -= f_
            res[(v, u)] += f_
        flow += f_


def _rings_round(p_):
    """a pad the rings go round: on two routing layers any; on more, one standing on every routing layer (drilled,
    or copper on every one) -- a part's pads on one face the lanes on the other layers pass under"""
    import route_layers
    RL = route_layers.layers()
    if len(RL) == 2:
        return True
    return bool((p_.drill or 0) > 0 or '*.Cu' in p_.layers or set(RL) <= set(p_.layers))


def _past_part(F, pcb, ref, k, dpads, north, need):
    """the place along the trunk (its s) PAST part `ref` from which ring `k` can leave it, or None: the part's copper
    the rings go round ends, along the trunk, before the destination's copper on the ring's side of the trunk begins,
    and the corridor between the two is wide enough for the ring's lanes (`need` mm of them side by side) and their
    clearances. A destination of several parts has a ragged front: a header beside the part nearest the source,
    standing in front of a part 6 mm further on, was read on the handoff line alone, joined the hull, and a ring's
    eleven lanes went round its far end -- 63 mm of ring for berths 25 mm from the source"""
    sg = north if k == 'N' else -north
    side = [float(F.spine.project_pt(p_)[0]) for p_ in dpads if sg * float(F.spine.project_pt(p_)[1]) > 0]
    cs = [(p_.global_x + sx * (p_.size_x or 0.0) / 2, p_.global_y + sy * (p_.size_y or 0.0) / 2)
          for p_ in pcb.footprints[ref].pads if _rings_round(p_) for sx in (-1, 1) for sy in (-1, 1)]
    if not side or not cs:
        return None
    s_part = max(float(F.spine.project_pt(c_)[0]) for c_ in cs)
    reach = bd.TRACK / 2 + bd.CLEAR + bd.LPITCH
    if min(side) - s_part < need + 2 * reach or s_part <= F.H0 - 1e-9:
        return None
    return s_part + reach


def _stack_rings(F, ctx, pcb, src, dest, dpads, near, tails, north, width, cen, in_hull, packed, near_k=frozenset(),
                 rtails=None, ahead=None):
    """each ring's lanes stacked on the handoff line outside the hull (F.o_h) -- or, a ring in `packed`, from that
    edge, between the destination and a part on its stack; a ring in `near_k` from the hull's near corner (build: its
    spine folded back from the whole hull's) -- its start and spine (F.Hk, F.rings). Returns (hits,
    room): hits {ring: [(part, its copper's nearest offset toward the destination, along the ring's side)]} for the
    parts (none in the hull) whose copper lies on a ring's stack -- within a clearance of its outermost lane's copper,
    on the handoff line from the ring's start out; room {ring: (the destination's copper's farthest offset on that
    side, the facing face's lanes' edge, the ring's lanes' width)}. `tails` the hull's points both rings go round;
    `rtails` {ring: points} a part's that ring alone goes round, `in_hull` {ring: those parts}"""
    PM = F.PM
    rtails = rtails or {}
    own = lambda k: tails + rtails.get(k, [])          # noqa: E731  (ring k's hull points past the destination's)
    rpad = max((max(p.size_x or 0.0, p.size_y or 0.0) / 2 for r in F.dests for p in pcb.footprints[r].pads),
               default=0.0)
    # each ring lane's offset on the handoff line, from the ORDER (the berths', north to south), stacked innermost first
    # a lane apart OUTSIDE its ring's own edge: beyond the outermost near-face berth, and beyond the hull on that side
    # by the ring's margin -- so the ring starts outside the destination's corner and leaves the trunk along it, every
    # lane crossing the handoff line onto the ring where it stands (stacked from the near-face berths alone, K51's south
    # ring began inside the corner, ran down its west face, and its lanes met it up to 2 mm apart)
    edge = {}
    for k in ('N', 'S'):
        sg = north if k == 'N' else -north
        # (the outermost near-face lane's own room outside its centre: a pair's is half its pitch more)
        near_edge = max((sg * F.se[n][1] + (width(n) - bd.LANE_MIN) / 2 for n in near), default=-bd.LANE_MIN / 2)
        pts_ = [F.spine.project_pt(p_) for p_ in dpads + [F.bend[n] for n in PM] + own(k)]
        e_all = max(sg * o_ for _u, o_ in pts_) + 2 * bd.LPITCH - bd.LANE_MIN
        mem = [n for n in F.final if F.cls.get(n) == k]
        e_ = max(near_edge, e_all)
        if k in (ahead or {}):
            # (a ring leaving the trunk PAST a part, beside the destination's side and no longer before its corner:
            # its start a lane pitch inside its innermost lane must clear the hull there by two, as the start below
            # is tested -- a lane pitch further out than a ring that starts before the corner)
            e_ = max(e_, e_all + bd.LPITCH + bd.LANE_MIN / 5)
        if k in near_k and mem:
            # (a ring whose spine FOLDED BACK from the whole hull's edge: the hull WHERE ITS LANES CROSS the handoff
            # line -- its copper up to two lane pitches past the arrival, the destination's near corner on that side --
            # out only as far as the ring's start on the arrival line then clears the hull (a lane pitch inside its
            # innermost lane, two lane pitches off it: the start below). A trunk slanted to a wide destination stacked
            # its ring from the FAR corner's offset: a memory bus's south ring began 4.7 mm out where its near corner
            # stood 1.4 mm out, its spine ran back 1.9 mm along the trunk round the corner, and the clock pair's planned
            # path folded back on itself there and was not laid. Read off the near corner on every ring, the rings of
            # a bus whose destination's face leans out only a little lost the corner lanes to the trunk -- one met the
            # ring's next lane at pitch 0, and an escape bus's ends were chosen again, 4 nets open)
            loc_ = [sg * o_ for u_, o_ in pts_ if u_ <= F.H0 + 2 * bd.LPITCH] or [sg * o_ for _u, o_ in pts_]
            e_ = max(near_edge, max(loc_) + 2 * bd.LPITCH - bd.LANE_MIN)
            w_in = width(mem[-1] if k == 'N' else mem[0])
            hk_hull = dpads + [F.gland.get(n, F.bend[n]) for n in mem] + own(k)
            o_st = lambda e: sg * (e + w_in / 2 + bd.LANE_MIN / 2) - sg * bd.LPITCH
            while e_ < e_all and _inside(F.spine.xy(F.H0, o_st(e_)), hk_hull, 2 * bd.LPITCH):
                e_ = min(e_ + bd.LANE_MIN / 5, e_all)
        edge[k] = e_ if k not in packed else min(e_, packed[k])
        at = edge[k]
        sq_ = (getattr(F, 'ring_squeeze', None) or {}).get(k, 1.0) if k in packed else 1.0
        for n in (mem[::-1] if k == 'N' else mem):
            F.o_h[n] = sg * (at + sq_ * width(n) / 2 + bd.LANE_MIN / 2)
            at += sq_ * width(n)
    F.rings, F.Hk = {}, {}
    wound = not (F.group.far_cut(F.dcut) if F.group else far_cut(F.dcut))
    for k in sorted(set(F.cls.values())):
        mem = [n for n in F.M if F.cls.get(n) == k]
        sg = north if k == 'N' else -north
        stubs = [F.gland.get(n, F.bend[n]) for n in mem]
        # the ring's lead-in runs taut from its start to where it grazes the hull (corridor.build_wrap_spine), so the
        # start stands OUTSIDE the hull: a lane pitch inside the innermost ring lane on the arrival line, moved back
        # along the trunk until it clears the hull by two lane pitches
        o_start = F.o_h[min(mem, key=lambda n: sg * F.o_h[n])] - sg * bd.LPITCH
        s_start = max(F.H0, (ahead or {}).get(k, F.H0))      # (past a part with no room inside: _past_part)
        hull = dpads + stubs + own(k)
        while _inside(F.spine.xy(s_start, o_start), hull, 2 * bd.LPITCH) and s_start > 0:
            s_start -= bd.LANE_MIN / 5
        ccw = sum(bd.sweep_round(ctx.paths[n], cen) for n in mem) > 0
        if wound or F.group:
            # (a cut off the far face: a ring's lanes past the far face are WOUND round it, their taut paths the short
            # way round the other side -- the ring runs the way its class goes, from the facing face round its side.
            # So round a GROUP always: a taut path runs between and through its parts, its sweep round their centre
            # no side of anything -- the back row's lanes swept the north ring backwards, into a 9 mm hook)
            DB_ = F.DB
            wn = ((DB_[0], (DB_[1] + DB_[3]) / 2), ((DB_[0] + DB_[2]) / 2, DB_[1]), (DB_[2], (DB_[1] + DB_[3]) / 2))
            ccw = (bd.sweep_round(list(wn), cen) > 0) == (k == 'N')
        F.Hk[k] = float(s_start)                         # this ring's lanes leave the trunk here
        _core, F.rings[k] = bd.ring_spine(dpads, [F.spine.xy(s_start, F.o_h[n]) for n in mem], stubs,
                                          F.spine.xy(s_start, o_start), ccw, tuple(float(v) for v in F.spine.d[-1]),
                                          own(k), wrap_side=wound)
    hits, room = {}, {}
    d_u = [float(F.spine.project_pt(p_)[0]) for p_ in dpads]
    d_lo, d_hi = min(d_u), max(d_u)             # (the destination's extent along the trunk)
    for k in F.rings:
        mem = [n for n in F.M if F.cls.get(n) == k]
        sg = north if k == 'N' else -north
        o_of = lambda p_: sg * F.spine.project_pt(p_)[1]
        # the destination's copper's farthest offset on the ring's side: its pads (their reach) and the berths' ends
        e_ = max([o_of(p_) + rpad for p_ in dpads] + [o_of(F.bend[n]) + bd.TRACK / 2 for n in PM])
        near_e = max((sg * F.se[n][1] + (width(n) - bd.LANE_MIN) / 2 for n in near), default=-bd.LANE_MIN / 2)
        room[k] = (e_, near_e, sum(width(n) for n in mem))
        out_ = max(mem, key=lambda n: sg * F.o_h[n])
        a = F.spine.xy(F.Hk[k], sg * (min(sg * F.o_h[n] for n in mem) - bd.LPITCH))     # the ring's start
        b = F.spine.xy(F.Hk[k], F.o_h[out_])                                             # its outermost lane
        reach = (width(out_) - bd.LANE_MIN) / 2 + bd.TRACK / 2 + bd.CLEAR                 # its copper and a clearance
        for ref_, fp_ in pcb.footprints.items():
            if ref_ in (src, *F.dests) or ref_ in in_hull.get(k, ()):
                continue
            rects = [(p_.global_x - (p_.size_x or 0.0) / 2 - m_, p_.global_y - (p_.size_y or 0.0) / 2 - m_,
                      p_.global_x + (p_.size_x or 0.0) / 2 + m_, p_.global_y + (p_.size_y or 0.0) / 2 + m_) for p_, m_ in
                     [(q_, board_rules.pad_more(q_, bd.CLEAR)) for q_ in fp_.pads if _rings_round(q_)]]
            if any(_seg_rect(a, b, r_) < reach - 1e-9 for r_ in rects):
                # (its nearest copper where the ring runs: beside the destination, along the trunk -- a header the
                # length of the board, its far end over the source where the slanted trunk runs nearer, read 2.4 mm
                # nearer than it stands beside the memory, and the ring went round it on the board's edge)
                cs_ = [c_ for r_ in rects for c_ in ((r_[0], r_[1]), (r_[0], r_[3]), (r_[2], r_[1]), (r_[2], r_[3]))]
                loc_ = [c_ for c_ in cs_ if d_lo <= F.spine.project_pt(c_)[0] <= d_hi]
                inner = min(o_of(c_) for c_ in (loc_ or cs_))
                hits.setdefault(k, []).append((ref_, inner))
    return hits, room


def room_inside(e_, near_e, sum_w, inner, track, clear, lane_min, layers=1):
    """the stack's edge (the `edge` a ring's lanes are stacked from: a lane's pitch inside its first lane) that packs a
    ring's lanes between the destination's copper (its farthest offset on the ring's side, `e_`) and a part's nearest
    copper (`inner`), never inside the facing face's lanes (`near_e`); None when they do not fit. `sum_w`: the ring's
    lanes' widths (a lane's pitch each, a pair's more). Its first lane's copper a clearance off the destination's, its
    last's a clearance off the part's. `layers`: the layers the lanes stack across (build: a ring's signal layers on more
    routing layers than two), each holding its share of them"""
    edge = max(near_e, e_ + clear + track / 2 - lane_min)
    return edge if edge + sum_w / max(1, layers) + track / 2 + clear <= inner + 1e-9 else None


def _seg_rect(a, b, r):
    """the distance from segment a-b to the rectangle r (x0, y0, x1, y1): 0 where they meet"""
    x0, y0, x1, y1 = r
    inside = lambda p: x0 <= p[0] <= x1 and y0 <= p[1] <= y1

    def pt_seg(p, q0, q1):
        dx, dy = q1[0] - q0[0], q1[1] - q0[1]
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 < 1e-18 else max(0.0, min(1.0, ((p[0] - q0[0]) * dx + (p[1] - q0[1]) * dy) / L2))
        return math.hypot(p[0] - q0[0] - t * dx, p[1] - q0[1] - t * dy)

    def cross(p, q, u, v):
        d = lambda o, e, f: (e[0] - o[0]) * (f[1] - o[1]) - (e[1] - o[1]) * (f[0] - o[0])
        return d(p, q, u) * d(p, q, v) < 0 and d(u, v, p) * d(u, v, q) < 0
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    if inside(a) or inside(b) or any(cross(a, b, corners[i], corners[(i + 1) % 4]) for i in range(4)):
        return 0.0
    return min([pt_seg(c, a, b) for c in corners]
               + [pt_seg(p, corners[i], corners[(i + 1) % 4]) for p in (a, b) for i in range(4)])


def _inside(p, pts, margin):
    """p within the octilinear hull of pts pushed out by margin (corridor.octo_hull's eight support lines)"""
    for k in range(8):
        d = (math.cos(k * math.pi / 4), math.sin(k * math.pi / 4))
        if p[0] * d[0] + p[1] * d[1] > max(q[0] * d[0] + q[1] * d[1] for q in pts) + margin:
            return False
    return True


def ref(F, n, s):
    """lane n's reference offset at s along the trunk: its taut path's"""
    m = F.mid[n]
    return float(np.interp(s, [p[0] for p in m], [p[1] for p in m]))
