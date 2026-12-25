"""
Geometry of a QFN/QFP stub: where a pin's escape would end, and its way there.

EVERY PIECE RUNS AT A MULTIPLE OF 45 DEGREES, AND A ROW TURNS LIKE A BUNDLE. A
pin leaves its pad straight, to the CORNER just past the pad. The pins about the
middle of a row go straight on; the ones toward its ends turn 45 degrees
outward, the nearer the end the earlier, so that their diagonals run no closer
than the pins stand (`fan_aim`). A stub ends on the routing grid, and where
something stands in its way it is cut back on its own lane (`escape`), so that
what stops one pin leaves its neighbours alone.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

from eight_ways import corners, straight, ways
from qfn_fanout.types import QFNLayout, PadInfo

Point = Tuple[float, float]

EPS = 1e-6


@dataclass(frozen=True)
class PinFrame:
    """A pin's escape measured from `corner`, the end of the straight piece that
    takes it just past its pad: `out`, the one of the eight directions it leaves
    in, and `aside`, square to it, toward the end of its row the pin stands
    nearer. `pad_depth` is how far the corner is from the pad's middle.

    `turned`: the part stands at an angle that is no multiple of 45 degrees. The
    piece out of the pad runs along the pin, only as far as it takes to clear the
    pad; `out` is the direction of the eight nearest the pin's own, and everything
    past the corner runs in them."""
    pad_pos: Point
    corner: Point
    out: Point
    aside: Point
    pad_depth: float
    turned: bool

    def at(self, depth: float, aside: float) -> Point:
        """The point DEPTH out of the corner and ASIDE of it."""
        return (self.corner[0] + self.out[0] * depth + self.aside[0] * aside,
                self.corner[1] + self.out[1] * depth + self.aside[1] * aside)

    def of(self, q: Point) -> Tuple[float, float]:
        """(depth, aside) of point Q."""
        vx, vy = q[0] - self.corner[0], q[1] - self.corner[1]
        return (vx * self.out[0] + vy * self.out[1],
                vx * self.aside[0] + vy * self.aside[1])


def eighth(dx: float, dy: float) -> Point:
    """The unit vector of the one of the eight directions nearest (dx, dy)."""
    a = round(math.atan2(dy, dx) / (math.pi / 4)) * (math.pi / 4)
    return math.cos(a), math.sin(a)


def along_edge(pad_info: PadInfo, layout: QFNLayout) -> float:
    """How far along its row a pin stands from the package's middle, signed on
    the tangent (-y, x) of its escape direction."""
    ux, uy = pad_info.escape_direction
    return ((pad_info.pad.global_x - layout.center_global_x) * -uy
            + (pad_info.pad.global_y - layout.center_global_y) * ux)


def turn_step(pitch: float, stride: float) -> float:
    """How much further out a pin turns than the one a PITCH nearer the row's end:
    (sqrt(2) - 1) pitches, at which their diagonals run a pitch apart as the pins
    do, taken up to the grid (STRIDE: a grid step the way the pins go out) so that
    every two run alike."""
    return math.ceil((math.sqrt(2) - 1) * pitch / stride - EPS) * stride


def fan_aim(pad_info: PadInfo, layout: QFNLayout, straight_length: float,
            max_diagonal_length: float, row_end: float = 0.0, grid_step: float = 0.0,
            ) -> Tuple[PinFrame, float, float]:
    """A pin's frame, and the tip its row would have it end on: how far DEPTH out
    of its corner and how far ASIDE along the row.

    The straight piece is STRAIGHT_LENGTH long, along the pin. The tip's depth
    past it grows with the pin's distance from the middle of the row, to
    MAX_DIAGONAL_LENGTH / sqrt(2) at the package's corner. ROW_END is the offset
    of the side's outermost pin (0 = the package's half edge): that pin turns at
    its corner and runs its whole depth at 45 degrees, and each pin nearer the
    middle turns `turn_step` further out than the one before it. A pin whose tip
    lies nearer than its turn goes straight: the middle of the row.

    So two neighbours a pitch p apart run at least p apart on their diagonals as
    on their straight pieces, at any pitch, and there is as much room between a
    tip and the next stub (#200: a fan whose pins all turned at one depth ran
    p / sqrt(2) apart, too near for an escape via between two of them).

    Works in GLOBAL coordinates from the pad's escape vector (its outward long
    axis), so it holds for any turn of the part."""
    pad = pad_info.pad
    ux, uy = pad_info.escape_direction
    off = along_edge(pad_info, layout)
    side = 1.0 if off >= 0 else -1.0
    half_edge = (layout.width if pad_info.side in ('top', 'bottom') else layout.height) / 2
    edge_position = min(abs(off) / half_edge, 1.0) if half_edge > 0 else 0.0
    depth = edge_position * max_diagonal_length / math.sqrt(2)

    pad_pos = (pad.global_x, pad.global_y)
    corner = (pad_pos[0] + ux * straight_length, pad_pos[1] + uy * straight_length)
    turned = not straight(pad_pos, corner)
    ox, oy = eighth(ux, uy)
    step = turn_step(layout.pad_pitch, math.hypot(*grid_vector((ox, oy), grid_step or 1e-3)))
    aside = max(0.0, depth - step * ((row_end or half_edge) - abs(off)) / layout.pad_pitch)
    if turned:
        # the same tip, measured in the direction of the eight nearest the way to it
        vx, vy = ux * depth - uy * side * aside, uy * depth + ux * side * aside
        if math.hypot(vx, vy) > EPS:
            ox, oy = eighth(vx, vy)
            side = 1.0 if ox * vy - oy * vx >= 0 else -1.0
        depth, aside = vx * ox + vy * oy, (ox * vy - oy * vx) * side
    return PinFrame(pad_pos=pad_pos, corner=corner, out=(ox, oy),
                    aside=(-oy * side, ox * side), pad_depth=straight_length,
                    turned=turned), depth, aside


def escape_way(frame: PinFrame, tip: Point, bend: float) -> List[Point]:
    """The points of the way from the pad's middle to TIP that bends at depth
    BEND: straight out, diagonally as far aside as the tip stands, straight out."""
    depth, aside = frame.of(tip)
    rest = depth - bend - abs(aside)
    b = frame.at(bend, 0.0)
    # (measured back from the tip, so that the last piece runs straight to it)
    e = (tip[0] - frame.out[0] * rest, tip[1] - frame.out[1] * rest)
    return run_through([frame.pad_pos] + ([frame.corner] if bend >= -EPS or frame.turned else [])
                       + [b, e, tip])


def drop_ways(pad_pos: Point, axis: Point, q: Point, clear: float) -> List[List[Point]]:
    """The ways of a track from a pad's middle to Q, a via on the grid beside the
    pin's AXIS (its escape direction, or against it), each as its points: along the
    axis, then the hair between the two in one diagonal at the via. A part turned by
    an angle between the eight runs along the pin only as far as it takes to clear
    the pad, CLEAR from its middle, and on in the eight, by either of the two ways
    there are."""
    vx, vy = q[0] - pad_pos[0], q[1] - pad_pos[1]
    along = vx * axis[0] + vy * axis[1]
    if along < 0:
        axis, along = (-axis[0], -axis[1]), -along
    turned = not straight((0.0, 0.0), axis)
    run = min(along, clear) if turned else along - abs(axis[0] * vy - axis[1] * vx)
    if run < EPS:
        return ways(pad_pos, q)
    c = (pad_pos[0] + axis[0] * run, pad_pos[1] + axis[1] * run)
    return [run_through([pad_pos] + w) for w in ways(c, q)]


def run_through(pts: List[Point]) -> List[Point]:
    """The corners of the way through PTS, its two ends exactly as given."""
    return corners(pts)[:-1] + [pts[-1]]


class Reach:
    """How far a track runs clear from START in the direction WAY, asked of
    `clears(a, b)` for as few pieces as it takes: a piece clear is clear any
    shorter, one that is not is not any longer."""

    def __init__(self, start: Point, way: Point, clears):
        self.start, self.way, self.clears = start, way, clears
        self.clear, self.shut = 0.0, float('inf')

    def _try(self, length: float) -> bool:
        return self.clears(self.start, (self.start[0] + self.way[0] * length,
                                        self.start[1] + self.way[1] * length))

    def ok(self, length: float) -> bool:
        if length <= self.clear + 1e-9:
            return True
        if length >= self.shut - 1e-9:
            return False
        if self._try(length):
            self.clear = length
            return True
        self.shut = length
        for _ in range(6):
            mid = (self.clear + self.shut) / 2
            if self._try(mid):
                self.clear = mid
            else:
                self.shut = mid
        return False


def grid_vector(way: Point, step: float) -> Point:
    """The shortest step from one grid point to another in WAY, one of the eight
    directions."""
    return tuple(math.copysign(step, v) if abs(v) > 0.5 else 0.0 for v in way)


def grid_points(q: Point, step: float, reach: int = 2) -> List[Point]:
    """The grid points round Q, REACH steps either way."""
    gx0, gy0 = round(q[0] / step), round(q[1] / step)
    return [(round(gx * step, 9), round(gy * step, 9))
            for gx in range(gx0 - reach, gx0 + reach + 1)
            for gy in range(gy0 - reach, gy0 + reach + 1)]


def lane_tip(frame: PinFrame, depth: float, aside: float, grid_step: float) -> Point:
    """The grid point a turning pin ends on, DEPTH out and ASIDE by its row: one
    whose diagonal leaves the pin's line where the row has it turn or as little
    further out as the grid lets it -- the same for every pin of the row, so the
    lanes keep their spacing --, and of those the one nearest as far aside."""
    q = frame.at(depth, aside)
    if not grid_step or grid_step <= 0:
        return q
    best = None
    for p in grid_points(q, grid_step):
        d, a = frame.of(p)
        late = (d - a) - (depth - aside)
        if a < EPS or late < -EPS:
            continue
        key = (round(late, 6), round(abs(a - aside), 6), -round(d, 6), p)
        if best is None or key < best:
            best = key
    return best[-1] if best else q


def escape(frame: PinFrame, depth: float, aside: float, grid_step: float,
           width: float, past_pad: float, clears, tip_ok
           ) -> Tuple[Optional[List[Point]], bool]:
    """The way of a pin whose row would have it end DEPTH out and ASIDE
    (`fan_aim`), as its points from the pad's middle, and whether it gets there;
    None where nothing but the straight escape to the corner clears.
    `clears(a, b)` says whether a piece past the corner does, `tip_ok(q)` whether
    the escape may end at Q; WIDTH is the track's, PAST_PAD how far the corner
    stands past the pad.

    The pin keeps to its lane: its diagonal is cut back, grid point by grid point,
    to the last it clears to. Where the straight piece is shut before the turn it
    turns earlier, if that takes it past what stands there -- of the turns the
    stubs beside it leave, the one that gets furthest -- and else it ends straight,
    before it. A diagonal shorter than the track is wide is none.

    A straight stub ends on the grid line beside the pin's own: the hair between
    the two is one diagonal inside the pad, so that the track leaves the pad
    straight, on the grid."""
    step = grid_step if grid_step and grid_step > 0 else 0.1
    ov, dv = grid_vector(frame.out, step), None
    ahead = Reach(frame.corner, frame.out, clears)
    turn, best = depth, None

    def cut_back(tip):
        """(aside, tip) of the last point on TIP's diagonal the diagonal clears to."""
        d, a = frame.of(tip)
        run = Reach(frame.at(d - a, 0.0), diagonal, clears)
        while a >= width - EPS:
            if run.ok(a * math.sqrt(2)) and tip_ok(tip):
                return a, tip
            tip = (round(tip[0] - dv[0], 9), round(tip[1] - dv[1], 9))
            a = frame.of(tip)[1]
        return None
    if aside >= width - EPS:
        diagonal = ((frame.out[0] + frame.aside[0]) / math.sqrt(2),
                    (frame.out[1] + frame.aside[1]) / math.sqrt(2))
        dv = grid_vector(eighth(*diagonal), step)
        tip = lane_tip(frame, depth, aside, grid_step)
        d, a = frame.of(tip)
        turn, by = max(d - a, 0.0), math.hypot(*ov)
        k = 0
        while turn - k * by >= -EPS:
            bend = max(turn - k * by, 0.0)
            got = cut_back((round(tip[0] - k * ov[0], 9), round(tip[1] - k * ov[1], 9))) \
                if ahead.ok(bend) else None
            if got is not None and k == 0:
                return escape_way(frame, got[1], bend), got[0] >= a - EPS
            if got is not None and (best is None or got[0] > best[0] + EPS):
                best = (*got, bend)
            k += 1

    cut = _straight_end(frame, turn, step if grid_step else 0.0, width, past_pad,
                        ahead, clears, tip_ok)
    if best is not None and (cut is None or frame.of(best[1])[0] > frame.of(cut[0])[0] + EPS):
        return escape_way(frame, best[1], best[2]), False
    if cut is None:
        return None, False
    return escape_way(frame, *cut), aside < width - EPS and frame.of(cut[0])[0] >= depth - step


def _straight_end(frame: PinFrame, depth: float, grid_step: float, width: float,
                  past_pad: float, ahead: Reach, clears, tip_ok
                  ) -> Optional[Tuple[Point, float]]:
    """The furthest end of a straight stub, up to DEPTH out, that clears, with the
    depth its way bends at: on the grid line nearest the pin's own, else on the
    one on its other side. None where neither has one past the pad."""
    if not grid_step:
        n = int(math.ceil(depth / 0.1 - EPS))
        for k in range(n):
            d = depth * (1.0 - k / n)
            if ahead.ok(d) and tip_ok(frame.at(d, 0.0)):
                return frame.at(d, 0.0), d
        return None
    ov = grid_vector(frame.out, grid_step)
    lines = {}
    for p in grid_points(frame.at(depth, 0.0), grid_step):
        d, a = frame.of(p)
        if abs(a) < grid_step - EPS and d <= depth + grid_step / 2 + EPS:
            key = (round(abs(a), 6), a < -EPS)
            if key not in lines or d > lines[key][0]:
                lines[key] = (d, p)
    for key in sorted(lines)[:2]:
        tip = lines[key][1]
        hair = key[0]
        # (a track's half width inside the pad's end; a part turned by an angle
        # between the eight takes its hair past the corner, at the tip)
        bend = max(-(past_pad + width / 2 + hair), -frame.pad_depth)
        first = escape_way(frame, frame.at(bend + hair, -hair if key[1] else hair), bend)
        inside = hair >= EPS and not frame.turned
        if inside and not all(clears(p, q) for p, q in zip(first, first[1:])):
            continue
        run = Reach(first[-1], frame.out, clears) if inside else ahead
        while True:
            d, a = frame.of(tip)
            if d <= -past_pad + EPS:
                break
            if inside:
                ok = run.ok(d - (bend + hair))
            elif hair < EPS:
                ok = d <= 0 or run.ok(d)
            else:
                ok = d >= hair and run.ok(d - hair) and clears(frame.at(d - hair, 0.0), tip)
            if ok and tip_ok(tip):
                return tip, (bend if inside else d if hair < EPS else d - hair)
            tip = (round(tip[0] - ov[0], 9), round(tip[1] - ov[1], 9))
    return None
