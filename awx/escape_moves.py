"""The menu of realistic escape moves for a berth pad.

The braid's entry assignment hard-codes four ways into the destination
field -- a row-street run west, a dogbone in one of the two vertical
diagonal cells, a via-in-pad, and (only when the caller names it by
hand) a run around the north or south flank. Those are not the moves a
board offers; they are the moves this board needed. Everything they
share is that they go WEST, toward the corridor.

This module enumerates the moves a pad in a grid array actually has, so
the homotopy solver can CHOOSE rather than be handed one:

  surface     leave on the pad's own layer through the row gap (left /
              right) or the column gap (up / down). 0 vias.
  dogbone     45-degree stub into one of the FOUR diagonal inter-ball
              cells, via there, travel on another layer. 1 via.
  via_in_pad  via in the ball itself, travel on another layer. 1 via.

Each move reports the point where it leaves the array -- `exit_pt`, on
the array's bounding box -- and the layer it is travelling on when it
gets there. That pair is the whole interface to the corridor: the
corridor's job is to deliver the net to `exit_pt` on `layer`, and it
does not care how the pad got there.

Moves that go AWAY from the corridor are included deliberately: a deep
ball escaping to the far side and being met there is how the human's
reference routes its deep nets, and it is just another direction here.

The array's pitch and extent are measured from the footprint, never
passed in.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence, Tuple

Pt = Tuple[float, float]

# a ball ON a line of its array -- its box's edge, a lattice line, its middle -- is so within this (mm): the relayer's
# TOL, one point. Those lines are other balls' coordinates, and a ball stands a few nanometres off its grid
ON_LINE = 1e-3


@dataclass
class Grid:
    """The destination array's own geometry, measured not assumed."""
    xs: List[float]                 # sorted distinct pad columns
    ys: List[float]                 # sorted distinct pad rows
    pitch_x: float
    pitch_y: float
    bbox: Tuple[float, float, float, float]
    row: bool = False               # a ROW PART (row_part): its pads in rows round its edge
    out: Optional[str] = None       # a ONE-ROW part's face: away from its body (grid_of)
    outs: Optional[dict] = None     # a SERIES PART's way out, per pad number: away from its other pad (grid_of)
    pins: Optional[dict] = None     # a ROW PART's pins by the face their row stands on (row_face): {face: their places
                                    # along it, sorted} -- the lines a run on another layer passes that row on


@dataclass
class Move:
    """One way a pad can leave the array."""
    net: str
    kind: str                       # surface | dogbone | via_in_pad
    direction: str                  # left | right | up | down
    layer: str                      # layer travelled on at exit_pt
    exit_pt: Pt
    vias: int
    legs: List[Tuple[Pt, Pt, str]] = field(default_factory=list)
    site: Optional[Pt] = None       # via location, if any
    climb: int = 0                  # rows/columns the run travels ALONG the
                                    # array before leaving (enumerate_moves climb=)
    street: int = 0                 # 1: a via in an empty band of the array
                                    # (enumerate_moves street=)
    inner: int = 0                  # 1: a ROW PART's via inside it, between
                                    # its rows (enumerate_moves row_inward=)

    def __repr__(self) -> str:
        s = (f'{self.kind}/{self.direction}/{self.layer[0]} '
             f'exit=({self.exit_pt[0]:.2f},{self.exit_pt[1]:.2f}) '
             f'vias={self.vias}')
        if self.site:
            s += f' site=({self.site[0]:.2f},{self.site[1]:.2f})'
        return s


_ROW_PADS = {}           # (the answers of _row_pads by what they are read off: _row_pads' memo)
_ROW_PADS_MAX = 512


def _row_pads(footprint):
    """(the pads of its rows, its pitch along them) for a ROW PART, else None: a part whose pads stand in rows round
    the edge of its box -- a QFN, a QFP, an SO -- each longer than it is wide, and no pad inside the rows but one (an
    exposed pad). A ball array's balls are round, and its box is full of them. A pad with no copper (a paste
    aperture) is none of its pads, and neither is a MOUNTING TAB: a pad of TAB_AREA times the median pad's area or
    more, outside the box of the smaller pads (an edge connector's).
    ASKED AGAIN, ANSWERED ONCE: the answer is the footprint's pads' alone -- each pad's kind, layers, size and place --
    and is kept by exactly those (and which pads they are), so a part moved or a pad changed is read again. A bus's
    capture asked one connector's 200 pads 460 times, its pitch over every pair of its rows each time: a third of the
    capture"""
    key = (id(footprint), tuple((id(p), getattr(p, 'pad_type', ''), tuple(getattr(p, 'layers', None) or ()),
                                 p.size_x, p.size_y, p.global_x, p.global_y) for p in footprint.pads))
    if key in _ROW_PADS:
        got = _ROW_PADS[key]
    else:
        if len(_ROW_PADS) >= _ROW_PADS_MAX:
            _ROW_PADS.clear()
        got = _ROW_PADS[key] = _row_pads_of(footprint)
    return None if got is None else (list(got[0]), got[1])


def _row_pads_of(footprint):
    """_row_pads' answer, read off the footprint"""
    pads = [p for p in footprint.pads if getattr(p, 'pad_type', '') != 'np_thru_hole'
            and any(L.endswith('.Cu') for L in (getattr(p, 'layers', None) or ['.Cu']))]
    if len(pads) < 4:
        return None
    area = sorted(p.size_x * p.size_y for p in pads)[len(pads) // 2]
    small = [p for p in pads if p.size_x * p.size_y < TAB_AREA * area]
    sx0, sx1 = min(p.global_x for p in small), max(p.global_x for p in small)
    sy0, sy1 = min(p.global_y for p in small), max(p.global_y for p in small)
    pads = [p for p in pads if p in small or sx0 <= p.global_x <= sx1 and sy0 <= p.global_y <= sy1]
    if len(pads) < 4:
        return None
    x0, x1 = min(p.global_x for p in pads), max(p.global_x for p in pads)
    y0, y1 = min(p.global_y for p in pads), max(p.global_y for p in pads)
    reach = sorted(max(p.size_x, p.size_y) for p in pads)[len(pads) // 2]     # (a row pad's length: the median's)

    def depth(p):
        return min(p.global_x - x0, x1 - p.global_x, p.global_y - y0, y1 - p.global_y) - reach
    inner = [p for p in pads if depth(p) > 0]
    rows = [p for p in pads if depth(p) <= 0]
    if len(inner) > 1 or len(rows) < 4:
        return _one_row(pads)
    if any(max(p.size_x, p.size_y) < 1.5 * min(p.size_x, p.size_y) for p in rows):
        return _two_rows(pads) or _one_row(pads)
    # (the nearest pad on a copper layer of its own: a TWO-SIDED row -- an edge connector's fingers, one on each face
    # -- read its pitch as the step between its two faces' fingers, 0 where they stand on each other)
    def cu(p):
        got = {L for L in (getattr(p, 'layers', None) or ['*.Cu']) if L.endswith('.Cu')}
        return None if '*.Cu' in got else got

    cus = [cu(p) for p in rows]

    def share(i, j):
        a, b = cus[i], cus[j]
        return a is None or b is None or bool(a & b)
    pitch = min(min((((p.global_x - q.global_x) ** 2 + (p.global_y - q.global_y) ** 2) ** 0.5
                     for j, q in enumerate(rows) if q is not p and share(i, j)), default=float('inf'))
                for i, p in enumerate(rows))
    return rows, pitch


TAB_AREA = 4.0


def _series_pads(footprint):
    """(its two pads) for a SERIES PART -- exactly two surface copper pads, on one outer layer, on two nets: a coupling
    capacitor, a series resistor -- else None"""
    pads = [p for p in footprint.pads if getattr(p, 'pad_type', '') != 'np_thru_hole'
            and not (getattr(p, 'drill', 0) or 0)
            and any(L.endswith('.Cu') for L in (getattr(p, 'layers', None) or ()))]
    if len(pads) != 2 or getattr(pads[0], 'net_id', None) == getattr(pads[1], 'net_id', None):
        return None
    on = [{L for L in (getattr(p, 'layers', None) or ()) if L in ('F.Cu', 'B.Cu')} for p in pads]
    if len(on[0]) != 1 or on[0] != on[1]:
        return None
    return pads


def _two_rows(pads):
    """(its pads, its pitch along a row) for a TWO-ROW part of SHORT pads -- a resistor network's two lines of four --
    else None: every pad on one of two lines, as many on each (two or more), at one pitch along them, each pad longer
    ACROSS its line than along it (so its way out is the row part's: straight out of its row, away from the other,
    enumerate_moves) and the lines a pad's length or more apart. No pad stands inside such a part, as none stands
    inside a QFN's rows -- its pads are no ball field's, whose escapes run a pitch past its outer ring (escape_plan):
    planned so a millimetre off its source, a network's berths ran out at the source's own exit line, the lanes
    between them a tenth of a millimetre long and up to two millimetres aside, one of four left open; a human's
    are a via straight out of each pad"""
    for ax in (0, 1):                                   # 0: two lines of one x each, 1: of one y each
        lines = {}
        for p in pads:
            lines.setdefault(round((p.global_x, p.global_y)[ax], 3), []).append(p)
        if len(lines) != 2:
            continue
        a, b = (sorted(v, key=lambda p: (p.global_y, p.global_x)[ax]) for v in lines.values())
        if len(a) != len(b) or len(a) < 2:
            continue
        if any((p.size_x, p.size_y)[ax] <= (p.size_y, p.size_x)[ax] for p in pads):
            continue
        k0, k1 = sorted(lines)
        if k1 - k0 < max((p.size_x, p.size_y)[ax] for p in pads):
            continue
        gaps = [(q.global_y, q.global_x)[ax] - (p.global_y, p.global_x)[ax] for row in (a, b)
                for p, q in zip(row, row[1:])]
        if min(gaps) <= 0 or max(gaps) - min(gaps) > max(0.01, 0.02 * min(gaps)):
            continue
        return list(pads), min(gaps)
    return None


def _one_row(pads):
    """(the pads of its row, its pitch) for a ONE-ROW part whose other copper is not all mounting tabs (TAB_AREA) --
    a card socket's pins in one line, its card-detect pin and small tabs about its body -- else None: the most pads
    of the part on one line, four or more and more than half its pads (a two-row part's rows are half each), at one pitch, each longer across the line than
    along it (1.25 times: a socket's 1.1 x 0.75 mm pins), every other pad's copper clear of the row's box. Those
    others are the body's"""
    best = None
    for ax in (0, 1):                                   # 0: a line of one x (a column), 1: of one y
        lines = {}
        for p in pads:
            lines.setdefault(round((p.global_x, p.global_y)[ax], 3), []).append(p)
        for line in lines.values():
            if len(line) < 4 or 2 * len(line) <= len(pads) or (best and len(line) <= len(best[0])):
                continue
            line.sort(key=lambda p: (p.global_y, p.global_x)[ax])
            along = [(p.global_y, p.global_x)[ax] for p in line]
            gaps = [b - a for a, b in zip(along, along[1:])]
            if min(gaps) <= 0 or max(gaps) - min(gaps) > max(0.01, 0.02 * min(gaps)):
                continue
            if any((p.size_x, p.size_y)[ax] < 1.25 * (p.size_y, p.size_x)[ax] for p in line):
                continue
            box = (min(p.global_x - p.size_x / 2 for p in line), min(p.global_y - p.size_y / 2 for p in line),
                   max(p.global_x + p.size_x / 2 for p in line), max(p.global_y + p.size_y / 2 for p in line))
            ids = {id(p) for p in line}
            if any(p.global_x - p.size_x / 2 < box[2] and p.global_x + p.size_x / 2 > box[0]
                   and p.global_y - p.size_y / 2 < box[3] and p.global_y + p.size_y / 2 > box[1]
                   for p in pads if id(p) not in ids):
                continue
            best = (line, min(gaps))
    return best


@dataclass
class Inward:
    """A ROW PART's berths INSIDE it (enumerate_moves `row_inward`): a via in
    the strip behind its pad's row -- between the two rows of a two-row
    connector, under an SO's body -- and the lane out of it on another layer,
    under the row, by the face toward the source. A human's lanes to a
    two-row connector take such vias, staggered, and come in under the rows;
    vias at the stubs' outer ends, a pin pitch apart, wall off every layer in
    front of the row. Copper the strip holds (a QFN's exposed pad) refuses
    them by the menu's own clearance tests."""
    face: str                       # the face the lane leaves the part by
    via_size: float
    clearance: float
    track: float
    run_layers: Sequence[str] = ()  # further layers the run may lie on
    spread: int = 2                 # pin pitches a via stands off its pad's line
    columns: int = 2                # via columns behind the row
    along: int = 0                  # lanes ALONG the strip, on the pad's layer, out of either end of the part
                                    # (0: none): a human's lanes to a two-row connector also enter between its rows
                                    # from its end and meet the pads' inner ends
    along_pitch: float = 0.0        # ...their pitch: the exits' (the route plans lanes no closer at their ends)
    turned: bool = False            # a ONE-ROW part turned from the source (turned_from): its strip runs into its body,
                                    # and a pad a via fits in takes one
    pair_lines: Sequence[float] = ()  # further lines ALONG the strip, each a coordinate across the rows, placed from the
                                    # board's rules where a lane of one kind passes the other row's stubs of another
                                    # (fanout_from_plan.row_pair_lines): offered beside the lanes `along` lays


TURNED_COS = -0.3              # a one-row part is TURNED FROM a point past this cosine (the point clearly behind it)


def turned_from(footprint, pt, pcb=None) -> bool:
    """a ONE-ROW part (grid_of's `out`, its pads' way away from its body) whose row faces AWAY from the point `pt` --
    the source behind it, on its body's side, the row's face the far one from it: more than TURNED_COS off its way out,
    so a source standing beside the row's line reads as no such part (as before). The one test the menu's ways inside
    the part (Inward.turned) and the frame's group of one (whole_frame.group_of_one) both read. `pcb`: grid_of's"""
    g = grid_of(footprint, pcb)
    rp = _row_pads(footprint)
    if not g.out or rp is None:
        return False
    rows = rp[0]
    rx = sum(p.global_x for p in rows) / len(rows)
    ry = sum(p.global_y for p in rows) / len(rows)
    vx, vy = pt[0] - rx, pt[1] - ry
    L = math.hypot(vx, vy)
    return L > 1e-9 and (vx * DIRS[g.out][0] + vy * DIRS[g.out][1]) < TURNED_COS * L


EXIT_MARGIN = 0.5              # a source array's escapes end this far past its boundary, half a pitch out of its pads (mm)
CHANNEL = 0.3                  # between a bus's two exit lines, at least this much (mm): where its lanes run across
MIN_OUT = 0.1                  # no exit nearer its part than this (mm)
REACH_TOL = 0.05               # ...and a channel short of CHANNEL by less than this is left as it is (mm)


def reaches(src_fp, dst_fps, src_margin: float = EXIT_MARGIN):
    """THE EXITS OF A BUS WHOSE DESTINATION STANDS CLOSE IN FRONT OF ITS SOURCE: (the source's exit margin, {a
    destination's reference: the margin its escapes take, enumerate_moves' `margin`, <= 0}). A source's escapes end
    `src_margin` past its boundary and a destination's half a pitch out of its box, each whatever stands in front: two
    parts nearer than those two reaches had their exit lines PAST each other -- a flash a millimetre under a ball
    array's face: every lane's end before its start, no lane the route could plan -- and nearer than that and CHANNEL
    their lanes had no room to run across the flow between the lines. There, each end gives up of its reach in
    proportion to what it can give (a source down to MIN_OUT past its boundary; a ROW PART, whose box is its rows'
    copper, down to MIN_OUT off it; an array or a pin header nothing -- its exit is half a pitch off its pads' centres,
    beside their copper) until CHANNEL is left, or neither has more to give. Parts not across a face from each other
    (one over the other) keep their reaches"""
    sg = grid_of(src_fp)
    hs = (sg.pitch_x / 2.0, sg.pitch_y / 2.0)
    out_s, out_d = src_margin, {}
    for fp in dst_fps:
        dg = grid_of(fp)
        out_d[fp.reference] = 0.0
        gap = (max(dg.bbox[0] - sg.bbox[2], sg.bbox[0] - dg.bbox[2]),
               max(dg.bbox[1] - sg.bbox[3], sg.bbox[1] - dg.bbox[3]))
        ax = 0 if gap[0] >= gap[1] else 1
        if gap[ax] <= 0:
            continue
        rs = hs[ax] + src_margin
        rd = (dg.pitch_x, dg.pitch_y)[ax] / 2.0
        short = rs + rd + CHANNEL - gap[ax]
        cap_s, cap_d = max(0.0, src_margin - MIN_OUT), (max(0.0, rd - MIN_OUT) if dg.row else 0.0)
        if short <= REACH_TOL or cap_s + cap_d <= 0:
            continue
        k = min(1.0, short / (cap_s + cap_d))
        out_s = min(out_s, src_margin - k * cap_s)
        out_d[fp.reference] = -k * cap_d
    return out_s, out_d


def through_pin(pad) -> bool:
    """a plated through-hole pin: its barrel ties every copper layer (kicad_parser.pad_is_plated_through)"""
    from kicad_parser import pad_is_plated_through
    return pad_is_plated_through(pad)


def row_part(footprint) -> bool:
    """A part whose pads stand in rows round its edge (_row_pads): a QFN, a QFP, an SO -- not a ball array"""
    return _row_pads(footprint) is not None


def _one_line(rows):
    """(the axis ACROSS a one-row part's row -- 0: its pads leave along x, 1: along y -- and the row's line on it), else
    None: its pads' centres on one line, or every pad long the same way and their lengths SHARING a line -- the row of
    a mating edge whose presence-detect finger is shorter, its centre off the others'"""
    xs = {round(p.global_x, 3) for p in rows}
    ys = {round(p.global_y, 3) for p in rows}
    if len(ys) == 1:
        return 1, next(iter(ys))
    if len(xs) == 1:
        return 0, next(iter(xs))
    for ax in (0, 1):
        if all((p.size_x, p.size_y)[ax] > (p.size_y, p.size_x)[ax] for p in rows):
            ends = [((p.global_x, p.global_y)[ax] - (p.size_x, p.size_y)[ax] / 2,
                     (p.global_x, p.global_y)[ax] + (p.size_x, p.size_y)[ax] / 2) for p in rows]
            if max(a for a, _b in ends) < min(b for _a, b in ends):
                return ax, sorted((p.global_x, p.global_y)[ax] for p in rows)[len(rows) // 2]
    return None


def _edge_out(footprint, pcb, ax):
    """the way OUT of a one-row part with no body to tell it by, where it is a MATING EDGE's fingers: AWAY from the
    board's edge they stand at, as the router reads it (net_keepouts.derive_finger_bands: each finger's column, from
    its inner end to past the edge -- the strip its grade keeps other copper out of) -- else None. `ax`: _one_line's"""
    if pcb is None:
        return None
    memo = getattr(pcb, '_finger_columns', None)
    if memo is None:
        memo = {}
        try:
            from net_keepouts import derive_finger_bands
            for ko in derive_finger_bands(pcb):
                if ko.get('finger_band') == 'column':
                    memo.setdefault(ko['ref'], []).append((str(ko['pad']), ko['polygon']))
        except Exception:            # noqa: BLE001 -- (a board the reader cannot take: no mating edge read, as before)
            memo = {}
        pcb._finger_columns = memo
    by = {}
    for p in footprint.pads:
        by.setdefault(str(p.pad_number), p)
    off = 0.0
    for num, poly in memo.get(getattr(footprint, 'reference', None), ()):
        p = by.get(num)
        if p is not None:
            v = [q[ax] for q in poly]
            off += (min(v) + max(v)) / 2 - (p.global_x, p.global_y)[ax]
    if abs(off) < 1e-6:
        return None
    return (('left', 'right'), ('up', 'down'))[ax][0 if off > 0 else 1]


def grid_of(footprint, pcb=None) -> Grid:
    """Measure the array from its pads. A single row or column is fine;
    a non-grid part gives a degenerate Grid the caller can reject.

    A ROW PART (row_part: a QFN, whose long pads stand in rows round its
    edge) is measured from its rows alone, the exposed pad left out: its
    pitch the pads' own along a row, its box the rows' COPPER, so its faces
    -- half a pitch beyond the box, as an array's -- lie half a pitch past
    the pads' outer ends. Measured from the pads' centres, zynq U4's
    (0.9 mm pads at 0.5 mm) lay inside the pads, and its exposed pad's
    offset read as a 0.25 mm pitch.

    A ONE-ROW part (an edge connector's single row, _one_line) has two faces
    along its pads, and its pads leave by the one away from its BODY: the
    side its other copper (its mounting tabs) stands on, else its origin --
    and where neither tells (a card's own edge fingers: no other copper, the
    origin on their line), with the board `pcb` given, away from the BOARD'S
    EDGE they stand at (_edge_out)."""
    rp = _row_pads(footprint)
    if rp is not None:
        rows, pitch = rp
        xs = sorted({round(p.global_x, 3) for p in rows})
        ys = sorted({round(p.global_y, 3) for p in rows})
        out = None
        one = _one_line(rows)
        if one is not None:
            ax, line = one
            ids = {id(p) for p in rows}
            rest = [p for p in footprint.pads if id(p) not in ids]
            body = ((sum(p.global_x for p in rest) / len(rest), sum(p.global_y for p in rest) / len(rest)) if rest
                    else (getattr(footprint, 'x', xs[0]), getattr(footprint, 'y', ys[0])))[ax]
            if abs(body - line) > 1e-3:
                out = (('left', 'right'), ('up', 'down'))[ax][0 if body > line else 1]
            else:
                out = _edge_out(footprint, pcb, ax)
        g = Grid(xs, ys, pitch, pitch, (min(p.global_x - p.size_x / 2 for p in rows),
                                        min(p.global_y - p.size_y / 2 for p in rows),
                                        max(p.global_x + p.size_x / 2 for p in rows),
                                        max(p.global_y + p.size_y / 2 for p in rows)), row=True, out=out)
        pins = {}
        for p in rows:
            f = row_face(p, g)
            pins.setdefault(f, []).append(p.global_y if DIRS[f][0] else p.global_x)
        g.pins = {f: sorted(v) for f, v in pins.items()}
        return g
    two = _series_pads(footprint)
    if two is not None:
        # a SERIES PART (a coupling capacitor of a row of them, route_bus.small_rows): each pad a one-pad row whose
        # way out is straight away from the other pad -- its box the two pads' copper, its pitch their spacing
        a, b = two
        sp = math.hypot(a.global_x - b.global_x, a.global_y - b.global_y)

        def away(p, q):
            dx, dy = p.global_x - q.global_x, p.global_y - q.global_y
            return ('right' if dx > 0 else 'left') if abs(dx) >= abs(dy) else ('down' if dy > 0 else 'up')
        return Grid(sorted({round(p.global_x, 3) for p in two}), sorted({round(p.global_y, 3) for p in two}), sp, sp,
                    (min(p.global_x - p.size_x / 2 for p in two), min(p.global_y - p.size_y / 2 for p in two),
                     max(p.global_x + p.size_x / 2 for p in two), max(p.global_y + p.size_y / 2 for p in two)),
                    row=True, outs={a.pad_number: away(a, b), b.pad_number: away(b, a)})
    xs = sorted({round(p.global_x, 3) for p in footprint.pads})
    ys = sorted({round(p.global_y, 3) for p in footprint.pads})

    def _pitch(v):
        d = [b - a for a, b in zip(v, v[1:])]
        return min(d) if d else 0.0

    px, py = _pitch(xs), _pitch(ys)
    # (a single row or column -- a pin header -- has no pitch across it: its cells square, the pitch along it)
    px, py = px or py, py or px
    allx = [p.global_x for p in footprint.pads]
    ally = [p.global_y for p in footprint.pads]
    return Grid(xs, ys, px, py,
                (min(allx), min(ally), max(allx), max(ally)))


DIRS = {'left': (-1, 0), 'right': (1, 0), 'up': (0, -1), 'down': (0, 1)}


LAYERS = ('F.Cu', 'B.Cu')
# escape_moves owns both: it imports nothing of ours, so every module
# can take them from here instead of keeping its own copy


def row_face(pad, grid: Grid) -> str:
    """the face a ROW PART's pad leaves by: straight along its own length, out of the face its row stands on -- a
    series part's pad away from its other pad (grid.outs), a one-row part's away from its body (grid.out)"""
    if grid.outs and pad.pad_number in grid.outs:
        return grid.outs[pad.pad_number]
    if grid.out:
        return grid.out
    x0, y0, x1, y1 = grid.bbox
    if pad.size_x >= pad.size_y:
        return 'left' if pad.global_x - x0 <= x1 - pad.global_x else 'right'
    return 'up' if pad.global_y - y0 <= y1 - pad.global_y else 'down'


def _row_inward(pad, grid: Grid, d: str, home: str, others: Sequence[str], clear, via_clear, net: str,
                iw: Inward, edge) -> List[Move]:
    """A ROW PART pad's berths with a via INSIDE the part (Inward): the via in the strip behind the pad's row, its
    own half of the strip (to the part's middle across the rows), in `iw.columns` columns a via's room apart and up to
    `iw.spread` pin pitches to either side of the pad's line. The stub runs on the pad's layer straight in from the
    pad, and to a via off its line along the row a lane's room past the row's inner ends first, so its legs are
    axis-aligned lanes the conflict test reads (Move.inner); the run leaves the via on the first of `others`, then
    `iw.run_layers`, clear to the face `iw.face`, straight along the via's line -- under the rows, which stand on
    the pad's layer.

    THE LINES A RUN PASSES A ROW ON: where the run crosses the rows -- out by the face of a row standing as the
    pad's own does -- it passes the row on that face on a layer its pins do not stand on. What it must clear there
    is that row's VIAS, not its pads: a pin's own line is one to run on, a whole pitch from the pins either side of
    it. So the via stands on the lines a pin pitch from the pad's own, as it did, and on the lines of that row's
    PINS, read off them (grid.pins). Which of them stands -- clear of a via place a pin keeps, of an end already
    taken -- the caller's tests decide. Where the two rows stand in line the two are the same lines. Where they
    stand half a pitch apart, the lines a pitch from the pad's own are the gaps of the row in front, each a via's
    bar from the pins either side of it: with those alone every pin of that row that keeps a via place shut both
    gaps beside it, and the far row's lanes left the part turned away. A run out by a side face passes that face's
    row on its via's depth, whatever its place along its own row"""
    px, py = pad.global_x, pad.global_y
    x0, y0, x1, y1 = grid.bbox
    di = (-DIRS[d][0], -DIRS[d][1])                     # into the part
    ax = 0 if di[0] else 1                              # the axis across the rows
    lat = (0, 1) if ax == 0 else (1, 0)                 # along the row
    half = max(pad.size_x, pad.size_y) / 2
    tin = (px + di[0] * half, py + di[1] * half)        # the pad's inner end
    # (a ONE-ROW part, grid.out, TURNED FROM the source -- iw.turned, turned_from: no
    # other row across it, its box the row's copper, whose middle is the row itself -- so the strip behind the row runs
    # into its body, `iw.columns` deep, the menu's clearance tests refusing what its other copper holds. A row facing
    # the source keeps the strip to its middle: its lanes meet its pins' outer ends)
    mid = None if grid.out and iw.turned else ((x0 + x1) / 2, (y0 + y1) / 2)[ax]
    lo_l, hi_l = ((y0, y1) if ax == 0 else (x0, x1))    # the part's box along its rows
    reach = iw.via_size / 2 + iw.clearance              # a via's centre off the row's inner ends
    lane = iw.track / 2 + iw.clearance + 0.01           # a lateral leg's off them
    step = iw.via_size + iw.clearance
    ex = edge(iw.face)
    fx = DIRS[iw.face][0]
    vlayers = list(others) + [L for L in iw.run_layers if L not in others and L != home]
    out: List[Move] = []
    # (the vias' places along the row, off the pad's own line: a pin pitch apart -- and, where the run crosses the rows,
    # the lines of the pins of the row it passes under, within the same `iw.spread` pin pitches)
    offs = [k * grid.pitch_x for k in range(-iw.spread, iw.spread + 1)]
    row = (grid.pins or {}).get(iw.face) if (fx != 0) == (ax == 0) else None
    for v in row or ():
        o = v - (px, py)[1 - ax]
        if abs(o) <= iw.spread * grid.pitch_x + 1e-9 and all(abs(o - o2) > 1e-6 for o2 in offs):
            offs.append(o)
    for dl in sorted(offs, key=lambda v: (abs(v), v)):
        k = abs(dl) > 1e-9                              # (off the pad's own line)
        n_k, c = 0, -1
        while True:
            c += 1
            # (A PAD WITH NO VIA PLACE ON ITS OWN LINE in the columns behind its row -- a part on the board's other
            # face stands over them -- is offered the next ones along that line, to the part's middle: two pads side
            # by side under a capacitor had only their neighbours' places, an end too few for the row, and one lane
            # took the stub turned away from the source)
            if c >= iw.columns and not (not k and n_k == 0 and mid is not None):
                break
            depth = reach + c * step
            site = (tin[0] + di[0] * depth + lat[0] * dl, tin[1] + di[1] * depth + lat[1] * dl)
            if mid is not None and (site[ax] - mid) * di[ax] > 1e-9:
                break                                   # (past the middle: the other row's half)
            # (...and inside the part ALONG its rows too: a pad near a row's end had its site `spread` pitches along
            # the row -- past the row's end, outside the part and past its own exit line, its run coming BACK to the
            # exit: beside a ball array a millimetre off, a via among the array's stubs)
            if not (lo_l - 1e-9 <= site[1 - ax] <= hi_l + 1e-9):
                continue
            if k:
                j = (tin[0] + di[0] * lane, tin[1] + di[1] * lane)
                pts = [(px, py), j, (j[0] + lat[0] * dl, j[1] + lat[1] * dl), site]
            else:
                pts = [(px, py), site]
            stub = [(a, b, home) for a, b in zip(pts, pts[1:])]
            # (checked from the pad's inner end: over its own copper the stub meets nothing)
            if not clear(tin, pts[1], home) or not all(clear(a, b, home) for a, b, _L in stub[1:]):
                continue
            if not via_clear(site, home):
                continue
            e = (ex[0], site[1]) if fx else (site[0], ex[1])
            got = False
            for L in vlayers:
                if got and L not in others:
                    break                               # (a run layer only where none of the others is clear)
                if clear(site, e, L):
                    out.append(Move(net, 'dogbone', iw.face, L, e, 1, stub + [(site, e, L)], site=site, inner=1))
                    got = True
            n_k += got
    # ...and (`iw.along`) the surface lanes along the strip: in from the pad to a lane a lane's room (and k pitches
    # more) past the row's inner ends, along it out of either end of the part -- the pads farther from that end on
    # the deeper lanes, as the conflict test sorts them
    pitch_l = max(iw.along_pitch, iw.track + iw.clearance + 0.01)
    for f in ((('up', 'down') if ax == 0 else ('left', 'right')) if iw.along else ()):
        fe = edge(f)
        for k in range(iw.along):
            depth = lane + k * pitch_l
            j = (tin[0] + di[0] * depth, tin[1] + di[1] * depth)
            if mid is not None and (j[ax] - mid) * di[ax] > 1e-9:
                break
            e = (j[0], fe[1]) if ax == 0 else (fe[0], j[1])
            if clear(tin, j, home) and clear(j, e, home):
                out.append(Move(net, 'surface', f, home, e, 0, [((px, py), j, home), (j, e, home)], inner=1))
        # (...and the lines the board's rules place where this pad's lane passes the other row's stubs of another kind:
        # pair_lines, each in the pad's own half of the strip and a lane's room off its inner end)
        laid_ = [lane + k * pitch_l for k in range(iw.along)]
        for line in iw.pair_lines:
            depth = (line - tin[ax]) * di[ax]
            if depth < lane - 1e-9 or any(abs(depth - d_) < 1e-6 for d_ in laid_):
                continue
            j = (tin[0] + di[0] * depth, tin[1] + di[1] * depth)
            if mid is not None and (j[ax] - mid) * di[ax] > 1e-9:
                continue
            e = (j[0], fe[1]) if ax == 0 else (fe[0], j[1])
            if clear(tin, j, home) and clear(j, e, home):
                out.append(Move(net, 'surface', f, home, e, 0, [((px, py), j, home), (j, e, home)], inner=1))
    return out


def enumerate_moves(pad, grid: Grid, layers: Sequence[str],
                    clear: Callable[[Pt, Pt, str], bool],
                    via_clear: Callable[[Pt, str], bool] = None,
                    margin: float = 0.0, climb: int = 0,
                    own_line: bool = False, straight: bool = False,
                    street: int = 0, street_pitch: float = 0.0,
                    street_dirs: Optional[Sequence[str]] = None, net: Optional[str] = None,
                    run_layers: Sequence[str] = (), row_inward: Optional[Inward] = None) -> List[Move]:
    """Every escape move this pad has, each named `net` (the whole route's
    name for the pad's net, coherent_nets.net_keys), else by the last part
    of the pad's net name. `clear(p, q, layer)` says whether
    a track from p to q on `layer` is free of foreign copper;
    `via_clear(p, layer)` whether a via barrel fits at p (checked on
    every layer by the caller). Moves whose geometry is blocked are not
    returned, so an empty list means this pad is boxed in. `own_line`
    adds the pad's OWN column (or row) line to the climb lanes of a
    via-in-pad start -- see the climb block. `straight` adds the surface
    escape straight out along the pad's own row or column line, wherever
    `clear` allows it: an edge ball, or one whose balls outward are not
    populated. `street` adds the STREET dog-bones: a via in an empty band
    of the array, on a lane `street_pitch` from the next, at `street`
    sites along it, the run leaving by `street_dirs` (every face when
    None) -- see the street block. `run_layers`: further layers a VIA's run
    may lie on where it cannot on `layers` (a board's inner signal layers):
    each via move -- in its pad, a dog-bone, a climb -- once, on the first of
    `layers`' others and then these that its run is clear on. Its layer at
    the array is the whole route's to choose (a via end); one it can take
    here is one the human's escapes use under an array whose back layer
    the passives under it fill. `row_inward` (Inward): a ROW PART's pad
    also takes a via inside the part, behind its row (_row_inward)."""
    if net is None:
        net = (getattr(pad, 'net_name', '') or '').split('/')[-1]
    px, py = pad.global_x, pad.global_y
    home = next((L for L in layers if L in pad.layers), layers[0])
    others = [L for L in layers if L != home]
    vlayers = others + [L for L in run_layers if L not in others and L != home]
    x0, y0, x1, y1 = grid.bbox
    hx, hy = grid.pitch_x / 2.0, grid.pitch_y / 2.0
    out: List[Move] = []

    def edge(direction: str) -> Pt:
        dx, dy = DIRS[direction]
        if dx:
            return (x0 - hx - margin if dx < 0 else x1 + hx + margin, py)
        return (px, y0 - hy - margin if dy < 0 else y1 + hy + margin)

    if through_pin(pad):
        # a PLATED THROUGH-HOLE PIN (a pin header's): its barrel stands on every copper layer, so it takes no via --
        # it leaves straight out along its own line, on each of the layers a run may take, by every face that is clear
        for L in [home] + vlayers:
            for d in DIRS:
                e = edge(d)
                if clear((px, py), e, L):
                    out.append(Move(net, 'surface', d, L, e, 0, [((px, py), e, L)]))
        return out

    if grid.row:
        # a ROW PART's pad has one way out: straight along its own length,
        # on its own layer, out of the face its row stands on -- between two
        # of its neighbours there is no room for a track (zynq U4: 0.22 mm
        # between 0.28 mm pads at 0.5 mm), and a via beside it stands in
        # its neighbours'. The lane changes layer beyond the face, where
        # the whole route places its vias -- or at the stub's end, a via
        # there: a via end, its layer the whole route's (below)
        d = row_face(pad, grid)
        e = edge(d)
        # (checked from the pad's OUTER end: over its own copper the stub
        # meets nothing, and a model's circumscribed disc of the exposed
        # pad reaches the inner ends of the pads beside its corners -- zynq
        # U4's, 2.64 mm round a 3.3 mm square, refused four of its twelve)
        half = max(pad.size_x, pad.size_y) / 2
        tip = (px + DIRS[d][0] * half, py + DIRS[d][1] * half)
        if clear(tip, e, home):
            out.append(Move(net, 'surface', d, home, e, 0, [((px, py), e, home)]))
            # ...and the same stub with a VIA at its end, the berth on the via: the lane leaves the face on any layer.
            # Beyond the face a part standing close in front of the source has no room for the change: a human's
            # lanes to a QFN 4 mm off a ball array take a via at each pin
            if via_clear is not None and via_clear(e, home):
                out.append(Move(net, 'dogbone', d, home, e, 1, [((px, py), e, home)], site=e))
        if row_inward is not None and via_clear is not None:
            out += _row_inward(pad, grid, d, home, others, clear, via_clear, net, row_inward, edge)
            # ...and the pad a via fits in of a ONE-ROW part turned from the source (a socket's pins at the far end of
            # its body): the via IN it, the run on another layer along the pad's line out by the face toward the
            # source -- under its own pad, which no other net's lane needs
            if (grid.out and row_inward.turned and row_inward.via_size <= min(pad.size_x, pad.size_y)
                    and all(via_clear((px, py), lay) for lay in layers)):
                ex = edge(row_inward.face)
                e = (ex[0], py) if DIRS[row_inward.face][0] else (px, ex[1])
                for L in list(others) + [L for L in row_inward.run_layers if L not in others and L != home]:
                    if clear((px, py), e, L):
                        out.append(Move(net, 'via_in_pad', row_inward.face, L, e, 1, [((px, py), e, L)],
                                        site=(px, py), inner=1))
        return out

    # --- surface: leave on the pad's own layer along an ADJACENT GAP.
    # Not along the pad's own row/column -- that is where the other
    # balls are, and running down it only ever works for an edge pad.
    # The escape stubs half a pitch into the gap between rows (for a
    # left/right escape) or between columns (up/down), then runs out.
    for d, (dx, dy) in DIRS.items():
        for sgn in (-1, 1):
            if dx:
                gate = (px, py + sgn * hy)          # into the row gap
                e = (edge(d)[0], gate[1])
                if not (y0 + ON_LINE < gate[1] < y1 - ON_LINE):
                    continue        # the gap outside the outer row is no gap
            else:
                gate = (px + sgn * hx, py)          # into the column gap
                e = (gate[0], edge(d)[1])
                if not (x0 + ON_LINE < gate[0] < x1 - ON_LINE):
                    continue        # the gap outside the outer column is no gap
            if clear((px, py), gate, home) and clear(gate, e, home):
                out.append(Move(net, 'surface', d, home, e, 0,
                                [((px, py), gate, home),
                                 (gate, e, home)]))
    # ...and (`straight`) straight out along its OWN line: the rule above
    # assumes other balls stand on it, but `clear` refuses the move where
    # they do -- an edge ball, or empty positions outward, leave that way
    # (14 of the human's 50 teeth at K51), and the half pitches of the
    # row lines are as usable as the gaps between them
    if straight:
        for d in DIRS:
            e = edge(d)
            if clear((px, py), e, home):
                out.append(Move(net, 'surface', d, home, e, 0,
                                [((px, py), e, home)]))

    # --- via_in_pad: dive where the pad is, leave on another layer
    vip_faces = set()
    for L in vlayers:
        if via_clear and not all(via_clear((px, py), lay)
                                 for lay in layers):
            break
        for d in DIRS:
            e = edge(d)
            if (L in others or d not in vip_faces) and clear((px, py), e, L):
                vip_faces.add(d)
                out.append(Move(net, 'via_in_pad', d, L, e, 1,
                                [((px, py), e, L)], site=(px, py)))

    # --- dogbone: 45 stub into a diagonal inter-ball cell, via, leave.
    # The SITE and the exit DIRECTION are independent: a via in the
    # east diagonal can still be met by a run heading west, which is
    # exactly what the old code's westward B approach did. Tying the
    # site to the direction hid half the options.
    for (sx, sy) in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
        site = (px + sx * hx, py + sy * hy)
        # the site must be an INTER-ball gap: an edge ball's outward
        # diagonal lies on the boundary line, where the run from the via
        # to the exit is a few microns long and the braid reads no tooth
        # (K28 SODT0: a corridor of one net, refused)
        if not (x0 + ON_LINE < site[0] < x1 - ON_LINE and y0 + ON_LINE < site[1] < y1 - ON_LINE):
            continue
        if via_clear and not all(via_clear(site, lay) for lay in layers):
            continue
        if not clear((px, py), site, home):
            continue
        for d in DIRS:
            e = edge(d)
            # the run leaves from the SITE, so its exit tracks the
            # site's own row/column, not the pad's
            e = (e[0], site[1]) if DIRS[d][0] else (site[0], e[1])
            got = False
            for L in vlayers:
                if got and L not in others:
                    break           # (a run layer only where none of the others is clear)
                if clear(site, e, L):
                    out.append(Move(net, 'dogbone', d, L, e, 1,
                                    [((px, py), site, home),
                                     (site, e, L)], site=site))
                    got = True

    # --- CLIMB (2026-09-10): a dog-bone or via-in-pad whose run on the
    # other layer first travels ALONG the array -- up a column gap for a
    # left/right exit, along a row gap for up/down -- and leaves the face
    # at a CHOSEN row or column, up to `climb` pitches from its own. The
    # layer it runs on has no pads under a BGA, only via barrels to
    # clear, which is why the human's riders can do it: on allwinner's K51
    # eight of the eleven north riders dive beside the ball, run 3-4 mm
    # north along a column gap on B and leave the east face nested at
    # rows 5-10 mm from their own (measured 2026-09-10: SA11 2.7 mm at
    # x 125.78, SA12 4.0 at 126.86, SA15 3.1 at 126.07, SBA1 4.2 at
    # 127.14). Off at climb=0: the menu is then byte-identical.
    if climb > 0:
        starts = []      # (kind, site, first legs): where the run begins
        for (sx, sy) in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
            site = (px + sx * hx, py + sy * hy)
            if not (x0 + ON_LINE < site[0] < x1 - ON_LINE and y0 + ON_LINE < site[1] < y1 - ON_LINE):
                continue
            if via_clear and not all(via_clear(site, lay) for lay in layers):
                continue
            if not clear((px, py), site, home):
                continue
            starts.append(('dogbone', site, [((px, py), site, home)]))
        if not (via_clear and not all(via_clear((px, py), lay)
                                      for lay in layers)):
            starts.append(('via_in_pad', (px, py), []))
        climbed = set()
        for kind, site, legs0 in starts:
            for L in vlayers:
                for d, (dx, dy) in DIRS.items():
                    e0 = edge(d)
                    # the gaps the run may climb along: a dog-bone's site
                    # is already in one; a via-in-pad steps half a pitch
                    # into the gap on either side first
                    # THE OWN LINE (own_line, 2026-09-15): a via-in-pad's
                    # run may also climb along the pad's OWN column (or
                    # row) line -- straight out of the barrel, over the
                    # ball positions above it. On the run layer those
                    # positions are empty unless a ball there has a via of
                    # its own, which `clear` decides; the gap midlines are
                    # the only lanes a DOG-BONE has, but a via-in-pad
                    # starts on the line itself: on a 0.65 mm pitch a gap
                    # carries about one 0.33 mm track, so five column gaps
                    # cannot carry ten climbs -- with the lines there are
                    # ten lanes. The human's ten north launches use both.
                    lanes = (0, -1, 1) if own_line else (-1, 1)
                    if kind == 'dogbone':
                        gaps = [(site, [])]
                    elif dx:
                        gaps = [((px + g * hx, py),
                                 [] if not g else [((px, py), (px + g * hx, py), L)])
                                for g in lanes if not g or x0 + ON_LINE < px + g * hx < x1 - ON_LINE]
                    else:
                        gaps = [((px, py + g * hy),
                                 [] if not g else [((px, py), (px, py + g * hy), L)])
                                for g in lanes if not g or y0 + ON_LINE < py + g * hy < y1 - ON_LINE]
                    for (gx, gy), legs_in in gaps:
                        if any(not clear(a, b, l) for a, b, l in legs_in):
                            continue
                        for s in (-1, 1):
                            # HALF-pitch steps: the run layer has no pads
                            # under the array (a BGA's back), so the run may
                            # leave along a row LINE as well as a gap midline
                            # -- on a face carrying two teeth per pitch every
                            # gap midline is taken and the row lines between
                            # them are the free exits (the human's nested
                            # riders at K51 leave at half-pitch spacing)
                            for h in range(1, 2 * climb + 1):
                                k = (h + 1) // 2
                                if dx:
                                    ey = gy + s * h * hy
                                    if not (y0 + ON_LINE < ey < y1 - ON_LINE):
                                        break       # beyond the outer row
                                    turn, e = (gx, ey), (e0[0], ey)
                                else:
                                    ex = gx + s * h * hx
                                    if not (x0 + ON_LINE < ex < x1 - ON_LINE):
                                        break
                                    turn, e = (ex, gy), (ex, e0[1])
                                if not clear((gx, gy), turn, L):
                                    break           # the gap is blocked from here on
                                if not clear(turn, e, L):
                                    continue        # this row's exit is; the next may not be
                                gk = (kind, site, d, gx, gy, s, h)
                                if L not in others and gk in climbed:
                                    continue        # (a run layer only where none before it is clear)
                                climbed.add(gk)
                                out.append(Move(net, kind, d, L, e, 1,
                                                legs0 + legs_in
                                                + [((gx, gy), turn, L), (turn, e, L)],
                                                site=(site if kind == 'dogbone' else (px, py)),
                                                climb=k))

    # --- STREET: an array's EMPTY lattice rows (or columns) between two
    # groups of balls -- DU1's 3.2 mm between its north and south halves --
    # hold no pad on either layer. A ball on one side runs on its own layer
    # into the band (down its own line, or a row further out, down the next
    # gap), along a LANE of the band to a via SITE, and leaves along that
    # lane on the other layer. The lanes stand `street_pitch` apart (a
    # track and a clearance: the band's width is lanes, not half pitches),
    # centred between the band's two half lines (a plain dog-bone's), at
    # least a lane from each, a ball taking those in its own half (and the
    # middle one: its stub crosses no lane the other side's ball stands
    # on); the sites stand at the stub's line and then
    # `street - 1` half pitches along the lane toward the face the run
    # leaves by. The human's berths at DU1: 20 of its 30 signal vias stand
    # in that band, 15 of them 0.8 to 3.8 mm from their ball.
    if street > 0 and street_pitch > 0:
        def bands(vals, lo, hi, pitch):
            """(the ball line before, the ball line after) every run of
            empty lattice lines between lo and hi"""
            if pitch <= 0:
                return []
            lat = [lo + k * pitch for k in range(int(round((hi - lo) / pitch)) + 1)]
            has = lambda v: any(abs(v - w) < pitch / 4 for w in vals)
            found, k = [], 0
            while k < len(lat):
                if has(lat[k]):
                    k += 1
                    continue
                j = k
                while j + 1 < len(lat) and not has(lat[j + 1]):
                    j += 1
                if k > 0 and j + 1 < len(lat):
                    found.append((lat[k - 1], lat[j + 1]))
                k = j + 1
            return found
        for axis, bl in ((1, bands(grid.ys, y0, y1, grid.pitch_y)),
                         (0, bands(grid.xs, x0, x1, grid.pitch_x))):
            h_ = hy if axis == 1 else hx         # a half pitch across the band
            hc = hx if axis == 1 else hy         # ...and along it
            pc = (px, py)[axis]
            lo_c, hi_c = (x0, x1) if axis == 1 else (y0, y1)
            pt = (lambda al, ac: (al, ac)) if axis == 1 else (lambda al, ac: (ac, al))
            for (a_, b_) in bl:
                # (the band's two ball lines are the array's lattice, laid off its first ball: a ball ON one of
                # them is so within a point's tolerance, ON_LINE -- 2 nm off its grid it stood inside the band, and
                # was offered no side-step into it)
                if pc <= a_ + ON_LINE:
                    sgn = 1
                elif pc >= b_ - ON_LINE:
                    sgn = -1
                else:
                    continue
                n1, n2 = a_ + h_, b_ - h_          # the half lines
                nl = int((n2 - n1 - 2 * street_pitch) / street_pitch + 1e-9) + 1
                mid = (n1 + n2) / 2
                for i in range(max(nl, 0)):
                    v = mid + (i - (nl - 1) / 2) * street_pitch
                    if (v - mid) * sgn > street_pitch / 2:
                        continue                 # the far half's lanes are the other side's
                    for g in (0, -1, 1):
                        c = (px, py)[1 - axis] + g * hc
                        if g:
                            gate = pt(c, pc + sgn * h_)
                            legs_f = [((px, py), gate, home), (gate, pt(c, v), home)]
                        else:
                            legs_f = [((px, py), pt(c, v), home)]
                        if not all(clear(p, q, L_) for p, q, L_ in legs_f):
                            continue
                        for d in (('left', 'right') if axis == 1 else ('up', 'down')):
                            if street_dirs is not None and d not in street_dirs:
                                continue
                            dd = DIRS[d][1 - axis]
                            e0 = edge(d)
                            for t in range(street):
                                s_ = c + dd * t * hc
                                if not (lo_c + ON_LINE < s_ < hi_c - ON_LINE):
                                    break
                                site = pt(s_, v)
                                legs = legs_f + ([(pt(c, v), site, home)] if t else [])
                                if t and not clear(pt(c, v), site, home):
                                    break
                                if via_clear and not all(via_clear(site, lay) for lay in layers):
                                    continue
                                e = (e0[0], site[1]) if axis == 1 else (site[0], e0[1])
                                for L in others:
                                    if clear(site, e, L):
                                        out.append(Move(net, 'dogbone', d, L, e, 1,
                                                        legs + [(site, e, L)],
                                                        site=site, street=1))
                        break
    return out


