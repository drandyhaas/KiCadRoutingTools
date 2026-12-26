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

    def __repr__(self) -> str:
        s = (f'{self.kind}/{self.direction}/{self.layer[0]} '
             f'exit=({self.exit_pt[0]:.2f},{self.exit_pt[1]:.2f}) '
             f'vias={self.vias}')
        if self.site:
            s += f' site=({self.site[0]:.2f},{self.site[1]:.2f})'
        return s


def _row_pads(footprint):
    """(the pads of its rows, its pitch along them) for a ROW PART, else None: a part whose pads stand in rows round
    the edge of its box -- a QFN, a QFP, an SO -- each longer than it is wide, and no pad inside the rows but one (an
    exposed pad). A ball array's balls are round, and its box is full of them. A pad with no copper (a paste
    aperture) is none of its pads, and neither is a MOUNTING TAB: a pad of TAB_AREA times the median pad's area or
    more, outside the box of the smaller pads (an edge connector's)"""
    pads = [p for p in footprint.pads if getattr(p, 'pad_type', '') != 'np_thru_hole'
            and any(L.endswith('.Cu') for L in (getattr(p, 'layers', None) or ['.Cu']))]
    if len(pads) < 4:
        return None
    tabs = {id(p) for p in mounting_tabs(pads)}
    pads = [p for p in pads if id(p) not in tabs]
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

    def share(p, q):
        a, b = cu(p), cu(q)
        return a is None or b is None or bool(a & b)
    pitch = min(min((((p.global_x - q.global_x) ** 2 + (p.global_y - q.global_y) ** 2) ** 0.5
                     for q in rows if q is not p and share(p, q)), default=float('inf')) for p in rows)
    return rows, pitch


TAB_AREA = 4.0


def mounting_tabs(pads):
    """the MOUNTING TABS among a part's copper pads `pads`: each of TAB_AREA times the median pad's area or more, outside the box of the
    smaller pads -- what holds a connector to the board, no pin of its rows"""
    if not pads:
        return []
    area = sorted(p.size_x * p.size_y for p in pads)[len(pads) // 2]
    small = [p for p in pads if p.size_x * p.size_y < TAB_AREA * area]
    x0, x1 = min(p.global_x for p in small), max(p.global_x for p in small)
    y0, y1 = min(p.global_y for p in small), max(p.global_y for p in small)
    small_ = {id(p) for p in small}
    return [p for p in pads if id(p) not in small_ and not (x0 <= p.global_x <= x1 and y0 <= p.global_y <= y1)]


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


def enumerate_moves(pad, grid: Grid, layers: Sequence[str],
                    clear: Callable[[Pt, Pt, str], bool],
                    via_clear: Callable[[Pt, str], bool] = None,
                    margin: float = 0.0, climb: int = 0,
                    straight: bool = False, net: Optional[str] = None,
                    run_layers: Sequence[str] = ()) -> List[Move]:
    """Every escape move this pad has, each named `net` (the whole route's
    name for the pad's net, coherent_nets.net_keys), else by the last part
    of the pad's net name. `clear(p, q, layer)` says whether
    a track from p to q on `layer` is free of foreign copper;
    `via_clear(p, layer)` whether a via barrel fits at p (checked on
    every layer by the caller). Moves whose geometry is blocked are not
    returned, so an empty list means this pad is boxed in. `straight` adds the surface
    escape straight out along the pad's own row or column line, wherever
    `clear` allows it: an edge ball, or one whose balls outward are not
    populated. `run_layers`: further layers a VIA's run
    may lie on where it cannot on `layers` (a board's inner signal layers):
    each via move -- in its pad, a dog-bone, a climb -- once, on the first of
    `layers`' others and then these that its run is clear on. Its layer at
    the array is the whole route's to choose (a via end); one it can take
    here is one the human's escapes use under an array whose back layer
    the passives under it fill."""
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
                    lanes = (-1, 1)
                    if kind == 'dogbone':
                        gaps = [(site, [])]
                    elif dx:
                        gaps = [((px + g * hx, py),
                                 [((px, py), (px + g * hx, py), L)])
                                for g in lanes if x0 + ON_LINE < px + g * hx < x1 - ON_LINE]
                    else:
                        gaps = [((px, py + g * hy),
                                 [((px, py), (px, py + g * hy), L)])
                                for g in lanes if y0 + ON_LINE < py + g * hy < y1 - ON_LINE]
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

    return out


