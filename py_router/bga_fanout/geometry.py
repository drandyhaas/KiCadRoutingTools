"""
Geometry calculations for BGA fanout routing.

Functions for calculating 45-degree stubs, exit points, and jog endpoints.
"""
from __future__ import annotations

import bisect
import math
import re
from typing import List, Tuple, Optional, Dict

from bga_fanout.types import BGAGrid, Channel
from bga_fanout.constants import POSITION_TOLERANCE
from mask_openings import keep as mask_keep, pad_asks

# Reference prefixes place_fanout_clearance treats as movable passives (keep in
# sync with its --cap-prefix default): an unlocked <=2-copper-pad part with one
# of these prefixes will be nudged off fanout vias by the next pipeline step,
# so the fanout may ignore its copper when placing vias. Everything else --
# locked parts, connectors, test points, ICs -- never moves (#253/#254).
MOVABLE_PASSIVE_PREFIXES = ('C', 'R', 'FB')


def endpoint_on_pad(pad, x: float, y: float, tol: float) -> bool:
    """True when a track end at (x, y) lands on `pad`'s copper (#1411).

    "Fanned" means a same-net track end sits in the ball's copper, not
    within a few microns of its centre: a route laid by another step may
    start anywhere inside the ball (0.15-0.2 mm off-centre is common), and
    a centre-only test calls that net unfanned, re-escapes it and drops its
    existing copper from the obstacle grid. `tol` keeps the old centre
    window as a floor so a pad smaller than it still matches."""
    dx = x - pad.global_x
    dy = y - pad.global_y
    if abs(dx) < tol and abs(dy) < tol:
        return True
    if (getattr(pad, 'shape', '') or '') == 'circle':
        return math.hypot(dx, dy) <= min(pad.size_x, pad.size_y) / 2.0
    rr = getattr(pad, 'rect_rotation', 0.0) or 0.0
    if rr:
        c, s = math.cos(math.radians(rr)), math.sin(math.radians(rr))
        dx, dy = dx * c + dy * s, -dx * s + dy * c
    return abs(dx) <= pad.size_x / 2.0 and abs(dy) <= pad.size_y / 2.0


class PadsNear:
    """PADS by place: `at` gives, in their order, those in whose copper, or window of `tol` mm, one of some points may lie (endpoint_on_pad is
    the answer). A ground net of 150 balls and 3,000 tracks is half a million questions asked pair by pair."""

    def __init__(self, pads, tol: float):
        self.step = max((math.hypot(p.size_x, p.size_y) / 2.0 for p in pads), default=0.0) + tol + 1e-6
        self.cells = {}
        for k, p in enumerate(pads):
            self.cells.setdefault((math.floor(p.global_x / self.step), math.floor(p.global_y / self.step)), []).append((k, p))

    def at(self, *points) -> list:
        its = {}
        for i, j in {(math.floor(x / self.step), math.floor(y / self.step)) for x, y in points}:
            for a in (i - 1, i, i + 1):
                for b in (j - 1, j, j + 1):
                    its.update(self.cells.get((a, b), ()))
        return [its[k] for k in sorted(its)]


def movable_passive(fp, pcb_data, copper_pads) -> bool:
    """True for a part place_fanout_clearance moves off the fanout's vias:
    an unlocked part of at most two copper pads with a movable-passive
    prefix.

    A part named in `pcb_data._fanout_immovable_refs` (bga_fanout's
    `--immovable-refs`) is held like a locked one: a chain that ran the
    clearance step and was left with a part it could not clear re-fans with
    that part named, so the fanout keeps its vias and escapes off the part's
    pads and drops the balls it cannot escape instead (#1521)."""
    return (not getattr(fp, 'locked', False)
            and fp.reference.startswith(MOVABLE_PASSIVE_PREFIXES)
            and len(copper_pads) <= 2
            and fp.reference not in (getattr(pcb_data, '_fanout_immovable_refs', None)
                                     or ()))


def resolve_immovable_refs(pcb_data, refs) -> List[str]:
    """The references `--immovable-refs` names, checked against the board
    (#1562).

    Each argument may carry several refs separated by commas or whitespace, so
    `C17,C31`, `C17, C31` (the form place_fanout_clearance prints its
    unresolved parts in) and `C17 C31` read alike. A ref that is not a part on
    the board raises ValueError naming it, as an unknown `--component` is
    refused: holding a part that does not exist holds nothing, and a typo would
    otherwise re-fan exactly as before while the log said the part was held.
    Returns the refs in order, without repeats; [] for none."""
    out: List[str] = []
    for arg in refs or ():
        for ref in re.split(r'[\s,]+', str(arg)):
            if ref and ref not in out:
                out.append(ref)
    known = set(pcb_data.footprints)
    known.update(fp.reference for fp in pcb_data.footprints.values())
    unknown = [r for r in out if r not in known]
    if unknown:
        raise ValueError(
            f"--immovable-refs names {len(unknown)} part(s) that are not on "
            f"the board: {', '.join(unknown)}")
    return out


def decap_deferred_refs(pcb_data, board_path, held=()) -> set:
    """The parts a graze of this fanout's copper is left to the clearance step
    on (#1560): the ones place_fanout_clearance moves, by its own rule at its
    defaults (placement.fanout_clearance.movable_cap_refs), less the parts
    `held` with --immovable-refs -- a part that step could not clear, which
    the fanout keeps off, so a graze on it is the fanout's own."""
    import contextlib
    import io
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from placement.fanout_clearance import movable_cap_refs
    with contextlib.redirect_stdout(io.StringIO()):
        return set(movable_cap_refs(pcb_data, board_path)) - set(held or ())


def moved_later(pcb_data) -> set:
    """The keys of the parts place_fanout_clearance moves off this fanout's
    vias (`movable_passive`); none where that step does not come any more."""
    if getattr(pcb_data, '_fanout_all_foreign_immovable', False):
        return set()
    return {key for key, fp in pcb_data.footprints.items() if movable_passive(
        fp, pcb_data, [p for p in fp.pads if any(str(l).endswith('.Cu') for l in p.layers)])}


def immovable_foreign_pads(pcb_data, exclude_ref: str) -> List:
    """Copper pads of foreign footprints that NO later pipeline step will move:
    locked footprints, and any part place_fanout_clearance won't relocate
    (i.e. not an unlocked 2-pad C*/R*/FB* passive). A through via placed by the
    fanout must clear these on every copper layer; movable caps are deliberately
    NOT included (cap-opt moves them off the vias afterwards).

    POST-ROUTE callers (the #666 in-chain bare-ball rescue) set
    `pcb_data._fanout_all_foreign_immovable = True`: the clearance step is
    pre-route only, so at rescue time NOTHING will move a cap off a via --
    a B-side decap pad under the ball field must then be cleared like any
    locked part (measured: a rescue via-in-pad landed 0.29mm from C59.1's
    B.Cu pad, 0.187mm overlap)."""
    all_immovable = getattr(pcb_data, '_fanout_all_foreign_immovable', False)
    out = []
    for fp in pcb_data.footprints.values():
        if fp.reference == exclude_ref:
            continue
        copper_pads = [p for p in fp.pads
                       if any(str(l).endswith('.Cu') for l in p.layers)]
        if not copper_pads:
            continue
        if not all_immovable and movable_passive(fp, pcb_data, copper_pads):
            continue
        out.extend(copper_pads)
    return out


def pad_reach(pad) -> float:
    """The radius about the pad centre that holds all its copper: the
    rectangle's circumradius at any rotation, or the farthest polygon vertex
    (#1568: a window for the exact pad tests, never the test itself)."""
    r = math.hypot(pad.size_x, pad.size_y) / 2.0
    for poly in getattr(pad, 'polygons', None) or ():
        for x, y in poly:
            r = max(r, math.hypot(x - pad.global_x, y - pad.global_y))
    return r


def via_clears_pad_rects(x: float, y: float, v_half: float, clearance: float,
                         pads, net_clearances=None, hole_clearance: float = 0.0) -> bool:
    """True if a through via at (x, y) clears every pad in `pads` by
    `clearance` edge-to-edge. Vias span all copper layers, so the pads' own
    layers are irrelevant. The pad is check_drc's own copper model
    (`point_to_pad_distance`: rect_rotation, the real polygons of a custom
    pad, and -- #1568 -- the round corners of a circle/oval/roundrect, which
    the rectangle used here before overstated). `net_clearances` ({net_id:
    class clearance}, #1529) holds a pad of a wider class at that class.

    An NPTH pad has no copper: the via's copper is held off its HOLE, at
    check_drc's requirement (`npth_via_clearance`: the pad's override above
    the NPTH floor, else max(clearance, ``hole_clearance``, the board's
    declared copper-to-hole floor)). Plated holes are held at copper
    clearance by their pad, as the route steps hold them (#1217)."""
    from check_drc import (point_to_pad_distance, _pad_has_no_copper,
                           npth_via_clearance, check_via_hole_overlap)
    from kicad_parser import hole_ring_on, pad_drill_capsule
    for p in pads:
        lc = getattr(p, 'local_clearance', 0.0) or 0.0
        cls = net_clearances.get(p.net_id, 0.0) if net_clearances else 0.0
        if _pad_has_no_copper(p):
            if (p.drill or 0) > 0 and check_via_hole_overlap(
                    x, y, 2 * v_half, pad_drill_capsule(p),
                    npth_via_clearance(hole_ring_on(p), max(clearance, cls), hole_clearance),
                    0.0)[0]:
                return False
            continue
        # A pad's clearance override above `clearance` is the pair clearance
        # KiCad grades the via against (#1317); raise-only. So is its net's
        # class (#1529).
        # And the opening of its mask, on whichever side.
        c = max(clearance, lc, cls, mask_keep(p, None, 2 * v_half))
        if point_to_pad_distance(x, y, p) < v_half + c - 1e-9:
            return False
    return True


def via_clears_these(pads, clearance: float, net_clearances=None):
    """(x, y, v_half) -> via_clears_pad_rects of the surface pads PADS, for whoever asks at one place after the other, as a search for an escape does: those near
    the place alone are measured"""
    from geometry_utils import ByPlace
    at, most = ByPlace(pads), {}

    def clears(x, y, v_half):
        if v_half not in most:              # (what any of them asks of a ring of that size)
            most[v_half] = max([clearance, *(max(pad_asks(p, None, 2 * v_half), (net_clearances or {}).get(p.net_id, 0.0)) for p in pads)])
        return via_clears_pad_rects(x, y, v_half, clearance, at.near(v_half + most[v_half], (x, y)), net_clearances)
    return clears


def clamp_via_to_pad(via_size: float, via_drill: float, pad,
                     floors, via_x: float = None,
                     via_y: float = None,
                     rule_floors=None) -> Tuple[float, float, str, int]:
    """Issue #202: shrink a via-in-pad so it never bulges past the pad edge.

    A via dropped at a pad centre whose diameter exceeds the pad's smallest
    dimension bulges past the pad copper. A neighbouring different-net trace that
    legitimately cleared the (smaller) pad then grazes the (larger) via -- a real
    VIA-SEGMENT DRC error baked into the board before any signal routing runs
    (the dominant via-seg source on keks: 163 grazes from Ø0.5 vias in 0.41 mm
    pads).

    Clamp the via to the pad's min dimension (a circular via inscribes a
    rect/oval pad at min(size_x, size_y), or at the reach left from an
    off-centre ``via_x``/``via_y``; for a circle pad that is the diameter),
    but NEVER below the fab via floor -- a pad smaller than the smallest
    manufacturable via keeps that floor via (it still bulges) rather than ship an
    unmanufacturable one. The drill follows to hold the annular ring at the fab
    floor.

    The clamp belongs at via PLACEMENT (not a post-pass) so the escape's own
    keep-out modelling uses the real, smaller via and neighbouring fanout tracks
    can route past it.

    ``floors`` is the fab-tier floor LADDER (nominal first, then escalation rungs;
    see fab_tiers.fab_floor_ladder): each rung is a flat floor dict. The via is
    clamped to the first rung whose via fits the pad; if the pad is smaller than
    even the deepest rung's via, it's held at that deepest floor (still bulges).

    ``via_x`` / ``via_y`` are the via's REAL centre, for a caller that has
    placed it. Given, the fit is measured per axis from that offset
    (``min(sx - 2|dx|, sy - 2|dy|)``) instead of from the pad centre; omitted,
    both reduce to ``min(sx, sy)`` and the answer is unchanged. Pass them
    whenever the via may be OFF-CENTRE -- since #846 the QFN commit loop
    clamps any via whose BARREL overlaps its pad, not only a centred one, and
    a centred clamp does not stop those bulging.

    ``rule_floors`` is the ``extra_floors`` the caller built ``floors`` with
    (``GridRouteConfig.rule_floors`` for a net), so a clamped via is held to
    the same `.kicad_dru` via rules as the ladder's first rung
    (``fab_tiers.rule_via_floors``, #1727); omitted, the board's own.

    Returns (size, drill, status, rung): status 'fits' (unchanged), 'clamped'
    (shrunk to fit), or 'floor' (the pad -- or the reach left at this offset --
    is smaller than the deepest fab floor, so the via is held there and STILL
    bulges). ``rung`` is the floor index used (0 = nominal/standard;
    >0 = escalated to a more-costly tier).
    """
    # #846 follow-up: the reach a via has INSIDE this pad, per axis. A circular
    # via of diameter d centred at offset (dx, dy) from a rect pad (sx, sy) is
    # contained iff d <= min(sx - 2|dx|, sy - 2|dy|); at dx = dy = 0 that is
    # exactly min(sx, sy), so a caller that does not pass a position keeps
    # today's answer and every predictive call site (via_for_pad and the
    # keep-out sizers, which ask "what size WOULD a via here be") is unchanged.
    #
    # It matters because #846 made this branch reachable for OFF-CENTRE vias --
    # a barrel that overlaps its pad without being centred on it. Clamping such
    # a via to min(sx, sy) does NOT stop it bulging: on qfn_underpad_coupling a
    # 0.25 via at dx 0.3375 in a 0.875 x 0.25 pad still reaches 0.025mm past the
    # edge, and the run reported it as `clamped ... to fit their pad edge`. With
    # the offset the target falls below the deepest fab rung, so the honest
    # answer is 'floor' -- the status this function already has for "the pad is
    # smaller than anything manufacturable; it still bulges".
    if via_x is None or via_y is None:
        pad_min = min(pad.size_x, pad.size_y)
    else:
        dx = abs(float(via_x) - pad.global_x)
        dy = abs(float(via_y) - pad.global_y)
        pad_min = min(pad.size_x - 2.0 * dx, pad.size_y - 2.0 * dy)
    if via_size <= pad_min + 1e-9:
        return via_size, via_drill, 'fits', 0
    if not floors:
        # --escalation off: no rung may be descended, so the via keeps the
        # caller's size (it bulges; the caller's 'floor' disclosure says so).
        return via_size, via_drill, 'floor', 0
    from fab_tiers import note_narrowing, rule_via_floors, drill_meeting_rules

    # First rung whose smallest manufacturable via fits this pad.
    for rung, fab in enumerate(floors):
        floor_dia = fab['via_diameter']
        floor_drill = fab['via_drill']
        if pad_min < floor_dia - 1e-9:
            continue
        # The fab's SMALLEST manufacturable annular ring for THIS rung -- the one its
        # via pair uses ((0.45-0.20)/2 standard, (0.25-0.15)/2 advanced), NOT the
        # larger fab['annular'] (which would force the drill below the floor and
        # needlessly over-shrink a via that fits the pad fine).
        min_annular = (floor_dia - floor_drill) / 2.0
        new_size = round(pad_min, 4)
        # Keep the configured drill, only thinning it as far as the ring needs, and
        # never below this rung's drill floor.
        new_drill = max(min(via_drill, new_size - 2 * min_annular), floor_drill)
        # #1727: where the board's .kicad_dru via rules bind the via and a via
        # of this size meets them at some drill, take that drill (the ring and
        # the hole the rules ask), not the rung's own ring: the ladder's first
        # rung meets them, and fitting the pad is no reason to drop one. Where
        # no drill does (the pad is under the diameter minimum, or too small to
        # hold the ring round the hole minimum) every via in it breaks a rule,
        # and the clamp is left as it was: it is never worse than its rung on
        # any rule, and not clamping would bulge past the pad (#202).
        held = drill_meeting_rules(new_size, via_drill, floor_drill, min_annular,
                                   rule_via_floors(rule_floors))
        if held is not None:
            new_drill = held
        note_narrowing(getattr(pad, 'net_id', None), 'via_diameter', via_size, new_size,
                       'via-in-pad clamp')
        from fab_tiers import rung_tier
        return new_size, round(new_drill, 4), 'clamped', rung_tier(floors, rung)

    # Even the deepest rung's via bulges past this pad: hold it at that floor.
    deepest = len(floors) - 1
    from fab_tiers import get_escalation_policy
    if get_escalation_policy()[0] == 'board' \
            and floors[deepest]['via_diameter'] > via_size + 1e-9:
        # #1579: no rung is SMALLER than the request -- under --escalation
        # board the board's annular ring can raise every rung's via above it
        # (ring 0.12 round a 0.15 drill is a 0.39 via; the request is 0.3) --
        # so there is no descent to take. Keep the request, which bulges, as
        # the no-ladder branch above does; a rung's larger via would bulge
        # further. --escalation fab is left as it was.
        return via_size, via_drill, 'floor', 0
    note_narrowing(getattr(pad, 'net_id', None), 'via_diameter', via_size,
                   floors[deepest]['via_diameter'], 'via-in-pad clamp (floor)')
    from fab_tiers import rung_tier
    return (floors[deepest]['via_diameter'], floors[deepest]['via_drill'], 'floor',
            rung_tier(floors, deepest))


def create_45_stub(pad_x: float, pad_y: float,
                   channel: Channel,
                   escape_dir: str,
                   channel_offset: float = 0.0) -> Tuple[float, float]:
    """
    Create 45-degree stub from pad to channel.

    For differential pairs, the offset is applied AFTER calculating the 45° stub
    based on the channel center. This ensures both P and N travel the same
    horizontal/vertical distance before applying the parallel offset.

    Args:
        pad_x, pad_y: Pad position
        channel: Target channel
        escape_dir: Direction of escape
        channel_offset: Offset from channel center (for diff pairs)

    Returns:
        End position of the 45° stub
    """
    if channel.orientation == 'horizontal':
        # Target Y includes the offset
        target_y = channel.position + channel_offset
        # For true 45°, dx = |dy|
        dy_to_target = target_y - pad_y
        if escape_dir == 'right':
            dx = abs(dy_to_target)
        else:
            dx = -abs(dy_to_target)

        return (pad_x + dx, target_y)
    else:
        # Target X includes the offset
        target_x = channel.position + channel_offset
        # For true 45°, dy = |dx|
        dx_to_target = target_x - pad_x
        if escape_dir == 'down':
            dy = abs(dx_to_target)
        else:
            dy = -abs(dx_to_target)

        return (target_x, pad_y + dy)


def calculate_exit_point(stub_end: Tuple[float, float],
                         channel: Channel,
                         escape_dir: str,
                         grid: BGAGrid,
                         margin: float = 0.5,
                         channel_offset: float = 0.0) -> Tuple[float, float]:
    """Calculate where the route exits the BGA boundary."""
    if channel.orientation == 'horizontal':
        exit_y = channel.position + channel_offset
        if escape_dir == 'right':
            return (grid.max_x + margin, exit_y)
        else:
            return (grid.min_x - margin, exit_y)
    else:
        exit_x = channel.position + channel_offset
        if escape_dir == 'down':
            return (exit_x, grid.max_y + margin)
        else:
            return (exit_x, grid.min_y - margin)


def calculate_jog_end(exit_pos: Tuple[float, float],
                      escape_dir: str,
                      layer: str,
                      layers: List[str],
                      jog_length: float,
                      is_diff_pair: bool = False,
                      is_outside_track: bool = False,
                      pair_spacing: float = 0.0,
                      grid_step: float = 0.0) -> Tuple[Tuple[float, float], Optional[Tuple[float, float]]]:
    """
    The end of the 45° jog at the exit, and the point the stub turns at.

    The stub runs on straight past its exit and then turns 45° aside. How far
    aside depends on the layer:
    - Top layer (F.Cu): to the left (from perspective walking towards BGA edge)
    - Bottom layer (B.Cu): as far to the right
    - Middle layers: linear interpolation

    For differential pairs, the outside track turns later, by what keeps the
    spacing constant through the 45° turn.

    Args:
        exit_pos: Starting point of jog
        escape_dir: Direction of escape ('left', 'right', 'up', 'down')
        layer: Current layer
        layers: List of all available layers
        jog_length: Length of the jog (distance from BGA edge to first pad row/col)
        is_diff_pair: Whether this is part of a differential pair
        is_outside_track: Whether this is the outside track of the pair (turns later)
        pair_spacing: Spacing between P and N tracks
        grid_step: the routing grid the jog ends on; 0 leaves its end where it falls

    Returns:
        (jog_end, extension_point) - extension_point is where the stub turns,
        None where it turns at its exit or not at all
    """
    # Calculate layer position: 0 = top (left jog), 1 = bottom (right jog)
    try:
        layer_idx = layers.index(layer)
    except ValueError:
        layer_idx = 0

    num_layers = len(layers)
    if num_layers <= 1:
        layer_factor = 0.0  # Default to left jog
    else:
        layer_factor = layer_idx / (num_layers - 1)  # 0 to 1

    # Jog direction: -1 = left, +1 = right (from perspective of walking towards edge)
    # layer_factor 0 (top) -> -1 (left)
    # layer_factor 1 (bottom) -> +1 (right)
    jog_direction = 2 * layer_factor - 1  # Maps 0->-1, 1->+1

    # At 45°, both components equal jog_length / sqrt(2)
    # Reduce by factor of 4 for a shorter angled segment at the end of each stub
    diag = jog_length / math.sqrt(2) / 4
    aside = jog_direction * diag

    # For differential pairs, outside track extends further before bending
    # To maintain constant perpendicular spacing through a 45° turn:
    # extension = pair_spacing * (sqrt(2) - 1) ≈ 0.414 * pair_spacing
    late = pair_spacing * (math.sqrt(2) - 1) if is_diff_pair and is_outside_track else 0.0
    depth = late + diag

    # Walking out, and the right hand there (board Y grows downward)
    ox, oy = {'right': (1, 0), 'left': (-1, 0), 'down': (0, 1)}.get(escape_dir, (0, -1))
    rx, ry = -oy, ox
    ex, ey = exit_pos

    # Land the stub end on the routing grid (issue #149) so the router has an
    # on-grid terminal and a foreign track on the nearest cell can't graze this
    # end by a sub-cell amount. The grid is anchored at the origin (the router's
    # grid nodes are integer multiples of grid_step). The line aside is the one
    # nearest the jog's end; the line out is too, or the first one beyond it
    # that leaves the turn past the exit (and the outside track's later).
    if grid_step > 0:
        at_right, at_out = ex * rx + ey * ry, ex * ox + ey * oy
        aside = round((at_right + aside) / grid_step) * grid_step - at_right
        line = round((at_out + diag) / grid_step) + math.ceil(late / grid_step - 1e-9)
        while line * grid_step - at_out - abs(aside) < late - 1e-9:
            line += 1
        depth = line * grid_step - at_out

    straight = depth - abs(aside)
    jog_end = (ex + ox * depth + rx * aside, ey + oy * depth + ry * aside)
    if grid_step > 0:
        jog_end = (round(jog_end[0] / grid_step) * grid_step,
                   round(jog_end[1] / grid_step) * grid_step)
    if straight < 1e-9 or abs(aside) < 1e-9:
        return jog_end, None
    return jog_end, (ex + ox * straight, ey + oy * straight)


# --- #620: the run's own output, testable against itself ---------------------

def via_anchors_route(via_x: float, via_y: float, via_size: float,
                      pad_pos: Tuple[float, float],
                      track_width: float = 0.0) -> bool:
    """Does a via at (via_x, via_y) physically REACH this route's track start?

    #854. The question a via-merge must answer is not "is that via somewhere
    inside my pad's rectangle" -- it is "does that via touch the copper this
    route starts from". Every emission path in ``bga_fanout/tracks.py`` starts
    the route's first segment at ``route.pad_pos``, and that track lives on an
    INNER or bottom layer while the ball pad lives on the top one, so the pad
    reaches its own track only THROUGH the via. A via that does not overlap the
    track start therefore connects nothing, however deep inside the pad's
    bounding box its centre happens to sit.

    Keying on the pad box instead let a LARGE pad swallow a SMALLER overlapping
    same-net pad's committed via: the large pad's route then shipped an
    inner-layer track starting where no via reaches, and still counted as
    escaped -- the very defect ``would_overlap_existing_via``'s #620 half was
    fixed to prevent. Measured on ``kicad_files/kit-dev-coldfire-xilinx_5213``,
    footprint VR201 (TO-263-5, net GND): the 10.8 x 9.4mm tab's box is
    (5.41, 4.71), a 5.25 x 4.55 paste sub-pad's via sits at dx 2.775 / dy 2.425
    -- inside the box on both axes -- and the adopted via is **3.6853mm** from
    the tab route's track start, against a 0.225mm ring.

    ``track_width`` defaults to 0, i.e. the via's own copper only. That is the
    conservative reading and the right one for a caller that does not know the
    width; the fanout passes its real (fab-clamped) width.

    This is the SECOND time this rule has been a containment test standing in
    for a reach test -- see ``PendingVias.verdict``'s note on the scalar radius
    an adversarial review caught in PR #852, and #695 before it ("credits a pad
    by via centre but a track by via radius"). It is spelled out so it is not
    the third.
    """
    return (math.hypot(via_x - pad_pos[0], via_y - pad_pos[1])
            <= (via_size or 0.0) / 2.0 + (track_width or 0.0) / 2.0)


class PendingVias:
    """The via-in-pads ONE ``manage_vias`` call has already committed.

    Everything else in that function tests a candidate against the INPUT board:
    ``would_overlap_existing_via`` and ``via_in_pad_conflict`` both iterate
    ``pcb_data.vias``, and ``vias_to_add`` was appended to and never read back.
    So two vias placed in one call were spaced against the board and against
    nothing else. This is the missing half.

    WHAT IS TESTED, AND WHY IT IS NOT SYMMETRIC:

    * **The drill, always.** The balls are SMD and carry no hole, so every hole
      in the neighbourhood is one this pass is creating: a drill pair too close
      is never a condition the board shipped. It is also the arm with a LEVER --
      a thinner drill can cure it (``thin_drill_to_clear``), and a hole pair
      below the fab floor is not a DRC opinion but an unbuildable board.
    * **The ring, only when a via BULGES past its pad** (clamp status
      ``'floor'``: the ball pad is smaller than the deepest fab rung's via, so
      ``clamp_via_to_pad`` gives up and holds the floor, which the pass already
      warns "still bulges past the pad edge").

      The reason is NOT that a fitting via's ring is free. Two things are true
      at once and only the second is a justification:

        - Ring-to-ring spacing for a via clamped into its pad EQUALS the
          footprint's own pad-to-pad spacing, because both features sit at ball
          centres and the via is no wider than the pad. So the fanout is asking
          the fab for an etch pitch the footprint already demands. A bulging via
          asks for a TIGHTER one, which the board's own geometry does not
          demonstrate is achievable. That is the line the split is drawn on.
        - It is NOT true that a fitting via adds no copper. A ball pad is
          ``['F.Cu']``; the via spans F.Cu to B.Cu. On the inner layers and
          B.Cu there is no pad under the ring at all, so at the same spacing
          the copper IS new, and ``check_drc``'s VIA-VIA arm can legitimately
          flag it. An earlier draft of this docstring called such a pair
          "phantom" on the strength of the F.Cu picture, and an adversarial
          review was right to refuse that.

      There is also no lever on this arm: a via-in-pad site is the ball centre
      by definition, and a bulging via is already at the deepest fab rung, so
      neither moving nor shrinking is available. Refusing removes an escape and
      nothing else. That is why the arm is narrow and why it is disclosed.

      AN EARLIER DRAFT CITED A SWEEP HERE -- "of the ring-only rejections whose
      pads are not already sub-clearance, 100% are bulging vias, at every
      clearance" -- and presented it as the measurement the scope rested on.
      **It is a tautology**, and is recorded here so nobody re-derives it and
      believes it: a ring-only rejection needs ``pitch < via + clearance``, and
      "pads not already sub-clearance" is ``pitch >= pad + clearance``; together
      those give ``pad < via``, which IS the bulge condition. It holds for any
      clamp function whatsoever. ``tests/test_620_pending_via_pairs.py`` now
      pins it AS an identity, and measures the thing that is actually
      contingent: what a bulge-blind ring arm would additionally reject.

    The ring arm is foreign-net only: same-net copper in contact is not a
    clearance violation. (``would_overlap_existing_via``'s board-facing test is
    net-BLIND; that is pre-existing and deliberately not changed here.)

    Scalar ``math.hypot`` with a sorted-by-x broad phase, deliberately NOT
    numpy: numpy's hypot is not CPython's Neumaier-compensated one and the two
    disagree by 1 ULP on ~17% of off-grid inputs, each disagreement feeding a
    ``dist < floor`` comparison -- the finding that closed #786/#787. The broad
    phase is also simply faster at this size (2.0 ms vs 12.8 ms vectorised on
    the largest in-repo BGA, 529 balls).
    """

    __slots__ = ('_h2h', '_clearance', '_tol', '_xs', '_rows', '_max_drill',
                 '_max_size')

    def __init__(self, hole_to_hole: float, clearance: float,
                 site_tol: float = None):
        self._h2h = hole_to_hole
        self._clearance = clearance
        self._tol = POSITION_TOLERANCE if site_tol is None else site_tol
        self._xs: List[float] = []      # sorted, parallel to _rows
        self._rows: List[Tuple] = []    # (x, y, size, drill, net_id, bulges)
        self._max_drill = 0.0
        self._max_size = 0.0

    def __len__(self):
        return len(self._xs)

    def tighten(self, x, y, size, drill):
        """Shrink the via recorded at (x, y) to `size`/`drill`.

        The twin merge keeps ONE via for two routes, and which one it keeps was
        whichever arrived first -- so two coincident same-net pads of 0.25 and
        0.60 gave a 0.45 via when the big pad went first, bulging past the
        small pad and re-creating exactly the #202 violation
        ``clamp_via_to_pad`` exists to prevent. An adversarial review found it.
        The surviving via must be the TIGHTER pad's clamp, so the caller
        tightens on a twin hit. Returns True if anything changed.

        `_max_drill`/`_max_size` are deliberately NOT lowered here: they only
        size the broad-phase window, and leaving them high makes the window
        wider than needed, which cannot miss a conflict. Recomputing them would
        be the only way to make them wrong.
        """
        for i, (ox, oy, os_, od, onet, ob) in enumerate(self._rows):
            if ox == x and oy == y:
                if size < os_ - 1e-12 or drill < od - 1e-12:
                    self._rows[i] = (ox, oy, min(size, os_), min(drill, od),
                                     onet, ob)
                    return True
                return False
        return False

    def add(self, x, y, size, drill, net_id, bulges=False):
        """Record a via this call has committed."""
        d = drill or 0.0
        s = size or 0.0
        i = bisect.bisect_left(self._xs, x)
        self._xs.insert(i, x)
        self._rows.insert(i, (x, y, s, d, net_id, bool(bulges)))
        if d > self._max_drill:
            self._max_drill = d
        if s > self._max_size:
            self._max_size = s

    def discard(self, x, y, net_id):
        """Forget the via recorded at exactly (x, y) on `net_id`: a route
        that needs a via in two balls (a neighbour link off the top layer)
        and is refused the second gives back the first. `_max_*` stay as
        they are, for the reason `tighten` gives."""
        for i, row in enumerate(self._rows):
            if row[0] == x and row[1] == y and row[4] == net_id:
                del self._rows[i]
                del self._xs[i]
                return True
        return False

    def verdict(self, x, y, size, drill, net_id, bulges=False, tol=1e-6,
                track_width=0.0):
        """How a candidate at (x, y) relates to what this call already placed.

        ``track_width`` is the width of the track this candidate's route will
        emit; a committed via is a twin when it REACHES that route's track
        start at ``via_radius + track_width / 2`` -- see ``via_anchors_route``.
        Default 0 = the via's own copper only.

        THE PAD IS NOT THE TEST, and this took three attempts to get right, so
        it is spelled out.

        * A SCALAR RADIUS was the first bug: ``max(size_x, size_y) / 2 + 0.01``
          against a straight-line distance reaches far outside the copper along
          an OBLONG pad's short axis, and two same-net 0.30 x 1.50 fingers
          0.50mm apart -- an ordinary fine-pitch QFP pair whose pads are 0.20mm
          apart and NOT touching -- were merged into one via, the second route
          shipping with no via at all while still counting as escaped. An
          adversarial review of PR #852 found it, with 17 footprints on 11
          in-repo boards matching the geometry.
        * A PER-AXIS RECTANGLE (``anchor_box``) fixed that and was still the
          wrong question (#854): it closes the equal-size case, because two
          same-net pads of the same size can only be twins if they overlap by
          more than half, but a LARGE pad's box still reaches a small pad whose
          overlap is slight -- and swallows its via. Measured on VR201 of
          ``kit-dev-coldfire-xilinx_5213``: a via **3.6853mm** from the route it
          was supposed to anchor, against a 0.225mm ring.
        * REACH is the question. A pad connects to its own inner-layer track
          only through the via, so a via that does not touch the track start
          connects nothing, wherever its centre sits.

        Returns ``(verdict, detail)``:

        ``('clear', None)``
            nothing committed so far is in the way.
        ``('twin', (x, y, size, drill))``
            the SAME net already has a via INSIDE this ball's pad, so that via
            already connects this ball and a second hole would buy nothing. Two
            routes, one physical hole. An exposed pad modelled as an F.Cu +
            B.Cu pair puts two routes at one coordinate (5 of this repo's 22
            boards do it; ``interf_u`` BUS1 has 31 such sites on one
            component), and distance 0 is below every threshold, so a plain
            spacing test makes twins refuse each other and takes their net with
            them -- while one via serving both routes is strictly better than
            today's, which appends a second identical dict that the writer
            emits as a second ``(via ...)`` at the same point.

            KEYED ON REACH, NOT ON AN EXACT MATCH. An exact-match rule has a
            1 um cliff: an adversarial review found same-net sites 0.0010mm
            apart merging into one via while 0.0011mm apart DROPPED an escape
            outright, because no fab rung can space two holes 1.1 um apart. A
            via that ANCHORS this ball is a via it needs no second hole for,
            which is the question actually being asked -- and every distance-0
            case (an exposed pad modelled as an F.Cu + B.Cu pair) is inside any
            reach, so the cliff stays closed.
        ``('conflict', (reason, x, y))``
            that via is closer than a floor allows. A DIFFERENT net at the same
            site lands here, not in ``'twin'``: two nets sharing one hole is a
            short, and no rung can ever clear distance 0.
        """
        d = drill or 0.0
        s = size or 0.0
        tw = track_width or 0.0
        # Broad phase: nothing outside this x-window can be within either floor
        # of the candidate, whatever its y. The third term is the ANCHOR reach
        # -- the widest committed via plus half a track -- because a twin is
        # decided by whether that via touches this route's track start.
        window = max(d / 2.0 + self._max_drill / 2.0 + self._h2h,
                     s / 2.0 + self._max_size / 2.0 + self._clearance,
                     self._max_size / 2.0 + tw / 2.0)
        lo = bisect.bisect_left(self._xs, x - window)
        hi = bisect.bisect_right(self._xs, x + window)
        best = None
        for (ox, oy, os_, od, onet, obulges) in self._rows[lo:hi]:
            dist = math.hypot(ox - x, oy - y)
            if onet == net_id and via_anchors_route(ox, oy, os_, (x, y), tw):
                return 'twin', (ox, oy, os_, od)
            if dist <= self._tol:
                return 'conflict', ("two nets would share one hole", ox, oy)
            need = d / 2.0 + od / 2.0 + self._h2h
            if dist < need - tol:
                if best is None or dist < best[0]:
                    best = (dist, "drill hole-to-hole vs this run's own via",
                            ox, oy)
                continue
            if (bulges or obulges) and onet != net_id:
                ring = s / 2.0 + os_ / 2.0 + self._clearance
                if dist < ring - tol and (best is None or dist < best[0]):
                    best = (dist, "via ring vs this run's own via (one held "
                            "at the fab floor bulges past its pad)", ox, oy)
        if best is not None:
            return 'conflict', (best[1], best[2], best[3])
        return 'clear', None


def thin_drill_to_clear(drill, floors, rung, clears):
    """The second rung ``manage_vias`` never had (#620).

    A refusal there DROPS the escape -- there is no re-sweep -- so a spacing
    rule that can only refuse turns escaped balls into failed nets. Before
    refusing, descend the fab ladder's drill floors: a thinner drill inside an
    unchanged ring is more manufacturable in every dimension but the drill, so
    what is being spent is fab tier, which is what ``warn_fab_escalation``
    exists to disclose.

    ``clears(candidate_drill)`` is the caller's predicate. Returns the largest
    drill that clears, or ``None`` if no rung does.

    **A ``--fab-overrides`` run has no ladder to descend.** ``fab_floor_ladder``
    collapses to ONE hard rung when an override file is supplied, by design:
    the file states the user's exact fab limits, so there is no deeper tier to
    escalate into. Such a run refuses instead -- the honest answer to a declared
    fab that cannot drill these holes at this pitch. It is also why the
    contributor who first built this fix measured it as pure loss: their arm
    raised ``via_drill`` to 0.35 through an override file, which both makes the
    floor unmeetable at 0.5 mm pitch AND removes every rung that could rescue
    it.
    """
    cands = sorted({f['via_drill'] for f in floors[rung:]
                    if f['via_drill'] < drill - 1e-9}, reverse=True)
    for cand in cands:
        if clears(cand):
            return cand
    return None
