"""
DRC Checker - Find overlapping tracks and vias between different nets.
"""
from __future__ import annotations

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['placement', 'routing', 'combined'], 'kind': 'conditional'}

import sys
import argparse
import functools
import math
import fnmatch
import os
import re
import types
import numpy as np
from collections import defaultdict, namedtuple
from typing import List, Tuple, Set, Optional, Dict, Any
from kicad_parser import parse_kicad_pcb, pad_on_layer, pad_is_bare_hole, Segment, Via, Pad, PCBData
from geometry_utils import (
    point_to_segment_distance,
    closest_point_on_segment,
    pad_copper_core as _pad_copper_core,
    pad_corner_radius,
    segment_to_segment_closest_points,
    segment_to_segment_distance as _seg_seg_dist_coords,
    segments_intersect as _segments_cross,
    via_on_layer,
    via_copper_layers,
)
from net_queries import expand_pad_layers


# A grading tolerance is a FRACTION of the clearance (--clearance-margin), which
# collapses to exactly 0.0 when the caller grades at margin 0 -- the honest
# setting, and the one the perturbed-corpus runs grade at. At 0.0 the comparison
# `overlap > tolerance` then fires on double-precision residue: two pads at
# exactly their required distance compute an overlap of ~1e-16mm through the
# hypot/sqrt path and get reported as a violation that no geometry contains
# (measured, run 7: three phantom flags on a board whose real count was 0).
#
# So the fraction gets an absolute floor. 1e-9mm is a picometre: three orders of
# magnitude below KiCad's own 1nm file resolution, so it can never hide real
# geometry, and many orders above the residue it exists to absorb.
FP_EPS_MM = 1e-9

# #1594: KiCad's own clearance tolerance is ABSOLUTE -- 500 nm on every pair
# (net_queries.KICAD_DRC_EPSILON_MM) -- so no fraction equals it on a board
# with two classes (5% is 25 um at a 0.5 mm class and 10 um at 0.2 mm). An
# absolute margin (`--clearance-margin-mm`, run_drc's `clearance_margin_mm`)
# replaces the fraction for every clearance grade of one run; at
# KICAD_DRC_EPSILON_MM one setting grades as KiCad does on every class. The
# 5% fractional default stays for what it is documented to do. A CONTEXT
# variable, set for the duration of one run_drc call: a run in another thread
# (kicad_drc_compare grades boards under a ThreadPoolExecutor) never sees it.
import contextvars
from net_queries import KICAD_DRC_EPSILON_MM

_ABS_MARGIN_MM = contextvars.ContextVar('check_drc_abs_margin_mm', default=None)


def _grade_tol(clearance: float, clearance_margin: float) -> float:
    """The grading tolerance, floored above float residue: the run's absolute
    margin when one is set (#1594), else the fraction of the clearance."""
    a = _ABS_MARGIN_MM.get()
    if a is not None:
        return max(a, FP_EPS_MM)
    return max(clearance * clearance_margin, FP_EPS_MM)


def copper_width(seg) -> float:
    """The width of a segment's COPPER, what a clearance is measured from
    (#1952). A track's is its width. A graphic's is its stroke as drawn: a
    filled shape drawn at stroke 0 is parsed with its perimeter at the track
    width (`Segment.width`), so the obstacle map has something to stamp, and
    measuring that would put copper 0.15 mm outside the shape that KiCad does
    not see. Its interior is graded on its own (`filled_graphic_shapes`)."""
    if getattr(seg, 'graphic', False):
        dw = getattr(seg, 'drawn', None)            # a posed GraphicStroke
        if dw is None:
            dw = getattr(seg, 'drawn_width', None)
        if dw is not None:
            return dw
    return seg.width or 0.0


# #1803: the clearance shortfalls a run ACCEPTED that KiCad reports -- above
# its absolute 500 nm and at or under the run's tolerance. Not graded, not
# returned: counted, so a clean verdict says what it let through. A context
# variable like _ABS_MARGIN_MM, set by run_drc only when its caller asks
# (`within_margin=`), so a grade in another thread, and every check called
# outside run_drc, is untouched.
_WITHIN_MARGIN = contextvars.ContextVar('check_drc_within_margin', default=None)


def _within_margin(overlap: float, tolerance: float) -> float:
    """A pair check's overlap for its NO-violation return: the shortfall
    itself when a run is counting (#1803) and it lies in KiCad's band
    (KICAD_DRC_EPSILON_MM, tolerance], else 0.0 as before. Only run_drc's
    graded pair sites read it, after their own waivers."""
    if overlap > KICAD_DRC_EPSILON_MM and _WITHIN_MARGIN.get() is not None:
        return overlap
    return 0.0


def _note_within_margin(pcb_data, net1: int, net2: int, overlap: float) -> None:
    """Count one accepted shortfall into the run's record (#1803): how many,
    and the largest with the two nets it lies between."""
    rec = _WITHIN_MARGIN.get()
    if rec is None or overlap <= 0.0:
        return
    rec['count'] = rec.get('count', 0) + 1
    if overlap > rec.get('max_mm', 0.0):
        def _nm(n):
            net = pcb_data.nets.get(n)
            return net.name if net else f"net_{n}"
        rec['max_mm'] = overlap
        rec['max_nets'] = sorted((_nm(net1), _nm(net2)))

import routing_defaults as defaults


# Per-run memo for expand_pad_layers. Within one run_drc call routing_layers is a
# single fixed list, and pads share a handful of distinct layer-sets (['F.Cu'],
# ['*.Cu'], ...), yet expand_pad_layers is called once per pad per check (tens of
# thousands of times). Caching by the pad's layer tuple collapses that to a few
# real computations. Identical results -- the expansion is a pure function of
# (pad_layers, routing_layers). The cache is keyed on the routing_layers object
# identity; a new run passes a new list, which clears the cache. We hold a
# reference to that list so its id() can't be recycled while the cache is live.
_EXPAND_CACHE: Dict[tuple, List[str]] = {}
_EXPAND_ROUTING = None

# Same-net endpoints closer than this are treated as a COINCIDENT (clean) joint;
# a larger gap that is still within cap-overlap is a fragile soft joint (#soft-joint).
# ~10um is above grid-quantization noise (~8um) so a snapped junction is not flagged.
# Single source of truth lives in routing_constants; kept under the old private
# name here for internal use.
from routing_constants import SOFT_JOINT_MIN_GAP as _SOFT_JOINT_MIN_GAP

# The one endpoint-coincidence radius (same value everywhere: 0.02mm / 20um).
from connectivity import (COINCIDENCE_TOL, endpoint_reaches_pad, ends_on_the_other,
                          strict_joint_roots, span_endpoint_degree,
                          endpoint_reaches_via)


def pad_copper_layers(pad, board_copper) -> set:
    """The set of real copper layers a pad's copper occupies.

    KiCad writes two wildcards a pad's `layers` list can carry: ``*.Cu`` (every
    copper layer -- a through-hole barrel) and ``F&B.Cu`` (front and back only).
    #697 lifted this out of ``run_drc`` so the PLACEMENT side
    (placement/legality.py) resolves layer scope from the same function rather
    than a hand-mirrored copy.

    It now DELEGATES to ``expand_pad_layers`` rather than re-implementing the
    expansion. It originally forked because that function passed ``F&B.Cu``
    through verbatim; #722 fixed it there instead, which is the right place --
    ``expand_pad_layers`` is what check_connected and the ROUTER scope pads
    with, so the fork left the authority and the router wrong while curing only
    the clearance paths. Two spellings of one expansion is the defect class
    #695/#722 are about; this is the set-returning adapter, not a second answer.
    """
    return set(expand_pad_layers(list(getattr(pad, 'layers', None) or []),
                                 list(board_copper)))


def pads_shared_layer_clearance(eff: float, layer_rules, layers_a, layers_b=None):
    """KiCad's per-layer (.kicad_dru) clearance for two items that meet on their
    SHARED copper layers, with REPLACE semantics (#498).

    A custom rule REPLACES the net/class-resolved value on its layer rather than
    raising it, so: every shared layer ruled -> max(rule values); only some
    ruled -> max(eff, rule values); none ruled -> eff unchanged. TH geometry is
    identical on every layer, so the max over shared layers is exact.

    Returns `eff` untouched when there are no rules -- the strict no-op that
    makes this free for boards without a .kicad_dru (i.e. almost all of them).
    """
    if not layer_rules:
        return eff
    shared = set(layers_a)
    if layers_b is not None:
        shared &= set(layers_b)
    vals = [layer_rules[l] for l in shared if l in layer_rules]
    if not vals:
        return eff
    if all(l in layer_rules for l in shared):
        return max(vals)        # every shared layer ruled: rules replace
    return max([eff] + vals)


#: a pair of tracks' rule types, as `PairRuleChannels.pair` takes them
_TRACK_TRACK = (('track', None), ('track', None))


def _seg_rule_type(seg) -> str:
    """What a `.kicad_dru` rule's `Type` reads for a segment: a footprint's
    or the board's copper graphic is a `Graphic` to KiCad, never a `Track`
    (#1931; `design_rules.DesignRules.track_item` types it the same way)."""
    return 'graphic' if getattr(seg, 'graphic', False) else 'track'


def _grouped_types(types, groups_a, groups_b):
    """`types` ((type_a, pad_type_a), (type_b, pad_type_b)) with each item's
    KiCad groups (`kicad_parser.copper_groups_of`) as a third member, for the
    scoped channel's memberOfGroup() rules; `types` itself when neither item
    is a member of a group, so a board with no grouped copper prices every
    pair as before."""
    if not groups_a and not groups_b:
        return types
    (ta, pta), (tb, ptb) = types
    return ((ta, pta, frozenset(groups_a)), (tb, ptb, frozenset(groups_b)))


def _track_track(types) -> bool:
    """Are both items of `types` tracks (`_TRACK_TRACK`, or the same with
    their groups, `_grouped_types`)?"""
    return types is _TRACK_TRACK or (
        types is not None and all(t[0] == 'track' and t[1] is None for t in types))


def _seg_pair_types(a, b):
    """Two segments' rule types for `PairRuleChannels.pair`; the shared
    `_TRACK_TRACK` when both are tracks, which a track rule (#735) tests by
    identity."""
    if not (getattr(a, 'graphic', False) or getattr(b, 'graphic', False)):
        return _TRACK_TRACK
    return ((_seg_rule_type(a), None), (_seg_rule_type(b), None))


class PairRuleChannels:
    """The two pair-exact clearance channels this grader applies beyond the
    net-class and per-layer maps, as ONE object that `run_drc` and the
    placement side's `PadClearanceModel` both build with `for_board` and
    price through `pair`, so the grader and the placement gate cannot drift
    (#1575; #697 calls `pad_copper_layers` / `pads_shared_layer_clearance` for
    the same reason):

    - the `.kicad_dru` clearance rules scoped by net class, item type or net
      name (#1491, `kicad_dru.ScopedClearanceRules`): the rule binding two
      items REPLACES their class value, and only a layer rule LATER in the
      file replaces it in turn (KiCad's last match);
    - the rule binding a diff pair's P against its own N: a `.kicad_dru`
      coupled-pair rule (#1293, `AB.isCoupledDiffPair()`) or the net class's
      implicit "(diff pair)" rule (#1542, `diff_pair_gap` below the class
      clearance), resolved by `DesignRules.coupled_pair_clearance` per item
      types and layer, at KiCad's value. It replaces whatever the steps above
      gave, where it is the rule KiCad applies (#1526: a scoped rule later in
      the file wins over it there, and the resolver says so).

    A pad / footprint `(clearance ...)` override still replaces all of it,
    and stays with the caller (`design_rules.override_clearance`), which
    holds the pads. `live` is False on a board with neither channel."""

    def __init__(self, scoped=None, coupled_dr=None, coupled_nets=()):
        self.scoped = scoped
        self.coupled_dr = coupled_dr
        # the nets whose MatchDpSuffix partner exists on the board
        self.coupled_nets = frozenset(coupled_nets or ())
        self._coupled_cache: Dict[tuple, Optional[tuple]] = {}
        self._custom_names = (frozenset(r.name for r in coupled_dr.rules)
                              if coupled_dr is not None else frozenset())

    @classmethod
    def for_board(cls, pcb_data, pcb_file, board_copper):
        """(channels, {channel: the exception that kept it unread}). The
        coupled channel is read when the board has a sibling `.kicad_dru` or
        `.kicad_pro` and something in it can bind a P against its N; the
        scoped one when the `.kicad_dru` holds such a rule."""
        errors: Dict[str, Exception] = {}
        coupled_dr, coupled_nets = None, frozenset()
        stem = os.path.splitext(pcb_file)[0] if pcb_file else ''
        if stem and (os.path.isfile(stem + '.kicad_dru')
                     or os.path.isfile(stem + '.kicad_pro')):
            try:
                from design_rules import DesignRules, match_dp_suffix
                cdr = DesignRules.from_project(pcb_data, pcb_file,
                                               copper_layers=board_copper)
                if cdr.has_coupled_rules() or cdr.has_pair_gap_classes():
                    by_name = {n.name: nid for nid, n in pcb_data.nets.items() if n.name}
                    coupled_nets = frozenset(
                        nid for nm, nid in by_name.items()
                        if match_dp_suffix(nm)[0] and match_dp_suffix(nm)[1] in by_name)
                    coupled_dr = cdr
            except Exception as e:                               # noqa: BLE001
                errors['coupled'] = e
        scoped = None
        if pcb_file:
            try:
                from kicad_dru import ScopedClearanceRules
                scoped = ScopedClearanceRules.for_board(pcb_data, pcb_file,
                                                        copper_layers=board_copper)
            except Exception as e:                               # noqa: BLE001
                errors['scoped'] = e
        return cls(scoped, coupled_dr, coupled_nets), errors

    @property
    def live(self) -> bool:
        """Can either channel bind any pair on this board?"""
        return self.scoped is not None or (self.coupled_dr is not None
                                           and bool(self.coupled_nets))

    def net_key(self, net_id: int):
        """What a net is to both channels: two pairs of items whose nets have
        the same keys (and the same types, pad types, layers and class value)
        get the same answer from `pair`. The scoped signature, and the net
        itself only when it has a diff-pair partner."""
        return (None if self.scoped is None else self.scoped.net_signature(net_id),
                net_id if net_id in self.coupled_nets else None)

    def pair_rules(self, base: float, layer_map, net_a: int, net_b: int,
                   types=None):
        """(the pair's value before the layer rules, the layer rules that
        still replace it, the scoped rule that set the value or None): the
        class value `base` and every layer rule, or -- where a scoped rule
        binds the two items (`types` = ((type_a, pad_type_a), (type_b,
        pad_type_b)), each with a third member, the item's KiCad groups, for
        a track or a via that is a member of one: `_grouped_types`) -- that
        rule's value and only the layer rules after it, by
        `ScopedClearanceRules.resolve_pair`."""
        if self.scoped is not None and types is not None and net_a != net_b:
            (ta, pta, *ga), (tb, ptb, *gb) = types
            if ga or gb:
                return self.scoped.resolve_pair_with_rule(
                    net_a, ta, net_b, tb, pta, ptb, base, layer_map,
                    groups_a=ga[0] if ga else frozenset(),
                    groups_b=gb[0] if gb else frozenset())
            return self.scoped.resolve_pair_with_rule(net_a, ta, net_b, tb,
                                                      pta, ptb, base, layer_map)
        return base, layer_map, None

    def coupled_rule(self, net_a: int, net_b: int, type_a: str, type_b: str,
                     layers):
        """(KiCad's clearance, the rule's name, is it the class's implicit
        "(diff pair)" rule) for a P/N pair of items when a coupled-pair rule
        sets it on every layer in `layers` (the max over them), else None."""
        if (self.coupled_dr is None or net_a == net_b or net_a not in self.coupled_nets
                or net_b not in self.coupled_nets):
            return None
        key = (net_a, net_b, type_a, type_b, tuple(layers))
        if key not in self._coupled_cache:
            best = None
            for l in key[4]:
                c = self.coupled_dr.coupled_pair_clearance(net_a, net_b, l, (type_a, type_b))
                if c is None:
                    best = None
                    break
                if best is None or c.kicad_min > best.kicad_min:
                    best = c
            self._coupled_cache[key] = (
                None if best is None else
                (best.kicad_min, best.min_rule, best.min_rule not in self._custom_names))
        return self._coupled_cache[key]

    def coupled(self, net_a: int, net_b: int, type_a: str, type_b: str, layers):
        """`coupled_rule`'s clearance alone, or None."""
        c = self.coupled_rule(net_a, net_b, type_a, type_b, layers)
        return None if c is None else c[0]

    def pair(self, base: float, layer_map, net_a: int, type_a, pad_type_a,
             layers_a, net_b: int, type_b, pad_type_b, layers_b,
             layer: Optional[str] = None, class_ceiling: Optional[float] = None,
             groups_a=frozenset(), groups_b=frozenset()):
        """(value, source) for two items, before a pad override: the class
        value `base`, replaced by a binding scoped rule, then by the layer
        rules standing after it -- on `layer`, else over the two items'
        shared copper (`layers_b` None: `layers_a`'s own) -- then by the rule
        binding a P against its N, judged on `layer` or else `layers_a`.

        The source is None where `base` stands, else "rule '<name>'",
        'layer rule' or "netclass '<class>' (diff pair)". A type of None skips
        both channels (an item KiCad types otherwise, e.g. graphic copper).
        `class_ceiling` (#768) caps the implicit diff-pair value, a net class
        value, at a --clearance the output project's classes are clamped to:
        the clamped class carries it only below the ceiling."""
        eff, lm, rule = self.pair_rules(
            base, layer_map, net_a, net_b,
            _grouped_types(((type_a, pad_type_a), (type_b, pad_type_b)), groups_a, groups_b)
            if type_a is not None and type_b is not None else None)
        src = None if rule is None else f"rule '{rule}'"
        if lm:
            from kicad_dru import apply_layer_rules
            v = apply_layer_rules(eff, lm, layer=layer,
                                  pad_layers=((layers_a, layers_b)
                                              if layer is None else None))
            if v != eff:
                eff, src = v, 'layer rule'
                # #1897: a scoped rule with a (layer ...) clause, by name
                named = getattr(lm, 'names', None)
                if named:
                    at = ([layer] if layer is not None else
                          sorted(set(layers_a) & set(layers_b if layers_b is not None
                                                     else layers_a)))
                    hit = [named[l] for l in at if l in named and lm.get(l) == v]
                    if hit:
                        src = f"rule '{hit[0]}'"
        if type_a is not None and type_b is not None:
            c = self.coupled_rule(net_a, net_b, type_a, type_b,
                                  (layer,) if layer is not None else layers_a)
            if c is not None:
                v, name, implicit = c
                if implicit and class_ceiling is not None and v > class_ceiling:
                    v = class_ceiling
                eff, src = v, (name if implicit else f"rule '{name}'")
        return eff, src


def _expand_cu(pad_layers: List[str], routing_layers: List[str]) -> List[str]:
    """Memoized expand_pad_layers for the duration of one run_drc call."""
    global _EXPAND_ROUTING
    if routing_layers is not _EXPAND_ROUTING:
        _EXPAND_CACHE.clear()
        _EXPAND_ROUTING = routing_layers
    key = tuple(pad_layers)
    cached = _EXPAND_CACHE.get(key)
    if cached is None:
        cached = expand_pad_layers(pad_layers, routing_layers)
        _EXPAND_CACHE[key] = cached
    return cached


class SpatialIndex:
    """Grid-based spatial index for fast proximity queries.

    Why a query finds every pair (#1838): a segment is indexed in EVERY cell
    its centreline touches, a pad in every cell its copper box spans, a via
    in its centre's cell, and every query reads the cells its own item is in
    plus the eight around each. Two points less than one cell apart lie in
    the same or adjacent cells, so a pair is found whenever its reach -- the
    clearance plus what each item's copper adds to its indexed shape (a
    track's half-width, a via's radius, nothing for a pad) -- is under the
    cell size. `reach_cell_size` sizes the cell from that reach."""

    #: The cell size when nothing on the board reaches further (mm)
    DEFAULT_CELL = 2.0

    def __init__(self, cell_size: float = DEFAULT_CELL, reach: Optional[float] = None):
        """Initialize with given cell size in mm. ``reach`` (at most the cell
        size, the default) is the furthest two items' indexed shapes stand
        apart when they are a pair to check; `get_nearby_segments` leaves out
        a segment past it."""
        self.cell_size = cell_size
        self.inv_cell_size = 1.0 / cell_size
        self.reach = cell_size if reach is None else min(cell_size, reach)
        # Dict[layer][cell_key] -> list of (object, net_id)
        self.cells_by_layer: Dict[str, Dict[Tuple[int, int], List[Tuple[Any, int]]]] = defaultdict(lambda: defaultdict(list))
        # For objects that span all layers (vias)
        self.all_layer_cells: Dict[Tuple[int, int], List[Tuple[Any, int]]] = defaultdict(list)

    @staticmethod
    def pair_reach(max_clearance: float, max_track_width: float,
                   max_via_size: float) -> float:
        """#1838: how far apart two items' indexed shapes can stand and still
        be a pair to check: the largest clearance plus the largest track
        width or via diameter (two half-widths, a radius and a half-width, or
        two radii), with a margin for rounding."""
        reach = (max_clearance or 0.0) + max(max_track_width or 0.0, max_via_size or 0.0)
        return reach * 1.01 + 1e-6

    @classmethod
    def reach_cell_size(cls, max_clearance: float, max_track_width: float,
                        max_via_size: float) -> float:
        """#1838: a cell larger than any pair's reach (`pair_reach`), so the
        one-cell neighbourhood every query reads is enough: the default
        unless that reach exceeds it."""
        return max(cls.DEFAULT_CELL, cls.pair_reach(max_clearance, max_track_width,
                                                    max_via_size))

    def _get_cell(self, x: float, y: float) -> Tuple[int, int]:
        """Get cell coordinates for a point (floor, so every cell has the
        same width on both sides of 0)."""
        return (math.floor(x * self.inv_cell_size), math.floor(y * self.inv_cell_size))

    def _get_segment_cells(self, seg: Segment) -> Set[Tuple[int, int]]:
        """Every cell the segment's centreline touches, exactly (#1838): per
        column of cells, the span of y the line has there. Sampling the line
        every half cell could step over a corner the line clips."""
        x1, y1 = seg.start_x, seg.start_y
        x2, y2 = seg.end_x, seg.end_y
        if x2 < x1:
            x1, y1, x2, y2 = x2, y2, x1, y1
        c, inv = self.cell_size, self.inv_cell_size
        dx = x2 - x1
        cells = set()
        for cx in range(math.floor(x1 * inv), math.floor(x2 * inv) + 1):
            xa, xb = max(x1, cx * c), min(x2, (cx + 1) * c)
            if dx > 0:
                ya = y1 + (y2 - y1) * (xa - x1) / dx
                yb = y1 + (y2 - y1) * (xb - x1) / dx
            else:
                ya, yb = y1, y2
            for cy in range(math.floor(min(ya, yb) * inv), math.floor(max(ya, yb) * inv) + 1):
                cells.add((cx, cy))
        return cells

    def add_segment(self, seg: Segment, net_id: int):
        """Add a segment to the index."""
        cells = self._get_segment_cells(seg)
        layer_cells = self.cells_by_layer[seg.layer]
        for cell in cells:
            layer_cells[cell].append((seg, net_id))

    def add_via(self, via: Via, net_id: int):
        """Add a via to the index (spans all layers)."""
        cell = self._get_cell(via.x, via.y)
        self.all_layer_cells[cell].append((via, net_id))

    @staticmethod
    def _pad_half_extents(pad: Pad) -> Tuple[float, float]:
        """Axis-aligned half-extents of the pad's REAL copper. A rotated pad's
        corners protrude past the unrotated size_x/size_y bbox (a long pad at
        30 deg bulges by up to half its length), and a custom pad's polygons can
        extend past the anchor size -- under-indexing either lets copper sit in
        cells the broad phase never registered, so a real violation is missed
        (false clean)."""
        half_x = pad.size_x / 2
        half_y = pad.size_y / 2
        rr = getattr(pad, 'rect_rotation', 0.0) or 0.0
        if rr:
            rad = math.radians(rr)
            c, s = abs(math.cos(rad)), abs(math.sin(rad))
            half_x, half_y = half_x * c + half_y * s, half_x * s + half_y * c
        # pad.polygons are ABSOLUTE board coordinates (the exact checks feed
        # board-space query points straight into _point_to_polys_distance) --
        # measure their extent from the pad centre. Treating them as pad-local
        # offsets gave ~board-sized half-extents and indexed every custom pad
        # into every cell (sofle_pico: 266 custom pads -> a 40-minute grade).
        for poly in (getattr(pad, 'polygons', None) or []):
            for px, py in poly:
                half_x = max(half_x, abs(px - pad.global_x))
                half_y = max(half_y, abs(py - pad.global_y))
        return half_x, half_y

    def add_pad(self, pad: Pad, net_id: int, expanded_layers: List[str]):
        """Add a pad to the index."""
        # Pad covers a rectangular area (rotation/polygon-aware)
        half_x, half_y = self._pad_half_extents(pad)
        min_cell = self._get_cell(pad.global_x - half_x, pad.global_y - half_y)
        max_cell = self._get_cell(pad.global_x + half_x, pad.global_y + half_y)

        for layer in expanded_layers:
            if not layer.endswith('.Cu'):
                continue
            layer_cells = self.cells_by_layer[layer]
            for cx in range(min_cell[0], max_cell[0] + 1):
                for cy in range(min_cell[1], max_cell[1] + 1):
                    layer_cells[(cx, cy)].append((pad, net_id))

    def get_nearby_segments(self, seg: Segment) -> List[Tuple[Segment, int]]:
        """Get segments that might be near the given segment (same layer):
        those in the cells it touches and the eight around each (#1838: the
        cells it touches alone parted two tracks either side of a cell line,
        however close). A segment whose box stands `reach` or more off the
        query's box is out of every pair's reach and is left out."""
        layer_cells = self.cells_by_layer[seg.layer]
        c = self.reach
        x0, x1 = min(seg.start_x, seg.end_x) - c, max(seg.start_x, seg.end_x) + c
        y0, y1 = min(seg.start_y, seg.end_y) - c, max(seg.start_y, seg.end_y) + c
        seen = set()
        result = []
        for cx, cy in self._get_segment_cells(seg):
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for obj, net_id in layer_cells.get((cx + dx, cy + dy), []):
                        if id(obj) in seen or not isinstance(obj, Segment):
                            continue
                        seen.add(id(obj))
                        if (max(obj.start_x, obj.end_x) <= x0 or min(obj.start_x, obj.end_x) >= x1
                                or max(obj.start_y, obj.end_y) <= y0
                                or min(obj.start_y, obj.end_y) >= y1):
                            continue
                        result.append((obj, net_id))
        return result

    def get_nearby_for_via(self, via: Via, layer: str) -> List[Tuple[Any, int]]:
        """Get objects near a via on a specific layer."""
        cell = self._get_cell(via.x, via.y)
        # Check neighboring cells too (via has size)
        result = []
        seen = set()
        layer_cells = self.cells_by_layer[layer]
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                neighbor = (cell[0] + dx, cell[1] + dy)
                for obj, net_id in layer_cells.get(neighbor, []):
                    if id(obj) not in seen:
                        seen.add(id(obj))
                        result.append((obj, net_id))
        return result

    def get_nearby_vias(self, via: Via) -> List[Tuple[Via, int]]:
        """Get vias near the given via."""
        cell = self._get_cell(via.x, via.y)
        result = []
        seen = set()
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                neighbor = (cell[0] + dx, cell[1] + dy)
                for obj, net_id in self.all_layer_cells.get(neighbor, []):
                    if isinstance(obj, Via) and id(obj) not in seen:
                        seen.add(id(obj))
                        result.append((obj, net_id))
        return result

    def get_nearby_pads(self, x: float, y: float, layer: str) -> List[Tuple[Pad, int]]:
        """Get pads near a point on a specific layer."""
        cell = self._get_cell(x, y)
        result = []
        seen = set()
        layer_cells = self.cells_by_layer[layer]
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                neighbor = (cell[0] + dx, cell[1] + dy)
                for obj, net_id in layer_cells.get(neighbor, []):
                    if isinstance(obj, Pad) and id(obj) not in seen:
                        seen.add(id(obj))
                        result.append((obj, net_id))
        return result

    def get_nearby_pads_for_pad(self, pad: "Pad", layer: str) -> List[Tuple["Pad", int]]:
        """Get pads near another pad on a layer. Unlike get_nearby_pads (which
        keys off a single point), this scans every cell the query pad spans plus
        a one-cell margin, so a large pad does not miss a neighbour sitting near
        its edge rather than its center (pad-pad check, #234)."""
        half_x, half_y = self._pad_half_extents(pad)
        min_cell = self._get_cell(pad.global_x - half_x, pad.global_y - half_y)
        max_cell = self._get_cell(pad.global_x + half_x, pad.global_y + half_y)
        layer_cells = self.cells_by_layer[layer]
        seen = set()
        result = []
        for cx in range(min_cell[0] - 1, max_cell[0] + 2):
            for cy in range(min_cell[1] - 1, max_cell[1] + 2):
                for obj, net_id in layer_cells.get((cx, cy), []):
                    if isinstance(obj, Pad) and id(obj) not in seen:
                        seen.add(id(obj))
                        result.append((obj, net_id))
        return result

    def get_nearby_pads_for_segment(self, seg: Segment) -> List[Tuple[Pad, int]]:
        """Get pads near ANY point of a segment (its layer), not just its
        endpoints. The pad-segment check used to query around the two endpoints
        only, so a long straight segment grazing a pad mid-run (a few mm from
        both ends) never saw that pad as a candidate -- a missed violation
        (false clean)."""
        layer_cells = self.cells_by_layer[seg.layer]
        seen = set()
        result = []
        for (cx, cy) in self._get_segment_cells(seg):
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for obj, net_id in layer_cells.get((cx + dx, cy + dy), []):
                        if isinstance(obj, Pad) and id(obj) not in seen:
                            seen.add(id(obj))
                            result.append((obj, net_id))
        return result


def matches_any_pattern(name: str, patterns: List[str]) -> bool:
    """Check if a net name matches any of the given patterns (fnmatch style)."""
    for pattern in patterns:
        if fnmatch.fnmatchcase(name, pattern):
            return True
    return False


def segment_to_segment_distance(seg1: Segment, seg2: Segment) -> float:
    """Calculate minimum distance between two segments."""
    dist, _, _ = segment_to_segment_closest_points(seg1, seg2)
    return dist


def segments_cross(seg1: Segment, seg2: Segment, tolerance: float = 0.001,
                   touching: bool = False) -> Tuple[bool, Optional[Tuple[float, float]]]:
    """Check if two segments on the same layer cross each other.

    Returns (True, intersection_point) if they cross, (False, None) otherwise.
    Segments that share an endpoint are not considered crossing, which is what
    a net's own bend needs. `touching` counts an end of either segment on the
    other (or a shared end), for two DIFFERENT nets: a track running through
    the bend of another net's track meets each of its two segments only at
    that end, and KiCad's tracks_crossing counts ends (#1684).
    """
    if seg1.layer != seg2.layer:
        return False, None

    x1, y1 = seg1.start_x, seg1.start_y
    x2, y2 = seg1.end_x, seg1.end_y
    x3, y3 = seg2.start_x, seg2.start_y
    x4, y4 = seg2.end_x, seg2.end_y

    # Check if segments share an endpoint (not a crossing)
    def points_equal(ax, ay, bx, by):
        return abs(ax - bx) < tolerance and abs(ay - by) < tolerance

    if not touching and (points_equal(x1, y1, x3, y3) or points_equal(x1, y1, x4, y4) or
                         points_equal(x2, y2, x3, y3) or points_equal(x2, y2, x4, y4)):
        return False, None

    # Direction vectors
    dx1, dy1 = x2 - x1, y2 - y1
    dx2, dy2 = x4 - x3, y4 - y3

    # Cross product of direction vectors
    cross = dx1 * dy2 - dy1 * dx2

    if abs(cross) < 1e-10:
        # Parallel segments - no crossing
        return False, None

    # Solve for parameters t and u where:
    # (x1, y1) + t * (dx1, dy1) = (x3, y3) + u * (dx2, dy2)
    dx3, dy3 = x3 - x1, y3 - y1
    t = (dx3 * dy2 - dy3 * dx2) / cross
    u = (dx3 * dy1 - dy3 * dx1) / cross

    if touching:
        eps_t = tolerance / math.hypot(dx1, dy1)
        eps_u = tolerance / math.hypot(dx2, dy2)
        if -eps_t <= t <= 1 + eps_t and -eps_u <= u <= 1 + eps_u:
            return True, (x1 + t * dx1, y1 + t * dy1)
        return False, None

    # Check if intersection is within both segments (exclusive of endpoints)
    eps = 0.001  # Small margin to exclude near-endpoint intersections
    if eps < t < 1 - eps and eps < u < 1 - eps:
        # Calculate intersection point
        ix = x1 + t * dx1
        iy = y1 + t * dy1
        return True, (ix, iy)

    return False, None


def check_segment_overlap(seg1: Segment, seg2: Segment, clearance: float, clearance_margin: float = 0.05):
    """Check if two segments on the same layer violate clearance.

    Args:
        clearance_margin: Fraction of clearance to use as tolerance (default 0.05 = 5%).
                         Violations smaller than clearance * clearance_margin are ignored.

    Returns:
        (has_violation, overlap, closest_pt1, closest_pt2)
    """
    if seg1.layer != seg2.layer:
        return False, 0.0, None, None

    # Required distance is half-widths plus clearance
    required_dist = copper_width(seg1) / 2 + copper_width(seg2) / 2 + clearance
    actual_dist, pt1, pt2 = segment_to_segment_closest_points(seg1, seg2)
    overlap = required_dist - actual_dist

    # Use clearance-based tolerance (5% of clearance by default)
    tolerance = _grade_tol(clearance, clearance_margin)
    if overlap > tolerance:
        return True, overlap, pt1, pt2
    return False, _within_margin(overlap, tolerance), None, None


def check_via_segment_overlap(via: Via, seg: Segment, clearance: float, clearance_margin: float = 0.05) -> Tuple[bool, float]:
    """Check if a via overlaps with a segment on any common layer.

    Args:
        clearance_margin: Fraction of clearance to use as tolerance (default 0.05 = 5%).
    """
    # A through via is on ALL copper layers; a blind/buried/micro via only on the
    # layers between its end layers (an F.Cu->In1.Cu microvia is not on In2..B.Cu).
    if not seg.layer.endswith('.Cu'):
        return False, 0.0
    if not via_on_layer(via, seg.layer):
        return False, 0.0

    required_dist = via.size / 2 + copper_width(seg) / 2 + clearance
    actual_dist = point_to_segment_distance(via.x, via.y,
                                            seg.start_x, seg.start_y,
                                            seg.end_x, seg.end_y)
    overlap = required_dist - actual_dist

    tolerance = _grade_tol(clearance, clearance_margin)
    if overlap > tolerance:
        return True, overlap
    return False, _within_margin(overlap, tolerance)


def check_via_via_overlap(via1: Via, via2: Via, clearance: float, clearance_margin: float = 0.05) -> Tuple[bool, float]:
    """Check if two vias overlap.

    Args:
        clearance_margin: Fraction of clearance to use as tolerance (default 0.05 = 5%).
    """
    # All vias are through-hole, so they always potentially conflict
    required_dist = via1.size / 2 + via2.size / 2 + clearance
    actual_dist = math.sqrt((via1.x - via2.x)**2 + (via1.y - via2.y)**2)
    overlap = required_dist - actual_dist

    tolerance = _grade_tol(clearance, clearance_margin)
    if overlap > tolerance:
        return True, overlap
    return False, _within_margin(overlap, tolerance)


def point_to_rect_distance(px: float, py: float, cx: float, cy: float,
                           half_x: float, half_y: float,
                           corner_radius: float = 0.0) -> float:
    """Calculate distance from a point to an axis-aligned rectangle with optional rounded corners.

    Args:
        px, py: Point coordinates
        cx, cy: Rectangle center coordinates
        half_x, half_y: Rectangle half-widths
        corner_radius: Radius of rounded corners (0 for sharp corners)

    Returns:
        Distance from point to rectangle edge (0 if point is inside)
    """
    # Position relative to rectangle center
    rel_x = abs(px - cx)
    rel_y = abs(py - cy)

    if corner_radius > 0:
        # Inner rectangle bounds (where corners start)
        inner_half_x = half_x - corner_radius
        inner_half_y = half_y - corner_radius

        # Check if point is in a corner region
        if rel_x > inner_half_x and rel_y > inner_half_y:
            # Distance to corner arc center
            dx = rel_x - inner_half_x
            dy = rel_y - inner_half_y
            dist_to_corner_center = math.sqrt(dx * dx + dy * dy)
            # Distance to arc edge (negative if inside)
            return max(0, dist_to_corner_center - corner_radius)

    # Point is along a flat edge - rectangular distance
    dx = max(0, rel_x - half_x)
    dy = max(0, rel_y - half_y)
    return math.sqrt(dx * dx + dy * dy)


def segment_to_rect_distance(x1: float, y1: float, x2: float, y2: float,
                             cx: float, cy: float, half_x: float, half_y: float,
                             corner_radius: float = 0.0) -> Tuple[float, Tuple[float, float]]:
    """EXACT minimum distance from a segment to an axis-aligned rectangle with
    optionally rounded corners, 0 where the segment touches or enters it.

    Args:
        x1, y1, x2, y2: Segment endpoints
        cx, cy: Rectangle center coordinates
        half_x, half_y: Rectangle half-widths
        corner_radius: Radius of rounded corners (0 for sharp corners)

    Returns:
        (distance, closest_point_on_segment)

    It used to be SAMPLED every 0.05 mm along the segment, as
    `_segment_to_polys_distance` was before it. A segment that passes a corner
    at a slant is closest to it between two samples, and read up to
    (spacing / 2)^2 / 2d too far: 1 to 2 um at a pad clearance, so a track that
    close to a pad off the routing grid passed here and KiCad reported it.

    A rounded rectangle is its inner rectangle (the half-widths less the
    radius) grown by the radius, so the distance is the distance to the inner
    rectangle less the radius. A segment that does not meet a rectangle comes
    closest to it at one of its two ends or at one of the rectangle's corners."""
    r = corner_radius if corner_radius > 0 else 0.0
    ix = max(half_x - r, 0.0)
    iy = max(half_y - r, 0.0)
    ax, ay = x1 - cx, y1 - cy
    dx, dy = x2 - x1, y2 - y1
    # Does the segment meet the inner rectangle? (Liang-Barsky clip)
    t0, t1 = 0.0, 1.0
    meets = True
    for p, q in ((-dx, ax + ix), (dx, ix - ax), (-dy, ay + iy), (dy, iy - ay)):
        if p == 0.0:
            if q < 0.0:
                meets = False
                break
        else:
            t = q / p
            if p < 0.0:
                if t > t0:
                    t0 = t
            elif t < t1:
                t1 = t
            if t0 > t1:
                meets = False
                break
    if meets:
        return 0.0, (x1 + t0 * dx, y1 + t0 * dy)
    sqrt = math.sqrt
    best = float('inf')
    closest_pt = (x1, y1)
    for px, py, ox, oy in ((ax, ay, x1, y1), (ax + dx, ay + dy, x2, y2)):
        ex = abs(px) - ix
        ey = abs(py) - iy
        d = sqrt((ex if ex > 0 else 0.0) ** 2 + (ey if ey > 0 else 0.0) ** 2)
        if d < best:
            best, closest_pt = d, (ox, oy)
    ll = dx * dx + dy * dy
    if ll > 0.0:
        for kx, ky in ((ix, iy), (-ix, iy), (ix, -iy), (-ix, -iy)):
            t = ((kx - ax) * dx + (ky - ay) * dy) / ll
            t = 0.0 if t < 0.0 else 1.0 if t > 1.0 else t
            ux, uy = ax + t * dx - kx, ay + t * dy - ky
            d = sqrt(ux * ux + uy * uy)
            if d < best:
                best, closest_pt = d, (x1 + t * dx, y1 + t * dy)
    return max(0.0, best - r), closest_pt


def _into_pad_frame(x: float, y: float, pad: Pad,
                    cos_r: float, sin_r: float) -> Tuple[float, float]:
    """Rotate a global point into a diagonal pad's local frame about its center
    (R(-rect_rotation)), so the axis-aligned rect-distance routines apply."""
    dx = x - pad.global_x
    dy = y - pad.global_y
    return (pad.global_x + dx * cos_r + dy * sin_r,
            pad.global_y - dx * sin_r + dy * cos_r)


# A PAD DRAWN WITH THOUSANDS OF SIDES -- a ground pad round a whole board has five thousand -- is asked by every pad, track and
# via near it: side by side in plain Python that was 20 s a grade. From this many sides on, arrays say which can be the nearest
# (_sides_near), and the scalar formulas measure those alone, as _segment_to_polys_distance does: the same values.
_MANY_SIDES = 256
_SIDES_CACHE: Dict[int, tuple] = {}


def _sides_of(poly):
    """The sides i -> i + 1 of a polygon as arrays (x1, y1, dx, dy, length squared) and its corners, each with the one before it
    (xi, yi, xj, yj). Kept by the list itself, as _polys_edge_arrays keeps a pad's, while four of its corners stand where they did."""
    n = len(poly)
    at = [n, *(tuple(poly[k]) for k in (0, n // 3, 2 * n // 3, n - 1))]
    hit = _SIDES_CACHE.get(id(poly))
    if hit is not None and hit[0] is poly and hit[1] == at:
        return hit[2]
    P = np.asarray(poly, dtype=np.float64)
    d, before = np.roll(P, -1, axis=0) - P, np.roll(P, 1, axis=0)
    its = (P[:, 0], P[:, 1], d[:, 0], d[:, 1], d[:, 0] * d[:, 0] + d[:, 1] * d[:, 1], before[:, 0], before[:, 1])
    if len(_SIDES_CACHE) > 512:
        _SIDES_CACHE.clear()
    _SIDES_CACHE[id(poly)] = (poly, at, its)
    return its


def _sides_near_box(sides, x0, y0, x1, y1):
    """The indices of the `sides` (arrays x1, y1, dx, dy, length squared) that can be the nearest to something in that box: those no
    farther from its middle than the nearest is and the box is wide."""
    d = np.sqrt(_pt_edges_d2((x0 + x1) / 2, (y0 + y1) / 2, *sides))
    return np.nonzero(d <= d.min() + math.hypot(x1 - x0, y1 - y0) + 1e-9)[0]


def _sides_near(poly, *points):
    """[(its two ends)] of the sides of `poly` that can be the nearest to something in the box round `points`: every side, or, of
    _MANY_SIDES and more, _sides_near_box's."""
    n = len(poly)
    if n < _MANY_SIDES:
        return [(poly[i], poly[(i + 1) % n]) for i in range(n)]
    xs, ys = zip(*points)
    return [(poly[i], poly[(i + 1) % n]) for i in _sides_near_box(_sides_of(poly)[:5], min(xs), min(ys), max(xs), max(ys)).tolist()]


def _point_in_poly(x: float, y: float, poly) -> bool:
    n = len(poly)
    if n >= _MANY_SIDES:
        xi, yi, _dx, _dy, _l, xj, yj = _sides_of(poly)
        k = np.nonzero((yi > y) != (yj > y))[0]
        xi, yi, xj, yj = xi[k], yi[k], xj[k], yj[k]
        return bool(np.count_nonzero(x < (xj - xi) * (y - yi) / (yj - yi) + xi) & 1)
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi) + xi):
            inside = not inside
        j = i
    return inside


def _point_to_polys_distance(x: float, y: float, polys) -> float:
    """Min distance from a point to any of the polygons (0 if inside one)."""
    best = float('inf')
    for poly in polys:
        if _point_in_poly(x, y, poly):
            return 0.0
        for (x1, y1), (x2, y2) in _sides_near(poly, (x, y)):
            d = point_to_segment_distance(x, y, x1, y1, x2, y2)
            if d < best:
                best = d
    return best


def _nearest_point_on_polys(x: float, y: float, polys) -> Tuple[float, float]:
    """The point of the polygons' copper nearest (x, y): (x, y) itself where
    it is inside one (an overlap has no outward direction)."""
    best, bp = float('inf'), (x, y)
    for poly in polys:
        n = len(poly)
        if n >= 3 and _point_in_poly(x, y, poly):
            return (x, y)
        for i in range(n):
            ax, ay = poly[i]
            bx, by = poly[(i + 1) % n]
            qx, qy = closest_point_on_segment(x, y, ax, ay, bx, by)
            d = math.hypot(x - qx, y - qy)
            if d < best:
                best, bp = d, (qx, qy)
    return bp


# Sweep item 6 (#625 follow-up): per-poly edge arrays, memoized like the
# ring arrays above (a pad's polygons list lives as long as the pad).
_POLYS_EDGE_CACHE: Dict[int, tuple] = {}


def _polys_edge_arrays(polys):
    # Keyed by id(), so the entry HOLDS the list (#1127): a freed list's id is
    # reused by the next one allocated, and a vertex-COUNT fingerprint cannot
    # tell a turned copy of a polygon from the original -- the placement gate
    # poses short-lived pad copies, which made that reachable.
    key = id(polys)
    fp = (len(polys), tuple(len(p) for p in polys))
    hit = _POLYS_EDGE_CACHE.get(key)
    if hit is not None and hit[2] is polys and hit[0] == fp:
        return hit[1]
    vx, vy, ex, ey = [], [], [], []
    for poly in polys:
        P = np.asarray(poly, dtype=np.float64)
        if len(P) < 2:
            continue
        Q = np.roll(P, -1, axis=0)
        vx.append(P[:, 0]); vy.append(P[:, 1])
        ex.append(Q[:, 0]); ey.append(Q[:, 1])
    if not vx:
        arrays = None
    else:
        x1 = np.concatenate(vx); y1 = np.concatenate(vy)
        x2 = np.concatenate(ex); y2 = np.concatenate(ey)
        dx, dy = x2 - x1, y2 - y1
        arrays = (x1, y1, dx, dy, dx * dx + dy * dy)
    if len(_POLYS_EDGE_CACHE) > 64:
        _POLYS_EDGE_CACHE.clear()
    _POLYS_EDGE_CACHE[key] = (fp, arrays, polys)
    return arrays


def _seg_nearest_to_edge(x1: float, y1: float, x2: float, y2: float,
                         ax: float, ay: float, bx: float, by: float):
    """(distance, nearest point on (x1, y1)-(x2, y2)) between that segment and
    the edge (ax, ay)-(bx, by): 0 and the crossing where they cross, else the
    least of the four endpoint-to-other-segment distances (segment_to_segment_
    distance's terms)."""
    if _segments_cross(x1, y1, x2, y2, ax, ay, bx, by):
        sdx, sdy, edx, edy = x2 - x1, y2 - y1, bx - ax, by - ay
        den = sdx * edy - sdy * edx
        if den != 0.0:
            t = ((ax - x1) * edy - (ay - y1) * edx) / den
            t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
            return 0.0, (x1 + t * sdx, y1 + t * sdy)
    best = (point_to_segment_distance(x1, y1, ax, ay, bx, by), (x1, y1))
    d = point_to_segment_distance(x2, y2, ax, ay, bx, by)
    if d < best[0]:
        best = (d, (x2, y2))
    for px, py in ((ax, ay), (bx, by)):
        q = closest_point_on_segment(px, py, x1, y1, x2, y2)
        d = math.hypot(px - q[0], py - q[1])
        if d < best[0]:
            best = (d, (q[0], q[1]))
    return best


def _segment_to_polys_distance(x1: float, y1: float, x2: float, y2: float, polys):
    """EXACT min distance from the segment (x1, y1)-(x2, y2) to custom-pad
    polygon copper, 0 where it touches or enters a polygon. Returns (dist, the
    segment's nearest point). It is the distance KiCad's DRC measures between
    a track's centreline and the pad's shape: no edge or corner is stepped over.

    It used to be SAMPLED along the segment (every 0.05 mm, ten samples at the
    least), which sees the segment's closest approach to a polygon's corner
    only where a sample falls -- up to (spacing / 2)^2 / 2d too far, so a graze
    read short of what it is: a 0.42 mm track 1.8 um inside a 0.09 mm
    clearance of a corner read 0.95 um inside it, and KiCad flagged what the
    graded margin let through. Edges are nominated as the board-edge rings'
    are (_segment_to_rings_distance) and the winners measured with the scalar."""
    for poly in polys:
        if len(poly) >= 3:
            if _point_in_poly(x1, y1, poly):
                return 0.0, (x1, y1)
            if _point_in_poly(x2, y2, poly):
                return 0.0, (x2, y2)
    edges = [(poly[i], poly[(i + 1) % n]) for poly in polys for n in (len(poly),)
             if n >= 2 for i in range(n)]
    if not edges:
        return float('inf'), (x1, y1)
    cand = range(len(edges))
    if len(edges) >= _RINGS_VECTOR_MIN_EDGES:
        ex1, ey1, edx, edy, elen_sq = _polys_edge_arrays(polys)   # (the same edges, in order)
        ex2, ey2 = ex1 + edx, ey1 + edy

        def _ccw(ax, ay, bx, by, cx, cy):
            return (cy - ay) * (bx - ax) > (by - ay) * (cx - ax)
        inter = ((_ccw(x1, y1, ex1, ey1, ex2, ey2) != _ccw(x2, y2, ex1, ey1, ex2, ey2))
                 & (_ccw(x1, y1, x2, y2, ex1, ey1) != _ccw(x1, y1, x2, y2, ex2, ey2)))
        sdx, sdy = x2 - x1, y2 - y1
        slen_sq = sdx * sdx + sdy * sdy
        d2 = np.minimum(
            np.minimum(_pt_edges_d2(x1, y1, ex1, ey1, edx, edy, elen_sq),
                       _pt_edges_d2(x2, y2, ex1, ey1, edx, edy, elen_sq)),
            np.minimum(
                _pt_edges_d2(ex1, ey1, np.float64(x1), np.float64(y1),
                             np.float64(sdx), np.float64(sdy), np.float64(slen_sq)),
                _pt_edges_d2(ex2, ey2, np.float64(x1), np.float64(y1),
                             np.float64(sdx), np.float64(sdy), np.float64(slen_sq))))
        d2 = np.where(inter, 0.0, d2)
        m = d2.min()
        # (nominated loosely: the edge ends here are x1 + dx, an ULP off the drawn points)
        cand = np.nonzero(d2 <= m + 1e-12 + 8 * np.spacing(m))[0].tolist()
    best, best_pt = float('inf'), (x1, y1)
    for i in cand:
        (ax, ay), (bx, by) = edges[i]
        d, pt = _seg_nearest_to_edge(x1, y1, x2, y2, ax, ay, bx, by)
        if d < best:
            best, best_pt = d, pt
            if d == 0.0:
                break
    return best, best_pt


_GRAPHIC_EFFECTIVE_NETS = None  # set per check run by _build_graphic_unification


_GRID_EPS = 1e-5   # mm: a box is grown past any rounding of the distance it stands for


class _BoxGrid:
    """A uniform grid of axis-aligned boxes. `near(box)` yields, once each, every
    item whose box shares a cell with `box` -- a superset of the items whose
    boxes overlap it, which the caller then tests exactly."""

    def __init__(self, cell=2.0):
        self.cell = cell
        self.cells = {}

    def _span(self, box):
        c = self.cell
        return (range(int(math.floor(box[0] / c)), int(math.floor(box[2] / c)) + 1),
                range(int(math.floor(box[1] / c)), int(math.floor(box[3] / c)) + 1))

    def add(self, item, box):
        xs, ys = self._span(box)
        for i in xs:
            for j in ys:
                self.cells.setdefault((i, j), []).append(item)

    def near(self, box):
        xs, ys = self._span(box)
        seen = set()
        for i in xs:
            for j in ys:
                for item in self.cells.get((i, j), ()):
                    if id(item) not in seen:
                        seen.add(id(item))
                        yield item


def _seg_box(s, reach):
    """A segment's bounding box grown by `reach` (plus `_GRID_EPS`): anything
    within `reach` of the segment lies inside it."""
    r = reach + _GRID_EPS
    return (min(s.start_x, s.end_x) - r, min(s.start_y, s.end_y) - r,
            max(s.start_x, s.end_x) + r, max(s.start_y, s.end_y) + r)


def _pad_reach_box(pad):
    """A box holding all of a pad's copper as `point_to_pad_distance` models
    it: its custom polygons' vertices, else its (possibly tilted, possibly
    rounded) rect, which lies within hypot(half sizes) of its centre."""
    polys = getattr(pad, 'polygons', None)
    if polys:
        xs = [x for poly in polys for x, _ in poly]
        ys = [y for poly in polys for _, y in poly]
        if xs:
            return (min(xs) - _GRID_EPS, min(ys) - _GRID_EPS,
                    max(xs) + _GRID_EPS, max(ys) + _GRID_EPS)
    r = math.hypot(pad.size_x / 2.0, pad.size_y / 2.0) + _GRID_EPS
    return (pad.global_x - r, pad.global_y - r, pad.global_x + r, pad.global_y + r)


def _build_graphic_unification(pcb_data):
    """Set the module-level map `check_drc` reads. See `graphic_effective_nets`."""
    global _GRAPHIC_EFFECTIVE_NETS, _GRAPHIC_OWN_PAD_NETS, _FOOTPRINT_OWN_COPPER_NETS, _GRAPHIC_BRIDGES
    _GRAPHIC_EFFECTIVE_NETS = graphic_effective_nets(pcb_data)
    _GRAPHIC_OWN_PAD_NETS = graphic_own_pad_nets(pcb_data)
    _FOOTPRINT_OWN_COPPER_NETS = footprint_own_copper_nets(pcb_data)
    _GRAPHIC_BRIDGES = graphic_bridges(pcb_data)
    global _FORCED_WINDOWS
    _FORCED_WINDOWS = forced_pad_windows(pcb_data)
    _FORCED_SEEN.clear()


def graphic_effective_nets(pcb_data, include_mutable=True):
    """`{id(graphic_segment): frozenset(net_ids)}` -- KiCad's own answer to
    "what net is this copper GRAPHIC on?".

    KiCad derives a copper GRAPHIC's net from CONNECTIVITY, unifying every
    net whose copper physically touches the art (#337). Cluster touching
    graphics (flood over edge-contact), then record each cluster's EFFECTIVE
    net set = the file attributes plus every net whose segment/via/pad touches
    the cluster. Pair checks treat a graphic as same-net with any effective
    net -- eurorack's jack art carries a stale +12V attribute yet is soldered
    into the OUT nets, so its 68um "grazes" are internal spacing of one
    electrical net, which KiCad correctly ignores.

    `include_mutable` (#908):

      * True  -- attributes + pads + tracks + vias. THE ONLY VALUE PRODUCTION
        PASSES. It is check_drc's own answer, and the right one for a CHECKER,
        which grades the board in front of it. Tracks and vias grant a net to
        board-level art and net-tie copper only, and never from inside a
        filled shape (#1181): any other footprint's copper has no net in
        KiCad, and copper inside a filled shape is the short, not a joint.
      * False -- attributes + PADS ONLY. **No production caller.** It exists
        as the STABLE middle term of the subset proof below, and
        tests/test_908_own_pad_lift.py is what exercises it.

    Why a stable term is needed at all: tracks and vias MOVE during a route,
    so a permission derived from them can be withdrawn after the router has
    used it -- a rip deletes the track that granted net X, and check_drc on
    the output then flags copper the router thought was allowed. Pads do not
    move. So, with the obstacle map's own answer being the narrowest of the
    three:

        graphic_own_pad_nets                (what obstacle_map.py:229 uses)
          subset-of  graphic_effective_nets(include_mutable=False)
          subset-of  graphic_effective_nets(include_mutable=True)   [checker]

    the generator can never be more permissive than the checker -- the only
    direction that matters. Do not "simplify" the obstacle side onto the full
    answer, and do not delete the False arm because nothing calls it: it is
    the term that makes the chain checkable.
    """
    import math as _m
    out = {}
    graphics = [sg for sg in pcb_data.segments if getattr(sg, 'graphic', False)]
    if not graphics:
        return out

    def seg_seg_touch(a, b):
        if a.layer != b.layer:
            return False
        lim = a.width / 2.0 + b.width / 2.0 + 1e-6
        return _seg_seg_distance(a, b) <= lim

    def _seg_seg_distance(a, b):
        best = float('inf')
        for (px, py) in ((a.start_x, a.start_y), (a.end_x, a.end_y)):
            best = min(best, _pt_seg_d(px, py, b))
        for (px, py) in ((b.start_x, b.start_y), (b.end_x, b.end_y)):
            best = min(best, _pt_seg_d(px, py, a))
        if best > 0:
            # Endpoint sampling misses CROSSING strokes (distance 0 with all
            # four endpoints far away) -- two graphic lines drawn as an X
            # never clustered and their intersection graded as a short.
            from check_drc import segments_cross as _sc
            try:
                crossed, _ = _sc(a, b)
                if crossed:
                    return 0.0
            except Exception:
                pass
        return best

    def _pt_seg_d(px, py, sgm):
        x1, y1, x2, y2 = sgm.start_x, sgm.start_y, sgm.end_x, sgm.end_y
        dx, dy = x2 - x1, y2 - y1
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / L2))
        return _m.hypot(px - (x1 + t * dx), py - (y1 + t * dy))

    # union-find over graphics by physical contact
    parent = list(range(len(graphics)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    # Only pairs whose boxes, each grown by its own reach, can meet are tested
    # (`_BoxGrid`); every test that could pass still runs, exactly as before.
    # All pairs was 4e9 tests on a board of 89k art segments.
    by_layer = {}
    for i, g in enumerate(graphics):
        by_layer.setdefault(g.layer, _BoxGrid()).add(i, _seg_box(g, g.width / 2.0 + 1e-6))
    for i, g in enumerate(graphics):
        for j in by_layer[g.layer].near(_seg_box(g, g.width / 2.0 + 1e-6)):
            if j > i and seg_seg_touch(g, graphics[j]):
                parent[find(i)] = find(j)

    clusters = {}
    for i, g in enumerate(graphics):
        clusters.setdefault(find(i), []).append(g)

    # #1181: the filled shape each graphic segment outlines, for (b) below.
    _fps = getattr(pcb_data, 'footprints', None) or {}
    shape_of = {}
    if include_mutable:
        for _fsh in filled_graphic_shapes(pcb_data):
            for _fm in _fsh.members:
                shape_of[id(_fm)] = _fsh

    # The copper a graphic can touch, indexed once: each candidate below still
    # takes the exact test it always did, so the answer is unchanged.
    track_grid = {}
    for sg in pcb_data.segments:
        if not getattr(sg, 'graphic', False):
            track_grid.setdefault(sg.layer, _BoxGrid()).add(sg, _seg_box(sg, sg.width / 2.0))
    via_grid = _BoxGrid()
    for v in pcb_data.vias:
        r = (v.size or 0.5) / 2.0
        via_grid.add(v, (v.x - r, v.y - r, v.x + r, v.y + r))
    pad_grid = _BoxGrid()
    for pads in pcb_data.pads_by_net.values():
        for pd in pads:
            pad_grid.add(pd, _pad_reach_box(pd))

    for root, members in clusters.items():
        eff = {g.net_id for g in members}
        for g in members:
            hw = g.width / 2.0
            # #1181, two limits on what moving copper may grant:
            #  (a) none to a FOOTPRINT's copper, unless the footprint declares
            #      a net tie. KiCad gives a part's copper no net ("Polygon
            #      [<no net>] of U2") and reports every contact, and #995
            #      already says a track touching the art cannot make its net
            #      the art's own: granting it let a foreign via that merely
            #      touched esp_prog U2's tab waive its own short. A net-tie
            #      part's copper is there to short nets, and KiCad reports no
            #      contact with it -- measured on 477 corpus boards, kintex's
            #      NT* bridges and cheapmesh's tied AE1 antenna -- so it keeps
            #      the grant.
            #  (b) none from copper lying INSIDE a filled shape: that is the
            #      short itself, not a joint (One-Air-Max: a +3V3 via 0.26 mm
            #      inside a Net-(C1-Pad2) rect graded clean this way).
            _owner = getattr(g, 'owner_ref', '')
            _ofp = _fps.get(_owner) if _owner else None
            if include_mutable and (not _owner or (
                    _ofp is not None and getattr(_ofp, 'net_tie_groups', None))):
                _sh = shape_of.get(id(g))
                # Touching is judged on the copper as drawn (#1952): at the
                # modelled stroke of a stroke-0 fill, a foreign via 0.04 mm
                # short of a tie's bridge gave the bridge its net and waived
                # the clearance violation KiCad reports.
                chw = copper_width(g) / 2.0
                # touching routed/input segments
                _grid = track_grid.get(g.layer)
                for sg in (_grid.near(_seg_box(g, chw + 1e-6)) if _grid else ()):
                    if getattr(sg, 'graphic', False) or sg.layer != g.layer:
                        continue
                    if _seg_seg_distance(g, sg) <= chw + sg.width / 2.0 + 1e-6:
                        if _sh is not None and (
                                _sh.contains(sg.start_x, sg.start_y)
                                or _sh.contains(sg.end_x, sg.end_y)
                                or _sh.contains((sg.start_x + sg.end_x) / 2.0,
                                                (sg.start_y + sg.end_y) / 2.0)):
                            continue
                        eff.add(sg.net_id)
                # touching vias (barrel spans all layers)
                for v in via_grid.near(_seg_box(g, chw + 1e-6)):
                    if _pt_seg_d(v.x, v.y, g) <= chw + (v.size or 0.5) / 2.0 + 1e-6:
                        if _sh is not None and _sh.contains(v.x, v.y):
                            continue
                        eff.add(v.net_id)
            # touching pads (on the graphic's layer). #1266: only the OWNER's
            # pads give a footprint's copper a net -- a net tie's included,
            # whose copper KiCad grades against a pad outside its tie
            # (OpenWeatherStation: `shorting_items` between NT1's pad and
            # NT2's polygon). A foreign pad that merely covered one of the
            # shape's vertices granted ITS net to the whole cluster, which
            # then waived its own short: esp_prog C3 placed with pad 1 over a
            # corner of U2's tab graded clean.
            _own_pads = None
            if _owner:
                _own_pads = ({id(p) for p in _ofp.pads} if _ofp is not None
                             else set())
            for pd in pad_grid.near(_seg_box(g, hw + 1e-6)):
                if _own_pads is not None and id(pd) not in _own_pads:
                    continue
                lys = pd.layers or []
                if g.layer not in lys and '*.Cu' not in lys:
                    continue
                mid_d = min(point_to_pad_distance(g.start_x, g.start_y, pd),
                            point_to_pad_distance(g.end_x, g.end_y, pd))
                if mid_d <= hw + 1e-6:
                    eff.add(pd.net_id)
        eff = frozenset(eff)
        for g in members:
            out[id(g)] = eff
    return out


def graphic_own_pad_nets(pcb_data):
    """`{id(graphic_segment): frozenset(net_ids)}` -- for each piece of copper
    a FOOTPRINT draws, the nets of that same footprint's pads it touches.

    #908, the obstacle side. A footprint's own copper is net-0 foreign copper
    to every net, so stamping it whole would SEAL the pad it was drawn around:
    esp_prog's U2 tab notches around pad 2 (`Net-(C1-Pad1)`), whose west edge
    is coincident with the poly's, and the router could no longer reach it --
    the failure mode of sibling #907, manufactured by the fix for #908.

    Deliberately PER SEGMENT and OWN FOOTPRINT ONLY, not per cluster. The
    whole-cluster answer (`graphic_effective_nets`) is what the CHECKER uses
    and it is much wider: watchy's twelve antenna polys are one connected
    cluster touching both the feed pad and a GND pad, so a cluster-wide lift
    would let a GND route cross the entire antenna -- graded clean by that
    same reasoning, and a destroyed part. Lifting only the edges that actually
    touch the pad opens the pocket and leaves the rest of the shape blocking:
    on esp_prog **5 of the 8 tab edges lift** (the three around pad 2's notch
    plus the two diagonals whose inner corner also lands within a half-width
    of the pad), and the 3 outer tab edges keep blocking. On watchy 6 of 48.

    Subset chain, asserted in tests/test_908_own_pad_lift.py:
        own-pad  subset-of  effective(include_mutable=False)
                 subset-of  effective(include_mutable=True)   [the checker]
    so the generator can never permit copper the checker will flag.

    Endpoint distance, matching `graphic_effective_nets`' own pad arm -- the
    two must not disagree about what "touches" means, and erring narrow lifts
    less, which is the safe direction for a generator.
    """
    out = {}
    touched = _own_pad_touches(pcb_data)
    # ...AND THE SAME OF A SHAPE: one drawn shape (a polygon, its perimeter segments one item in KiCad) whose edges
    # touch pads of two nets bridges them as a single segment does, though no one edge touches both -- a part's
    # body drawn in copper between its two pads, its west edge on one pad and its east edge on the other. Each edge
    # was lifted for the one net it touches, a via of that net was laid beside the edge, and KiCad graded it against
    # the shape, which it gives no net. The shape's nets are the union over its edges (bridging_shape_nets)
    shape_nets = bridging_shape_nets(touched)
    for g, fp, nets in touched:
        # A segment bridging pads of TWO DIFFERENT nets is lifted for BOTH
        # unless a declared tie says the short is intended -- and then each net
        # routes INTO it and they meet inside net-less copper, which KiCad
        # grades as `shorting_items`. Measured on a20_can: the `3.3V/5.0V1`
        # solder jumper (SJ_2_SMALL_12_TIED, `net_tie_groups == []` -- the NAME
        # says tied, the footprint DECLARES nothing) draws one F.Cu segment
        # from pad 1 `+5V` to pad 2 `Net-(3.3V/5.0V1-Pad2)`; both nets were
        # routed into it (-0.171mm and -0.230mm overlap) and KiCad reported two
        # new shorting_items. A DECLARED tie is the case KiCad itself exempts,
        # so it still lifts; anything else stays blocking, which is also the
        # only answer that keeps this generator no more permissive than the
        # checker (the subset chain in the docstring above).
        #
        # Census over 489 corpus boards: of 1126 segments lifted for >= 2 nets,
        # 1032 ARE declared ties and keep their lift; the 94 that are not are
        # solder jumpers on 6 boards (tigard JP1, ulx3s RP1/2/3 + D9/D51/D52,
        # butterstick JP1/2/3, ecp5_sbc_mobo NT1, eez_dib_b3c JP1/3/5/7) -- the
        # a20_can family exactly. A jumper bridge is a stub off one pad edge,
        # not esp_prog's notch AROUND a pad, so refusing it does not re-seal a
        # pad the way #907 did.
        tie = _net_tie_group_nets(fp, nets)
        if len(nets) > 1 and not (tie and nets <= tie):
            continue
        sn = shape_nets.get(id(g), frozenset())
        if len(sn) > 1:
            s_tie = _net_tie_group_nets(fp, set(sn))
            if not (s_tie and sn <= s_tie):
                continue
        nets |= tie
        if nets:
            out[id(g)] = frozenset(nets)
    # ...BUT A PAD SUCH A SHAPE COVERS is reached only through it (forced_pad_windows): the shape's pieces that run
    # along that pad are lifted for the pad's net, and no other piece -- the shape outside the pad stays closed to
    # both nets (a via beside a jumper's bridge is still refused) -- and the pad's edges inside the shape and those
    # pieces' stretches beyond the pad are held by forced_window_edges, so the map is no more permissive than the
    # checker
    windowed = set()
    for wins in forced_pad_windows(pcb_data).values():
        for w in wins:
            for g in w.within:
                out[id(g)] = frozenset({w.net_id})
                windowed.add(id(g))
    out = _OwnPadLift(out)
    out.windowed = frozenset(windowed)
    return out


class _OwnPadLift(dict):
    """graphic_own_pad_nets' answer: a dict, and `windowed` the ids of the pieces lifted only inside a pad their
    shape covers (forced_pad_windows) -- a filled shape's interior is never lifted for those"""
    windowed = frozenset()


def graphic_open_nets(pcb_data):
    """`graphic_own_pad_nets` as a step that LAYS copper reads it: a shape that no pad of its net needs is closed to that
    net too.

    KiCad gives the copper a part draws no net and names every track and via on it, those of the net whose pad it is
    drawn from as well: a connector's stub runs from a round ground pin to the middle of a flat ground pad, and the route
    of the ground ended on that middle, or stood a via there, with most of the pad free beside it. So it is copper of
    another net to every net, as KiCad reads it, where each pad it touches is reached clear of it: the pad has a landing
    beside it, a track's end the clearance off (the fab floor's sizes: the run's map asks with its own), or it is plated
    through and the part leaves one of its copper layers free. A shape that covers its pad (a SOT-89's tab, the foot
    of an antenna) is reached through the shape, and the contact is a disclosed one (#995). A declared net tie is as it was.

    No net stays open for it: a gap with no way is asked once more with all of it lifted
    (mask_openings.lifted, `board_info.own_copper_open`)."""
    own = graphic_own_pad_nets(pcb_data)
    if not own or getattr(pcb_data.board_info, 'own_copper_open', False):
        return own
    shut = own_copper_shut(pcb_data)
    shut = {id(g) for g in pcb_data.segments if id(g) in own and _own_copper_key(g) in shut} if shut else ()
    out = _OwnPadLift({k: v for k, v in own.items() if k not in shut})
    out.windowed = own.windowed
    return out


def _own_copper_key(g):
    return getattr(g, 'owner_ref', ''), g.layer, (g.start_x, g.start_y), (g.end_x, g.end_y)


def own_copper_shut(pcb_data) -> frozenset:
    """{(part, layer, start, end)}: the pieces of copper parts draw that are closed to the net of the pads they touch too
    (graphic_open_nets). Read once, off the whole board, and told by their place: a window holds a part of a shape, and a
    pass may work on a copy of the board."""
    shut = pcb_data.__dict__.get('_own_copper_shut')
    if shut is None:
        shapes = {}
        for g, fp, nets in _own_pad_touches(pcb_data):
            if not g.net_id and not getattr(fp, 'net_tie_groups', None):
                key = id(fp), _graphic_shape_key(g) or ('item', id(g))
                got = shapes.setdefault(key, (fp, g.layer, [], set()))
                got[2].append(g)
                got[3].update(nets)
        try:
            shut = frozenset(_own_copper_key(g) for fp, layer, pieces, nets in shapes.values()
                             if len(nets) == 1 and not _needs_own_copper(pcb_data, fp, layer, pieces, nets) for g in pieces)
        except ImportError:                                    # (no shapely: all open to it)
            shut = frozenset()
        pcb_data.__dict__['_own_copper_shut'] = shut
    return shut


def _needs_own_copper(pcb_data, fp, layer, pieces, nets) -> bool:
    """Does the shape PIECES that FP draws on LAYER leave a pad of NETS it touches no landing clear of it (graphic_open_nets)?"""
    from shapely.geometry import Polygon
    from check_pads import pad_outline_polygon
    from kicad_parser import pad_is_plated_through
    from net_queries import expand_pad_layers
    from plane_pad_tap import fab_floor_clearance_track
    clearance, track = fab_floor_clearance_track(pcb_data)
    drawn = {layer: _shape_polygon(pieces)}
    for pad in fp.pads:
        on = expand_pad_layers(pad.layers or [], pcb_data.board_info.copper_layers)
        if pad.net_id not in nets or layer not in on:
            continue
        outline = [Polygon(pts).buffer(0) for pts in getattr(pad, 'polygons', None) or [pad_outline_polygon(pad)]
                   if len(pts) > 2]
        if all(p.distance(drawn[layer]) > 1e-6 for p in outline):
            continue
        for side in on if pad_is_plated_through(pad) else (layer,):
            if side not in drawn:
                drawn[side] = _shape_polygon([g for g in pcb_data.segments if getattr(g, 'graphic', False) and g.layer == side
                                              and getattr(g, 'owner_ref', '') == getattr(pieces[0], 'owner_ref', '')])
            if any(not p.difference(drawn[side].buffer(clearance + track / 2.0)).is_empty for p in outline):
                break
        else:
            return True
    return False


def _own_pad_touches(pcb_data):
    """[(graphic segment, its footprint, the nets of that footprint's own pads the segment touches)] for every piece
    of copper a footprint draws -- touch judged at the segment's endpoints, on the pad's layers (`graphic_own_pad_nets`'
    one reading, which `graphic_bridges` shares)."""
    fps = getattr(pcb_data, 'footprints', None) or {}
    touched = []
    for g in pcb_data.segments:
        if not getattr(g, 'graphic', False):
            continue
        owner = getattr(g, 'owner_ref', '')
        fp = fps.get(owner) if owner else None
        if fp is None:
            continue
        hw = g.width / 2.0
        nets = set()
        for pd in fp.pads:
            if not pd.net_id:
                continue
            lys = pd.layers or []
            if g.layer not in lys and '*.Cu' not in lys:
                continue
            if min(point_to_pad_distance(g.start_x, g.start_y, pd),
                   point_to_pad_distance(g.end_x, g.end_y, pd)) <= hw + 1e-6:
                nets.add(pd.net_id)
        touched.append((g, fp, nets))
    return touched


def bridging_shape_nets(touched):
    """`{id(graphic segment): frozenset(net_ids)}` -- for each piece of a part's copper, the nets of the part's own
    pads its whole SHAPE touches (`_graphic_shape_key`: the perimeter segments of one drawn shape share it; a line
    is its own shape), from `touched` [(segment, its footprint, the nets of its own pads that segment touches)]."""
    by_shape = {}
    for g, _fp, nets in touched:
        k = _graphic_shape_key(g) or ('item', id(g))
        by_shape.setdefault(k, set()).update(nets)
    return {id(g): frozenset(by_shape[_graphic_shape_key(g) or ('item', id(g))]) for g, _fp, _n in touched}


def _net_tie_group_nets(fp, touched):
    """The tie-group nets to add for one piece of a NET TIE's own copper.

    A footprint declaring `(net_tie_pad_groups ...)` shorts those pads THROUGH
    ITS OWN COPPER -- that copper is the intended conductor between them, not
    foreign copper that happens to be nearby. The per-pad rule above cannot see
    that: it lifts each edge only for the pad it physically touches, so on a
    two-pad tie the two END CAPS lift for one net each and each tied net is
    walled off by the cap at the other end.

    Measured on cparti_fpga, whose four ties (NT1-NT4) each draw a filled
    0.8 x 0.2355mm bar: `check_reachability` called NT1.1 **CAGED for any track
    width**, and demoting just those four polys off copper made it **PASSABLE
    at 0.15mm with +350um margin**. All 8 pads of those 4 ties shipped
    unconnected -- 8 of the 23 nets that regressed on that board.

    So a tie's copper is lifted for every net in the group it bridges. Narrow
    by construction, and it does NOT reopen what the per-pad rule exists to
    prevent:
      * only footprints that DECLARE a tie group qualify, which watchy's
        antenna and esp_prog's tab do not;
      * only the nets of pads IN that group are added, so a third net is still
        blocked by the same copper;
      * the group is matched per group, so a footprint carrying two independent
        ties never lends one group's nets to the other's copper.

    A piece touching NO pad falls back to the union of the footprint's tie
    nets: on a net-tie footprint that copper can only be more of the same
    bridge, and leaving it blocking is what cages the pad in the first place.

    The subset chain still holds -- `graphic_effective_nets` unifies by CLUSTER
    and already carries both tied nets for this copper, so this can only ever
    approach the checker's answer, never exceed it.
    """
    groups = getattr(fp, 'net_tie_groups', None) or []
    if not groups:
        return set()
    by_number = {str(pd.pad_number): pd.net_id for pd in fp.pads if pd.net_id}
    group_nets = [{by_number[str(n)] for n in grp if str(n) in by_number}
                  for grp in groups]
    add = set()
    for gn in group_nets:
        if touched & gn:
            add |= gn
    if not touched:
        for gn in group_nets:
            add |= gn
    return add


class FilledGraphic:
    """One FILLED copper graphic (#1181): its outline ring, layer, net and
    owner, and the perimeter segments that model it."""
    __slots__ = ('ring', 'layer', 'net_id', 'owner_ref', 'circle', 'members',
                 '_bbox')

    def __init__(self, ring, layer, net_id, owner_ref, circle):
        self.ring = ring
        self.layer = layer
        self.net_id = net_id
        self.owner_ref = owner_ref
        self.circle = circle
        self.members = []
        xs = [p[0] for p in ring]
        ys = [p[1] for p in ring]
        self._bbox = (min(xs), min(ys), max(xs), max(ys))

    def contains(self, x, y) -> bool:
        """Is (x, y) inside the copper? A circle by its TRUE radius (the ring is
        an inscribed polygon), anything else by even-odd on the ring."""
        x0, y0, x1, y1 = self._bbox
        if self.circle is not None:
            cx, cy, r = self.circle
            return math.hypot(x - cx, y - cy) < r
        if x < x0 or x > x1 or y < y0 or y > y1:
            return False
        inside = False
        ring = self.ring
        j = len(ring) - 1
        for i in range(len(ring)):
            xi, yi = ring[i]
            xj, yj = ring[j]
            if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
                inside = not inside
            j = i
        return inside

    def boundary_distance(self, x, y) -> float:
        """Distance from (x, y) to the outline's centre line."""
        if self.circle is not None:
            cx, cy, r = self.circle
            return abs(math.hypot(x - cx, y - cy) - r)
        best = float('inf')
        ring = self.ring
        for i in range(len(ring)):
            ax, ay = ring[i]
            bx, by = ring[(i + 1) % len(ring)]
            dx, dy = bx - ax, by - ay
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
            best = min(best, math.hypot(x - (ax + t * dx), y - (ay + t * dy)))
        return best


def filled_graphic_shapes(pcb_data, segments=None) -> List[FilledGraphic]:
    """Every FILLED copper graphic on the board, one record each (#1181).

    A filled shape is parsed into its perimeter segments (`Segment.graphic_ring`
    names the outline they trace), and before #1181 the interior was copper to
    nobody: the router laid a foreign via wholly inside one (One-Air-Max USB1's
    shield, esp_prog U2's tab) and check_drc, measuring only to the strokes,
    graded the short clean. The obstacle map stamps these interiors and
    check_drc grades containment in them.

    `segments`: read these instead of every segment on the board -- a subset in
    board order (one net's) gives exactly the shapes of the whole-board answer
    whose members it holds, in the same order.
    """
    out: Dict[tuple, FilledGraphic] = {}
    for sg in (pcb_data.segments if segments is None else segments):
        ring = getattr(sg, 'graphic_ring', None)
        if not ring or len(ring) < 3:
            continue
        owner = getattr(sg, 'owner_ref', '')
        key = (ring, sg.layer, sg.net_id, owner)
        sh = out.get(key)
        if sh is None:
            circle = (getattr(sg, 'graphic_circle', None)
                      if getattr(sg, 'graphic_kind', '') == 'circle' else None)
            sh = out[key] = FilledGraphic(ring, sg.layer, sg.net_id, owner, circle)
        sh.members.append(sg)
    return list(out.values())


def filled_graphic_lift_nets(shape: FilledGraphic, own_pad_nets, footprints):
    """The nets a filled footprint shape's INTERIOR is lifted for (#1181): the
    one net its own pads give it, or a declared tie group's nets.

    The interior is one region, so it is lifted the way #995 accepts contact
    with a part's own copper: when the shape's lifted perimeter edges
    (`graphic_own_pad_nets`, per segment) name exactly ONE net, or nets a
    declared tie bridges. An antenna fed and grounded (watchy) names two and is
    lifted for neither, so a GND route cannot cross it -- the per-segment rule's
    whole point, kept at region scale.
    """
    nets = set()
    windowed = getattr(own_pad_nets, 'windowed', frozenset())
    for sg in shape.members:
        if id(sg) in windowed:
            continue        # (lifted inside a pad the shape covers, forced_pad_windows: never the interior)
        nets |= own_pad_nets.get(id(sg), frozenset())
    if len(nets) <= 1:
        return frozenset(nets)
    fp = (footprints or {}).get(shape.owner_ref) if shape.owner_ref else None
    tie = _net_tie_group_nets(fp, nets) if fp is not None else set()
    return frozenset(nets) if tie and nets <= tie else frozenset()


class FilledCopperGate:
    """Filled copper graphics as a generator that does not read the obstacle
    map must see them (#1677, #1682, #1683): the fanout engines and the
    layer-switch vias test foreign copper by their own means, and a test of a
    shape's perimeter strokes passes a via wholly inside it.

    It answers what the map stamps (`obstacle_map.build_base_obstacle_map`) and
    check_drc grades (`run_drc`'s inside-filled pass): a shape is foreign to
    every net but the one it is tagged with and the nets its own pads lift it
    for, and a via's drill is never lifted on a net tie -- the map's
    `_own_pad_via_rows` rule, since a drill cuts the bridge. The own nets are
    the lift's, so this stays no more permissive than the checker (the subset
    chain at `graphic_effective_nets`).

    `clearance` below is the pair's value, a float or `clearance(shape)`. The
    interior test needs none; the distance to the outline is measured here too
    because a caller's stroke test may skip the shape (a fanout does not stamp
    the copper of the nets it fans)."""

    def __init__(self, pcb_data):
        self.pcb_data = pcb_data
        self.shapes = filled_graphic_shapes(pcb_data)
        self._lift = {}
        self._own_pad_nets = None
        self._hw = None             # (each shape's widest stroke, halved)
        self._grid = None           # (the shapes by INDEX_CELL squares: _near)

    def __bool__(self):
        return bool(self.shapes)

    # (a gate of more shapes than this answers a float clearance off a grid of
    # its shapes' boxes, not by reading every shape: a board's art can draw
    # thousands, and a fan-out asks one gate for every via site it weighs)
    INDEX_MIN = 64
    INDEX_CELL = 1.0

    def _half_widths(self):
        if self._hw is None:
            self._hw = [max(m.width for m in sh.members) / 2.0 for sh in self.shapes]
        return self._hw

    def _near(self, x0, y0, x1, y1, q):
        """The indices, in list order, of every shape whose box grown by its
        half stroke and `q` (and a hair) meets the box x0..x1, y0..y1 -- every
        shape the box test of via_hit / segment_hit can keep, and others."""
        c = self.INDEX_CELL
        if self._grid is None:
            grid = {}
            for k, (sh, hw) in enumerate(zip(self.shapes, self._half_widths())):
                bx0, by0, bx1, by1 = sh._bbox
                for i in range(int(math.floor((bx0 - hw) / c)), int(math.floor((bx1 + hw) / c)) + 1):
                    for j in range(int(math.floor((by0 - hw) / c)), int(math.floor((by1 + hw) / c)) + 1):
                        grid.setdefault((i, j), []).append(k)
            self._grid = grid
        q += 1e-6
        got = set()
        grid = self._grid
        for i in range(int(math.floor((x0 - q) / c)), int(math.floor((x1 + q) / c)) + 1):
            for j in range(int(math.floor((y0 - q) / c)), int(math.floor((y1 + q) / c)) + 1):
                ks = grid.get((i, j))
                if ks:
                    got.update(ks)
        return sorted(got)

    def track_nets(self, shape) -> frozenset:
        """The nets whose tracks may enter `shape`."""
        hit = self._lift.get(id(shape))
        if hit is None:
            nets = set()
            if shape.owner_ref:
                if self._own_pad_nets is None:
                    self._own_pad_nets = graphic_open_nets(self.pcb_data)
                nets |= filled_graphic_lift_nets(
                    shape, self._own_pad_nets,
                    getattr(self.pcb_data, 'footprints', None) or {})
            if shape.net_id:
                nets.add(shape.net_id)
            hit = self._lift[id(shape)] = frozenset(nets)
        return hit

    def via_nets(self, shape) -> frozenset:
        """The nets whose vias may stand in `shape`."""
        fp = ((getattr(self.pcb_data, 'footprints', None) or {}).get(shape.owner_ref)
              if shape.owner_ref else None)
        if fp is not None and getattr(fp, 'net_tie_groups', None):
            return frozenset({shape.net_id}) if shape.net_id else frozenset()
        return self.track_nets(shape)

    def _order(self, x0, y0, x1, y1, q, clearance):
        """(index, shape, half stroke) to read, in list order: every shape, or
        -- a float clearance on a gate of many -- those _near the box"""
        hw = self._half_widths()
        if callable(clearance) or len(self.shapes) < self.INDEX_MIN:
            return zip(range(len(self.shapes)), self.shapes, hw)
        shapes = self.shapes
        return ((k, shapes[k], hw[k]) for k in self._near(x0, y0, x1, y1, q + clearance))

    def via_hit(self, x, y, size, net_id, clearance):
        """The first filled shape a through via at (x, y) would short or graze,
        or None. A via spans the stack, so every shape counts, on any layer."""
        for _k, sh, hw in self._order(x, y, x, y, size / 2.0, clearance):
            x0, y0, x1, y1 = sh._bbox
            need = size / 2.0 + (hw + (clearance(sh) if callable(clearance) else clearance))
            if x < x0 - need or x > x1 + need or y < y0 - need or y > y1 + need:
                continue
            if net_id in self.via_nets(sh):
                continue
            if sh.contains(x, y) or sh.boundary_distance(x, y) < need - 1e-6:
                return sh
        return None

    def segment_hit(self, x1, y1, x2, y2, width, layer, net_id, clearance):
        """The first filled shape on `layer` a track would short or graze, or
        None."""
        for _k, sh, hw in self._order(min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2), width / 2.0, clearance):
            if sh.layer != layer:
                continue
            x0, y0, xe, ye = sh._bbox
            need = width / 2.0 + (hw + (clearance(sh) if callable(clearance) else clearance))
            if (max(x1, x2) < x0 - need or min(x1, x2) > xe + need
                    or max(y1, y2) < y0 - need or min(y1, y2) > ye + need):
                continue
            if net_id in self.track_nets(sh):
                continue
            if sh.contains(x1, y1) or sh.contains(x2, y2):
                return sh
            if _segment_to_rings_distance(x1, y1, x2, y2, [list(sh.ring)]) < need - 1e-6:
                return sh
        return None


def filled_graphic_refusal(pcb_data, vias=(), clearance=0.0) -> str:
    """Why these not-yet-laid vias may not be laid ('' when they may): the
    first that shorts or grazes a filled graphic foreign to its net, as
    `FilledCopperGate` measures it. Free on a board with no filled graphic. A
    caller placing many vias keeps one gate instead."""
    gate = FilledCopperGate(pcb_data)
    if not gate:
        return ''
    for v in vias:
        sh = gate.via_hit(v.x, v.y, v.size, v.net_id, clearance)
        if sh is not None:
            net = (getattr(pcb_data, 'nets', None) or {}).get(sh.net_id)
            nm = net.name if net else (sh.owner_ref or 'no net')
            return (f"via at ({v.x:.3f},{v.y:.3f}) would short the filled "
                    f"{nm} graphic on {sh.layer}")
    return ''


# --- #1266: pad copper against ANOTHER part's footprint graphic copper -------
#
# A footprint's drawn copper (#908's `fp_poly` / `fp_line` on F.Cu or B.Cu: a
# SOT-89 tab, an antenna) reached placement and check_assembly only as the
# OUTLINE census above, never part against part: esp_prog C3 placed on U2's tab
# was `legal` to place_pose and `buildable` to check_assembly. One measurement,
# here, serves all three: check_drc grades its interior below, placement's pad
# census (`grade_pad_legality`) and its per-candidate gate
# (`LegalityContext.pair_shortfall`) call `pad_graphic_piece_overlap`, and
# check_assembly gates on the census's contacts.

class GraphicStroke:
    """One stroke of footprint graphic copper at a pose (#1266): the fields
    `check_pad_segment_overlap` reads, plus `drawn`, the stroke as DRAWN. A
    slotted record rather than a Segment copy, because the placement gate
    poses these per candidate.

    `width` is the MODELLED stroke (a stroke-0 fill is modelled at the track
    width, #962), and `drawn` the copper's real width, which is what the
    checker grades clearance at (`copper_width`, #1952) and what decides
    CONTACT: graded at the modelled width, every pad that abuts a stroke-0
    shape read as 0.15 mm deep in it."""
    __slots__ = ('start_x', 'start_y', 'end_x', 'end_y', 'width', 'layer',
                 'drawn')
    graphic = True
    net_id = 0

    def __init__(self, sx, sy, ex, ey, width, layer, drawn=None):
        self.start_x, self.start_y, self.end_x, self.end_y = sx, sy, ex, ey
        self.width = width
        self.layer = layer
        self.drawn = width if drawn is None else drawn


class GraphicPiece:
    """One SHAPE of a footprint's graphic copper, at one pose (#1266).

    `strokes` are its `GraphicStroke`s (a filled shape's perimeter, or a
    drawn line or arc), `filled` its `FilledGraphic` interior or None, `nets`
    the nets its owner's OWN pads give it (`filled_graphic_lift_nets`' rule:
    exactly one, or a declared tie group's), `tie` whether the owner declares
    a net tie, and `bbox` the copper's extent with the stroke half-width.
    """
    __slots__ = ('owner_ref', 'layer', 'strokes', 'filled', 'nets', 'bbox',
                 'tie')

    def __init__(self, owner_ref, layer, strokes, filled, nets, tie=False):
        self.owner_ref = owner_ref
        self.layer = layer
        self.strokes = strokes
        self.filled = filled
        self.nets = nets
        self.tie = tie
        hw = max((s.width for s in strokes), default=0.0) / 2.0
        xs = [v for s in strokes for v in (s.start_x, s.end_x)]
        ys = [v for s in strokes for v in (s.start_y, s.end_y)]
        if filled is not None:
            x0, y0, x1, y1 = filled._bbox
            xs += [x0, x1]
            ys += [y0, y1]
            if filled.circle is not None:
                cx, cy, r = filled.circle
                xs += [cx - r, cx + r]
                ys += [cy - r, cy + r]
        self.bbox = ((min(xs) - hw, min(ys) - hw, max(xs) + hw, max(ys) + hw)
                     if xs else None)

    def posed(self, move) -> 'GraphicPiece':
        """This piece with every point sent through `move(x, y) -> (x, y)`."""
        strokes = [GraphicStroke(*move(s.start_x, s.start_y),
                                 *move(s.end_x, s.end_y), s.width, s.layer,
                                 s.drawn)
                   for s in self.strokes]
        filled = None
        f = self.filled
        if f is not None:
            circ = None
            if f.circle is not None:
                cx, cy = move(f.circle[0], f.circle[1])
                circ = (cx, cy, f.circle[2])
            filled = FilledGraphic(tuple(move(x, y) for x, y in f.ring),
                                   f.layer, f.net_id, f.owner_ref, circ)
            filled.members = strokes
        return GraphicPiece(self.owner_ref, self.layer, strokes, filled,
                            self.nets, self.tie)


def _graphic_motion(fp):
    """`move(x, y)` taking a footprint's graphic copper from where it was
    PARSED to where the footprint is NOW (`_reposed_shape`'s transform), None
    when it has not moved (or has no parse pose), False when it changed side
    (a mirror this does not re-derive)."""
    pp = getattr(fp, 'parsed_pose', None)
    if not pp:
        return None
    x0, y0, r0, l0 = pp
    if fp.layer != l0:
        return False
    x1, y1, r1 = fp.x, fp.y, (fp.rotation or 0.0)
    dr = ((r1 - r0) + 180.0) % 360.0 - 180.0
    if abs(x1 - x0) < 1e-9 and abs(y1 - y0) < 1e-9 and abs(dr) < 1e-9:
        return None
    from kicad_parser import _global_to_local, local_to_global

    def move(gx, gy):
        lx, ly = _global_to_local(x0, y0, r0, gx, gy)
        return local_to_global(x1, y1, r1, lx, ly)
    return move


def footprint_graphic_pieces(pcb_data):
    """`(pieces, unmeasured)`: every FOOTPRINT's graphic copper as
    `GraphicPiece`s at its owner's CURRENT pose (#1266).

    Board-level art (`gr_*`, no owner) is not a part's copper and is left out.
    A part that changed side in memory is listed in `unmeasured`
    (`{'owner_ref', 'kind': 'moved-side', 'reason'}`) rather than graded where
    it no longer is. A piece's `nets` are read on the PARSED geometry, where
    the owner's pads and copper still agree.
    """
    fps = getattr(pcb_data, 'footprints', None) or {}
    own = graphic_own_pad_nets(pcb_data)
    pieces, unmeasured, motions = [], [], {}
    for shape in graphic_copper_shapes(pcb_data):
        owner = shape['owner']
        fp = fps.get(owner) if owner else None
        if fp is None:
            continue
        segs = shape['segs']
        strokes = [GraphicStroke(s.start_x, s.start_y, s.end_x, s.end_y,
                                 s.width, s.layer,
                                 getattr(s, 'drawn_width', None))
                   for s in segs]
        filled = None
        if any(getattr(s, 'graphic_ring', None) for s in segs):
            for sh in filled_graphic_shapes(_SegmentsOnly(segs)):
                filled = sh
                break
        nets = (filled_graphic_lift_nets(filled, own, fps) if filled is not None
                else filled_graphic_lift_nets(_SegmentsOnly(segs, owner), own,
                                              fps))
        if filled is not None:
            filled.members = strokes
        piece = GraphicPiece(owner, shape['layer'], strokes, filled, nets,
                             bool(getattr(fp, 'net_tie_groups', None)))
        if owner not in motions:
            motions[owner] = _graphic_motion(fp)
        move = motions[owner]
        if move is False:
            if not any(u['owner_ref'] == owner for u in unmeasured):
                unmeasured.append({'owner_ref': owner, 'kind': 'moved-side',
                                   'reason': 'the part changed side since '
                                             'parse; its copper is not '
                                             're-mirrored'})
            continue
        pieces.append(piece.posed(move) if move is not None else piece)
    return pieces, unmeasured


class _SegmentsOnly:
    """The two fields `filled_graphic_shapes` / `filled_graphic_lift_nets`
    read, over a plain list of graphic segments."""
    def __init__(self, segs, owner_ref=''):
        self.segments = segs
        self.members = segs
        self.owner_ref = owner_ref


def pad_graphic_piece_overlap(pad, piece: GraphicPiece, clearance: float,
                              routing_layers) -> Tuple[float, bool, bool]:
    """ONE pad's copper against ONE piece of another part's graphic copper
    (#1266): `(shortfall_mm, contact, inside)`.

    `shortfall_mm` is how far the pad falls short of `clearance` from the
    copper, 0.0 when clear: the strokes by `check_pad_segment_overlap` (the
    test check_drc grades pad-to-segment with) and the filled interior by
    depth, since a pad lying INSIDE a filled shape touches none of its
    strokes. `contact` is the copper TOUCHING the pad, whatever the nets --
    the assembly fact, judged on the stroke as DRAWN (`GraphicStroke.drawn`),
    as the shortfall is (`copper_width`, #1952). `inside`
    is the pad WHOLLY inside the filled interior: its centre in it and no
    stroke touching it. Margin 0. Nets are the caller's: `piece.nets` says
    which ones the copper is its owner's own.
    """
    best = 0.0
    contact = False
    # A pad merely TOUCHING a stroke-0 edge is a contact with no shortfall at
    # clearance 0, and the margin-0 test only hits above FP_EPS_MM: test at a
    # hair more than that, and take the hair back off the shortfall (#1952).
    hair = max(0.0, 2.0 * FP_EPS_MM - clearance)
    for s in piece.strokes:
        hit, over, _pt = check_pad_segment_overlap(pad, s, clearance + hair,
                                                   routing_layers, 0.0)
        if hit:
            if over - hair > best:
                best = over - hair
            drawn = getattr(s, 'drawn', None)
            if drawn is None:
                drawn = getattr(s, 'drawn_width', None)
            if drawn is None:
                drawn = s.width
            # `over` is width/2 + clearance - (pad edge to the centre line)
            if (copper_width(s) / 2.0 + clearance + hair - over
                    <= drawn / 2.0 + FP_EPS_MM):
                contact = True
    inside = False
    f = piece.filled
    if f is not None and f.layer in _expand_cu(pad.layers, routing_layers) \
            and f.contains(pad.global_x, pad.global_y):
        inside = not contact
        contact = True
        best = max(best, clearance + f.boundary_distance(pad.global_x,
                                                         pad.global_y))
    return best, contact, inside


def graphic_contact_is_stack(piece: GraphicPiece, pad_net: int,
                             contact: bool) -> bool:
    """Is a pad's CONTACT with another part's graphic copper a stack (#1266)?

    Any net -- two parts' copper in one place, check_assembly's
    pad_intersection argument -- except a pad of a NET TIE's own tied net on
    the tie's copper. That contact is what a net tie is FOR, and KiCad grades
    it clean: DIN_41612_Backplane's Kelvin ties NT1-NT4 sit on shunt
    resistors R3/R21's pads, while OpenWeatherStation's NT1 pad on NT2's
    copper (another net) is a `shorting_items`.
    """
    return bool(contact) and not (piece.tie and pad_net
                                  and pad_net in piece.nets)


#: What `footprint_graphic_pad_census` measures, carried in every report.
GRAPHIC_PAD_BASIS = (
    "each part's pad copper against every OTHER part's footprint graphic "
    "copper (fp_poly / fp_line / fp_arc / fp_rect / fp_circle on a copper "
    "layer, #908) on a shared layer: the strokes by check_drc's "
    "pad-to-segment test, a filled shape's interior by containment (#1181). "
    "A CONTACT is judged on the stroke as drawn and is a `stack` on ANY net "
    "(two parts' copper in one place, check_assembly's pad_intersection "
    "argument) except a net tie's own tied net on the tie's copper; the "
    "clearance shortfall is graded at the modelled stroke check_drc grades "
    "and skips a pad of the one net the copper's owner gives it. Board-level "
    "art is not measured, nor copper the parser does not model "
    "(graphic_copper_unmeasured)")


def footprint_graphic_pad_census(pcb_data, clearance: float,
                                 routing_layers=None,
                                 clearance_of=None) -> Dict[str, Any]:
    """Every pad that touches, or sits within clearance of, ANOTHER part's
    footprint graphic copper (#1266). `{'rows', 'unmeasured', 'basis'}`.

    One row per (pad, copper owner), worst piece first::

        {'pad_ref': 'C3.2', 'ref': 'C3', 'owner_ref': 'U2', 'layer': 'F.Cu',
         'net': 'GND', 'shortfall_mm': 1.03, 'contact': True,
         'inside_filled': True, 'same_net': False}

    `shortfall_mm` is the DIFFERENT-net clearance shortfall (0.0 when the pad
    is the copper's own net); `contact` is on any net. `clearance_of(pad,
    layer)`, when given, is the pair's requirement (placement passes its
    `PadClearanceModel`); else the flat `clearance`. Pads at the footprint's
    current `global_x/y`, copper re-posed with its owner (#962).
    """
    pieces, unmeasured = footprint_graphic_pieces(pcb_data)
    rows: List[Dict[str, Any]] = []
    if not pieces:
        return {'rows': rows, 'unmeasured': unmeasured,
                'basis': GRAPHIC_PAD_BASIS}
    if routing_layers is None:
        routing_layers = list(getattr(pcb_data.board_info, 'copper_layers',
                                      None) or ['F.Cu', 'B.Cu'])
    fps = getattr(pcb_data, 'footprints', None) or {}
    pads = []
    for key, fp in fps.items():
        for pd in fp.pads or ():
            if _pad_has_no_copper(pd):
                continue
            polys = getattr(pd, 'polygons', None)
            if polys:
                pts = [p for poly in polys for p in poly]
                bx = (min(p[0] for p in pts), min(p[1] for p in pts),
                      max(p[0] for p in pts), max(p[1] for p in pts))
            else:
                r = math.hypot(pd.size_x, pd.size_y) / 2.0
                bx = (pd.global_x - r, pd.global_y - r,
                      pd.global_x + r, pd.global_y + r)
            pads.append((key, pd, bx))
    nets = getattr(pcb_data, 'nets', None) or {}
    worst: Dict[Tuple[int, str], Dict[str, Any]] = {}
    reach0 = clearance
    for piece in pieces:
        x0, y0, x1, y1 = piece.bbox
        for key, pd, bx in pads:
            if key == piece.owner_ref:
                continue
            eff = (clearance_of(pd, piece.layer) if clearance_of is not None
                   else clearance)
            m = max(eff, reach0)
            if (bx[0] > x1 + m or bx[2] < x0 - m
                    or bx[1] > y1 + m or bx[3] < y0 - m):
                continue
            sf, contact, inside = pad_graphic_piece_overlap(
                pd, piece, eff, routing_layers)
            same = bool(pd.net_id) and pd.net_id in piece.nets
            diff_sf = 0.0 if same else sf
            if diff_sf <= FP_EPS_MM and not contact:
                continue
            k = (id(pd), piece.owner_ref)
            row = worst.get(k)
            if row is None:
                n = nets.get(pd.net_id)
                row = worst[k] = {
                    'pad_ref': f'{key}.{pd.pad_number}', 'ref': key,
                    'owner_ref': piece.owner_ref, 'layer': piece.layer,
                    'net': n.name if n else '',
                    'shortfall_mm': 0.0, 'contact': False, 'stack': False,
                    'inside_filled': False, 'same_net': True,
                    'net_tie': piece.tie}
            if diff_sf > row['shortfall_mm']:
                row['shortfall_mm'] = round(diff_sf, 4)
                row['layer'] = piece.layer
            row['contact'] = row['contact'] or contact
            row['stack'] = row['stack'] or graphic_contact_is_stack(
                piece, pd.net_id, contact)
            row['inside_filled'] = row['inside_filled'] or inside
            row['same_net'] = row['same_net'] and same
    rows = sorted(worst.values(),
                  key=lambda r: (-r['shortfall_mm'], r['pad_ref'],
                                 r['owner_ref']))
    return {'rows': rows, 'unmeasured': unmeasured,
            'basis': GRAPHIC_PAD_BASIS}


#: What `footprint_own_pad_census` measures, carried in every report.
OWN_PAD_BASIS = (
    "each footprint's own pads against each other, by check_drc's pad-to-pad "
    "test, on a shared copper layer. Exempt as KiCad exempts them: two pads "
    "on one net, two pads with one number (unless they carry two different "
    "real nets that are not both a pin's `unconnected-(...)` net), and two "
    "pads in one net_tie_pad_groups group. Two pads with no net are not "
    "graded (check_drc's same-net rule; KiCad grades them `clearance`). A "
    "`short` is a contact between two pads on real nets (KiCad: "
    "shorting_items); a contact with a no-net pad is `no_net` (KiCad: "
    "clearance, actual 0)")


def _pad_unconnected(pad) -> bool:
    """A pad KiCad gave a per-pin `unconnected-(...)` net."""
    return (getattr(pad, 'net_name', '') or '').startswith('unconnected-(')


def own_pad_pair_exemption(pa, pb, tie_groups=()) -> str:
    """Why two pads of ONE footprint are not graded against each other, or
    '' when they are (#1306). KiCad's own rules (DRC_TEST_PROVIDER_COPPER_
    CLEARANCE::testPadAgainstItem): one net; one logical pad (same number)
    unless it carries two real nets; a declared net-tie group. Two no-net
    pads are skipped as check_drc skips every same-net pair.

    `tie_groups` is the footprint's `net_tie_groups`."""
    if pa.net_id == pb.net_id:
        return 'same net' if pa.net_id else 'no net'
    na, nb = pa.pad_number, pb.pad_number
    if na and na == nb and (not pa.net_id or not pb.net_id
                            or (_pad_unconnected(pa) and _pad_unconnected(pb))):
        return 'same pad number'
    if na and nb and any(na in g and nb in g for g in tie_groups or ()):
        return 'net tie'
    return ''


def _own_pad_box(pad):
    """An axis-aligned box that holds the pad's copper, for the sweep."""
    polys = getattr(pad, 'polygons', None)
    if polys:
        pts = [p for poly in polys for p in poly]
        if pts:
            return (min(p[0] for p in pts), min(p[1] for p in pts),
                    max(p[0] for p in pts), max(p[1] for p in pts))
    if getattr(pad, 'rect_rotation', 0.0):
        r = math.hypot(pad.size_x, pad.size_y) / 2.0
        return (pad.global_x - r, pad.global_y - r,
                pad.global_x + r, pad.global_y + r)
    hx, hy = pad.size_x / 2.0, pad.size_y / 2.0
    return (pad.global_x - hx, pad.global_y - hy,
            pad.global_x + hx, pad.global_y + hy)


def footprint_own_pad_census(pcb_data, clearance: float = 0.0,
                             routing_layers=None, clearance_of=None,
                             contacts_only: bool = False,
                             clearance_margin: float = 0.05,
                             reach: float = None) -> Dict[str, Any]:
    """Pairs of ONE footprint's pads that touch, or sit within clearance,
    on two different nets (#1306). `{'rows', 'basis'}`.

    check_drc's pad-to-pad pass grades two DIFFERENT parts. A footprint's
    own pads were skipped on the premise that they are library geometry
    nothing changes -- which the placement writer broke (#1305 left pads
    carrying KiCad 6's `locked` token at their old angle, and steppenprobe
    U1 shipped 164 shorting pad pairs while check_drc, check_assembly and
    place_pose all read clean). This is the one measurement; check_drc,
    `legality.grade_pad_legality` (place_pose) and check_assembly read it.

    One row per pair, in footprint and pad order::

        {'ref': 'U1', 'pad_a': '1', 'pad_b': '2', 'index_a': 0,
         'index_b': 1, 'net_a': 'GND', 'net_b': '/OSCI', 'net_id_a': 1,
         'net_id_b': 7, 'layer': 'F.Cu', 'contact': True, 'short': True,
         'no_net': False, 'overlap_mm': 0.15, 'required_mm': 0.15,
         'pad_loc_a': (x, y), 'pad_loc_b': (x, y), 'closest_pt': (x, y)}

    `contact` is copper touching (check_pad_pad_overlap's distance 0, as
    `legality._exact_pad_stack` asks it); `short` a contact between two real
    nets. `index_a/b` index `footprint.pads`, so a pair can be found again
    on another board. `contacts_only` measures contact alone (the placement
    graders); otherwise a pair within `clearance_of(pad_a, pad_b)` (else the
    flat `clearance`) is a row too, `contact` False. `reach` bounds the
    sweep: the largest requirement a pair can have (default `clearance`).
    """
    if routing_layers is None:
        routing_layers = list(getattr(pcb_data.board_info, 'copper_layers',
                                      None) or ['F.Cu', 'B.Cu'])
    nets = getattr(pcb_data, 'nets', None) or {}
    eps = 1e-3
    m = eps if contacts_only else max(clearance, reach or 0.0) + 1e-6
    rows: List[Dict[str, Any]] = []
    for key, fp in (getattr(pcb_data, 'footprints', None) or {}).items():
        items = [(i, pd, _own_pad_box(pd)) for i, pd in enumerate(fp.pads or ())
                 if not _pad_has_no_copper(pd) and pd.size_x > 0
                 and pd.size_y > 0]
        if len(items) < 2:
            continue
        ties = [set(g) for g in (getattr(fp, 'net_tie_groups', None) or ())]
        items.sort(key=lambda t: (t[2][0], t[0]))
        found = []
        for s, (ia, pa, ba) in enumerate(items):
            for ib, pb, bb in items[s + 1:]:
                if bb[0] > ba[2] + m:
                    break
                if bb[1] > ba[3] + m or bb[3] < ba[1] - m or bb[2] < ba[0] - m:
                    continue
                if own_pad_pair_exemption(pa, pb, ties):
                    continue
                if contacts_only:
                    eff = 0.0
                    hit, over, pt = check_pad_pad_overlap(
                        pa, pb, eps, routing_layers, clearance_margin=0.0)
                    contact = bool(hit and over >= eps - 1e-9)
                    if not contact:
                        continue
                    over = 0.0
                else:
                    eff = (clearance_of(pa, pb) if clearance_of is not None
                           else clearance)
                    hit, over, pt = check_pad_pad_overlap(
                        pa, pb, eff, routing_layers, clearance_margin)
                    if not hit:
                        continue
                    contact = over >= eff - 1e-9
                found.append((ia, ib, pa, pb, eff, over, pt, contact)
                             if ia < ib else
                             (ib, ia, pb, pa, eff, over, pt, contact))
        for ia, ib, pa, pb, eff, over, pt, contact in sorted(
                found, key=lambda t: (t[0], t[1])):
            shared = [l for l in _expand_cu(pa.layers, routing_layers)
                      if l.endswith('.Cu')
                      and l in _expand_cu(pb.layers, routing_layers)]
            na, nb = nets.get(pa.net_id), nets.get(pb.net_id)
            no_net = not pa.net_id or not pb.net_id
            rows.append({
                'ref': key, 'pad_a': pa.pad_number, 'pad_b': pb.pad_number,
                'index_a': ia, 'index_b': ib,
                'net_a': na.name if na else '', 'net_b': nb.name if nb else '',
                'net_id_a': pa.net_id, 'net_id_b': pb.net_id,
                'layer': shared[0] if shared else '',
                'contact': contact, 'short': contact and not no_net,
                'no_net': no_net, 'overlap_mm': round(over, 4),
                'required_mm': eff,
                'pad_loc_a': (pa.global_x, pa.global_y),
                'pad_loc_b': (pb.global_x, pb.global_y),
                'closest_pt': pt})
    return {'rows': rows, 'basis': OWN_PAD_BASIS}


_GRAPHIC_OWN_PAD_NETS = {}  # set per check run beside _GRAPHIC_EFFECTIVE_NETS
_FOOTPRINT_OWN_COPPER_NETS = {}  # likewise; see footprint_own_copper_nets
_GRAPHIC_BRIDGES = set()  # likewise; see graphic_bridges


def graphic_bridges(pcb_data):
    """`{id(graphic segment)}` -- the pieces of a part's own net-less copper whose SHAPE touches pads of two or
    more of the part's nets that no declared net tie groups: a bridge between nets (#908's two-net rule, of a shape).

    KiCad gives a part's copper no net and grades every track and via against it. Its own pads' nets are lent to
    it here (`graphic_effective_nets`' pad arm) so that the part's own contact -- pad on art, which the footprint
    draws -- is not read as copper this tool laid. A shape that touches pads of two nets is no copper of either:
    the router lifts it for neither (`graphic_own_pad_nets`), so a track or a via of either net beside it is graded
    as KiCad grades it (`_graphic_pair_is_same_net`, partner not a pad). The pads' own contact stays the part's."""
    touched = _own_pad_touches(pcb_data)
    shape_nets = bridging_shape_nets(touched)
    out = set()
    for g, fp, _nets in touched:
        if g.net_id:
            continue
        sn = shape_nets[id(g)]
        if len(sn) > 1:
            tie = _net_tie_group_nets(fp, set(sn))
            if not (tie and sn <= tie):
                out.add(id(g))
    return out


class ForcedWindow:
    """One pad a bridging shape of its own part COVERS (forced_pad_windows): `pad`, `net_id` its net, `poly` its
    outline (shapely), `shape` the whole shape (shapely), `key` the shape's (_graphic_shape_key), `within` the shape's
    pieces that run along the pad's outline (a stretch of them inside it, its edge included)"""
    __slots__ = ('pad', 'net_id', 'poly', 'shape', 'key', 'within')

    def __init__(self, pad, poly, shape, key, within):
        self.pad, self.net_id, self.poly, self.shape, self.key, self.within = pad, pad.net_id, poly, shape, key, within


def _shape_polygon(members):
    """One drawn shape's copper (shapely): a filled one its outline grown by half its stroke as drawn, else its
    strokes"""
    from shapely.geometry import LineString, Polygon
    from shapely.ops import unary_union
    ring = next((getattr(m, 'graphic_ring', None) for m in members
                 if getattr(m, 'graphic_filled', False) and getattr(m, 'graphic_ring', None)), None)
    if ring and len(ring) >= 3:
        hw = max([(getattr(m, 'drawn_width', None) or 0.0) for m in members] + [0.0]) / 2.0
        poly = Polygon(ring)
        if not poly.is_valid:
            poly = poly.buffer(0)
        return poly.buffer(hw) if hw > 0 else poly
    return unary_union([LineString([(m.start_x, m.start_y), (m.end_x, m.end_y)]).buffer(max(m.width, 1e-6) / 2.0)
                        for m in members])


def forced_pad_windows(pcb_data):
    """`{shape key: [ForcedWindow]}` -- the pads a BRIDGING shape (`graphic_bridges`: a part's copper touching pads
    of two of its nets that no declared tie groups) COVERS: a pad of the part, of a net, on the shape's layer, whose
    whole outline lies under the shape. No copper reaches such a pad without touching the shape, and KiCad reports
    every connection to it (shorting items, `Polygon [<no net>]` against the track) -- a printed antenna's feed pad
    under its own polygon. The contact is forced by the footprint: the part of the shape inside that pad's outline is
    reached as the pad's copper, for the pad's net alone, and the rest of the shape stays closed to both nets
    (graphic_own_pad_nets lifts only the pieces within the window; check_drc accepts a contact there as a named,
    counted row, `forced_contact`). A pad the shape only partly covers has a landing clear of it, and stays as it was.
    Read once per board."""
    cache = pcb_data.__dict__.get('_forced_pad_windows')
    if cache is not None:
        return cache
    out = {}
    try:
        from shapely.geometry import LineString, Polygon
        from check_pads import pad_outline_polygon
        from net_queries import expand_pad_layers
    except ImportError:                                        # (no shapely: no window -- the shape stays closed)
        pcb_data.__dict__['_forced_pad_windows'] = out
        return out
    touched = _own_pad_touches(pcb_data)
    shape_nets = bridging_shape_nets(touched)
    shapes = {}
    for g, fp, _nets in touched:
        if g.net_id:
            continue
        sn = shape_nets.get(id(g), frozenset())
        if len(sn) < 2:
            continue
        tie = _net_tie_group_nets(fp, set(sn))
        if tie and sn <= tie:
            continue
        k = _graphic_shape_key(g) or ('item', id(g))
        shapes.setdefault(k, (fp, sn, []))[2].append(g)
    for k, (fp, sn, members) in shapes.items():
        layer = members[0].layer
        shape = None
        for pad in fp.pads:
            if pad.net_id not in sn or pad.pad_type == 'np_thru_hole':
                continue
            if layer not in expand_pad_layers(pad.layers or [], [layer]):
                continue
            if shape is None:
                shape = _shape_polygon(members)
            polys = getattr(pad, 'polygons', None) or [pad_outline_polygon(pad)]
            for pts in polys:
                if len(pts) < 3:
                    continue
                poly = Polygon(pts)
                if not poly.is_valid:
                    poly = poly.buffer(0)
                if poly.area <= 0 or poly.difference(shape).area > 1e-6 * poly.area:
                    continue
                grown = poly.buffer(1e-6)
                within = [m for m in members
                          if LineString([(m.start_x, m.start_y), (m.end_x, m.end_y)]).intersection(grown).length
                          > 1e-6]
                out.setdefault(k, []).append(ForcedWindow(pad, poly, shape, k, within))
    pcb_data.__dict__['_forced_pad_windows'] = out
    return out


def forced_window_edges(pcb_data):
    """The router's map's half of a forced pad (forced_pad_windows), as net-less part-copper segments stamped as
    any part copper is and never lifted: the edges of each such pad's outline that run INSIDE its shape -- where the
    shape goes on past the pad -- and the stretches beyond the pad of each piece lifted along it (a piece is lifted
    whole for the pad's net; these hold the rest of it). Copper of the pad's net comes into the pad through the
    lifted pieces and keeps its clearance from these, which is the checker's measure: the shape outside the pad, by
    the clearance."""
    out = []
    wins = [w for ws in forced_pad_windows(pcb_data).values() for w in ws]
    if not wins:
        return out
    from shapely.geometry import LineString
    from kicad_parser import Segment
    for w in wins:
        layer = w.within[0].layer if w.within else None
        if layer is None:
            owner = w.pad.component_ref
            layer = next((s.layer for s in pcb_data.segments
                          if getattr(s, 'owner_ref', '') == owner and getattr(s, 'graphic', False)), None)
        if layer is None:
            continue
        inner = LineString(list(w.poly.exterior.coords)).difference(w.shape.exterior.buffer(1e-4))
        parts = list(getattr(inner, 'geoms', [inner]))
        for m in w.within:
            beyond = LineString([(m.start_x, m.start_y), (m.end_x, m.end_y)]).difference(w.poly)
            parts += list(getattr(beyond, 'geoms', [beyond]))
        for part in parts:
            pts = list(getattr(part, 'coords', []))
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                if math.hypot(x1 - x0, y1 - y0) < 1e-6:
                    continue
                out.append(Segment(start_x=x0, start_y=y0, end_x=x1, end_y=y1, width=1e-3, layer=layer,
                                   net_id=0, graphic=True, owner_ref=w.pad.component_ref))
    return out


_FORCED_WINDOWS = {}  # set per check run beside _GRAPHIC_BRIDGES; see forced_pad_windows
_FORCED_SEEN = set()  # (id(copper), pad) of the forced contacts already accepted this run


def _forced_contact(g, net, geom, need):
    """The pad (forced_pad_windows) that makes this contact the footprint's own, or None: `g` a piece of a bridging
    shape, `net` and `geom` (shapely) the copper laid against it, `need` the pair's clearance less its grading
    tolerance. The copper stands on a pad of its net the shape covers, and off the rest of the shape -- the shape
    outside the pads of that net it covers -- by `need`."""
    wins = _FORCED_WINDOWS.get(_graphic_shape_key(g) or ('item', id(g)))
    if not wins:
        return None
    mine = [w for w in wins if w.net_id == net]
    if not mine:
        return None
    rest = mine[0].shape
    for w in mine:
        rest = rest.difference(w.poly)
    if not rest.is_empty and geom.distance(rest) < need:
        return None
    return next((w.pad for w in mine if geom.intersects(w.poly.buffer(need))), None)


def _forced_contact_row(pcb_data, pad, net, layer, loc, contact, copper, own=None):
    """The accepted row of a forced contact (`_forced_contact`), once per copper item and pad. KiCad reports it:
    where the copper overlaps the shape as `shorting_items`, or as `clearance` at actual 0 when it tests the net's
    copper first (measured, both on one board); short of the shape as `clearance`. `own`: `pad` is another part's, and
    this pad of the track's net lies on it as the board is given (PCBData.overlaid_pads)."""
    k = (id(copper), id(pad))
    if k in _FORCED_SEEN:
        return None
    _FORCED_SEEN.add(k)
    n = pcb_data.nets.get(net)
    return {'type': 'forced-contact',
            'net1': n.name if n else f'net_{net}',
            'pad_ref': f"{pad.component_ref}.{pad.pad_number}",
            'layer': layer, 'loc1': loc,
            'kicad_class': 'shorting_items' if contact else 'clearance',
            **({'own_pad_ref': f"{own.component_ref}.{own.pad_number}"} if own is not None else {}),
            'accepted': 'forced-contact'}


def _forced_accept(pcb_data, g, copper, net, layer, loc, eff, clearance_margin, gap):
    """`_forced_contact` for a pair the checker flags -- `g` a piece of part copper, `copper` a track or a via of
    `net` against it, `gap` the copper gap the pair's test measured (<= 0: contact). None when the footprint does
    not force it (the pair stays a violation), else its accepted row, or {} when this copper's row at this pad is
    already in"""
    if not _FORCED_WINDOWS or g is None or id(g) not in _GRAPHIC_BRIDGES or getattr(copper, 'graphic', False):
        return None
    from shapely.geometry import LineString, Point
    if hasattr(copper, 'start_x'):
        geom = LineString([(copper.start_x, copper.start_y), (copper.end_x, copper.end_y)]).buffer(
            max(copper.width, 1e-6) / 2.0)
    else:
        geom = Point(copper.x, copper.y).buffer(copper.size / 2.0)
    pad = _forced_contact(g, net, geom, eff - _grade_tol(eff, clearance_margin))
    if pad is None:
        return None
    return _forced_contact_row(pcb_data, pad, net, layer, loc, gap <= 0.0, copper) or {}


def footprint_own_copper_nets(pcb_data):
    """`{footprint key: frozenset(net_ids)}` -- the nets of a footprint's OWN
    pads that its own net-less copper touches (#995).

    KiCad gives a footprint's graphic copper no net, so it grades every contact
    between that copper and a net's copper as `shorting_items` (or `clearance`,
    short of contact) against `<no net>` -- esp_prog's SOT-89 tab against pad
    2's own track, and against pad 2 itself on the unrouted board. When the
    part's copper touches exactly ONE net's pads, that contact is the pad's own
    copper and nothing is shorted: check_drc waives it and publishes it as an
    accepted `footprint-own-copper` row, which kicad_drc_compare subtracts from
    KiCad's side.

    Pads only, never tracks or vias: a track that touches the art cannot make
    its own net "own" (a GND track on esp_prog's tab is a real GND short to
    `Net-(C1-Pad1)`, which KiCad reports in the same `<no net>` form). A part
    whose copper touches two nets' pads (an antenna fed and grounded, a solder
    jumper, a net tie) gets no single net, so nothing on it is accepted.
    Touch is judged at the segment endpoints, as `graphic_own_pad_nets` does.
    """
    out = {}
    fps = getattr(pcb_data, 'footprints', None) or {}
    for g in pcb_data.segments:
        if not getattr(g, 'graphic', False) or g.net_id:
            continue
        owner = getattr(g, 'owner_ref', '')
        fp = fps.get(owner) if owner else None
        if fp is None:
            continue
        nets = out.setdefault(owner, set())
        hw = g.width / 2.0
        for pd in fp.pads:
            # expanded against [layer]: `*.Cu` and `F&B.Cu` both count (#1046)
            if not pd.net_id or g.layer not in expand_pad_layers(pd.layers or [], [g.layer]):
                continue
            if min(point_to_pad_distance(g.start_x, g.start_y, pd),
                   point_to_pad_distance(g.end_x, g.end_y, pd)) <= hw + 1e-6:
                nets.add(pd.net_id)
    return {k: frozenset(v) for k, v in out.items()}


def _footprint_own_copper_owner(seg_a, seg_b, net_a, net_b) -> str:
    """The owning footprint's key when a WAIVED pair is a part's own net-less
    copper against the one net its own pads give it (#995), else ''.

    `seg_b` is None for a via or pad partner; only its net is read.
    """
    for g, other, other_net in ((seg_a, seg_b, net_b), (seg_b, seg_a, net_a)):
        if (g is None or not getattr(g, 'graphic', False) or g.net_id
                or not other_net or getattr(other, 'graphic', False)):
            continue
        owner = getattr(g, 'owner_ref', '')
        if owner and _FOOTPRINT_OWN_COPPER_NETS.get(owner) == frozenset((other_net,)):
            return owner
    return ''


def _footprint_own_copper_row(pcb_data, owner, net_id, layer, gap, pos):
    """The accepted row `_footprint_own_copper_owner` publishes (#995).

    `owner` is the file's reference (KiCad names the part that way), `net2` is
    KiCad's own spelling of the graphic's net, and `kicad_class` is the item
    KiCad raises: `shorting_items` at contact, `clearance` short of it.
    """
    fp = (getattr(pcb_data, 'footprints', None) or {}).get(owner)
    net = pcb_data.nets.get(net_id)
    return {'type': 'footprint-own-copper',
            'net1': net.name if net else f'net_{net_id}',
            'net2': '<no net>',
            'owner': getattr(fp, 'reference', '') or owner,
            'layer': layer,
            'gap_mm': round(gap, 4),
            'kicad_class': 'shorting_items' if gap <= 1e-6 else 'clearance',
            'loc1': (float(pos[0]), float(pos[1])),
            'accepted': 'footprint-own-copper'}


def _graphic_own_pad_pair(seg_a, seg_b, net_a, net_b) -> bool:
    """Is this pair "a footprint's own copper and its own pad's net"? (#908)

    Unlike `_graphic_pair_is_same_net` this cannot be satisfied by the item
    being tested: the map is built from the owning FOOTPRINT'S PADS, so a
    foreign track that merely touches the art never appears in it.
    """
    for g, other in ((seg_a, net_b), (seg_b, net_a)):
        if getattr(g, 'graphic', False) and                 other in _GRAPHIC_OWN_PAD_NETS.get(id(g), ()):
            return True
    return False


def _no_net_note(v) -> str:
    """`  (no net: a clearance issue, not a short)` when one side is netless.

    The `no_net` key follows the pad-pad idiom (a pad with no net cannot
    electrically short a net); without a printer arm it would be written and
    read by nothing, which is how a key becomes decoration.
    """
    return '  (no net: a clearance issue, not a short)' if v.get('no_net') else ''


def _fmt_item(v, key) -> str:
    """Printer-side: ` [Polygon(U2)]` when a violation carries that label."""
    lbl = v.get(key)
    return f' [{lbl}]' if lbl else ''


def graphic_item_label(seg) -> str:
    """How to NAME a piece of copper in a violation, KiCad's way (#908).

    A routed track is named by its net and that is enough. A copper GRAPHIC
    carries no net, so it reported as the anonymous `net_0` -- true, but it
    names no object on the board and a reader cannot find it. KiCad says
    "Polygon [<no net>] of U2 on F.Cu"; this says `Polygon(U2)`.

    Returns '' for anything that is not a graphic, so a caller can append it
    unconditionally.
    """
    if not getattr(seg, 'graphic', False):
        return ''
    owner = getattr(seg, 'owner_ref', '')
    return f'Polygon({owner})' if owner else 'Graphic'


def _graphic_shape_key(seg):
    """One copper graphic's identity, shared by every perimeter segment the
    parser cut it into (they carry its uuid); None for a track or a graphic
    with no uuid, which stays one item per segment."""
    if not getattr(seg, 'graphic', False):
        return None
    u = getattr(seg, 'uuid', None)
    return ('graphic', getattr(seg, 'owner_ref', ''), u) if u else None


def _append_per_item(violations, seen, row, a, b):
    """Append `row` for the pair (a, b), one row per pair of ITEMS as KiCad
    reports them (#1952): a filled shape's perimeter segments are one item, so
    a via beside two of its edges is one row, the worse one, not two."""
    ka, kb = _graphic_shape_key(a), _graphic_shape_key(b)
    if ka is None and kb is None:
        violations.append(row)
        return
    key = (row['type'], frozenset((ka or ('item', id(a)), kb or ('item', id(b)))))
    j = seen.get(key)
    if j is None:
        seen[key] = len(violations)
        violations.append(row)
    elif row['overlap_mm'] > violations[j]['overlap_mm']:
        violations[j] = row


def _graphic_pair_is_same_net(seg_a, seg_b, net_a, net_b, pad=False):
    """True when a pair involving copper GRAPHICS is the same electrical net
    under connectivity unification (see _build_graphic_unification). For a
    graphic-vs-graphic pair, two clusters sharing ANY effective net are one
    electrical net (eurorack's two jack arts both solder into the OUT nets).
    A part's copper that bridges pads of two nets (`graphic_bridges`) is the
    net of neither against a track or a via, as KiCad grades it; against a pad
    (`pad`: the partner is one) it keeps the part's own pads' nets."""
    if _GRAPHIC_EFFECTIVE_NETS is None:
        return False
    ga = seg_a is not None and getattr(seg_a, 'graphic', False)
    gb = seg_b is not None and getattr(seg_b, 'graphic', False)
    if ga and gb:
        ea = _GRAPHIC_EFFECTIVE_NETS.get(id(seg_a)) or set()
        eb = _GRAPHIC_EFFECTIVE_NETS.get(id(seg_b)) or set()
        return bool(ea & eb)
    for g, flag, other_net in ((seg_a, ga, net_b), (seg_b, gb, net_a)):
        if flag:
            if not pad and id(g) in _GRAPHIC_BRIDGES:
                return False
            eff = _GRAPHIC_EFFECTIVE_NETS.get(id(g))
            if eff is not None and other_net in eff:
                return True
    return False


def point_to_pad_distance(px: float, py: float, pad: Pad) -> float:
    """Edge-to-edge distance from a point to a pad's copper (0 if inside the
    copper). Handles custom-polygon pads, rounded/rect/circle/oval shapes, and
    diagonal (rect_rotation) pads -- the same geometry the pad-segment and
    pad-via checks use, factored out for reuse by the pad-pad check (#234)."""
    pad_polys = getattr(pad, 'polygons', None)
    if pad_polys:
        return _point_to_polys_distance(px, py, pad_polys)

    corner_radius = pad_corner_radius(pad)

    x, y = px, py
    if pad.rect_rotation:
        rad = math.radians(pad.rect_rotation)
        x, y = _into_pad_frame(x, y, pad, math.cos(rad), math.sin(rad))
    return point_to_rect_distance(x, y, pad.global_x, pad.global_y,
                                  pad.size_x / 2, pad.size_y / 2, corner_radius)


def point_depth_in_pad(px: float, py: float, pad: Pad) -> float:
    """Signed depth of a point in a pad's copper: the distance to the nearest
    point of the outline, positive inside, negative outside. Same shapes as
    point_to_pad_distance: custom polygons, rect / roundrect / circle / oval,
    rect_rotation."""
    pad_polys = getattr(pad, 'polygons', None)
    if pad_polys:
        for poly in pad_polys:
            if len(poly) >= 3 and _point_in_poly(px, py, poly):
                return min(point_to_segment_distance(px, py, *poly[i - 1], *poly[i])
                           for i in range(len(poly)))
        return -_point_to_polys_distance(px, py, pad_polys)
    cr = pad_corner_radius(pad)
    x, y = px, py
    if pad.rect_rotation:
        rad = math.radians(pad.rect_rotation)
        x, y = _into_pad_frame(x, y, pad, math.cos(rad), math.sin(rad))
    # rounded-box signed distance: the inner box (half-sides less the corner
    # radius) grown by the radius
    qx = abs(x - pad.global_x) - (pad.size_x / 2 - cr)
    qy = abs(y - pad.global_y) - (pad.size_y / 2 - cr)
    outside = math.hypot(max(qx, 0.0), max(qy, 0.0))
    return cr - outside - min(max(qx, qy), 0.0)


def _pad_perimeter_points(pad: Pad, n_per_side: int = 8) -> List[Tuple[float, float]]:
    """Sample points around a pad's copper perimeter in global coordinates.
    For custom-polygon pads, walk the real polygon edges; otherwise walk the
    (rotated) rounded-rect outline that matches point_to_pad_distance --
    circle/oval/roundrect corners are arcs, NOT the sharp bounding-box corners.
    Sampling the bbox made two non-touching circle pads read as overlapping
    (the corner sample sits sqrt(2)*r - r outside the real copper; issue #260,
    same phantom class as the #232 custom-pad bboxes). Used to measure pad-pad
    and pad-edge gaps by cross-sampling one pad's perimeter against the other
    shape's distance fn."""
    pad_polys = getattr(pad, 'polygons', None)
    if pad_polys:
        pts = []
        for poly in pad_polys:
            m = len(poly)
            for i in range(m):
                x1, y1 = poly[i]
                x2, y2 = poly[(i + 1) % m]
                for k in range(n_per_side):
                    t = k / n_per_side
                    pts.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
        return pts

    hx, hy = pad.size_x / 2, pad.size_y / 2
    cx, cy = pad.global_x, pad.global_y
    r = min(pad_corner_radius(pad), hx, hy)
    ix, iy = hx - r, hy - r  # half-extents of the straight (un-rounded) sections
    local = []
    edges = [((-ix, -hy), (ix, -hy)), ((hx, -iy), (hx, iy)),
             ((ix, hy), (-ix, hy)), ((-hx, iy), (-hx, -iy))]
    for (x1, y1), (x2, y2) in edges:
        if x1 == x2 and y1 == y2:
            continue  # fully-round side (circle/stadium): no straight section
        for k in range(n_per_side):
            t = k / n_per_side
            local.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
    if r > 0.0:
        # Quarter arcs joining the edges, centered on the inner-rect corners.
        for acx, acy, a0 in ((ix, -iy, -90.0), (ix, iy, 0.0),
                             (-ix, iy, 90.0), (-ix, -iy, 180.0)):
            for k in range(n_per_side):
                a = math.radians(a0 + 90.0 * k / n_per_side)
                local.append((acx + r * math.cos(a), acy + r * math.sin(a)))
    if pad.rect_rotation:
        rad = math.radians(pad.rect_rotation)
        c, s = math.cos(rad), math.sin(rad)
        return [(cx + lx * c - ly * s, cy + lx * s + ly * c) for lx, ly in local]
    return [(cx + lx, cy + ly) for lx, ly in local]


_PAD_GAP_CACHE: Dict[tuple, tuple] = {}


def pad_copper_gap(pad_a: Pad, pad_b: Pad) -> float:
    """EXACT edge-to-edge gap between two pads' copper, 0 where they touch or
    overlap (#1157). Not sampled: the perimeter cross-sampling the DRC
    passes use can miss an overlap shallower than an arc's chord sag, or two
    thin pads crossing between samples, which a join test asked at float
    epsilon cannot afford. Layers are the caller's business. Kept by the pair,
    as `_pad_perimeter_array` keeps an outline: every pass that grades a net
    asks its pads again, and between pads with outlines of their own the
    answer is thousands of edges."""
    key = (id(pad_a), id(pad_b))
    fp = (_pad_perimeter_fingerprint(pad_a), _pad_perimeter_fingerprint(pad_b))
    hit = _PAD_GAP_CACHE.get(key)
    if hit is not None and hit[2] is pad_a and hit[3] is pad_b and hit[0] == fp:
        return hit[1]
    if len(_PAD_GAP_CACHE) > 65536:
        _PAD_GAP_CACHE.clear()
    gap = _measured_pad_gap(pad_a, pad_b)
    _PAD_GAP_CACHE[key] = (fp, gap, pad_a, pad_b)
    return gap


def _measured_pad_gap(pad_a: Pad, pad_b: Pad) -> float:
    core_a, ra = _pad_copper_core(pad_a)
    core_b, rb = _pad_copper_core(pad_b)
    best = float('inf')
    for pa in core_a:
        for pb in core_b:
            # One polygon wholly inside the other crosses no edge.
            if _point_in_poly(pa[0][0], pa[0][1], pb) or \
                    _point_in_poly(pb[0][0], pb[0][1], pa):
                return 0.0
            na, nb = len(pa), len(pb)
            if max(na, nb) >= _MANY_SIDES:
                # (each side of the one with fewer against those of the other that can be nearest to it)
                few, many = (pa, pb) if na <= nb else (pb, pa)
                for i in range(len(few)):
                    a = (few[i], few[(i + 1) % len(few)])
                    for b in _sides_near(many, *a):
                        (p, q), (r, s) = (a, b) if few is pa else (b, a)
                        best = min(best, _seg_seg_dist_coords(*p, *q, *r, *s))
                continue
            for i in range(na):
                ax1, ay1 = pa[i]
                ax2, ay2 = pa[(i + 1) % na]
                for j in range(nb):
                    bx1, by1 = pb[j]
                    bx2, by2 = pb[(j + 1) % nb]
                    d = _seg_seg_dist_coords(ax1, ay1, ax2, ay2,
                                              bx1, by1, bx2, by2)
                    if d < best:
                        best = d
    if best == float('inf'):
        return best
    return max(0.0, best - ra - rb)


def segment_pad_gap(x1: float, y1: float, x2: float, y2: float, pad: Pad) -> float:
    """EXACT gap between a track's CENTRELINE (x1, y1)-(x2, y2) and a pad's
    copper, 0 where the centreline enters it: the segment twin of
    pad_copper_gap, on the same shape (_pad_copper_core: custom polygons,
    round corners, tilt). A track of width w overlaps the pad's copper by
    w/2 - gap, wherever along it -- a track passing through a pad with both
    ends outside it included. Not sampled, so a corner graze is measured, not
    stepped over. Layers are the caller's business."""
    core, radius = _pad_copper_core(pad)
    best = float('inf')
    for poly in core:
        if not poly:
            continue
        # A centreline end inside the core is on the copper; one crossing the
        # core meets an edge (distance 0) below.
        if _point_in_poly(x1, y1, poly) or _point_in_poly(x2, y2, poly):
            return 0.0
        for (ax, ay), (bx, by) in _sides_near(poly, (x1, y1), (x2, y2)):
            d = _seg_seg_dist_coords(x1, y1, x2, y2, ax, ay, bx, by)
            if d < best:
                best = d
    if best == float('inf'):
        return best
    return max(0.0, best - radius)


def _pad_has_no_copper(pad: Pad) -> bool:
    """True for pads with no copper to clearance-check: NPTH mechanical holes
    (KiCad lists *.Cu on them for hole keep-out, but an np_thru_hole pad carries
    no ring -- its 'size' is just the mask opening) and pads declaring no copper
    layer at all. Their drill still matters and is covered by the hole checks
    (copper-to-hole, drill-to-drill); flagging their phantom 'copper' against
    neighbouring pads made KiCad-clean boards fail (issue #260)."""
    if getattr(pad, 'pad_type', '') == 'np_thru_hole':
        return True
    return not any(l == '*.Cu' or l.endswith('.Cu') for l in pad.layers)


def _pad_land_is_clear(pad: Pad) -> bool:
    """True when the copper passes (pad to track, pad to via, pad to pad) have
    nothing of this pad to grade. `_pad_has_no_copper` takes every unplated
    hole for a bare one; an unplated hole whose land is wider than its drill
    has a copper ring, and KiCad holds other nets' tracks, vias and pads off it
    by the copper clearance (asked of kicad-cli 10.0.6: a ring on both faces
    or on one, a square land). `kicad_parser.pad_is_bare_hole` is the router's
    test for it (#2304). The hole's own floors stay with `_pad_has_no_copper`."""
    if getattr(pad, 'pad_type', '') == 'np_thru_hole':
        return pad_is_bare_hole(pad)
    return _pad_has_no_copper(pad)


# Sweep item 5 (#625 follow-up): the pad-pad and pad-touch passes ran 64
# scalar point_to_pad_distance calls per candidate pair (~2.5M per grade).
# Perimeter samples are memoized per pad (built by the SAME scalar sampler,
# so the values are identical), and each pair runs one broadcast of the
# multiply-squared kernel that NOMINATES minimal/borderline samples; the
# verdict/returned distance is recomputed on those with the scalar itself
# (**2 = libm pow rounds 1 ULP apart on rare values).
_PAD_PERIMETER_CACHE: Dict[int, tuple] = {}


def _pad_perimeter_fingerprint(pad) -> tuple:
    """Everything `_pad_perimeter_points` reads off `pad`, so a cache hit is
    served only for the outline it would recompute. Position and size alone
    let a pad turned about its own centre -- a copy turned 30 -> 330 degrees,
    or the SAME pad turned in place -- read the old outline: `rect_rotation`,
    the shape, the corner ratio and the custom polygons are part of it. The
    polygons list rides in by reference (callers reassign it, never edit it),
    so an unchanged pad compares it by identity, a reassigned one by its
    vertices."""
    return (pad.pad_number, round(pad.global_x, 9), round(pad.global_y, 9),
            round(pad.size_x, 9), round(pad.size_y, 9),
            getattr(pad, 'shape', None),
            getattr(pad, 'roundrect_rratio', None),
            getattr(pad, 'rect_rotation', 0.0),
            getattr(pad, 'polygons', None))


def _pad_perimeter_array(pad):
    # Keyed by id(), so the entry HOLDS the pad (#1127): a freed pad's id is
    # reused by the next object allocated, and the placement gate poses
    # short-lived pad copies. The fingerprint is the outline's every input.
    key = id(pad)
    fp = _pad_perimeter_fingerprint(pad)
    hit = _PAD_PERIMETER_CACHE.get(key)
    if hit is not None and hit[2] is pad and hit[0] == fp:
        return hit[1]
    pts = _pad_perimeter_points(pad)
    arr = (np.array([p[0] for p in pts], dtype=np.float64),
           np.array([p[1] for p in pts], dtype=np.float64), pts)
    if len(_PAD_PERIMETER_CACHE) > 4096:
        _PAD_PERIMETER_CACHE.clear()
    _PAD_PERIMETER_CACHE[key] = (fp, arr, pad)
    return arr


def _pad_dist_d2_proxy(xs, ys, pad):
    """Squared-distance PROXY from points to a pad's copper via multiply
    kernels -- monotone with the scalar point_to_pad_distance to within 1 ULP
    (used only to nominate candidates; verdicts recompute the scalar)."""
    polys = getattr(pad, 'polygons', None)
    if polys:
        arrays = _polys_edge_arrays(polys)
        if arrays is None:
            return np.full(xs.shape, np.inf)
        px1, py1, pdx, pdy, plen_sq = arrays
        d2 = _pt_edges_d2(xs[:, None], ys[:, None], px1[None, :], py1[None, :],
                          pdx[None, :], pdy[None, :], plen_sq[None, :]).min(axis=1)
        inside = np.zeros(xs.shape, dtype=bool)
        for poly in polys:
            P = np.asarray(poly, dtype=np.float64)
            if len(P) < 2:
                continue
            yi = P[:, 1][None, :]; yj = np.roll(P[:, 1], 1)[None, :]
            xi = P[:, 0][None, :]; xj = np.roll(P[:, 0], 1)[None, :]
            cond = (yi > ys[:, None]) != (yj > ys[:, None])
            with np.errstate(divide='ignore', invalid='ignore'):
                xint = (xj - xi) * (ys[:, None] - yi) / (yj - yi) + xi
                crossing = cond & (xs[:, None] < xint)
            inside |= (np.count_nonzero(crossing, axis=1) & 1).astype(bool)
        return np.where(inside, 0.0, d2)
    corner_radius = pad_corner_radius(pad)
    x, y = xs, ys
    if pad.rect_rotation:
        rad = math.radians(pad.rect_rotation)
        cos_r, sin_r = math.cos(rad), math.sin(rad)
        dx0 = xs - pad.global_x
        dy0 = ys - pad.global_y
        x = pad.global_x + dx0 * cos_r + dy0 * sin_r
        y = pad.global_y - dx0 * sin_r + dy0 * cos_r
    rel_x = np.abs(x - pad.global_x)
    rel_y = np.abs(y - pad.global_y)
    half_x, half_y = pad.size_x / 2, pad.size_y / 2
    dxe = np.maximum(0.0, rel_x - half_x)
    dye = np.maximum(0.0, rel_y - half_y)
    d = np.sqrt(dxe * dxe + dye * dye)
    if corner_radius > 0:
        inner_x = half_x - corner_radius
        inner_y = half_y - corner_radius
        corner = (rel_x > inner_x) & (rel_y > inner_y)
        cdx = rel_x - inner_x
        cdy = rel_y - inner_y
        d = np.where(corner,
                     np.maximum(0.0, np.sqrt(cdx * cdx + cdy * cdy) - corner_radius),
                     d)
    return d * d


def check_pad_pad_overlap(pad1: Pad, pad2: Pad, clearance: float,
                          routing_layers: List[str],
                          clearance_margin: float = 0.05
                          ) -> Tuple[bool, float, Optional[Tuple[float, float]]]:
    """Check if two pads of different nets are below clearance (or overlap/short)
    on a shared copper layer (issue #234). KiCad flags these as clearance /
    shorting_items; check_drc previously only had pad-segment and pad-via passes.

    Distance is edge-to-edge, computed by cross-sampling each pad's perimeter
    against the other pad's exact distance function (rect/roundrect/circle +
    rect_rotation, or the real polygon for custom pads -- avoiding the #232
    bounding-box phantom-hit caveat).

    Returns (has_violation, overlap_mm, closest_point).
    """
    l1 = _expand_cu(pad1.layers, routing_layers)
    l2 = _expand_cu(pad2.layers, routing_layers)
    shared = any(l in l2 and l.endswith('.Cu') for l in l1)
    if not shared:
        return False, 0.0, None

    # Nominate minimal samples with the broadcast proxy, then recompute the
    # winners with the scalar in the scalar's own order (pad1 samples then
    # pad2's, strict first-minimum) -- byte-identical returns.
    x1a, y1a, pts1 = _pad_perimeter_array(pad1)
    x2a, y2a, pts2 = _pad_perimeter_array(pad2)
    d2a = _pad_dist_d2_proxy(x1a, y1a, pad2) if len(x1a) else np.empty(0)
    d2b = _pad_dist_d2_proxy(x2a, y2a, pad1) if len(x2a) else np.empty(0)
    m = min(d2a.min() if len(d2a) else np.inf, d2b.min() if len(d2b) else np.inf)
    best = float('inf')
    best_pt = None
    if np.isfinite(m):
        thr = m + 8 * np.spacing(m)
        for d2, pts, other in ((d2a, pts1, pad2), (d2b, pts2, pad1)):
            if not len(d2):
                continue
            for i in np.nonzero(d2 <= thr)[0]:
                px, py = pts[i]
                d = point_to_pad_distance(px, py, other)
                if d < best:
                    best = d
                    best_pt = (px, py)

    overlap = clearance - best
    _tol = _grade_tol(clearance, clearance_margin)
    if overlap > _tol:
        return True, overlap, best_pt
    return False, _within_margin(overlap, _tol), None


#: How far a net-tie contact may stand off the tied net's own pad and still be
#: waived: one 0.01 mm sample step plus KiCad's collision epsilon headroom.
NET_TIE_CONTACT_EPS = 0.011
#: The one contact KiCad itself asks about (`net_tie_contacts`) may stand off it by
#: KICAD_DRC_EPSILON_MM (0.45 um was accepted, 0.55 reported).


def net_tie_contact_point(partner_pad, px, py):
    """Where copper centred at (px, py) meets a net-tie PARTNER pad: the
    closest point ON the partner's rectangle (the point itself when inside).
    KiCad waives the contact when this lies on the tied net's own pad; the
    grader (_net_tie_span_waived) and the router's net-tie corridor
    (obstacle_map._compute_net_tie_corridors, #1728) both ask it here."""
    if getattr(partner_pad, 'polygons', None):
        # (a pad drawn as polygons: their edges, not the rectangle round them)
        if point_to_pad_distance(px, py, partner_pad) <= 0:
            return (px, py)

        return _nearest_on([(a, b) for poly in partner_pad.polygons for a, b in zip(poly, [*poly[1:], poly[0]])], px, py)
    rot = getattr(partner_pad, 'rect_rotation', 0.0) or 0.0
    dx, dy = px - partner_pad.global_x, py - partner_pad.global_y
    if rot:
        r = math.radians(rot)
        c, s = math.cos(r), math.sin(r)
        lx, ly = dx * c + dy * s, -dx * s + dy * c
    else:
        lx, ly = dx, dy
    hx, hy = partner_pad.size_x / 2, partner_pad.size_y / 2
    qx, qy = max(-hx, min(hx, lx)), max(-hy, min(hy, ly))
    if rot:
        r = math.radians(rot)
        c, s = math.cos(r), math.sin(r)
        return (partner_pad.global_x + qx * c - qy * s,
                partner_pad.global_y + qx * s + qy * c)
    return (partner_pad.global_x + qx, partner_pad.global_y + qy)


def net_tie_contact_points(partner_pad, xs, ys):
    """net_tie_contact_point of many points at once, (N, 2): the same points. (Of a pad drawn as polygons the edges as near as the nearest are found
    for all of them together, and those few are asked one by one)"""
    import numpy as np
    from obstacle_map import _pad_dist_le_batch
    points = list(zip(np.asarray(xs, dtype=float).tolist(), np.asarray(ys, dtype=float).tolist()))
    polygons = getattr(partner_pad, 'polygons', None)
    if not polygons or not points:
        return np.array([net_tie_contact_point(partner_pad, *q) for q in points], dtype=float).reshape(-1, 2)
    edges = [(a, b) for poly in polygons for a, b in zip(poly, [*poly[1:], poly[0]])]
    (ax, ay), (bx, by) = (np.array([e[k] for e in edges], dtype=float).T for k in (0, 1))
    dx, dy = bx - ax, by - ay
    d2 = np.where(dx * dx + dy * dy, dx * dx + dy * dy, 1.0)
    out, on_it = [], _pad_dist_le_batch(xs, ys, partner_pad, 0.0).tolist()
    for s in range(0, len(points), 1024):
        q = np.array(points[s:s + 1024])
        px, py = q[:, :1], q[:, 1:]
        k = np.clip(((px - ax) * dx + (py - ay) * dy) / d2, 0.0, 1.0)
        off = np.hypot(ax + k * dx - px, ay + k * dy - py)
        for (x, y), near, on in zip(points[s:s + 1024], off <= off.min(axis=1, keepdims=True) + 1e-9, on_it[s:s + 1024]):
            out.append((x, y) if on else _nearest_on([edges[e] for e in np.flatnonzero(near)], x, y))
    return np.array(out, dtype=float)


def _nearest_on(edges, px, py):
    """the point of those edges, [(a, b)], nearest to (px, py); of several as near the first"""
    def on(a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        d2 = dx * dx + dy * dy
        k = min(1.0, max(0.0, ((px - a[0]) * dx + (py - a[1]) * dy) / d2)) if d2 else 0.0
        return a[0] + k * dx, a[1] + k * dy
    return min((on(a, b) for a, b in edges), key=lambda q: math.dist(q, (px, py)))


def tie_contact_on_edge(partner_pad) -> bool:
    """Whether KiCad places a net tie's contact on the edge of this PARTNER pad (a rectangle, however turned, and a pad drawn as
    polygons) or on the track's centre line (circle, oval, rounded rectangle)."""
    return getattr(partner_pad, 'shape', '') == 'rect' or bool(getattr(partner_pad, 'polygons', None))


def net_tie_contacts(partner_pad, seg) -> list:
    """[(x, y)]: where KiCad places the contact of track `seg` with a net tie's PARTNER pad, to ask whether it lies on the net's
    own pad; [] where the track runs right across, which is a short. Measured, kicad-cli 10.0.6, 200 tracks at ties of a dozen
    shapes: an end of the track in the pad is the contact; else it is the point of the pad's edge nearest to the track, or the
    point of the track's centre line nearest to the pad (`tie_contact_on_edge`), every one of them where the track runs along
    the pad."""
    ends = [(seg.start_x, seg.start_y), (seg.end_x, seg.end_y)]
    inside = [q for q in ends if point_to_pad_distance(*q, partner_pad) <= 0]
    if inside:
        return inside
    n = max(2, int(math.dist(*ends) / 0.01) + 1)
    line = [tuple(a + (b - a) * i / n for a, b in zip(*ends)) for i in range(n + 1)]
    line.append(check_pad_segment_overlap(partner_pad, seg, 1e3, [seg.layer])[2] or ends[0])
    off = [point_to_pad_distance(*q, partner_pad) for q in line]
    if min(off) <= 0:
        return []
    near = [q for q, d in zip(line, off) if d <= min(off) + 1e-7]
    return [net_tie_contact_point(partner_pad, *q) for q in near] if tie_contact_on_edge(partner_pad) else near


def kicad_tests_tie_waiver(seg, partner_pad) -> bool:
    """Does KiCad apply its net-tie waiver to this (track, partner pad) pair?

    Measured on kicad-cli 10.0.6 (#1737), not read from KiCad's source: for a
    partner that is not a plain axis-aligned rect (a roundrect or oval was
    measured), KiCad waives a tied net's contact (the per-contact rule
    _net_tie_span_waived models) only when the track's uuid sorts BEFORE the
    partner pad's. When it sorts after, every contact of the pair is
    reported as shorting_items, even one lying wholly on the tied net's own
    pad: same geometry, same file position, and the verdict flips at exactly
    the partner pad's uuid. A rect partner was waived in both orders. Any
    other shape (custom, chamfered, a rotated rect) is treated as the
    roundrect, unmeasured. True when either uuid is unknown (the router's
    copper before it is written), so router-side gates keep the geometric
    rule."""
    a = (getattr(seg, 'uuid', '') or '').lower()
    b = (getattr(partner_pad, 'uuid', '') or '').lower()
    if not a or not b or a < b:
        return True
    return (getattr(partner_pad, 'shape', '') == 'rect'
            and not (getattr(partner_pad, 'rect_rotation', 0.0) or 0.0)
            and not getattr(partner_pad, 'polygons', None))


def net_tie_landing_forced(pcb_data, seg_net: int, partner_pad) -> bool:
    """True when every pad of `seg_net` tied to `partner_pad` lies inside the
    partner's copper (sampled), so no copper can reach the tied net's pad
    without contacting the partner -- the footprint, not the route, puts the
    contact there (#1737; the Kelvin tab nested in its shunt pad)."""
    fp = pcb_data.footprints.get(getattr(partner_pad, 'component_ref', None))
    if fp is None or not getattr(fp, 'net_tie_groups', None):
        return False
    by_num = {}
    for p in fp.pads:
        by_num.setdefault(p.pad_number, []).append(p)
    own = []
    for group in fp.net_tie_groups:
        members = [p for num in group for p in by_num.get(num, [])]
        if any(p is partner_pad for p in members):
            own.extend(p for p in members if p.net_id == seg_net)
    if not own:
        return False
    n = 9
    for p in own:
        hx, hy = p.size_x / 2, p.size_y / 2
        for i in range(n):
            for j in range(n):
                x = p.global_x - hx + 2 * hx * i / (n - 1)
                y = p.global_y - hy + 2 * hy * j / (n - 1)
                if point_to_pad_distance(x, y, p) > 1e-9:
                    continue        # outside this pad's own copper
                if point_to_pad_distance(x, y, partner_pad) > NET_TIE_CONTACT_EPS:
                    return False    # a part of the own pad off the partner
    return True


def _net_tie_order_row(pcb_data, seg, seg_net, pad, contact: bool):
    """The accepted row for a net-tie contact KiCad reports only because of
    item order, at a pad the footprint nests in its partner (#1737)."""
    net1 = pcb_data.nets.get(pad.net_id)
    net2 = pcb_data.nets.get(seg_net)
    return {'type': 'net-tie-order',
            'net1': net1.name if net1 else f'net_{pad.net_id}',
            'net2': net2.name if net2 else f'net_{seg_net}',
            'pad_ref': f"{pad.component_ref}.{pad.pad_number}",
            'layer': seg.layer,
            'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
            'loc1': (pad.global_x, pad.global_y),
            'kicad_class': 'shorting_items' if contact else 'clearance',
            'accepted': 'net-tie-order'}


def _net_tie_span_waived(pcb_data, seg, seg_net: int, partner_pad, clearance: float) -> bool:
    """True when a tie-net segment's collision with its net-tie PARTNER pad is
    the KiCad-legal local contact: every sample of the segment whose copper
    reaches the partner keeps that copper within the tied net's OWN pad of the
    same footprint group (KiCad DRC_ENGINE::IsNetTieExclusion -- the collision
    point must lie on the own pad)."""
    fp = pcb_data.footprints.get(getattr(partner_pad, 'component_ref', None))
    if fp is None or not getattr(fp, 'net_tie_groups', None):
        return False
    by_num = {}
    for p in fp.pads:
        by_num.setdefault(p.pad_number, []).append(p)
    own_pads = []
    for group in fp.net_tie_groups:
        members = [p for num in group for p in by_num.get(num, [])]
        if any(p is partner_pad for p in members):
            own_pads.extend(p for p in members if p.net_id == seg_net)
    if not own_pads:
        return False
    # The collision positions are where the track's COPPER meets the partner
    # pad -- approximated per sample by the closest point ON the partner (the
    # sample itself when inside). KiCad waives when the contact lies on the
    # own pad; near-clearance spans whose contact projection stays on the own
    # pad are accepted (the human cynthion escape), while a track ploughing
    # through the partner's heart has interior contact points far from the
    # own pad and stays flagged.
    def _cp_on_partner(px, py):
        return net_tie_contact_point(partner_pad, px, py)

    half_w = seg.width / 2
    n = max(2, int(math.hypot(seg.end_x - seg.start_x, seg.end_y - seg.start_y) / 0.01) + 1)
    eps = NET_TIE_CONTACT_EPS
    contacts = []
    best_d, best_pt = 1e9, None
    for i in range(n + 1):
        t = i / n
        px = seg.start_x + (seg.end_x - seg.start_x) * t
        py = seg.start_y + (seg.end_y - seg.start_y) * t
        d = point_to_pad_distance(px, py, partner_pad)
        if d < half_w:  # copper genuinely reaches the partner here
            contacts.append(_cp_on_partner(px, py))
        if d < best_d:
            best_d, best_pt = d, (px, py)
    if not contacts:
        # Pure clearance graze, no copper contact: test the deepest sample's
        # projection onto the partner.
        if best_pt is None:
            return False
        contacts = [_cp_on_partner(best_pt[0], best_pt[1])]

    def on_own(q, off):
        return any(point_to_pad_distance(*q, own) <= off for own in own_pads)
    # ... and the one contact KiCad asks about lies on the own pad as KiCad has it
    asked = net_tie_contacts(partner_pad, seg)
    return bool(asked) and all(on_own(q, KICAD_DRC_EPSILON_MM) for q in asked) and all(on_own(q, eps) for q in contacts)


def segment_to_pad_copper_distance(x1: float, y1: float, x2: float, y2: float,
                                   pad) -> float:
    """Edge distance from segment (x1, y1)-(x2, y2) to `pad`'s COPPER, measured
    as check_pad_segment_overlap measures it: a custom pad's polygons, else its
    rectangle in the pad's own frame (a tilted pad's `rect_rotation`) with the
    shape's corner radius (`pad_corner_radius`: a circle or oval is exact).
    For a generator's own clearance test, so it refuses only what this checker
    flags: a round pad read as its bounding square refused legal copper beside
    it (#2004, #2010). Callers skip an NPTH pad, which has no copper."""
    polys = getattr(pad, 'polygons', None)
    if polys:
        return _segment_to_polys_distance(x1, y1, x2, y2, polys)[0]
    rot = getattr(pad, 'rect_rotation', 0.0) or 0.0
    if rot:
        rad = math.radians(rot)
        cr, sr = math.cos(rad), math.sin(rad)
        x1, y1 = _into_pad_frame(x1, y1, pad, cr, sr)
        x2, y2 = _into_pad_frame(x2, y2, pad, cr, sr)
    return segment_to_rect_distance(x1, y1, x2, y2, pad.global_x, pad.global_y,
                                    pad.size_x / 2, pad.size_y / 2,
                                    pad_corner_radius(pad))[0]


def check_pad_segment_overlap(pad: Pad, seg: Segment, clearance: float,
                               routing_layers: List[str],
                               clearance_margin: float = 0.05) -> Tuple[bool, float, Optional[Tuple[float, float]]]:
    """Check if a segment is too close to a pad on the same layer.

    Args:
        pad: Pad object with global_x, global_y, size_x, size_y, layers
        seg: Segment to check against
        clearance: Minimum clearance in mm
        routing_layers: List of routing layer names (for expanding *.Cu wildcards)
        clearance_margin: Fraction of clearance to use as tolerance (default 0.05 = 5%).

    Returns:
        (has_violation, overlap_mm, closest_point_on_segment)
    """
    # Expand pad layers (handles *.Cu wildcards)
    expanded_layers = _expand_cu(pad.layers, routing_layers)

    # Check if segment is on a layer the pad is on
    if seg.layer not in expanded_layers:
        return False, 0.0, None
    # A padstack's copper on that layer, as KiCad measures it: the pad's own
    # model is the largest over its layers.
    pad = pad_on_layer(pad, seg.layer)

    # Custom comb/finger pads: measure against the real copper polygon(s), not the
    # bounding box, so a track legitimately threading a finger channel is not
    # flagged (issue #188).
    pad_polys = getattr(pad, 'polygons', None)
    if pad_polys:
        dist_to_pad, closest_pt = _segment_to_polys_distance(
            seg.start_x, seg.start_y, seg.end_x, seg.end_y, pad_polys)
        required_dist = copper_width(seg) / 2 + clearance
        overlap = required_dist - dist_to_pad
        _tol = _grade_tol(clearance, clearance_margin)
        if overlap > _tol:
            return True, overlap, closest_pt
        return False, _within_margin(overlap, _tol), None

    # Corner radius based on pad shape (circle/oval use min dimension, roundrect uses rratio)
    corner_radius = pad_corner_radius(pad)

    # Calculate distance from segment to rectangular pad (with optional rounded
    # corners). For diagonal pads, rotate the segment into the pad's local frame
    # so the axis-aligned rect distance is exact (distance is rotation-invariant).
    sx0, sy0, ex0, ey0 = seg.start_x, seg.start_y, seg.end_x, seg.end_y
    if pad.rect_rotation:
        rad = math.radians(pad.rect_rotation)
        cos_r, sin_r = math.cos(rad), math.sin(rad)
        sx0, sy0 = _into_pad_frame(sx0, sy0, pad, cos_r, sin_r)
        ex0, ey0 = _into_pad_frame(ex0, ey0, pad, cos_r, sin_r)
    dist_to_pad, closest_pt = segment_to_rect_distance(
        sx0, sy0, ex0, ey0,
        pad.global_x, pad.global_y, pad.size_x / 2, pad.size_y / 2,
        corner_radius
    )
    if pad.rect_rotation and closest_pt is not None:
        # Report the closest point back in the global frame (R(+rect_rotation)).
        cdx = closest_pt[0] - pad.global_x
        cdy = closest_pt[1] - pad.global_y
        closest_pt = (pad.global_x + cdx * cos_r - cdy * sin_r,
                      pad.global_y + cdx * sin_r + cdy * cos_r)

    # Required clearance: segment half-width + clearance
    # (dist_to_pad is already edge-to-edge from pad)
    required_dist = copper_width(seg) / 2 + clearance
    overlap = required_dist - dist_to_pad

    tolerance = _grade_tol(clearance, clearance_margin)
    if overlap > tolerance:
        return True, overlap, closest_pt

    return False, _within_margin(overlap, tolerance), None


def check_pad_via_overlap(pad: Pad, via: Via, clearance: float,
                          routing_layers: List[str],
                          clearance_margin: float = 0.05) -> Tuple[bool, float]:
    """Check if a via is too close to a pad.

    Args:
        pad: Pad object
        via: Via to check against
        clearance: Minimum clearance in mm
        routing_layers: List of routing layer names (for expanding *.Cu wildcards)
        clearance_margin: Fraction of clearance to use as tolerance (default 0.05 = 5%).

    Returns:
        (has_violation, overlap_mm)
    """
    # Expand pad layers (handles *.Cu wildcards)
    expanded_layers = _expand_cu(pad.layers, routing_layers)

    # A through via conflicts with a pad on any copper layer; a via KiCad
    # types blind/buried/micro only with a pad on its span (#1268): an SMD pad
    # on B.Cu over an F.Cu->In1.Cu microvia is no conflict.
    if not any(layer.endswith('.Cu') and via_on_layer(via, layer)
               for layer in expanded_layers):
        return False, 0.0

    # Distance from via center to pad edge. Handles custom comb/finger polygons
    # (issue #188), rounded corners, and diagonal (rect_rotation) pads.
    dist_to_pad = point_to_pad_distance(via.x, via.y, pad)

    # Required clearance: via half-size + clearance
    # (dist_to_pad is already edge-to-edge from pad)
    required_dist = via.size / 2 + clearance
    overlap = required_dist - dist_to_pad

    tolerance = _grade_tol(clearance, clearance_margin)
    if overlap > tolerance:
        return True, overlap

    return False, _within_margin(overlap, tolerance)


def npth_track_clearance(local_clearance: float, clearance: float,
                         hole_clearance: float) -> float:
    """The copper-to-hole requirement a TRACK is graded at against an NPTH
    hole: the JLC "NPTH to Track" fab floor, never below the copper
    clearance, raised to the board's declared copper-to-hole floor
    (``hole_clearance``) and to the hole's pad clearance override."""
    return max(clearance, defaults.NPTH_TO_TRACK_CLEARANCE, hole_clearance or 0.0,
               local_clearance or 0.0)


def npth_via_clearance(local_clearance: float, clearance: float,
                       hole_clearance: float) -> float:
    """The copper-to-hole requirement a VIA's copper is graded at against an
    NPTH hole: KiCad's, not the track fab floor -- the pad's clearance
    override when it stands above that floor, else max(copper clearance,
    the board's declared copper-to-hole floor) (#505, #1038)."""
    npth = max(clearance, defaults.NPTH_TO_TRACK_CLEARANCE, hole_clearance or 0.0)
    lc = local_clearance or 0.0
    return lc if lc > npth + 1e-9 else max(clearance, hole_clearance or 0.0)


def check_via_hole_overlap(x: float, y: float, via_size: float, hole,
                           clearance: float,
                           clearance_margin: float = 0.05) -> Tuple[bool, float]:
    """Is a via's copper at (x, y) closer than ``clearance`` to a drill
    ``hole`` (``kicad_parser.pad_drill_capsule``: ((x1, y1), (x2, y2), r))?

    Returns (has_violation, overlap_mm)."""
    (h1x, h1y), (h2x, h2y), hr = hole
    dist = point_to_segment_distance(x, y, h1x, h1y, h2x, h2y)
    overlap = (hr + via_size / 2.0 + clearance) - dist
    if overlap > _grade_tol(clearance, clearance_margin):
        return True, overlap
    return False, 0.0


#: (copper item, hole owner) kinds for which kicad-cli's DEFAULT report keeps
#: its hole_clearance row when the same two items also fail their copper
#: clearance. Measured on kicad-cli 10.0.6, copper 0.05 apart under a 0.1
#: class: a track against a via's or a PTH's hole, a via against another
#: via's hole and an SMD pad against a PTH's hole report the clearance row
#: alone; a pad against a via's hole reports both. A track or a via stops at
#: its first error there; with ``--all-track-errors`` their hole rows stand
#: beside the clearance row, and only `_HOLE_ROW_YIELDS_TO_CLEARANCE` yields.
_HOLE_ROW_BESIDE_CLEARANCE = frozenset({('pad', 'via')})
#: (copper item, hole owner) kinds whose hole_clearance row KiCad drops beside
#: a failing clearance row in every report: a pad's copper against a plated
#: pad's hole (measured on kicad-cli 10.0.6 with ``--all-track-errors``, an
#: SMD pad and a PTH against a PTH, with and without a pad override).
_HOLE_ROW_YIELDS_TO_CLEARANCE = frozenset({('pad', 'pad')})


class HoleRuleBinder:
    """Which `.kicad_dru` rule of `kind`, `hole_clearance` or
    `physical_hole_clearance` (#2303), binds a pair of items, as
    kicad-cli 10.0.6 decides it: the LAST rule in the file whose condition and
    layer clause match the pair either way round, per layer. The one walk
    `hole_rule_grade` grades with, and that a generator pricing a pair before
    it lays it asks (`pad_via_hole_required`). ``dr`` is the board's
    `design_rules.DesignRules`; `walk` is empty when it declares no
    hole_clearance rule.

    A rule scoped by a rule area (`Rule.area_scoped_condition`) binds by
    where each item stands, as kicad-cli 10.0.8 grades it: ``board`` (the
    board the items are on; a generator's view of it will do) has its rule
    areas measured (`DesignRules.area_index`), so every item's RuleItem
    carries the areas its copper overlaps, per layer. Without ``board``, or
    for an item not measured, such a rule reads as unknown, as before."""

    def __init__(self, dr, board=None, kind: str = 'hole_clearance'):
        from design_rules import parse_condition_maybe, rule_may_match
        self._match = rule_may_match
        self.kind = kind
        self.dr = dr
        self.walk = []
        rules = list(dr.rules) if dr is not None else []
        if board is not None and getattr(board, 'board_info', None) is not None and any(
                kind in r.constraints and r.area_scoped_condition is not None
                for r in rules):
            try:
                dr.area_index(board)
            except Exception:                                   # noqa: BLE001
                pass                    # the rule stays unknown, and is named
        measured = dr is not None and getattr(dr, '_area_index', None) is not None
        #: the rules that bind by position (by a rule area)
        self.positional = set()
        for r in rules:
            spec = r.constraints.get(kind)
            if spec is None:
                continue
            if measured and r.area_scoped_condition is not None:
                ast = r.area_scoped_condition
                self.positional.add(id(r))
            else:
                ast = (('unknown',) if str(r.unsupported or '').startswith('constraint')
                       else parse_condition_maybe(r.condition_src))
            self.walk.append((r, ast, spec.get('min') or 0.0))
        #: the widest value a reporting rule asks, 0.0 with none
        self.reach = max([mn for r, _a, mn in self.walk
                          if r.severity != 'ignore'] or [0.0])
        self.ctx = (kind, dr._net_name_set()) if self.walk else None
        #: rule name -> why its condition is not read here
        self.unread: Dict[str, str] = {}
        self._items: Dict[int, Any] = {}
        self._decided: Dict[tuple, Any] = {}

    def item(self, kind, obj):
        """The RuleItem of one board item ('via', 'track' or 'pad'), memoised
        on the object (which the memo keeps alive)."""
        got = self._items.get(id(obj))
        if got is None:
            dr = self.dr
            if kind == 'via':
                it = dr.via_item(obj)
                vt = getattr(obj, 'via_type', None)
                if vt:
                    from dataclasses import replace as _dc_replace
                    it = _dc_replace(it, via_type=vt)
            elif kind == 'track':
                it = dr.track_item(obj)
            else:
                it = dr.pad_item(obj)
            got = self._items[id(obj)] = (obj, it)
        return got[1]

    def _decide(self, a, b, layer):
        """The rule that binds the pair on `layer` (None: no rule), or
        ('unknown', rule) when a rule not read here may decide it."""
        key = (a, b, layer)
        if key not in self._decided:
            out = None
            for r, ast, _mn in reversed(self.walk):
                if id(r) in self.positional and (
                        a.area_layers is None or (b is not None and b.area_layers is None)):
                    m = None            # an item whose areas were not measured
                else:
                    m = self._match(r, ast, a, b, layer, self.dr.copper_layers, self.ctx)
                if m is None:
                    out = ('unknown', r)
                    break
                if m:
                    out = r
                    break
            self._decided[key] = out
        return self._decided[key]

    def bind(self, a, b, layers):
        """None (no rule binds on any layer), 'unknown', or (req, rule,
        layer): the strictest reporting rule over `layers`, req None where
        only rules of severity ignore bind."""
        best = None
        for layer in layers:
            got = self._decide(a, b, layer)
            if isinstance(got, tuple):
                self.unread.setdefault(got[1].name, got[1].unsupported
                                       or 'its condition is not read here')
                return 'unknown'
            if got is None:
                continue
            if got.severity == 'ignore':
                if best is None:
                    best = (None, got, layer)
                continue
            mn = got.constraints[self.kind].get('min') or 0.0
            if best is None or best[0] is None or mn > best[0]:
                best = (mn, got, layer)
        return best


def _pad_via_hole_board_required(via_hole_clearance, pad_lc):
    """The board-level requirement between a pad's copper and a via's drill:
    the pad's clearance override where it asks more, else the declared
    copper-to-hole clearance (#1914): KiCad's override floored at the board
    minimum, as `hole_rule_grade` grades it, and `pad_via_hole_required`'s."""
    return via_hole_clearance if via_hole_clearance > pad_lc else pad_lc


def pad_via_physical_required(pad, via, board_copper, binder):
    """What a `physical_hole_clearance` rule keeps between ``pad`` and the hole
    of ``via`` (mm), WHATEVER THEIR NETS (#2303), or None where none binds the
    pair: ``binder`` the `HoleRuleBinder` of that kind."""
    on = sorted(set(pad_copper_layers(pad, board_copper)) & set(via_copper_layers(via, board_copper)))
    got = binder.bind(binder.item('via', via), binder.item('pad', pad), on) if on else None
    return got[0] or None if isinstance(got, tuple) else None


def pad_via_hole_required(pad, via, via_hole_clearance, board_copper, binder=None):
    """KiCad's copper-to-hole requirement (mm) between ``pad``'s copper and
    ``via``'s drill, or None where KiCad grades no such pair: the same net
    (two net-less items are one net), a pad without copper, a via without a
    drill, or no copper layer the pad shares with the via's own span.

    The requirement is the one this checker grades the pair at: a pad
    clearance override binds, floored at the declared value (#1914,
    #1850); without one, a `.kicad_dru` hole_clearance
    rule that binds the pair on a shared layer REPLACES the declared value --
    the strictest such rule (`hole_rule_grade`), none where only an ignore
    rule binds -- and a rule whose condition is not read here leaves it, as
    the checker keeps the board-minimum row then. ``via_hole_clearance`` is
    KiCad's own value (the project's ``min_hole_clearance``, never the
    fab-floor origin; 0 or None when nothing declares one), ``binder`` a
    `HoleRuleBinder` of the board's rules (None: no rule). The gap it is held
    to is `point_to_pad_distance(via centre, pad)` less the drill radius.

    For a generator that places a pad or a via without the checker (the
    placement cap step), so it holds the pair where this checker grades it
    and never looser."""
    if pad.net_id == via.net_id or not (getattr(via, 'drill', 0.0) or 0.0) > 0.0:
        return None
    if _pad_has_no_copper(pad):
        return None
    board_copper = list(board_copper)
    span = frozenset(via_copper_layers(via, board_copper)
                     or (getattr(via, 'layers', None) or ('F.Cu', 'B.Cu')))
    shared = frozenset(pad_copper_layers(pad, board_copper)) & span
    if not shared:
        return None
    board = float(via_hole_clearance or 0.0)
    lc = getattr(pad, 'local_clearance', 0.0) or 0.0
    if lc > 0.0:
        return _pad_via_hole_board_required(board, lc)
    if binder is not None and binder.walk:
        got = binder.bind(binder.item('pad', pad), binder.item('via', via),
                          sorted(shared))
        if got is not None and got != 'unknown':
            return got[0]
    return board if board > 0.0 else None


#: how kicad-cli 10.0.6 reports a part's net-less copper against a hole (measured): as hole_clearance, in its
#: default report only where the same pair's copper passes; behind a failing copper row of the pair, only under
#: --all-track-errors
_OWN_HOLE_KICAD_REPORT = ('hole_clearance; behind a failing copper row of the same pair, '
                          'only under --all-track-errors')


def own_part_hole(copper, hole_part_key) -> bool:
    """Is `copper` a part's own net-less graphic copper and the hole one of a pad of that SAME part
    (`hole_part_key`, the key of the hole pad's part)? The pair is then the part's drawing, which no pose can create
    or remove: hole_rule_grade publishes it accepted ('own-part-hole') rather than as a violation, whatever nets the
    shape touches. Board-level art (no owner), another part's copper and routed copper are not."""
    owner = getattr(copper, 'owner_ref', '') or ''
    return bool(getattr(copper, 'graphic', False) and not copper.net_id and owner
                and hole_part_key is not None and owner == hole_part_key)


def hole_rule_grade(pcb_data, dr, board_copper, clearance: float = 0.0,
                    clearance_margin: float = 0.05, matching_net_ids=None,
                    board_min=None, no_copper_floor=None, pad_pair_clearance=None,
                    area_board=None):
    """The copper-to-hole rows KiCad's hole_clearance makes, graded as
    kicad-cli 10.0.6 grades them (measured on probe boards: every via drill,
    plated and NPTH hole against the copper of every track, via and pad of
    ANOTHER net -- two net-less items are one net -- on each copper layer both
    occupy, a via's hole on its own span only). One row per pair of items:
    where both have a hole, the worse direction.

    Which value binds a pair is KiCad's: a pad clearance override on either
    item first, floored at the board minimum; else the LAST hole_clearance
    rule in `dr` (the board's `design_rules.DesignRules`, None without a
    rules file) whose condition and layer clause match the pair either way
    round, below the board minimum too; else the board minimum. A rule of
    severity ignore decides its pairs and reports nothing; a warning rule's
    row carries `rule` and is demoted by the severity pass.

    ``board_min`` is KiCad's own minimum, the project's ``min_hole_clearance``
    (or an explicit ``--hole-clearance``; 0 when nothing declares one). None
    grades the pairs a rule binds and nothing else -- what a generator's gate
    asks (`hole_rule_refusal`, `hole_rule_step_rows`), which price the board
    minimum through their own keep-outs. With ``board_min`` the grade is
    check_drc's, reported as with kicad-cli's ``--all-track-errors``: KiCad
    drops the hole row of a pair whose copper clearance also fails only for a
    pad's copper against a plated pad's hole (`_HOLE_ROW_YIELDS_TO_CLEARANCE`);
    a track's or a via's row stands beside its clearance row, which a default
    kicad-cli report hides because it stops at a track's first error. Copper
    that overlaps the hole item's own copper (a short) keeps its hole row, as
    kicad-cli reports a via in another net's pad both ways.

    ``no_copper_floor``: this tool's own floor at a hole with no copper around
    it (an NPTH hole, a plated hole whose ring does not cover its drill, #441,
    and a net-less peg whose copper is its drill, #1753): the declared
    copper-to-hole value the router held those walls at (the fab-floor origin
    included, #1038), raised for a track to the NPTH fab floor and for a track
    or a via to the copper ``clearance``. Where a rule decides the pair, the
    rule replaces the declared value and the fab floor and ``clearance`` stay.
    None: no floor. ``pad_pair_clearance(hole_pad, copper_pad, layer)`` is the
    copper clearance of a pad pair, which decides the pad-vs-pad-hole yield
    (else the rules' own resolver, else no yield).

    A rule scoped by a rule area binds by where each item stands
    (`HoleRuleBinder`); ``area_board`` is the board whose rule areas are
    measured when ``pcb_data`` is a view of it that carries none (a gate's
    copper near its candidates), else ``pcb_data``.

    A track against the hole of the one foreign pad that a pad of its net lies
    on as the board is given (PCBData.overlaid_pads) has no row here: that
    contact is one, named by the copper grade (`forced-contact`).

    A part's own net-less copper graphic against the hole of a pad of the
    SAME part, whatever nets the shape touches, is the part's drawing: its row
    is published `accepted: 'own-part-hole'` rather than as a violation.
    kicad-cli reports it as hole_clearance (behind a failing copper row of the
    same pair only under ``--all-track-errors``), and no pose can create or
    remove it (both items move with the part), so it needs no baseline.
    Otherwise a part's net-less copper touching the pads of ONE net (#995) is
    that net's copper against a hole of that net -- a via, another part's pad:
    its row is published `accepted: 'footprint-own-copper'`, beside the same
    pair's copper row, where KiCad reports both. Another part's copper,
    board-level art and routed copper beside a hole stay graded. Only a
    grading call reads graphic copper, so a generator's gate never sees such a
    row.

    Returns (rows, unread): unread maps a rule whose condition is not read
    here, and that may bind a pair close enough to be flagged, to why. A pair
    such a rule may bind is graded at the board minimum (None: not graded)."""
    from kicad_parser import flush_drill_peg, hole_ring_on, pad_drill_capsule, plated_drill_exposed
    from design_rules import override_clearance
    binder = HoleRuleBinder(dr, area_board if area_board is not None else pcb_data)
    grading = board_min is not None
    if not binder.walk and not grading:
        return [], {}
    bm = float(board_min or 0.0)
    ncf = None if no_copper_floor is None else float(no_copper_floor)
    reach = binder.reach
    max_ovr = 0.0
    if grading:
        for fp in pcb_data.footprints.values():
            for pad in fp.pads:
                lc = max(getattr(pad, 'local_clearance', 0.0) or 0.0, getattr(pad, 'ring_in_pad', 0.0) or 0.0)
                if lc > max_ovr:
                    max_ovr = lc
        reach = max(reach, bm, max_ovr)
        if ncf is not None:
            reach = max(reach, ncf, clearance, defaults.NPTH_TO_TRACK_CLEARANCE)
    if reach <= 0.0:
        return [], binder.unread
    copper = list(board_copper)
    if not copper and grading:
        # a board that declares no layer table: the copper its items name
        named = {'F.Cu', 'B.Cu'} | {s.layer for s in pcb_data.segments
                                    if str(s.layer).endswith('.Cu')}
        for v in pcb_data.vias:
            named.update(l for l in (getattr(v, 'layers', None) or ())
                         if str(l).endswith('.Cu'))
        copper = (['F.Cu'] + sorted(named - {'F.Cu', 'B.Cu'},
                                    key=lambda l: (len(l), l)) + ['B.Cu'])
    copper_set = set(copper)
    all_copper = frozenset(copper)
    unread = binder.unread
    _item, _bind = binder.item, binder.bind
    walk = bool(binder.walk)

    def _name(nid):
        n = pcb_data.nets.get(nid)
        return n.name if n is not None and n.name else f"net_{nid}"

    def _pad_ref(p):
        return f"{p.component_ref}.{p.pad_number}"

    def _ovr(p):
        return (getattr(p, 'local_clearance', 0.0) or 0.0) > 0.0

    # a filled graphic's perimeter segment -> its shape, whose interior is
    # copper too: a hole inside it is a hole in copper (#1952)
    shape_of = {}
    if grading or walk:
        for _fsh in filled_graphic_shapes(pcb_data):
            for _fm in _fsh.members:
                shape_of[id(_fm)] = _fsh

    def _inside(cobj, x1, y1, x2, y2):
        """How deep (mm) the deeper end of a hole's axis lies inside the
        filled shape `cobj` bounds, or None when neither end is inside."""
        sh = shape_of.get(id(cobj)) if shape_of else None
        if sh is None:
            return None
        depth = None
        for x, y in ((x1, y1), (x2, y2)):
            if sh.contains(x, y):
                d = sh.boundary_distance(x, y)
                depth = d if depth is None else max(depth, d)
        return depth

    _fps = getattr(pcb_data, 'footprints', None) or {}
    # a part's net-less copper and the one net its own pads give it (#995):
    # a hole of that net in or beside it is the part's own copper, which the
    # clearance grade publishes as accepted, not graded
    own_copper = footprint_own_copper_nets(pcb_data) if shape_of or any(
        getattr(s, 'graphic', False) for s in pcb_data.segments) else {}

    def _tie_excluded(hnet, cobj, h1x, h1y, h2x, h2y):
        """KiCad's net-tie exclusion (DRC_ENGINE::IsNetTieExclusion) for a
        hole of net `hnet` against a net tie's copper `cobj`: waived where
        the collision lies on a tied pad of `hnet` of that footprint -- a via
        on the tie's own pad (#1952; kicad-cli 10.0.6 reports none)."""
        from types import SimpleNamespace
        fp = _fps.get(getattr(cobj, 'owner_ref', '') or '')
        groups = getattr(fp, 'net_tie_groups', None) if fp is not None else None
        if not groups or not hnet:
            return False
        tied = {n for g in groups for n in g}
        own = [p for p in fp.pads if p.net_id == hnet and p.pad_number in tied
               and cobj.layer in expand_pad_layers(p.layers or [], [cobj.layer])]
        if not own:
            return False
        sh = shape_of.get(id(cobj)) if shape_of else None
        pts = [(x, y) for x, y in ((h1x, h1y), (h2x, h2y))
               if sh is not None and sh.contains(x, y)]
        if not pts:
            _d, _ph, pc = segment_to_segment_closest_points(
                SimpleNamespace(start_x=h1x, start_y=h1y, end_x=h2x, end_y=h2y),
                cobj)
            pts = [pc]
        return all(any(point_to_pad_distance(x, y, p) <= NET_TIE_CONTACT_EPS
                       for p in own) for x, y in pts)

    def _gap(ckind, cobj, h1x, h1y, h2x, h2y, hr):
        if ckind == 'track':
            depth = _inside(cobj, h1x, h1y, h2x, h2y)
            if depth is not None:
                return -hr - depth
            return (_seg_seg_dist_coords(h1x, h1y, h2x, h2y, cobj.start_x, cobj.start_y,
                                         cobj.end_x, cobj.end_y)
                    - hr - copper_width(cobj) / 2.0)
        if ckind == 'via':
            return (point_to_segment_distance(cobj.x, cobj.y, h1x, h1y, h2x, h2y)
                    - hr - cobj.size / 2.0)
        return segment_pad_gap(h1x, h1y, h2x, h2y, cobj) - hr

    def _copper_gap(hkind, hobj, ckind, cobj):
        """The gap between the two items' copper."""
        if hkind == 'via':
            if ckind == 'track':
                depth = _inside(cobj, hobj.x, hobj.y, hobj.x, hobj.y)
                if depth is not None:
                    return -hobj.size / 2.0 - depth
                return (point_to_segment_distance(hobj.x, hobj.y, cobj.start_x,
                                                  cobj.start_y, cobj.end_x, cobj.end_y)
                        - hobj.size / 2.0 - copper_width(cobj) / 2.0)
            if ckind == 'via':
                return (math.hypot(hobj.x - cobj.x, hobj.y - cobj.y)
                        - hobj.size / 2.0 - cobj.size / 2.0)
            return point_to_pad_distance(hobj.x, hobj.y, cobj) - hobj.size / 2.0
        if ckind == 'track':
            return (segment_pad_gap(cobj.start_x, cobj.start_y, cobj.end_x,
                                    cobj.end_y, hobj) - copper_width(cobj) / 2.0)
        if ckind == 'via':
            return point_to_pad_distance(cobj.x, cobj.y, hobj) - cobj.size / 2.0
        return pad_copper_gap(hobj, cobj)

    via_layers = {id(v): frozenset(via_copper_layers(v, copper)) for v in pcb_data.vias}
    # (kind, item, p1, p2, radius, net, ref, layers, no-copper class): the
    # class is 'bare' for an NPTH or ring-uncovered hole, 'peg' for #1753's
    # flush peg, None for a hole in copper
    holes = []
    for via in pcb_data.vias:
        if (via.drill or 0.0) > 0.0:
            holes.append(('via', via, (via.x, via.y), (via.x, via.y),
                          via.drill / 2.0, via.net_id, 'via', via_layers[id(via)], None))
    hole_part = {}      # id(pad) -> the key of the part whose pad it is
    rings = {}          # id(a bare hole) -> the pads of its part it stands in, which ask its ring now (Pad.ring_in_pad)
    for fp_key, fp in pcb_data.footprints.items():
        for pad in fp.pads:
            if (pad.drill or 0.0) > 0.0:
                hole_part[id(pad)] = fp_key
                if grading and getattr(pad, 'ring_in_pad', 0.0):
                    rings[id(pad)] = [q for q in fp.pads if q is not pad and q.net_id and point_to_pad_distance(
                        pad.global_x, pad.global_y, q) <= 0.0]
                p1, p2, hr = pad_drill_capsule(pad)
                if _pad_has_no_copper(pad) or plated_drill_exposed(pad):
                    bare = 'bare'
                elif flush_drill_peg(pad):
                    bare = 'peg'
                else:
                    bare = None
                holes.append(('pad', pad, p1, p2, hr, pad.net_id, _pad_ref(pad), all_copper,
                              bare))

    # copper items on a 1 mm grid, by bounding box, in the cells that a hole
    # looks into: a gate asks of the few holes at one via site, and each long
    # track beside it filled some thousand cells, thirty thousand times a step
    cell = 1.0
    grid: Dict[Tuple[int, int], list] = defaultdict(list)
    lo_x, lo_y, hi_x, hi_y = [
        end(end(h[2][i], h[3][i]) + sign * (h[4] + reach) for h in holes)
        for end, sign in ((min, -1), (max, 1)) for i in (0, 1)] if holes else [0.0] * 4

    def _put(entry, x0, y0, x1, y1):
        for gx in range(int(math.floor(max(x0, lo_x) / cell)), int(math.floor(min(x1, hi_x) / cell)) + 1):
            for gy in range(int(math.floor(max(y0, lo_y) / cell)), int(math.floor(min(y1, hi_y) / cell)) + 1):
                grid[(gx, gy)].append(entry)

    for seg in pcb_data.segments:
        if seg.layer not in copper_set:
            continue
        if getattr(seg, 'graphic', False) and not grading:
            continue
        hw = (seg.width or 0.0) / 2.0
        x0, y0 = min(seg.start_x, seg.end_x) - hw, min(seg.start_y, seg.end_y) - hw
        x1, y1 = max(seg.start_x, seg.end_x) + hw, max(seg.start_y, seg.end_y) + hw
        _fsh = shape_of.get(id(seg)) if shape_of else None
        if _fsh is not None and _fsh.members[0] is seg:
            # the shape's first member stands for its interior
            bx0, by0, bx1, by1 = _fsh._bbox
            x0, y0, x1, y1 = min(x0, bx0), min(y0, by0), max(x1, bx1), max(y1, by1)
        _put(('track', seg, frozenset((seg.layer,))), x0, y0, x1, y1)
    for via in pcb_data.vias:
        hs = via.size / 2.0
        _put(('via', via, via_layers[id(via)]), via.x - hs, via.y - hs, via.x + hs, via.y + hs)
    for fp in pcb_data.footprints.values():
        for pad in fp.pads:
            if _pad_has_no_copper(pad):
                continue
            ls = frozenset(pad_copper_layers(pad, copper))
            if not ls:
                continue
            pr = math.hypot(pad.size_x, pad.size_y) / 2.0
            _put(('pad', pad, ls), pad.global_x - pr, pad.global_y - pr,
                 pad.global_x + pr, pad.global_y + pr)

    rows_by_pair: Dict[frozenset, dict] = {}
    for hkind, hobj, (h1x, h1y), (h2x, h2y), hr, hnet, href, hlayers, bare in holes:
        if not grading and hkind == 'pad' and _ovr(hobj):
            continue                    # a pad override binds, not a rule
        span = hr + reach
        seen = set()
        cands = []
        for gx in range(int(math.floor((min(h1x, h2x) - span) / cell)),
                        int(math.floor((max(h1x, h2x) + span) / cell)) + 1):
            for gy in range(int(math.floor((min(h1y, h2y) - span) / cell)),
                            int(math.floor((max(h1y, h2y) + span) / cell)) + 1):
                for e in grid.get((gx, gy), ()):
                    if id(e[1]) not in seen:
                        seen.add(id(e[1]))
                        cands.append(e)
        for ckind, cobj, clayers in cands:
            if cobj is hobj or cobj.net_id == hnet:
                continue
            if matching_net_ids is not None and not (
                    cobj.net_id in matching_net_ids or hnet in matching_net_ids):
                continue
            if not grading and ckind == 'pad' and _ovr(cobj):
                continue                # a pad override binds, not a rule
            shared = sorted(clayers & hlayers)
            if not shared:
                continue
            gap = _gap(ckind, cobj, h1x, h1y, h2x, h2y, hr)
            if gap >= reach:
                continue
            if ckind == 'track' and getattr(cobj, 'graphic', False) and _tie_excluded(
                    hnet, cobj, h1x, h1y, h2x, h2y):
                continue
            # a hole in the middle of a pad of its own part, its ring covering it: KiCad reports no pad of that net in the
            # ring, every other net's copper, and the pad's own net's tracks and vias as well, which no copper
            # that comes to the pad can keep (accepted below, once it keeps the floor of any hole)
            ring = getattr(hobj, 'ring_in_pad', 0.0) if id(hobj) in rings else 0.0
            if ring and ckind == 'pad' and any(q.net_id == cobj.net_id for q in rings[id(hobj)]):
                continue
            # (on a layer where no such pad has copper nothing comes to one: the ring is the hole's own there, against that net too)
            to_pad = [q for q in rings[id(hobj)] if q.net_id == cobj.net_id] if ring and not any(hole_ring_on(hobj, l) for l in shared) else ()
            # a track on the pad that one of its net's own lies on as the board
            # is given: the copper grade names that contact, this hole with it
            if ckind == 'track' and hkind == 'pad' and id(hobj) in getattr(
                    pcb_data, 'overlaid_pads', lambda _n: ())(cobj.net_id):
                continue
            # the part's own drawing: its net-less copper against its own pad's
            # hole, whatever nets the copper touches (published accepted below,
            # graded as KiCad grades it)
            own_part = (ckind == 'track' and hkind == 'pad'
                        and own_part_hole(cobj, hole_part.get(id(hobj))))
            # #995: a part's net-less copper against a hole of the one net its
            # own pads give it -- a via, another part's pad -- is that net's
            # copper; KiCad, which gives it no net, reports the pair, and it is
            # published accepted below beside the same pair's copper row
            own_net = (not own_part and ckind == 'track' and getattr(cobj, 'graphic', False)
                       and not cobj.net_id and bool(hnet) and own_copper.get(
                           getattr(cobj, 'owner_ref', '') or '') == frozenset((hnet,)))
            # KiCad's value for the pair: an override, a rule, the minimum
            rule = None
            by_rule = False
            ovr_pads = [p for p in ((hobj if hkind == 'pad' else None),
                                    (cobj if ckind == 'pad' else None))
                        if p is not None and _ovr(p)]
            layer = min(shared, key=lambda l: (copper.index(l) if l in copper_set
                                               else len(copper), l))
            if grading and ovr_pads:
                kreq = override_clearance(bm, bm, *ovr_pads)
                ksrc = ('pad override' if kreq > bm + 1e-12 or bm <= 0.0
                        else 'declared hole clearance')
            else:
                best = None
                if walk:
                    # copper graphic is typed a Graphic (`track_item`), as KiCad
                    # binds a hole rule to it (#1931, #1935)
                    a, b = _item(hkind, hobj), _item(ckind, cobj)
                    best = _bind(a, b, shared)
                if best == 'unknown':
                    if not grading:
                        continue
                    best = None         # named NOT GRADED; the minimum stands
                if best is not None:
                    kreq, rule, layer = best
                    by_rule = True
                    ksrc = f"rule '{rule.name}'"
                elif grading:
                    kreq = bm if bm > 0.0 else None
                    ksrc = 'declared hole clearance'
                else:
                    continue
                if kreq is None and not (ncf is not None and bare):
                    continue            # an ignore rule, or no minimum
            # this tool's own floor at a hole with no copper around it
            floor, fsrc = 0.0, None
            if ncf is not None and bare and (bare == 'bare' or ckind != 'pad'):
                terms = []
                if not by_rule and (bare == 'bare' or ncf > clearance + 1e-9):
                    terms.append((ncf, 'declared hole clearance'))
                if bare == 'bare' and ckind == 'track':
                    terms.append((defaults.NPTH_TO_TRACK_CLEARANCE, 'NPTH fab floor'))
                if bare == 'bare' and ckind in ('track', 'via'):
                    terms.append((clearance, 'clearance'))
                if terms:
                    floor, fsrc = max(terms, key=lambda t: t[0])
                if bare == 'bare' and ckind == 'track':
                    # the one spelling the placer's NPTH keep-out mirrors
                    floor = npth_track_clearance(0.0, clearance,
                                                 0.0 if by_rule else ncf)
            if ring and not to_pad and ring > (kreq or 0.0):
                kreq, ksrc, rule = ring, 'pad override', None
            req = max(kreq or 0.0, floor)
            forced = to_pad and round(req - gap, 6) <= _grade_tol(req, clearance_margin)
            if forced:
                req, kreq, ksrc, rule = ring, ring, 'pad override', None
            if req <= 0.0:
                continue
            overlap = round(req - gap, 6)       # KiCad measures in whole nm
            if overlap <= _grade_tol(req, clearance_margin):
                continue
            if hkind == 'via' or not _pad_has_no_copper(hobj):
                if (grading and (ckind, hkind) in _HOLE_ROW_YIELDS_TO_CLEARANCE) or (
                        not grading and (ckind, hkind) not in _HOLE_ROW_BESIDE_CLEARANCE):
                    cgap = _copper_gap(hkind, hobj, ckind, cobj)
                    # KiCad reports the clearance row alone where the two
                    # items' copper also fails its clearance
                    if pad_pair_clearance is not None and hkind == 'pad' and ckind == 'pad':
                        creq = pad_pair_clearance(hobj, cobj, layer)
                    elif dr is not None and walk:
                        a, b = _item(hkind, hobj), _item(ckind, cobj)
                        c = dr.resolve('clearance', a, b, layer)
                        creq = c.kicad_min if c.kicad_min is not None else (c.min or 0.0)
                    else:
                        creq = 0.0
                    # KiCad's own decision, so at its own epsilon (in whole nm)
                    if creq > 0.0 and creq - cgap > KICAD_DRC_EPSILON_MM + 1e-6:
                        continue
            if kreq is not None and kreq >= floor - 1e-9:
                src = ksrc
            else:
                src, rule = fsrc, None
            v = {'type': f'{ckind}-hole',
                 'net1': _name(hnet), 'net2': _name(cobj.net_id),
                 'hole_ref': href, 'hole_kind': hkind, 'overlap_mm': float(overlap),
                 'hole_loc': ((h1x + h2x) / 2.0, (h1y + h2y) / 2.0),
                 'required_mm': req, 'required_source': src}
            if rule is not None:
                v['rule'] = rule.name
            if ckind == 'track':
                v['layer'] = cobj.layer
                v['seg_loc'] = (cobj.start_x, cobj.start_y, cobj.end_x, cobj.end_y)
                if own_part:
                    v.update({'accepted': 'own-part-hole', 'owner_ref': cobj.owner_ref,
                              'item2': graphic_item_label(cobj),
                              'kicad_class': 'hole_clearance',
                              'kicad_report': _OWN_HOLE_KICAD_REPORT,
                              'why': "the part's own copper against its own pad's hole: "
                                     "no pose can create or remove it"})
                elif own_net:
                    _ofp = _fps.get(cobj.owner_ref)
                    v.update({'accepted': 'footprint-own-copper',
                              'owner': getattr(_ofp, 'reference', '') or cobj.owner_ref,
                              'item2': graphic_item_label(cobj),
                              'kicad_class': 'hole_clearance',
                              'kicad_report': _OWN_HOLE_KICAD_REPORT,
                              'why': "the part's copper is the net its own pads give it (#995); "
                                     "KiCad gives it none"})
            elif ckind == 'via':
                v['via_loc'] = (cobj.x, cobj.y)
            else:
                v['layer'] = layer
                v['pad_ref'] = _pad_ref(cobj)
                v['pad_loc'] = (cobj.global_x, cobj.global_y)
            if forced:
                v.update({'accepted': 'forced-contact', 'pad_ref': _pad_ref(to_pad[0]), 'ring_mm': ring,
                          'kicad_class': 'hole_clearance',
                          'why': "the hole stands in the pad and asks more room round itself than the pad is wide: "
                                 "no copper reaches the pad without it"})
            # one row per hole and item, a filled graphic's perimeter being
            # one item, as KiCad reports it (#1952)
            _csh = shape_of.get(id(cobj)) if ckind == 'track' else None
            pk = frozenset((id(hobj), id(_csh if _csh is not None else cobj)))
            if pk not in rows_by_pair or overlap > rows_by_pair[pk]['overlap_mm']:
                rows_by_pair[pk] = v
    return list(rows_by_pair.values()), unread


class _HoleGateBoard:
    """The part of a board `hole_rule_grade` reads, near some candidates."""
    def __init__(self, nets, vias, segments, footprints):
        self.nets, self.vias, self.segments, self.footprints = nets, vias, segments, footprints


class _HoleGatePads:
    def __init__(self, pads):
        self.pads = pads


def hole_rule_refusal(pcb_data, dr, segments=(), vias=()):
    """Why these not-yet-laid items may not be laid ('' when they may) under
    the board's `.kicad_dru` hole_clearance rules: `hole_rule_grade` over the
    board near them with the candidates added, at no tolerance, read for the
    rows a candidate is in -- so a generator that does not place on the
    obstacle map refuses what this checker would report (#1853). ``dr`` is
    the board's `design_rules.DesignRules` (a step's ``config.rules``). Free
    without a hole_clearance rule. The board includes copper in flight
    (`plane_pad_tap.copper_with_inflight`)."""
    segments, vias = list(segments), list(vias)
    if dr is None or not (segments or vias):
        return ''
    reach = _hole_rule_reach(dr)
    if reach <= 0.0:
        return ''
    xs, ys = [], []
    for s in segments:
        hw = (s.width or 0.0) / 2.0
        xs += [s.start_x - hw, s.end_x - hw, s.start_x + hw, s.end_x + hw]
        ys += [s.start_y - hw, s.end_y - hw, s.start_y + hw, s.end_y + hw]
    for v in vias:
        xs += [v.x - v.size / 2.0, v.x + v.size / 2.0]
        ys += [v.y - v.size / 2.0, v.y + v.size / 2.0]
    x0, x1, y0, y1 = min(xs) - reach, max(xs) + reach, min(ys) - reach, max(ys) + reach

    def _near(ax0, ay0, ax1, ay1):
        return not (ax1 < x0 or ax0 > x1 or ay1 < y0 or ay0 > y1)

    from plane_pad_tap import copper_with_inflight
    board_segs, board_vias = copper_with_inflight(pcb_data)
    near_vias = [v for v in board_vias
                 if _near(v.x - v.size / 2.0, v.y - v.size / 2.0,
                          v.x + v.size / 2.0, v.y + v.size / 2.0)]
    near_segs = [s for s in board_segs
                 if _near(min(s.start_x, s.end_x) - (s.width or 0.0) / 2.0,
                          min(s.start_y, s.end_y) - (s.width or 0.0) / 2.0,
                          max(s.start_x, s.end_x) + (s.width or 0.0) / 2.0,
                          max(s.start_y, s.end_y) + (s.width or 0.0) / 2.0)]
    fps = {}
    for key, fp in pcb_data.footprints.items():
        pads = []
        for p in fp.pads:
            pr = max(math.hypot(p.size_x, p.size_y), 2.0 * (p.drill or 0.0)) / 2.0
            if _near(p.global_x - pr, p.global_y - pr, p.global_x + pr, p.global_y + pr):
                pads.append(p)
        if pads:
            fps[key] = _HoleGatePads(pads)
    board = _HoleGateBoard(pcb_data.nets, near_vias + vias, near_segs + segments, fps)
    return _hole_gate_verdict(board, pcb_data, dr, segments, vias)


def _hole_rule_reach(dr) -> float:
    """The widest distance from a hole a reporting rule of `dr` asks, by its
    hole_clearance or its physical_hole_clearance (#2303); 0.0 with none.

    This is the on/off switch and search window of the hole-rule gates
    (`HoleRuleGate`, `hole_rule_refusal`, `hole_rule_step_rows`, and
    `bga_fanout`'s #1853 pass), so it must stay a blind max over every rule
    carrying the constraint: a board whose only hole rule is a PTH-pad rule
    still has to gate a via beside a through-hole pin, because KiCad
    evaluates the pair both ways round and that rule does bind the via. It is
    NOT the figure a re-escape is priced at -- `fanout_hole_rule.hole_reescape`
    prices itself at the rows that actually failed (the largest
    ``required_mm`` among them), which is the rule that bound the copper.
    """
    if dr is None:
        return 0.0
    return max([(r.constraints[k].get('min') or 0.0) for r in dr.rules
                for k in ('hole_clearance', 'physical_hole_clearance')
                if k in r.constraints and r.severity != 'ignore'] or [0.0])


def _hole_gate_verdict(board, pcb_data, dr, segments, vias, later=frozenset()) -> str:
    """`hole_rule_grade` and `physical_hole_grade` over `board` (the copper near
    the candidates, and the candidates), read for the first row a candidate is in.
    ``later``: the keys of the parts the second does not ask (`HoleRuleGate`)."""
    copper = list(getattr(getattr(pcb_data, 'board_info', None), 'copper_layers', None)
                  or dr.copper_layers)
    nets = {getattr(i, 'net_id', 0) for i in list(segments) + list(vias)}
    rows, _unread = hole_rule_grade(board, dr, copper, 0.0, 0.0, nets, area_board=pcb_data)
    via_at = {(round(v.x, 6), round(v.y, 6)) for v in vias}
    seg_at = {(round(s.start_x, 6), round(s.start_y, 6), round(s.end_x, 6),
               round(s.end_y, 6), s.layer) for s in segments}
    for r in rows:
        mine = False
        if r.get('via_loc') is not None:
            mine = (round(r['via_loc'][0], 6), round(r['via_loc'][1], 6)) in via_at
        if not mine and r.get('seg_loc') is not None:
            mine = tuple(round(c, 6) for c in r['seg_loc']) + (r.get('layer'),) in seg_at
        if not mine and r.get('hole_ref') == 'via':
            mine = (round(r['hole_loc'][0], 6), round(r['hole_loc'][1], 6)) in via_at
        if mine:
            what = {'track-hole': 'a track', 'via-hole': 'a via', 'pad-hole': 'a pad'}.get(
                r['type'], 'copper')
            return (f"{what} of {r['net2']} would stand {r['required_mm'] - r['overlap_mm']:.3f}mm "
                    f"from the hole of {r['hole_ref']} ({r['net1']}), inside "
                    f"hole_clearance {r['required_mm']:g}mm ({r['required_source']})")
    mine = {*map(id, vias), *map(id, segments)}
    if later:
        board = _HoleGateBoard(board.nets, board.vias, board.segments, {k: fp for k, fp in board.footprints.items() if k not in later})
    for r in physical_hole_grade(board, dr, copper, 0.0, nets, only=mine)[0]:
        return (f"{r['item_ref'] or 'a ' + r['item']} ({r['net2']}) would stand {r['gap_mm']:.3f}mm from the hole of "
                f"{r['hole_ref']} ({r['net1']}), inside physical_hole_clearance {r['required_mm']:g}mm ({r['required_source']})")
    return ''


def board_design_rules(pcb_data):
    """The board's `design_rules.DesignRules` as every routing step installs
    them (`kicad_dru.install_layer_clearances`, the chokepoint that sets a
    step's ``config.rules``), for an engine with no config of its own: the
    fan-out engines' `HoleRuleGate`. Kept on the board object, so the engines
    of one step read one table. None when the board declares none."""
    held = vars(pcb_data).get('_board_design_rules') if hasattr(pcb_data, '__dict__') else None
    path = getattr(pcb_data, 'source_path', '') or ''
    stamp = []
    for ext in ('.kicad_dru', '.kicad_pro'):
        f = os.path.splitext(path)[0] + ext if path else ''
        stamp.append(os.path.getmtime(f) if f and os.path.isfile(f) else None)
    key = (path, tuple(stamp))
    if held is not None and held[0] == key:
        return held[1]
    import rules_said
    from routing_config import GridRouteConfig
    from kicad_dru import install_layer_clearances
    cfg = GridRouteConfig(layers=list(getattr(getattr(pcb_data, 'board_info', None),
                                              'copper_layers', None) or ['F.Cu', 'B.Cu']))
    try:
        with rules_said.quietly():
            install_layer_clearances(cfg, None, None, pcb_data)
        dr = getattr(cfg, 'rules', None)
    except Exception:                                            # noqa: BLE001
        dr = None
    if hasattr(pcb_data, '__dict__'):
        vars(pcb_data)['_board_design_rules'] = (key, dr)
    return dr


class HoleRuleGate:
    """`hole_rule_refusal` for a generator that asks about many via sites on
    one board (#1853): the fan-out engines, the GND vias, the plane taps. The
    board's copper and holes are indexed once, on a 1 mm grid, and the copper
    the generator lays is graded with it: copper it keeps for good is added
    (`add`), and the lists it lays into and may take back from are watched
    (`watch`), read as they stand at each question. False (and free) on a
    board with no hole_clearance rule.

    ``dr``: the board's `design_rules.DesignRules` -- a step's
    ``config.rules``; with None, the same table read through the routing
    chokepoint (`board_design_rules`). ``later``: the keys of parts a later
    step moves off this one's vias (`bga_fanout.geometry.moved_later`), whose
    pads a physical_hole_clearance rule then holds off them there."""

    CELL = 1.0

    def __init__(self, pcb_data, dr=None, later=()):
        self.pcb_data, self.later = pcb_data, frozenset(later)
        if dr is None:
            dr = board_design_rules(pcb_data)
        self.dr = dr
        self.reach = _hole_rule_reach(dr)
        self._grid: Dict[Tuple[int, int], list] = defaultdict(list)
        self._memo: Dict[tuple, str] = {}
        self._watched: List[Tuple[list, list]] = []
        self._as: Dict[int, tuple] = {}
        if self.reach <= 0.0:
            return
        for v in pcb_data.vias:
            self._put_via(v)
        for sg in pcb_data.segments:
            self._put_seg(sg)
        for key, fp in pcb_data.footprints.items():
            for p in fp.pads:
                pr = max(math.hypot(p.size_x, p.size_y), 2.0 * (p.drill or 0.0)) / 2.0
                self._put(('pad', p, key), p.global_x - pr, p.global_y - pr,
                          p.global_x + pr, p.global_y + pr)

    def __bool__(self):
        return self.reach > 0.0

    def _put(self, entry, x0, y0, x1, y1):
        c = self.CELL
        for gx in range(int(math.floor(x0 / c)), int(math.floor(x1 / c)) + 1):
            for gy in range(int(math.floor(y0 / c)), int(math.floor(y1 / c)) + 1):
                self._grid[(gx, gy)].append(entry)

    def _put_via(self, v):
        hs = v.size / 2.0
        self._put(('via', v, None), v.x - hs, v.y - hs, v.x + hs, v.y + hs)

    def _put_seg(self, sg):
        hw = (sg.width or 0.0) / 2.0
        self._put(('seg', sg, None), min(sg.start_x, sg.end_x) - hw,
                  min(sg.start_y, sg.end_y) - hw, max(sg.start_x, sg.end_x) + hw,
                  max(sg.start_y, sg.end_y) + hw)

    @staticmethod
    def as_via(v):
        """A Via of the board, or one from an engine's via dict."""
        if not isinstance(v, dict):
            return v
        from kicad_parser import Via
        out = Via(x=v['x'], y=v['y'], size=v['size'], drill=v.get('drill') or 0.0,
                  layers=list(v.get('layers') or ['F.Cu', 'B.Cu']),
                  net_id=int(v.get('net_id') or 0))
        if v.get('via_type'):
            out.via_type = v['via_type']
        return out

    @staticmethod
    def as_segment(s):
        """A Segment of the board, or one from an engine's track dict."""
        if not isinstance(s, dict):
            return s
        from kicad_parser import Segment
        return Segment(start_x=s['start'][0], start_y=s['start'][1], end_x=s['end'][0],
                       end_y=s['end'][1], width=s['width'], layer=s['layer'],
                       net_id=int(s.get('net_id') or 0))

    def add(self, segments=(), vias=()):
        """Copper the generator has laid (Segments / Vias, or its own track
        and via dicts): later candidates are graded against it as against
        the board's."""
        if self.reach <= 0.0:
            return
        for v in vias:
            self._put_via(self.as_via(v))
        for s in segments:
            self._put_seg(self.as_segment(s))
        self._memo.clear()

    def watch(self, vias=None, segments=None):
        """Lists the generator lays copper into (Vias / Segments or its own
        dicts) and may take copper back from: each question reads them as
        they stand then."""
        if self.reach <= 0.0:
            return
        self._watched.append((vias if vias is not None else [],
                              segments if segments is not None else []))

    def _watched_near(self, x0, y0, x1, y1, seen):
        """The watched copper whose bounding box meets the window."""
        vias, segs = [], []
        for wv, ws in self._watched:
            for raw in wv:
                v = self._converted(raw, self.as_via)
                if id(v) in seen:
                    continue
                hs = v.size / 2.0
                if v.x + hs >= x0 and v.x - hs <= x1 and v.y + hs >= y0 and v.y - hs <= y1:
                    seen.add(id(v))
                    vias.append(v)
            for raw in ws:
                s = self._converted(raw, self.as_segment)
                if id(s) in seen:
                    continue
                hw = (s.width or 0.0) / 2.0
                if (max(s.start_x, s.end_x) + hw >= x0 and min(s.start_x, s.end_x) - hw <= x1
                        and max(s.start_y, s.end_y) + hw >= y0
                        and min(s.start_y, s.end_y) - hw <= y1):
                    seen.add(id(s))
                    segs.append(s)
        return vias, segs

    def _converted(self, raw, conv):
        if not isinstance(raw, dict):
            return raw
        hit = self._as.get(id(raw))
        if hit is None or hit[0] is not raw:
            # the dict is kept with its entry, so its id cannot be reused
            hit = self._as[id(raw)] = (raw, conv(raw))
        return hit[1]

    def _near(self, x0, y0, x1, y1):
        c = self.CELL
        seen, vias, segs, pads = set(), [], [], {}
        for gx in range(int(math.floor(x0 / c)), int(math.floor(x1 / c)) + 1):
            for gy in range(int(math.floor(y0 / c)), int(math.floor(y1 / c)) + 1):
                for kind, obj, key_fp in self._grid.get((gx, gy), ()):
                    if id(obj) in seen:
                        continue
                    seen.add(id(obj))
                    if kind == 'via':
                        vias.append(obj)
                    elif kind == 'seg':
                        segs.append(obj)
                    else:
                        pads.setdefault(key_fp, []).append(obj)
        if self._watched:
            wv, ws = self._watched_near(x0, y0, x1, y1, seen)
            vias += wv
            segs += ws
        return vias, segs, pads

    def via_why(self, x, y, size, drill, net_id, layers=('F.Cu', 'B.Cu'),
                via_type=None, extra_vias=(), extra_segments=()) -> str:
        """Why a via of `net_id` at (x, y) may not be laid under the board's
        hole_clearance rules ('' when it may). ``extra_vias`` /
        ``extra_segments``: copper the generator holds for this question only
        (a trial's own placements), as Vias / Segments or its dicts."""
        if self.reach <= 0.0:
            return ''
        key = ('via', round(x, 6), round(y, 6), round(size, 6), round(drill or 0.0, 6),
               int(net_id or 0), tuple(layers), via_type)
        hit = (None if (self._watched or extra_vias or extra_segments)
               else self._memo.get(key))
        if hit is not None:
            return hit
        from kicad_parser import Via
        cand = Via(x=x, y=y, size=size, drill=drill, layers=list(layers),
                   net_id=int(net_id or 0))
        if via_type:
            cand.via_type = via_type
        r = size / 2.0 + self.reach
        vias, segs, pads = self._near(x - r, y - r, x + r, y + r)
        vias = vias + [self.as_via(v) for v in extra_vias]
        segs = segs + [self.as_segment(s) for s in extra_segments]
        board = _HoleGateBoard(self.pcb_data.nets, vias + [cand], segs,
                               {k: _HoleGatePads(v) for k, v in pads.items()})
        out = self._memo[key] = _hole_gate_verdict(board, self.pcb_data, self.dr, [], [cand], self.later)
        return out

    def segment_why(self, ax, ay, bx, by, width, layer, net_id) -> str:
        """Why a track of `net_id` from (ax, ay) to (bx, by) on `layer` may not
        be laid under the board's hole_clearance rules ('' when it may)."""
        if self.reach <= 0.0:
            return ''
        key = ('seg', round(ax, 6), round(ay, 6), round(bx, 6), round(by, 6),
               round(width, 6), layer, int(net_id or 0))
        hit = None if self._watched else self._memo.get(key)
        if hit is not None:
            return hit
        from kicad_parser import Segment
        cand = Segment(start_x=ax, start_y=ay, end_x=bx, end_y=by, width=width,
                       layer=layer, net_id=int(net_id or 0))
        r = width / 2.0 + self.reach
        vias, segs, pads = self._near(min(ax, bx) - r, min(ay, by) - r,
                                      max(ax, bx) + r, max(ay, by) + r)
        board = _HoleGateBoard(self.pcb_data.nets, vias, segs + [cand],
                               {k: _HoleGatePads(v) for k, v in pads.items()})
        out = self._memo[key] = _hole_gate_verdict(board, self.pcb_data, self.dr, [cand], [], self.later)
        return out


def hole_rule_step_rows(pcb_data, dr, segments=(), vias=()):
    """`hole_rule_grade` over the board with a step's own copper (``segments``
    / ``vias``: Segments / Vias or the engines' dicts) in it, read for the
    rows that copper is in, as (row, copper index, hole index): an index is
    ('t', i) / ('v', i) into the lists given, None for the board's own item.
    A step's copper already on the board (an engine appends its vias as it
    goes) is counted once. [] with no hole_clearance rule (#1853)."""
    segments, vias = list(segments), list(vias)
    if _hole_rule_reach(dr) <= 0.0 or not (segments or vias):
        return []
    segs = [HoleRuleGate.as_segment(s) for s in segments]
    vs = [HoleRuleGate.as_via(v) for v in vias]

    def _kv(x, y, net):
        return (round(x, 6), round(y, 6), int(net or 0))

    def _ks(ax, ay, bx, by, layer, net):
        return (round(ax, 6), round(ay, 6), round(bx, 6), round(by, 6), layer, int(net or 0))
    seg_at = {_ks(s.start_x, s.start_y, s.end_x, s.end_y, s.layer, s.net_id): i
              for i, s in enumerate(segs)}
    via_at = {_kv(v.x, v.y, v.net_id): i for i, v in enumerate(vs)}
    board_vias = [v for v in pcb_data.vias if _kv(v.x, v.y, v.net_id) not in via_at]
    board_segs = [s for s in pcb_data.segments
                  if _ks(s.start_x, s.start_y, s.end_x, s.end_y, s.layer, s.net_id)
                  not in seg_at]
    board = _HoleGateBoard(pcb_data.nets, board_vias + vs, board_segs + segs,
                           {k: _HoleGatePads(fp.pads) for k, fp in pcb_data.footprints.items()})
    copper = list(getattr(getattr(pcb_data, 'board_info', None), 'copper_layers', None)
                  or dr.copper_layers)
    nets = {s.net_id for s in segs} | {v.net_id for v in vs}
    rows, _unread = hole_rule_grade(board, dr, copper, 0.0, 0.0, nets, area_board=pcb_data)
    name_to_id = {n.name: nid for nid, n in pcb_data.nets.items() if n.name}
    out = []
    for r in rows:
        cnet = name_to_id.get(r.get('net2'), 0)
        hnet = name_to_id.get(r.get('net1'), 0)
        cref = href = None
        if r.get('seg_loc') is not None:
            i = seg_at.get(_ks(*r['seg_loc'], r.get('layer'), cnet))
            cref = ('t', i) if i is not None else None
        elif r.get('via_loc') is not None:
            i = via_at.get(_kv(*r['via_loc'], cnet))
            cref = ('v', i) if i is not None else None
        if r.get('hole_ref') == 'via':
            i = via_at.get(_kv(*r['hole_loc'], hnet))
            href = ('v', i) if i is not None else None
        if cref is not None or href is not None:
            out.append((r, cref, href))
    return out


def hole_rule_step_grade(pcb_data, dr, segments=(), vias=()):
    """The hole_clearance rules a step's own copper breaks, per rule (#1853):
    [{rule, min, rows, worst_mm (the least copper-to-hole distance), nets
    (the step's nets in a row)}]. [] when it breaks none."""
    by: Dict[str, dict] = {}
    for r, _c, _h in hole_rule_step_rows(pcb_data, dr, segments, vias):
        g = by.setdefault(r.get('rule') or '?', {
            'rule': r.get('rule') or '?', 'min': r['required_mm'], 'rows': 0,
            'worst_mm': r['required_mm'], 'nets': set()})
        g['rows'] += 1
        g['worst_mm'] = min(g['worst_mm'], round(r['required_mm'] - r['overlap_mm'], 4))
        g['nets'].update(n for n in (r.get('net1'), r.get('net2')) if n)
    return [dict(g, nets=sorted(g['nets'])) for _k, g in sorted(by.items())]


def physical_hole_grade(pcb_data, dr, board_copper, clearance_margin: float = 0.05, matching_net_ids=None, only=None):
    """KiCad's `physical_hole_clearance` (#2303): every hole, a via's, a plated
    or an unplated pad's, against the outline of every track, via and pad on a
    layer it passes, WHATEVER THE NETS, its own item apart. The gap runs from
    the hole's edge, 0 where the hole overlaps the item, so a rule on vias and
    SMD pads forbids a via in a pad of its own net. The LAST rule that binds
    the pair counts, read either way round, one of 0 as none. Both holes of a
    pair are asked. A pad's outline is the drawn one, without its mask or paste
    margin; a pad that is paste or a mask opening alone is an item too, on the
    layer it has. (All measured on kicad-cli 10.0.6; 9.0.9, 10.0.0 and 10.0.9
    answer alike. KiCad grades no zone fill by it, and also silkscreen, text
    and the board's edge, which are not graded here.)
    One row per hole and item. ``only``: the ids of the items one of the two has
    to be. Returns (rows, unread) as `hole_rule_grade`."""
    from kicad_parser import pad_drill_capsule
    if dr is None or not any('physical_hole_clearance' in r.constraints for r in dr.rules):
        return [], {}
    binder = HoleRuleBinder(dr, pcb_data, 'physical_hole_clearance')
    if binder.reach <= 0.0:
        return [], binder.unread
    copper, reach, cell = list(board_copper), binder.reach, 1.0
    grid: Dict[Tuple[int, int], list] = defaultdict(list)
    cells = lambda x0, y0, x1, y1: ((i, j) for i in range(math.floor(x0 / cell), math.floor(x1 / cell) + 1)      # noqa: E731
                                    for j in range(math.floor(y0 / cell), math.floor(y1 / cell) + 1))

    def put(kind, obj, layers, x0, y0, x1, y1):
        for at in cells(x0, y0, x1, y1):
            grid[at].append((kind, obj, layers))
    holes = []                              # (kind, item, its ends, its radius, the layers it passes)
    for v in pcb_data.vias:
        on, r = via_copper_layers(v, copper), v.size / 2.0
        put('via', v, on, v.x - r, v.y - r, v.x + r, v.y + r)
        if (v.drill or 0.0) > 0.0:
            holes.append(('via', v, (v.x, v.y), (v.x, v.y), v.drill / 2.0, on))
    shapes = filled_graphic_shapes(pcb_data)
    outlines = {id(s) for shape in shapes for s in shape.members}        # (one item with the shape they bound)
    for s in pcb_data.segments:
        r = copper_width(s) / 2.0
        if id(s) not in outlines:
            put('track', s, [s.layer], min(s.start_x, s.end_x) - r, min(s.start_y, s.end_y) - r,
                max(s.start_x, s.end_x) + r, max(s.start_y, s.end_y) + r)
    for shape in shapes:
        r = copper_width(shape.members[0]) / 2.0
        x0, y0, x1, y1 = shape._bbox
        put('shape', shape, [shape.members[0].layer], x0 - r, y0 - r, x1 + r, y1 + r)
    for fp in pcb_data.footprints.values():
        for p in fp.pads:
            on = [l for l in expand_pad_layers(list(p.layers or ()), copper) if l in copper] or sorted(
                l for l in p.layers or () if l.split('.')[-1] in ('Paste', 'Mask'))
            r = math.hypot(p.size_x, p.size_y) / 2.0
            put('pad', p, on, p.global_x - r, p.global_y - r, p.global_x + r, p.global_y + r)
            if (p.drill or 0.0) > 0.0:
                holes.append(('pad', p, *pad_drill_capsule(p), copper))
    name = lambda nid: getattr(pcb_data.nets.get(nid), 'name', '') or (f'net_{nid}' if nid else '')               # noqa: E731
    pad_ref = lambda p: f'{p.component_ref}.{p.pad_number}'                                                       # noqa: E731

    def gap(kind, obj, a, b, r):
        if kind == 'track':
            return _seg_seg_dist_coords(*a, *b, obj.start_x, obj.start_y, obj.end_x, obj.end_y) - r - copper_width(obj) / 2.0
        if kind == 'via':
            return point_to_segment_distance(obj.x, obj.y, *a, *b) - r - obj.size / 2.0
        if kind == 'shape':
            return 0.0 if any(obj.contains(*q) for q in (a, b)) else min(
                obj.boundary_distance(*q) for q in (a, b)) - r - copper_width(obj.members[0]) / 2.0
        return segment_pad_gap(*a, *b, obj) - r
    rows = []
    for hkind, hole, a, b, r, passes in holes:
        seen, outer = set(), {l.split('.')[0] + '.' for l in passes if l in ('F.Cu', 'B.Cu')}
        for at in cells(min(a[0], b[0]) - r - reach, min(a[1], b[1]) - r - reach,
                        max(a[0], b[0]) + r + reach, max(a[1], b[1]) + r + reach):
            for kind, obj, layers in grid.get(at, ()):
                if obj is hole or id(obj) in seen or only is not None and not {id(obj), id(hole)} & only:
                    continue
                seen.add(id(obj))
                it = obj.members[0] if kind == 'shape' else obj
                if matching_net_ids is not None and not {hole.net_id, it.net_id} & set(matching_net_ids):
                    continue
                on = [l for l in layers if l in passes or l.split('.')[-1] in ('Paste', 'Mask') and l.split('.')[0] + '.' in outer]
                apart = max(gap(kind, obj, a, b, r), 0.0) if on else reach
                if apart >= reach:
                    continue
                got = binder.bind(binder.item(hkind, hole), binder.item('track' if kind == 'shape' else kind, it), on)
                if got is None or got == 'unknown' or not got[0]:
                    continue
                need, rule, layer = got
                short = round(need - apart, 6)
                if short <= _grade_tol(need, clearance_margin):
                    continue
                rows.append({
                    'type': 'physical-hole', 'net1': name(hole.net_id), 'net2': name(it.net_id),
                    'hole_ref': 'via' if hkind == 'via' else pad_ref(hole), 'item': 'track' if kind == 'shape' else kind,
                    'item_ref': pad_ref(it) if kind == 'pad' else '', 'layer': layer, 'overlap_mm': float(short), 'gap_mm': round(apart, 6),
                    'required_mm': need, 'required_source': f"rule '{rule.name}'", 'rule': rule.name,
                    'hole_loc': ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0),
                    'item_loc': (it.global_x, it.global_y) if kind == 'pad' else (it.x, it.y) if kind == 'via'
                    else ((it.start_x + it.end_x) / 2.0, (it.start_y + it.end_y) / 2.0)})
    return rows, binder.unread


def hole_rule_grade_lines(grade):
    """One console line per rule of `hole_rule_step_grade`."""
    from design_rules import rule_label
    return [f"{rule_label(g['rule'])} (hole_clearance min {g['min']:g} mm): "
            f"{g['rows']} row(s) of this step's copper stand inside it, the nearest "
            f"{g['worst_mm']:g} mm from a hole; nets {', '.join(g['nets'][:12])}"
            + (f" and {len(g['nets']) - 12} more" if len(g['nets']) > 12 else '')
            for g in grade]


def check_via_drill_overlap(via1: Via, via2: Via, hole_to_hole_clearance: float,
                            clearance_margin: float = 0.05) -> Tuple[bool, float]:
    """Check if two via drill holes violate hole-to-hole clearance.

    Args:
        via1, via2: Via objects with drill attribute
        hole_to_hole_clearance: Minimum clearance between drill hole edges in mm
        clearance_margin: Fraction of clearance to use as tolerance (default 0.05 = 5%).

    Returns:
        (has_violation, overlap_mm)
    """
    # Required distance between drill hole centers
    required_dist = via1.drill / 2 + via2.drill / 2 + hole_to_hole_clearance
    actual_dist = math.sqrt((via1.x - via2.x)**2 + (via1.y - via2.y)**2)
    overlap = required_dist - actual_dist

    tolerance = _grade_tol(hole_to_hole_clearance, clearance_margin)
    if overlap > tolerance:
        return True, overlap
    return False, 0.0


def check_pad_drill_via_overlap(pad: Pad, via: Via, hole_to_hole_clearance: float,
                                clearance_margin: float = 0.05) -> Tuple[bool, float]:
    """Check if a via drill hole is too close to a pad's drill hole.

    Args:
        pad: Pad object with drill attribute (through-hole pad)
        via: Via to check against
        hole_to_hole_clearance: Minimum clearance between drill hole edges in mm
        clearance_margin: Fraction of clearance to use as tolerance (default 0.05 = 5%).

    Returns:
        (has_violation, overlap_mm)
    """
    if pad.drill <= 0:
        return False, 0.0  # SMD pad, no drill

    # Distance from the via's hole to the pad's drill CAPSULE (slot-aware:
    # a slot's hole edge follows its axis, not a long-dimension circle).
    from kicad_parser import pad_drill_capsule
    (c1x, c1y), (c2x, c2y), prad = pad_drill_capsule(pad)
    required_dist = prad + via.drill / 2 + hole_to_hole_clearance
    ddx, ddy = c2x - c1x, c2y - c1y
    len2 = ddx * ddx + ddy * ddy
    if len2 > 0:
        t = max(0.0, min(1.0, ((via.x - c1x) * ddx + (via.y - c1y) * ddy) / len2))
        actual_dist = math.sqrt((via.x - (c1x + t * ddx))**2 + (via.y - (c1y + t * ddy))**2)
    else:
        actual_dist = math.sqrt((pad.global_x - via.x)**2 + (pad.global_y - via.y)**2)
    overlap = required_dist - actual_dist

    tolerance = _grade_tol(hole_to_hole_clearance, clearance_margin)
    if overlap > tolerance:
        return True, overlap
    return False, 0.0


# --- Real-outline board-edge geometry (issue #236) ---------------------------
# A bounding-box-only check measures to the rectangular board extent. On a board
# with an internal cutout, slot, or notch, copper routed INTO the cutout sits
# inside the bbox and is never flagged. These helpers measure to the actual Edge.Cuts
# outline (outer ring + interior cutouts), matching KiCad's copper_edge_clearance.

def npth_slot_capsules(pcb_data):
    """Every NPTH SLOT on the board, as (p1, p2, radius, "REF.PAD") capsules.

    An NPTH slot (a milled oval) IS board edge to KiCad (#448): its edge
    provider grades copper proximity to a slot's hole wall as
    `copper_edge_clearance`, while a ROUND NPTH drill stays in the
    hole_clearance / copper-to-hole domain. Verified with kicad-cli 10 probes
    on sofle_pico: a track 0.22mm from the SW25 2.8x1.5 slot flags
    copper_edge_clearance; the same track 0.10mm from a round 3.0mm NPTH flags
    nothing.

    This lives here, next to `board_edge_geometry`, because a consumer that
    keeps copper off the board edge must keep it off these too -- at the EDGE
    floor, which is typically higher than the NPTH-to-track floor. The
    octolinear smoother mirrored the geometry with only the NPTH floor and
    straightened a sofle_pico track 0.1mm closer to SW25's slot: legal at
    `max(clearance, NPTH_TO_TRACK_CLEARANCE)` = 0.325mm, graded against
    `max(clearance, board_edge_clearance)` = 0.425mm, shipped 0.350mm. One
    source of the geometry, so the generator and the checker cannot disagree
    about what counts as an edge.
    """
    caps = []
    from kicad_parser import pad_drill_capsule as _pdc
    for fp in pcb_data.footprints.values():
        for pd in fp.pads:
            if getattr(pd, 'pad_type', '') != 'np_thru_hole' or pd.drill <= 0:
                continue
            (p1, p2, r) = _pdc(pd)
            if math.hypot(p2[0] - p1[0], p2[1] - p1[1]) <= 1e-9:
                continue  # round drill: not part of the milled edge
            caps.append((p1, p2, r, f"{pd.component_ref}.{pd.pad_number}"))
    return caps


def segment_to_npth_slots_distance(slot_caps, x1, y1, x2, y2):
    """Distance from a track CENTRELINE to the nearest NPTH slot WALL.

    `slot_caps` comes from `npth_slot_capsules`. Returns +inf when the board
    has no slots, so a caller can compare unconditionally. A caller keeping a
    track legal wants `>= board_edge_clearance + width / 2`, because a slot is
    milled edge (see `npth_slot_capsules`) -- not the NPTH-to-track floor.
    """
    if not slot_caps:
        return float('inf')
    from geometry_utils import closest_point_on_segment, segments_intersect
    best = float('inf')
    for (p1, p2, r, _ref) in slot_caps:
        if segments_intersect(x1, y1, x2, y2, p1[0], p1[1], p2[0], p2[1]):
            d = 0.0
        else:
            d = float('inf')
            for (px, py, qx1, qy1, qx2, qy2) in (
                    (x1, y1, p1[0], p1[1], p2[0], p2[1]),
                    (x2, y2, p1[0], p1[1], p2[0], p2[1]),
                    (p1[0], p1[1], x1, y1, x2, y2),
                    (p2[0], p2[1], x1, y1, x2, y2)):
                cx, cy = closest_point_on_segment(px, py, qx1, qy1, qx2, qy2)
                dd = math.hypot(px - cx, py - cy)
                if dd < d:
                    d = dd
        if d - r < best:
            best = d - r
    return best


def board_edge_geometry(board_info, rect_ring: bool = False
                        ) -> Tuple[List[List[Tuple[float, float]]],
                                   Optional[List[Tuple[float, float]]],
                                   List[List[Tuple[float, float]]]]:
    """Return (edge_rings, outer_outline, cutouts) for the real Edge.Cuts.

    edge_rings is the flat list of closed vertex rings (outer outline + each
    cutout) to measure clearance against; outer_outline / cutouts are returned
    separately for the on-board (inside-outline, outside-cutouts) test. Any ring
    is returned only if it has >=3 vertices; an empty edge_rings means the parser
    found no usable outline and the caller should fall back to the bbox checks.

    A plain rectangle parses with NO outer ring (extract_board_contours keeps
    only its bounds), so a caller that tests ``if rings:`` and has no bbox
    branch of its own measures no board edge at all on such a board -- an
    oracle strap was widened 0.07 mm into a 0.5 mm edge rule that way.
    ``rect_ring=True`` returns that rectangle as the outer ring instead: the
    real board's bounds (``parent_board_bounds`` on a local window, whose own
    bounds are no edge), else ``board_bounds``.
    """
    outlines = [o for o in (getattr(board_info, 'board_outlines', None) or [])
                if len(o) >= 3]
    if not outlines:
        outline = getattr(board_info, 'board_outline', None) or []
        outlines = [outline] if len(outline) >= 3 else []
    if not outlines and rect_ring:
        bb = (getattr(board_info, 'parent_board_bounds', None)
              or getattr(board_info, 'board_bounds', None))
        if bb:
            x0, y0, x1, y1 = bb
            outlines = [[(x0, y0), (x1, y0), (x1, y1), (x0, y1)]]
    cutouts = [c for c in (getattr(board_info, 'board_cutouts', None) or []) if len(c) >= 3]
    # `outer` is a LIST of outer rings (multi-outline boards, issue #304:
    # split keyboards carry several disjoint outlines in one file);
    # _point_on_board accepts either form. None when the board has no outline.
    outer = outlines or None
    rings = list(outlines)
    rings.extend(cutouts)
    # Milled inner contours (#505): Edge.Cuts geometry that is NOT a hole and
    # NOT an outer ring -- a pad-containing inner outline that
    # drop_pad_containing_cutouts reclassified. Copper must hold its edge
    # clearance from them, so they belong in `rings`; they must stay OUT of
    # `cutouts`, or _point_on_board would call every pad they enclose off-board
    # (the #291 regression this reclassification exists to avoid).
    rings.extend(c for c in (getattr(board_info, 'board_edge_contours', None) or [])
                 if len(c) >= 3)
    return rings, outer, cutouts


def laid_copper_edge_clearance(pcb_data, clearance: float) -> float:
    """The copper-to-edge clearance a step that takes no edge setting holds
    (#1677): the board's own `min_copper_edge_clearance`, else the copper
    clearance, raised to the fab floor -- `run_drc`'s grade of the same board.
    A project whose `copper_edge_clearance` severity is 'ignore' grades no
    band, so only the copper clearance is held. Read off `source_path`, so
    both fronts get it with no wiring."""
    from fix_kicad_drc_settings import fab_edge_floor
    src = getattr(pcb_data, 'source_path', '') or ''
    declared = 0.0
    if src and not os.path.isdir(src):
        if edge_clearance_severity(src) == 'ignore':
            return clearance
        from list_nets import board_constraint
        from fab_tiers import KICAD_FACTORY_RULES, rules_are_promised
        declared = board_constraint(src, 'min_copper_edge_clearance')
        if declared is None and rules_are_promised():
            # what KiCad grades a board at whose project leaves the rule out
            declared = KICAD_FACTORY_RULES['min_copper_edge_clearance']
    return max(declared if declared and declared > 0 else clearance, fab_edge_floor())


def new_copper_refusal(segs, vias, pcb_data, config) -> str:
    """'' when every piece of not-yet-laid copper clears the board's existing
    copper of OTHER nets, else why not -- graded with this module's own
    primitives at `config.pair_clearance` (the clearance between two nets'
    copper), with no tolerance: tracks against tracks on their layer, against
    vias and pads; barrels against tracks, vias, pads and drills
    (hole-to-hole on any net, vias' and pads'). Plated copper is held at the
    copper clearance, as the router holds it; `config.hole_clearance` is the
    floor for an NPTH wall, graded at its drill; the board's .kicad_dru hole
    rules are graded by `hole_rule_refusal`.

    For copper a generator lays as GIVEN geometry, or commits from a search
    whose map could not see the board as it is: the diff-pair crossover
    (#1055; a barrel on the partner's pad, a leg into a routed pair's track)
    and the KiCad-oracle's rescue vias (#2010)."""
    segs, vias = list(segs), list(vias)
    if not segs and not vias:
        return ''
    layers = list(config.layers)
    hc = getattr(config, 'hole_clearance', 0.0) or 0.0
    h2h = getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0
    xs, ys = [], []
    for s in segs:
        xs += [s.start_x, s.end_x]
        ys += [s.start_y, s.end_y]
    for v in vias:
        xs.append(v.x)
        ys.append(v.y)
    reach = 2.0 + max([config.via_size, config.track_width, hc, h2h] + [v.size for v in vias])
    x0, x1, y0, y1 = min(xs) - reach, max(xs) + reach, min(ys) - reach, max(ys) + reach

    def near(ax, ay, bx=None, by=None):
        bx = ax if bx is None else bx
        by = ay if by is None else by
        return not (max(ax, bx) < x0 or min(ax, bx) > x1 or max(ay, by) < y0 or min(ay, by) > y1)

    b_segs = [t for t in pcb_data.segments if near(t.start_x, t.start_y, t.end_x, t.end_y)]
    b_vias = [w for w in pcb_data.vias if near(w.x, w.y)]
    b_pads = [p for fp in pcb_data.footprints.values() for p in fp.pads if near(p.global_x, p.global_y)]

    def clr(a, b, layer=None):
        return config.pair_clearance(a, b, layer) if hasattr(config, 'pair_clearance') else config.clearance

    def npth(p):
        return p.pad_type == 'np_thru_hole'

    def to_hole(px, py, p, x1, y1, x2=None, y2=None):
        """Distance from a point (or segment) to `p`'s drill capsule edge."""
        from kicad_parser import pad_drill_capsule
        (c1x, c1y), (c2x, c2y), prad = pad_drill_capsule(p)
        if x2 is None:
            from geometry_utils import point_to_segment_distance
            return point_to_segment_distance(x1, y1, c1x, c1y, c2x, c2y) - prad
        from geometry_utils import segment_to_segment_distance
        return segment_to_segment_distance(x1, y1, x2, y2, c1x, c1y, c2x, c2y) - prad

    # What run_drc waives at the pad a track begins at, a generator may lay: its net tie's other pad, touched where its own lies (KiCad's exemption); the one
    # pad of another part that its own lies on as the board is given (PCBData.overlaid_pads); and the copper its own part draws round it
    # (graphic_own_pad_nets, as the obstacle map lifts it).
    drawn = graphic_own_pad_nets(pcb_data) if any(getattr(t, 'graphic', False) for t in b_segs) else {}

    def at_its_pad(s, p):
        return hasattr(pcb_data, 'net_tie_exempt_pad_ids') and (id(p) in pcb_data.overlaid_pads(s.net_id) or id(p) in pcb_data.net_tie_exempt_pad_ids(s.net_id)
                                                                and _net_tie_span_waived(pcb_data, s, s.net_id, p, clr(s.net_id, p.net_id, s.layer)))

    # Plated barrels and plated pads are held at the copper clearance -- the
    # router's own rule (its run says "plated holes and vias: copper
    # clearance"; the via's ring and the DRC-floor writeback keep KiCad's
    # min_hole_clearance consistent with it). `hc` is the floor for an NPTH
    # wall only, which has no copper (an NPTH pad's size is its mask
    # opening): an NPTH hole is graded by its drill, never as copper. #2010:
    # raising every barrel by hc refused a rescue via 0.1615 off a track's
    # hole edge on a board whose rule was 0.155, KiCad clean.
    for s in segs:
        for t in b_segs:
            # (the overlap test measures from the tracks' ends: of two that cross
            # in the middle it knows only how far off the ends stand)
            if t.net_id != s.net_id and t.layer == s.layer and s.net_id not in drawn.get(id(t), ()) and (
                    segments_cross(s, t, touching=True)[0]
                    or check_segment_overlap(s, t, clr(s.net_id, t.net_id, s.layer), 0.0)[0]):
                return f'track {s.layer} grazes net {t.net_id} track'
        for w in b_vias:
            if w.net_id != s.net_id and check_via_segment_overlap(
                    w, s, clr(s.net_id, w.net_id, s.layer), 0.0)[0]:
                return f'track {s.layer} grazes net {w.net_id} via'
        for p in b_pads:
            if npth(p):
                if p.drill and to_hole(0, 0, p, s.start_x, s.start_y, s.end_x, s.end_y) \
                        < s.width / 2.0 + max(hc, clr(s.net_id, 0, s.layer)) - 1e-6:
                    return f'track {s.layer} within the NPTH floor of {p.component_ref}.{p.pad_number}'
                continue
            if p.net_id != s.net_id and check_pad_segment_overlap(
                    p, s, clr(s.net_id, p.net_id, s.layer), layers, 0.0)[0] and not at_its_pad(s, p):
                return f'track {s.layer} grazes pad {p.component_ref}.{p.pad_number}'
    for v in vias:
        for t in b_segs:
            if t.net_id != v.net_id and check_via_segment_overlap(
                    v, t, clr(v.net_id, t.net_id, t.layer), 0.0)[0]:
                return f'barrel grazes net {t.net_id} track on {t.layer}'
        for w in b_vias:
            if w.net_id != v.net_id and check_via_via_overlap(v, w, clr(v.net_id, w.net_id), 0.0)[0]:
                return f'barrel grazes net {w.net_id} via'
            if h2h > 0 and check_via_drill_overlap(v, w, h2h, 0.0)[0]:
                return f'drill within hole-to-hole of net {w.net_id} via'
        for p in b_pads:
            if h2h > 0 and p.drill and check_pad_drill_via_overlap(p, v, h2h, 0.0)[0]:
                return f'drill within hole-to-hole of {p.component_ref}.{p.pad_number}'
            if npth(p):
                if p.drill and to_hole(0, 0, p, v.x, v.y) \
                        < v.size / 2.0 + max(hc, clr(v.net_id, 0)) - 1e-6:
                    return f'barrel within the NPTH floor of {p.component_ref}.{p.pad_number}'
                continue
            if p.net_id != v.net_id and check_pad_via_overlap(
                    p, v, clr(v.net_id, p.net_id), layers, 0.0)[0]:
                return f'barrel grazes pad {p.component_ref}.{p.pad_number}'
    why = hole_rule_refusal(pcb_data, getattr(config, 'rules', None), segs, vias)
    return why or ''


class BoardEdgeGate:
    """The board's Edge.Cuts as a generator that does not read the obstacle
    map must see them (#1677): off the board or inside a cut-out is refused
    outright, and copper holds `edge_clearance` from every ring. The geometry
    is `board_edge_geometry`, so generator and checker agree on what an edge
    is."""

    def __init__(self, pcb_data, edge_clearance: float):
        self.rings, self.outer, self.cutouts = board_edge_geometry(
            pcb_data.board_info, rect_ring=True)
        self.clearance = edge_clearance

    def __bool__(self):
        return bool(self.rings)

    def via_refused(self, x, y, size) -> bool:
        return bool(self.rings) and (
            not _point_on_board(x, y, self.outer, self.cutouts)
            or _point_to_rings_distance(x, y, self.rings)
            < size / 2.0 + self.clearance - 1e-6)

    def segment_refused(self, x1, y1, x2, y2, width) -> bool:
        return bool(self.rings) and (
            not _point_on_board(x1, y1, self.outer, self.cutouts)
            or not _point_on_board(x2, y2, self.outer, self.cutouts)
            or _segment_to_rings_distance(x1, y1, x2, y2, self.rings)
            < width / 2.0 + self.clearance - 1e-6)


# -- #962: footprint graphic copper against the board outline -----------------
#
# `accepted: immutable-graphic` used to waive ANY footprint graphic copper at the
# board edge, including copper hanging clean off the board. The reasoning, "no
# routing pass can fix it", holds for a routing grade and fails for a placement
# grade: `place_pose set U2 115.34 93.6 --rot 90` pushed esp_prog U2's F.Cu tab
# 1.11 mm off the outline while every instrument read clean. These helpers
# measure it. `run_drc`, `placement.legality.grade_pad_legality` and
# `render_placement` all CALL them, so there is exactly one answer.

def milled_rings_enclosing(milled, points) -> frozenset:
    """Indices into `milled` of the milled rings enclosing any of `points`.

    A part OWNS a milled relief its own pads sit inside (#628). The placement
    channel exempts that ring from the part's off-outline test, and so does
    the graphic-copper census here. This is the one implementation;
    `legality.BoardOutlineGate.rings_enclosing` delegates to it.
    """
    owned = set()
    for i, ring in enumerate(milled or ()):
        for (px, py) in points:
            if _point_in_poly(px, py, ring):
                owned.add(i)
                break
    return frozenset(owned)


def graphic_owner_state(owner_ref: str, footprints) -> str:
    """Why a piece of graphic copper may or may not sit off the board.

    - ``'board-level'``: a board-level `gr_*` (no owner). Board art: no part
      move put it there.
    - ``'board-outline'``: the owner draws the board's own boundary
      (`owns_board_outline`, #829), so its copper sits on the outline by
      design.
    - ``'locked'`` / ``'movable'``: a part whose pose can be placed. A lock is
      reported but is NOT a waiver: placement stamps `(locked yes)` itself
      (`seeder.stamp_locked`, the skill's scoping rule), so the next lap would
      launder the overrun the last lap made.
    - ``'unresolved'``: an owner key with no footprint. A waiver must be
      established positively, so this is graded.
    """
    if not owner_ref:
        return 'board-level'
    fp = (footprints or {}).get(owner_ref)
    if fp is None:
        return 'unresolved'
    if getattr(fp, 'owns_board_outline', False):
        return 'board-outline'
    return 'locked' if getattr(fp, 'locked', False) else 'movable'


#: Owner states whose off-outline copper is waived.
GRAPHIC_WAIVED_STATES = ('board-level', 'board-outline')


def graphic_copper_shapes(pcb_data):
    """Graphic copper segments regrouped into their SHAPES.

    Each shape is `{'owner', 'layer', 'kind', 'uuid', 'segs'}`. The parsers emit
    a shape's outline as consecutive segments, each starting where the last
    ended. Regrouping by that chain rather than by uuid works on both parse
    paths (pcbnew graphic segments carry no uuid).
    """
    out = []
    cur = []

    def closed(chain):
        return (len(chain) >= 2 and abs(chain[-1].end_x - chain[0].start_x) <= 1e-9
                and abs(chain[-1].end_y - chain[0].start_y) <= 1e-9)
    for sg in getattr(pcb_data, 'segments', None) or []:
        if not getattr(sg, 'graphic', False):
            if cur:
                out.append(cur)
                cur = []
            continue
        # A chain ENDS when it has closed on its own start. Otherwise a second
        # shape that happens to start where the first closed would be merged
        # into it: a nested poly starting at its parent's first vertex became
        # one ring, and the even-odd test read the nested poly as a HOLE
        # (#962 phase-1 verification, round 2). EXCEPT when the next segment
        # carries the SAME uuid: that is one polygon revisiting its start, a
        # keyhole whose bridge begins at vertex 0, and splitting it made the
        # filled-interior test read the keyhole's copper-free hole as copper
        # (phase-2 verification, round 2). pcbnew-built segments carry no
        # uuid, so there the closure rule alone decides.
        same_shape = bool(cur and getattr(sg, 'uuid', '')
                          and getattr(sg, 'uuid', '') == getattr(cur[-1], 'uuid', ''))
        if cur and ((closed(cur) and not same_shape)
                    or cur[-1].layer != sg.layer
                    or getattr(cur[-1], 'owner_ref', '') != getattr(sg, 'owner_ref', '')
                    or getattr(cur[-1], 'graphic_kind', '') != getattr(sg, 'graphic_kind', '')
                    or abs(cur[-1].end_x - sg.start_x) > 1e-9
                    or abs(cur[-1].end_y - sg.start_y) > 1e-9):
            out.append(cur)
            cur = []
        cur.append(sg)
    if cur:
        out.append(cur)
    return [{'owner': getattr(s[0], 'owner_ref', ''), 'layer': s[0].layer,
             'kind': getattr(s[0], 'graphic_kind', ''), 'uuid': s[0].uuid or '',
             'segs': s} for s in out]


def _graphic_samples(shape, step: float = 0.05):
    """(x, y, half_width, seg) samples along a shape's copper.

    Uses the stroke AS DRAWN (`drawn_width`), not the obstacle width: a filled
    shape drawn at stroke 0 is modelled at TRACK_WIDTH, which would add a
    phantom 0.15 mm reach. A circle is sampled on its TRUE curve, because the
    inscribed polygon's chord midpoints sit inside it.
    """
    segs = shape['segs']
    s0 = segs[0]
    dw = getattr(s0, 'drawn_width', None)
    hw = (dw if dw is not None else s0.width) / 2.0
    circ = getattr(s0, 'graphic_circle', None)
    if circ is not None:
        cx, cy, r = circ
        n = max(32, int(2 * math.pi * r / step) + 1)
        return [(cx + r * math.cos(2 * math.pi * k / n),
                 cy + r * math.sin(2 * math.pi * k / n), hw, s0) for k in range(n)]
    pts = []
    for sg in segs:
        L = math.hypot(sg.end_x - sg.start_x, sg.end_y - sg.start_y)
        k = max(1, int(L / step) + 1)
        for t in range(k + 1):
            pts.append((sg.start_x + (sg.end_x - sg.start_x) * t / k,
                        sg.start_y + (sg.end_y - sg.start_y) * t / k, hw, sg))
    return pts


def _filled_interior_edge_depth(shape, rings, step: float = 0.05):
    """(depth, nearest segment, edge point) of the edge deepest inside a
    FILLED closed shape, or (-inf, None, None).

    `depth` is the edge point's distance to the shape's outline plus half the
    drawn stroke: the copper surrounds that edge point to at least that
    radius. Only edge samples strictly inside the shape count. Rings are
    skipped when their bounding box misses the shape's.
    """
    segs = shape['segs']
    s0 = segs[0]
    none = (-float('inf'), None, None)
    if not getattr(s0, 'graphic_filled', False):
        return none
    dw = getattr(s0, 'drawn_width', None)
    hw = (dw if dw is not None else s0.width) / 2.0
    circ = getattr(s0, 'graphic_circle', None)
    if circ is not None:
        cx, cy, r = circ
        bx0, by0, bx1, by1 = cx - r, cy - r, cx + r, cy + r
        poly = None
    else:
        if (len(segs) < 3 or abs(segs[-1].end_x - s0.start_x) > 1e-9
                or abs(segs[-1].end_y - s0.start_y) > 1e-9):
            return none
        poly = [(sg.start_x, sg.start_y) for sg in segs]
        bx0 = min(p[0] for p in poly)
        by0 = min(p[1] for p in poly)
        bx1 = max(p[0] for p in poly)
        by1 = max(p[1] for p in poly)
    # Edge samples inside the shape's box, then the inside test and the
    # distance to the outline, vectorised: an 800-vertex filled polygon over
    # three cutouts took ~1 s one sample at a time (phase-2 verification N2).
    pts = []
    for ring in rings:
        n = len(ring)
        for i in range(n):
            ax, ay = ring[i]
            qx, qy = ring[(i + 1) % n]
            if (max(ax, qx) < bx0 or min(ax, qx) > bx1
                    or max(ay, qy) < by0 or min(ay, qy) > by1):
                continue
            L = math.hypot(qx - ax, qy - ay)
            k = max(1, int(L / step) + 1)
            t = np.arange(k + 1) / k
            pts.append(np.column_stack((ax + (qx - ax) * t, ay + (qy - ay) * t)))
    if not pts:
        return none
    P = np.concatenate(pts)
    P = P[(P[:, 0] >= bx0) & (P[:, 0] <= bx1) & (P[:, 1] >= by0) & (P[:, 1] <= by1)]
    if not len(P):
        return none
    if poly is None:
        inner = r - np.hypot(P[:, 0] - cx, P[:, 1] - cy)
        near_idx = None
    else:
        V = np.asarray(poly, dtype=float)
        Vj = np.roll(V, 1, axis=0)                 # (poly[j], poly[i]) pairs
        px, py = P[:, 0:1], P[:, 1:2]
        yi, yj, xi, xj = V[:, 1], Vj[:, 1], V[:, 0], Vj[:, 0]
        straddle = (yi > py) != (yj > py)
        with np.errstate(divide='ignore', invalid='ignore'):
            xcross = (xj - xi) * (py - yi) / (yj - yi) + xi
        inside = (np.count_nonzero(straddle & (px < xcross), axis=1) % 2) == 1
        P = P[inside]
        if not len(P):
            return none
        A = np.array([(sg.start_x, sg.start_y) for sg in segs])
        B = np.array([(sg.end_x, sg.end_y) for sg in segs])
        D = B - A
        dd = np.einsum('ij,ij->i', D, D)
        dd[dd == 0] = 1.0
        rel = P[:, None, :] - A[None, :, :]
        tt = np.clip(np.einsum('pij,ij->pi', rel, D) / dd, 0.0, 1.0)
        C = A[None, :, :] + tt[:, :, None] * D[None, :, :]
        dist = np.hypot(P[:, None, 0] - C[:, :, 0], P[:, None, 1] - C[:, :, 1])
        near_idx = np.argmin(dist, axis=1)
        inner = dist[np.arange(len(P)), near_idx]
    keep = inner > 1e-9
    if not np.any(keep):
        return none
    k = int(np.argmax(np.where(keep, inner, -np.inf)))
    near = s0 if near_idx is None else segs[int(near_idx[k])]
    return (float(inner[k]) + hw, near, (float(P[k, 0]), float(P[k, 1])))


def graphic_outline_overrun(shape, board_info, owned_milled=frozenset(),
                            _geom=None) -> Tuple[float, Optional[object], Optional[tuple]]:
    """How far (mm) a graphic copper shape reaches past the board outline.

    Returns `(overrun, worst_segment, worst_point)`. The overrun is signed:
    positive means copper lies beyond an edge; negative means the whole shape
    clears every edge by that much. Measured at margin 0 with the drawn
    stroke:
    - a sample OFF the board contributes `distance to the outline + half the
      stroke`;
    - a sample ON the board contributes `half the stroke - distance to the
      nearest edge`, which is positive when the stroke crosses the edge.

    The edges are the outer rings, the cutouts, and the milled inner contours
    (#505), minus the milled rings the owner itself carries (`owned_milled`,
    indices into `board_edge_contours`; #628). With no outline, the board
    bounding box stands in.

    A FILLED shape (`Segment.graphic_filled`) is copper inside too, so an edge
    can run through it without coming near its outline: a cutout lying wholly
    inside a filled tab. Every edge sample strictly inside the filled shape
    contributes how deep inside the copper it runs (distance to the shape's
    outline + half the stroke). The copper reaches at least that far past the
    edge, so this is a lower bound; an outline sample off the board still
    gives the exact reach.
    """
    if _geom is None:
        _geom = _graphic_outline_geometry(board_info)
    rings, outer, cutouts, milled, bounds = _geom
    kept_milled = [m for i, m in enumerate(milled) if i not in owned_milled]
    dist_rings = [r for r in rings if not any(r is m for m in milled)] + kept_milled
    best, worst_seg, worst_pt = -float('inf'), None, None
    if dist_rings:
        best, worst_seg, worst_pt = _filled_interior_edge_depth(shape, dist_rings)
    for (x, y, hw, sg) in _graphic_samples(shape):
        if dist_rings or outer:
            d = _point_to_rings_distance(x, y, dist_rings) if dist_rings else float('inf')
            if not _point_on_board(x, y, outer, cutouts):
                ov = d + hw
            else:
                ov = hw - d
        elif bounds:
            x0, y0, x1, y1 = bounds
            inside = x0 <= x <= x1 and y0 <= y <= y1
            d = min(abs(x - x0), abs(x1 - x), abs(y - y0), abs(y1 - y))
            if not inside:
                d = math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1))
            ov = (d + hw) if not inside else (hw - d)
        else:
            return (-float('inf'), None, None)
        if ov > best:
            best, worst_seg, worst_pt = ov, sg, (x, y)
    return best, worst_seg, worst_pt


def _graphic_outline_geometry(board_info):
    rings, outer, cutouts = board_edge_geometry(board_info)
    milled = [c for c in (getattr(board_info, 'board_edge_contours', None) or [])
              if len(c) >= 3]
    return rings, outer, cutouts, milled, getattr(board_info, 'board_bounds', None)


def _reposed_shape(shape, fp):
    """The shape moved to its owner's CURRENT pose, or None when the owner has
    not moved since parse (or has no recorded parse pose), or False when it
    changed side (a mirror this does not re-derive).

    Graphic copper is placed at parse time. A caller that moves
    `Footprint.x/y/rotation` in memory, as placement engines do, would
    otherwise grade the copper where the part used to be. The transform goes
    through the parser's own `_global_to_local` / `local_to_global` pair, the
    one both parse paths use.
    """
    if fp is None:
        return None
    pp = getattr(fp, 'parsed_pose', None)
    if not pp:
        return None
    x0, y0, r0, l0 = pp
    x1, y1, r1 = fp.x, fp.y, (fp.rotation or 0.0)
    if fp.layer != l0:
        return False
    dr = ((r1 - r0) + 180.0) % 360.0 - 180.0
    if abs(x1 - x0) < 1e-9 and abs(y1 - y0) < 1e-9 and abs(dr) < 1e-9:
        return None
    from kicad_parser import _global_to_local, local_to_global
    from types import SimpleNamespace

    def mv(gx, gy):
        lx, ly = _global_to_local(x0, y0, r0, gx, gy)
        return local_to_global(x1, y1, r1, lx, ly)
    segs = []
    for sg in shape['segs']:
        a = mv(sg.start_x, sg.start_y)
        b = mv(sg.end_x, sg.end_y)
        circ = getattr(sg, 'graphic_circle', None)
        if circ is not None:
            c = mv(circ[0], circ[1])
            circ = (c[0], c[1], circ[2])
        segs.append(SimpleNamespace(
            start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=sg.width,
            layer=sg.layer, net_id=sg.net_id, uuid=sg.uuid, graphic=True,
            owner_ref=getattr(sg, 'owner_ref', ''),
            drawn_width=getattr(sg, 'drawn_width', None),
            graphic_kind=getattr(sg, 'graphic_kind', ''), graphic_circle=circ,
            graphic_filled=getattr(sg, 'graphic_filled', False),
            _source=sg))
    return dict(shape, segs=segs)


def footprint_graphic_outline_census(pcb_data) -> dict:
    """Every graphic copper shape measured against the outline (#962).

    Returns `{'rows': [...], 'unmeasured': [...], 'basis': str}`. Each row has
    owner_ref, owner_state, layer, kind, uuid, overrun_mm (signed), seg_loc
    (the worst segment) and point (the worst sample).

    `unmeasured` names copper the parser does not model, so its absence here
    is not a pass: pad-less footprints (logos, #146) and bezier curves (the
    parser's `graphic_copper_unmeasured`).
    """
    bi = pcb_data.board_info
    geom = _graphic_outline_geometry(bi)
    milled = geom[3]
    fps = getattr(pcb_data, 'footprints', None) or {}
    owned_cache = {}
    rows = []
    unmeasured = list(getattr(pcb_data, 'graphic_copper_unmeasured', None) or [])
    no_outline = not (geom[0] or geom[1] or geom[4])
    for shape in graphic_copper_shapes(pcb_data):
        owner = shape['owner']
        if no_outline:
            # Nothing to measure against. Say so rather than return an empty,
            # clean-looking row list.
            if owner and not any(u.get('owner_ref') == owner
                                 and u.get('kind') == 'no-outline'
                                 for u in unmeasured):
                unmeasured.append({'owner_ref': owner, 'kind': 'no-outline',
                                   'reason': 'the board has no Edge.Cuts outline '
                                             'to measure graphic copper against'})
            continue
        state = graphic_owner_state(owner, fps)
        moved = _reposed_shape(shape, fps.get(owner) if owner else None)
        if moved is False:
            if not any(u.get('owner_ref') == owner and u.get('kind') == 'moved-side'
                       for u in unmeasured):
                unmeasured.append({'owner_ref': owner, 'kind': 'moved-side',
                                   'reason': 'the part changed SIDE in memory since '
                                             'parse; its graphic copper is not '
                                             're-derived (re-parse the written board)'})
            continue
        if moved is not None:
            shape = moved
        if owner not in owned_cache:
            fp = fps.get(owner)
            pts = [(p.global_x, p.global_y) for p in (fp.pads if fp else [])]
            owned_cache[owner] = milled_rings_enclosing(milled, pts) if pts else frozenset()
        ov, sg, pt = graphic_outline_overrun(shape, bi, owned_cache[owner], _geom=geom)
        if sg is None:
            continue
        rows.append({
            'owner_ref': owner, 'owner_state': state, 'layer': shape['layer'],
            'kind': shape['kind'], 'uuid': shape['uuid'],
            'item1': graphic_item_label(sg),
            'overrun_mm': round(ov, 6),
            'seg_loc': (sg.start_x, sg.start_y, sg.end_x, sg.end_y),
            'point': (round(pt[0], 4), round(pt[1], 4)),
            # ids of the PARSED segments (a re-posed shape carries proxies)
            'seg_ids': [id(getattr(s, '_source', s)) for s in shape['segs']],
        })
    return {
        'rows': rows,
        'unmeasured': unmeasured,
        'basis': ('graphic copper shapes (drawn stroke, true circles) against the '
                  'real outline + cutouts + milled contours not owned by the part, '
                  'at margin 0; an edge running inside a filled shape counts by '
                  'its depth in the copper'),
    }


#: #962 D6 accepted classes for a via in a paste opening (published, never
#: counted): the via is filled+capped, or the --baseline board already had it.
VIA_IN_PASTE_ACCEPTED = ('protected-via-in-paste', 'inherited-via-in-paste',
                         'undeclarable-via-in-paste')

#: #1558: the item types that set copper of two DIFFERENT nets against each
#: other, the only ones a JSON item's `short` can be true on. A drill-spacing
#: item measures drill to drill (the two barrels' copper is its own via-via or
#: pad-via item), a hole item copper to a drill wall, an edge item copper to
#: the outline, and a *-same-net item has one net.
SHORT_TYPES = frozenset(('pad-pad', 'pad-segment', 'pad-via', 'via-via',
                         'via-segment', 'segment-segment',
                         'segment-segment-track-rule', 'segment-crossing'))

#: #1563: the SHORT_TYPES that are copper in contact BY DEFINITION, so they
#: carry no `overlap_mm` to grade: two tracks of different nets crossing on
#: one layer. Their JSON `short` is true without one.
CONTACT_TYPES = frozenset(('segment-crossing',))

#: #1558: drill-to-drill items, graded at the hole-to-hole floor.
DRILL_SPACING_TYPES = frozenset(('via-drill-hole', 'pad-drill-via-drill',
                                 'pad-drill-via-drill-same-net'))


#: #1388: a rule that binds no net grades nothing, and "N rule(s)" read as
#: graded and clean.
_UNBOUND_RULE_NOTE = ("NOT GRADING: rule '{rname}' binds no net on this board "
                      "(its condition names a class or net the board lacks, or a "
                      "later rule takes every net it matches) -- it grades nothing")


LengthRuleNets = namedtuple('LengthRuleNets',
                            'rules notes bound undecided names member')


def length_rule_nets(path, pcb_data, net_ids=None, time_domain: bool = False):
    """The `.kicad_dru` length windows (#1313) and the nets they grade.

    `bound` is {net id: rule} in net-name order, for every net (in `net_ids`
    when given) with two pads or more whose binding rule -- KiCad's, the last
    match in file order (`kicad_dru.binding_length_rule`) -- has a min or a
    max. `undecided` is {rule name: (reason, [net names])} for the nets whose
    walk reaches a rule of unmodelled scope first. `names` and `member` are
    the board's net names by id and their class memberships. With no rule,
    `rules` is [] and only `notes` may say why. check_drc's length pass
    grades `bound`; the strict collapse keeps those nets' via-centre stubs
    (#1798, cleanup_pipeline._centre_stub_net_ids)."""
    from kicad_dru import read_board_length_rules, binding_length_rule
    rules, notes = read_board_length_rules(path, time_domain=time_domain)
    if not rules:
        return LengthRuleNets([], notes, {}, {}, {}, {})
    from list_nets import net_class_memberships
    names = {nid: n.name for nid, n in pcb_data.nets.items() if nid and n.name}
    board_names = set(names.values())
    member = net_class_memberships(path, names)
    bound, undecided = {}, {}
    for nid, name in sorted(names.items(), key=lambda kv: kv[1]):
        if net_ids is not None and nid not in net_ids:
            continue
        if len(pcb_data.pads_by_net.get(nid) or ()) < 2:
            continue
        rule, blocker = binding_length_rule(rules, name, member.get(nid),
                                            board_names)
        if blocker is not None:
            undecided.setdefault(blocker.name,
                                 (blocker.unsupported, []))[1].append(name)
        elif rule is not None and (rule.min_mm is not None
                                   or rule.max_mm is not None):
            bound[nid] = rule
    return LengthRuleNets(rules, notes, bound, undecided, names, member)


def _length_rule_pass(pcb_file, pcb_data, matching_net_ids, violations, quiet):
    """Grade every `.kicad_dru` length window (#1313).

    `(constraint length (min ..) (max ..))` bounds each matching net's routed
    length, and KiCad's DRC reports `length_out_of_range` outside it. Nothing
    here read it: on imx6ulz (gp14 H21) KiCad reported 8 DRAM_LDQ nets out of
    their 11.5-14.5 mm window while check_drc and board_score read clean.

    Rules come from `kicad_dru.read_board_length_rules`; the rule binding a
    net is KiCad's (last matching rule in file order). A net is measured as
    KiCad's length DRC measures it, `net_queries.net_match_length(mode
    'total')`: its track and via-barrel copper plus every pad's pad-to-die
    length, as the installed kicad-cli's release measures them
    (`net_queries.length_measure_release`, #1432). A net out of its window is a `length-out-of-range` violation. Two
    populations are reported and NOT graded: a net whose pads are not joined
    by track copper (not routed yet; the connectivity check already counts
    it), and a net whose binding rule's scope is not modelled -- named with
    its reason, never silently dropped. Nets with fewer than two pads are
    skipped. Returns the summary, or None when the board has no length rule.
    """
    path = pcb_file or getattr(pcb_data, 'source_path', '') or ''
    lr = length_rule_nets(path, pcb_data, matching_net_ids, time_domain=True)
    if not lr.rules:
        if lr.notes and not quiet:
            for n in lr.notes:
                print(f"  .kicad_dru: {n}")
        return None
    from net_queries import net_match_length
    rules, notes, names, member = lr.rules, lr.notes, lr.names, lr.member
    undecided = lr.undecided
    graded, unmeasured = 0, []
    timing = _TimeDomain(path, pcb_data, member, names)
    for nid, rule in lr.bound.items():
        name = names[nid]
        if rule.unit == 'ps':
            # #1846: a bound in time units, against the tuning profile's delay
            length = timing.delay(nid, rule, undecided)
            if length is None:
                if not timing.unmodelled(nid):
                    unmeasured.append(name)
                continue
            graded += 1
            bound = limit = None
            if rule.min_mm is not None and length < rule.min_mm - 1e-6:
                bound, limit = 'min', rule.min_mm
            elif rule.max_mm is not None and length > rule.max_mm + 1e-6:
                bound, limit = 'max', rule.max_mm
            if bound:
                violations.append({
                    'type': 'length-out-of-range', 'net1': name, 'rule': rule.name,
                    'severity': rule.severity, 'unit': 'ps',
                    'delay_ps': round(length, 4), 'bound': bound, 'limit_ps': limit,
                    'min_ps': rule.min_mm, 'max_ps': rule.max_mm,
                    'excess_ps': round(abs(length - limit), 4)})
            continue
        length = net_match_length(pcb_data, nid, 'total')
        if length is None:
            unmeasured.append(name)
            continue
        graded += 1
        bound = limit = None
        if rule.min_mm is not None and length < rule.min_mm - 1e-6:
            bound, limit = 'min', rule.min_mm
        elif rule.max_mm is not None and length > rule.max_mm + 1e-6:
            bound, limit = 'max', rule.max_mm
        if bound:
            violations.append({
                'type': 'length-out-of-range',
                'net1': name,
                'rule': rule.name,
                'severity': rule.severity,
                'length_mm': round(length, 4),
                'bound': bound,
                'limit_mm': limit,
                'min_mm': rule.min_mm,
                'max_mm': rule.max_mm,
                'excess_mm': round(abs(length - limit), 4),
            })
    from kicad_dru import unbound_length_rules
    unbound = [r.name for r in unbound_length_rules(rules, names, member)]
    from net_queries import installed_kicad_release, length_measure_release
    summary = {'rules': len(rules), 'graded': graded,
               'calibrated_to_kicad': length_measure_release(),
               'installed_kicad': installed_kicad_release(),
               'out_of_range': sum(1 for v in violations
                                   if v['type'] == 'length-out-of-range'),
               'unmeasured': unmeasured, 'unbound_rules': unbound,
               'not_graded': {k: {'kind': 'length', 'reason': r, 'nets': n}
                              for k, (r, n) in undecided.items()}}
    if not quiet:
        print(f"Length rules (.kicad_dru, #1313): {len(rules)} rule(s); "
              f"{graded} net(s) graded, {summary['out_of_range']} out of range"
              + (f"; {len(unmeasured)} not measured (pads not joined by "
                 f"track copper): {', '.join(unmeasured[:6])}"
                 + (' ...' if len(unmeasured) > 6 else '') if unmeasured else ''))
        for rname, (why, nets) in undecided.items():
            # #1813: the kind in parentheses, as every NOT GRADED line has it --
            # board_score reads the rule from this line, and a bare form is a
            # rule nothing downstream sees.
            print(f"  NOT GRADED (length): rule '{rname}' ({why}) -- {len(nets)} "
                  f"net(s) it may bind are not graded here; KiCad still grades them")
        for rname in unbound:
            print(f"  {_UNBOUND_RULE_NOTE.format(rname=rname)}")
        if graded:
            from net_queries import length_measure_note
            print(f"  (length) {length_measure_note()}")
        for n in notes:
            print(f"  .kicad_dru: {n}")
        timing.report('length')
    return summary


class _TimeDomain:
    """#1846: the delays a time-domain (`ps`) length or skew rule is graded
    against -- `tuning_profiles.DelayModel`, built on first use -- and what
    one pass has to say about them afterwards."""

    def __init__(self, path, pcb_data, member, names):
        self._args = (path, pcb_data, member)
        self._names = names
        self._model = None
        self._zero: Dict[str, List[str]] = {}     # no track/via delay, by reason
        self._unmodelled: set = set()
        self.used = False

    def delay(self, nid, rule, undecided):
        """The net's delay in ps; None when it is not measured. A net whose
        profile is not modelled is listed under ``rule`` in ``undecided``."""
        if self._model is None:
            from tuning_profiles import DelayModel
            self._model = DelayModel(*self._args)
        ps, why = self._model.net_delay(nid)
        self.used = True
        if ps is None:
            if 'not modelled' in why:
                self._unmodelled.add(nid)
                undecided.setdefault(rule.name, (why, []))[1].append(self._names[nid])
            return None
        if why:
            self._zero.setdefault(why, []).append(self._names[nid])
        return ps

    def unmodelled(self, nid) -> bool:
        return nid in self._unmodelled

    def report(self, kind: str) -> None:
        if not self.used:
            return
        print(f"  ({kind}) time-domain bounds are graded against the project's "
              f"tuning profiles: each layer's delay, the via delay and the "
              f"pad-to-die delays (#1846)")
        for why, nets in sorted(self._zero.items()):
            print(f"  ({kind}) {len(nets)} net(s) get no track or via delay, as in "
                  f"KiCad: {why} "
                  f"({', '.join(sorted(nets)[:6])}{' ...' if len(nets) > 6 else ''})")


def _via_count_rule_pass(pcb_file, pcb_data, matching_net_ids, violations, quiet):
    """Grade every `.kicad_dru` `via_count` rule (#1707) as KiCad's
    too_many_vias does.

    `(constraint via_count (min N) (max M))` bounds the vias of what it
    binds; no routing step counts vias against it, so this is where it is
    graded. KiCad evaluates the rule on every pad, track and via (the last
    matching rule in file order binds each item), groups the items by
    binding rule and then by net, and counts the vias in each group. So,
    measured on kicad-cli 10.0.6: the count is every via of the net, a stray
    one included; a `min` flags a net with no vias at all -- a one-pad net,
    and the no-net pads as one -- and a `max` only a net with more. The
    conditions are read by the resolver (`design_rules`, three-valued): an
    item whose binding rule turns on a term it cannot read leaves the net
    NOT GRADED for that rule, named with its reason, never dropped. A
    `(severity ignore)` rule binds and reports nothing, a `warning` one
    reports a warning and an `exclusion` one an error, as KiCad's do. A
    group outside its bounds is a `via-count-out-of-range` violation.
    Returns the summary, or None when the board has no such rule."""
    path = pcb_file or getattr(pcb_data, 'source_path', '') or ''
    if not path or not os.path.isfile(os.path.splitext(path)[0] + '.kicad_dru'):
        return None
    from design_rules import DesignRules, parse_condition_maybe, rule_may_match
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or ['F.Cu', 'B.Cu'])
    dr = DesignRules.from_project(pcb_data, path, copper_layers=copper)
    rules = []
    for r in dr.rules:
        spec = r.constraints.get('via_count') or {}
        if spec.get('min') is None and spec.get('max') is None:
            continue
        sev = str(r.unsupported or '')
        known = not r.unsupported or sev.startswith(('condition', 'severity'))
        rules.append((r, parse_condition_maybe(r.condition_src) if known else ('unknown',),
                      spec.get('min'), spec.get('max')))
    if not rules:
        return None
    ctx = ('via_count', dr._net_name_set())

    def _binding(item, layer):
        """(rule, None) for the item's binding rule (None: none binds), or
        (None, rule) when an undecidable rule comes first."""
        for r, ast, _lo, _hi in reversed(rules):
            m = rule_may_match(r, ast, item, None, layer, dr.copper_layers, ctx)
            if m is None:
                return None, r
            if m:
                return r, None
        return None, None

    vias: Dict[int, int] = {}
    for v in pcb_data.vias:
        vias[v.net_id or 0] = vias.get(v.net_id or 0, 0) + 1
    tracks: Dict[int, set] = {}
    for s in pcb_data.segments:
        if not getattr(s, 'graphic', False):
            tracks.setdefault(s.net_id or 0, set()).add(s.layer)
    pads: Dict[int, list] = {}
    for fp in pcb_data.footprints.values():
        for p in fp.pads:
            pads.setdefault(p.net_id or 0, []).append(p)
    names = {nid: (n.name or '') for nid, n in pcb_data.nets.items()}
    graded, undecided, bound_rules = 0, {}, set()
    for nid in sorted(set(vias) | set(tracks) | set(pads), key=lambda i: (names.get(i, ''), i)):
        if matching_net_ids is not None and nid not in matching_net_ids:
            continue
        name = names.get(nid, '')
        items = [(dr.item_for_net(nid, 'track', layer), layer)
                 for layer in sorted(tracks.get(nid, ()))]
        items += [(dr.item_for_pad(p), None) for p in pads.get(nid, ())]
        via_rule = None
        groups = set()
        if vias.get(nid):
            via_rule, blocker = _binding(dr.item_for_net(nid, 'via'), None)
            if blocker is not None:
                undecided.setdefault(blocker.name, (blocker.unsupported or 'condition',
                                                    []))[1].append(name or '<no net>')
                continue
            if via_rule is not None:
                groups.add(via_rule.name)
        for item, layer in items:
            r, blocker = _binding(item, layer)
            if blocker is not None:
                # it may bind a group of no vias, which a `min` flags
                if blocker.constraints['via_count'].get('min'):
                    nets = undecided.setdefault(blocker.name,
                                                (blocker.unsupported or 'condition', []))[1]
                    if (name or '<no net>') not in nets:
                        nets.append(name or '<no net>')
            elif r is not None:
                groups.add(r.name)
        for r, _ast, lo, hi in rules:
            if r.name not in groups:
                continue
            bound_rules.add(r.name)
            if r.severity == 'ignore':
                continue
            graded += 1
            n = vias.get(nid, 0) if via_rule is r else 0
            bound = limit = None
            if hi is not None and n > hi + 1e-9:
                bound, limit = 'max', int(round(hi))
            elif lo is not None and n < lo - 1e-9:
                bound, limit = 'min', int(round(lo))
            if bound:
                violations.append({
                    'type': 'via-count-out-of-range',
                    'net1': name or 'net_0',
                    'rule': r.name,
                    'severity': r.severity,
                    'vias': n,
                    'bound': bound,
                    'limit': limit,
                    'min': None if lo is None else int(round(lo)),
                    'max': None if hi is None else int(round(hi)),
                })
    unbound = [r.name for r, _a, _l, _h in rules
               if r.name not in bound_rules and r.name not in undecided]
    out_n = sum(1 for v in violations if v['type'] == 'via-count-out-of-range')
    summary = {'rules': len(rules), 'graded': graded, 'out_of_range': out_n,
               'unbound_rules': unbound,
               'not_graded': {k: {'kind': 'via_count', 'reason': r, 'nets': n}
                              for k, (r, n) in undecided.items()}}
    if not quiet:
        print(f"Via-count rules (.kicad_dru, #1707): {len(rules)} rule(s); "
              f"{graded} net(s) graded, {out_n} out of range (KiCad: too_many_vias)")
        for rname, (why, nets) in undecided.items():
            # board_score lists the rule ungraded (#1490's line form)
            print(f"  NOT GRADED (via_count): rule '{rname}' ({why}) -- {len(nets)} "
                  f"net(s) it may bind are not graded here; KiCad still grades them")
        for rname in unbound:
            print(f"  {_UNBOUND_RULE_NOTE.format(rname=rname)}")
    return summary


#: clearance violation type -> the KiCad item types of its two items
_CLEARANCE_PAIR_TYPES = {'segment-segment': ('track', 'track'),
                         'via-segment': ('via', 'track'),
                         'via-via': ('via', 'via'),
                         'pad-segment': ('pad', 'track'),
                         'pad-via': ('pad', 'via'),
                         'pad-pad': ('pad', 'pad')}


def _unverified_rule_pass(pcb_file, pcb_data, board_copper, unmodelled, violations,
                          clearance, clearance_margin, quiet):
    """#1528: tag the clearance violations an unmodelled `.kicad_dru`
    clearance rule MAY make legal with the rule (`unverified_rule`) and
    whether it certainly binds the pair (`unverified_binds`: 'yes' /
    'maybe'). They stay counted -- a courtyard term this grader cannot read
    makes nearly every pair "maybe", and dropping them would hide the ones
    KiCad does report -- and the console line `UNVERIFIED (clearance): N`
    (JSON `unverified`, board_score `drc.unverified`) counts them apart.

    `unmodelled` is the (name, clearance_mm, condition) list NOT GRADED
    names. An item qualifies when such a rule RELAXES its requirement (rule
    value below the one graded) to a value its actual gap meets, and the rule
    may bind its two items: `design_rules.rule_may_match` over the condition
    read three-valued (`parse_condition_maybe`), so an unmodelled term such
    as insideCourtyard() is "maybe" while the terms around it still decide
    (an HS-only rule never touches two Default nets). Returns {rule: items
    tagged}."""
    if not unmodelled or not violations:
        return {}
    from design_rules import DesignRules, parse_condition_maybe, rule_may_match
    dr = DesignRules.from_project(pcb_data, pcb_file, copper_layers=board_copper)
    by_name = {}
    for r in dr.rules:
        by_name.setdefault(r.name, []).append(r)
    cands = []
    for name, mm, _cond in unmodelled:
        for r in by_name.get(name, ()):
            if 'clearance' in r.constraints:
                cands.append((name, mm, r, parse_condition_maybe(r.condition_src)))
    if not cands:
        return {}
    ids = {}
    for nid, n in pcb_data.nets.items():
        if n.name:
            ids.setdefault(n.name, []).append(nid)
    pads = {}
    for key, fp in pcb_data.footprints.items():
        for p in fp.pads:
            pads.setdefault(f"{p.component_ref}.{p.pad_number}", p)
    net_names = frozenset(ids)
    ctx = ('clearance', net_names)

    def _item(kind, net, pad_ref, layer):
        nid = ids.get(net)
        if not nid or len(nid) != 1:
            return None
        if kind == 'pad':
            p = pads.get(pad_ref)
            return dr.item_for_pad(p, layer) if p is not None else None
        return dr.item_for_net(nid[0], kind, layer)

    moved = {}
    for v in violations:
        kinds = _CLEARANCE_PAIR_TYPES.get(v.get('type'))
        if (kinds is None or v.get('item1') or v.get('item2')
                or not isinstance(v.get('overlap_mm'), (int, float))):
            continue
        req = v.get('required_mm') if isinstance(v.get('required_mm'), (int, float)) \
            else clearance
        gap = req - v['overlap_mm']
        layer = v.get('layer')
        a = _item(kinds[0], v.get('net1'), v.get('pad_ref'), layer)
        b = _item(kinds[1], v.get('net2'), v.get('pad_ref2'), layer)
        hit = None
        if a is not None and b is not None:
            for name, mm, r, ast in cands:
                if mm >= req - 1e-9 or gap < mm - clearance_margin:
                    continue
                m = rule_may_match(r, ast, a, b, layer, board_copper, ctx)
                if m is not False:
                    hit = (name, 'yes' if m else 'maybe')
                    break
        if hit is None:
            continue
        v['unverified_rule'], v['unverified_binds'] = hit
        moved[hit[0]] = moved.get(hit[0], 0) + 1
    if moved and not quiet:
        print(f"  UNVERIFIED (clearance): {sum(moved.values())} violation(s) below are "
              f"graded at the class or layer value where an unmodelled rule may "
              f"allow their gap ("
              + ', '.join(f"'{n}' {c}" for n, c in sorted(moved.items()))
              + ") -- counted, but KiCad may not report them")
    return moved


#: #1706: a pad's courtyard term, read as its footprint (`PadEdgeRules` does too)
_OWN_GAP_COURTYARD = re.compile(r"\b([AB])\s*\.\s*(?:insideCourtyard|intersectsCourtyard)\s*\(",
                                re.IGNORECASE)


def _own_gap_rule_pass(pcb_file, pcb_data, board_copper, unmodelled, census,
                       routing_layers, clearance_margin):
    """#1706: which of one footprint's pad pairs closer than their modelled
    clearance (`footprint_own_pad_census`, not touching) a `.kicad_dru`
    clearance rule the channels do not model decides, so the LIBRARY PAD
    GAPS disclosure says what KiCad reports and not more.

    The modelled channels priced each pair (`required_mm`); a rule they do
    not read was never asked. Here every clearance rule that sets a `min` is
    walked as KiCad's EvalRules walks them, from the last in file order, the
    first that binds the pair winning. A courtyard term,
    `A.insideCourtyard('X')` / `A.intersectsCourtyard('X')`, is read for a
    pad as `A.memberOfFootprint('X')`, as `PadEdgeRules` reads it
    (placement keeps courtyards apart, so the pads in X's courtyard are X's
    own); any other unmodelled term is three-valued (`rule_may_match`).

    Per shared copper layer (KiCad reports a pair once per layer):
    - an unmodelled rule binds and the gap meets it, or the binding rule is
      `(severity ignore)`: KiCad reports nothing;
    - an unmodelled rule binds and the gap falls short: still reported, at
      the rule's value;
    - an undecidable rule comes first and one of the values it may leave
      clears the gap: KiCad MAY not report it.
    A modelled binding rule, or none, leaves the pair as priced. A pad
    clearance override returns before any rule in KiCad, so such a pair is
    left alone too.

    Returns ``{(ref, index_a, index_b): {'state': 'cleared' | 'maybe' |
    'priced', 'rule', 'required_mm', 'severity'}}`` for the pairs it changes;
    {} when the board has no such rule (nothing to ask)."""
    if not census or not pcb_file \
            or not os.path.isfile(os.path.splitext(pcb_file)[0] + '.kicad_dru'):
        return {}
    from design_rules import DesignRules, parse_condition_maybe, rule_may_match
    dr = DesignRules.from_project(pcb_data, pcb_file, copper_layers=board_copper)
    names = {n for n, _mm, _c in unmodelled or ()}
    walk = []
    for r in dr.rules:
        spec = r.constraints.get('clearance') or {}
        if spec.get('min') is None:
            continue
        # measured on kicad-cli 10.0.6: an ignore rule binding the pair hides
        # it; `(severity exclusion)` hides nothing
        quiet = r.severity == 'ignore'
        if (r.unsupported and not quiet
                and not str(r.unsupported).startswith('condition')):
            # a value or a layer clause the resolver does not read: it may
            # bind anything, at a value it states
            walk.append((r, ('unknown',), float(spec['min']), r.name in names, False))
            continue
        src = r.condition_src
        if src is not None:
            src = _OWN_GAP_COURTYARD.sub(r'\1.memberOfFootprint(', src)
        walk.append((r, parse_condition_maybe(src), float(spec['min']),
                     r.name in names or quiet, quiet))
    if not any(dec for _r, _a, _v, dec, _q in walk):
        return {}
    ctx = ('clearance', dr._net_name_set())
    fps = getattr(pcb_data, 'footprints', None) or {}
    out = {}
    for row in census:
        if row.get('contact'):
            continue
        fp = fps.get(row['ref'])
        if fp is None:
            continue
        pa, pb = fp.pads[row['index_a']], fp.pads[row['index_b']]
        if (getattr(pa, 'local_clearance', 0) or 0) > 0 \
                or (getattr(pb, 'local_clearance', 0) or 0) > 0:
            continue
        gap = row['required_mm'] - row['overlap_mm']
        shared = [l for l in _expand_cu(pa.layers, routing_layers)
                  if l.endswith('.Cu') and l in _expand_cu(pb.layers, routing_layers)]
        states = []
        for layer in shared or [row.get('layer') or None]:
            a, b = dr.item_for_pad(pa, layer), dr.item_for_pad(pb, layer)
            outcomes = []          # (reported?, rule, value, severity) KiCad may land on
            decided = None
            for r, ast, value, unmodelled_rule, quiet in reversed(walk):
                m = rule_may_match(r, ast, a, b, layer, dr.copper_layers, ctx)
                if m is False:
                    continue
                # reported as the census grades: past the run's tolerance
                o = (not quiet and value - gap > _grade_tol(value, clearance_margin),
                     r.name, value, r.severity) if unmodelled_rule else None
                if m is None:
                    outcomes.append(o)
                    continue
                decided = o
                break
            # None stands for "as priced": a modelled rule, or no rule
            outcomes.append(decided)
            if all(o is None for o in outcomes):
                states.append(('priced', None))
            elif all(o is not None and not o[0] for o in outcomes):
                states.append(('cleared', next(o for o in outcomes)))
            elif any(o is not None and not o[0] for o in outcomes):
                states.append(('maybe', next(o for o in outcomes
                                             if o is not None and not o[0])))
            elif decided is not None:
                states.append(('priced', decided))
            else:
                states.append(('priced', None))
        kinds = {s for s, _o in states}
        if kinds == {'cleared'}:
            state, o = 'cleared', states[0][1]
        elif 'maybe' in kinds or 'cleared' in kinds:
            state, o = 'maybe', next(o for s, o in states if s in ('maybe', 'cleared'))
        else:
            o = next((o for _s, o in states if o is not None), None)
            if o is None:
                continue
            state = 'priced'
        out[(row['ref'], row['index_a'], row['index_b'])] = {
            'state': state, 'rule': o[1], 'required_mm': o[2], 'severity': o[3]}
    return out


#: a `disallow` via token -> the Via.via_type values it forbids (None = any)


def _disallow_rule_pass(pcb_file, pcb_data, routing_layers, matching_net_ids,
                        violations, quiet):
    """Grade the board's `.kicad_dru` `disallow` rules on tracks and vias as
    KiCad's items_not_allowed (#1527): one `items-not-allowed` violation per
    track or via a rule forbids, naming the LAST matching rule in file order
    (KiCad's EvalRules walks the rules from the end).

    - A rule whose condition the resolver evaluates (no rule area) binds an
      item by `design_rules._rule_matches` on its own layer -- a via on each
      layer it has copper on, its A.Layer undefined as KiCad has it.
    - A rule on a named rule area is graded through the router's own model
      (`net_keepouts.derive_area_keepouts` + `audit_items`), so the grade
      and the routing see one region.
    - What neither reaches -- a token that is not a track or a via (pad,
      zone, hole, ...), or a condition outside both models -- is NAMED
      `NOT GRADED (disallow)`, which board_score lists as ungraded (#1490).
    Returns the summary, or None when the board has no `disallow` rule."""
    path = pcb_file or getattr(pcb_data, 'source_path', '') or ''
    if not path or not os.path.isfile(os.path.splitext(path)[0] + '.kicad_dru'):
        return None
    from design_rules import (DesignRules, DISALLOW_GRADED, DISALLOW_VIA_TYPES,
                              _rule_matches)
    dr = DesignRules.from_project(pcb_data, path, copper_layers=list(routing_layers))
    rules = [r for r in dr.rules if 'disallow' in r.constraints
             and not str(r.unsupported or '').startswith('severity')]
    if not rules:
        return None
    copper = list(routing_layers)
    names = frozenset(n.name for n in pcb_data.nets.values() if n.name)
    ctx = ('disallow', names)

    def _tokens(r):
        return set(r.constraints['disallow'].get('disallow', ()))

    evaluable = [r for r in rules if not r.unsupported and r.area_condition is None]
    area = [r for r in rules if r.area_condition is not None]
    not_graded: Dict[str, str] = {}
    for r in rules:
        if r.unsupported and r.area_condition is None:
            not_graded[r.name] = r.unsupported
        else:
            # a rule area's keep-out models tracks and through vias only
            rest = sorted(_tokens(r) - (DISALLOW_GRADED if r.area_condition is None
                                        else {'track', 'via', 'through_via'}))
            if rest:
                not_graded[r.name] = f"disallow {', '.join(rest)}: not graded here"

    def _net(nid):
        n = pcb_data.nets.get(nid)
        return n.name if n is not None else f"net_{nid}"

    found: Dict[int, Tuple[str, dict]] = {}       # id(item) -> (rule, row)
    order = {r.name: r.order for r in rules}

    def _flag(item, rule, row):
        prev = found.get(id(item))
        if prev is None or order.get(rule.name, -1) >= order.get(prev[0], -1):
            found[id(item)] = (rule.name, dict(row, rule=rule.name,
                                               severity=rule.severity))

    track_rules = [r for r in evaluable if 'track' in _tokens(r)]
    via_rules = [r for r in evaluable if _tokens(r) & set(DISALLOW_VIA_TYPES)]
    memo: Dict[tuple, Optional[object]] = {}
    if track_rules:
        for s in pcb_data.segments:
            if getattr(s, 'graphic', False) or s.layer not in copper:
                continue
            if matching_net_ids is not None and s.net_id not in matching_net_ids:
                continue
            key = ('t', s.net_id, s.layer)
            if key not in memo:
                it = dr.item_for_net(s.net_id, 'track', s.layer)
                memo[key] = next((r for r in reversed(track_rules)
                                  if _rule_matches(r, it, None, s.layer, copper, ctx)),
                                 None)
            if memo[key] is not None:
                _flag(s, memo[key], {
                    'type': 'items-not-allowed', 'item': 'track',
                    'net1': _net(s.net_id), 'layer': s.layer,
                    'seg_loc': (s.start_x, s.start_y, s.end_x, s.end_y)})
    if via_rules:
        from geometry_utils import via_copper_layers
        for v in pcb_data.vias:
            if matching_net_ids is not None and v.net_id not in matching_net_ids:
                continue
            vt = getattr(v, 'via_type', 'through') or 'through'
            on = tuple(via_copper_layers(v, copper))
            key = ('v', v.net_id, vt, on)
            if key not in memo:
                memo[key] = dr.via_disallow_rule(v.net_id, vt, on)
            if memo[key] is not None:
                _flag(v, memo[key], {
                    'type': 'items-not-allowed', 'item': 'via',
                    'net1': _net(v.net_id), 'layer': ','.join(on),
                    'via_loc': (v.x, v.y)})
    if area:
        from net_keepouts import derive_area_keepouts, audit_items
        regions = derive_area_keepouts(dr, pcb_data)
        for r in area:
            if r.unsupported and not r.honoured:
                not_graded[r.name] = r.unsupported
        by_name = {r.name: r for r in area}
        segs = [s for s in pcb_data.segments if matching_net_ids is None
                or s.net_id in matching_net_ids]
        vias = [v for v in pcb_data.vias if matching_net_ids is None
                or v.net_id in matching_net_ids]
        for ko, kind, it in audit_items(pcb_data, segs, vias, regions):
            row = ({'type': 'items-not-allowed', 'item': 'track', 'layer': it.layer,
                    'seg_loc': (it.start_x, it.start_y, it.end_x, it.end_y)}
                   if kind == 'track' else
                   {'type': 'items-not-allowed', 'item': 'via',
                    'via_loc': (it.x, it.y)})
            row.update(net1=_net(it.net_id), area=ko['name'])
            _flag(it, by_name[ko['rule']], row)
    rows = [row for _r, row in found.values()]
    violations.extend(rows)
    summary = {'rules': len(rules), 'not_allowed': len(rows),
               'not_graded': {k: {'kind': 'disallow', 'reason': why}
                              for k, why in sorted(not_graded.items())}}
    if not quiet:
        print(f"Disallow rules (.kicad_dru, #1527): {len(rules)} rule(s); "
              f"{len(rows)} track/via item(s) not allowed")
        for name, why in sorted(not_graded.items()):
            print(f"  NOT GRADED (disallow): rule '{name}' ({why}) -- the items "
                  f"it forbids are not graded here; KiCad still grades them")
    return summary


def skew_rule_groups(path, pcb_data, skew_rules=None, *, names=None,
                     member=None):
    """The groups the board's skew rules grade, as KiCad forms them (#1303):
    `([(rule, members)], undecided)`. The nets a rule binds form one group;
    with `(within_diff_pairs)` every P/N pair is its own. `members` is a tuple
    of net ids; `undecided` is {rule name: (why, [net names])} for nets whose
    binding rule is not modelled. `skew_rules` defaults to the board's own
    (kicad_dru.board_skew_rules: the recorded intra-pair tolerances, then the
    .kicad_dru). One definition for check_drc's grade and route.py's
    before/after-cleanup disclosure (#1759)."""
    from kicad_dru import (board_skew_rules, binding_length_rule,
                           coupled_net_pairs)
    if skew_rules is None:
        _rules, _notes = board_skew_rules(path, kinds=('skew',))
        skew_rules = [r for r in _rules if r.kind == 'skew']
    undecided: Dict[str, tuple] = {}
    if not skew_rules:
        return [], undecided
    if names is None:
        names = {nid: n.name for nid, n in pcb_data.nets.items()
                 if nid and n.name}
    if member is None:
        from list_nets import net_class_memberships
        member = net_class_memberships(path, names)
    board_names = set(names.values())
    pads_by = getattr(pcb_data, 'pads_by_net', None) or {}
    groups: Dict[int, tuple] = {}
    for nid, name in sorted(names.items(), key=lambda kv: kv[1]):
        if len(pads_by.get(nid) or ()) < 2:
            continue
        rule, blocker = binding_length_rule(skew_rules, name, member.get(nid), board_names)
        if blocker is not None:
            undecided.setdefault(blocker.name, (blocker.unsupported, []))[1].append(name)
            continue
        if rule is None or (rule.min_mm is None and rule.max_mm is None):
            continue
        groups.setdefault(id(rule), (rule, []))[1].append(nid)
    out = []
    for rule, nids in groups.values():
        if rule.within_diff_pairs:
            sets = coupled_net_pairs({i: names[i] for i in nids})
        else:
            sets = [tuple(nids)] if len(nids) >= 2 else []
        out.extend((rule, tuple(m)) for m in sets)
    return out, undecided


def recorded_chain_groups(path, pcb_data):
    """[(chain record, P net ids, N net ids)] for every AC-coupled chain the
    board's records hold (#1799, `kicad_dru.recorded_ac_chains`) whose nets
    are all on the board. One definition for check_drc's grade, the #1759
    snapshot and the graze passes' read-only set."""
    from kicad_dru import recorded_ac_chains
    ids = {n.name: nid for nid, n in pcb_data.nets.items() if nid and n.name}
    out = []
    for ch in recorded_ac_chains(path):
        p = [ids.get(n) for n in ch['p_nets']]
        n = [ids.get(x) for x in ch['n_nets']]
        if None in p or None in n:
            continue
        out.append((ch, tuple(p), tuple(n)))
    return out


def chain_skew_row(pcb_data, ch, reasons=None):
    """One recorded chain's end-to-end grade (#1799): {'skew_mm', 'p_mm',
    'n_mm', 'excess_mm', 'spans_differ', 'measure'} on
    `chain_length.pair_chain_skew`, or None when a side is unmeasured."""
    from chain_length import pair_chain_skew
    try:
        m = pair_chain_skew(pcb_data, ch['p_nets'], ch['n_nets'], pads=ch.get('pads'))
    except ValueError as ex:
        if reasons is not None:
            reasons.append(str(ex))
        return None
    if m['skew_mm'] is None:
        if reasons is not None:
            reasons.extend(m['p']['unjoined_nets'] + m['n']['unjoined_nets'])
        return None
    return {'skew_mm': m['skew_mm'], 'p_mm': m['p']['track_mm'],
            'n_mm': m['n']['track_mm'],
            'excess_mm': round(max(m['skew_mm'] - ch['tolerance_mm'], 0.0), 4),
            'spans_differ': m['spans_differ'], 'measure': m}


_LANES_MEMO: Dict[str, tuple] = {}
#: #1869: the pairs the last pair-rule pass graded on a recorded lane, for
#: the --json document (`recorded_lanes`): nets, lane pads, lane and stub mm
RECORDED_LANES: List[dict] = []


def _recorded_lanes(path, rule) -> Dict[str, list]:
    """The recorded lanes (#1869, `kicad_dru.recorded_intra_pair_lanes`) when
    `rule` is the board's recorded intra-pair tolerance, else {}: a rule from
    a `.kicad_dru` file is graded on total copper, KiCad's measure."""
    from kicad_dru import RECORDED_INTRA_RULE, recorded_intra_pair_lanes
    if not path or getattr(rule, 'name', None) != RECORDED_INTRA_RULE:
        return {}
    pro = os.path.splitext(path)[0] + '.kicad_pro'
    try:
        stamp = (os.path.getmtime(pro), os.path.getmtime(path))
    except OSError:
        stamp = None
    hit = _LANES_MEMO.get(path)
    if hit is None or hit[0] != stamp:
        hit = _LANES_MEMO[path] = (stamp, recorded_intra_pair_lanes(path))
    return hit[1]


def _skew_member_length(pcb_data, path, rule, net_id):
    """The length a skew rule grades one member at: all its copper
    (`net_match_length`, mode 'total'), or -- for a recorded intra-pair
    tolerance that carries a lane (#1869) -- the path between the lane's
    pads. None when it cannot be measured."""
    from net_queries import net_match_length
    lanes = _recorded_lanes(path, rule)
    net = pcb_data.nets.get(net_id)
    pins = lanes.get(getattr(net, 'name', None)) if lanes else None
    if pins:
        try:
            return net_match_length(pcb_data, net_id, 'pin_pair', pads=pins)
        except ValueError:
            return None             # the recorded pads are no longer the net's
    return net_match_length(pcb_data, net_id, 'total')


def skew_group_snapshot(pcb_data, path, scope_ids=None):
    """{(rule name, members): row} for every group a skew rule grades
    (skew_rule_groups) with a member in `scope_ids` (all when None), measured
    as check_drc grades it (`net_match_length(mode 'total')`). A row carries
    the group's spread (`skew_mm`, longest minus shortest), its bounds and
    `excess_mm`, how far the worst member is out of them (0 within); None for
    a group a member of which cannot be measured. {} when no rule binds.
    A recorded AC-coupled chain (#1799) is one group, keyed by its rule name
    and every net of both sides, graded end to end (`chain_skew_row`)."""
    groups, _undecided = skew_rule_groups(path, pcb_data)
    out = {}
    for ch, p_ids, n_ids in recorded_chain_groups(path, pcb_data):
        members = p_ids + n_ids
        if scope_ids is not None and not any(m in scope_ids for m in members):
            continue
        row = chain_skew_row(pcb_data, ch)
        key = (f"chain {ch['name']}", members)
        out[key] = None if row is None else {
            'nets': list(ch['p_nets']) + list(ch['n_nets']),
            'rule': f"AC-coupled chain {ch['name']}",
            'skew_mm': row['skew_mm'], 'min_mm': None,
            'max_mm': ch['tolerance_mm'], 'excess_mm': row['excess_mm']}
    if not groups:
        return out
    from net_queries import net_match_length
    for rule, members in groups:
        if scope_ids is not None and not any(m in scope_ids for m in members):
            continue
        key = (rule.name, members)
        lens = {m: _skew_member_length(pcb_data, path, rule, m) for m in members}
        if any(v is None for v in lens.values()):
            out[key] = None
            continue
        top = max(lens.values())
        excess = 0.0
        for m in members:
            sk = top - lens[m]
            if rule.max_mm is not None:
                excess = max(excess, sk - rule.max_mm)
            if rule.min_mm is not None:
                excess = max(excess, rule.min_mm - sk)
        names = [pcb_data.nets[m].name for m in members if m in pcb_data.nets]
        out[key] = {'nets': names, 'rule': rule.name,
                    'skew_mm': round(top - min(lens.values()), 4),
                    'min_mm': rule.min_mm, 'max_mm': rule.max_mm,
                    'excess_mm': round(max(excess, 0.0), 4)}
    return out


def skew_moved_out_of_range(before, after, tol=1e-4):
    """The groups `after` grades out of range that `before` graded within,
    or graded out by less: [{nets, rule, skew_before_mm, skew_after_mm,
    min_mm, max_mm, was_within}]. Both are skew_group_snapshot results; a
    group either side could not measure is not compared."""
    rows = []
    for key, a in sorted(after.items(), key=lambda kv: (kv[0][0], kv[0][1])):
        b = before.get(key)
        if not a or not b or a['excess_mm'] <= b['excess_mm'] + tol:
            continue
        if a['excess_mm'] <= tol:
            continue
        rows.append({'nets': a['nets'], 'rule': a['rule'],
                     'skew_before_mm': b['skew_mm'],
                     'skew_after_mm': a['skew_mm'],
                     'min_mm': a['min_mm'], 'max_mm': a['max_mm'],
                     'was_within': b['excess_mm'] <= tol})
    return rows


def length_window_snapshot(pcb_data, path, scope_ids=None):
    """{net name: row} for every net a `.kicad_dru` length window grades
    (`length_rule_nets`, in `scope_ids` when given), measured as the length
    pass grades it: mm by `net_match_length(mode 'total')`, ps by the tuning
    profile's delay (#1846). A row carries `length`, the window (`min`,
    `max`), its `unit` and `excess`, how far the net is outside the window (0
    within); None for a net that cannot be measured. {} when no rule binds
    (#1851). Keyed by name: the shipped board may be a re-parse."""
    lr = length_rule_nets(path, pcb_data, scope_ids, time_domain=True)
    if not lr.bound:
        return {}
    from net_queries import net_match_length
    timing = None
    out = {}
    for nid, rule in lr.bound.items():
        name = lr.names[nid]
        if rule.unit == 'ps':
            if timing is None:
                timing = _TimeDomain(path, pcb_data, lr.member, lr.names)
            value = timing.delay(nid, rule, {})
        else:
            value = net_match_length(pcb_data, nid, 'total')
        if value is None:
            out[name] = None
            continue
        excess = 0.0
        if rule.min_mm is not None:
            excess = max(excess, rule.min_mm - value)
        if rule.max_mm is not None:
            excess = max(excess, value - rule.max_mm)
        out[name] = {'net': name, 'rule': rule.name,
                     'unit': 'ps' if rule.unit == 'ps' else 'mm',
                     'length': round(value, 4), 'min': rule.min_mm,
                     'max': rule.max_mm, 'excess': round(excess, 4)}
    return out


def length_moved_out_of_window(before, after, tol=1e-4):
    """The nets `after` grades outside their length window that `before`
    graded inside it, or outside by less: [{net, rule, unit, length_before,
    length_after, min, max, was_within}]. Both are length_window_snapshot
    results; a net either side could not measure is not compared (#1851)."""
    rows = []
    for name, a in sorted((after or {}).items()):
        b = (before or {}).get(name)
        if not a or not b or a['excess'] <= b['excess'] + tol or a['excess'] <= tol:
            continue
        rows.append({'net': name, 'rule': a['rule'], 'unit': a['unit'],
                     'length_before': b['length'], 'length_after': a['length'],
                     'min': a['min'], 'max': a['max'],
                     'was_within': b['excess'] <= tol})
    return rows


def length_groups(pcb_data, path, scope_ids=None):
    """The groups the board's length and skew rules hold together, NET BY NET:
    how long each net is, where its rule lets it be, and how much it lacks or
    has too much. The two passes give a row a net that breaks a rule; this is
    the whole group round it, for whoever lays or tunes its nets.

    [{'rule', 'kind': 'length' | 'skew', 'unit': 'mm' | 'ps', 'min', 'max',
      'lengths': {net: value}, 'unmeasured': [net], 'window': (lo, hi),
      'lacks': {net: by how much below the window},
      'over': {net: by how much above it}}]

    Read as the passes read them (length_rule_nets, skew_rule_groups, the
    tuning profiles' delays for a rule in ps), so `lacks` and `over` together
    hold exactly the nets of the length-out-of-range and skew-out-of-range
    rows. A length rule's window is its own bounds. A skew rule bounds how
    much shorter than its group's LONGEST net a net may be: its window goes
    from the longest less the rule's max to the longest less its min. A group
    with a net that no track joins yet (`unmeasured`) has no longest net, and
    KiCad grades none of it: its window is None and nobody lacks anything.
    A pair rule (`within_diff_pairs`) is a pair's own and no group here.
    `scope_ids`: only the groups with one of these nets among theirs."""
    from kicad_dru import board_skew_rules
    from list_nets import net_class_memberships
    names = {i: n.name for i, n in pcb_data.nets.items() if i and n.name}
    member = net_class_memberships(path, names)
    timing = _TimeDomain(path, pcb_data, member, names)
    found = []
    lr = length_rule_nets(path, pcb_data, time_domain=True)
    by_rule: Dict[int, tuple] = {}
    for nid, rule in lr.bound.items():
        by_rule.setdefault(id(rule), (rule, []))[1].append(nid)
    found.extend(by_rule.values())
    # (every skew rule asked, the last that matches a net its own, and the pair
    # rules' groups dropped after: a pair a later pair rule binds is in no group)
    skew = board_skew_rules(path, kinds=('skew',), time_domain=True)[0]
    found.extend((r, ids) for r, ids in skew_rule_groups(
        path, pcb_data, skew, names=names, member=member)[0]
        if not r.within_diff_pairs)
    out = []
    for rule, ids in found:
        if scope_ids is not None and not any(i in scope_ids for i in ids):
            continue
        value = {i: timing.delay(i, rule, {}) if rule.unit == 'ps'
                 else _skew_member_length(pcb_data, path, rule, i) for i in ids}
        lengths = {names[i]: round(v, 4) for i, v in value.items() if v is not None}
        unmeasured = sorted(names[i] for i, v in value.items() if v is None)
        lo, hi = rule.min_mm, rule.max_mm
        if rule.kind == 'skew':
            top = max(lengths.values(), default=None)
            lo, hi = ((None, None) if unmeasured or top is None else
                      (None if rule.max_mm is None else top - rule.max_mm,
                       top - (rule.min_mm or 0.0)))
        out.append({
            'rule': rule.name, 'kind': rule.kind,
            'unit': 'ps' if rule.unit == 'ps' else 'mm',
            'min': rule.min_mm, 'max': rule.max_mm, 'lengths': lengths,
            'unmeasured': unmeasured,
            'window': None if lo is None and hi is None else (lo, hi),
            'lacks': {n: round(lo - v, 4) for n, v in lengths.items()
                      if lo is not None and v < lo - 1e-6},
            'over': {n: round(v - hi, 4) for n, v in lengths.items()
                     if hi is not None and v > hi + 1e-6}})
    return out


#: Under a diff-pair-uncoupled row (#2214) at most this many of the stretches
#: that KiCad's test drops are listed, the longest first, and on the line of one
#: at most this many of the things it is dropped for; the row's
#: obstruction_detail has every one. And the least (mm) that is worth a word.
COUPLING_DETAIL_MAX_STRETCHES = 5
COUPLING_DETAIL_MAX_OBSTACLES = 4
COUPLING_DETAIL_LEAST_MM = 0.05


def _obstruction_detail(pcb_data, p, n, gap_min, gap_max, index, names):
    """Why KiCad calls a pair uncoupled that runs side by side, for its
    diff-pair-uncoupled row (#2214): the `obstruction_detail` of
    `net_queries.diff_pair_coupling(..., diagnostics=True)`, under the window
    the row was graded at, each obstacle given its net as the rows name one
    (`net`: the name, `net_<id>` without one). None where KiCad's test drops
    nothing of it: the pair is uncoupled because its lines run apart."""
    from net_queries import diff_pair_coupling
    detail = diff_pair_coupling(pcb_data, p, n, gap_min, gap_max, index=index,
                                diagnostics=True)['obstruction_detail']
    if detail['uncounted_p_mm'] < COUPLING_DETAIL_LEAST_MM:
        return None
    for span in detail['spans']:
        for item in span['kicad_hits'] + span['blocked_intervals']:
            item['net'] = names.get(item['net_id']) or f"net_{item['net_id']}"
    return detail


def coupling_detail_lines(row):
    """The lines under a diff-pair-uncoupled row that carries
    `obstruction_detail` (#2214); none for a row without.

    Every length is P copper, each piece once, so the figures add up: what
    runs beside N is what KiCad counts and what it drops. Then the stretches
    it drops, the longest first (equal ones as they come): the layer, the
    copper's two ends on P, the gap, and what touches the one line KiCad
    looks along there, a repeat counted. A stretch whose copper is counted
    through another N track costs nothing and is not listed."""
    detail = row.get('obstruction_detail')
    if detail is None:
        return []
    from collections import Counter

    def at(pt):
        return f"({pt[0]:.2f},{pt[1]:.2f})"

    def length(piece):
        return piece['from_p_start_mm'][1] - piece['from_p_start_mm'][0]
    twice = detail['counted_kicad_mm'] - detail['counted_p_mm']
    lines = [f"    {row['net1']} runs {detail['projected_p_mm']:.2f}mm beside {row['net2']}; KiCad counts "
             f"{detail['counted_p_mm']:.2f}mm of it" + (f" ({twice:.2f}mm twice)" if twice >= 0.005 else '')
             + f". It looks along one line across each straight stretch and drops the stretch if other "
             f"copper touches that line: {detail['uncounted_p_mm']:.2f}mm, "
             f"{detail['uncounted_clear_p_mm']:.2f}mm of them with nothing in the gap"]
    lost = sorted(((piece, span) for span in detail['spans']
                   for piece in span['uncounted_intervals']),
                  key=lambda ps: -round(length(ps[0]), 4))
    for piece, span in lost[:COUPLING_DETAIL_MAX_STRETCHES]:
        seen = Counter(f"{h['kind'].capitalize()}:{h['net']}"
                       + (f" ({h['ref']})" if h['ref'] else '')
                       for h in span['kicad_hits'])
        named = [f"{k} x{c}" if c > 1 else k for k, c in seen.items()]
        unnamed = sum(list(seen.values())[COUPLING_DETAIL_MAX_OBSTACLES:])
        lines.append(
            f"      {span['layer']} {at(piece['at'][0])}-{at(piece['at'][1])}, {length(piece):.2f}mm at a "
            f"gap of {span['gap_mm']:.3f}mm: " + ', '.join(named[:COUPLING_DETAIL_MAX_OBSTACLES])
            + (f" and {unnamed} more" if unnamed else '')
            + f" on the line {at(span['cross_section'][0])}-{at(span['cross_section'][1])}")
    more = lost[COUPLING_DETAIL_MAX_STRETCHES:]
    if more:
        lines.append(f"      ... and {len(more)} more, {sum(length(piece) for piece, _ in more):.2f}mm")
    return lines


def _pair_rule_pass(pcb_file, pcb_data, matching_net_ids, violations, quiet,
                    coupling_detail=False):
    """Grade every `.kicad_dru` skew and diff_pair_uncoupled rule (#1303).

    The diff-pair half of #1313's length channel
    (`kicad_dru.read_board_length_rules(kinds=...)`), measured as KiCad's DRC
    measures it:

      skew                  KiCad's skew_out_of_range. The nets a rule binds
                            form one group (KiCad groups by rule); each net is
                            graded by how much shorter it is than the
                            group's longest, both measured as
                            `net_match_length(mode 'total')`. With
                            `(within_diff_pairs)` every pair (KiCad's
                            MatchDpSuffix complement) is its own group.
      diff_pair_uncoupled   KiCad's diff_pair_uncoupled_length_too_long. For
                            every pair KiCad recognises, max(P, N track
                            length) - coupled length
                            (`net_queries.diff_pair_coupling`), with the gap
                            window KiCad applies to the pair (its binding
                            diff_pair_gap, `design_rules.DesignRules`).

    As in the length pass, a member whose pads are not joined by track copper
    is reported "not measured" (its group or pair is not graded). Copper joins
    where it touches, as connectivity has it (#1629), so such a member is one
    check_connected reports open -- or one whose pads meet only through a
    pour, which board_score lists in `ungraded` (`diff_pairs.unjoined_pairs`)
    because nothing else counts it. A rule whose scope is not modelled is listed NOT
    GRADED with its reason. Returns the summary, or None when the board
    declares neither kind.

    `coupling_detail` (#2214) adds `obstruction_detail` to each
    diff-pair-uncoupled row whose pair runs beside each other for longer than
    KiCad counts (`_obstruction_detail`): what its test drops, and for which
    copper. It is worked out for those rows only and grades nothing.
    """
    path = pcb_file or getattr(pcb_data, 'source_path', '') or ''
    from kicad_dru import (board_skew_rules, binding_length_rule,
                           coupled_net_pairs)
    # #1503: with the pairs a route_diff step matched, at the tolerance it
    # matched them to, wherever the .kicad_dru's own rule does not bind them
    rules, notes = board_skew_rules(path, kinds=('skew', 'diff_pair_uncoupled'),
                                    time_domain=True)
    # #1799: and the AC-coupled chains a route_diff step matched end to end
    chains = recorded_chain_groups(path, pcb_data)
    if not rules and not chains:
        if notes and not quiet:
            for n in notes:
                print(f"  .kicad_dru: {n}")
        return None
    from list_nets import net_class_memberships
    from net_queries import (net_match_length, net_pads_joined,
                             diff_pair_coupling, CopperIndex)
    names = {nid: n.name for nid, n in pcb_data.nets.items() if nid and n.name}
    board_names = set(names.values())
    member = net_class_memberships(path, names)
    pads_by = getattr(pcb_data, 'pads_by_net', None) or {}

    def in_scope(nid):
        return matching_net_ids is None or nid in matching_net_ids

    unmeasured: List[str] = []
    n_skew = n_unc = 0
    lane_graded: List[dict] = []        # #1869: pairs graded on a recorded lane
    del RECORDED_LANES[:]

    # ---- skew ----------------------------------------------------------
    skew_rules = [r for r in rules if r.kind == 'skew']
    _sets, undecided = skew_rule_groups(path, pcb_data, skew_rules,
                                        names=names, member=member)
    # #1813: which constraint each NOT GRADED rule is, for its console line
    undecided_kind = {k: 'skew' for k in undecided}
    timing = _TimeDomain(path, pcb_data, member, names)
    for rule, members in _sets:
        if not any(in_scope(m) for m in members):
            continue
        timed = rule.unit == 'ps'
        if timed:
            # #1846: a skew bound in time units, on the profiles' delays
            lens = {m: timing.delay(m, rule, undecided) for m in members}
            if any(timing.unmodelled(m) for m in members):
                undecided_kind.setdefault(rule.name, 'skew')
                continue
        else:
            lens = {m: _skew_member_length(pcb_data, path, rule, m) for m in members}
        if any(v is None for v in lens.values()):
            unmeasured.append(' / '.join(names[m] for m in members))
            continue
        # #1869: a recorded pair with a lane is graded on it; what each member
        # carries off the lane is its stub, said and not added to the skew
        _lanes = _recorded_lanes(path, rule)
        _stubs = {}
        if _lanes and not timed:
            from intra_pair_lane import stub_lengths
            for m in members:
                if names[m] in _lanes:
                    _st = stub_lengths(pcb_data, m, _lanes[names[m]])
                    _stubs[m] = None if _st is None else round(_st, 4)
            if _stubs:
                lane_graded.append({
                    'nets': [names[m] for m in members],
                    'lane': {names[m]: _lanes[names[m]] for m in members
                             if names[m] in _lanes},
                    'lane_mm': {names[m]: round(lens[m], 4) for m in members},
                    'stub_mm': {names[m]: _stubs.get(m) for m in members},
                    'skew_mm': round(max(lens.values()) - min(lens.values()), 4)})
        n_skew += 1
        top = max(members, key=lambda m: (lens[m], names[m]))
        for m in members:
            if not in_scope(m):
                continue
            skew = lens[top] - lens[m]
            bound = limit = None
            if rule.max_mm is not None and skew > rule.max_mm + 1e-6:
                bound, limit = 'max', rule.max_mm
            elif rule.min_mm is not None and skew < rule.min_mm - 1e-6:
                bound, limit = 'min', rule.min_mm
            if bound and timed:
                violations.append({
                    'type': 'skew-out-of-range', 'net1': names[m],
                    'net2': names[top], 'rule': rule.name,
                    'severity': rule.severity, 'unit': 'ps',
                    'within_diff_pairs': rule.within_diff_pairs,
                    'skew_ps': round(skew, 4), 'delay_ps': round(lens[m], 4),
                    'target_ps': round(lens[top], 4), 'bound': bound,
                    'limit_ps': limit, 'min_ps': rule.min_mm,
                    'max_ps': rule.max_mm})
            elif bound:
                violations.append({
                    'type': 'skew-out-of-range', 'net1': names[m],
                    'net2': names[top], 'rule': rule.name,
                    'severity': rule.severity,
                    'within_diff_pairs': rule.within_diff_pairs,
                    'skew_mm': round(skew, 4), 'length_mm': round(lens[m], 4),
                    'target_mm': round(lens[top], 4), 'bound': bound,
                    'limit_mm': limit, 'min_mm': rule.min_mm,
                    'max_mm': rule.max_mm,
                    **({'lane': {names[x]: _lanes[names[x]] for x in (m, top)
                                 if names[x] in _lanes},
                        'stub_mm': {names[x]: _stubs.get(x) for x in (m, top)}}
                       if _stubs else {})})

    # ---- diff_pair_uncoupled ------------------------------------------
    unc_rules = [r for r in rules if r.kind == 'diff_pair_uncoupled']
    index = dr = None
    for p, n in (coupled_net_pairs(names) if unc_rules else ()):
        if not (in_scope(p) or in_scope(n)):
            continue
        rp, bp = binding_length_rule(unc_rules, names[p], member.get(p), board_names)
        rn, bn = binding_length_rule(unc_rules, names[n], member.get(n), board_names)
        blocker = bp or bn
        if blocker is not None:
            undecided.setdefault(blocker.name, (blocker.unsupported, []))[1].append(
                f"{names[p]} / {names[n]}")
            undecided_kind.setdefault(blocker.name, 'diff_pair_uncoupled')
            continue
        if rp is None and rn is None:
            continue
        if rp is not rn:
            undecided.setdefault(f"{(rp or rn).name}", (
                "binds only one member of the pair (KiCad then grades that "
                "member's copper alone)", []))[1].append(f"{names[p]} / {names[n]}")
            undecided_kind.setdefault((rp or rn).name, 'diff_pair_uncoupled')
            continue
        if rp.max_mm is None or rp.max_mm < 0:
            continue
        if len(pads_by.get(p) or ()) < 2 or len(pads_by.get(n) or ()) < 2:
            continue
        if not (net_pads_joined(pcb_data, p) and net_pads_joined(pcb_data, n)):
            unmeasured.append(f"{names[p]} / {names[n]}")
            continue
        if dr is None:
            from design_rules import DesignRules
            dr = DesignRules.from_project(pcb_data, path)
            index = CopperIndex(pcb_data)
        gap = dr.resolve('diff_pair_gap', dr.item_for_net(p, 'track'))
        gmin = gap.kicad_min if gap.kicad_min is not None else gap.min
        meas = diff_pair_coupling(pcb_data, p, n, gmin, gap.max, index=index)
        n_unc += 1
        if meas['uncoupled_mm'] > rp.max_mm + 1e-6:
            detail = _obstruction_detail(pcb_data, p, n, gmin, gap.max, index, names) if coupling_detail else None
            violations.append({
                'type': 'diff-pair-uncoupled', 'net1': names[p], 'net2': names[n],
                'rule': rp.name, 'severity': rp.severity,
                'uncoupled_mm': round(meas['uncoupled_mm'], 4),
                'coupled_mm': round(meas['coupled_mm'], 4),
                'length_p_mm': round(meas['length_p_mm'], 4),
                'length_n_mm': round(meas['length_n_mm'], 4),
                'limit_mm': rp.max_mm,
                'gap_window': [gmin, gap.max], **({'obstruction_detail': detail} if detail else {})})

    # ---- recorded AC-coupled chains (#1799) ---------------------------
    # Each side's nets summed (chain_length), |P - N| against the tolerance
    # the chain was matched to. KiCad has no rule that sums a polarity across
    # nets, so this row has no KiCad counterpart.
    from chain_length import chain_label
    from kicad_dru import RECORDED_AC_CHAIN_RULE
    n_chain = 0
    for ch, p_ids, n_ids in chains:
        if not any(in_scope(m) for m in p_ids + n_ids):
            continue
        reasons = []
        row = chain_skew_row(pcb_data, ch, reasons)
        if row is None:
            unmeasured.append(f"chain {ch['name']}: {', '.join(reasons)}")
            continue
        n_chain += 1
        if row['skew_mm'] <= ch['tolerance_mm'] + 1e-6:
            continue
        p_lab, n_lab = chain_label(ch['p_nets']), chain_label(ch['n_nets'])
        short, long_ = ((p_lab, n_lab) if row['p_mm'] < row['n_mm']
                        else (n_lab, p_lab))
        violations.append({
            'type': 'chain-skew-out-of-range', 'net1': short, 'net2': long_,
            'chain': ch['name'], 'rule': RECORDED_AC_CHAIN_RULE,
            'severity': 'error', 'skew_mm': row['skew_mm'],
            'length_mm': min(row['p_mm'], row['n_mm']),
            'target_mm': max(row['p_mm'], row['n_mm']), 'bound': 'max',
            'limit_mm': ch['tolerance_mm'], 'min_mm': None,
            'max_mm': ch['tolerance_mm'], 'bridges': ch['bridges'],
            'spans_differ': row['spans_differ']})

    from kicad_dru import unbound_length_rules
    unbound = [r.name for kind_rules in (skew_rules, unc_rules)
               for r in unbound_length_rules(kind_rules, names, member)]
    summary = {'rules': len(rules),
               'unbound_rules': unbound,
               'skew_graded': n_skew,
               'skew_out_of_range': sum(1 for v in violations
                                        if v['type'] == 'skew-out-of-range'),
               'uncoupled_graded': n_unc,
               'uncoupled_over': sum(1 for v in violations
                                     if v['type'] == 'diff-pair-uncoupled'),
               'chains_graded': n_chain,
               'chains_out_of_range': sum(
                   1 for v in violations
                   if v['type'] == 'chain-skew-out-of-range'),
               'unmeasured': unmeasured,
               'not_graded': {k: {'kind': undecided_kind.get(k, 'skew'),
                                  'reason': r, 'nets': nn}
                              for k, (r, nn) in undecided.items()}}
    if lane_graded:
        # #1869: the pairs graded on a recorded lane, with what each member
        # carries off it
        summary['lane_graded'] = lane_graded
        RECORDED_LANES.extend(lane_graded)
    if not quiet:
        for _lg in lane_graded:
            print("  Recorded lane (route_diff, #1869): "
                  + ' / '.join(
                      f"{_n} {' -> '.join(_lg['lane'].get(_n, ['?', '?']))} "
                      f"{_lg['lane_mm'][_n]:.4f} mm"
                      + (f" (+{_lg['stub_mm'][_n]:.4f} mm of stub)"
                         if _lg['stub_mm'].get(_n) else '')
                      for _n in _lg['nets'])
                  + f": skew {_lg['skew_mm']:.4f} mm on the lane")
    if not quiet:
        print(f"Diff-pair rules (.kicad_dru, #1303): {len(rules)} rule(s); skew: "
              f"{n_skew} group(s)/pair(s) graded, {summary['skew_out_of_range']} "
              f"net(s) out of range; uncoupled: {n_unc} pair(s) graded, "
              f"{summary['uncoupled_over']} over"
              + (f"; {len(unmeasured)} not measured (unresolved pads or missing track "
                 f"connection): {', '.join(unmeasured[:4])}"
                 + (' ...' if len(unmeasured) > 4 else '') if unmeasured else ''))
        if chains:
            print(f"  AC-coupled chains (recorded by route_diff, #1799): "
                  f"{n_chain} graded end to end, "
                  f"{summary['chains_out_of_range']} out of tolerance")
        for rname, (why, nn) in undecided.items():
            print(f"  NOT GRADED ({undecided_kind.get(rname, 'skew')}): rule "
                  f"'{rname}' ({why}) -- {len(nn)} net(s)/pair(s) "
                  f"it may bind are not graded here; KiCad still grades them")
        for rname in unbound:
            print(f"  {_UNBOUND_RULE_NOTE.format(rname=rname)}")
        for n in notes:
            print(f"  .kicad_dru: {n}")
    if not quiet:
        timing.report('skew')
    return summary


def _via_in_paste_pass(pcb_data, matching_via_nets, baseline_pd, violations,
                       accepted, quiet):
    """#962 D6: a via whose BARREL overlaps a solder-paste opening that
    concerns its net.

    The opening prints paste onto the barrel, and without IPC-4761 Type VII
    (filled AND capped) the solder wicks into it. KiCad has no such check
    (probed on 10.0.0: no finding at any severity), so this is check_drc's own
    class, and kicad_drc_compare reports it on a labelled channel of its own.

    - Filled and capped -> accepted `protected-via-in-paste`. Resolved token by
      token: the via's own spec, then the board setup, then KiCad's factory
      value (`fab_notes.effective_via_protection`), so a via carrying only
      `(tenting ...)` still inherits the board's capping and filling.
    - A via the `--baseline` board already had IN THE SAME CONDITION -> accepted
      `inherited-via-in-paste`: a via at that spot (same net NAME, within half
      the smaller diameter, the rule `fab_notes` uses for "pre-existing") that
      was ALREADY under solder in the baseline and was NOT filled+capped there.
      That is the input's own defect, and no routing pass re-specs a via it did
      not add (#741). Not inherited: a via the baseline had OUT of any opening
      (a part this run moved put solder on it), and one the baseline had
      filled+capped (this run lost the protection) -- both are the run's.
    - On a file older than KiCad 10 (version < 20250000), which cannot carry
      per-via capping/filling at all -> accepted `undeclarable-via-in-paste`
      (user decision, #962): nothing in the board can clear it, so it is
      counted and disclosed, and Type VII belongs on the fab drawing.
    - Otherwise a `via-in-paste` violation, with `penetration_mm` (how far the
      barrel reaches into the opening) and the opening's `owner_ref`.

    Which openings concern a net, and the barrel test, are
    `fab_notes.via_paste_sites`, the same call the ship-time Type VII stamp
    makes, so the stamp and this check cannot disagree about a site. A
    foreign-net via in an opening is a short and is reported as one.
    """
    from fab_notes import (via_paste_sites, effective_via_protection,
                           is_filled_and_capped, _input_match,
                           _format_can_declare)
    setup = getattr(pcb_data.board_info, 'via_protection_setup', None) or {}
    # A KiCad 9 file cannot carry a per-via capping/filling token at all, so
    # there the only remedies are the fab drawing and moving the via.
    declarable = _format_can_declare(pcb_data)
    vias = [v for v in pcb_data.vias
            if matching_via_nets is None or v.net_id in matching_via_nets]
    if not vias or not getattr(pcb_data, 'paste_apertures', None):
        return
    snap_by_net = None
    if baseline_pd is not None:
        name_to_id = {n.name: nid for nid, n in pcb_data.nets.items()}
        base_setup = getattr(baseline_pd.board_info, 'via_protection_setup', None) or {}
        snap_by_net = {}
        # "Under solder" is THIS check's question -- in a paste opening of its
        # net, by the BASELINE's own openings -- not the stamp's (which counts
        # bare pad copper too); protection is judged by the baseline's setup.
        in_paste = {id(bv) for bv, _a, _pen in via_paste_sites(baseline_pd.vias,
                                                               baseline_pd)}
        for bv in baseline_pd.vias:
            bn = baseline_pd.nets.get(bv.net_id)
            nid = name_to_id.get(bn.name) if bn is not None else None
            if nid is not None:
                was_protected = is_filled_and_capped(
                    effective_via_protection(bv.tenting_attrs, base_setup))
                snap_by_net.setdefault(nid, []).append(
                    (bv.x, bv.y, bv.size, id(bv) in in_paste and not was_protected))
    counts = {k: 0 for k in VIA_IN_PASTE_ACCEPTED}
    n_viol = 0
    for v, ap, pen in via_paste_sites(vias, pcb_data):
        eff = effective_via_protection(v.tenting_attrs, setup)
        n = pcb_data.nets.get(v.net_id)
        row = {'type': 'via-in-paste', 'net1': n.name if n else str(v.net_id),
               'via_loc': (v.x, v.y), 'owner_ref': ap.owner_ref,
               'item2': ap.label(), 'source': ap.source, 'layer': ap.layer,
               'penetration_mm': round(pen, 4),
               'capping': eff.get('capping'), 'filling': eff.get('filling'),
               'format_can_declare': declarable}
        base = _input_match(v, snap_by_net) if snap_by_net is not None else None
        if is_filled_and_capped(eff):
            row['accepted'] = 'protected-via-in-paste'
        elif base is not None and base[3]:
            # the baseline had it here, under solder, unprotected
            row['accepted'] = 'inherited-via-in-paste'
        elif not declarable:
            # A pre-KiCad-10 file cannot carry per-via capping/filling at all
            # (KiCad 9.0's parser rejects the tokens), so nothing in the board
            # can clear it: the requirement lives on the fab drawing, where the
            # route step's FAB NOTE lists it. Counted, not a routing defect.
            row['accepted'] = 'undeclarable-via-in-paste'
        if row.get('accepted'):
            counts[row['accepted']] += 1
            accepted.append(row)
        else:
            n_viol += 1
            violations.append(row)
    if quiet or not (n_viol or any(counts.values())):
        return
    print("Vias in a solder-paste opening: %d unprotected (violations), "
          "%d filled+capped (accepted), %d inherited from --baseline (accepted), "
          "%d undeclarable in this file format (accepted; Type VII belongs on the "
          "fab drawing)%s"
          % (n_viol, counts['protected-via-in-paste'],
             counts['inherited-via-in-paste'],
             counts['undeclarable-via-in-paste'],
             '; pass --baseline <input board> to accept the vias the board '
             'already had' if n_viol and baseline_pd is None else ''))


def _keepout_area_layers(ko, routing_layers):
    """The copper layers a rule area covers: its `(layers ...)` tokens with
    `*.Cu` / `F&B.Cu` expanded the way pad layers are, or every copper layer
    when it names none (as the router's stamp reads it)."""
    names = list(ko.get('layers') or ())
    if not names:
        return list(routing_layers)
    out = set(expand_pad_layers(names, routing_layers))
    return [l for l in routing_layers if l in out]


def _keepout_region(ko):
    """A rule area's region as `keepout_census` grades it -- the outer outline
    minus its holes, prepared -- or None when it is empty."""
    return _region_within(tuple(map(tuple, ko['polygon'])), tuple(
        tuple(map(tuple, h)) for h in (ko.get('holes') or ()) if len(h) >= 3))


@functools.lru_cache(maxsize=2048)
def _region_within(outline, holes):
    """`_keepout_region` by its points, made once for the same ones: a route
    asks about the same few areas for every track it may lay."""
    import shapely
    from shapely.geometry import Polygon
    from shapely.validation import make_valid
    region = Polygon(outline, holes)
    if not region.is_valid:
        # a self-touching outline: keep its areal parts (make_valid can
        # hand back a collection carrying stray lines, which has no
        # boundary to measure against)
        from geometry_utils import areal_parts
        from shapely.geometry import MultiPolygon
        parts = areal_parts(make_valid(region))
        region = parts[0] if len(parts) == 1 else MultiPolygon(parts)
    if region.is_empty:
        return None
    shapely.prepare(region)
    return region


def _bound_by(ko):
    """The names of the nets whose tracks a rule area binds, None for all
    (#2022: a finger column binds every net but its finger's, a tail only
    that one)."""
    return (ko.get('nets') if ko.get('finger_band') in ('column', 'tail')
            else None)


def _tracks_reach_in(dist, half, tol=FP_EPS_MM):
    """Whether the copper of a track whose centreline is `dist` from a rule
    area reaches into it, its half width being `half`: by more than `tol`, or
    with the centreline inside. Arrays."""
    return ~((dist > 0.0) & (half - dist <= tol))


def ends_clear_of_areas(pcb_data, net_id, layer, width, xs, ys):
    """Per point: whether a track end of the net, a disk `width` wide, may
    stand there on `layer` -- `keepout_census` has no row for it. For a
    search's many places at once: the census measures how far each item it
    names reaches in and where, a tenth of a millisecond apiece."""
    import shapely
    bi = pcb_data.board_info
    routing = list(getattr(bi, 'copper_layers', None) or ())
    net, half = pcb_data.nets.get(net_id), width / 2.0
    name = net.name if net is not None else f"net_{net_id}"
    ok = np.ones(len(xs), dtype=bool)
    for ko in bi.keepouts or ():
        bound = _bound_by(ko)
        if (ko.get('tracks_allowed', True) or len(ko.get('polygon') or ()) < 3
                or layer not in _keepout_area_layers(ko, routing)
                or bound is not None and name not in bound):
            continue
        region = _keepout_region(ko)
        if region is None:
            continue
        x0, y0, x1, y1 = region.bounds
        at = np.flatnonzero(ok & (xs - half <= x1) & (xs + half >= x0)
                            & (ys - half <= y1) & (ys + half >= y0))
        if len(at):
            ok[at] = ~_tracks_reach_in(
                shapely.distance(region, shapely.points(xs[at], ys[at])), half)
    return ok


def keepout_census(pcb_data, routing_layers, tol=FP_EPS_MM, net_ids=None,
                   segments=None, vias=None, areas=None):
    """Copper inside a keep-out RULE AREA (`(zone ... (keepout ...))`).

    For every area in `pcb_data.board_info.keepouts` (board-level and
    footprint-owned alike -- the parser reads both, in board coordinates):

    - `(tracks not_allowed)`: a non-graphic track segment on one of the
      area's copper layers whose COPPER (the centreline grown by half its
      width) reaches into the area -- the outer outline minus its holes;
    - `(vias not_allowed)`: a via whose copper disk reaches into it, when the
      via has copper (`geometry_utils.via_on_layer`) on one of its layers.

    "Reaches into" means by more than `tol`; a centreline inside the area
    always does. Pads, footprints and zone fill are NOT graded (fill pulls
    back from a keep-out by construction; pad and footprint rules are not
    modelled). `net_ids` (None = every net) restricts the items graded.
    `segments` / `vias` grade those items instead of the board's -- copper a
    generator is about to lay (`keepout_refusal`). `areas` grades those
    regions, in the same form, instead of the board's rule areas (the
    contact fingers, `contact_finger_areas`).

    One row per (item, area): `type` 'keepout', `item` 'track'/'via',
    `area` (the area's name, '' when it has none), `area_in_footprint`,
    `net1`, `layer` (a via's layers in the area, comma-joined), `loc` (a point
    of the item inside the area, or its nearest point to it), `inside_mm`
    (centreline length inside the area; 0 for a via or a graze) and
    `intrusion_mm` (how far the copper reaches past the area's edge: exact
    for a graze and a via; for a centreline inside, half the width plus its
    deepest point, sampled every 0.05 mm or finer).

    Every segment is tested only against the areas whose bounding box its
    copper's box meets, and the distances are one vectorized shapely call per
    area.
    """
    if areas is None:
        areas = getattr(pcb_data.board_info, 'keepouts', None) or []
    kos = [ko for ko in areas
           if len(ko.get('polygon') or ()) >= 3
           and (not ko.get('tracks_allowed', True)
                or not ko.get('vias_allowed', True))]
    if not kos:
        return []
    import shapely
    from shapely.ops import nearest_points

    def _net(nid):
        n = pcb_data.nets.get(nid)
        return n.name if n is not None else f"net_{nid}"

    segs = [s for s in (pcb_data.segments if segments is None else segments)
            if not getattr(s, 'graphic', False)
            and (net_ids is None or s.net_id in net_ids)]
    vias = [v for v in (pcb_data.vias if vias is None else vias)
            if net_ids is None or v.net_id in net_ids]
    if segs:
        sx1 = np.array([s.start_x for s in segs], dtype=np.float64)
        sy1 = np.array([s.start_y for s in segs], dtype=np.float64)
        sx2 = np.array([s.end_x for s in segs], dtype=np.float64)
        sy2 = np.array([s.end_y for s in segs], dtype=np.float64)
        shw = np.array([s.width for s in segs], dtype=np.float64) / 2.0
        slayer = np.array([s.layer for s in segs], dtype=object)
        lo_x, hi_x = np.minimum(sx1, sx2) - shw, np.maximum(sx1, sx2) + shw
        lo_y, hi_y = np.minimum(sy1, sy2) - shw, np.maximum(sy1, sy2) + shw
        lines = None        # built on the first area that has candidates
    if vias:
        vx = np.array([v.x for v in vias], dtype=np.float64)
        vy = np.array([v.y for v in vias], dtype=np.float64)
        vr = np.array([v.size for v in vias], dtype=np.float64) / 2.0
    rows = []
    for ko in kos:
        region = _keepout_region(ko)
        if region is None:
            continue
        boundary = region.boundary
        bx0, by0, bx1, by1 = region.bounds
        layers = _keepout_area_layers(ko, routing_layers)
        base = {'type': 'keepout', 'area': ko.get('name') or '',
                'area_in_footprint': bool(ko.get('in_footprint'))}
        bound = _bound_by(ko)
        if segs and not ko.get('tracks_allowed', True) and layers:
            cand = np.nonzero(np.isin(slayer, layers)
                              & (lo_x <= bx1) & (hi_x >= bx0)
                              & (lo_y <= by1) & (hi_y >= by0))[0]
            if bound is not None:
                cand = np.array([i for i in cand.tolist()
                                 if _net(segs[i].net_id) in bound], dtype=np.int64)
            if len(cand):
                if lines is None:
                    lines = shapely.linestrings(np.stack(
                        [np.column_stack([sx1, sy1]),
                         np.column_stack([sx2, sy2])], axis=1))
                dist = shapely.distance(region, lines[cand])
                into = _tracks_reach_in(dist, shw[cand], tol)
                for i, d in zip(cand[into].tolist(), dist[into].tolist()):
                    hw = float(shw[i])
                    line = lines[i]
                    if d > 0.0:
                        inside_mm, reach = 0.0, hw - d
                        loc = nearest_points(line, region)[0]
                    else:
                        inter = region.intersection(line)
                        inside_mm = float(inter.length)
                        # the centreline's deepest point inside, sampled
                        # every <= 0.05 mm along the line (flagged rows only)
                        n = int(min(400, max(2, math.ceil(line.length / 0.05)))) + 1
                        smp = shapely.line_interpolate_point(
                            line, np.linspace(0.0, line.length, n))
                        smp = smp[shapely.contains(region, smp)]
                        reach = hw + (float(shapely.distance(boundary, smp).max())
                                      if len(smp) else 0.0)
                        loc = (inter.representative_point() if not inter.is_empty
                               else line.centroid)
                    s = segs[i]
                    rows.append(dict(base, item='track', forbids='tracks',
                                     net1=_net(s.net_id), net_id=s.net_id,
                                     layer=s.layer,
                                     loc=(round(loc.x, 4), round(loc.y, 4)),
                                     seg_loc=(s.start_x, s.start_y, s.end_x, s.end_y),
                                     width=s.width,
                                     inside_mm=round(inside_mm, 4),
                                     intrusion_mm=round(reach, 4)))
        if vias and not ko.get('vias_allowed', True) and layers:
            cand = np.nonzero((vx - vr <= bx1) & (vx + vr >= bx0)
                              & (vy - vr <= by1) & (vy + vr >= by0))[0]
            if len(cand):
                pts = shapely.points(np.column_stack([vx[cand], vy[cand]]))
                dist = shapely.distance(region, pts)
                for i, d, p in zip(cand.tolist(), dist.tolist(), pts):
                    r = float(vr[i])
                    if d > 0.0 and r - d <= tol:
                        continue
                    v = vias[i]
                    on = [l for l in layers if via_on_layer(v, l)]
                    if not on:
                        continue
                    reach = (r - d) if d > 0.0 else r + boundary.distance(p)
                    loc = nearest_points(p, region)[1] if d > 0.0 else p
                    rows.append(dict(base, item='via', forbids='vias',
                                     net1=_net(v.net_id), net_id=v.net_id,
                                     layer=','.join(on),
                                     loc=(round(loc.x, 4), round(loc.y, 4)),
                                     via_loc=(v.x, v.y), size=v.size,
                                     inside_mm=0.0,
                                     intrusion_mm=round(reach, 4)))
    return rows


def keepout_refusal(pcb_data, segments=(), vias=()):
    """Why these not-yet-laid items may not be laid ('' when they may): the
    first one whose copper reaches into a keep-out rule area forbidding it,
    measured by `keepout_census` -- so a generator refuses exactly what this
    checker would report. Free on a board with no forbidding area."""
    bi = getattr(pcb_data, 'board_info', None)
    if not getattr(bi, 'keepouts', None):
        return ''
    rows = keepout_census(pcb_data,
                          list(getattr(bi, 'copper_layers', None) or ()),
                          segments=list(segments), vias=list(vias))
    if not rows:
        return ''
    r = rows[0]
    return (f"{r['item']} on {r['layer']} would reach {r['intrusion_mm']:.3f}mm into "
            f"keep-out rule area {r['area'] or '(unnamed)'} ({r['forbids']} not allowed)")


def _ring_box(ring):
    return (min(p[0] for p in ring), min(p[1] for p in ring),
            max(p[0] for p in ring), max(p[1] for p in ring))


def copper_keepout_gate(pcb_data, net_keepouts=None):
    """The one "may this new copper be laid" keep-out test for the passes
    that lay copper outside the router's stamped maps (#1760, #1761): the
    soft-joint bridges, the stub-gap connectors and the meander bumps.

    Covers both kinds of forbidding region:
    - a board RULE AREA with `(tracks not_allowed)` / `(vias not_allowed)`,
      judged by `keepout_refusal` (so a generator refuses exactly what this
      checker's `keepout` class reports);
    - a NET-FILTERED keep-out of the run (`pcb_data._net_keepouts`, or
      `net_keepouts` when given: a pass working on its own parse, as the
      oracle does, hands the run's list in), judged by
      `net_keepouts.audit_items`, the geometry the end-of-run audit and
      KiCad's items_not_allowed read. Not one a search pays for (`dearer`).
    Copper is the centreline grown by half its width (a via: its disk), as
    KiCad grades a rule area; no clearance is added, but for a part's
    clearance region (#2071), whose own `clearance` is the distance kept.

    Returns None when nothing on the board forbids copper (the caller adds no
    test), else `refuses(segments=(), vias=())` -> the reason the first
    offending item may not be laid, '' when they all may. A bounding-box test
    against each region keeps far copper free."""
    bi = getattr(pcb_data, 'board_info', None)
    plain = [ko for ko in (getattr(bi, 'keepouts', None) or ())
             if len(ko.get('polygon') or ()) >= 3
             and (not ko.get('tracks_allowed', True)
                  or not ko.get('vias_allowed', True))]
    if net_keepouts is None:
        net_keepouts = getattr(pcb_data, '_net_keepouts', None)
    netko = [ko for ko in (net_keepouts or ())
             if not ko.get('edge_band') and not ko.get('dearer')
             and (ko.get('layer_ban') or len(ko.get('polygon') or ()) >= 3)]
    if not plain and not netko:
        return None
    # The gate holds what it reads of the board, not the board: one is kept on
    # each board and each view of one (single_ended_routing._keepout_gate), and
    # a view that held itself was freed by the garbage collector alone.
    read = types.SimpleNamespace(board_info=bi, nets=getattr(pcb_data, 'nets', None))
    plain_boxes = [_ring_box(ko['polygon']) for ko in plain]
    # a part's clearance region (#2071) keeps copper its `clearance` off
    # the ring, as `audit_items` reads it
    # (one that bans its whole layer meets every item)
    net_boxes = [(-np.inf, -np.inf, np.inf, np.inf) if ko.get('layer_ban') else tuple(
        v + (float(ko.get('clearance') or 0.0) * (1 if i > 1 else -1))
        for i, v in enumerate(_ring_box(ko['polygon']))) for ko in netko]
    # Many boxes as an array: the router asks one track after another, tens of
    # thousands a run, and a row of edge fingers alone is hundreds of
    # keep-outs. A few are sooner looked at one by one.
    plain_boxes, net_boxes = (np.array(b, dtype=float) if len(b) > 24 else b
                              for b in (plain_boxes, net_boxes))

    def touched(boxes, items):
        """the numbers of the BOXES that one of the boxes ITEMS meets, in order"""
        if isinstance(boxes, list):
            return [i for i, (x0, y0, x1, y1) in enumerate(boxes)
                    if any(a0 <= x1 and a1 >= x0 and b0 <= y1 and b1 >= y0
                           for a0, b0, a1, b1 in items)]
        hit = np.zeros(len(boxes), dtype=bool)
        for a0, b0, a1, b1 in items:
            hit |= ((boxes[:, 2] >= a0) & (boxes[:, 0] <= a1)
                    & (boxes[:, 3] >= b0) & (boxes[:, 1] <= b1))
        return np.flatnonzero(hit).tolist()

    def refuses(segments=(), vias=()):
        segs = [s for s in segments if not getattr(s, 'graphic', False)]
        vias = list(vias)
        if not segs and not vias:
            return ''
        items = [(min(s.start_x, s.end_x) - s.width / 2, min(s.start_y, s.end_y) - s.width / 2,
                  max(s.start_x, s.end_x) + s.width / 2, max(s.start_y, s.end_y) + s.width / 2)
                 for s in segs]
        items += [(v.x - v.size / 2, v.y - v.size / 2, v.x + v.size / 2, v.y + v.size / 2)
                  for v in vias]
        if touched(plain_boxes, items):
            why = keepout_refusal(read, segs, vias)
            if why:
                return why
        near = [netko[i] for i in touched(net_boxes, items)]
        if near:
            from net_keepouts import audit_items
            for ko, kind, item in audit_items(read, segs, vias, near):
                net = getattr(read.nets.get(item.net_id), 'name', item.net_id)
                if ko.get('via_ban'):
                    return f"rule '{ko['rule']}' allows {net} no via"
                return (f"{kind} of {net} would enter net-filtered keep-out "
                        f"{ko.get('name') or '(unnamed)'}")
        return ''

    # The board rule areas that forbid every track on a layer, built on the
    # first question about that layer: a finger column or tail binds some
    # nets only (#2022), so it is left to `refuses`.
    _ban = {}

    def track_banned_at(layer, xs, ys):
        """Per point: whether it lies in or on a board rule area forbidding
        tracks on `layer`. A track whose centreline passes through such a
        point is one `refuses` turns down (its census distance is 0), so a
        caller may skip every other test of that track; False says nothing."""
        regions = _ban.get(layer)
        if regions is None:
            routing = list(getattr(bi, 'copper_layers', None) or ())
            regions = _ban[layer] = [
                r for r in (_keepout_region(ko) for ko in plain
                            if not ko.get('tracks_allowed', True)
                            and ko.get('finger_band') not in ('column', 'tail')
                            and layer in _keepout_area_layers(ko, routing))
                if r is not None]
        xs = np.asarray(xs, dtype=np.float64)
        ys = np.asarray(ys, dtype=np.float64)
        hit = np.zeros(xs.shape, dtype=bool)
        if regions:
            import shapely
            for r in regions:
                hit |= shapely.intersects_xy(r, xs, ys)
        return hit

    def ends_clear(net_id, layer, width, xs, ys):
        """Per point: whether `refuses` lets a track end of the net, a disk
        `width` wide, stand there on `layer`. All the cells of a large pad at
        once: one by one they were half a minute a net beside a rule area."""
        xs, ys = (np.asarray(v, dtype=np.float64) for v in (xs, ys))
        ok = (ends_clear_of_areas(read, net_id, layer, width, xs, ys) if plain
              else np.ones(len(xs), dtype=bool))
        left = np.flatnonzero(ok)
        if netko and len(left):
            half, x, y = width / 2, xs[left], ys[left]
            near = [netko[i] for i in touched(net_boxes, [(
                x.min() - half, y.min() - half, x.max() + half, y.max() + half)])]
            if near:
                from net_keepouts import audit_items
                ends = [Segment(start_x=a, start_y=b, end_x=a, end_y=b, width=width, layer=layer,
                                net_id=net_id) for a, b in zip(x.tolist(), y.tolist())]
                shut = {id(s) for _ko, _kind, s in audit_items(read, ends, (), near)}
                ok[left] = [id(s) not in shut for s in ends]
        return ok

    refuses.track_banned_at, refuses.ends_clear = track_banned_at, ends_clear
    return refuses


def rule_area_audit(pcb_data, segments, vias):
    """The copper of `segments` / `vias` inside a board keep-out RULE AREA
    that forbids it (`keepout_census`), one row per (area, net):
    {'area', 'net', 'tracks', 'vias'}, sorted; [] when the copper is clean,
    None when the board has no forbidding area. The plain-area counterpart of
    `net_keepouts.audit` (JSON_SUMMARY['rule_area_keepouts'] beside
    ['net_keepouts'])."""
    bi = getattr(pcb_data, 'board_info', None)
    if not any(len(ko.get('polygon') or ()) >= 3
               and (not ko.get('tracks_allowed', True) or not ko.get('vias_allowed', True))
               for ko in (getattr(bi, 'keepouts', None) or ())):
        return None
    rows = {}
    for r in keepout_census(pcb_data, list(getattr(bi, 'copper_layers', None) or ()),
                            segments=list(segments), vias=list(vias)):
        c = rows.setdefault((r['area'], r['net1']), [0, 0])
        c[0 if r['item'] == 'track' else 1] += 1
    return [{'area': k[0], 'net': k[1], 'tracks': t, 'vias': n}
            for k, (t, n) in sorted(rows.items())]


def format_rule_area_audit(found, where):
    """One console line for what `rule_area_audit` found on `where`."""
    if not found:
        return f"Keep-out rule areas: no forbidden copper inside an area on {where}"
    items = sum(r['tracks'] + r['vias'] for r in found)
    parts = '; '.join(f"{r['area'] or '(unnamed)'}: {r['net']} "
                      f"({r['tracks']} track(s), {r['vias']} via(s))" for r in found)
    return (f"WARNING: keep-out rule areas: {items} item(s) inside an area that "
            f"forbids them on {where} (KiCad reports them as items_not_allowed): {parts}")


def _keepout_key(row):
    """What makes a keep-out row "the same" on two boards: the area, the item
    kind, the net NAME (ids differ between dialects), the layer and the item's
    own geometry to a micron."""
    g = row.get('seg_loc') or row.get('via_loc') or ()
    return (row['area'], row['item'], row['net1'], row['layer'],
            tuple(round(float(c), 3) for c in g))


def _keepout_pass(pcb_data, routing_layers, matching_net_ids, baseline_pd,
                  violations, accepted, tol, quiet):
    """Copper in a keep-out rule area (`keepout_census`) as `keepout`
    violations. A row the `--baseline` board already had -- the same item at
    the same place in the same-named area -- is accepted `inherited-keepout`:
    it is the input's own copper, not the run's.

    check_drc's own class: kicad-cli 10.0.0 reported no `items_not_allowed`
    for a track through a tracks-not-allowed rule area when we measured it
    (10.0.3 and 10.0.7 report one row per track inside, #1591).
    kicad_drc_compare counts these rows and pairs them with KiCad's, where its
    release lists any."""
    _finger_pass(pcb_data, routing_layers, matching_net_ids, baseline_pd,
                 violations, accepted, tol, quiet)
    _finger_band_pass(pcb_data, routing_layers, matching_net_ids, baseline_pd,
                      violations, accepted, tol, quiet)
    rows = keepout_census(pcb_data, routing_layers, tol=tol,
                          net_ids=matching_net_ids)
    inherited = set()
    if rows and baseline_pd is not None:
        inherited = {_keepout_key(r) for r in keepout_census(
            baseline_pd, routing_layers, tol=tol)}
    n_viol, n_inh = _accept_inherited(rows, inherited, violations, accepted)
    if quiet or not rows:
        return
    print("Copper in keep-out rule areas: %d (violations), %d inherited from "
          "--baseline (accepted)%s" % (
              n_viol, n_inh,
              '; pass --baseline <input board> to accept the copper the board '
              'already had there' if n_viol and baseline_pd is None else ''))


def _accept_inherited(rows, inherited, violations, accepted):
    """File each keep-out row as a violation, or as `inherited-keepout` when
    its `_keepout_key` is in `inherited`. Returns (violations, inherited)."""
    n_viol = n_inh = 0
    for r in rows:
        if _keepout_key(r) in inherited:
            r['accepted'] = 'inherited-keepout'
            accepted.append(r)
            n_inh += 1
        else:
            violations.append(r)
            n_viol += 1
    return n_viol, n_inh


def contact_finger_areas(pcb_data):
    """The via-only regions over an edge connector's contact fingers
    (#1116) and the pads a spring pin presses on, as `keepout_census` reads
    an area: the regions the router keeps vias out of
    (`net_keepouts.derive_contact_fingers`, `derive_contact_pads`), so the
    router and this grade cannot disagree about which pad is one. [] when the
    board has none."""
    from net_keepouts import derive_contact_fingers, derive_contact_pads
    fingers = derive_contact_fingers(pcb_data)
    return [dict(ko, in_footprint=True, contact_finger=True)
            for ko in fingers + derive_contact_pads(pcb_data, fingers)]


def finger_band_areas(pcb_data):
    """The finger strips of an edge connector (#2022), as `keepout_census`
    reads an area: the regions the router keeps copper out of
    (`net_keepouts.derive_finger_bands`). [] when the board has none."""
    from net_keepouts import FINGER_WISHES, derive_finger_bands
    return [dict(ko, in_footprint=True) for ko in derive_finger_bands(pcb_data)
            if ko.get('finger_band') not in FINGER_WISHES]


def _finger_band_pass(pcb_data, routing_layers, matching_net_ids, baseline_pd,
                      violations, accepted, tol, quiet):
    """#2022: copper in an edge connector's finger strip, as `keepout` rows
    (`finger_band` 'via', 'column' or 'tail'): any net's via in the strip, a
    track of another net in a finger's column (between the fingers or along
    the strip past them), and a finger's own track past its outer end. The
    socket wipes the strip and the edge past it is bevelled; KiCad grades
    none of it, so this is check_drc's own finding. Copper the `--baseline`
    board already had there is accepted `inherited-keepout`."""
    areas = finger_band_areas(pcb_data)
    if not areas:
        return
    rows = keepout_census(pcb_data, routing_layers, tol=tol,
                          net_ids=matching_net_ids, areas=areas)
    kind = {ko['name']: ko['finger_band'] for ko in areas}
    # a via is in every layer's band of its run: one row per via
    seen, kept = set(), []
    for r in rows:
        r['finger_band'] = kind.get(r['area'])
        if r['item'] == 'via':
            key = (r.get('via_loc'), r['area'].rsplit(' ', 1)[0])
            if key in seen:
                continue
            seen.add(key)
        kept.append(r)
    rows = kept
    inherited = set()
    if rows and baseline_pd is not None:
        inherited = {_keepout_key(r) for r in keepout_census(
            baseline_pd, routing_layers, tol=tol,
            areas=finger_band_areas(baseline_pd))}
    n_viol, n_inh = _accept_inherited(rows, inherited, violations, accepted)
    if quiet or not rows:
        return
    by = {}
    for r in rows:
        by[r['finger_band']] = by.get(r['finger_band'], 0) + 1
    print("Copper in an edge connector's finger strip: %d (violations: %s), "
          "%d inherited from --baseline (accepted)%s" % (
              n_viol, ', '.join(f"{n} {k}" for k, n in sorted(by.items())), n_inh,
              '; pass --baseline <input board> to accept the copper the board '
              'already had there' if n_viol and baseline_pd is None else ''))


#: A track or via in a mask opening of other nets, a pad's or a drawn one: named and counted, never a violation of ours --
#: or the --baseline board already had it.
MASK_OPENING_ACCEPTED = ('mask-opening', 'inherited-mask-opening')


def _mask_opening_pass(pcb_data, matching_net_ids, baseline_pd, accepted, quiet):
    """A track or via in the solder-mask opening of another net's pad, or in
    one a part or the board draws on a mask layer round pads of other nets,
    where it lies bare beside them: KiCad's `solder_mask_bridge`, measured by
    the count the route step keeps its own copper out of them by
    (mask_openings.rows_of). A `mask-opening` row each (one a net's tracks in a
    drawn opening, as KiCad has it), published accepted: the
    copper keeps its clearance, and a net with no other way goes through one.
    One the `--baseline` board had at the same place is
    `inherited-mask-opening`. An opening round an unplated hole and a pad of
    mask alone are such openings too, and so is a zone on a mask layer, which
    the fab opens and KiCad's check does not look at: its rows say `zone`, and
    the line how many they are. KiCad's other bridges (a pour, two pads) are
    not among them."""
    from mask_openings import rows_of, where

    def key(pcb, r):
        it = r['item']
        at = ((it.start_x, it.start_y, it.end_x, it.end_y) if r['kind'] == 'track' else (it.x, it.y))
        n = pcb.nets.get(r['net_id'])
        return n.name if n else r['net_id'], where(r), r['layer'], *(round(v, 3) for v in at)
    nets_of = lambda r: {r['pad'].net_id} if 'pad' in r else {r['beside'].net_id} if 'beside' in r else r['opening'].nets       # noqa: E731
    rows, drawn = [], {}
    for r in rows_of(pcb_data, pcb_data.segments, pcb_data.vias):
        if r.get('alone') or matching_net_ids is not None and not ({r['net_id']} | nets_of(r)) & set(matching_net_ids):
            continue
        if 'opening' in r and r['kind'] == 'track' and r['opening'].kind != 'land':
            had = drawn.setdefault((id(r['opening']), r['net_id']), r)
            if had is not r:
                if r['gap'] < had['gap']:
                    had.update(r)
                continue
        rows.append(r)
    old = ({key(baseline_pd, r) for r in rows_of(baseline_pd, baseline_pd.segments, baseline_pd.vias)}
           if rows and baseline_pd is not None else set())
    counts = {k: 0 for k in MASK_OPENING_ACCEPTED}
    for r in rows:
        it, pad = r['item'], r.get('pad')
        cls = 'inherited-mask-opening' if key(pcb_data, r) in old else 'mask-opening'
        counts[cls] += 1
        its = {n: getattr(pcb_data.nets.get(n), 'name', '') or f'net_{n}' for n in nets_of(r)}
        accepted.append({
            'type': 'mask-opening', 'accepted': cls,
            'net1': key(pcb_data, r)[0],
            **({'net2': its[pad.net_id], 'pad_loc': (pad.global_x, pad.global_y)} if pad else
               {'net2': its[r['beside'].net_id], 'loc1': (r['beside'].x, r['beside'].y)} if 'beside' in r else
               {'opening_nets': sorted(its.values()), 'opening_of': r['opening'].owner,
                **({'zone': True} if r['opening'].kind == 'zone' else {})}),
            'item': r['kind'], 'layer': r['layer'], 'pad_ref': where(r),
            **({'seg_loc': (it.start_x, it.start_y, it.end_x, it.end_y)} if r['kind'] == 'track'
               else {'via_loc': (it.x, it.y)}),
            'gap_mm': round(r['gap'], 4), 'required_mm': round(r['need'], 4),
            'depth_mm': round(r['need'] - r['gap'], 4)})
    if rows and not quiet:
        zones = sum(1 for r in rows if 'opening' in r and r['opening'].kind == 'zone')
        print("Tracks and vias in a mask opening of other nets (KiCad: solder_mask_bridge): %d, "
              "%d inherited from --baseline (accepted, counted apart)"
              % (counts['mask-opening'], counts['inherited-mask-opening'])
              + (f"; {zones} of them in a zone on the mask, which KiCad's check does not look at" if zones else ''))


#: A via whose ring lies in the mask opening of a pad of its own net: named and counted, never a violation. The via is
#: filled+capped, so no solder runs into it, or the --baseline board already had it.
VIA_BESIDE_OWN_PAD_ACCEPTED = ('via-beside-own-pad', 'protected-via-beside-own-pad', 'inherited-via-beside-own-pad')


def _via_beside_own_pad_pass(pcb_data, matching_via_nets, baseline_pd, accepted, quiet):
    """A via whose ring lies in the solder-mask opening of a pad of its OWN
    net, its middle off the pad: the pad's solder can reach it, and where the
    opening reaches the drilled hole (`hole_open`) run into it. Shorts nothing
    and KiCad says nothing of it, so each is a row of its own type
    (`via-beside-own-pad`), published accepted. One that is in the pad's paste
    opening is `via-in-paste` and not repeated here. Which vias:
    mask_openings.own_rows.

    A filled and capped via is `protected-via-beside-own-pad`. One the
    `--baseline` board had beside the same pad, at the same spot (the rule of
    `fab_notes._input_match`) and no better protected is
    `inherited-via-beside-own-pad`; one a moved part came to stand beside is
    not."""
    from fab_notes import _input_match, effective_via_protection, is_filled_and_capped
    from mask_openings import own_rows, where

    def safe(pcb, v):
        setup = getattr(pcb.board_info, 'via_protection_setup', None) or {}
        return is_filled_and_capped(effective_via_protection(v.tenting_attrs, setup))
    rows = own_rows(pcb_data, [v for v in pcb_data.vias if matching_via_nets is None or v.net_id in matching_via_nets])
    had = {}
    if rows and baseline_pd is not None:
        for r in own_rows(baseline_pd, baseline_pd.vias):
            v, n = r['item'], baseline_pd.nets.get(r['net_id'])
            if n is not None and not safe(baseline_pd, v):
                had.setdefault((n.name, where(r), r['layer']), []).append((v.x, v.y, v.size))
    counts = {k: 0 for k in VIA_BESIDE_OWN_PAD_ACCEPTED}
    for r in rows:
        v, pad, n = r['item'], r['pad'], pcb_data.nets.get(r['net_id'])
        name = n.name if n else f"net_{r['net_id']}"
        there = had.get((name, where(r), r['layer']), ())
        cls = VIA_BESIDE_OWN_PAD_ACCEPTED[1 if safe(pcb_data, v) else 2 if _input_match(v, {v.net_id: there}) else 0]
        counts[cls] += 1
        accepted.append({
            'type': 'via-beside-own-pad', 'accepted': cls, 'net1': name, 'layer': r['layer'],
            'via_loc': (v.x, v.y), 'pad_loc': (pad.global_x, pad.global_y), 'pad_ref': where(r), 'hole_open': r['hole'],
            'gap_mm': round(r['gap'], 4), 'opening_mm': round(r['need'], 4), 'depth_mm': round(r['need'] - r['gap'], 4)})
    if rows and not quiet:
        new, protected, inherited = counts.values()
        print("Vias in the mask opening of a pad of their own net, where its solder can reach them: %d (%d with the hole "
              "itself in the opening), %d filled+capped, %d inherited from --baseline (accepted, counted apart)"
              % (new, sum(1 for a in accepted if a.get('accepted') == 'via-beside-own-pad' and a['hole_open']),
                 protected, inherited))


def _finger_pass(pcb_data, routing_layers, matching_net_ids, baseline_pd,
                 violations, accepted, tol, quiet):
    """#1116: a via whose copper reaches into an edge connector's contact
    finger or a pad a spring pin presses on, as a `keepout` row
    (`contact_finger` True) -- a drilled hole in
    the plating the socket wipes against. No net is exempt, its own
    included: KiCad sees a same-net via in a same-net pad as legal copper,
    so this is check_drc's own finding, on kicad_drc_compare's keep-out
    channel. A via the `--baseline` board already had there is accepted
    `inherited-keepout`."""
    areas = contact_finger_areas(pcb_data)
    if not areas:
        return
    rows = keepout_census(pcb_data, routing_layers, tol=tol,
                          net_ids=matching_net_ids, areas=areas)
    for r in rows:
        r['contact_finger'] = True
    inherited = set()
    if rows and baseline_pd is not None:
        inherited = {_keepout_key(r) for r in keepout_census(
            baseline_pd, routing_layers, tol=tol,
            areas=contact_finger_areas(baseline_pd))}
    n_viol, n_inh = _accept_inherited(rows, inherited, violations, accepted)
    if quiet or not rows:
        return
    print("Vias in contact pads (an edge connector's fingers, a spring pin's targets): %d (violations), "
          "%d inherited from --baseline (accepted)%s" % (
              n_viol, n_inh,
              '; pass --baseline <input board> to accept the vias the board '
              'already had there' if n_viol and baseline_pd is None else ''))


def _baseline_footprint_poses(baseline):
    """{footprint key: (x, y, rotation, layer)} of a --baseline board, or None.

    `baseline` is a board path or an already-parsed PCBData. Keys are the
    disambiguated footprint keys (#726), the same ones `owner_ref` carries.
    """
    if baseline is None or baseline == '':
        return None
    pd = baseline
    if isinstance(baseline, str):
        pd = parse_kicad_pcb(baseline)
    return {k: (fp.x, fp.y, (fp.rotation or 0.0), fp.layer)
            for k, fp in (getattr(pd, 'footprints', None) or {}).items()}


# Sweep item 1 (#625 follow-up): the board-edge pass calls the two ring
# distances for EVERY segment, via, and pad perimeter sample with no
# prefilter, and a curved Edge.Cuts outline tessellates to 1-2k edges --
# 20-40M scalar seg-seg calls per full-board DRC. The rings are fixed for a
# whole check run, so their edge arrays are memoized (id + fingerprint --
# the fingerprint revalidates against id reuse) and each query is one
# broadcast of the exact scalar formulas. Rings with fewer than 32 edges
# (plain rectangular outlines) keep the scalar loop: numpy call overhead
# would make them slower, and both paths return identical values.
_RINGS_EDGE_CACHE: Dict[int, tuple] = {}
_RINGS_VECTOR_MIN_EDGES = 32


def _rings_edge_arrays(rings):
    """(ex1, ey1, dx, dy, len_sq) float64 arrays over every ring edge."""
    key = id(rings)
    fp = (len(rings), tuple(len(r) for r in rings),
          tuple(rings[0][0]) if rings and len(rings[0]) else None)
    hit = _RINGS_EDGE_CACHE.get(key)
    if hit is not None and hit[0] == fp:
        return hit[1]
    ex1, ey1, ex2, ey2 = [], [], [], []
    for ring in rings:
        P = np.asarray(ring, dtype=np.float64)
        Q = np.roll(P, -1, axis=0)
        ex1.append(P[:, 0]); ey1.append(P[:, 1])
        ex2.append(Q[:, 0]); ey2.append(Q[:, 1])
    x1 = np.concatenate(ex1); y1 = np.concatenate(ey1)
    x2 = np.concatenate(ex2); y2 = np.concatenate(ey2)
    dx, dy = x2 - x1, y2 - y1
    arrays = (x1, y1, x2, y2, dx, dy, dx * dx + dy * dy)
    if len(_RINGS_EDGE_CACHE) > 8:
        _RINGS_EDGE_CACHE.clear()
    _RINGS_EDGE_CACHE[key] = (fp, arrays)
    return arrays


def _pt_edges_d2(px, py, x1, y1, dx, dy, len_sq):
    """Squared point-to-segment distance against every ring edge -- the
    point_to_segment_distance formula, term for term (proj = x1 + t*dx, then
    px - proj: the association matters, (px-x1) - t*dx rounds 1-2 ULP apart)."""
    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.clip(((px - x1) * dx + (py - y1) * dy) / len_sq, 0.0, 1.0)
    t = np.where(len_sq < 1e-10, 0.0, t)
    ddx = px - (x1 + t * dx)
    ddy = py - (y1 + t * dy)
    return ddx * ddx + ddy * ddy


def _point_to_rings_distance(x: float, y: float,
                             rings: List[List[Tuple[float, float]]]) -> float:
    """Min distance from a point to any edge ring's boundary."""
    if sum(len(r) for r in rings) >= _RINGS_VECTOR_MIN_EDGES:
        x1, y1, x2, y2, dx, dy, len_sq = _rings_edge_arrays(rings)
        if not len(x1):
            return float('inf')
        # The vector kernel squares with a multiply; the scalar squares with
        # `**2` = libm pow, which rounds 1 ULP differently on ~0.1% of values
        # (macOS arm64) and no numpy op reproduces it. So the broadcast only
        # NOMINATES the minimal edges (a few-ULP window); the returned value
        # is recomputed on those with the scalar itself -- byte-identical by
        # construction, and the candidate set is 1-2 edges.
        d2 = _pt_edges_d2(x, y, x1, y1, dx, dy, len_sq)
        m = d2.min()
        cand = np.nonzero(d2 <= m + 8 * np.spacing(m))[0]
        return min(point_to_segment_distance(x, y, x1[i], y1[i], x2[i], y2[i])
                   for i in cand)
    best = float('inf')
    for ring in rings:
        n = len(ring)
        for i in range(n):
            x1, y1 = ring[i]
            x2, y2 = ring[(i + 1) % n]
            d = point_to_segment_distance(x, y, x1, y1, x2, y2)
            if d < best:
                best = d
    return best


def _segment_to_rings_distance(x1: float, y1: float, x2: float, y2: float,
                               rings: List[List[Tuple[float, float]]]) -> float:
    """Min distance from a track segment to any edge ring's boundary (0 if it
    crosses an edge)."""
    if sum(len(r) for r in rings) >= _RINGS_VECTOR_MIN_EDGES:
        ex1, ey1, ex2, ey2, dx, dy, len_sq = _rings_edge_arrays(rings)
        if not len(ex1):
            return float('inf')
        # segments_intersect, vectorized: the same four ccw() comparisons.
        def _ccw(ax, ay, bx, by, cx, cy):
            return (cy - ay) * (bx - ax) > (by - ay) * (cx - ax)
        inter = ((_ccw(x1, y1, ex1, ey1, ex2, ey2)
                  != _ccw(x2, y2, ex1, ey1, ex2, ey2))
                 & (_ccw(x1, y1, x2, y2, ex1, ey1)
                    != _ccw(x1, y1, x2, y2, ex2, ey2)))
        if inter.any():
            # An intersected edge contributes exactly 0.0 to the scalar min.
            return 0.0
        # Endpoint-to-other-segment distances, both directions (the scalar
        # min(d1..d4)), on squared values. As in _point_to_rings_distance,
        # the multiply-squared kernel only NOMINATES minimal edges; the
        # returned value comes from the scalar on those (pow-vs-multiply
        # rounds 1 ULP apart on rare values).
        sdx, sdy = x2 - x1, y2 - y1
        slen_sq = sdx * sdx + sdy * sdy
        d2 = np.minimum(
            np.minimum(_pt_edges_d2(x1, y1, ex1, ey1, dx, dy, len_sq),
                       _pt_edges_d2(x2, y2, ex1, ey1, dx, dy, len_sq)),
            np.minimum(
                _pt_edges_d2(ex1, ey1, np.float64(x1), np.float64(y1),
                             np.float64(sdx), np.float64(sdy), np.float64(slen_sq)),
                _pt_edges_d2(ex2, ey2, np.float64(x1), np.float64(y1),
                             np.float64(sdx), np.float64(sdy), np.float64(slen_sq))))
        m = d2.min()
        cand = np.nonzero(d2 <= m + 8 * np.spacing(m))[0]
        return min(_seg_seg_dist_coords(x1, y1, x2, y2,
                                        ex1[i], ey1[i], ex2[i], ey2[i])
                   for i in cand)
    best = float('inf')
    for ring in rings:
        n = len(ring)
        for i in range(n):
            ex1, ey1 = ring[i]
            ex2, ey2 = ring[(i + 1) % n]
            d = _seg_seg_dist_coords(x1, y1, x2, y2, ex1, ey1, ex2, ey2)
            if d < best:
                best = d
    return best


def _point_on_board(x: float, y: float, outer, cutouts) -> bool:
    """True if (x, y) is on copper-bearing board: inside AN outer outline and
    not inside any cutout. A point off-board / inside a cutout is a hard edge
    violation regardless of its distance to the nearest edge segment.

    ``outer`` may be one vertex ring or a LIST of outer rings (multi-outline
    boards, issue #304); on-board means inside ANY of them.
    """
    if outer:
        outers = [outer] if isinstance(outer[0], tuple) else outer
        if not any(_point_in_poly(x, y, o) for o in outers):
            return False
    for cut in cutouts:
        if _point_in_poly(x, y, cut):
            return False
    return True


# A point must be at least this far outside the Edge.Cuts outline (or inside a
# cutout) before routing treats it as unreachable and skips it (#291). Pads ON
# or grazing the outline (castellated / edge connectors) stay routable.
OFF_BOARD_TOLERANCE = 0.5


def make_off_board_test(board_info, tolerance: float = OFF_BOARD_TOLERANCE):
    """Return f(x, y) -> True when the point is clearly off the copper-bearing
    board: outside the Edge.Cuts outline (or inside a cutout) by more than
    `tolerance` mm, falling back to the board_bounds bbox when the parser found
    no usable outline. Returns None when the board has neither (no test
    possible).

    Routing pre-flights use this to treat off-board pads as unreachable (issue
    #291): the routable area stops at the board edge, so copper drawn toward an
    off-board pad -- or between two off-board pads, beyond the edge keep-out's
    blocked band -- can only end as board-edge DRC.
    """
    rings, outer, cutouts = board_edge_geometry(board_info)
    if rings:
        def test(x: float, y: float) -> bool:
            if _point_on_board(x, y, outer, cutouts):
                return False
            return _point_to_rings_distance(x, y, rings) > tolerance
        return test
    bounds = getattr(board_info, 'board_bounds', None)
    if bounds:
        min_x, min_y, max_x, max_y = bounds
        def test(x: float, y: float) -> bool:
            return (x < min_x - tolerance or x > max_x + tolerance or
                    y < min_y - tolerance or y > max_y + tolerance)
        return test
    return None


def check_segment_board_edge_poly(seg: Segment, rings, outer, cutouts,
                                   clearance: float,
                                   clearance_margin: float = 0.05
                                   ) -> Tuple[bool, float, str]:
    """Board-edge clearance for a track measured against the real Edge.Cuts."""
    required = clearance + seg.width / 2
    tolerance = _grade_tol(clearance, clearance_margin)
    # A track endpoint off-board / inside a cutout is a definite violation.
    for x, y in [(seg.start_x, seg.start_y), (seg.end_x, seg.end_y)]:
        if not _point_on_board(x, y, outer, cutouts):
            dist = _point_to_rings_distance(x, y, rings)
            return True, required + dist, "off-board"
    dist = _segment_to_rings_distance(seg.start_x, seg.start_y, seg.end_x, seg.end_y, rings)
    overlap = required - dist
    if overlap > tolerance:
        return True, overlap, "edge"
    return False, 0.0, ""


def check_via_board_edge_poly(via: Via, rings, outer, cutouts,
                              clearance: float,
                              clearance_margin: float = 0.05
                              ) -> Tuple[bool, float, str]:
    """Board-edge clearance for a via measured against the real Edge.Cuts."""
    required = clearance + via.size / 2
    tolerance = _grade_tol(clearance, clearance_margin)
    if not _point_on_board(via.x, via.y, outer, cutouts):
        dist = _point_to_rings_distance(via.x, via.y, rings)
        return True, required + dist, "off-board"
    dist = _point_to_rings_distance(via.x, via.y, rings)
    overlap = required - dist
    if overlap > tolerance:
        return True, overlap, "edge"
    return False, 0.0, ""


def check_pad_board_edge(pad: Pad, rings, outer, cutouts,
                         clearance: float, board_bounds,
                         clearance_margin: float = 0.05
                         ) -> Tuple[bool, float, str]:
    """Board-edge clearance for a pad (issue #236). Measures the pad copper edge
    (sampled perimeter, or the bbox-rectangle distance when no outline exists)
    to the real Edge.Cuts. Returns (has_violation, overlap_mm, edge)."""
    tolerance = _grade_tol(clearance, clearance_margin)
    if rings:
        best = float('inf')
        off_board = False
        for px, py in _pad_perimeter_points(pad):
            if not _point_on_board(px, py, outer, cutouts):
                off_board = True
            d = _point_to_rings_distance(px, py, rings)
            if d < best:
                best = d
        if off_board:
            return True, clearance + best, "off-board"
        overlap = clearance - best
        if overlap > tolerance:
            return True, overlap, "edge"
        return False, 0.0, ""

    # No usable outline -> bbox fallback, measured to the pad copper edge.
    if board_bounds is None:
        return False, 0.0, ""
    min_x, min_y, max_x, max_y = board_bounds
    best = float('inf')
    edge = ""
    for px, py in _pad_perimeter_points(pad):
        for d, name in ((px - min_x, "left"), (max_x - px, "right"),
                        (py - min_y, "bottom"), (max_y - py, "top")):
            if d < best:
                best = d
                edge = name
    overlap = clearance - best
    if overlap > tolerance:
        return True, overlap, edge
    return False, 0.0, ""


#: KiCad stores every size as an integer number of nanometres, so two sizes
#: closer than this are the same size. A width written at its floor parses
#: back a float rounding below it (tinytapeout_qfn: 31 `track-width` rows
#: reading "0.0889mm < min 0.0889mm (short 0.0000mm)"), which is not a
#: shortfall KiCad -- or a fab -- can see.
SIZE_EPS_MM = 1e-6


def check_track_width(seg: Segment, min_track_width: float,
                      size_margin: float = 0.0) -> Tuple[bool, float]:
    """Check if a segment is thinner than the minimum manufacturable track width.

    Args:
        seg: Segment to check
        min_track_width: Minimum allowed track width in mm
        size_margin: Absolute tolerance in mm; widths within this of the floor
            pass (never less than SIZE_EPS_MM, KiCad's one-nanometre unit)

    Returns:
        (is_too_thin, shortfall_mm)
    """
    shortfall = min_track_width - seg.width
    if shortfall > max(size_margin, SIZE_EPS_MM):
        return True, shortfall
    return False, 0.0


def check_via_size(via: Via, min_via_diameter: float, min_via_drill: float,
                   size_margin: float = 0.0) -> Tuple[bool, bool, float, float]:
    """Check if a via's outer diameter or drill is below the fab floor.

    Returns:
        (diameter_too_small, drill_too_small, dia_shortfall_mm, drill_shortfall_mm)
    """
    dia_short = min_via_diameter - via.size
    drill_short = min_via_drill - via.drill
    dia_bad = dia_short > max(size_margin, SIZE_EPS_MM)
    drill_bad = drill_short > max(size_margin, SIZE_EPS_MM)
    return dia_bad, drill_bad, dia_short, drill_short


def check_via_annular(via: Via, min_ring: float,
                      size_margin: float = 0.0) -> Tuple[bool, float]:
    """Check a via's annular ring, (size - drill) / 2, against ``min_ring``
    (#1433). A drill at or above the pad's size has no ring at all.

    Returns (ring_too_small, shortfall_mm).
    """
    if not via.size or not via.drill:
        return False, 0.0
    short = min_ring - (via.size - via.drill) / 2.0
    return short > max(size_margin, SIZE_EPS_MM), short


def write_debug_lines(pcb_file: str, violations: List[dict], clearance: float, layer: str = "User.7"):
    """Write debug lines to PCB file showing violation locations.

    Adds gr_line elements connecting closest points of violating segments.
    """
    import uuid

    # Read the PCB file
    with open(pcb_file, 'r', encoding='utf-8') as f:
        content = f.read()

    # Generate gr_line elements for segment-segment violations
    debug_lines = []
    print(f"\nDebug lines (center-to-center distance, required clearance = {clearance}mm):")
    for v in violations:
        if v['type'] in ('segment-segment', 'segment-segment-track-rule') \
                and 'closest_pt1' in v and v['closest_pt1']:
            pt1 = v['closest_pt1']
            pt2 = v['closest_pt2']
            dist = math.sqrt((pt2[0] - pt1[0])**2 + (pt2[1] - pt1[1])**2)
            # Track width is typically 0.1mm, so required center-to-center = 0.1 + clearance = 0.2mm
            required = 0.1 + clearance  # half-width + half-width + clearance = track_width + clearance
            violation_amt = required - dist
            print(f"  {v['net1']} <-> {v['net2']}: dist={dist:.4f}mm, required={required:.3f}mm, violation={violation_amt:.4f}mm")
            print(f"    from ({pt1[0]:.4f}, {pt1[1]:.4f}) to ({pt2[0]:.4f}, {pt2[1]:.4f})")

            line = f'''\t(gr_line
\t\t(start {pt1[0]:.6f} {pt1[1]:.6f})
\t\t(end {pt2[0]:.6f} {pt2[1]:.6f})
\t\t(stroke
\t\t\t(width 0.05)
\t\t\t(type solid)
\t\t)
\t\t(layer "{layer}")
\t\t(uuid "{uuid.uuid4()}")
\t)'''
            debug_lines.append(line)

    if not debug_lines:
        print(f"No debug lines to write")
        return

    # Insert before the final closing paren
    debug_text = '\n'.join(debug_lines)
    last_paren = content.rfind(')')
    new_content = content[:last_paren] + '\n' + debug_text + '\n' + content[last_paren:]

    with open(pcb_file, 'w', encoding='utf-8') as f:
        f.write(new_content)

    print(f"\nWrote {len(debug_lines)} debug line(s) to layer {layer}")


def _edge_phrase(edge: str) -> str:
    """Human-readable board-edge violation phrase from the edge label."""
    if edge == 'off-board':
        return "off the board / in a cutout"
    if edge in ('', 'edge'):
        return "too close to board edge"
    if edge == 'Margin':
        return "too close to a line on the Margin layer"
    return f"too close to {edge} board edge"  # bbox fallback: left/right/top/bottom


def rule_severity(pcb_file: str, key: str) -> Optional[str]:
    """The board's own DRC severity for rule `key` ('error' / 'warning' /
    'ignore') from the sibling .kicad_pro, or None when unset / no project.

    `edge_clearance_severity` reads through it. #1095's courtyard grade
    reads the same key in `legality.courtyard_severity_of`, which also needs
    the project's `kicad_routing_tools.saved_severities` and so opens the
    file itself."""
    import os as _os
    import json as _json
    pro = _os.path.splitext(pcb_file)[0] + '.kicad_pro'
    try:
        with open(pro, encoding='utf-8') as f:
            j = _json.load(f)
    except (OSError, ValueError):
        return None
    return (((j.get('board', {}) or {}).get('design_settings', {}) or {})
            .get('rule_severities', {}) or {}).get(key)


#: check_drc row type -> the KiCad DRC error key whose severity governs it
#: (#1626). A type missing here is a grade of this tool's own (a same-net
#: soft joint, a via in a paste opening, footprint graphic copper past or at
#: the outline -- #962 grades that whatever the edge severity) with no KiCad
#: counterpart, and keeps its count whatever the project says. A clearance-family row whose copper
#: TOUCHES on two real nets is `shorting_items` in KiCad, not `clearance`
#: (`severity_key`).
KICAD_SEVERITY_KEY = {
    'segment-segment': 'clearance', 'segment-segment-track-rule': 'clearance',
    'via-segment': 'clearance', 'via-via': 'clearance',
    'pad-segment': 'clearance', 'pad-via': 'clearance', 'pad-pad': 'clearance',
    'segment-crossing': 'tracks_crossing',
    'track-hole': 'hole_clearance', 'via-hole': 'hole_clearance',
    'pad-hole': 'hole_clearance', 'physical-hole': 'hole_clearance',
    'via-drill-hole': 'hole_to_hole', 'pad-drill-via-drill': 'hole_to_hole',
    'pad-drill-via-drill-same-net': 'hole_to_hole',
    'segment-board-edge': 'copper_edge_clearance',
    'via-board-edge': 'copper_edge_clearance',
    'pad-board-edge': 'copper_edge_clearance',
    'track-width': 'track_width', 'via-size': 'via_diameter',
    'via-drill-size': 'drill_out_of_range', 'via-annular': 'annular_width',
    'items-not-allowed': 'items_not_allowed', 'keepout': 'items_not_allowed',
    'length-out-of-range': 'length_out_of_range',
    'via-count-out-of-range': 'too_many_vias',
    'skew-out-of-range': 'skew_out_of_range',
    'diff-pair-uncoupled': 'diff_pair_uncoupled_length_too_long',
}
#: the clearance family: a contact between two real nets is a short
_CLEARANCE_FAMILY = frozenset(t for t, k in KICAD_SEVERITY_KEY.items()
                              if k == 'clearance')
#: older KiCad spells the project key of the drill-pair check differently
_SEVERITY_KEY_ALIASES = {'hole_to_hole': ('hole_to_hole', 'hole_near_hole')}


def project_rule_severities(pcb_file: str) -> Dict[str, str]:
    """The sibling .kicad_pro's whole ``rule_severities`` map ({} when there
    is none), read once for a run (#1626)."""
    import json as _json
    pro = os.path.splitext(pcb_file)[0] + '.kicad_pro' if pcb_file else ''
    try:
        with open(pro, encoding='utf-8') as f:
            j = _json.load(f)
    except (OSError, ValueError):
        return {}
    sev = (((j.get('board', {}) or {}).get('design_settings', {}) or {})
           .get('rule_severities', {}) or {})
    return {str(k): str(v) for k, v in sev.items() if isinstance(v, str)}


def severity_key(v: dict, clearance: float) -> Optional[str]:
    """The KiCad error key governing check_drc row `v` (#1626), or None for a
    grade KiCad has no counterpart for. Touching copper of two real nets in
    the clearance family is KiCad's `shorting_items`."""
    t = v.get('type')
    key = KICAD_SEVERITY_KEY.get(t)
    if t == 'via-drill-size' and v.get('via_type') == 'micro':
        return 'microvia_drill_out_of_range'     # #1844: KiCad's own key for it
    if key == 'clearance':
        req = v.get('required_mm')
        req = req if isinstance(req, (int, float)) else clearance
        ov = v.get('overlap_mm')
        nets = [v.get('net1'), v.get('net2')]
        if (isinstance(ov, (int, float)) and ov >= req - 1e-9
                and not v.get('no_net')
                and all(n and n != 'net_0' for n in nets)):
            return 'shorting_items'
    return key


def effective_severity(key: Optional[str], rule_severity: Optional[str],
                       project: Dict[str, str]) -> str:
    """KiCad's severity for one finding (#1626): a project `ignore` runs no
    such check at all (the DRC engine's error limit for the code is 0, so no
    rule can bring it back); otherwise the violating rule's own `(severity
    ...)` when it declares one; otherwise the project's; and 'error' when
    neither says anything, so nothing graded before goes quiet."""
    if key is None:
        return 'error'
    proj = None
    for k in _SEVERITY_KEY_ALIASES.get(key, (key,)):
        if k in project:
            proj = project[k]
            break
    if proj == 'ignore':
        return 'ignore'
    if rule_severity in ('error', 'warning', 'ignore'):
        return rule_severity
    return proj if proj in ('error', 'warning') else 'error'


def _severity_pass(pcb_file, pcb_data, violations, clearance, overrides,
                   chan, pair_base, layer_map, pad_copper, board_copper,
                   size_rules, graded_floors=None, courtyards=None):
    """Split `violations` by the severity KiCad gives each one (#1626):
    (counted, demoted to a warning, dropped as ignored). Each demoted or
    dropped row is stamped `kicad_severity` and `severity_source` (the rule,
    or the project key, that set it).

    A board's severity governs KiCad's own rules, not the physical fab
    floor: a spacing row whose gap is below the fab floor for its kind
    (copper clearance, hole to hole, copper to edge -- touching copper among
    them) keeps counting whatever the severity, and so does a size row below
    the fab floor's size. `graded_floors` is
    {type: the floor the row was graded at} for rows carrying no
    `required_mm`.

    The rule a row answers to is the one its value came from: a rule pass's
    own row names it; a track-rule row names its track rule; a clearance row
    is asked again of the same resolver that graded it
    (`PairRuleChannels.pair`: the class/type-scoped rule, the layer rule
    standing after it, the coupled-pair rule) unless a pad override set it,
    which no rule outranks; a size row is asked of the board's size rules,
    and graded at KiCad's severity only where KiCad itself reports it (a row
    only the fab floor makes is this tool's own grade and keeps counting,
    as does one below the fab floor whatever KiCad reports)."""
    project = project_rule_severities(pcb_file)
    if overrides:
        project = dict(project, **{str(k): str(v) for k, v in overrides.items()})
    rules = []
    layer_orders = {}
    dru = os.path.splitext(pcb_file)[0] + '.kicad_dru' if pcb_file else ''
    if dru and os.path.isfile(dru):
        try:
            from design_rules import parse_dru
            from kicad_dru import _parse_dru_full
            text = open(dru, encoding='utf-8').read()
            rules = parse_dru(text)[0]
            layer_orders = _parse_dru_full(text, board_copper)[4]
        except Exception:                                        # noqa: BLE001
            rules, layer_orders = [], {}
    rule_sev = {r.name: r.severity for r in rules if r.severity}
    if size_rules is not None and size_rules.profiles_graded:
        # #1936: copper off its tuning profile is reported at the severity the
        # project gives that, not at the one of a track's width
        from design_rules import TUNING_PROFILE_SEVERITY
        rule_sev.update({f"tuning profile '{n}'": project.get(TUNING_PROFILE_SEVERITY)
                         for n in size_rules.tuning_profiles})
    order_sev = {r.order: (r.name, r.severity) for r in rules if r.severity}
    relaxed = {k for k, s in project.items() if s in ('warning', 'ignore')}
    if not rule_sev and not relaxed:
        return violations, [], []
    by_name = {}
    for nid, n in pcb_data.nets.items():
        if n.name and n.name not in by_name:
            by_name[n.name] = nid
    pads = {}

    def _pad(ref):
        if not pads:
            for fp in pcb_data.footprints.values():
                for p in fp.pads:
                    pads.setdefault(f"{p.component_ref}.{p.pad_number}", p)
        return pads.get(ref)

    def _nid(name):
        if name in by_name:
            return by_name[name]
        if isinstance(name, str) and name.startswith('net_'):
            try:
                return int(name[4:])
            except ValueError:
                return None
        return None

    def _clearance_rule(v):
        t = v['type']
        if t == 'segment-segment-track-rule':
            return v.get('track_rule')
        if v.get('courtyard_rule'):
            return v['courtyard_rule']      # #1832: priced by position
        na, nb = _nid(v.get('net1')), _nid(v.get('net2'))
        if na is None or nb is None or chan is None:
            return None
        layer = v.get('layer')
        pa = _pad(v.get('pad_ref')) if t.startswith('pad-') else None
        pb = _pad(v.get('pad_ref2')) if t == 'pad-pad' else None
        if any((getattr(p, 'local_clearance', 0.0) or 0.0) > 0.0
               for p in (pa, pb) if p is not None):
            return None                          # an override: no rule binds
        kinds = {'segment-segment': ('track', 'track'),
                 'via-segment': ('via', 'track'), 'via-via': ('via', 'via'),
                 'pad-segment': ('pad', 'track'), 'pad-via': ('pad', 'via'),
                 'pad-pad': ('pad', 'pad')}.get(t)
        if kinds is None:
            return None

        def _side(kind, pad):
            if kind == 'pad':
                return ('pad', (getattr(pad, 'pad_type', None) or 'smd')
                        if pad is not None else 'smd',
                        pad_copper(pad) if pad is not None else board_copper)
            if kind == 'track':
                return ('track', None, (layer,) if layer else board_copper)
            return ('via', None, board_copper)
        ta, pta, la = _side(kinds[0], pa)
        tb, ptb, lb = _side(kinds[1], pb)
        _eff, src = chan.pair(pair_base(na, nb), layer_map, na, ta, pta, la,
                              nb, tb, ptb, lb, layer=layer)
        if not src:
            return None
        if src.startswith("rule '") and src.endswith("'"):
            return src[len("rule '"):-1]
        if src == 'layer rule':
            cand = ([layer] if layer else
                    [l for l in (set(la) & set(lb)) if l in layer_orders])
            got = {order_sev.get(layer_orders.get(l)) for l in cand}
            got.discard(None)
            if len(got) == 1:
                return next(iter(got))[0]
        return None

    # #1733: KiCad's binding clearance rule may be a `(severity ignore)` one,
    # which decides the pair and reports nothing (kicad-cli 10.0.6: alone, and
    # over an earlier error rule; an error rule after it wins back). No
    # clearance channel reads such a rule, so it is asked here, of the
    # resolver, three-valued: only a certain binding silences a row.
    _ign = {}
    if any(r.severity == 'ignore' and (r.constraints.get('clearance') or {}).get('min')
           is not None for r in rules):
        _ign['walk'] = None

    def _ignore_rule(v):
        if not _ign:
            return None
        kinds = _CLEARANCE_PAIR_TYPES.get(v['type'])
        if kinds is None:
            return None
        from design_rules import DesignRules, parse_condition_maybe, rule_may_match
        if _ign['walk'] is None:
            dr = size_rules
            if dr is None:
                try:
                    dr = DesignRules.from_project(pcb_data, pcb_file,
                                                  copper_layers=list(board_copper))
                except Exception:                                # noqa: BLE001
                    _ign.clear()
                    return None
            walk = []
            for r in dr.rules:
                if (r.constraints.get('clearance') or {}).get('min') is None:
                    continue
                known = not r.unsupported or str(r.unsupported).startswith(
                    ('condition', 'severity'))
                walk.append((r, parse_condition_maybe(r.condition_src) if known
                             else ('unknown',)))
            _ign['dr'], _ign['walk'] = dr, walk
            _ign['ctx'] = ('clearance', dr._net_name_set())
        dr = _ign['dr']
        na, nb = _nid(v.get('net1')), _nid(v.get('net2'))
        if na is None or nb is None:
            return None
        layer = v.get('layer')
        pa = _pad(v.get('pad_ref')) if kinds[0] == 'pad' else None
        pb = _pad(v.get('pad_ref2')) if kinds[1] == 'pad' else None
        if any((getattr(p, 'local_clearance', 0.0) or 0.0) > 0.0
               for p in (pa, pb) if p is not None):
            return None                          # an override: no rule binds
        if (kinds[0] == 'pad' and pa is None) or (kinds[1] == 'pad' and pb is None):
            return None
        a = dr.item_for_pad(pa, layer) if pa is not None else dr.item_for_net(na, kinds[0], layer)
        b = dr.item_for_pad(pb, layer) if pb is not None else dr.item_for_net(nb, kinds[1], layer)
        for r, ast in reversed(_ign['walk']):
            m = rule_may_match(r, ast, a, b, layer, dr.copper_layers, _ign['ctx'])
            if m is None:
                return None
            if m:
                return r.name if r.severity == 'ignore' else None
        return None

    _size_kinds = {'track-width': ('track_width', 'track', 'width'),
                   'via-size': ('via_diameter', 'via', 'size'),
                   'via-drill-size': ('hole_size', 'via', 'drill'),
                   'via-annular': ('annular_width', 'via', 'ring')}
    vias_at = {}

    def _size_rule(v):
        """(KiCad reports this row, the rule that set its minimum, or the last
        that binds it for a track above a maximum)."""
        kind, typ, field = _size_kinds[v['type']]
        if size_rules is None:
            return False, None
        nid = _nid(v.get('net1')) or 0
        layer = v.get('layer') if typ == 'track' else None
        item = size_rules.item_for_net(nid, typ, layer)
        if typ == 'via' and v.get('via_loc') and (
                courtyards is not None or v.get('via_type')):
            # #1805: a courtyard rule binds by where the via stands; #1844: a
            # micro via resolves at its own minimums
            if not vias_at:
                vias_at.update(((round(w.x, 6), round(w.y, 6)), w) for w in pcb_data.vias)
            w = vias_at.get((round(v['via_loc'][0], 6), round(v['via_loc'][1], 6)))
            if w is not None:
                item = size_rules.via_item(w, courtyards)
        elif courtyards is not None:
            # #1832: a courtyard rule binds by where the track stands
            if typ == 'track' and v.get('seg_loc') and isinstance(v.get('width'), (int, float)):
                from dataclasses import replace as _dc_replace
                item = _dc_replace(item, courtyards=courtyards.of_capsule(
                    *v['seg_loc'], v['width'] / 2.0))
        c = size_rules.resolve(kind, item, None, layer)
        val = v.get(field)
        if 'max_width' in v:
            rule = c.source[6:-1] if c.source.startswith('rule "') else c.source
            return c.max is not None and val > c.max + 1e-9, rule
        if c.kicad_min is None or not isinstance(val, (int, float)):
            return False, None
        return val < c.kicad_min - 1e-9, c.min_rule

    from fab_tiers import physical_fab_floor
    _fab = physical_fab_floor(len(board_copper) or 2, thickness=None)
    _fab_gap = {'clearance': _fab.get('clearance'),
                'shorting_items': _fab.get('clearance'),
                'tracks_crossing': _fab.get('clearance'),
                'hole_to_hole': _fab.get('hole_to_hole'),
                'copper_edge_clearance': _fab.get('board_edge')}
    floors = dict(graded_floors or {})
    # the size floors check_drc grades with (#1433: the ring the fab's
    # smallest via implies)
    _fab_size = {'track-width': _fab.get('track_width') or 0.0,
                 'via-size': _fab.get('via_diameter') or 0.0,
                 # #502: held to the board thickness's aspect-ratio floor
                 'via-drill-size': physical_fab_floor(
                     len(board_copper) or 2, thickness=getattr(getattr(
                         pcb_data, 'board_info', None), 'board_thickness', None)
                 ).get('via_drill') or 0.0,
                 'via-annular': max(0.0, ((_fab.get('via_diameter') or 0.0)
                                          - (_fab.get('via_drill') or 0.0)) / 2.0)}

    def _below_fab(v, key):
        f = _fab_gap.get(key)
        if f is None:
            return False
        if v['type'] in CONTACT_TYPES:
            return True                          # crossing copper: gap 0
        if key == 'hole_to_hole' and v.get('laser_drilled'):
            return False                         # #1848: a mechanical-drill floor
        ov = v.get('overlap_mm')
        req = v.get('required_mm')
        if not isinstance(req, (int, float)):
            req = floors.get(v['type'], clearance)
        if not isinstance(ov, (int, float)) or not isinstance(req, (int, float)):
            return False
        return req - ov < f - 1e-9

    kept, demoted, ignored = [], [], []
    for v in violations:
        key = severity_key(v, clearance)
        if key is None or _below_fab(v, key):
            kept.append(v)
            continue
        rule = v.get('rule') if v.get('severity') is not None else None
        rsev = v.get('severity')
        if v['type'] in _size_kinds:
            reports, rule = _size_rule(v)
            _val = v.get(_size_kinds[v['type']][2])
            # #1844: the fab floor's via sizes do not bind a laser-drilled
            # micro via (one joining two adjacent layers)
            _fab_binds = not (v.get('laser_drilled')
                              and v['type'] in ('via-size', 'via-drill-size'))
            if not reports or (_fab_binds and isinstance(_val, (int, float))
                               and _val < _fab_size[v['type']] - 1e-9):
                kept.append(v)                   # the fab floor's, not KiCad's
                continue
            rsev = rule_sev.get(rule)
        elif key in ('clearance', 'shorting_items') and rule_sev \
                and v['type'] in _CLEARANCE_FAMILY:
            # #1733: an ignore rule binding the pair decides it, though no
            # channel above prices it (they read no ignore rule)
            rule = _ignore_rule(v)
            if rule is None:
                rule = _clearance_rule(v) if key == 'clearance' else None
            rsev = rule_sev.get(rule)
        elif rsev is None and v.get('rule'):
            rsev = rule_sev.get(v['rule'])
            rule = v['rule']
        sev = effective_severity(key, rsev, project)
        if sev == 'error':
            kept.append(v)
            continue
        src = (f"rule '{rule}'" if rsev in ('warning', 'ignore')
               and sev == rsev and project.get(key) != 'ignore'
               else f"project rule_severities.{key}")
        row = dict(v, kicad_severity=sev, severity_source=src)
        if sev == 'warning':
            row['accepted'] = 'severity-warning'
            demoted.append(row)
        else:
            row['accepted'] = 'severity-ignore'
            ignored.append(row)
    return kept, demoted, ignored


def edge_clearance_severity(pcb_file: str) -> Optional[str]:
    """Return the board's ``copper_edge_clearance`` DRC severity from the sibling
    .kicad_pro ('error' / 'warning' / 'ignore'), or None when unset / no project.

    KiCad's DRC does NOT run a rule whose severity is 'ignore' -- not even
    ``kicad-cli pcb drc --severity-all`` (that flag surfaces every ENABLED
    severity, it does not re-enable a disabled rule). So a board whose author
    set copper_edge_clearance to 'ignore' (common on castellated / edge-connector
    / route-to-edge hobby boards -- e.g. nrfmicro) reports ZERO board-edge items
    from the KiCad oracle. check_drc reads the same setting and skips its
    board-edge check to match, instead of manufacturing phantom SEGMENT-BOARD-EDGE
    items the board's own DRC deliberately suppresses (#427)."""
    return rule_severity(pcb_file, 'copper_edge_clearance')


def _np_capsule_to_tracks(h1x, h1y, h2x, h2y,
                          sx1, sy1, sx2, sy2, dx, dy, safe_len2):
    """Vectorized min distance from a drill CAPSULE's axis ((h1),(h2)) to every
    track segment (arrays as built by the NPTH-slot edge check, #448); 0 for
    proper crossings (orientation sign test). Round drills pass a zero-length
    axis."""
    def _pts(hx, hy):
        t = np.clip(((hx - sx1) * dx + (hy - sy1) * dy) / safe_len2, 0.0, 1.0)
        return np.sqrt((hx - (sx1 + t * dx)) ** 2 + (hy - (sy1 + t * dy)) ** 2)
    dist = np.minimum(_pts(h1x, h1y), _pts(h2x, h2y))
    hdx, hdy = h2x - h1x, h2y - h1y
    hlen2 = hdx * hdx + hdy * hdy
    if hlen2 > 1e-12:
        for px, py in ((sx1, sy1), (sx2, sy2)):
            t2 = np.clip(((px - h1x) * hdx + (py - h1y) * hdy) / hlen2, 0.0, 1.0)
            dist = np.minimum(dist, np.sqrt((px - (h1x + t2 * hdx)) ** 2 +
                                            (py - (h1y + t2 * hdy)) ** 2))
        d1 = dx * (h1y - sy1) - dy * (h1x - sx1)
        d2 = dx * (h2y - sy1) - dy * (h2x - sx1)
        d3 = hdx * (sy1 - h1y) - hdy * (sx1 - h1x)
        d4 = hdx * (sy2 - h1y) - hdy * (sx2 - h1x)
        dist = np.where((d1 * d2 < 0) & (d3 * d4 < 0), 0.0, dist)
    return dist


def _violation_xy(v: dict) -> Optional[Tuple[float, float]]:
    """One representative board coordinate for a violation record. The record
    shapes vary by check; try the point-bearing keys, midpoint a 4-tuple."""
    for k in ('closest_pt1', 'cross_point', 'via_loc', 'pad_loc',
              'loc1', 'seg_loc', 'loc2'):
        p = v.get(k)
        if not p:
            continue
        try:
            if len(p) >= 4:
                return ((p[0] + p[2]) / 2.0, (p[1] + p[3]) / 2.0)
            if len(p) >= 2:
                return (float(p[0]), float(p[1]))
        except (TypeError, ValueError):
            continue
    return None


def render_violation_panels(pcb_file: str, violations: List[dict],
                            out_dir: str, size: int = 900,
                            margin_mm: float = 1.5, cluster_gap: float = 4.0,
                            max_panels: int = 8) -> List[str]:
    """Question-scoped crops of the violation clusters (run-6 image work).

    Nothing in the toolchain drew DRC positions before this: the numbers said
    "278 violations" and the picture that would show WHERE never existed, so
    run 5 re-derived every cluster from coordinates by hand. One panel per
    spatial cluster (greedy merge within ``cluster_gap`` mm), largest cluster
    first, each labeled with the count, the dominant types and the rect --
    the paired number rides in the caption, so the "no clearance from pixels"
    rule holds: the panel shows WHERE, the record says HOW MUCH.

    Returns the panel paths (also printed). Accepted (waived) records are
    skipped. Degrades to [] with a note if Pillow is unavailable.
    """
    pts = []
    for v in violations:
        if v.get('accepted'):
            continue
        xy = _violation_xy(v)
        if xy is not None:
            pts.append((xy[0], xy[1], v))
    if not pts:
        return []
    try:
        from route_render import (BoardRenderer, mm_ruler_overlay,
                                  ref_label_overlay)
        from kicad_parser import parse_kicad_pcb
    except Exception as e:
        print(f"  (--render skipped: {e})")
        return []
    # Greedy spatial clustering: a point joins the first cluster whose bbox it
    # sits within cluster_gap of; clusters are merged transitively enough for
    # a triage picture (this mirrors render_placement's focus-gap approach).
    clusters: List[dict] = []
    for x, y, v in sorted(pts, key=lambda p: (p[0], p[1])):
        home = None
        for c in clusters:
            if (c['x0'] - cluster_gap <= x <= c['x1'] + cluster_gap and
                    c['y0'] - cluster_gap <= y <= c['y1'] + cluster_gap):
                home = c
                break
        if home is None:
            home = {'x0': x, 'y0': y, 'x1': x, 'y1': y, 'items': []}
            clusters.append(home)
        home['x0'] = min(home['x0'], x); home['y0'] = min(home['y0'], y)
        home['x1'] = max(home['x1'], x); home['y1'] = max(home['y1'], y)
        home['items'].append((x, y, v))

    clusters.sort(key=lambda c: -len(c['items']))
    os.makedirs(out_dir, exist_ok=True)
    pcb = parse_kicad_pcb(pcb_file)
    dropped = sum(len(c['items']) for c in clusters[max_panels:])
    paths = []
    for i, c in enumerate(clusters[:max_panels]):
        view = (c['x0'] - margin_mm, c['y0'] - margin_mm,
                c['x1'] + margin_mm, c['y1'] + margin_mm)
        r = BoardRenderer(pcb, size=size, view=view)
        marker_pts = [(x, y) for x, y, _ in c['items']]

        def _marks(d, rr, _pts=marker_pts):
            rad = max(3.0, rr.tf.length(0.25))
            for mx, my in _pts:
                px, py = rr.tf.pt(mx, my)
                d.ellipse([px - rad, py - rad, px + rad, py + rad],
                          outline=(255, 60, 60), width=max(2, int(rad / 3)))
        from collections import Counter
        types = Counter(v.get('type', '?') for _, _, v in c['items'])
        top = ', '.join(f"{t} x{n}" for t, n in types.most_common(3))
        label = (f"drc {len(c['items'])}: {top} @"
                 f"({c['x0']:.1f},{c['y0']:.1f})-({c['x1']:.1f},{c['y1']:.1f})mm")
        out = os.path.join(out_dir, f"drc_cluster{i + 1}.png")
        # Ref labels + mm ruler make the panel matchable to the violation
        # records (which cite nets and coordinates): under the rings, above
        # the copper.
        r.frame(label=label,
                overlays=[ref_label_overlay(pcb), mm_ruler_overlay(),
                          _marks]).save(out)
        paths.append(out)
        print(f"  DRC render: {out} -- {label}")
    if dropped:
        print(f"  DRC render: {dropped} violation(s) in "
              f"{len(clusters) - max_panels} further cluster(s) NOT rendered "
              f"(--render caps at {max_panels} panels)")
    return paths


def _nm(v):
    return int(round(v * 1e6))


def _seg_geom(x1, y1, x2, y2):
    a, b = (_nm(x1), _nm(y1)), (_nm(x2), _nm(y2))
    return (a, b) if a <= b else (b, a)


def copper_keys(pcb_data):
    """The board's tracks and vias as exact keys, for telling the copper one
    step laid from the copper it was given: ({(layer, endpoints)},
    {via centre}), in integer nanometres (KiCad's own unit, so a file read
    back keys the same). Take it BEFORE the step runs; the engines append
    their own copper to the PCBData they are handed."""
    segs = {(s.layer,) + _seg_geom(s.start_x, s.start_y, s.end_x, s.end_y)
            for s in pcb_data.segments}
    vias = {(_nm(v.x), _nm(v.y)) for v in pcb_data.vias}
    return segs, vias


def _row_on_copper(row, segs, seg_geoms, vias):
    """Does a run_drc row name an item in the given copper? A row cites
    its items by location: `seg_loc` (and a 4-long `loc1`/`loc2`) is a
    track, on the row's `layer` when it carries one; `via_loc` (and a
    2-long `loc1`/`loc2`) is a via. A pad or a hole is never copper a
    step laid."""
    lay = row.get('layer')

    def _seg(loc):
        g = _seg_geom(*loc)
        return ((lay,) + g) in segs if lay else g in seg_geoms

    for k in ('seg_loc', 'loc1', 'loc2', 'via_loc'):
        loc = row.get(k)
        if not loc:
            continue
        if len(loc) == 4 and k != 'via_loc':
            if _seg(loc):
                return True
        elif len(loc) == 2 and k != 'seg_loc':
            if (_nm(loc[0]), _nm(loc[1])) in vias:
                return True
    return False


def fanout_drc_grazes(out_path, clearance, input_copper, net_classes=False,
                      deferred_refs=None):
    """A fanout step's `drc_grazes` (JSON_SUMMARY): the clearance rows of its
    WRITTEN board that copper THIS step laid takes part in, graded at
    `clearance`. `input_copper` is `copper_keys` of the board the step was
    given, so whatever the output has beyond it -- escapes, vias, plane drops,
    any post-pass's rewrite -- is the step's own.

    `deferred_refs` (#1560): the parts the clearance step that follows moves
    off fanout copper. Of `total`, the rows on a pad of one of them are
    `deferred_to_decap` (and those parts `deferred_parts`): bga_fanout lays
    copper on such a part on purpose and leaves it to that step, so they are
    told apart from a graze nothing later clears. Counted in `total` as
    before.

    `net_classes` also grades each pair at the written project's net classes
    (KiCad's max(clearance, class A, class B)), read as check_drc's own main
    reads them (#1529): qfn_fanout spaces its escape at the classes and keeps
    them, so a grade without them reported 0 on copper KiCad flagged.

    The fanouts used to count every violation on the output board, so each
    step re-reported every earlier step's grazes: on eis the U4 QFN fanout at
    0.2 reported 616, every one of them the three BGA fanouts' and none its
    own. The routing skill re-runs THIS fanout with a thinner track or a
    smaller via while a class is > 0, which can never clear another part's
    copper. The keys are unchanged, `scope` says what they count."""
    import io
    import contextlib
    pcb = parse_kicad_pcb(out_path)
    segs, vias = copper_keys(pcb)
    new_segs = segs - input_copper[0]
    new_vias = vias - input_copper[1]
    new_geoms = {k[1:] for k in new_segs}
    # (a row read below names one of these tracks or vias, so its net: no other net is graded. Copper
    # of no net at all stands in rows under the other item's net, and the whole board is graded)
    nets = {s.net_id for s in pcb.segments if (s.layer,) + _seg_geom(s.start_x, s.start_y, s.end_x, s.end_y) in new_segs} \
        | {v.net_id for v in pcb.vias if (_nm(v.x), _nm(v.y)) in new_vias}
    net_clearances = None
    if net_classes:
        from list_nets import net_clearance_map
        net_clearances = net_clearance_map(
            out_path, [n.name for n in pcb.nets.values()]) or None
    with contextlib.redirect_stdout(io.StringIO()):   # keep JSON_SUMMARY clean
        # check_sizes=False: graded at --clearance (#130); the #176 fab-width
        # floor is a separate concern and would change `total`'s meaning.
        # (via_in_paste=False: its rows are dropped below, and on a board of
        # many-sided paste openings the pass is most of the grade)
        rows = run_drc(out_path, clearance=clearance, quiet=True, max_print=0,
                       check_sizes=False, pcb_data=pcb,
                       net_clearances=net_clearances, via_in_paste=False,
                       net_ids=None if 0 in nets else nets) if nets else []
    # #962: via-in-paste rows (and their accepted protected/inherited twins)
    # are a fab-protection finding, not a clearance graze; a fanout's own
    # stamped via-in-pad would otherwise inflate `total`. #995: an accepted
    # footprint-own-copper contact is not a graze either.
    rows = [r for r in rows
            if r.get('type') not in ('via-in-paste', 'footprint-own-copper',
                                     'net-tie-order')
            and _row_on_copper(r, new_segs, new_geoms, new_vias)]
    by = {}
    for r in rows:
        by[r['type']] = by.get(r['type'], 0) + 1
    # #1566: two tracks of different nets crossing on one layer (a short) is
    # its own key, and `other` holds every row of a type with no key, so the
    # named keys add up to `total`.
    named = {'pad_via': 'pad-via', 'via_segment': 'via-segment',
             'pad_segment': 'pad-segment', 'segment_segment': 'segment-segment',
             'segment_crossing': 'segment-crossing'}
    out = {'scope': 'copper this step laid'}
    for key, typ in named.items():
        out[key] = by.get(typ, 0)
    out['other'] = len(rows) - sum(out[k] for k in named)
    out['total'] = len(rows)
    if deferred_refs is not None:
        parts = [str(r.get('pad_ref') or '').rsplit('.', 1)[0] for r in rows]
        parts = [p for p in parts if p in deferred_refs]
        out['deferred_to_decap'] = len(parts)
        out['deferred_parts'] = sorted(set(parts))
    return out


def run_drc(pcb_file: str, clearance: float = 0.1, net_patterns: Optional[List[str]] = None,
            debug_output: bool = False, quiet: bool = False,
            hole_to_hole_clearance: float = defaults.HOLE_TO_HOLE_CLEARANCE, board_edge_clearance: float = 0.0,
            hole_clearance: float = 0.0,
            clearance_margin: float = 0.05, max_print: int = 20,
            via_hole_clearance: Optional[float] = None,
            min_track_width: Optional[float] = None,
            min_via_diameter: Optional[float] = None,
            min_via_drill: Optional[float] = None,
            check_sizes: bool = True, size_margin: float = 0.0,
            check_pad_edge: bool = False, print_summary: bool = True,
            net_clearances: Optional[Dict[str, float]] = None,
            respect_edge_severity: bool = True,
            pcb_data: Optional[PCBData] = None,
            baseline=None,
            clearance_margin_mm: Optional[float] = None,
            severity_overrides: Optional[Dict[str, str]] = None,
            within_margin: Optional[dict] = None,
            not_graded: Optional[list] = None,
            pattern_accounting: Optional[dict] = None,
            via_in_paste: bool = True, net_ids=None):
    """Run DRC checks on the PCB file.

    Args:
        pcb_file: Path to the KiCad PCB file
        clearance: Minimum clearance in mm
        net_patterns: Optional list of net name patterns to focus on, in
                     route.py's `--nets` glob syntax (`net_queries.
                     matches_net_filter`: fnmatch wildcards, sheet-path aware,
                     '!' excludes). If provided, only checks involving at
                     least one matching net are reported. Each inclusion
                     pattern is accounted on its own (#1849): one naming no
                     net of the board is named on the console, since the
                     nets it was meant to select are not graded.
        debug_output: If True, write debug lines to User.7 layer showing violation locations
        quiet: If True, only print a summary line unless there are violations
        print_summary: With quiet=True, False prints NOTHING at all, OK or
            FAILED, listing included (#383, #1333): for an in-process caller
            that reports the returned violations itself.
        hole_to_hole_clearance: Minimum clearance between drill hole edges in mm
            (default: the fab floor, routing_defaults.HOLE_TO_HOLE_CLEARANCE)
        board_edge_clearance: Minimum clearance from board edge in mm (0 = use clearance)
        min_track_width: Minimum manufacturable track width in mm. None = derive the
            JLC fab floor from the board's copper-layer count (issue #176).
        min_via_diameter: Minimum via outer diameter in mm. None = fab floor.
        min_via_drill: Minimum via drill in mm. None = fab floor.
        check_sizes: If True, flag tracks/vias below the fab floor (track-width and
            via/hole size checks). These catch sub-fab copper that the clearance-only
            checks miss (a board's own min_track_width DRC rule can be lowered to match
            undersized copper, so it never trips -- the fab floor is the real limit).
        size_margin: Absolute tolerance in mm for the size checks; a width/diameter
            within this of the floor is not flagged (default 0 = exact floor).
        net_clearances: Optional {net_name: clearance_mm} from the board's
            netclasses (issue #326). Pair checks grade at
            max(clearance, class(net_a), class(net_b), pad overrides) --
            KiCad's per-pair resolution -- instead of the single global value.
        respect_edge_severity: When True (default), skip the board-edge check on
            boards whose sibling .kicad_pro sets copper_edge_clearance severity to
            'ignore' -- matching the KiCad oracle, which runs no board-edge check
            there (#427). Pass False to force the check regardless of the setting.
        clearance_margin_mm: An ABSOLUTE tolerance in mm for every clearance
            grade of this run (pairs, copper-to-hole, hole-to-hole, board edge),
            replacing ``clearance_margin``'s fraction (#1594).
            ``KICAD_DRC_EPSILON_MM`` (0.0005) grades as KiCad does on every
            class. None (default) = the fraction.
        severity_overrides: {KiCad error key: severity} laid over the
            project's ``rule_severities`` for this run (#1626), for a caller
            that grades a staged copy whose severities it changed
            (kicad_drc_compare stages every copper class at 'error'). The
            project's own severities -- and a .kicad_dru rule's own
            ``(severity ...)`` -- otherwise decide what is counted: a
            'warning' is listed under WARNINGS and accepted, an 'ignore' is
            dropped and counted on one line, as KiCad reports them.
        within_margin: A dict this run fills (#1803) with the copper pair
            clearance shortfalls it ACCEPTED that KiCad reports -- above
            ``KICAD_DRC_EPSILON_MM`` and at or under the run's tolerance:
            ``count``, and when it is not 0 ``max_mm`` and ``max_nets``. The
            grade, the return value and the exit status do not change; None
            (default) counts nothing.
        not_graded: A list this run appends one row to (#1831) for every
            `.kicad_dru` rule it names NOT GRADED, quiet or not: ``{'rule',
            'kind', 'reason'}``, plus ``nets`` where the pass knows which nets
            the rule may bind, and the rule's ``constraints`` for a `size` row,
            ``clearance_mm`` / ``condition`` for a `clearance` one. ``kind`` is
            the one the console line names. None (default) collects nothing.
        pattern_accounting: A dict this run fills (#1849) when NET_PATTERNS
            is given: ``patterns_matching_no_net`` (the inclusion patterns
            naming no net of the board, `net_queries.account_net_patterns`)
            and ``nets_selected`` (how many nets the patterns select). The
            CLI exits 2 on either a no-net pattern or 0 nets selected; the
            return value does not change. None (default) keeps nothing.
        via_in_paste: False skips the via-in-paste pass (#962) and the
            mask-opening one, their rows and their lines: for a caller that
            drops every such row, as `fanout_drc_grazes` does.
        net_ids: as `net_patterns`, the nets named by their ids: only checks
            involving at least one of them are made. None (default) = every net.
    """
    if within_margin is not None:
        # Set for this call only, as clearance_margin_mm below is.
        _kw = dict(locals())        # the parameters: nothing else is bound yet
        _kw.pop('within_margin')
        within_margin.setdefault('count', 0)
        _tok = _WITHIN_MARGIN.set(within_margin)
        try:
            return run_drc(**_kw)
        finally:
            _WITHIN_MARGIN.reset(_tok)
    if clearance_margin_mm is not None:
        # Set for this call (and the run_drc calls it makes) only, then
        # restored; the inner call inherits it.
        _kw = dict(locals())        # the parameters: nothing else is bound yet
        _kw.pop('clearance_margin_mm')
        _tok = _ABS_MARGIN_MM.set(float(clearance_margin_mm))
        try:
            return run_drc(**_kw)
        finally:
            _ABS_MARGIN_MM.reset(_tok)

    def _note_not_graded(kind, rule, reason, nets=None, **extra):
        """#1831: one NOT GRADED rule, for the caller's `not_graded` list (the
        --json document), printed or not."""
        if not_graded is None:
            return
        row = {'rule': rule, 'kind': kind, 'reason': str(reason) if reason else None}
        if nets is not None:
            row['nets'] = list(nets)
        row.update(extra)
        not_graded.append(row)
    # Board-edge clearance: the explicit/board value when set, else the fab
    # copper-to-edge floor (0.20, #439 -- the routers pin the edge up to it, so a
    # project-less final's copper is >=0.20 from the edge) or the copper clearance,
    # whichever is larger.
    # #441: pin the copper-to-edge grade floor to the fab minimum (fab_tiers
    # board_edge, the active fab tier's copper-to-edge floor) even when the
    # board/CLI declares a smaller one -- a board setting a sub-fab (or 0) edge
    # rule would otherwise grade clean while copper runs to the milled edge. A
    # declared rule ABOVE the fab floor (e.g. 0.5) is honored via max().
    from fix_kicad_drc_settings import fab_edge_floor
    _fab_edge = fab_edge_floor()
    effective_board_edge_clearance = (max(board_edge_clearance, _fab_edge)
                                      if board_edge_clearance > 0 else max(clearance, _fab_edge))
    if quiet and net_patterns:
        # Print a brief summary line in quiet mode
        print(f"Checking {', '.join(net_patterns)} for DRC...", end=" ", flush=True)
    elif not quiet:
        print(f"Loading {pcb_file}...")

    if pcb_data is None:
        # a caller that has the board parsed already (a probe grading its own
        # output, #622) hands it over; the file is the same board
        pcb_data = parse_kicad_pcb(pcb_file)
    # #337: unify copper-graphic nets by connectivity before pair checks
    _build_graphic_unification(pcb_data)

    if not quiet:
        print(f"Found {len(pcb_data.segments)} segments and {len(pcb_data.vias)} vias")

    # Pairwise required clearance, KiCad-style (issue #326): each item's own
    # clearance is its netclass value (net_clearances, name-keyed -> resolved
    # to ids here); pads additionally carry their local/footprint override in
    # pad.local_clearance (the parser resolves footprint inheritance). The
    # requirement for a pair is the MAX of the two items' values and the
    # global floor. All zero-cost when the board has neither netclasses nor
    # overrides: _pair_cl returns the global scalar unchanged.
    _ncl_by_id: Dict[int, float] = {}
    # A net class BELOW the grade clearance (the Default class's): KiCad grades
    # two nets at the larger of their OWN classes' values, so two nets of a
    # 0.09 mm class on a board whose Default class is 0.10 are legal at 0.09
    # (kicad-cli 10.0.8, measured). The Default class is the value of the nets
    # in it, not a floor under every pair. `_ncl_low` holds those nets; a
    # board with none grades exactly as before.
    _ncl_low: Dict[int, float] = {}
    # Only when the grade is the board's own (the Default class's value, or
    # Board Setup min_clearance above it): an explicit stricter --clearance
    # grades every pair at what was asked, as before.
    _default_cl = 0.0
    if net_clearances:
        try:
            from list_nets import read_design_rules as _rdr
            _default_cl = float(((_rdr(pcb_file).get('classes') or {})
                                 .get('Default') or {}).get('clearance') or 0.0)
            from design_rules import board_min_clearance_for as _bm0
            if clearance > max(_default_cl, _bm0(pcb_data, pcb_file)) + 1e-9:
                _default_cl = 0.0          # an explicit stricter grade
        except Exception:                                      # noqa: BLE001
            _default_cl = 0.0
    if net_clearances:
        for nid, net in pcb_data.nets.items():
            c = net_clearances.get(net.name, 0.0)
            if c > clearance:
                _ncl_by_id[nid] = c
            elif 0.0 < c < _default_cl - 1e-9 and c < clearance - 1e-9:
                _ncl_low[nid] = c

    # #498: per-layer clearance rules from the board's own sibling .kicad_dru,
    # auto-read exactly like netclasses. A rule REPLACES the net/class-resolved
    # pair value on its layer (KiCad precedence: custom rules outrank classes,
    # tightening or relaxing); a pad's local override stays above (KiCad gives
    # local overrides precedence over rules). The router routes to the same map
    # (kicad_dru.install_layer_clearances), so grading without it would
    # manufacture phantom flags on relaxed layers and miss real ones on
    # tightened layers.
    _board_copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    from kicad_dru import read_board_layer_clearances
    _lcl, _dru_notes = read_board_layer_clearances(pcb_file, _board_copper)
    if not quiet:
        for _n in _dru_notes:
            print(f"  .kicad_dru: {_n}")
        if _lcl:
            print("Per-layer clearance rules (.kicad_dru, #498): "
                  + ", ".join(f"{l}:{v:g}" for l, v in sorted(_lcl.items())))

    # Track-scoped clearance rules from the same .kicad_dru (#735). Grader-side
    # they are PAIR-EXACT (a rule binds a specific (a, b) pair, other_only
    # exempts member siblings), which is <= the router's per-obstacle-net
    # over-approximation -- so router output always grades clean. Applied at
    # the SEG-SEG site only (KiCad's Type=='track' binds tracks).
    from kicad_dru import (read_board_track_clearances, track_pair_clearance,
                           nets_coupled)
    _track_rules, _track_notes = read_board_track_clearances(pcb_file)
    _cls_of: Dict[int, set] = {}
    if _track_rules:
        try:
            from list_nets import net_class_memberships
            _cls_of = net_class_memberships(
                pcb_file, {nid: n.name for nid, n in pcb_data.nets.items()
                           if n.name})
        except Exception:
            _track_rules = []
    if not quiet and _track_rules:
        for _n in _track_notes:
            print(f"  .kicad_dru: {_n}")
        print("Track-to-track clearance rules (.kicad_dru): "
              + ", ".join(f"'{r.cls}':{r.clearance_mm:g}"
                          f"{'(other-only)' if r.other_only else ''}"
                          f"{'(partner exempt)' if r.except_coupled else ''}"
                          f"{f'({r.layer_clause})' if r.layer_clause else ''}"
                          for r in _track_rules))
    # #1295: a "keep pairs apart" rule exempts the two nets KiCad's
    # MatchDpSuffix couples, decided on the names (kicad_dru.nets_coupled).
    _track_names = ({nid: n.name for nid, n in pcb_data.nets.items()}
                    if any(r.except_coupled for r in _track_rules) else None)

    def _track_pair_cl(net_a: int, net_b: int, layer: str, types=_TRACK_TRACK):
        """Effective seg-seg clearance for the pair, plus the TrackRule
        that RAISED it (None when no track rule binds above the base value).
        The rule identity is what lets the violation record distinguish a
        structural, floor-governed rule pair from a physical graze.

        The binding predicate itself lives in `kicad_dru.track_pair_clearance`
        (#735) so the fanout-clearance connector gate resolves a track pair
        through THIS code rather than a second copy of it. Only the base value
        is this grader's own -- `_pair_cl` reads the netclass/layer state that
        exists nowhere else.

        The empty-list early-out stays HERE rather than inside the resolver:
        this runs per nearby seg-seg pair, and a board with no rules must not
        pay a call for it (the same zero-cost-when-undeclared property the
        netclass and override channels above have).

        ``types``: the two items' rule types, `_seg_rule_type` of each -- a
        copper graphic is a Graphic to KiCad, so a scoped rule reads it so
        and a track rule never binds it (#1931)."""
        eff = _pair_cl(net_a, net_b, layer=layer, types=types)
        if not _track_rules or not _track_track(types):
            return eff, None
        coupled = (_track_names is not None
                   and nets_coupled(_track_names.get(net_a), _track_names.get(net_b)))
        return track_pair_clearance(_track_rules, _cls_of.get(net_a, ()),
                                    _cls_of.get(net_b, ()), eff,
                                    coupled=coupled, layer=layer)

    from kicad_dru import apply_layer_rules

    def _stack_cl(eff: float) -> float:
        # Stack-spanning pairs (via-via): the barrels meet on every copper
        # layer -> max over the rules, same formula the router stamps with.
        return max([eff] + list(_lcl.values())) if _lcl else eff

    # One pad's copper layers, memoised per pad for this run (pads keep their
    # layers for the whole check, and the pad passes ask per pair). The entry
    # holds the pad itself, so its id cannot be reused while the memo lives.
    _pad_cu_memo: Dict[int, tuple] = {}

    def _pad_copper(pad):
        v = _pad_cu_memo.get(id(pad))
        if v is None:
            v = _pad_cu_memo[id(pad)] = (pad, pad_copper_layers(pad, _board_copper))
        return v[1]

    def _pair_base(net_a: int, net_b: int) -> float:
        if _ncl_low and net_a in _ncl_low and net_b in _ncl_low:
            # both nets' classes stand below the Default class's value
            # ... floored at Board Setup min_clearance, as KiCad floors
            # every class (#1210)
            return max(_ncl_low[net_a], _ncl_low[net_b], _board_min_clr)
        return clearance if not _ncl_by_id else \
            max(clearance, _ncl_by_id.get(net_a, 0.0), _ncl_by_id.get(net_b, 0.0))

    def _pair_rules(net_a: int, net_b: int, types=None):
        """(the pair's value before the layer rules, the layer rules that
        still replace it): the class value and every layer rule, or -- where
        a class/type-scoped rule binds the pair (#1491) -- that rule's value
        and only the layer rules LATER in the file, KiCad's last match, by the
        router's own resolver (kicad_dru.ScopedClearanceRules.resolve_pair,
        through PairRuleChannels.pair_rules)."""
        return _chan.pair_rules(_pair_base(net_a, net_b), _lcl, net_a, net_b,
                                types)[:2]

    def _pair_cl(net_a: int, net_b: int, layer: str = None, types=None) -> float:
        base, lm = _pair_rules(net_a, net_b, types)
        return apply_layer_rules(base, lm, layer=layer)

    # A pad / footprint clearance OVERRIDE replaces the class/rule value,
    # floored at rules.min_clearance (KiCad 10, measured by
    # tests/oracle/constraint_agreement.py) -- the same helper the router's
    # obstacle stamps use, so the two cannot drift.
    from design_rules import override_clearance as _override_clr, \
        board_min_clearance_for as _bm_for
    _board_min_clr = _bm_for(pcb_data, pcb_file)

    # #1293: a diff pair's P against its own N is graded at the .kicad_dru
    # coupled-pair rule (AB.isCoupledDiffPair()) wherever that rule is the one
    # KiCad applies -- resolved per item types, since a rule may scope itself
    # with A.Type == 'track', and at KiCad's value (no fab floor). #1542: the
    # same holds for KiCad's implicit "netclass '<class>' (diff pair)" rule, a
    # class whose diff_pair_gap is below its clearance (no .kicad_dru needed).
    # One dict test per pair on any other board.
    # #1491: the clearance rules scoped by net class or item type, graded
    # PAIR-EXACT through the router's own resolver (kicad_dru.
    # ScopedClearanceRules): the rule that binds a pair of items REPLACES its
    # class value, at KiCad's value (no fab floor); a layer rule replaces it in
    # turn only where it comes later in the file (`_pair_rules`), and a pad
    # override last.
    # #1575: both channels are ONE object, PairRuleChannels, which placement's
    # PadClearanceModel builds and prices pad pairs through too.
    _chan, _chan_errors = PairRuleChannels.for_board(pcb_data, pcb_file, _board_copper)
    _coupled_dr, _scoped = _chan.coupled_dr, _chan.scoped
    # a track's or a via's KiCad groups, which a scoped rule's memberOfGroup()
    # reads (kicad_parser.copper_groups_of): asked only where the board has a
    # group and a scoped rule to read it, so every other board prices its
    # pairs exactly as before
    from kicad_parser import copper_groups_of as _cg_of
    _grp_live = bool(getattr(pcb_data, 'copper_groups', None)) and _scoped is not None

    def _gt(types, item_a, item_b):
        if not _grp_live:
            return types
        return _grouped_types(types, _cg_of(pcb_data, item_a), _cg_of(pcb_data, item_b))
    if not quiet:
        if 'coupled' in _chan_errors:
            print(f"  .kicad_dru: coupled-pair rules not read ({_chan_errors['coupled']})")
        if _coupled_dr is not None and _coupled_dr.has_coupled_rules():
            print("Coupled-pair clearance rules (.kicad_dru, #1293): "
                  + ", ".join(sorted(r.name for r in _coupled_dr.rules
                                     if r.coupled and not r.unsupported)))
        if _coupled_dr is not None and _coupled_dr.has_pair_gap_classes():
            print("Net-class diff-pair gaps below the class clearance "
                  "grade a pair's P against its N at the gap (KiCad's "
                  "\"(diff pair)\" rule, #1542)")
        if 'scoped' in _chan_errors:
            print(f"  .kicad_dru: class/type-scoped clearance rules not read "
                  f"({_chan_errors['scoped']})")
        if _scoped is not None:
            print("Class/type-scoped clearance rules (.kicad_dru, #1491): "
                  + ", ".join(f"'{r.name}':{r.constraints['clearance']['min']:g}"
                              for r in _scoped.rules))
    # #1490: a clearance rule no channel above models (a NetClass-, Type- or
    # area-scoped condition) binds copper this grader prices at the class or
    # layer value -- KiCad enforces it, so it is NAMED, the clearance half of
    # #1390's size disclosure: board_score lists it ungraded and check_complete
    # reads INCOMPLETE rather than DONE.
    _unmodelled_clr = []
    if pcb_file:
        # #1690: KiCad says nothing of a rule file it refuses, so this does
        if not quiet:
            from design_rules import kicad_refusal_lines, read_board_kicad_refusals
            for _ln in kicad_refusal_lines(read_board_kicad_refusals(pcb_file)):
                print(f"  {_ln}")
        from kicad_dru import read_board_unmodelled_clearance_rules
        _graded_coupled = ({r.name for r in _coupled_dr.rules
                            if r.coupled and not r.unsupported}
                           if _coupled_dr is not None else set())
        _graded_scoped = set(_scoped.names) if _scoped is not None else set()
        _unmodelled_clr = [
            (_nm, _mm, _cond) for _nm, _mm, _cond
            in read_board_unmodelled_clearance_rules(pcb_file, _board_copper)
            if _nm not in _graded_coupled and _nm not in _graded_scoped]
    # #1805 / #1832: a rule whose only unread terms are courtyard predicates
    # binds by POSITION -- a via by its disc, a track by its capsule, a pad by
    # its copper against each part's drawn courtyard (`CourtyardIndex`). Its
    # via sizes, track widths and clearances are graded where each item
    # stands, so a clearance rule of that kind is not NOT GRADED.
    _cy_dr = _cy_idx = None
    _cy_clr: frozenset = frozenset()
    if pcb_file and os.path.isfile(os.path.splitext(pcb_file)[0] + '.kicad_dru'):
        try:
            from design_rules import DesignRules as _CyDR, COURTYARD_GRADED_KINDS
            _cy_dr = _CyDR.from_project(pcb_data, pcb_file, copper_layers=_board_copper)
            _cy_idx = _cy_dr.courtyard_index(pcb_data, pcb_file,
                                             kinds=COURTYARD_GRADED_KINDS)
        except Exception as _cye:                              # noqa: BLE001
            if not quiet:
                print(f"  .kicad_dru: courtyard-scoped rules not read by position ({_cye})")
            _cy_dr = _cy_idx = None
    if _cy_idx is not None:
        _cy_clr = frozenset(r.name for r in _cy_dr.rules
                            if r.courtyard_condition is not None
                            and (r.constraints.get('clearance') or {}).get('min') is not None)
        _unmodelled_clr = [row for row in _unmodelled_clr if row[0] not in _cy_clr]
        if _cy_clr and not quiet:
            print("Courtyard-scoped clearance rules (.kicad_dru, #1832), graded by where "
                  "each track, via and pad stands: "
                  + ", ".join(f"'{r.name}':{r.constraints['clearance']['min']:g}"
                              for r in _cy_dr.rules if r.name in _cy_clr))
    # #1843: a rule whose only unread terms are rule-area predicates binds by
    # position too -- each track, via and pad against the board's named rule
    # areas, on the layers the area is drawn on (`AreaIndex`). The items of
    # the channel above carry the areas they stand in, so it grades these
    # rules as it grades the courtyard ones.
    if _cy_dr is not None:
        try:
            _area_idx = _cy_dr.area_index(pcb_data)
        except Exception as _are:                              # noqa: BLE001
            if not quiet:
                print(f"  .kicad_dru: area-scoped rules not read by position ({_are})")
            _area_idx = None
        if _area_idx is not None:
            _area_clr = frozenset(
                r.name for r in _cy_dr.rules if r.area_scoped_condition is not None
                and (r.constraints.get('clearance') or {}).get('min') is not None)
            _cy_clr = _cy_clr | _area_clr
            _unmodelled_clr = [row for row in _unmodelled_clr if row[0] not in _area_clr]
            if _area_clr and not quiet:
                print("Area-scoped clearance rules (.kicad_dru, #1843), graded by where "
                      "each track, via and pad stands: "
                      + ", ".join(f"'{r.name}':{r.constraints['clearance']['min']:g}"
                                  for r in _cy_dr.rules if r.name in _area_clr))
    # #2071: a clearance rule bound to one part (`B.Reference == 'C12'`,
    # `B.memberOfFootprint('C12')`) is evaluable, and no channel above prices
    # one part: each pair is resolved pair-exact instead (`_cy_pair`), so the
    # rule's value stands wherever the resolver lands on it.
    if _cy_dr is not None:
        from design_rules import part_scoped_clearance_rule
        _part_clr = frozenset(r.name for r in _cy_dr.rules if part_scoped_clearance_rule(r))
        if _part_clr:
            _cy_clr = _cy_clr | _part_clr
            _unmodelled_clr = [row for row in _unmodelled_clr if row[0] not in _part_clr]
            if not quiet:
                print("Part-scoped clearance rules (.kicad_dru, #2071), graded pair by pair "
                      "on the named parts' pads: "
                      + ", ".join(f"'{r.name}':{r.constraints['clearance']['min']:g}"
                                  for r in _cy_dr.rules if r.name in _part_clr))
    # (a rule between two pads alone says nothing of a pair with a track or a
    # via in it, which is nearly every pair of a board: not asked, where every
    # rule here is one)
    from design_rules import binds_two_pads
    _cy_pads_alone = bool(_cy_clr) and all(binds_two_pads(r.condition) for r in _cy_dr.rules
                                           if r.name in _cy_clr)
    _cy_items: Dict[int, tuple] = {}

    def _cy_item(obj):
        """The RuleItem of a track, via or pad with its courtyards measured,
        memoised per object (the entry holds it, so its id stays unique)."""
        got = _cy_items.get(id(obj))
        if got is None:
            if isinstance(obj, Segment):
                it = _cy_dr.track_item(obj, _cy_idx)
            elif isinstance(obj, Via):
                it = _cy_dr.via_item(obj, _cy_idx)
            else:
                it = _cy_dr.pad_item(obj, _cy_idx)
            got = _cy_items[id(obj)] = (obj, it)
        return got[1]

    def _cy_pair(eff: float, obj_a, obj_b, layers):
        """(clearance, rule) for two items: ``eff``, the value the channels
        priced, or -- on the layers where a courtyard rule is the last
        matching clearance rule, as the resolver walks them in file order --
        that rule's value (KiCad's, no fab floor, as the scoped channel's),
        with the rule's name. Over several layers the largest value stands;
        a layer the rule does not win keeps ``eff``."""
        if not _cy_clr or _cy_pads_alone and not (isinstance(obj_a, Pad) and isinstance(obj_b, Pad)):
            return eff, None
        a, b = _cy_item(obj_a), _cy_item(obj_b)
        vals, rule, kept = [], None, False
        for layer in layers or (None,):
            c = _cy_dr.resolve('clearance', a, b, layer)
            if c.min_rule in _cy_clr and c.kicad_min is not None:
                vals.append(c.kicad_min)
                rule = c.min_rule
            else:
                kept = True
        if not vals:
            return eff, None
        return (max(vals + [eff]) if kept else max(vals)), rule

    def _cy_layers(a_layers, b_layers):
        shared = sorted(set(a_layers) & set(b_layers))
        return shared or sorted(a_layers)

    for _nm, _mm, _cond in _unmodelled_clr:
        _note_not_graded('clearance', _nm,
                         'its scope is not modelled here: the copper it binds is graded '
                         'at the class or layer value', clearance_mm=_mm, condition=_cond)
        if not quiet:
            print(f"  NOT GRADED (clearance): rule '{_nm}' (clearance {_mm:g}mm"
                  + (f", condition {_cond!r}" if _cond else '')
                  + "): its scope is not modelled here -- the copper it binds is "
                    "graded at the class or layer value; KiCad still enforces it")
    # A rule of a constraint kind no pass here grades, whatever its
    # condition: named, so it reaches the verdict the way every other
    # rule this checker does not grade does (#1490, #1813), and the
    # --json `not_graded` list (#1831).
    # A `hole_clearance` rule is graded by `hole_rule_grade`, the
    # copper-to-hole pass below, where the resolver reads its condition. One it
    # cannot read is named here, as the rules of a kind with no pass are.
    _hole_dr = None
    _hole_named: Set[str] = set()
    if _cy_dr is not None and any('hole_clearance' in r.constraints for r in _cy_dr.rules):
        _hole_dr = _cy_dr
        # a rule scoped by a rule area the board draws binds by where each
        # item stands (`HoleRuleBinder`, the rule areas measured above)
        _hole_by_area = {r.name for r in _hole_dr.rules
                         if 'hole_clearance' in r.constraints
                         and r.area_scoped_condition is not None
                         and getattr(_hole_dr, '_area_index', None) is not None}
        _hole_graded = [r for r in _hole_dr.rules if 'hole_clearance' in r.constraints
                        and r.unsupported is None]
        if _hole_graded and not quiet:
            print("Hole-clearance rules (.kicad_dru), graded hole to copper: "
                  + ", ".join(f"'{r.name}':{(r.constraints['hole_clearance'].get('min') or 0):g}"
                              for r in _hole_graded))
        if _hole_by_area and not quiet:
            print("Area-scoped hole-clearance rules (.kicad_dru), graded by where each "
                  "hole and copper item stands: "
                  + ", ".join(f"'{r.name}':{(r.constraints['hole_clearance'].get('min') or 0):g}"
                              for r in _hole_dr.rules if r.name in _hole_by_area))
        for r in _hole_dr.rules:
            if ('hole_clearance' not in r.constraints or r.unsupported is None
                    or r.name in _hole_by_area
                    or r.severity in ('warning', 'ignore')):
                continue
            _hole_named.add(r.name)
            _note_not_graded('hole_clearance', r.name, r.unsupported)
            if not quiet:
                print(f"  NOT GRADED (hole_clearance): rule '{r.name}' ({r.unsupported})"
                      f" -- the copper and holes it binds are not graded here; "
                      f"KiCad still enforces it")
    if pcb_file:
        from kicad_dru import read_board_ungraded_kind_rules, UNGRADED_KINDS
        # the hole_clearance rules too when the resolver did not load
        for _nm, _kind in read_board_ungraded_kind_rules(
                pcb_file, UNGRADED_KINDS | ({'hole_clearance'} if _hole_dr is None
                                            else set())):
            _note_not_graded(_kind, _nm,
                             'check_drc has no grade for this constraint: '
                             'the items it binds are not graded here')
            if not quiet:
                print(f"  NOT GRADED ({_kind}): rule '{_nm}' (check_drc has no "
                      f"grade for this constraint) -- the items it binds are "
                      f"not graded here; KiCad still enforces it")
    _coupled_cl = _chan.coupled
    # A pad's copper layers are what the pair is judged on wherever a layer
    # map can reach it: the #498 layer rules, a coupled rule, and a scoped
    # rule with a (layer ...) clause (#1897), which joins the pair's map even
    # on a board with no layer rule of its own.
    _chan_layers = (bool(_lcl) or _coupled_dr is not None
                    or bool(getattr(_chan.scoped, 'layered_layers', None)))

    def _pad_pair_cl(pad, other_net: int, layer: str = None, other_pad=None,
                     other_type: str = None, other=None, want_rule: bool = False):
        """The pair's clearance; with ``want_rule``, (clearance, the
        courtyard rule that set it or None). ``other`` is the track or via
        the pad is measured against, for a courtyard rule (#1832)."""
        _ot = (other_type or ('pad' if other_pad is not None else None))
        # Pad-vs-via / pad-vs-pad meet on their SHARED copper layers; TH
        # geometry is identical on every layer, so the max over shared layers
        # is the exact requirement (pads_shared_layer_clearance, which
        # placement/legality.py resolves too -- #697). No rules: expand nothing.
        _need = layer is None and _chan_layers
        eff, _src = _chan.pair(
            _pair_base(pad.net_id, other_net), _lcl,
            pad.net_id, 'pad', getattr(pad, 'pad_type', None) or 'smd',
            _pad_copper(pad) if _need else None,
            other_net, _ot,
            (getattr(other_pad, 'pad_type', None) or 'smd') if _ot == 'pad' else None,
            _pad_copper(other_pad) if (_need and other_pad is not None) else None,
            layer=layer,
            groups_b=(_cg_of(pcb_data, other) if _grp_live and other is not None
                      and other_pad is None else frozenset()))
        _cyr = None
        _o = other_pad if other_pad is not None else other
        if _cy_clr and _o is not None and (other_pad is not None or not _cy_pads_alone):
            if layer is not None:
                _ls = (layer,)
            elif isinstance(_o, Via):
                _ls = _cy_layers(_pad_copper(pad), via_copper_layers(_o, _board_copper))
            else:
                _ls = _cy_layers(_pad_copper(pad), _pad_copper(_o))
            eff, _cyr = _cy_pair(eff, pad, _o, _ls)
        if _cyr is not None and any((getattr(p, 'local_clearance', 0.0) or 0.0) > 0.0
                                    for p in (pad, other_pad) if p is not None):
            _cyr = None                 # a pad override outranks every rule
        v = _override_clr(eff, _board_min_clr, pad, other_pad)
        return (v, _cyr) if want_rule else v

    def _mark_required(v: dict, eff: float) -> dict:
        # Attribute above-global requirements (local override / netclass) in
        # the violation record, mirroring KiCad's "pad clearance X mm" wording.
        if eff > clearance + 1e-9:
            v['required_mm'] = eff
        return v

    def _mark_rule(v: dict, eff: float, cy_rule) -> dict:
        """`_mark_required`, and for a pair a courtyard rule priced (#1832)
        the rule and its value, below the run's clearance too: what the row
        was graded at, and the rule its severity is KiCad's for."""
        v = _mark_required(v, eff)
        if cy_rule:
            v['required_mm'] = eff
            v['courtyard_rule'] = cy_rule
            # the rule's name on the row's console line, as KiCad names it
            v['required_source'] = f"rule '{cy_rule}'"
        return v

    # Resolve the fab-floor minimums for the track-width / via-size checks. Default
    # to the JLC manufacturing floor for the board's copper-layer count (issue #176).
    _size_rules = None
    _courtyards = None
    if check_sizes:
        copper_layers =getattr(pcb_data.board_info, 'copper_layers', None) or []
        copper_count = len(copper_layers) if copper_layers else 2
        # #857/#530: the PHYSICAL fab floor (the override file, else the
        # advanced rung: 0.25 dia / 0.15 drill on 4+ layers), not the selected
        # tier's: the tier bounds what the router may descend to on its own,
        # while an explicit --via-size 0.3 is accepted as asked, so grading at
        # the tier would flag every via the operator requested. The board's own
        # minimums (below) are what KiCad grades. Only `--fab-overrides` moves
        # this floor; physical_fab_floor ignores the tier, so `--fab-tier`
        # changes nothing here.
        from fab_tiers import physical_fab_floor, aspect_ratio_for_drill
        # #502: a through via's drill is held to the board thickness's
        # aspect-ratio floor; a via drilled through less of the board is not
        # (the drill alone: the diameter and ring floors stay the fab's)
        _thick = getattr(pcb_data.board_info, 'board_thickness', None)
        fab = physical_fab_floor(copper_count, thickness=None)
        _drill_flat = fab['via_drill']
        fab = dict(fab, via_drill=physical_fab_floor(copper_count, thickness=_thick)['via_drill'])
        _aspect = (aspect_ratio_for_drill(_drill_flat, copper_count)
                   if fab['via_drill'] > _drill_flat + 1e-9 else None)
        eff_min_track = min_track_width if min_track_width is not None else fab['track_width']
        eff_min_via_dia = min_via_diameter if min_via_diameter is not None else fab['via_diameter']
        eff_min_via_drill = min_via_drill if min_via_drill is not None else fab['via_drill']
        # #1433: the annular ring the floor's smallest via implies -- the same
        # number route.py's enforce_fab_floors pins an explicit via up to.
        # Diameter and drill pass one at a time, so without this a via whose
        # drill is wider than its pad graded clean.
        eff_min_via_ring = max(0.0, (fab['via_diameter'] - _drill_flat) / 2.0)
        # #530: the board's OWN size minimums -- Board Setup rules.min_* and
        # every .kicad_dru track_width / via_diameter / hole_size rule, resolved
        # per net and layer in KiCad's order, raised to the fab floor -- are
        # what KiCad grades. An explicit --min-* flag still overrides.
        _size_rules = None
        try:
            from design_rules import DesignRules as _DR
            from design_rules import SIZE_KINDS as _SZK
            from design_rules import VIA_SIZE_KINDS
            _CY_SIZE = VIA_SIZE_KINDS + ('track_width',)
            _size_rules = _DR.from_project(pcb_data, pcb_file, fab_floor=fab,
                                           copper_layers=copper_layers)
            # #1844: a micro via is graded at KiCad's micro via minimums even
            # on a board that declares none (its drill at KiCad's 0.1 mm)
            if not (_size_rules.board_min or _size_rules.rules or _size_rules.class_profiles
                    or any(getattr(v, 'via_type', None) == 'micro' for v in pcb_data.vias)):
                _size_rules = None
        except Exception as _dre:                              # noqa: BLE001
            if not quiet:
                print(f"  (design-rule size floors unavailable: {_dre})")
            _size_rules = None
        # #1805: a via-size rule bound by a courtyard term is resolved by
        # where each via stands (its disc against the part's courtyard), and
        # #1832 a track_width rule by where each track stands (its capsule)
        _courtyards = _cy_idx if _size_rules is not None else None
        # #1843: and a track_width rule bound by a rule area the same way
        _size_areas = None
        if _size_rules is not None:
            try:
                _size_areas = _size_rules.area_index(pcb_data)
            except Exception:                                  # noqa: BLE001
                _size_areas = None

        def _track_floor(seg):
            if min_track_width is not None or _size_rules is None:
                return eff_min_track
            v = _size_rules.resolve('track_width', _size_rules.track_item(seg, _courtyards),
                                    None, seg.layer).min
            return v if v is not None else eff_min_track

        def _track_ceiling(seg):
            """The widest track a rule allows there, None for no limit: a
            .kicad_dru maximum, or a tuning profile KiCad grades (#1936)."""
            if _size_rules is None:
                return None
            return _size_rules.resolve('track_width', _size_rules.track_item(seg, _courtyards),
                                       None, seg.layer).max

        def _via_ring_floor(via):
            """#1490: the annular ring KiCad requires of this via -- Board
            Setup's min_via_annular_width and every .kicad_dru annular_width
            rule binding it (NetClass, Type, ... resolved per net, #530) --
            never below the fab floor's ring (#1433)."""
            if _size_rules is None:
                return eff_min_via_ring
            # KiCad's own value, before this tool's fab-profile raise: the
            # profile's `annular` term is enforced by no routing step, and the
            # fab half is the ring the floor's smallest via implies (#1433)
            c = _size_rules.resolve('annular_width', _size_rules.via_item(via, _courtyards),
                                    None, None)
            v = c.kicad_min if c.fab_bound else c.min
            return max(eff_min_via_ring, v) if v is not None else eff_min_via_ring

        def _via_floors(via):
            d, h = _via_size_floors(via)
            if (_aspect and min_via_drill is None
                    and getattr(via, 'via_type', 'through') != 'through'
                    and not (_size_rules is not None
                             and _size_rules.via_laser_drilled(via))):
                if _size_rules is None:
                    h = _drill_flat
                else:
                    c = _size_rules.resolve('hole_size', _size_rules.via_item(
                        via, _courtyards), None, None)
                    h = max(_drill_flat, (c.kicad_min if c.fab_bound else c.min) or 0.0)
            return d, h

        def _via_size_floors(via):
            if _size_rules is None:
                return eff_min_via_dia, eff_min_via_drill
            _vi = _size_rules.via_item(via, _courtyards)
            # #1844: a micro via is graded at the board's micro via minimums;
            # the fab floor's via numbers are for a mechanical drill, so they
            # bind every via but a laser-drilled one (two adjacent layers)
            _laser = _size_rules.via_laser_drilled(via)
            d = (eff_min_via_dia if min_via_diameter is not None
                 else (_size_rules.resolve('via_diameter', _vi, None, None).min
                       or (0.0 if _laser else eff_min_via_dia)))
            h = (eff_min_via_drill if min_via_drill is not None
                 else (_size_rules.resolve('hole_size', _vi, None, None).min
                       or (0.0 if _laser else eff_min_via_drill)))
            return d, h
        if not quiet:
            print(f"Size floors ({copper_count}-layer fab): track >= {eff_min_track}mm, "
                  f"via dia >= {eff_min_via_dia}mm, via drill >= {eff_min_via_drill}mm"
                  + ("; per-net board/rule minimums applied (#530)" if _size_rules else "")
                  + (f"; through-via drill held to {_aspect:g}:1 on this {_thick:g} mm "
                     f"board (#502)" if _aspect else ""))
            _n_micro = sum(1 for v in pcb_data.vias
                           if getattr(v, 'via_type', None) == 'micro')
            if _size_rules is not None and _n_micro:
                _n_mech = _n_micro - sum(1 for v in pcb_data.vias
                                         if _size_rules.via_laser_drilled(v))
                print("  micro vias: graded at the board's micro via minimums "
                      "(Board Setup drill, net class diameter, .kicad_dru rules), "
                      "not the fab floor's mechanical via sizes"
                      + (f"; {_n_mech} typed micro but spanning more than two "
                         f"adjacent layers keep the fab floor (a mechanical drill)"
                         if _n_mech else ""))
            from fab_tiers import aspect_inert_warning
            if aspect_inert_warning(_thick):
                print(f"WARNING: {aspect_inert_warning(_thick)}")
        # #1390: a .kicad_dru size rule whose condition is not modelled
        # (A.insideCourtyard(), ...) binds copper the minimums above
        # know nothing about, and used to vanish: the clearance half got
        # a note, the track_width half none, and KiCad's own DRC then
        # reported errors this grader called clean.
        if _size_rules is not None:
            for _r in _size_rules.rules:
                if _r.unsupported and not _r.honoured:
                    _sk = sorted(k for k in _r.constraints if k in _SZK
                                 and not (_courtyards and _r.courtyard_condition
                                          and k in _CY_SIZE)
                                 and not (_size_areas is not None and k == 'track_width'
                                          and _r.area_scoped_condition is not None))
                    if _sk:
                        _note_not_graded('size', _r.name, _r.unsupported, constraints=_sk)
                        if not quiet:
                            print(f"  NOT GRADED (size): rule '{_r.name}' "
                                  f"({', '.join(_sk)}): {_r.unsupported} -- "
                                  f"the copper it binds is not graded here; "
                                  f"KiCad still enforces it")

    # Helper to check if a net_id matches the filter patterns. #1849: the
    # shared matcher, the one account_net_patterns counts with, so a pattern
    # it calls matched selects nets here too (plain fnmatch read 'GND' as
    # naming no net of a board whose net is '/GND' and graded nothing).
    from net_queries import matches_net_filter as _mnf
    def net_matches_filter(net_id: int) -> bool:
        if net_patterns is None:
            return True  # No filter, include all
        net_info = pcb_data.nets.get(net_id, None)
        if net_info is None:
            return False
        return _mnf(net_info.name, net_patterns)

    if net_patterns and not quiet:
        print(f"Filtering to nets matching: {net_patterns}")

    # Copper layers for pad layer expansion and the per-layer pad/via passes.
    # Use the BOARD's copper layers, not the layers segments happen to sit on:
    # a via can overlap a pad on a layer that carries no tracks yet (e.g. a
    # fanout via ring vs a B.Cu test pad before anything routes on B.Cu), and
    # the segment-derived list silently skipped that layer's checks (#253).
    routing_layers = [l for l in (pcb_data.board_info.copper_layers or [])
                      if l.endswith('.Cu')]
    if not routing_layers:
        # sorted(), NOT list(set(...)): layer names are STRINGS and CPython
        # randomizes string hashing per process, so the fallback order varied
        # run to run (observed: ['B.Cu','F.Cu','In2.Cu','In1.Cu'] vs
        # ['In1.Cu','In2.Cu','B.Cu','F.Cu'] in two runs of the same chain).
        # This list keys _EXPAND_CACHE and drives the per-layer pad/via passes,
        # so a varying order makes DRC results order-dependent.
        routing_layers = sorted(set(seg.layer for seg in pcb_data.segments
                                    if seg.layer.endswith('.Cu')))
    if not routing_layers:
        routing_layers = ['F.Cu', 'B.Cu']  # Fallback

    # Build spatial index for fast proximity queries
    if not quiet:
        print("Building spatial index...")
    # #1838: the cell outgrows the largest pair reach, so the one-cell
    # neighbourhood each query reads finds every pair (SpatialIndex)
    _max_clr = max([clearance, _board_min_clr or 0.0] + list(_ncl_by_id.values())
                   + list((_lcl or {}).values())
                   + [getattr(pd, 'local_clearance', 0.0) or 0.0
                      for fp in pcb_data.footprints.values() for pd in fp.pads])
    _dru_path = os.path.splitext(pcb_file)[0] + '.kicad_dru' if pcb_file else ''
    if _dru_path and os.path.isfile(_dru_path):
        try:
            from design_rules import parse_dru as _pd
            with open(_dru_path, encoding='utf-8') as _fh:
                for _r in _pd(_fh.read())[0]:
                    _v = (_r.constraints.get('clearance') or {}).get('min')
                    if isinstance(_v, (int, float)):
                        _max_clr = max(_max_clr, float(_v))
        except Exception:                                      # noqa: BLE001
            pass
    _reach_in = (_max_clr, max([s.width or 0.0 for s in pcb_data.segments] or [0.0]),
                 max([v.size or 0.0 for v in pcb_data.vias] or [0.0]))
    spatial_idx = SpatialIndex(cell_size=SpatialIndex.reach_cell_size(*_reach_in),
                               reach=SpatialIndex.pair_reach(*_reach_in))

    # Add all segments to spatial index
    for seg in pcb_data.segments:
        spatial_idx.add_segment(seg, seg.net_id)

    # Add all vias to spatial index
    for via in pcb_data.vias:
        spatial_idx.add_via(via, via.net_id)

    # Add all pads to spatial index
    pads_by_net = pcb_data.pads_by_net
    for net_id, pads in pads_by_net.items():
        for pad in pads:
            expanded_layers = _expand_cu(pad.layers, routing_layers)
            spatial_idx.add_pad(pad, net_id, expanded_layers)

    # Group vias by net (still needed for some checks)
    vias_by_net = {}
    for via in pcb_data.vias:
        if via.net_id not in vias_by_net:
            vias_by_net[via.net_id] = []
        vias_by_net[via.net_id].append(via)

    violations = []
    _accepted_edge = []  # pad-covered edge items: published (not counted) for kicad_drc_compare

    # Pre-compute matching nets for filtering
    _scope_note = None      # #1849: why the --nets scope grades less than asked
    if net_patterns:
        matching_net_ids = set(net_id for net_id in pcb_data.nets.keys() if net_matches_filter(net_id))
        if not quiet:
            print(f"Filtering to {len(matching_net_ids)} matching nets")
        # #1849: each pattern on its own -- a mistyped or stale one selects
        # nothing, and nothing selected used to read NO DRC VIOLATIONS FOUND
        from net_queries import account_net_patterns, no_net_patterns_note
        _no_net = account_net_patterns(net_patterns, pcb_data)[0]
        if pattern_accounting is not None:
            pattern_accounting['patterns_matching_no_net'] = list(_no_net)
            pattern_accounting['nets_selected'] = len(matching_net_ids)
        if _no_net:
            _scope_note = (no_net_patterns_note(_no_net, '--nets')
                           + (" -- no net is graded" if not matching_net_ids else
                              " -- the grade covers only the nets the other "
                              "patterns name"))
        elif not matching_net_ids:
            _scope_note = (f"--nets {net_patterns} selects no net of the board "
                           f"-- no net is graded")
        if _scope_note and not quiet:
            print(f"NOTE: {_scope_note}")
    else:
        matching_net_ids = None if net_ids is None else set(net_ids)

    # Check segment-to-segment violations using spatial index
    if not quiet:
        print("\nChecking segment-to-segment clearances...")

    checked_pairs = set()  # Track checked segment pairs to avoid duplicates
    crossings_seen = set()
    _per_item_ss = {}
    for seg1 in pcb_data.segments:
        net1 = seg1.net_id
        net1_matches = matching_net_ids is None or net1 in matching_net_ids

        # Get nearby segments from spatial index (same layer only)
        for seg2, net2 in spatial_idx.get_nearby_segments(seg1):
            if net1 == net2:
                continue  # Same net
            if seg1 is seg2:
                continue  # Same segment

            # Skip if neither net matches filter
            net2_matches = matching_net_ids is None or net2 in matching_net_ids
            if not net1_matches and not net2_matches:
                continue

            # Avoid checking same pair twice
            pair_key = (min(id(seg1), id(seg2)), max(id(seg1), id(seg2)))
            if pair_key in checked_pairs:
                continue
            checked_pairs.add(pair_key)

            _types = _gt(_seg_pair_types(seg1, seg2), seg1, seg2)
            _eff, _trule = _track_pair_cl(net1, net2, layer=seg1.layer, types=_types)
            _cv = _coupled_cl(net1, net2, 'track', 'track', (seg1.layer,))
            if _cv is not None:
                _eff, _trule = _cv, None
            _eff, _cyr = _cy_pair(_eff, seg1, seg2, (seg1.layer,))
            if _cyr is not None:
                _trule = None
            has_violation, overlap, pt1, pt2 = check_segment_overlap(seg1, seg2, _eff, clearance_margin)
            if (not has_violation and overlap > 0.0     # #1803: accepted, counted
                    and not _graphic_pair_is_same_net(seg1, seg2, net1, net2)):
                _note_within_margin(pcb_data, net1, net2, overlap)
            if has_violation and _graphic_pair_is_same_net(seg1, seg2, net1, net2):
                has_violation = False
                # #995: published, not counted. A crossing always lands here
                # first, so the crossing waiver below needs no row of its own.
                _own = _footprint_own_copper_owner(seg1, seg2, net1, net2)
                if _own:
                    _accepted_edge.append(_footprint_own_copper_row(
                        pcb_data, _own,
                        net2 if getattr(seg1, 'graphic', False) else net1,
                        seg1.layer, _eff - overlap, pt1))
            if has_violation and _FORCED_WINDOWS:
                # a track on a pad its part's bridging shape covers, clear of the rest of the shape: the contact the
                # footprint forces (forced_pad_windows), accepted and counted
                _gq, _cq, _nq = ((seg1, seg2, net2) if getattr(seg1, 'graphic', False) else (seg2, seg1, net1))
                _fr = _forced_accept(pcb_data, _gq, _cq, _nq, seg1.layer, pt1, _eff, clearance_margin,
                                     _eff - overlap)
                if _fr is not None:
                    has_violation = False
                    if _fr:
                        _accepted_edge.append(_fr)
            if has_violation:
                net1_name = pcb_data.nets.get(net1, None)
                net2_name = pcb_data.nets.get(net2, None)
                net1_str = net1_name.name if net1_name else f"net_{net1}"
                net2_str = net2_name.name if net2_name else f"net_{net2}"
                # Track-rule classification: the pair is RULE-governed (not a
                # physical graze) when a track rule raised the clearance AND
                # the copper gap (eff - overlap) still clears the base pair
                # value -- i.e. the violation exists only because of the rule.
                # Those pairs are the structural population a registered
                # check_dru floor gates; graders may treat them as advisory.
                _rule_only = False
                if _trule is not None:
                    _base = _pair_cl(net1, net2, layer=seg1.layer, types=_types)
                    _rule_only = (_eff - overlap) >= _base - _grade_tol(_base, clearance_margin)
                _v = {
                    'type': ('segment-segment-track-rule' if _rule_only
                             else 'segment-segment'),
                    'net1': net1_str,
                    'net2': net2_str,
                    'item1': graphic_item_label(seg1),
                    'item2': graphic_item_label(seg2),
                    'no_net': net1 == 0 or net2 == 0,
                    'layer': seg1.layer,
                    'overlap_mm': overlap,
                    'loc1': (seg1.start_x, seg1.start_y, seg1.end_x, seg1.end_y),
                    'loc2': (seg2.start_x, seg2.start_y, seg2.end_x, seg2.end_y),
                    'closest_pt1': pt1,
                    'closest_pt2': pt2,
                }
                if _rule_only:
                    # full rule name; harness floors key on the prefix before
                    # ':' (split(':')[0]) -- keep both derivable.
                    _v['track_rule'] = _trule.name
                _append_per_item(violations, _per_item_ss, _mark_rule(_v, _eff, _cyr),
                                 seg1, seg2)

            # Also check for segment crossings (different nets). Two tracks
            # touch as well as cross (#1684); a graphic is not a track.
            crosses, cross_point = segments_cross(
                seg1, seg2, touching=not (seg1.graphic or seg2.graphic))
            if crosses and _graphic_own_pad_pair(seg1, seg2, net1, net2):
                # #908: a net's own track crossing its own footprint's copper
                # -- the whole point of a SOT89 tab -- is not a violation. The
                # exemption deliberately uses the OWN-PAD map, not
                # `_graphic_pair_is_same_net`: the connectivity unification
                # adds the net of every track that touches the art, so a
                # FOREIGN track grazing it would exempt ITSELF and the
                # crossing would go unreported. The own-pad map is derived
                # from the owning footprint's pads alone and cannot be
                # self-justified by the item under test.
                crosses = False
            if crosses:
                net1_name = pcb_data.nets.get(net1, None)
                net2_name = pcb_data.nets.get(net2, None)
                net1_str = net1_name.name if net1_name else f"net_{net1}"
                net2_str = net2_name.name if net2_name else f"net_{net2}"
                # One crossing per place: a track through another's bend meets
                # both of the bend's segments at that one point.
                _at = (min(net1, net2), max(net1, net2), seg1.layer,
                       round(cross_point[0], 3), round(cross_point[1], 3))
                if _at in crossings_seen:
                    continue
                crossings_seen.add(_at)
                violations.append({
                    'type': 'segment-crossing',
                    'net1': net1_str,
                    'net2': net2_str,
                    'item1': graphic_item_label(seg1),
                    'item2': graphic_item_label(seg2),
                    'no_net': net1 == 0 or net2 == 0,
                    'layer': seg1.layer,
                    'cross_point': cross_point,
                    'loc1': (seg1.start_x, seg1.start_y, seg1.end_x, seg1.end_y),
                    'loc2': (seg2.start_x, seg2.start_y, seg2.end_x, seg2.end_y),
                })

    # Check for same-net segment crossings using spatial index
    if not quiet:
        print("Checking for same-net segment crossings...")
    same_net_checked = set()
    for seg1 in pcb_data.segments:
        net_id = seg1.net_id
        if matching_net_ids is not None and net_id not in matching_net_ids:
            continue
        for seg2, net2 in spatial_idx.get_nearby_segments(seg1):
            if net2 != net_id:
                continue  # Different net
            if seg1 is seg2:
                continue
            pair_key = (min(id(seg1), id(seg2)), max(id(seg1), id(seg2)))
            if pair_key in same_net_checked:
                continue
            same_net_checked.add(pair_key)
            crosses, cross_point = segments_cross(seg1, seg2)
            if crosses:
                net_name = pcb_data.nets.get(net_id, None)
                net_str = net_name.name if net_name else f"net_{net_id}"
                violations.append({
                    'type': 'segment-crossing-same-net',
                    'net1': net_str,
                    'net2': net_str,
                    'layer': seg1.layer,
                    'cross_point': cross_point,
                    'loc1': (seg1.start_x, seg1.start_y, seg1.end_x, seg1.end_y),
                    'loc2': (seg2.start_x, seg2.start_y, seg2.end_x, seg2.end_y),
                })

    # Same-net SOFT JOINT: a DANGLING FREE END (a segment terminus that is NOT a
    # shared vertex, NOT on a via, and NOT on an own-net pad) that reaches the rest
    # of the net ONLY by cap-overlapping another dangling free end. A clean route
    # ends every piece at a coincident vertex, a via, or a pad; a free end floating
    # in copper means the real connecting segment was ripped and never restored (or
    # a tap landed on-grid short of the off-grid endpoint), leaving the net held by
    # a sliver of overlap -- a fragile near-open. Only DANGLING ends qualify, so
    # parallel same-net tracks and normal bends (shared vertices) are not flagged.
    if not quiet:
        print("Checking for same-net soft joints (dangling free ends)...")
    from collections import defaultdict as _dd
    def _rk(x, y):
        return (round(x, 3), round(y, 3))
    # Stacked same-net copies of one span count once (#1550): the copies
    # conduct as one track, so their shared end is as free as a lone one's.
    _ep_count = {(g[0], g[1], p): n for (g, p), n in span_endpoint_degree(
        [s for s in pcb_data.segments
         if matching_net_ids is None or s.net_id in matching_net_ids],
        group=lambda s: (s.net_id, s.layer)).items()}
    _vias_by_net = _dd(list)
    for v in pcb_data.vias:
        _vias_by_net[v.net_id].append(v)
    _copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or ())
    def _at_anchor(nid, x, y, layer, width):
        """Does this end's own COPPER reach a same-net via barrel or pad?

        Shared predicate (connectivity.endpoint_reaches_*), so this stays
        byte-identical to check_weird's soft-joint anchor and to the repair
        pass. The cap is what physically touches, so the cap radius is the
        credit -- for the pad exactly as for the via (#722) -- and the pad
        must actually carry copper on this layer, as check_connected requires.
        """
        r = (width or 0.0) / 2.0
        for v in _vias_by_net.get(nid, []):
            if endpoint_reaches_via(x, y, r, v, (layer,), _copper):
                return True
        for p in pcb_data.pads_by_net.get(nid, []):
            if endpoint_reaches_pad(x, y, r, (layer,), p):
                return True
        return False
    _dangles = _dd(list)  # (net_id, layer) -> [(x, y, width)]
    _seen_end = set()   # a stacked copy's end is the same free end (#1550)
    for s in pcb_data.segments:
        if matching_net_ids is not None and s.net_id not in matching_net_ids:
            continue
        for (x, y) in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            _ek = (s.net_id, s.layer, _rk(x, y))
            if _ep_count.get(_ek) != 1 or _ek in _seen_end:
                continue  # shared vertex = clean joint
            _seen_end.add(_ek)
            if _at_anchor(s.net_id, x, y, s.layer, s.width):
                continue  # terminates on a via / own pad = legitimate
            # A soft joint is a PAIR: a graphic is carried as a flag so
            # only an art-MEETS-art pair is dropped, never the actionable
            # TRACK end paired with art (#337, #722).
            _dangles[(s.net_id, s.layer)].append(
                (x, y, s.width, getattr(s, 'graphic', False), s))
    # The definition's "ONLY" (#984): two ends whose segments already meet
    # elsewhere -- strict_joint_roots, exact joints only -- hang nothing on
    # the overlap. Built per net on the first candidate pair.
    _strict984 = {}

    def _joined_elsewhere(nid, oa, ob):
        r = _strict984.get(nid)
        if r is None:
            r = _strict984[nid] = strict_joint_roots(
                [s for s in pcb_data.segments if s.net_id == nid],
                _vias_by_net.get(nid, ()), pcb_data.pads_by_net.get(nid, ()),
                _copper, near=True)
        return r.get(id(oa)) == r.get(id(ob))

    for (net_id, layer), ends in _dangles.items():
        for i in range(len(ends)):
            xi, yi, wi, gi, oi = ends[i]
            for j in range(i + 1, len(ends)):
                xj, yj, wj, gj, oj = ends[j]
                if oi is oj:
                    # #672: a lone segment shorter than its cap is not a
                    # joint with itself (same rule as the repair pass's
                    # _soft_joint_pairs -- the two must agree).
                    continue
                gap = math.hypot(xi - xj, yi - yj)
                cap = (wi + wj) / 2.0
                if gi and gj:
                    continue  # art meets art: nothing anyone can act on
                if _SOFT_JOINT_MIN_GAP < gap < cap - 1e-6 \
                        and not ends_on_the_other(xi, yi, oi, xj, yj, oj) \
                        and not _joined_elsewhere(net_id, oi, oj):
                    if gi:  # report where the fix goes: the TRACK end
                        xi, yi, xj, yj = xj, yj, xi, yi
                    net_name = pcb_data.nets.get(net_id, None)
                    net_str = net_name.name if net_name else f"net_{net_id}"
                    violations.append({
                        'type': 'segment-endpoint-gap',
                        'net1': net_str, 'net2': net_str, 'layer': layer,
                        'gap_mm': gap, 'overlap_mm': cap - gap,
                        'loc1': (xi, yi), 'loc2': (xj, yj),
                    })


    # Check via-to-segment violations using spatial index
    if not quiet:
        print("Checking via-to-segment clearances...")
    _per_item_vs = {}
    for via in pcb_data.vias:
        via_net = via.net_id
        via_net_matches = matching_net_ids is None or via_net in matching_net_ids

        # Check against segments on each copper layer (vias go through all layers)
        for layer in routing_layers:
            for obj, seg_net in spatial_idx.get_nearby_for_via(via, layer):
                if not isinstance(obj, Segment):
                    continue
                seg = obj
                if via_net == seg_net:
                    continue  # Same net

                seg_net_matches = matching_net_ids is None or seg_net in matching_net_ids
                if not via_net_matches and not seg_net_matches:
                    continue

                _eff = _pair_cl(via_net, seg_net, layer=seg.layer,
                                types=_gt((('via', None), (_seg_rule_type(seg), None)),
                                          via, seg))
                _cv = _coupled_cl(via_net, seg_net, 'via', 'track', (seg.layer,))
                if _cv is not None:
                    _eff = _cv
                _eff, _cyr = _cy_pair(_eff, via, seg, (seg.layer,))
                has_violation, overlap = check_via_segment_overlap(via, seg, _eff, clearance_margin)
                if (not has_violation and overlap > 0.0     # #1803: accepted, counted
                        and not _graphic_pair_is_same_net(seg, None, seg_net, via_net)):
                    _note_within_margin(pcb_data, via_net, seg_net, overlap)
                if has_violation and _graphic_pair_is_same_net(seg, None, seg_net, via_net):
                    has_violation = False
                    _own = _footprint_own_copper_owner(seg, None, seg_net, via_net)
                    if _own:    # #995
                        _accepted_edge.append(_footprint_own_copper_row(
                            pcb_data, _own, via_net, seg.layer,
                            _eff - overlap, (via.x, via.y)))
                if has_violation and _FORCED_WINDOWS:
                    # (a via on a pad its part's bridging shape covers, clear of the rest: forced_pad_windows)
                    _fr = _forced_accept(pcb_data, seg, via, via_net, seg.layer, (via.x, via.y), _eff,
                                         clearance_margin, _eff - overlap)
                    if _fr is not None:
                        has_violation = False
                        if _fr:
                            _accepted_edge.append(_fr)
                if has_violation:
                    via_net_name = pcb_data.nets.get(via_net, None)
                    seg_net_name = pcb_data.nets.get(seg_net, None)
                    via_net_str = via_net_name.name if via_net_name else f"net_{via_net}"
                    seg_net_str = seg_net_name.name if seg_net_name else f"net_{seg_net}"
                    _append_per_item(violations, _per_item_vs, _mark_rule({
                        'type': 'via-segment',
                        'item2': graphic_item_label(seg),
                        'net1': via_net_str,
                        'net2': seg_net_str,
                        'layer': seg.layer,
                        'overlap_mm': overlap,
                        'via_loc': (via.x, via.y),
                        'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
                    }, _eff, _cyr), via, seg)

    # #1181: copper lying INSIDE a filled graphic. The two loops above measure
    # to the perimeter strokes, so a via or track wholly inside the shape
    # touched none of them and graded clean while KiCad reports the short
    # (esp_prog U2's tab, One-Air-Max USB1's shield). Only copper the stroke
    # tests did NOT already reach is graded here, so nothing is counted twice;
    # the waiver is the strokes' own (same net under unification, #995's
    # accepted own-pad contact).
    _filled = filled_graphic_shapes(pcb_data)
    if _filled:
        if not quiet:
            print("Checking copper inside filled graphics...")
        _vxy = (np.array([(v.x, v.y) for v in pcb_data.vias], dtype=np.float64)
                if pcb_data.vias else np.empty((0, 2)))
        _pad_list = [_p for _fp in (pcb_data.footprints or {}).values()
                     for _p in (_fp.pads or ()) if not _pad_has_no_copper(_p)]
        _pxy = (np.array([(_p.global_x, _p.global_y) for _p in _pad_list],
                         dtype=np.float64) if _pad_list else np.empty((0, 2)))
        _tracks_by_layer = defaultdict(list)
        for _t in pcb_data.segments:
            if not getattr(_t, 'graphic', False):
                _tracks_by_layer[_t.layer].append(_t)
        _txy = {ly: np.array([(t.start_x, t.start_y, t.end_x, t.end_y) for t in ts])
                for ly, ts in _tracks_by_layer.items()}

        def _name(nid):
            n = pcb_data.nets.get(nid, None)
            return n.name if n else f"net_{nid}"

        for _sh in _filled:
            _g0 = _sh.members[0]
            _hw = max(copper_width(m) for m in _sh.members) / 2.0
            _x0, _y0, _x1, _y1 = _sh._bbox
            _shape_ok = matching_net_ids is None or _sh.net_id in matching_net_ids
            if len(_vxy) and _sh.layer in routing_layers:
                _near = np.nonzero((_vxy[:, 0] >= _x0) & (_vxy[:, 0] <= _x1)
                                   & (_vxy[:, 1] >= _y0) & (_vxy[:, 1] <= _y1))[0]
                for _i in _near:
                    _v = pcb_data.vias[int(_i)]
                    if _v.net_id == _sh.net_id and _sh.net_id:
                        continue
                    if not via_on_layer(_v, _sh.layer):
                        continue    # #1268: a blind/micro via off this layer
                    if not (_shape_ok or matching_net_ids is None
                            or _v.net_id in matching_net_ids):
                        continue
                    if not _sh.contains(_v.x, _v.y):
                        continue
                    _eff = _pair_cl(_v.net_id, _sh.net_id, layer=_sh.layer,
                                    types=_gt((('via', None), ('graphic', None)), _v, None))
                    _r = (_v.size or 0.0) / 2.0
                    _bd = _sh.boundary_distance(_v.x, _v.y)
                    if _bd < _r + _hw + _eff - clearance_margin:
                        continue    # the stroke test reached it (flagged or waived)
                    if _graphic_pair_is_same_net(_g0, None, _sh.net_id, _v.net_id):
                        _own = _footprint_own_copper_owner(_g0, None, _sh.net_id, _v.net_id)
                        if _own:
                            _accepted_edge.append(_footprint_own_copper_row(
                                pcb_data, _own, _v.net_id, _sh.layer, 0.0, (_v.x, _v.y)))
                        continue
                    _fr = _forced_accept(pcb_data, _g0, _v, _v.net_id, _sh.layer, (_v.x, _v.y), _eff,
                                         clearance_margin, -1.0)
                    if _fr is not None:
                        if _fr:
                            _accepted_edge.append(_fr)
                        continue    # (on a pad the shape covers: forced_pad_windows)
                    violations.append(_mark_required({
                        'type': 'via-segment',
                        'item2': graphic_item_label(_g0),
                        'net1': _name(_v.net_id), 'net2': _name(_sh.net_id),
                        'layer': _sh.layer,
                        'overlap_mm': _eff + _bd + _r,
                        'via_loc': (_v.x, _v.y),
                        'seg_loc': (_x0, _y0, _x1, _y1),
                        'inside_filled': True,
                    }, _eff))
            # #1266: and a PAD wholly inside one -- esp_prog C3.2 (GND)
            # placed inside U2's tab touched no stroke and graded clean. The
            # depth is `pad_graphic_piece_overlap`'s, the measurement
            # placement and check_assembly read.
            if len(_pxy):
                _near = np.nonzero((_pxy[:, 0] >= _x0) & (_pxy[:, 0] <= _x1)
                                   & (_pxy[:, 1] >= _y0) & (_pxy[:, 1] <= _y1))[0]
                _piece = None
                for _i in _near:
                    _p = _pad_list[int(_i)]
                    if _p.net_id == _sh.net_id:
                        continue    # the stroke loop's own same-net skip
                    if not (_shape_ok or matching_net_ids is None
                            or _p.net_id in matching_net_ids):
                        continue
                    _eff = _pad_pair_cl(_p, _sh.net_id, layer=_sh.layer)
                    if any(check_pad_segment_overlap(_p, _m, _eff, routing_layers,
                                                     clearance_margin)[0]
                           for _m in _sh.members):
                        continue    # the stroke test reached it (flagged or waived)
                    if _piece is None:
                        _piece = GraphicPiece(_sh.owner_ref, _sh.layer,
                                              _sh.members, _sh, frozenset())
                    _over, _c, _in = pad_graphic_piece_overlap(
                        _p, _piece, _eff, routing_layers)
                    if not _in:
                        continue
                    if _graphic_pair_is_same_net(_g0, None, _sh.net_id, _p.net_id, pad=True):
                        _own = _footprint_own_copper_owner(_g0, None, _sh.net_id,
                                                           _p.net_id)
                        if _own:
                            _accepted_edge.append(_footprint_own_copper_row(
                                pcb_data, _own, _p.net_id, _sh.layer, 0.0,
                                (_p.global_x, _p.global_y)))
                        continue
                    violations.append(_mark_required({
                        'type': 'pad-segment',
                        'item2': graphic_item_label(_g0),
                        'no_net': _p.net_id == 0 or _sh.net_id == 0,
                        'net1': _name(_p.net_id), 'net2': _name(_sh.net_id),
                        'layer': _sh.layer,
                        'overlap_mm': _over,
                        'pad_loc': (_p.global_x, _p.global_y),
                        'pad_ref': f"{_p.component_ref}.{_p.pad_number}",
                        'seg_loc': (_x0, _y0, _x1, _y1),
                        'closest_pt': (_p.global_x, _p.global_y),
                        'inside_filled': True,
                    }, _eff))
            _arr = _txy.get(_sh.layer)
            if _arr is None or not len(_arr):
                continue
            _near = np.nonzero((np.maximum(_arr[:, 0], _arr[:, 2]) >= _x0)
                               & (np.minimum(_arr[:, 0], _arr[:, 2]) <= _x1)
                               & (np.maximum(_arr[:, 1], _arr[:, 3]) >= _y0)
                               & (np.minimum(_arr[:, 1], _arr[:, 3]) <= _y1))[0]
            for _i in _near:
                _t = _tracks_by_layer[_sh.layer][int(_i)]
                if _t.net_id == _sh.net_id and _sh.net_id:
                    continue
                if not (_shape_ok or matching_net_ids is None
                        or _t.net_id in matching_net_ids):
                    continue
                _mx, _my = (_t.start_x + _t.end_x) / 2.0, (_t.start_y + _t.end_y) / 2.0
                _pin = next(((px, py) for px, py in ((_t.start_x, _t.start_y),
                                                     (_t.end_x, _t.end_y), (_mx, _my))
                             if _sh.contains(px, py)), None)
                if _pin is None:
                    continue
                _eff, _trule = _track_pair_cl(_t.net_id, _sh.net_id, layer=_sh.layer,
                                              types=_gt((('track', None), ('graphic', None)),
                                                        _t, None))
                if any(check_segment_overlap(_t, _m, _eff, clearance_margin)[0]
                       for _m in _sh.members):
                    continue        # the stroke test reached it (flagged or waived)
                if _graphic_pair_is_same_net(_g0, _t, _sh.net_id, _t.net_id):
                    _own = _footprint_own_copper_owner(_g0, _t, _sh.net_id, _t.net_id)
                    if _own:
                        _accepted_edge.append(_footprint_own_copper_row(
                            pcb_data, _own, _t.net_id, _sh.layer, 0.0, _pin))
                    continue
                _fr = _forced_accept(pcb_data, _g0, _t, _t.net_id, _sh.layer, _pin, _eff, clearance_margin, -1.0)
                if _fr is not None:
                    if _fr:
                        _accepted_edge.append(_fr)
                    continue        # (on a pad the shape covers: forced_pad_windows)
                violations.append(_mark_required({
                    'type': 'segment-segment',
                    'net1': _name(_t.net_id), 'net2': _name(_sh.net_id),
                    'item1': '', 'item2': graphic_item_label(_g0),
                    'no_net': _t.net_id == 0 or _sh.net_id == 0,
                    'layer': _sh.layer,
                    'overlap_mm': _eff + _sh.boundary_distance(*_pin) + _t.width / 2.0,
                    'loc1': (_t.start_x, _t.start_y, _t.end_x, _t.end_y),
                    'loc2': (_x0, _y0, _x1, _y1),
                    'closest_pt1': _pin, 'closest_pt2': _pin,
                    'inside_filled': True,
                }, _eff))

    # Check via-to-via violations using spatial index
    if not quiet:
        print("Checking via-to-via clearances...")
    via_via_checked = set()
    for via1 in pcb_data.vias:
        net1 = via1.net_id
        net1_matches = matching_net_ids is None or net1 in matching_net_ids

        for via2, net2 in spatial_idx.get_nearby_vias(via1):
            if via1 is via2:
                continue

            net2_matches = matching_net_ids is None or net2 in matching_net_ids
            if not net1_matches and not net2_matches:
                continue

            pair_key = (min(id(via1), id(via2)), max(id(via1), id(via2)))
            if pair_key in via_via_checked:
                continue
            via_via_checked.add(pair_key)
            # Two vias whose copper shares no layer (a F.Cu-In1.Cu micro via
            # over an In6.Cu-B.Cu one) have no copper to clear; their holes
            # are graded by the hole checks. A board that lists no copper
            # layers says nothing either way, so the pair is graded.
            _l1 = set(via_copper_layers(via1, _board_copper))
            _l2 = set(via_copper_layers(via2, _board_copper))
            if _l1 and _l2 and not (_l1 & _l2):
                continue

            _eff = (apply_layer_rules(*_pair_rules(net1, net2, _gt((('via', None), ('via', None)),
                                                                   via1, via2)),
                                      stack=True)
                    if net1 != net2 else _stack_cl(clearance))
            _cv = _coupled_cl(net1, net2, 'via', 'via', _board_copper)
            if _cv is not None:
                _eff = _cv
            _cyr = None
            if net1 != net2:
                _eff, _cyr = _cy_pair(_eff, via1, via2, _cy_layers(
                    via_copper_layers(via1, _board_copper),
                    via_copper_layers(via2, _board_copper)))
            has_violation, overlap = check_via_via_overlap(via1, via2, _eff, clearance_margin)
            if not has_violation and overlap > 0.0 and net1 != net2:   # #1803
                _note_within_margin(pcb_data, net1, net2, overlap)
            if has_violation:
                net1_name = pcb_data.nets.get(net1, None)
                net2_name = pcb_data.nets.get(net2, None)
                net1_str = net1_name.name if net1_name else f"net_{net1}"
                net2_str = net2_name.name if net2_name else f"net_{net2}"
                violations.append(_mark_rule({
                    'type': 'via-via' if net1 != net2 else 'via-via-same-net',
                    'net1': net1_str,
                    'net2': net2_str,
                    'overlap_mm': overlap,
                    'loc1': (via1.x, via1.y),
                    'loc2': (via2.x, via2.y),
                }, _eff, _cyr))

    # Check pad-to-segment violations using spatial index
    if not quiet:
        print("Checking pad-to-segment clearances...")

    pad_net_ids = list(pads_by_net.keys())
    _per_item_ps = {}
    for seg in pcb_data.segments:
        seg_net = seg.net_id
        seg_net_matches = matching_net_ids is None or seg_net in matching_net_ids

        # Get pads near ANY cell the segment passes through (endpoint-only
        # queries missed a pad grazed mid-run on a long segment -- false clean)
        for pad, pad_net in spatial_idx.get_nearby_pads_for_segment(seg):
            if pad_net == seg_net:
                continue  # Same net
            if _pad_land_is_clear(pad):
                continue  # bare hole: covered by the copper-to-hole check
            # Net-tie exemption (footprint net_tie_pad_groups): KiCad permits
            # the tied net's copper to contact the partner pad where the
            # collision point lies ON the tied net's own pad
            # (DRC_ENGINE::IsNetTieExclusion) -- a Kelvin sense track exits
            # dead-centre through its own tab. The waiver mirrors that
            # locality: every point of the segment's violating span must keep
            # its copper within reach of the own tie pad.
            if hasattr(pcb_data, 'net_tie_exempt_pad_ids') and \
                    id(pad) in pcb_data.net_tie_exempt_pad_ids(seg_net) and \
                    _net_tie_span_waived(pcb_data, seg, seg_net, pad, clearance):
                if kicad_tests_tie_waiver(seg, pad):
                    continue
                # #1737: KiCad reports this contact (item order). When the
                # footprint nests the tied pad in its partner no landing
                # avoids it: named, accepted. Otherwise a landing clear of
                # the partner exists, so it is graded below as KiCad grades it.
                if net_tie_landing_forced(pcb_data, seg_net, pad):
                    _tie_cl = _pad_pair_cl(pad, seg_net, layer=seg.layer,
                                           other_type=_seg_rule_type(seg), other=seg)
                    if check_pad_segment_overlap(pad, seg, _tie_cl, routing_layers,
                                                 clearance_margin)[0]:
                        _touch = check_pad_segment_overlap(
                            pad, seg, 0.0, routing_layers, 0.0)[0]
                        _accepted_edge.append(_net_tie_order_row(
                            pcb_data, seg, seg_net, pad, contact=bool(_touch)))
                    continue
            # A pad that one of the track's net already lies on as the board is
            # given (PCBData.overlaid_pads) is one piece of copper with it
            # before the track is: a contact there is named, accepted.
            if id(pad) in pcb_data.overlaid_pads(seg_net):
                _on_cl = _pad_pair_cl(pad, seg_net, layer=seg.layer,
                                      other_type=_seg_rule_type(seg), other=seg)
                if check_pad_segment_overlap(pad, seg, _on_cl, routing_layers,
                                             clearance_margin)[0]:
                    _touch = check_pad_segment_overlap(
                        pad, seg, 0.0, routing_layers, 0.0)[0]
                    _row = _forced_contact_row(
                        pcb_data, pad, seg_net, seg.layer, (pad.global_x, pad.global_y),
                        bool(_touch), seg, pcb_data.overlaid_pads(seg_net)[id(pad)][0][0])
                    if _row:
                        _accepted_edge.append(_row)
                continue

            pad_net_matches = matching_net_ids is None or pad_net in matching_net_ids
            if not seg_net_matches and not pad_net_matches:
                continue

            _eff, _cyr = _pad_pair_cl(pad, seg_net, layer=seg.layer,
                                      other_type=_seg_rule_type(seg), other=seg, want_rule=True)
            has_violation, overlap, closest_pt = check_pad_segment_overlap(
                pad, seg, _eff, routing_layers, clearance_margin
            )
            if (not has_violation and overlap > 0.0     # #1803: accepted, counted
                    and not _graphic_pair_is_same_net(seg, None, seg_net, pad_net, pad=True)):
                _note_within_margin(pcb_data, pad_net, seg_net, overlap)
            if has_violation and _graphic_pair_is_same_net(seg, None, seg_net, pad_net, pad=True):
                has_violation = False
                _own = _footprint_own_copper_owner(seg, None, seg_net, pad_net)
                if _own:    # #995: the part's own pad against its own copper
                    _accepted_edge.append(_footprint_own_copper_row(
                        pcb_data, _own, pad_net, seg.layer, _eff - overlap,
                        closest_pt or (pad.global_x, pad.global_y)))
            if has_violation:
                pad_net_name = pcb_data.nets.get(pad_net, None)
                seg_net_name = pcb_data.nets.get(seg_net, None)
                pad_net_str = pad_net_name.name if pad_net_name else f"net_{pad_net}"
                seg_net_str = seg_net_name.name if seg_net_name else f"net_{seg_net}"
                _append_per_item(violations, _per_item_ps, _mark_rule({
                    'type': 'pad-segment',
                    'item2': graphic_item_label(seg),
                    'no_net': pad_net == 0 or seg_net == 0,
                    'net1': pad_net_str,
                    'net2': seg_net_str,
                    'layer': seg.layer,
                    'overlap_mm': overlap,
                    'pad_loc': (pad.global_x, pad.global_y),
                    'pad_ref': f"{pad.component_ref}.{pad.pad_number}",
                    'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
                    'closest_pt': closest_pt,
                }, _eff, _cyr), pad, seg)

    # Check pad-to-via violations using spatial index
    if not quiet:
        print("Checking pad-to-via clearances...")

    _pv_seen = set()  # a *.Cu pad is indexed on EVERY layer: test each pair once
    for via in pcb_data.vias:
        via_net = via.net_id
        via_net_matches = matching_net_ids is None or via_net in matching_net_ids

        for layer in routing_layers:
            for pad, pad_net in spatial_idx.get_nearby_pads(via.x, via.y, layer):
                if pad_net == via_net:
                    continue  # Same net
                if _pad_land_is_clear(pad):
                    continue  # bare hole: covered by the drill-to-drill check
                _pv_key = (id(pad), id(via))
                if _pv_key in _pv_seen:
                    continue  # already tested on another layer (the check is layer-independent)
                _pv_seen.add(_pv_key)

                pad_net_matches = matching_net_ids is None or pad_net in matching_net_ids
                if not via_net_matches and not pad_net_matches:
                    continue

                _eff, _cyr = _pad_pair_cl(pad, via_net, other_type='via', other=via,
                                          want_rule=True)
                has_violation, overlap = check_pad_via_overlap(
                    pad, via, _eff, routing_layers, clearance_margin
                )
                if not has_violation and overlap > 0.0:     # #1803
                    _note_within_margin(pcb_data, pad_net, via_net, overlap)
                if has_violation:
                    pad_net_name = pcb_data.nets.get(pad_net, None)
                    via_net_name = pcb_data.nets.get(via_net, None)
                    pad_net_str = pad_net_name.name if pad_net_name else f"net_{pad_net}"
                    via_net_str = via_net_name.name if via_net_name else f"net_{via_net}"
                    violations.append(_mark_rule({
                        'type': 'pad-via',
                        'net1': pad_net_str,
                        'net2': via_net_str,
                        'overlap_mm': overlap,
                        'pad_loc': (pad.global_x, pad.global_y),
                        'pad_ref': f"{pad.component_ref}.{pad.pad_number}",
                        'via_loc': (via.x, via.y),
                    }, _eff, _cyr))

    # Check pad-to-pad violations using spatial index (issue #234). Two pads of
    # DIFFERENT nets that overlap (a short) or sit below clearance on a shared
    # copper layer -- e.g. a placement step nudging a cap onto an IC pad. KiCad
    # flags these (shorting_items / clearance); check_drc previously had only the
    # pad-segment and pad-via passes.
    if not quiet:
        print("Checking pad-to-pad clearances...")
    pad_pad_checked = set()
    # Which footprint BLOCK owns each pad (#726 keys two blocks that share a
    # reference apart), so this pass grades two different parts and the
    # own-pad census below grades one part's pads.
    _pad_block = {id(pd): key for key, fp in pcb_data.footprints.items()
                  for pd in fp.pads}
    for pad_net, pads in pads_by_net.items():
        net1_matches = matching_net_ids is None or pad_net in matching_net_ids
        for pad1 in pads:
            if _pad_land_is_clear(pad1):
                continue  # bare hole: no copper to short/graze
            for layer in _expand_cu(pad1.layers, routing_layers):
                if not layer.endswith('.Cu'):
                    continue
                for pad2, pad2_net in spatial_idx.get_nearby_pads_for_pad(pad1, layer):
                    if pad2 is pad1:
                        continue
                    if pad2_net == pad_net and pad_net != 0:
                        continue  # Same net -- allowed to touch. Net 0 is no net (#2327)
                    if _pad_land_is_clear(pad2):
                        continue  # bare hole: no copper to short/graze
                    # Pads of ONE footprint are graded by the own-pad census
                    # after the baseline is read (#1306), not here.
                    _b1 = _pad_block.get(id(pad1))
                    if _b1 is not None and _b1 == _pad_block.get(id(pad2)):
                        continue
                    net2_matches = matching_net_ids is None or pad2_net in matching_net_ids
                    if not net1_matches and not net2_matches:
                        continue
                    pair_key = (min(id(pad1), id(pad2)), max(id(pad1), id(pad2)))
                    if pair_key in pad_pad_checked:
                        continue
                    pad_pad_checked.add(pair_key)
                    # both pads' overrides are folded in by _pad_pair_cl
                    _eff, _cyr = _pad_pair_cl(pad1, pad2_net, other_pad=pad2, other_type='pad',
                                              want_rule=True)
                    has_violation, overlap, closest_pt = check_pad_pad_overlap(
                        pad1, pad2, _eff, routing_layers, clearance_margin)
                    if not has_violation and overlap > 0.0:     # #1803
                        _note_within_margin(pcb_data, pad_net, pad2_net, overlap)
                    if has_violation:
                        n1 = pcb_data.nets.get(pad_net, None)
                        n2 = pcb_data.nets.get(pad2_net, None)
                        n1s = n1.name if n1 else f"net_{pad_net}"
                        n2s = n2.name if n2 else f"net_{pad2_net}"
                        violations.append(_mark_rule({
                            'type': 'pad-pad',
                            'net1': n1s,
                            'net2': n2s,
                            # A pad with no net cannot electrically short a net;
                            # keep the clearance violation but not the SHORT tag.
                            'no_net': pad_net == 0 or pad2_net == 0,
                            'parts': [_b1, _pad_block.get(id(pad2))],
                            'layer': layer,
                            'overlap_mm': overlap,
                            'pad_ref': f"{pad1.component_ref}.{pad1.pad_number}",
                            'pad_ref2': f"{pad2.component_ref}.{pad2.pad_number}",
                            'pad_loc': (pad1.global_x, pad1.global_y),
                            'pad_loc2': (pad2.global_x, pad2.global_y),
                            'closest_pt': closest_pt,
                        }, _eff, _cyr))

    # Dummy variables for compatibility with remaining code
    via_net_ids = list(vias_by_net.keys())
    matching_via_nets = matching_net_ids
    matching_seg_net_set = matching_net_ids
    matching_pad_nets = matching_net_ids

    # Check hole-to-hole clearance (via drill to via drill)
    if hole_to_hole_clearance > 0:
        if not quiet:
            print("Checking via drill hole-to-hole clearances...")
        # Via drill hole-to-hole: vectorized over all via pairs. For each via i we
        # compute the center distance to every via j>i at once; the violation test
        # (overlap = drill_i/2 + drill_j/2 + clearance - dist > tolerance) and the
        # reported overlap mirror check_via_drill_overlap exactly. The default
        # clearance_margin there is 0.05, so tolerance = clearance * 0.05 (or
        # the run's absolute margin, #1594).
        all_vias = list(pcb_data.vias)
        nv = len(all_vias)
        # #1848: a `.kicad_dru` hole_to_hole rule sets the spacing of the drill
        # pairs it binds (last match wins, `A.Via_Type` and the resolver's
        # other conditions), replacing the run's one value above or below it.
        # The fab floor pins it up only for two mechanically drilled holes; a
        # pair with a laser-drilled micro via (two adjacent layers, #1844) is
        # held to the rule, else Board Setup's min_hole_to_hole, alone. A rule
        # with a severity still binds its pairs, and the severity pass then
        # leaves an `ignore` one's ungraded. No rule: the one value, as before.
        from design_rules import laser_drilled_span as _h2h_laser_span
        from geometry_utils import via_copper_layers as _h2h_span
        _h2h_dr = None
        _h2h_pinned = set()            # rules the fab floor pinned up
        _h2h_bound = hole_to_hole_clearance
        _h2h_fab = 0.0
        _h2h_board = None              # Board Setup's min_hole_to_hole
        try:
            import copy as _h2h_copy
            from dataclasses import replace as _h2h_replace
            from design_rules import (DesignRules as _H2HDR, Unsupported as _H2HUns,
                                      parse_condition as _h2h_parse,
                                      _coupled_terms as _h2h_coupled)
            from fab_tiers import physical_fab_floor as _h2h_floor
            _dr = _H2HDR.from_project(pcb_data, pcb_file, copper_layers=_board_copper)
            _h2h_board = _dr.board_min.get('min_hole_to_hole')

            def _h2h_severity_rule(r):
                """A rule the resolver skips for its severity alone, read."""
                try:
                    cond = (_h2h_parse(r.condition_src)
                            if r.condition_src is not None else None)
                except _H2HUns as e:
                    return _h2h_replace(r, unsupported=f"condition: {e}")
                coupled, apart = _h2h_coupled(cond) if cond is not None else (False, False)
                return _h2h_replace(r, unsupported=None, condition=cond,
                                    coupled=coupled, keep_apart=apart)
            _h2h_all = [(_h2h_severity_rule(r) if 'hole_to_hole' in r.constraints
                         and str(r.unsupported or '').startswith('severity') else r)
                        for r in _dr.rules]
            _h2h_rules = [r for r in _h2h_all if 'hole_to_hole' in r.constraints]
            for _r in _h2h_rules:
                if _r.unsupported:
                    _note_not_graded('hole_to_hole', _r.name, _r.unsupported)
                    if not quiet:
                        print(f"  NOT GRADED (hole_to_hole): rule '{_r.name}' "
                              f"({_r.unsupported}) -- the drills it binds are graded "
                              f"at {hole_to_hole_clearance:.4g} mm; KiCad still enforces it")
            if any(not r.unsupported for r in _h2h_rules):
                _h2h_dr = _h2h_copy.copy(_dr)
                _h2h_dr.rules = _h2h_all
                _h2h_dr._cache = {}
                _h2h_fab = float(_h2h_floor(len(_board_copper) or 2).get('hole_to_hole') or 0.0)
                _h2h_bound = max([hole_to_hole_clearance, _h2h_fab]
                                 + [float(r.constraints['hole_to_hole'].get('min') or 0.0)
                                    for r in _h2h_rules if not r.unsupported])
        except Exception as _h2he:                             # noqa: BLE001
            if not quiet:
                print(f"  (hole_to_hole rules unavailable: {_h2he})")

        def _h2h_required(item_a, item_b, laser=False):
            """(spacing, rule name or None) of one drill pair; ``laser``: one
            of its holes is a laser-drilled micro via."""
            if _h2h_dr is not None:
                c = _h2h_dr.resolve('hole_to_hole', item_a(), item_b(), None)
                if c.min_rule and c.min is not None:
                    if laser:
                        return float(c.min), c.min_rule
                    if float(c.min) < _h2h_fab - 1e-9:
                        _h2h_pinned.add(c.min_rule)
                    return max(float(c.min), _h2h_fab), c.min_rule
            if laser and _h2h_board is not None:
                return float(_h2h_board), None
            return hole_to_hole_clearance, None

        def _h2h_mark(row, req, rule, laser=False):
            if rule:
                row.update(required_mm=req, rule=rule, required_source=(
                    f"fab floor, over rule '{rule}'" if rule in _h2h_pinned
                    else f"rule '{rule}'"))
            if laser:
                # the fab floor's drill spacing is for two mechanical holes
                row.update(laser_drilled=True, required_mm=req)
            return row
        # Each via's copper span as a bit mask: KiCad grades no drill pair
        # whose spans share no copper layer (two blind vias on opposite
        # halves of the stack), and no pair of two laser drills at all
        # (both measured on kicad-cli 10.0.6). Such laser pairs are counted
        # and named in one line rather than graded.
        _bit = {layer: 1 << n for n, layer in enumerate(_board_copper)}
        _all_bits = sum(_bit.values()) or 1        # no layer list: every via shares
        vspan = np.array([sum(_bit.get(layer, 0) for layer in _h2h_span(v, _board_copper))
                          or _all_bits for v in all_vias], dtype=np.int64)
        vlaser = np.array([_h2h_laser_span(getattr(v, 'via_type', None),
                                           _h2h_span(v, _board_copper), _board_copper)
                           for v in all_vias], dtype=bool)
        _laser_pairs = 0
        # the widest spacing any pair can be held to (a rule, or Board Setup's
        # value for a laser pair): the vectorised pass keeps every pair within
        # it, and each is re-read against its own value
        _h2h_wide = max(_h2h_bound, float(_h2h_board or 0.0))
        if nv >= 2:
            vx = np.array([v.x for v in all_vias], dtype=np.float64)
            vy = np.array([v.y for v in all_vias], dtype=np.float64)
            vdrill = np.array([v.drill for v in all_vias], dtype=np.float64)
            if matching_via_nets is None:
                vmatch = None
            else:
                vmatch = np.array([v.net_id in matching_via_nets for v in all_vias], dtype=bool)
            tolerance = _grade_tol(hole_to_hole_clearance, 0.05)
            for i in range(nv - 1):
                required = vdrill[i] / 2 + vdrill[i + 1:] / 2 + hole_to_hole_clearance
                actual = np.sqrt((vx[i] - vx[i + 1:]) ** 2 + (vy[i] - vy[i + 1:]) ** 2)
                overlap = required - actual
                if _h2h_wide <= hole_to_hole_clearance + 1e-12:
                    viol = overlap > tolerance
                else:
                    # every pair a rule could hold wider; each is re-read below
                    viol = overlap + (_h2h_wide - hole_to_hole_clearance) > 0
                viol &= (vspan[i] & vspan[i + 1:]) != 0
                if vmatch is not None:
                    # Skip pairs where neither net matches the filter.
                    viol &= vmatch[i] | vmatch[i + 1:]
                for k in np.nonzero(viol)[0].tolist():
                    via1 = all_vias[i]
                    via2 = all_vias[i + 1 + k]
                    _laser = bool(vlaser[i] or vlaser[i + 1 + k])
                    _req, _rule = _h2h_required(lambda: _h2h_dr.via_item(via1),
                                                lambda: _h2h_dr.via_item(via2), _laser)
                    _ov = float(overlap[k]) + (_req - hole_to_hole_clearance)
                    if _ov <= _grade_tol(_req, 0.05):
                        continue
                    if vlaser[i] and vlaser[i + 1 + k]:
                        _laser_pairs += 1
                        continue
                    net1_name = pcb_data.nets.get(via1.net_id, None)
                    net2_name = pcb_data.nets.get(via2.net_id, None)
                    net1_str = net1_name.name if net1_name else f"net_{via1.net_id}"
                    net2_str = net2_name.name if net2_name else f"net_{via2.net_id}"
                    violations.append(_h2h_mark({
                        'type': 'via-drill-hole',
                        'net1': net1_str,
                        'net2': net2_str,
                        'overlap_mm': _ov,
                        'loc1': (via1.x, via1.y),
                        'loc2': (via2.x, via2.y),
                    }, _req, _rule, _laser))
        if _laser_pairs and not quiet:
            print(f"  NOT GRADED (hole_to_hole): {_laser_pairs} pair(s) of two laser-drilled "
                  f"micro vias closer than the spacing that binds them -- KiCad's "
                  f"hole_to_hole grades no such pair")

        # Check via drill to pad drill (through-hole pads)
        # NOTE: Hole-to-hole clearance applies regardless of net (manufacturing constraint)
        if not quiet:
            print("Checking via drill to pad drill clearances...")
        # Flatten through-hole pads (SMD pads have no drill) keeping their net key,
        # then vectorize each via against all of them. Iteration order (via outer,
        # pad inner in pads_by_net order) and the overlap formula match the scalar
        # check_pad_drill_via_overlap so the violation list is identical.
        th_pads = []
        th_pad_nets = []
        for pad_net, pads in pads_by_net.items():
            for pad in pads:
                if pad.drill <= 0:
                    continue  # SMD pad
                th_pads.append(pad)
                th_pad_nets.append(pad_net)
        if th_pads and all_vias:
            # Each pad hole as its drill CAPSULE (slot-aware, see
            # pad_drill_capsule): distance is via-centre to the capsule axis,
            # radius is the slot's SHORT dimension. Round drills degenerate to
            # the old centre-to-centre circle test.
            from kicad_parser import pad_drill_capsule
            _caps = [pad_drill_capsule(p) for p in th_pads]
            p1x = np.array([c[0][0] for c in _caps], dtype=np.float64)
            p1y = np.array([c[0][1] for c in _caps], dtype=np.float64)
            p2x = np.array([c[1][0] for c in _caps], dtype=np.float64)
            p2y = np.array([c[1][1] for c in _caps], dtype=np.float64)
            prad = np.array([c[2] for c in _caps], dtype=np.float64)
            cdx = p2x - p1x
            cdy = p2y - p1y
            clen2 = cdx * cdx + cdy * cdy
            safe_clen2 = np.where(clen2 > 0, clen2, 1.0)
            if matching_pad_nets is None:
                pmatch = None
            else:
                pmatch = np.array([pn in matching_pad_nets for pn in th_pad_nets], dtype=bool)
            tolerance = _grade_tol(hole_to_hole_clearance, 0.05)
            for _vi, via in enumerate(all_vias):
                _vlaser = bool(vlaser[_vi])
                via_matches = matching_via_nets is None or via.net_id in matching_via_nets
                required = prad + via.drill / 2 + hole_to_hole_clearance
                t = np.clip(((via.x - p1x) * cdx + (via.y - p1y) * cdy) / safe_clen2, 0.0, 1.0)
                actual = np.sqrt((via.x - (p1x + t * cdx)) ** 2 + (via.y - (p1y + t * cdy)) ** 2)
                overlap = required - actual
                if _h2h_wide <= hole_to_hole_clearance + 1e-12:
                    viol = overlap > tolerance
                else:
                    viol = overlap + (_h2h_wide - hole_to_hole_clearance) > 0
                # Skip (via, pad) where neither net matches the filter. When the via
                # matches, every pad is checked; otherwise only filter-matching pads.
                if not via_matches and pmatch is not None:
                    viol &= pmatch
                for k in np.nonzero(viol)[0].tolist():
                    pad = th_pads[k]
                    pad_net = th_pad_nets[k]
                    _req, _rule = _h2h_required(lambda: _h2h_dr.via_item(via),
                                                lambda: _h2h_dr.pad_item(pad), _vlaser)
                    _ov = float(overlap[k]) + (_req - hole_to_hole_clearance)
                    if _ov <= _grade_tol(_req, 0.05):
                        continue
                    via_net_name = pcb_data.nets.get(via.net_id, None)
                    pad_net_name = pcb_data.nets.get(pad_net, None)
                    via_net_str = via_net_name.name if via_net_name else f"net_{via.net_id}"
                    pad_net_str = pad_net_name.name if pad_net_name else f"net_{pad_net}"
                    same_net = pad_net == via.net_id
                    violations.append(_h2h_mark({
                        'type': 'pad-drill-via-drill-same-net' if same_net else 'pad-drill-via-drill',
                        'net1': pad_net_str,
                        'net2': via_net_str,
                        'overlap_mm': _ov,
                        'pad_loc': (pad.global_x, pad.global_y),
                        'pad_ref': f"{pad.component_ref}.{pad.pad_number}",
                        'via_loc': (via.x, via.y),
                    }, _req, _rule, _vlaser))

    # Copper-to-hole clearance, KiCad's hole_clearance, in ONE pass (#1850):
    # every via drill, plated and NPTH hole against the copper of each track,
    # via and pad of another net (`hole_rule_grade`). The value is KiCad's: a
    # pad clearance override floored at the board minimum, else the last
    # `.kicad_dru` hole_clearance rule that binds the pair, else the board
    # minimum -- `via_hole_clearance` when the caller resolved it apart
    # (check_drc's main: an explicit --hole-clearance or the project's
    # min_hole_clearance, NOT the fab_floor_origin; #1914). At a hole with no
    # copper around it (an NPTH hole, #233; a plated hole whose ring does not
    # cover its drill, #441; a flush peg, #1753) this tool's own floor stands
    # too, the one the router holds those walls at: `hole_clearance` (the
    # fab-floor origin included, #1038), raised for a track to the NPTH fab
    # floor and for a track or a via to the copper clearance.
    if not quiet:
        print("Checking copper-to-hole clearances...")
    _seg_arrays = None  # (sx1, sy1, sx2, sy2, dx, dy, safe_len2, sw), built by the slot-edge check
    _via_hc = hole_clearance if via_hole_clearance is None else via_hole_clearance

    def _hole_pad_pair_cl(hole_pad, copper_pad, layer):
        return _pad_pair_cl(hole_pad, copper_pad.net_id, layer=layer, other_pad=copper_pad)

    _hrows, _hunread = hole_rule_grade(pcb_data, _hole_dr, _board_copper, clearance,
                                       clearance_margin, matching_net_ids,
                                       board_min=float(_via_hc or 0.0),
                                       no_copper_floor=float(hole_clearance or 0.0),
                                       pad_pair_clearance=_hole_pad_pair_cl)
    violations.extend(r for r in _hrows if not r.get('accepted'))
    _accepted_edge.extend(r for r in _hrows if r.get('accepted'))
    for _nm, _why in _hunread.items():
        if _nm in _hole_named:
            continue
        _note_not_graded('hole_clearance', _nm, _why)
        if not quiet:
            print(f"  NOT GRADED (hole_clearance): rule '{_nm}' ({_why}) -- "
                  f"the copper-to-hole pairs it may decide are graded at the "
                  f"board minimum here; KiCad still enforces it")

    # ... and what a `physical_hole_clearance` rule holds a hole off, the
    # copper of its own net included (#2303)
    _any_net = [r for r in (_cy_dr.rules if _cy_dr is not None else ())
                if 'physical_hole_clearance' in r.constraints and r.unsupported is None]
    if _any_net and not quiet:
        print("Rules on what a hole keeps from anything, its own net's copper too (.kicad_dru physical_hole_clearance): "
              + ", ".join(f"'{r.name}':{(r.constraints['physical_hole_clearance'].get('min') or 0):g}" for r in _any_net))
    _prows, _punread = physical_hole_grade(pcb_data, _cy_dr, _board_copper, clearance_margin, matching_net_ids)
    violations.extend(_prows)
    for _nm, _why in _punread.items():
        _note_not_graded('physical_hole_clearance', _nm, _why)
        if not quiet:
            print(f"  NOT GRADED (physical_hole_clearance): rule '{_nm}' ({_why}) -- the "
                  f"items it may bind are not graded here; KiCad still enforces it")

    # Check board edge clearances. Measure to the real Edge.Cuts outline (outer
    # ring + interior cutouts) when the parser found one, so copper routed into a
    # cutout/slot/notch -- which sits inside the bounding box -- is caught (issue
    # #236). Otherwise tracks and vias measure to the bounding-box rectangle,
    # given to them AS a ring (see the block below).
    board_bounds = pcb_data.board_info.board_bounds
    # Honor the board's own copper_edge_clearance DRC severity (#427): when the
    # project sets it to 'ignore', KiCad runs NO board-edge check (its oracle
    # reports zero), so grading it here only manufactures phantom
    # SEGMENT-BOARD-EDGE items the board deliberately suppressed. Skip to match.
    edge_ignored = respect_edge_severity and edge_clearance_severity(pcb_file) == 'ignore'

    # #962: footprint graphic copper OFF the outline. Graded here, OUTSIDE the
    # edge-clearance gate below and before any --nets filter:
    # - copper past the board edge is not a clearance question, so an edge
    #   clearance of 0 or a severity of `ignore` must not hide it;
    # - graphic copper is net 0, which a --nets filter would drop.
    # One row per SHAPE (KiCad reports one item), waived only for board-level
    # art and board-outline owners; a lock is not a waiver (see
    # graphic_owner_state). Its segments are then kept out of the #908
    # `immutable-graphic` waiver below, so no accepted row can consume
    # KiCad's matching finding in kicad_drc_compare.
    _gcensus = footprint_graphic_outline_census(pcb_data)
    _graphic_row_by_seg = {}
    _graphic_flagged = set()
    # net1 is the NET-0 name ('' on a name-net board), as every other graphic
    # row carries it: kicad_drc_compare pairs by net, and KiCad's item names
    # `<no net>`. A made-up label ('<graphic>') refused every pairing
    # (#962 phase-2 verification). No `overlap_mm` on purpose: it is a
    # clearance quantity, and the report's "in CONTACT" count would read an
    # overrun as one.
    _net0 = pcb_data.nets.get(0)
    _net0_name = _net0.name if _net0 else ''
    for _row in _gcensus['rows']:
        for _sid in _row['seg_ids']:
            _graphic_row_by_seg[_sid] = _row
        if (_row['overrun_mm'] > 1e-6
                and _row['owner_state'] not in GRAPHIC_WAIVED_STATES):
            violations.append({
                'type': 'graphic-off-board', 'net1': _net0_name,
                'item1': _row['item1'], 'owner_ref': _row['owner_ref'],
                'owner_state': _row['owner_state'], 'uuid': _row['uuid'],
                'layer': _row['layer'], 'kind': _row['kind'], 'edge': 'off-board',
                'overrun_mm': _row['overrun_mm'],
                'seg_loc': _row['seg_loc'],
            })
            _graphic_flagged.update(_row['seg_ids'])
    _graphic_unmeasured = _gcensus['unmeasured']
    if _graphic_unmeasured and not quiet:
        print("Footprint copper NOT measured against the outline (not modelled): "
              + ', '.join('%s (%s)' % (u['owner_ref'], u['kind'])
                          for u in _graphic_unmeasured[:8])
              + (' ...' if len(_graphic_unmeasured) > 8 else ''))
    # Parsed ONCE: the graphic-graze origin and the via-in-paste inheritance
    # below both read it.
    _baseline_pd = (parse_kicad_pcb(baseline) if isinstance(baseline, str) and baseline
                    else (baseline or None))
    _baseline_poses = _baseline_footprint_poses(_baseline_pd)

    def _pose_kept(owner):
        """True if the part stands as on the --baseline board, False if it
        was moved, None where that can't be told (no baseline, no such part)."""
        if _baseline_poses is None or not owner:
            return None
        fp = pcb_data.footprints.get(owner)
        old = _baseline_poses.get(owner)
        if fp is None or old is None:
            return None
        dr = (((fp.rotation or 0.0) - old[2]) + 180.0) % 360.0 - 180.0
        return (abs(fp.x - old[0]) < 1e-6 and abs(fp.y - old[1]) < 1e-6
                and abs(dr) < 1e-6 and fp.layer == old[3])

    def _graphic_origin(owner):
        """Did a part move put this graze there? It takes a baseline to say."""
        if not owner:
            return 'board-level'
        same = _pose_kept(owner)
        if same is None:
            return 'unverified'
        return 'inherited' if same else 'placement'

    # #2327: two parts' pads too close, both parts standing as they do on the
    # --baseline board: copper the board came with, which no routing step
    # changes. Accepted, as the other rows the board came with are. A pair a
    # moved part brought nearer stays a violation, and so does every pair
    # without --baseline.
    if _baseline_poses is not None:
        _kept_rows = []
        for _v in violations:
            if (_v.get('type') == 'pad-pad' and not _v.get('own_footprint')
                    and _v.get('parts') and all(_pose_kept(k) for k in _v['parts'])):
                _v['accepted'] = 'inherited-pad-pad'
                _accepted_edge.append(_v)
            else:
                _kept_rows.append(_v)
        violations[:] = _kept_rows
    _graphic_placement_grazes = {}
    if board_bounds and effective_board_edge_clearance > 0 and edge_ignored and not quiet:
        print("Skipping board edge clearances "
              "(project sets copper_edge_clearance severity to 'ignore')...")
    if board_bounds and effective_board_edge_clearance > 0 and not edge_ignored:
        edge_rings, edge_outer, edge_cutouts = board_edge_geometry(pcb_data.board_info)
        # The pad check below keeps the parser's own geometry: placement
        # legality calls check_pad_board_edge with exactly these rings, and
        # `--check-pad-edge` must report the same overlap it does.
        pad_edge_rings, pad_edge_outer = edge_rings, edge_outer
        # No ring from the parser -- a plain 4-segment rectangle, which
        # extract_board_contours deliberately returns as no outline, or an
        # Edge.Cuts that does not chain into one. Tracks and vias are then
        # measured to the bounding-box rectangle, and it is given to them AS A
        # RING, so they take the one path every other outline takes: its
        # off-board test and its edge-exempt-pad acceptance below. The
        # rectangle is the same geometry the old bounding-box-only checks
        # measured, so no distance changes; what they lacked was the
        # acceptance. #441: the router lands tracks on edge-launch SMA pins
        # inside the board's own 0.5 mm edge rule, by design
        # (obstacle_map._edge_band_pad_layer_exemption), and 5 such tracks on
        # one board counted as real DRC only because its outline is 4
        # gr_lines.
        bounds_ring = not edge_rings
        if bounds_ring:
            x0, y0, x1, y1 = board_bounds
            _rect = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
            edge_rings, edge_outer = [_rect], [_rect]
        if not quiet:
            print("Checking board edge clearances "
                  f"({'bounding box' if bounds_ring else 'real Edge.Cuts outline'})...")

        # Near-edge pad copper: a track whose edge-violating portion lies INSIDE an
        # (edge-exempt) pad adds no NEW edge-violating copper -- the pad copper was
        # already there, and pads are edge-exempt by design (--check-pad-edge off: a
        # placed part cannot be moved off the outline). ottercast_audio R7.2: a track
        # lands on a pad placed 0.39mm from a 0.5mm-rule edge; the pad is exempt, so
        # the track running into it must be too. Build the near-edge pad set once.
        _edge_pads = []
        _ep_edge = {}  # id(pad) -> pad copper's own min distance to the outline
        # Grid-quantization allowance (~grid_step/2 for the default 0.05 routing
        # grid): a track routed right ALONGSIDE an edge-exempt pad snaps to grid
        # nodes, so a sampled centre point can land ~grid_step/2 shy of literally
        # overlapping the pad copper (ottercast R7.2: a +3V3 tap sample sits 0.085mm
        # from a pad whose half-width reach is 0.0635mm -- a 0.021mm quantization
        # sliver). Treat the track as touching the pad within this tolerance. Only
        # loosens the TOUCH test; the pad-closer-to-edge guard below stays strict, so
        # a track poking genuinely CLOSER to the edge than the pad is still a real graze.
        _edge_touch_quant = 0.025
        # #1678: a .kicad_dru edge_clearance rule sets the floor of the tracks
        # and vias it binds, as KiCad grades them, below the fab floor and
        # the Board Setup minimum too. A rule whose condition cannot be decided
        # for the item fails it only short of the lower of its values, and
        # between the two publishes it as undecided.
        from design_rules import PadEdgeRules
        try:
            _edge_rules = PadEdgeRules(pcb_data, pcb_file)
            if not _edge_rules.copper_rules:
                _edge_rules = None
        except (OSError, ValueError):
            _edge_rules = None

        def _copper_edge_range(net_id, kind, layer=None):
            if _edge_rules is None:
                return effective_board_edge_clearance, effective_board_edge_clearance
            lo, hi, _name = _edge_rules.for_copper(int(net_id or 0), kind,
                                                   effective_board_edge_clearance, layer)
            return lo, hi
        _reach_floor = effective_board_edge_clearance
        if _edge_rules is not None:
            _reach_floor = max([effective_board_edge_clearance]
                               + [v for _r, _a, v in _edge_rules.copper_rules])
        if edge_rings:
            for _pd in (p for fp in pcb_data.footprints.values() for p in fp.pads):
                if getattr(_pd, 'pad_type', '') == 'np_thru_hole' or not (_pd.size_x and _pd.size_y):
                    continue  # NPTH has no copper
                _ext = max(_pd.size_x, _pd.size_y) / 2.0 + _reach_floor + 0.05
                if _point_to_rings_distance(_pd.global_x, _pd.global_y, edge_rings) <= _ext:
                    _edge_pads.append(_pd)
                    _ep_edge[id(_pd)] = min((_point_to_rings_distance(px, py, edge_rings)
                                             for px, py in _pad_perimeter_points(_pd)),
                                            default=_point_to_rings_distance(
                                                _pd.global_x, _pd.global_y, edge_rings))

        def _seg_edge_all_in_pads(seg, floor):
            """True iff every board-edge-violating point of ``seg`` is COVERED by a
            near-edge (edge-exempt) pad: the track copper TOUCHES the pad copper (the
            centreline is within a half-width of it) AND that point is no closer to the
            outline than the pad's own copper -- so the pad already establishes the
            near-edge copper there and the track adds no new edge exposure (ottercast
            R7.2: a +3V3 tap runs into / alongside a pad placed 0.39mm from a 0.5mm
            edge). A point CLOSER to the edge than every touching pad is a REAL graze."""
            if not _edge_pads:
                return False
            half = seg.width / 2.0
            req = floor + half
            L = math.hypot(seg.end_x - seg.start_x, seg.end_y - seg.start_y)
            steps = max(2, int(L / 0.05) + 1)
            saw_viol = False
            for i in range(steps + 1):
                t = i / steps
                x = seg.start_x + t * (seg.end_x - seg.start_x)
                y = seg.start_y + t * (seg.end_y - seg.start_y)
                pt_edge = _point_to_rings_distance(x, y, edge_rings)
                if pt_edge < req:
                    saw_viol = True
                    covered = any(point_to_pad_distance(x, y, _pd) <= half + _edge_touch_quant
                                  and _ep_edge[id(_pd)] <= pt_edge - half + 1e-6
                                  for _pd in _edge_pads)
                    if not covered:
                        return False  # closer to the edge than any touching pad -> real
            return saw_viol

        # Check segments
        for seg in pcb_data.segments:
            seg_matches = matching_seg_net_set is None or seg.net_id in matching_seg_net_set
            if matching_seg_net_set is not None and not seg_matches:
                continue
            # The pad-covered EXEMPTION is a geometric fact (a track running into
            # an edge-exempt pad adds no new edge copper), independent of the
            # grid-quantization margin: a covered segment must PUBLISH as accepted
            # -- so kicad_drc_compare subtracts the matching kicad
            # copper_edge_clearance -- whether its overlap is 8um or 100um. Decide
            # coverage on the STRICT (margin-0) geometry first; only NON-exempt
            # grazes are then margin-gated into a real failure (ottercast R7.2: two
            # +3V3 taps graze 0.008/0.020mm, below the 0.025mm margin, but are
            # pad-covered -- they were silently margin-dropped and left their kicad
            # findings orphaned as false-negative alarms).
            _seg_floor, _seg_hi = effective_board_edge_clearance, effective_board_edge_clearance
            if not getattr(seg, 'graphic', False):
                _seg_floor, _seg_hi = _copper_edge_range(seg.net_id, 'track', seg.layer)
            s_viol, s_overlap, s_edge = check_segment_board_edge_poly(
                seg, edge_rings, edge_outer, edge_cutouts,
                _seg_floor, 0.0)
            if not s_viol:
                if _seg_hi > _seg_floor and check_segment_board_edge_poly(
                        seg, edge_rings, edge_outer, edge_cutouts, _seg_hi, 0.0)[0]:
                    _net = pcb_data.nets.get(seg.net_id, None)
                    _accepted_edge.append({
                        'type': 'segment-board-edge',
                        'net1': _net.name if _net else f"net_{seg.net_id}",
                        'edge': 'edge', 'item1': graphic_item_label(seg), 'layer': seg.layer,
                        'overlap_mm': 0.0,
                        'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
                        'accepted': 'edge-rule-undecided',
                    })
                continue  # no sub-rule edge graze at all
            net_name = pcb_data.nets.get(seg.net_id, None)
            net_str = net_name.name if net_name else f"net_{seg.net_id}"
            if s_edge != "off-board" and _seg_edge_all_in_pads(seg, _seg_floor):
                _accepted_edge.append({
                    'type': 'segment-board-edge', 'net1': net_str, 'edge': s_edge,
                    'item1': graphic_item_label(seg),
                    'layer': seg.layer, 'overlap_mm': s_overlap,
                    'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
                    'accepted': 'edge-exempt-pad',
                })
                continue
            if getattr(seg, 'graphic', False):
                if id(seg) in _graphic_flagged:
                    continue    # graded once, per shape, as graphic-off-board
                _grow = _graphic_row_by_seg.get(id(seg), {})
                _owner = getattr(seg, 'owner_ref', '')
                _origin = _graphic_origin(_owner)
                if (_origin == 'placement'
                        and _grow.get('owner_state') not in GRAPHIC_WAIVED_STATES
                        and (s_edge == "off-board" or s_overlap > _grade_tol(
                            effective_board_edge_clearance, clearance_margin))):
                    # #962: a graze a PART MOVE created (the owner's pose
                    # differs from --baseline). The #908 waiver is for
                    # inherited art; it cannot erase a placement-created
                    # change. Aggregated per shape after the loop.
                    _k = '%s|%s|%s' % (_owner, _grow.get('uuid', ''), _grow.get('seg_loc'))
                    _prev = _graphic_placement_grazes.get(_k)
                    if _prev is None or s_overlap > _prev['overlap_mm']:
                        _graphic_placement_grazes[_k] = {
                            'type': 'graphic-board-edge', 'net1': net_str,
                            'edge': s_edge, 'item1': graphic_item_label(seg),
                            'owner_ref': _owner,
                            'owner_state': _grow.get('owner_state', ''),
                            'origin': 'placement',
                            'layer': seg.layer, 'overlap_mm': s_overlap,
                            'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
                        }
                    continue
                # #908: a GRAPHIC near the board edge is the board author's
                # own library art -- watchy's PCB antenna runs 0.218mm into
                # its own edge zone. No routing pass can fix it (moving a
                # part's copper is precisely what #908 forbids), so counting
                # it would put a permanent, unactionable regression into every
                # corpus A/B and every review-routed-board sign-off. PUBLISHED
                # as an accepted class, not dropped -- the same
                # publish-don't-drop contract as the pad-covered class above.
                # #962: this now covers copper INSIDE the outline only (the
                # off-board part is graphic-off-board above), and the row says
                # WHY it is accepted: `origin` is inherited (unmoved against
                # --baseline), unverified (no baseline given) or board-level.
                _accepted_edge.append({
                    'type': 'segment-board-edge', 'net1': net_str,
                    'edge': s_edge, 'item1': graphic_item_label(seg),
                    'layer': seg.layer, 'overlap_mm': s_overlap,
                    'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
                    'accepted': 'immutable-graphic',
                    'owner_state': _grow.get('owner_state', ''),
                    'origin': _origin,
                })
                continue
            # not exempt -> real only if it clears the grid-quantization margin.
            # Derived from the STRICT result already computed above (identical
            # distances, only the tolerance differs) -- re-running the check at
            # the margin doubled the full outline-ring scan per segment.
            if s_edge == "off-board" or s_overlap > _grade_tol(_seg_floor, clearance_margin):
                violations.append({
                    'type': 'segment-board-edge', 'net1': net_str, 'edge': s_edge,
                    'item1': graphic_item_label(seg),
                    'layer': seg.layer, 'overlap_mm': s_overlap,
                    'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
                })
            else:
                # Strictly positive but sub-margin: grid-quantization noise
                # (ghoul 0.8um, dilemma 2-4um at the 0.20 floor). PUBLISH as
                # accepted -- kicad-cli grades the exact metric and reports
                # these, so kicad_drc_compare must subtract its finding rather
                # than alarm it as a kicad-only divergence (#448, same
                # publish-don't-drop contract as the pad-covered class above).
                _accepted_edge.append({
                    'type': 'segment-board-edge', 'net1': net_str, 'edge': s_edge,
                    'item1': graphic_item_label(seg),
                    'layer': seg.layer, 'overlap_mm': s_overlap,
                    'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
                    'accepted': 'quantization-margin',
                })
        # #962: one row per shape for a graze a part move created
        violations.extend(_graphic_placement_grazes.values())
        if not quiet:
            _acc_g = [a for a in _accepted_edge if a.get('accepted') == 'immutable-graphic']
            if _acc_g:
                from collections import Counter as _C962
                _by = _C962(a.get('origin', '?') for a in _acc_g)
                print("Footprint graphic copper grazing the edge, ACCEPTED as "
                      "immutable-graphic: %d row(s) (%s)%s" % (
                          len(_acc_g), ', '.join('%s %d' % kv for kv in sorted(_by.items())),
                          '; pass --baseline <input board> to grade grazes a part '
                          'move created' if _by.get('unverified') else ''))

        # Check vias
        for via in pcb_data.vias:
            via_matches = matching_via_nets is None or via.net_id in matching_via_nets
            if matching_via_nets is not None and not via_matches:
                continue
            # One STRICT check; the margined verdict is derived from it (same
            # distances, different tolerance -- avoids a second ring scan).
            _via_floor, _via_hi = _copper_edge_range(via.net_id, 'via')
            s_viol, s_overlap, s_edge = check_via_board_edge_poly(
                via, edge_rings, edge_outer, edge_cutouts,
                _via_floor, 0.0)
            has_violation = s_viol and (
                s_edge == "off-board"
                or s_overlap > _grade_tol(_via_floor, clearance_margin))
            if not s_viol and _via_hi > _via_floor and check_via_board_edge_poly(
                    via, edge_rings, edge_outer, edge_cutouts, _via_hi, 0.0)[0]:
                _net = pcb_data.nets.get(via.net_id, None)
                _accepted_edge.append({
                    'type': 'via-board-edge',
                    'net1': _net.name if _net else f"net_{via.net_id}", 'edge': 'edge',
                    'overlap_mm': 0.0, 'via_loc': (via.x, via.y),
                    'accepted': 'edge-rule-undecided',
                })
            if s_viol:
                net_name = pcb_data.nets.get(via.net_id, None)
                net_str = net_name.name if net_name else f"net_{via.net_id}"
            # Via-in-edge-pad exemption (#448, via analog of the ottercast
            # R7.2 segment rule): a via whose barrel lands ON an (edge-exempt)
            # pad's copper, and whose ring stays no closer to the outline than
            # the pad's own copper already is, adds no NEW edge exposure --
            # the last-resort via-in-pad rescue (#189) legitimately taps USB
            # connector pads that overhang the outline (crkbd rJ1 VBUSR).
            if s_viol and s_edge != "off-board" and _edge_pads:
                _via_edge_d = _point_to_rings_distance(via.x, via.y, edge_rings) - via.size / 2.0
                if any(point_to_pad_distance(via.x, via.y, _pd) <= via.size / 2.0 + _edge_touch_quant
                       and _ep_edge[id(_pd)] <= _via_edge_d + 1e-6
                       for _pd in _edge_pads):
                    _accepted_edge.append({
                        'type': 'via-board-edge', 'net1': net_str, 'edge': s_edge,
                        'overlap_mm': s_overlap, 'via_loc': (via.x, via.y),
                        'accepted': 'edge-exempt-pad',
                    })
                    continue
            if has_violation:
                violations.append({
                    'type': 'via-board-edge',
                    'net1': net_str,
                    'edge': s_edge,
                    'overlap_mm': s_overlap,
                    'via_loc': (via.x, via.y),
                })
            elif s_viol:
                # sub-margin graze: publish accepted (quantization; see the
                # matching segment branch above)
                _accepted_edge.append({
                    'type': 'via-board-edge', 'net1': net_str, 'edge': s_edge,
                    'overlap_mm': s_overlap, 'via_loc': (via.x, via.y),
                    'accepted': 'quantization-margin',
                })

        # ZONE/pour copper is INTENTIONALLY not edge-graded here (#513 item 18,
        # implemented in c7fb340 and then deliberately reverted). KiCad's filler
        # clips fill at the board outline by the ZONE's clearance only, so when
        # the copper_edge_clearance rule is larger the fill genuinely violates
        # it and kicad-cli flags it (healthypi_sensor's 1.8V pour, rule 0.2 vs
        # zone clearance 0.09) -- but we leave that class to the KiCad oracle
        # (kicad_drc_compare's refilled staged copy) on purpose:
        #  - our own outputs carry NO stored (filled_polygon ...) geometry, so
        #    a stored-fill check never fires on them, and grading zone OUTLINES
        #    instead manufactures phantoms (KiCad refills clip at the outline;
        #    measured: 3 phantom findings on healthypi step9, kicad-cli zero);
        #  - on human/reference boards the fab-floor-pinned grade flagged fills
        #    kicad-cli accepts (14/59 corpus originals, e.g. rc2014's 0.1mm
        #    fill vs its own 0.075 rule), inflating original_routed_violations
        #    baselines with a class kicad never confirms.
        # If this is ever revisited, grade STORED fills only, at the board's
        # OWN copper_edge_clearance (un-pinned), to fire exactly where kicad
        # fires.

        # NPTH SLOT (milled oval) holes are board edge to KiCad (#448): its edge
        # provider grades copper proximity to a slot's hole wall as
        # copper_edge_clearance, while ROUND NPTH drills stay in the
        # hole_clearance / copper-to-hole domain (verified with kicad-cli 10
        # probes on sofle_pico: a track 0.22mm from the SW25 2.8x1.5 slot flags
        # copper_edge_clearance; the same track 0.10mm from a round 3.0mm NPTH
        # flags nothing). Grade tracks and vias against each slot capsule at the
        # same effective edge clearance, with EXACT capsule distance -- these
        # breaches are often a few um (sofle SW25A: 13.5um under the 0.3 rule),
        # so ring sampling error would swallow them.
        _slot_caps = npth_slot_capsules(pcb_data)
        if _slot_caps and pcb_data.segments:
            # Reuse the copper-to-hole check's per-segment arrays when it ran
            # (slots are NPTH pads, so they are always in its holes list);
            # build them only if that block was skipped.
            if _seg_arrays is None:
                _bx1 = np.array([s.start_x for s in pcb_data.segments], dtype=np.float64)
                _by1 = np.array([s.start_y for s in pcb_data.segments], dtype=np.float64)
                _bx2 = np.array([s.end_x for s in pcb_data.segments], dtype=np.float64)
                _by2 = np.array([s.end_y for s in pcb_data.segments], dtype=np.float64)
                _bdx, _bdy = _bx2 - _bx1, _by2 - _by1
                _blen2 = _bdx * _bdx + _bdy * _bdy
                _seg_arrays = (_bx1, _by1, _bx2, _by2, _bdx, _bdy,
                               np.where(_blen2 > 0, _blen2, 1.0),
                               np.array([s.width for s in pcb_data.segments], dtype=np.float64))
            _esw = _seg_arrays[7]
            _edge_tol = _grade_tol(effective_board_edge_clearance, clearance_margin)
            # #1678: each track's and via's own floor (`_copper_edge_range`)
            _seg_floors = effective_board_edge_clearance
            if _edge_rules is not None:
                _seg_floors = np.array(
                    [(effective_board_edge_clearance if getattr(s, 'graphic', False)
                      else _copper_edge_range(s.net_id, 'track', s.layer)[0])
                     for s in pcb_data.segments], dtype=np.float64)

            for (_h1x, _h1y), (_h2x, _h2y), _hr, _slot_ref in _slot_caps:
                _d = _np_capsule_to_tracks(_h1x, _h1y, _h2x, _h2y, *_seg_arrays[:7])
                _hdx, _hdy = _h2x - _h1x, _h2y - _h1y
                _hlen2 = _hdx * _hdx + _hdy * _hdy
                _ovl = (_seg_floors + _esw / 2.0) - (_d - _hr)
                for _k in np.nonzero(_ovl > 1e-9)[0].tolist():
                    seg = pcb_data.segments[_k]
                    if matching_seg_net_set is not None and seg.net_id not in matching_seg_net_set:
                        continue
                    net_name = pcb_data.nets.get(seg.net_id, None)
                    net_str = net_name.name if net_name else f"net_{seg.net_id}"
                    _v = {
                        'type': 'segment-board-edge', 'net1': net_str,
                        'item1': graphic_item_label(seg),
                        'edge': 'npth-slot', 'layer': seg.layer,
                        'overlap_mm': float(_ovl[_k]), 'slot_ref': _slot_ref,
                        'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
                    }
                    if _ovl[_k] > _edge_tol:
                        violations.append(_v)
                    else:  # sub-margin: publish accepted (quantization)
                        _v['accepted'] = 'quantization-margin'
                        _accepted_edge.append(_v)
                for via in pcb_data.vias:
                    if matching_via_nets is not None and via.net_id not in matching_via_nets:
                        continue
                    _t = 0.0 if _hlen2 <= 0 else max(0.0, min(1.0, ((via.x - _h1x) * _hdx + (via.y - _h1y) * _hdy) / _hlen2))
                    _vd = math.hypot(via.x - (_h1x + _t * _hdx), via.y - (_h1y + _t * _hdy)) - _hr
                    _vovl = (_copper_edge_range(via.net_id, 'via')[0] + via.size / 2.0) - _vd
                    if _vovl > 1e-9:
                        net_name = pcb_data.nets.get(via.net_id, None)
                        net_str = net_name.name if net_name else f"net_{via.net_id}"
                        _v = {
                            'type': 'via-board-edge', 'net1': net_str,
                            'edge': 'npth-slot', 'overlap_mm': float(_vovl),
                            'slot_ref': _slot_ref, 'via_loc': (via.x, via.y),
                        }
                        if _vovl > _edge_tol:
                            violations.append(_v)
                        else:
                            _v['accepted'] = 'quantization-margin'
                            _accepted_edge.append(_v)

        # A line on the Margin layer: KiCad holds copper off it as off the edge
        from margin_layer import asked as _margin_asked, rows as _margin_rows
        for _it, _kind, _short in _margin_rows(
                pcb_data, [s for s in pcb_data.segments if not getattr(s, 'graphic', False)
                           and (matching_seg_net_set is None or s.net_id in matching_seg_net_set)],
                [v for v in pcb_data.vias if matching_via_nets is None or v.net_id in matching_via_nets]):
            _net = pcb_data.nets.get(_it.net_id, None)
            _v = {'type': f'{_kind}-board-edge', 'net1': _net.name if _net else f"net_{_it.net_id}", 'edge': 'Margin', 'overlap_mm': _short,
                  **(dict(via_loc=(_it.x, _it.y)) if _kind == 'via' else
                     dict(item1=graphic_item_label(_it), layer=_it.layer, seg_loc=(_it.start_x, _it.start_y, _it.end_x, _it.end_y)))}
            if _short > _grade_tol(_margin_asked(pcb_data), clearance_margin):
                violations.append(_v)
            else:
                _v['accepted'] = 'quantization-margin'
                _accepted_edge.append(_v)

        # Check pads (issue #236). Off by default: pad-to-edge violations are
        # almost always pre-existing edge-connector pads on the bare board (the
        # router never places pads), so flagging them by default just adds noise
        # to routed-board grading. Enable with --check-pad-edge to catch a
        # placement step that pushed a component off the board / into a cutout.
        if not check_pad_edge and not quiet:
            # SAY that it was not checked. The severity-ignore case one branch
            # up prints a "Skipping..." line and this one printed nothing at
            # all, so "pads are clear of the edge" and "pads were never looked
            # at" were the same output. The default is off because on a ROUTED
            # board the hits are almost always pre-existing edge connectors --
            # but that premise inverts on a placement-repair run, where a part
            # really can be pushed off the outline. One board's copper-free
            # baseline was 93 by default and 95 with the flag, and the two
            # extra violations were on precisely the two parts that run was
            # about to freeze and waive.
            print("Skipping pad-to-board-edge checks (--check-pad-edge is off; "
                  "pads are edge-exempt by default because on a routed board "
                  "the hits are usually pre-existing edge connectors). Pass it "
                  "on a board whose PLACEMENT may have moved a part off the "
                  "outline.")
        if check_pad_edge:
            if not quiet:
                # The OFF branch above announces itself and the ON branch used
                # to print nothing, so a log showed a line when the check was
                # skipped and silence when it ran. That is backwards for
                # anyone reading the log later to find out whether the
                # top-priority placement defect was looked for at all.
                print("Checking pad-to-board-edge clearances "
                      "(--check-pad-edge is on)...")
            # #1615: a .kicad_dru edge_clearance rule sets the clearance of
            # the pads it binds, as KiCad grades them; a pad an unmodelled
            # rule may bind is graded at the lower of its possible values
            from design_rules import PadEdgeRules
            try:
                pad_edge_rules = PadEdgeRules(pcb_data, pcb_file)
            except (OSError, ValueError):
                pad_edge_rules = None
            for pad_net, pads in pads_by_net.items():
                if matching_pad_nets is not None and pad_net not in matching_pad_nets:
                    continue
                for pad in pads:
                    if _pad_has_no_copper(pad):
                        continue  # No copper on this pad (pure NPTH)
                    pad_edge_floor = (pad_edge_rules.for_pad(pad, effective_board_edge_clearance)[0]
                                      if pad_edge_rules is not None
                                      else effective_board_edge_clearance)
                    has_violation, overlap, edge = check_pad_board_edge(
                        pad, pad_edge_rings, pad_edge_outer, edge_cutouts,
                        pad_edge_floor, board_bounds, clearance_margin)
                    if has_violation:
                        net_name = pcb_data.nets.get(pad_net, None)
                        net_str = net_name.name if net_name else f"net_{pad_net}"
                        violations.append({
                            'type': 'pad-board-edge',
                            'net1': net_str,
                            'edge': edge,
                            'overlap_mm': overlap,
                            'pad_ref': f"{pad.component_ref}.{pad.pad_number}",
                            'pad_loc': (pad.global_x, pad.global_y),
                        })

    # Check track widths and via/hole sizes against the fab floor (issue #176).
    # Unlike the clearance checks these are per-object (one net), so the net filter
    # applies to that single net.
    if check_sizes:
        if not quiet:
            print("Checking track widths and via/hole sizes...")
        for seg in pcb_data.segments:
            if matching_net_ids is not None and seg.net_id not in matching_net_ids:
                continue
            if getattr(seg, 'graphic', False):
                # Footprint / board graphic copper (#908, #337): a filled
                # fp_poly's STROKE is an outline width, not a track width --
                # the copper is the fill. KiCad's track_width constraint
                # applies to PCB_TRACK only, never to a shape, so grading
                # the perimeter segments here manufactured 8 permanent
                # 'track-width' rows on a SOT-89 tab (run 26, esp_prog).
                continue
            _tf = _track_floor(seg)
            too_thin, shortfall = check_track_width(seg, _tf, size_margin)
            if too_thin:
                net_name = pcb_data.nets.get(seg.net_id, None)
                net_str = net_name.name if net_name else f"net_{seg.net_id}"
                violations.append({
                    'type': 'track-width',
                    'net1': net_str,
                    'layer': seg.layer,
                    'width': seg.width,
                    'min_width': _tf,
                    'shortfall_mm': shortfall,
                    'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
                })
            _tc = _track_ceiling(seg)
            if _tc is not None and seg.width > _tc + max(size_margin, SIZE_EPS_MM):
                violations.append({
                    'type': 'track-width',
                    'net1': (pcb_data.nets[seg.net_id].name if seg.net_id in pcb_data.nets
                             else f"net_{seg.net_id}"),
                    'layer': seg.layer,
                    'width': seg.width,
                    'max_width': _tc,
                    'shortfall_mm': seg.width - _tc,
                    'seg_loc': (seg.start_x, seg.start_y, seg.end_x, seg.end_y),
                })
        for via in pcb_data.vias:
            if matching_net_ids is not None and via.net_id not in matching_net_ids:
                continue
            _vd, _vh = _via_floors(via)
            dia_bad, drill_bad, dia_short, drill_short = check_via_size(
                via, _vd, _vh, size_margin)
            _ring_floor = _via_ring_floor(via)
            ring_bad, ring_short = check_via_annular(via, _ring_floor,
                                                     size_margin)
            if ring_bad:
                net_name = pcb_data.nets.get(via.net_id, None)
                violations.append({
                    'type': 'via-annular',
                    'net1': net_name.name if net_name else f"net_{via.net_id}",
                    'size': via.size,
                    'drill': via.drill,
                    'ring': (via.size - via.drill) / 2.0,
                    'min_ring': _ring_floor,
                    'shortfall_mm': ring_short,
                    'via_loc': (via.x, via.y),
                })
            if dia_bad or drill_bad:
                net_name = pcb_data.nets.get(via.net_id, None)
                net_str = net_name.name if net_name else f"net_{via.net_id}"
                if dia_bad:
                    violations.append({
                        'type': 'via-size',
                        'net1': net_str,
                        'size': via.size,
                        'min_size': _vd,
                        'shortfall_mm': dia_short,
                        'via_loc': (via.x, via.y),
                        **({'via_type': 'micro'}
                           if getattr(via, 'via_type', None) == 'micro' else {}),
                        **({'laser_drilled': True} if _size_rules is not None
                           and _size_rules.via_laser_drilled(via) else {}),
                    })
                if drill_bad:
                    violations.append({
                        'type': 'via-drill-size',
                        'net1': net_str,
                        'drill': via.drill,
                        'min_drill': _vh,
                        'shortfall_mm': drill_short,
                        'via_loc': (via.x, via.y),
                        **({'via_type': 'micro'}
                           if getattr(via, 'via_type', None) == 'micro' else {}),
                        **({'laser_drilled': True} if _size_rules is not None
                           and _size_rules.via_laser_drilled(via) else {}),
                        # #502: the drill against the board it is plated through
                        **({'aspect_ratio': round(_thick / via.drill, 2),
                            'max_aspect_ratio': _aspect, 'board_thickness_mm': _thick}
                           if _aspect and via.drill > 0
                           and getattr(via, 'via_type', 'through') == 'through' else {}),
                    })

    if via_in_paste:
        _via_in_paste_pass(pcb_data, matching_via_nets, _baseline_pd, violations,
                           _accepted_edge, quiet)
        # (and, of the solder mask, copper in the opening of another net's pad)
        _mask_opening_pass(pcb_data, matching_net_ids, _baseline_pd, _accepted_edge, quiet)
        # (and vias in the opening of a pad of their own net)
        _via_beside_own_pad_pass(pcb_data, matching_via_nets, _baseline_pd, _accepted_edge, quiet)
    _keepout_pass(pcb_data, routing_layers, matching_net_ids, _baseline_pd,
                  violations, _accepted_edge,
                  _grade_tol(clearance, clearance_margin), quiet)
    # #1831: each pass names the rules it could not grade in its summary
    for _summary in (
            _length_rule_pass(pcb_file, pcb_data, matching_net_ids, violations, quiet),
            _via_count_rule_pass(pcb_file, pcb_data, matching_net_ids, violations, quiet),
            _pair_rule_pass(pcb_file, pcb_data, matching_net_ids, violations, quiet, coupling_detail=True),
            _disallow_rule_pass(pcb_file, pcb_data, routing_layers, matching_net_ids,
                                violations, quiet)):
        for _nm, _e in sorted(((_summary or {}).get('not_graded') or {}).items()):
            _note_not_graded(_e['kind'], _nm, _e['reason'], _e.get('nets'))

    # #1306: ONE footprint's own pads, graded as KiCad grades them. A contact
    # between two of its pads on different nets is a `pad-pad` violation
    # (KiCad: shorting_items, or clearance at actual 0 against a no-net pad)
    # -- steppenprobe U1, whose pads the placement writer left at their old
    # angle (#1305), shipped 164 of them graded clean. One the --baseline
    # board's same footprint already had is accepted as inherited: five of
    # the stress corpus's 478 human boards ship such contacts by design (a
    # Kelvin shunt with no tie group, USB-C pads of one pin, shield tabs and
    # thermal-via pads with no net). A pair merely closer than clearance is
    # library pad geometry no placement or routing step changes; KiCad
    # reports it as `clearance` and it is counted here, not graded.
    _own_reach = max([clearance] + list(_ncl_by_id.values())
                     + list((_lcl or {}).values())
                     + [getattr(pd, 'local_clearance', 0.0) or 0.0
                        for fp in pcb_data.footprints.values()
                        for pd in fp.pads])
    _own = footprint_own_pad_census(
        pcb_data, clearance, routing_layers,
        clearance_of=lambda a, b: _pad_pair_cl(a, b.net_id, other_pad=b,
                                               other_type='pad'),
        clearance_margin=clearance_margin, reach=_own_reach)['rows']
    if matching_net_ids is not None:
        _own = [r for r in _own if r['net_id_a'] in matching_net_ids
                or r['net_id_b'] in matching_net_ids]
    _own_inherited = set()
    if _baseline_pd is not None and any(r['contact'] for r in _own):
        _own_inherited = {
            (r['ref'], r['index_a'], r['index_b'])
            for r in footprint_own_pad_census(
                _baseline_pd, contacts_only=True,
                routing_layers=routing_layers)['rows']}
    _own_gaps = 0
    _own_counts = {'violation': 0, 'inherited': 0}
    # #1628: the gaps are not graded (no placement or routing step changes
    # library pad geometry), but each one is a `clearance` ERROR in KiCad's
    # own DRC, so it is published: an accepted row per pair (WARNINGS below,
    # a --json count, board_score's and check_complete's disclosure, and its
    # own channel in kicad_drc_compare), at KiCad's severity for the check.
    _own_gap_rows = []
    _own_proj_sev = project_rule_severities(pcb_file)
    if severity_overrides:
        _own_proj_sev = dict(_own_proj_sev, **severity_overrides)
    _own_gap_sev = effective_severity('clearance', None, _own_proj_sev)
    # #1706: a .kicad_dru clearance rule the channels above do not model
    # (an insideCourtyard() scope, say) may decide a pair KiCad then does not
    # report; ask it before publishing the pair as a certain KiCad error.
    _own_rule = _own_gap_rule_pass(pcb_file, pcb_data, _board_copper, _unmodelled_clr,
                                   _own, routing_layers, clearance_margin)
    _own_cleared = {}
    for r in _own:
        if not r['contact']:
            _own_gaps += 1
            _rr = _own_rule.get((r['ref'], r['index_a'], r['index_b']))
            if _rr is not None and _rr['state'] == 'cleared':
                _own_cleared[_rr['rule']] = _own_cleared.get(_rr['rule'], 0) + 1
                continue
            _req = r['required_mm']
            _sev = _own_gap_sev
            if _rr is not None and _rr['state'] == 'priced':
                _req = _rr['required_mm']
                if _rr['severity'] == 'warning' and _sev == 'error':
                    _sev = 'warning'
            if _sev != 'ignore':
                _row = {
                    'type': 'pad-pad', 'own_footprint': True,
                    'accepted': 'own-footprint-gap',
                    'kicad_severity': _sev,
                    'net1': r['net_a'] or f"net_{r['net_id_a']}",
                    'net2': r['net_b'] or f"net_{r['net_id_b']}",
                    'no_net': r['no_net'], 'layer': r['layer'],
                    'overlap_mm': round(r['overlap_mm'] + _req - r['required_mm'], 4),
                    'required_mm': _req,
                    'gap_mm': round(r['required_mm'] - r['overlap_mm'], 4),
                    'pad_ref': f"{r['ref']}.{r['pad_a']}",
                    'pad_ref2': f"{r['ref']}.{r['pad_b']}",
                    'pad_loc': r['pad_loc_a'], 'pad_loc2': r['pad_loc_b'],
                    'closest_pt': r['closest_pt']}
                if _rr is not None and _rr['state'] == 'priced':
                    _row['rule'] = _rr['rule']
                elif _rr is not None:
                    # KiCad may not report it: the rule decides on a term
                    # this grader cannot read (#1528's tag)
                    _row['unverified_rule'] = _rr['rule']
                    _row['unverified_binds'] = 'maybe'
                _own_gap_rows.append(_row)
            continue
        _v = _mark_required({
            'type': 'pad-pad',
            'own_footprint': True,
            'net1': r['net_a'] or f"net_{r['net_id_a']}",
            'net2': r['net_b'] or f"net_{r['net_id_b']}",
            'no_net': r['no_net'],
            'layer': r['layer'],
            'overlap_mm': r['overlap_mm'],
            'pad_ref': f"{r['ref']}.{r['pad_a']}",
            'pad_ref2': f"{r['ref']}.{r['pad_b']}",
            'pad_loc': r['pad_loc_a'],
            'pad_loc2': r['pad_loc_b'],
            'closest_pt': r['closest_pt'],
        }, r['required_mm'])
        if (r['ref'], r['index_a'], r['index_b']) in _own_inherited:
            _v['accepted'] = 'inherited-own-pad-contact'
            _accepted_edge.append(_v)
            _own_counts['inherited'] += 1
        else:
            violations.append(_v)
            _own_counts['violation'] += 1
    _accepted_edge.extend(_own_gap_rows)
    if not quiet and (_own_gaps or any(_own_counts.values())):
        print("Pads of one footprint (#1306): %d in contact on different nets "
              "(violations), %d inherited from --baseline (accepted); %d "
              "pair(s) closer than clearance without touching -- library pad "
              "geometry KiCad reports as `clearance`, not graded here%s%s"
              % (_own_counts['violation'], _own_counts['inherited'], _own_gaps,
                 ' (listed under WARNINGS)' if _own_gap_rows else '',
                 '; pass --baseline <input board> to accept the contacts its '
                 'footprints already had' if _own_counts['violation']
                 and _baseline_pd is None else ''))
    if not quiet and _own_cleared:
        # #1706: the rule decides them, so KiCad reports none
        print(f"  {sum(_own_cleared.values())} of those pair(s) are cleared by a "
              f".kicad_dru rule KiCad applies to them ("
              + ', '.join(f"'{n}' {c}" for n, c in sorted(_own_cleared.items()))
              + ": the gap meets the rule, or the rule's severity is ignore; a "
                "courtyard term is read as that footprint's own pads) -- KiCad "
                "reports none of them, so they are not listed")

    # #1528: a clearance item graded at the class or layer value that an
    # UNMODELLED .kicad_dru clearance rule (insideCourtyard(), a layer clause
    # beside a name term, ...) may relax to a value its gap meets is a
    # violation this grader cannot stand behind: it stays counted, and is
    # tagged with the rule (`unverified_rule`) and counted apart, so the
    # ordinary class violations and the ones KiCad may not report are told
    # apart. The rule itself stays NOT GRADED above.
    _unverified_rule_pass(pcb_file, pcb_data, _board_copper, _unmodelled_clr,
                          violations, clearance, clearance_margin, quiet)

    # #1626: grade at the severity KiCad gives each finding. A .kicad_dru
    # rule's own `(severity warning)`, or the project's `rule_severities`
    # set to warning, makes it a KiCad WARNING: listed below under WARNINGS
    # and accepted (out of the exit code and of board_score's `blocking`). A
    # project `ignore` is a check KiCad does not run: dropped, and counted on
    # one line. Unset stays an error.
    violations, _sev_warn, _sev_ignored = _severity_pass(
        pcb_file, pcb_data, violations, clearance, severity_overrides, _chan,
        _pair_base, _lcl, _pad_copper, _board_copper, _size_rules,
        graded_floors={**{t: hole_to_hole_clearance for t in DRILL_SPACING_TYPES},
                       **{t: effective_board_edge_clearance
                          for t, k in KICAD_SEVERITY_KEY.items()
                          if k == 'copper_edge_clearance'}},
        courtyards=_courtyards)
    _accepted_edge.extend(_sev_warn)
    _accepted_edge.extend(_sev_ignored)
    if not quiet and _sev_ignored:
        from collections import Counter as _C1626
        _by = _C1626((r['type'], r['severity_source']) for r in _sev_ignored)
        print(f"SEVERITY IGNORE: {len(_sev_ignored)} finding(s) the board's own "
              f"severities set to ignore, a check KiCad does not run -- not "
              f"counted: " + ', '.join(f"{t} x{c} ({s})"
                                       for (t, s), c in sorted(_by.items())))

    # Same-net COPPER overlaps are not DRC failures: same-net copper is allowed
    # to overlap (KiCad's own DRC permits it -- it only enforces clearance between
    # DIFFERENT nets). This covers both same-net segment crossings AND same-net
    # via-to-via copper clearance (two vias on the same net may touch -- e.g. a
    # plane stitching via next to a tap via). They are at most cosmetic clutter,
    # so report them as warnings and keep them out of the violation count / exit
    # status. (Same-net DRILL hole-to-hole checks -- 'via-drill-hole',
    # 'pad-drill-via-drill-same-net' -- stay violations: drill spacing is a real
    # fab constraint independent of net.)
    # Same-net SOFT JOINTS ('segment-endpoint-gap') are a COUNTED violation
    # (#320 step 3, promoted after #318/#322 drove the corpus to zero): a
    # dangling free end held only by cap overlap is a fragile near-open --
    # electrically connected today, an open after etch tolerance/rework. The
    # repair pipeline (close_soft_joints + the neck/strict gates) now prevents
    # or bridges every corpus instance, so a surviving one is a real defect
    # the run must fail on.
    #
    # EXCEPT the sub-coincidence band: a gap at or below COINCIDENCE_TOL
    # (0.02mm, connectivity.py -- THE strict tolerance) is quantization-level
    # contact that every gate and cleanup pass deliberately treats as
    # CONNECTED (so nothing will ever "fix" it), and the caps overlap by far
    # more than any etch tolerance. Counting those would fail boards on gaps
    # the pipeline defines as joined; report them as a warning instead
    # (kuchen /USBH_DN: 0.010mm gap, 0.102mm cap overlap).
    from connectivity import COINCIDENCE_TOL as _COINC_TOL
    _samenet_copper = ('segment-crossing-same-net', 'via-via-same-net')
    seg_warns = [v for v in violations if v['type'] == 'segment-crossing-same-net']
    viavia_warns = [v for v in violations if v['type'] == 'via-via-same-net']
    subcoinc_warns = [v for v in violations if v['type'] == 'segment-endpoint-gap'
                      and v.get('gap_mm', 1.0) <= _COINC_TOL + 1e-9]
    warnings = ([v for v in violations if v['type'] in _samenet_copper]
                + subcoinc_warns)
    _warn_ids = {id(v) for v in warnings}
    violations = [v for v in violations if id(v) not in _warn_ids]

    own_copper = [a for a in _accepted_edge
                  if a.get('accepted') == 'footprint-own-copper']
    tie_order = [a for a in _accepted_edge if a.get('accepted') == 'net-tie-order']
    forced = [a for a in _accepted_edge if a.get('accepted') == 'forced-contact' and not {'own_pad_ref', 'ring_mm'} & a.keys()]
    in_ring = [a for a in _accepted_edge if 'ring_mm' in a]
    overlaid = [a for a in _accepted_edge if 'own_pad_ref' in a]
    own_hole = [a for a in _accepted_edge if a.get('accepted') == 'own-part-hole']

    def _warn_note():
        _nw = (len(warnings) + len(own_copper) + len(_sev_warn) + len(_own_gap_rows)
               + len(tie_order) + len(forced) + len(overlaid) + len(own_hole) + len(in_ring))
        if _nw:
            print(f"\nWARNINGS ({_nw}, not DRC failures):")
            if own_hole:
                # hole_rule_grade: a part's own copper against its own pad's hole
                from collections import Counter as _Coh
                _by = _Coh(a['hole_ref'] for a in own_hole)
                print(f"  THE PART'S OWN DRAWING: {len(own_hole)} copper-to-hole pair(s) of a part's own copper "
                      f"against the hole of its own pad ({', '.join(f'{r} x{c}' for r, c in sorted(_by.items()))}). "
                      f"Both move with the part, so no pose can create or remove it; KiCad reports each as "
                      f"hole_clearance (behind a failing copper row of the same pair, only under "
                      f"--all-track-errors)")
            if in_ring:
                # Pad.ring_in_pad: what KiCad reports at a pad with a hole in its middle that asks more room than the pad is wide
                _by = sorted({f"{a['pad_ref']} ({a['ring_mm']:g} mm round its hole)" for a in in_ring})
                print(f"  A HOLE IN THE PAD: {len(in_ring)} contact(s) with a pad in whose middle a hole of the part asks more "
                      f"room round itself than the pad is wide ({', '.join(_by)}). No copper reaches such a pad without coming "
                      f"nearer to the hole; every other net keeps that room. KiCad reports each as hole_clearance")
            if overlaid:
                # PCBData.overlaid_pads: what KiCad reports where the board as given has two parts' pads on each other
                _by = sorted({f"{a['own_pad_ref']} on {a['pad_ref']}" for a in overlaid})
                print(f"  TWO PARTS' PADS ON EACH OTHER: {len(overlaid)} contact(s) of a track with a pad that one of "
                      f"its own net lies on as the board is given ({', '.join(_by)}). The two are one piece of copper "
                      f"before the track; it touches no other copper of that pad's net or part. KiCad reports each, as "
                      f"shorting_items or as clearance at actual 0")
            if forced:
                # forced_pad_windows: what KiCad reports at a pad the part's own copper covers
                from collections import Counter as _Cfc
                _by = _Cfc(a['pad_ref'] for a in forced)
                print(f"  FORCED BY THE FOOTPRINT: {len(forced)} contact(s) at a pad its part's own copper covers "
                      f"while touching another of the part's nets ({', '.join(f'{r} x{c}' for r, c in sorted(_by.items()))}). "
                      f"No copper reaches such a pad without touching that copper, so the footprint, not the route, "
                      f"makes the contact; the copper stands off the rest of the shape by the clearance. KiCad "
                      f"reports each, as shorting_items or as clearance at actual 0")
            if tie_order:
                # #1737: what KiCad 10 reports that check_drc accepts
                from collections import Counter as _C1737
                _by = _C1737(a['pad_ref'] for a in tie_order)
                print(f"  NET-TIE LANDINGS: {len(tie_order)} contact(s) at a net-tie "
                      f"pad the footprint nests inside its partner pad "
                      f"({', '.join(f'{r} x{c}' for r, c in sorted(_by.items()))}). "
                      f"No copper reaches such a pad without touching the partner, "
                      f"so the footprint, not the route, makes the contact. KiCad "
                      f"10 reports each as {'/'.join(sorted({a['kicad_class'] for a in tie_order}))} "
                      f"because the track's uuid sorts after the partner pad's: at a "
                      f"partner that is not a plain rect it waives a net-tie contact "
                      f"only in the other order")
            if _own_gap_rows:
                # #1628: the count line is what board_score reads.
                _ng = sum(1 for r in _own_gap_rows if r['kicad_severity'] == 'error')
                # #1706: the pairs a rule this grader cannot fully read may clear
                _maybe = {}
                for r in _own_gap_rows:
                    if r.get('unverified_rule'):
                        _maybe[r['unverified_rule']] = _maybe.get(r['unverified_rule'], 0) + 1
                print(f"  LIBRARY PAD GAPS: {len(_own_gap_rows)} pair(s) of one "
                      f"footprint's pads on different nets closer than their "
                      f"clearance without touching -- KiCad reports each as a "
                      f"`clearance` {'error' if _ng else 'warning'}"
                      + (f" (up to {len(_own_gap_rows)}: {sum(_maybe.values())} "
                         f"may be cleared by a .kicad_dru rule decided by a term "
                         f"check_drc cannot read -- "
                         + ', '.join(f"'{n}' {c}" for n, c in sorted(_maybe.items()))
                         + ")" if _maybe else '')
                      + ", and no "
                      f"placement or routing step can clear it. What can: a "
                      f".kicad_dru clearance rule binding the pair (KiCad's last "
                      f"matching rule decides; a courtyard term is read as that "
                      f"footprint's own pads), a pad or footprint (clearance) "
                      f"override, or a net-tie pad group:")
                _lim = (len(_own_gap_rows) if max_print is None or max_print <= 0
                        else max_print)
                for r in _own_gap_rows[:_lim]:
                    print(f"    {r['pad_ref']} [{r['net1']}] | {r['pad_ref2']} "
                          f"[{r['net2']}] on {r['layer'] or '?'}: gap "
                          f"{r['gap_mm']:.4f}mm < {r['required_mm']:.4f}mm"
                          + (f" (rule '{r['rule']}')" if r.get('rule') else '')
                          + (f" (may be cleared by rule '{r['unverified_rule']}')"
                             if r.get('unverified_rule') else ''))
                if len(_own_gap_rows) > _lim:
                    print(f"    ... and {len(_own_gap_rows) - _lim} more "
                          f"(use --max-print 0 to show all)")
            if _sev_warn:
                # #1626: KiCad reports these as warnings, at the board's own
                # severity. The count line is what board_score reads.
                from collections import Counter as _C1626w
                _byw = _C1626w((r['type'], r['severity_source']) for r in _sev_warn)
                print(f"  SEVERITY WARNING: {len(_sev_warn)} finding(s) the board's "
                      f"own severities make warnings in KiCad -- reported, not "
                      f"counted: " + ', '.join(f"{t} x{c} ({s})"
                                               for (t, s), c in sorted(_byw.items())))
                _lim = (len(_sev_warn) if max_print is None or max_print <= 0
                        else max_print)
                for r in _sev_warn[:_lim]:
                    _at = next((r[k] for k in ('loc1', 'via_loc', 'pad_loc',
                                               'seg_loc', 'cross_point')
                                if r.get(k)), None)
                    print(f"    {r['type']} {r.get('net1', '')}"
                          + (f" <-> {r['net2']}" if r.get('net2') else '')
                          + (f" at ({_at[0]:.2f},{_at[1]:.2f})" if _at else '')
                          + f" [{r['severity_source']}]")
            if own_copper:
                # #995: KiCad gives a footprint's graphic copper no net, so it
                # raises each of these in the user's own DRC run.
                from collections import Counter as _C995
                _by995 = _C995((a['owner'], a['net1']) for a in own_copper)
                _holes995 = sum(1 for a in own_copper if a.get('kicad_class') == 'hole_clearance')
                print(f"  footprint own copper: {len(own_copper)} contact(s) "
                      f"between a part's net-less copper and its own pad's net "
                      f"({', '.join(f'{o} {n} x{c}' for (o, n), c in sorted(_by995.items()))}). "
                      f"Not a short -- the copper is that pad's -- but KiCad's DRC "
                      f"reports them as shorting_items (clearance short of "
                      f"contact) against <no net>, one per pair of items"
                      + (f"; {_holes995} of them a hole of that net, which KiCad reports as "
                         f"hole_clearance (behind a failing copper row of the same pair, only "
                         f"under --all-track-errors)" if _holes995 else ''))
            if subcoinc_warns:
                print(f"  sub-coincidence endpoint gap: {len(subcoinc_warns)} "
                      f"(<= {_COINC_TOL}mm -- quantization-level; treated as "
                      f"connected by routing and cleanup)")
            if seg_warns:
                print(f"  same-net self-crossing: {len(seg_warns)} (same-net copper overlap; "
                      f"permitted by KiCad DRC)")
            if viavia_warns:
                print(f"  same-net via-via: {len(viavia_warns)} (same-net copper overlap; "
                      f"permitted by KiCad DRC -- drill hole-to-hole checked separately)")

    # Report violations. #383: print_summary=False lets an IN-PROCESS caller
    # (kicad_drc_compare.run_check_drc, run under a ThreadPoolExecutor) get the
    # violations back WITHOUT this quiet-summary print -- the old caller wrapped
    # the call in a process-global redirect_stdout, which under concurrency
    # swallowed other worker threads' result lines into its buffer.
    # #1333: SILENT in the failure path too. It used to skip only the OK
    # line and then fall through to the full listing below, so
    # kicad_drc_compare --baseline printed the BASELINE board's listing,
    # unlabelled, at the head of the graded board's report (a pile: 729
    # pad-pad items over a graded board that was clean). The caller owns
    # the report; it has the violations it was handed.
    if quiet:
        if violations:
            if print_summary:
                print(f"FAILED ({len(violations)} violations)")
                if _scope_note:
                    print(f"NOTE: {_scope_note}")
            else:
                if debug_output:
                    write_debug_lines(pcb_file, violations, clearance)
                return violations + _accepted_edge
        else:
            if print_summary:
                _notes = ([f"{len(warnings)} same-net copper warning(s)"] if warnings else []) \
                    + ([f"{len(own_copper)} footprint own-copper contact(s) KiCad reports"]
                       if own_copper else []) \
                    + ([f"{len(_sev_warn)} finding(s) KiCad reports as warnings "
                        f"(the board's own severities)"] if _sev_warn else []) \
                    + ([f"{len(_own_gap_rows)} library pad pair(s) of one footprint "
                        f"KiCad reports as clearance"] if _own_gap_rows else [])
                print(("NO NETS GRADED" if net_patterns and not matching_net_ids
                       else "OK") + (f" ({'; '.join(_notes)})" if _notes else ""))
                if _scope_note:
                    print(f"NOTE: {_scope_note}")
            return violations + _accepted_edge

    # Print detailed results (always for non-quiet, or when violations in quiet mode)
    if not quiet or violations:
        print("\n" + "=" * 60 if not quiet else "=" * 60)
        if violations:
            print(f"FOUND {len(violations)} DRC VIOLATIONS:\n")

            # Group by type
            by_type = {}
            for v in violations:
                t = v['type']
                if t not in by_type:
                    by_type[t] = []
                by_type[t].append(v)

            # Per-type print cap. max_print <= 0 means print every violation
            # (issue #93: a fixed cap silently dropped most of a long list).
            limit = len(violations) if max_print is not None and max_print <= 0 else max_print
            for vtype, vlist in by_type.items():
                # CONTACT count per type. `[SHORT]` is printed at exactly one
                # place in this file, inside the pad-pad branch, so it cannot
                # name a track touching a pad -- two boards differing by a
                # power-rail short reported identical totals AND identical
                # pad-pad short counts, because every differing contact was
                # pad-segment. Only a per-type contact figure separates them,
                # and the JSON already carries it as `contacts_by_type`.
                _nc = len(vlist) if vtype in CONTACT_TYPES else sum(
                          1 for v in vlist
                          if isinstance(v.get('overlap_mm'), (int, float))
                          and v['overlap_mm'] >= (
                              v['required_mm']
                              if isinstance(v.get('required_mm'), (int, float))
                              else clearance))
                _ct = f" -- {_nc} in CONTACT" if _nc else ""
                print(f"\n{vtype.upper()} violations ({len(vlist)}){_ct}:")
                print("-" * 40)
                for v in vlist[:limit]:  # Show first `limit` of each type
                    if vtype in ('segment-segment', 'segment-segment-track-rule'):
                        print(f"  {v['net1']}{_fmt_item(v, 'item1')} <-> "
                              f"{v['net2']}{_fmt_item(v, 'item2')}"
                              + _no_net_note(v))
                        print(f"    Layer: {v['layer']}, Overlap: {v['overlap_mm']:.3f}mm")
                        if v.get('track_rule'):
                            print(f"    Track rule: '{v['track_rule']}' (floor-governed pair)")
                        print(f"    Seg1: ({v['loc1'][0]:.2f},{v['loc1'][1]:.2f})-({v['loc1'][2]:.2f},{v['loc1'][3]:.2f})")
                        print(f"    Seg2: ({v['loc2'][0]:.2f},{v['loc2'][1]:.2f})-({v['loc2'][2]:.2f},{v['loc2'][3]:.2f})")
                    elif vtype == 'via-segment':
                        print(f"  Via:{v['net1']} <-> "
                              f"Seg:{v['net2']}{_fmt_item(v, 'item2')}")
                        print(f"    Layer: {v['layer']}, Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Via: ({v['via_loc'][0]:.2f},{v['via_loc'][1]:.2f})")
                        print(f"    Seg: ({v['seg_loc'][0]:.2f},{v['seg_loc'][1]:.2f})-({v['seg_loc'][2]:.2f},{v['seg_loc'][3]:.2f})")
                    elif vtype == 'via-via':
                        print(f"  {v['net1']} <-> {v['net2']}")
                        print(f"    Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Via1: ({v['loc1'][0]:.2f},{v['loc1'][1]:.2f})")
                        print(f"    Via2: ({v['loc2'][0]:.2f},{v['loc2'][1]:.2f})")
                    elif vtype in ('segment-crossing', 'segment-crossing-same-net'):
                        print(f"  {v['net1']}{_fmt_item(v, 'item1')} <-> "
                              f"{v['net2']}{_fmt_item(v, 'item2')}"
                              + _no_net_note(v))
                        print(f"    Layer: {v['layer']}, Cross at: ({v['cross_point'][0]:.3f},{v['cross_point'][1]:.3f})")
                        print(f"    Seg1: ({v['loc1'][0]:.2f},{v['loc1'][1]:.2f})-({v['loc1'][2]:.2f},{v['loc1'][3]:.2f})")
                        print(f"    Seg2: ({v['loc2'][0]:.2f},{v['loc2'][1]:.2f})-({v['loc2'][2]:.2f},{v['loc2'][3]:.2f})")
                    elif vtype == 'segment-endpoint-gap':
                        print(f"  {v['net1']} (same-net soft joint)")
                        print(f"    Layer: {v['layer']}, endpoint gap: {v['gap_mm']:.3f}mm "
                              f"(cap overlap only {v['overlap_mm']:.3f}mm)")
                        print(f"    Ends: ({v['loc1'][0]:.3f},{v['loc1'][1]:.3f}) <-> "
                              f"({v['loc2'][0]:.3f},{v['loc2'][1]:.3f})")
                    elif vtype == 'pad-segment':
                        print(f"  Pad:{v['net1']} ({v['pad_ref']}) <-> "
                              f"Seg:{v['net2']}{_fmt_item(v, 'item2')}"
                              + _no_net_note(v))
                        print(f"    Layer: {v['layer']}, Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Pad: ({v['pad_loc'][0]:.2f},{v['pad_loc'][1]:.2f})")
                        print(f"    Seg: ({v['seg_loc'][0]:.2f},{v['seg_loc'][1]:.2f})-({v['seg_loc'][2]:.2f},{v['seg_loc'][3]:.2f})")
                    elif vtype == 'pad-via':
                        print(f"  Pad:{v['net1']} ({v['pad_ref']}) <-> Via:{v['net2']}")
                        print(f"    Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Pad: ({v['pad_loc'][0]:.2f},{v['pad_loc'][1]:.2f})")
                        print(f"    Via: ({v['via_loc'][0]:.2f},{v['via_loc'][1]:.2f})")
                    elif vtype == 'pad-pad':
                        short = (" [SHORT]" if v['overlap_mm'] >= clearance
                                 and not v.get('no_net') else "")
                        print(f"  Pad:{v['net1']} ({v['pad_ref']}) <-> Pad:{v['net2']} ({v['pad_ref2']}){short}")
                        print(f"    Layer: {v['layer']}, Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Pad1: ({v['pad_loc'][0]:.2f},{v['pad_loc'][1]:.2f})")
                        print(f"    Pad2: ({v['pad_loc2'][0]:.2f},{v['pad_loc2'][1]:.2f})")
                    elif vtype == 'via-drill-hole':
                        print(f"  Via:{v['net1']} <-> Via:{v['net2']} (drill hole clearance)")
                        print(f"    Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Via1: ({v['loc1'][0]:.2f},{v['loc1'][1]:.2f})")
                        print(f"    Via2: ({v['loc2'][0]:.2f},{v['loc2'][1]:.2f})")
                    elif vtype in ('pad-drill-via-drill', 'pad-drill-via-drill-same-net'):
                        same_net_msg = " [SAME NET]" if vtype.endswith('same-net') else ""
                        print(f"  Pad:{v['net1']} ({v['pad_ref']}) <-> Via:{v['net2']} (drill hole clearance){same_net_msg}")
                        print(f"    Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Pad: ({v['pad_loc'][0]:.2f},{v['pad_loc'][1]:.2f})")
                        print(f"    Via: ({v['via_loc'][0]:.2f},{v['via_loc'][1]:.2f})")
                    elif vtype == 'track-hole':
                        print(f"  Hole:{v['net1']} ({v['hole_ref']}) <-> Track:{v['net2']} (copper-to-hole)")
                        print(f"    Layer: {v['layer']}, Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Hole: ({v['hole_loc'][0]:.2f},{v['hole_loc'][1]:.2f})")
                        print(f"    Seg: ({v['seg_loc'][0]:.2f},{v['seg_loc'][1]:.2f})-({v['seg_loc'][2]:.2f},{v['seg_loc'][3]:.2f})")
                    elif vtype == 'via-hole':
                        print(f"  Hole:{v['net1']} ({v['hole_ref']}) <-> Via:{v['net2']} (copper-to-hole)")
                        print(f"    Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Hole: ({v['hole_loc'][0]:.2f},{v['hole_loc'][1]:.2f})")
                        print(f"    Via: ({v['via_loc'][0]:.2f},{v['via_loc'][1]:.2f})")
                    elif vtype == 'pad-hole':
                        print(f"  Hole:{v['net1']} ({v['hole_ref']}) <-> Pad:{v['net2']} "
                              f"({v['pad_ref']}) (copper-to-hole)")
                        print(f"    Layer: {v['layer']}, Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Hole: ({v['hole_loc'][0]:.2f},{v['hole_loc'][1]:.2f})")
                        print(f"    Pad: ({v['pad_loc'][0]:.2f},{v['pad_loc'][1]:.2f})")
                    elif vtype == 'physical-hole':
                        what = {'pad': 'Pad', 'via': 'Via', 'track': 'Track'}[v['item']]
                        print(f"  Hole:{v['net1']} ({v['hole_ref']}) <-> {what}:{v['net2']}"
                              + (f" ({v['item_ref']})" if v['item_ref'] else '') + f" ({v['required_source']})")
                        print(f"    Layer: {v['layer']}, {v['gap_mm']:.3f}mm from the hole, {v['required_mm']:g}mm asked")
                        print(f"    Hole: ({v['hole_loc'][0]:.2f},{v['hole_loc'][1]:.2f})")
                        print(f"    {what}: ({v['item_loc'][0]:.2f},{v['item_loc'][1]:.2f})")
                    elif vtype == 'segment-board-edge':
                        where = _edge_phrase(v['edge'])
                        print(f"  {v['net1']}{_fmt_item(v, 'item1')} {where}")
                        print(f"    Layer: {v['layer']}, Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Seg: ({v['seg_loc'][0]:.2f},{v['seg_loc'][1]:.2f})-({v['seg_loc'][2]:.2f},{v['seg_loc'][3]:.2f})")
                    elif vtype == 'graphic-off-board':
                        print(f"  {v['item1']} [{v['owner_state']}] footprint copper reaches "
                              f"{v['overrun_mm']:.3f}mm PAST the board outline")
                        print(f"    Layer: {v['layer']}, shape: {v['kind'] or '?'}")
                        print(f"    Worst seg: ({v['seg_loc'][0]:.2f},{v['seg_loc'][1]:.2f})-({v['seg_loc'][2]:.2f},{v['seg_loc'][3]:.2f})")
                    elif vtype == 'graphic-board-edge':
                        where = _edge_phrase(v['edge'])
                        print(f"  {v['item1']} [{v['owner_state']}] {where} -- the part MOVED "
                              f"against --baseline (placement-created, not inherited)")
                        print(f"    Layer: {v['layer']}, Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Seg: ({v['seg_loc'][0]:.2f},{v['seg_loc'][1]:.2f})-({v['seg_loc'][2]:.2f},{v['seg_loc'][3]:.2f})")
                    elif vtype == 'via-in-paste':
                        print(f"  Via:{v['net1']} in paste opening {v['item2']} -- "
                              f"barrel {v['penetration_mm']:.3f}mm into it, not "
                              f"filled+capped (capping {v['capping']}, filling {v['filling']})")
                        print(f"    Via: ({v['via_loc'][0]:.2f},{v['via_loc'][1]:.2f})"
                              + ("" if v.get('format_can_declare', True) else
                                 "  [this file format cannot declare it per via: "
                                 "state Type VII on the fab drawing, or move the via]"))
                    elif vtype == 'keepout':
                        _an = (f"'{v['area']}'" if v['area'] else '(unnamed)') + (
                            ' [footprint rule area]' if v.get('area_in_footprint') else '')
                        if v['item'] == 'track':
                            print(f"  Track:{v['net1']} in keep-out rule area {_an} "
                                  f"(tracks not allowed)")
                            print(f"    Layer: {v['layer']}, copper {v['intrusion_mm']:.3f}mm "
                                  f"past the area edge, {v['inside_mm']:.3f}mm of "
                                  f"centreline inside, at ({v['loc'][0]:.2f},{v['loc'][1]:.2f})")
                            print(f"    Seg: ({v['seg_loc'][0]:.2f},{v['seg_loc'][1]:.2f})-({v['seg_loc'][2]:.2f},{v['seg_loc'][3]:.2f})")
                        elif v.get('contact_finger'):
                            print(f"  Via:{v['net1']} in {v['area']} "
                                  f"(no via in a pad that something is pressed on, not soldered to)")
                        else:
                            print(f"  Via:{v['net1']} in keep-out rule area {_an} "
                                  f"(vias not allowed)")
                            print(f"    Layer(s): {v['layer']}, copper {v['intrusion_mm']:.3f}mm "
                                  f"past the area edge")
                            print(f"    Via: ({v['via_loc'][0]:.2f},{v['via_loc'][1]:.2f})")
                    elif vtype == 'skew-out-of-range' and v.get('unit') == 'ps':
                        print(f"  {v['net1']}: {v['skew_ps']:.2f} ps earlier than "
                              f"{v['net2']} ({v['delay_ps']:.2f} vs "
                              f"{v['target_ps']:.2f} ps), {v['bound']} "
                              f"{v['limit_ps']:.2f} ps")
                        print(f"    .kicad_dru rule '{v['rule']}'"
                              + (" (within_diff_pairs)" if v.get('within_diff_pairs') else ''))
                    elif vtype == 'length-out-of-range' and v.get('unit') == 'ps':
                        print(f"  {v['net1']}: delay {v['delay_ps']:.2f} ps "
                              f"{'<' if v['bound'] == 'min' else '>'} {v['bound']} "
                              f"{v['limit_ps']:.2f} ps ({v['excess_ps']:.2f} ps "
                              f"{'short' if v['bound'] == 'min' else 'over'})")
                        print(f"    .kicad_dru rule '{v['rule']}'")
                    elif vtype == 'skew-out-of-range':
                        print(f"  {v['net1']}: {v['skew_mm']:.4f}mm shorter than "
                              f"{v['net2']} ({v['length_mm']:.4f} vs "
                              f"{v['target_mm']:.4f}mm), {v['bound']} "
                              f"{v['limit_mm']:.4f}mm")
                        print(f"    .kicad_dru rule '{v['rule']}'"
                              + (" (within_diff_pairs)" if v.get('within_diff_pairs') else '')
                              + " (KiCad: skew_out_of_range)")
                    elif vtype == 'chain-skew-out-of-range':
                        print(f"  {v['net1']}: {v['skew_mm']:.4f}mm shorter than "
                              f"{v['net2']} end to end ({v['length_mm']:.4f} vs "
                              f"{v['target_mm']:.4f}mm of track), max "
                              f"{v['limit_mm']:.4f}mm")
                        print(f"    AC-coupled chain {v['chain']} via "
                              f"{', '.join(v.get('bridges') or ()) or '?'}, "
                              f"recorded by route_diff (#1799; no KiCad rule "
                              f"grades a chain)"
                              + ("; the series parts' spans differ between "
                                 "the sides and are not counted"
                                 if v.get('spans_differ') else ''))
                    elif vtype == 'diff-pair-uncoupled':
                        print(f"  {v['net1']} / {v['net2']}: uncoupled "
                              f"{v['uncoupled_mm']:.4f}mm > max {v['limit_mm']:.4f}mm "
                              f"(coupled {v['coupled_mm']:.4f}mm of "
                              f"{max(v['length_p_mm'], v['length_n_mm']):.4f}mm)")
                        print(f"    .kicad_dru rule '{v['rule']}', gap window "
                              f"{v['gap_window']} (KiCad: "
                              f"diff_pair_uncoupled_length_too_long)")
                        for _line in coupling_detail_lines(v):
                            print(_line)
                    elif vtype == 'items-not-allowed':
                        print(f"  {v['item'].capitalize()}:{v['net1']} not allowed by "
                              f".kicad_dru rule '{v['rule']}'"
                              + (f" (in {v['area']})" if v.get('area') else '')
                              + " (KiCad: items_not_allowed)")
                        if v['item'] == 'track':
                            print(f"    Layer: {v['layer']}, Seg: ({v['seg_loc'][0]:.2f},"
                                  f"{v['seg_loc'][1]:.2f})-({v['seg_loc'][2]:.2f},"
                                  f"{v['seg_loc'][3]:.2f})")
                        else:
                            print(f"    Via: ({v['via_loc'][0]:.2f},{v['via_loc'][1]:.2f})")
                    elif vtype == 'length-out-of-range':
                        print(f"  {v['net1']}: length {v['length_mm']:.4f}mm "
                              f"{'<' if v['bound'] == 'min' else '>'} {v['bound']} "
                              f"{v['limit_mm']:.4f}mm ({v['excess_mm']:.4f}mm "
                              f"{'short' if v['bound'] == 'min' else 'over'})")
                        _lo, _hi = (('-' if b is None else f"{b:.4f}")
                                    for b in (v['min_mm'], v['max_mm']))
                        print(f"    .kicad_dru rule '{v['rule']}': window "
                              f"{_lo}..{_hi} mm (KiCad: length_out_of_range)")
                    elif vtype == 'via-count-out-of-range':
                        print(f"  {v['net1']}: {v['vias']} via(s) "
                              f"{'<' if v['bound'] == 'min' else '>'} {v['bound']} "
                              f"{v['limit']}")
                        print(f"    .kicad_dru rule '{v['rule']}' (KiCad: too_many_vias)")
                    elif vtype == 'via-board-edge':
                        where = _edge_phrase(v['edge'])
                        print(f"  Via:{v['net1']} {where}")
                        print(f"    Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Via: ({v['via_loc'][0]:.2f},{v['via_loc'][1]:.2f})")
                    elif vtype == 'pad-board-edge':
                        where = _edge_phrase(v['edge'])
                        print(f"  Pad:{v['net1']} ({v['pad_ref']}) {where}")
                        print(f"    Overlap: {v['overlap_mm']:.3f}mm")
                        print(f"    Pad: ({v['pad_loc'][0]:.2f},{v['pad_loc'][1]:.2f})")
                    elif vtype == 'track-width' and 'max_width' in v:
                        print(f"  {v['net1']} track wider than its rule allows")
                        print(f"    Layer: {v['layer']}, Width: {v['width']:.4f}mm "
                              f"> max {v['max_width']:.4f}mm (over by {v['shortfall_mm']:.4f}mm)")
                        print(f"    Seg: ({v['seg_loc'][0]:.2f},{v['seg_loc'][1]:.2f})-({v['seg_loc'][2]:.2f},{v['seg_loc'][3]:.2f})")
                    elif vtype == 'track-width':
                        print(f"  {v['net1']} track too thin for fab")
                        print(f"    Layer: {v['layer']}, Width: {v['width']:.4f}mm "
                              f"< min {v['min_width']:.4f}mm (short {v['shortfall_mm']:.4f}mm)")
                        print(f"    Seg: ({v['seg_loc'][0]:.2f},{v['seg_loc'][1]:.2f})-({v['seg_loc'][2]:.2f},{v['seg_loc'][3]:.2f})")
                    elif vtype == 'via-size':
                        print(f"  Via:{v['net1']} diameter too small for fab")
                        print(f"    Size: {v['size']:.4f}mm < min {v['min_size']:.4f}mm "
                              f"(short {v['shortfall_mm']:.4f}mm)")
                        print(f"    Via: ({v['via_loc'][0]:.2f},{v['via_loc'][1]:.2f})")
                    elif vtype == 'via-drill-size':
                        print(f"  Via:{v['net1']} drill hole too small for fab")
                        print(f"    Drill: {v['drill']:.4f}mm < min {v['min_drill']:.4f}mm "
                              f"(short {v['shortfall_mm']:.4f}mm)")
                        if v.get('aspect_ratio'):
                            print(f"    Aspect ratio: {v['aspect_ratio']:g}:1 through the "
                                  f"{v['board_thickness_mm']:g} mm board, over "
                                  f"{v['max_aspect_ratio']:g}:1")
                        print(f"    Via: ({v['via_loc'][0]:.2f},{v['via_loc'][1]:.2f})")
                    elif vtype == 'via-annular':
                        print(f"  Via:{v['net1']} annular ring too small "
                              f"({v['ring']:.4f}mm under {v['min_ring']:.4f}mm)")
                        print(f"    Size {v['size']:.4f}mm, drill {v['drill']:.4f}mm: ring "
                              f"{v['ring']:.4f}mm < min {v['min_ring']:.4f}mm "
                              f"(short {v['shortfall_mm']:.4f}mm)")
                        print(f"    Via: ({v['via_loc'][0]:.2f},{v['via_loc'][1]:.2f})")
                    # #326: attribute above-global requirements (pad/footprint
                    # local clearance or netclass), mirroring KiCad's wording.
                    if v.get('required_mm'):
                        _src = v.get('required_source',
                                     'local/netclass override')
                        print(f"    Required clearance: {v['required_mm']:.4f}mm "
                              f"({_src}; global {clearance:.4f}mm)")
                    if v.get('unverified_rule'):
                        print(f"    Unverified: rule '{v['unverified_rule']}' "
                              f"{'binds' if v.get('unverified_binds') == 'yes' else 'may bind'}"
                              f" the pair at a value its gap meets")

                if len(vlist) > limit:
                    print(f"  ... and {len(vlist) - limit} more "
                          f"(use --max-print 0 to show all)")

            # Asserted listing total (run-3 B2): a truncated listing must say
            # so machine-checkably. Consumers assert listed == total (or pass
            # --max-print 0) before quoting specific items -- the run-3 orphan
            # incident read 1 of 3 off a tail and shipped the wrong count.
            listed = sum(min(len(vl), limit) for vl in by_type.values())
            trunc = "" if listed == len(violations) else \
                " TRUNCATED (use --max-print 0 to list all)"
            print(f"\nLISTING: {listed} of {len(violations)} violation(s) shown{trunc}")
        elif net_patterns and not matching_net_ids:
            # #1849: nothing selected is no grade, not a clean one
            print("NO NETS GRADED: --nets selects no net of the board")
        else:
            print("NO DRC VIOLATIONS FOUND!")
        if _scope_note:
            print(f"NOTE: {_scope_note}")

        _warn_note()
        print("=" * 60)

    # Write debug lines if requested
    if debug_output and violations:
        write_debug_lines(pcb_file, violations, clearance)

    return violations + _accepted_edge


if __name__ == "__main__":
    import cli_banner; cli_banner.install()  # CMD/EXIT self-echo (run-3 B1)
    from console_encoding import enable_utf8_console
    enable_utf8_console()  # cp1252-safe non-ASCII prints (issue #152)
    parser = argparse.ArgumentParser(description='Check PCB for DRC violations (clearance errors)')
    parser.add_argument('pcb', help='Input PCB file')
    parser.add_argument('--clearance', '-c', type=float, default=None,
                        help='Minimum clearance in mm to grade against. If omitted, '
                             'auto-detected from the sibling .kicad_pro Default net '
                             'class (the value the board was routed/graded to), '
                             'floored at Board Setup min_clearance as KiCad does; '
                             'falls back to 0.2 if no project clearance is found.')
    parser.add_argument('--hole-to-hole-clearance', type=float, default=defaults.HOLE_TO_HOLE_CLEARANCE,
                        help=f'Minimum drill hole edge-to-edge clearance in mm '
                             f'(default: {defaults.HOLE_TO_HOLE_CLEARANCE}, the fab floor — same as routing)')
    parser.add_argument('--board-edge-clearance', type=float, default=0.0,
                        help='Minimum clearance from board edge in mm (0 = use --clearance value)')
    parser.add_argument('--hole-clearance', type=float, default=0.0,
                        help=f'Minimum COPPER-to-drill-hole clearance in mm '
                             f'(0 = auto: the project\'s min_hole_clearance, else '
                             f'the {defaults.NPTH_TO_TRACK_CLEARANCE} fab floor). '
                             f'Raises the floor, never lowers it.')
    _margin = parser.add_mutually_exclusive_group()
    _margin.add_argument('--clearance-margin', type=float, default=0.05,
                         help='Fraction of clearance to use as tolerance (default: 0.05 = 5%%). Violations smaller than clearance*margin are ignored.')
    _margin.add_argument('--clearance-margin-mm', type=float, default=None,
                         metavar='MM',
                         help=f'An ABSOLUTE tolerance in mm for every clearance '
                              f'grade, instead of --clearance-margin\'s fraction '
                              f'(#1594). KiCad\'s own is {KICAD_DRC_EPSILON_MM:g} '
                              f'(500 nm) on every pair, so '
                              f'--clearance-margin-mm {KICAD_DRC_EPSILON_MM:g} '
                              f'grades as KiCad does on every net class, which '
                              f'no single fraction can.')
    parser.add_argument('--nets', '-n', nargs='+', action='extend', default=None,
                        help='Optional net name patterns to focus on (fnmatch wildcards supported, e.g., "*lvds*")')
    parser.add_argument('--debug-lines', '-d', action='store_true',
                        help='Write debug lines to User.7 layer showing violation locations')
    parser.add_argument('--quiet', '-q', action='store_true',
                        help='Only print a summary line unless there are violations')
    parser.add_argument('--max-print', type=int, default=20,
                        help='Max violations to list per type before "... and N more" '
                             '(0 = print all). Default 20.')
    parser.add_argument('--no-size-checks', action='store_true',
                        help='Skip the track-width and via/hole-size fab-floor checks')
    parser.add_argument('--min-track-width', type=float, default=None,
                        help='Minimum manufacturable track width in mm '
                             '(default: JLC fab floor for the board layer count)')
    parser.add_argument('--min-via-diameter', type=float, default=None,
                        help='Minimum via outer diameter in mm (default: fab floor)')
    parser.add_argument('--min-via-drill', type=float, default=None,
                        help='Minimum via drill diameter in mm (default: fab floor)')
    parser.add_argument('--size-margin', type=float, default=0.0,
                        help='Absolute tolerance in mm for the size checks (default: 0)')
    parser.add_argument('--check-pad-edge', action='store_true',
                        help='Also check pad-to-board-edge clearance (issue #236), '
                             'each pad at the .kicad_dru edge_clearance rule binding '
                             'it, if any (#1615). '
                             'Off by default: pad-edge violations are almost always '
                             'pre-existing edge-connector pads, not router-introduced.')
    parser.add_argument('--baseline', metavar='BOARD', default=None,
                        help='#962: the board this one was produced FROM (e.g. the '
                             'placement input). Footprint graphic copper that grazes '
                             'the edge is then graded as a violation when its part '
                             'MOVED against the baseline (placement-created), and '
                             'accepted as inherited when it did not. Without it such '
                             'grazes are accepted with origin "unverified". Graphic '
                             'copper PAST the outline is a violation either way. It '
                             'also accepts a via the baseline already had inside a '
                             'paste opening, unprotected, as inherited-via-in-paste.')
    parser.add_argument('--json', metavar='FILE', default=None,
                        help='also write the result as JSON: the graded floors '
                             'with their source, the non-accepted violation '
                             'count, the per-type breakdown and every item. '
                             'The file is COMPLETE regardless of --max-print, '
                             'so a consumer never quotes a count off a '
                             'truncated listing.')
    parser.add_argument('--render', metavar='DIR', default=None,
                        help='write question-scoped crop panels of the violation '
                             'clusters to DIR (one PNG per spatial cluster, red '
                             'rings at each violation, count/types/rect in the '
                             'caption). The picture shows WHERE; the numbers '
                             'above say how much.')

    from fab_tiers import add_fab_tier_args, fab_tier_from_args, set_default_fab_tier
    add_fab_tier_args(parser)
    args = __import__("cli_nets").pin_dash_digit_values(parser).parse_args()
    # A missing baseline must not cost a full DRC run and then exit 1, the
    # same code as "violations found" (pre-push review).
    if args.baseline and not os.path.isfile(args.baseline):
        parser.error('--baseline: no such board file: %s' % args.baseline)
    if args.clearance_margin_mm is not None and not args.clearance_margin_mm >= 0:
        parser.error('--clearance-margin-mm: must be a non-negative number of mm '
                     '(got %s)' % args.clearance_margin_mm)
    set_default_fab_tier(*fab_tier_from_args(args))

    # Grade at the clearance the board was actually routed to. When -c is not
    # given, read the sibling .kicad_pro Default net-class clearance -- which the
    # routers lower to the smallest clearance used in ANY step (incl. fine-pitch
    # tap escalation). Grading stricter than that invents phantom violations on
    # legitimately tight copper; grading looser hides real ones. (issue follow-up
    # to the repair_planes fine-tap grading confusion.)
    _explicit_clearance = args.clearance is not None   # args.clearance is overwritten below
    if args.clearance is None:
        args.clearance = 0.2
        found = False
        try:
            import os, json
            from fix_kicad_drc_settings import find_project, project_grading_clearance
            pro = find_project(args.pcb)
            if os.path.isfile(pro):
                with open(pro) as f:
                    pc, _src = project_grading_clearance(json.load(f))
                if pc:
                    args.clearance = pc
                    found = True
                    if not args.quiet:
                        # #1210: KiCad floors the Default class at Board
                        # Setup min_clearance, so grade where KiCad does.
                        print(f"Grading at clearance {pc:.4g} mm "
                              f"(from {os.path.basename(pro)} {_src})")
        except Exception as e:
            print(f"  (could not read project clearance, using 0.2 mm: {e})")
        if not found and not args.quiet:
            print("Grading at clearance 0.2 mm (no project clearance found; "
                  "pass -c to override)")
            print(f"  WARNING: {os.path.basename(args.pcb)} has NO sibling .kicad_pro. "
                  f"Opening it in KiCad will auto-create a project with DEFAULT "
                  f"constraints and report hundreds of phantom annular/track/hole "
                  f"violations on a fine-pitch board (#295). Generate one with:\n"
                  f"    python3 py_router/fix_kicad_drc_settings.py {args.pcb}")
    elif not args.quiet:
        # Run-3 B3 (and run-2 T3): the graded clearance used to be echoed ONLY
        # on the auto-derived branch, so an explicit -c left no trace in the
        # log and board_score's graded_at parsed to null exactly when the
        # caller was most explicit. Say it always, with its source.
        print(f"Grading at clearance {args.clearance:.4g} mm (--clearance)")

    # ...and say when the board declares NO floor of its own, on BOTH branches
    # (run-12 Tier 1.3). The missing-project warning above fires only when -c
    # was omitted -- yet CLAUDE.md tells a caller to pass the routed clearance
    # explicitly, which is exactly the case where the board's own silence went
    # unrecorded. Measured on tigard (no .kicad_pro): every floor accessor
    # returns None, a whole baseline was graded against fallbacks, and
    # `grep -icE "no sibling|no .kicad_pro|no project"` over the log returned 0.
    # Report-only: no floor and no exit code changes here. The flag is computed
    # even under -q, because the JSON below carries it too.
    _board_declares_no_floor = False
    try:
        from list_nets import board_floor_declaration
        _decl = board_floor_declaration(args.pcb)
        _board_declares_no_floor = bool(_decl['declares_nothing'])
        if _board_declares_no_floor and not args.quiet:
            print(f"  NOTE: {os.path.basename(args.pcb)} declares NO net class "
                  f"and NO board constraint (no sibling .kicad_pro, no "
                  f"(net_class) block). Every floor here is a FALLBACK, not "
                  f"this board's own: clearance {args.clearance:.4g} mm"
                  + (" (--clearance)" if _explicit_clearance
                     else " (check_drc default)")
                  + f", hole-to-hole {args.hole_to_hole_clearance:.4g} mm, "
                  f"board-edge {args.board_edge_clearance:.4g} mm. Whether "
                  f"they match what the copper was routed to is unverified "
                  f"HERE -- read the route step's --clearance from "
                  f"redo_commands.sh.")
    except Exception as _e:
        if not args.quiet:
            print(f"  (board floor declaration not read: {_e})")

    # Issue #326: per-netclass clearances -- KiCad grades every pair at the
    # max of the two items' netclass values, so read the board's classes
    # (explicit assignments + wildcard patterns) and grade the same way.
    # Issue #338: KiCad grades copper-to-edge at the board's
    # min_copper_edge_clearance; honor it unless --board-edge-clearance is
    # explicitly larger.
    net_clearances = None
    # #1038: where the copper-to-hole floor came from, for graded_at.
    _hole_clr_requested = args.hole_clearance
    _via_hole_clr = None   # #1914: the via-drill value, before the origin pin-up
    _hole_clr_source = ('--hole-clearance' if args.hole_clearance > 0
                        else 'fab floor')
    try:
        from list_nets import read_design_rules, net_clearance_map
        _rules = read_design_rules(args.pcb)
        if _rules.get('classes'):
            # Pass the detected file-format version: KiCad 10 dropped the
            # numbered net table, so the version-less extract_nets() call
            # returned ZERO nets on those boards and cross-class grading was
            # silently OFF (cparti step7b: KiCad GUI 92 violations, this
            # checker 0 -- the #344 numeric-net-matcher class of bug).
            from kicad_parser import extract_nets, detect_kicad_version
            with open(args.pcb, encoding='utf-8', errors='replace') as _f:
                _content = _f.read()
            _net_objs, _ = extract_nets(_content, detect_kicad_version(_content))
            del _content
            net_clearances = net_clearance_map(
                args.pcb, [n.name for n in _net_objs.values()],
                rules=_rules) or None
        # #603: a board minimum that overrides an EXPLICIT CLI value is
        # announced on stderr even under --quiet. Silently substituting is how
        # polykit_x_inputboard's `--hole-to-hole-clearance 0.2` (taken from
        # list_nets' then-wrong floor line) came back graded at 0.25 with
        # nothing in the output saying so -- the grader could not tell the
        # requested floor from the applied one. stderr keeps stdout
        # machine-readable for the callers that parse it.
        def _pin_up(attr, board_val, source, label):
            cur = getattr(args, attr)
            if board_val <= cur:
                return
            # Explicitness must come from the COMMAND LINE, not from comparing
            # against the default: --hole-to-hole-clearance 0.2 IS the default
            # value, and that is exactly the case in the field report.
            flag = '--' + attr.replace('_', '-')
            explicit = any(a == flag or a.startswith(flag + '=')
                           for a in sys.argv[1:])
            setattr(args, attr, board_val)
            msg = f"{label} {board_val:.4g} mm (from project {source})"
            if explicit:
                print(f"NOTE: {label} CLAMPED UP to {board_val:.4g} mm by the "
                      f"board's own {source} -- the requested {cur:.4g} mm is "
                      f"below a DRC-enforced minimum and cannot be graded at. "
                      f"Route at {board_val:.4g} too, or the grade will not "
                      f"match what was routed.", file=sys.stderr)
            elif not args.quiet:
                print(msg)

        _pin_up('board_edge_clearance',
                float(_rules.get('constraints', {})
                      .get('min_copper_edge_clearance') or 0.0),
                'min_copper_edge_clearance', 'Board-edge clearance')
        # #439: board-derive the hole-to-hole floor too (symmetry with edge above
        # and with the router, which pins it from min_hole_to_hole). Without this a
        # board declaring min_hole_to_hole > the 0.2 default is graded too loose and
        # a real hole-to-hole violation between 0.2 and the board value is missed.
        _pin_up('hole_to_hole_clearance',
                float(_rules.get('constraints', {})
                      .get('min_hole_to_hole') or 0.0),
                'min_hole_to_hole', 'Hole-to-hole clearance')
        # COPPER-to-hole, the third of the same family and the one that was
        # missing (#617). The two blocks above board-derive their floors; this
        # check did not, and graded every board at the hardcoded 0.20
        # NPTH_TO_TRACK_CLEARANCE instead -- so a board declaring
        # min_hole_clearance 0.25 had its authored 0.20-0.25 band graded clean
        # (neo6502: 3 NPTH holes, tightest 0.2126 mm). Routed through _pin_up
        # so it inherits #603's explicit-clamp announcement like the others.
        _pin_up('hole_clearance',
                float(_rules.get('constraints', {})
                      .get('min_hole_clearance') or 0.0),
                'min_hole_clearance', 'Copper-to-hole clearance')
        if args.hole_clearance > _hole_clr_requested:
            _hole_clr_source = 'min_hole_clearance'
        # #1038: ...and the floor the board DECLARED before this chain touched
        # it. A pour/repair DRC writeback clamps `rules.min_hole_clearance`
        # DOWN to the routed clearance (run 32: 0.25 -> 0.1), so reading the
        # rules alone graded routed_c3 clean while two tracks sat 0.201 and
        # 0.212 mm from J5's NPTH hole -- inside the 0.25 every route.py step
        # of that chain announced it was routing to. The origin is the durable
        # record, the same one route.py resolves its hole floor from
        # (obstacle_map.resolve_hole_clearance), so grader and generator agree.
        from fix_kicad_drc_settings import declared_fab_floor as _dff1038
        _origin_hc = _dff1038(args.pcb, 'min_hole_clearance') or 0.0
        _before1038 = args.hole_clearance
        _via_hole_clr = args.hole_clearance
        _pin_up('hole_clearance', float(_origin_hc),
                'fab_floor_origin.min_hole_clearance',
                'Copper-to-hole clearance')
        if args.hole_clearance > _before1038:
            _hole_clr_source = 'fab_floor_origin'
    except Exception as e:
        if not args.quiet:
            print(f"  (netclass/edge rules not read: {e})")
    if args.hole_clearance > 0 and not args.quiet:
        # #1038: say what the copper-to-hole floor COVERS. KiCad's
        # hole_clearance holds every other-net track, via and pad off every
        # hole, and so does this grader since #1850, at KiCad's value; at a
        # hole with no copper around it this tool's own, higher floor too.
        _kicad_hc = args.hole_clearance if _via_hole_clr is None else _via_hole_clr
        print(f"  (copper-to-hole scope: tracks, vias and pads against every "
              f"via drill, plated and NPTH hole at {_kicad_hc:.4g} mm, KiCad's "
              f"value (a pad override and a .kicad_dru rule as KiCad applies "
              f"them); against an NPTH hole, a plated hole whose copper ring "
              f"does not cover the drill (#441) and a net-less pad whose copper "
              f"equals the drill (#1753) at {args.hole_clearance:.4g} mm, "
              f"tracks at "
              f"{max(args.clearance or 0.0, defaults.NPTH_TO_TRACK_CLEARANCE, args.hole_clearance):.4g} mm "
              f"and vias at {max(args.clearance or 0.0, args.hole_clearance):.4g} mm "
              f"at the first two)")
    if not args.quiet:
        # #1594: say which tolerance the clearance grades use, always.
        if args.clearance_margin_mm is not None:
            print(f"Clearance tolerance: {args.clearance_margin_mm:g} mm on every "
                  f"pair (--clearance-margin-mm; KiCad's own is "
                  f"{KICAD_DRC_EPSILON_MM:g})")
        else:
            print(f"Clearance tolerance: {100 * args.clearance_margin:g}% of each "
                  f"pair's clearance (--clearance-margin {args.clearance_margin:g}; "
                  f"KiCad's own is an absolute {KICAD_DRC_EPSILON_MM:g} mm, "
                  f"--clearance-margin-mm)")

    _within = {}    # #1803: filled by run_drc
    _not_graded = []    # #1831: filled by run_drc, --quiet or not
    _patterns = {}      # #1849: filled by run_drc when --nets is given
    violations = run_drc(args.pcb, args.clearance, args.nets, args.debug_lines, args.quiet,
                         args.hole_to_hole_clearance, args.board_edge_clearance,
                         args.hole_clearance,
                         args.clearance_margin, max_print=args.max_print,
                         via_hole_clearance=_via_hole_clr,
                         min_track_width=args.min_track_width,
                         min_via_diameter=args.min_via_diameter,
                         min_via_drill=args.min_via_drill,
                         check_sizes=not args.no_size_checks,
                         size_margin=args.size_margin,
                         check_pad_edge=args.check_pad_edge,
                         net_clearances=net_clearances,
                         baseline=args.baseline,
                         clearance_margin_mm=args.clearance_margin_mm,
                         within_margin=_within, not_graded=_not_graded,
                         pattern_accounting=_patterns)
    # #1849: a --nets pattern naming no net (or a --nets that selects none)
    # grades less than was asked, so it is not a clean result: exit 2, as
    # check_return_vias does, whatever the graded nets' own verdict
    _scope_short = bool(args.nets) and 'nets_selected' in _patterns and bool(
        _patterns['patterns_matching_no_net'] or not _patterns['nets_selected'])
    if _within.get('count') and not args.quiet:
        # #1803: a clean verdict says what its tolerance let through that
        # KiCad's 500 nm does not. The grade and the exit status are as before.
        print(f"Accepted within the tolerance: {_within['count']} copper "
              f"clearance shortfall(s) above KiCad's {KICAD_DRC_EPSILON_MM:g} mm, "
              f"which KiCad's DRC reports (the largest {_within['max_mm']:.4f} mm, "
              f"{' <-> '.join(_within['max_nets'])}); --clearance-margin-mm "
              f"{KICAD_DRC_EPSILON_MM:g} lists them")
    if args.render and any(not v.get('accepted') for v in violations):
        render_violation_panels(args.pcb, violations, args.render)
    if args.json:
        # A machine-readable result, because the copper-free placement gate is
        # consumed by a driver that REFUSES to proceed without it -- and a gate
        # whose evidence file cannot be produced is satisfiable only by
        # fabricating it. Count 'accepted' items separately: they are published
        # for other graders but are not failures, exactly as the exit status
        # below treats them.
        import collections as _c
        import json as _json
        _real = [v for v in violations if not v.get('accepted')]

        def _clearance_for(v):
            """The spacing THIS violation was graded against.

            Per-net clearances mean the graded floor is not one number, so a
            violation carrying its own `required_mm` wins. A drill or hole
            item without one was graded at its own floor (#1558: reading a
            drill pair 0.34 mm apart against the copper clearance called it
            touching); anything else at the run's clearance. Same relation
            the pad-pad `[SHORT]` tag uses.
            """
            r = v.get('required_mm')
            if isinstance(r, (int, float)):
                return r
            t = v.get('type')
            if t in DRILL_SPACING_TYPES:
                return args.hole_to_hole_clearance
            if t == 'track-hole':
                return max(args.clearance or 0.0,
                           defaults.NPTH_TO_TRACK_CLEARANCE, args.hole_clearance)
            if t == 'via-hole':
                return max(args.clearance or 0.0, args.hole_clearance)
            return args.clearance

        _doc = {
            'schema': 1,
            'tool': 'check_drc.py',
            'board': os.path.abspath(args.pcb),
            'graded_at': {
                'clearance': args.clearance,
                'clearance_margin': args.clearance_margin,
                # #1594: an absolute tolerance replaced the fraction above
                # for every clearance grade when this is set
                'clearance_margin_mm': args.clearance_margin_mm,
                'hole_to_hole_clearance': args.hole_to_hole_clearance,
                # #1038: copper-to-hole, as graded (the NPTH track arm uses
                # max(clearance, NPTH fab floor, this)), and where it came
                # from: '--hole-clearance', 'min_hole_clearance' (the
                # project's rules), 'fab_floor_origin' (the floor the board
                # declared before a writeback relaxed it), 'clearance' or
                # 'fab floor' -- whichever term BINDS.
                'hole_clearance': max(args.clearance or 0.0,
                                      defaults.NPTH_TO_TRACK_CLEARANCE,
                                      args.hole_clearance),
                # #1038 scope: `hole_clearance` above is the TRACK-to-NPTH
                # value; a VIA's copper is held to max(clearance, the
                # declared/auto floor) there -- the flat NPTH fab floor is a
                # track routing policy and stays out of the via arm (#505).
                # Those two hold at a hole with no copper around it: an NPTH
                # hole, a plated hole whose ring does not cover its drill
                # (#441) and a net-less peg whose copper is its drill (#1753;
                # at the declared floor alone, when it is above the
                # clearance). Every hole -- via drills, plated and NPTH holes
                # -- holds tracks, vias and pads off at KiCad's own value
                # (`hole_clearance_via_drill`: the explicit flag or the
                # project's, never the fab-floor origin), as KiCad's
                # hole_clearance does (#1914, #1850). Pad overrides (floored at
                # that value) and .kicad_dru rules carry their own required_mm.
                'hole_clearance_via': max(args.clearance or 0.0,
                                          args.hole_clearance),
                'hole_clearance_via_drill': (args.hole_clearance
                                             if _via_hole_clr is None
                                             else _via_hole_clr),
                'hole_clearance_scope': {
                    'tracks': 'all_holes', 'vias': 'all_holes', 'pads': 'all_holes'},
                'hole_clearance_source': (
                    _hole_clr_source
                    if args.hole_clearance >= max(
                        args.clearance or 0.0,
                        defaults.NPTH_TO_TRACK_CLEARANCE) - 1e-12
                    else ('clearance'
                          if (args.clearance or 0.0)
                          > defaults.NPTH_TO_TRACK_CLEARANCE
                          else 'fab floor')),
                'board_edge_clearance': args.board_edge_clearance,
                'per_net_clearances': bool(net_clearances),
                'size_checks': not args.no_size_checks,
                # run-12 Tier 1.3: True when the BOARD declared no net class
                # and no constraint, so every floor above is this tool's
                # fallback rather than the board's own. A reader comparing
                # `graded_at` across boards cannot otherwise tell the two apart.
                'board_declares_no_floor': _board_declares_no_floor,
            },
            'violations': len(_real),
            'accepted': len(violations) - len(_real),
            # #1803: copper pair clearance shortfalls above KiCad's 500 nm
            # and inside this run's tolerance -- KiCad reports each; they are
            # not items (--clearance-margin-mm 0.0005 lists them)
            'within_margin': {
                'count': _within.get('count', 0),
                'max_mm': _within.get('max_mm'),
                'max_nets': _within.get('max_nets'),
                'above_mm': KICAD_DRC_EPSILON_MM},
            # #1869: the pairs graded on a lane route_diff recorded, with
            # what each member carries off it
            **({'recorded_lanes': list(RECORDED_LANES)} if RECORDED_LANES else {}),
            # #995: accepted, and each one an error in KiCad's own DRC
            'footprint_own_copper': sum(
                1 for v in violations if v.get('accepted') == 'footprint-own-copper'),
            # #1737: accepted, each one an error in KiCad's own DRC (a contact
            # at a net-tie pad nested in its partner, reported by item order)
            'net_tie_order': sum(
                1 for v in violations if v.get('accepted') == 'net-tie-order'),
            # forced_pad_windows, PCBData.overlaid_pads: accepted, each one an error in KiCad's own DRC (copper on a
            # pad its part's own copper covers while touching another of the part's nets, no copper reaches the pad
            # without it; a track on another part's pad that one of its net lies on as the board is given)
            'forced_contact': sum(
                1 for v in violations if v.get('accepted') == 'forced-contact'),
            # hole_rule_grade: accepted, each one a hole_clearance error in KiCad's own DRC under
            # --all-track-errors (a part's own copper against its own pad's hole: no pose creates or removes it)
            'own_part_hole': sum(
                1 for v in violations if v.get('accepted') == 'own-part-hole'),
            # #1626: accepted, each one a WARNING in KiCad's own DRC at the
            # board's severity (a rule's own, or the project's); the items
            # carry `kicad_severity` and `severity_source`
            'severity_warnings': sum(
                1 for v in violations if v.get('accepted') == 'severity-warning'),
            # ... and the ones a project `ignore` drops: KiCad runs no such check
            'severity_ignored': sum(
                1 for v in violations if v.get('accepted') == 'severity-ignore'),
            # #1628: pairs of ONE footprint's pads closer than their clearance
            # without touching -- library geometry, not graded, each one a
            # KiCad `clearance` finding (`kicad_severity` on the item)
            'own_footprint_gaps': sum(
                1 for v in violations if v.get('accepted') == 'own-footprint-gap'),
            # #1706: of those, the ones a .kicad_dru rule decided by a term
            # this grader cannot read may clear (KiCad reports up to the count)
            'own_footprint_gaps_unverified': sum(
                1 for v in violations if v.get('accepted') == 'own-footprint-gap'
                and v.get('unverified_rule')),
            # #1528: of `violations`, the ones an unmodelled .kicad_dru
            # clearance rule may make legal (each names its `unverified_rule`)
            'unverified': sum(1 for v in _real if v.get('unverified_rule')),
            # #1831: every .kicad_dru rule this run did not grade, one row per
            # NOT GRADED line ({rule, kind, reason}, `nets` where the pass
            # knows them): `violations` is a partial grade while any is
            # listed, since KiCad still grades those rules. [] = none.
            'not_graded': _not_graded,
            # #1849: the --nets patterns naming no net of the board ([] when
            # every one names a net, or no --nets), and how many nets --nets
            # selected (None without it); either short of the ask exits 2
            'patterns_matching_no_net': _patterns.get('patterns_matching_no_net', []),
            'nets_selected': _patterns.get('nets_selected'),
            'by_type': dict(_c.Counter(v.get('type') for v in _real)),
            # CONTACT, per type. `overlap_mm >= clearance` means the two pieces
            # of copper physically reach each other -- required_dist is
            # (width/2 + clearance) and overlap is required_dist minus the
            # EDGE-TO-EDGE distance, so the relation holds for every type, not
            # just pad-pad.
            #
            # Two boards once differed by a +1V2-to-signal short and reported
            # 38 violations with byte-identical `by_type`. The pad-pad SHORT
            # count was identical too (10 vs 10) -- every differing contact was
            # `pad-segment`, whose TOTAL was 8 on both. So neither the total nor
            # the obvious refinement could separate them, and the `[SHORT]` tag
            # is emitted at exactly one place in this file, inside the pad-pad
            # branch, and is structurally incapable of naming a track contact.
            # Only a PER-TYPE contact count does it.
            'contacts_by_type': dict(_c.Counter(
                v.get('type') for v in _real
                if v.get('type') in CONTACT_TYPES
                or (isinstance(v.get('overlap_mm'), (int, float))
                    and v['overlap_mm'] >= _clearance_for(v)))),
            # #962: every via in a paste opening, by class, so a reader of the
            # JSON sees the ACCEPTED ones too (they are not in by_type)
            'via_in_paste': dict(
                violations=sum(1 for v in _real if v.get('type') == 'via-in-paste'),
                **{k.split('-')[0]: sum(1 for v in violations if v.get('accepted') == k)
                   for k in VIA_IN_PASTE_ACCEPTED}),
            # tracks and vias in the mask opening of another net's pad
            # (KiCad's solder_mask_bridge), none of them in by_type
            'mask_openings': dict(
                new=sum(1 for v in violations if v.get('accepted') == 'mask-opening'),
                inherited=sum(1 for v in violations if v.get('accepted') == 'inherited-mask-opening')),
            # vias in the mask opening of a pad of their own net, none of them
            # in by_type (KiCad has no such check)
            'vias_beside_own_pad': dict(
                new=sum(1 for v in violations if v.get('accepted') == 'via-beside-own-pad'),
                hole_open=sum(1 for v in violations if v.get('accepted') == 'via-beside-own-pad' and v['hole_open']),
                protected=sum(1 for v in violations if v.get('accepted') == 'protected-via-beside-own-pad'),
                inherited=sum(1 for v in violations if v.get('accepted') == 'inherited-via-beside-own-pad')),
            # copper in keep-out rule areas, the inherited ones included
            'keepout': dict(
                violations=sum(1 for v in _real if v.get('type') == 'keepout'),
                inherited=sum(1 for v in violations
                              if v.get('accepted') == 'inherited-keepout'),
                # #1116: of the violations, vias in a contact finger
                contact_finger=sum(1 for v in _real if v.get('type') == 'keepout'
                                   and v.get('contact_finger')),
                # #2022: and copper in an edge connector's finger strip
                finger_band=sum(1 for v in _real if v.get('type') == 'keepout'
                                and v.get('finger_band'))),
            # `short`: copper of two nets in contact (SHORT_TYPES), never a
            # drill, hole or edge item whatever its overlap (#1558). A
            # crossing has no overlap to grade: it is contact (#1563).
            'items': [dict(item,
                           short=(item.get('type') in CONTACT_TYPES
                                  or (item.get('type') in SHORT_TYPES
                                      and isinstance(item.get('overlap_mm'), (int, float))
                                      and item['overlap_mm'] >= _clearance_for(item))))
                      for item in violations],
        }
        from design_rules import read_board_kicad_refusals
        _refused = read_board_kicad_refusals(args.pcb)
        if _refused:
            _doc['kicad_refuses_file'] = _refused
        with open(args.json, 'w', encoding='utf-8') as _fh:
            _json.dump(_doc, _fh, indent=1, default=str, sort_keys=True)
        print(f"  JSON -> {args.json}")
    # 'accepted' items (e.g. a track covered by an edge-exempt pad) are published in
    # the return for other graders but are NOT failures -- exclude from exit status.
    if _scope_short:
        sys.exit(2)
    sys.exit(1 if any(not v.get('accepted') for v in violations) else 0)
