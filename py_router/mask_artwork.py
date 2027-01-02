"""Solder-mask artwork as copper keep-outs.

A graphic drawn on F.Mask or B.Mask is a mask OPENING: whatever copper lies
under it ships bare. A logo, a label or an exposed-copper window drawn there
must therefore not get a track or a via of that side's copper routed through
it -- the router had no notion of the mask layers and routed straight across.

`extract_mask_artwork` turns the artwork of each side into keep-out dicts of
the shape `kicad_parser.extract_keepouts` returns (tracks and vias not
allowed, on F.Cu for F.Mask and B.Cu for B.Mask), so the one native keep-out
rasteriser (`obstacle_map.add_rule_area_keepout_obstacles`) stamps it. Every
graphic of a side is one geometry and the side is their union, so a logo of
thousands of strokes is a handful of polygons. They are kept apart from
`board_info.keepouts` (the board's KiCad rule areas, which DRC, the census
and the rule-area audit read): `routing_keepouts` joins the two for the
consumers that keep NEW copper out, the stamper and the octolinear
smoother's shortcut check. On by default (routing_defaults.MASK_KEEPOUTS);
route.py --no-mask-keepouts opts a run out.

The artwork is read LAZILY, from the board file the first time a router asks
(`board_mask_artwork`), and kept on board_info.mask_artwork: a parse that
never routes pays nothing. The scan starts from each mask `(layer ...)`
token, not from a walk over every footprint. A footprint graphic follows its
footprint's pose in pcb_data, so a part moved in memory carries its artwork.

The artwork is not copper, so the copper keeps MASK_REGISTRATION from it,
or the mask margin that KiCad's check gives the board's drawn shapes where
that is more, not a copper clearance (each entry's `clearance`).

Covered: gr_/fp_ rect, poly, circle, line, arc and text. A filled shape keeps
copper out of its area, an unfilled one out of its stroke. Every emitted
polygon CONTAINS its true shape: a stroke is buffered with mitred joins and
square caps, circles are circumscribed polygons (their holes inscribed), arc
strokes are chord paths widened by the chord's sagitta, and text is a
generous bounding box (KiCad's stroke font: at most _TEXT_EM_PER_CHAR em per
character, the lines where KiCad sets them, with the tails under a line and
the accents over it, plus stroke and an italic slant allowance).

A ZONE on a mask layer is such an opening too (`_zones`): over the contacts of
a card's edge, over the copper a heat sink or a shield lies on. Filled, it is
open in the fab's file like a rectangle drawn there, but KiCad's check does not
look at it: two nets' copper in it is no solder_mask_bridge to KiCad, and only
our own count names it. Whose it is the pads in it say, as with a drawn shape:
one that bares a pour alone is closed to the tracks and vias of every net, the
pour's own included.

Pad openings: every netted pad on the side whose copper (its real, possibly
rotated rectangle) meets the artwork is cut out of it grown by OWN_MARGIN, so
a mask-defined pad or a test point keeps nothing out and a broad opening keeps
copper out everywhere but next to its pads. A pad that is merely near the
artwork exempts nothing, and so does the pad of a net with one pad that no
zone carries: such a net never routes, and cutting its pad out would only let
other nets' copper into the opening. A FILLED copper graphic (a footprint's tab, #1181)
is cut out the same way: the opening exposes copper already there, and that
copper keeps out every net it does not grant.

AN OPENING A PAD STANDS IN (`DrawnOpening`, `board_drawn_openings`) is that pad's net's alone: the room cut out for its pads
is closed to the tracks and vias of every other net, which would lie bare beside them -- under a push button, on the bare
field beneath a module -- and KiCad reports as solder_mask_bridge. `closed_to_others` tells those regions,
`net_keepouts.derive_mask_openings` hands them to the engines, `mask_openings` lifts them for the last question a gap is
asked and names who went in. Text is no opening to KiCad's check and makes none.

PADS WITHOUT COPPER OPEN THE MASK TOO (`_pads_without_copper`): the ring round an unplated hole, where it is wider than what
the hole's clearance keeps free, stands among the artwork's keep-outs, closed to every net; a pad of mask alone is as a drawn
shape where a net's pad stands in it, and a probe's spot on a track where none does, closed to
nobody, unless a pour lies in it: then to the other nets' tracks (net_keepouts._openings_poured_over).

Scope: the keep-outs reach the consumers that read `routing_keepouts` (the
obstacle stamper, hence every engine that builds a map with it, and the
octolinear smoother). The fan-outs, which ask each pad how far to keep off it,
get what a library draws round its pads that way (`reach_as_drawn`). The bridges and welds laid after the search
(copper_keepout_gate) read the rule areas only, and the GUI reads the artwork
from the saved board file.
"""
import collections
import hashlib
import math
import os
import pickle
import re
from dataclasses import dataclass
from functools import partial
from typing import Dict, FrozenSet, Iterable, List, Optional, Sequence, Tuple

Point = Tuple[float, float]

_MASK_TO_CU = {'F.Mask': 'F.Cu', 'B.Mask': 'B.Cu'}
# Pads use `(layers ...)`; only a graphic carries a singular mask `(layer ..)`
# (quoted since KiCad 6, bare before).
_MASK_LAYER_RE = re.compile(r'\(layer\s+"?([FB]\.Mask)"?[\s)]')
_GRAPHIC_RE = re.compile(r'\((gr|fp)_(rect|poly|circle|line|arc|text)\s')
_NUM = r'(-?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)'
_XY_RE = {k: re.compile(r'\(' + k + r'\s+' + _NUM + r'\s+' + _NUM)
          for k in ('start', 'end', 'center', 'mid')}
_AT_RE = re.compile(r'\(at\s+' + _NUM + r'\s+' + _NUM + r'(?:\s+' + _NUM + r')?\s*\)')
_WIDTH_RE = re.compile(r'\(width\s+' + _NUM + r'\s*\)')
_FILL_RE = re.compile(r'\(fill\s+(\w+)')
_SIZE_RE = re.compile(r'\(size\s+' + _NUM + r'\s+' + _NUM + r'\s*\)')
_THICK_RE = re.compile(r'\(thickness\s+' + _NUM + r'\s*\)')
_LINE_SPACING_RE = re.compile(r'\(line_spacing\s+([\d.]+)')
_JUSTIFY_RE = re.compile(r'\(justify([^()]*)\)')
_STR_RE = re.compile(r'"((?:[^"\\]|\\.)*)"')
_DRAWN = ('rect', 'poly', 'circle', 'line', 'arc')
_CIRCLE_SEGS = 32
_ARC_SEGS = 16
# A graphic within this distance of a netted pad's copper belongs to that pad's
# opening (KiCad's mask expansions and mask-defined pads stay well inside it).
OWN_MARGIN = 0.5
# How far new copper stays from mask artwork: the artwork is no copper, so no
# copper clearance applies, only the mask's registration on the fab (a flush
# edge can come out exposed); typical fab mask registration is +-0.05 mm.
MASK_REGISTRATION = 0.05
# Widest stroke-font glyph advance (W, M) in em, generous.
_TEXT_EM_PER_CHAR = 1.3
# Where KiCad sets a text's lines, in em: the first baseline under the top of
# the text, the height of one line, and what each further line adds, times the
# text's `line_spacing`. (KiCad's DRC and TrueType text heed the spacing, the
# plot of stroke-font text does not: the box never goes under a spacing of 1.)
_TEXT_BASELINE, _TEXT_LINE, _TEXT_PITCH = 1.05, 1.17, 1.68
# What a line reaches over and under its baseline, in em: capitals and digits,
# then any other sign ('$' and brackets over it, '(' and 'g' under it), then
# an accented capital or an overbar.
_TEXT_PLAIN_RE = re.compile(r'[A-Z0-9 .+=:-]*')
_TEXT_REACH = ((1.05, 0.12), (1.17, 0.4), (1.4, 0.4))


def _filled(block: str) -> bool:
    m = _FILL_RE.search(block)
    return bool(m) and m.group(1) in ('solid', 'yes')


def _stroke(block: str) -> float:
    m = _WIDTH_RE.search(block)
    return float(m.group(1)) if m else 0.0


def _xy(block: str, key: str) -> Optional[Point]:
    m = _XY_RE[key].search(block)
    return (float(m.group(1)), float(m.group(2))) if m else None


def _rot(p: Point, deg: float) -> Point:
    """KiCad's angle (counter-clockwise on screen, y down)."""
    if not deg:
        return p
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (p[0] * c + p[1] * s, -p[0] * s + p[1] * c)


def _rect(x1, y1, x2, y2) -> List[Point]:
    return [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]


def _circle(c: Point, r: float, outside: bool = True) -> List[Point]:
    """A _CIRCLE_SEGS-gon of the circle: circumscribed (contains the circle)
    when `outside`, else inscribed (inside it, for holes)."""
    if outside:
        r = r / math.cos(math.pi / _CIRCLE_SEGS)
    return [(c[0] + r * math.cos(2 * math.pi * i / _CIRCLE_SEGS),
             c[1] + r * math.sin(2 * math.pi * i / _CIRCLE_SEGS)) for i in range(_CIRCLE_SEGS)]


def _arc_points(s: Point, m: Point, e: Point, error: float = math.inf) -> Tuple[List[Point], float]:
    """(points along the arc, sagitta of one chord between them: no more than `error`, mm)."""
    ax, ay = s
    bx, by = m
    cx, cy = e
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-12:
        return [s, e], 0.0
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay)
          + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx)
          + (cx * cx + cy * cy) * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    a0 = math.atan2(ay - uy, ax - ux)
    am = math.atan2(by - uy, bx - ux)
    a1 = math.atan2(cy - uy, cx - ux)
    sweep = (a1 - a0) % (2 * math.pi)
    if (am - a0) % (2 * math.pi) > sweep:  # the arc runs the other way round
        sweep -= 2 * math.pi
    n = max(_ARC_SEGS, math.ceil(abs(sweep) / (2.0 * math.acos(1.0 - error / r))) if error < r else 0)
    sag = r * (1.0 - math.cos(abs(sweep) / n / 2.0))
    return ([(ux + r * math.cos(a0 + sweep * i / n),
              uy + r * math.sin(a0 + sweep * i / n)) for i in range(n + 1)],
            sag)


def _text_box(block: str, wide=lambda line: len(line) * _TEXT_EM_PER_CHAR) -> Tuple[Optional[Point], float, List[Point]]:
    """(anchor, angle, box corners relative to the anchor before rotation). `wide`: how long a line is, in em."""
    from kicad_parser import find_matching_paren
    at = _AT_RE.search(block)
    s = _STR_RE.search(block)
    if not at or not s:
        return None, 0.0, []
    lines = s.group(1).split('\\n')
    if len(lines) > 1 and not lines[-1]:
        lines.pop()                 # (KiCad sets no line after the last break)
    eff = block.find('(effects')
    eff_txt = block[eff:find_matching_paren(block, eff)] if eff >= 0 else ''
    sz = _SIZE_RE.search(eff_txt)
    h, w = (float(sz.group(1)), float(sz.group(2))) if sz else (1.0, 1.0)  # (size H W)
    th = _THICK_RE.search(eff_txt)
    pad = (float(th.group(1)) if th else 0.15 * h) / 2.0
    width = max(wide(ln) for ln in lines) * w + 0.25 * h  # + italic slant
    sp = _LINE_SPACING_RE.search(eff_txt)
    more = (len(lines) - 1) * _TEXT_PITCH * h * max(1.0, float(sp.group(1)) if sp else 1.0)
    height = _TEXT_LINE * h + more
    over, under = (h * max(r) for r in zip(*(_TEXT_REACH[
        0 if _TEXT_PLAIN_RE.fullmatch(ln) else 1 if ln.isascii() and '~{' not in ln else 2]
        for ln in lines)))
    j = _JUSTIFY_RE.search(eff_txt)
    just = j.group(1).split() if j else []
    if 'mirror' in just:
        just = ['right' if t == 'left' else 'left' if t == 'right' else t for t in just]
    x0 = 0.0 if 'left' in just else -width if 'right' in just else -width / 2
    y0 = 0.0 if 'top' in just else -height if 'bottom' in just else -height / 2
    first = y0 + _TEXT_BASELINE * h
    box = _rect(x0 - pad, first - over - pad, x0 + width + pad, first + more + under + pad)
    return ((float(at.group(1)), float(at.group(2))),
            float(at.group(3) or 0.0), box)


def _geoms(kind: str, block: str, xform, exact: bool = False, error: float = math.inf) -> list:
    """The shapely geometries (board coordinates) a mask graphic covers, text
    excepted: ONE per graphic, each containing the true shape. A stroke is the
    centre line buffered by half its width with mitred joins and square caps
    (both contain KiCad's round ones); a filled shape is its outline grown by
    the same half width; an arc is its chord path, widened by the chord's
    sagitta. `xform` maps the block's own coordinates to the board's.
    `exact`: the shape as KiCad draws it, its caps and joins round, an arc in
    no fewer chords than come within `error` (mm) of it."""
    from shapely.geometry import LineString, Point as Dot, Polygon
    from kicad_parser import find_matching_paren, kicad_poly_shape_points
    half = _stroke(block) / 2.0
    filled = _filled(block)

    def stroke(pts, closed=False):
        if half <= 0 or len(pts) < 2:
            return None
        line = LineString(list(pts) + ([pts[0]] if closed else []))
        return line.buffer(half) if exact else line.buffer(half, cap_style='square', join_style='mitre')

    def area(pts):
        g = Polygon(pts)
        if not g.is_valid:
            g = g.buffer(0)
        return g if half <= 0 else g.buffer(half) if exact else g.buffer(half, join_style='mitre')

    if kind == 'rect':
        a, b = _xy(block, 'start'), _xy(block, 'end')
        if not a or not b:
            return []
        pts = xform(_rect(a[0], a[1], b[0], b[1]))
        g = area(pts) if filled else stroke(pts, closed=True)
        return [g] if g is not None else []
    if kind == 'circle':
        c, e = _xy(block, 'center'), _xy(block, 'end')
        if not c or not e:
            return []
        r = math.hypot(e[0] - c[0], e[1] - c[1])
        cc = xform([c])[0]
        if exact and (filled or half > 0):
            return [Dot(cc).buffer(r + half, 32).difference(Dot(cc).buffer(r - half, 32) if r > half and not filled else Dot())]
        if filled or r <= half:
            return [Polygon(_circle(cc, r + half))]
        if half <= 0:
            return []
        return [Polygon(_circle(cc, r + half), [_circle(cc, r - half, outside=False)])]
    if kind == 'poly':
        p = block.find('(pts')
        if p < 0:
            return []
        pts = xform(kicad_poly_shape_points(block[p:find_matching_paren(block, p)]))
        if filled and len(pts) >= 3:
            return [area(pts)]
        g = stroke(pts, closed=len(pts) >= 3)
        return [g] if g is not None else []
    if kind == 'line':
        a, b = _xy(block, 'start'), _xy(block, 'end')
        g = stroke(xform([a, b])) if a and b else None
        return [g] if g is not None else []
    if kind == 'arc':
        a, m, b = _xy(block, 'start'), _xy(block, 'mid'), _xy(block, 'end')
        if not (a and m and b) or half <= 0:
            return []
        pts, sag = _arc_points(*xform([a, m, b]), error)
        return [LineString(pts).buffer(half) if exact else
                LineString(pts).buffer(half + sag, cap_style='square', join_style='mitre')]
    return []


def _point_in(p: Point, poly: Sequence[Point]) -> bool:
    x, y = p
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def _pad_trees(footprints, copper_graphics=None, routed_nets=None) -> Dict[str, tuple]:
    """{copper side: (STRtree, [copper shape])} of every pad with a net (its
    real size and tilt; round and rounded pads by their enclosing rectangle)
    and every FILLED copper graphic (`copper_graphics`, Segments whose
    `graphic_ring` is set: a SOT89 tab, a filled land): an opening drawn over
    copper exposes that copper, exactly as a pad's own opening does, and the
    copper already keeps every net it does not grant out (#1181)."""
    from shapely import STRtree, affinity
    from shapely.geometry import Polygon, box
    shapes: Dict[str, list] = {'F.Cu': [], 'B.Cu': []}
    seen_rings = set()
    for seg in copper_graphics or ():
        ring = getattr(seg, 'graphic_ring', None)
        if not ring or len(ring) < 3 or id(ring) in seen_rings:
            continue
        seen_rings.add(id(ring))
        if seg.layer in shapes:
            g = Polygon(ring)
            shapes[seg.layer].append(g if g.is_valid else g.buffer(0))
    # A pad's opening is exempt so its own net can leave it; a net with one
    # pad never routes, and exempting it only opened the band around it to
    # every OTHER net, whose copper there is bare in the opening
    # (solder_mask_bridge: scalenode-cm4 SP6 under the N1 logo).
    npads: Dict[int, int] = {}
    for fp in (footprints or {}).values():
        for pad in getattr(fp, 'pads', ()) or ():
            nid = getattr(pad, 'net_id', 0)
            if nid:
                npads[nid] = npads.get(nid, 0) + 1
    routed = set(routed_nets or ()) | {n for n, c in npads.items() if c > 1}
    for fp in (footprints or {}).values():
        for pad in getattr(fp, 'pads', ()) or ():
            if getattr(pad, 'net_id', 0) not in routed:
                continue
            x, y = pad.global_x, pad.global_y
            hx, hy = pad.size_x / 2.0, pad.size_y / 2.0
            g = box(x - hx, y - hy, x + hx, y + hy)
            rr = getattr(pad, 'rect_rotation', 0.0) or 0.0
            if rr:
                g = affinity.rotate(g, rr, origin=(x, y))
            lays = set(pad.layers or ())
            for cu in ('F.Cu', 'B.Cu'):
                if cu in lays or '*.Cu' in lays or 'F&B.Cu' in lays:
                    shapes[cu].append(g)
    return {cu: (STRtree(gs), gs) for cu, gs in shapes.items() if gs}


def _rings(geom):
    """[(outline, holes)] of a shapely (Multi)Polygon, as point lists."""
    polys = getattr(geom, 'geoms', [geom])
    out = []
    for g in polys:
        if g.is_empty or g.geom_type != 'Polygon' or g.area <= 1e-9:
            continue
        out.append((list(g.exterior.coords)[:-1],
                    [list(h.coords)[:-1] for h in g.interiors]))
    return out


def _unowned(geom, pads):
    """The artwork of one side that is no pad's opening (module doc): every
    netted pad whose copper meets it, grown by OWN_MARGIN, is cut out."""
    if pads is None or geom.is_empty:
        return geom
    from shapely import union_all
    tree, shapes = pads
    hit = tree.query(geom, predicate='intersects')
    if len(hit) == 0:
        return geom
    grown = union_all([shapes[i].buffer(OWN_MARGIN, join_style='mitre') for i in hit])
    return geom.difference(grown)


def board_mask_artwork(pcb_data) -> List[dict]:
    """The board's mask artwork keep-outs, read once from the board file
    (pcb_data.source_path) the first time a router asks and kept on
    board_info.mask_artwork (None = not read yet), so a parse that never
    routes pays nothing. Footprint artwork takes the footprint's pose from
    pcb_data, so a part moved in memory carries its artwork along.
    A board parsed again has it from the last reading of the same in this
    process (`_READ`): each stage of a bus parses the board for its plan."""
    bi = pcb_data.board_info
    if getattr(bi, 'mask_artwork', None) is None:
        key = _hangs_on(pcb_data)
        if key is None:
            bi.mask_artwork, bi.mask_drawn = _read_mask(pcb_data)
            return bi.mask_artwork
        if key not in _READ:
            _READ[key] = pickle.dumps(_read_mask(pcb_data), pickle.HIGHEST_PROTOCOL)
            while len(_READ) > 4:
                _READ.popitem(last=False)
        bi.mask_artwork, bi.mask_drawn = pickle.loads(_READ[key])
    return bi.mask_artwork


_READ = collections.OrderedDict()               # {_hangs_on: what _read_mask gave}, the last few


def _hangs_on(pcb_data) -> Optional[bytes]:
    """The digest of all that a reading of the mask takes: the file and those beside it, the parts as they stand with their nets, the
    filled copper drawn, the nets of the zones, the board's margins and layers. None for a board that cannot be written down."""
    from kicad_parser import board_key
    path = getattr(pcb_data, 'source_path', '') or ''
    board = {k: v for k, v in vars(pcb_data.board_info).items() if k not in ('mask_artwork', 'mask_drawn')}
    drawn = [s for s in getattr(pcb_data, 'segments', ()) or () if getattr(s, 'graphic', False) and getattr(s, 'graphic_ring', None)]
    nets = [getattr(z, 'net_id', 0) for z in getattr(pcb_data, 'zones', ()) or ()]
    asked = board_key(path) if path else None, getattr(pcb_data, 'footprints', None), drawn, nets, board
    try:
        return hashlib.sha1(pickle.dumps(asked, pickle.HIGHEST_PROTOCOL)).digest()
    except (pickle.PicklingError, TypeError, AttributeError):
        return None


def _read_mask(pcb_data) -> Tuple[List[dict], List['DrawnOpening']]:
    """(board_mask_artwork's keep-outs, the openings one by one), read from the board's file."""
    from kicad_parser import release_text_caches, text_to_read
    bi = pcb_data.board_info
    path, drawn, art = getattr(pcb_data, 'source_path', '') or '', [], []
    if path and os.path.isfile(path):
        drawn = list(_drawings(text_to_read(path), getattr(pcb_data, 'footprints', None)))
        release_text_caches()                # (they held the board's text for the rest of the run, as after a parse)
    bare = list(_pads_without_copper(pcb_data))
    opened = _openings([*drawn, *bare], pcb_data)
    # (a pad of mask alone is closed to others where a net's pad stands in it, a jumper's bridge, a thermal pad's window.
    # Alone it is a probe's spot on the one track that passes there)
    windows = [(o.shape, o.layer[0] + '.Mask') for o in opened if o.kind == 'pad' and o.nets]
    # (a hole's opening is no artwork: copper keeps out of it as out of a pad's, by the project's distance alone)
    rings = [d for d in bare if d[2] != 'pad']
    # (KiCad's check gives a drawn shape the board's mask margin, as it does a pad, and compares to the last nanometre)
    margin, to_copper = (max(0.0, getattr(bi, k, 0.0) or 0.0) for k in ('pad_to_mask_clearance', 'mask_to_copper_clearance'))
    for those, clearance in ((drawn, max(MASK_REGISTRATION, margin + to_copper + 2e-3)), (windows, max(MASK_REGISTRATION, to_copper + 2e-3)),
                             (rings, to_copper)):
        if those:
            art += _keepouts(
                those, getattr(pcb_data, 'footprints', None),
                [s for s in getattr(pcb_data, 'segments', ()) or ()
                 if getattr(s, 'graphic', False) and getattr(s, 'graphic_ring', None)],
                {getattr(z, 'net_id', 0) for z in getattr(pcb_data, 'zones', ()) or ()}, clearance)
    return art, opened


def _pads_without_copper(pcb_data):
    """The openings of the pads that have no copper, as `_graphics` gives a shape: a pad of mask alone ('pad'), and the ring
    an unplated hole's pad opens round it ('hole': its land, and its mask margin where it names a copper layer), where that
    reaches past what the hole's own clearance keeps free -- a connector's peg in a land of mask alone, a screw's hole.
    'land': one whose pad names a copper layer and is wider than the drill, which KiCad takes for copper of its own."""
    import routing_defaults
    from shapely import union_all
    from shapely.geometry import LineString, Point as Dot, Polygon
    from kicad_parser import pad_drill_capsule, pad_is_bare_hole
    from net_keepouts import _pad_copper_rings
    from paste_apertures import pad_has_copper, resolve_mask_margin
    from plane_pad_tap import fab_floor_clearance_track
    info, least = pcb_data.board_info, None
    for key, fp in (getattr(pcb_data, 'footprints', None) or {}).items():
        for pad in fp.pads if 'allow_soldermask_bridges' not in (getattr(fp, 'attrs', None) or ()) else ():
            layers = pad.layers or ()
            sides = [m for m in _MASK_TO_CU if m in layers or '*.Mask' in layers or 'F&B.Mask' in layers]
            if not sides or pad_has_copper(pad):
                continue
            shape, kind, margin = union_all([Polygon(r) for r in _pad_copper_rings(pad)]), 'pad', 0.0
            if pad.drill:
                names_copper, own = any(l.endswith('.Cu') for l in layers), getattr(pad, 'local_clearance', 0.0) or 0.0
                kind = 'land' if names_copper and not pad_is_bare_hole(pad) else 'hole'
                least = fab_floor_clearance_track(pcb_data)[0] if least is None else least
                a, b, r = pad_drill_capsule(pad)
                held = (Dot(a) if a == b else LineString([a, b])).buffer(r + max(routing_defaults.NPTH_TO_TRACK_CLEARANCE, own))
                if kind == 'land':                       # (copper to every step)
                    held = held.union(shape.buffer(max(least, own)))
                if names_copper:
                    margin = resolve_mask_margin(pad, fp, info)
                    shape = shape.buffer(margin)
                # (0.01: both are circles made of straight pieces)
                if shape.buffer(getattr(info, 'mask_to_copper_clearance', 0.0) or 0.0).difference(held.buffer(0.01)).area < 1e-3:
                    continue
            # (the polygon stands round a circle, up to 5 um off it: what asks whether copper lies inside takes the circle)
            exact = shape if pad.shape != 'circle' else Dot(pad.global_x, pad.global_y).buffer(pad.size_x / 2 + margin, 32)
            for mask in sides if not shape.is_empty else ():
                yield shape, mask, kind, key, lambda exact=exact: [exact]


@dataclass
class DrawnOpening:
    """One shape drawn on a mask layer, text apart: an opening of its own, as KiCad asks each by itself, those that touch
    included. Or what a pad without copper opens (`_pads_without_copper`)."""
    kind: str                     # 'hole', 'land' or 'pad' (a pad's without copper), else how it is drawn, 'rect' .. 'zone'
    owner: str                    # the footprint's key, '' where the board itself draws it
    layer: str                    # the copper layer it lays bare, 'F.Cu' | 'B.Cu'
    shape: object                 # (shapely, in board coordinates; of one no pad is near, it may stand a stroke's corner out)
    nets: FrozenSet[int]          # of the pads that stand in it
    near: List[tuple]             # [(net id, its copper's shape)] of the pads in it and within 2 * OWN_MARGIN
    margin: float = 0.0           # mm copper keeps from it: what a reader asks for (as of a pad's, paste_apertures.MaskOpening)
    grown: float = 0.0            # mm KiCad's check takes it for larger: the board's mask margin, which it gives a drawn shape
                                  # as it gives a pad's (the fab opens it as drawn), but not a zone, which it does not look at

    @property
    def centre(self) -> Point:
        """the middle of its box"""
        x0, y0, x1, y1 = self.shape.bounds
        return (x0 + x1) / 2.0, (y0 + y1) / 2.0

    @property
    def checked(self):
        """its shape as KiCad's check has it"""
        return self.shape.buffer(self.grown) if self.grown else self.shape

    @property
    def reach(self) -> float:
        """No point of it is farther than this from `centre`."""
        x0, y0, x1, y1 = self.shape.bounds
        return math.hypot(x1 - x0, y1 - y0) / 2.0 + self.margin

    def track_distance(self, x1: float, y1: float, x2: float, y2: float) -> float:
        """From the line (x1, y1)-(x2, y2) to its edge, negative inside."""
        from shapely.geometry import LineString, Point as Dot
        line = Dot(x1, y1) if (x1, y1) == (x2, y2) else LineString([(x1, y1), (x2, y2)])
        off = self.shape.distance(line)
        if off == 0.0:              # (as deep as the line comes)
            within = self.shape.intersection(line)
            off = -max(self.shape.boundary.distance(g.interpolate(t / 8, normalized=True) if g.length else g)
                       for g in getattr(within, 'geoms', [within]) for t in range(9))
        return off - self.margin

    def label(self) -> str:
        """'the opening U3 draws on F.Mask'"""
        who = self.owner or 'the board'
        if self.kind == 'zone':
            return f'the opening a zone of {who} makes on {self.layer[0]}.Mask'
        what = f'round a hole of {who}' if self.kind in ('hole', 'land') else f'{who} has' if self.kind == 'pad' else f'{who} draws'
        return f'the opening {what} on {self.layer[0]}.Mask'


def _openings(drawn, pcb_data) -> List[DrawnOpening]:
    """The shapes of `_drawings` as openings: text is none, nor is a shape of a footprint that allows bridges between its
    pads (KiCad's check leaves its openings out)."""
    from shapely import STRtree, box, total_bounds, union_all
    from shapely.geometry import Point as Dot, Polygon
    from net_keepouts import _pad_copper_rings
    from paste_apertures import pad_on_copper_side
    footprints = getattr(pcb_data, 'footprints', None) or {}
    margin = max(getattr(pcb_data.board_info, 'pad_to_mask_clearance', 0.0) or 0.0, 0.0)
    out: List[DrawnOpening] = []
    exact: Dict[int, object] = {}
    for g, mask, kind, owner, make in drawn:
        if make is not None and 'allow_soldermask_bridges' not in (getattr(footprints.get(owner), 'attrs', None) or ()):
            out.append(DrawnOpening(kind, owner, _MASK_TO_CU[mask], g if kind in _DRAWN else make()[0], frozenset(), [],
                                    grown=0.0 if kind in ('hole', 'land', 'pad', 'zone') else margin))
            exact[id(out[-1])] = make
    for cu in sorted({o.layer for o in out}):
        here = [o for o in out if o.layer == cu]
        shapes = [o.shape for o in here]
        tree, round_all = STRtree(shapes), box(*total_bounds(shapes))
        # (those near any shape at all; a custom pad's copper may lie to one side of its middle)
        pads = [p for fp in footprints.values() for p in fp.pads if p.net_id and pad_on_copper_side(p, cu) and round_all.distance(
            Dot(p.global_x, p.global_y)) <= p.size_x + p.size_y + 2 * OWN_MARGIN]
        if not pads:
            continue
        copper = [union_all([Polygon(ring) for ring in _pad_copper_rings(p)]) for p in pads]
        for i, k in zip(*tree.query(copper, predicate='dwithin', distance=2 * OWN_MARGIN)):
            here[k].near.append((pads[i].net_id, copper[i]))
        for o in here:
            if o.near:
                # (the exact shape is made of those alone: a picture is drawn in tens of thousands of them)
                o.shape = exact[id(o)]()[0]
                o.nets = frozenset(net for net, pad in o.near if o.shape.intersects(pad))
    return out


def take_over(pcb_data, source) -> None:
    """What was read of SOURCE's mask serves PCB_DATA too, the file a run on it wrote, where the two number their nets alike and
    no part stands elsewhere: a picture in the mask is drawn in tens of thousands of shapes, seconds a reading"""
    def told(p):
        return {i: n.name for i, n in p.nets.items()}, {k: (f.x, f.y, f.rotation, f.layer) for k, f in p.footprints.items()}
    if getattr(source.board_info, 'mask_drawn', None) and told(pcb_data) == told(source):
        pcb_data.board_info.mask_artwork, pcb_data.board_info.mask_drawn = source.board_info.mask_artwork, source.board_info.mask_drawn


def board_drawn_openings(pcb_data) -> List[DrawnOpening]:
    """The openings drawn in the board's solder mask, read with its artwork (`board_mask_artwork`)."""
    board_mask_artwork(pcb_data)
    return getattr(pcb_data.board_info, 'mask_drawn', None) or []


def reach_as_drawn(pcb_data) -> int:
    """THE OPENING THAT A LIBRARY DRAWS ROUND EACH PAD, by strokes on the mask layer, is that pad's own: its `Pad.mask_reach` becomes as
    wide as the farthest point of what is drawn round it, with the board's mask margin, which KiCad gives a drawn shape. For the fan-outs,
    which ask each pad how far to keep off it and know no regions. Not where that is more than OWN_MARGIN, nor where it is as far as the
    part's next pad of another net: nothing could leave that one any more. How many pads it changed"""
    from shapely import get_coordinates, points, union_all
    from shapely.geometry import Polygon
    from net_keepouts import _pad_copper_rings
    from paste_apertures import pad_on_copper_side
    bi, by = pcb_data.board_info, {}
    if getattr(bi, 'mask_keepouts', None) is False:
        return 0
    for o in board_drawn_openings(pcb_data):
        if len(o.nets) == 1 and o.kind not in ('hole', 'land') and o.owner in pcb_data.footprints:
            by.setdefault((o.owner, o.layer), []).append(o)
    more, changed = max(0.0, getattr(bi, 'mask_to_copper_clearance', 0.0) or 0.0), set()
    for (ref, cu), its in sorted(by.items(), key=lambda t: t[0]):
        pads = [(p, union_all([Polygon(ring) for ring in _pad_copper_rings(p)])) for p in pcb_data.footprints[ref].pads if pad_on_copper_side(p, cu)]
        for o in its:
            corners = points(get_coordinates(o.shape))
            far, k = min(((float(copper.distance(corners).max()), k) for k, (p, copper) in enumerate(pads)
                          if p.net_id in o.nets and o.shape.intersects(copper)), default=(0.0, None))
            reach = far + o.grown + more
            if k is None or not pads[k][0].mask_reach + 1e-6 < reach <= OWN_MARGIN:
                continue
            pad, copper = pads[k]
            if reach < min((copper.distance(c) for q, c in pads if q.net_id != pad.net_id), default=math.inf):
                pad.mask_reach = reach
                changed.add(id(pad))
    return len(changed)


def closed_to_others(pcb_data, least: float) -> List[Tuple[DrawnOpening, FrozenSet[int], List[tuple]]]:
    """[(an opening, one of those that say the same, the nets that may enter, [(outline, holes)])]: the room the
    artwork's keep-outs leave free round the pads (`_unowned`), which is closed to every other net. An opening is the nets'
    whose pads stand in it; one no pad stands in, those of the pads the room was left for. Left out is what the pads keep
    free by themselves, `least` round each (mm)."""
    drawn = board_drawn_openings(pcb_data)
    if not drawn:
        return []
    from shapely import covers, prepare, union_all
    from shapely.geometry import Polygon
    by: Dict[tuple, tuple] = {}
    for cu in ('F.Cu', 'B.Cu'):
        its = [(o, may) for o in drawn if o.layer == cu and o.near
               for may in [o.nets or frozenset(net for net, _copper in o.near if o.kind != 'pad')] if may]
        shut = union_all([Polygon(a['polygon'], a['holes']) for a in pcb_data.board_info.mask_artwork if cu in a['layers']])
        prepare(shut)
        wide = [o.checked for o, _may in its]
        for (o, may), whole, closed in zip(its, wide, covers(shut, wide) if its else ()):
            room = None if closed else whole.difference(shut)
            if room is not None and room.difference(
                    union_all([copper.buffer(least) for net, copper in o.near if net in may])).area > 1e-4:
                by.setdefault((cu, may), (o, []))[1].append(room)
    return [(o, may, _rings(union_all(rooms))) for (_cu, may), (o, rooms) in by.items()]


def routing_keepouts(pcb_data) -> List[dict]:
    """Rule-area keep-outs, plus mask artwork unless the run opted out
    (board_info.mask_keepouts, set by batch_route's mask_keepouts; None, as
    every other engine leaves it, is routing_defaults.MASK_KEEPOUTS)."""
    bi = pcb_data.board_info
    keepouts = list(getattr(bi, 'keepouts', None) or [])
    on = getattr(bi, 'mask_keepouts', None)
    if on is None:
        import routing_defaults
        on = routing_defaults.MASK_KEEPOUTS
    if on:
        keepouts += board_mask_artwork(pcb_data)
    return keepouts


def _entry(poly, holes, cu, mask, clearance):
    return {'polygon': poly, 'holes': holes, 'layers': {cu},
            'tracks_allowed': False, 'vias_allowed': False,
            'copper_pour_allowed': True, 'pads_allowed': True,
            'footprints_allowed': True, 'in_footprint': False,
            'owner': '', 'name': mask + ' artwork', 'mask_artwork': True,
            # not copper: the copper stays this clear of it (MASK_REGISTRATION),
            # not a copper clearance (the stamper and the smoother read this)
            'clearance': clearance}


def _graphics(content: str, footprints, on=_MASK_LAYER_RE):
    """(shapely geometry, mask layer, its kind, the key of the footprint that
    draws it or '', a call that makes the [exact shape], None for text) per
    mask graphic, found from its mask `(layer ...)` token (a whole-file walk
    per footprint cost more than the artwork itself). A footprint graphic is
    placed by its footprint's pose. `on`: the layer's token, where it is
    another's drawings that are wanted (margin_layer)."""
    from bisect import bisect_right
    from kicad_parser import (find_matching_paren, footprint_at_match,
                              _footprint_blocks_by_key, local_to_global)
    from shapely.geometry import Polygon
    spans = None
    poses = {}
    seen = set()
    # every graphic start in one linear pass; a mask token belongs to the
    # nearest graphic before it (an rfind per token is quadratic on a board
    # of tens of thousands of mask graphics)
    # (the mask tokens first: a board with none has no artwork to place, and
    # the pass over every graphic of the file -- tens of thousands of
    # footprint drawings on some boards, a second a read -- finds nothing to
    # give them)
    masks = list(on.finditer(content))
    if not masks:
        return
    gstarts, gmatch = [], []
    for m in _GRAPHIC_RE.finditer(content):
        gstarts.append(m.start())
        gmatch.append(m)
    for lm in masks:
        pos = lm.start()
        gi = bisect_right(gstarts, pos) - 1
        if gi < 0:
            continue
        start, m = gstarts[gi], gmatch[gi]
        if start in seen:
            continue
        end = find_matching_paren(content, start)
        if end <= pos:
            continue          # the layer token is not this graphic's
        seen.add(start)
        block = content[start:end]
        key = ''
        if m.group(1) == 'gr':
            xform = list
        else:
            if spans is None:
                spans = list(_footprint_blocks_by_key(content))
                starts = [sp[0] for sp in spans]
            i = bisect_right(starts, start) - 1
            if i < 0 or spans[i][1] <= start:
                continue
            fs, fe, key = spans[i]
            if fs not in poses:
                fp = (footprints or {}).get(key)
                if fp is not None:
                    poses[fs] = (fp.x, fp.y, fp.rotation or 0.0)
                else:
                    at = footprint_at_match(content[fs:fe])
                    poses[fs] = ((float(at.group(1)), float(at.group(2)),
                                  float(at.group(3) or 0.0)) if at else (0.0, 0.0, 0.0))
            fx, fy, fr = poses[fs]

            def xform(pts, fx=fx, fy=fy, fr=fr):
                return [local_to_global(fx, fy, fr, x, y) for x, y in pts]
        if m.group(2) == 'text':
            anchor, ang, box = _text_box(block)
            if anchor is None:
                continue
            # The text's own angle is absolute in the file (KiCad 6+), so only
            # its anchor follows the footprint pose.
            ax, ay = xform([anchor])[0]
            geoms, exact = [Polygon([(ax + x, ay + y) for x, y in (_rot(p, ang) for p in box)])], None
        else:
            geoms, exact = _geoms(m.group(2), block, xform), partial(_geoms, m.group(2), block, xform, exact=True)
        for g in geoms:
            if not g.is_empty:
                yield g, lm.group(1), m.group(2), key, exact


def _zones(content: str, footprints):
    """What `_graphics` gives, per ZONE on a mask layer that is no rule area: its fill as the file has it, else its
    outline, which KiCad fills before it plots. One of a part that has moved since the file was written goes with the part."""
    from bisect import bisect_right
    from shapely import union_all
    from shapely.geometry import Polygon
    from kicad_parser import (_footprint_blocks_by_key, _global_to_local, _iter_zone_spans, _zone_starts, find_matching_paren,
                              footprint_pose, local_to_global, zone_outline_points)
    # (what most boards end with: the zones' heads alone name no mask layer)
    if not any('.Mask' in content[m.end():content.find('(polygon', m.end())] for m in _zone_starts(content)):
        return
    spans = None
    for at, body, in_footprint in _iter_zone_spans(content):
        head = body[:body.find('(polygon')]
        its = re.search(r'\(layers?\s+([^)]+)\)', head)
        its = set(its.group(1).replace('"', ' ').split()) if its and '(keepout' not in head else set()
        masks = [m for m in _MASK_TO_CU if its & {m, '*.Mask', 'F&B.Mask'}]
        if not masks:
            continue
        key, was, now = '', None, None
        if in_footprint:
            if spans is None:
                spans = list(_footprint_blocks_by_key(content))
            fs, fe, key = spans[bisect_right([s[0] for s in spans], at) - 1]
            fp, was = (footprints or {}).get(key), footprint_pose(content[fs:fe])
            now = (fp.x, fp.y, fp.rotation or 0.0) if fp is not None else was
        for mask in masks:
            rings = []
            for m in re.finditer(r'\(filled_polygon\b', body):
                fill = body[m.start():find_matching_paren(body, m.start())]
                on = re.search(r'\(layer\s+"?([^")\s]+)"?\)', fill)
                if on is None or on.group(1) == mask:
                    rings.append([(float(x), float(y)) for x, y in re.findall(r'\(xy\s+(\S+)\s+([^\s)]+)\)', fill)])
            if not rings and '(polygon' in body:
                p = body.find('(polygon')
                rings = [zone_outline_points(body[p:find_matching_paren(body, p)])]
            if was is not None and now != tuple(was):
                rings = [[local_to_global(*now, *_global_to_local(*was, x, y)) for x, y in r] for r in rings]
            shape = union_all([Polygon(r).buffer(0) for r in rings if len(r) >= 3])
            if not shape.is_empty:
                yield shape, mask, 'zone', key, lambda shape=shape: [shape]


def _drawings(content: str, footprints):
    """All that is drawn on the mask layers of a board file: its graphics and its zones"""
    yield from _graphics(content, footprints)
    yield from _zones(content, footprints)


def extract_mask_artwork(content: str, footprints=None, copper_graphics=None,
                         routed_nets=None) -> List[dict]:
    """Keep-out dicts for the F.Mask / B.Mask artwork of a board (see module
    doc): the union of every graphic and zone on a side, minus the pads' own openings,
    so a logo of many strokes is a few polygons rather than one per stroke.
    `footprints` (parse_kicad_pcb's) supply the pads whose own mask openings
    are exempt, and the footprints' poses; None exempts nothing.
    `copper_graphics` (filled graphic copper Segments) are exempt the same
    way: an opening over a footprint's copper tab is that tab's opening.
    `routed_nets` are nets routed even with a single pad (a zone's net): their
    lone pad keeps its opening exempt too."""
    return _keepouts(_drawings(content, footprints), footprints, copper_graphics, routed_nets)


def drawn_pieces(content: str, cu: str) -> List[Tuple[object, list]]:
    """[(a piece of what is drawn in the mask over the outer layer CU, [(shape, a call that gives [it as it is drawn], None for
    text)] of the drawings it is made of)]: drawings that touch are one opening. A piece CONTAINS what it is made of, with square
    corners where a stroke's are round (`_geoms`): whoever asks how near something comes asks the shapes as they are drawn"""
    from shapely import STRtree, union_all
    its = [(g, make) for g, mask, _kind, _key, make in _drawings(content, None) if _MASK_TO_CU[mask] == cu]
    if not its:
        return []
    whole = union_all([g for g, _make in its])
    pieces = [p for p in getattr(whole, 'geoms', [whole]) if p.geom_type == 'Polygon' and not p.is_empty]
    out = [(p, []) for p in pieces]
    for i, k in zip(*STRtree(pieces).query([g for g, _make in its], predicate='intersects')):
        out[k][1].append(its[i])
    return out


def _keepouts(drawn, footprints, copper_graphics, routed_nets, clearance=MASK_REGISTRATION) -> List[dict]:
    """`extract_mask_artwork` of what is `drawn` (`_drawings`)."""
    from shapely import union_all
    found = {'F.Mask': [], 'B.Mask': []}
    for g, mask, *_more in drawn:
        found[mask].append(g)
    if not any(found.values()):
        return []
    pads = _pad_trees(footprints, copper_graphics, routed_nets)
    out = []
    for mask, geoms in found.items():
        if not geoms:
            continue
        cu = _MASK_TO_CU[mask]
        rest = _unowned(union_all(geoms), pads.get(cu))
        for keep, keep_holes in _rings(rest):
            out.append(_entry(keep, keep_holes, cu, mask, clearance))
    return out
