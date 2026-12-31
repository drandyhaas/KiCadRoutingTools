"""The openings of the solder mask, a pad's own, a via's and those a part or the board draws, and how other nets' copper
keeps out.

The mask leaves a pad bare and a ring round it: the pad's mask expansion (its own, else its footprint's, else the board's).
Another net's track or via in that ring lies bare beside the pad, with nothing between the two that would stop solder: KiCad
reports it as solder_mask_bridge, an error, however well the copper keeps its clearance. A board whose openings reach
further than the clearance it is routed at (0.2 mm round every pad against a clearance of 0.127) got them by the hundred.

`Pad.mask_reach` (`set_reach`, which both parse paths call) is the ring's width plus the project's
solder_mask_to_copper_clearance, and `keep(pad, layer)` what it asks for on a copper layer: the outer layer the opening is
on, 0 everywhere else. It is a field of its own beside `Pad.local_clearance`: a clearance is a rule between any two items,
two pads among them, and replaces the class's; an opening is no such rule, and what keeps copper off a pad is the larger of
the two. Every step that lays copper reads it where it reads the pad's own clearance -- most of them through the config
(GridRouteConfig.pad_override_clearance and pad_pair_clearance_before_override).

A SHAPE DRAWN ON A MASK LAYER is an opening too (a push button's contact field, the bare field under a module, a logo). A net
with a pad in it may enter it, the others keep out: regions the engines hold (net_keepouts.derive_mask_openings), and for
what no pad stands in the artwork's keep-outs (mask_artwork.py).

A VIA has one where the board's setup leaves its vias open (`OpenVias`): a track keeps off it through the kinds' channel of
the clearances (kicad_dru.ScopedClearanceRules.hold_open_vias), a new via off the pads through regions of its own
(net_keepouts.derive_mask_openings), the pours by their clearance (pour_last.mask_needs).

NO NET STAYS OPEN FOR AN OPENING. Its room is kept free of every other net, so it is still there at the end: a gap no way was
found for is asked once more with the openings `lifted`, and the run names the nets that lie in one (`rows_of`, the count
check_drc's `mask-opening` makes of a board too).

On by default with the mask artwork (mask_artwork.py), and off with it: route.py --no-mask-keepouts.
"""
import contextlib
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

#: KiCad's own play when it compares a distance with a rule (mm)
EPS = 5e-4
#: (mm) A track as narrow as any fab draws it
_NARROW = 0.07
_SIDES = {'F.Cu': ('F.Mask', '*.Mask', 'F&B.Mask'), 'B.Cu': ('B.Mask', '*.Mask', 'F&B.Mask')}


def kicad_looks(margins, board_info) -> float:
    """How far (mm) round an opening KiCad's check looks for other copper: twice the largest expansion and the least web of mask, or the
    project's mask-to-copper distance or the largest silk clearance, where one of those is more. MARGINS: the pads'. The board's own counts
    among them though every pad has another, for each track is asked with it"""
    own = float(getattr(board_info, 'pad_to_mask_clearance', 0.0) or 0.0)
    return max(2.0 * max(0.0, own, max(margins, default=0.0)) + float(getattr(board_info, 'mask_min_web', 0.0) or 0.0),
               float(getattr(board_info, 'mask_to_copper_clearance', 0.0) or 0.0), float(getattr(board_info, 'silk_clearance', 0.0) or 0.0))


def set_reach(footprints, board_info) -> None:
    """`Pad.mask_reach` of every pad: its resolved mask expansion and the project's mask-to-copper distance. 0 for a pad
    without copper, one no opening lies on, those of a footprint that allows such bridges (KiCad's check leaves its openings
    out), and for all of them in a run told not to keep out of the mask.

    An opening SMALLER than its pad (a margin below 0: the window in the ground pad under a package) lays nothing bare beside
    it. KiCad's check names the copper there all the same: it compares squares, so a margin of -2 mm is as one of 2 to it, less
    the item's own width, for whatever it finds near the pad, as far as it looks (`kicad_looks`; probed, 10.0.6).
    `Pad.mask_window` is that: (the margin without its sign, how far KiCad looks, how far off the middle of the part's
    nearest pin is and how far off a pin's outer end, the width the run lays its tracks at); what a piece keeps by it depends on how wide
    it is (`keep`)"""
    from paste_apertures import pad_has_copper, resolve_mask_margin
    to_copper = float(getattr(board_info, 'mask_to_copper_clearance', 0.0) or 0.0)
    off = getattr(board_info, 'mask_keepouts', None) is False
    margins = {id(p): resolve_mask_margin(p, fp, board_info) for fp in footprints.values() for p in fp.pads if pad_has_copper(p)}
    looks = kicad_looks(margins.values(), board_info)
    laid = board_info.mask_laid = getattr(board_info, 'mask_laid', None) or [_NARROW]
    for fp in footprints.values():
        allows = off or 'allow_soldermask_bridges' in (getattr(fp, 'attrs', None) or ())
        for pad in fp.pads:
            opens = not allows and id(pad) in margins and any(n.endswith('.Mask') for n in pad.layers or ())
            reach = margins[id(pad)] + to_copper if opens else 0.0
            pad.mask_reach = max(reach, 0.0)
            pad.mask_window = (-reach, looks, *_nearest_pin(pad, fp), laid) if reach < 0.0 < looks else None


def _nearest_pin(pad, fp) -> Tuple[float, float]:
    """How far (mm) the copper of PAD is from the middle of the nearest pin of its part, another net's, on a side of its own, and how
    far from the outer end of the one that ends nearest: a track that comes to that pin has to come so near"""
    from check_drc import point_to_pad_distance
    pins = [q for q in fp.pads if q is not pad and q.net_id and q.net_id != pad.net_id and set(q.layers) & set(pad.layers)]
    far = lambda q, x, y: point_to_pad_distance(q.global_x + x * q.size_x / 2, q.global_y + y * q.size_y / 2, pad)     # noqa: E731
    return (min((far(q, 0, 0) for q in pins), default=math.inf),
            min((max(far(q, *side) for side in ((1, 0), (-1, 0), (0, 1), (0, -1))) for q in pins), default=math.inf))


def laid_at(pcb_data, width) -> None:
    """The run lays its tracks WIDTH mm wide: what is asked with no width of its own (`keep`) is asked for that"""
    laid = getattr(pcb_data.board_info, 'mask_laid', None)
    if laid and width:
        laid[0] = float(width)


def keep(pad, layer=None, width=None, by_kicad=False, from_pin=False) -> float:
    """How far (mm) other nets' copper on `layer` keeps from the copper of `pad` because of its mask opening. No layer:
    the larger side's, for a via that reaches both. `width`: of the track or via that asks, the run's track where none is given;
    it counts beside an opening smaller than its pad alone (`set_reach`). Nothing lies bare there, so no pin is shut in for it:
    where what KiCad asks would cover a pin of the part whole, it ends a track's width short of the pin's outer end, by which the
    pin is left then; and short of its middle for a track of a fan-out, which begins there (FROM_PIN; the last look takes that
    end out again as far as it takes, pull_straight.out_of_windows). Who counts what KiCad names asks for all of it (BY_KICAD)"""
    reach, window = getattr(pad, 'mask_reach', 0.0) or 0.0, getattr(pad, 'mask_window', None)
    if window is not None:
        margin, looks, middle, outer, laid = window
        own, pin = laid[0] if width is None else width, middle if from_pin else outer
        ring = min(margin - own, looks)
        if ring > pin - own / 2 and not by_kicad:
            ring = pin - own
        reach = max(reach, ring)
    if reach <= 0.0 or layer is None:
        return reach
    return reach if any(n in pad.layers for n in _SIDES.get(layer, ())) else 0.0


def pad_asks(pad, layer=None, width=None, from_pin=False) -> float:
    """What the pad itself asks of other nets' copper on `layer` (none named: of a via, or of copper on any side), WIDTH wide:
    its own clearance or its opening, the larger. For a step that holds a pad at max(the pair's clearance, this)"""
    return max(getattr(pad, 'local_clearance', 0.0) or 0.0, keep(pad, layer, width, from_pin=from_pin))


@dataclass(frozen=True)
class OpenVias:
    """What the openings of VIAS ask on a board whose setup leaves its vias open (`(tenting (front no) ..)`), as KiCad
    10.0.6 measures it from copper to copper: the mask opens round a via as round a pad, by the board's margin, and another
    net's copper in it is a solder_mask_bridge as beside a pad."""
    layers: Tuple[str, ...]       # the outer layers they lie open on
    margin: float                 # mm the opening reaches past the via
    more: float                   # the project's mask-to-copper distance
    web: float                    # the least web of mask the board asks for between two openings

    @property
    def track(self) -> float:
        """from a track, or any copper with no opening of its own"""
        return self.margin + self.more

    @property
    def via(self) -> float:
        """from another via: the two openings and the web between them"""
        return 2 * self.margin + max(self.web, self.more)

    def pad(self, margin: float, is_open: bool) -> float:
        """from a pad: its own mask margin counts as well, covered or not"""
        return self.margin + max(margin, 0.0) + max(self.web if is_open else 0.0, self.more)


def open_vias(pcb_data) -> Optional[OpenVias]:
    """`OpenVias` of the board; None where its setup covers the vias, where nothing it asks is more than the least
    clearance copper keeps by itself, and in a run told not to keep out of the mask"""
    info = pcb_data.board_info
    tenting = (getattr(info, 'via_protection_setup', None) or {}).get('tenting', '')
    layers = tuple(l for l, side in (('F.Cu', 'front'), ('B.Cu', 'back')) if f'{side} no' in tenting)
    if not layers or getattr(info, 'mask_keepouts', None) is False:
        return None
    from plane_pad_tap import fab_floor_clearance_track
    got = OpenVias(layers, max(info.pad_to_mask_clearance, 0.0), info.mask_to_copper_clearance, info.mask_min_web)
    return got if max(got.via, got.pad(got.margin, True)) > fab_floor_clearance_track(pcb_data)[0] + 1e-9 else None


def bind(pcb_data, config, windows=None) -> bool:
    """Is there anything `lifted` would lift: an opening that keeps a way free of other nets' copper, a pad's that asks for more
    than the least clearance a gap is asked at, or a drawn one; or copper a part draws that is closed to its own pads' net?
    `windows` [(x0, y0, x1, y1)]: that which reaches into one"""
    from plane_pad_tap import fab_floor_clearance_track
    least = min(config.clearance, fab_floor_clearance_track(pcb_data)[0]) + 1e-6
    beside = max(config.track_width, config.via_size) / 2 + config.grid_step

    def reaches(p):
        off = math.hypot(p.size_x, p.size_y) / 2 + keep(p) + beside
        return any(x0 - off <= p.global_x <= x1 + off and y0 - off <= p.global_y <= y1 + off for x0, y0, x1, y1 in windows)
    if open_vias(pcb_data) is not None or any(
            keep(p) > least and (windows is None or reaches(p)) for ps in pcb_data.pads_by_net.values() for p in ps):
        return True
    from mask_artwork import routing_keepouts
    drawn = [ko['polygon'] for ko in [*(getattr(pcb_data, '_net_keepouts', None) or ()), *routing_keepouts(pcb_data)]
             if ko.get('mask_opening') or ko.get('mask_artwork')]
    from check_drc import own_copper_shut
    drawn += [line for _part, _layer, *line in own_copper_shut(pcb_data)]
    return bool(drawn) if windows is None else any(
        min(xs) <= x1 and max(xs) >= x0 and min(ys) <= y1 and max(ys) >= y0
        for xs, ys in (zip(*ring) for ring in drawn) for x0, y0, x1, y1 in windows)


@contextlib.contextmanager
def lifted(pcb_data):
    """The board without its mask openings for the block, those of its pads and those that are drawn, and with the copper a
    part draws open to the net of its pads (check_drc.graphic_open_nets): for the last question a gap is asked. What was
    read off them is read anew, and so are the rescue's maps (net_rescue._pristine_rescue_map: none of them knows of the
    openings in it, and one made with them would answer for a map without); a window cut inside the block shares the pads and
    keeps stores of its own (plane_pad_tap.make_local_window)"""
    from net_keepouts import attach
    had = [(p, p.mask_reach, p.mask_window) for ps in pcb_data.pads_by_net.values() for p in ps
           if getattr(p, 'mask_reach', 0.0) or getattr(p, 'mask_window', None)]
    kept = {k: pcb_data.__dict__.pop(k, None) for k in ('_foreign_pad_arr_cache', '_rescue_map_cache')}
    pcb_data._foreign_seg_arr_cache = None
    for p, _r, _w in had:
        p.mask_reach, p.mask_window = 0.0, None
    info, regions = pcb_data.board_info, getattr(pcb_data, '_net_keepouts', None) or []
    on, info.mask_keepouts = getattr(info, 'mask_keepouts', None), False
    opened, info.own_copper_open = getattr(info, 'own_copper_open', False), True
    stores = {k: v for k, v in pcb_data.__dict__.items() if k.startswith('_net_keepout')}
    if any(ko.get('mask_opening') for ko in regions):
        attach(pcb_data, [ko for ko in regions if not ko.get('mask_opening')])
    try:
        yield
    finally:
        for p, r, w in had:
            p.mask_reach, p.mask_window = r, w
        # (nobody asks the maps made in here again: a map of a large window is a hundred megabytes, and a view of the board
        # that is still about knows of them)
        (pcb_data.__dict__.get('_rescue_map_cache') or {}).clear()
        pcb_data.__dict__.update(kept)
        pcb_data._foreign_seg_arr_cache = None
        info.mask_keepouts, info.own_copper_open = on, opened
        pcb_data.__dict__.update(stores)


#: (mm) What those who read `pad_rows` may miss: they measure a track at points 20 um apart, up to half a micron too far beside the
#: corner of a pad, and take a tenth of one for nothing. KiCad has no such play with an opening: 0.3 um inside is an error.
MISSED = 1e-3


def pad_rows(pcb_data, layer, width=None):
    """`keep` of each row of single_ended_routing._foreign_pad_arrays(pcb_data, layer), in its order, for copper WIDTH wide, and
    what a reader of them may miss; None where no pad asks for anything there. Asked right after those rows, and kept in their
    own store, which knows when the pads change"""
    store = getattr(pcb_data, '_foreign_pad_arr_cache', None)
    if layer not in _SIDES or not store:
        return None
    rows = store[1]
    if 'mask windows' not in rows:
        rows['mask windows'] = any(getattr(p, 'mask_window', None) for ps in pcb_data.pads_by_net.values() for p in ps)
    if not rows['mask windows']:
        width = 0.0                     # (nothing here asks how wide it is)
    elif width is None:
        width = pcb_data.board_info.mask_laid[0]
    key = ('mask opening', layer, round(width, 4))
    if key not in rows:
        import numpy as np
        from net_queries import expand_pad_layers
        got = np.array([keep(p, layer, width) for ps in pcb_data.pads_by_net.values() for p in ps
                        if layer in expand_pad_layers(p.layers, [layer]) and not getattr(p, 'polygons', None)], dtype=float)
        rows[key] = np.where(got > 0.0, got + MISSED, 0.0) if got.any() else None
    return rows[key]


_CELL = 2.0


def rows_of(pcb_data, segments, vias) -> List[dict]:
    """The tracks and vias of `segments` / `vias` that lie in a mask opening of other nets: {'pad' (whose opening it is),
    'opening' (a drawn one, mask_artwork.DrawnOpening) or 'beside' (the open via), 'net_id' (the copper's), 'kind' 'track' | 'via', 'item', 'layer',
    'gap' (mm of room between the pad's copper, or the drawn edge, and this copper), 'need'}. What no pad stands in is the
    ground of the one net that lies there, a pour's or this: such a row is 'alone', and no finding to KiCad"""
    from check_drc import point_to_pad_distance, segment_to_pad_copper_distance
    from geometry_utils import via_on_layer
    grid: Dict[Tuple, list] = {}
    for s in segments:
        if s.layer in _SIDES and not getattr(s, 'graphic', False):
            n = int(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / _CELL) + 1
            for at in {(int((s.start_x + (s.end_x - s.start_x) * t / n) // _CELL),
                        int((s.start_y + (s.end_y - s.start_y) * t / n) // _CELL)) for t in range(n + 1)}:
                grid.setdefault((s.layer, *at), []).append(('track', s))
    for v in vias:
        for l in _SIDES:
            if via_on_layer(v, l):
                grid.setdefault((l, int(v.x // _CELL), int(v.y // _CELL)), []).append(('via', v))

    def beside(layer, x0, y0, x1, y1):
        """the pieces on `layer` whose cells the box meets, each once"""
        seen = set()
        for i in range(int(x0 // _CELL), int(x1 // _CELL) + 1):
            for j in range(int(y0 // _CELL), int(y1 // _CELL) + 1):
                for kind, it in grid.get((layer, i, j), ()):
                    if id(it) not in seen:
                        seen.add(id(it))
                        yield kind, it
    out: List[dict] = []
    ties: Dict[int, set] = {}
    for nid, pads in pcb_data.pads_by_net.items() if grid else ():
        for p in pads:
            for l in _SIDES:
                need = keep(p, l, 0.0, by_kicad=True)
                if need <= 0.0:
                    continue
                r = math.hypot(p.size_x, p.size_y) / 2 + need + 1.0
                for kind, it in beside(l, p.global_x - r, p.global_y - r, p.global_x + r, p.global_y + r):
                    if it.net_id == nid:
                        continue
                    gap = (segment_to_pad_copper_distance(it.start_x, it.start_y, it.end_x, it.end_y, p) - it.width / 2
                           if kind == 'track' else point_to_pad_distance(it.x, it.y, p) - it.size / 2)
                    need = keep(p, l, it.width if kind == 'track' else it.size, by_kicad=True)
                    if gap >= need - EPS:
                        continue
                    if it.net_id not in ties:
                        ties[it.net_id] = set(pcb_data.net_tie_exempt_pad_ids(it.net_id) or ())
                    if id(p) not in ties[it.net_id]:
                        out.append(dict(pad=p, net_id=it.net_id, kind=kind, item=it, layer=l, gap=gap, need=need))
    if getattr(pcb_data.board_info, 'mask_keepouts', None) is not False:
        out += _rows_beside_open_vias(pcb_data, segments, vias)
        for layer in {at[0] for at in grid}:
            out += _drawn_rows(pcb_data, layer, list({id(it): (kind, it) for at, its in grid.items() if at[0] == layer
                                                      for kind, it in its if it.net_id}.values()))
    return out


def _rows_beside_open_vias(pcb_data, segments, vias) -> List[dict]:
    """`rows_of` for the openings of vias (`OpenVias`): a track or a second via in one, 'beside' it; and an open via that
    stands nearer to a pad of another net, or to an unplated hole, than the two openings let it, as copper at that 'pad'
    (less what the pad's own opening counts). [] on a board whose setup covers its vias"""
    asked = open_vias(pcb_data)
    if asked is None:
        return []
    import numpy as np
    from shapely import STRtree
    from shapely.geometry import LineString, Point
    from check_drc import point_to_pad_distance
    from fab_notes import effective_via_protection
    from geometry_utils import via_on_layer
    from paste_apertures import resolve_mask_margin
    info, out = pcb_data.board_info, []
    for layer in asked.layers:
        side = {'F.Cu': 'front', 'B.Cu': 'back'}[layer]
        opened = [v for v in vias if via_on_layer(v, layer) and f'{side} no' in effective_via_protection(
            v.tenting_attrs, info.via_protection_setup).get('tenting', '')]
        if not opened:
            continue
        ours = {id(v) for v in opened}
        others = [('via', v, Point(v.x, v.y), v.size / 2) for v in vias if via_on_layer(v, layer)] + [
            ('track', s, LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]), s.width / 2) for s in segments
            if s.layer == layer and not getattr(s, 'graphic', False)]
        half = np.array([v.size / 2 for v in opened])
        widest = max(r for _k, _i, _g, r in others)
        for i, k in zip(*STRtree([g for _k, _i, g, _r in others]).query(
                [Point(v.x, v.y) for v in opened], predicate='dwithin', distance=half + widest + max(asked.via, asked.track))):
            v, (kind, it, line, r) = opened[i], others[k]
            if it is v or it.net_id == v.net_id or kind == 'via' and id(it) in ours and id(it) < id(v):
                continue
            need = asked.via if id(it) in ours else asked.track
            gap = float(line.distance(Point(v.x, v.y))) - r - v.size / 2
            if gap < need - EPS:
                out.append(dict(beside=v, net_id=it.net_id, kind=kind, item=it, layer=layer, gap=gap, need=need))
        tree = STRtree([Point(v.x, v.y) for v in opened])
        for fp in pcb_data.footprints.values():
            for p in fp.pads if 'allow_soldermask_bridges' not in (fp.attrs or ()) else ():
                if not any(l.endswith('.Cu') for l in p.layers) or not (
                        p.drill or layer in p.layers or '*.Cu' in p.layers or 'F&B.Cu' in p.layers):
                    continue
                need = asked.pad(resolve_mask_margin(p, fp, info), any(m in p.layers for m in _SIDES[layer]))
                reach = math.hypot(p.size_x, p.size_y) / 2 + need + float(half.max())
                for i in tree.query(Point(p.global_x, p.global_y), predicate='dwithin', distance=reach):
                    v = opened[i]
                    gap = point_to_pad_distance(v.x, v.y, p) - v.size / 2
                    if (not p.net_id or v.net_id != p.net_id) and keep(p, layer) - EPS <= gap < need - EPS:
                        out.append(dict(pad=p, net_id=v.net_id, kind='via', item=v, layer=layer, gap=gap, need=need))
    return out


def pours_on(pcb_data, layer) -> List[Tuple[int, object]]:
    """[(net id, the outline without its cut-outs, shapely)] of the pours of nets on LAYER"""
    from shapely.geometry import Polygon
    from kicad_parser import pour_zones
    return [(z.net_id, Polygon(z.polygon, [h for h in z.holes or () if len(h) > 2]).buffer(0))
            for z in pour_zones(getattr(pcb_data, 'zones', None) or ()) if z.net_id and z.layer == layer and len(z.polygon) > 2]


def _drawn_rows(pcb_data, layer, items) -> List[dict]:
    """`rows_of` for the openings on `layer` that are no pad's own (mask_artwork.DrawnOpening) and ITEMS [(kind, track or via)]"""
    import numpy as np
    from shapely import STRtree
    from shapely.geometry import LineString, Point
    from mask_artwork import board_drawn_openings
    opened = [o for o in board_drawn_openings(pcb_data) if o.layer == layer]
    if not opened or not items:
        return []
    to_copper = float(getattr(pcb_data.board_info, 'mask_to_copper_clearance', 0.0) or 0.0)
    ends = [(it.start_x, it.start_y, it.end_x, it.end_y) if kind == 'track' else (it.x, it.y, it.x, it.y) for kind, it in items]
    half = np.array([(it.width if kind == 'track' else it.size) / 2 for kind, it in items])
    met: Dict[int, list] = {}
    lines = [Point(e[:2]) if e[:2] == e[2:] else LineString([e[:2], e[2:]]) for e in ends]
    for i, k in zip(*STRtree([o.shape for o in opened]).query(lines, predicate='dwithin',
                                                              distance=half + to_copper + max(o.grown for o in opened))):
        kind, it = items[i]
        need = to_copper + opened[k].grown
        if it.net_id not in opened[k].nets:
            gap = opened[k].track_distance(*ends[i]) - half[i]
            if gap < need - EPS:
                met.setdefault(k, []).append(dict(opening=opened[k], net_id=it.net_id, kind=kind, item=it, layer=layer,
                                                  gap=float(gap), need=need))
    poured = pours_on(pcb_data, layer) if met else []
    out: List[dict] = []
    for k, got in sorted(met.items()):
        o = opened[k]
        # (an unplated land is copper of its own to KiCad: one net there is one too many)
        alone = not o.nets and o.kind != 'land' and len({r['net_id'] for r in got} | {
            net for net, pour in poured if pour.intersects(o.checked)}) < 2
        # (alone at a probe's spot it is where it should be)
        out += [] if alone and o.kind == 'pad' else [dict(r, alone=True) for r in got] if alone else got
    return out


def own_rows(pcb_data, vias) -> List[dict]:
    """The vias of `vias` whose ring lies in the mask opening of a pad of their OWN net, where the pad's solder can reach
    them: {'pad', 'net_id', 'item', 'layer', 'gap' (mm from the pad's copper to the ring), 'need' (how far the opening reaches
    past that copper), 'hole' (does the opening reach the drilled hole, where solder runs away, and not the ring alone)}, a row
    a via, pad and side. KiCad asks nothing of copper of one net.

    Not among them: a via whose middle is in the pad (via-in-pad, fab_notes.via_in_pad_sites), and one whose barrel is in
    that pad's paste opening on that side (check_drc's `via-in-paste`); it is still asked beside every other pad."""
    from check_drc import point_to_pad_distance
    from geometry_utils import via_on_layer
    from paste_apertures import _pad_overlaps, apertures_for_net, mask_openings, via_paste_penetration
    grid: Dict[Tuple, list] = {}
    for v in vias:
        if v.net_id:
            grid.setdefault((v.net_id, int(v.x // _CELL), int(v.y // _CELL)), []).append(v)
    widest = max((v.size or 0.6 for v in vias), default=0.0) / 2
    out: List[dict] = []
    for o in mask_openings(pcb_data) if grid else ():
        layer, pad, (x, y), r = o.layer[0] + '.Cu', o.pad, o.centre, o.reach + widest
        for v in [v for i in range(int((x - r) // _CELL), int((x + r) // _CELL) + 1)
                  for j in range(int((y - r) // _CELL), int((y + r) // _CELL) + 1) for v in grid.get((o.net_id, i, j), ())]:
            size = v.size or 0.6
            if math.hypot(v.x - x, v.y - y) > o.reach + size / 2 or not via_on_layer(v, layer):
                continue
            off = point_to_pad_distance(v.x, v.y, pad)
            if off <= 1e-6 or off - size / 2 >= o.margin - EPS:
                continue
            # (the pad's paste may be a pad of its own, without a number, or drawn)
            if any(ap.layer[0] == o.layer[0] and via_paste_penetration(v.x, v.y, size, ap) > 1e-6 and _pad_overlaps(ap, pad)
                   for ap in apertures_for_net(pcb_data, v.net_id)):
                continue
            out.append(dict(pad=pad, net_id=v.net_id, item=v, layer=layer, gap=off - size / 2, need=o.margin,
                            hole=off - (v.drill or 0.0) / 2 < o.margin - EPS))
    return out


def where(row) -> str:
    """A row of `rows_of`'s opening: 'U3.7' (a pad's), 'the opening U3 draws on F.Mask', 'the open via at 10.50, 20.00'"""
    if 'beside' in row:
        return f"the open via at {row['beside'].x:.2f}, {row['beside'].y:.2f}"
    return f"{row['pad'].component_ref}.{row['pad'].pad_number}" if 'pad' in row else row['opening'].label()


def entered(pcb_data, segments=None, vias=None) -> List[dict]:
    """`rows_of` told by net: {'net', 'pad' (whose opening it is, 'REF.NUMBER', or 'the opening REF draws on F.Mask'),
    'layer', 'deep_mm' (how much of the ring, or of the drawn opening, the copper takes), 'pieces'}, a row a net, opening and
    side, the deepest first. The copper given, else the board's"""
    got: Dict[Tuple, dict] = {}
    for r in rows_of(pcb_data, pcb_data.segments if segments is None else segments, pcb_data.vias if vias is None else vias):
        net = getattr(pcb_data.nets.get(r['net_id']), 'name', '') or f"net_{r['net_id']}"
        row = got.setdefault((net, where(r), r['layer']), dict(net=net, pad=where(r), layer=r['layer'], deep_mm=0.0, pieces=0))
        row['deep_mm'] = max(row['deep_mm'], round(r['need'] - r['gap'], 3))
        row['pieces'] += 1
    return sorted(got.values(), key=lambda r: (-r['deep_mm'], r['net'], r['pad'], r['layer']))


def audit_shipped(pcb_data, had, segments=None, vias=None, ran_on=None) -> List[dict]:
    """The end of a route run: the nets that lie in a mask opening of other nets on the board it ships and did not
    at its start (HAD: `entered` of the board it was given), said and returned. RAN_ON: the board of the run, where
    PCB_DATA is the file it wrote, read again. It only reports, so a failure is no more than said"""
    try:
        if ran_on is not None:
            from mask_artwork import take_over
            take_over(pcb_data, ran_on)
        old = {(r['net'], r['pad'], r['layer']) for r in had or ()}
        rows = [r for r in entered(pcb_data, segments, vias) if (r['net'], r['pad'], r['layer']) not in old]
    except Exception as exc:                                    # noqa: BLE001
        print(f"  WARNING: mask-opening disclosure skipped ({type(exc).__name__}: {exc})")
        return []
    if rows:
        by = {}
        for r in rows:
            by.setdefault(r['net'], []).append(r)
        which = "a mask opening of other nets" if any(' ' in r['pad'] for r in rows) else "the mask opening of another net's pad"
        print(f"\n  In {which} (KiCad: solder_mask_bridge): {len(by)} net(s) -- " + '; '.join(
            f"{net} {rs[0]['deep_mm']:.3f} mm deep at {', '.join(r['pad'] for r in rs[:3])}{' ...' if len(rs) > 3 else ''}"
            for net, rs in list(by.items())[:12]) + (f'; {len(by) - 12} more' if len(by) > 12 else ''))
    return rows
