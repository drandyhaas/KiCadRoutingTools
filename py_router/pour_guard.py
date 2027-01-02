"""Foreign-pour guard (#1260): a pour this run cannot repair is not cut.

Routing a track through another net's copper pour is normal in KiCad: the
refill clears the pour around the track. What is NOT normal is a track that
cuts a pour into pieces. KiCad then deletes every piece that no longer
touches a pad of the pour's net (island removal), and if the pour was the
only copper joining two of that net's pads, the net is broken after refill.
The routed board reads clean before that refill, because the fill written
in the file is the old one.

The plane finalize (#562) repairs such cuts, but only for the zone nets in
the run's own scope. A zone net outside it is excluded BY PLAN, so a cut in
its pour ships. The #424 plane-fragility cost does not stop the cut either:
it prices a pour's NARROW parts, which is the right proxy for a plane that
signals must cross, but a wide pour spanning the whole route is cut by any
crossing, and the cost is zero in the middle of it. #1260's board is that
case: a 12 mm pour of ZONE_NET across the full height between SIG's two
pads, and `route.py --nets SIG` drew SIG straight through it.

The guard is topological rather than a cost. A routed net that enters a
fill island must leave it again unless one of its terminals (a pad, via or
stub end) lies inside the island or one of its holes. A path that enters an
island and leaves it again joins two points of the island's outer boundary,
so it separates the island into two pieces. An island no routed net has a
terminal inside can therefore only be CUT by this run, never used.

Such an island is a BARRIER when the cut would cost something: it touches
two or more of its own net's pads, vias or tracks (the cut can separate
them), or one, and is at least the minimum island area (the cut loses the
far side; KiCad's default floor, 10 mm^2, or the zone's own in area mode).
`build_base_obstacle_map` stamps a barrier as a hard track and via keep-out,
at the larger of the pair clearance and the zone's own clearance, like a pad
or an existing track of another net. Routing goes around it, or the net
fails.

Everything else stays crossable, which keeps ordinary routing over a pour
working. A full-board GND pour holds every pad on the board, and a track
leaving a pad inside it opens a slot from a hole to the outer edge, which
divides nothing. A small island on one pad loses only a sliver of copper to
a cut. Another net CAN still cut an island that holds a routed terminal, so
the outermost run grades those zone nets again on the copper it ships
(`audit_pour_cuts`) and names any it left with more disconnected pads than
the input had. The audit reports; it does not refuse.

Scope: the zone nets outside the run, which are the ones the finalize
excludes (`matches_net_filter` against the caller's net filter, the finalize's
own test) and which the run does not route or rip. Nested sub-runs (the
reconciliation laps, the finalize's repair sub-runs) inherit the top-level
run's barriers through the `pour_barriers` kwarg instead of recomputing them
from their own, narrower scope.

Geometry: the exact KiCad fill when it can be had (the GUI's live-board
provider, else a refill of the source file, both memoised and shared with
the plane-fragility field), else the zone outlines, which over-cover.

`KICAD_POUR_GUARD=0` turns the guard off, for A/B.
"""
from __future__ import annotations

import collections
import functools
import math
import os
import struct
import types
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np

from kicad_parser import pour_zones
from progress_stages import tick


def _zone_net_name(pcb_data, zone) -> Optional[str]:
    net = (pcb_data.nets or {}).get(zone.net_id)
    name = getattr(net, 'name', None) or getattr(zone, 'net_name', None)
    return name or None


def out_of_scope_zone_nets(pcb_data, net_names, routed_ids,
                           layers: Iterable[str]) -> Dict[int, str]:
    """{net_id: name} of the zone nets on `layers` that this run neither
    routes nor repairs.

    Out of scope = not one of the caller's `net_names` (the run's nets, by
    name -- the test the plane finalize uses to exclude a zone net BY PLAN:
    a name, never a namesake of one on another sheet) and not among
    `routed_ids` (the nets the run routes or may rip). No names means every
    net is in scope, as it is for the finalize."""
    if not net_names:
        return {}
    layers = set(layers or ())
    routed = set(routed_ids or ())
    scope = set(net_names)
    out: Dict[int, str] = {}
    for z in pour_zones(getattr(pcb_data, 'zones', None) or []):
        if not z.net_id or z.net_id in routed or z.layer not in layers:
            continue
        name = _zone_net_name(pcb_data, z)
        if not name or name in scope:
            continue
        out[z.net_id] = name
    return out


def fill_islands(pcb_data, wanted: Dict[Tuple[str, str], list]):
    """({(net name, layer): [polygon, ...]}, source, why) for the wanted
    (net, layer) pairs.

    The exact fill first: the live-board provider (GUI), then a refill of
    `pcb_data.source_path` (CLI). Both are memoised on the board state, so
    the plane-fragility field that asks next pays nothing. When neither is
    available, the zone outlines in `wanted`'s values are returned instead:
    an outline covers at least the fill, so a barrier drawn from it is never
    smaller than the copper it protects."""
    why = ''
    provider = getattr(pcb_data, 'exact_fill_provider', None)
    if provider is not None:
        try:
            fills = provider()
            if fills:
                return ({k: fills.get(k, []) for k in wanted},
                        'live_board', '')
            why = 'the live-board fill poured nothing'
        except Exception as e:                       # noqa: BLE001
            why = f'live-board fill failed ({type(e).__name__}: {e})'
    src = getattr(pcb_data, 'source_path', None)
    if src and os.path.isfile(src):
        try:
            from kicad_exact_fill import refill_islands_ex
            fills, st = refill_islands_ex(src)
            if st.ok and fills is not None:
                return ({k: fills.get(k, []) for k in wanted},
                        'kicad_refill', '')
            why = st.why()
        except Exception as e:                       # noqa: BLE001
            why = f'{type(e).__name__}: {e}'
    elif not why:
        why = 'no board file to refill'
    return {k: list(v) for k, v in wanted.items()}, 'zone_outlines', why


def _terminal_points(pcb_data, routed_ids) -> np.ndarray:
    """(N, 2) points where a routed net's copper starts: its pads, vias and
    existing track ends. A route may begin at any of them."""
    routed = set(routed_ids or ())
    pts: List[Tuple[float, float]] = []
    for nid in routed:
        for p in (pcb_data.pads_by_net or {}).get(nid, []) or []:
            pts.append((p.global_x, p.global_y))
    for v in pcb_data.vias:
        if v.net_id in routed:
            pts.append((v.x, v.y))
    for s in pcb_data.segments:
        if s.net_id in routed:
            pts.append((s.start_x, s.start_y))
            pts.append((s.end_x, s.end_y))
    if not pts:
        return np.empty((0, 2), dtype=np.float64)
    return np.asarray(pts, dtype=np.float64)


def _anchor_points(pcb_data, net_id, layer):
    """((N, 2) points, (N,) item index) of the copper a pour of `net_id` on
    `layer` hangs from: the net's pads on that layer (or through it), its
    vias, and its tracks on that layer (both ends of one track are ONE item).
    KiCad keeps a fill island only while it touches one of them."""
    from net_queries import expand_pad_layers
    pts: List[Tuple[float, float]] = []
    item: List[int] = []
    k = 0
    for p in (pcb_data.pads_by_net or {}).get(net_id, []) or []:
        if p.pad_type == 'np_thru_hole':
            continue
        if (p.drill or 0) > 0 or layer in expand_pad_layers(p.layers or [],
                                                            [layer]):
            pts.append((p.global_x, p.global_y))
            item.append(k)
            k += 1
    for v in pcb_data.vias:
        if v.net_id == net_id:
            pts.append((v.x, v.y))
            item.append(k)
            k += 1
    for s in pcb_data.segments:
        if s.net_id == net_id and s.layer == layer:
            pts += [(s.start_x, s.start_y), (s.end_x, s.end_y)]
            item += [k, k]
            k += 1
    if not pts:
        return np.empty((0, 2), dtype=np.float64), np.empty(0, dtype=np.int64)
    return (np.asarray(pts, dtype=np.float64),
            np.asarray(item, dtype=np.int64))


def _label(mask: np.ndarray):
    """4-connected component labels of a boolean grid, as ndimage.label numbers
    them (KiCad's own python has no scipy)."""
    from run_raster import Runs
    labels, n = Runs.of_array(mask).pieces(False)
    return labels.all(), n


#: Hull rasters above this many cells are taken at a coarser step.
_HULL_CELL_BUDGET = 4_000_000


class IslandHull:
    """One fill island and its holes, for "is this point inside it?".

    The island is rasterised at `step` only when a query point falls inside
    its bounding box; every non-fill cell connected to the raster's border is
    outside, every other non-fill cell is a hole. A point in a hole is one a
    route can start from without entering the island from outside, and the
    hole a thermal relief or a clearance opens is where the pour's own pads
    sit."""

    def __init__(self, poly, step: float):
        self.poly = poly
        xs = [p[0] for p in poly]
        ys = [p[1] for p in poly]
        self.box = (min(xs), min(ys), max(xs), max(ys))
        self.step = step
        self._raster = None

    def _build(self):
        x0, y0, x1, y1 = self.box
        step = self.step
        cells = ((x1 - x0) / step + 5) * ((y1 - y0) / step + 5)
        if cells > _HULL_CELL_BUDGET:
            step = step * float(np.sqrt(cells / _HULL_CELL_BUDGET))
        from obstacle_map import _rasterize_polygon_box
        from routing_config import GridCoord
        coord = GridCoord(step)
        gx_lo, gy_lo, nx, ny, inside, _ = _rasterize_polygon_box(
            self.poly, coord, 2 * step)
        if inside is None:
            self._raster = (coord, 0, 0, 0, 0, None)
            return
        fill = inside.reshape(ny, nx)
        labels, _n = _label(~fill)
        border = np.unique(np.concatenate([labels[0, :], labels[-1, :],
                                           labels[:, 0], labels[:, -1]]))
        hull = fill | ((labels > 0) & ~np.isin(labels, border))
        self._raster = (coord, gx_lo, gy_lo, nx, ny, hull)

    def contains(self, pts: np.ndarray) -> np.ndarray:
        """Bool mask over `pts` (N, 2): inside the island or one of its holes."""
        out = np.zeros(len(pts), dtype=bool)
        if not len(pts):
            return out
        x0, y0, x1, y1 = self.box
        sel = ((pts[:, 0] >= x0) & (pts[:, 0] <= x1)
               & (pts[:, 1] >= y0) & (pts[:, 1] <= y1))
        if not sel.any():
            return out
        if self._raster is None:
            self._build()
        coord, gx_lo, gy_lo, nx, ny, hull = self._raster
        if hull is None:
            return out
        k = np.nonzero(sel)[0]
        # GridCoord.to_grid, vectorised (np.rint rounds half to even, as
        # Python's round does).
        i = np.rint(pts[k, 0] * coord.inv_step).astype(np.int64) - gx_lo
        j = np.rint(pts[k, 1] * coord.inv_step).astype(np.int64) - gy_lo
        ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
        out[k[ok]] = hull[j[ok], i[ok]]
        return out


def _poly_area(poly) -> float:
    a = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        a += x1 * y2 - x2 * y1
    return abs(a) / 2.0


#: KiCad's default minimum island area (ZONE_SETTINGS, probed on 10.0:
#: 10 mm^2): the size below which KiCad's own "remove islands below area"
#: mode does not think a piece of pour worth keeping.
KICAD_MIN_ISLAND_AREA_MM2 = 10.0


def _min_island_area(zones) -> float:
    """The area a single-anchor island must reach to be guarded: the zone's
    own `island_area_min` when it removes islands by area (mode 2), else
    KiCad's default."""
    floors = [float(z.island_area_min) for z in zones
              if getattr(z, 'island_removal_mode', 0) == 2
              and (getattr(z, 'island_area_min', 0) or 0) > 0]
    return min(floors) if floors else KICAD_MIN_ISLAND_AREA_MM2


def compute_pour_barriers(pcb_data, layers, routed_ids, net_names,
                          grid_step: float):
    """(barriers, report) for this run.

    An island of an out-of-scope pour is a BARRIER when no routed net has a
    terminal inside it (so this run could only cut it) and a cut would cost
    something: it touches two or more of its net's pads, vias or tracks (a
    cut can separate them), or one and is at least the minimum island area
    (a cut loses the far side). An island below that area with one anchor
    stays crossable -- a cut there shaves copper off one pad -- and so does
    one with no anchor, which KiCad does not keep.

    `barriers` is what `GridRouteConfig.pour_barriers` holds, one entry per
    (net, layer) with a barrier island: {'net', 'layer', 'polygons',
    'clearance'}. `report` is the JSON-ready account: the geometry source
    and, per (net, layer), the islands blocked and left crossable."""
    oos = out_of_scope_zone_nets(pcb_data, net_names, routed_ids, layers)
    if not oos:
        return [], None
    layers = set(layers)
    wanted: Dict[Tuple[str, str], list] = {}
    zones_of: Dict[Tuple[str, str], list] = {}
    net_of: Dict[Tuple[str, str], int] = {}
    clearance: Dict[Tuple[str, str], float] = {}
    for z in pour_zones(pcb_data.zones):
        if z.net_id not in oos or z.layer not in layers:
            continue
        key = (oos[z.net_id], z.layer)
        net_of[key] = z.net_id
        zones_of.setdefault(key, []).append(z)
        if len(z.polygon or ()) >= 3:
            wanted.setdefault(key, []).append(list(z.polygon))
        if z.clearance is not None:
            clearance[key] = max(clearance.get(key, 0.0), float(z.clearance))
    if not wanted:
        return [], None
    islands, source, why = fill_islands(pcb_data, wanted)
    terms = _terminal_points(pcb_data, routed_ids)
    barriers: List[dict] = []
    rows: List[dict] = []
    for key in sorted(wanted):
        net, layer = key
        a_pts, a_item = _anchor_points(pcb_data, net_of[key], layer)
        floor = _min_island_area(zones_of[key])
        blocked: List[list] = []
        crossable = minor = 0
        for poly in islands.get(key) or []:
            if len(poly) < 3:
                continue
            hull = IslandHull(poly, grid_step)
            if hull.contains(terms).any():
                crossable += 1
                continue
            anchors = len(set(a_item[hull.contains(a_pts)].tolist()))
            if anchors >= 2 or (anchors == 1 and _poly_area(poly) >= floor):
                blocked.append([(float(x), float(y)) for x, y in poly])
            else:
                minor += 1
        if blocked:
            barriers.append({'net': net, 'layer': layer, 'polygons': blocked,
                             'clearance': clearance.get(key)})
        if blocked or crossable or minor:
            rows.append({'net': net, 'layer': layer,
                         'blocked_islands': len(blocked),
                         'blocked_mm2': round(sum(_poly_area(p)
                                                  for p in blocked), 1),
                         'crossable_islands': crossable,
                         'minor_islands': minor})
    report = {'source': source, 'why': why, 'pours': rows}
    return barriers, report


def install_pour_barriers(config, pcb_data, routed_ids, net_names,
                          given=None):
    """Set `config.pour_barriers` for this run and return the report (None
    when there is nothing to say).

    `given` is a parent run's list (a nested sub-run inherits it rather than
    recomputing from its own narrower scope); an empty list is a real answer,
    "the parent blocked nothing"."""
    import env_knobs
    if given is not None:
        config.pour_barriers = list(given)
        return None
    if not env_knobs.POUR_GUARD:
        config.pour_barriers = []
        return None
    barriers, report = compute_pour_barriers(
        pcb_data, config.layers, routed_ids, net_names, config.grid_step)
    config.pour_barriers = barriers
    if report is None:
        return None
    for r in report['pours']:
        if r['blocked_islands']:
            print(f"Pour guard (#1260): {r['net']} pour on {r['layer']} is "
                  f"outside this run's nets, and no routed net has a pad "
                  f"inside {r['blocked_islands']} of its island(s) "
                  f"({r['blocked_mm2']} mm^2) -- blocked, so no track cuts "
                  f"them (KICAD_POUR_GUARD=0 reverts)")
        left = []
        if r['crossable_islands']:
            left.append(f"{r['crossable_islands']} hold a routed net's "
                        f"terminal")
        if r['minor_islands']:
            left.append(f"{r['minor_islands']} are below the minimum island "
                        f"area on one anchor")
        if left:
            print(f"Pour guard (#1260): {r['net']} pour on {r['layer']}: "
                  f"islands left crossable -- {'; '.join(left)}")
    if report['source'] == 'zone_outlines' and barriers:
        print(f"Pour guard (#1260): no exact fill ({report['why']}); "
              f"blocking the zone OUTLINES, which cover more than the fill")
    return report


def _barrier_keepouts(config, pcb_data):
    """[(net, layer, polygons, bbox, clearance)] of the `config.pour_barriers`
    islands, at the clearance `add_pour_barrier_obstacles` stamps."""
    name_to_id = {n.name: nid for nid, n in (pcb_data.nets or {}).items()}
    rows = []
    for b in getattr(config, 'pour_barriers', None) or ():
        polys = [p for p in b.get('polygons') or () if p]
        if not polys:
            continue
        nid = name_to_id.get(b.get('net'))
        pair = (config.obstacle_clearance(nid) if nid is not None
                else config.clearance)
        bbox = (min(x for p in polys for x, _ in p), min(y for p in polys for _, y in p),
                max(x for p in polys for x, _ in p), max(y for p in polys for _, y in p))
        rows.append((b.get('net'), b.get('layer'), polys, bbox,
                     max(pair, b.get('clearance') or 0.0)))
    return rows


def barrier_track_clear_fn(config, pcb_data):
    """A (x1, y1, x2, y2, layer, w) -> bool predicate: does a track keep out
    of every pour barrier island, at the clearance `add_pour_barrier_obstacles`
    stamps? None when the run has no barrier. For the passes that move copper
    after the router: a shortcut must not undo the detour it took round one."""
    from check_drc import _segment_to_polys_distance
    rows = _barrier_keepouts(config, pcb_data)
    if not rows:
        return None

    def clear_of(x1, y1, x2, y2, layer, w):
        for _net, blayer, polys, (bx0, by0, bx1, by1), clear in rows:
            if blayer != layer:
                continue
            need = clear + w / 2.0
            if (max(x1, x2) < bx0 - need or min(x1, x2) > bx1 + need
                    or max(y1, y2) < by0 - need or min(y1, y2) > by1 + need):
                continue
            if _segment_to_polys_distance(x1, y1, x2, y2, polys)[0] < need - 1e-6:
                return False
        return True
    return clear_of


@functools.lru_cache(maxsize=256)
def _island_shape(ring):
    """An island prepared for the distance to many places: the few a run has
    are asked about in each of its via searches."""
    import shapely
    shape = shapely.Polygon(ring)
    shapely.prepare(shape)
    return shape


def _island_shapes(row):
    return [_island_shape(tuple(map(tuple, ring))) for ring in row[2] if len(ring) > 2]


def _vias_enter(row, shapes, xs, ys, size) -> np.ndarray:
    """Per place (arrays): whether a via of `size` there enters the barrier
    `row`, whose islands are `shapes`."""
    import shapely
    _net, _layer, _polys, (x0, y0, x1, y1), clear = row
    reach, into = clear + size / 2, np.zeros(len(xs), dtype=bool)
    near = np.flatnonzero((x0 - reach <= xs) & (xs <= x1 + reach)
                          & (y0 - reach <= ys) & (ys <= y1 + reach))
    if len(near):
        at = shapely.points(xs[near], ys[near])
        for shape in shapes:
            into[near] |= shapely.dwithin(shape, at, reach - 1e-6)
    return into


def barrier_via_site_filter(config, pcb_data, via_size: float):
    """An (x, y) -> bool predicate: may a through via sit at (x, y) outside
    every pour barrier's keep-out? None when the run has no barrier. For the
    pad taps' via search, which `add_pour_barrier_obstacles` never reaches.
    `.many` answers for arrays of places: such a search asks for every open
    cell it can reach, a hundred thousand and more in a run."""
    rows = [(r, _island_shapes(r)) for r in _barrier_keepouts(config, pcb_data)]
    if not rows:
        return None

    def many(xs, ys):
        return ~np.logical_or.reduce([_vias_enter(*r, xs, ys, via_size) for r in rows])

    def may(x, y):
        return bool(many(np.array([x]), np.array([y]))[0])
    may.many = many
    return may


#: sample pitch (mm) along a trace when its part on its own pad is set aside
OWN_PAD_SAMPLE_MM = 0.01


def _pad_on_layer(pad, layer) -> bool:
    if getattr(pad, 'pad_type', '') == 'np_thru_hole':
        return False
    layers = getattr(pad, 'layers', None) or ()
    return layer in layers or '*.Cu' in layers


def _disk_on_pad(x, y, h, pad) -> bool:
    """True when the disk of radius `h` at (x, y) lies wholly on `pad`'s
    copper: that much of a trace adds nothing a pour has to clear, since the
    pour already keeps its clearance from the pad there."""
    from check_drc import (pad_corner_radius, point_to_rect_distance,
                           _into_pad_frame, _point_in_poly,
                           point_to_segment_distance)
    polys = getattr(pad, 'polygons', None)
    if polys:
        for poly in polys:
            n = len(poly)
            if n >= 3 and _point_in_poly(x, y, poly) and min(
                    point_to_segment_distance(x, y, *poly[i], *poly[(i + 1) % n])
                    for i in range(n)) >= h - 1e-9:
                return True
        return False
    # the pad eroded by h: a rounded rect h smaller each side, its corner
    # radius h smaller too
    hx, hy = pad.size_x / 2 - h, pad.size_y / 2 - h
    if hx < 0 or hy < 0:
        return False
    r = max(min(pad_corner_radius(pad), pad.size_x / 2, pad.size_y / 2) - h, 0.0)
    rot = getattr(pad, 'rect_rotation', 0.0) or 0.0
    if rot:
        rad = math.radians(rot)
        x, y = _into_pad_frame(x, y, pad, math.cos(rad), math.sin(rad))
    return point_to_rect_distance(x, y, pad.global_x, pad.global_y, hx, hy, r) <= 1e-9


def _off_pad_clear(s, polys, need, pads) -> bool:
    """True when every part of trace `s` that is not on one of `pads` keeps
    `need` (clearance + half width) from `polys`, sampled along the trace."""
    from check_drc import _point_to_polys_distance
    h = s.width / 2
    n = max(1, int(math.ceil(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
                             / OWN_PAD_SAMPLE_MM)))
    for i in range(n + 1):
        t = i / n
        x = s.start_x + t * (s.end_x - s.start_x)
        y = s.start_y + t * (s.end_y - s.start_y)
        if any(_disk_on_pad(x, y, h, p) for p in pads):
            continue
        if _point_to_polys_distance(x, y, polys) < need - 1e-6:
            return False
    return True


def barrier_entered(config, pcb_data, segments, vias, own_pads=()) -> Optional[str]:
    """The net of the first pour barrier whose keep-out one of `segments` or
    `vias` (through vias) enters, else None.

    `own_pads`: the pad(s) the copper taps. The part of a trace lying on its
    own pad's copper is not measured -- the pour already keeps its clearance
    from the pad there, so that copper cannot cut it further. Only the trace
    copper off the pad is held to the keep-out."""
    from check_drc import _segment_to_polys_distance
    for row in _barrier_keepouts(config, pcb_data):
        net, layer, polys, _bbox, clear = row
        if vias and any(_vias_enter(row, _island_shapes(row), np.array([v.x]), np.array([v.y]), v.size)[0]
                        for v in vias):
            return net
        pads = [p for p in own_pads or () if _pad_on_layer(p, layer)]
        for s in segments:
            if s.layer != layer:
                continue
            need = clear + s.width / 2
            if _segment_to_polys_distance(s.start_x, s.start_y, s.end_x, s.end_y,
                                          polys)[0] >= need - 1e-6:
                continue
            if pads and _off_pad_clear(s, polys, need, pads):
                continue
            return net
    return None


# ------------------------------------------------------------------ the audit
def snapshot_copper(pcb_data):
    """Value copies of the board's tracks and vias, taken before the run
    moves any of them in place, for `audit_pour_cuts`' "before"."""
    import copy
    return ([copy.copy(s) for s in pcb_data.segments],
            [copy.copy(v) for v in pcb_data.vias])


def _open_pads(board, net_id) -> int:
    """Disconnected pads of `net_id` on `board` (a CopperView), by the
    fill-aware grade check_connected uses: every zone of the net is modelled
    against the view's own copper, in the view's own cache."""
    from check_connected import (check_net_connectivity,
                                 net_break_within_outlines)
    zones = [z for z in (board.zones or []) if z.net_id == net_id and z.polygon]
    r = check_net_connectivity(
        net_id, [s for s in board.segments if s.net_id == net_id],
        [v for v in board.vias if v.net_id == net_id],
        (board.pads_by_net or {}).get(net_id, []), zones, pcb_data=board)
    broken, dis = net_break_within_outlines(board, r)
    return len(dis or []) if broken else 0


def audit_nets(report) -> List[str]:
    """The out-of-scope zone nets a run's copper could still cut apart: those
    with an island the guard left crossable because a routed net has a
    terminal inside it. A barrier island is not entered, and a minor one has
    at most one anchor, so neither can come apart."""
    if not report:
        return []
    return sorted({r['net'] for r in report.get('pours') or []
                   if r.get('crossable_islands')})


def open_pads_by_net(board, copper, net_names) -> Dict[str, int]:
    """{net: disconnected pads} of each of `net_names` (two or more pads) on
    `board` carrying `copper` (segments, vias): audit_pour_cuts' "before"
    reading, for a step that leaves the audit to a later one."""
    from plane_fill_model import CopperView
    view = CopperView(board, *copper)
    ids = {n.name: i for i, n in view.nets.items()}
    return {name: _open_pads(view, ids[name]) for name in net_names
            if name in ids
            and len((view.pads_by_net or {}).get(ids[name], []) or []) >= 2}


def back_for_the_pours(board, before, drawn, net_names, may) -> set:
    """Of what a step has drawn anew the fewest that go back to what they were, so that no pad of the nets `net_names` is off its pour or its net that was on it, in the
    fill model check_connected grades on (audit_pour_cuts). `before`: the copper as it was, (segments, vias); `drawn(back)`: as it is with those that `back` names as they
    were; `may(net name)`: [their names], those that can have cut this net. Found by halves: the last one of the shortest row of them that has to, and again"""
    back = set()
    for row in audit_pour_cuts(board, before, board, drawn(back), net_names) if net_names else ():
        name, had = row['net'], row['open_pads_before']
        parts = lambda more: open_pads_by_net(board, drawn(back | set(more)), [name])[name] > had  # noqa: E731,B023
        its = may(name)
        while parts(()) and not parts(its):
            lo, hi = 0, len(its)                            # (without the first LO it is parted still, without the first HI whole)
            while hi - lo > 1:
                mid = (lo + hi) // 2
                lo, hi = (mid, hi) if parts(its[:mid]) else (lo, mid)
            back.add(its[hi - 1])
            its = its[:hi - 1]
    return back


def audit_pour_cuts(before_board, before_copper, after_board, after_copper,
                    net_names, baseline=None) -> List[dict]:
    """[{'net', 'open_pads_before', 'open_pads_after'}] for each of
    `net_names` (two or more pads) that the run left with MORE disconnected
    pads than the input had: its pour was cut where the guard let tracks
    cross. Both states are graded the same way, so the raster model's own
    error cancels.

    `baseline` ({net: open pads}, --defer-audits): the "before" of a net
    earlier route steps left to this audit is its reading on the first of
    those steps' input board, so the row covers every step since; such a row
    carries 'since_deferred'."""
    from plane_fill_model import CopperView
    before = CopperView(before_board, *before_copper)
    after = CopperView(after_board, *after_copper)
    b_ids = {n.name: i for i, n in before.nets.items()}
    a_ids = {n.name: i for i, n in after.nets.items()}
    graded = []
    for name in net_names:
        bi, ai = b_ids.get(name), a_ids.get(name)
        if bi is None or ai is None:
            continue
        if len((before.pads_by_net or {}).get(bi, []) or []) < 2:
            continue
        if name in (baseline or {}):
            graded.append((name, ai, int(baseline[name])))
            continue
        graded.append((name, ai, _open_pads(before, bi)))
    # Every "before" first, then every "after": the first state's fill models
    # are brought up to the second's copper instead of each plane being built
    # from nothing a second time.
    rows = []
    for name, ai, ob in graded:
        oa = _open_pads(after, ai)
        if oa > ob:
            rows.append({'net': name, 'open_pads_before': ob,
                         'open_pads_after': oa})
            if name in (baseline or {}):
                rows[-1]['since_deferred'] = True
    return rows


def format_pour_cuts(rows) -> str:
    """One console line naming the cut pours, or '' when there are none."""
    if not rows:
        return ''
    what = ', '.join(f"{r['net']} ({r['open_pads_before']} -> "
                     f"{r['open_pads_after']} open pads)" for r in rows)
    since = (" (a net's count since the first route step that deferred "
             "this audit)" if any(r.get('since_deferred') for r in rows)
             else '')
    return (f"Pour cut (#1260): {what}{since} -- this run's copper cut the "
            f"pour of a zone net outside its nets, where a routed net's pad "
            f"inside the pour kept it crossable; nothing in this run repairs "
            f"it, so route that net in a later step or reroute the crossing")


def _union_find():
    """(find, union) over hashable tokens."""
    parent: Dict[object, object] = {}

    def find(a):
        parent.setdefault(a, a)
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb
    return find, union


def _valid_polygon(ring):
    """A ring (a fill island, a zone's outline or a cut-out of it) as one valid
    shapely geometry, or None. KiCad writes each island fractured, its holes
    joined to the outline by slits, which shapely reads as a self-touching
    ring."""
    import shapely
    from shapely.geometry import Polygon
    if len(ring) < 3:
        return None
    g = Polygon(ring)
    if not g.is_valid:
        g = shapely.make_valid(g)
        parts = [p for p in shapely.get_parts(g)
                 if p.geom_type in ('Polygon', 'MultiPolygon')]
        if not parts:
            return None
        g = shapely.union_all(parts)
    return None if g.is_empty else g


def _area(ring, holes=None):
    """A ring without its HOLES as shapely geometry, or None."""
    g = _valid_polygon(ring)
    cut = [h for h in map(_valid_polygon, holes or ()) if h is not None] if g is not None else ()
    if cut:
        import shapely
        g = g.difference(shapely.union_all(cut))
    return g


def _shuts_pours(ko, layer) -> bool:
    """Does the rule area KO (BoardInfo.keepouts) let no pour in on LAYER?"""
    on = ko.get('layers') or ()
    return not ko.get('copper_pour_allowed', True) and (
        not on or layer in on or '*.Cu' in on
        or layer in ('F.Cu', 'B.Cu') and ('F&B.Cu' in on or 'F&B' in on))


def _pad_shape(pad, grow: float = 0.0):
    """The pad's copper outline in board space, grown by `grow`, as check_drc
    measures it: a round corner is round, a custom pad its polygons. A pad read
    with corners it has not closes necks of the pour that KiCad pours: the way
    round the pad is none before the change and none after it, and a track that
    closes the only other way cuts nothing."""
    from geometry_utils import pad_copper
    return pad_copper(pad, grow, quad_segs=4)


def _eroded(shape, rim, quad_segs=16):
    """[the parts of SHAPE, a fill or a stretch of one, with RIM mm taken off all round]. Each piece of it by itself: of several
    at once the geometry library loses whole pieces -- two apart, of which one has a hole, came back as one -- and of a fill in
    153 it made holes within holes, at which the next question to it ended the route pass."""
    import shapely
    parts = shapely.get_parts(shapely.buffer(shapely.get_parts(shape), -rim, quad_segs=quad_segs))
    return parts[~shapely.is_empty(parts)]


def _in_box(shape, x0, y0, x1, y1):
    """What of SHAPE, a fill or a stretch of one, lies in the box: its areas only, empty where it just touches the box.
    Not `shapely.clip_by_rect`: where an edge of the shape runs through a corner of the box it can give back the part outside
    the shape, and at a sliver of next to no area (two cuts of a fill leave one) it can raise "Invalid number of points in
    LinearRing found 3", which ended the route pass."""
    import shapely
    got = shapely.intersection(shape, shapely.box(x0, y0, x1, y1))
    if got.geom_type in ('Polygon', 'MultiPolygon'):
        return got
    return shapely.union_all([p for p in shapely.get_parts(got) if p.geom_type in ('Polygon', 'MultiPolygon')])


def _seg_shape(s, grow: float = 0.0):
    from shapely.geometry import LineString, Point
    r = s.width / 2.0 + grow
    if math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) < 1e-9:
        return Point(s.start_x, s.start_y).buffer(r, quad_segs=4)
    return LineString([(s.start_x, s.start_y),
                       (s.end_x, s.end_y)]).buffer(r, quad_segs=4)


#: how near copper must come to a fill piece to touch it, mm (a thermal
#: spoke ends on its pad's edge)
_TOUCH = 0.02


class _NetCopper:
    """One poured net's own copper, for the split check: each pad, via and
    track as a shape on the copper layers it stands on, with the copper
    component it belongs to (pads, tracks and vias joined by copper alone,
    no fill), and the fill pieces of the net each component touches."""

    def __init__(self, pcb_data, net_id, pieces):
        from shapely import STRtree
        from check_connected import check_net_connectivity
        from geometry_utils import via_copper_layers
        from net_queries import expand_pad_layers
        layers = list(pcb_data.board_info.copper_layers or ())
        segs = [s for s in pcb_data.segments
                if s.net_id == net_id and not getattr(s, 'graphic', False)]
        vias = [v for v in pcb_data.vias if v.net_id == net_id]
        pads = [p for p in (pcb_data.pads_by_net or {}).get(net_id, []) or []
                if p.pad_type != 'np_thru_hole']
        g = check_net_connectivity(net_id, segs, vias, pads, [],
                                   return_graph=True,
                                   pcb_data=pcb_data).get('graph') or {}
        find, union = _union_find()
        for a, b in g.get('edges') or []:
            union(a, b)
        pad_repr = g.get('pad_index_repr') or {}
        via_repr = g.get('via_index_repr') or {}
        self.geoms: Dict[str, list] = {L: [] for L in layers}
        self.comps: Dict[str, list] = {L: [] for L in layers}
        # {layer: [each shape without the `_TOUCH`, as the flood round a change has it (`_round_rect`)]}
        self.rows: Dict[str, list] = {L: [] for L in layers}
        self.pad_comps = set()
        self.pad_of: Dict[object, str] = {}
        for i, p in enumerate(pads):
            c = ('c', find(pad_repr[i])) if i in pad_repr else ('pad', i)
            self.pad_comps.add(c)
            self.pad_of.setdefault(c, f'{p.component_ref}.{p.pad_number}')
            shape, row = _pad_shape(p, _TOUCH), _round_rect(p)
            for L in (layers if (p.drill or 0) > 0
                      else expand_pad_layers(p.layers or [], layers)):
                if L in self.geoms:
                    self.geoms[L].append(shape)
                    self.comps[L].append(c)
                    self.rows[L].append(row)
        for i, v in enumerate(vias):
            c = ('c', find(via_repr[i])) if i in via_repr else ('via', i)
            from shapely.geometry import Point
            shape = Point(v.x, v.y).buffer(v.size / 2.0 + _TOUCH, quad_segs=4)
            for L in via_copper_layers(v, layers):
                if L in self.geoms:
                    self.geoms[L].append(shape)
                    self.comps[L].append(c)
                    self.rows[L].append(_round_rect(v))
        for i, s in enumerate(segs):
            if s.layer in self.geoms:
                self.geoms[s.layer].append(_seg_shape(s, _TOUCH))
                self.comps[s.layer].append(('c', find(2 * i)))
                self.rows[s.layer].append(_round_rect(s))
        self.tree = {L: STRtree(gs) for L, gs in self.geoms.items() if gs}
        # each fill piece's components, and the items that touch it
        self.links: Dict[tuple, set] = {}
        self.touch: Dict[tuple, list] = {}
        for (L, k), piece in pieces.items():
            t = self.tree.get(L)
            idx = (t.query(piece, predicate='intersects').tolist()
                   if t is not None else [])
            self.touch[(L, k)] = idx
            self.links[(L, k)] = {self.comps[L][i] for i in idx}
        self._for_flood: Dict[tuple, types.SimpleNamespace] = {}

    def for_flood(self, layer, k, by_layer):
        """The net's copper on LAYER for a flood of piece `k` there: `rows`, each piece as `_round_rect` has it; `sure`, the same no larger than the shape
        the check has, which for a round one is a polygon within it, but those of a pad with an outline of its own; `of`, the group of each of these; `group`
        {component: its group}; `groups`, how many: what the net's other fill pieces join (BY_LAYER: those on that layer alone), by number"""
        got = self._for_flood.get((layer, k, by_layer))
        if got is None:
            find, union = _union_find()
            for key, cs in self.links.items():
                if key != (layer, k) and (not by_layer or key[0] == layer):
                    for c in cs:
                        union(c, ('piece',) + key)
            rows, comps, names = np.array(self.rows.get(layer) or np.empty((0, 8)), dtype=float), self.comps.get(layer, []), {}
            group = {c: names.setdefault(find(c), len(names)) for c in comps}
            own = np.flatnonzero(rows[:, 7] == 0).tolist()
            sure = rows[own, :7]
            sure[:, 6] = np.minimum(sure[:, 6], 0.98 * (sure[:, 6] + _TOUCH))
            got = self._for_flood[layer, k, by_layer] = types.SimpleNamespace(rows=rows[:, :7], sure=sure, of=[group[comps[j]] for j in own], group=group, groups=len(names))
        return got


def _round_rect(it):
    """(x, y, half the length and height less the corners' radius, cosine and sine of its turn, that radius; is it the box round one with an outline of its own): a
    track's, a via's or a pad's copper as the flood of the compiled router has it (pour_ways.rs)"""
    if hasattr(it, 'start_x'):
        dx, dy = it.end_x - it.start_x, it.end_y - it.start_y
        long = math.hypot(dx, dy)
        return (it.start_x + it.end_x) / 2.0, (it.start_y + it.end_y) / 2.0, long / 2.0, 0.0, *((dx / long, dy / long) if long else (1.0, 0.0)), it.width / 2.0, 0.0
    if not hasattr(it, 'size_x'):
        return it.x, it.y, 0.0, 0.0, 1.0, 0.0, it.size / 2.0, 0.0
    if getattr(it, 'polygons', None):
        xs, ys = zip(*(q for poly in it.polygons for q in poly))
        return (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0, (max(xs) - min(xs)) / 2.0, (max(ys) - min(ys)) / 2.0, 1.0, 0.0, 0.0, 1.0
    from geometry_utils import pad_corner_radius
    corner, turn = pad_corner_radius(it), math.radians(getattr(it, 'rect_rotation', 0.0) or 0.0)
    return it.global_x, it.global_y, it.size_x / 2.0 - corner, it.size_y / 2.0 - corner, math.cos(turn), math.sin(turn), corner, 0.0


class PourSplitCheck:
    """Does moving one net's track split another net's pour so that pads the
    pour joined are joined no longer? The octolinear smoothing asks it before
    each straightened chain is kept (#536).

    Read on the EXACT fill: `fill_islands` -- KiCad's own fill of the board
    this run started from (the live board in the GUI, a refill of the source
    file on the CLI), memoised and shared with the plane-fragility field, so
    a route step normally pays no refill for it; the zone outlines when there
    is no KiCad to fill with. Only the pours of other nets on the changed
    layer whose fill pieces the change reaches are read, and only in a window
    round the change: the copper standing there now is knocked out of the
    piece at the clearance KiCad fills with (the larger of the zone's and the
    two nets'), and a neck narrower than the zone's min_thickness is lost as
    KiCad loses it. The same window is read with the chain as it stands and
    as straightened. Its pieces join the net's copper components (pads,
    tracks and vias joined by copper alone) and, through them, the net's
    other fill pieces; the part of the piece outside the window is one more
    node, joined to every window piece that reaches the window's edge. That
    node is the piece as filled, and copper laid since may have split it
    outside the window, so a change that divides a window piece reaching the
    edge or touching the net's copper (cuts a part off from the edge, or
    makes one edge-reaching part two) is read again in a window four times
    as wide, until it divides none, the window shows whole what is cut off
    (`_cut_off`) or it holds the whole piece. The
    change splits the pour when the net's pads fall into more groups after
    it than before.

    Where copper stood when that fill was made and stands no longer, the pour
    fills again: a track pulled out of its stairs a moment ago gives the ground
    beside it to the next one. Read as bare for good, the strip along one old
    staircase was all the pour a check knew of beside a pair, and it refused the
    pair the straight way for cutting that off."""

    WINDOW_MM = 1.0
    WINDOW_GROWTH = 2.0

    def __init__(self, pcb_data, clearance_of, web: float = 0.0, follow: bool = False, by_layer: bool = False,
                 sure: bool = False):
        """`clearance_of(net_id, layer)` -> mm: the clearance the caller holds
        between that net's copper and another's on the layer. `web`: the
        narrowest copper web the board is graded at
        (fix_kicad_drc_settings.connection_width_floor), for `squeezed`.
        `follow`: a fill piece that a committed change has parted is read as
        its parts from then on. The other pieces of a net are its ways round
        a change, and read as filled at the start, one parted since is still
        a way round: of a ground on four layers whose piece round one chip
        three harmless changes had cut off on three of them, a fourth change
        cut it off on the last, and nobody said so.
        `by_layer`: a pour is cut where it joins on its layer no longer what it
        joined there, pads and vias, whatever joins them on another layer. For
        a change that nobody needs (the last look at the tracks): it cuts no
        pour in two.
        `sure`: a neck is asked for at 0.01 mm above the pour's least width as
        well (`cut`), for a change that nobody needs. `by_layer` always does."""
        self.follow, self.by_layer, self.sure = follow, by_layer, sure or by_layer
        self._parted = set()         # {(zone net, layer, index of the piece)}: parted by the change asked about last
        self.pcb = pcb_data
        self.web = float(web or 0.0)
        self.clearance_of = clearance_of
        layers = set(pcb_data.board_info.copper_layers or ())
        self.zones = []
        for z in pour_zones(getattr(pcb_data, 'zones', None) or []):
            if not z.net_id or z.layer not in layers or len(z.polygon or ()) < 3:
                continue
            xs = [p[0] for p in z.polygon]
            ys = [p[1] for p in z.polygon]
            self.zones.append((z, (min(xs), min(ys), max(xs), max(ys))))
        self._pieces = None          # {(net_id, layer): [geometry, ...]}
        self.source = None
        self.why = ''
        self._index = None
        # {layer: ([track or via], [its box])}: what the fill was knocked out
        # for and stands no longer, and those boxes as one array
        self._gone, self._gone_box = None, {}
        # the ids of the tracks laid since the fill was made: it was knocked
        # out for none of them, and gets nothing back where one goes again
        self._late = set()
        self._copper: Dict[int, _NetCopper] = {}
        self._around = None         # (the tracks asked about, {..: [(window, copper)]})
        self._asking = False
        self._bites = None          # [(fill before, fill after, the pour's least width)] of `squeezed`'s first question
        self._joined: Dict[tuple, tuple] = {}   # {(zone net, layer, piece, half width): (its copper, {component: its group})} (_together)
        # {a change asked about since the last one was laid (_change): {(zone net, layer, piece): the half widths at which it stays whole}, None
        # where it was refused}
        self._told: Dict[tuple, Optional[dict]] = {}
        self._whole = {}            # ...the entry of the change that is asked about now
        # {(zone net, layer, piece): how often it may be read whole ahead for a "yes" (_ahead): once, and once more for each change it refused}
        self._ahead_left = collections.defaultdict(lambda: 1)
        self._widest = 0.0          # half the width at which the pour is read with all of `squeezed`'s spare
        self._clr: Dict[tuple, float] = {}
        self._outline: Dict[tuple, object] = {}
        self._shapes: Dict[bytes, object] = {}
        self.secs = 0.0
        self.checked = 0
        self._undo = None           # what `commit` changed since `mark`, for `rollback`

    # -- taking a net's changes back ----------------------------------------
    def mark(self):
        """Remember the state now, so that `rollback` can return to it: the
        smoothing straightens a whole net before it checks the net once."""
        self._undo = {'no_index': self._index is None, 'stood': [],
                      'pieces': None, 'nets': set(), 'joined': dict(self._joined),
                      'gone': {L: (len(its), len(boxes)) for L, (its, boxes) in (self._gone or {}).items()}}

    def rollback(self):
        """Back to the state at `mark`: the changes committed since leave."""
        u, self._undo = self._undo, None
        if u is None:
            return
        if u['no_index']:
            self._index, self._gone = None, None
        else:
            for L, k, stood in reversed(u['stood']):
                self._index[L][0].set(k, stood)
            for L, (n, m) in u['gone'].items():
                its, boxes = self._gone[L]
                del its[n:], boxes[m:]
        self._gone_box = {}
        if u['pieces'] is not None:
            self._pieces = u['pieces']
        for n in u['nets']:
            self._copper.pop(n, None)
        self._around = None
        self._parted = set()
        # (what was read of a pour's groups since is read with ground that is taken again now; what was read before stands)
        self._joined, self._told = u['joined'], {}

    # -- the fill, and the copper standing on it now ------------------------
    def _fill(self):
        if self._pieces is None:
            wanted: Dict[Tuple[str, str], list] = {}
            ids: Dict[Tuple[str, str], int] = {}
            for z, _bb in self.zones:
                name = _zone_net_name(self.pcb, z)
                if name:
                    wanted.setdefault((name, z.layer), []).append(list(z.polygon))
                    ids[(name, z.layer)] = z.net_id
            islands, self.source, self.why = fill_islands(self.pcb, wanted)
            # A pass that asks round after round makes a check of its own each
            # time, over the one memoised fill (a copy of it every time): its
            # islands are made valid once.
            had = getattr(self.pcb, '_valid_islands', None)
            if had is None or had[0] != islands:
                had = ({k: [list(p) for p in polys or ()] for k, polys in islands.items()},
                       {k: [g for g in map(_valid_polygon, polys or ()) if g is not None]
                        for k, polys in islands.items()}, {})
                self.pcb._valid_islands = had
            self._pieces = {(ids[k], k[1]): list(gs) for k, gs in had[1].items() if k in ids}
        return self._pieces

    def _build_index(self):
        """{layer: (the copper that stands there, the tracks, vias and pads of its rows, {id of one: its row})}"""
        from geometry_utils import via_copper_layers
        from net_queries import expand_pad_layers
        from routing_utils import _kernels
        layers = list(self.pcb.board_info.copper_layers or ())
        self._index = {L: (_kernels().PourCopper(), [], {}) for L in layers}
        for s in self.pcb.segments:
            self._stands(s, s.layer)
        for v in self.pcb.vias:
            for L in via_copper_layers(v, layers):
                self._stands(v, L)
        for fp in (self.pcb.footprints or {}).values():
            for p in fp.pads or ():
                if p.pad_type == 'np_thru_hole':
                    continue
                for L in (layers if (p.drill or 0) > 0
                          else expand_pad_layers(p.layers or [], layers)):
                    self._stands(p, L)
        now = {id(it) for its in (self.pcb.segments, self.pcb.vias) for it in its}
        self._gone = {L: ([], []) for L in layers}
        for it in getattr(self.pcb, 'copper_read', None) or ():
            if id(it) not in now:
                self._gives_back(it)

    def _stands(self, it, layer):
        """A track, via or pad stands on LAYER now: its row there"""
        if layer not in self._index:
            return None
        rows, its, at = self._index[layer]
        k = at[id(it)] = rows.add(it.net_id, *_round_rect(it), self._clearance(it.net_id, layer))
        its.append(it)
        return k

    def _gives_back(self, it):
        """A track or a via that the fill may have been knocked out for is gone."""
        from geometry_utils import via_copper_layers
        if hasattr(it, 'layer'):
            on, r = [it.layer], it.width / 2.0
            xs, ys = (it.start_x, it.end_x), (it.start_y, it.end_y)
        else:
            on, r = via_copper_layers(it, list(self._gone)), it.size / 2.0
            xs, ys = (it.x,), (it.y,)
        for L in on:
            if L in self._gone:
                its, boxes = self._gone[L]
                its.append(it)
                boxes.append((min(xs) - r, min(ys) - r, max(xs) + r, max(ys) + r))

    def _given_back(self, zone_net, layer, win, zone_clr):
        """The ground in `win` where copper stood when the fill was made and
        stands no longer, a hair wider than it was knocked out: a round end is
        a polygon inside the circle here, in KiCad's fill one outside, and two
        areas a few micrometres apart are not one. None where there is none."""
        import shapely
        if self._index is None:
            self._build_index()
        its, boxes = self._gone.get(layer) or ((), ())
        if not its:
            return None
        b = self._gone_box.get(layer)
        if b is None or len(b) != len(boxes):
            b = self._gone_box[layer] = np.asarray(boxes, dtype=np.float64)
        x0, y0, x1, y1 = win
        zc = max(zone_clr, self._clearance(zone_net, layer))
        pad = 2.0
        out = []
        for i in np.flatnonzero((b[:, 0] <= x1 + pad) & (b[:, 2] >= x0 - pad)
                                & (b[:, 1] <= y1 + pad) & (b[:, 3] >= y0 - pad)).tolist():
            it = its[i]
            if it.net_id == zone_net:
                continue
            c = max(zc, self._clearance(it.net_id, layer)) + _TOUCH
            u0, v0, u1, v1 = boxes[i]
            if u0 - c <= x1 and u1 + c >= x0 and v0 - c <= y1 and v1 + c >= y0:
                out.append(self._seg_shape(it, c) if hasattr(it, 'layer')
                           else self._via_shape(it, it.size / 2.0 + c))
        if not out:
            return None
        return shapely.intersection(shapely.union_all(out), self._may_fill(zone_net, layer))

    def _may_fill(self, zn, layer):
        """Where the net's pours on the layer fill once other copper leaves:
        their outlines without their cut-outs, the areas that let no pour in
        and the pours of other nets that come first."""
        import shapely
        got = self._outline.get((zn, layer))
        if got is not None:
            return got
        on = [z for z, _bb in self.zones if z.layer == layer]
        shut = [_area(ko.get('polygon') or (), ko.get('holes'))
                for ko in getattr(self.pcb.board_info, 'keepouts', None) or ()
                if _shuts_pours(ko, layer)]
        parts = []
        for z in on:
            if z.net_id != zn:
                continue
            above = [_area(o.polygon, getattr(o, 'holes', None)) for o in on
                     if o.net_id != zn and (o.priority or 0) > (z.priority or 0)]
            g = _area(z.polygon, getattr(z, 'holes', None))
            away = [x for x in shut + above if x is not None]
            if g is not None:
                parts.append(g.difference(shapely.union_all(away)) if away else g)
        got = self._outline[zn, layer] = shapely.union_all(parts)
        return got

    def commit(self, net_id, removed, added):
        """The chain was straightened: `removed` left the board, `added` is on
        it."""
        self._around = None
        self._hold_together(removed, added)
        u = self._undo
        if self.follow and self._index is None:
            self._build_index()
        if self._index is not None:
            stood = u['stood'] if u is not None else []
            for s in removed:
                if id(s) not in self._late:
                    self._gives_back(s)
                rows, _its, at = self._index.get(s.layer) or (None, None, {})
                if id(s) in at:
                    stood.append((s.layer, at[id(s)], rows.stands(at[id(s)])))
                    rows.set(at[id(s)], False)
            for s in added:
                k = self._stands(s, s.layer)
                if k is not None:
                    stood.append((s.layer, k, False))
        if self._pieces is not None:
            self._late.update(map(id, added))
        self._copper.pop(net_id, None)
        parted, self._parted = self._parted, set()
        if u is not None:
            u['nets'].add(net_id)
            if parted and u['pieces'] is None:
                u['pieces'] = {k: list(v) for k, v in self._fill().items()}
            u['nets'].update(zn for zn, _l, _k in parted)
        for zn, layer, k in sorted(parted):
            self._part(zn, layer, k)

    def _part(self, zn, layer, k):
        """Piece `k` of the net's fill on `layer`, parted by the copper that
        stands there now, read as its parts: the first in its place, the
        others new ones, each with the copper of the net it joins."""
        import shapely
        from routing_defaults import PLANE_MIN_THICKNESS
        pieces, zs = self._fill()[(zn, layer)], [z for z, _bb in self.zones if z.net_id == zn and z.layer == layer]
        half = max(z.min_thickness if z.min_thickness is not None else PLANE_MIN_THICKNESS for z in zs) / 2.0 - 0.005
        zclr = max(float(z.clearance or 0.0) for z in zs)
        ko = self._knockouts(zn, layer, pieces[k].bounds, zclr, ())
        back = self._given_back(zn, layer, pieces[k].bounds, zclr)
        left = pieces[k] if back is None else shapely.union(pieces[k], back)
        left = left if ko is None else left.difference(ko)
        parts = [shapely.intersection(shapely.buffer(p, half, quad_segs=4), left) for p in _eroded(left, half)]
        parts = [p for p in parts if not p.is_empty]
        # (a part with no copper of the net on it is none: KiCad takes it away, and of a ground cut up by tracks most are such, 81 of 95)
        tree = self._copper[zn].tree.get(layer) if zn in self._copper else None
        parts = [p for p in parts if tree is None or len(tree.query(p, predicate='intersects'))] or parts[:1]
        if not parts:
            return
        at = [k, *range(len(pieces), len(pieces) + len(parts) - 1)]
        pieces[k:k + 1], pieces[len(pieces):] = parts[:1], parts[1:]
        cu = self._copper.get(zn)
        for i, p in zip(at, parts) if cu is not None else ():
            tree = cu.tree.get(layer)
            cu.touch[(layer, i)] = tree.query(p, predicate='intersects').tolist() if tree is not None else []
            cu.links[(layer, i)] = {cu.comps[layer][j] for j in cu.touch[(layer, i)]}

    #: shapes kept at most, then the cache starts over
    SHAPE_CACHE = 200000

    def _kept(self, key, make):
        """`make()`, kept by the exact bits of every value it reads (copper
        moved or widened in place is a new key)."""
        g = self._shapes.get(key)
        if g is None:
            if len(self._shapes) >= self.SHAPE_CACHE:
                self._shapes.clear()
            g = self._shapes[key] = make()
        return g

    def _seg_shape(self, s, grow):
        return self._kept(struct.pack('<6d', s.start_x, s.start_y, s.end_x, s.end_y, s.width, grow),
                          lambda: _seg_shape(s, grow))

    def _pad_shape(self, p, grow):
        return self._kept(
            struct.pack('<7d', p.global_x, p.global_y, p.size_x, p.size_y,
                        getattr(p, 'rect_rotation', 0.0) or 0.0, grow,
                        getattr(p, 'roundrect_rratio', 0.0) or 0.0)
            + repr((getattr(p, 'shape', ''), getattr(p, 'polygons', None))).encode(),
            lambda: _pad_shape(p, grow))

    def _via_shape(self, v, r):
        from shapely.geometry import Point
        return self._kept(struct.pack('<3d', v.x, v.y, r),
                          lambda: Point(v.x, v.y).buffer(r, quad_segs=4))

    def _clearance(self, net_id, layer):
        key = (net_id, layer)
        if key not in self._clr:
            self._clr[key] = float(self.clearance_of(net_id, layer))
        return self._clr[key]

    def _knockouts(self, zone_net, layer, win, zone_clr, skip):
        """The copper of other nets standing in `win` on `layer` now (but the
        segments in `skip`), each grown by the clearance KiCad fills round it."""
        import shapely
        if self._index is None:
            self._build_index()
        if layer not in self._index:
            return None
        rows, its, at = self._index[layer]
        zc, out = max(zone_clr, self._clearance(zone_net, layer)), []
        for it in map(its.__getitem__, rows.near(zone_net, *win, zc, [at[i] for i in skip if i in at])):
            c = max(zc, self._clearance(it.net_id, layer))
            out.append(self._seg_shape(it, c) if hasattr(it, 'start_x') else self._pad_shape(it, c) if hasattr(it, 'size_x') else self._via_shape(it, it.size / 2.0 + c))
        return shapely.union_all(out) if out else None

    # -- the check ----------------------------------------------------------
    #: `squeezed` asks at this many steps of the spare ...
    SQUEEZE_STEPS = 3
    #: ... and, where the change bites into a place thinner than that already,
    #: at each of this many at which it would part the fill there
    NECK_STEPS = 12

    def squeezed(self, net_id, layer, width, removed, added) -> Optional[str]:
        """`cut`, for a change that has no need of the room: None only where
        the pour's necks that pads hang on stay so far above its least width
        that the router's own fill model is sure to see them -- or, where one
        is thinner already, get no thinner (`_narrowed`). A change `cut` lets
        through may leave a pad on a thread of fill: measured, a bridge between
        two vias of 0.16 mm left at 0.09, which KiCad still poured and the model
        did not. A neck that is thinner already has nothing to give: held to the
        steps of the spare alone, one went from 0.109 mm to 0.095 between two of
        them, out of the model's sight, one from 0.104 to 0.092, out of KiCad's
        fill.

        The spare is the model's: from `plane_fill_model._PINCH_BAND` above the
        least width on, a neck holds samples of its fill grid's core of its
        own; below it the model has to reconstruct a pinch, and for one that is
        not between two round knock-outs it cannot.

        A board graded at a wider web than the pour's own least width (`web`)
        gets no new one below it either, whether a pad hangs on it or the pour
        goes round: KiCad's connection_width names every one."""
        # The same track is asked about at several widths and spares, always
        # with the same copper round it: kept until another one is asked about.
        skip = frozenset(id(s) for s in removed)
        if self._around is None or self._around[0] != skip:
            self._around = (skip, {})
        self._asking = True
        self._bites = []
        try:
            for k in range(self.SQUEEZE_STEPS + 1):
                hit = self.cut(net_id, layer, width, removed, added,
                               spare=k / self.SQUEEZE_STEPS,
                               web=0.0 if k else self.web)
                if hit:
                    return hit
                if not k:
                    bites, self._bites = self._bites, None
            for spare in sorted({s for b in bites for s in self._narrowed(*b)}):
                hit = self.cut(net_id, layer, width, removed, added, spare=spare)
                if hit:
                    return hit
            return None
        finally:
            self._asking = False
            self._bites = None

    def _narrowed(self, before, after, least):
        """The steps of the spare at which the change, the fill `before` it ->
        `after` it, parts the fill beside what it takes away: a neck there gets
        thinner, from more than that to less. A change divides nothing at a
        width at which the neck is parted before it too, so `cut` finds such a
        neck only when it is asked between the two."""
        import plane_fill_model
        import shapely
        bite = before.difference(after)
        if bite.is_empty:
            return []
        band = plane_fill_model._PINCH_BAND
        x0, y0, x1, y1 = bite.bounds
        m = least + band + 0.1
        was, now = (_in_box(g, x0 - m, y0 - m, x1 + m, y1 + m) for g in (before, after))
        out = []
        for j in range(1, self.NECK_STEPS):
            if j % (self.NECK_STEPS // self.SQUEEZE_STEPS) == 0:
                continue                    # (asked already)
            half = (least + j / self.NECK_STEPS * band) / 2.0 - 0.005
            a, b = (_eroded(f, half, quad_segs=2) for f in (was, now))
            if any(sum(p.intersects(q) for q in b) != 1 for p in a):
                out.append(j / self.NECK_STEPS)
        return out

    #: mm by which the copper round a track is read wider than asked, so that
    #: the next width or spare finds it there
    AROUND_MM = 0.2

    def _knockouts_kept(self, zn, layer, win, zclr, skip):
        """`_knockouts`, for `squeezed` from a window it has read already. The
        fill is clipped to `win`, so copper beyond it changes nothing."""
        if not self._asking:
            return self._knockouts(zn, layer, win, zclr, skip)
        seen = self._around[1].setdefault((zn, layer, zclr), [])
        for w, ko in seen:                  # (the narrowest first)
            if w[0] <= win[0] and w[1] <= win[1] and w[2] >= win[2] and w[3] >= win[3]:
                return ko
        m = self.AROUND_MM
        w = (win[0] - m, win[1] - m, win[2] + m, win[3] + m)
        ko = self._knockouts(zn, layer, w, zclr, skip)
        seen.append((w, ko))
        return ko

    def cut(self, net_id, layer, width, removed, added,
            spare: float = 0.0, web: float = 0.0) -> Optional[str]:
        """None, or '<net> (<pad>)': the pour `removed` -> `added` (one net's
        chain on one layer) splits, and a pad it leaves apart from the rest.
        `spare`: the share of `squeezed`'s spare by which the pour's least
        width is read wider. `web`: also '<net> (a web)' for a new web of the
        pour narrower than that. A neck is read alive to 0.01 mm below that
        width. KiCad shrinks the pour by half of it, less 1 um, and joins again
        what then lies nearer than it: a neck longer than 0.1 mm lives to 1.4 um
        below any least width, a short one, at a track's round end, to 14 um
        below 0.2 but only to 2 below 0.1 (measured, 10.0.6). `sure`, for a
        change that nobody needs, asks a second time from 0.01 mm above it (a
        round knock-out is a polygon inside the circle here, in KiCad's fill one
        outside): a neck of 0.0915 mm that KiCad dropped at 0.1 passed here, and
        the last look's whole work was thrown away for the ball it left open."""
        import time
        import plane_fill_model
        tick()
        t0 = time.time()
        try:
            pts = ([(s.start_x, s.start_y) for s in removed + added]
                   + [(s.end_x, s.end_y) for s in removed + added])
            if not pts:
                return None
            bx = (min(p[0] for p in pts), min(p[1] for p in pts),
                  max(p[0] for p in pts), max(p[1] for p in pts))
            near = {}
            for z, (zx0, zy0, zx1, zy1) in self.zones:
                if z.layer != layer or z.net_id == net_id:
                    continue
                if zx0 > bx[2] + 2 or zx1 < bx[0] - 2 or zy0 > bx[3] + 2 or zy1 < bx[1] - 2:
                    continue
                near.setdefault(z.net_id, []).append(z)
            if not near:
                return None
            self.checked += 1
            self._parted = set()
            asked = self._change(removed, added)
            self._whole = self._told.setdefault(asked, {})
            if self._whole is None:
                self._whole = {}                # (refused at another width: what it is told now does not mend that)
            from routing_defaults import PLANE_MIN_THICKNESS
            pieces = self._fill()
            for zn in sorted(near):
                zs = near[zn]
                zclr = max(float(z.clearance or 0.0) for z in zs)
                # (a neck of exactly the least width stays, as a thermal
                # spoke of that width does in KiCad's fill)
                least = max((z.min_thickness if z.min_thickness is not None
                             else PLANE_MIN_THICKNESS) for z in zs)
                half, self._widest = ((least + s * plane_fill_model._PINCH_BAND) / 2.0 - 0.005 for s in (spare, 1.0))
                reach = (max(zclr, self._clearance(net_id, layer),
                             self._clearance(zn, layer)) + width / 2.0)
                for k, P in enumerate(pieces.get((zn, layer), [])):
                    px0, py0, px1, py1 = P.bounds
                    m = reach + half
                    if (px0 > bx[2] + m or px1 < bx[0] - m
                            or py0 > bx[3] + m or py1 < bx[1] - m):
                        continue
                    hit = self._split(zn, layer, k, P, net_id, removed, added,
                                      bx, reach, half, zclr,
                                      web / 2.0 if web > least + 1e-6 else None,
                                      half + 0.01 if self.sure else None)
                    if hit:
                        self._told[asked] = None
                        return hit
            return None
        finally:
            self.secs += time.time() - t0

    @staticmethod
    def _new_web(before, after, least, web):
        """Does the fill `after` hold two parts joined by a web narrower than
        2 * `web` alone, that were one part `before`?"""
        import shapely
        was, now, joined = (
            _eroded(f, r)
            for f, r in ((before, web), (after, web), (after, least)))
        tree = shapely.STRtree(now) if len(now) > 1 else None
        for b in was if tree is not None else ():
            parts = tree.query(b, predicate='intersects').tolist()
            for j in joined if len(parts) > 1 else ():
                if sum(j.intersects(now[i]) for i in parts) > 1:
                    return True
        return False

    def _split(self, zn, layer, k, P, net_id, removed, added, bx, reach, half,
               zclr, web=None, sure=None):
        """`cut`'s answer for one piece P of the pour, at half its least width
        HALF and, where one is given, at SURE, the second reading: the windows
        and what is knocked out of them are the same for both."""
        import shapely
        from shapely.geometry import box
        clr = reach - (max(s.width for s in removed + added) / 2.0)
        shapely.prepare(P)
        # (a track is asked about at several widths of the pour's least: what it takes, and where it does, is read once)
        kept = self._around[1] if self._asking else {}
        change = zn, layer, k, clr, self._change(removed, added)
        if change not in kept:
            kept[change] = self._ground_taken(zn, layer, P, removed, added, clr, zclr), {}
        taken, afters = kept[change]
        if taken is None:
            return None
        legs_b, legs_a, regrow = taken
        skip = {id(s) for s in removed}
        cu = self._copper.get(zn)
        if cu is None:
            cu = self._copper[zn] = _NetCopper(
                self.pcb, zn, {(L, i): g for (n, L), gs in self._fill().items()
                               if n == zn for i, g in enumerate(gs)})
        windows, widest = {}, half if sure is None else max(half, sure)
        laid = skip, np.array([(*at, r + clr) for *at, r, _box in map(_round_rect, added)], dtype=float)
        px0, py0, px1, py1 = P.bounds

        def window(m):
            """(the piece before the change and after it, less what it takes; the window; does it hold the whole piece; what is read of the piece
            before it: _parted_at), None where there is nothing of it, with a margin of M mm"""
            e = reach + widest + m
            if self._asking:                # (for all widths and spares a track is asked at the same window, half a millimetre wider at the most)
                e = math.ceil(2.0 * e) / 2.0
            win = (bx[0] - e, bx[1] - e, bx[2] + e, bx[3] + e)
            full = (win[0] <= px0 and win[1] <= py0 and win[2] >= px1
                    and win[3] >= py1)
            if full:
                win = (min(win[0], px0 - 0.1), min(win[1], py0 - 0.1),
                       max(win[2], px1 + 0.1), max(win[3], py1 + 0.1))
            g = 0.5 if self._asking else widest + 0.05
            wx = (win[0] - g, win[1] - g, win[2] + g, win[3] + g)
            if ('fill', zn, layer, k, clr, wx) not in kept:
                kept['fill', zn, layer, k, clr, wx] = without_it(wx)
            if kept['fill', zn, layer, k, clr, wx] is None:
                return None
            before, left, read = kept['fill', zn, layer, k, clr, wx]
            if wx not in afters:
                afters[wx] = left.difference(legs_a)
            after = afters[wx]
            if self._bites is not None:
                self._bites.append((before, after, 2.0 * half + 0.01))
            return before, after, box(*win), full, read

        def without_it(wx):
            """(the piece in the box WX as it stands; as it would stand without the tracks that go; {} for what is read of the first), None where it is empty"""
            base = _in_box(P, *wx)
            back = self._given_back(zn, layer, wx, zclr)
            if back is not None:
                base = _in_box(shapely.union(base, back), *wx)
            if base.is_empty:
                return None
            ko = self._knockouts_kept(zn, layer, wx, zclr, skip)
            before = base.difference(legs_b)
            left = _in_box(shapely.union(base, regrow), *wx)
            if ko is not None:
                before = before.difference(ko)
                left = left.difference(ko)
            return before, left, {}
        for least in (half,) if sure is None else (half, sure):
            hit = self._parted_at(zn, layer, k, cu, window, windows, least, web, zclr, laid)
            if hit:
                return hit
            web = None
        return None

    def _together(self, zn, layer, k, cu, half, zclr):
        """{component of the net's copper: its group}: what piece `k` of the fill on `layer` holds together at the half width HALF, read on all of
        it once and kept while only changes follow that part nothing (`_hold_together`): what was joined then is joined now. None where it would
        have to be read and none is left (`_ahead`)."""
        import shapely
        got = self._joined.get((zn, layer, k, half))
        if got is not None and got[0] is cu:
            return got[1]
        if self._ahead_left[zn, layer, k] <= 0:
            return None
        self._ahead_left[zn, layer, k] -= 1
        P = self._fill()[(zn, layer)][k]
        x0, y0, x1, y1 = P.bounds
        W = shapely.box(x0 - 0.1, y0 - 0.1, x1 + 0.1, y1 + 0.1)
        ko, back = self._knockouts(zn, layer, W.bounds, zclr, ()), self._given_back(zn, layer, W.bounds, zclr)
        left = P if back is None else shapely.union(P, back)
        left = left if ko is None else left.difference(ko)
        parts = [p for p in _eroded(left, half) if not p.is_empty]
        find = self._groups(cu, layer, k, [t - {'out'} for t in self._touched(cu, layer, parts, W, half)], W, True, self.by_layer)
        its = cu.links.get((layer, k), ()) if self.by_layer else cu.pad_comps
        self._joined[zn, layer, k, half] = cu, {c: find(c) for c in its}
        return self._joined[zn, layer, k, half][1]

    def _ahead(self, zn, layer, k):
        """Whether to look for a "yes" in a window that does not settle the change. It takes the piece read whole once (`_together`), which pays only
        where a change is refused by it, and most pours are never parted: the first such reading is free, and each change refused there pays
        for one more. It bounds the effort; the answer is the same either way."""
        return self._ahead_left[zn, layer, k] > 0 or any(key[:3] == (zn, layer, k) for key in self._joined)

    @staticmethod
    def _change(removed, added):
        """a change as one asked about before is known again: the tracks that go, and where and how wide those lie that come"""
        return frozenset(map(id, removed)), frozenset((s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer) for s in added)

    def _hold_together(self, removed, added):
        """What `_together` has read stands after this change where the change was asked about and parted nothing of the piece at that half width;
        the pieces it did not come to stand as they did."""
        whole, on = self._told.get(self._change(removed, added)), {s.layer for s in [*removed, *added]}
        for key in [key for key in self._joined if key[1] in on]:
            if whole is None or key[3] not in whole.get(key[:3], (key[3],)):
                del self._joined[key]
        self._told = {}

    def _cut_off(self, zn, layer, k, cu, before, tb, after, ta, W, half, zclr):
        """`cut`'s answer where a window that does not settle the change shows it all the same: what is left of the fill round a pad lies whole
        inside the window, so nothing outside joins it, and the pad was joined to more. None: this window does not tell. A "yes" was
        read on the whole pour before, 1.3 s of a large one each, and a pass that widens a board's supplies hears hundreds. BEFORE, AFTER: the
        parts of the fill in the window W; TB, TA: what each of them joins."""
        import shapely
        here = set().union(*tb) - {'out'}
        if self.follow or not here:
            return None
        if not self.by_layer:
            # (a pad cut off and another joined elsewhere come to as many groups as before, which `_parted_at` lets pass: not told here)
            its = np.asarray(before, dtype=object)
            for a, t in zip(after, ta):
                shapely.prepare(a)
                over = np.flatnonzero(shapely.intersects(a, its)).tolist()
                over = over if len(over) < 2 else [i for i in over if shapely.intersection(a, its[i]).area > 1e-9]
                if len(over) > 1 or not t <= set().union(*(tb[i] for i in over)):
                    return None
        # (all copper of the net that reaches out of the window counts as joined out there: more than is, never less)
        find = self._groups(cu, layer, k, ta, W, False, self.by_layer, out_of=W)
        at = {c: find(c) for c in here}
        if all(find('out') == g for g in at.values()):
            return None
        # (joined at a wider reading is joined at each narrower one: `squeezed`, which asks at many, reads the whole once, at the widest)
        for wide in ([self._widest] if self._asking and self._widest > half else []) + [half]:
            joined = self._together(zn, layer, k, cu, wide, zclr)
            if joined and any(g == joined[c] and find(o) != at[c] for c in here if c in joined and at[c] != find('out') for o, g in joined.items()):
                return self._left_apart(zn, cu, joined, joined.get, find)
        return None

    def _left_apart(self, zn, cu, its, before, after):
        """'<net> (<pad>)': the pads that the change leaves apart from the rest of their group, of the components ITS and their groups BEFORE and AFTER;
        None where each group stays one"""
        by = {}
        for c in sorted(its, key=str):
            by.setdefault(before(c), []).append(c)
        for grp in by.values():
            parts = {}
            for c in grp:
                parts.setdefault(after(c), []).append(c)
            if len(parts) > 1:
                keep = max(parts.values(), key=len)
                lost = sorted(cu.pad_of.get(c, 'a via') for p in parts.values()
                              if p is not keep for c in p)
                name = getattr(self.pcb.nets.get(zn), 'name', '') or str(zn)
                return f"{name} ({', '.join(lost[:3])})"
        return None

    def _ground_taken(self, zn, layer, P, removed, added, clr, zclr):
        """(the ground round the tracks that go; round those that come; where the pour fills again once the first are gone), or None where the change takes
        nothing from the piece P: only copper the chain did not stand on can take fill away, and with none of it on this piece, or on ground given back beside it,
        the piece after holds the piece before"""
        import shapely
        legs_b, legs_a = (shapely.union_all([_seg_shape(s, clr) for s in its]) for its in (removed, added))
        new = legs_a.difference(legs_b)
        if not P.intersects(new):
            back = self._given_back(zn, layer, legs_a.bounds, zclr)
            if back is None or not back.intersects(new):
                return None
        # where the chain stood, the pour fills again inside its outline (the
        # fill the run started from may have been knocked out round it)
        return legs_b, legs_a, shapely.intersection(shapely.union_all([_seg_shape(s, clr + _TOUCH) for s in removed]), self._may_fill(zn, layer))

    def _ground(self, P):
        """Piece P of the fill as the compiled router floods it. Kept with the pieces, which all checks of a run read"""
        import shapely
        from routing_utils import _kernels
        kept = getattr(self.pcb, '_valid_islands', None)
        kept = kept[2] if kept else {}
        got = kept.get(id(P))
        if got is None or got[0] is not P:
            got = kept[id(P)] = P, _kernels().PourGround([shapely.get_coordinates(r) for p in shapely.get_parts(P) for r in shapely.get_rings(p)], self._widest)
        return got[1]

    def _joined_round(self, zn, layer, k, cu, before, tb, after, ta, half, zclr, laid):
        """Whether all that a part of the fill in the window joined before the change is joined after it as well, be it round the window or by the net's other
        pieces of fill (not where `follow` has to know what was parted), or whether a part that the change leaves apart holds nothing of the net. A yes is one: the
        floods it comes from go wide of every doubt. BEFORE, AFTER: the parts of the fill in the window; TB, TA: what each of them joins; LAID: (the ids of the
        tracks that go, those that come, grown by the clearance)"""
        import shapely
        n, asks, bare, copper = len(after), [], set(), cu.for_flood(layer, k, self.by_layer)
        its = np.asarray(after, dtype=object)
        for b, t in zip(before, tb):
            if len(t) < 2 and 'out' not in t:           # (one that reaches the edge may join what lies outside, here and there)
                continue
            shapely.prepare(b)
            over = np.flatnonzero(shapely.intersects(b, its)).tolist()
            if 'out' in t and not any('out' in ta[i] for i in over):
                return False
            if self.follow and not t <= set().union(*(ta[i] for i in over)):
                return False
            asks.append([i for i in over if ta[i] & t] + ([] if self.follow else [n + copper.group[c] for c in t if c != 'out']))
            bare.update(i for i in over if ta[i] == {'out'})
        tied = [] if self.follow else [(i, n + copper.group[c]) for i, t in enumerate(ta) for c in t if c != 'out']
        zc = max(zclr, self._clearance(zn, layer))
        gone = [(*at, r + max(zc, self._clearance(it.net_id, layer)) + _TOUCH) for it in self._gone.get(layer, ((),))[0] if it.net_id != zn for *at, r, _box in (_round_rect(it),)] if bare else []
        skip, more = laid
        standing, _its, at = self._index[layer]
        return self._ground(self._fill()[(zn, layer)][k]).joined(
            half, standing, zn, zc, [at[i] for i in skip if i in at], more, [[shapely.get_coordinates(r) for r in shapely.get_rings(a)] for a in after],
            copper.sure[:0] if self.follow else copper.sure, copper.of, copper.groups, tied, asks, sorted(bare), copper.rows, np.array(gone, dtype=float).reshape(-1, 7), _TOUCH)

    def _parted_at(self, zn, layer, k, cu, window, windows, half, web, zclr, laid):
        """`_split`'s answer at half the pour's least width HALF, in a WINDOW wide enough to settle it (kept in WINDOWS)"""
        import shapely

        def parts(fill, W):
            """the parts of a FILL in the window W that are as wide as the pour has to be"""
            its, (x0, y0, x1, y1) = _eroded(fill, half), W.bounds
            b = shapely.bounds(its)
            over = ~((b[:, 0] > x0) & (b[:, 1] > y0) & (b[:, 2] < x1) & (b[:, 3] < y1))
            its[over] = shapely.intersection(its[over], W)
            its = shapely.get_parts(its)
            return its[~shapely.is_empty(its)].tolist()

        def stood(window):
            """those of the fill before the change, and what each of them joins. Kept with the window: a track is asked about at several widths, over the same ground"""
            before, _after, W, _full, read = window
            if half not in read:
                its = parts(before, W)
                read[half] = its, self._touched(cu, layer, its, W, half)
            return read[half]
        m = self.WINDOW_MM
        while True:
            if m not in windows:
                windows[m] = window(m)
            if windows[m] is None:
                return None
            before, after, W, full = windows[m][:4]
            (cb, tb), ca = stood(windows[m]), parts(after, W)
            if web is not None:
                if self._new_web(before, after, half, web):
                    return f"{getattr(self.pcb.nets.get(zn), 'name', '') or zn} (a web)"
                web = None
            ta = self._touched(cu, layer, ca, W, half)
            if full or self._settled(cb, tb, ca, ta):
                break
            if self._joined_round(zn, layer, k, cu, cb, tb, ca, ta, half, zclr, laid):
                whole = self._whole.setdefault((zn, layer, k), set())
                if self.follow:
                    whole.add(half)
                return None
            hit = self._ahead(zn, layer, k) and self._cut_off(zn, layer, k, cu, cb, tb, ca, ta, W, half, zclr)
            # (...nor in one half as wide as the next, which is a quarter of its work)
            between = m * self.WINDOW_GROWTH / 2.0
            if not hit and between > m > self.WINDOW_MM and self._ahead(zn, layer, k):
                if between not in windows:
                    windows[between] = window(between)
                _before, wide_after, wide, holds_all = windows[between][:4]
                if not holds_all:
                    wide_parts = parts(wide_after, wide)
                    hit = self._cut_off(zn, layer, k, cu, *stood(windows[between]), wide_parts, self._touched(cu, layer, wide_parts, wide, half), wide, half, zclr)
            if hit:
                self._ahead_left[zn, layer, k] += 1
                return hit
            m *= self.WINDOW_GROWTH
        if full:                            # (...and nothing of the piece lies outside)
            tb, ta = ([t - {'out'} for t in its] for its in (tb, ta))
        # (every part of the fill joins, in one part after the change, all it joined: nothing falls apart)
        if all(any(t <= u for u in ta) for t in tb if len(t) > 1):
            self._whole.setdefault((zn, layer, k), set()).add(half)
            return None
        self._whole.setdefault((zn, layer, k), set())
        fb = self._groups(cu, layer, k, tb, W, full, self.by_layer)
        fa = self._groups(cu, layer, k, ta, W, full, self.by_layer)
        its = cu.pad_comps if not self.by_layer else set().union(cu.links.get((layer, k), ()), *tb) - {'out'}
        roots_b = {fb(c) for c in its}
        roots_a = {fa(c) for c in its}
        if len(roots_a) <= len(roots_b) and not self.by_layer:
            if self.follow:
                self._parted.add((zn, layer, k))
            return None
        hit = self._left_apart(zn, cu, its, fb, fa)
        if hit:
            self._ahead_left[zn, layer, k] += 1
        else:
            self._whole[zn, layer, k].add(half)
        return hit

    @staticmethod
    def _settled(before, tb, after, ta):
        """True when the window settles the change: no piece of the window
        that matters -- one reaching the window's edge or touching the net's
        copper (TB, TA: what each joins) -- is divided by it or taken away. The rest of the piece
        outside the window stands as one node, and that holds only for the
        fill the check reads: copper laid since may have split the piece out
        there, so a change that divides such a piece (a part cut off from the
        edge, or one edge-reaching part made two) is read again in a wider
        window, until it divides none or the window holds the whole piece."""
        import shapely
        was, now = (np.array([g for g, t in zip(its, ts) if t], dtype=object) for its, ts in ((before, tb), (after, ta)))
        bb, kb = shapely.bounds(was).reshape(-1, 4), shapely.bounds(now).reshape(-1, 4)
        # Most pieces stand as they stood, the same outline to the last corner: such a one is divided by nothing, and no other shares ground with it
        size = [(shapely.area(its), shapely.get_num_coordinates(its)) for its in (was, now)]
        same = (bb[:, None] == kb[None]).all(axis=2) & (size[0][1][:, None] == size[1][1][None]) & (abs(size[0][0][:, None] - size[1][0][None]) < 1e-12) & (size[1][0] > 1e-9)
        left = np.flatnonzero(~same.any(axis=0))
        # Two shapes whose bounds do not meet share no area, so only the
        # kept pieces whose bounds meet b's are intersected with it, and the
        # count stops at two (the answer is then False either way).
        for k in np.flatnonzero(~same.any(axis=1)).tolist():
            x0, y0, x1, y1 = bb[k].tolist()
            n = 0
            for i in left[(kb[left, 0] <= x1) & (kb[left, 2] >= x0) & (kb[left, 1] <= y1) & (kb[left, 3] >= y0)].tolist():
                if shapely.intersection(now[i], was[k]).area > 1e-9:
                    n += 1
                    if n > 1:
                        break
            if n != 1:
                return False
        return True

    @staticmethod
    def _touched(cu, layer, local, W, half):
        """What each of a window's `local` pieces of the fill joins: the net's
        copper components it touches, and 'out' where it reaches the edge of
        the window."""
        import shapely
        tree, its, out = cu.tree.get(layer), np.array(local, dtype=object), [set() for _ in local]
        if tree is not None and local:
            for i, j in zip(*tree.query(its, predicate='dwithin', distance=half).tolist()):
                out[i].add(cu.comps[layer][j])
        for i in np.flatnonzero(shapely.dwithin(its, W.exterior, 1e-4)).tolist() if local else ():
            out[i].add('out')
        return out

    @staticmethod
    def _groups(cu, layer, k, joins, W, full, by_layer=False, out_of=None):
        """`find` over the net's copper components, joined by its fill: every
        piece but piece `k` on `layer` (BY_LAYER: every one on that layer) as
        filled, that piece as the window's
        pieces, `joins` what each of them joins (`_touched`), and (unless the
        window holds it all) one node, 'out', for the rest of it outside the
        window. OUT_OF: of the net's copper on the layer all that reaches out of that window counts to 'out'."""
        import shapely
        find, union = _union_find()
        for key, cs in cu.links.items():
            if key == (layer, k) or by_layer and key[0] != layer:
                continue
            for c in cs:
                union(c, ('piece',) + key)
        for j, cs in enumerate(joins):
            for c in cs:
                union(c, ('q', j))
        on = cu.touch.get((layer, k), ()) if out_of is None else range(len(cu.geoms.get(layer, ())))
        if not full and len(on):
            shapes = np.asarray([cu.geoms[layer][i] for i in on], dtype=object)
            for i, held in zip(on, shapely.contains(W, shapes).tolist()):
                if not held:
                    union(cu.comps[layer][i], 'out')
        return find
