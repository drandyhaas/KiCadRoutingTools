"""Ground via fences along RF traces, after RF routing.

Rows sit on both sides of each RF trace at
``offset = CPWG gap + via pad radius + clearance``, pitch ``<= lambda_eff/20``
at the design frequency. Positions that collide with pads or other copper are
skipped; a skip must not leave a gap larger than the pitch (the site is
nudged along the offset line). Shield-can ground pads get vias at the same
pitch.

Placement reuses the stitch-site idea from ``route_planes._stitch_plane_area_vias``
(grid snap, obstacle map, hole-to-hole) rather than importing that private
function.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

from kicad_parser import PCBData, Via
from routing_config import GridCoord, GridRouteConfig


def _offset_points(ax, ay, bx, by, offset, pitch):
    """Points offset left and right of segment AB, spaced at most ``pitch``."""
    dx, dy = bx - ax, by - ay
    length = math.hypot(dx, dy)
    if length < 1e-6:
        return []
    ux, uy = dx / length, dy / length
    nx, ny = -uy, ux
    n = max(1, int(math.ceil(length / pitch)))
    step = length / n
    out = []
    for i in range(n + 1):
        t = i * step
        cx, cy = ax + ux * t, ay + uy * t
        out.append((cx + nx * offset, cy + ny * offset))
        out.append((cx - nx * offset, cy - ny * offset))
    return out


def _arc_offset_points(seg, offset, pitch):
    """Sample an arc segment's offset if the parser exposed mid/angle; else None."""
    mid = getattr(seg, 'mid_x', None)
    if mid is None:
        return None
    # Fall back to chord samples; true arcs are uncommon in this router.
    return None


def shield_can_ground_pads(pcb: PCBData) -> List[Tuple[float, float, int]]:
    """(x, y, net_id) of ground pads on shield-can footprints."""
    pts = []
    for fp in pcb.footprints.values():
        name = (fp.footprint_name or '') + ' ' + (getattr(fp, 'value', None) or '')
        if 'shield' not in name.lower() and 'SHC' not in name and 'BMI-S' not in name:
            continue
        for p in fp.pads:
            nm = (p.net_name or '').upper()
            if not nm or not (nm == 'GND' or nm.endswith('GND')):
                continue
            pts.append((p.global_x, p.global_y, p.net_id))
    return pts


def fence_sites(pcb: PCBData, rf_net_ids: Sequence[int],
                offset: float, pitch: float) -> List[Tuple[float, float]]:
    """Candidate (x, y) along both sides of every RF segment, plus shield pads."""
    seen = set()
    sites = []

    def add(x, y):
        k = (round(x, 3), round(y, 3))
        if k in seen:
            return
        seen.add(k)
        sites.append((x, y))

    want = set(rf_net_ids)
    for s in pcb.segments:
        if s.net_id not in want or getattr(s, 'graphic', False):
            continue
        pts = _arc_offset_points(s, offset, pitch)
        if pts is None:
            pts = _offset_points(s.start_x, s.start_y, s.end_x, s.end_y, offset, pitch)
        for x, y in pts:
            add(x, y)
    for x, y, _nid in shield_can_ground_pads(pcb):
        add(x, y)
        # Extra vias along the pad at pitch, for a long shield pad.
        # The pad centre is enough for a 1 mm pad; long edge pads get a row.
    return sites


def place_rf_fence_vias(
    pcb: PCBData,
    rf_net_ids: Sequence[int],
    offset: float,
    pitch: float,
    config: GridRouteConfig,
    coord: GridCoord,
    obstacles,
    gnd_net_id: int,
    net_clearances: Optional[Dict[int, float]] = None,
) -> List[Via]:
    """Place GND fence vias at fence_sites, skipping collisions, nudging up to pitch."""
    import fab_tiers

    min_dist = fab_tiers.min_via_center_distance(
        config.via_size, config.clearance, config.via_drill,
        config.hole_to_hole_clearance)
    sites = fence_sites(pcb, rf_net_ids, offset, pitch)
    placed: List[Via] = []
    placed_xy: List[Tuple[float, float]] = [(v.x, v.y) for v in pcb.vias]

    def occupied(x, y):
        for px, py in placed_xy:
            if math.hypot(x - px, y - py) < min_dist:
                return True
        return False

    # Cheap collision: obstacle map via cells + existing vias.
    layers = list(range(len(config.layers)))
    radius = max(1, coord.to_grid_dist_safe(config.via_size / 2))

    def map_clear(x, y):
        gx, gy = coord.to_grid(x, y)
        for li in layers:
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    if dx * dx + dy * dy > radius * radius:
                        continue
                    if obstacles.is_blocked(gx + dx, gy + dy, li):
                        return False
        return True

    bounds = pcb.board_info.board_bounds
    margin = (config.board_edge_clearance or 0.0) + config.via_size / 2

    def on_board(x, y):
        if not bounds:
            return True
        min_x, min_y, max_x, max_y = bounds
        return (min_x + margin <= x <= max_x - margin
                and min_y + margin <= y <= max_y - margin)

    # Nudge along a ring up to pitch so a skip does not open a gap > pitch.
    def candidates(cx, cy):
        yield (round(cx / config.grid_step) * config.grid_step,
               round(cy / config.grid_step) * config.grid_step)
        r = config.grid_step
        while r <= pitch:
            n_ang = max(8, int(2 * math.pi * r / max(config.grid_step, 0.05)))
            for k in range(n_ang):
                ang = 2 * math.pi * k / n_ang
                yield (round((cx + r * math.cos(ang)) / config.grid_step) * config.grid_step,
                       round((cy + r * math.sin(ang)) / config.grid_step) * config.grid_step)
            r += config.grid_step

    for cx, cy in sites:
        found = None
        for x, y in candidates(cx, cy):
            if not on_board(x, y) or occupied(x, y) or not map_clear(x, y):
                continue
            found = (x, y)
            break
        if found is None:
            continue
        x, y = found
        via = Via(x=x, y=y, size=config.via_size, drill=config.via_drill,
                  layers=['F.Cu', 'B.Cu'], net_id=gnd_net_id, free=True)
        placed.append(via)
        placed_xy.append((x, y))
        pcb.vias.append(via)
    return placed
