"""A smaller via where a route leaves a fine-pitch fan.

A net that leaves a fan changes layer near its stub's free end, beside its
neighbours' stubs. Where those stand closer than the run's via needs beside a
track -- half the via, the clearance, half the neighbour's track -- with one
grid step to spare, a via of the run's size there takes the next pin's way
out: the wall a walled-in pin stands behind is its neighbours' vias, and
shrinking its own via once it has failed recovers nothing.

So the nets with such an end (`fan_via_plan`) are searched at the first via
of the escalation ladder that clears their end (an end no via of the ladder
clears is left at the run's), through the per-net via-legality
rungs `net_via_sizes` already drives. The descent is LOCAL: a via the route
emits beyond a fan's reach of its ends (half the fan's width, at least one
via pitch) is drawn at the run's own via wherever that clears (`emit_size`), so only the vias at the fan are
small, and the run's via census names each in the design-rules ledger.

Inert under `--escalation off`, on a router binary without via rungs, and on
a board whose stub ends all take the run's via.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple


def _seg_dist(ax, ay, bx, by, px, py) -> float:
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2)) if l2 > 1e-12 else 0.0
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _buckets(items, key, cell=2.0):
    out: Dict[Tuple[int, int], list] = {}
    for it in items:
        for bx, by in key(it):
            out.setdefault((int(bx // cell), int(by // cell)), []).append(it)
    return out


def _near(buckets, x, y, cell=2.0):
    bx, by = int(x // cell), int(y // cell)
    seen = set()
    for ix in (bx - 1, bx, bx + 1):
        for iy in (by - 1, by, by + 1):
            for it in buckets.get((ix, iy), ()):
                if id(it) not in seen:
                    seen.add(id(it))
                    yield it


def stub_end_room(pcb_data, config) -> List[Tuple[int, float, float, str, float]]:
    """Every stub free end on the board with the room a via has there:
    `(net_id, x, y, layer, room)`, `room` being the largest via RADIUS plus
    clearance that clears the nearest other net's track edge or pad edge on
    the end's layer (the search stops 2 mm out)."""
    from connectivity import find_connected_groups, find_stub_free_ends
    segs = [s for s in pcb_data.segments if not getattr(s, 'graphic', False) and s.net_id]
    by_net: Dict[int, list] = {}
    for s in segs:
        by_net.setdefault(s.net_id, []).append(s)
    vias_by_net: Dict[int, list] = {}
    for v in pcb_data.vias:
        vias_by_net.setdefault(v.net_id, []).append(v)
    seg_b = _buckets(segs, lambda s: ((s.start_x, s.start_y), (s.end_x, s.end_y)))
    pads = [p for fp in pcb_data.footprints.values() for p in fp.pads
            if getattr(p, 'pad_type', '') != 'np_thru_hole']
    pad_b = _buckets(pads, lambda p: ((p.global_x, p.global_y),))
    out = []
    for nid, nsegs in by_net.items():
        npads = pcb_data.pads_by_net.get(nid, [])
        if len(npads) < 2:
            continue
        for group in find_connected_groups(nsegs, vias=vias_by_net.get(nid, [])):
            for (x, y, layer) in find_stub_free_ends(group, npads) or ():
                room = 2.0
                for s in _near(seg_b, x, y):
                    if s.net_id == nid or s.layer != layer:
                        continue
                    room = min(room, _seg_dist(s.start_x, s.start_y, s.end_x, s.end_y, x, y)
                               - (s.width or config.track_width) / 2)
                for p in _near(pad_b, x, y):
                    if p.net_id == nid:
                        continue
                    if p.drill <= 0 and layer not in (p.layers or ()) \
                            and '*.Cu' not in (p.layers or ()):
                        continue
                    qx = max(abs(x - p.global_x) - p.size_x / 2, 0.0)
                    qy = max(abs(y - p.global_y) - p.size_y / 2, 0.0)
                    room = min(room, math.hypot(qx, qy))
                out.append((nid, x, y, layer, room))
    return out


def fan_via_plan(pcb_data, config):
    """`({net_id: (diameter, drill)}, [(x, y)])`: the nets whose stub end is
    too close to its neighbours for the run's via with one grid step to
    spare, each with the via it is searched at, and those ends."""
    from fab_tiers import escalation_rungs
    slack = config.grid_step
    run_need = config.via_size / 2 + config.clearance + slack
    ends = [e for e in stub_end_room(pcb_data, config) if e[4] < run_need - 1e-9]
    if not ends:
        return {}, []
    ncu = len([l for l in (pcb_data.board_info.copper_layers or [])
               if l.endswith('.Cu')]) or 2
    sizes: Dict[int, Tuple[float, float]] = {}
    points = []
    own = getattr(config, 'net_via_sizes', None) or {}
    for nid, x, y, _layer, room in ends:
        if nid in own:
            continue                       # its class or a rule already sizes it
        cands = []
        for f in escalation_rungs(ncu, extra_floors=config.rule_floors(nid)):
            pair = (round(f['via_diameter'], 4), round(f['via_drill'], 4))
            if pair[0] < config.via_size - 1e-9 and pair not in cands:
                cands.append(pair)
        if not cands:
            continue
        # the largest that sits at the end at all; an end no smaller via
        # clears either gains no via site from one, and is left alone
        pick = next((p for p in cands
                     if p[0] / 2 + config.clearance <= room + 1e-9), None)
        if pick is None:
            continue
        prev = sizes.get(nid)
        if prev is None or pick[0] < prev[0]:
            sizes[nid] = pick
        points.append((x, y))
    return sizes, points


def _with_reach(points, pitch):
    """`(x, y, reach)` per stub end: ends within one via pitch of each other
    are one fan, and a fan's vias stay small as far from its ends as half the
    fan is wide (never less than one via pitch) -- the ground its nets need
    to spread out over."""
    n = len(points)
    root = list(range(n))

    def find(i):
        while root[i] != i:
            root[i] = root[root[i]]
            i = root[i]
        return i
    cell = {}
    for i, (x, y) in enumerate(points):
        cell.setdefault((int(x // pitch), int(y // pitch)), []).append(i)
    for i, (x, y) in enumerate(points):
        bx, by = int(x // pitch), int(y // pitch)
        for ix in (bx - 1, bx, bx + 1):
            for iy in (by - 1, by, by + 1):
                for j in cell.get((ix, iy), ()):
                    if j > i and math.hypot(points[j][0] - x, points[j][1] - y) <= pitch + 1e-9:
                        root[find(i)] = find(j)
    box = {}
    for i, (x, y) in enumerate(points):
        b = box.setdefault(find(i), [x, y, x, y])
        b[0], b[1], b[2], b[3] = min(b[0], x), min(b[1], y), max(b[2], x), max(b[3], y)
    out = []
    for i, (x, y) in enumerate(points):
        b = box[find(i)]
        out.append((x, y, max(pitch, math.hypot(b[2] - b[0], b[3] - b[1]) / 2)))
    return out


def install(config, pcb_data) -> None:
    """Arm the plan on `config` (batch_route, once the run's via is known)."""
    try:
        import grid_router as _gr
        if not hasattr(_gr.GridObstacleMap, 'add_blocked_vias_rung_batch'):
            return
    except Exception:                                          # noqa: BLE001
        return
    sizes, points = fan_via_plan(pcb_data, config)
    if not sizes:
        return
    nvs = dict(getattr(config, 'net_via_sizes', None) or {})
    nvs.update(sizes)
    config.net_via_sizes = nvs
    config.fan_via_nets = frozenset(sizes)
    config.fan_via_radius = config.via_size + 2 * config.clearance + config.track_width
    config.fan_via_points = tuple(_with_reach(points, config.fan_via_radius))
    shown = sorted({v for v in sizes.values()}, reverse=True)
    reach = max(p[2] for p in config.fan_via_points)
    print(f"Fan vias: {len(sizes)} net(s) leave a stub end too close to its neighbours "
          f"for the {config.via_size:g}/{config.via_drill:g} via; at those fans (up to "
          f"{reach:.1f} mm from the ends) their vias are "
          f"{', '.join(f'{d:g}/{h:g}' for d, h in shown)}, the run's via elsewhere "
          f"where it clears")


def emit_size(config, net_id, x, y) -> Optional[Tuple[float, float]]:
    """The size a via of `net_id` at (x, y) is first tried at, or None for a
    net the plan does not cover: its fan via within a fan's reach of one of
    its tight stub ends, the run's via beyond."""
    nets = getattr(config, 'fan_via_nets', None)
    if not nets or net_id not in nets:
        return None
    small = config.net_via_sizes.get(net_id)
    if not small:
        return None
    run = getattr(config, 'run_via', None) or (config.via_size, config.via_drill)
    for (px, py, r) in getattr(config, 'fan_via_points', ()):
        r += 1e-6
        if abs(px - x) <= r and abs(py - y) <= r and math.hypot(px - x, py - y) <= r:
            return (float(small[0]), float(small[1]))
    return (float(run[0]), float(run[1]))
