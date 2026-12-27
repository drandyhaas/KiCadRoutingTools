"""Shared vias for a memory (or bus) chip mounted on both faces.

Two two-column parts with their pads at the same places, one on F.Cu and one
on B.Cu, are a mirrored pair. Mirroring swaps the columns, so the two pins of
a net sit on opposite sides of the package. Routed pin by pin each pad takes
its own via, and the vias compete for the room under the parts.

Before the main route every bus net of the pair gets ONE via on the package
centre line, in row order over two staggered columns, and each pin a stub
inward to it. Pairs lined up beside each other share the order, and one
straight inner track per net joins their vias. A piece that does not clear the
board's rules (`diff_pair_hand.legs_refusal`), or that would cross another net,
is not laid, and its pin is left to the router. A board without a mirrored pair
is not touched.
"""
import math

MIN_SWAPPED = 8         # nets on both parts at different places: fewer is no bus


def _at(p):
    return (round(p.global_x, 2), round(p.global_y, 2))


def _uv(p, axis):
    """(across the columns, along the rows)."""
    return (p.global_x, p.global_y) if axis == 0 else (p.global_y, p.global_x)


def _snap_up(v, g):
    return math.ceil(v / g - 1e-6) * g


def mirrored_pairs(pcb_data):
    """Mirrored pairs in lines: [[(front pads, back pads, axis, columns)]].
    A line is the pairs beside each other over the same rows."""
    sides = {'F.Cu': {}, 'B.Cu': {}}
    for fp in pcb_data.footprints.values():
        copper = {l for p in fp.pads for l in p.layers if l.endswith('.Cu')}
        if len(fp.pads) >= MIN_SWAPPED and len(copper) == 1 and copper <= set(sides) \
                and not any(p.drill for p in fp.pads):
            sides[copper.pop()][frozenset(map(_at, fp.pads))] = fp.pads
    lines = {}
    for places, front in sides['F.Cu'].items():
        back = sides['B.Cu'].get(places) or ()
        on_front, on_back = ({(p.net_id, _at(p)) for p in pads} for pads in (front, back))
        swapped = {n for n, _ in on_front - on_back} & {n for n, _ in on_back - on_front} - {0}
        for axis in (0, 1) if len(swapped) >= MIN_SWAPPED else ():
            cols = sorted({xy[axis] for xy in places})
            rows = sorted({xy[1 - axis] for xy in places})
            if len(cols) == 2 and len(rows) * 2 >= len(front):
                lines.setdefault((axis, rows[0], rows[-1]), []).append((front, back, axis, cols))
                break
    return [sorted(line, key=lambda t: t[3]) for _, line in sorted(lines.items())]


def bus_nets(line, wanted):
    """{net: [(pair index, pad, on the front)]} for the nets with one pin per
    part, on both parts at different places or on two pairs or more."""
    hits = {}
    for i, (front, back, _axis, _cols) in enumerate(line):
        for pads, is_front in ((front, True), (back, False)):
            for p in pads:
                if p.net_id in wanted:
                    hits.setdefault(p.net_id, []).append((i, p, is_front))
    bus = {}
    for nid, hs in hits.items():
        if len({(i, f) for i, _, f in hs}) < len(hs):
            continue                      # several pins on one part: a supply
        if len({i for i, _, _ in hs}) > 1 or len({_at(p) for _, p, _ in hs}) > 1:
            bus[nid] = hs
    return bus


def _slot_key(line, hits):
    """Row first, then the column of the front pin (a back pin counts as the
    column it mirrors to), then the name."""
    keys = []
    for i, p, is_front in hits:
        _, _, axis, cols = line[i]
        u, v = _uv(p, axis)
        low = abs(u - cols[0]) < abs(u - cols[1])
        keys.append((round(v, 2), low != is_front, p.net_name or ''))
    return min(keys)


def _stub(pu, pv, half, cu, cv, g, lead):
    """Pad centre, straight inward, one 45 degree run, straight into the via."""
    s = 1.0 if cu > pu else -1.0
    bu = s * _snap_up(s * (pu + s * (half + lead)), g)
    eu = bu + s * abs(cv - pv)
    if (cu - eu) * s < -1e-9:
        return None                       # no room for the 45 degree run
    return [(pu, pv), (bu, pv), (eu, cv), (cu, cv)]


def _spans(a, b, lead, pitch, g):
    """The straight trunk, then the same moved sideways by less than a pitch,
    with a 45 degree run at each end past the via columns."""
    yield [a, b]
    (au, v), (bu, _) = a, b
    for k in range(1, math.ceil(pitch / g - 1e-9)):
        o = k * g
        if bu - au - 2 * lead > 2 * o:
            for off in (o, -o):
                yield [a, (au + lead, v), (au + lead + o, v + off),
                       (bu - lead - o, v + off), (bu - lead, v), b]


def lay_mirror_pads(pcb_data, config, net_ids):
    """Lay the shared vias, stubs and trunks of every mirrored pair as copper
    of their nets. Returns (vias, segments) laid."""
    lines = mirrored_pairs(pcb_data)
    costs = config.get_layer_costs()
    usable = sorted(config.routable_layers(), key=lambda l: costs[config.layers.index(l)])
    trunk_layers = [l for l in usable if l not in ('F.Cu', 'B.Cu')]
    if not lines or not trunk_layers or len(usable) - len(trunk_layers) < 2 or config.via_span:
        return [], []
    from diff_pair_hand import legs_refusal
    from geometry_utils import segments_intersect
    from kicad_parser import Segment, Via, pour_zones
    from pcb_modification import bump_copper_epoch
    wanted = set(net_ids) - {0} - {z.net_id for z in pour_zones(pcb_data.zones or [])}
    ends_at = {(s.net_id, *xy) for s in pcb_data.segments
               for xy in ((round(s.start_x, 2), round(s.start_y, 2)),
                          (round(s.end_x, 2), round(s.end_y, 2)))}
    g = config.grid_step
    new_vias, new_segs = [], []

    def lay(nid, axis, pts, layer):
        """The path as copper of `nid`, or False when it does not clear."""
        w = config.get_net_track_width(nid, layer)
        xy = [(u, v) if axis == 0 else (v, u) for u, v in pts]
        segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=w,
                        layer=layer, net_id=nid)
                for a, b in zip(xy, xy[1:]) if math.dist(a, b) > 1e-6]
        # The refusal measures from track ends, so it does not see two tracks
        # that cross in the middle.
        if any(t.layer == layer and t.net_id != nid and segments_intersect(
                s.start_x, s.start_y, s.end_x, s.end_y, t.start_x, t.start_y, t.end_x, t.end_y)
               for s in segs for t in pcb_data.segments) \
                or legs_refusal({'add_segs': segs, 'add_vias': []}, pcb_data, config):
            return False
        pcb_data.segments.extend(segs)
        new_segs.extend(segs)
        return True

    for line in lines:
        bus = bus_nets(line, wanted)
        if not bus:
            continue
        axis = line[0][2]
        order = sorted(bus, key=lambda n: _slot_key(line, bus[n]))
        clr = max(config.get_net_clearance(n) for n in order)
        size, drill = map(max, zip(*(config.net_via(n) for n in order)))
        width = max(config.get_net_track_width(n, l) for n in order
                    for l in ['F.Cu', 'B.Cu'] + trunk_layers)
        # One track passes between two vias of a column; the next slot, in
        # the other column, is ring to ring and drill to drill away.
        ring = max(size / 2 + clr, drill / 2 + config.hole_clearance)
        pitch = _snap_up(ring + width / 2, g)
        need = max(ring + size / 2, drill + config.hole_to_hole_clearance)
        du = max(_snap_up(math.sqrt(max(need ** 2 - pitch ** 2, 0.0)), g), g)
        rows = [_uv(p, axis)[1] for hs in bus.values() for _, p, _ in hs]
        ends = [_uv(p, axis)[1] for p in line[0][0]]
        span = (len(order) - 1) * pitch
        v0 = max((min(rows) + max(rows) - span) / 2, min(ends))
        v0 = _snap_up(max(min(v0, max(ends) - span), min(ends)), g)

        vias, pins = {}, []
        for i, (_f, _b, _axis, cols) in enumerate(line):
            c0 = round(((cols[0] + cols[1]) - du) / 2 / g) * g
            for k, nid in enumerate(order):
                mine = [(p, f) for j, p, f in bus[nid]
                        if j == i and (nid, *_at(p)) not in ends_at]
                at = (c0 + k % 2 * du, v0 + k * pitch)
                x, y = at if axis == 0 else at[::-1]
                d, h = config.net_via(nid)
                via = Via(x=x, y=y, size=d, drill=h, layers=['F.Cu', 'B.Cu'], net_id=nid)
                if mine and not legs_refusal({'add_segs': [], 'add_vias': [via]}, pcb_data, config):
                    pcb_data.vias.append(via)
                    vias[i, nid] = (via, at)
                    pins += [(i, nid, p, f, at) for p, f in mine]
        used = set()
        for i, nid, p, is_front, at in pins:
            layer = 'F.Cu' if is_front else 'B.Cu'
            half = (p.size_x if axis == 0 else p.size_y) / 2
            pts = _stub(*_uv(p, axis), half, *at, g,
                        config.get_net_clearance(nid) + config.get_net_track_width(nid, layer))
            if pts and lay(nid, axis, pts, layer):
                used.add((i, nid))
        for nid in order:
            at = [i for i in range(len(line)) if (i, nid) in vias]
            for i, j in zip(at, at[1:]):
                a, b = vias[i, nid][1], vias[j, nid][1]
                if any(lay(nid, axis, pts, l) for l in trunk_layers
                       for pts in _spans(a, b, du + pitch, pitch, g)):
                    used |= {(i, nid), (j, nid)}
        # A via without a stub or a trunk serves nobody.
        for key, (via, _) in vias.items():
            if key in used:
                new_vias.append(via)
            else:
                pcb_data.vias.remove(via)
    if new_vias:
        bump_copper_epoch(pcb_data)
        print(f"Mirrored parts: {len(new_vias)} shared via(s) and {len(new_segs)} track(s) laid "
              f"for {len({v.net_id for v in new_vias})} net(s)")
    return new_vias, new_segs
