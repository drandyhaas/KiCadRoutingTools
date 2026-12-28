"""Shared vias for a memory (or bus) chip mounted on both faces.

Two two-column parts with their pads at the same places, one on the front and
one on the back, are a mirrored pair. Mirroring swaps the columns, so the two
pins of a net sit on opposite sides of the package. Routed pin by pin each pad
takes its own via, and the vias compete for the room under the parts.

Before the run's nets are planned together (plan_together) every bus net of the
pair gets ONE via on the package centre line, in row order over two staggered
columns, and each pin a stub inward to it. Pairs lined up beside each other
share the order, and one straight inner track per net joins their vias. A piece
that does not clear the board and its rules (`_refused`) is not laid, and its
pin is left to the router. A board without a mirrored pair is not touched.

THE BOARD'S RULES bind this copper as any the run lays: a net's widths and vias
are its own, inside the rules' windows, each piece clears what stands there at
the two nets' clearance and on its layer, and it stands in no keep-out. A net
that may have no via, one a rule keeps farther off some others, and one with a
keep-away rule are left to the router, and so are parts in a region with a
clearance or width of its own.

IT IS PART OF ITS NETS' ROUTES. The plan of all nets starts from it as from any
copper of a net, a wall to every other. Then it goes into the route the plan
made of the net (`into_the_plan`), or, where the net is the search's, into the
route that finds (`into_the_route`). So the run holds it and takes it up as it
does that route. A net that was taken up to make room for another starts again
from what still has room of it (`lay_again`).
"""
import math

MIN_SWAPPED = 8         # nets on both parts at different places: fewer is no bus


def _faces(pcb_data):
    copper = pcb_data.board_info.copper_layers
    return copper[0], copper[-1]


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
    top, bottom = _faces(pcb_data)
    sides = {top: {}, bottom: {}}
    for fp in pcb_data.footprints.values():
        copper = {l for p in fp.pads for l in p.layers if l.endswith('.Cu')}
        if len(fp.pads) >= MIN_SWAPPED and len(copper) == 1 and copper <= set(sides) \
                and not any(p.drill for p in fp.pads):
            sides[copper.pop()][frozenset(map(_at, fp.pads))] = fp.pads
    lines = {}
    for places, front in sides[top].items():
        back = sides[bottom].get(places) or ()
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


def _refused(segs, vias, pcb_data, config):
    """what of the board, or of its rules, that copper would break; '' for nothing"""
    from diff_pair_hand import legs_refusal
    from pour_guard import barrier_entered
    return (legs_refusal({'add_segs': segs, 'add_vias': vias}, pcb_data, config)
            or barrier_entered(config, pcb_data, segs, vias) or '')


def _nets(pcb_data, config, net_ids, net_clearances):
    """those of the nets this copper may be laid for"""
    from kicad_parser import pour_zones
    from net_keepouts import via_ban_rule
    from plan_together import _kept_apart
    ids = sorted(set(net_ids) - {0} - {z.net_id for z in pour_zones(pcb_data.zones or [])})
    ids = [n for n in ids if not via_ban_rule(pcb_data, n)]
    if getattr(config, 'keep_away', None):
        from keep_away import keep_away_rows
        ids = [n for n in ids if keep_away_rows(config, pcb_data, n) is None]
    return set(ids) - _kept_apart(pcb_data, config, ids, net_clearances)


def _in_a_region(pcb_data, config, line):
    """whether a rule region with a clearance or width of its own reaches the line's parts"""
    area = getattr(config, 'area_clearance', None)
    at = [(p.global_x, p.global_y) for front, _b, _axis, _cols in line for p in front]
    xs, ys = zip(*at)
    return area is not None and bool(area.regions_near((min(xs), min(ys), max(xs), max(ys)),
                                                       area.stamp_reach(config)))


def lay_mirror_pads(pcb_data, config, net_ids, net_clearances=None):
    """Lay the shared vias, stubs and trunks of every mirrored pair as copper
    of their nets, once the run's rules stand (its clearances, its guarded
    pours). Returns (vias, segments) laid."""
    lines = mirrored_pairs(pcb_data) if len(pcb_data.board_info.copper_layers) > 2 else []
    if not lines:               # (a board file need not even say its layers)
        return [], []
    costs = config.get_layer_costs()
    usable = sorted(config.routable_layers(), key=lambda l: costs[config.layers.index(l)])
    top, bottom = _faces(pcb_data)
    trunk_layers = [l for l in usable if l not in (top, bottom)]
    if not trunk_layers or len(usable) - len(trunk_layers) < 2 or config.via_span:
        return [], []
    from kicad_parser import Segment, Via
    from pcb_modification import bump_copper_epoch
    wanted = _nets(pcb_data, config, net_ids, net_clearances or config.net_clearances or {})
    rules = getattr(config, 'rules', None)

    def via_of(n):
        return rules.via_meeting_rules(*config.net_via(n), n) if rules is not None else config.net_via(n)
    ends_at = {(s.net_id, *xy) for s in pcb_data.segments
               for xy in ((round(s.start_x, 2), round(s.start_y, 2)),
                          (round(s.end_x, 2), round(s.end_y, 2)))}
    g = config.grid_step
    new_vias, new_segs, pieces = [], [], {}

    def lay(nid, axis, pts, layer, ends):
        """The path as copper of `nid`, from or between the vias `ends`, or
        False when it does not clear."""
        w = config.get_net_track_width(nid, layer)
        xy = [(u, v) if axis == 0 else (v, u) for u, v in pts]
        segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=w,
                        layer=layer, net_id=nid)
                for a, b in zip(xy, xy[1:]) if math.dist(a, b) > 1e-6]
        if _refused(segs, [], pcb_data, config):
            return False
        pcb_data.segments.extend(segs)
        new_segs.extend(segs)
        pieces.setdefault(nid, []).append((segs, ends))
        return True

    for line in lines:
        bus = bus_nets(line, wanted)
        if not bus or _in_a_region(pcb_data, config, line):
            continue
        axis = line[0][2]
        order = sorted(bus, key=lambda n: _slot_key(line, bus[n]))
        clr = max(config.pair_clearance(n, n, l) for n in order for l in [top, bottom] + trunk_layers)
        size, drill = map(max, zip(*map(via_of, order)))
        width = max(config.get_net_track_width(n, l) for n in order
                    for l in [top, bottom] + trunk_layers)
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
                d, h = via_of(nid)
                via = Via(x=x, y=y, size=d, drill=h, layers=[top, bottom], net_id=nid)
                if mine and not _refused([], [via], pcb_data, config):
                    pcb_data.vias.append(via)
                    vias[i, nid] = (via, at)
                    pins += [(i, nid, p, f, at) for p, f in mine]
        used = set()
        for i, nid, p, is_front, at in pins:
            layer = top if is_front else bottom
            half = (p.size_x if axis == 0 else p.size_y) / 2
            pts = _stub(*_uv(p, axis), half, *at, g,
                        config.get_net_clearance(nid) + config.get_net_track_width(nid, layer))
            if pts and lay(nid, axis, pts, layer, [vias[i, nid][0]]):
                used.add((i, nid))
        for nid in order:
            at = [i for i in range(len(line)) if (i, nid) in vias]
            for i, j in zip(at, at[1:]):
                a, b = vias[i, nid][1], vias[j, nid][1]
                if any(lay(nid, axis, pts, l, [vias[i, nid][0], vias[j, nid][0]]) for l in trunk_layers
                       for pts in _spans(a, b, du + pitch, pitch, g)):
                    used |= {(i, nid), (j, nid)}
        # A via without a stub or a trunk serves nobody.
        for key, (via, _) in vias.items():
            if key in used:
                new_vias.append(via)
            else:
                pcb_data.vias.remove(via)
    if new_vias:
        config._shared_vias = pieces
        bump_copper_epoch(pcb_data)
        print(f"Mirrored parts: {len(new_vias)} shared via(s) and {len(new_segs)} track(s) laid "
              f"for {len({v.net_id for v in new_vias})} net(s)")
    return new_vias, new_segs


def into_the_plan(pcb_data, config, vias, segs, run_vias, run_segs):
    """What was laid for a net is part of the route the plan made of it, whole
    or as far as it reaches, or that route by itself: off the board with it,
    the run lays the plan's routes. Of a net the plan does not take it stays,
    in the run's lists (`run_vias`, `run_segs`), for `into_the_route`."""
    from check_connected import check_net_connectivity
    from pcb_modification import bump_copper_epoch
    from routing_config import GridCoord
    for name in ('_planned_routes', '_planned_parts'):
        if getattr(config, name, None) is None:
            setattr(config, name, {})
    at, config._laid_first = GridCoord(config.grid_step).to_grid, {}
    planned = set()
    for nid in sorted({v.net_id for v in vias}):
        its = {'new_segments': [s for s in segs if s.net_id == nid], 'new_vias': [v for v in vias if v.net_id == nid]}
        route = config._planned_routes.get(nid) or config._planned_parts.get(nid)
        if route is None:
            whole = check_net_connectivity(
                nid, [s for s in pcb_data.segments if s.net_id == nid], [v for v in pcb_data.vias if v.net_id == nid],
                pcb_data.pads_by_net.get(nid, []), [z for z in pcb_data.zones or [] if z.net_id == nid],
                pcb_data=pcb_data)['connected']
            if not whole:
                config._laid_first[nid] = its
                run_vias.extend(its['new_vias'])
                run_segs.extend(its['new_segments'])
                continue
            route = config._planned_routes[nid] = {
                'new_segments': [], 'new_vias': [], 'iterations': 0, 'planned': True,
                'path': [(*at(x, y), config.layers.index(s.layer)) for s in its['new_segments']
                         for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]}
        for key, items in its.items():
            route[key] = items + route[key]
            planned |= {id(o) for o in items}
    pcb_data.vias[:] = [v for v in pcb_data.vias if id(v) not in planned]
    pcb_data.segments[:] = [s for s in pcb_data.segments if id(s) not in planned]
    bump_copper_epoch(pcb_data)


def into_the_route(state, net_id, result):
    """...and part of the route a net's search found from it, which stands on
    the board: `result` has it, and the run's lists no more. With no route
    (`result` None) it is off the board."""
    from pcb_modification import bump_copper_epoch
    its = (getattr(state.config, '_laid_first', None) or {}).pop(net_id, None)
    if its is None:
        return
    for key, there, run in (('new_segments', state.pcb_data.segments, state.all_swap_segments),
                            ('new_vias', state.pcb_data.vias, state.all_swap_vias)):
        mine = {id(o) for o in its[key]}
        if result is None:
            there[:] = [o for o in there if id(o) not in mine]
        else:
            result[key] = [*(o for o in there if id(o) in mine), *(result.get(key) or [])]
        run[:] = [o for o in run if id(o) not in mine]
    if result is None:
        bump_copper_epoch(state.pcb_data)


def lay_again(state, net_id):
    """A net that was taken up to make room for another starts again from those
    of its shared vias, and of the tracks at them, that have room still. (Nets
    the plan gives up for an open one are planned again without them:
    net_rescue.plan_gives_way.)"""
    from pcb_modification import bump_copper_epoch
    pcb_data, config = state.pcb_data, state.config
    pieces = (getattr(config, '_shared_vias', None) or {}).get(net_id, ())
    stands = {id(o) for o in (*pcb_data.vias, *pcb_data.segments)}
    if not pieces or any(id(o) in stands for segs, ends in pieces for o in (*segs, *ends)):
        return
    room = {id(v) for _, ends in pieces for v in ends if not _refused([], [v], pcb_data, config)}
    back = [(segs, ends) for segs, ends in pieces
            if room.issuperset(map(id, ends)) and not _refused(segs, [], pcb_data, config)]
    its = {'new_segments': [s for segs, _ in back for s in segs],
           'new_vias': list({id(v): v for _, ends in back for v in ends}.values())}
    for key, there, run in (('new_segments', pcb_data.segments, state.all_swap_segments),
                            ('new_vias', pcb_data.vias, state.all_swap_vias)):
        there.extend(its[key])
        run.extend(its[key])
    config._laid_first[net_id] = its
    bump_copper_epoch(pcb_data)
