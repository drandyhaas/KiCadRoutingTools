"""A PATCH OF COPPER ROUND EACH TAB THAT LEADS HEAT OUT AND LIES ON NO GROUND, laid with the last ground, above it.

A linear regulator, a power transistor, a rectifier gives its heat to the board through its tab, and the board gives it to the air by the copper that is joined to the tab.
Where the tab is ground the ground's pours take it, and vias (pad_vias). On any other net a chain lays tracks, and the tab keeps no more copper than itself.

WHICH: converters.hot_pads (on record, else read off the board). Not a tab on a ground, nor on the net between a switch and its coil or transformer: that copper is the
noisiest of the board and is to stay small. Nor one its own net's pour lies on already, one that asks for no pour or for spokes, one that is alone on its net (what the pad is
joined to inside, the board does not say), nor one of a net with copper locked or held.

HOW MUCH: what room is left, up to ENOUGH_MM2. A maker's figures for a SOT-223 and a TO-252 (Texas Instruments, LM1117 data sheet SNOS412Q, table 9-2, copper on the tab's own face alone):
136 and 103 K/W on the bare pad, 84 and 60 with 1.9 cm2, 66 and 47 with 6.5 cm2. So 2 cm2 are three quarters of all there is to gain, and the ground keeps the rest.

WHERE: on the tab's own face, the nearest copper first, by the way the heat takes through it: the patch grows out from the tab step by step into the room there is, as long as less than
that is joined to the tab, REACH_MM at most.
Between two tabs of different nets each has the ground nearer to it; those of one net run together. The tracks, vias and pads of the other nets keep their clearance, as in any
pour, and so do their pours, all but a ground's: that gives way, and where a pad would lose it by that the patch is as much smaller. What another net's track cuts off, or joins by
less than NECK_MM, is no part of the patch and stays the ground's: no heat comes there. So does as wide a strip along the board's edge, the ground's way round the patch.
"""
#: mm2 of copper joined to a tab on its own face that lead away most of what its board can lead away
ENOUGH_MM2 = 200.0
#: How far (mm) from the tab a patch reaches at most, and by how much it grows
REACH_MM, STEP_MM = 12.0, 1.0
#: Copper joined by a neck narrower than this (mm) leads no heat worth the ground it takes: a millimetre of 35 um copper 1 mm wide has 73 K/W, and 1 cm2 gives its heat to the air with some 400
NECK_MM = 1.0
#: A patch that gives a tab less than this (mm2) beside what lies there already is not laid
LEAST_GAIN_MM2 = 20.0
#: How fine (mm) the line half-way between two tabs is drawn
CELL_MM = 0.4


def tabs(pcb):
    """{(net id, layer): {name: the copper of the pads}} of the tabs that may have a patch, and {name: why} of the others that lead heat and lie on no ground"""
    from shapely.geometry import LineString, Polygon
    from shapely.ops import unary_union
    import converters
    from geometry_utils import pad_copper_shape, shape_geom
    from kicad_parser import is_immutable_copper, pour_zones
    from list_nets import board_grounds, net_roles
    from paste_apertures import pad_on_copper_side
    grounds, faces, out, left = board_grounds(pcb), (pcb.board_info.copper_layers[0], pcb.board_info.copper_layers[-1]), {}, {}
    hot = {}
    for p in converters.hot_pads(pcb, 0.0):
        layer = next((l for l in faces if pad_on_copper_side(p, l)), None)
        if layer and not p.drill and p.net_name not in grounds:
            hot.setdefault((p.net_id, layer, f'{p.component_ref}.{p.pad_number}'), []).append(p)
    if not hot:
        return out, left
    roles = net_roles(pcb)
    noisy = {n['net'] for n in converters.nodes(pcb)} | {n for n in _at_a_winding(pcb) if roles.get(n, ('',))[0] != 'supply'}
    held = {c.net_id for c in [*pcb.segments, *pcb.vias] if is_immutable_copper(c)}
    drawn = [(s.net_id, s.layer, Polygon(s.graphic_ring).buffer(0) if s.graphic_ring and len(s.graphic_ring) > 2 else LineString([(s.start_x, s.start_y), (s.end_x + 1e-6, s.end_y)]))
             for s in pcb.segments if s.graphic and s.net_id]
    pours = [(z.net_id, z.layer, Polygon(z.polygon).buffer(0)) for z in pour_zones(pcb.zones) if z.net_id and len(z.polygon) > 2]
    for (net_id, layer, name), pads in sorted(hot.items()):
        # (a pin may have the number of the tab: the middle one of a SOT-223)
        shapes = [shape_geom(*pad_copper_shape(p)) for p in pads]
        its = unary_union([s for s in shapes if s.area > max(g.area for g in shapes) / 2])
        why = ('nothing else is on its net' if len({(p.component_ref, p.pad_number) for p in pcb.pads_by_net.get(net_id, ())}) < 2 else
               "it carries a switch's pulses" if pads[0].net_name in noisy else 'some copper of its net is locked or held' if net_id in held else
               'a pad of it asks for no pour, or for spokes' if any(p.zone_connection in ('none', 'thermal') for p in pads) else
               'copper of its net lies on it already' if any(n == net_id and l == layer and g.intersects(its) for n, l, g in drawn + pours) else '')
        if why:
            left[name] = why
        else:
            out.setdefault((net_id, layer), {})[name] = its
    return out, left


def _at_a_winding(pcb):
    """The nets that a coil or a transformer stands on and no capacitor holds to ground: what is switched there, unless it is a supply behind a filter"""
    from placement.emc_roles import _Board
    b = _Board(pcb)
    winding = lambda ref: b.inductor(ref) or 'transform' in (b.role[ref]['role'] or '') or 'transform' in (b.fps[ref].footprint_name or '').lower()      # noqa: E731
    return {b.net(n) for n, refs in b.net_parts.items() if any(winding(r) for r in refs) and not b.ground(n) and not b.decoupled(n)}


def _nearest_ground(at):
    """{(net id, layer): the ground of that face that is nearer to a tab of the net than to one of another net}, within reach of its tabs; AT: tabs(pcb)"""
    import numpy as np
    import shapely
    from shapely.ops import unary_union
    out = {}
    for layer in {l for _n, l in at}:
        nets = sorted(n for n, l in at if l == layer)
        field = {n: unary_union([t.buffer(REACH_MM, join_style=2) for t in at[n, layer].values()]) for n in nets}
        if len(nets) == 1 or not any(field[a].intersects(field[b]) for i, a in enumerate(nets) for b in nets[:i]):
            out.update({(n, layer): field[n] for n in nets})
            continue
        # (the cells of points set close along the rims of the tabs; the line between two of them is as fine as half of that)
        rims = [shapely.get_coordinates(shapely.segmentize(unary_union(list(at[n, layer].values())).buffer(-0.01), CELL_MM)) for n in nets]
        points, of = np.unique(np.round(np.vstack(rims), 4), axis=0, return_index=True)
        of = np.repeat(np.arange(len(nets)), [len(r) for r in rims])[of]
        # (GEOS gives a cell that crosses itself where two points in a row lie at one place to nine digits, and unites none of them then)
        cells = shapely.make_valid(shapely.get_parts(shapely.voronoi_polygons(shapely.multipoints(points), extend_to=unary_union(list(field.values())))))
        inside, cell = shapely.STRtree(shapely.points(points)).query(cells, predicate='intersects')[::-1]
        for i, n in enumerate(nets):
            out[n, layer] = unary_union(cells[cell[of[inside] == i]]).buffer(0).intersection(field[n]).simplify(CELL_MM / 2)
    return out


def _together(joined):
    """The tabs of JOINED {tab: its copper} whose copper runs together, which have one patch"""
    left, out = sorted(joined), []
    while left:
        group = [left.pop(0)]
        for tab in group:                                   # (it grows while it is read)
            near = [t for t in left if joined[t].intersects(joined[tab])]
            group += near
            left = [t for t in left if t not in near]
        out.append(sorted(group))
    return out


def patches(pcb, board):
    """([Zone] of the patches, all over the fill priority of every pour of PCB, what is said of them: {'patches': [{'tab', 'net', 'layer', 'mm2': joined to the tab, 'was_mm2'}],
    'left': {tab: why}}); BOARD: the file, for what its project declares"""
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    at, left = tabs(pcb)
    said = {'patches': [], 'left': left}
    if not at or not pcb.board_info.board_bounds:
        return [], said
    from shapely.geometry import LineString, Polygon
    from shapely.ops import unary_union
    from kicad_parser import pour_zones
    from list_nets import board_grounds
    from switch_patches import _Patches, lay
    done, grounds = _Patches(pcb, board), board_grounds(pcb)
    pours = [z for z in pour_zones(pcb.zones) if z.net_id and len(z.polygon) > 2]
    foreign = [(z.net_id, z.layer, Polygon(z.polygon).buffer(0)) for z in pours if z.net_name not in grounds]
    above = max((z.priority or 0 for z in pours), default=0)
    parts = lambda g: [] if g.is_empty else list(getattr(g, 'geoms', [g]))                      # noqa: E731
    for (net_id, layer), field in sorted(_nearest_ground(at).items()):
        its = at[net_id, layer]
        # (half the clearance on this side of the line, half on the other)
        off = [g for n, l, g in foreign if l == layer and n != net_id]
        _piece, _ground, keep = done.room(unary_union(list(its.values())), net_id, layer, ())
        field = field.buffer(-keep / 2, join_style=2).intersection(done.inside.buffer(-NECK_MM - keep, join_style=2))
        field = field.union(unary_union(list(its.values()))).difference(unary_union([g.buffer(keep) for g in off]))
        room, grown = {}, {}
        for tab, shape in its.items():
            _piece, ground, _keep = done.room(shape.buffer(REACH_MM, join_style=2).intersection(field), net_id, layer, ([shape],))
            if ground is None:
                left[tab] = 'no copper may be poured there'
            else:
                # (the middles of a strip of that width: what they reach is joined by no less)
                room[tab] = ground.buffer(-NECK_MM / 2, quad_segs=4).simplify(0.01)
                inner = shape.buffer(-NECK_MM / 2)
                grown[tab] = [(shape if inner.is_empty else inner).intersection(room[tab])]
        tracks = unary_union([LineString([(s.start_x, s.start_y), (s.end_x + 1e-6, s.end_y)]).buffer(s.width / 2) for s in pcb.segments
                              if s.net_id == net_id and s.layer == layer and not s.graphic])

        def copper(tab, reach):
            """what is joined to TAB, nowhere by less than NECK_MM, on a way through it no longer than that"""
            while len(grown[tab]) <= round(reach / STEP_MM):
                was = grown[tab][-1]
                grown[tab].append(unary_union([g for g in parts(was.buffer(STEP_MM, quad_segs=2).intersection(room[tab])) if g.intersects(was)]).simplify(0.01))
            return unary_union([its[tab], grown[tab][round(reach / STEP_MM)].buffer(NECK_MM / 2)])

        def patch(names, reach):
            """'' and the patch laid that reaches so far round the tabs NAMES, or why there is none"""
            group = unary_union([copper(tab, reach) for tab in names])
            was = unary_union([tracks, *(its[tab] for tab in names)]).intersection(group).area
            # (its rim in the middle of the clearance that the others keep: past it the ground stays)
            whole = unary_union([Polygon(g.exterior) for g in parts(group.buffer(keep / 2, join_style=2, mitre_limit=1.5))]).simplify(0.01)
            piece = done.room(whole.intersection(field), net_id, layer, ([its[names[0]]],))[0]
            if piece is None or group.area - was < LEAST_GAIN_MM2 * len(names):
                return f'the other nets leave it {group.area / len(names):.0f} mm2'
            parted = lay(pcb, done, pours, above, [net_id, layer, piece, keep])
            if parted:
                return f"a patch would part a pad of {', '.join(parted)} from its pour"
            said['patches'].append({'tab': ', '.join(names), 'net': pcb.nets[net_id].name, 'layer': layer, 'mm2': round(group.area), 'was_mm2': round(was)})
            return ''
        growing, reach = list(room), 0.0
        while growing:
            reach = min(reach + STEP_MM, REACH_MM)
            joined = {tab: copper(tab, reach) for tab in growing}
            for names in _together(joined):
                if unary_union([joined[tab] for tab in names]).area < ENOUGH_MM2 * len(names) and reach < REACH_MM:
                    continue
                growing = [tab for tab in growing if tab not in names]
                # (as large as leaves the pads beside it their pour)
                why, less = patch(names, reach), reach
                while 'would part' in why and less > STEP_MM:
                    less -= STEP_MM
                    smaller = patch(names, less)
                    if 'leave it' in smaller:
                        break
                    why = smaller
                if why:
                    left.update({tab: why for tab in names})
    return done.zones(above), said
