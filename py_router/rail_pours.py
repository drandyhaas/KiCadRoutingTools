"""THE POUR BESIDE A SUPPLY'S TRACKS, laid with the last ground (pour_last.py), above it.

The finishing step draws each track of a supply as wide as it fits and as it can be of use (rail_widths). A track grows round its
own middle, though: one that runs beside a neighbour stays as thin as that side allows, however much room there is on the
other, and the ground poured last takes that room. A designer draws a pour there.

So on the layers that ground is poured on, each track of a supply, of a ground without a pour or of the output of a power stage
that stayed narrower than it can be of use (rail_widths.useful_widths) gets a pour of its own net, drawn as wide as the track
could have been. What stands in the way the pour leaves out by itself, and the ground gives way to it.

  * Only on those layers. A ground poured before the routing is what the signals refer to and what a pad goes down to by its via:
    it stays whole.
  * No other net's pour gives way to it, a converter's patches, a supply's area, the copper round a hot tab: it is drawn beside
    them. It keeps out of what the last ground keeps out of (switch_patches._Patches.room).
  * None that would part a pad of the ground from the rest of it (switch_patches.lay).
  * None that would hold hardly more copper than the tracks do (GAIN).
"""

#: The share of its outline beside the net's own copper that a pour has to fill to be laid
GAIN = 0.1
#: Corners of the outline that stand less than this (mm) off a straight line go
STRAIGHT = 0.01


def pours(pcb, layers, board=''):
    """([Zone], all over the fill priority of every pour of PCB, a small one over a large one, {net name: the layers of its}) for the tracks on
    LAYERS; PCB with the last ground's pours on it, BOARD: its file, for what its project declares"""
    from collections import defaultdict
    from shapely import STRtree
    from shapely.geometry import LineString, Point, Polygon
    from shapely.ops import unary_union
    from geometry_utils import pad_copper_shape, shape_geom, via_on_layer
    from kicad_parser import pour_zones
    from list_nets import board_grounds
    from paste_apertures import pad_on_copper_side
    from rail_widths import beyond_asked, useful_widths
    from switch_patches import _Patches, lay
    if not layers or not pcb.board_info.board_bounds:
        return [], {}
    ids, thin = beyond_asked(pcb, [i for i in pcb.nets if i], board or None), defaultdict(list)
    use = useful_widths(pcb, ids, board or None)
    for s in pcb.segments:
        if s.layer in layers and not s.sense and use.get(id(s), 0.0) > s.width + 1e-3:        # (the line a chip senses the net by carries nothing)
            thin[s.net_id, s.layer].append(s)
    if not thin:
        return [], {}
    line = lambda s, r, cap: LineString([(s.start_x, s.start_y), (s.end_x + 1e-7, s.end_y)]).buffer(r, cap_style=cap)     # noqa: E731
    parts = lambda g: [p for p in getattr(g, 'geoms', [g]) if p.geom_type == 'Polygon' and not p.is_empty]                  # noqa: E731
    done, grounds, rows = _Patches(pcb, board), board_grounds(pcb), []
    there = [z for z in pour_zones(pcb.zones) if z.net_id and len(z.polygon) > 2]
    for (i, layer), tracks in sorted(thin.items()):
        copper = [line(s, s.width / 2, 'round') for s in pcb.segments if s.net_id == i and s.layer == layer and not s.graphic]
        copper += [Point(v.x, v.y).buffer(v.size / 2) for v in pcb.vias if v.net_id == i and via_on_layer(v, layer)]
        copper += [shape_geom(*pad_copper_shape(p)) for p in pcb.pads_by_net.get(i, ()) if pad_on_copper_side(p, layer)]
        tree, keep = STRtree(copper), done.keeps(i, layer)[0]
        others = [Polygon(z.polygon).buffer(keep + 2 * STRAIGHT) for z in there if z.layer == layer and z.net_id != i and z.net_name not in grounds]
        for part in parts(unary_union([line(s, use[id(s)] / 2, 'square') for s in tracks]).difference(unary_union(others))):
            left = [g for g in (line(s, s.width / 2, 'round') for s in tracks) if g.intersects(part)]
            while left:
                piece, room, keep = done.room(part, i, layer, ([left[0]],))
                left = [g for g in left[1:] if piece is None or not g.intersects(piece)]
                if piece is None:
                    continue
                # (what KiCad fills of it: nothing thinner than its least width, and only what hangs together with the net)
                own, room = unary_union([copper[k] for k in tree.query(piece)]), room.buffer(-done.width / 2, join_style='mitre').buffer(done.width / 2, join_style='mitre')
                if sum(g.difference(own).area for g in parts(room) if g.intersects(own)) >= GAIN * piece.difference(own).area:
                    rows.append([i, layer, piece.simplify(STRAIGHT), keep])
    above = max((z.priority or 0 for z in there), default=0)

    def lay_all(some):
        if some and lay(pcb, done, there, above, *some) and len(some) > 1:
            lay_all(some[:len(some) // 2])
            lay_all(some[len(some) // 2:])
    lay_all(sorted(rows, key=lambda r: (r[2].area, r[0], r[1], r[2].bounds)))
    said = defaultdict(set)
    for i, layer, _piece, _keep in done.laid:
        said[pcb.nets[i].name].add(layer)
    return done.zones(above), {n: sorted(l) for n, l in sorted(said.items())}
