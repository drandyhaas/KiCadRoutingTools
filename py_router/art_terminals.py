"""Routing terminals for copper of a net that STAYS and reaches none of its pads:
net-tagged copper ART, and a locked via or track; and for what lies on the board of a
PAD WHOSE MIDDLE IS OFF IT.

KiCad conducts through a net-tagged copper graphic (#337) and links every
copper cluster of a net, so an art island -- art of the net touching none of
its pads -- is an open net in KiCad's DRC on every run (#659). The router
never targeted art, so such a net stayed open however it was routed; a
one-pad net whose only other copper is art (a test land drawn as two
graphic discs, one per side, which the human joins to the pad with a track
and a via) was not even a routing candidate. The same with a locked via that
stands alone: a motor wire's hole, a place for a probe. No pass takes it away,
so the net has to come to it.

`add_art_terminals` gives each island a terminal ON its own copper: a
one-pad footprint (reference ``art~<net>~<k>``, pad on the island's layer),
added to the PCBData the way a real part is, so every consumer that maps a
pad to its footprint finds one. The net then routes to the island like any
other pad; islands on two layers get a terminal each, so the router joins
them with a via. `remove_art_terminals` takes them out again: batch_route
adds them for its run and removes them before it returns, so neither front's
board keeps them. A net's own art is no obstacle to it (the obstacle map
skips the copper of nets being routed), so the terminal is reachable.

Where on the island: a via, on all its layers; a filled circle's centre, a
filled shape's interior point nearest its outline's centroid, else the middle
of the island's longest stroke -- each a point KiCad's connectivity joins a
track end at.

A half hole at the board's edge, or the land of a part that overhangs it, can
have its middle clearly outside the outline: no track may end there (#291), and
such a pad was left open though a good part of its copper is on the board. It
gets a terminal too, on that part (`_edge_landing`), its hole and all as far as
a route is concerned: the track that ends there ends on the pad.
"""
import math

ART_REF_PREFIX = 'art~'
EDGE_REF_PREFIX = 'edge~'


def _stays(item):
    """Is ITEM copper that no pass takes away: drawn on the board itself (#337), or locked?"""
    from kicad_parser import is_immutable_copper
    return (getattr(item, 'graphic', False) and not getattr(item, 'owner_ref', '')) or is_immutable_copper(item)


def _anchor(segs):
    """(x, y, size) of a terminal on the copper of an island without a via."""
    from check_connected import point_in_polygon
    for s in segs:
        circ = getattr(s, 'graphic_circle', None)
        if circ is not None and getattr(s, 'graphic_filled', False):
            return circ[0], circ[1], max(min(2.0 * circ[2], 1.0), s.width)
    for s in segs:
        ring = getattr(s, 'graphic_ring', None)
        if ring and getattr(s, 'graphic_filled', False):
            cx = sum(p[0] for p in ring) / len(ring)
            cy = sum(p[1] for p in ring) / len(ring)
            if point_in_polygon(cx, cy, list(ring)):
                return cx, cy, max(s.width, 0.2)
            break
    s = max(segs, key=lambda q: math.hypot(q.end_x - q.start_x, q.end_y - q.start_y))
    return ((s.start_x + s.end_x) / 2.0, (s.start_y + s.end_y) / 2.0,
            max(getattr(s, 'drawn_width', 0.0) or s.width, 0.1))


def art_islands(pcb_data, net_id):
    """[[segment or via, ...], ...]: the net's clusters of copper that stays (`_stays`) and
    reaches none of its pads and none of its pours (one per connected cluster, so one per
    layer unless the copper is joined across layers)."""
    from check_connected import check_net_connectivity
    from geometry_utils import UnionFind
    segs = [s for s in pcb_data.segments if s.net_id == net_id]
    vias = [v for v in pcb_data.vias if v.net_id == net_id]
    pads = pcb_data.pads_by_net.get(net_id, [])
    if not pads or not any(map(_stays, segs + vias)):
        return []
    zones = [z for z in (getattr(pcb_data, 'zones', None) or []) if z.net_id == net_id]
    r = check_net_connectivity(net_id, segs, vias, pads, zones,
                               return_graph=True, pcb_data=pcb_data)
    g = r.get('graph') or {}
    uf = UnionFind()
    for a, b in g.get('edges', []) or []:
        uf.union(a, b)
    live = {uf.find(x) for x in (g.get('pad_index_repr') or {}).values()} | \
           {uf.find(x) for x in (g.get('zone_index_repr') or {}).values()}
    via_at = g.get('via_index_repr') or {}
    islands = {}
    for node, item in [(2 * i, s) for i, s in enumerate(segs)] + [(via_at.get(j), v) for j, v in enumerate(vias)]:
        if node is not None and _stays(item) and uf.find(node) not in live:
            islands.setdefault(uf.find(node), []).append(item)
    return list(islands.values())


def _edge_landing(pad, board):
    """(x, y, size): where a track can end on what of PAD's copper lies on `board` (the board's area, less what its edge
    keeps of a track): the middle of the largest circle in it, beside the pad's hole. None where there is no such place."""
    import shapely
    from shapely.ops import polylabel
    from geometry_utils import areal_parts, pad_copper
    from kicad_parser import pad_drill_circles
    left = pad_copper(pad).intersection(board)
    holes = [shapely.Point(x, y).buffer(d / 2.0) for x, y, d in pad_drill_circles(pad)] if pad.drill else []
    parts = areal_parts(left.difference(shapely.union_all(holes)) if holes else left)
    best = None
    for p in parts:
        at = polylabel(p, tolerance=0.01)
        r = p.boundary.distance(at)
        if best is None or r > best[2]:
            best = at.x, at.y, r
    return None if best is None else (best[0], best[1], max(2.0 * best[2], 0.02))


def off_board_pads_that_reach_in(pcb_data, off, need):
    """[(pad, x, y, size)]: the pads of a net whose middle is off the board (`off`, check_drc.make_off_board_test) and
    which have copper NEED mm and more inside its outline, each with the place a track can end at there."""
    import shapely
    from check_drc import board_edge_geometry
    far = [p for nid, pads in pcb_data.pads_by_net.items() if nid for p in pads if p.pad_type != 'np_thru_hole' and off(p.global_x, p.global_y)]
    _rings, outer, cutouts = board_edge_geometry(pcb_data.board_info, rect_ring=True)
    if not far or not outer:
        return []
    area = lambda rings: shapely.union_all([shapely.Polygon(r).buffer(0) for r in rings if len(r) >= 3])       # noqa: E731
    board = area(outer if not isinstance(outer[0], tuple) else [outer]).difference(area(cutouts or [])).buffer(-need)
    return [(p, *at) for p, at in ((p, _edge_landing(p, board)) for p in far) if at]


def add_art_terminals(pcb_data, net_filter=None, need=None):
    """Add a terminal footprint per island (`art_islands`) of every net matching
    `net_filter` (patterns; None = every net) that has an on-board pad, and per pad of such
    a net whose middle is off the board and whose copper reaches NEED mm onto it (the
    edge's clearance and half a track; None: none).
    Returns the references added; idempotent (a board already carrying them
    gets none more)."""
    from kicad_parser import Footprint, Pad, Via
    from check_drc import make_off_board_test
    from geometry_utils import via_copper_layers
    from net_queries import matches_net_filter
    if getattr(pcb_data, '_art_terminal_refs', None):
        return []
    art_nets = {s.net_id for s in [*pcb_data.segments, *pcb_data.vias] if s.net_id and _stays(s)}
    off = make_off_board_test(pcb_data.board_info)
    edge = {}
    for row in off_board_pads_that_reach_in(pcb_data, off, need) if off is not None and need is not None else ():
        edge.setdefault(row[0].net_id, []).append(row)
    if not art_nets and not edge:
        return []
    # A poured net's art is the pour's to join: the fill reaches the art it
    # covers, so a terminal there routes copper the plane already supplies
    # and crowds the nets around it.
    poured = {z.net_id for z in (getattr(pcb_data, 'zones', None) or []) if z.net_id}
    added = []
    if net_filter:
        from net_queries import board_net_names
        _names = board_net_names(pcb_data)   # (a literal names the net it is: named_net)

    def give(ref, name, x, y, pad):
        pcb_data.footprints[ref] = Footprint(reference=ref, footprint_name=name, x=x, y=y, rotation=0.0, layer=pad.layers[0], pads=[pad])
        pcb_data.pads_by_net.setdefault(pad.net_id, []).append(pad)
        pcb_data.nets[pad.net_id].pads.append(pad)
        added.append(ref)
    for nid in sorted(art_nets - poured | set(edge)):
        net = pcb_data.nets.get(nid)
        if net is None or not net.name:
            continue
        if net_filter and not matches_net_filter(net.name, list(net_filter), _names):
            continue
        pads = pcb_data.pads_by_net.get(nid, [])
        if not any(off is None or not off(p.global_x, p.global_y) for p in pads):
            continue
        for p, x, y, size in edge.get(nid, ()):
            # (a plated half hole joins the layers as it does whole; its own hole is the real pad's to keep clear)
            on = [L for L in pcb_data.board_info.copper_layers if L in p.layers or '*.Cu' in p.layers]
            if on:
                ref = f'{EDGE_REF_PREFIX}{p.component_ref}.{p.pad_number}'
                give(ref if ref not in pcb_data.footprints else f'{ref}~{len(added)}', '(a pad at the edge, on the board)', x, y,
                     Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y, local_x=0.0, local_y=0.0, size_x=size, size_y=size,
                         shape='circle', layers=on, net_id=nid, net_name=net.name,
                         **({'pad_type': 'thru_hole', 'drill': 0.01} if p.drill else {'pad_type': 'smd'})))
        for k, isl in enumerate(art_islands(pcb_data, nid) if nid in art_nets and nid not in poured else (), 1):
            via = next((v for v in isl if isinstance(v, Via)), None)
            x, y, size = (via.x, via.y, via.size) if via else _anchor(isl)
            if off is not None and off(x, y):
                continue
            on = via_copper_layers(via, pcb_data.board_info.copper_layers) if via else [isl[0].layer]
            ref = f'{ART_REF_PREFIX}{net.name}~{k}'
            pad = Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y,
                      local_x=0.0, local_y=0.0, size_x=size, size_y=size,
                      shape='circle', layers=on, net_id=nid, net_name=net.name,
                      **({'pad_type': 'thru_hole', 'drill': via.drill} if via else {'pad_type': 'smd'}))
            give(ref, '(copper that stays)', x, y, pad)
    if added:
        pcb_data._art_terminal_refs = list(added)
        said = lambda refs: f"{', '.join(refs[:6])}{', ...' if len(refs) > 6 else ''}"       # noqa: E731
        edge_, art = ([r for r in added if r.startswith(EDGE_REF_PREFIX) == w] for w in (True, False))
        if art:
            print(f"  Copper that stays: {len(art)} island(s) of net-tagged copper art, locked "
                  f"vias or tracks reaching none of their net's pads get a routing terminal "
                  f"(#659): {said(art)}")
        if edge_:
            print(f"  {len(edge_)} pad(s) with their middle outside the outline are routed to where their copper lies on the board: {said(edge_)}")
    return added


def remove_art_terminals(pcb_data):
    """Take back what `add_art_terminals` added to this board."""
    refs = getattr(pcb_data, '_art_terminal_refs', None)
    if not refs:
        return
    for ref in refs:
        fp = pcb_data.footprints.pop(ref, None)
        if fp is None:
            continue
        for pad in fp.pads:
            lst = pcb_data.pads_by_net.get(pad.net_id)
            if lst is not None:
                lst[:] = [p for p in lst if p is not pad]
            net = pcb_data.nets.get(pad.net_id)
            if net is not None:
                net.pads[:] = [p for p in net.pads if p is not pad]
    pcb_data._art_terminal_refs = None
