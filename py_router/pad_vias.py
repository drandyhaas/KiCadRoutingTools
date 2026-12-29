"""MORE VIAS IN THE PADS THAT NEED THEM, laid last: when every track lies and every pour is there.

A route step joins a pad to its pour by one via, whatever the pad carries. Two kinds of pads want more:

- A HOT PAD (converters.hot_pads: on record, else the exposed pad of a chip, the tab of a transistor or a regulator). The vias under it lead its heat into the
  copper of the other layers, and to many chips it is the only ground there is. It gets a grid of them in its middle (route_planes.array_sites). The
  planes step lays that grid where a plane lies on another layer from the start; here comes what it could not lay: under a part on the side of the only pour, whose
  heat goes into the one poured last on the other side; under a pad drawn as many panes; and what is missing where some stand already.
- A SUPPLY'S LARGE PAD, LARGE_MM long and more: behind the coil of a strong converter, at the connector a supply comes in by, the tab of the transistor that switches it. As many
  as together have the copper of the pad's length (a barrel of 0.2 mm that of half a millimetre of track), MOST at most. One via there burns before anything else does.
  (Behind smaller pads designers have one or two, as the route steps lay them.)

WHERE. In the pad itself, wholly on its copper, where the router may stand a via of the net (its own via map, with every rule of the board), over what KiCad fills of a pour of the net on
another layer, and where it parts no other net's pour (pour_guard): each as near its place in the grid as it can stand. None without a KiCad to fill the board. They carry the mark of a via under solder.
None on a net without a pour elsewhere: a converter's switch node above all, whose copper is to be small.
"""
import math

#: The grid the places are read on (mm)
GRID_MM = 0.05
#: A supply's surface pad this long (mm) and longer is a large one
LARGE_MM = 3.0
#: The most vias a large pad gets
MOST = 8


def board_edge(board):
    """(mm) how far copper stays from the edge of the board in the file BOARD: by its project, the fab, its own rules"""
    from fab_tiers import own_rule_floor
    from fix_kicad_drc_settings import fab_edge_floor, read_project_edge_clearance
    return max(read_project_edge_clearance(board) or 0.0, fab_edge_floor(board), own_rule_floor('board_edge') or 0.0)


class ViaPlaces:
    """Where through vias of one size may stand on a finished board, and what they do to its pours. KiCad fills the board once, when a pour is first asked for"""

    def __init__(self, pcb, board, size, drill, edge, classes, config=None):
        """CONFIG: of the run that asks, whose clearances hold then; else the board's own"""
        from dataclasses import replace
        from fab_tiers import own_rule_floor
        from kicad_dru import install_layer_clearances
        from list_nets import board_default_netclass_clearance, resolve_cli_floor
        from net_keepouts import attach
        from protected_nets import read_snpc_for_pcb_data
        from routing_config import GridRouteConfig
        import routing_defaults as RD
        self.pcb, self.board, self.size, self.drill, self.classes, self.pours = pcb, board, size, drill, classes, None
        layers = list(pcb.board_info.copper_layers)
        self.config = replace(config, via_size=size, via_drill=drill, grid_step=GRID_MM, layers=layers) if config is not None else GridRouteConfig(
            clearance=own_rule_floor('clearance') or board_default_netclass_clearance(board) or RD.CLEARANCE, via_size=size, via_drill=drill, grid_step=GRID_MM,
            layers=layers, board_edge_clearance=edge,
            hole_to_hole_clearance=resolve_cli_floor(board, 'hole_to_hole', None, RD.HOLE_TO_HOLE_CLEARANCE, '--hole-to-hole-clearance'))
        if config is None:
            install_layer_clearances(self.config, None, board, pcb, net_keepouts=True)
        attach(pcb, getattr(getattr(self.config, 'rules', None), 'net_keepouts', None))
        self.off_pads = max(read_snpc_for_pcb_data(pcb, board), self.config.clearance)

    def may_stand(self, net_id, off_pads):
        """(x, y) -> may the router stand a via of NET_ID there, OFF_PADS mm away from the net's own pads (-1: in them)? Between the points of the grid, where all round it may"""
        import rules_said
        from kicad_dru import install_track_clearances
        from net_keepouts import via_site_filter
        from plane_obstacle_builder import build_via_obstacle_map
        from routing_config import GridCoord
        if self.classes:
            self.config.set_net_clearances(self.classes, [net_id])
        with rules_said.quietly():
            install_track_clearances(self.config, None, self.board, self.pcb, routed_net_ids=[net_id])
        sites = build_via_obstacle_map(self.pcb, self.config, net_id, verbose=False, same_net_pad_clearance=off_pads, keepout_track_cells=False)
        allowed, cell = via_site_filter(self.pcb, net_id, self.size, grid_step=GRID_MM, via_drill=self.drill), GridCoord(GRID_MM).to_grid
        near = lambda a: {math.floor(a / GRID_MM + 1e-4) * GRID_MM, math.ceil(a / GRID_MM - 1e-4) * GRID_MM}       # noqa: E731
        return lambda x, y: not any(sites.is_via_blocked(*cell(a, b)) for a in near(x) for b in near(y)) and (allowed is None or allowed(x, y))

    def free(self, net_id, room, off_pads):
        """[(x, y)] of the grid in the shape ROOM where a via of NET_ID `may_stand`"""
        import numpy as np
        import shapely
        may = self.may_stand(net_id, off_pads)
        steps = lambda a, b: np.arange(round(a / GRID_MM), round(b / GRID_MM) + 1) * GRID_MM      # noqa: E731
        x0, y0, x1, y1 = room.bounds
        xs, ys = (v[shapely.contains_xy(room, *g)] for g in [np.meshgrid(steps(x0, x1), steps(y0, y1))] for v in g)
        return [(float(x), float(y)) for x, y in zip(xs, ys) if may(x, y)]

    def poured(self, net_id, layers):
        """what KiCad fills on LAYERS of the pours of NET_ID, where anything of the net stands on it; empty without KiCad"""
        from shapely.geometry import MultiPoint, Polygon
        from shapely.ops import unary_union
        from fix_kicad_drc_settings import connection_width_floor
        from geometry_utils import via_on_layer
        from paste_apertures import pad_on_copper_side
        from pour_guard import PourSplitCheck, fill_islands
        name, out = self.pcb.nets[net_id].name, []
        fills, source, _why = fill_islands(self.pcb, {(name, l): [] for l in layers})
        if source != 'zone_outlines':
            for (_n, l), polys in fills.items():
                stands = MultiPoint([(v.x, v.y) for v in self.pcb.vias if v.net_id == net_id and via_on_layer(v, l)]
                                    + [(p.global_x, p.global_y) for p in self.pcb.pads_by_net.get(net_id, ()) if pad_on_copper_side(p, l)])
                out += [g for g in (Polygon(p).buffer(0) for p in polys if len(p) > 2) if g.intersects(stands)]
            if self.pours is None:
                c = self.config
                self.pours = PourSplitCheck(self.pcb, lambda n, l: c.layer_clearance(l, c.obstacle_clearance(n)), web=connection_width_floor(self.pcb))
        return unary_union(out)

    def leaves_whole(self, net_id, layer, x, y):
        """may a via stand here for the other nets' pours on the layers but LAYER? One that may is there for the next"""
        from kicad_parser import Segment
        dots = [Segment(x, y, x, y, self.size, l, net_id) for l in self.config.layers if l != layer]
        if any(self.pours.squeezed(net_id, d.layer, self.size, [], [d]) for d in dots):
            return False
        for d in dots:
            self.pours.commit(net_id, [], [d])
        return True

    def lay(self, net_id, x, y):
        from kicad_parser import Via
        self.pcb.vias.append(Via(x=x, y=y, size=self.size, drill=self.drill, layers=['F.Cu', 'B.Cu'], net_id=net_id, free=True))
        return self.pcb.vias[-1]


def wanted(pcb, size, drill, hole_to_hole):
    """[(net id, the layer the pad lies on, the copper of the pad or its panes, its name, the places its vias belong at)] of the pads of nets with a pour on another layer: a
    grid in the middle of each (route_planes.array_sites)"""
    from shapely.ops import unary_union
    import converters
    from geometry_utils import pad_copper_shape, shape_geom
    from kicad_parser import pour_zones
    from list_nets import net_roles
    from paste_apertures import pad_on_copper_side
    from plane_resistance import OZ_TO_METERS, stackup_copper_oz
    from power_drop import DEFAULT_VIA_PLATING_MM, via_barrel_area_mm2
    from route_planes import array_sites
    pours, copper, out = {}, pcb.board_info.copper_layers, []
    for z in pour_zones(pcb.zones):
        pours.setdefault(z.net_id, set()).add(z.layer)
    face = lambda p: next((l for l in (copper[0], copper[-1]) if pad_on_copper_side(p, l)), None)      # noqa: E731

    def ask(net_id, layer, pads, name, most=None):
        if pours.get(net_id, set()) - {layer}:
            its = unary_union([shape_geom(*pad_copper_shape(p)) for p in pads])
            (x0, y0, x1, y1), hull = its.bounds, its.convex_hull.buffer(-size / 2)
            sites = array_sites((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0 - size, y1 - y0 - size, size, drill, hole_to_hole, most=most)
            # (a corner of the grid may lie a hair outside a pad with round corners: the via goes to the nearest place that is on it)
            out.append((net_id, layer, its, name, [q for q in sites if hull.distance(Point(q)) <= 2 * GRID_MM]))
    from shapely.geometry import Point
    hot = {}
    for p in converters.hot_pads(pcb, 0.0):
        if not p.drill and face(p):
            hot.setdefault((p.component_ref, str(p.pad_number), p.net_id, face(p)), []).append(p)
    for (ref, number, net_id, layer), pads in sorted(hot.items()):
        ask(net_id, layer, pads, f'{ref}.{number}')
    supplies, barrel = {n for n, (role, _why) in net_roles(pcb).items() if role == 'supply'}, via_barrel_area_mm2(drill, DEFAULT_VIA_PLATING_MM)
    for ref, fp in sorted(pcb.footprints.items()):
        for p in fp.pads:
            layer = None if p.drill or not p.net_id or max(p.size_x, p.size_y) < LARGE_MM or p.net_name not in supplies else face(p)
            if layer and (ref, str(p.pad_number), p.net_id, layer) not in hot:
                section = max(p.size_x, p.size_y) * stackup_copper_oz(pcb, layer) * OZ_TO_METERS * 1e3
                ask(p.net_id, layer, [p], f'{ref}.{p.pad_number}', min(MOST, math.ceil(section / barrel)))
    return out


def more_vias(path, size, drill):
    """Vias of SIZE and DRILL laid in the pads of the board file PATH that need more than they have (the module's text): [{'pad', 'net', 'had', 'laid', 'of'}]"""
    import numpy as np
    import shapely
    from shapely.geometry import Point
    from fab_notes import apply_stamps_in_memory, via_protection_stamps
    from kicad_parser import parse_kicad_pcb, pour_zones
    from kicad_writer import add_tracks_and_vias_to_pcb
    from list_nets import net_clearance_map_by_id
    from routing_utils import GRID_TIE_EPS
    pcb = parse_kicad_pcb(path)
    places = ViaPlaces(pcb, path, size, drill, board_edge(path), net_clearance_map_by_id(path, {i: n.name for i, n in pcb.nets.items() if n.name}))
    apart, said, laid, drilled = max(2 * size, drill + places.config.hole_to_hole_clearance), [], [], {}
    for fp in pcb.footprints.values():
        for p in fp.pads:
            if p.drill and p.net_id:
                drilled.setdefault(p.net_id, []).append((p.global_x, p.global_y))
    off = lambda pts, q: np.hypot(*(np.asarray(pts).reshape(-1, 2) - q).T)                             # noqa: E731
    for net_id, layer, copper, name, sites in wanted(pcb, size, drill, places.config.hole_to_hole_clearance):
        near = copper.buffer(apart)
        there = [q for q in [(v.x, v.y) for v in pcb.vias if v.net_id == net_id] + drilled.get(net_id, []) if near.contains(Point(q))]
        had, room, n = sum(copper.contains(Point(q)) for q in there), copper.buffer(-size / 2), 0
        if had >= len(sites) or room.is_empty:
            continue
        free = np.array(places.free(net_id, room, -1.0)).reshape(-1, 2)
        if len(free):
            poured = places.poured(net_id, {z.layer for z in pour_zones(pcb.zones) if z.net_id == net_id} - {layer}).buffer(-size / 2)
            free = free[shapely.contains_xy(poured, *free.T)]

        def fill(sites, may=lambda x, y: True):
            """[(x, y)] of the vias to lay: each as near its place in SITES as it can stand, those in the middle first"""
            out, middle = [], np.mean(sites, axis=0)
            for site in sorted(sites, key=lambda q: (round(math.dist(q, middle), 3), q[1], q[0])):
                far = off(free, site)
                for k in np.argsort(far, kind='stable') if had + len(out) < len(sites) else ():
                    if far[k] > apart / 2:
                        break
                    x, y = map(float, free[k])
                    if off(there + out, (x, y)).min(initial=math.inf) >= apart - GRID_TIE_EPS and may(x, y):
                        out.append((x, y))
                        break
            return out
        # (a grid through the via that stands nearest to its middle, where the pad has room for one and it holds as many)
        inside = [q for q in there if copper.contains(Point(q))]
        if inside:
            v = min(inside, key=lambda q: math.dist(q, np.mean(sites, axis=0)))
            q = min(sites, key=lambda q: math.dist(q, v))
            moved = [(x + v[0] - q[0], y + v[1] - q[1]) for x, y in sites]
            if all(room.buffer(1e-6).covers(Point(q)) for q in moved) and len(fill(moved)) >= len(fill(sites)):
                sites = moved
        for x, y in fill(sites, lambda x, y: places.leaves_whole(net_id, layer, x, y)):
            laid.append(places.lay(net_id, x, y))
            n += 1
        said.append({'pad': name, 'net': pcb.nets[net_id].name, 'had': had, 'laid': n, 'of': len(sites)})
    if laid:
        stamps, _record = via_protection_stamps(laid, [], pcb)
        apply_stamps_in_memory(stamps)
        add_tracks_and_vias_to_pcb(path, path, tracks=[], vias=[{
            'x': v.x, 'y': v.y, 'size': v.size, 'drill': v.drill, 'net_id': v.net_id, 'layers': v.layers, 'via_type': v.via_type, 'free': True,
            'tenting_attrs': v.tenting_attrs} for v in laid])
    return said
