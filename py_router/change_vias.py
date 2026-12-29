"""change_vias.py -- A WIDE TRACK CHANGES LAYER THROUGH VIAS THAT BEAR WHAT IT BEARS: the end of the finishing step (route.py --rails-only), once the tracks are as
wide as they get (rail_widths).

A route step lays one via wherever a track changes layer. The barrel of a 0.25 mm hole has the copper of 0.6 mm of track, so where a line of 2 mm goes through it, that via is
the place that gets hot. (It is heat alone: the one via costs a millivolt or two at one ampere.)

HOW MANY. As many as together bear what the narrower of its two sides bears, track and barrel by the table the drop report rates them with (power_drop: IPC-2152); a quarter of a
barrel short is let pass (SHORT): two where a track of 1.3 mm goes through holes of 0.25 mm, three from 2.5 mm on. That is the designers' line. Of 16,800 places on 625 boards where
a supply or the output of a power stage changes layer, those whose track bears no more than a barrel and a quarter have one via in nine of ten cases; about one and a half barrels,
half of them; and from one and three quarters on not one of 49 relies on a single via. A pour of the net, on the other layer, is the wider side of the two.

WHERE. Beside the via that stands there, and that one stays: in a row along the track, else across it, else at 45 degrees, a clearance between their rings as the router stands
two of a net. Where the net's wide copper leads there on both layers nothing else is needed; where on one alone, a short track goes along on the other, as wide as the one it
carries on or as there is room for. The router's
own map says where a via may stand (pad_vias.ViaPlaces), the finishing step how wide a track may be there (rail_widths.Room), and neither may part another net's pour or squeeze it to
a thread (pour_guard). Where there is no room there are fewer, and the run says so."""
import math

from progress_stages import ticking

SHORT = 0.25        # of a barrel: what may be missing of the vias a track asks for


def _barrels(board, track, via):
    """how many barrels of VIA bear what TRACK bears"""
    from plane_resistance import OZ_TO_METERS, calculate_max_current_ipc2152, stackup_copper_oz
    from power_drop import DEFAULT_VIA_PLATING_MM, via_barrel_area_mm2
    barrel = via_barrel_area_mm2(via.drill, DEFAULT_VIA_PLATING_MM) / (OZ_TO_METERS * 1e3)
    return calculate_max_current_ipc2152(track.width, stackup_copper_oz(board, track.layer)) / calculate_max_current_ipc2152(barrel, 1.0)


def lay(board, config, net_ids, board_file, skip=None, via_hole=None):
    """THE VIAS THE WIDE TRACKS OF `net_ids` LACK where they change layer, laid on `board` (a view): (the vias, the short tracks to them,
    {net: [{'at', 'layers', 'had', 'has', 'of'}]}, a row for each place that lacked one). `skip(track)`: no way of the current;
    `via_hole` as rail_widths.widen_rails has it; `board_file`: the file whose project and rules hold"""
    import shapely
    from shapely.geometry import LineString, Polygon
    from shapely.ops import unary_union
    from fix_kicad_drc_settings import connection_width_floor
    from geometry_utils import point_to_segment_distance, via_copper_layers
    from kicad_parser import Segment, Via, is_immutable_copper, pad_is_plated_through, pour_zones
    from pad_vias import GRID_MM, ViaPlaces
    from pour_guard import PourSplitCheck
    from pour_last import before
    from rail_widths import Room, _finer
    from routing_config import own_net_hole_spacing
    from routing_utils import GRID_TIE_EPS
    layers = list(board.board_info.copper_layers or ())
    poured, places, vias, tails, rows = {}, {}, [], [], {}
    for z in pour_zones(before(board.zones)):
        poured.setdefault(z.net_id, {}).setdefault(z.layer, []).append(Polygon(z.polygon).buffer(0))
    room = guard = None

    for nid in ticking(sorted(net_ids, key=lambda n: board.nets[n].name)):
        stand = sorted((v for v in board.vias if v.net_id == nid and v.drill and (v.via_type or 'through') == 'through'), key=lambda v: (v.x, v.y))
        own = {}
        for s in board.segments:
            if s.net_id == nid and not getattr(s, 'graphic', False) and not (skip is not None and skip(s)):
                own.setdefault(s.layer, []).append(s)
        holes = [(p.global_x, p.global_y) for p in board.pads_by_net.get(nid) or () if pad_is_plated_through(p)]
        filled, may = {}, {}
        for v in ticking(stand):
            if is_immutable_copper(v):
                continue
            # THE CURRENT GOES FROM ONE OF ITS LAYERS TO ANOTHER: by the narrower of the two widest tracks that meet in it, or from the widest into a pour
            here = {}
            for L in via_copper_layers(v, layers):
                on = [s for s in own.get(L, ()) if point_to_segment_distance(v.x, v.y, s.start_x, s.start_y, s.end_x, s.end_y) <= s.width / 2 + GRID_TIE_EPS]
                if on:
                    here[L] = max(on, key=lambda s: s.width)
            asks = {L: _barrels(board, s, v) for L, s in here.items()}
            if not asks or max(asks.values()) < 2 - SHORT:
                continue
            apart = max(v.size + config.clearance, v.drill + own_net_hole_spacing(config))
            kind = (v.size, v.drill)
            if kind not in places:
                places[kind] = ViaPlaces(board, board_file, *kind, config.board_edge_clearance, config.net_clearances, config)
            for L, outlines in poured.get(nid, {}).items():
                if L not in filled:
                    filled[L] = places[kind].poured(nid, {L}).intersection(unary_union(outlines))
                if shapely.contains_xy(filled[L], v.x, v.y):
                    asks[L] = math.inf
            two = sorted(asks, key=lambda L: (-asks[L], layers.index(L)))[:2]
            # (from pour to pour is a matter of the pours)
            many = int(asks[two[-1]] + SHORT) if len(two) > 1 and asks[two[-1]] < math.inf else 0
            if many < 2:
                continue
            # (the net's copper round the via on those layers, as wide as a via at least)
            reach = many * apart
            copper = {L: unary_union([LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(s.width / 2) for s in own.get(L, ())
                                      if s.width >= v.size - GRID_TIE_EPS and point_to_segment_distance(v.x, v.y, s.start_x, s.start_y, s.end_x, s.end_y) <= reach + s.width]
                                     + ([filled[L]] if L in filled else [])) for L in two}
            way = lambda x, y: LineString([(v.x, v.y), (x, y)]).buffer(v.drill / 2 - GRID_TIE_EPS)                                            # noqa: E731
            leads = lambda x, y: [L for L in two if copper[L].covers(way(x, y))]                                                              # noqa: E731
            near = lambda q: 0 < math.dist(q, (v.x, v.y)) <= 2 * reach                                                                        # noqa: E731
            if any(math.dist(q, (v.x, v.y)) <= 2 * reach and len(leads(*q)) == 2 for q in holes):
                continue
            had = 1 + sum(len(leads(u.x, u.y)) == 2 for u in board.vias if u.net_id == nid and near((u.x, u.y)))
            if had >= many:
                continue
            if room is None:
                room = Room(board, config, via_hole)
                guard = PourSplitCheck(board, lambda n, L: config.layer_clearance(L, config.obstacle_clearance(n)), web=connection_width_floor(board))
            room.of(nid)
            if kind not in may:
                may[kind] = places[kind].may_stand(nid, places[kind].off_pads)
            has = had
            # ALONG THE TRACK FIRST, to both sides, then across it, then between; and nothing of the next round before this one
            t = here[two[-1]]
            turn = round(math.atan2(t.end_y - t.start_y, t.end_x - t.start_x) / (math.pi / 4))
            lines = [((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))[(turn + k) % 8] for k in (0, 4, 2, 6, 1, 3, 5, 7)]
            sites = []
            for k, (dx, dy) in enumerate(lines):
                step = GRID_MM * math.hypot(dx, dy)
                for j in range(math.ceil(apart / step), int(reach / step) + 1):
                    x, y = round(v.x + j * dx * GRID_MM, 6), round(v.y + j * dy * GRID_MM, 6)
                    if may[kind](x, y):
                        on = leads(x, y)
                        if on:
                            sites.append((len(on) < 2, int(j * step / apart + 1e-6), k // 2, round(j * step, 6), k, x, y, on))
            for bare, *_order, x, y, on in sorted(sites):
                if has >= many:
                    break
                if any(math.dist((x, y), (u.x, u.y)) < apart - GRID_TIE_EPS for u in board.vias if u.net_id == nid):
                    continue
                more = []
                if bare:
                    L = next(L for L in two if L not in on)
                    if L not in here:
                        continue
                    want, piece = here[L].width, Segment(v.x, v.y, x, y, 0.0, L, nid)
                    piece.width = room.widest(piece, math.inf, want, lambda: [v.size, *(w for w in _finer(want, v.size) if w > v.size)])
                    if not piece.width:
                        continue
                    more = [piece]
                dots = [Segment(x, y, x, y, v.size, L, nid) for L in layers] + more
                if guard.zones and any(guard.squeezed(nid, d.layer, d.width, [], [d]) for d in dots):
                    continue
                for d in dots:
                    guard.commit(nid, [], [d])
                new = Via(x=x, y=y, size=v.size, drill=v.drill, layers=list(v.layers), net_id=nid, via_type=v.via_type)
                vias.append(new)
                tails += more
                board.vias = board.vias + [new]
                board.segments = board.segments + more
                board._foreign_seg_arr_cache = None
                for p in more:
                    own.setdefault(p.layer, []).append(p)
                    copper[p.layer] = copper[p.layer].union(LineString([(p.start_x, p.start_y), (p.end_x, p.end_y)]).buffer(p.width / 2))
                has += 1
            rows.setdefault(board.nets[nid].name, []).append({'at': [round(v.x, 3), round(v.y, 3)], 'layers': sorted(two, key=layers.index), 'had': had, 'has': has, 'of': many})
    return vias, tails, rows
