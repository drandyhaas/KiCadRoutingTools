"""A patch of copper on each switch node of a finished board, as short and as wide as the pads it joins.

    python3 py_router/switch_patches.py IN.kicad_pcb OUT.kicad_pcb [--at-least MM]

The net between a converter and its coil carries the converter's whole current, in pulses, and its name says nothing of
it: a chain lays it as a signal, a tenth of a millimetre wide, where a designer draws a patch. It is also the noisiest
copper of the board, so the patch is no larger than its pads ask for.

WHICH: the nets the board proves to be a converter's (placement.emc_roles.power_switch_nodes, which has the signs that keep
a radio's coils out). Not one with a pour of its own or copper drawn for it, nor one with copper that is locked or held.

THE PATCH, on the one face where the coil and the chip (or the transistor) both have pads, with no via: the convex hull of
each part's pads of the net, and of the two nearest of two parts, along the least tree that joins the parts that carry the
current. It lies above every other pour, with the clearance and the least width of the board's largest, and gives way to
the other nets' copper as any pour does; it stays out of what the ground poured last stays out of (pour_last.KeepOff).

One is laid only where what the other nets leave of it joins the coil and the chip by --at-least, the width the finishing
step gives a power track at best, and by more than the tracks there do already. Any other node keeps its tracks, which
that step then widens.

OUT is the board with the patches, everything else of it as it was; none: OUT is IN. The last line, JSON_SUMMARY, holds
{"patches": [{"net", "layer", "mm2", "neck_mm", "was_mm"}], "left": {net: why}}.
"""
import json
import math
import os
import sys

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: Pads of one part this near one another (mm) are one side of a patch
SIDE_MM = 1.0
#: A neck is looked for up to this width, and told to this step (mm)
WIDEST_MM, STEP_MM = 3.0, 0.05


def _sides(shapes):
    """SHAPES in groups, each of those no more than SIDE_MM from another of it"""
    left, out = list(shapes), []
    while left:
        group = [left.pop(0)]
        for g in group:                                     # (it grows while it is read)
            near = [s for s in left if s.distance(g) <= SIDE_MM]
            group += near
            left = [s for s in left if not any(s is n for n in near)]
        out.append(group)
    return out


def outline(sides):
    """The hulls of SIDES, groups of pad shapes, joined by the hull of the two nearest along the least tree"""
    from shapely.ops import unary_union
    hulls = [unary_union(g).convex_hull for g in sides]
    have, rest, out = [0], set(range(1, len(hulls))), list(hulls)
    while rest:
        _d, a, b = min((hulls[a].distance(hulls[b]), a, b) for a in have for b in rest)
        out.append(unary_union([hulls[a], hulls[b]]).convex_hull)
        have.append(b)
        rest.discard(b)
    return unary_union(out).buffer(0)


def neck(ground, one, other):
    """The widest track (mm, in steps of STEP_MM) that GROUND, a shape, has room for from the shapes ONE to the shapes
    OTHER; 0.0 where it joins them nowhere"""
    def joins(w):
        left = ground.buffer(-w / 2, join_style=2)
        pieces = [p.buffer(w / 2 + 0.01, join_style=2) for p in getattr(left, 'geoms', [left]) if not p.is_empty]
        return any(any(p.intersects(s) for s in one) and any(p.intersects(s) for s in other) for p in pieces)
    lo, hi = 0, int(round(WIDEST_MM / STEP_MM))
    while lo < hi:
        mid = (lo + hi + 1) // 2
        lo, hi = (mid, hi) if joins(mid * STEP_MM) else (lo, mid - 1)
    return round(lo * STEP_MM, 2)


def width_now(pcb, net_id, one, other):
    """The narrowest track on the widest way the board's tracks have from the pads ONE to the pads OTHER of the net; 0.0
    where they do not join them"""
    from shapely.geometry import LineString, Point, box
    from geometry_utils import via_on_layer
    copper = pcb.board_info.copper_layers
    tracks = [(s.width, {s.layer}, LineString([(s.start_x, s.start_y), (s.end_x + 1e-6, s.end_y)]).buffer(s.width / 2))
              for s in pcb.segments if s.net_id == net_id and not s.graphic]
    fixed = [(math.inf, {l for l in copper if via_on_layer(v, l)}, Point(v.x, v.y).buffer(v.size / 2)) for v in pcb.vias if v.net_id == net_id]
    pads = [(math.inf, {l for l in copper if l in p.layers or '*.Cu' in p.layers},
             box(p.global_x - p.size_x / 2, p.global_y - p.size_y / 2, p.global_x + p.size_x / 2, p.global_y + p.size_y / 2))
            for p in pcb.pads_by_net.get(net_id, ()) if p.pad_type != 'np_thru_hole']
    mine = [p for p in pcb.pads_by_net.get(net_id, ()) if p.pad_type != 'np_thru_hole']
    items, up = pads + fixed + sorted(tracks, key=lambda t: -t[0]), []

    def root(i):
        while up[i] != i:
            i = up[i]
        return i
    a, b = ([i for i, p in enumerate(mine) if any(p is q for q in side)] for side in (one, other))
    for i, (w, layers, shape) in enumerate(items):
        up.append(i)
        for j in range(i):
            if items[j][1] & layers and items[j][2].intersects(shape):
                up[root(j)] = root(i)
        if i >= len(pads) + len(fixed) and {root(k) for k in a} & {root(k) for k in b}:
            return w
    return 0.0


def _others(pcb, layer, net_id, window, clearance, classes):
    """[shape] of what a pour of NET_ID keeps free on LAYER round the other nets' copper and the holes near WINDOW"""
    from shapely.geometry import LineString, Point, Polygon
    from geometry_utils import via_on_layer
    from kicad_parser import pad_drill_capsule
    from paste_apertures import pad_on_copper_side
    from route_planes import _pad_copper_shape, _shape_geom
    own = classes.get(net_id, 0.0)
    gap = lambda n, more=0.0: max(clearance, own, classes.get(n, 0.0), more or 0.0)          # noqa: E731
    left, low, right, high = window.bounds
    out = []

    def far(ax, ay, bx, by, d):
        return min(ax, bx) - d > right or max(ax, bx) + d < left or min(ay, by) - d > high or max(ay, by) + d < low

    def take(shape, d):
        if shape.distance(window) <= d:
            out.append(shape.buffer(d))
    for fp in pcb.footprints.values():
        for p in fp.pads:
            if p.pad_type == 'np_thru_hole':
                (x1, y1), (x2, y2), r = pad_drill_capsule(p)
                if r > 0:
                    take(LineString([(x1, y1), (x2 + 1e-6, y2)]).buffer(r), gap(0))
            elif p.net_id != net_id and pad_on_copper_side(p, layer):
                take(_shape_geom(*_pad_copper_shape(p)), gap(p.net_id, getattr(p, 'local_clearance', 0.0)))
    for v in pcb.vias:
        if v.net_id != net_id and via_on_layer(v, layer) and not far(v.x, v.y, v.x, v.y, v.size / 2 + gap(v.net_id)):
            take(Point(v.x, v.y).buffer(v.size / 2), gap(v.net_id))
    for s in pcb.segments:
        if s.layer == layer and s.net_id != net_id and (s.graphic or not far(s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2 + gap(s.net_id))):
            take(LineString([(s.start_x, s.start_y), (s.end_x + 1e-6, s.end_y)]).buffer(max(s.width, 0.02) / 2), gap(s.net_id))
            if s.graphic and s.graphic_ring and len(s.graphic_ring) > 2:
                take(Polygon(s.graphic_ring).buffer(0), gap(s.net_id))
    return out


def patches(pcb, board, at_least):
    """([Zone], [{"net", "layer", "mm2", "neck_mm", "was_mm"} of each], {net: why it has none}); BOARD: the file, for what
    its project declares"""
    from shapely.geometry import Polygon, box
    from shapely.ops import unary_union
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from fix_kicad_drc_settings import fab_edge_floor, read_project_edge_clearance
    from kicad_parser import Zone, is_immutable_copper, pour_zones
    from list_nets import net_clearance_map_by_id
    from paste_apertures import pad_on_copper_side
    from placement.emc_roles import power_switch_nodes
    from pour_last import KeepOff, like_the_largest
    from route_planes import _pad_copper_shape, _shape_geom
    nodes = power_switch_nodes(pcb)
    bounds = pcb.board_info.board_bounds
    if not nodes or not bounds:
        return [], [], {}
    ids = {n.name: i for i, n in pcb.nets.items()}
    clearance, width, _like = like_the_largest(pcb)
    edge = max(read_project_edge_clearance(board) or 0.0, fab_edge_floor(board))
    outlines = [Polygon(r).buffer(0) for r in pcb.board_info.board_outlines or () if len(r) > 2]
    inside = unary_union(outlines) if outlines else box(*bounds)
    inside = inside.difference(unary_union([Polygon(c).buffer(0) for c in pcb.board_info.board_cutouts or () if len(c) > 2])).buffer(-edge)
    keep_off, classes = KeepOff(pcb, edge, board), net_clearance_map_by_id(board, {i: n.name for i, n in pcb.nets.items() if n.name})
    poured = {z.net_id for z in pour_zones(pcb.zones)} | {s.net_id for s in pcb.segments if s.graphic}
    held = {c.net_id for c in [*pcb.segments, *pcb.vias] if is_immutable_copper(c)}
    faces = (pcb.board_info.copper_layers[0], pcb.board_info.copper_layers[-1])
    top = max((z.priority or 0 for z in pour_zones(pcb.zones)), default=0)
    zones, said, left, laid = [], [], {}, []
    shape = lambda p: _shape_geom(*_pad_copper_shape(p))                                     # noqa: E731
    todo = []
    for node in nodes:
        name, net_id = node['net'], ids[node['net']]
        if net_id in poured or net_id in held:
            left[name] = 'it has a pour or drawn copper of its own' if net_id in poured else 'some of its copper is locked or held'
            continue
        pads = {r: [p for p in pcb.footprints[r].pads if p.net_id == net_id and p.pad_type != 'np_thru_hole'] for r in node['parts']}
        layer = next((l for l in faces if all(any(pad_on_copper_side(p, l) for p in pads[r]) for r in (node['part'], node['inductor']))), None)
        if layer is None:
            left[name] = 'the coil and the chip stand on different faces'
            continue
        here = {r: [p for p in ps if pad_on_copper_side(p, layer)] for r, ps in pads.items()}
        if any(p.zone_connection in ('none', 'thermal') for r in (node['part'], node['inductor']) for p in here[r]):
            left[name] = 'a pad of it asks for no pour, or for spokes'
            continue
        todo.append((outline([g for ps in here.values() if ps for g in _sides([shape(p) for p in ps])]), name, net_id, layer, here, node))
    for whole, name, net_id, layer, here, node in sorted(todo, key=lambda t: (t[0].area, t[1])):
        chip, coil = here[node['part']], here[node['inductor']]
        keep, off, beside = keep_off.on(layer, net_id, clearance)
        rules = [Polygon(k['polygon'], k.get('holes') or None).buffer(0) for k in pcb.board_info.keepouts
                 if not k.get('copper_pour_allowed', True) and layer in k['layers']]
        field = whole.intersection(inside).difference(unary_union(off + beside + rules))
        ends = [shape(p) for p in chip], [shape(p) for p in coil]
        piece = next((p for p in getattr(field, 'geoms', [field]) if all(any(p.intersects(s) for s in e) for e in ends)), None)
        wide = 0.0 if piece is None else neck(piece.difference(unary_union(
            _others(pcb, layer, net_id, piece, keep, classes) + [z.buffer(keep) for l, z in laid if l == layer])), *ends)
        was = width_now(pcb, net_id, chip, coil)
        if wide < at_least - 1e-6 or wide <= was + 1e-6:
            left[name] = (f'the other nets leave it {wide:g} mm between the coil and the chip' if wide < at_least - 1e-6
                          else f'its tracks are {was:g} mm wide already')
            continue
        laid.append((layer, piece))
        zones.append(Zone(net_id=net_id, net_name=name, layer=layer, polygon=[(round(x, 4), round(y, 4)) for x, y in list(piece.exterior.coords)[:-1]],
                          holes=[[(round(x, 4), round(y, 4)) for x, y in list(r.coords)[:-1]] for r in piece.interiors],
                          clearance=round(keep, 4), min_thickness=width, priority=0))
        said.append({'net': name, 'layer': layer, 'mm2': round(piece.area, 1), 'neck_mm': wide, 'was_mm': round(was, 3)})
    # (each above the ones laid after it, which were asked with it there)
    for i, z in enumerate(zones):
        z.priority = top + len(zones) - i
    return zones, said, left


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    from copy_board import copy_siblings
    from kicad_parser import parse_kicad_pcb, pcb_uses_name_nets
    from kicad_writer import generate_zone_sexpr
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--at-least', type=float, default=0.3, help='lay a patch only where it is this wide at its neck, in mm (default: 0.3, a power track\'s width)')
    args = p.parse_args()
    pcb = parse_kicad_pcb(args.input)
    zones, said, left = patches(pcb, args.input, args.at_least)
    with open(args.input, encoding='utf-8') as f:
        text = f.read()
    if zones:
        add = ''.join('\n' + generate_zone_sexpr(z.net_id, z.net_name, z.layer, z.polygon, clearance=z.clearance, min_thickness=z.min_thickness,
                                                 use_net_name=pcb_uses_name_nets(pcb), priority=z.priority, holes=z.holes) for z in zones)
        end = text.rstrip().rindex(')')
        text = text[:end].rstrip() + add + '\n' + text[end:]
    with open(args.output, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    if os.path.abspath(args.output) != os.path.abspath(args.input):
        copy_siblings(args.input, args.output)
    for s in said:
        print(f"  {s['net']}: a patch of {s['mm2']:g} mm2 on {s['layer']}, {s['was_mm']:g} -> {s['neck_mm']:g} mm at its neck")
    for name, why in left.items():
        print(f'  {name}: left in tracks, {why}')
    print('JSON_SUMMARY: ' + json.dumps({'patches': said, 'left': left}), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
