"""Patches of copper on both sides of a converter's coil, on a finished board, as short and as wide as the pads they join.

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

THE COIL'S OTHER SIDE, the converter's output (a boost's input), gets one too: the coil's pad and the pads of its net on that
face, each no farther than LINK_MM from another of them -- the capacitors that take the coil's ripple, the filter behind it --
joined in the same way. (Designers pour half of these outputs, with all of those pads in the pour, and lay nearly all others
wide; a supply behind a ferrite bead they pour one time in four: none is laid there.) A pad the other nets part from the coil
is left out of it, and none is laid that would join the coil to nothing.

OUT is the board with the patches, everything else of it as it was; none: OUT is IN. The last line, JSON_SUMMARY, holds
{"patches": [{"net", "layer", "mm2", "neck_mm", "was_mm"}], "outputs": [{"net", "coil", "layer", "mm2", "pads", "of", "vias"}],
"left": {net: why}}.
"""
import json
import math
import os
import sys

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: Pads of one part this near one another (mm) are one side of a patch
SIDE_MM = 1.0
#: Pads this near one another (mm) stand at one output
LINK_MM = 2.0
#: A part of this many round pads and more is a ball array: its balls have ways of their own
BALLS = 60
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


def output_pads(pcb, coil, net_id, layer, shape):
    """[pad] of NET_ID on LAYER at the reference COIL's pad of it: that one, and each within LINK_MM of one of them"""
    from paste_apertures import pad_on_copper_side
    balls = {r for r, fp in pcb.footprints.items() if sum(p.shape == 'circle' and not p.drill for p in fp.pads) >= BALLS}
    rest = [(p, shape(p)) for p in pcb.pads_by_net.get(net_id, ())
            if p.pad_type != 'np_thru_hole' and pad_on_copper_side(p, layer) and p.component_ref not in balls]
    out = [t for t in rest if t[0].component_ref == coil]
    rest = [t for t in rest if t[0].component_ref != coil]
    for _p, at in out:                                      # (it grows while it is read)
        near = [t for t in rest if t[1].distance(at) <= LINK_MM]
        out += near
        rest = [t for t in rest if not any(t is n for n in near)]
    return [p for p, _s in out]


class _Patches:
    """The patches laid on one board, each asked with those before it there. BOARD: the file, for what its project
    declares"""

    def __init__(self, pcb, board):
        from shapely.geometry import Polygon, box
        from shapely.ops import unary_union
        from fix_kicad_drc_settings import fab_edge_floor, read_project_edge_clearance
        from list_nets import net_clearance_map_by_id
        from pour_last import KeepOff, like_the_largest
        info = pcb.board_info
        self.pcb, self.zones, self.laid = pcb, [], []
        self.clearance, self.width, _like = like_the_largest(pcb)
        edge = max(read_project_edge_clearance(board) or 0.0, fab_edge_floor(board))
        outlines = [Polygon(r).buffer(0) for r in info.board_outlines or () if len(r) > 2]
        inside = unary_union(outlines) if outlines else box(*info.board_bounds)
        self.inside = inside.difference(unary_union([Polygon(c).buffer(0) for c in info.board_cutouts or () if len(c) > 2])).buffer(-edge)
        self.keep_off = KeepOff(pcb, edge, board)
        self.classes = net_clearance_map_by_id(board, {i: n.name for i, n in pcb.nets.items() if n.name})

    def room(self, whole, net_id, layer, ends):
        """(the piece of WHOLE a pour of NET_ID may be drawn on on LAYER that touches one of each group of shapes in ENDS,
        what the other nets' copper leaves of it, the clearance it keeps); (None, ..) where there is no such piece"""
        from shapely.geometry import Polygon
        from shapely.ops import unary_union
        keep, off, beside = self.keep_off.on(layer, net_id, self.clearance)
        rules = [Polygon(k['polygon'], k.get('holes') or None).buffer(0) for k in self.pcb.board_info.keepouts
                 if not k.get('copper_pour_allowed', True) and layer in k['layers']]
        field = whole.intersection(self.inside).difference(unary_union(off + beside + rules))
        piece = next((p for p in getattr(field, 'geoms', [field]) if all(any(p.intersects(s) for s in e) for e in ends)), None)
        if piece is None:
            return None, None, keep
        return piece, piece.difference(unary_union(_others(self.pcb, layer, net_id, piece, keep, self.classes)
                                                   + [z.buffer(keep) for l, z in self.laid if l == layer])), keep

    def lay(self, piece, net_id, layer, keep):
        from kicad_parser import Zone
        ring = lambda r: [(round(x, 4), round(y, 4)) for x, y in list(r.coords)[:-1]]        # noqa: E731
        self.laid.append((layer, piece))
        self.zones.append(Zone(net_id=net_id, net_name=self.pcb.nets[net_id].name, layer=layer, polygon=ring(piece.exterior),
                               holes=[ring(r) for r in piece.interiors], clearance=round(keep, 4), min_thickness=self.width, priority=0))


def patches(pcb, board, at_least):
    """([Zone], what is said of them as the module's JSON_SUMMARY has it); BOARD: the file, for what its project declares"""
    from shapely.geometry import Point
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from kicad_parser import is_immutable_copper, pour_zones
    from list_nets import power_name_kind
    from paste_apertures import pad_on_copper_side
    from placement.emc_roles import power_switch_nodes
    from route_planes import _pad_copper_shape, _shape_geom
    said = {'patches': [], 'outputs': [], 'left': {}}
    nodes = power_switch_nodes(pcb)
    if not nodes or not pcb.board_info.board_bounds:
        return [], said
    ids, left = {n.name: i for i, n in pcb.nets.items()}, said['left']
    pours = [z for z in pour_zones(pcb.zones) if z.net_id]
    drawn = {(s.net_id, s.layer) for s in pcb.segments if s.graphic}
    held = {c.net_id for c in [*pcb.segments, *pcb.vias] if is_immutable_copper(c)}
    faces = (pcb.board_info.copper_layers[0], pcb.board_info.copper_layers[-1])
    shape = lambda p: _shape_geom(*_pad_copper_shape(p))                                     # noqa: E731
    shapes = lambda pads: [shape(p) for p in pads]                                           # noqa: E731
    hulls = lambda parts: outline([g for ps in parts if ps for g in _sides(shapes(ps))])     # noqa: E731
    plain = lambda pads: not any(p.zone_connection in ('none', 'thermal') for p in pads)     # noqa: E731
    done, todo = _Patches(pcb, board), []
    for node in nodes:
        name, net_id = node['net'], ids[node['net']]
        if any(z.net_id == net_id for z in pours) or any(n == net_id for n, _l in drawn) or net_id in held:
            left[name] = 'some of its copper is locked or held' if net_id in held else 'it has a pour or drawn copper of its own'
            continue
        pads = {r: [p for p in pcb.footprints[r].pads if p.net_id == net_id and p.pad_type != 'np_thru_hole'] for r in node['parts']}
        layer = next((l for l in faces if all(any(pad_on_copper_side(p, l) for p in pads[r]) for r in (node['part'], node['inductor']))), None)
        if layer is None:
            left[name] = 'the coil and the chip stand on different faces'
            continue
        here = {r: [p for p in ps if pad_on_copper_side(p, layer)] for r, ps in pads.items()}
        if not plain(here[node['part']] + here[node['inductor']]):
            left[name] = 'a pad of it asks for no pour, or for spokes'
            continue
        todo.append((hulls(here.values()), name, net_id, layer, here[node['part']], here[node['inductor']]))
    for whole, name, net_id, layer, chip, coil in sorted(todo, key=lambda t: (t[0].area, t[1])):
        ends = shapes(chip), shapes(coil)
        piece, ground, keep = done.room(whole, net_id, layer, ends)
        wide = 0.0 if piece is None else neck(ground, *ends)
        was = width_now(pcb, net_id, chip, coil)
        if wide < at_least - 1e-6 or wide <= was + 1e-6:
            left[name] = (f'the other nets leave it {wide:g} mm between the coil and the chip' if wide < at_least - 1e-6
                          else f'its tracks are {was:g} mm wide already')
            continue
        done.lay(piece, net_id, layer, keep)
        said['patches'].append({'net': name, 'layer': layer, 'mm2': round(piece.area, 1), 'neck_mm': wide, 'was_mm': round(was, 3)})
    # (each after every node: the node is the shorter and the noisier of the two)
    at_nodes, todo = {ids[n['net']] for n in nodes}, {}
    for node in nodes:
        for far in pcb.footprints[node['inductor']].pads:
            net_id = far.net_id
            layer = next((l for l in faces if pad_on_copper_side(far, l)), None)
            if net_id in at_nodes or not net_id or layer is None or far.pad_type == 'np_thru_hole' or net_id in held or power_name_kind(pcb.nets[net_id].name) == 'gnd' \
                    or (net_id, layer) in drawn or any(z.net_id == net_id and z.layer == layer for z in pours):
                continue
            pads = [p for p in output_pads(pcb, node['inductor'], net_id, layer, shape) if plain([p])]
            if len({p.component_ref for p in pads}) > 1 and any(p.component_ref == node['inductor'] for p in pads):
                todo[net_id, layer, node['inductor']] = pads
    for (net_id, layer, coil), pads in sorted(todo.items(), key=lambda t: (sum(p.size_x * p.size_y for p in t[1]), t[0])):
        of, own = len(pads), shapes(p for p in pads if p.component_ref == coil)
        while len({p.component_ref for p in pads}) > 1:
            by = {}
            for p in pads:
                by.setdefault(p.component_ref, []).append(p)
            piece, ground, keep = done.room(hulls(by.values()), net_id, layer, (own,))
            on = [p for p in pads if piece is not None and (p.component_ref == coil or neck(ground, own, [shape(p)]) >= at_least - 1e-6)]
            if len(on) == len(pads):
                done.lay(piece, net_id, layer, keep)
                said['outputs'].append({'net': pcb.nets[net_id].name, 'coil': coil, 'layer': layer, 'mm2': round(piece.area, 1), 'pads': len(on), 'of': of,
                                        'vias': sum(v.net_id == net_id and piece.contains(Point(v.x, v.y)) for v in pcb.vias)})
                break
            pads = on
        else:
            left[f'{pcb.nets[net_id].name} at {coil}'] = 'the other nets part the coil from every other pad'
    # (each above the ones laid after it, which were asked with it there)
    top = max((z.priority or 0 for z in pours), default=0)
    for i, z in enumerate(done.zones):
        z.priority = top + len(done.zones) - i
    return done.zones, said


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
    zones, said = patches(pcb, args.input, args.at_least)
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
    for s in said['patches']:
        print(f"  {s['net']}: a patch of {s['mm2']:g} mm2 on {s['layer']}, {s['was_mm']:g} -> {s['neck_mm']:g} mm at its neck")
    for s in said['outputs']:
        print(f"  {s['net']}: a patch of {s['mm2']:g} mm2 on {s['layer']} from {s['coil']} to {s['pads'] - 1} of {s['of'] - 1} pad(s) by it, {s['vias']} via(s) in it")
    for name, why in said['left'].items():
        print(f'  {name}: left in tracks, {why}')
    print('JSON_SUMMARY: ' + json.dumps(said), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
