"""Patches of copper at a converter's input and on both sides of its coil, on a finished board.

As short and as wide as the pads they join.

    python3 py_router/switch_patches.py IN.kicad_pcb OUT.kicad_pcb [--at-least MM] [--via-size MM --via-drill MM]

The net between a converter and its coil carries the converter's whole current, in pulses, and its name says nothing of
it: a chain lays it as a signal, a tenth of a millimetre wide, where a designer draws a patch. It is also the noisiest
copper of the board, so the patch is no larger than its pads ask for.

WHICH: the nets on record as a converter's, else those the board proves to be such (converters.nodes; the signs that keep a
radio's coils out: placement.emc_roles.power_switch_nodes). Not one with a pour of its own or copper drawn for it, nor one with copper that is locked or held; only
the line by which a chip senses the net (a `sense:` group, sense_branch) may be there, and the patch goes round it.

THE PATCH, on the one face where the coil and the chip (or the transistor) both have pads, with no via: the convex hull of
each part's pads of the net, and of the two nearest of two parts, along the least tree that joins the parts that carry the
current. It lies above every other pour, with the clearance and the least width of the board's largest, and gives way to
the other nets' copper as any pour does; it stays out of what the ground poured last stays out of (pour_last.KeepOff).

One is laid only where what the other nets leave of it joins the coil and the chip by --at-least, the width the finishing
step gives a power track at best, and by more than the tracks there do already. Where another part's pad stands between the two
(the bootstrap capacitor, a ground pad of the chip) it goes round that by the shortest way, as wide as the wider of the pads and
no longer than the tracks that join them now. Any other node keeps its tracks, which that step then widens.

THE COIL'S OTHER SIDE, the converter's output (a boost's input), gets one too: the coil's pad and the pads of its net on that
face, each no farther than LINK_MM from another of them -- the capacitors that take the coil's ripple, the filter behind it --
joined in the same way, all of it one plain hull where no other net's pad stands in that. (Designers pour half of these
outputs, with all of those pads in the pour, and lay nearly all others wide; a supply behind a ferrite bead they pour one time
in four: none is laid there.) A pad the other nets part from the coil is left out of it, and none is laid that would join the
coil to nothing.

THE INPUT gets one as well: the supply pin with the shortest loop from the switching pads over it to a capacitor to ground, the
chip's pads of the net beside it, that capacitor, and what else of the net stands by them, joined as at the output. The
capacitor gives the converter its current in pulses, and what of the loop is long or thin rings. (On 58 boards designers had
joined 9 of 10 such pins to their capacitor on that face, half of them 0.3 mm wide and more, nearly all of those by a pour.)
No vias of its own: the pulses are the capacitor's.

SO DOES THE OTHER PAD THE PULSES PASS: a converter that steps up takes its current smoothly and gives it on in pulses, through the diode
on its node or by a pin of its own, and of two transistors the upper one takes the input's. From that pad to the nearest
capacitor to ground the patch is the same, told among the inputs by the part whose pad it is. (On 33 boards that way had
6.7 mOhm in the middle without it, on their designers' 1.9.)

WHERE ANOTHER NET IS POURED ON THAT FACE its pour gives way to the patch. One that would part a pad of that net from the
rest of it (check_connected, on the fill model) is left out, and the others stay.

ITS VIAS, with --via-size: where the output's net has a pour on another layer, the current goes on through a via, and a route
step gives each pad one, whatever the pad carries. The patch gets one for each PAD_PER_VIA_MM2 of the pads it joins, up to
MOST_VIAS (the middle of what designers give theirs, who give large pads no more), those already by its pads counted and taken
in, and grows by the vias it takes: each beside the pad with the most of its copper to a via, joined to it as wide as the via.
They stand where the router would put a via of the net, a web of any plane they pass left between two of them; none is laid
that would part another net's pour from a pad of its own, or leave one on a thread of it (pour_guard, on KiCad's fill of the
board: without a KiCad, no vias). A coil with no other pad by it gets its vias alone.

OUT is the board with the patches, everything else of it as it was; none: OUT is IN. The last line, JSON_SUMMARY, holds
{"patches": [{"net", "layer", "mm2", "neck_mm", "was_mm"}], "inputs": [{"net", "chip", "layer", "mm2", "pads", "of"}],
"outputs": [{"net", "coil", "layer", "mm2", "pads", "of", "vias", "laid"}], "left": {net: why}}.
"""
import json
import math
import os
import re
import sys

from finish_rules import CLEARANCE_HELP, board_edge
from pad_vias import GRID_MM, InPours
from progress_stages import a_run, line_callback, ticking

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: Pads of one part this near one another (mm) are one side of a patch
SIDE_MM = 1.0
#: Pads this near one another (mm) stand at one output, or at one input
LINK_MM = 2.0
#: A capacitor farther than this (mm) from a pin is not the one at its input
REACH_MM = 4.0
#: A part of this many round pads and more is a ball array: its balls have ways of their own
BALLS = 60
#: A neck is looked for up to this width, and told to this step (mm)
WIDEST_MM, STEP_MM = 3.0, 0.05
#: A patch gets a via into the net's other pours for each of these mm2 of the pads it joins, and no more than so many
PAD_PER_VIA_MM2, MOST_VIAS = 1.0, 8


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


def across(shapes):
    """How wide (mm) SHAPES, the pads of one part, stand together: the shorter side of the least box round them"""
    import numpy as np
    from shapely.ops import unary_union
    with np.errstate(all='ignore'):                         # (shapely divides by the height of a side that lies level, and says so)
        x, y = unary_union(shapes).minimum_rotated_rectangle.exterior.coords.xy
    return min(math.hypot(x[1] - x[0], y[1] - y[0]), math.hypot(x[2] - x[1], y[2] - y[1]))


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


def _others(pcb, layer, net_id, window, clearance, classes, pads):
    """[shape] of what a pour of NET_ID keeps free on LAYER round the other nets' copper and the holes near WINDOW. PADS [(pad, its copper)]: those on
    LAYER that may be near"""
    from shapely.geometry import LineString, Point, Polygon
    from geometry_utils import via_on_layer
    from kicad_parser import pad_drill_capsule
    from mask_openings import pad_asks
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
    for p, shape in pads:
        if p.net_id != net_id and p.pad_type != 'np_thru_hole':
            take(shape, gap(p.net_id, pad_asks(p, layer)))
    for v in pcb.vias:
        if v.net_id != net_id and via_on_layer(v, layer) and not far(v.x, v.y, v.x, v.y, v.size / 2 + gap(v.net_id)):
            take(Point(v.x, v.y).buffer(v.size / 2), gap(v.net_id))
    for s in pcb.segments:
        if s.layer == layer and s.net_id != net_id and (s.graphic or not far(s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2 + gap(s.net_id))):
            take(LineString([(s.start_x, s.start_y), (s.end_x + 1e-6, s.end_y)]).buffer(max(s.width, 0.02) / 2), gap(s.net_id))
            if s.graphic and s.graphic_ring and len(s.graphic_ring) > 2:
                take(Polygon(s.graphic_ring).buffer(0), gap(s.net_id))
    return out


def _linked(pcb, start, net_id, layer, shape):
    """The pads START of NET_ID on LAYER and each other part's within LINK_MM of one of them, but those of a ball array"""
    from paste_apertures import pad_on_copper_side
    balls = {r for r, fp in pcb.footprints.items() if sum(p.shape == 'circle' and not p.drill for p in fp.pads) >= BALLS}
    out, parts = [(p, shape(p)) for p in start], {p.component_ref for p in start}
    rest = [(p, shape(p)) for p in pcb.pads_by_net.get(net_id, ()) if p.pad_type != 'np_thru_hole'
            and pad_on_copper_side(p, layer) and p.component_ref not in balls and p.component_ref not in parts]
    for _p, at in out:                                      # (it grows while it is read)
        near = [t for t in rest if t[1].distance(at) <= LINK_MM]
        out += near
        rest = [t for t in rest if not any(t is n for n in near)]
    return [p for p, _s in out]


def output_pads(pcb, coil, net_id, layer, shape):
    """[pad] of NET_ID on LAYER at the reference COIL's pad of it: that one, and each within LINK_MM of one of them"""
    from paste_apertures import pad_on_copper_side
    return _linked(pcb, [p for p in pcb.footprints[coil].pads if p.net_id == net_id and p.pad_type != 'np_thru_hole'
                         and pad_on_copper_side(p, layer)], net_id, layer, shape)


def input_pads(pcb, nodes, shape):
    """[(net id, face, chip, [its pins], the pad of their capacitor)] where the converters of NODES (power_switch_nodes)
    take their current, each once: the shortest loop from a node's switching pads over a supply pin of the chip to a
    capacitor to ground on that face, no more than REACH_MM from the pin; with the pin the chip's pads of the net beside it.
    A supply pin is one by placement.grouping's reading, but none of a net the chip makes itself (its coils', or a pin typed
    an output) nor of one that joins it to capacitors alone"""
    from list_nets import board_grounds
    from paste_apertures import pad_on_copper_side
    from placement.grouping import decap_view
    from placement.groups import is_decoupling_cap
    grounds = board_grounds(pcb)
    ground = {i for i, n in pcb.nets.items() if n.name in grounds}
    caps = [p for ref, fp in sorted(pcb.footprints.items()) if nodes and is_decoupling_cap(fp, ref)
            and any(p.net_id in ground for p in fp.pads) for p in fp.pads if p.net_id not in ground]
    ids, supplies, makes, out = {n.name: i for i, n in pcb.nets.items()}, decap_view(pcb).supply_pins() if caps else {}, {}, {}
    for node in nodes:
        makes.setdefault(node['part'], set()).update(
            {ids[node['net']], *(p.net_id for p in pcb.footprints[node['inductor']].pads if p.net_id not in ground)})
    for node in nodes:
        chip, pads, loops = node['part'], pcb.footprints[node['part']].pads, []
        named = {(n, num) for n, at in supplies.items() if n not in makes[chip]
                 and {q.component_ref for q in pcb.pads_by_net[n]} - {chip, *(q.component_ref for q in caps)} for ref, num in at if ref == chip}
        at_node = [shape(p) for p in pads if p.net_id == ids[node['net']]]
        for i, p in enumerate(pads):
            if (p.net_id, str(p.pad_number)) not in named or 'out' in (p.pintype or '') or p.pad_type == 'np_thru_hole' or not at_node:
                continue
            here = shape(p)
            for k, q in enumerate(caps):
                far = here.distance(shape(q)) if q.net_id == p.net_id else math.inf
                face = next((l for l in (pcb.board_info.copper_layers[0], pcb.board_info.copper_layers[-1])
                             if far <= REACH_MM and pad_on_copper_side(p, l) and pad_on_copper_side(q, l)), None)
                if face:
                    loops.append((round(min(here.distance(s) for s in at_node) + far, 3), i, k, face))
        if loops:
            _d, i, k, face = min(loops)
            mine = [p for p in pads if p.net_id == pads[i].net_id and p.pad_type != 'np_thru_hole' and pad_on_copper_side(p, face)]
            beside = next(g for g in _sides([shape(p) for p in mine]) if any(s.equals(shape(pads[i])) for s in g))
            pins = [p for p in mine if any(s.equals(shape(p)) for s in beside)]
            out.setdefault((pads[i].net_id, face, chip, k, tuple(id(p) for p in pins)), (pads[i].net_id, face, chip, pins, caps[k]))
    return list(out.values())


def pulse_pads(pcb, nodes, shape):
    """The same rows where a converter of NODES gives its current on in pulses, each once: one that steps up, or makes a negative
    voltage, feeds its output only while its switch is open; one of two transistors takes its input's by the upper. What stands
    on the node beside the coil and has no more than three nets (a diode, a transistor, a converter of three pins) has its other
    end there, and else the chip, by a pin called OUT; from it to the nearest capacitor to ground on that face, no more than
    REACH_MM away. Never a net that a coil of the chip leads to: behind the coil the current is smooth, and the pin there senses it"""
    from list_nets import board_grounds
    from paste_apertures import pad_on_copper_side
    from placement.emc_roles import pin_function_name
    from placement.groups import is_decoupling_cap
    grounds, ids, caps, smooth, out = board_grounds(pcb), {n.name: i for i, n in pcb.nets.items()}, {}, {}, {}
    ground = {i for i, n in pcb.nets.items() if n.name in grounds}
    for ref, fp in sorted(pcb.footprints.items()):
        if nodes and is_decoupling_cap(fp, ref) and any(p.net_id in ground for p in fp.pads):
            for p in fp.pads:
                caps.setdefault(p.net_id, []).append(p)
    for node in nodes:
        smooth.setdefault(node['part'], {0, *ground, *(ids[n['net']] for n in nodes)}).update(p.net_id for p in pcb.footprints[node['inductor']].pads)
    for node in nodes:
        chip, few, rows = node['part'], lambda ref: len({p.net_id for p in pcb.footprints[ref].pads if p.net_id}) <= 3, []    # noqa: E731
        for ref in [*(r for r in node['parts'] if r != node['inductor'] and few(r)), chip]:
            for p in pcb.footprints[ref].pads if not (ref == chip and rows) else ():
                if p.net_id in smooth[chip] or p.net_id not in caps or p.pad_type == 'np_thru_hole' \
                        or not (few(ref) or re.match(r'P?V?OUT\d*$', pin_function_name(p) or '')):
                    continue
                for face in (pcb.board_info.copper_layers[0], pcb.board_info.copper_layers[-1]):
                    far = min(((round(shape(p).distance(shape(q)), 3), k) for k, q in enumerate(caps[p.net_id])
                               if q.component_ref != ref and pad_on_copper_side(p, face) and pad_on_copper_side(q, face)), default=None)
                    if far and far[0] <= REACH_MM:
                        rows.append((far[0], p.net_id, face, ref, far[1]))
        for _d, net_id, face, ref, k in sorted(rows)[:1]:
            pins = [p for p in pcb.footprints[ref].pads if p.net_id == net_id and p.pad_type != 'np_thru_hole' and pad_on_copper_side(p, face)]
            out.setdefault((net_id, face, ref), (net_id, face, ref, pins, caps[net_id][k]))
    return list(out.values())


class _Patches:
    """The patches laid on one board, each asked with those before it there. BOARD: the file, for what its project
    declares"""

    def __init__(self, pcb, board):
        from shapely.geometry import Polygon, box
        from shapely.ops import unary_union
        from list_nets import net_clearance_map_by_id
        from pour_last import KeepOff, like_the_largest
        info = pcb.board_info
        self.pcb, self.laid = pcb, []                       # [[net, layer, the patch, the clearance it keeps]]
        self.clearance, self.width, _like = like_the_largest(pcb)
        edge = board_edge(board)
        outlines = [Polygon(r).buffer(0) for r in info.board_outlines or () if len(r) > 2]
        inside = unary_union(outlines) if outlines else box(*info.board_bounds)
        self.inside = inside.difference(unary_union([Polygon(c).buffer(0) for c in info.board_cutouts or () if len(c) > 2])).buffer(-edge)
        self.edge, self.keep_off = edge, KeepOff(pcb, edge, board)
        self.classes = net_clearance_map_by_id(board, {i: n.name for i, n in pcb.nets.items() if n.name})
        self.pads, self.kept, self.pieces = {}, {}, {}      # (what does not change from one patch to the next: near, keeps, lay)

    def near(self, layer, window, keep):
        """[(pad, its copper)] of the pads on LAYER that a pour in WINDOW with the clearance KEEP may come near"""
        import shapely
        from geometry_utils import pad_copper_shape, shape_geom
        from mask_openings import pad_asks
        from paste_apertures import pad_on_copper_side
        if layer not in self.pads:
            its = [(p, shape_geom(*pad_copper_shape(p))) for fp in self.pcb.footprints.values() for p in fp.pads if pad_on_copper_side(p, layer)]
            far = max([0.0, *self.classes.values(), *(pad_asks(p, layer) or 0.0 for p, _s in its)])
            self.pads[layer] = its, shapely.STRtree([s for _p, s in its]), far
        its, tree, far = self.pads[layer]
        return [its[i] for i in sorted(tree.query(window.buffer(max(far, keep))))]

    def keeps(self, net_id, layer):
        """what the ground laid last keeps out of (KeepOff.on), for a patch of NET_ID on LAYER"""
        key = net_id, layer, len(self.pcb.vias)
        if key not in self.kept:
            self.kept[key] = self.keep_off.on(layer, net_id, self.clearance)
        return self.kept[key]

    def room(self, whole, net_id, layer, ends):
        """(the piece of WHOLE a pour of NET_ID may be drawn on on LAYER that touches one of each group of shapes in ENDS,
        what the other nets' copper leaves of it, the clearance it keeps); (None, ..) where there is no such piece"""
        from sense_branch import pour_cut
        from shapely.geometry import Polygon
        from shapely.ops import unary_union
        keep, off, beside = self.keeps(net_id, layer)
        line = pour_cut(self.pcb, net_id, layer, keep)      # (the one a chip senses this net by: the fill would flood over it)
        rules = [Polygon(k['polygon'], k.get('holes') or None).buffer(0) for k in self.pcb.board_info.keepouts
                 if not k.get('copper_pour_allowed', True) and layer in k['layers']]
        field = whole.intersection(self.inside).difference(unary_union(off + beside + rules + ([line] if line is not None else [])))
        piece = next((p for p in getattr(field, 'geoms', [field]) if all(any(p.intersects(s) for s in e) for e in ends)), None)
        if piece is None:
            return None, None, keep
        return piece, piece.difference(unary_union(_others(self.pcb, layer, net_id, piece, keep, self.classes, self.near(layer, piece, keep))
                                                   + [z.buffer(keep) for n, l, z, _c in self.laid if l == layer and n != net_id])), keep

    def round_the_others(self, sides, net_id, layer, at_least, longest):
        """The hulls of SIDES, groups of pad shapes of NET_ID on LAYER, joined along the least tree as `outline` joins them, but two that
        a pad or a track of another net parts by the shortest way round what stands there that is AT_LEAST wide, no longer than LONGEST: as wide along it as
        the wider of the two, for the fill to cut back to what the others leave"""
        from shapely.geometry import LineString
        from shapely.ops import unary_union
        from net_keepouts import way_round
        hulls = [unary_union(g).convex_hull for g in sides]
        have, rest, out = [0], set(range(1, len(hulls))), list(hulls)
        while rest:
            far, a, b = min((hulls[a].distance(hulls[b]), a, b) for a in have for b in rest)
            have.append(b)
            rest.discard(b)
            ends, straight = (sides[a], sides[b]), unary_union([hulls[a], hulls[b]]).convex_hull
            piece, ground, _keep = self.room(straight, net_id, layer, ends)
            if piece is not None and neck(ground, *ends) >= at_least - 1e-6:
                out.append(straight)
                continue
            field = straight.buffer(max(0.0, longest - far) / 2)                    # (a line no longer than that leaves it nowhere)
            piece, ground, _keep = self.room(field, net_id, layer, ends)
            if piece is None:
                continue
            shut = field.difference(ground).buffer(0.005).simplify(0.005)
            ways = [(p, w, q) for p in sides[a] for q in sides[b] for w in [way_round(p, q, [shut], at_least / 2, field)] if w is not None and w.length <= longest]
            if ways:
                # (from middle to middle and flat there: past the pads it would only be more of the board's noisiest copper)
                p, line, q = min(ways, key=lambda t: t[1].length)
                line = LineString([p.centroid, *line.coords, q.centroid])
                out.append(line.buffer(max(across(sides[a]), across(sides[b]), at_least) / 2, cap_style=2, join_style=3))
        return unary_union(out).buffer(0)

    def zones(self, above):
        """[Zone] of the patches, all over the fill priority ABOVE: each over the ones laid after it, which were asked with it
        there"""
        from kicad_parser import Zone
        ring = lambda r: [(round(x, 4), round(y, 4)) for x, y in list(r.coords)[:-1]]        # noqa: E731
        return [Zone(net_id=n, net_name=self.pcb.nets[n].name, layer=layer, polygon=ring(piece.exterior), holes=[ring(r) for r in piece.interiors],
                     clearance=round(keep, 4), min_thickness=self.width, priority=above + len(self.laid) - i)
                for i, (n, layer, piece, keep) in enumerate(self.laid)]


class _Vias(InPours):
    """Vias from a patch into the pours its net has on other layers (the module's text)"""

    @classmethod
    def on(cls, done, board, size, drill):
        """for the patches DONE of the board in the file BOARD"""
        its = cls.of_board(done.pcb, board, size, drill, GRID_MM)
        its.done, its.laid = done, []
        return its

    def beside(self, net_id, layer, pads):
        """([outline] that takes in the vias beside PADS, the shapes one patch of NET_ID on LAYER joins; how many of them are
        laid now): each at the pad with the most of its copper to a via, on the side nearest the middle of the patch"""
        from shapely.geometry import LineString, Point
        from shapely.ops import nearest_points, unary_union
        from kicad_parser import pour_zones
        layers = {z.layer for z in pour_zones(self.pcb.zones) if z.net_id == net_id}       # (none on LAYER: no patch then)
        done, size, out = self.done, self.size, []
        pitch = size + 2 * max(done.clearance, self.config.clearance, done.classes.get(net_id, 0.0)) + done.width
        whole = unary_union(pads)
        block, ground, _keep = done.room(whole.buffer(LINK_MM + size), net_id, layer, (pads,)) if layers else (None, None, None)
        if block is None:
            return out, 0
        ground, has = ground.buffer(0.001), [0] * len(pads)

        def take(x, y, r):
            """a via of radius R at the pad nearest to it, where the way there is as wide as it is: (that pad, the outline)"""
            at = Point(x, y)
            k = min(range(len(pads)), key=lambda i: at.distance(pads[i]))
            way = LineString([(x, y), nearest_points(pads[k], at)[0]]).buffer(r, cap_style=2) if at.distance(pads[k]) > 0.01 else at
            return (k, unary_union([at.buffer(r + done.width), pads[k]]).convex_hull) if ground.covers(way) else None
        mine = [v for v in self.pcb.vias if v.net_id == net_id]
        for v in mine:
            got = take(v.x, v.y, v.size / 2) if whole.distance(Point(v.x, v.y)) <= LINK_MM else None
            if got:
                has[got[0]] += 1
                out.append(got[1])
        want = min(round(sum(s.area for s in pads) / PAD_PER_VIA_MM2), MOST_VIAS) - len(out)
        room = whole.buffer(pitch).intersection(ground.buffer(-size / 2))
        if want <= 0 or room.is_empty:
            return out, 0
        free = self.free(net_id, room, self.off_pads)
        poured = self.poured(net_id, layers).buffer(-size / 2) if free else room
        at_pad, middle = [[] for _p in pads], whole.envelope.centroid
        for x, y in free:
            at = Point(x, y)
            if poured.covers(at):
                d, k = min((at.distance(p), i) for i, p in enumerate(pads))
                at_pad[k].append((round(d / GRID_MM), round(at.distance(middle), 3), y, x))
        at_pad, vias, laid = [sorted(q, reverse=True) for q in at_pad], [(v.x, v.y) for v in mine], 0
        while laid < want and any(at_pad):
            k = max((i for i, q in enumerate(at_pad) if q), key=lambda i: pads[i].area / (has[i] + 1))
            _d, _m, y, x = at_pad[k].pop()
            if min((math.hypot(x - a, y - b) for a, b in vias), default=pitch) < pitch - 1e-6:
                continue
            got = take(x, y, size / 2)
            if got and self.leaves_whole(net_id, x, y, [l for l in self.config.layers if l != layer]):
                has[k] += 1
                laid += 1
                out.append(got[1])
                vias.append((x, y))
                self.laid.append(self.lay(net_id, x, y))
        return out, laid


def _pieces(pcb, more, nets):
    """{net id: how many pieces the pads of each of NETS are in} with the pours MORE on the board"""
    from dataclasses import replace
    from check_connected import check_net_connectivity
    with_them = replace(pcb, zones=[*pcb.zones, *more])
    return {n: len(set(check_net_connectivity(
        n, [s for s in pcb.segments if s.net_id == n], [v for v in pcb.vias if v.net_id == n], pcb.pads_by_net.get(n, []),
        [z for z in pcb.zones if z.net_id == n], pcb_data=with_them)['pad_components'].values())) for n in nets}


def lay(pcb, done, pours, above, *rows):
    """The patches ROWS laid on DONE, over the fill priority ABOVE of POURS: [] -- or none of them, where they would part a pad of another net from its
    pour on that face: the names of those nets"""
    from shapely.geometry import Polygon
    shapes, was = [(z, Polygon(z.polygon).buffer(0)) for z in pours], done.pieces
    beside = {z.net_id for z, shape in shapes if any(z.layer == row[1] and z.net_id != row[0] and shape.intersects(row[2]) for row in rows)}
    was.update(_pieces(pcb, done.zones(above), beside - set(was)))
    done.laid += rows
    now = _pieces(pcb, done.zones(above), beside)
    parts = sorted(pcb.nets[n].name for n in beside if now[n] > was[n])
    if parts:
        del done.laid[-len(rows):]
    else:
        was.update(now)
    return parts


def _leave_out_what_parts(pcb, done, pours, above, rows, vias):
    """The patches of DONE that part a pad of another net from its pour on their face, taken out again with their vias.
    ROWS [(a patch, the list and the entry that tell of it, the name to say it by, its vias)]"""
    laid, done.laid, done.pieces, left = done.laid, [], {}, {}
    for row in laid:
        parts = lay(pcb, done, pours, above, row)
        if parts:
            done.pieces = {}
            _row, told, entry, name, its = next(r for r in rows if r[0] is row)
            told.remove(entry)
            left[name] = f"a patch would part a pad of {', '.join(parts)} from its pour"
            pcb.vias[:] = [v for v in pcb.vias if not any(v is w for w in its)]
            vias[:] = [v for v in vias if not any(v is w for w in its)]
    return left


@a_run
def patches(pcb, board, at_least, via=None, progress_callback=None):
    """([Zone], [Via], what is said of them as the module's JSON_SUMMARY has it); BOARD: the file, for what its project
    declares; VIA: (size, drill) of the vias from an output's patch into the net's other pours, None: none is laid"""
    from shapely.geometry import Point
    from shapely.ops import unary_union
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from kicad_parser import pour_zones
    from list_nets import board_grounds
    from paste_apertures import pad_on_copper_side
    from geometry_utils import pad_copper_shape, shape_geom
    from sense_branch import held_elsewhere
    import converters
    said = {'patches': [], 'inputs': [], 'outputs': [], 'left': {}}
    if progress_callback:
        progress_callback(0, 0, 'Patches at the switching supplies...')
    nodes = converters.nodes(pcb)
    if not nodes or not pcb.board_info.board_bounds:
        return [], [], said
    ids, left = {n.name: i for i, n in pcb.nets.items()}, said['left']
    grounds = board_grounds(pcb)
    pours = [z for z in pour_zones(pcb.zones) if z.net_id]
    drawn = {(s.net_id, s.layer) for s in pcb.segments if s.graphic}
    held = held_elsewhere(pcb)
    faces = (pcb.board_info.copper_layers[0], pcb.board_info.copper_layers[-1])
    shape = lambda p: shape_geom(*pad_copper_shape(p))                                     # noqa: E731
    shapes = lambda pads: [shape(p) for p in pads]                                           # noqa: E731
    hulls = lambda parts: outline([g for ps in parts if ps for g in _sides(shapes(ps))])     # noqa: E731
    plain = lambda pads: not any(p.zone_connection in ('none', 'thermal') or p.sense for p in pads)     # noqa: E731  (a pin that senses hangs on its own line)
    done, todo, rows = _Patches(pcb, board), [], []
    vias = _Vias.on(done, board, *via) if via else None
    for node in ticking(nodes):
        name, net_id = node['net'], ids[node['net']]
        if any(z.net_id == net_id for z in pours) or any(n == net_id for n, _l in drawn) or net_id in held:
            left[name] = 'some of its copper is locked or held' if net_id in held else 'it has a pour or drawn copper of its own'
            continue
        pads = {r: [p for p in pcb.footprints[r].pads if p.net_id == net_id and p.pad_type != 'np_thru_hole' and not p.sense] for r in node['parts']}
        layer = next((l for l in faces if all(any(pad_on_copper_side(p, l) for p in pads[r]) for r in (node['part'], node['inductor']))), None)
        if layer is None:
            left[name] = 'the coil and the chip stand on different faces'
            continue
        here = {r: [p for p in ps if pad_on_copper_side(p, layer)] for r, ps in pads.items()}
        if not plain(here[node['part']] + here[node['inductor']]):
            left[name] = 'a pad of it asks for no pour, or for spokes'
            continue
        todo.append((hulls(here.values()), name, net_id, layer, here[node['part']], here[node['inductor']], [g for ps in here.values() if ps for g in _sides(shapes(ps))]))
    for whole, name, net_id, layer, chip, coil, sides in sorted(todo, key=lambda t: (t[0].area, t[1])):
        ends = shapes(chip), shapes(coil)
        piece, ground, keep = done.room(whole, net_id, layer, ends)
        wide = 0.0 if piece is None else neck(ground, *ends)
        was = width_now(pcb, net_id, chip, coil)
        if wide < at_least - 1e-6:
            # (another part's pad between the two, or a track: round it, no longer than the tracks that join them now)
            runs = sum(math.hypot(s.start_x - s.end_x, s.start_y - s.end_y) for s in pcb.segments if s.net_id == net_id)
            bent = done.round_the_others(sides, net_id, layer, at_least, runs)
            piece, ground, keep = done.room(bent, net_id, layer, ends)
            wide = 0.0 if piece is None else neck(ground, *ends)
        if wide < at_least - 1e-6 or wide <= was + 1e-6:
            left[name] = (f'the other nets leave it {wide:g} mm between the coil and the chip' if wide < at_least - 1e-6
                          else f'its tracks are {was:g} mm wide already')
            continue
        done.laid.append([net_id, layer, piece, keep])
        said['patches'].append({'net': name, 'layer': layer, 'mm2': round(piece.area, 1), 'neck_mm': wide, 'was_mm': round(was, 3)})
        rows.append((done.laid[-1], said['patches'], said['patches'][-1], name, []))
    # (each after every node, which is the shorter and the noisier, and the inputs before the outputs)
    at_nodes, todo = {ids[n['net']] for n in nodes}, {}
    bare = lambda net_id, layer: not (net_id in held or (net_id, layer) in drawn or any(z.net_id == net_id and z.layer == layer for z in pours))  # noqa: E731
    for net_id, layer, chip, pins, cap in converters.inputs(pcb, nodes):
        if bare(net_id, layer) and plain([*pins, cap]):
            todo[0, net_id, layer, chip, str(pins[0].pad_number)] = pins, [p for p in _linked(pcb, [*pins, cap], net_id, layer, shape) if plain([p])]
    for node in ticking(nodes):
        for far in pcb.footprints[node['inductor']].pads:
            net_id = far.net_id
            layer = next((l for l in faces if pad_on_copper_side(far, l)), None)
            if net_id in at_nodes or not net_id or layer is None or far.pad_type == 'np_thru_hole' or pcb.nets[net_id].name in grounds \
                    or not bare(net_id, layer):
                continue
            pads = [p for p in output_pads(pcb, node['inductor'], net_id, layer, shape) if plain([p])]
            if any(p.component_ref == node['inductor'] for p in pads):
                todo[1, net_id, layer, node['inductor'], ''] = [p for p in pads if p.component_ref == node['inductor']], pads
    behind = []
    for (far, net_id, layer, part, _pin), (ends, pads) in ticking(sorted(todo.items(), key=lambda t: (t[0][0], sum(p.size_x * p.size_y for p in t[1][1]), t[0]))):
        of, own = len(pads), shapes(ends)
        while True:
            by = {}
            for p in pads:
                by.setdefault(p.component_ref, []).append(p)
            if len(by) < 2:
                behind.append((far, net_id, layer, part, own, pads, of, None))
                break
            piece, ground, keep = done.room(hulls(by.values()), net_id, layer, (own,))
            on = [p for p in pads if piece is not None and (any(p is q for q in ends) or neck(ground, own, [shape(p)]) >= at_least - 1e-6)]
            if len(on) == len(pads):
                done.laid.append([net_id, layer, piece, keep])
                behind.append((far, net_id, layer, part, own, pads, of, done.laid[-1]))
                break
            pads = on
    # (every patch is there before one grows by its vias)
    for far, net_id, layer, part, own, pads, of, row in behind:
        name, at = pcb.nets[net_id].name, f'{pcb.nets[net_id].name} at {part}'
        more, laid = vias.beside(net_id, layer, shapes(pads)) if far and vias and pads else ([], 0)
        if row is None and not laid:
            if of > len(own):
                left[at] = f"the other nets part the {'coil' if far else 'chip'} from every other pad"
            continue
        if row is None:
            row = [net_id, layer, own[0], 0.0]
            done.laid.append(row)
        # (one plain block, unless another net's pad stands in it: this copper is quiet, more of it is better)
        others = [shape(p) for fp in pcb.footprints.values() for p in fp.pads if p.net_id != net_id and p.pad_type != 'np_thru_hole' and pad_on_copper_side(p, layer)]
        whole = row[2]
        for g in ([], more):
            whole = unary_union([whole, *g])
            whole = whole if any(whole.convex_hull.intersects(o) for o in others) else whole.convex_hull
        row[2], _ground, row[3] = done.room(whole, net_id, layer, (own,))
        told = said['outputs' if far else 'inputs']
        told.append({'net': name, 'coil' if far else 'chip': part, 'layer': layer, 'mm2': round(row[2].area, 1), 'pads': len(pads), 'of': of})
        if far:
            told[-1].update(laid=laid, vias=sum(v.net_id == net_id and row[2].contains(Point(v.x, v.y)) for v in pcb.vias) - laid)
        rows.append((row, told, told[-1], at, vias.laid[-laid:] if laid else []))
    above, new = max((z.priority or 0 for z in pours), default=0), vias.laid if vias else []
    left.update(_leave_out_what_parts(pcb, done, pours, above, rows, new))
    return done.zones(above), new, said


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    from copy_board import copy_siblings
    from fab_tiers import keep_board_rules
    from kicad_parser import detect_kicad_version, parse_kicad_pcb, pcb_uses_name_nets
    from kicad_writer import generate_via_sexpr, generate_zone_sexpr, via_net_name
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--at-least', type=float, default=0.3, help='lay a patch only where it is this wide at its neck, in mm (default: 0.3, a power track\'s width)')
    p.add_argument('--via-size', type=float, help="lay vias of this size, in mm, from a patch behind a coil into the pours its net has on other layers (default: none)")
    p.add_argument('--via-drill', type=float, help='their drill, in mm')
    p.add_argument('--clearance', type=float, metavar='MM', help=CLEARANCE_HELP)
    args = p.parse_args()
    if (args.via_size is None) != (args.via_drill is None):
        p.error('--via-size and --via-drill go together')
    if args.clearance:
        keep_board_rules(args.input, args.clearance)
    pcb = parse_kicad_pcb(args.input)
    zones, vias, said = patches(pcb, args.input, args.at_least, args.via_size and (args.via_size, args.via_drill), progress_callback=line_callback())
    with open(args.input, encoding='utf-8') as f:
        text = f.read()
    if zones:
        named, version = pcb_uses_name_nets(pcb), detect_kicad_version(text)
        names = {i: n.name for i, n in pcb.nets.items()} if named else None
        add = ''.join('\n' + generate_via_sexpr(v.x, v.y, v.size, v.drill, v.layers, v.net_id, free=True, net_name=via_net_name(v.net_id, names),
                                                via_type=None, file_version=version) for v in vias)
        add += ''.join('\n' + generate_zone_sexpr(z.net_id, z.net_name, z.layer, z.polygon, clearance=z.clearance, min_thickness=z.min_thickness,
                                                  use_net_name=named, priority=z.priority, holes=z.holes) for z in zones)
        end = text.rstrip().rindex(')')
        text = text[:end].rstrip() + add + '\n' + text[end:]
    with open(args.output, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    if os.path.abspath(args.output) != os.path.abspath(args.input):
        copy_siblings(args.input, args.output)
    for s in said['patches']:
        print(f"  {s['net']}: a patch of {s['mm2']:g} mm2 on {s['layer']}, {s['was_mm']:g} -> {s['neck_mm']:g} mm at its neck")
    for s in said['inputs']:
        print(f"  {s['net']}: a patch of {s['mm2']:g} mm2 on {s['layer']} joining {s['pads']} of {s['of']} pad(s) at the input of {s['chip']}")
    for s in said['outputs']:
        print(f"  {s['net']}: a patch of {s['mm2']:g} mm2 on {s['layer']} joining {s['pads']} of {s['of']} pad(s) at {s['coil']}, {s['vias']} via(s) in it, {s['laid']} added")
    for name, why in said['left'].items():
        print(f'  {name}: left in tracks, {why}')
    print('JSON_SUMMARY: ' + json.dumps(said), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
