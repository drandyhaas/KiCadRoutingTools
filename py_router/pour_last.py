"""Ground on every copper layer of a finished board: what the tracks and the other pours leave of it.

    python3 py_router/pour_last.py IN.kicad_pcb OUT.kicad_pcb --net GND

A pour that stands while a board is routed is filled again by every step that asks what it joins; one laid when the last
track is there is filled once. So the planes the routing needs are poured before it, and the ground of all the other
layers here, on the board to ship. Nothing of the board changes but the order of its pours:

- each copper layer with a via or a pad of NET on it, and no pour of NET that covers half the board, gets one the size
  of the board, with the clearance, the least width and the pad connection of NET's largest pour;
- it lies BENEATH every pour the board has: where one stands at fill priority 0, all are raised by one, their order kept;
- it keeps out of the openings of other nets' pads in the solder mask, where copper would ship bare a bridge away from
  the pad (KiCad's solder_mask_bridge), and off milled slots by the board-edge clearance (its copper_edge_clearance).
  An opening that reaches a hair past the clearance raises that for the whole pour; round a wider one, and round a pad
  whose own clearance overrules the pour's, the pour has a cut-out. Under a drawing in the mask ground may lie, unless
  another net's copper lies bare there already;
- it keeps off the tracks of a net with a declared impedance (protected_nets' net_impedance records, which route.py
  --impedance writes): by the coplanar gap they were sized for, else by IMPEDANCE_WIDTHS of their own width, where ground
  beside a track no longer lowers it;
- it stays ANTENNA_CLEAR away, on every layer, from the hull of a printed antenna (printed_antennas): ground beside or
  beneath it detunes it, and no check sees that;
- on an outer layer it stays out of the field of a card edge's contact fingers, from their inner ends to the board's edge, as
  designers' pours do (finger_strips): the edge there is bevelled, which lays copper bare just where the socket's springs pass;
- it ends at the rows of holes the board is to be broken along (break_lines), but for a net with something beyond them: what lies
  across is torn there and stands bare on the broken edge, layer over layer;
- it stays on its own side of the board's barriers (domains): a ground poured under an isolator and up to the other side's pins
  takes away the distance the isolator was bought for. The ground of each other side is poured there the same way; over a side
  that has none, a relay's contacts, the mains, nothing is;
- it leaves alone NET's pads that ask for spokes of their own (a library's thermal relief): between the tracks there is
  seldom room for enough of them (KiCad's starved_thermal), and the pad has its ground already.

Three things that wait for the last track as well come with it: above it a patch of copper round each tab that leads heat out
and lies on another net (tab_patches) and a pour of its own beside a supply's tracks that stayed narrow (rail_pours), and after
it, with --via-size, more vias in the pads that need them (pad_vias).
"""
import json
import os
import re
import sys

from kicad_parser import Zone
from pad_vias import more_vias
from tab_patches import patches
import rail_pours

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: What the pours it lays are called in KiCad's list of zones: whoever opens the board reads what each is for, and `before` knows them by it
GROUND, TAB, BESIDE = 'poured last', 'round a hot tab', 'beside its tracks'

#: The share of its clearance a pour gives up to keep out of the pads' mask openings
MASK_RAISE = 0.1

#: A printed antenna: a part's own copper that reaches this far (mm) from where it starts, and fills this share of its hull
#: at most. (On 400 boards antennas reach 12.7 mm and more from their pads and fill 0.16 to 0.42 of the hull; of the
#: rest nothing reaches past 4.1 mm but touch pads, which fill 0.6, and shield frames, which are ground.)
ANTENNA_REACH, ANTENNA_FILLS = 8.0, 0.5

#: mm between its hull and a pour: designers' ground begins 1 to 2 mm outside it
ANTENNA_CLEAR = 2.0

#: Words of a footprint's name, description or tags that say it is a radio with an antenna of its own (radio_ends)
RADIO = re.compile(r'antenna|wi-?fi|bluetooth|\bble\b|zigbee|\blora(?:wan)?\b|\bpcb ant\b', re.I)

#: How many of its own widths a pour stays from a track whose impedance was declared without a coplanar gap
IMPEDANCE_WIDTHS = 3.0

#: How far (mm) the pour stays from a pad of its own net that asks for spokes: farther than a spoke is long
SPOKE_REACH = 1.0

#: mm the pour stays from a contact finger, sideways the finger beside it: the gaps between two are closed
FINGER_RIM = 0.5

#: mm a pour stays, at least, from what is drawn in the mask with another net's copper in it
MASK_PAD_RIM = 0.05

#: Cut-outs nearer than this (mm) are one: the ground between two balls of an array joins nothing on a finished board
CUTOUT_GAP = 1.0


def raise_pours(content, by):
    """The board's text with the fill priority of every pour raised BY, the order among them as it was. A keep-out has
    none, and a teardrop area keeps its own, above every pour's."""
    out, lines, i = [], content.split('\n'), 0
    while i < len(lines):
        first = lines[i].strip()
        if first != '(zone' and not first.startswith('(zone '):
            out.append(lines[i])
            i += 1
            continue
        block, depth = [lines[i]], lines[i].count('(') - lines[i].count(')')
        while depth > 0 and i + 1 < len(lines):
            i += 1
            block.append(lines[i])
            depth += lines[i].count('(') - lines[i].count(')')
        i += 1
        text = '\n'.join(block)
        head = re.split(r'\((?:polygon|filled_polygon)\b', text, maxsplit=1)[0]
        if '(keepout' not in head and not re.search(r'\(attr\s*\(teardrop[\s)]', head):
            m = re.search(r'\(priority\s+(\d+)\)', head)
            if m:
                text = f"{text[:m.start()]}(priority {int(m.group(1)) + by}){text[m.end():]}"
            else:
                m = re.search(r'\(connect_pads\b', head)
                at = m.start() if m else len(head)
                pad = re.search(r'\s*$', head[:at]).group()
                text = f"{text[:at]}(priority {by}){pad or ' '}{text[at:]}"
        out.append(text)
    return '\n'.join(out)


def _rim(pcb, grown=0.0, to_mask=0.0):
    """mm a pour stays from an opening with another net's copper in it: past what KiCad's check asks, GROWN round the shape
    (mask_artwork.DrawnOpening) and the project's distance from the mask to copper"""
    more = max(to_mask, getattr(pcb.board_info, 'mask_to_copper_clearance', 0.0) or 0.0)
    return max(MASK_PAD_RIM, grown + more + 0.01 if grown + more else 0.0)


def alike_on_one_spot(pcb, layer, net_id, clearance):
    """[(pad, the clearance it asks)]: of the pads of other nets on LAYER that stand on one spot, alike in size, shape and
    net, and ask for different clearances (none of its own: the pour's), the one that asks for the most. KiCad's fill takes
    such pads for one and cuts the pour back by what the first asks; its check asks for each (10.0.6 and 10.0.9). Some
    jumpers are drawn so."""
    from paste_apertures import pad_on_copper_side
    asks, spots = lambda p: getattr(p, 'local_clearance', 0.0) or clearance, {}
    for nid, pads in pcb.pads_by_net.items():
        for p in pads if nid != net_id else ():
            if pad_on_copper_side(p, layer):
                spots.setdefault((nid, p.shape, *(round(v or 0.0, 4) for v in (
                    p.global_x, p.global_y, p.size_x, p.size_y, p.rect_rotation))), []).append(p)
    return [(max(its, key=asks), max(map(asks, its))) for its in spots.values() if len({round(asks(p), 6) for p in its}) > 1]


def mask_needs(pcb, layer, net_id, clearance, to_mask=0.0):
    """(the clearance a pour of NET_ID on the outer LAYER keeps, [(pad, mm its opening reaches past its copper)] of the
    pads it needs a cut-out round), CLEARANCE its own; TO_MASK: the project's solder_mask_to_copper_clearance. Where the
    board leaves its vias open the pour keeps that opening's reach, and it is cut out round pads that KiCad's fill
    would stand too near (alike_on_one_spot). (A pad's
    clearance of its own replaces the pour's in KiCad's fill, whichever is the larger.)"""
    from mask_openings import open_vias
    from paste_apertures import mask_openings
    asked = open_vias(pcb)
    # (vias that lie open on this side: they stand all over the board, and later ones come)
    kept, cut = max(clearance, asked.track) if asked is not None and layer in asked.layers else clearance, []
    for o in mask_openings(pcb):
        need, own = o.margin + to_mask, getattr(o.pad, 'local_clearance', 0.0) or 0.0
        if o.layer[0] + '.Cu' != layer or o.net_id == net_id or need <= (own or clearance) + 1e-6:
            continue
        if not own and need <= clearance * (1.0 + MASK_RAISE) + 1e-6:
            kept = max(kept, need)
        else:
            cut.append((o.pad, need))
    return kept, cut + alike_on_one_spot(pcb, layer, net_id, kept)


def mask_cutouts(opened):
    """[shape] of the cut-outs round the pads OPENED (mask_needs')"""
    from geometry_utils import grow_shape, pad_copper_shape, shape_geom
    # (0.5 % more than the opening: a circle is cut out as a polygon of 32 sides, its corners on the circle)
    return [shape_geom(*grow_shape(*pad_copper_shape(p), m + 0.01 + 0.005 * (max(p.size_x, p.size_y) / 2 + m))) for p, m in opened]


def finger_strips(pcb):
    """{outer layer: the field of its contact fingers, one shape}: what no pour lies in, of any net, on the face the fingers
    stand on: from their inner ends to past the board's edge, the gaps between them too (net_keepouts.derive_finger_bands;
    derive_contact_fingers for a plug whose fingers stand askew), and FINGER_RIM round it. Which parts are a card's edge says
    the board's record, or their own pads and names. The inner layers are left as they are: designers run their planes on them
    past most fingers (997 of 1570), and pour in front of 18 of 1776 on their own face"""
    from shapely import union_all
    from shapely.geometry import Polygon
    from net_keepouts import derive_contact_fingers, derive_finger_bands
    its = {}
    for ko in [*derive_contact_fingers(pcb), *(k for k in derive_finger_bands(pcb) if k.get('finger_band') == 'column')]:
        for layer in {'F.Cu', 'B.Cu'} & set(ko['layers']):
            its.setdefault(layer, []).append(Polygon(ko['polygon']).buffer(FINGER_RIM, join_style=2))
    return {layer: union_all(shapes) for layer, shapes in its.items()}


def clear_of_openings(pcb, layer, net_id, outline, clearance, to_mask=0.0, holes=(), edge=0.0):
    """([(outline, [cut-out])], the clearance it keeps): the pour OUTLINE of NET_ID, with the cut-outs HOLES, that stands on LAYER while the
    board is routed. On an outer one it is kept out of the openings of other nets' pads in the solder mask by the rule a pour laid
    last keeps (mask_needs), out of the drawn ones that such a pad stands in and the bare holes' (bared_drawings), and out of the
    field of contact fingers (finger_strips); on every layer it ends where the board is to be broken (break_lines), by EDGE, the
    board-edge clearance. OUTLINE itself where nothing is cut. The gap between two cut-outs stays pour: it is a way of the net. Where
    they part the outline, each piece with a pad of the net in it, or, with a pad in none, the largest"""
    from shapely.geometry import MultiPoint, Polygon
    from shapely.ops import unary_union
    from break_lines import shut
    from mask_artwork import board_drawn_openings
    from paste_apertures import pad_on_copper_side
    keep, opened = mask_needs(pcb, layer, net_id, clearance, to_mask) if layer in ('F.Cu', 'B.Cu') else (clearance, [])
    off = mask_cutouts(opened) + [o.shape.buffer(_rim(pcb, o.grown, to_mask)) for o in board_drawn_openings(pcb)
                                  if o.layer == layer and (o.kind == 'land' or o.nets - {net_id})]
    off += [g for on, g in finger_strips(pcb).items() if on == layer] + shut(pcb, net_id, edge)
    if not off:
        return [(outline, list(holes))], keep
    left = Polygon(outline, [h for h in holes if len(h) > 2]).buffer(0).difference(unary_union(off))
    # (on an inner layer a net of flat pads stands nowhere yet: its vias come where its pads are)
    stands, anywhere = (MultiPoint([(p.global_x, p.global_y) for p in pcb.pads_by_net.get(net_id, ()) if every or pad_on_copper_side(p, layer)])
                        for every in (False, True))
    parts = [g for g in getattr(left, 'geoms', [left]) if not g.is_empty]
    ring = lambda r: [(round(x, 4), round(y, 4)) for x, y in list(r.coords)[:-1]]        # noqa: E731
    with_pads = [g for g in parts if g.intersects(stands)] or [g for g in parts if g.intersects(anywhere)]
    return [(ring(g.exterior), [ring(r) for r in g.interiors]) for g in with_pads or [max(parts, key=lambda g: g.area)]], keep


def printed_antennas(pcb):
    """[the hull] of each printed antenna: copper a part draws, reaching from the part's pads, or the outline of a custom
    pad, reaching from its anchor. A pad of a ground is none: a shield's frame is as slender"""
    from collections import defaultdict
    from shapely.geometry import LineString, Polygon, box
    from shapely.ops import unary_union
    from list_nets import board_grounds
    drawn, found, grounds = defaultdict(list), [], board_grounds(pcb)
    for s in pcb.segments:
        if s.graphic and s.owner_ref:
            # (the stroke as drawn: a fill without one is modelled as wide as a track)
            wide = s.width if s.drawn_width is None else s.drawn_width
            drawn[s.owner_ref].append(LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(max(wide, 0.02) / 2))
            if s.graphic_ring and len(s.graphic_ring) > 2:
                drawn[s.owner_ref].append(Polygon(s.graphic_ring).buffer(0))
    at = lambda p, hx, hy: box(p.global_x - hx, p.global_y - hy, p.global_x + hx, p.global_y + hy)  # noqa: E731
    for ref, shapes in drawn.items():
        pads = [at(p, p.size_x / 2, p.size_y / 2) for p in pcb.footprints[ref].pads if p.pad_type != 'np_thru_hole']
        if pads:
            found.append((unary_union(shapes), unary_union(pads)))
    for i, pads in pcb.pads_by_net.items():
        for p in pads:
            if p.shape == 'custom' and p.polygons and max(p.size_x, p.size_y) >= ANTENNA_REACH \
                    and not (i in pcb.nets and pcb.nets[i].name in grounds):
                half = min(p.anchor_size or (0.1, 0.1)) / 2
                found.append((unary_union([Polygon(q).buffer(0) for q in p.polygons if len(q) > 2]), at(p, half, half)))
    return [g.convex_hull for g, start in found if not g.is_empty and g.area <= ANTENNA_FILLS * g.convex_hull.area
            and g.hausdorff_distance(start) >= ANTENNA_REACH]


def radio_ends(pcb, text, zones):
    """[(ref, mm deep)] of the radio modules whose antenna end lies over copper of ZONES with no rule area drawn there. The
    board does not tell that end from a connector's or a display's: a part whose own words say radio (RADIO), of eight
    pads and more, whose body reaches 3 mm and more past them on one side. TEXT: the board's file. For a note, no more"""
    from kicad_parser import _footprint_blocks_by_key, find_matching_paren, local_to_global
    from shapely.geometry import Polygon
    out = []
    for start, end, ref in _footprint_blocks_by_key(text):
        fp, block = pcb.footprints.get(ref), text[start:end]
        pads = [p for p in fp.pads if p.pad_type != 'np_thru_hole'] if fp else []
        words = re.findall(r'\((?:descr|tags|property "(?:Description|ki_description|ki_keywords)") "([^"]*)"', block)
        if len(pads) < 8 or not RADIO.search(' '.join([fp.footprint_name.replace('_', ' '), *words])):
            continue
        drawn = [(float(x), float(y)) for m in re.finditer(r'\(fp_(?:line|rect|poly)\b', block)
                 for g in (block[m.start():find_matching_paren(block, m.start())],) if re.search(r'\(layer "[FB]\.(?:Fab|CrtYd|SilkS)"', g)
                 for x, y in re.findall(r'\((?:start|end|xy) ([-\d.]+) ([-\d.]+)\)', g)]
        if not drawn:
            continue
        (x0, x1), (y0, y1) = ((min(v), max(v)) for v in zip(*drawn))
        px, py = ([getattr(p, k) for p in pads] for k in ('local_x', 'local_y'))
        sides = ((x0, y0, min(px) - 0.8, y1), (max(px) + 0.8, y0, x1, y1), (x0, y0, x1, min(py) - 0.8), (x0, max(py) + 0.8, x1, y1))
        a, b, c, d = max(sides, key=lambda s: min(s[2] - s[0], s[3] - s[1]))
        deep = min(c - a, d - b)
        if deep < 3.0:
            continue
        free = Polygon([local_to_global(fp.x, fp.y, fp.rotation or 0.0, x, y) for x, y in ((a, b), (c, b), (c, d), (a, d))])
        kept = [Polygon(k['polygon']) for k in pcb.board_info.keepouts if not k.get('copper_pour_allowed', True)]
        if sum(k.intersection(free).area for k in kept) < free.area / 2 and any(Polygon(z.polygon, z.holes).intersection(free).area > free.area / 2 for z in zones):
            out.append((ref, round(deep, 1)))
    return out


def beside_impedance(pcb, layer, board):
    """[shape] a pour on LAYER leaves round the tracks whose impedance is declared, and round the lines of antennas, whose width is made
    for a gap as well (crystals_and_antennas.FEED_GAP). BOARD: the file the records lie by"""
    from shapely.geometry import LineString
    from crystals_and_antennas import FEED_GAP, antenna_lines
    from protected_nets import impedance_graded, read_impedance_for_pcb_data
    specs = {**{n: {'coplanar_gap': FEED_GAP} for n in antenna_lines(pcb)},
             **{n: s for n, s in read_impedance_for_pcb_data(pcb, board or None).items() if impedance_graded(s)}}
    ids = {i: specs[n.name] for i, n in pcb.nets.items() if n.name in specs}
    return [LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(
        s.width / 2 + (ids[s.net_id].get('coplanar_gap') or IMPEDANCE_WIDTHS * s.width))
        for s in pcb.segments if s.layer == layer and s.net_id in ids and not s.graphic]


def bared_drawings(pcb, layer):
    """[(shape, {the nets whose copper lies bare in it})] of what is drawn in the solder mask over the outer LAYER, and of what
    a pad without copper opens there (mask_artwork): a second net there would be a solder bridge away from the first. The land
    of an unplated hole, no net's, is an item of its own to KiCad, so that one net there is enough: -1 stands for it.

    A net lies in a drawing where its copper comes nearer to it, as it is DRAWN, than the router keeps its own tracks off it:
    MASK_PAD_RIM, by which a fab's mask may lie beside its place, or what KiCad's check asks, where that is more. (Asked of the
    drawing with square corners and grown with them, one track that passed the corner of a shield's land at 0.059 mm cost the
    whole land its ground.)"""
    from shapely import STRtree
    from shapely.geometry import LineString, Point, Polygon
    from geometry_utils import via_on_layer
    from mask_artwork import board_drawn_openings, drawn_pieces
    from paste_apertures import pad_on_copper_side
    from geometry_utils import pad_copper_shape, shape_geom
    from kicad_parser import pour_zones
    path, grown = getattr(pcb, 'source_path', '') or '', max(getattr(pcb.board_info, 'pad_to_mask_clearance', 0.0) or 0.0, 0.0)
    drawn = [(o.shape.buffer(_rim(pcb)), {-1} if o.kind == 'land' else set(), None) for o in board_drawn_openings(pcb)
             if o.layer == layer and o.kind in ('hole', 'land', 'pad')]
    # (as it is drawn: what a router keeps out of, board_mask_artwork, has the pads it opens cut out of it, and half a mm
    # round them, where a pour has its clearance and no more)
    if os.path.isfile(path):
        with open(path, encoding='utf-8') as f:
            drawn += [(piece, set(), its) for piece, its in drawn_pieces(f.read(), layer)]
    if not drawn:
        return []
    copper = [(i, shape_geom(*pad_copper_shape(p))) for i, ps in pcb.pads_by_net.items() for p in ps if pad_on_copper_side(p, layer)]
    copper += [(s.net_id, LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(s.width / 2)) for s in pcb.segments
               if s.layer == layer and not s.graphic]
    copper += [(v.net_id, Point(v.x, v.y).buffer(v.size / 2)) for v in pcb.vias if via_on_layer(v, layer)]
    copper += [(z.net_id, Polygon(z.polygon, [h for h in z.holes or () if len(h) > 2]).buffer(0)) for z in pour_zones(pcb.zones)
               if z.net_id and z.layer == layer and len(z.polygon) > 2]
    tree = STRtree([g for _n, g in copper])
    # (a hair less: a track of ours lies exactly there)
    asks = max(MASK_PAD_RIM, grown + (getattr(pcb.board_info, 'mask_to_copper_clearance', 0.0) or 0.0)) - 1e-3
    out = []
    for shape, nets, its in drawn:
        if its is None:
            out.append((shape, nets | {copper[k][0] for k in tree.query(shape, predicate='intersects')}))
            continue
        parts, made = STRtree([g for g, _make in its]), {}
        for k in tree.query(shape, predicate='dwithin', distance=asks):
            net, own = copper[k]
            for i in parts.query(own, predicate='dwithin', distance=asks) if net not in nets else ():
                if i not in made:
                    made[i] = its[i][1]()[0] if its[i][1] else its[i][0]
                if made[i].dwithin(own, asks):
                    nets.add(net)
                    break
        out.append((shape.buffer(_rim(pcb, grown), join_style=2), nets))
    return out


class KeepOff:
    """What a pour laid on the finished board PCB keeps out of that KiCad's fill would not leave free by itself. EDGE: the
    board-edge clearance; BOARD: the file, for what its project declares"""

    def __init__(self, pcb, edge, board=''):
        from shapely.geometry import Polygon
        from domains import domains
        from fix_kicad_drc_settings import read_project_mask_clearance
        from kicad_writer import npth_slot_keepout_polygons
        self.pcb, self.board, self.bared, self.edge, self.torn = pcb, board, {}, edge, {}
        self.to_mask = read_project_mask_clearance(board) if board else 0.0
        self.fingers = finger_strips(pcb)
        self.sides, self.shut = domains(pcb, board or None), {}
        self.everywhere = [Polygon(p).buffer(0) for _ref, p in npth_slot_keepout_polygons(pcb, edge)] \
            + [g.buffer(ANTENNA_CLEAR) for g in printed_antennas(pcb)]

    def other_side(self, net_id):
        """[the shape no pour of NET_ID lies in, for another side of the board's barriers has it]; [] on a board of one side"""
        if net_id not in self.shut:
            self.shut[net_id] = [g for g in [self.sides.closed(net_id)] if g is not None]
        return self.shut[net_id]

    def on(self, layer, net_id, clearance):
        """(the clearance a pour of NET_ID on LAYER keeps, CLEARANCE its own, [shape] it stays out of, [shape] that no cut-out
        beside it is run together with: round the tracks of declared impedance, and the other sides of the board's barriers)"""
        from break_lines import shut
        if net_id not in self.torn:
            self.torn[net_id] = shut(self.pcb, net_id, self.edge)
        keep, off = clearance, self.everywhere + self.torn[net_id]
        if layer in ('F.Cu', 'B.Cu'):
            keep, opened = mask_needs(self.pcb, layer, net_id, clearance, self.to_mask)
            off += mask_cutouts(opened)
            if layer not in self.bared:
                self.bared[layer] = bared_drawings(self.pcb, layer)
            off += [d for d, nets in self.bared[layer] if nets - {net_id}]
            off += [self.fingers[layer]] if layer in self.fingers else []
        return keep, off, beside_impedance(self.pcb, layer, self.board) + self.other_side(net_id)


def like_the_largest(pcb, own=None):
    """(clearance, least width, the pour itself) of the largest pour of PCB, of the net OWN alone where one is given: what
    a pour laid beside it takes over; the plane step's own where there is none"""
    from shapely.geometry import Polygon
    import routing_defaults as RD
    from kicad_parser import pour_zones
    z = max((z for z in pour_zones(pcb.zones) if z.net_id and own in (None, z.net_id) and not z.in_footprint and len(z.polygon) > 2),
            key=lambda z: Polygon(z.polygon).buffer(0).area, default=None)
    return (RD.PLANE_ZONE_CLEARANCE if z is None or z.clearance is None else z.clearance,
            RD.PLANE_MIN_THICKNESS if z is None or z.min_thickness is None else z.min_thickness, z)


def _edge(board):
    """mm a pour keeps from the board's edge, by the project of the file BOARD and what a fab can hold"""
    from fix_kicad_drc_settings import fab_edge_floor, read_project_edge_clearance
    return max((read_project_edge_clearance(board) or 0.0) if board else 0.0, fab_edge_floor(board) if board else 0.0)


def ground_zones(pcb, net_name, board='', keep_off=None):
    """[Zone] to add for NET_NAME, all at fill priority 0. BOARD: the file, for what its project declares; KEEP_OFF: the KeepOff of the board, where the
    caller has one"""
    from shapely.geometry import MultiPoint, Polygon
    from shapely.ops import unary_union
    from geometry_utils import via_on_layer
    from kicad_parser import pour_zones
    from paste_apertures import pad_on_copper_side
    from geometry_utils import grow_shape, pad_copper_shape, shape_geom
    net_id = next((i for i, n in pcb.nets.items() if n.name == net_name), None)
    box = pcb.board_info.board_bounds
    if not net_id or not box:
        return []
    edge = _edge(board)
    x0, y0, x1, y1 = box[0] + edge, box[1] + edge, box[2] - edge, box[3] - edge
    sheet = Polygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
    own = [z for z in pour_zones(pcb.zones) if z.net_id == net_id and not z.in_footprint and len(z.polygon) > 2]
    clearance, width, like = like_the_largest(pcb, net_id)
    say = lambda key, default: default if like is None or getattr(like, key) is None else getattr(like, key)  # noqa: E731
    keep_off, out = keep_off or KeepOff(pcb, edge, board), []
    side = sheet.difference(unary_union(keep_off.other_side(net_id))) if keep_off.other_side(net_id) else sheet
    for layer in pcb.board_info.copper_layers:
        if unary_union([Polygon(z.polygon).buffer(0) for z in own if z.layer == layer]).area >= side.area / 2:
            continue
        pads = [p for p in pcb.pads_by_net.get(net_id, ()) if pad_on_copper_side(p, layer) and p.zone_connection != 'none']
        spokes = [p for p in pads if p.zone_connection == 'thermal']
        stands = MultiPoint([(p.global_x, p.global_y) for p in pads if p.zone_connection != 'thermal']
                            + [(v.x, v.y) for v in pcb.vias if v.net_id == net_id and via_on_layer(v, layer)])
        keep, off, beside = keep_off.on(layer, net_id, clearance)
        cut = unary_union(off + [shape_geom(*grow_shape(*pad_copper_shape(p), SPOKE_REACH)) for p in spokes])
        # (the ground between two such tracks is what a coplanar one is sized for: their cut-outs are not run together)
        left = sheet.difference(unary_union([cut, cut.buffer(CUTOUT_GAP / 2).buffer(-CUTOUT_GAP / 2), *beside]))
        for part in getattr(left, 'geoms', [left]):
            # (a pour that touches nothing of its net KiCad keeps whole, floating)
            if part.intersects(stands):
                out.append(Zone(net_id=net_id, net_name=net_name, layer=layer, polygon=list(part.exterior.coords)[:-1],
                                holes=[list(r.coords)[:-1] for r in part.interiors], clearance=round(keep, 4), min_thickness=width,
                                pad_connection=say('pad_connection', 'solid'), thermal_gap=say('thermal_gap', None),
                                thermal_bridge_width=say('thermal_bridge_width', None)))
    return out


def before(zones):
    """ZONES without the pours this step laid: the finishing step, which comes before it, reads a finished board so, as it was when it was first finished"""
    return [z for z in zones or () if getattr(z, 'name', '') not in (GROUND, TAB, BESIDE)]


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    from dataclasses import replace
    from copy_board import copy_siblings
    from kicad_parser import parse_kicad_pcb, pcb_uses_name_nets, pour_zones
    from kicad_writer import ZONE_THERMAL_BRIDGE_WIDTH, ZONE_THERMAL_GAP, generate_zone_sexpr
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--net', required=True, help='the ground net')
    p.add_argument('--via-size', type=float, help='lay more vias of this size, in mm, in the pads that lead heat or a strong supply into a pour (default: none)')
    p.add_argument('--via-drill', type=float, help='their drill, in mm')
    args = p.parse_args()
    if (args.via_size is None) != (args.via_drill is None):
        p.error('--via-size and --via-drill go together')
    pcb = parse_kicad_pcb(args.input)
    keep_off = KeepOff(pcb, _edge(args.input), args.input)
    sides = keep_off.sides
    print(''.join(f'  {s}\n' for s in sides.said(args.net)), end='')
    nets = [args.net] + [d['ground'] for d in sides if len(sides) > 1 and args.net not in d['grounds'] and d['ground'] != 'none']
    zones = [z for net in nets for z in ground_zones(pcb, net, args.input, keep_off)]
    layers = list(dict.fromkeys(z.layer for z in zones))
    # (above the ground, none that takes a pad off it)
    above, tabs = patches(replace(pcb, zones=[*pcb.zones, *zones]), args.input)
    beside, supplies = rail_pours.pours(replace(pcb, zones=[*pcb.zones, *zones, *above]), layers, args.input)
    for name, laid in ((GROUND, zones), (TAB, above), (BESIDE, beside)):
        for z in laid:
            z.name = name
    above += beside
    text = open(args.input, encoding='utf-8').read()
    if any(not z.priority and z.layer in layers for z in pour_zones(pcb.zones)):
        text = raise_pours(text, 1)
        for z in above:
            z.priority += 1
    add = ''.join('\n' + generate_zone_sexpr(
        z.net_id, z.net_name, z.layer, z.polygon, clearance=z.clearance, min_thickness=z.min_thickness,
        thermal_gap=z.thermal_gap or ZONE_THERMAL_GAP, thermal_bridge_width=z.thermal_bridge_width or ZONE_THERMAL_BRIDGE_WIDTH,
        direct_connect=z.pad_connection != 'thermal', use_net_name=pcb_uses_name_nets(pcb), priority=z.priority or 0, holes=z.holes, name=z.name) for z in above + zones)
    end = text.rstrip().rindex(')')
    with open(args.output, 'w', encoding='utf-8', newline='') as f:
        f.write(text[:end].rstrip() + add + '\n' + text[end:])
    if os.path.abspath(args.output) != os.path.abspath(args.input):
        copy_siblings(args.input, args.output)
    for ref, deep in radio_ends(pcb, text, zones):
        print(f"  NOTE: {ref} is a radio by its description; the free end of its body, {deep:g} mm deep, lies over this ground and no "
              f"rule area is drawn there: draw one if its antenna is in that end")
    for t in tabs['patches']:
        print(f"  {t['tab']} ({t['net']}): {t['mm2']} mm2 of copper on {t['layer']} to lead its heat into, it had {t['was_mm2']}")
    for tab, why in tabs['left'].items():
        print(f'  {tab}: no patch for its heat, {why}')
    if supplies:
        print(f"  {len(beside)} pour(s) beside the tracks of {len(supplies)} supply net(s) that stayed narrower than they can be of use: "
              + ', '.join(list(supplies)[:8]) + (', ..' if len(supplies) > 8 else ''))
    vias = more_vias(args.output, args.via_size, args.via_drill) if args.via_size else []
    for v in vias:
        print(f"  {v['pad']} ({v['net']}): {v['had']} + {v['laid']} vias of the {v['of']} it should have")
    print('POUR_LAST: ' + json.dumps({'net': args.net, 'layers': layers, 'cutouts': sum(len(z.holes) for z in zones), 'tabs': tabs['patches'], 'supplies': supplies, 'vias': vias}), flush=True)
    print('JSON_SUMMARY: ' + json.dumps({'poured': {n: [z.layer for z in zones if z.net_name == n] for n in nets}, 'sides': sides.said(args.net)}), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
