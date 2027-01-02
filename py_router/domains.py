"""WHICH SIDE OF THE BOARD'S BARRIERS EACH NET STANDS ON, and where a pour of it may go.

An isolated interface, a relay's contacts, the mains side of a supply, the cable side of a transformer: such a board falls into DOMAINS that no
current passes between, each with a ground of its own or with none. A ground poured over the whole outline goes under the isolator and up to the
other side's pins, and the distance that the isolator was bought for is gone. So a pour stays with its own domain: designers leave a strip
without copper between two sides, pour each ground over its own parts, and over a side that has no ground they pour nothing.

FROM THE RECORD, where an agent told the board's barriers and domains from the circuit and the data sheets (circuit_record, the kinds 'barrier' and
'domain').

FROM THE CIRCUIT, where nobody did (`_sides`). Two nets are of one domain where a part joins them:

- a part joins its nets, but a capacitor only a supply to a ground, which is that supply's way back; and a part that stands on two grounds and
  nothing else joins nothing: it is where the designer ties them at one point, or a leak across the barrier;
- a part of four nets and more joins the pads that stand near one another and no others: what a maker of isolators sells is the distance between
  the two rows of pins, GAP_MM and more. Not one that conducts across by what it is: a coil of four nets (a choke), a network of resistors, a switch. (A
  rectifier conducts too, but the whole voltage stands between its rows: it parts them);
- a chip or a module has rows as far apart, and both are its own: on a part with a supply and a ground on one row the other row is a side of its
  own only with a ground in it, or as a loop of two nets (the diode of an optocoupler). And on a part that a supply and its ground feed, a pin that
  stands by itself has its way back on the pin next to it: the two mains pins of a converter are one side, and so are its two outputs. The two are of
  one circuit where they stand on one row, or where the rest of the board joins them; a relay with its coil's ground on one side and a supply of the
  other on its contact is fed by neither;
- a connector joins nothing by itself, yet two of its pins nearer than that cannot be kept apart either;
- an EARTH, the net of a chassis or the mains' own, stands on both sides by its nature, on the mains switch and beside the ground of a connector: a net with a
  screw hole, a tab or a shield to itself that feeds no chip. Where it alone would hold the two rows of a part together it joins nothing and is on neither side.

What falls apart so is a domain where it has a ground that two parts stand on, and another net beside it: the ground of a mounting hole or a shield, tied
to the circuit's by a capacitor, is none, and designers pour right up to it. Or, without a ground, where it leaves the board by a connector and hangs
on a part that is none. (On 610 boards this names a barrier on 35: converters, optocouplers, relays, transformers, isolated transceivers, a mains
entry; the same ones for every GAP_MM from 1.6 to 2.3. And a second board in the file on 10.)

HOW FAR APART: the record's `mm`; else the least distance between the two rows of the parts that make the barrier, which is what the designer bought.
What a net class or a rule of the board asks beyond that KiCad's fill keeps by itself. The TRACKS of a side are led as far from the other sides' copper too
(`beside`, net_keepouts.derive_other_sides), where there is a way.
"""
import collections
import hashlib
import math
import re

#: mm between the edges of two pads of a part: from here on they are two sides of it. (The smallest isolators, transformers with pins at 0.8 mm, have 2.2 mm)
GAP_MM = 2.0
#: mm two pours stay apart that no barrier parts: two boards in one file are cut apart between them, by a cutter 2 mm wide. (Designers keep 1.3 to 15 mm there,
#: 2 and more at ten of the twelve such boards that were measured in six files)
BESIDE_MM = 2.0
#: mm round the pads of a side that its tracks are told of the other sides, and as far as it is wide where that is more
REACH_MM = 10.0
#: mm of the grid that shapes are put together on: corners nearer than that are one, so that no overlay breaks off at two borders that all but meet
GRID_MM = 1e-4


class _Pieces(dict):
    """union and find"""

    def root(self, x):
        self.setdefault(x, x)
        while self[x] != x:
            self[x] = self[self[x]]
            x = self[x]
        return x

    def join(self, a, b):
        self[self.root(a)] = self.root(b)


def _box(p):
    """(x, y, half its width, half its height) of the box round the pad P"""
    c, d = (abs(f(math.radians(getattr(p, 'rect_rotation', 0) or 0))) for f in (math.cos, math.sin))
    return p.global_x, p.global_y, (p.size_x * c + p.size_y * d) / 2, (p.size_x * d + p.size_y * c) / 2


def _near(p, q):
    """mm between the edges of two pads, each as the box round it"""
    (x, y, a, b), (u, v, c, d) = _box(p), _box(q)
    return math.hypot(max(0.0, abs(x - u) - a - c), max(0.0, abs(y - v) - b - d))


def _rows(pads):
    """PADS in groups, each of those nearer than GAP_MM to another of it"""
    import numpy as np
    at = np.array([_box(p) for p in pads], float).reshape(-1, 4)
    left, out = np.ones(len(pads), bool), []
    for k in range(len(pads)):
        if not left[k]:
            continue
        left[k], row = False, [k]
        for i in row:                                       # (it grows while it is read)
            d = np.maximum(np.abs(at[:, :2] - at[i, :2]) - at[:, 2:] - at[i, 2:], 0.0)
            near = np.flatnonzero(left & (np.hypot(d[:, 0], d[:, 1]) < GAP_MM))
            left[near] = False
            row += near.tolist()
        out.append([pads[i] for i in sorted(row)])
    return out


def _nets(pads):
    return {p.net_id for p in pads}


def _sides(ref, fp, pads, role, connector, one=None):
    """[[pad]]: the PADS of the part FP in the groups that it joins, all in one where it parts nothing. ROLE {net id: ground, supply or none of them}. ONE(a ground, a
    supply): whether the rest of the board has the two in one circuit; without it None where that decides"""
    from placement.part_class import unqualified_ref
    few, name = len(_nets(pads)), unqualified_ref(ref)
    if not (connector and few > 2) and (few < 4 or few == 4 and re.match(r'(L|FL)\d', name) or re.match(r'(R|RN|RA|RP|SW|S)\d', name)):
        return [pads]
    rows = [[p for p in row if any(p is q for q in pads)] for row in _rows([p for p in fp.pads if p.pad_type != 'np_thru_hole'])]
    rows = [r for r in rows if r]
    if connector:
        return rows
    of = lambda row: {role.get(n) for n in _nets(row)}                              # noqa: E731
    # (on a part that is fed here, a net that stands alone has its way back on another row)
    fed = {'ground', 'supply'} <= of(pads)
    if fed and len(rows) > 1 and not any({'ground', 'supply'} <= of(r) for r in rows):
        if one is None:
            return None
        grounds, supplies = ([n for n in sorted(_nets(pads)) if role.get(n) == what] for what in ('ground', 'supply'))
        fed = any(one(g, s) for g in grounds for s in supplies)
    while fed and len(rows) > 1:
        alone = next((r for r in rows if len(_nets(r)) < 2), None)
        if alone is None:
            break
        rows = [r for r in rows if r is not alone]
        min(rows, key=lambda r: min(_near(p, q) for p in r for q in alone)).extend(alone)
    k = 0
    while k < len(rows):                                    # (two rows with a net in common are one)
        j = next((j for j in range(k + 1, len(rows)) if _nets(rows[j]) & _nets(rows[k])), None)
        k, rows = (k + 1, rows) if j is None else (0, [r + rows[j] if i == k else r for i, r in enumerate(rows) if i != j])
    if not any({'ground', 'supply'} <= of(r) for r in rows):
        return rows
    own = [r for r in rows if 'ground' not in of(r) and len(_nets(r)) != 2]
    sides = [r for r in rows if not any(r is o for o in own)]
    max(sides, key=lambda r: len(_nets(r))).extend(p for r in own for p in r)
    return sides


_KEPT = collections.OrderedDict()       # (_kept) {what something is made of: what was made}
KEPT = 200


def _kept(key, make):
    """What MAKE gives, KEPT under its KEY. Every sub-run of a step asks for the ground beside the other sides, on a board of two hundred routes some 180 times in a chain,
    and what lies on a layer is mostly what lay there the time before: it took a second each time, up to five on a large board. The thirty processes of a chain share it (what hangs
    on the pads is the same for all, and a board is read by three or four of them)"""
    if key in _KEPT:
        _KEPT.move_to_end(key)
        return _KEPT[key]
    from kicad_parser import kept
    got = _KEPT[key] = kept(lambda: ('domains', key), make)
    while len(_KEPT) > KEPT:
        _KEPT.popitem(last=False)
    return got


def _told(*its):
    """a short name for what ITS are, bytes or anything that writes itself out"""
    h = hashlib.blake2b(digest_size=16)
    for x in its:
        h.update((x if isinstance(x, bytes) else repr(x).encode()) + b'|')
    return h.digest()


class Domains(list):
    """The domains of one board, the one with the largest ground first: rows {'ground': its ground's name or 'none', 'grounds': all it has, the largest first,
    'nets': {net id}, 'parts': {reference}}. `recorded`, `by`: as circuit_record.Found has them. `parted` {(a, b): {the part between the two: mm between
    its pads}}"""

    def __init__(self, pcb, rows=(), parted=None, recorded=False, by='the board itself'):
        super().__init__(rows)
        self.pcb, self.parted, self.recorded, self.by = pcb, parted or {}, recorded, by
        self.at = {n: k for k, d in enumerate(self) for n in d['nets']}
        self._cells, self._shut, self._own, self._rooms, self._name = None, {}, {}, {}, b''      # (_rooms: beside's; _name: of the board's pads and their sides, _drawn's)

    def apart(self, a, b):
        """mm a pour of domain A keeps from the copper of domain B: the least distance of the parts between the two; where none stands between them, as between two
        isolated sides of one board, the larger of the distances that each keeps from the rest"""
        between = self.parted.get((a, b))
        if between:
            return min(between.values())
        own = [min((mm for (i, _j), its in self.parted.items() if i == k for mm in its.values()), default=None) for k in (a, b)]
        return max(own) if None not in own else BESIDE_MM

    def beside(self, mine, share, pcb=None):
        """{layer, or None for every one: the shape nearer to the copper of the other domains than a SHARE of the distance the barrier keeps (`apart`)}, for the tracks of
        the domain MINE: pads and vias on every layer; the tracks and pours that PCB, the same board with other tracks, has on a layer on that one alone, for with the
        board between them two sides may cross. Nowhere more than the pads of MINE leave, and no farther from them than REACH_MM has it; no pour that lies over these.
        SHARE None: the ground whose nearest pad is another domain's"""
        import numpy as np
        import shapely
        pcb, sides = pcb or self.pcb, self._drawn()
        ours, others = sides[mine][0], [k for k in sides if k != mine]
        x0, y0, x1, y1 = shapely.total_bounds(ours).tolist()
        reach = max(REACH_MM, x1 - x0, y1 - y0)
        around = shapely.box(x0 - reach, y0 - reach, x1 + reach, y1 + reach)
        if share is None:
            return {None: _kept((self._name, mine), lambda: shapely.intersection(_united(sides[k][2] for k in others), around, grid_size=GRID_MM))}
        # what of each other side is drawn on a layer beside its pads: {side: {layer: ([a via], [a track], [a pour: its outline, its cut-outs])}}
        drawn_by = {k: {None: ([], [], [])} for k in others}
        for v in pcb.vias:
            if self.at.get(v.net_id, mine) in drawn_by:
                drawn_by[self.at[v.net_id]][None][0].append((v.x, v.y, v.size))
        for s in pcb.segments:
            if self.at.get(s.net_id, mine) in drawn_by and not s.graphic:
                drawn_by[self.at[s.net_id]].setdefault(s.layer, ([], [], []))[1].append((s.start_x, s.start_y, s.end_x, s.end_y, s.width))
        for z in getattr(pcb, 'zones', None) or ():
            if self.at.get(z.net_id, mine) in drawn_by and len(z.polygon) > 2:
                drawn_by[self.at[z.net_id]].setdefault(z.layer, ([], [], []))[2].append((z.polygon, [h for h in z.holes or () if len(h) > 2]))
        laid = {}                                          # {layer: {side: the same}}
        for k, on in drawn_by.items():
            for layer, its in on.items():
                laid.setdefault(layer, {})[k] = its

        def rooms(layer, told):
            """[(the distance that side K keeps, its shapes on LAYER, half the width of each, how far each is from the pads of MINE)]; one set for every share"""
            if self._rooms.get((mine, layer), (None,))[0] == told:
                return self._rooms[mine, layer][1]
            tree, mine_, out = shapely.STRtree(ours), np.array(ours, dtype=object), []
            for k, (vias, lines, pours) in laid[layer].items():
                drawn = [] if layer is not None else [(g, 0.0) for g in sides[k][0]]
                drawn += [(g, v[2] / 2) for g, v in zip(shapely.points([v[:2] for v in vias] or np.empty((0, 2))), vias)]
                drawn += [(g, s[4] / 2) for g, s in zip(shapely.linestrings([(s[:2], (s[2] + 1e-6, s[3])) for s in lines] or np.empty((0, 2, 2))), lines)]
                drawn += [(shapely.make_valid(shapely.Polygon(rim, holes)), 0.0) for rim, holes in pours]
                shapes, half = np.array([g for g, _h in drawn], dtype=object), np.array([h for _g, h in drawn])
                out.append((self.apart(mine, k), shapes, half, shapely.distance(shapes, mine_[tree.nearest(shapes)]) - half))
            self._rooms[mine, layer] = told, out
            return out

        def near(layer, told):
            """the shape on LAYER"""
            off = []
            for apart, shapes, half, room in rooms(layer, told):
                far = half + np.minimum(apart * share, room)
                its = _octagons(shapes[room > 0], far[room > 0])
                off += its[shapely.intersects(its, around)].tolist()
            if mine not in self._own:                      # (one shape for every share)
                self._own[mine] = _kept((self._name, mine, 'own'), lambda: _united(ours))
                shapely.prepare(self._own[mine])
            own = self._own[mine]
            # (the corners of an octagon reach a little farther than its flats; and a gap with no pad of MINE in it leads nowhere)
            shape = shapely.intersection(shapely.difference(_united(off), own, grid_size=GRID_MM), around, grid_size=GRID_MM)
            return _united(shapely.Polygon(g.exterior, [r for r in g.interiors if own.intersects(shapely.Polygon(r))]) for g in getattr(shape, 'geoms', [shape])
                           if g.geom_type == 'Polygon' and not g.is_empty)
        return {layer: _kept((self._name, mine, share, layer, told), lambda: near(layer, told))        # noqa: B023
                for layer, on in laid.items() for told in (_told(*((self.apart(mine, k), its) for k, its in on.items())),)}

    def closest(self, a, b):
        """(mm, layer, x, y): how near a track or via of one of the domains A and B comes to the copper of the other, and where; None without any. Pads against pads
        are the board's own"""
        import numpy as np
        import shapely
        from check_drc import pad_copper_layers
        from check_pads import _copper_geometry
        from geometry_utils import via_on_layer
        best, layers, on = None, self.pcb.board_info.copper_layers, lambda its: [(self.at[q.net_id], q) for q in its if self.at.get(q.net_id) in (a, b)]     # noqa: E731
        lines = [(k, (s.layer,), shapely.LineString([(s.start_x, s.start_y), (s.end_x + 1e-6, s.end_y)]).buffer(s.width / 2)) for k, s in on(self.pcb.segments) if not s.graphic]
        lines += [(k, [l for l in layers if via_on_layer(v, l)], shapely.Point(v.x, v.y).buffer(v.size / 2)) for k, v in on(self.pcb.vias)]
        stand = [(k, pad_copper_layers(p, layers), _copper_geometry(p)) for k, p in on(p for f in self.pcb.footprints.values() for p in f.pads)]
        for layer in layers:
            laid, pads = ({k: [g for m, at, g in its if m == k and layer in at] for k in (a, b)} for its in (lines, stand))
            for k, o in ((a, b), (b, a)):
                its, theirs = np.array(laid[k], dtype=object), np.array(pads[o] + laid[o], dtype=object)
                if len(its) and len(theirs):
                    near = theirs[shapely.STRtree(theirs).nearest(its)]
                    n = int(shapely.distance(its, near).argmin())
                    x, y = shapely.get_coordinates(shapely.shortest_line(its[n], near[n]))[0].tolist()
                    best = min(filter(None, (best, (float(its[n].distance(near[n])), layer, round(x, 2), round(y, 2)))))
        return best

    def name(self, k):
        """domain K in words: its ground, or that it has none and a few of its nets"""
        if self[k]['ground'] != 'none':
            return self[k]['ground']
        names = sorted((self.pcb.nets[n].name for n in self[k]['nets']), key=lambda n: (n.startswith('Net-('), len(n), n))
        return 'a side without a ground (' + ', '.join(names[:3]) + (', ..)' if len(names) > 3 else ')')

    def said(self, net):
        """What a run says that keeps the pours of the board on their sides, a line for each domain the net NET, by its name, is none of; [] on a board of one. With
        the place where a track comes nearer than that, for no rule of the board says so"""
        mine = next((k for k, d in enumerate(self) if any(self.pcb.nets[n].name == net for n in d['nets'])), None)
        out = []
        for k, d in enumerate(self):
            if len(self) < 2 or mine is None or k == mine:
                continue
            by, got = self.parted.get((mine, k), {}), self.closest(mine, k)
            out.append(f"{net} kept off the area of {self.name(k)}, {len(d['parts'])} part(s): "
                       + (f"{self.apart(mine, k):g} mm, the distance of the pads of {', '.join(list(by)[:6])}{', ..' if len(by) > 6 else ''}" if by
                          else 'another board in this file, or a side that nothing joins to it')
                       + (f' (said by {self.by})' if self.recorded else '')
                       + (f'. LOOK: a track or via comes to {got[0]:.2f} mm, on {got[1]} at ({got[2]:g}, {got[3]:g})' if got and got[0] < self.apart(mine, k) - 0.05 else ''))
        return out

    def within(self, net_id, outline, holes=()):
        """[(outline, [cut-out])] of the pour OUTLINE of NET_ID, with the cut-outs HOLES, on its own side of the barriers: each piece that is over or under a pad of
        the net, or, where none is, the largest. None where it is not cut"""
        import shapely
        from shapely.geometry import MultiPoint, Polygon
        shut = self.closed(net_id)
        whole = Polygon(outline, [h for h in holes if len(h) > 2]).buffer(0)
        if shut is None or not shut.intersects(whole):
            return None
        left = shapely.difference(whole, shut, grid_size=GRID_MM)
        parts = [g for g in getattr(left, 'geoms', [left]) if not g.is_empty and g.geom_type == 'Polygon']
        stands = MultiPoint([(p.global_x, p.global_y) for p in self.pcb.pads_by_net.get(net_id, ())])
        ring = lambda r: [(round(x, 4), round(y, 4)) for x, y in list(r.coords)[:-1]]      # noqa: E731
        return [(ring(g.exterior), [ring(r) for r in g.interiors])
                for g in [g for g in parts if g.intersects(stands)] or sorted(parts, key=lambda g: -g.area)[:1]]

    def _drawn(self):
        """{domain: ([the shape of each pad], [whose it is], the ground whose nearest pad is the domain's)}"""
        from shapely import get_coordinates, segmentize
        from shapely.geometry import Polygon
        from check_pads import _copper_geometry
        from plane_zone_geometry import voronoi_cells
        if self._cells is None:
            pads, at = collections.defaultdict(lambda: ([], [])), {}
            for ref, f in sorted(self.pcb.footprints.items()):
                for p in f.pads:
                    k = self.at.get(p.net_id)
                    if k is None or p.pad_type == 'np_thru_hole':
                        continue
                    g = _copper_geometry(p)
                    if g.is_empty:
                        continue
                    pads[k][0].append(g)
                    pads[k][1].append(ref)
                    # (a small pad is its middle; a larger one reaches farther, the frame of a shield round half the board: it is its outline, a point each millimetre)
                    x0, y0, x1, y1 = g.bounds
                    for x, y in get_coordinates(segmentize(g, 1.0)).tolist() if max(x1 - x0, y1 - y0) > 1.0 else [((x0 + x1) / 2, (y0 + y1) / 2)]:
                        at.setdefault((round(x, 4), round(y, 4)), k)
            x0, y0, x1, y1 = self.pcb.board_info.board_bounds
            self._name = _told((x0, y0, x1, y1), *((k, b''.join(g.wkb for g in gs)) for k, (gs, _refs) in pads.items()))

            def grounds():
                seeds = collections.defaultdict(list)
                for q, k in at.items():
                    seeds[k].append(q)
                by = voronoi_cells(seeds, (x0 - 5, y0 - 5, x1 + 5, y1 + 5)) if len(at) > 1 else {}
                return {k: _united(Polygon(c) for c in by.get(k, ())) for k in pads}
            cells = _kept((self._name, 'grounds'), grounds)
            self._cells = {k: (*pads[k], cells[k]) for k in pads}
        return self._cells

    def closed(self, net_id):
        """The shape no pour of the net NET_ID may lie in, on any layer; None where the board is one domain, or the net of none. That is the ground of the
        other domains, and round it the distance the barrier keeps (`apart`): from their copper, between the two pours where the other has one, and under
        the parts between them that nothing else stands under. Nowhere more than the board's own pads leave: a pour always reaches the pads of its own domain."""
        mine = self.at.get(net_id)
        if len(self) < 2 or mine is None or mine not in self._drawn():
            return None
        key = mine, len(self.pcb.segments), len(self.pcb.vias)
        if key not in self._shut:
            self._shut[key] = self._closed(mine)
        return self._shut[key]

    def _closed(self, mine):
        """`closed` for the nets of the domain MINE"""
        import shapely
        from shapely.geometry import LineString, Point
        ours, whose, _ground = self._drawn()[mine]
        tree, off = shapely.STRtree(ours), []
        room = lambda g, most: min(most, g.distance(ours[int(tree.nearest(g))]))             # noqa: E731
        for k, (theirs, on, cell) in self._drawn().items():
            if k == mine:
                continue
            far = self.apart(mine, k)
            off.append(cell)
            off += [g.buffer(room(g, far)) for g in theirs]
            if self[k]['ground'] != 'none' and self[mine]['ground'] != 'none':
                # (half of it on either side of the line between them, but where a pad stands nearer to that line)
                line, beside = cell.boundary, [g for g in ours + theirs if g.distance(cell.boundary) < far / 2]
                by = _united(g.buffer(far / 2) for g in beside)
                off.append(shapely.difference(line, by, grid_size=GRID_MM).buffer(far / 2))
                pads, step = shapely.STRtree(beside), min(0.5, max(0.1, far / 8))
                for q in _along(shapely.intersection(line, by, grid_size=GRID_MM), step):
                    off.append(q.buffer(min(far / 2, q.distance(beside[int(pads.nearest(q))]))))
            for ref in self.parted.get((mine, k), ()):
                a, b = ([g for g, r in zip(shapes, refs) if r == ref] for shapes, refs in ((ours, whose), (theirs, on)))
                under = shapely.difference(_united(a + b).convex_hull, _united(a).convex_hull, grid_size=GRID_MM)
                # (a module on pins is a roof: with other parts under it the distance alone holds)
                if not any(shapely.intersects(under, [g for g, r in zip(shapes, refs) if r != ref]).any() for shapes, refs, _cell in self._drawn().values()):
                    off.append(under)
            lines = [LineString([(s.start_x, s.start_y), (s.end_x + 1e-6, s.end_y)]).buffer(s.width / 2) for s in self.pcb.segments
                     if self.at.get(s.net_id) == k and not s.graphic]
            off += [g.buffer(room(g, far)) for g in lines + [Point(v.x, v.y).buffer(v.size / 2) for v in self.pcb.vias if self.at.get(v.net_id) == k]]
        return _united(g for g in off if not g.is_empty).simplify(0.02)


def _united(shapes):
    """the shapely SHAPES as one"""
    import shapely
    return shapely.union_all(list(shapes), grid_size=GRID_MM)


def _octagons(shapes, mm):
    """[each of the array SHAPES with all within MM, an array too, of it, and a little more at eight corners]: its border at 0, 45 and 90 degrees, so that a track along it
    runs straight. One with an angle or a hole in it with round corners"""
    import numpy as np
    import shapely
    corner = math.radians(22.5) + np.arange(8) * math.pi / 4
    eight = np.column_stack([np.cos(corner), np.sin(corner)]) / math.cos(math.pi / 8)
    at, of = shapely.get_coordinates(shapes, return_index=True)
    out = shapely.convex_hull(shapely.multipoints((at[:, None, :] + eight[None, :, :] * mm[of][:, None, None]).reshape(-1, 2), indices=np.repeat(of, 8)))
    size = shapely.area(shapes)
    bent = (size > 0) & (shapely.area(shapely.convex_hull(shapes)) > size * 1.01)
    out[bent] = shapely.buffer(shapes[bent], mm[bent])
    return out


def _along(shape, step):
    """[a point each STEP mm along the lines of SHAPE]; none of an empty one (a round pad's distance is a polygon's, and may end just short of the line it is near)"""
    out = []
    for part in getattr(shape, 'geoms', [shape]):
        if part.geom_type == 'LineString' and not part.is_empty:
            n = max(1, int(math.ceil(part.length / step)))
            out += [part.interpolate(part.length * i / n) for i in range(n + 1)]
    return out


def _joined(joins, rows, earths):
    """(the pieces that the lists of nets JOINS make, those of the nets EARTHS that join nothing: each that alone would hold two of the ROWS [[a net of each]] of a part
    together)"""
    off = set()

    def made(without):
        up = _Pieces()
        for its in joins:
            its = [n for n in its if n not in without]
            for n in its:
                up.join(n, its[0])
        return up
    up = made(off)
    for n in sorted(earths):
        two = [(a, b) for its in rows for a in its for b in its if a < b and n not in (a, b) and up.root(a) == up.root(b) == up.root(n)]
        less_ = made(off | {n}) if two else None
        if any(less_.root(a) != less_.root(b) for a, b in two):
            off.add(n)
            up = less_
    return up, off


def domains(pcb, input_file=None):
    """The Domains of the board PCB (the module's text); one row, or none, where nothing parts it"""
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from circuit_record import on_record
    from list_nets import net_roles
    from placement.groups import is_decoupling_cap
    from placement.part_class import CONN_PREFIX_MED, _prefix, classify_part, unqualified_ref
    from kicad_parser import non_aperture_pads
    roles = {n: r[0] for n, r in net_roles(pcb).items()}
    role = {i: roles.get(n.name) for i, n in pcb.nets.items() if n.name}
    told, rows_told = on_record(pcb, 'barrier', input_file), on_record(pcb, 'domain', input_file)
    barrier = {r['part']: r for r in told or ()}
    count, stand = collections.Counter(), collections.defaultdict(set)
    for ref, f in pcb.footprints.items():
        for p in f.pads:
            if p.net_id and not (p.net_name or '').startswith('unconnected-') and p.pad_type != 'np_thru_hole':
                count[p.net_id] += 1
                stand[p.net_id].add(ref)
    joins, split, connectors, alone, works, later = [], {}, set(), set(), set(), []
    for ref, f in pcb.footprints.items():
        pads = [p for p in non_aperture_pads(f) if count.get(p.net_id, 0) > 1 and p.pad_type != 'np_thru_hole']
        nets = sorted(_nets(pads))
        joins += [[n] for n in nets]
        kind = classify_part(f, ref).name
        connector = kind in ('edge_receptacle', 'connector_affinity') or _prefix(unqualified_ref(ref)) in CONN_PREFIX_MED
        connectors |= {ref} if connector else set()
        if len(nets) == 1 and kind != 'testpoint':
            alone.add(nets[0])
        if not connector and (len(nets) > 2 or len(nets) == 2 and is_decoupling_cap(f, ref)):
            # (the nets that have both a ground and a supply beside them on a chip, or a supply across a capacitor)
            fed = {'ground', 'supply'} if len(nets) > 2 else {'supply'}
            works |= {n for n in nets if fed <= {role.get(m) for m in nets if m != n}}
        if len(nets) < 2:
            continue
        what = sorted(str(role.get(n)) for n in nets)
        if len(nets) == 2 and (what == ['ground', 'ground'] or is_decoupling_cap(f, ref) and what != ['ground', 'supply']):
            continue
        if ref in barrier:
            named = [{str(n) for n in side} for side in barrier[ref]['sides']]
            sides = [[p for p in pads if str(p.pad_number) in side] for side in named]
            sides = [s for s in sides if s]
        elif told is not None:
            sides = [pads]
        else:
            sides = _sides(ref, f, pads, role, connector)
            if sides is None:
                later.append((ref, f, pads))
                continue
        if len(sides) > 1:
            split[ref] = sides
        joins += [[p.net_id for p in s] for s in sides]
    joined = lambda: _joined(joins, [[s[0].net_id for s in sides] for ref, sides in split.items() if ref not in connectors], alone - works)      # noqa: E731
    up, both = joined()
    if later:
        # (a net that no other part joins to anything says nothing against it)
        many = collections.Counter(map(up.root, list(up)))
        for ref, f, pads in later:
            sides = _sides(ref, f, pads, role, False, lambda g, s: up.root(g) == up.root(s) or min(many[up.root(g)], many[up.root(s)]) < 2)
            if len(sides) > 1:
                split[ref] = sides
            joins += [[p.net_id for p in s] for s in sides]
        up, both = joined()
    split = {ref: [[p for p in s if p.net_id not in both] for s in sides] for ref, sides in split.items()}
    pieces = collections.defaultdict(set)
    for n in list(up):
        pieces[up.root(n)].add(n)
    largest = lambda nets: sorted((n for n in nets if role.get(n) == 'ground' and len(stand[n]) > 1), key=lambda n: (-count[n], n))     # noqa: E731
    pieces = sorted(pieces.values(), key=lambda s: (-max((count[n] for n in largest(s)), default=0), -sum(count[n] for n in s), min(s)))
    at = {n: k for k, s in enumerate(pieces) for n in s}
    between = collections.defaultdict(dict)                 # {(piece, piece): {part: mm}}
    for ref, sides in split.items():
        for a in filter(None, sides):
            for b in filter(None, sides):
                i, j = at[a[0].net_id], at[b[0].net_id]
                if i != j:
                    mm = barrier[ref].get('mm') if ref in barrier else None
                    mm = float(mm) if mm else min(_near(p, q) for p in a for q in b)
                    between[i, j][ref] = min(between[i, j].get(ref, math.inf), round(mm, 3))
    # (pieces without a ground that hang on one another are one: nothing is poured over either)
    bare, group = [k for k, s in enumerate(pieces) if k and not largest(s)], _Pieces()
    for k in bare:
        group.root(k)
        for i, j in between:
            if i == k and j in bare:
                group.join(i, j)
    found = [([k], s) for k, s in enumerate(pieces) if not k or largest(s) and len(s) > 1]
    for head in sorted({group.root(k) for k in bare}):
        its = [k for k in bare if group.root(k) == head]
        nets = set().union(*(pieces[k] for k in its))
        parts = set().union(*(stand[n] for n in nets))
        by = {r for (i, j), over in between.items() if i in its and j not in its for r in over}
        if len(nets) > 1 and len(parts) > 1 and (told is not None and by or parts & connectors and by - connectors):
            found.append((its, nets))
    name = {k: m for m, (its, _nets_) in enumerate(found) for k in its}
    parted = collections.defaultdict(dict)
    for (i, j), over in between.items():
        if i in name and j in name and name[i] != name[j]:
            for r, mm in over.items():
                pair = parted[name[i], name[j]]
                pair[r] = min(pair.get(r, math.inf), mm)
    # (a connector's pins say how near two sides may stand there, not how far apart the board keeps them)
    parted = {k: {r: mm for r, mm in v.items() if r not in connectors or r in barrier} for k, v in parted.items()}
    rows = []
    for _its, nets in found:
        own = [pcb.nets[n].name for n in largest(nets)]
        rows.append({'ground': own[0] if own else 'none', 'grounds': own, 'nets': nets, 'parts': set().union(*(stand[n] for n in nets)) if nets else set()})
    ids = {n.name: i for i, n in pcb.nets.items() if n.name}
    for r in rows_told or ():
        nets = {ids[n] for n in r.get('nets') or () if n in ids} | {p.net_id for ref in r.get('parts') or () for p in pcb.footprints[ref].pads}
        if r['ground'] in ids:
            nets.add(ids[r['ground']])
        hit = max(rows, key=lambda d: len(d['nets'] & nets), default=None)
        if hit and hit['nets'] & nets:
            hit['ground'] = r['ground']
            hit['grounds'] = [] if r['ground'] == 'none' else [r['ground'], *(g for g in hit['grounds'] if g != r['ground'])]
    said = next((f for f in (told, rows_told) if f is not None), None)
    return Domains(pcb, rows, parted, said is not None, said.by if said is not None else 'the board itself')
