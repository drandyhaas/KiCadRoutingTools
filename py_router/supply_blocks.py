"""The supplies of a finished board that lie in tracks: each gets a block of an inner layer, as a designer pours it.

    python3 py_router/supply_blocks.py IN.kicad_pcb OUT.kicad_pcb [--track MM]

A chain pours the grounds and one rail or two before it routes, and lays every other supply as tracks: forty pads of a
core supply on nine vias. Poured before the routing they would be filled again by every step and cost the arrays' lanes
their room; on the finished board the room is known, and a block that takes what the signals left costs them nothing.

WHICH: the supplies designers pour by the board's layers and the net's pads (poured_supplies), that have no pour. Not one
with copper that is locked or held (its copper is laid again).

WHERE. The board is read with those rails' tracks and vias out of it, on one raster a layer (CELL_MM): the room of a pour
of the least width, clear of the copper there, the pours there, the board's edge and the printed antennas. For each rail,
the least extended first, each inner layer that carries no ground pour is asked for the piece of room most of its pads
reach (REACH_MM: a via of the pad's own). Its block is what a designer draws: an octagon round each group of those pads,
corridors between the groups along the shortest ways through that piece. It goes to the layer where most pads reach the
body, SHARE of them at least, else the rail stays in tracks.

A layer that is one supply's SHEET (a pour of half the board and more) may be cut into: the block lies above it, and may
part one via of the sheet from its body for every PAYS pads it takes up. No other pour loses ground to a block.

OUT is the board with the blocks above every other pour and those rails' tracks and vias gone: to be routed (route.py
--nets RAILS POURED --max-ripup 0): the other poured nets too, the ground among them, since the rails' new vias can part a
pad of theirs from its pour. The last line, JSON_SUMMARY, holds {"rails": [...], "poured": [...]}; no rail: OUT is IN.
"""
import collections
import copy
import json
import math
import os
import re
import sys

import numpy as np

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

CELL_MM = 0.05
#: pads of a rail this near one another are one group; its outline past them; half a corridor's width (mm)
LINK_MM, RIM_MM, HALF_MM = 5.0, 1.5, 1.5
#: a pad this near (mm) to a body gets into it by a via of its own
REACH_MM = 1.0
#: a rail is poured where this share of its pads reaches one body
SHARE = 0.6
#: the pads a block takes up for each via of the sheet it cuts off
PAYS = 5
#: cells of the raster to a side of one of the corridors' grid
COARSE = 4


def _disc(r):
    k = int(math.ceil(r / CELL_MM))
    x = np.arange(-k, k + 1) * CELL_MM
    return np.hypot(x[:, None], x[None, :]) <= r


class Raster:
    """The board's inner layers on one grid. `centre[layer]`: where a pour of WIDTH can be centred, whatever its net."""

    def __init__(self, pcb, layers, clearance, width, edge, without=()):
        import shapely
        from pour_last import ANTENNA_CLEAR, printed_antennas
        from route_planes import _layer_geometry
        from scipy import ndimage
        x0, y0, x1, y1 = pcb.board_info.board_bounds
        self.x0, self.y0 = x0, y0
        self.shape = (int((x1 - x0) / CELL_MM) + 1, int((y1 - y0) / CELL_MM) + 1)
        self.X = x0 + (np.arange(self.shape[0]) + 0.5) * CELL_MM
        self.Y = y0 + (np.arange(self.shape[1]) + 0.5) * CELL_MM
        self.whole = (0, self.shape[0], 0, self.shape[1])
        self.gap = clearance + width / 2 + CELL_MM / 2
        bare = copy.copy(pcb)
        bare.vias = [v for v in pcb.vias if v.net_id not in without]
        antennas = [g.buffer(ANTENNA_CLEAR) for g in printed_antennas(pcb)]
        self.centre, off = {}, None
        for l in layers:
            g = _layer_geometry(bare, l, 0.0, edge)
            if off is None:
                off = ~self.inside(g['board'].buffer(-edge), self.whole)
            taken = off.copy()
            shapes = [(k, s) for _n, k, s in g['copper']] + [(k, s) for k, s, _c in g['holes']]
            shapes += [('capsule', (s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2)) for s in pcb.segments
                       if s.layer == l and s.net_id not in without]
            for kind, shape in shapes:
                w, on = self.cells(kind, shape)
                taken[w[0]:w[1], w[2]:w[3]] |= on
            areas = antennas + [shapely.Polygon(k['polygon'], k.get('holes') or None).buffer(0) for k in pcb.board_info.keepouts
                                if not k.get('copper_pour_allowed', True) and l in k['layers']]
            for poly in areas:
                w = self.window(*poly.bounds)
                if w[0] < w[1] and w[2] < w[3]:
                    taken[w[0]:w[1], w[2]:w[3]] |= self.inside(poly, w)
            self.centre[l] = ndimage.distance_transform_edt(~taken) * CELL_MM >= self.gap

    def window(self, x0, y0, x1, y1):
        i0, i1 = int((x0 - self.x0) / CELL_MM), int((x1 - self.x0) / CELL_MM) + 1
        j0, j1 = int((y0 - self.y0) / CELL_MM), int((y1 - self.y0) / CELL_MM) + 1
        return max(0, i0), min(self.shape[0], i1), max(0, j0), min(self.shape[1], j1)

    def cells(self, kind, shape):
        """(window, mask) of a 'box' (x0, y0, x1, y1), a 'disc' (x, y, r) or a 'capsule' (x1, y1, x2, y2, r)"""
        if kind == 'box':
            w = self.window(*shape)
            x, y = self.X[w[0]:w[1], None], self.Y[None, w[2]:w[3]]
            return w, (x >= shape[0]) & (x <= shape[2]) & (y >= shape[1]) & (y <= shape[3])
        ax, ay, bx, by, r = (shape[0], shape[1], shape[0], shape[1], shape[2]) if kind == 'disc' else shape
        w = self.window(min(ax, bx) - r, min(ay, by) - r, max(ax, bx) + r, max(ay, by) + r)
        x, y = self.X[w[0]:w[1], None], self.Y[None, w[2]:w[3]]
        dx, dy = bx - ax, by - ay
        length = dx * dx + dy * dy
        t = np.clip(((x - ax) * dx + (y - ay) * dy) / length, 0, 1) if length > 0 else 0.0
        return w, (x - ax - t * dx) ** 2 + (y - ay - t * dy) ** 2 <= r * r

    def inside(self, poly, w):
        import shapely
        shapely.prepare(poly)
        return shapely.contains_xy(poly, *np.meshgrid(self.X[w[0]:w[1]], self.Y[w[2]:w[3]], indexing='ij'))

    def take(self, layer, w, mask):
        """MASK of window W is a pour's ground now: no other's within the clearance"""
        from scipy import ndimage
        i0, i1, j0, j1 = w
        p = int(math.ceil(self.gap / CELL_MM)) + 1
        a0, a1, b0, b1 = max(0, i0 - p), min(self.shape[0], i1 + p), max(0, j0 - p), min(self.shape[1], j1 + p)
        near = np.ones((a1 - a0, b1 - b0), bool)
        near[i0 - a0:i1 - a0, j0 - b0:j1 - b0] = ~mask
        self.centre[layer][a0:a1, b0:b1] &= ndimage.distance_transform_edt(near) * CELL_MM >= self.gap

    def body(self, mask, w, points):
        """(the piece of MASK, a mask of window W, that most of POINTS reach; [which of them do])"""
        from scipy import ndimage
        lab, n = ndimage.label(mask, structure=np.ones((3, 3)))
        k, disc, at = int(REACH_MM / CELL_MM), _disc(REACH_MM), []
        for x, y in points if n else ():
            i, j = int((x - self.x0) / CELL_MM) - w[0], int((y - self.y0) / CELL_MM) - w[2]
            a0, a1, b0, b1 = max(0, i - k), min(lab.shape[0], i + k + 1), max(0, j - k), min(lab.shape[1], j + k + 1)
            on = lab[a0:a1, b0:b1][disc[a0 - i + k:a1 - i + k, b0 - j + k:b1 - j + k]] if a0 < a1 and b0 < b1 else np.zeros(0, int)
            at.append({q for q in np.unique(on).tolist() if q})
        count = collections.Counter(q for s in at for q in s)
        if not count:
            return np.zeros(mask.shape, bool), []
        best = max(count, key=lambda q: (count[q], -q))
        return lab == best, [i for i, s in enumerate(at) if best in s]

    def corridors(self, room, w, groups):
        """[[(x, y)]]: the shortest ways through ROOM, a mask of window W, that join the GROUPS of points"""
        from scipy.sparse import csr_matrix
        from scipy.sparse.csgraph import dijkstra
        n = COARSE
        nx, ny = room.shape[0] // n, room.shape[1] // n
        free = room[:nx * n, :ny * n].reshape(nx, n, ny, n).any(axis=(1, 3))
        ids = np.full(free.shape, -1)
        ids[free] = np.arange(int(free.sum()))
        a, b, cost = [], [], []
        for di, dj in ((1, 0), (0, 1), (1, 1), (1, -1)):
            p = ids[:nx - di, max(0, -dj):ny - max(0, dj)]
            q = ids[di:, max(0, dj):ny - max(0, -dj)]
            on = (p >= 0) & (q >= 0)
            a.append(p[on])
            b.append(q[on])
            cost.append(np.full(int(on.sum()), math.hypot(di, dj)))
        size = int(free.sum())
        graph = csr_matrix((np.concatenate(cost), (np.concatenate(a), np.concatenate(b))), shape=(size, size))
        r = int(math.ceil(REACH_MM / CELL_MM / n))

        def cells(points):
            out = set()
            for x, y in points:
                i, j = int((x - self.x0) / CELL_MM - w[0]) // n, int((y - self.y0) / CELL_MM - w[2]) // n
                near = ids[max(0, i - r):max(0, i + r + 1), max(0, j - r):max(0, j + r + 1)]
                out |= set(near[near >= 0].tolist())
            return sorted(out)
        left = [c for c in map(cells, groups) if c]
        have, where, ways = left.pop(0) if left else [], np.argwhere(free), []
        while left:
            dist, prev, _src = dijkstra(graph, directed=False, indices=have, min_only=True, return_predecessors=True)
            k = min(range(len(left)), key=lambda q: float(dist[left[q]].min()))
            end = min(left[k], key=lambda q: dist[q])
            group = left.pop(k)
            if not np.isfinite(dist[end]):
                continue
            way = [end]
            while prev[way[-1]] >= 0:
                way.append(int(prev[way[-1]]))
            ways.append([(self.x0 + (w[0] + (where[q][0] + 0.5) * n) * CELL_MM, self.y0 + (w[2] + (where[q][1] + 0.5) * n) * CELL_MM)
                         for q in way])
            have = have + way + group
        return ways


def _block(raster, layer, points, width):
    """(how many of POINTS reach the block's body, its outline, its window, the body) of the block for POINTS on LAYER,
    or None where fewer than SHARE of them would"""
    from plane_split_raster import mitred_band, octagon
    from route_planes import _clusters
    from shapely.geometry import Point, Polygon
    from shapely.ops import unary_union
    xs, ys = zip(*points)
    past = RIM_MM + HALF_MM + 1.0
    w = raster.window(min(xs) - past, min(ys) - past, max(xs) + past, max(ys) + past)
    room = raster.centre[layer][w[0]:w[1], w[2]:w[3]]
    piece, on = raster.body(room, w, points)
    if len(on) < SHARE * len(points):
        return None
    groups = sorted(_clusters([points[i] for i in on], LINK_MM), key=lambda g: -len(g))
    shapes = [octagon(g, RIM_MM) for g in groups]
    if len(groups) > 1:
        shapes += [mitred_band(way, HALF_MM) if len(way) > 1 else Point(way[0]).buffer(HALF_MM) for way in raster.corridors(piece, w, groups)]
    whole = unary_union(shapes).buffer(0)
    outline = Polygon(max(getattr(whole, 'geoms', [whole]), key=lambda g: g.area).exterior).simplify(2 * CELL_MM)
    piece, on = raster.body(room & raster.inside(outline.buffer(-width / 2), w), w, points)
    if len(on) < SHARE * len(points):
        return None
    return len(on), outline, w, piece


def plan(pcb, rails, clearance, width, edge):
    """([(net id, layer, outline)], the first above the rest, [what is said of each rail]) for the RAILS (net ids) of the
    finished board PCB"""
    from kicad_parser import pour_zones
    from list_nets import board_grounds
    from plane_split_raster import octagon
    from scipy import ndimage
    from shapely.geometry import Polygon
    copper = pcb.board_info.copper_layers
    zones = [z for z in pour_zones(pcb.zones) if z.net_id and not z.in_footprint and len(z.polygon) > 2]
    grounds = board_grounds(pcb)
    ground = lambda z: z.net_name in grounds                                                 # noqa: E731
    layers = [l for l in copper[1:-1] if not any(z.layer == l and ground(z) for z in zones)]
    x0, y0, x1, y1 = pcb.board_info.board_bounds
    if not layers or not rails:
        return [], []
    raster = Raster(pcb, layers, clearance, width, edge, without=set(rails))
    sheets = {}                 # {layer: [the sheet's net, its vias, how many of them reach its body]}
    for z in sorted((z for z in zones if z.layer in layers), key=lambda z: -(z.priority or 0)):
        poly = Polygon(z.polygon, [h for h in z.holes if len(h) > 2]).buffer(0)
        if poly.area >= (x1 - x0) * (y1 - y0) / 2 and z.layer not in sheets:
            at = [(v.x, v.y) for v in pcb.vias if v.net_id == z.net_id] + [(p.global_x, p.global_y) for p in pcb.pads_by_net.get(z.net_id, ()) if p.drill]
            sheets[z.layer] = [z.net_id, at, len(raster.body(raster.centre[z.layer], raster.whole, at)[1])]
        else:
            w = raster.window(*poly.bounds)
            raster.take(z.layer, w, raster.inside(poly, w))
    points = {n: sorted({(round(p.global_x, 3), round(p.global_y, 3)) for p in pcb.pads_by_net[n] if p.pad_type != 'np_thru_hole'}) for n in rails}
    out, said = [], []
    for n in sorted(rails, key=lambda n: (octagon(points[n], RIM_MM).area, n)):
        name, of, why = pcb.nets[n].name, len(points[n]), []
        got = [(b[0], l in sheets, -b[1].area, l, b) for l in layers for b in (_block(raster, l, points[n], width),) if b]
        for on, _s, _a, l, (_k, outline, w, piece) in sorted(got, key=lambda r: r[:3], reverse=True):
            before = raster.centre[l].copy() if l in sheets else None
            raster.take(l, w, ndimage.binary_dilation(piece, _disc(width / 2 + CELL_MM / 2)))
            lost = 0
            if l in sheets:
                net, at, had = sheets[l]
                now = len(raster.body(raster.centre[l], raster.whole, at)[1])
                lost = had - now
                if lost * PAYS > on:
                    raster.centre[l] = before
                    why.append(f"on {l} its block would part {lost} of {had} vias from {pcb.nets[net].name}'s sheet")
                    continue
                sheets[l][2] = now
            out.append((n, l, [(round(x, 4), round(y, 4)) for x, y in list(outline.exterior.coords)[:-1]]))
            said.append(f"{name}: {l}, {on} of {of} pads at its body, {outline.area:.0f} mm2"
                        + (f", {lost} via(s) of {pcb.nets[sheets[l][0]].name} parted from the sheet" if lost > 0 else '') + ''.join('; ' + w_ for w_ in why))
            break
        else:
            said.append(f"{name}: left in tracks, " + ('; '.join(why) or f"no layer has a piece of room that {SHARE:.0%} of its {of} pads reach"))
    return out, said


def without_copper(text, names):
    """The board's text less the tracks and vias of the nets NAMES"""
    from kicad_parser import find_matching_paren
    ids = {m[1] for n in names for m in [re.search(r'\(net (\d+) "%s"\)' % re.escape(n), text)] if m}
    out, i = [], 0
    for m in re.finditer(r'\n[\t ]+\((?:segment|via|arc)\b', text):
        start = text.index('(', m.start())
        end = find_matching_paren(text, start)
        net = re.search(r'\(net (?:"((?:[^"\\]|\\.)*)"|(\d+))', text[start:end])
        if net and (net[1] in names or net[2] in ids):
            out.append(text[i:m.start()])
            i = end
    return ''.join(out) + text[i:]


def may_pour(pcb, track):
    """(the supplies of PCB designers pour that have no pour, what is said of its other nets, the nets that have one): the
    first this step may pour, and a chain lays them and the last again after it. TRACK: the width of the tracks, in mm, that
    could join a small supply on its own face"""
    from kicad_parser import pour_zones
    from pour_last import like_the_largest
    from poured_supplies import poured_supplies
    poured = {z.net_name for z in pour_zones(pcb.zones) if z.net_id and not z.in_footprint and len(z.polygon) > 2}
    return *poured_supplies(pcb, len(pcb.board_info.copper_layers), track, like_the_largest(pcb)[0], skip=poured), poured


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    import routing_defaults as RD
    from copy_board import copy_siblings
    from fix_kicad_drc_settings import fab_edge_floor, read_project_edge_clearance
    from kicad_parser import is_immutable_copper, parse_kicad_pcb, pcb_uses_name_nets, pour_zones
    from kicad_writer import generate_zone_sexpr
    from pour_last import like_the_largest
    from poured_supplies import supplies_lines
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--track', type=float, default=RD.TRACK_WIDTH, help='the width of the tracks, in mm, that could join a small supply on its own face')
    args = p.parse_args()
    pcb = parse_kicad_pcb(args.input)
    zones = [z for z in pour_zones(pcb.zones) if z.net_id and not z.in_footprint and len(z.polygon) > 2]
    clearance, width, like = like_the_largest(pcb)
    names, why, poured = may_pour(pcb, args.track)
    held = {pcb.nets[c.net_id].name for c in [*pcb.segments, *pcb.vias] if is_immutable_copper(c) and c.net_id in pcb.nets}
    said = supplies_lines([n for n in names if n not in held], why) + [f'{n}: left as it is, some of its copper is locked or held' for n in names if n in held]
    ids = {n.name: i for i, n in pcb.nets.items()}
    edge = max(read_project_edge_clearance(args.input) or 0.0, fab_edge_floor(args.input))
    blocks, more = plan(pcb, [ids[n] for n in names if n not in held], clearance, width, edge)
    said += more
    rails = [pcb.nets[n].name for n, _l, _o in blocks]
    text = open(args.input, encoding='utf-8').read()
    if blocks:
        text = without_copper(text, set(rails))
        top = max((z.priority or 0 for z in zones), default=0)
        add = ''.join('\n' + generate_zone_sexpr(n, pcb.nets[n].name, l, outline, clearance=clearance, min_thickness=width,
                                                 direct_connect=like is None or like.pad_connection != 'thermal',
                                                 use_net_name=pcb_uses_name_nets(pcb), priority=top + len(blocks) - i)
                      for i, (n, l, outline) in enumerate(blocks))
        end = text.rstrip().rindex(')')
        text = text[:end].rstrip() + add + '\n' + text[end:]
    with open(args.output, 'w', encoding='utf-8', newline='') as f:
        f.write(text)
    if os.path.abspath(args.output) != os.path.abspath(args.input):
        copy_siblings(args.input, args.output)
    print('\n'.join('  ' + s for s in said))
    print('JSON_SUMMARY: ' + json.dumps({'rails': rails, 'poured': sorted(poured), 'said': said}), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
