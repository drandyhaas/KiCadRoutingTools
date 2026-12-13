"""Optional diff-pair obstruction diagnostics, separate from KiCad parity.

Measure the union of clear intervals on each P parent. Distinct parents
count separately. The projection between the *edges* excludes tangencies.
Approximate rounds by polygons. Test tracks, pads and holes on this layer,
including approaches on either partner. As with CopperIndex, omit pours.
This is geometry, not an electrical model.
"""
import math
from collections import defaultdict


def _merge(intervals):
    merged = []
    for lo, hi in sorted(intervals):
        if hi <= lo:
            continue
        if merged and lo <= merged[-1][1] + 1e-9:
            merged[-1][1] = max(merged[-1][1], hi)
        else:
            merged.append([lo, hi])
    return merged


def _obstacle(kind, obj, p, n):
    net = getattr(obj, 'net_id', None)
    same = net is not None and net in (p.net_id, n.net_id)
    adjoining = False
    if kind == 'seg' and same:
        parent = p if p.net_id == net else n
        adjoining = any(math.hypot(x - u, y - v) < 1e-6
                        for x, y in _ends(parent) for u, v in _ends(obj))
    return dict(kind=kind, net_id=net, uuid=getattr(obj, 'uuid', None),
                same_pair=same, shares_endpoint=adjoining)


def _ends(seg):
    return [(seg.start_x, seg.start_y), (seg.end_x, seg.end_y)]


def _shapes(index, kind, obj, layer):
    from shapely.geometry import LineString, Point
    if kind == 'seg':
        yield LineString(_ends(obj)).buffer(obj.width / 2, quad_segs=48)
    elif kind == 'via':
        yield Point(obj.x, obj.y).buffer(obj.size / 2, quad_segs=48)
    else:
        from check_pads import _copper_geometry
        from net_queries import expand_pad_layers
        from paste_apertures import pad_has_copper
        if pad_has_copper(obj) and layer in expand_pad_layers(obj.layers, index.copper_layers):
            yield _copper_geometry(obj)
        if (obj.drill or 0) > 0:
            from kicad_parser import pad_drill_capsule
            a, b, radius = pad_drill_capsule(obj)
            axis = Point(a) if a == b else LineString((a, b))
            yield axis.buffer(radius, quad_segs=48)


def _pieces(shape):
    if hasattr(shape, 'geoms'):
        for part in shape.geoms:
            yield from _pieces(part)
    elif shape.area > 1e-12:
        yield shape


class CouplingDetail:
    def __init__(self):
        self.rows = []
        self.projected = defaultdict(list)
        self.clear = defaultdict(list)

    def add(self, index, p, n, ends, chk, hits, gap, length):
        from shapely.geometry import Polygon
        from shapely.affinity import affine_transform
        # The clipped endpoints in net_queries are N first and P second.
        u, v, a, b = ends
        x, y = p.start_x, p.start_y
        dx, dy = p.end_x - x, p.end_y - y
        size = math.hypot(dx, dy)
        tx, ty = dx / size, dy / size
        zero = -(tx*x + ty*y)
        lo, hi = sorted(tx*i + ty*j + zero for i, j in (a, b))
        self.projected[id(p)].append((lo, hi))
        row = dict(layer=p.layer, p_uuid=getattr(p, 'uuid', None),
                   n_uuid=getattr(n, 'uuid', None), gap_mm=gap, ends=ends,
                   cross_section=chk, kicad_candidate_mm=length,
                   kicad_hits=[_obstacle(k, o, p, n) for k, o in hits],
                   blocked_intervals=[])
        self.rows.append(row)
        s = 1 if tx*(u[1]-a[1]) - ty*(u[0]-a[0]) >= 0 else -1
        # KiCad's integer parallelism can admit slightly convergent
        # lines. Match the separation independently at both clipped ends.
        start = p.width / 2
        def far_edge(q, r):
            return s * (tx*(q[1]-r[1]) - ty*(q[0]-r[0])) - n.width / 2
        left_edge, right_edge = far_edge(u, a), far_edge(v, b)
        if min(left_edge, right_edge) <= start or hi <= lo:
            row['no_open_gap'] = True
            return
        def pt(t, z):
            return x + t*tx - s*z*ty, y + t*ty + s*z*tx
        strip = Polygon([pt(lo, start), pt(hi, start),
                         pt(hi, right_edge), pt(lo, left_edge)])
        spans = []
        for kind, obj in index.near(p.layer, *strip.bounds):
            if obj is p or obj is n:
                continue
            for shape in _shapes(index, kind, obj, p.layer):
                for piece in _pieces(strip.intersection(shape)):
                    left, _, right, _ = affine_transform(piece, [tx, ty, -ty, tx, zero, 0]).bounds
                    left, right = max(lo, left), min(hi, right)
                    if right - left <= 1e-9:
                        continue
                    spans.append((left, right))
                    row['blocked_intervals'].append(dict(
                        _obstacle(kind, obj, p, n), from_p_start_mm=[left, right]))
        cursor = lo
        for left, right in _merge(spans):
            self.clear[id(p)].append((cursor, left))
            cursor = right
        self.clear[id(p)].append((cursor, hi))

    def report(self):
        def total(by_parent):
            return math.fsum(b - a for spans in by_parent.values() for a, b in _merge(spans))
        projected = total(self.projected)
        clear = total(self.clear)
        return dict(projected_p_mm=projected, clear_p_mm=clear,
                    blocked_p_mm=projected - clear,
                    rejected_kicad_mm=math.fsum(r['kicad_candidate_mm'] for r in self.rows
                                               if r['kicad_hits']), spans=self.rows)
