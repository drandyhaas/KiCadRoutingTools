"""KICAD_MIRROR_PADS: shared vias for mirrored parts (the bus case).

Two two-column parts at the same place, one on the front and one on the
back, with the same pad positions, are a mirrored part pair: a memory or
bus chip mounted on both faces. Mirroring swaps the columns, so the two
pins of a net sit on one row in opposite columns. Routed pin by pin, each
pad takes its own via and the vias compete for the same room under the
parts.

The pre-pass lays the bus before the main route, with one set of rules:

  1. Groups. The bus nets of a mirrored part pair take one slot each along
     the package centre line, in row order, alternating between two
     staggered via columns; the slot pitch lets one track pass between two
     vias of a column. Every pin escapes inward (pad, straight, one 45
     degree run, straight into the via), so row order equals slot order and
     no two stubs cross. Groups lined up along the cross axis share the slot
     list, and one straight track per net on a routable inner layer joins
     their vias (the trunk).
  2. Back down, after the route (`back_down`): a net that is still open has
     its own shared vias and stubs removed and is routed again without them.

Loose front/back pads of one net (a capacitor under a chip pin, a
connector) are not touched: only mirrored parts fire the pre-pass.

Every via, stub and trunk span is tested against the board's own rules,
the board edge included, and dropped when it does not hold; what is dropped
is left to the router.

`KICAD_MIRROR_PADS=plan` lays the shared vias and routes nothing.

Trunk layer: per trunk span, the routable inner layer (never a forbidden or
plane layer) with the least copper along the span that holds it.
"""
import math


# ---- geometry -------------------------------------------------------------

def _half_extents(pad):
    hx, hy = pad.size_x / 2, pad.size_y / 2
    rr = getattr(pad, 'rect_rotation', 0.0) or 0.0
    if rr:
        r = math.radians(rr)
        c, s = abs(math.cos(r)), abs(math.sin(r))
        hx, hy = hx * c + hy * s, hx * s + hy * c
    return hx, hy


def _on_layer(q, layer):
    return layer in q.layers or '*.Cu' in q.layers


def _all_pads(pcb_data):
    return [p for plist in pcb_data.pads_by_net.values() for p in plist]


def _footprints(pcb_data):
    by_fp = {}
    for p in _all_pads(pcb_data):
        by_fp.setdefault(p.component_ref, []).append(p)
    return by_fp


def _has_own_copper(pcb_data, pad):
    hx, hy = _half_extents(pad)
    for s in pcb_data.segments:
        if s.net_id != pad.net_id:
            continue
        for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            if abs(x - pad.global_x) <= hx + 1e-6 and abs(y - pad.global_y) <= hy + 1e-6:
                return True
    return False


def _pt_box(px, py, cx, cy, hx, hy):
    dx = max(abs(px - cx) - hx, 0.0)
    dy = max(abs(py - cy) - hy, 0.0)
    return math.hypot(dx, dy)


def _pt_seg(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _segs_cross(a, b, c, d):
    d1, d2 = _cross(c, d, a), _cross(c, d, b)
    d3, d4 = _cross(a, b, c), _cross(a, b, d)
    return (d1 * d2 < 0) and (d3 * d4 < 0)


def _seg_seg(a, b, c, d):
    if _segs_cross(a, b, c, d):
        return 0.0
    return min(_pt_seg(*a, *c, *d), _pt_seg(*b, *c, *d),
               _pt_seg(*c, *a, *b), _pt_seg(*d, *a, *b))


def _seg_box(a, b, cx, cy, hx, hy):
    if _pt_box(*a, cx, cy, hx, hy) == 0.0 or _pt_box(*b, cx, cy, hx, hy) == 0.0:
        return 0.0
    cs = [(cx - hx, cy - hy), (cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy)]
    return min(_seg_seg(a, b, cs[i], cs[(i + 1) % 4]) for i in range(4))


def _pad_geom(q):
    """(cx, cy, hx, hy, r): a box (r = 0) or a circle (hx = hy = r)."""
    hx, hy = _half_extents(q)
    if q.shape == 'circle':
        r = min(hx, hy)
        return q.global_x, q.global_y, 0.0, 0.0, r
    return q.global_x, q.global_y, hx, hy, 0.0


def _pad_dist_pt(q, x, y):
    cx, cy, hx, hy, r = _pad_geom(q)
    return max(_pt_box(x, y, cx, cy, hx, hy) - r, 0.0)


def _pad_dist_seg(q, a, b):
    cx, cy, hx, hy, r = _pad_geom(q)
    return max(_seg_box(a, b, cx, cy, hx, hy) - r, 0.0)


def _zone_nets(pcb_data):
    from kicad_parser import pour_zones
    return {z.net_id for z in pour_zones(getattr(pcb_data, 'zones', []) or [])}


# ---- obstacles ------------------------------------------------------------

class _Board:
    """The copper a candidate must clear, gathered once per plan."""

    def __init__(self, pcb_data, config):
        self.pcb = pcb_data
        self.cfg = config
        self.pads = _all_pads(pcb_data)
        self.vias = list(pcb_data.vias)        # (other nets filtered per test)
        self.segs = list(pcb_data.segments)
        self.planned = []                       # copper planned in this run
        self.behind = 0
        bb = pcb_data.board_info.board_bounds if pcb_data.board_info else None
        self.bounds = bb
        self.edge = config.board_edge_clearance or config.clearance
        # The board's copper-to-HOLE floor (min_hole_clearance): a new via's
        # drill is held that far off every other net's copper, which binds
        # over ring + clearance when the drill is large against the ring.
        try:
            from obstacle_map import resolve_hole_clearance
            self.hole = float(resolve_hole_clearance(pcb_data, config) or 0.0)
        except Exception:
            self.hole = float(getattr(config, 'hole_clearance', 0.0) or 0.0)
        # The board's copper-web floor (#406/#1187): a via that touches a
        # same-net pad overlaps it by at least this much or stays off it,
        # never a sliver between. The floor the board is GRADED at: the
        # declared min_connection / min_track_width, which the writeback
        # lowers to the run's track width and thinnest track (shipped=True).
        # A board that declares neither still gets the writeback's floor, so
        # a ring that only touches the pad (overlap 0) is refused there too.
        try:
            from fix_kicad_drc_settings import connection_width_floor
            self.web = float(connection_width_floor(
                pcb_data, getattr(config, 'track_width', None), shipped=True) or 0.0)
        except Exception:
            self.web = 0.0
        # Every pair is priced by the board's rules through the resolver
        # (classes of BOTH nets, .kicad_dru layer/scoped/track rules, pad
        # overrides); the prefilter reaches the widest pair value.
        self.span = 3.0 + max(0.0, config.max_pair_clearance() - config.clearance)

    def _pad_clr(self, q, net_id, layer, clr, kind):
        return self.cfg.pad_pair_clearance(q, net_id, layer, base=clr, other_type=kind)

    def _hole_need(self, ring_need, extra=0.0, drill=None):
        """Centre distance a new via keeps from other-net copper: the ring
        at `ring_need`, or the drill at the hole floor, whichever is more."""
        dr = (drill or self.cfg.via_drill) / 2
        return max(ring_need + extra, dr + self.hole)

    def _near(self, items, x, y, span, key):
        return [o for o in items if abs(key(o)[0] - x) <= span and abs(key(o)[1] - y) <= span]

    def via_ok(self, net_id, x, y, clr, size=None):
        """`size` (diameter, drill) tests a via other than the run's."""
        cfg = self.cfg
        vr, dr = cfg.via_size / 2, cfg.via_drill / 2
        if size:
            vr, dr = size[0] / 2, size[1] / 2
        if self.bounds:
            x0, y0, x1, y1 = self.bounds
            m = vr + self.edge
            if x < x0 + m or x > x1 - m or y < y0 + m or y > y1 - m:
                return False
        span = self.span
        h2h = cfg.hole_to_hole_clearance
        for q in self.pads:
            hx, hy = _half_extents(q)
            if abs(q.global_x - x) > span + hx or abs(q.global_y - y) > span + hy:
                continue
            qd = getattr(q, 'drill', 0) or 0
            if qd > 0 and math.hypot(q.global_x - x, q.global_y - y) < dr + qd / 2 + h2h - 1e-9:
                return False
            if q.net_id == net_id:
                # Same net: no clearance, but a ring that only grazes the pad
                # joins it through a web narrower than the board's floor.
                if any(l in cfg.layers or l == '*.Cu' for l in q.layers):
                    d = _pad_dist_pt(q, x, y)
                    if vr - self.web + 1e-9 < d < vr + WEB_GAP:
                        return False
                continue
            if not any(l in cfg.layers or l == '*.Cu' for l in q.layers):
                continue
            c = self._pad_clr(q, net_id, None, clr, 'via')
            need = self._hole_need(vr + c, self.cfg.via_hole_extra(c, pad=q), 2 * dr)
            if _pad_dist_pt(q, x, y) < need - 1e-9:
                return False
        for v in self.vias + [o for o in self.planned if o[0] == 'via']:
            vx, vy, vsize, vdrill, vnet = (v.x, v.y, v.size, v.drill, v.net_id) \
                if not isinstance(v, tuple) else v[1:]
            if abs(vx - x) > span or abs(vy - y) > span:
                continue
            d = math.hypot(vx - x, vy - y)
            if d < dr + vdrill / 2 + h2h - 1e-9:
                return False
            # Another net's via: ring to ring at clearance, and each drill
            # off the other's ring at the hole floor.
            if vnet != net_id and d < max(vr + vsize / 2 + self.cfg.pair_clearance(
                                              net_id, vnet, kind='stack', base=clr),
                                          dr + vsize / 2 + self.hole,
                                          vr + vdrill / 2 + self.hole) - 1e-9:
                return False
        for s in self.segs + [o for o in self.planned if o[0] == 'seg']:
            if isinstance(s, tuple):
                _, a, b, w, layer, snet = s
            else:
                a, b, w, layer, snet = ((s.start_x, s.start_y), (s.end_x, s.end_y),
                                        s.width, s.layer, s.net_id)
            if snet == net_id or layer not in cfg.layers:
                continue
            if (min(a[0], b[0]) > x + span or max(a[0], b[0]) < x - span
                    or min(a[1], b[1]) > y + span or max(a[1], b[1]) < y - span):
                continue
            c = self.cfg.pair_clearance(net_id, snet, layer, base=clr)
            need = self._hole_need(vr + c, self.cfg.via_hole_extra(c), 2 * dr)
            if _pt_seg(x, y, *a, *b) < need + w / 2 - 1e-9:
                return False
        return True

    def stub_ok(self, net_id, a, b, w, layer, clr, own_pad):
        hw = w / 2
        span = self.span + math.hypot(b[0] - a[0], b[1] - a[1])
        for q in self.pads:
            if q is own_pad:
                continue
            hx, hy = _half_extents(q)
            if abs(q.global_x - a[0]) > span + hx or abs(q.global_y - a[1]) > span + hy:
                continue
            qd = getattr(q, 'drill', 0) or 0
            if qd > 0 and q.net_id != net_id and \
                    _pt_seg(q.global_x, q.global_y, *a, *b) < qd / 2 + self.hole + hw - 1e-9:
                return False     # a drill (NPTH too) at the board's hole floor
            if q.net_id == net_id or not _on_layer(q, layer):
                continue
            if _pad_dist_seg(q, a, b) < hw + self._pad_clr(q, net_id, layer, clr, 'track') - 1e-9:
                return False
        for v in self.vias + [o for o in self.planned if o[0] == 'via']:
            vx, vy, vsize, vdrill, vnet = (v.x, v.y, v.size, v.drill, v.net_id) \
                if not isinstance(v, tuple) else v[1:]
            if vnet == net_id or abs(vx - a[0]) > span or abs(vy - a[1]) > span:
                continue
            # Ring at clearance, and the drill at the board's hole floor.
            cv = self.cfg.pair_clearance(net_id, vnet, layer, base=clr)
            if _pt_seg(vx, vy, *a, *b) < max(vsize / 2 + cv, vdrill / 2 + self.hole) + hw - 1e-9:
                return False
        for s in self.segs + [o for o in self.planned if o[0] == 'seg']:
            if isinstance(s, tuple):
                _, c, d, sw, sl, snet = s
            else:
                c, d, sw, sl, snet = ((s.start_x, s.start_y), (s.end_x, s.end_y),
                                      s.width, s.layer, s.net_id)
            if snet == net_id or sl != layer:
                continue
            if (min(c[0], d[0]) > a[0] + span or max(c[0], d[0]) < a[0] - span
                    or min(c[1], d[1]) > a[1] + span or max(c[1], d[1]) < a[1] - span):
                continue
            if _seg_seg(a, b, c, d) < hw + sw / 2 + self.cfg.pair_clearance(
                    net_id, snet, layer, kind='track', base=clr) - 1e-9:
                return False
        return True


WEB_GAP = 0.005       # mm of air that keeps a via ring off a same-net pad (no contact, no web)
MIN_PADS = 8          # pads of a part that can be half of a group
RAIL_PADS = 16        # an open net on more pads keeps its own shared vias
DEBUG = False
_STATE = '_mirror_pads'
_COUNT = {'groups': 0, 'vias': 0, 'stubs': 0, 'trunks': 0,
          'no_site': 0, 'nets': 0}


# ---------------------------------------------------------------- geometry

def _key(x, y):
    return (round(x, 2), round(y, 2))


def _layers(config):
    """(front, back, trunk layer or None). The run's layer list is not in
    stack order: a plane layer may follow the back layer."""
    names = list(config.layers)
    front = 'F.Cu' if 'F.Cu' in names else names[0]
    back = 'B.Cu' if 'B.Cu' in names else names[-1]
    trunks = _trunk_layers(config, front, back)
    return front, back, (trunks[0] if trunks else None)


def _trunk_layers(config, front, back):
    """Candidate trunk layers: the routable inner layers. The trunk takes a
    track, so a forbidden (plane) layer is never one."""
    return [l for l in config.routable_layers() if l not in (front, back)]


def _fires(config):
    """The pre-pass runs when a trunk layer exists."""
    front, back, _ = _layers(config)
    return bool(_trunk_layers(config, front, back))


def _copper_along(pl, pcb_data, layer, nid, a, b, margin):
    """Other nets' track pieces on `layer` inside the span's box."""
    x0, x1 = min(a[0], b[0]) - margin, max(a[0], b[0]) + margin
    y0, y1 = min(a[1], b[1]) - margin, max(a[1], b[1]) + margin

    def hit(p, q):
        return not (max(p[0], q[0]) < x0 or min(p[0], q[0]) > x1
                    or max(p[1], q[1]) < y0 or min(p[1], q[1]) > y1)
    n = sum(1 for sg in pcb_data.segments if sg.layer == layer and sg.net_id != nid
            and hit((sg.start_x, sg.start_y), (sg.end_x, sg.end_y)))
    n += sum(1 for e in pl.board.planned if e[0] == 'seg' and e[4] == layer and e[5] != nid
             and hit(e[1], e[2]))
    return n


def _uv(p, axis):
    return (p.global_x, p.global_y) if axis == 0 else (p.global_y, p.global_x)


def _xy(u, v, axis):
    return (u, v) if axis == 0 else (v, u)


def _snap_up(v, g):
    return math.ceil(v / g - 1e-6) * g


def _length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


class _Plan:
    """The rules, the edge and what is laid so far, for all three steps."""

    def __init__(self, pcb_data, config):
        from check_drc import BoardEdgeGate, laid_copper_edge_clearance
        self.board = _Board(pcb_data, config)
        # The real outline (arcs, notches, cut-outs) at the board's own rule.
        self.gate = BoardEdgeGate(pcb_data, max(self.board.edge, laid_copper_edge_clearance(
            pcb_data, config.clearance)))
        # The copper the board forbids outside the obstacle map: rule-area /
        # net keep-outs, filled copper graphics and .kicad_dru hole rules,
        # read by the same gates the other pre-route passes use.
        from check_drc import FilledCopperGate, HoleRuleGate, copper_keepout_gate
        self.cfg = config
        self.ko = copper_keepout_gate(pcb_data)
        self.filled = FilledCopperGate(pcb_data)
        self.holes = HoleRuleGate(pcb_data, getattr(config, 'rules', None))
        self._hv, self._hs = [], []       # planned copper the hole gate reads
        if self.holes:
            self.holes.watch(vias=self._hv, segments=self._hs)
        self.bones = []
        self.taken = set()                # id(pad) with a stub
        self.stats = dict.fromkeys(_COUNT, 0)

    def _clr(self, nid, clr):
        return lambda sh: self.cfg.pair_clearance(nid, sh.net_id, sh.layer, base=clr)

    def via_ok(self, nid, x, y, clr, size):
        if not (self.board.via_ok(nid, x, y, clr, size=size)
                and not self.gate.via_refused(x, y, size[0])):
            return False
        if self.filled and self.filled.via_hit(x, y, size[0], nid, self._clr(nid, clr)):
            return False
        if self.ko or self.holes:
            from kicad_parser import Via
            v = Via(x=x, y=y, size=size[0], drill=size[1], layers=['F.Cu', 'B.Cu'], net_id=nid)
            if self.ko and self.ko(vias=[v]):
                return False
            if self.holes:
                if self.holes.via_why(x, y, size[0], size[1], nid):
                    return False
        return True

    def path_ok(self, nid, pts, w, layer, clr, pad):
        for a, b in zip(pts, pts[1:]):
            if self.gate.segment_refused(*a, *b, w)                     or not self.board.stub_ok(nid, a, b, w, layer, clr, pad):
                return False
            if self.filled and self.filled.segment_hit(*a, *b, w, layer, nid,
                                                       self._clr(nid, clr)):
                return False
            if self.ko:
                from kicad_parser import Segment
                if self.ko(segments=[Segment(start_x=a[0], start_y=a[1], end_x=b[0],
                                             end_y=b[1], width=w, layer=layer, net_id=nid)]):
                    return False
            if self.holes and self.holes.segment_why(*a, *b, w, layer, nid):
                return False
        return True

    def bone(self, nid, kind):
        b = {'net': nid, 'kind': kind, 'via': None, 'segs': [], 'pads': []}
        self.bones.append(b)
        return b

    def lay_via(self, bone, x, y, size):
        self.board.planned.append(('via', x, y, size[0], size[1], bone['net']))
        bone['via'] = (x, y, size[0], size[1])
        self._hv.append({'x': x, 'y': y, 'size': size[0], 'drill': size[1],
                         'net_id': bone['net']})

    def lay_path(self, bone, pts, w, layer, pad=None):
        for a, b in zip(pts, pts[1:]):
            self.board.planned.append(('seg', a, b, w, layer, bone['net']))
            self._hs.append({'start': a, 'end': b, 'width': w, 'layer': layer,
                             'net_id': bone['net']})
            bone['segs'].append((a, b, w, layer))
        if pad is not None:
            bone['pads'].append(pad)
            self.taken.add(id(pad))

    def drop(self, bone):
        """A via nothing came to use."""
        x, y, s, d = bone['via']
        self.board.planned.remove(('via', x, y, s, d, bone['net']))
        self._hv[:] = [v for v in self._hv if (v['x'], v['y'], v['net_id'])
                       != (x, y, bone['net'])]
        self.bones.remove(bone)


def _via_sizes(config, pcb_data):
    return [(config.via_size, config.via_drill)]




# ------------------------------------------------------------------ groups

def _columns(pads):
    """(axis, [column coordinate low, high]) of a two-column part, or None.
    axis 0: the columns are apart in x and the rows run along y."""
    for axis in (0, 1):
        cs = sorted({round(p.global_x if axis == 0 else p.global_y, 2) for p in pads})
        if len(cs) == 2:
            other = {round(p.global_y if axis == 0 else p.global_x, 2) for p in pads}
            if len(other) * 2 >= len(pads):
                return axis, cs
    return None


def find_groups(pcb_data, config, by_fp=None):
    """[(front ref, back ref, axis, (c_low, c_high))]: two-column parts on
    the two outer layers whose pads sit at the same places."""
    by_fp = by_fp if by_fp is not None else _footprints(pcb_data)
    front, back, _ = _layers(config)
    sides = {front: {}, back: {}}
    for ref, pads in by_fp.items():
        if len(pads) < MIN_PADS:
            continue
        layers = {l for p in pads for l in p.layers}
        if any(getattr(p, 'drill', 0) for p in pads):
            continue
        for side in (front, back):
            if side in layers and not ({front, back} - {side}) & layers:
                sides[side][frozenset(_key(p.global_x, p.global_y) for p in pads)] = ref
    out = []
    for sig, fref in sides[front].items():
        bref = sides[back].get(sig)
        if bref is None:
            continue
        cols = _columns(by_fp[fref])
        if cols:
            out.append((fref, bref, cols[0], tuple(cols[1])))
    return sorted(out)


def _lined_up(groups, by_fp):
    """Groups lined up along the cross axis: same axis, same row extent."""
    out = {}
    for fref, bref, axis, cols in groups:
        vs = [_uv(p, axis)[1] for p in by_fp[fref]]
        out.setdefault((axis, round(min(vs), 2), round(max(vs), 2)), []).append(
            (fref, bref, axis, cols))
    return [sorted(g, key=lambda t: t[3][0]) for _, g in sorted(out.items())]


def _bus_nets(line, by_fp, net_ids, zones):
    """{net_id: [(group index, pad, is_front)]}: nets with one pin per part,
    on both parts of a group at different places or in two groups or more.
    A net whose two pins face each other at the same place is a plain pair."""
    wanted = set(net_ids) - set(zones)
    seen = {}
    for i, (fref, bref, _axis, _cols) in enumerate(line):
        for ref, is_front in ((fref, True), (bref, False)):
            for p in by_fp[ref]:
                if p.net_id in wanted and p.net_id:
                    seen.setdefault(p.net_id, []).append((i, p, is_front))
    bus = {}
    for nid, hits in seen.items():
        per_part = {}
        for i, _p, f in hits:
            per_part[(i, f)] = per_part.get((i, f), 0) + 1
        if max(per_part.values()) > 1:
            continue                      # several pins on one part: a supply
        if len({i for i, _, _ in hits}) >= 2:
            bus[nid] = hits
            continue
        fronts = {_key(p.global_x, p.global_y) for _, p, f in hits if f}
        backs = {_key(p.global_x, p.global_y) for _, p, f in hits if not f}
        if fronts and backs and not fronts & backs:
            bus[nid] = hits
    return bus


def _slots(line, bus):
    """Bus nets in slot order: by row, then by the column of the front pin
    (a back pin counts as the column it mirrors to), then by name."""
    axis = line[0][2]
    keys = {}
    for nid, hits in bus.items():
        best = None
        for i, p, is_front in hits:
            u, v = _uv(p, axis)
            cols = line[i][3]
            low = abs(u - cols[0]) < abs(u - cols[1])
            side = 0 if low == is_front else 1
            k = (round(v, 2), side, p.net_name or '')
            if best is None or k < best:
                best = k
        keys[nid] = best
    return sorted(bus, key=lambda n: keys[n])


def _stub_points(pu, pv, hu, cu, vv, g, lead):
    """Pad centre, straight inward, one 45 degree run, straight into the via."""
    s = 1.0 if cu > pu else -1.0
    bu = pu + s * (hu + lead)
    bu = (math.ceil(bu / g - 1e-6) if s > 0 else math.floor(bu / g + 1e-6)) * g
    dv = vv - pv
    eu = bu + s * abs(dv)
    if (cu - eu) * s < -1e-9:
        return None                       # no room for the 45 degree run
    pts = [(pu, pv), (bu, pv)]
    if abs(dv) > 1e-6:
        pts.append((eu, vv))
    if abs(cu - eu) > 1e-6:
        pts.append((cu, vv))
    return pts


def _trunk_paths(a, b, axis, lead, pitch, g):
    """The straight span first, then the span moved sideways by up to one
    grid step short of the slot pitch, with a 45 degree run at each end
    past the via columns."""
    yield [a, b]
    (au, av), (bu, bv) = _xy(*a, axis), _xy(*b, axis)
    if abs(av - bv) > 1e-6:
        return
    s = 1.0 if bu > au else -1.0
    k = 1
    while k * g < pitch - 1e-9:
        for off in (k * g, -k * g):
            u1, u2 = au + s * lead, bu - s * lead
            if (u2 - u1) * s <= 2 * abs(off):
                continue
            yield [_xy(u, v, axis) for u, v in (
                (au, av), (u1, av), (u1 + s * abs(off), av + off),
                (u2 - s * abs(off), av + off), (u2, av), (bu, bv))]
        k += 1


def _joined(pcb_data, nid, a, b, layer):
    for s in pcb_data.segments:
        if s.net_id != nid or s.layer != layer:
            continue
        e = ((s.start_x, s.start_y), (s.end_x, s.end_y))
        if all(min(math.hypot(q[0] - x, q[1] - y) for x, y in e) < 1e-3 for q in (a, b)):
            return True
    return False


def _plan_groups(pl, pcb_data, config, net_ids, by_fp):
    groups = find_groups(pcb_data, config, by_fp)
    front, back, _ = _layers(config)
    trunk_layers = _trunk_layers(config, front, back)
    if not groups or not _fires(config):
        return
    board, stats = pl.board, pl.stats
    zones = _zone_nets(pcb_data)
    g = config.grid_step
    sizes = _via_sizes(config, pcb_data)
    size = sizes[0]
    for line in _lined_up(groups, by_fp):
        bus = _bus_nets(line, by_fp, net_ids, zones)
        if not bus:
            continue
        axis = line[0][2]
        order = _slots(line, bus)
        clr = max(config.get_net_clearance(n) for n in order)
        wmax = max(config.get_net_track_width(n, l) for n in order
                   for l in [front, back] + trunk_layers)
        # One track passes between two vias of a column: ring at clearance
        # or drill at the hole floor, whichever is more, plus half a track.
        pitch = _snap_up(max(size[0] / 2 + clr, size[1] / 2 + board.hole) + wmax / 2, g)
        # The next slot is in the other column: ring to ring and hole to hole.
        need = max(size[0] + clr, size[1] + config.hole_to_hole_clearance,
                   size[0] / 2 + size[1] / 2 + board.hole)
        du = _snap_up(math.sqrt(max(need * need - pitch * pitch, 0.0)), g) if need > pitch else 0.0
        du = max(du, g)
        rows = [_uv(p, axis)[1] for hits in bus.values() for _, p, _ in hits]
        allv = [_uv(p, axis)[1] for p in by_fp[line[0][0]]]
        span = (len(order) - 1) * pitch
        v0 = (min(rows) + max(rows)) / 2 - span / 2
        v0 = min(max(v0, min(allv)), max(max(allv) - span, min(allv)))
        v0 = _snap_up(v0, g)
        slot_v = {n: v0 + k * pitch for k, n in enumerate(order)}
        slot_c = {n: k % 2 for k, n in enumerate(order)}
        placed = {}                               # (group index, net) -> (x, y)
        bone_at = {}
        todo = []
        for i, (_fref, _bref, _axis, cols) in enumerate(line):
            c0 = round(((cols[0] + cols[1]) / 2 - du / 2) / g) * g
            fired = False
            for nid in order:
                hits = [(p, f) for j, p, f in bus[nid] if j == i]
                if not hits:
                    continue
                cu, vv = c0 + slot_c[nid] * du, slot_v[nid]
                x, y = _xy(cu, vv, axis)
                free = [(p, f) for p, f in hits if not _has_own_copper(pcb_data, p)]
                held = [v for v in pcb_data.vias if v.net_id == nid
                        and abs(v.x - x) < 1e-3 and abs(v.y - y) < 1e-3]
                if held:
                    placed[(i, nid)] = (x, y)
                    bone_at[(i, nid)] = pl.bone(nid, 'group')
                elif free:
                    nclr = config.get_net_clearance(nid)
                    use = next((s for s in sizes if pl.via_ok(nid, x, y, nclr, s)), None)
                    if use is None:
                        stats['no_site'] += 1
                        continue
                    bone_at[(i, nid)] = pl.bone(nid, 'group')
                    pl.lay_via(bone_at[(i, nid)], x, y, use)
                    placed[(i, nid)] = (x, y)
                    fired = True
                else:
                    continue
                todo.extend((i, nid, p, f, cu, vv) for p, f in free)
            stats['groups'] += bool(fired)
        # Stubs after every via of the line is known.
        for i, nid, p, is_front, cu, vv in todo:
            layer = front if is_front else back
            w = config.get_net_track_width(nid, layer)
            nclr = config.get_net_clearance(nid)
            pu, pv = _uv(p, axis)
            hx, hy = _half_extents(p)
            pts = _stub_points(pu, pv, hx if axis == 0 else hy, cu, vv, g, nclr + w)
            pts = pts and [_xy(u, v, axis) for u, v in pts]
            if not pts or not pl.path_ok(nid, pts, w, layer, nclr, p):
                if DEBUG:
                    print('  no stub', p.component_ref, p.pad_number, p.net_name, pts)
                continue
            pl.lay_path(bone_at[(i, nid)], pts, w, layer, p)
            stats['stubs'] += 1
        # Trunks: one straight inner track per net between consecutive groups.
        trunked = set()
        for nid in order:
            if not trunk_layers:
                break
            at = [placed[(i, nid)] for i in range(len(line)) if (i, nid) in placed]
            nclr = config.get_net_clearance(nid)
            for a, b in zip(at, at[1:]):
                if any(_joined(pcb_data, nid, a, b, l) for l in trunk_layers):
                    continue
                cands = trunk_layers
                if len(cands) > 1:
                    cands = sorted(cands, key=lambda l: (
                        _copper_along(pl, pcb_data, l, nid, a, b, du + pitch), cands.index(l)))
                path = layer = None
                for layer in cands:
                    w = config.get_net_track_width(nid, layer)
                    path = next((pts for pts in _trunk_paths(a, b, axis, du + pitch, pitch, g)
                                 if pl.path_ok(nid, pts, w, layer, nclr, None)), None)
                    if path is not None:
                        break
                if path is None:
                    if DEBUG:
                        print('  no trunk', nid, a, b)
                    continue
                t = pl.bone(nid, 'trunk')
                t['ends'] = (a, b)
                pl.lay_path(t, path, w, layer)
                trunked.update(((nid, _key(*a)), (nid, _key(*b))))
                stats['trunks'] += 1
        # A via without a stub or a trunk span serves nobody.
        for k, bone in bone_at.items():
            if bone['segs']:
                continue
            if bone['via'] is None:
                pl.bones.remove(bone)
            elif (bone['net'], _key(*placed[k])) not in trunked:
                pl.drop(bone)
        stats['vias'] += sum(1 for b in bone_at.values() if b in pl.bones and b['via'])


def plan(pcb_data, config, net_ids, by_fp=None):
    """Returns (bones, stats). A bone: {'net', 'kind' ('group' or
    'trunk'), 'via': (x, y, size, drill) or None, 'segs': [(a, b, width,
    layer)], 'pads': [pad]}."""
    by_fp = by_fp if by_fp is not None else _footprints(pcb_data)
    pl = _Plan(pcb_data, config)
    _plan_groups(pl, pcb_data, config, net_ids, by_fp)
    pl.stats['nets'] = len({b['net'] for b in pl.bones})
    return pl.bones, pl.stats


def detect(pcb_data, config, net_ids, by_fp=None):
    """Bus nets the pre-pass would take (0 = the knob does nothing on the
    board). Lays nothing."""
    by_fp = by_fp if by_fp is not None else _footprints(pcb_data)
    groups = find_groups(pcb_data, config, by_fp)
    if not groups or not _fires(config):
        return 0
    zones = _zone_nets(pcb_data)
    return sum(len(_bus_nets(line, by_fp, net_ids, zones)) for line in _lined_up(groups, by_fp))


def mirror_pads_prepass(pcb_data, config, net_ids, all_vias=None, all_segments=None,
                        verbose=False):
    """Plan the shared vias and lay them as copper of their nets, before the
    obstacle maps are built. `all_vias` / `all_segments` are the run's lists
    of copper to write out. Returns the stats."""
    from kicad_parser import Segment, Via
    bones, stats = plan(pcb_data, config, net_ids)
    front, back, _ = _layers(config)
    used = sorted({sg[3] for bone in bones if bone['kind'] == 'trunk' for sg in bone['segs']})
    trunk = '+'.join(used)
    laid = False
    for bone in bones:
        nid = bone['net']
        if bone['via']:
            x, y, size, drill = bone['via']
            v = Via(x=x, y=y, size=size, drill=drill, layers=[front, back], net_id=nid)
            pcb_data.vias.append(v)
            if all_vias is not None:
                all_vias.append(v)
            laid = True
        for a, b, w, layer in bone['segs']:
            s = Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                        width=w, layer=layer, net_id=nid)
            pcb_data.segments.append(s)
            if all_segments is not None:
                all_segments.append(s)
            laid = True
    if laid:
        from pcb_modification import bump_copper_epoch
        bump_copper_epoch(pcb_data)
    setattr(pcb_data, _STATE, getattr(pcb_data, _STATE, []) + bones)
    for k in _COUNT:
        _COUNT[k] += stats[k]
    print(f"Mirror pads: {stats['groups']} mirrored part pair(s) with {stats['trunks']} "
          f"trunk span(s) on {trunk or '-'}: {stats['vias']} shared via(s), "
          f"{stats['stubs']} stub(s) on {stats['nets']} net(s); without a legal site: "
          f"{stats['no_site']}")
    return stats


# --------------------------------------------------------- join the centre

def join_centres(pcb_data, all_segments=None):
    """After the route: a track of the via's net that ends inside a shared via
    but off its centre is moved to end on the centre.

    The main route stops at the first grid point on the net's own copper, so a
    track can end a grid step short of a shared via's centre. Its end then
    sits at the edge of the drill (and often grazes the pad beside it), and the
    copper joining it is a sliver KiCad grades as connection_width. A short leg
    to the centre does not survive the cleanup (cycle prune drops it: the via
    already joins the track), so the end itself moves. Only ends whose copper
    lies inside the via pad (offset + half width <= via radius) move, and a
    move is kept only when the track's edge stays at least as far from every
    other net's pads, tracks, vias and holes as the old track's edge or the
    via pad's edge already was; no rule value is read.
    Returns the number of ends moved."""
    from single_ended_routing import (_seg_foreign_pad_dist, _seg_foreign_seg_dist,
                                      _seg_foreign_via_dist, _seg_foreign_hole_dist)
    eps = 1e-6

    def gap(nid, x1, y1, x2, y2, layer):
        return min(_seg_foreign_pad_dist(pcb_data, nid, x1, y1, x2, y2, layer),
                   _seg_foreign_seg_dist(pcb_data, nid, x1, y1, x2, y2, layer),
                   _seg_foreign_via_dist(pcb_data, nid, x1, y1, x2, y2, layer),
                   _seg_foreign_hole_dist(pcb_data, nid, x1, y1, x2, y2))

    by_net = {}
    for seg in pcb_data.segments:
        by_net.setdefault(seg.net_id, []).append(seg)
    moved = 0
    for bone in getattr(pcb_data, _STATE, None) or []:
        if not bone['via']:
            continue
        x, y, size, _drill = bone['via']
        r = size / 2
        for seg in by_net.get(bone['net'], []):
            for end in (0, 1):
                px, py = (seg.start_x, seg.start_y) if end == 0 else (seg.end_x, seg.end_y)
                d = math.hypot(px - x, py - y)
                if d <= eps or d + seg.width / 2 > r + eps:
                    continue
                qx, qy = (seg.end_x, seg.end_y) if end == 0 else (seg.start_x, seg.start_y)
                if math.hypot(qx - x, qy - y) <= eps:
                    continue            # would collapse to a point
                before = gap(seg.net_id, px, py, qx, qy, seg.layer)
                after = gap(seg.net_id, x, y, qx, qy, seg.layer)
                # The via's own copper already stands at its centre: the
                # moved track may come as close to other nets as the old
                # track or the via pad already does, never closer.
                via_edge = gap(seg.net_id, x, y, x, y, seg.layer) - r + seg.width / 2
                if after < min(before, via_edge) - eps:
                    continue
                if end == 0:
                    seg.start_x, seg.start_y = x, y
                else:
                    seg.end_x, seg.end_y = x, y
                moved += 1
    if moved:
        from pcb_modification import bump_copper_epoch
        bump_copper_epoch(pcb_data)
        print(f"Mirror pads: {moved} track end(s) inside a shared via moved to its centre")
    return moved


# --------------------------------------------------------------- back down

def _vkey(nid, x, y):
    return (nid, round(x, 3), round(y, 3))


def _skey(nid, a, b, layer):
    e = sorted(((round(a[0], 3), round(a[1], 3)), (round(b[0], 3), round(b[1], 3))))
    return (nid, layer, e[0], e[1])


def open_nets(pcb_data, net_ids):
    """The nets of `net_ids` whose pads are not all joined."""
    from check_connected import check_net_connectivity
    segs, vias, zones = {}, {}, {}
    for s in pcb_data.segments:
        segs.setdefault(s.net_id, []).append(s)
    for v in pcb_data.vias:
        vias.setdefault(v.net_id, []).append(v)
    for z in getattr(pcb_data, 'zones', []) or []:
        zones.setdefault(z.net_id, []).append(z)
    out = []
    for nid in sorted(set(net_ids)):
        pads = pcb_data.pads_by_net.get(nid, [])
        if len(pads) < 2:
            continue
        r = check_net_connectivity(nid, segs.get(nid, []), vias.get(nid, []), pads,
                                   zones.get(nid, []))
        if not r.get('connected'):
            out.append(nid)
    return out


def blockers(pcb_data, config, still_open, bones=None):
    """The bones to take off the board for the open nets: the open net's
    own and the trunk spans ending at a removed via. A rail (more than
    RAIL_PADS pads) keeps its bones: taking one out means routing the whole
    rail again. The bones of a mirrored part pair stay for other nets."""
    bones = getattr(pcb_data, _STATE, []) if bones is None else bones
    out = []

    def rail(nid):
        return len(pcb_data.pads_by_net.get(nid, [])) > RAIL_PADS
    for nid in still_open:
        for bone in bones:
            if bone['kind'] == 'trunk' or rail(bone['net']) or any(bone is b for b in out):
                continue
            if bone['net'] == nid:
                out.append(bone)
    gone = {(b['net'], _key(b['via'][0], b['via'][1])) for b in out if b['via']}
    for bone in bones:
        if bone['kind'] == 'trunk' and any((bone['net'], _key(*e)) in gone
                                           for e in bone['ends']):
            out.append(bone)
    return out


def remove_bones(pcb_data, bones, all_vias=None, all_segments=None):
    """Take the bones' copper off the board and off the lists to write."""
    vk = {_vkey(b['net'], b['via'][0], b['via'][1]) for b in bones if b['via']}
    sk = {_skey(b['net'], a, c, layer) for b in bones for a, c, _w, layer in b['segs']}
    for lst in (pcb_data.vias, all_vias):
        if lst is not None:
            lst[:] = [v for v in lst if _vkey(v.net_id, v.x, v.y) not in vk]
    for lst in (pcb_data.segments, all_segments):
        if lst is not None:
            lst[:] = [s for s in lst if _skey(s.net_id, (s.start_x, s.start_y),
                                               (s.end_x, s.end_y), s.layer) not in sk]
    left = getattr(pcb_data, _STATE, None)
    if left is not None:
        setattr(pcb_data, _STATE, [b for b in left if not any(b is x for x in bones)])
    from pcb_modification import bump_copper_epoch
    bump_copper_epoch(pcb_data)


_KEEP = ('pcb_data', 'config', 'working_obstacles', 'net_obstacles_cache',
         'base_obstacles', 'diff_pair_base_obstacles')


def _ledgers():
    from rip_up_reroute import RUN_LEDGERS
    return RUN_LEDGERS


def _copper_ids(pcb_data):
    out = {}
    for item in list(pcb_data.segments) + list(pcb_data.vias):
        out.setdefault(item.net_id, set()).add(id(item))
    return out


def snapshot(pcb_data, state, lists=()):
    """The board's copper, the run's lists to write and the routing state's
    containers, to put back with `restore`."""
    snap = {'lists': [(lst, list(lst)) for lst in lists if lst is not None],
            'segments': list(pcb_data.segments), 'vias': list(pcb_data.vias),
            'bones': list(getattr(pcb_data, _STATE, [])),
            'ledgers': {k: (getattr(pcb_data, k), getattr(pcb_data, k).copy())
                        for k in _ledgers() if isinstance(getattr(pcb_data, k, None),
                                                          (list, dict, set))},
            'copper': _copper_ids(pcb_data), 'fields': {}, 'values': {}, 'results': {}}
    for name, val in vars(state).items():
        if name in _KEEP or callable(val):
            continue
        if isinstance(val, (list, dict, set)):
            snap['fields'][name] = (val, val.copy())
        elif val is None or isinstance(val, (bool, int, float, str)):
            snap['values'][name] = val
    for r in list(state.routed_results.values()) + list(state.results):
        if isinstance(r, dict):
            snap['results'][id(r)] = (r, dict(r))
    return snap


def restore(pcb_data, state, snap):
    """Back to the snapshot, in place: the containers keep their identity
    for everyone who holds them. The obstacle map follows for every net
    whose copper differed."""
    now = _copper_ids(pcb_data)
    touched = sorted(n for n in set(now) | set(snap['copper'])
                     if now.get(n) != snap['copper'].get(n))
    pcb_data.segments[:] = snap['segments']
    pcb_data.vias[:] = snap['vias']
    for lst, was in snap['lists']:
        lst[:] = was
    setattr(pcb_data, _STATE, list(snap['bones']))
    for k in _ledgers():
        if k not in snap['ledgers'] and hasattr(pcb_data, k):
            delattr(pcb_data, k)
    for holder, held in ((pcb_data, snap['ledgers']), (state, snap['fields'])):
        for name, (obj, was) in held.items():
            if isinstance(obj, list):
                obj[:] = was
            else:
                obj.clear()
                obj.update(was)
            setattr(holder, name, obj)
    for name, val in snap['values'].items():
        setattr(state, name, val)
    for r, was in snap['results'].values():
        r.clear()
        r.update(was)
    from pcb_modification import bump_copper_epoch
    bump_copper_epoch(pcb_data)
    from obstacle_cache import refresh_net_obstacles
    refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                          pcb_data, state.config, [n for n in touched if n])


def keep_back_down(still_open, left):
    """A back down stays only when fewer nets are open after it and none of
    them was connected before it: trading a routed net for an open one is a
    loss even when the count drops."""
    return len(left) < len(still_open) and not set(left) - set(still_open)


def back_down(pcb_data, config, state, net_ids, all_vias=None, all_segments=None,
              route_index=0, cancel_check=None, progress_callback=None):
    """After the route: shared vias and stubs that stand in the way of a net
    that is still open leave the board, and the nets they served and the
    open nets are routed again. One round, kept only when fewer nets are
    open after it and no net that was connected opens: otherwise the board, the lists to write and the routing
    state go back to what they were. Returns the bones removed."""
    if not getattr(pcb_data, _STATE, None):
        return 0
    net_ids = [n for n in net_ids if n not in state.diff_pair_by_net_id]
    still_open = open_nets(pcb_data, net_ids)
    if not still_open:
        return 0
    out = blockers(pcb_data, config, still_open)
    if not out:
        print(f"Mirror pads: {len(still_open)} net(s) open, no shared via beside them")
        return 0
    from rip_up_reroute import rip_up_net
    from obstacle_cache import refresh_net_obstacles
    from reroute_loop import run_reroute_loop
    snap = snapshot(pcb_data, state, (all_vias, all_segments))
    allowed = set(net_ids)
    owners = sorted({b['net'] for b in out})
    # A route that came to rest on a shared via goes with it.
    for nid in owners:
        if nid in state.routed_results:
            saved, _ids, was_in = rip_up_net(
                nid, pcb_data, state.routed_net_ids, state.routed_net_paths,
                state.routed_results, state.diff_pair_by_net_id,
                state.remaining_net_ids, state.results, config,
                state.track_proximity_cache, state.working_obstacles,
                state.net_obstacles_cache, state.ripped_route_layer_costs,
                state.ripped_route_via_positions, state.layer_map)
            if saved is not None and was_in:
                state.successful -= 1
    remove_bones(pcb_data, out, all_vias, all_segments)
    refresh_net_obstacles(state.working_obstacles, state.net_obstacles_cache,
                          pcb_data, config, owners)
    queue = [n for n in still_open if n not in owners] + owners
    names = []
    for nid in queue:
        if nid not in allowed or nid in state.queued_net_ids or nid not in pcb_data.nets:
            continue
        state.reroute_queue.append(('single', pcb_data.nets[nid].name, nid))
        state.queued_net_ids.add(nid)
        names.append(pcb_data.nets[nid].name)
    print(f"Mirror pads: back down for {len(still_open)} open net(s): {len(out)} shared "
          f"via(s)/trunk span(s) of {len(owners)} net(s) removed, re-routing "
          f"{len(names)} net(s): {', '.join(names)}")
    if names:
        run_reroute_loop(state, route_index_start=route_index,
                         cancel_check=cancel_check, progress_callback=progress_callback)
    left = open_nets(pcb_data, net_ids)
    if not keep_back_down(still_open, left):
        restore(pcb_data, state, snap)
        newly = sorted(pcb_data.nets[n].name for n in set(left) - set(still_open)
                       if n in pcb_data.nets)
        why = f"{', '.join(newly)} would open" if newly else "no gain"
        print(f"Mirror pads: open nets {len(still_open)} -> {len(left)} after backing "
              f"down: {why}, the shared vias are back")
        return 0
    print(f"Mirror pads: open nets {len(still_open)} -> {len(left)} after backing down")
    return len(out)
