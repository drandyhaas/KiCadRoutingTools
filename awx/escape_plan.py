"""escape_plan.py -- the board's copper as a track of an array's fanout reads it: whether a track of the fanout's own width
keeps its clearance off every other net's copper (Copper), a ball's own dog-bone via (own_via), a path's points with no leg
shorter than the relayer reads (dedupe). The bus step asks it for a ball's way kept and a pocket's ways out (route_bus)."""

import collections
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
sys.path.insert(0, HERE)
from relayer import TOL as _END_TOL  # noqa: E402


def _pt_seg(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 < 1e-18 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _cross(a, b, c, d):
    o = lambda p, q, r: (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return (o(a, b, c) * o(a, b, d) < 0) and (o(c, d, a) * o(c, d, b) < 0)


def seg_seg(a, b, c, d):
    """the least distance between segments ab and cd"""
    if _cross(a, b, c, d):
        return 0.0
    return min(_pt_seg(a, c, d), _pt_seg(b, c, d), _pt_seg(c, a, b), _pt_seg(d, a, b))


class Copper:
    """The board's copper, binned per millimetre, for one question: does a track from p to q on a layer keep the
    fanout's clearance off every other net's pad on that layer (and every plated hole and NPTH drill), every via, and
    every segment on that layer. `exact`: asked of copper that stands already, not of a place to stand it, as the
    checker asks: a pad by its copper (check_drc.segment_to_pad_copper_distance: a rounded corner is none of its box),
    copper a part draws no wall to the net of its own pad it touches (check_drc.graphic_own_pad_nets), and a gap short
    of the clearance by no more than KiCad's own tolerance kept (net_queries.KICAD_DRC_EPSILON_MM)"""
    CELL = 1.0

    def __init__(self, pcb, track, clear, exact=False):
        from coherent_nets import namer
        self.track, self.clear, self.exact, self.slack, self.drawn = track, clear, exact, 0.0, {}
        if exact:
            from check_drc import graphic_own_pad_nets
            from net_queries import KICAD_DRC_EPSILON_MM
            self.slack, self.drawn = KICAD_DRC_EPSILON_MM, graphic_own_pad_nets(pcb)
        self.net_key = namer(pcb)           # (a net by the whole route's name for it: an escape's Move is named so)
        self.bins = collections.defaultdict(list)
        cell = lambda x: int(math.floor(x / self.CELL))
        for fp in pcb.footprints.values():
            for p in fp.pads:
                if p.pad_type == 'np_thru_hole' and not (p.drill or 0) > 0:
                    continue
                r = max(p.size_x, p.size_y) / 2 + 0.01
                for cx in range(cell(p.global_x - r), cell(p.global_x + r) + 1):
                    for cy in range(cell(p.global_y - r), cell(p.global_y + r) + 1):
                        self.bins[(cx, cy)].append(('pad', p))
        for v in pcb.vias:
            r = v.size / 2
            for cx in range(cell(v.x - r), cell(v.x + r) + 1):
                for cy in range(cell(v.y - r), cell(v.y + r) + 1):
                    self.bins[(cx, cy)].append(('via', v))
        for s in pcb.segments:
            x0, x1 = sorted((s.start_x, s.end_x))
            y0, y1 = sorted((s.start_y, s.end_y))
            r = s.width / 2
            for cx in range(cell(x0 - r), cell(x1 + r) + 1):
                for cy in range(cell(y0 - r), cell(y1 + r) + 1):
                    self.bins[(cx, cy)].append(('seg', s))
        self.cell = cell

    @staticmethod
    def _pad_dist(x, y, p):
        if p.shape == 'circle':
            return max(0.0, math.hypot(p.global_x - x, p.global_y - y) - p.size_x / 2)
        from routing_utils import point_to_pad_rect_dist
        return point_to_pad_rect_dist(x, y, p)

    def seg_clear(self, a, b, layer, nid):
        """(clear, what stopped it)"""
        g = self.track / 2 + self.clear - self.slack
        reach = 1.0
        seen = set()
        cands = []
        x0, x1 = sorted((a[0], b[0]))
        y0, y1 = sorted((a[1], b[1]))
        for cx in range(self.cell(x0 - reach), self.cell(x1 + reach) + 1):
            for cy in range(self.cell(y0 - reach), self.cell(y1 + reach) + 1):
                for kind, o in self.bins.get((cx, cy), ()):
                    if id(o) not in seen:
                        seen.add(id(o))
                        cands.append((kind, o))
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05))
        for kind, o in cands:
            if getattr(o, 'net_id', None) == nid and nid:
                continue
            if kind == 'via':
                if _pt_seg((o.x, o.y), a, b) < o.size / 2 + g:
                    return False, f'via {o.net_id} ({o.x:.2f},{o.y:.2f})'
            elif kind == 'seg':
                if nid in self.drawn.get(id(o), ()):
                    continue
                if o.layer == layer and seg_seg(a, b, (o.start_x, o.start_y), (o.end_x, o.end_y)) < o.width / 2 + g:
                    return False, f'segment {o.net_id} on {o.layer}'
            else:
                p = o
                if p.pad_type == 'np_thru_hole':
                    if _pt_seg((p.global_x, p.global_y), a, b) < (p.drill or 0) / 2 + g:
                        return False, f'hole {p.component_ref}.{p.pad_number}'
                    continue
                on = layer in p.layers or '*.Cu' in p.layers or (p.drill or 0) > 0
                if not on:
                    continue
                if _pt_seg((p.global_x, p.global_y), a, b) > max(p.size_x, p.size_y) + g:
                    continue
                if self.exact:
                    from check_drc import segment_to_pad_copper_distance
                    if segment_to_pad_copper_distance(*a, *b, p) < g:
                        return False, f'pad {p.component_ref}.{p.pad_number}'
                    continue
                for k_ in range(n + 1):
                    q = (a[0] + (b[0] - a[0]) * k_ / n, a[1] + (b[1] - a[1]) * k_ / n)
                    if self._pad_dist(q[0], q[1], p) < g:
                        return False, f'pad {p.component_ref}.{p.pad_number}'
        return True, ''

    def path_clear(self, pts, layer, nid):
        for a, b in zip(pts, pts[1:]):
            ok, _why = self.seg_clear(a, b, layer, nid)
            if not ok:
                return False
        return True


def dedupe(pts):
    """a path's points, those within the relayer's TOL of the one before merged -- the later kept, so the path still
    ends on its exit, and its first point stays the via. A leg shorter than that is no leg: the relayer, walking the
    stub back from its end, reads it and the leg before it as a fork and leaves the end's layer as the fanout laid it
    (an outer ring's dog-bone 6 nm short of the exit line: a 6 nm last leg, its lane held to that layer by the solve)"""
    out = [pts[0]]
    for q in pts[1:]:
        if math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) > _END_TOL:
            out.append(q)
        elif len(out) > 1:
            out[-1] = q
    return out


def own_via(pcb, pad, nid, grid):
    """the ball's dog-bone via: the net's via nearest the ball within a pitch (its gap point, or the ball itself for a
    via in its pad), or None"""
    reach = max(grid.pitch_x, grid.pitch_y) * 0.75
    vs = [v for v in pcb.vias if v.net_id == nid and math.hypot(v.x - pad.global_x, v.y - pad.global_y) <= reach]
    v = min(vs, key=lambda v: math.hypot(v.x - pad.global_x, v.y - pad.global_y)) if vs else None
    return (v.x, v.y) if v is not None else None

