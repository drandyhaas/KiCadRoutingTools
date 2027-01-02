"""way_out.py -- WHETHER A PAD HAS A WAY, looked for point by point through the room between what stands (rust_router/src/way_out.rs): what the step's cage question (route_bus._caged_on) asks first.
That question is put to a raster of a fortieth of a millimetre over a whole view, every layer of it, and then to the route step's map, some hundreds of pads at a time and again after each remedy; and
nearly all of them have a way. Here only the points on the way are asked. Where one is found the other two would say the same; where none is, nothing is said, and they are asked as ever.

WHAT A POINT OF A WAY KEEPS makes it a way for both (Room.asked):
  the raster measures a cell's room from its middle to the middles of the cells on copper: off the truth by half a cell's diagonal. The ball's own view wants a cell to spare beside that
  the map    its points are the map's own, and the map shuts none of them: half a grid cell more off a pad's corner, what a pad asks by itself, a hole off every other hole; off areas and the board's
             edge as much as the screen of the far test keeps (route_bus._screened), which reads them alike"""
import math

import numpy as np

import compiled

POINTS = 4000           # (so many points are asked for one pad's way: one that has it has it within a tenth of that)
SNAP = 0.036            # (mm: how far the route step's finest grid has a point from any place, half a cell's diagonal: where a way changes layers at a via that stands)


class Room:
    """what stands on board copper `a` (route_bus._CageCrop of all of it) for a track and a via of `rung`; `cell` a near view's raster, `view` how far that goes round a pad. With `config`, the route
    step's settings (route_bus._grid_config), a way has to be one on its map too: past `areas` that no copper enters and the board's `edge` (the rings that hold the board, those cut out of it,
    lines drawn inside it). Without, for the rasters alone, which read neither; `square`: for one that reads every pad as the rectangle round it (placement.reachability's slack field)"""

    def __init__(self, a, rung, cell, view, config=None, areas=(), edge=((), (), ()), square=False):
        self.a, self.rung, self.cell, self.view, self.grid, self.g = a, rung, cell, view, config is not None, 0.1 if config is None else config.grid_step
        (track, via, clr), asks, most = rung, np.zeros(len(a.pad_of)), 0.0
        if config is not None:
            from net_queries import pad_on_layer
            from obstacle_map import _via_hole_copper_floor, mask_keep, resolve_hole_clearance
            from kicad_parser import flush_drill_peg, plated_drill_exposed
            from routing_defaults import NPTH_TO_TRACK_CLEARANCE
            self.hole_off = max(NPTH_TO_TRACK_CLEARANCE, resolve_hole_clearance(a.pcb, config), config.board_edge_clearance)           # (copper off a hole with none of its own)
            self.holes = config.via_drill / 2 + config.hole_to_hole_clearance                       # (a via's middle off the edge of any hole)
            self.pad_via = max(clr, _via_hole_copper_floor(config)) + config.via_hole_extra(clr)
            self.cu_via = clr + config.via_hole_extra(clr)
            most = max(self.hole_off, self.holes)

            def beyond(p):
                """what pad p asks beyond the clearance"""
                of = max([config.pad_override_clearance(config.layer_clearance(L, clr, pad=p), p, layer=L) for L in a.layers if pad_on_layer(p, L)] + [mask_keep(p, None, via)])
                if p.drill and (plated_drill_exposed(p) or flush_drill_peg(p)):
                    of = max(of, self.hole_off + (p.drill - min(p.size_x, p.size_y)) / 2)
                return max(0.0, of - clr)
            asks = np.array([beyond(p) for p in a.pad_of], float)
        pads = a.pads
        if square:
            pads = a.pads.copy()
            pads[:, 8] = 0.0
        on, cuts, lines = edge
        rim = [(*p, *q) for ring in (*on, *cuts, *lines) for p, q in zip(ring, ring[1:] + ring[:1])]
        self.its = compiled.WayOut(len(a.layers), a.segs, a.seg_layer, a.seg_net, a.vias, a.via_net, np.array([v.drill or 0.0 for v in a.pcb.vias], float), a.holes, pads, a.pad_mask, a.pad_net, [] if square else a.pad_polys,
                                   asks, np.array([p.drill or 0.0 for p in a.pad_of], float), [*a.keepouts, *areas], rim, list(on), list(cuts), max(track, via) / 2 + max(clr, most) + 1.0)
        self.row = {id(p): n for n, p in enumerate(a.pad_of)}

    def asked(self, step, margin, spare=0.0):
        """(how far the middle of a track stands off a track, a via, a pad, a hole, an area and the board's edge; a via's middle; a via's middle off the edge of a hole) of a way that the raster of cells
        `step` reads with `spare` to spare, and, with `margin` (the screen's), the map's search finds"""
        (track, via, clr), g, half = self.rung, self.g, step * 0.5 ** 0.5 + 1e-6
        t = clr + track / 2 + half + spare
        v = clr + via / 2 + (spare + half if spare else 1e-6)
        if not self.grid:
            return [t] * 5 + [t + 2 * step], [v] * 5 + [v + 2 * step], 0.0
        corner = max(t, math.sqrt(max(0.0, (clr + track / 2 + g / 2) ** 2 - g * g / 2)) + 1e-6)
        area, hole = max(t, clr + margin + track / 2 + half), max(clr + 2 * g, self.hole_off)
        v_cu, v_pad = max(v, via / 2 + self.cu_via + 1e-6, self.holes), max(v, via / 2 + self.pad_via + 1e-6, self.holes)
        v_area = max(v, clr + margin + via / 2 + 1e-6)
        return ([t, t, corner, track / 2 + hole + half, area, area + 2 * step], [v_cu, v_cu, v_pad, max(v_cu, via / 2 + hole + 1e-6), v_area, v_area + 2 * step], self.holes)

    def leave(self, pads, via_wall):
        """[whether a way leads from each of `pads`, of one net, out of the view round it], on the one layer the test of that view begins on; `via_wall` [via] which are walls"""
        half = self.cell * 0.5 ** 0.5 + 1e-6
        (track, via, clr) = self.rung
        t, v = clr + track / 2 + self.cell + half, clr + via / 2 + self.cell + half
        home = [next((n for n, L in enumerate(self.a.layers) if L in p.layers), 0) for p in pads]
        return self.its.out(self.a.seg_keep, via_wall, int(pads[0].net_id), [self.row[id(p)] for p in pads], home, self.view, [t] * 5 + [t + 2 * self.cell], [v] * 5 + [v + 2 * self.cell], half, 0.1, POINTS)

    def into(self, pad, areas, box, step):
        """whether a way leads from `pad` into the fill `areas` [(layer, outline)] in the box `box` of cells `step` across, a track and a via with a cell to spare"""
        half, (track, via, clr) = step * 0.5 ** 0.5 + 1e-6, self.rung
        t, v, at = clr + track / 2 + step + half, clr + via / 2 + step + half, {L: n for n, L in enumerate(self.a.layers)}
        return id(pad) in self.row and self.its.into(self.a.seg_keep, self.a.via_keep, int(pad.net_id), self.row[id(pad)], [(at[L], [(float(q[0]), float(q[1])) for q in ring]) for L, ring in areas if L in at],
                                                     2 * step, [box[0] + step, box[1] + step, box[2] - step, box[3] - step], [t] * 6, [v] * 6, [v + SNAP] * 6, half, 0.1, 50 * POINTS)           # (a way out of a pocket first, often: still a tenth of the raster's work)

    def reach(self, pads, to, box, step, margin, via_wall):
        """[each of `pads`, of one net: 0, or 1 where a way leads from it to one of the pads `to` in the box `box` of cells `step` across, 3 where that one leaves the view round the pad too, as `leave`]"""
        its, far = [self.row[id(p)] for p in pads], [self.row[id(p)] for p in to if id(p) in self.row]
        half, got = step * 0.5 ** 0.5 + 1e-6, [0] * len(its)
        for spare in (self.cell, 0.0):          # (first one the near view reads free too)
            left = [n for n, x in enumerate(got) if not x]
            if left and far:
                t, v, hole = self.asked(step, margin, spare)
                for n, x in zip(left, self.its.to(self.a.seg_keep, via_wall, int(pads[0].net_id), [its[n] for n in left], far, [box[0] + step, box[1] + step, box[2] - step, box[3] - step], self.view,
                                                  t, v, [self.rung[2] + self.rung[1] / 2 + SNAP] * 6, hole, half, self.g, self.grid, half + step, POINTS)):
                    got[n] = x if spare else x & 1
        return got
