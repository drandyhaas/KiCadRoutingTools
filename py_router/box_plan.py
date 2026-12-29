"""A FEW NETS LAID AGAIN TOGETHER INSIDE A BOX, at half the run's grid.

Where something new has to stand among routes already laid, the routes round it must be laid again, and together: one
after the other each finds the others in its way, and so does a net asked alone while its neighbours stand. The run's
own plan (plan_together) finds the routes of many nets together, whole, on the whole board and the run's grid. Here the
nets' copper is taken up inside a box only -- a track that crosses its border is cut there and keeps what lies beyond --
and planned again by the same plan between what is left of each net. A box is small, so the plan has half the run's
grid at no cost to speak of, and needs it: between the vias of an array a lane fits whose centre has to run on one line,
and the run's grid has no cell on it.

What stands in the box and is not taken up -- pads, the copper the step was handed, locked and held copper, the other
nets' routes -- is a wall to the plan, as on the whole board. The nets keep their own vias and clearances; one of a width of
its own is drawn at the run's track, and at its width where it fits by who keeps the plan (draw_wide)."""
from __future__ import annotations

import copy
from dataclasses import replace

import routing_defaults as defaults


def outside_box(track, box):
    """the parts of a track outside `box` (x0, y0, x1, y1): None where none of it lies inside, else their list, each a
    track of its own that ends on the border"""
    x0, y0, x1, y1 = box
    ax, ay, bx, by = track.start_x, track.start_y, track.end_x, track.end_y
    dx, dy, t0, t1 = bx - ax, by - ay, 0.0, 1.0
    for d, a, lo, hi in ((dx, ax, x0, x1), (dy, ay, y0, y1)):
        if abs(d) < 1e-12:
            if a < lo or a > hi:
                return None
        else:
            u, v = sorted(((lo - a) / d, (hi - a) / d))
            t0, t1 = max(t0, u), min(t1, v)
    if t1 - t0 <= 1e-9:
        return None
    out = []
    for a, b in ((0.0, t0), (t1, 1.0)):
        if b - a > 1e-9:
            part = copy.copy(track)
            part.start_x, part.start_y = (ax, ay) if a <= 0 else (round(ax + dx * a, 6), round(ay + dy * a, 6))
            part.end_x, part.end_y = (bx, by) if b >= 1 else (round(ax + dx * b, 6), round(ay + dy * b, 6))
            part.uuid = None
            out.append(part)
    return out


def draw_wide(pcb_data, config, nets, movable):
    """the tracks of the nets of a width of their own among `nets` that `movable` lets go drawn at that width where it fits
    (rail_widths.widen_rails, as the run draws its plan's)"""
    from plan_together import own_width
    from rail_widths import widen_rails
    wide = [n for n in nets if own_width(config, n) > config.track_width + 1e-9]
    if not wide:
        return
    view = copy.copy(pcb_data)
    view.segments = list(pcb_data.segments)
    pieces = {id(t): ps for t, ps in widen_rails(view, config, wide, skip=lambda s: not movable(s))}
    pcb_data.segments[:] = [p for s in pcb_data.segments for p in pieces.get(id(s), (s,))]
    pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1


def grids(config):
    """the grids a box may be planned at, the finest first: half the run's, no finer than the rescue's, and the run's own"""
    fine = max(min(config.grid_step, defaults.RESCUE_GRID_STEP), config.grid_step / 2)
    return (fine, config.grid_step) if fine < config.grid_step - 1e-9 else (fine,)


def replan_in_box(pcb_data, config, nets, box, net_clearances, movable, grid=None):
    """the copper of the nets `nets` that `movable` (an item -> whether it may be taken up) lets go, taken up inside
    `box` (mm, on the run's grid) and planned again together there, at `grid` or the finest of `grids` -> the plan's report. A
    route the plan does not find is left out: the board holds what it found, and the caller joins the rest or undoes it all"""
    from net_rescue import _replan
    from plan_together import net_pieces
    from plane_pad_tap import make_local_window
    nets, (x0, y0, x1, y1) = set(nets), box
    kept = []
    for s in pcb_data.segments:
        parts = outside_box(s, box) if s.net_id in nets and movable(s) else None
        kept += [s] if parts is None else parts
    pcb_data.segments[:] = kept
    pcb_data.vias[:] = [v for v in pcb_data.vias
                        if not (v.net_id in nets and x0 <= v.x <= x1 and y0 <= v.y <= y1 and movable(v))]
    pcb_data._copper_epoch = getattr(pcb_data, '_copper_epoch', 0) + 1
    # (the plan sees past the box what keeps it off the window's border, which it reads as a board's edge, and the room of a
    # via beside that: the tracks cut at the box's border end there, and a way may start round one of them)
    past = max(config.board_edge_clearance, config.clearance) + config.via_size + config.clearance
    view = make_local_window(pcb_data, (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2 + past, (y1 - y0) / 2 + past)
    # (what a net's copper beyond the box joins is joined: net_pieces reads the part of the board the box holds)
    layers = list(config.layers)
    view._joined_beyond = {n: [seen for _pads, seen in net_pieces(
        pcb_data, n, layers, [s for s in pcb_data.segments if s.net_id == n],
        [v for v in pcb_data.vias if v.net_id == n])] for n in nets}
    return _replan(pcb_data, replace(config, grid_step=grid or grids(config)[0]), sorted(nets), net_clearances, view=view,
                   wide=False)
