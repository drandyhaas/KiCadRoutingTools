"""Where a through via may stand on a board, and how far apart those stand that tie a pour's layers together. One answer for the steps that lay vias by a
place and not by a search: the grid and the fence of the planes step (route_planes.py --stitch-vias, --stitch-edge-fence), its return vias beside the signals'
(--add-gnd-vias), and on the finished board the ties of its ground (ground_ties.py), the vias in its hot and large pads (pad_vias.py), those of a patch
(switch_patches.py) and those by which a wide track changes its layer (change_vias.py), and the small ones that are drawn larger where they stand (grow_vias.py).

WHERE (`ViaPlaces`). Clear of the copper of other nets by the clearance of the pair; every hole from the next by the distance between holes, and from other copper by
the board's own distance, which a narrow ring at the clearance does not keep; inside the board's edge less its clearance; outside the areas closed to vias, to every
net's or to this one's; as far from the pads of its own net as the caller asks, and as the board has on record; outside the bands of the design brief. By the settings of a
run, or on a finished board by the board's own rules (`of_board`, finish_rules). A via laid counts for the next, of any net (`take`).

ONE THAT STANDS (`StandingVias`): how large it may be there, or beside there, its tracks led on to it. The same rules, but MEASURED and not read off a map: it lacks a few
hundredths of a millimetre, less than the map's grid is wide; it is not held to itself; and the size is asked for, not given. A place that is open on the map is open to
it too.

WHAT IT DOES TO THE POURS is asked apart, for not every step needs it: `whole` says whether no pour of another net is parted by a via and the tracks to it, or left on a
thread (`leaves_whole`: by the via alone). The last vias of a board ask it, for no step after them mends a supply's pour that one of them has cut. The grid does not: a
route step follows it, which does. And whether a via joins two pours of its own net each step asks in its own way. The grid stands in pours that were drawn a moment ago, so it
asks the model of their fill for room round the via, and KiCad's fill of a copy of the board whether the place is on the plane. The ties stand in KiCad's fill of the finished
board, in the smaller pieces of it too, for those are what they join.

HOW FAR APART (`pitch_at`): a twentieth of the wave that a frequency has in this board.
"""
import collections
import copy
import math

import routing_defaults as RD


def pitch_at(pcb, mhz, floor_mm=1.0):
    """(mm, epsilon_r, whether that is the board's own, mm of a whole wave): a twentieth of the wave of MHZ in the board PCB, what keeps the ground of two layers at one
    potential between two vias (#485). By the LARGEST epsilon_r of its stackup, for that has the shortest wave; by the 4.5 of FR-4 where the board has no stackup. No
    less than FLOOR_MM: nearer than that the distance between holes refuses most places"""
    own = [s.epsilon_r for s in pcb.board_info.stackup or () if s.layer_type in ('core', 'prepreg') and s.epsilon_r]
    er = max(own, default=4.5)
    wave = 299792.458 / (mhz * math.sqrt(er))           # (the speed of light in mm x MHz)
    return max(wave / 20.0, floor_mm), er, bool(own), wave


class ViaPlaces:
    """Where a through via of SIZE and DRILL may stand on the board PCB by the rules of a run's CONFIG, of which `config` is a copy for this via. OFF_PADS: mm from the pads
    of its own net, -1: in them too. BANDS: the keep_away.ViaBandGate of the board, None: by the rules in CONFIG, if there are any. CLASSES {net id: mm}: what the net classes ask, for a CONFIG that nobody
    has told, with the file BOARD its track rules lie by. GRID: mm between the places it is read on, where that is not the CONFIG's"""

    def __init__(self, pcb, config, size, drill, off_pads, bands=None, classes=None, board=None, grid=None):
        from dataclasses import replace
        from keep_away import ViaBandGate
        from net_keepouts import attach
        from routing_config import GridCoord
        if config.rules is not None:
            attach(pcb, config.rules.net_keepouts)          # (the board object may hold those of a run before)
        self.config = replace(config, via_size=size, via_drill=drill, grid_step=grid or config.grid_step, layers=list(pcb.board_info.copper_layers))
        self.pcb, self.size, self.drill, self.off_pads = pcb, size, drill, off_pads
        self.bands = bands or (ViaBandGate(pcb, config.keep_away, self.config.layers, config.keep_away_free) if config.keep_away else None)
        self.classes, self.board = classes, board
        self.coord, self._maps, self._allowed, self._away, self._taken, self._pours = GridCoord(self.config.grid_step), {}, {}, {}, [], None

    @classmethod
    def of_board(cls, pcb, board, size, drill, grid=RD.GRID_STEP):
        """the same for the finished board PCB of the file BOARD, by what the board itself asks, read on a grid of GRID mm"""
        from finish_rules import rules_of
        c = rules_of(pcb, board)
        return cls(pcb, c, size, drill, max(c.same_net_pad_clearance, c.clearance), classes=c.net_clearances, board=board, grid=grid)

    def _map(self, net_id, off_pads):
        import rules_said
        from kicad_dru import install_track_clearances
        from net_keepouts import via_site_filter
        from plane_obstacle_builder import build_via_obstacle_map
        if (net_id, off_pads) not in self._maps:
            if self.classes is not None:
                if self.classes:
                    self.config.set_net_clearances(self.classes, [net_id])
                with rules_said.quietly():
                    install_track_clearances(self.config, None, self.board, self.pcb, routed_net_ids=[net_id])
            self._maps[net_id, off_pads] = build_via_obstacle_map(self.pcb, self.config, net_id, verbose=False, same_net_pad_clearance=off_pads, keepout_track_cells=False)
            for via in self._taken:
                self._block(net_id, self._maps[net_id, off_pads], *via)
        if net_id not in self._allowed:
            # (the map has no area that is closed to some nets only)
            self._allowed[net_id] = via_site_filter(self.pcb, net_id, self.size, grid_step=self.config.grid_step, via_drill=self.drill)
        return self._maps[net_id, off_pads]

    def open(self, net_id, x, y, off_pads=None):
        """may a via of NET_ID stand at (X, Y), a point of the grid or between its points, by every rule but the bands (`in_band`); OFF_PADS in place of the one it was made with"""
        from plane_obstacle_builder import via_place_open
        box = self.pcb.board_info.board_bounds
        if box and not (box[0] <= x <= box[2] and box[1] <= y <= box[3]):
            return False                    # (the map is shut in a band round the outline, not beyond)
        return via_place_open(self._map(net_id, self.off_pads if off_pads is None else off_pads), x, y, self.coord) and (self._allowed[net_id] is None or self._allowed[net_id](x, y))

    def band(self, net_id):
        """the bands of the design brief that a via of NET_ID keeps out of, (x, y, radius) -> bool; None where no rule names it"""
        if net_id not in self._away:
            self._away[net_id] = self.bands.for_net(net_id) if self.bands else None
        return self._away[net_id]

    def in_band(self, net_id, x, y):
        band = self.band(net_id)
        return band is not None and band(x, y, self.size / 2)

    def by_map(self, net_id):
        """what `open` and `in_band` ask about NET_ID, for the compiled router, which asks it of many places at once: (the map, its grid in mm, one by that, the board's
        bounds, what has to say so of (x, y) too, None: nothing)"""
        places = self._map(net_id, self.off_pads)
        allowed, band = self._allowed[net_id], self.band(net_id)
        also = None if allowed is None and band is None else lambda x, y: (allowed is None or allowed(x, y)) and not self.in_band(net_id, x, y)
        return places, self.config.grid_step, self.coord.inv_step, self.pcb.board_info.board_bounds or None, also

    def take(self, x, y, of=None):
        """a via stands at (X, Y) now, for every net that asks, also one that has not asked yet; OF: its net id, None: that of the net that asks"""
        self._taken.append((x, y, of))
        for (net_id, _off), m in self._maps.items():
            self._block(net_id, m, x, y, of)

    def _block(self, net_id, m, x, y, of):
        from plane_obstacle_builder import block_via_position
        c, nets = self.config, () if of in (None, net_id) else (net_id, of)
        apart = max(c.clearance, *(c.net_clearances.get(n, 0.0) for n in nets)) if nets else c.clearance
        apart = c.stack_clearance(apart, of) if nets else apart
        block_via_position(m, x, y, self.coord, c.hole_to_hole_clearance, self.drill, self.size, apart + c.via_hole_extra(apart))

    def leaves_whole(self, net_id, x, y, layers, more=()):
        """whether no pour of another net on LAYERS is parted by a via here with the tracks MORE to it, or left on a thread; what may stand is there for the next"""
        if self._pours is None:
            self._pours = pour_check(self.pcb, self.config)
        return whole(self._pours, [*dots(self.config, net_id, x, y, self.size, self.drill, layers), *more])


def pour_check(pcb, config):
    """what tells whether copper parts the pours of other nets on PCB (pour_guard), at the distances that CONFIG has pours keep"""
    from fix_kicad_drc_settings import connection_width_floor
    from pour_guard import PourSplitCheck
    return PourSplitCheck(pcb, lambda n, l: config.layer_clearance(l, config.obstacle_clearance(n)), web=connection_width_floor(pcb))


def dots(config, net_id, x, y, size, drill, layers):
    """a via as `whole` takes copper: a track of no length on each of LAYERS, as wide as a pour keeps off it, by the clearance from its ring or by the board's copper-to-hole
    distance from its hole"""
    from kicad_parser import Segment
    wide = max(size, drill + 2 * (config.via_hole_clearance - config.clearance))
    return [Segment(x, y, x, y, wide, l, net_id) for l in layers]


def whole(guard, added, removed=()):
    """whether the copper ADDED, tracks and `dots` of one net or of several that go together, in place of REMOVED parts no pour of another net and leaves none on a thread; GUARD:
    a pour_check. If so it is there for the next question, if not nothing of it is"""
    nets = {}
    for i, its in enumerate((removed, added)):
        for s in its:
            nets.setdefault(s.net_id, {}).setdefault(s.layer, ([], []))[i].append(s)
    for k, (net_id, on) in enumerate(nets.items()):
        if guard.zones and any(guard.squeezed(net_id, l, max(s.width for s in gone + new), gone, new) for l, (gone, new) in on.items()):
            if k:
                guard.rollback()
            return False
        if not k and len(nets) > 1:
            guard.mark()
        for gone, new in on.values():
            guard.commit(net_id, gone, new)
    return True


#: (mm) by which two pieces of copper have to lie over one another to be joined
JOINED, NM = 0.01, 1e-6


class StandingVias:
    """How large each via that stands on the finished board PCB may be, where it stands or at a place beside it, by the rules of CONFIG. `most`: for all that a step which
    draws vias anew leaves as it is, the tracks, the pads, the edge, the openings of the solder mask; `beside`: for the other vias, where they stand and as large as they
    are by then (`draw`), the areas that keep vias out and the bands of the design brief. It comes into no opening, onto no pad of its own net and into no band where it
    does not stand in it already (a via under solder has to be filled)"""

    def __init__(self, pcb, config):
        import numpy as np
        from check_drc import board_edge_geometry, npth_slot_capsules
        from keep_away import ViaBandGate
        from kicad_parser import pad_drill_capsule
        from obstacle_map import resolve_hole_clearance
        from rail_widths import _mask_openings
        from routing_config import own_net_hole_spacing
        from routing_defaults import NPTH_TO_TRACK_CLEARANCE
        from single_ended_routing import _foreign_via_arrays, _keepout_gate
        self.pcb, self.config, self.layers = pcb, config, list(pcb.board_info.copper_layers)
        self.outer = self.layers[0], self.layers[-1]
        # (from copper to a via's hole; to any other plated one; to a bare one)
        self.via_hole, hole = config.via_hole_clearance or 0.0, float(resolve_hole_clearance(pcb, config) or 0.0)
        self.hole, self.bare = max(self.via_hole, hole), max(config.clearance, NPTH_TO_TRACK_CLEARANCE, hole)
        self.apart, self.apart_own = float(config.hole_to_hole_clearance or 0.0), own_net_hole_spacing(config)
        self.edge, self.slots = board_edge_geometry(pcb.board_info), npth_slot_capsules(pcb)
        self.openings, self.gate = _mask_openings(pcb), _keepout_gate(pcb)
        self.bands, self.band = ViaBandGate(pcb, config.keep_away, self.layers, config.keep_away_free) if config.keep_away else None, {}
        self.drilled = np.array([(p.net_id, p.pad_type == 'np_thru_hole', *a, *b, r) for f in pcb.footprints.values() for p in f.pads if p.drill
                                 for a, b, r in (pad_drill_capsule(p),)], dtype=float).reshape(-1, 7)
        self.nth, (self.net, self.x, self.y, self.ring) = {id(v): i for i, v in enumerate(pcb.vias)}, _foreign_via_arrays(pcb)
        self.drill = np.array([v.drill or 0.0 for v in pcb.vias], dtype=float) / 2.0
        self.pasted, self.off = None, {}            # (the paste openings net by net; {a via as it stands: the pads and openings of its net that it does not touch})

    def _to_edge(self, x, y):
        from check_drc import _point_on_board, _point_to_rings_distance, segment_to_npth_slots_distance
        rings, outer, cutouts = self.edge
        d = segment_to_npth_slots_distance(self.slots, x, y, x, y)
        if rings:
            return min(d, _point_to_rings_distance(x, y, rings)) if _point_on_board(x, y, outer, cutouts) else 0.0
        if self.pcb.board_info.board_bounds:
            x0, y0, x1, y1 = self.pcb.board_info.board_bounds
            d = min(d, x - x0, x1 - x, y - y0, y1 - y)
        return d

    def _to_own_pads(self, v, x, y):
        """from (x, y) to the nearest pad or paste opening of V's net that V does not touch where it stands"""
        from check_drc import point_to_pad_distance
        from paste_apertures import aperture_distance, apertures_by_net
        if self.pasted is None:
            self.pasted = apertures_by_net(self.pcb)
        key = id(v), v.x, v.y, v.size
        if key not in self.off:
            self.off[key] = [(far, q) for far, its in ((point_to_pad_distance, (p for p in self.pcb.pads_by_net.get(v.net_id, ()) if not p.drill)),
                                                       (aperture_distance, self.pasted.get(v.net_id, ()))) for q in its if far(v.x, v.y, q) >= v.size / 2 - NM]
        return min((far(x, y, q) for far, q in self.off[key]), default=math.inf)

    def _to_openings(self, v, x, y, layer):
        """from (x, y) to the nearest opening of the solder mask on LAYER for other nets that V does not lie in where it stands"""
        import numpy as np
        got, at = self.openings.get(layer) or ((), np.zeros((0, 4)))
        near = np.flatnonzero((np.hypot(at[:, 0] - x, at[:, 1] - y) < at[:, 2] + 1.0) & (at[:, 3] != v.net_id)).tolist()
        near = [got[i] for i in near if v.net_id not in getattr(got[i], 'nets', ()) and got[i].track_distance(v.x, v.y, v.x, v.y) >= v.size / 2 - NM]
        return min((o.track_distance(x, y, x, y) for o in near), default=math.inf)

    def _asks(self, v, x, y):
        """(the largest size, the largest hole, what holds them) of V at (x, y), by one thing after the other"""
        import numpy as np
        from sense_branch import terminal_sense_dist
        from single_ended_routing import _pair_floor, _seg_capsule_axis_dist, _seg_foreign_pad_dist, _seg_foreign_seg_dist
        c, n, at = self.config, v.net_id, (x, y, x, y)
        for layer in self.layers:
            base, classes = _pair_floor(c, n, layer)
            asks = dict(net_clearances=classes, base_clearance=base, config=c, own_type='via')
            d = min(_seg_foreign_seg_dist(self.pcb, n, *at, layer, **asks), _seg_foreign_pad_dist(self.pcb, n, *at, layer, **asks),
                    terminal_sense_dist(self.pcb, n, *at, layer, v.size / 2))
            yield 2 * (d - base), 2 * (d - self.via_hole), f'copper on {layer}'
        for layer in self.outer:
            yield 2 * self._to_openings(v, x, y, layer), math.inf, f'an opening of the mask on {layer}'
        yield 2 * (self._to_edge(x, y) - (c.board_edge_clearance or c.clearance)), math.inf, 'the edge'
        yield 2 * (self._to_own_pads(v, x, y) - max(0.0, c.same_net_pad_clearance)), math.inf, 'a pad of its own net'
        if len(self.drilled):
            nets, bare, ax, ay, bx, by, r = self.drilled.T
            d = _seg_capsule_axis_dist(*at, ax, ay, bx, by) - r
            yield (2 * float(np.min(np.where((nets == n) & (bare == 0), np.inf, d - np.where(bare > 0, self.bare, self.hole)))), 2 * (float(np.min(d)) - self.apart),
                   "a pad's hole")

    def most(self, v):
        """((the largest size, what holds it), (the largest hole, what holds that)) of V where it stands"""
        rows = list(self._asks(v, v.x, v.y))
        return tuple(min((r[i], r[2]) for r in rows) for i in (0, 1))

    def fits(self, v, x, y, size, hole):
        """whether V has the room for that size at (x, y)"""
        for most, widest, why in self._asks(v, x, y):
            if size > most + NM or hole > widest + NM:
                if why.startswith('copper on '):    # (asked first from now on: a place beside this one lacks the room for the same reason, as a rule)
                    self.layers.sort(key=lambda layer: why != f'copper on {layer}')
                return False
        return not self.beside(v, size, hole, x, y)

    def beside(self, v, size, hole, x=None, y=None):
        """what V would come too near to at that size, of the other vias, the areas and the bands, where it stands or at (x, y); '' where nothing"""
        import numpy as np
        from single_ended_routing import _seg_foreign_via_dist
        x, y = (v.x, v.y) if x is None else (x, y)
        c, n, at = self.config, v.net_id, (x, y, x, y)
        need = c.stack_clearance(c.pair_clearance(n, n))
        for layer in self.layers if getattr(c, 'area_clearance', None) is not None else self.layers[:1]:
            if _seg_foreign_via_dist(self.pcb, n, *at, layer, net_clearances=c.net_clearances or None, base_clearance=need, config=c, own_type='via') < need + size / 2 - NM:
                return 'a via'
        d, other = np.hypot(self.x - x, self.y - y), self.net != n
        d[self.nth[id(v)]] = np.inf
        if np.any(d - self.drill - hole / 2 < np.where(other, self.apart, self.apart_own) - NM) or np.any(
                other & (np.minimum(d - self.drill - size / 2, d - self.ring - hole / 2) < self.via_hole - NM)):
            return "a via's hole"
        if self.gate is not None:
            q = copy.copy(v)
            q.x, q.y, q.size, q.drill = x, y, size, hole
            if self.gate(vias=[q]):
                return 'an area that keeps vias out'
        if self.bands is not None:
            if n not in self.band:
                self.band[n] = self.bands.for_net(n)
            if self.band[n] is not None and self.band[n](x, y, size / 2) and not self.band[n](v.x, v.y, v.size / 2):
                return 'a band of the design brief'
        return ''

    def draw(self, v, size, hole, x=None, y=None):
        """V of that size from now on, where it stands or at (x, y)"""
        from single_ended_routing import _foreign_via_arrays
        i = self.nth[id(v)]
        v.size, v.drill, self.ring[i], self.drill[i], self.band = size, hole, size / 2, hole / 2, {}
        if getattr(self.pcb, '_foreign_via_arr_cache', None):       # (the arrays are written into where they are: what was made of them is made anew)
            self.pcb._foreign_via_arr_cache = self.pcb._foreign_via_arr_cache[:2]
        if x is not None:
            v.x, v.y, self.x[i], self.y[i] = x, y, x, y
            if v is self.pcb.vias[-1]:          # (the arrays, which all share, are made anew where the last via of the board has moved)
                self.net, self.x, self.y, self.ring = _foreign_via_arrays(self.pcb)

    def tracks_clear(self):
        """what tells of [track] whether they keep clear of all that stands on the board as it is now"""
        from pcb_modification import track_clears_fn
        c = self.config
        clears = track_clears_fn(self.pcb, c, c.clearance, c.net_clearances, c.board_edge_clearance, 1e-4)[0]
        return lambda tracks: all(clears(s.start_x, s.start_y, s.end_x, s.end_y, s.layer, s.net_id, s.width) for s in tracks)

    def aside(self, its, sizes, ways, stands, clean=False):
        """THE VIAS `ITS` STEP ASIDE, all by the same of WAYS [(dx, dy)], their tracks led on to them (`_led_on`), to where there is room for them at their SIZES {id(via):
        (size, hole)} and each STANDS(PCB, via, x, y, hole) as the caller asks: by the shortest way after which no track of theirs turns back sharply (`_hooks`), else, but not
        where it has to be CLEAN, the shortest. {id(via): ((x, y) where it stood, [the tracks that lead on to it])}; {} where there is none"""
        from single_ended_routing import fixed_copper
        pcb = self.pcb
        with fixed_copper(pcb):
            clear, hooks = self.tracks_clear(), _hooks(pcb, its)
            for turns, _far, (dx, dy) in sorted((hooks(*q), round(math.hypot(*q), 6), q) for q in set(ways)):
                if turns and clean:
                    break
                to = [(v, round(v.x + dx, 6), round(v.y + dy, 6), *sizes[id(v)]) for v in its]
                if not all(stands(pcb, v, x, y, hole) and self.fits(v, x, y, size, hole) for v, x, y, size, hole in to):
                    continue
                led = [_led_on(pcb, v, x, y, size) for v, x, y, size, _hole in to]
                if any(q is None for q in led) or not clear([s for q in led for s in q]):
                    continue
                out, was, had = {id(v): ((v.x, v.y), q) for v, q in zip(its, led)}, [(v.size, v.drill) for v in its], pcb.segments
                for v, x, y, size, hole in to:
                    self.draw(v, size, hole, x, y)
                pcb.segments, pcb._foreign_seg_arr_cache = had + [s for q in led for s in q], None
                # (of two that go together each was asked for beside the place the other one leaves: once more, as they stand now)
                if len(its) < 2 or all(self.fits(v, *q[1:]) for v, q in zip(its, to)) and self.tracks_clear()([s for q in led for s in q]):
                    return out
                for v, q in zip(its, was):
                    self.draw(v, *q, *out[id(v)][0])
                pcb.segments, pcb._foreign_seg_arr_cache = had, None
        return {}


def _led_on(pcb, v, x, y, size):
    """[the tracks from where V stands to (x, y)], one on each layer on which a track of its net comes to it, as wide as the widest there but no wider than the ring that
    V has there now, and one to where V stands from each loose end of a track that lay in that ring beside the middle and would hang by its rim; None where a track or
    a pad that its copper touches now would no longer be joined to it with a ring of SIZE at (x, y), or only by a piece at an odd angle"""
    from check_drc import point_to_pad_distance, segment_to_pad_copper_distance
    from geometry_utils import point_to_segment_distance, segment_to_segment_distance_seg, via_on_layer
    from kicad_parser import Segment, pad_has_copper, pad_is_plated_through
    from routing_constants import SOFT_JOINT_MIN_GAP
    ends = lambda s: (s.start_x, s.start_y, s.end_x, s.end_y)                                               # noqa: E731
    over = lambda d, r: d < r - JOINED                                                                      # noqa: E731
    tracks = [s for s in pcb.segments if s.net_id == v.net_id and not s.graphic and via_on_layer(v, s.layer)
              and point_to_segment_distance(v.x, v.y, *ends(s)) < (v.size + s.width) / 2]
    pads = [q for q in pcb.pads_by_net.get(v.net_id, ()) if pad_has_copper(q) and point_to_pad_distance(v.x, v.y, q) < v.size / 2]
    on = lambda q, layer: layer in q.layers or '*.Cu' in q.layers or pad_is_plated_through(q)               # noqa: E731
    out = []
    for layer in sorted({s.layer for s in tracks}):
        out.append(Segment(v.x, v.y, x, y, min(max(s.width for s in tracks if s.layer == layer), v.size), layer, v.net_id))
        out[-1].locked = bool(v.locked)
    at = collections.Counter((s.layer, round(px, 3), round(py, 3)) for s in tracks for px, py in ((s.start_x, s.start_y), (s.end_x, s.end_y)))
    for s in tracks:
        for px, py in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            off = math.hypot(px - v.x, py - v.y)
            if at[s.layer, round(px, 3), round(py, 3)] == 1 and SOFT_JOINT_MIN_GAP < off < (v.size + s.width) / 2 and not over(math.hypot(px - x, py - y), (size + s.width) / 2):
                dx, dy = abs(px - v.x), abs(py - v.y)
                if min(dx, dy, abs(dx - dy)) > NM:
                    return None
                out.append(Segment(px, py, v.x, v.y, s.width, s.layer, v.net_id))
                out[-1].locked = bool(v.locked)
    found = [*out, *(s for s in tracks if over(point_to_segment_distance(x, y, *ends(s)), (size + s.width) / 2)), *(q for q in pads if over(point_to_pad_distance(x, y, q), size / 2))]
    left = [q for q in (*tracks, *pads) if all(q is not o for o in found)]
    for o in found:                                 # (grows as it is read: what is joined joins the next)
        for q in [q for q in left if hasattr(o, 'width') and (
                o.layer == q.layer and over(segment_to_segment_distance_seg(o, q), (o.width + q.width) / 2) if hasattr(q, 'width')
                else on(q, o.layer) and over(segment_to_pad_copper_distance(*ends(o), q), o.width / 2))]:
            found.append(q)
            left = [r for r in left if r is not q]
    return None if left else out


def _hooks(pcb, its):
    """hooks(dx, dy): how many tracks would turn back sharply, by 135 degrees, if the vias ITS stepped aside by that: of those that end at one of them. (Straight back is
    none: the way there lies on the track.)"""
    from geometry_utils import via_on_layer
    come = []
    for v in its:
        for s in pcb.segments:
            if s.net_id == v.net_id and not s.graphic and via_on_layer(v, s.layer):
                a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
                (off, e), (_d, far) = sorted((math.hypot(q[0] - v.x, q[1] - v.y), q) for q in (a, b))
                if off < v.size / 2 and math.dist(e, far) > NM:
                    come.append(((e[0] - far[0]) / math.dist(e, far), (e[1] - far[1]) / math.dist(e, far)))
    return lambda dx, dy: sum(-0.99 < (x * dx + y * dy) / math.hypot(dx, dy) < -0.01 for x, y in come)
