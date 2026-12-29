"""Where a through via may stand on a board, and how far apart those stand that tie a pour's layers together. One answer for the steps that lay vias by a
place and not by a search: the grid and the fence of the planes step (route_planes.py --stitch-vias, --stitch-edge-fence), its return vias beside the signals'
(--add-gnd-vias), and on the finished board the ties of its ground (ground_ties.py), the vias in its hot and large pads (pad_vias.py), those of a patch
(switch_patches.py) and those by which a wide track changes its layer (change_vias.py).

WHERE (`ViaPlaces`). Clear of the copper of other nets by the clearance of the pair; every hole from the next by the distance between holes, and from other copper by
the board's own distance, which a narrow ring at the clearance does not keep; inside the board's edge less its clearance; outside the areas closed to vias, to every
net's or to this one's; as far from the pads of its own net as the caller asks, and as the board has on record; outside the bands of the design brief. By the settings of a
run, or on a finished board by the board's own rules (`of_board`, finish_rules). A via laid counts for the next, of any net (`take`).

WHAT IT DOES TO THE POURS is asked apart, for not every step needs it: `whole` says whether no pour of another net is parted by a via and the tracks to it, or left on a
thread (`leaves_whole`: by the via alone). The last vias of a board ask it, for no step after them mends a supply's pour that one of them has cut. The grid does not: a
route step follows it, which does. And whether a via joins two pours of its own net each step asks in its own way. The grid stands in pours that were drawn a moment ago, so it
asks the model of their fill for room round the via, and KiCad's fill of a copy of the board whether the place is on the plane. The ties stand in KiCad's fill of the finished
board, in the smaller pieces of it too, for those are what they join.

HOW FAR APART (`pitch_at`): a twentieth of the wave that a frequency has in this board.
"""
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
