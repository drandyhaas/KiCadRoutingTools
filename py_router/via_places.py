"""Where a through via may stand on a board, and how far apart those stand that tie a pour's layers together. One answer for the steps that lay vias by a
place and not by a search: the grid and the fence of the planes step (route_planes.py --stitch-vias, --stitch-edge-fence) and the ties of the finished board
(ground_ties.py).

WHERE (`ViaPlaces`). Clear of the copper of other nets by the clearance of the pair and of every hole by the distance between holes; inside the board's edge
less its clearance; outside the areas closed to vias, to every net's or to this one's; as far from the pads of its own net as the caller asks; outside the
bands of the design brief. By the settings of a run, or on a finished board by the board's own rules (`of_board`). A via laid counts for the next (`take`).

WHAT IT DOES TO THE POURS is asked apart, for not every step needs it: `leaves_whole` says whether no pour of another net is parted by it, or left on a thread.
The ties ask it, the last vias of a board, for no step after them mends a supply's pour that one of them has cut. The grid does not: a route step follows it, which
does. And whether a via joins two pours of its own net each step asks in its own way. The grid stands in pours that were drawn a moment ago, so it asks
the model of their fill for room round the via, and KiCad's fill of a copy of the board whether the place is on the plane. The ties stand in KiCad's fill of the finished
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
    of its own net, -1: in them too. BANDS: the keep_away.ViaBandGate of the board, or None. CLASSES {net id: mm}: what the net classes ask, for a CONFIG that nobody
    has told, with the file BOARD its track rules lie by. GRID: mm between the places it is read on, where that is not the CONFIG's"""

    def __init__(self, pcb, config, size, drill, off_pads, bands=None, classes=None, board=None, grid=None):
        from dataclasses import replace
        from routing_config import GridCoord
        self.config = replace(config, via_size=size, via_drill=drill, grid_step=grid or config.grid_step, layers=list(pcb.board_info.copper_layers))
        self.pcb, self.size, self.drill, self.off_pads = pcb, size, drill, off_pads
        self.bands, self.classes, self.board = bands, classes, board
        self.coord, self._maps, self._allowed, self._away, self._pours = GridCoord(self.config.grid_step), {}, {}, {}, None

    @classmethod
    def of_board(cls, pcb, board, size, drill, grid=RD.GRID_STEP):
        """the same for the finished board PCB of the file BOARD, by what the board itself asks, read on a grid of GRID mm"""
        from fab_tiers import own_rule_floor
        from keep_away import ViaBandGate, resolve_keep_away
        from kicad_dru import install_layer_clearances
        from list_nets import board_default_netclass_clearance, net_clearance_map_by_id, resolve_cli_floor
        from net_keepouts import attach
        from obstacle_map import declared_hole_clearance
        from pad_vias import board_edge
        from plane_fill_model import KICAD_FACTORY_HOLE_CLEARANCE
        from protected_nets import read_snpc_for_pcb_data
        from routing_config import GridRouteConfig
        # (as far from other copper as the board has holes stand, KiCad's own number where it says none: with a narrow ring that is farther than the clearance)
        hole = declared_hole_clearance(pcb, board)[0] or KICAD_FACTORY_HOLE_CLEARANCE
        ring = min([(size - drill) / 2, *((v.size - v.drill) / 2 for v in pcb.vias if v.drill)])
        c = GridRouteConfig(
            clearance=max(own_rule_floor('clearance') or board_default_netclass_clearance(board) or RD.CLEARANCE, hole - ring), via_size=size, via_drill=drill, grid_step=grid,
            layers=list(pcb.board_info.copper_layers), board_edge_clearance=board_edge(board),
            hole_to_hole_clearance=resolve_cli_floor(board, 'hole_to_hole', None, RD.HOLE_TO_HOLE_CLEARANCE, '--hole-to-hole-clearance'))
        install_layer_clearances(c, None, board, pcb, net_keepouts=True)
        attach(pcb, getattr(getattr(c, 'rules', None), 'net_keepouts', None))
        away = resolve_keep_away(None, board, pcb)
        return cls(pcb, c, size, drill, max(read_snpc_for_pcb_data(pcb, board), c.clearance), ViaBandGate(pcb, away, c.layers, c.keep_away_free) if away else None,
                   net_clearance_map_by_id(board, {i: n.name for i, n in pcb.nets.items() if n.name}), board)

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
        if net_id not in self._allowed:
            # (the map has no area that is closed to some nets only)
            self._allowed[net_id] = via_site_filter(self.pcb, net_id, self.size, grid_step=self.config.grid_step, via_drill=self.drill)
        return self._maps[net_id, off_pads]

    def open(self, net_id, x, y, off_pads=None):
        """may a via of NET_ID stand at (X, Y), a point of the grid or between its points, by every rule but the bands (`in_band`); OFF_PADS in place of the one it was made with"""
        from plane_obstacle_builder import via_place_open
        return via_place_open(self._map(net_id, self.off_pads if off_pads is None else off_pads), x, y, self.coord) and (self._allowed[net_id] is None or self._allowed[net_id](x, y))

    def band(self, net_id):
        """the bands of the design brief that a via of NET_ID keeps out of, (x, y, radius) -> bool; None where no rule names it"""
        if net_id not in self._away:
            self._away[net_id] = self.bands.for_net(net_id) if self.bands else None
        return self._away[net_id]

    def in_band(self, net_id, x, y):
        band = self.band(net_id)
        return band is not None and band(x, y, self.size / 2)

    def take(self, x, y):
        """a via stands at (X, Y) now"""
        from plane_obstacle_builder import block_via_position
        for m in self._maps.values():
            block_via_position(m, x, y, self.coord, self.config.hole_to_hole_clearance, self.drill, self.size, self.config.clearance)

    def leaves_whole(self, net_id, x, y, layers):
        """whether no pour of another net on LAYERS is parted by a via here, or left on a thread; one that may stand is there for the next"""
        from fix_kicad_drc_settings import connection_width_floor
        from kicad_parser import Segment
        from pour_guard import PourSplitCheck
        c = self.config
        if self._pours is None:
            self._pours = PourSplitCheck(self.pcb, lambda n, l: c.layer_clearance(l, c.obstacle_clearance(n)), web=connection_width_floor(self.pcb))
        dots = [Segment(x, y, x, y, self.size, l, net_id) for l in layers]
        if any(self._pours.squeezed(net_id, d.layer, self.size, [], [d]) for d in dots):
            return False
        for d in dots:
            self._pours.commit(net_id, [], [d])
        return True
