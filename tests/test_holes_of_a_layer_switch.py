"""The vias a layer switch drops into a pair's two pads keep the board's hole-to-hole distance to KiCad's own tolerance,
half a micrometre, not to 5 % of it (layer_swap_optimization._bare_pad_pair_vias_fit), and so do those that lead a terminal of a
longer pair to another layer (diff_pair_multipoint._fans_fit). Two pads 0.4 mm apart had holes 0.250 mm apart where the board
asks 0.254: no later step moves a hole, and KiCad reported it.

  python3 tests/test_holes_of_a_layer_switch.py"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(os.path.dirname(HERE), 'py_router')]
from diff_pair_multipoint import _fans_fit                               # noqa: E402
from kicad_parser import BoardInfo                                       # noqa: E402
from layer_swap_optimization import _bare_pad_pair_vias_fit              # noqa: E402
from routing_config import GridRouteConfig                               # noqa: E402
from synth import make_net, make_pcb, make_via                           # noqa: E402

BAD = []


def fit(apart, asked=0.254, other=None, longer=False):
    """whether two vias (0.25 / 0.15) `apart` mm from one another may be dropped; `other`: how far a third net's via stands;
    `longer`: for a terminal of a pair of several"""
    P, N, X = 1, 2, 3
    pcb = make_pcb(nets={i: make_net(i, n) for i, n in ((P, 'P'), (N, 'N'), (X, 'X'))}, pads_by_net={P: [], N: [], X: []},
                   vias=[] if other is None else [make_via(0.0, other, net_id=X, size=0.25, drill=0.15)],
                   board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(-5, -5, 5, 5)))
    c = GridRouteConfig()
    c.layers, c.clearance, c.hole_to_hole_clearance = ['F.Cu', 'B.Cu'], 0.09, asked
    vias = [make_via(0.0, 0.0, net_id=P, size=0.25, drill=0.15), make_via(apart, 0.0, net_id=N, size=0.25, drill=0.15)]
    if longer:
        return _fans_fit(pcb, [(v, None) for v in vias], [], c), 'refused'
    return _bare_pad_pair_vias_fit(pcb, vias, c)


for what, got, want in (('4 um too near one another', fit(0.4), False), ('0.4 um too near, as KiCad forgives', fit(0.4036), True),
                        ('4 um too near another net\'s via', fit(1.0, other=0.4), False), ('clear of it', fit(1.0, other=0.405), True),
                        ('where the board asks 0.25', fit(0.4, asked=0.25), True),
                        ('a longer pair\'s, 4 um too near one another', fit(0.4, longer=True), False),
                        ('...0.4 um too near', fit(0.4036, longer=True), True),
                        ('...4 um too near another net\'s via', fit(1.0, other=0.4, longer=True), False),
                        ('...clear of it', fit(1.0, other=0.405, longer=True), True)):
    ok = got[0] is want
    BAD += [] if ok else [what]
    print('ok  ' if ok else 'FAIL', what, '--', 'dropped' if got[0] else got[1])
sys.exit(1 if BAD else 0)
