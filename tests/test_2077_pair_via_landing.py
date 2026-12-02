#!/usr/bin/env python3
"""#2077: a diff pair's layer-change vias are clearance-checked where they LAND.

The pose router clears each P/N via site in whole grid cells off the
centreline (0.3 mm at grid 0.1 here), but the vias are laid at the exact
`_pair_via_offset` (0.325 mm), so a site the router cleared could put a via
inside a foreign via's clearance: 0.138 mm against 0.150 on the synthetic
board below. The route step now grades each transition via at its landing
and re-routes with the rejected site forbidden.

  1. unit: `_pair_via_landing_conflicts` flags a via landing inside a foreign
     via's clearance, and not one that lands exactly at it.
  2. a multipoint chain's legs are judged once the chain seam re-ask has
     run, when they are already on the board: the legs' own copper is not
     an item, a foreign via still is.
  3. end to end: route_diff.py on a board whose wall forces a layer change
     next to a locked foreign via -- the pair routes, and every P/N via
     clears the foreign via (copper and hole-to-hole).

Run:
    python3 tests/test_2077_pair_via_landing.py
"""

import json
import math
import os
import re
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT_DIR, 'py_router'))

from run_utils import evidence, run_step  # noqa: E402
from kicad_parser import PCBData, Via  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from diff_pair_routing import (_pair_via_landing_conflicts,  # noqa: E402
                               chain_via_landing_conflicts)

CLEARANCE = 0.15
VIA, DRILL = 0.5, 0.3
FOREIGN = (14.3, 9.037)
NETS = ['', 'D_P', 'D_N', 'WALL', 'AGND']


def test_unit_landing_gate():
    cfg = GridRouteConfig()
    cfg.clearance = CLEARANCE
    cfg.layers = ['F.Cu', 'B.Cu']
    cfg.via_size, cfg.via_drill = VIA, DRILL
    cfg.hole_to_hole_clearance = 0.25
    foreign = Via(x=0.0, y=0.0, size=VIA, drill=DRILL,
                  layers=['F.Cu', 'B.Cu'], net_id=4)
    pcb = PCBData(footprints={}, nets={}, segments=[], vias=[foreign],
                  board_info=None, pads_by_net={})
    need = VIA + CLEARANCE                       # centre to centre, 0.65 mm
    inside = Via(x=0.0, y=need - 0.012, size=VIA, drill=DRILL,
                 layers=['F.Cu', 'B.Cu'], net_id=1)
    at = Via(x=0.0, y=need, size=VIA, drill=DRILL,
             layers=['F.Cu', 'B.Cu'], net_id=1)
    hits = _pair_via_landing_conflicts([inside], pcb, 1, 2, cfg)
    assert len(hits) == 1 and hits[0][1] == 'via' and hits[0][2] is foreign, hits
    assert abs(hits[0][3] - 0.012) < 1e-6, hits
    assert _pair_via_landing_conflicts([at], pcb, 1, 2, cfg) == []
    # a foreign net's via is not graded as one of the pair's
    assert _pair_via_landing_conflicts([Via(x=0.0, y=0.1, size=VIA, drill=DRILL,
                                            layers=['F.Cu', 'B.Cu'], net_id=3)],
                                       pcb, 1, 2, cfg) == []
    print("  ok: the landing gate flags a 12 um shortfall, not a via at clearance")


def test_chain_legs_on_board():
    cfg = GridRouteConfig()
    cfg.clearance = CLEARANCE
    cfg.layers = ['F.Cu', 'B.Cu']
    cfg.via_size, cfg.via_drill = VIA, DRILL
    cfg.hole_to_hole_clearance = 0.25
    foreign = Via(x=0.0, y=0.0, size=VIA, drill=DRILL,
                  layers=['F.Cu', 'B.Cu'], net_id=4)
    need = VIA + CLEARANCE
    # the P/N vias sit 0.6 mm apart, inside each other's foreign-net
    # clearance: the via placer's spacing, not an item for this gate
    pv = Via(x=5.0, y=0.0, size=VIA, drill=DRILL, layers=['F.Cu', 'B.Cu'], net_id=1)
    nv = Via(x=5.6, y=0.0, size=VIA, drill=DRILL, layers=['F.Cu', 'B.Cu'], net_id=2)
    leg = {'new_vias': [pv, nv], 'new_segments': []}
    pcb = PCBData(footprints={}, nets={}, segments=[], vias=[foreign, pv, nv],
                  board_info=None, pads_by_net={})
    assert chain_via_landing_conflicts(pcb, [leg], 1, 2, cfg) == []
    pv.x, nv.x = need - 0.012, need - 0.012 + 0.6
    hits = chain_via_landing_conflicts(pcb, [leg], 1, 2, cfg)
    assert len(hits) == 1 and hits[0][0] is pv and hits[0][2] is foreign, hits
    print("  ok: committed legs ignore their own copper, flag a foreign via")


def _write_board(d):
    items = []

    def pad(ref, x, y, net, sx, sy):
        n = NETS.index(net)
        items.append(
            f'(footprint "P" (layer "F.Cu") (uuid "fp-{ref}") (at {x} {y}) '
            f'(property "Reference" "{ref}" (at 0 -2 0) (layer "F.SilkS") (uuid "r-{ref}")) '
            f'(pad "1" smd rect (at 0 0) (size {sx} {sy}) (layers "F.Cu" "F.Mask") '
            f'(net {n} "{net}") (uuid "p-{ref}")))')

    pad('J1', 4, 9.65, 'D_P', 0.6, 0.3)
    pad('J2', 4, 10.35, 'D_N', 0.6, 0.3)
    pad('J3', 26, 9.65, 'D_P', 0.6, 0.3)
    pad('J4', 26, 10.35, 'D_N', 0.6, 0.3)
    pad('J5', 15, 1, 'WALL', 0.6, 0.6)
    # a locked F.Cu wall the pair must change layer to pass
    items.append('(segment (start 15 1) (end 15 19) (width 0.3) (locked yes) '
                 '(layer "F.Cu") (net 3) (uuid "wall"))')
    items.append(f'(via (at {FOREIGN[0]} {FOREIGN[1]}) (size {VIA}) (drill {DRILL}) '
                 f'(locked yes) (layers "F.Cu" "B.Cu") (net 4) (uuid "foreign"))')
    board = os.path.join(d, 'in.kicad_pcb')
    with open(board, 'w') as f:
        f.write('(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n'
                '(general (thickness 1.6))\n(paper "A4")\n'
                '(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (37 "F.SilkS" user) '
                '(39 "F.Mask" user) (38 "B.Mask" user) (44 "Edge.Cuts" user))\n'
                '(setup (pad_to_mask_clearance 0))\n')
        for i, n in enumerate(NETS):
            f.write(f'(net {i} "{n}")\n')
        f.write('\n'.join(items))
        f.write('\n(gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts") '
                '(stroke (width 0.1) (type solid)) (fill none) (uuid "edge"))\n)\n')
    pro = {'board': {'design_settings': {'rules': {
        'min_clearance': CLEARANCE, 'min_track_width': 0.15, 'min_via_diameter': VIA,
        'min_through_hole_diameter': DRILL, 'min_hole_to_hole': 0.25,
        'min_hole_clearance': 0.25, 'min_copper_edge_clearance': 0.3},
        'rule_severities': {}}},
        'meta': {'filename': 'in.kicad_pro', 'version': 3},
        'net_settings': {'classes': [{'name': 'Default', 'clearance': CLEARANCE,
                                      'track_width': 0.15, 'via_diameter': VIA,
                                      'via_drill': DRILL}], 'meta': {'version': 4}}}
    for name in ('in.kicad_pro', 'out.kicad_pro'):
        with open(os.path.join(d, name), 'w') as f:
            json.dump(pro, f)
    return board


def test_route_lands_vias_clear():
    with tempfile.TemporaryDirectory() as d:
        board = _write_board(d)
        out = os.path.join(d, 'out.kicad_pcb')
        _rc, log = run_step(
            ['py_router/route_diff.py', board, out, '--nets', 'D_*',
             '--track-width', '0.15', '--diff-pair-gap', '0.15',
             '--via-size', str(VIA), '--via-drill', str(DRILL), '--grid-step', '0.1',
             '--clearance', str(CLEARANCE), '--no-gnd-vias'],
            outputs=[out])
        m = re.search(r'^JSON_SUMMARY: (.*)$', log, re.M)
        assert m, "route_diff printed no JSON_SUMMARY"
        summary = json.loads(m.group(1))
        assert summary['routed_diff_pairs'] == ['D'], summary['routed_diff_pairs']
        text = open(evidence(out, 'routed board')).read()
        vias = [(float(x), float(y), int(n)) for x, y, n in re.findall(
            r'\(via\s+\(at ([-\d.]+) ([-\d.]+)\).*?\(net (\d+)', text, re.S)]
        pair_vias = [v for v in vias if v[2] in (1, 2)]
        assert len(pair_vias) >= 2, f"the pair did not change layer: {vias}"
        for x, y, n in pair_vias:
            d_c = math.hypot(x - FOREIGN[0], y - FOREIGN[1])
            gap = d_c - VIA                       # copper edge to edge
            assert gap >= CLEARANCE - 0.0005, (
                f"{NETS[n]} via at ({x:.3f},{y:.3f}) is {gap:.4f} mm from the "
                f"foreign via, clearance {CLEARANCE}")
            assert d_c - DRILL >= 0.25 - 0.0005, f"hole-to-hole at ({x},{y})"
        print(f"  ok: {len(pair_vias)} pair vias, closest copper gap "
              f"{min(math.hypot(x - FOREIGN[0], y - FOREIGN[1]) - VIA for x, y, _ in pair_vias):.4f} mm")


if __name__ == '__main__':
    test_unit_landing_gate()
    test_chain_legs_on_board()
    test_route_lands_vias_clear()
    print("PASS test_2077_pair_via_landing")
