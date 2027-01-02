#!/usr/bin/env python3
"""Off-board pads must be skipped, never routed toward (issue #291).

The edge keep-out only blocks a few grid cells past the outline bbox, so an
edge between TWO off-board pads used to route entirely in the unblocked space
beyond it, drawing real copper 20-50mm off the board (framework_dock /
pico_disp / apple1 corpus boards). Pads clearly outside the Edge.Cuts outline
are now dropped from every routing endpoint set:

- check_drc.make_off_board_test: the shared test (outline + cutouts, bbox
  fallback, edge-hugging tolerance)
- connectivity.get_net_endpoints / get_multipoint_net_pads: single-ended and
  multipoint routing (route.py, GUI, rip/reroute loops)
- plane_obstacle_builder.identify_target_pads: route_planes.py taps
- plane_pad_tap.find_unconnected_plane_pads: repair_planes.py

A pad whose middle is off the board and whose copper reaches onto it -- a half
hole at the edge, a land that overhangs it -- is routed to where that copper is
(art_terminals.pads_with_a_shut_middle), and no nearer to the edge than a
track may come. One that reaches in less than that is skipped as the others are.

    python3 tests/test_off_board_pads.py
"""
import contextlib
import io
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router'))  # #522
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_tools'))  # #522

from kicad_parser import parse_kicad_pcb
from check_drc import make_off_board_test


def _rect_edge(x1, y1, x2, y2):
    pts = [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]
    out = []
    for i in range(4):
        a, b = pts[i], pts[(i + 1) % 4]
        out.append(f' (gr_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) '
                   f'(layer "Edge.Cuts") (width 0.1))')
    return "\n".join(out)


def _fp(ref, x, y, pads):
    """pads: list of (pad_number, local_x, local_y, net_id, net_name)"""
    body = "\n".join(
        f'  (pad "{n}" smd rect (at {lx} {ly}) (size 1 1) (layers "F.Cu") '
        f'(net {nid} "{nname}"))'
        for n, lx, ly, nid, nname in pads)
    return (f' (footprint "test:{ref}" (layer "F.Cu") (at {x} {y})\n'
            f'  (property "Reference" "{ref}" (at 0 -2) (layer "F.SilkS"))\n'
            f'{body}\n )')


def _board(footprints, nets):
    net_decls = "\n".join(f' (net {nid} "{name}")' for nid, name in nets)
    return ('(kicad_pcb (version 20221018) (generator test)\n'
            ' (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n'
            ' (net 0 "")\n'
            f'{net_decls}\n'
            f'{_rect_edge(0, 0, 30, 30)}\n'
            + "\n".join(footprints) + '\n)')


def run():
    fails = []

    def check(name, cond):
        print(f"  {'PASS' if cond else 'FAIL'}  {name}")
        if not cond:
            fails.append(name)

    # --- make_off_board_test unit checks ---
    board = _board([_fp('R1', 5, 5, [('1', 0, 0, 1, 'A')])], [(1, 'A')])
    with tempfile.NamedTemporaryFile('w', suffix='.kicad_pcb', delete=False) as f:
        f.write(board)
        path = f.name
    try:
        pcb = parse_kicad_pcb(path)
        off = make_off_board_test(pcb.board_info)
        check("test exists when outline parsed", off is not None)
        check("inside point on board", not off(15, 15))
        check("point 20mm out is off-board", off(50, 15))
        check("point ON the outline stays routable", not off(30, 15))
        check("point 0.3mm out (edge-hugging pad) stays routable", not off(30.3, 15))
        check("point 1mm out is off-board", off(31.0, 15))
    finally:
        os.unlink(path)

    # No outline at all -> no test possible
    from types import SimpleNamespace
    check("no outline/bounds -> None",
          make_off_board_test(SimpleNamespace(board_outline=[], board_cutouts=[],
                                              board_bounds=None)) is None)
    # bbox fallback
    off_bb = make_off_board_test(SimpleNamespace(board_outline=[], board_cutouts=[],
                                                 board_bounds=(0, 0, 30, 30)))
    check("bbox fallback: inside", not off_bb(15, 15))
    check("bbox fallback: outside", off_bb(35, 15))

    # --- routing must draw no copper toward off-board pads ---
    # Net 1 "OFF2": 2-pad net, far pad 30mm off-board -> skipped, fails fast.
    # Net 2 "OFFMP": multipoint, 2 pads on-board + 2 clustered off-board ->
    #   the off-board cluster must NOT be connected off-board (the #291 bug);
    #   the on-board pair must still route.
    footprints = [
        _fp('R1', 5, 5, [('1', 0, 0, 1, 'OFF2')]),
        _fp('R2', 60, 15, [('1', 0, 0, 1, 'OFF2')]),
        _fp('U1', 10, 25, [('1', 0, 0, 2, 'OFFMP'), ('2', 3, 0, 2, 'OFFMP')]),
        _fp('U2', 60, 40, [('1', 0, 0, 2, 'OFFMP'), ('2', 3, 0, 2, 'OFFMP')]),
    ]
    board = _board(footprints, [(1, 'OFF2'), (2, 'OFFMP')])
    tmpdir = tempfile.mkdtemp()
    inp = os.path.join(tmpdir, 'in.kicad_pcb')
    outp = os.path.join(tmpdir, 'out.kicad_pcb')
    with open(inp, 'w') as f:
        f.write(board)
    from route import batch_route
    batch_route(inp, outp, ['OFF2', 'OFFMP'], layers=['F.Cu', 'B.Cu'],
                track_width=0.2, clearance=0.2, grid_step=0.1)
    routed = parse_kicad_pcb(outp)
    bb = routed.board_info.board_bounds

    def seg_off(s):
        return not (bb[0] - 0.001 <= s.start_x <= bb[2] + 0.001 and
                    bb[1] - 0.001 <= s.start_y <= bb[3] + 0.001 and
                    bb[0] - 0.001 <= s.end_x <= bb[2] + 0.001 and
                    bb[1] - 0.001 <= s.end_y <= bb[3] + 0.001)

    off_segs = [s for s in routed.segments if seg_off(s)]
    off_vias = [v for v in routed.vias
                if not (bb[0] <= v.x <= bb[2] and bb[1] <= v.y <= bb[3])]
    check("no segments outside the outline", not off_segs)
    check("no vias outside the outline", not off_vias)
    onboard_mp = [s for s in routed.segments if s.net_id == 2]
    check("on-board multipoint pair still routed", len(onboard_mp) >= 1)

    # --- a pad with its middle off the board, whose copper reaches onto it ---
    half = (' (footprint "test:U3" (layer "F.Cu") (at 31.2 8)\n  (property "Reference" "U3" (at 0 -2) (layer "F.SilkS"))\n'
            '  (pad "1" thru_hole circle (at 0 0) (size 4.2 4.2) (drill 3) (layers "*.Cu") (net 1 "HALF"))\n )')
    land = (' (footprint "test:U4" (layer "B.Cu") (at 31.3 15)\n  (property "Reference" "U4" (at 0 -2) (layer "B.SilkS"))\n'
            '  (pad "1" smd rect (at 0 0) (size 4 1.4) (layers "B.Cu") (net 2 "LAND"))\n'
            '  (pad "2" smd rect (at -0.6 5) (size 1.6 1) (layers "B.Cu") (net 3 "SHORT"))\n )')
    nets = [(1, 'HALF'), (2, 'LAND'), (3, 'SHORT')]
    with open(inp, 'w') as f:
        f.write(_board([half, land] + [_fp(f'R{n}', 8, 5 * n, [('1', 0, 0, n, name), ('2', 3, 0, n, name)]) for n, name in nets], nets))
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        batch_route(inp, outp + '2', [n for _i, n in nets], layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.2, grid_step=0.1)
    edge = parse_kicad_pcb(outp + '2')
    from check_connected import check_net_connectivity
    joined = {n: check_net_connectivity(i, [s for s in edge.segments if s.net_id == i], [v for v in edge.vias if v.net_id == i],
                                        edge.pads_by_net[i], pcb_data=edge)['connected'] for i, n in nets}
    check(f"a half hole and an overhanging land are joined, a pad that hardly reaches in is not {joined}",
          joined == {'HALF': True, 'LAND': True, 'SHORT': False})
    reach = max(max(s.start_x, s.end_x) + s.width / 2 for s in edge.segments)
    check(f"...and no track comes nearer to the edge than it may ({reach:.3f} of 30)", 27 < reach <= 30 - 0.2 + 1e-6)
    said = said.getvalue()
    check("the run names them, and the third as skipped", 'land~U3.1' in said and 'land~U4.1' in said and 'SHORT (U4.2)' in said and 'SKIPPED' in said
          and 'HALF (U3.1)' not in said)
    check("the board keeps no terminal of the run", not [r for r in edge.footprints if r.startswith('land~')])

    # --- a pad with its middle on copper its part draws: a solder jumper that is closed, and two parts one on the other ---
    def jumper(ref, x, y, a, b, turned=''):
        pads = ''.join(f'  (pad "{n}" smd rect (at {lx} 0) (size 1 0.8) (layers "F.Cu") (net {i} "{name}"))\n' for n, lx, (i, name) in (('1', -0.6, a), ('2', 0.6, b)))
        return (f' (footprint "test:{ref}" (layer "F.Cu") (at {x} {y}{turned})\n  (property "Reference" "{ref}" (at 0 -2) (layer "F.SilkS"))\n{pads}'
                '  (fp_poly (pts (xy -0.9 -0.2) (xy 0.9 -0.2) (xy 0.9 0.2) (xy -0.9 0.2)) (stroke (width 0) (type solid)) (fill solid) (layer "F.Cu"))\n )')
    nets = [(1, 'IN'), (2, 'OUT'), (3, 'P'), (4, 'Q'), (5, 'R')]
    with open(inp, 'w') as f:
        f.write(_board([jumper('SJ1', 15, 10, nets[0], nets[1]), jumper('NT1', 15, 20, nets[2], nets[4]), jumper('NT2', 15, 20, nets[3], nets[4])]
                       + [_fp(f'R{i}', 8 if i % 2 else 22, 4 + 4 * i, [('1', 0, 0, i, name)]) for i, name in nets], nets))
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        batch_route(inp, outp + '3', [n for _i, n in nets], layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.1, grid_step=0.1)
    tied = parse_kicad_pcb(outp + '3')
    ends = {n: [(round(x, 2), round(y, 2)) for s in tied.segments if s.net_id == i and not s.graphic for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)) if 13 < x < 17]
            for i, n in nets}
    check(f"both pads of a closed jumper are joined at their outer ends, off the bridge {ends['IN']} {ends['OUT']}",
          ends['IN'] and ends['OUT'] and all(x < 14.1 or abs(y - 10) >= 0.4 - 1e-6 for x, y in ends['IN']) and all(x > 15.9 or abs(y - 10) >= 0.4 - 1e-6 for x, y in ends['OUT']))
    check("a pad that lies on another net's gets no place", 'land~SJ1.1' in said.getvalue() and not any(f'land~{r}.1' in said.getvalue() for r in ('NT1', 'NT2')))

    # --- plane tools skip off-board pads ---
    with open(inp, 'w') as f:
        f.write(board)
    from plane_obstacle_builder import identify_target_pads
    from plane_pad_tap import find_unconnected_plane_pads
    pcb2 = parse_kicad_pcb(inp)
    tp = identify_target_pads(pcb2, 2, 'B.Cu')
    off_types = [p['type'] for p in tp
                 if not (bb[0] <= p['pad'].global_x <= bb[2])]
    check("identify_target_pads marks off-board pads",
          off_types and all(t == 'off_board' for t in off_types))
    check("off-board pads need no via/trace",
          all(not p['needs_via'] and not p['needs_trace']
              for p in tp if p['type'] == 'off_board'))
    unconn = find_unconnected_plane_pads(pcb2, 2, {'B.Cu'})
    check("find_unconnected_plane_pads skips off-board pads",
          all(bb[0] <= pad.global_x <= bb[2] for pad, _ in unconn))

    print()
    if fails:
        print(f"FAILED: {len(fails)} check(s): {fails}")
        return 1
    print("All checks passed")
    return 0


if __name__ == '__main__':
    sys.exit(run())
