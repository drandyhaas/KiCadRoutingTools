#!/usr/bin/env python3
"""The checker's list of open pads names every one of them.

The list was told apart by x, y and part, to name a plated pad once and not once a layer. The two fingers of a double-sided connector
stand at one x and y as well: with both open it named one, and a pass that asks "no more open pads than before?" let the second go
unseen. (The net itself was always called open: that is told by the copper's parts.) What is held:

  1. two pads of a part at one point are two entries where they are open apart, one where they are joined to each other, and a plated
     pad stays one; the cached graph the passes ask answers the same on both of its ways;
  2. the improvement gate sees the second finger go;
  3. what looks a pad up again from the list tells the fingers apart: the names in the report, and the count by which the plane
     repair keeps or undoes a tap;
  4. that repair's last sweep, on a connector too fine for a via between its fingers: it took the pad that came last in the file, led
     the joined finger to a via, undid that, and left the open one open. It taps the open one, whichever comes last.

    python3 tests/test_open_pads_by_pad.py
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from check_connected import analyze_conn_excluding, check_net_connectivity, failed_pad  # noqa: E402
from improvement_gate import compare_connectivity, net_connectivity_map                 # noqa: E402
from kicad_parser import BoardInfo                                                      # noqa: E402
import repair_planes                                                                    # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via                      # noqa: E402

FAILS = []
BOARD = BoardInfo(layers={0: 'F.Cu', 2: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, 20.0, 10.0))


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def pad(num, layers, x=5.0, ref='J1', **how):
    return make_pad(1, x, 5.0, ref=ref, num=num, net_name='N', layers=layers, size_x=0.4, size_y=1.6, shape='rect',
                    **(how or dict(pad_type='smd')))


FINGERS = [pad('1', ['F.Cu']), pad('2', ['B.Cu'])]
REST = [pad(str(i), ['*.Cu'], x=12.0 + i, ref='U1', drill=0.3, pad_type='thru_hole') for i in range(3)]
TRUNK = [make_seg(12.0, 5.0, 14.0, 5.0, layer='F.Cu', width=0.2)]
WAYS = [make_seg(5.0, 5.0, 12.0, 5.0, layer=layer, width=0.2) for layer in ('F.Cu', 'B.Cu')]


def count():
    print('1. every open pad, once')
    for what, pads, vias, want in (
            ('two fingers, apart', FINGERS, [], [('F.Cu', 'J1'), ('B.Cu', 'J1')]),
            ('two fingers, a via in both', FINGERS, [make_via(5.0, 5.0)], [('F.Cu', 'J1')]),
            ('a plated pad', [pad('1', ['*.Cu'], drill=0.3, pad_type='thru_hole')], [], [('F.Cu', 'J1')]),
            ('a plated pad and one laid over it', [pad('1', ['*.Cu'], drill=0.3, pad_type='thru_hole'), pad('1', ['B.Cu'])], [],
             [('F.Cu', 'J1')]),
            ('pads of two parts', [FINGERS[0], pad('1', ['F.Cu'], ref='J2', x=5.0)], [], [('F.Cu', 'J1')])):
        res = check_net_connectivity(1, TRUNK, vias, pads + REST, [])
        got = [(p[2], p[3]) for p in res['disconnected_pads']]
        if what == 'pads of two parts':
            want = [('F.Cu', 'J1'), ('F.Cu', 'J2')]
        expect(got == want and not res['connected'], f'{what}: {got}')
    graph = check_net_connectivity(1, TRUNK + WAYS, [], FINGERS + REST, [], return_graph=True)['graph']
    for gone, want in (((), 0), ((1,), 1), ((2,), 1), ((1, 2), 2)):
        got = [len(analyze_conn_excluding(graph, gone, return_uf=uf)['disconnected_pads']) for uf in (False, True)]
        expect(got == [want, want], f'{len(gone)} of the two ways away: {got} open')


def gate():
    print('2. the second finger does not go unseen')

    def graded(ways):
        return net_connectivity_map(make_pcb(segments=TRUNK + ways, nets={1: make_net(1, 'N')}, pads_by_net={1: FINGERS + REST},
                                             board_info=BOARD))
    cmp = compare_connectivity(graded(WAYS[1:]), graded([]), lambda n: 'N')
    expect(cmp['worsened'] == [('N', 1, 2)], f"one open, then both: worsened {cmp['worsened']}")


def again():
    print('3. the pad found again from its entry')
    open_ = check_net_connectivity(1, TRUNK, [], FINGERS + REST, [])['disconnected_pads']
    got = [failed_pad(FINGERS + REST, p)['pad_number'] for p in open_]
    expect(got == ['1', '2'], f'named {got}')
    one = check_net_connectivity(1, TRUNK + WAYS[:1], [], FINGERS + REST, [])['disconnected_pads']
    got = [repair_planes.pad_floating_entries(one, f) for f in FINGERS]
    expect(got == [0, 1], f'the back one open: entries {got}')


CONNECTOR = """(kicad_pcb (version 20241229) (generator "synth")
 (general (thickness 1.6))
 (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
 (setup (pad_to_mask_clearance 0))
 (net 0 "") (net 1 "N") (net 2 "A") (net 3 "B")
 (gr_rect (start 0 0) (end 20 14) (layer "Edge.Cuts") (uuid "edge"))
 (footprint "t:edge" (layer "F.Cu") (uuid "j1") (at 10 6)
  (property "Reference" "J1" (at 0 0) (layer "F.SilkS"))
%s )
 (footprint "t:two" (layer "F.Cu") (uuid "u1") (at 4 10)
  (property "Reference" "U1" (at 0 0) (layer "F.SilkS"))
  (pad "1" thru_hole circle (at 0 0) (size 1 1) (drill 0.5) (layers "*.Cu") (net 1 "N") (uuid "u11"))
  (pad "2" thru_hole circle (at 3 0) (size 1 1) (drill 0.5) (layers "*.Cu") (net 1 "N") (uuid "u12")))
 (segment (start 10 6) (end 10 8.6) (width 0.2) (layer "%s") (net 1) (uuid "s1"))
 (via (at 10 8.6) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1) (uuid "v1"))
 (zone (net 1) (net_name "N") (layer "In1.Cu") (uuid "z1") (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.2)
  (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))
  (polygon (pts (xy 0.5 0.5) (xy 19.5 0.5) (xy 19.5 13.5) (xy 0.5 13.5))))
)
"""


def sweep():
    print('4. the last sweep taps the open finger')
    finder = repair_planes.find_unconnected_plane_pads
    repair_planes.find_unconnected_plane_pads = lambda *a, **k: []      # (the finder before it; a dry run leaves out the join after it)
    try:
        for joined, bare in (('F.Cu', 'B.Cu'), ('B.Cu', 'F.Cu')):
            for last in (joined, bare):
                rows = [f'  (pad "{num}" smd rect (at {dx} 0) (size {size}) (layers "{layer}") (net {net} "{name}") (uuid "{num}"))\n'
                        for layer in ((bare, joined) if last == joined else (joined, bare))
                        for num, dx, net, name, size in ((f'{layer[0]}1', -0.5, 2, 'A', '0.6 3'), (f'{layer[0]}2', 0, 1, 'N', '0.2 1.6'),
                                                         (f'{layer[0]}3', 0.5, 3, 'B', '0.6 3'))]
                with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()) as said:
                    board = os.path.join(td, 'b.kicad_pcb')
                    with open(board, 'w', encoding='utf-8') as fh:
                        fh.write(CONNECTOR % (''.join(rows), joined))
                    pcb = repair_planes.parse_kicad_pcb(board)
                    repair_planes.repair_planes(board, '', ['N'], ['In1.Cu'], pcb_data=pcb, dry_run=True, clearance=0.1,
                                                track_width=0.1, via_size=0.45, via_drill=0.2, grid_step=0.05)
                res = check_net_connectivity(1, [s for s in pcb.segments if s.net_id == 1], [v for v in pcb.vias if v.net_id == 1],
                                             pcb.pads_by_net[1], pcb.zones, pcb_data=pcb)
                forced = [ln.strip() for ln in said.getvalue().splitlines() if ln.strip().startswith('Pad J1.')]
                expect(res['connected'] and len(forced) == 1 and forced[0].startswith(f'Pad J1.{bare[0]}2 '),
                       f'joined on {joined}, {"the joined" if last == joined else "the open"} one last in the file: '
                       f'{"whole" if res["connected"] else "open"}, {forced}')
    finally:
        repair_planes.find_unconnected_plane_pads = finder


if __name__ == '__main__':
    count()
    gate()
    again()
    sweep()
    print(f'\n{len(FAILS)} FAILED' if FAILS else '\nPASS')
    sys.exit(1 if FAILS else 0)
