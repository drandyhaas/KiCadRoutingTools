#!/usr/bin/env python3
"""A net the plane repair puts back as the input wrote it ships no copper of the reconnect it undid
(py_router/repair_planes.py: the restore-first of a rip casualty, after a failed immediate reconnect).

  python3 tests/test_plane_restore_first_write_list.py

A pad repair's tap may rip a net that was open already. The net is reconnected at once, round the tap, and the tap is
kept if the net ends no worse joined than it was (the tap's transaction: tests/test_plane_tap_transaction.py); a
reconnect that joins only what was joined before leaves that copper on the board and in the lists the step writes,
and the net -- still open -- stays a casualty. At the end the casualties' copper is taken off the board and each is
first tried as the input wrote it: where that copper is still clear it comes back verbatim, the writer keeps the
input's text for the net, and the net leaves every list of casualties.

It left the lists the write-list reconcile scopes itself by too, so the partial reconnect's copper stayed in what the
step writes: the board in memory held the net as the input wrote it, the file that and the reroute on top. The
reroute had been found while another casualty was off the board; that casualty's kept copper was judged clear of the
board in memory, and the file shipped a via of it against the reroute's track (measured: three via-to-track
findings, one a short, and KiCad's shorting_items).

The board is small and drawn here: a signal of three pads with one track, its third pad joined to nothing. The repair
itself is the engine's own (repair_planes.repair_planes, in memory); three of its calls are stood in for: the pad's
plain tap fails; the tap that rips takes the signal up whole and finds a via clear of where it ran; the reconnect
joins the signal's first two pads again by another way, and not the third.

1. The path is the one described: the net was reconnected at once, as far as it was joined, and came back as the
   input wrote it.
2. No copper of that net is in what the step writes, and the net is in no list of nets whose input copper the writer
   strips -- so the file holds the net exactly as the input did. Before the fix the partial reroute was there.
"""
import contextlib
import io
import os
import sys
import tempfile
import uuid
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'py_tools'))

BAD = []
N = [0]
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
FULL = [(0.5, 0.5), (19.5, 0.5), (19.5, 19.5), (0.5, 19.5)]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def write_board(path, pads, zones, tracks, w=20, h=20):
    """a board: `pads` [(ref, x, y, net name, kind, size x, size y)] -- kind 'th' a plated hole on every layer, else
    the layer of an SMD pad --, `zones` [(net name, layer, outline)], `tracks` [(x1, y1, x2, y2, net name, layer)]"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nid = {n: i + 1 for i, n in enumerate(sorted({p[3] for p in pads} | {z[0] for z in zones}))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user)'
         ' (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, x, y, net, kind, sx, sy in pads:
        L += [f'\t(footprint "synth:P" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))']
        if kind == 'th':
            L.append(f'\t\t(pad "1" thru_hole circle (at 0 0) (size {sx} {sy}) (drill {round(sx / 2, 3)}) (layers "*.Cu" "*.Mask") (net {nid[net]} "{net}") (uuid "{U()}"))')
        else:
            L.append(f'\t\t(pad "1" smd rect (at 0 0) (size {sx} {sy}) (layers "{kind}") (net {nid[net]} "{net}") (uuid "{U()}"))')
        L.append('\t)')
    for x1, y1, x2, y2, net, layer in tracks:
        L.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width 0.15) (layer "{layer}") (net {nid[net]}) (uuid "{U()}"))')
    for net, layer, pts in zones:
        L += [f'\t(zone (net {nid[net]}) (net_name "{net}") (layer "{layer}") (uuid "{U()}") (hatch edge 0.5)',
              '\t\t(connect_pads yes (clearance 0.15))', '\t\t(min_thickness 0.2) (filled_areas_thickness no)',
              '\t\t(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))',
              '\t\t(polygon (pts ' + ' '.join(f'(xy {x} {y})' for x, y in pts) + '))', '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (w, 0)), ((w, 0), (w, h)), ((w, h), (0, h)), ((0, h), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def main():
    import repair_planes as rdp
    import route
    from kicad_parser import Segment, parse_kicad_pcb

    tmp = tempfile.mkdtemp(prefix='restore_first_')
    path = os.path.join(tmp, 'board.kicad_pcb')
    # a poured net G (an inner layer), one pad of it on the front with no via, another a plated hole; a signal A of
    # three pads in a row, the first two joined by a track and the third by nothing
    write_board(path,
                [('X', 10.0, 10.0, 'G', 'F.Cu', 0.5, 0.5), ('Y', 4.0, 4.0, 'G', 'th', 1.0, 1.0),
                 ('A1', 6.0, 12.0, 'A', 'F.Cu', 0.5, 0.5), ('A2', 10.0, 12.0, 'A', 'F.Cu', 0.5, 0.5),
                 ('A3', 14.0, 12.0, 'A', 'F.Cu', 0.5, 0.5)],
                [('G', 'In1.Cu', FULL)],
                [(6.0, 12.0, 10.0, 12.0, 'A', 'F.Cu')])
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        pcb = parse_kicad_pcb(path)
    a = next(i for i, n in pcb.nets.items() if n.name == 'A')
    before = sorted((round(s.start_x, 3), round(s.start_y, 3), round(s.end_x, 3), round(s.end_y, 3), s.layer)
                    for s in pcb.segments if s.net_id == a)
    calls = dict(tap=0, rip=0, route=[])

    def no_tap(*_a, **_k):
        """the pad's tap finds no place"""
        calls['tap'] += 1
        return SimpleNamespace(success=False, segments=[], via=None, clearance_used=None, blocked_cells=[],
                               params_label=None, reused_via_pos=None)

    def rip_and_fail(pad, pad_layer, net_id, pcb_data, tap_config, config, max_search_radius, via_size, via_drill,
                     max_rip_nets, plane_net_ids, result, ripped_net_ids, verbose, **_k):
        """the tap rips the signal, whole, and finds a via clear of where the signal ran"""
        calls['rip'] += 1
        rdp._rip_net_from_pcb(pcb_data, a)
        if a not in ripped_net_ids:
            ripped_net_ids.append(a)
        return SimpleNamespace(
            success=True, clearance_used=None, blocked_cells=[], params_label=None, reused_via_pos=None,
            via={'x': 10.0, 'y': 8.5, 'size': 0.5, 'drill': 0.3, 'layers': ['F.Cu', 'B.Cu'], 'net_id': net_id},
            segments=[{'start': (10.0, 10.0), 'end': (10.0, 8.5), 'width': 0.15, 'layer': 'F.Cu', 'net_id': net_id}])

    def part_route(_input, _output, net_names, **k):
        """the reconnect of the ripped net joins its first two pads, by another way, and not the third"""
        calls['route'].append(list(net_names))
        board = k.get('pcb_data')
        if list(net_names) != ['A'] or len(calls['route']) > 1 or board is None:
            return 0, len(net_names), 0.0, {'results': []}
        laid = [Segment(start_x=6.0, start_y=12.0, end_x=8.0, end_y=13.5, width=0.15, layer='F.Cu', net_id=a),
                Segment(start_x=8.0, start_y=13.5, end_x=10.0, end_y=12.0, width=0.15, layer='F.Cu', net_id=a)]
        board.segments.extend(laid)
        return 0, 1, 0.0, {'results': [{'net_id': a, 'new_segments': laid, 'new_vias': []}]}

    keep = (rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route)
    rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route = no_tap, rip_and_fail, part_route
    try:
        with contextlib.redirect_stdout(buf):
            out = rdp.repair_planes(path, '', ['G'], ['In1.Cu'], track_width=0.15, clearance=0.15,
                                    zone_clearance=0.15, grid_step=0.1, via_size=0.5, via_drill=0.3,
                                    routing_layers=list(LAYERS), pcb_data=pcb, return_results=True, dry_run=True,
                                    rip_blocker_nets=True)
    finally:
        rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route = keep
    text = buf.getvalue()
    if os.environ.get('SHOW'):
        print(text)
    took = ('immediate reconnect of 1 ripped net(s): A' in text and 'A identity-restored' in text
            and calls['rip'] >= 1 and calls['route'][:1] == [['A']])
    check('1. the net was ripped for a pad, reconnected at once as far as it was joined, and put back as the input wrote it', took,
          f"taps {calls['tap']}, rips {calls['rip']}, reconnects {calls['route']}; "
          + '; '.join(ln.strip() for ln in text.splitlines() if '#517' in ln)[:300])
    if not took:
        # (the path is not the one this file is about: nothing below would say anything of it)
        print(f'\nBROKEN TEST: the repair did not take the path described ({N[0] - len(BAD)} of {N[0]} checks hold)')
        return 2
    _routes, _regions, new_vias, new_segs, strip_ids, _strips = out
    mine = [(round(d['start'][0], 3), round(d['start'][1], 3), round(d['end'][0], 3), round(d['end'][1], 3),
             d['layer']) for d in new_segs if d.get('net_id') == a]
    check("2. no copper of the net is in what the step writes: the reconnect's part went with it", not mine
          and not [d for d in new_vias if d.get('net_id') == a], f'written for the net: {mine or "nothing"}')
    check("2. ...the writer keeps the input's text for the net", a not in strip_ids,
          f'nets whose input copper is stripped: {sorted(strip_ids)}')
    now = sorted((round(s.start_x, 3), round(s.start_y, 3), round(s.end_x, 3), round(s.end_y, 3), s.layer)
                 for s in pcb.segments if s.net_id == a)
    check('2. ...and the board in memory holds the net as the input wrote it', now == before, f'{now}')

    print(f'\n{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
