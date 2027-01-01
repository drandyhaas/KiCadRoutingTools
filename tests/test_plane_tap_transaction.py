#!/usr/bin/env python3
"""A plane-pad tap that rips is one transaction with the reconnects of the nets it ripped
(py_router/repair_planes.py: `_repair_planes_all`'s `_rip_tap`).

  python3 tests/test_plane_tap_transaction.py

A supply pad with no way to its plane gets a tap; where routed nets stand in the tap's way the repair rips them. The
tap used to be kept as soon as the tap alone was found. A ripped net was then routed again round it; where that
failed its original copper could not come back either -- the tap stood in its corridor -- and the board shipped the
net open: one supply pad's via bought with a whole routed signal. Now the tap stands only if every net it ripped, and
every other net whose copper their reconnect moved, ends no worse joined than it was; otherwise the board goes back as
it was before the rip, the nets that could not be routed round the tap are barred from being ripped for this pad, and
the tap is looked for again. A pad no tap serves at nobody's cost is left unserved and named.

The board is small and drawn here. The repair is the engine's own (repair_planes.repair_planes, in memory); three of
its calls are stood in for: the pad's plain tap finds no place; the tap that rips takes one net up and returns a via
on that net's own track (or, in check 3, nothing); the reconnect of a ripped net does what each check says.

1. The reconnect lays nothing: the tap is undone -- its via and track are neither on the board nor in what the step
   writes --, the ripped net is as the input wrote it, the tap is looked for again with that net barred, and the pad
   is named as left. Before: the tap was kept, the net's original copper refused against it, the net shipped open.
2. The reconnect joins the net again round the tap: the tap is kept, laid once, and the net ships its new copper
   once (the control: so it was).
3. The tap fails after ripping: the board is as it was at once, and no reconnect is run for a net that never needed
   one. Before: the net was left off the board and routed again from nothing.
4. The reconnect joins the ripped net by taking another net's track up: that net is worse off, so the tap is undone
   and its track is back. Before: the tap was kept and the other net lost its route.
5. A tap is kept, and the next pad's tap reads the pad loop's shared via map: the ripped net's new copper is in it.
   The reconnect lays that copper without telling the map, and the kept tap's own notice re-syncs the map's copper
   counts, so without the kept path dropping the maps the next tap read a map with a via site open on the new track.
6. An undone transaction's copper does not ship, so the smallest clearance it used (the output's DRC floor) and its
   narrowings (fab_tiers' disclosure) go back with it.
7. A net that one tap ripped and that is still a pad short is ripped for the next pad's tap too: that tap is a
   transaction with it as well. Before: the net was on the list of ripped nets already, so the second tap counted no
   victim, was kept unasked, and the net was left with none of its tracks.
8. A net that three taps in a row could not be routed round is ripped for no pad after them (TAPS_UNDONE_IN_A_ROW); one
   tap of them that stands, and the count begins anew. Before: the 38 ground balls of one array asked the same supplies
   for the same room one after the other, and each time all of a route run was spent on it.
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
TAP_VIA = (8.0, 12.0)            # on the first net's own track: the tap stands in that net's corridor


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


def shape(segs):
    return sorted((round(s.start_x, 3), round(s.start_y, 3), round(s.end_x, 3), round(s.end_y, 3), s.layer)
                  for s in segs)


def repair(tmp, name, tap, reconnect):
    """The plane repair of the board, in memory: a poured net G with one pad X on the front and no via, a signal A of
    three pads joined by two tracks and a signal B of two joined by one. `tap`: 'found' (the tap that rips takes A up
    and returns a via on A's track) or 'none' (it takes A up and finds nothing). `reconnect`: what the reconnect of A
    does -- 'nothing', 'round' (joins A again round the tap) or 'takes' (joins A and takes B's track up for it).
    -> everything the checks read."""
    import repair_planes as rdp
    import route
    from kicad_parser import Segment, parse_kicad_pcb
    path = os.path.join(tmp, name + '.kicad_pcb')
    write_board(path,
                [('X', 10.0, 10.0, 'G', 'F.Cu', 0.5, 0.5), ('Y', 4.0, 4.0, 'G', 'th', 1.0, 1.0),
                 ('A1', 6.0, 12.0, 'A', 'F.Cu', 0.5, 0.5), ('A2', 10.0, 12.0, 'A', 'F.Cu', 0.5, 0.5),
                 ('A3', 14.0, 12.0, 'A', 'F.Cu', 0.5, 0.5),
                 ('B1', 6.0, 15.0, 'B', 'F.Cu', 0.5, 0.5), ('B2', 14.0, 15.0, 'B', 'F.Cu', 0.5, 0.5)],
                [('G', 'In1.Cu', FULL)],
                [(6.0, 12.0, 10.0, 12.0, 'A', 'F.Cu'), (10.0, 12.0, 14.0, 12.0, 'A', 'F.Cu'),
                 (6.0, 15.0, 14.0, 15.0, 'B', 'F.Cu')])
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        pcb = parse_kicad_pcb(path)
    ids = {n.name: i for i, n in pcb.nets.items()}
    a, b, g = ids['A'], ids['B'], ids['G']
    before = {n: shape(s for s in pcb.segments if s.net_id == i) for n, i in (('A', a), ('B', b))}
    seen = dict(barred=[], routes=[])

    def no_tap(*_a, **_k):
        return SimpleNamespace(success=False, segments=[], via=None, clearance_used=None, blocked_cells=[],
                               params_label=None, reused_via_pos=None)

    def rip_tap(pad, pad_layer, net_id, pcb_data, tap_config, config, max_search_radius, via_size, via_drill,
                max_rip_nets, protected, first_failure, ripped_net_ids, verbose, write_lists=None, **_k):
        seen['barred'].append(a in protected)
        if a in protected:
            return None                     # (no other net to take up, no other site)
        rdp._rip_net_from_pcb(pcb_data, a)
        if write_lists is not None:
            for lst in write_lists:
                lst[:] = [d for d in lst if d.get('net_id') != a]
        if a not in ripped_net_ids:
            ripped_net_ids.append(a)
        if tap == 'none':
            return None
        return SimpleNamespace(
            success=True, clearance_used=None, blocked_cells=[], params_label=None, reused_via_pos=None,
            via={'x': TAP_VIA[0], 'y': TAP_VIA[1], 'size': 0.5, 'drill': 0.3, 'layers': ['F.Cu', 'B.Cu'],
                 'net_id': net_id},
            segments=[{'start': (10.0, 10.0), 'end': TAP_VIA, 'width': 0.15, 'layer': 'F.Cu', 'net_id': net_id}])

    def sub_route(_input, _output, net_names, **k):
        seen['routes'].append(list(net_names))
        board = k.get('pcb_data')
        if list(net_names) != ['A'] or board is None or reconnect == 'nothing':
            return 0, len(net_names), 0.0, {'results': []}
        if reconnect == 'takes':
            board.segments = [s for s in board.segments if s.net_id != b]
        way = [(6.0, 12.0), (6.0, 13.5), (10.0, 13.5), (10.0, 12.0), (14.0, 12.0)]
        laid = [Segment(start_x=p[0], start_y=p[1], end_x=q[0], end_y=q[1], width=0.15, layer='F.Cu', net_id=a)
                for p, q in zip(way, way[1:])]
        board.segments.extend(laid)
        return 1, 0, 0.0, {'results': [{'net_id': a, 'new_segments': laid, 'new_vias': []}]}

    keep = (rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route)
    rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route = no_tap, rip_tap, sub_route
    try:
        with contextlib.redirect_stdout(buf):
            out = rdp.repair_planes(path, '', ['G'], ['In1.Cu'], track_width=0.15, clearance=0.15,
                                    zone_clearance=0.15, grid_step=0.1, via_size=0.5, via_drill=0.3,
                                    routing_layers=list(LAYERS), pcb_data=pcb, return_results=True, dry_run=True,
                                    rip_blocker_nets=True)
    finally:
        rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route = keep
    if os.environ.get('SHOW'):
        print(buf.getvalue())
    _routes, _regions, new_vias, new_segs, strip_ids, _strips = out
    tap_via = lambda v: abs(v['x'] - TAP_VIA[0]) < 1e-6 and abs(v['y'] - TAP_VIA[1]) < 1e-6  # noqa: E731
    return SimpleNamespace(
        text=buf.getvalue(), seen=seen, before=before, a=a, b=b, g=g,
        now={n: shape(s for s in pcb.segments if s.net_id == i) for n, i in (('A', a), ('B', b))},
        tap_written=sum(1 for v in new_vias if tap_via(v)),
        tap_on_board=sum(1 for v in pcb.vias if abs(v.x - TAP_VIA[0]) < 1e-6 and abs(v.y - TAP_VIA[1]) < 1e-6),
        written={n: sorted((round(d['start'][0], 3), round(d['start'][1], 3), round(d['end'][0], 3),
                            round(d['end'][1], 3), d['layer']) for d in new_segs if d.get('net_id') == i)
                 for n, i in (('A', a), ('B', b))},
        stripped=sorted(strip_ids))


def main():
    tmp = tempfile.mkdtemp(prefix='tap_transaction_')

    # 1. the net the tap ripped cannot be routed round it
    r = repair(tmp, 'undone', 'found', 'nothing')
    if r.seen['routes'][:1] != [['A']]:
        print(f"\nBROKEN TEST: the repair did not rip a net for the tap and reconnect it ({r.seen})")
        return 2
    check('1. the net ripped for the tap is on the board as the input wrote it', r.now['A'] == r.before['A'],
          f"{r.now['A']}")
    check("1. ...and the writer keeps the input's text for it: nothing of it is written or stripped",
          not r.written['A'] and r.a not in r.stripped, f"written {r.written['A']}, stripped {r.stripped}")
    check('1. the tap is undone: its via is neither on the board nor in what the step writes',
          r.tap_written == 0 and r.tap_on_board == 0, f'written {r.tap_written}, on the board {r.tap_on_board}')
    check('1. the tap is looked for again with that net barred from being ripped', True in r.seen['barred'],
          f"asked with the net barred: {r.seen['barred']}")
    check('1. the pad is named as left', 'X.1' in r.text.split('Pads still unconnected')[-1]
          and 'Pads still unconnected' in r.text, 'the summary names it')

    # 2. the net is joined again round the tap (the control)
    r = repair(tmp, 'kept', 'found', 'round')
    check('2. a tap whose victim is routed again round it is kept, and laid once',
          r.tap_written == 1 and r.tap_on_board == 1, f'written {r.tap_written}, on the board {r.tap_on_board}')
    check("2. ...and the net ships its new copper once", len(r.written['A']) == 4 and r.now['A'] == r.written['A']
          and r.a in r.stripped, f"written {len(r.written['A'])} track(s), stripped {r.stripped}")

    # 3. the tap fails after ripping
    r = repair(tmp, 'failed', 'none', 'nothing')
    check('3. a tap that fails after ripping leaves the net as the input wrote it', r.now['A'] == r.before['A']
          and not r.written['A'] and r.a not in r.stripped, f"{r.now['A']}")
    check('3. ...at once: no reconnect is run for a net that never needed one', ['A'] not in r.seen['routes'],
          f"reconnects run: {r.seen['routes']}")

    # 4. the net is joined again at another net's cost
    r = repair(tmp, 'cost', 'found', 'takes')
    check("4. a tap whose victim's reconnect took another net's route is undone: that net's track is back",
          r.now['B'] == r.before['B'] and r.tap_on_board == 0 and r.tap_written == 0,
          f"the other net {r.now['B']}; tap on the board {r.tap_on_board}")
    check('4. ...and the ripped net is as the input wrote it', r.now['A'] == r.before['A'] and not r.written['A'],
          f"{r.now['A']}")

    # 5. the next pad's tap after a kept one
    seen = next_pad_map(tmp)
    if 'next' not in seen:
        print(f"\nBROKEN TEST: the second pad's tap never read the shared via map after a kept tap ({seen})")
        return 2
    check("5. after a kept tap the next pad's via map holds the ripped net's new copper",
          seen['next']['shared'] and seen['next']['fresh'],
          f"a via at {NEW_TRACK_CELL} on the new track: blocked in the shared map {seen['next']['shared']}, "
          f"in a fresh build {seen['next']['fresh']}")

    # 6. what an undone transaction disclosed of its copper goes with it
    import clearance_ledger
    import fab_tiers
    from kicad_parser import parse_kicad_pcb
    from plane_pad_tap import note_clearance_used
    from repair_planes import _BoardState
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(os.path.join(tmp, 'next.kicad_pcb'))
    marks = lambda: (pcb.board_info.min_clearance_used, clearance_ledger.get_min(),  # noqa: E731
                     len(fab_tiers._LEDGER['narrowed']))
    before = marks()
    was = _BoardState(pcb)
    note_clearance_used(pcb, 0.01, net_id=1, requested=0.15, site='an undone reconnect')
    laid = marks()
    was.restore()
    check('6. an undone transaction lowers no clearance floor and names no narrowing',
          laid != before and marks() == before, f'before {before}, laid {laid}, undone {marks()}')

    # 7. the same net ripped for a second pad
    first, now, routes = ripped_twice(tmp)
    if len(routes) < 2:
        print(f"\nBROKEN TEST: the second pad's tap never ripped the net again ({routes})")
        return 2
    check('7. a net ripped again for the next pad, and not joined round that tap, keeps what it had', now == first,
          f'{len(first)} track(s) after the first tap, {len(now)} after the second')

    # 8. one pad after another asks for the same net
    asked, runs = one_after_another(tmp, joins=())
    check('8. a net that three taps in a row could not be routed round is ripped for none after them', asked == [True] * 3 + [False] * 3 and runs == 3, f'asked of pad after pad: {asked}, reconnects {runs}')
    asked, runs = one_after_another(tmp, joins=('X3',))
    check('8. ...a tap that stands begins the count anew', asked == [True] * 6 and runs == 6, f'asked of pad after pad: {asked}, reconnects {runs}')

    print(f'\n{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    return 1 if BAD else 0


def one_after_another(tmp, joins):
    """Six pads of G, X1 to X6, each with no way to its plane but by a tap that rips A; the reconnect joins A round the taps of the pads JOINS alone.
    -> (of each pad in turn, whether its tap might rip A, how many reconnects were run)"""
    import repair_planes as rdp
    import route
    from kicad_parser import Segment, parse_kicad_pcb
    path = os.path.join(tmp, 'row.kicad_pcb')
    write_board(path, [('Y', 4.0, 4.0, 'G', 'th', 1.0, 1.0), ('A1', 6.0, 12.0, 'A', 'F.Cu', 0.5, 0.5), ('A2', 14.0, 12.0, 'A', 'F.Cu', 0.5, 0.5)]
                + [(f'X{i}', 3.0 + 2 * i, 8.0, 'G', 'F.Cu', 0.5, 0.5) for i in range(1, 7)],
                [('G', 'In1.Cu', FULL)], [(6.0, 12.0, 14.0, 12.0, 'A', 'F.Cu')])
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    a = {n.name: i for i, n in pcb.nets.items()}['A']
    asked, runs, at = {}, [], []

    def no_tap(*_a, **_k):
        return SimpleNamespace(success=False, segments=[], via=None, clearance_used=None, blocked_cells=[], params_label=None, reused_via_pos=None)

    def rip_tap(pad, pad_layer, net_id, pcb_data, tap_config, config, max_search_radius, via_size, via_drill,
                max_rip_nets, protected, first_failure, ripped_net_ids, verbose, write_lists=None, **_k):
        asked.setdefault(pad.component_ref, a not in protected)
        if a in protected:
            return None
        rdp._rip_net_from_pcb(pcb_data, a)
        for lst in write_lists or ():
            lst[:] = [d for d in lst if d.get('net_id') != a]
        ripped_net_ids.append(a)
        at[:] = [pad.component_ref]
        return SimpleNamespace(success=True, clearance_used=None, blocked_cells=[], params_label=None, reused_via_pos=None, segments=[],
                               via={'x': pad.global_x, 'y': 10.0, 'size': 0.5, 'drill': 0.3, 'layers': ['F.Cu', 'B.Cu'], 'net_id': net_id})

    def sub_route(_input, _output, net_names, **k):
        if list(net_names) != ['A'] or not at:
            return 0, 1, 0.0, {'results': []}
        runs.append(at.pop())
        if runs[-1] not in joins:
            return 0, 1, 0.0, {'results': []}
        laid = [Segment(start_x=6.0, start_y=12.0, end_x=14.0, end_y=12.0, width=0.15, layer='F.Cu', net_id=a)]
        k['pcb_data'].segments.extend(laid)
        return 1, 0, 0.0, {'results': [{'net_id': a, 'new_segments': laid, 'new_vias': []}]}
    keep = (rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route)
    rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route = no_tap, rip_tap, sub_route
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            rdp.repair_planes(path, '', ['G'], ['In1.Cu'], track_width=0.15, clearance=0.15, zone_clearance=0.15, grid_step=0.1, via_size=0.5, via_drill=0.3,
                              routing_layers=list(LAYERS), pcb_data=pcb, return_results=True, dry_run=True, rip_blocker_nets=True)
    finally:
        rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route = keep
    return [asked.get(f'X{i}') for i in range(1, 7)], len(runs)


NEW_TRACK_CELL = (8.0, 13.5)     # on the route the reconnect lays for A round the tap


def ripped_twice(tmp):
    """A comes with its fourth pad open. X's tap rips it and the reconnect joins the other three round the tap; X2's
    tap rips it again, and with that tap's via on the board no way is found for A. -> A's tracks after the first tap,
    at the end, and the reconnects run."""
    import repair_planes as rdp
    import route
    from kicad_parser import Segment, parse_kicad_pcb
    path = os.path.join(tmp, 'twice.kicad_pcb')
    write_board(path,
                [('X', 10.0, 10.0, 'G', 'F.Cu', 0.5, 0.5), ('X2', 16.0, 6.0, 'G', 'F.Cu', 0.5, 0.5),
                 ('Y', 4.0, 4.0, 'G', 'th', 1.0, 1.0), ('A4', 17.0, 16.0, 'A', 'F.Cu', 0.5, 0.5),
                 ('A1', 6.0, 12.0, 'A', 'F.Cu', 0.5, 0.5), ('A2', 10.0, 12.0, 'A', 'F.Cu', 0.5, 0.5),
                 ('A3', 14.0, 12.0, 'A', 'F.Cu', 0.5, 0.5)],
                [('G', 'In1.Cu', FULL)],
                [(6.0, 12.0, 10.0, 12.0, 'A', 'F.Cu'), (10.0, 12.0, 14.0, 12.0, 'A', 'F.Cu')])
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    a = {n.name: i for i, n in pcb.nets.items()}['A']
    routes, first = [], []

    def no_tap(*_a, **_k):
        return SimpleNamespace(success=False, segments=[], via=None, clearance_used=None, blocked_cells=[],
                               params_label=None, reused_via_pos=None)

    def rip_tap(pad, pad_layer, net_id, pcb_data, tap_config, config, max_search_radius, via_size, via_drill,
                max_rip_nets, protected, first_failure, ripped_net_ids, verbose, write_lists=None, **_k):
        if a in protected:
            return None
        rdp._rip_net_from_pcb(pcb_data, a)
        for lst in write_lists or ():
            lst[:] = [d for d in lst if d.get('net_id') != a]
        if a not in ripped_net_ids:
            ripped_net_ids.append(a)
        x, y = TAP_VIA if pad.component_ref == 'X' else (16.0, 12.0)
        return SimpleNamespace(
            success=True, clearance_used=None, blocked_cells=[], params_label=None, reused_via_pos=None, segments=[],
            via={'x': x, 'y': y, 'size': 0.5, 'drill': 0.3, 'layers': ['F.Cu', 'B.Cu'], 'net_id': net_id})

    def sub_route(_input, _output, net_names, **k):
        routes.append(list(net_names))
        if list(net_names) != ['A'] or any((v.x, v.y) == (16.0, 12.0) for v in k['pcb_data'].vias):
            return 0, 1, 0.0, {'results': []}
        way = [(6.0, 12.0), (6.0, 13.5), (10.0, 13.5), (10.0, 12.0), (14.0, 12.0)]
        laid = [Segment(start_x=p[0], start_y=p[1], end_x=q[0], end_y=q[1], width=0.15, layer='F.Cu', net_id=a)
                for p, q in zip(way, way[1:])]
        k['pcb_data'].segments.extend(laid)
        first[:] = shape(laid)
        return 0, 1, 0.0, {'results': [{'net_id': a, 'new_segments': laid, 'new_vias': []}]}

    keep = (rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route)
    rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route = no_tap, rip_tap, sub_route
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            rdp.repair_planes(path, '', ['G'], ['In1.Cu'], track_width=0.15, clearance=0.15,
                              zone_clearance=0.15, grid_step=0.1, via_size=0.5, via_drill=0.3,
                              routing_layers=list(LAYERS), pcb_data=pcb, return_results=True, dry_run=True,
                              rip_blocker_nets=True)
    finally:
        rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route = keep
    return first, shape(s for s in pcb.segments if s.net_id == a), routes


def next_pad_map(tmp):
    """Two pads of G need a rip: X's tap rips A and is kept once A is routed again round it, then X2's tap reads the
    pad loop's shared via map (plane_pad_tap.SharedViaMaps), as try_tap_pad does. -> what X2's tap saw at a cell on A's
    new track: blocked in the shared map, and in a map built fresh from the board."""
    import repair_planes as rdp
    import route
    from kicad_parser import Segment, parse_kicad_pcb
    from plane_obstacle_builder import build_via_obstacle_map
    from routing_config import GridCoord
    path = os.path.join(tmp, 'next.kicad_pcb')
    write_board(path,
                [('X', 10.0, 10.0, 'G', 'F.Cu', 0.5, 0.5), ('X2', 16.0, 6.0, 'G', 'F.Cu', 0.5, 0.5),
                 ('Y', 4.0, 4.0, 'G', 'th', 1.0, 1.0),
                 ('A1', 6.0, 12.0, 'A', 'F.Cu', 0.5, 0.5), ('A2', 10.0, 12.0, 'A', 'F.Cu', 0.5, 0.5),
                 ('A3', 14.0, 12.0, 'A', 'F.Cu', 0.5, 0.5)],
                [('G', 'In1.Cu', FULL)],
                [(6.0, 12.0, 10.0, 12.0, 'A', 'F.Cu'), (10.0, 12.0, 14.0, 12.0, 'A', 'F.Cu')])
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        pcb = parse_kicad_pcb(path)
    a = {n.name: i for i, n in pcb.nets.items()}['A']
    seen = {}

    def no_tap(pad, pad_layer, net_id, pcb_data, tap_config, shared_via_maps=None, **_k):
        if shared_via_maps is not None:
            for _ in range(3):              # (a key's whole-board map is built on its third request)
                m = shared_via_maps.get(tap_config, -1.0)
            if pad.component_ref == 'X2' and seen.get('kept') and 'next' not in seen:
                gx, gy = GridCoord(tap_config.grid_step).to_grid(*NEW_TRACK_CELL)
                fresh = build_via_obstacle_map(pcb_data, tap_config, net_id, verbose=False,
                                               same_net_pad_clearance=-1.0)
                seen['next'] = dict(shared=m is not None and bool(m.is_via_blocked(gx, gy)),
                                    fresh=bool(fresh.is_via_blocked(gx, gy)))
        return SimpleNamespace(success=False, segments=[], via=None, clearance_used=None, blocked_cells=[],
                               params_label=None, reused_via_pos=None)

    def rip_tap(pad, pad_layer, net_id, pcb_data, tap_config, config, max_search_radius, via_size, via_drill,
                max_rip_nets, protected, first_failure, ripped_net_ids, verbose, write_lists=None,
                shared_via_maps=None, **_k):
        if pad.component_ref != 'X' or a in protected or seen.get('kept'):
            return None
        # (the shared maps told of the rip, as _tap_pad_with_ripup tells them)
        if shared_via_maps is not None:
            shared_via_maps.note_net_ripped(a)
        rdp._rip_net_from_pcb(pcb_data, a)
        if shared_via_maps is not None:
            shared_via_maps.resync()
        if write_lists is not None:
            for lst in write_lists:
                lst[:] = [d for d in lst if d.get('net_id') != a]
        if a not in ripped_net_ids:
            ripped_net_ids.append(a)
        seen['kept'] = True
        return SimpleNamespace(
            success=True, clearance_used=None, blocked_cells=[], params_label=None, reused_via_pos=None,
            via={'x': TAP_VIA[0], 'y': TAP_VIA[1], 'size': 0.5, 'drill': 0.3, 'layers': ['F.Cu', 'B.Cu'],
                 'net_id': net_id},
            segments=[{'start': (10.0, 10.0), 'end': TAP_VIA, 'width': 0.15, 'layer': 'F.Cu', 'net_id': net_id}])

    def sub_route(_input, _output, net_names, **k):
        board = k.get('pcb_data')
        if list(net_names) != ['A'] or board is None:
            return 0, len(net_names), 0.0, {'results': []}
        way = [(6.0, 12.0), (6.0, 13.5), (10.0, 13.5), (10.0, 12.0), (14.0, 12.0)]
        laid = [Segment(start_x=p[0], start_y=p[1], end_x=q[0], end_y=q[1], width=0.15, layer='F.Cu', net_id=a)
                for p, q in zip(way, way[1:])]
        board.segments.extend(laid)
        return 1, 0, 0.0, {'results': [{'net_id': a, 'new_segments': laid, 'new_vias': []}]}

    keep = (rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route)
    rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route = no_tap, rip_tap, sub_route
    try:
        with contextlib.redirect_stdout(buf):
            rdp.repair_planes(path, '', ['G'], ['In1.Cu'], track_width=0.15, clearance=0.15,
                              zone_clearance=0.15, grid_step=0.1, via_size=0.5, via_drill=0.3,
                              routing_layers=list(LAYERS), pcb_data=pcb, return_results=True, dry_run=True,
                              rip_blocker_nets=True)
    finally:
        rdp.tap_pad_with_escalation, rdp._tap_pad_with_ripup, route.batch_route = keep
    if os.environ.get('SHOW'):
        print(buf.getvalue())
    return seen


if __name__ == '__main__':
    sys.exit(main())
