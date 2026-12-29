#!/usr/bin/env python3
"""A pad that lies on another part's pad as the board is given: a track of its
net may leave across that one pad (PCBData.overlaid_pads).

Two parts are drawn like that on purpose: a net tie for a Kelvin line on the
shunt's pad, a module's footprint without nets over the header it plugs into.
The two pads are one piece of copper before a track is laid, yet the foreign
one sealed ours: every net with such a pad stayed open.

  1. which pads: copper on copper, of two parts, on a layer both are on, both
     ways round, where theirs has no net, or a net that a tie joins to ours, or
     one of that pin alone; never two circuits the board keeps apart (a supply's
     capacitor placed on the ground's), nor two pads of one part
  2. the map a net is routed on: the one pad's track keep-out is off, the
     other pad of that part and every via cell stay, another net's map is
     as it was, and the map comes back exactly (the pad's net routed by the
     run or not; the base stamped static or not)
  3. the grade: such a track is accepted and named; a track of the net on the
     other pad of that part, a via of the net on the pad, and a track of a
     third net on it are violations
  4. the end pass (pad_contact): the track is no contact to rip, and the route
     step names it; the other three still are. KiCad reports it, naming the pad
     and the track, and the corpus grade pairs the two (kicad_drc_compare)
  5. a route step joins every net, across the pads of this kind that shut its
     own in and no others: the net of the shunt's pad reaches it beside the
     small one, whose only way out a track across it would shut in
  6. a net wider than the run's leaves that pad as far as its own width asks:
     it leaves a long pad by the near side and runs along it. The pad's
     keep-out is stamped for the run's track, and off the map; with nothing
     left to keep the wider line's half width from, the way lay too near, and
     the line was drawn at the run's width there, or 0.022 mm inside the
     clearance where nothing narrows it (the single lines of a pair)

Run:
    python3 tests/test_pad_on_a_foreign_pad.py
"""
import contextlib
import io
import os
import sys
import tempfile

os.environ['KICAD_PLAN_TOGETHER'] = '0'     # (the search's way across that pad)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools')]

RUN_ALL_TIMEOUT = 300

import numpy as np                                                    # noqa: E402

import check_drc as CD                                                # noqa: E402
from kicad_parser import parse_kicad_pcb                              # noqa: E402


def part(ref, x, y, pads):
    return (f'(footprint "t:{ref}" (layer "F.Cu") (at {x} {y})\n'
            f'  (property "Reference" "{ref}" (at 0 -3 0) (layer "F.SilkS")'
            f' (effects (font (size 1 1) (thickness 0.15))))\n  ' + '\n  '.join(pads) + ')')


def smd(num, x, y, w, h, net, shape='rect', layer='F.Cu'):
    return (f'(pad "{num}" smd {shape} (at {x} {y}) (size {w} {h}) (layers "{layer}")'
            f' (net {net[0]} "{net[1]}"))')


def hole(num, x, y, net=None):
    return (f'(pad "{num}" thru_hole circle (at {x} {y}) (size 1.7 1.7) (drill 1) (layers "*.Cu" "*.Mask")'
            + (f' (net {net[0]} "{net[1]}"))' if net else ')'))


LINE, POWER, OTHER, SIG = (1, 'LINE'), (2, 'POWER'), (3, 'OTHER'), (4, 'SIG')
PARTS = [
    # a shunt, and the net tie of its Kelvin line standing on its pad 1
    part('R1', 10, 10, [smd(1, 0, 0, 1.4, 1.0, POWER), smd(2, 4, 0, 1.4, 1.0, OTHER)]),
    part('T1', 10, 10, ['(net_tie_pad_groups "1, 2")', smd(1, 0, 0, 0.25, 0.25, LINE, 'circle'),
                        smd(2, -0.45, 0, 0.25, 0.25, POWER, 'circle')]),
    # a header, and a module's footprint without nets 0.08 mm beside it
    part('J1', 20, 10, [hole(1, 0, 0, SIG), hole(2, 0, 2.54, OTHER)]),
    part('M1', 20.08, 10, [hole(1, 0, 0), hole(2, 0, 2.54)]),
    # where the nets go
    part('U1', 10, 17, [smd(1, 0, 0, 0.5, 0.5, LINE), smd(2, 2, 0, 0.5, 0.5, POWER),
                        smd(3, 6, 0, 0.5, 0.5, OTHER), smd(4, 10, 0, 0.5, 0.5, SIG)]),
    # a pin not connected on a pad of ours
    part('N1', 30, 20, [smd(1, 0, 0, 1.0, 1.0, OTHER)]),
    part('N2', 30.2, 20, [smd(1, 0, 0, 1.0, 1.0, (5, 'unconnected-(N2-Pad1)'))]),
    # no such pair: two circuits (also where one is a strap between two pins of
    # its part), two pads of one part, and two parts' on two faces
    part('C1', 6, 14, [smd(1, 0, 0, 1.0, 1.0, POWER)]),
    part('C2', 6.3, 14, [smd(1, 0, 0, 1.0, 1.0, OTHER)]),
    part('S1', 33, 8, [smd(1, 0, 0, 1.0, 1.0, (6, 'STRAP')), smd(2, 0, 2, 1.0, 1.0, (6, 'STRAP'))]),
    part('S2', 33.3, 8, [smd(1, 0, 0, 1.0, 1.0, POWER)]),
    part('K1', 30, 10, [smd(1, 0, 0, 1.0, 1.0, POWER), smd(2, 0.4, 0, 1.0, 1.0, OTHER)]),
    part('A1', 30, 16, [smd(1, 0, 0, 1.0, 1.0, POWER)]),
    part('A2', 30, 16, [smd(1, 0, 0, 1.0, 1.0, OTHER, layer='B.Cu')]),
]
HEAD = ('(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))\n'
        '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
        + '(net 0 "")\n(net 5 "unconnected-(N2-Pad1)")\n(net 6 "STRAP")\n'
        + '\n'.join(f'(net {n} "{s}")' for n, s in (LINE, POWER, OTHER, SIG)) + '\n'
        + '(gr_rect (start 4 4) (end 36 22) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)))\n')


def write(folder, name, copper=(), parts=PARTS):
    path = os.path.join(folder, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(HEAD + '\n'.join(parts) + '\n' + '\n'.join(copper) + '\n)\n')
    return path


def track(x1, y1, x2, y2, net, layer='F.Cu'):
    return (f'(segment (start {x1} {y1}) (end {x2} {y2}) (width 0.2) (layer "{layer}") (net {net[0]})'
            f' (uuid "0000{abs(hash((x1, y1, x2, y2, net[0]))) % 10 ** 8:08d}"))')


def via(x, y, net):
    return (f'(via (at {x} {y}) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net {net[0]})'
            f' (uuid "0001{abs(hash((x, y, net[0]))) % 10 ** 8:08d}"))')


def quiet(f, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return f(*a, **k)


def name(p):
    return f'{p.component_ref}.{p.pad_number}'


def which_pads(got, folder):
    pcb = quiet(parse_kicad_pcb, write(folder, 'which'))
    pairs = {n: sorted((name(own), name(q)) for ours, q in pcb.overlaid_pads(n).values() for own in ours)
             for n in pcb.nets}
    got['which: ours on theirs, from both sides'] = (
        pairs[1] == [('T1.1', 'R1.1')] and ('R1.1', 'T1.1') in pairs[2])
    got['which: a pad without a net counts as theirs, and a pin not connected'] = (
        pairs[4] == [('J1.1', 'M1.1')] and pairs[3] == [('J1.2', 'M1.2'), ('N1.1', 'N2.1')])
    got['which: the net 0 has none of its own'] = not pairs[0]
    got['which: not two circuits, not two pads of one part, not two faces'] = (
        pairs[2] == [('R1.1', 'T1.1')] and not {'C1.1', 'C2.1', 'S1.1', 'S2.1', 'K1.1', 'K1.2', 'A1.1', 'A2.1'}
        & {n for L in pairs.values() for pair in L for n in pair})


def maps(got, folder):
    from obstacle_cache import build_working_obstacle_map, precompute_all_net_obstacles
    from obstacle_map import build_base_obstacle_map
    from routing_config import GridCoord, GridRouteConfig
    from routing_context import (build_incremental_obstacles, build_single_ended_obstacles,
                                 prepare_obstacles_inplace, restore_obstacles_inplace)
    cfg = GridRouteConfig(grid_step=0.1, clearance=0.2, track_width=0.2, via_size=0.6, via_drill=0.3,
                          layers=['F.Cu', 'B.Cu'])
    at, layers = GridCoord(cfg.grid_step).to_grid, {'F.Cu': 0, 'B.Cu': 1}
    # (over the pad beside ours; in its clearance; on the other pad of its part)
    spots = {1: ((10.5, 10.0), (10.9, 10.0), (14.0, 10.0)), 4: ((20.9, 10.0), (21.1, 10.0), (20.9, 12.54))}
    for net, there in spots.items():
        for routed in ([1, 2, 3, 4], [net]):
            for static in (False, True):
                pcb = quiet(parse_kicad_pcb, write(folder, 'map'))
                base = quiet(build_base_obstacle_map, pcb, cfg, routed, static_base=static)
                cache = quiet(precompute_all_net_obstacles, pcb, routed, cfg)
                work = quiet(build_working_obstacle_map, base, cache)
                before = work.content_digest()
                shut = lambda m: [m.is_blocked(*at(*p), 0) for p in there]        # noqa: E731
                sealed = shut(work)
                once = quiet(build_incremental_obstacles, work, pcb, cfg, net, routed, [], {}, layers, cache)[0]
                slow = quiet(build_single_ended_obstacles, base, pcb, cfg, [], routed, routed, net, None, {},
                             layers, net_obstacles_cache=cache)[0]
                other = 3 if 3 in routed else None
                third = None
                if other:
                    _s, cells = quiet(prepare_obstacles_inplace, work, pcb, cfg, other, routed, [], {}, layers, cache)
                    third = shut(work)[:2]
                    quiet(restore_obstacles_inplace, work, other, cache, cells)
                _s, cells = quiet(prepare_obstacles_inplace, work, pcb, cfg, net, routed, [], {}, layers, cache)
                during, vias = shut(work), [work.is_via_blocked(*at(*p)) for p in there[:2]]
                quiet(restore_obstacles_inplace, work, net, cache, cells)
                how = f'{pcb.nets[net].name}, {"all nets" if other else "it alone"} routed, {"static" if static else "counted"}'
                got[f'map: sealed before, open for its net but for the other pad ({how})'] = (
                    sealed == [True] * 3 and during == [False, False, True])
                got[f'map: the same for the second phase and the builder of one map ({how})'] = (
                    shut(once) == during and shut(slow) == during)
                got[f'map: no via let in ({how})'] = vias == [True, True]
                got[f'map: comes back exactly ({how})'] = work.content_digest() == before
                if other:
                    got[f'map: a third net still kept off ({how})'] = third == [True, True]


# (what is laid, is it a violation)
LAID = {
    'the track across the pad ours lies on': ([track(10, 10, 12, 12, LINE), track(12, 12, 12, 14, LINE)], False),
    'across the pad without a net': ([track(20, 10, 22, 10, SIG)], False),
    'a track of the net on the other pad of that part': ([track(10, 13, 14, 10, LINE)], True),
    'a via of the net on the pad': ([via(10.5, 10, LINE)], True),
    'a track of a third net on the pad': ([track(10.5, 10, 10.5, 13, OTHER)], True),
    'a track on the pad of another circuit that ours lies on': ([track(6, 14, 8, 14, POWER)], True),
}


def grade(got, folder):
    from pad_contact import forced_contacts, pad_contacts
    for k, (what, (copper, bad)) in enumerate(LAID.items()):
        path = write(folder, f'laid{k}', copper)
        rows = [v for v in quiet(CD.run_drc, path, clearance=0.2) if v['type'] != 'pad-pad']
        ours = [v for v in rows if not v.get('accepted')]
        named = [v for v in rows if v.get('accepted') == 'forced-contact']
        pcb = quiet(parse_kicad_pcb, path)
        got[f'grade: {what} -- {"a violation" if bad else "accepted, named"}'] = (
            bool(ours) == bad and bool(named) != bad)
        rip = pad_contacts(pcb, clearance=0.2)
        got[f'end pass: {what} -- {"a contact" if bad else "no contact to rip"}'] = bool(rip) == bad
        if not bad:
            want = {'T1.1': ('R1.1', 'LINE'), 'J1.1': ('M1.1', 'SIG')}
            got[f'named: {what}'] = (
                [(v['own_pad_ref'], v['pad_ref'], v['net1']) for v in named[:1]]
                == [(o, q, n) for o, (q, n) in want.items() if n == named[0]['net1']]
                and [(r['own_pad'], r['pad'], r['net']) for r in forced_contacts(pcb)]
                == [(o, q, n) for o, (q, n) in want.items() if n == named[0]['net1']])


def kicads_rows(got, _folder):
    sys.path.insert(0, os.path.join(ROOT, 'tests', 'stress'))
    from kicad_drc_compare import _drop_kicad_forced

    def item(kind, nets, pads, what=('pad', 'track')):
        return {'type': kind, 'nets': frozenset(nets), 'pads': pads, 'kinds': what}
    ours = [{'type': 'forced-contact', 'accepted': 'forced-contact', 'forced': ('R1.1', 'LINE')}]
    its = [item('shorting_items', ('LINE', 'POWER'), ('R1.1',)), item('clearance', ('LINE', 'POWER'), ('R1.1',))]
    others = [item('shorting_items', ('LINE', 'OTHER'), ('R1.2',)), item('shorting_items', ('OTHER', 'POWER'), ('R1.1',)),
              item('shorting_items', ('LINE', 'POWER'), ('R1.1',), ('pad', 'via')),
              item('hole_to_hole', ('LINE', 'POWER'), ('R1.1',))]
    got["KiCad's rows: the track on that pad is the accepted one, and nothing else is"] = (
        _drop_kicad_forced(its + others, ours) == (others, 2) and _drop_kicad_forced(its, []) == (its, 0))


def routed(got, folder):
    from check_connected import check_net_connectivity
    from route import batch_route
    src, dst = write(folder, 'in'), os.path.join(folder, 'out.kicad_pcb')
    quiet(batch_route, src, dst, ['LINE', 'SIG', 'POWER', 'OTHER'], layers=['F.Cu', 'B.Cu'], track_width=0.2,
          clearance=0.2, via_size=0.6, via_drill=0.3, grid_step=0.1)
    pcb = quiet(parse_kicad_pcb, dst)
    joined = {n: quiet(check_net_connectivity, n, [t for t in pcb.segments if t.net_id == n],
                       [v for v in pcb.vias if v.net_id == n], pcb.pads_by_net[n], [], pcb_data=pcb)['connected']
              for n in (1, 2, 3, 4)}
    got['route: both nets joined'] = joined[1] and joined[4]
    got['route: and the nets of the shunt and the header too'] = joined[2] and joined[3]
    rows = [v for v in quiet(CD.run_drc, dst, clearance=0.2) if v['type'] != 'pad-pad' and not v.get('accepted')]
    got['route: no violation by it'] = not [v for v in rows if {'LINE', 'SIG'} & {v.get('net1'), v.get('net2')}]
    on = {(name(p), t.net_id) for t in pcb.segments for f in pcb.footprints.values() for p in f.pads
          if p.net_id != t.net_id and p.component_ref != 'K1'
          and CD.check_pad_segment_overlap(p, t, 0.0, ['F.Cu', 'B.Cu'], 0.0)[0]}
    got['route: across the pads that shut ours in and no others'] = (
        on == {('R1.1', 1), ('M1.1', 4), ('M1.2', 3), ('N2.1', 3)})


def wide_beside(got, folder):
    from route import batch_route
    parts = [part('R1', 10, 10, [smd(1, 0, 0, 1.4, 4.0, POWER)]),
             part('T1', 10.5, 9, ['(net_tie_pad_groups "1, 2")', smd(1, 0, 0, 0.25, 0.25, LINE, 'circle'),
                                  smd(2, -0.45, 0, 0.25, 0.25, POWER, 'circle')]),
             part('U1', 10.5, 17, [smd(1, 0, 0, 0.5, 0.5, LINE)])]
    for wide in (0.2, 0.3):
        src, dst = write(folder, f'wide{wide}', parts=parts), os.path.join(folder, f'wide{wide}_o.kicad_pcb')
        quiet(batch_route, src, dst, ['LINE'], layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.2, via_size=0.6, via_drill=0.3, grid_step=0.1,
              power_nets=['LINE'], power_nets_widths=[wide])
        pcb = quiet(parse_kicad_pcb, dst)
        its = [t for t in pcb.segments if t.net_id == LINE[0]]
        # (along the pad: beside it, and off its copper)
        beside = [(min(t.start_x, t.end_x) - t.width / 2 - 10.7, t.width) for t in its if abs(t.start_x - t.end_x) < 1e-6 and min(t.start_x, t.end_x) > 10.75
                  and min(t.start_y, t.end_y) < 12 and max(t.start_y, t.end_y) > 9.5]
        # Mutation: the opened cells alone priced -- the wide one drawn at 0.2 mm.
        got[f'wide: a line of {wide:g} mm runs along that pad at its own width'] = bool(beside) and max(w for _g, w in beside) > wide - 1e-6
        got[f'wide: ...and keeps its clearance from it ({wide:g} mm)'] = bool(beside) and min(g for g, _w in beside) > 0.2 - 1e-3


def main():
    got = {}
    with tempfile.TemporaryDirectory() as folder:
        for f in (which_pads, maps, grade, kicads_rows, routed, wide_beside):
            f(got, folder)
    for what, ok in got.items():
        print(f'  {"PASS" if ok else "FAIL"}: {what}')
    bad = [w for w, ok in got.items() if not ok]
    print(f'\n{len(got) - len(bad)}/{len(got)} pass')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
