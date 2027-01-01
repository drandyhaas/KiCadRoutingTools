#!/usr/bin/env python3
"""A lane the QFN lattice leaves with no way where the board's own rules allow no smaller size (qfn_fanout/lattice_method.py, _ladder).

A 0.4 mm QFN-48 on four layers, ground poured on an inner one, pins 5 and 7 of each face ground's and every other pin a signal to a pad
straight out of it, at 0.144 mm clearance, a 0.2 mm track and a 0.4 mm via, which are the board's least. The first lattice is made to
leave pin 6 of the east face, between two ground pins, with no way.

1. BETWEEN TWO VIAS OF THE GROUND beside it, 0.7 mm apart, much as the lattice had laid them on a board: the lane is laid past
   them, and what of the ground's copper does not clear it is not laid, its pin left to the route, named in ties_dropped. Every
   other lane is out as well, no stub fanout, the whole clears.
2. The same with the ground poured nowhere: its pins need those vias, so they stay, and the lane gets the stub fanout.
3. BEHIND A VIA OF ITS NEIGHBOUR'S LANE: the two laid again together at the sizes they have. Before, with no smaller rung to go to, they
   were not.

    python3 tests/test_qfn_lattice_past_the_supply.py
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

CLR, TRACK, VIA, DRILL, N, PITCH, C = 0.144, 0.2, 0.4, 0.2, 12, 0.4, 3.0
FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def board(path, pour):
    """the board (the module's text), its pins numbered W, S, E, N, twelve each, {pin: its net's name}"""
    pins = []
    for face in 'WSEN':
        for i in range(N):
            o = (i - (N - 1) / 2) * PITCH * (-1 if face in 'EN' else 1)
            pins.append((len(pins) + 1, face, i, *((-C if face == 'W' else C, o, .85, .2) if face in 'WE' else (o, C if face == 'S' else -C, .2, .85))))
    net = {k: 'GND' if i in (4, 6) else f'S{k}' for k, _f, i, *_x in pins}
    names = [''] + sorted(set(net.values()))
    nid = {m: i for i, m in enumerate(names)}
    out = ['(kicad_pcb (version 20241229) (generator "t") (generator_version "9.0")', '  (general (thickness 1.6) (legacy_teardrops no))', '  (paper "A4")',
           '  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (13 "F.Paste" user) (25 "Edge.Cuts" user))',
           '  (setup (pad_to_mask_clearance 0))', *(f'  (net {i} "{m}")' for i, m in enumerate(names)),
           '  (footprint "t:QFN" (layer "F.Cu") (at 20 20)\n    (property "Reference" "U1" (at 0 -5 0) (layer "F.SilkS"))',
           *(f'    (pad "{k}" smd rect (at {x:g} {y:g}) (size {w} {h}) (layers "F.Cu" "F.Mask" "F.Paste") (net {nid[net[k]]} "{net[k]}"))' for k, _f, _i, x, y, w, h in pins),
           f'    (pad "{len(pins) + 1}" smd rect (at 0 0) (size 3.5 3.5) (layers "F.Cu" "F.Mask" "F.Paste") (net {nid["GND"]} "GND"))', '  )']
    for k, face, _i, x, y, _w, _h in pins:
        if net[k] != 'GND':
            at = (20 + (7 if face == 'E' else -7), 20 + y) if face in 'WE' else (20 + x, 20 + (7 if face == 'S' else -7))
            out.append(f'  (footprint "t:TP" (layer "F.Cu") (at {at[0]:g} {at[1]:g})\n    (property "Reference" "TP{k}" (at 0 -1 0) (layer "F.SilkS"))\n'
                       f'    (pad "1" smd rect (at 0 0) (size 0.2 0.2) (layers "F.Cu" "F.Mask") (net {nid[net[k]]} "{net[k]}")))')
    if pour:
        out.append(f'  (zone (net {nid["GND"]}) (net_name "GND") (layer "In1.Cu") (hatch edge 0.5) (connect_pads (clearance {CLR})) (min_thickness 0.2)\n'
                   '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.2)) (polygon (pts (xy 1 1) (xy 39 1) (xy 39 39) (xy 1 39))))')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(out) + '\n  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))\n)\n')
    with open(path[:-len('pcb')] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': CLR, 'min_track_width': TRACK, 'min_via_diameter': VIA, 'min_through_hole_diameter': DRILL,
                                                             'min_hole_to_hole': .25, 'min_copper_edge_clearance': .3, 'min_via_annular_width': .05}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': CLR, 'track_width': TRACK, 'via_diameter': VIA, 'via_drill': DRILL}]}}, f)
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(run_utils.evidence(path, 'the board'))


def fan_out(pcb, shut):
    """The part fanned out by the lattice, no size smaller than the step's allowed, its first lattice's copper changed by SHUT(report, copper) ->
    (tracks, vias, what the step says of the part, that lattice's copper as it was handed on)"""
    import copy
    import fab_tiers
    import qfn_fanout
    from qfn_fanout import lattice_method as LM
    QL, _RE = LM._lattice_modules()
    real, first, policy = QL.lay_part, [], fab_tiers.get_escalation_policy()

    def lay(*a, **k):
        rep, cop = real(*a, **k)
        if not first:
            shut(rep, cop)
            first.append(copy.deepcopy(cop))
        return rep, cop
    QL.lay_part = lay
    fab_tiers.set_escalation_policy('off')
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            tracks, vias, _failed = qfn_fanout.generate_qfn_fanout(pcb.footprints['U1'], pcb, method='lattice', clearance=CLR, track_width=TRACK,
                                                                   via_size=VIA, via_drill=DRILL, grid_step=0.1)
    finally:
        QL.lay_part = real
        fab_tiers.set_escalation_policy(*policy)
    return tracks, vias, dict(LM.LAST_PARTS['U1']), first[0]


MIDDLE, Y = 'S30', 20.2                                     # pin 6 of the east face, and its line; pins 5 and 7 are 0.4 mm to either side


def left_in(pcb, rep, cop, *more):
    """the lane of MIDDLE taken out of the first lattice, and MORE tracks and vias laid with it"""
    nid = {n.name: i for i, n in pcb.nets.items()}
    rep['exits'].pop(MIDDLE)
    rep['no_way'] = [MIDDLE]
    for kind in ('tracks', 'vias'):
        cop[kind][:] = [o for o in cop[kind] if o['net_id'] != nid[MIDDLE]]
    for net, *at in more:
        if len(at) == 1:
            cop['vias'].append({'x': at[0][0], 'y': at[0][1], 'size': VIA, 'drill': DRILL, 'layers': ['F.Cu', 'B.Cu'], 'net_id': nid[net]})
        else:
            cop['tracks'] += [{'start': a, 'end': b, 'width': TRACK, 'layer': 'F.Cu', 'net_id': nid[net]} for a, b in zip(at, at[1:])]


def two_vias(pcb):
    """the vias of the two ground pins beside it: 1.425 mm out, 0.35 mm to either side of its line"""
    def shut(rep, cop):
        g = next(i for i, n in pcb.nets.items() if n.name == 'GND')
        here = lambda x, y: 22.5 < x < 25 and Y - .7 < y < Y + .7                                          # noqa: E731
        cop['tracks'][:] = [t for t in cop['tracks'] if t['net_id'] != g or not (here(*t['start']) or here(*t['end']))]
        cop['vias'][:] = [v for v in cop['vias'] if v['net_id'] != g or not here(v['x'], v['y'])]
        left_in(pcb, rep, cop, *(q for d, e in ((-.4, -.35), (.4, .35)) for q in (('GND', (23.0, Y + d), (24.22, Y + d), (24.425, Y + e)), ('GND', (24.425, Y + e)))))
    return shut


def clears(pcb, tracks, vias):
    from qfn_fanout.lattice_method import clearance_refusals
    return clearance_refusals(pcb, tracks, vias, lambda a, b: CLR, 0.25, 0.3)


def of(items, net_id):
    return sorted(str(sorted((k, str(v)) for k, v in o.items() if k in ('start', 'end', 'x', 'y', 'layer'))) for o in items if o['net_id'] == net_id)


def main():
    with tempfile.TemporaryDirectory() as td:
        print('1. between the vias of two ground pins')
        pcb = board(os.path.join(td, 'poured.kicad_pcb'), True)
        nid = {n.name: i for i, n in pcb.nets.items()}
        tracks, vias, said, first = fan_out(pcb, two_vias(pcb))
        mine = [t for t in tracks if t['net_id'] == nid[MIDDLE]]
        far = max((max(t['start'][0], t['end'][0]) for t in mine), default=0)
        ok('the lane is laid by the lattice, out past them', said['path'] == 'lattice' and not said.get('no_way') and far > 24.6, (said, far))
        gone = said.get('ties_dropped') or []
        ok('what does not clear it is not laid, and named', gone and {g['net'] for g in gone} == {'GND'} and len([v for v in vias if v['net_id'] == nid['GND'] and v['x'] > 24 and abs(v['y'] - Y) < .7]) < 2, gone)
        others = [n for n in nid.values() if n and n not in (nid[MIDDLE], nid['GND'])]
        ok('every other lane is out as well', said['out'] == said['lanes'] == 40 and all(of(tracks, n) for n in others), (said['out'], said['lanes']))
        ok('the whole clears', not clears(pcb, tracks, vias), clears(pcb, tracks, vias))
        print('2. the ground poured nowhere')
        pcb = board(os.path.join(td, 'bare.kicad_pcb'), False)
        tracks, vias, said, first = fan_out(pcb, two_vias(pcb))
        ok('its vias stay, the lane gets the stub fanout', said['path'] == 'lattice+stubs' and said.get('stubbed') == [MIDDLE] and not said.get('ties_dropped')
           and of(vias, nid['GND']) == of(first['vias'], nid['GND']), said)
        print("3. behind a neighbour's lane")
        pcb = board(os.path.join(td, 'lane.kicad_pcb'), True)
        tracks, vias, said, first = fan_out(pcb, lambda rep, cop: left_in(pcb, rep, cop, ('S32', (23.9, 19.4), (23.9, 20.75))))
        ok('the two are laid again together, at the sizes they have', said['path'] == 'lattice' and not said.get('no_way') and not said.get('rungs'), said)
        ok('the neighbour\'s out of the way, the whole clears', not any(t['net_id'] == nid['S32'] and max(t['start'][1], t['end'][1]) > 20 for t in tracks if t['start'][0] > 23.5)
           and any(t['net_id'] == nid[MIDDLE] for t in tracks) and not clears(pcb, tracks, vias), clears(pcb, tracks, vias))
    print(f'\n{len(FAILS)} failed: {FAILS}' if FAILS else '\nall ok')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
