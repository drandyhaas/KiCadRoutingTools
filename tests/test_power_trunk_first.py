#!/usr/bin/env python3
"""A wide power net's trunk is routed at its width first; a branch to a pad
that carries no current takes the default width and is not under width.

Which pads carry current is the analyze-power-nets skill's judgement, from the
SAME code (power_paths, which py_tools/analyze_power_paths re-exports): the
parts' roles, the skill's tracing, and -- when the skill recorded one -- the
agent's classification. When unsure a pad carries current.

What must hold:
  * pad_current_reason: a pull-up / divider / filter cap to a net nothing
    draws on carries none; a decoupling cap (its other side ground) does; a
    pin the board types as a signal pin carries none; a pad nobody can read
    (no metadata, no classification) does, and so does a pull-up to it; with
    the agent's supply_nets, a sink's pads on other nets carry none;
  * the recorded classification (save_power_analysis) round-trips through
    the board's records and changes the judgement;
  * compute_component_mst_edges: deferred components join last, and a trunk
    edge lands on pads that carry current (passive);
  * branch_segment_ids: the branch to a non-current pad is found, across a
    pour too and into its middle of a trunk track; copper between two things
    that carry current never is;
  * power_width_report: branch copper is reported as branch_mm and is not
    under width;
  * a real board with pin metadata: the skill's judgement there (a pull-up to
    an enable, a chip-select input tied high).

    python3 tests/test_power_trunk_first.py
"""
import json
import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'py_tools'))
sys.path.insert(0, HERE)

from synth import make_pad, make_seg, make_via  # noqa: E402

fails = []


def check(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name
          + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


def comp(ref, role, nets, fns=None, types=None, supply=None):
    from power_paths import ComponentInfo
    c = ComponentInfo(ref=ref, value='', footprint_name='', pad_count=len(nets),
                      net_connections=dict(nets),
                      pin_functions=dict(fns or {}), pin_types=dict(types or {}))
    c.role = role
    if supply:
        c.supply_nets = list(supply)
        c.classified = True
    return c


def t_reason():
    from power_paths import (ComponentRole as R, pad_current_reason,
                             nets_that_may_carry_current)
    comps = {
        # an IC whose pins are typed: VDD power_in on +5V, EN an input
        'U1': comp('U1', R.CURRENT_SINK, {'1': '+5V', '2': 'EN', '3': 'GND'},
                   {'1': 'VDD', '2': 'EN', '3': 'GND'},
                   {'1': 'power_in', '2': 'input', '3': 'power_in'}),
        'R1': comp('R1', R.SHUNT, {'1': '+5V', '2': 'EN'}),        # pull-up
        'C1': comp('C1', R.SHUNT, {'1': '+5V', '2': 'GND'}),       # decap
        # an IC nobody can read: no pin metadata at all
        'U2': comp('U2', R.CURRENT_SINK, {'1': '+5V', '2': 'MYSTERY'}),
        'R2': comp('R2', R.SHUNT, {'1': '+5V', '2': 'MYSTERY'}),
        'J1': comp('J1', R.UNKNOWN, {'1': '+5V', '2': 'CC'}),
        'R3': comp('R3', R.SHUNT, {'1': '+5V', '2': 'CC'}),        # to a connector
        # the agent said the sense chip draws on +3V3 only
        'U3': comp('U3', R.CURRENT_SINK, {'1': '+3V3', '2': '+5V', '3': 'GND'},
                   supply=['+3V3']),
    }
    may = nets_that_may_carry_current(comps, [], asked=['+5V'])
    why = lambda ref, pad: pad_current_reason(comps[ref], pad, comps[ref].net_connections[pad], may)  # noqa: E731
    check('a pull-up to an input pin carries no current', why('R1', '1') is not None, why('R1', '1'))
    check('a decoupling cap carries current (its other side is ground)', why('C1', '1') is None)
    check('a pin the board types as an input carries no current', why('U1', '2') is not None, why('U1', '2'))
    check('a typed supply pin carries current', why('U1', '1') is None)
    check('a pad nobody can read carries current', why('U2', '1') is None)
    check('a pull-up to a pad nobody can read carries current (unsure)', why('R2', '1') is None)
    check('a pull-up to an UNKNOWN part carries current (unsure)', why('R3', '1') is None)
    check("with the agent's supply_nets, a sink's pad on another net carries none",
          why('U3', '2') is not None, why('U3', '2'))
    check("...and its pad on the named supply carries current", why('U3', '1') is None)
    check("...and its ground pad carries current", why('U3', '3') is None)


def t_record():
    """The skill's classification reaches the route step through the board's
    records: save_power_analysis, then pads_without_current reads it."""
    from analyze_power_paths import (analyze_pcb, classify_component, ComponentRole as R,
                                     trace_power_paths, save_power_analysis)
    from kicad_parser import parse_kicad_pcb
    from power_paths import pads_without_current, load_power_analysis
    src = os.path.join(ROOT, 'kicad_files', 'watchy.kicad_pcb')
    d = tempfile.mkdtemp(prefix='ptf_')
    try:
        board = os.path.join(d, 'b.kicad_pcb')
        shutil.copy(src, board)
        with open(os.path.join(d, 'b.kicad_pro'), 'w') as f:
            json.dump({'meta': {'filename': 'b.kicad_pro'}}, f)
        before = pads_without_current(parse_kicad_pcb(board), ['+3V3'], ['+3V3'])
        comps, pcb = analyze_pcb(board)
        # the agent: U6 (an IMU) draws on VBUS only -- deliberately odd, so
        # the judgement visibly follows the record
        refs = {p.component_ref for p in pcb.nets[[n for n, v in pcb.nets.items()
                                                    if v.name == '+3V3'][0]].pads}
        ic = sorted(r for r in refs if r.startswith('U'))[0]
        nets = set(comps[ic].net_connections.values())
        other = sorted(n for n in nets if n not in ('+3V3', 'GND')
                       and not n.lower().startswith('unconnected'))[0]
        classify_component(comps, ic, R.CURRENT_SINK, current_rating_ma=5,
                           supply_nets=[other])
        save_power_analysis(board, comps, trace_power_paths(pcb, comps), verbose=False)
        roles, currents = load_power_analysis(parse_kicad_pcb(board))
        check('the classification is recorded in the board records',
              roles.get(ic, {}).get('supply_nets') == [other], str(roles.get(ic)))
        check('net currents are recorded', bool(currents), str(sorted(currents)[:4]))
        after = pads_without_current(parse_kicad_pcb(board), ['+3V3'], ['+3V3'])
        got = {k for k in (after.get('+3V3') or {}) if k[0] == ic}
        had = {k for k in (before.get('+3V3') or {}) if k[0] == ic}
        check(f"the record changes the judgement: {ic}'s +3V3 pads carry none",
              got and got != had, f'{sorted(had)} -> {sorted(got)}')
    finally:
        shutil.rmtree(d, ignore_errors=True)


def t_mst():
    from connectivity import compute_component_mst_edges
    # current pads 0 and 2 far apart; pad 1 (no current) sits between them
    pos = [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0), (10.0, 1.0)]
    comps = {0: 0, 1: 1, 2: 2, 3: 2}
    plain = compute_component_mst_edges(pos, comps)
    trunk = compute_component_mst_edges(pos, comps, deferred=frozenset({1}))
    check('plain MST runs through the middle pad',
          any(1 in e[:2] and 0 in e[:2] for e in plain), str(plain))
    check('with it deferred the trunk joins 0 and 2 directly, the branch last',
          trunk[0][:2] in ((0, 2), (2, 0), (0, 3), (3, 0)) and 1 in trunk[-1][:2],
          str(trunk))
    # component 2 holds a current pad (3) and a passive one (2) nearer to 0
    pos2 = [(0.0, 0.0), (9.0, 0.0), (10.0, 0.0), (12.0, 0.0)]
    comps2 = {0: 0, 1: 1, 2: 1, 3: 3}
    e = compute_component_mst_edges(pos2, comps2, passive=frozenset({1}))
    check('a trunk edge lands on the pad that carries current, not the passive one',
          all(1 not in x[:2] for x in e), str(e))
    check('no deferred / passive: identical to the plain MST',
          compute_component_mst_edges(pos2, comps2) ==
          compute_component_mst_edges(pos2, comps2, deferred=frozenset(), passive=frozenset()))


def t_branch():
    from routing_common import branch_segment_ids, power_width_report
    from kicad_parser import Zone
    a = make_pad(1, 0, 0, ref='C1', num='1')      # current
    b = make_pad(1, 10, 0, ref='U1', num='1')     # current
    n = make_pad(1, 5, 6, ref='R1', num='1')      # pull-up: none
    trunk = [make_seg(0, 0, 5, 0, width=0.5), make_seg(5, 0, 10, 0, width=0.5)]
    branch = [make_seg(5, 0, 5, 3), make_seg(5, 3, 5, 6)]
    segs = trunk + branch
    nc = {('R1', '1')}
    got = branch_segment_ids(1, segs, [], [a, b, n], [], nc)
    check('the branch to the pull-up is found, the trunk is not',
          got == {id(s) for s in branch}, f'{len(got)} found')
    z = Zone(net_id=1, net_name='GND', layer='F.Cu',
             polygon=[(-5, -5), (15, -5), (15, 10), (-5, 10)])
    got = branch_segment_ids(1, segs, [], [a, b, n], [z], nc)
    check('...and still across a pour of the net', got == {id(s) for s in branch},
          f'{len(got)} found')
    # the pull-up's track drops by a via into the pour: a branch
    v = make_via(5, 3)
    got = branch_segment_ids(1, trunk + [branch[1]], [v], [a, b, n], [z], nc)
    check('a branch from the pull-up to a via in the pour is a branch',
          got == {id(branch[1])}, f'{len(got)} found')
    # ...but copper between that via (the pour feeds it) and the trunk joins
    # two things that carry current, so it is not called a branch
    got = branch_segment_ids(1, segs, [v], [a, b, n], [z], nc)
    check('copper between a pour via and the trunk is not a branch',
          got == {id(branch[1])}, f'{len(got)} found')
    # both ends current: nothing is a branch
    got = branch_segment_ids(1, segs, [], [a, b, n], [], set())
    check('no pad without current: no branch', got == set())
    # the T junction mid-trunk: one long trunk segment, the branch's end on it
    long_trunk = [make_seg(0, 0, 10, 0, width=0.5)]
    got = branch_segment_ids(1, long_trunk + branch, [], [a, b, n], [], nc)
    check('a branch T-ing into the middle of a trunk track is found',
          got == {id(s) for s in branch}, f'{len(got)} found')
    # a track from a current pad to a second current pad elsewhere is trunk
    c = make_pad(1, 25, 0, ref='C2', num='1')
    run = [make_seg(10, 0, 25, 0, width=0.5)]
    got = branch_segment_ids(1, segs + run, [], [a, b, n, c], [], nc)
    check('a run between two current pads is not a branch', not (got & {id(run[0])}))
    # a branch that starts inside a big current pad (its first stretch lies
    # within the pad) and runs to the pull-up is still a branch
    big = make_pad(1, 0, 0, ref='D1', num='1', size_x=1.8, size_y=1.8)
    br2 = [make_seg(0.02, 0.01, 5.0, 0.01, width=0.3)]
    got = branch_segment_ids(1, br2, [], [big, make_pad(1, 5.0, 0.0, ref='R2', num='1', size_x=1.6,
                                                        size_y=1.6)], [], {('R2', '1')})
    check('a branch starting inside a big current pad is a branch',
          got == {id(br2[0])}, f'{len(got)} found')
    # a pad sitting on a track's body, away from its ends, is joined there
    e = make_pad(1, 2.5, 0, ref='C3', num='1')
    got = branch_segment_ids(1, segs, [], [a, b, n, e], [], nc)
    check('a current pad on a track body joins it (the trunk stays trunk)',
          not (got & {id(trunk[0])}), f'{len(got)} found')
    rep = power_width_report(segs, {1: 0.5}, lambda i: 'P', branch_ids={id(s) for s in branch})
    check('report: branch copper is branch_mm and not under width',
          rep['P']['branch_mm'] == 6.0 and rep['P']['under_mm'] == 0.0
          and rep['P']['length_mm'] == 16.0, str(rep['P']))


def t_real_board():
    from kicad_parser import parse_kicad_pcb
    from power_paths import pads_without_current
    pcb = parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', 'watchy.kicad_pcb'))
    j = pads_without_current(pcb, ['+3V3', 'GND'], ['+3V3', 'GND'])
    p3 = j.get('+3V3') or {}
    check('a real board with pin metadata: some +3V3 pads carry no current', bool(p3),
          str(sorted(p3)))
    caps = [k for k in (j.get('GND') or {}) if k[0].startswith('C')]
    from power_paths import classified_components
    comps = classified_components(pcb)
    decaps = [k for k in caps
              if any(n in ('+3V3', 'VBUS', '+BATT') for n in comps[k[0]].net_connections.values())]
    check('no decoupling cap on a rail is judged current-free', not decaps, str(decaps))


if __name__ == '__main__':
    for fn in (t_reason, t_record, t_mst, t_branch, t_real_board):
        fn()
    if fails:
        print(f'\n{len(fails)} FAILED: {fails}')
        sys.exit(1)
    print('\nall checks passed')
