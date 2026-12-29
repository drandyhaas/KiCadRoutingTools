#!/usr/bin/env python3
"""match_lengths.py: the two lines of a differential pair drawn equally long on the finished board.

  python3 tests/test_match_pairs.py

THE BOARD: a controller of many pads at x = 10 and a connector at x = 40, their pairs in rows 4 mm apart, the N 2 mm longer than the P (test_match_lengths.memory).

1. the two lines of a pair that is fast by its name are within 0.1 mm of each other as KiCad measures them, the longer one is as it was, and both are
   recorded as matched; USB 2, CAN, RS-485 and the inputs of an amplifier stay as they are; asked again nothing changes, and what the given board has stays;
2. (fast_nets.link_of) which names, pins and connectors say that a pair is fast, and which do not;
3. a pair of any name is evened out where a rule of the board, the record of the pair step, or a datasheet's (fast_nets.save_length_groups) asks for it, within
   what that allows, in mm or in ps; a record says what is wrong with it before it is written, and it goes with the board;
4. a pair that runs on through capacitors is one from end to end: also as the pair step recorded it, and a half with a rule of its own keeps to that;
5. where one line runs on an inner layer, the two are brought together by the time their copper takes, and named as not side by side; a rule in mm still means
   KiCad's mm; so is a pair on one layer whose lines hardly run beside each other, and not one that parts only at its ends;
6. a pair without ground is named with what stands beside the line that is short, and a line that took a long way round with its mm;
7. the two tracks of a DDR memory's strobe are made equal before its byte is matched to them, but not before the two together are drawn out to it: the bumps of the one
   line took the ground that the two need together, and all bits stayed too late;
8. single nets that a datasheet holds together: each to the longest in mm, to their clock in ps, also as far as a resistor in each;
9. autoroute.py: a board whose only wish is a fast pair has the step in its plan, and the end says which pairs are still apart and which the route laid badly; what
   was recorded on the bare board holds at the end of a whole chain.
"""
import contextlib
import io
import json
import math
import os
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import test_match_lengths as T                                           # noqa: E402
from test_match_lengths import check, copper, grade, lengths, memory, read, slanted, step, write       # noqa: E402

PRO = lambda path: path[:-len('kicad_pcb')] + 'kicad_pro'                                                # noqa: E731


def rows(*names, more=2.0):
    """{net: (row, mm that its way is longer)}: the pairs of NAMES, each N by MORE"""
    return {f'{n}_{s}': (2 * k + (0.125 if s == 'N' else 0), more if s == 'N' else 0) for k, n in enumerate(names) for s in 'PN'}


def off(pcb, name, by=lengths):
    """by how much the N of a pair is longer than its P"""
    now = by(pcb)
    return now[name + '_N'] - now[name + '_P']


def by_name(td):
    slow = ('/USB_D', '/CAN_BUS', '/RS485_A', '/SENSE')
    src, out = memory(td, 'names', rows('/PCIE_TX0', *slow)), os.path.join(td, 'names_out.kicad_pcb')
    before = read(src)
    pcb, said, text = step(src, out)
    was, now = copper(before), copper(pcb)
    check('1. the two lines of a fast pair are equally long', abs(off(before, '/PCIE_TX0') - 2) < 1e-6 and abs(off(pcb, '/PCIE_TX0')) <= 0.1, str(off(pcb, '/PCIE_TX0')))
    check('1. ...the longer one as it was, and no other net', all(now[n] == was[n] for n in was if n != '/PCIE_TX0_P'), str([n for n in was if now[n] != was[n]]))
    q, = said['pairs']
    check('1. what is said of it', q['why'] == 'PCIe' and not q['asked'] and q['by'] == 'time' and abs(q['apart'][0] - 2) < 1e-3 and q['apart'][1] <= 0.1 and q['mm'][0] == [30.0, 32.0]
          and not {'left', 'round', 'layers'} & set(q) and q['beside'] == [27.0, 30.0] and not q['alone'] and '1 whose two lines are to be equally long (1 PCIe), 1 of them farther apart than they may be, the farthest 2.00 mm; now 0' in text,
          f'{q} {text[-700:]}')
    kinds, broken = grade(out)
    check('1. no violation, nothing open, no slant', not kinds and not broken and not slanted(pcb), f'{kinds} {broken}')
    from protected_nets import read_protected_nets
    held = read_protected_nets(PRO(out))
    check('1. both are recorded', held == {'/PCIE_TX0_P': 'length-matched', '/PCIE_TX0_N': 'length-matched'}, str(held))
    again, twice, _t = step(out, os.path.join(td, 'names_again.kicad_pcb'))
    check('1. asked again nothing changes', copper(again) == now and twice['tuned'] == 0, str(twice)[:300])
    kept, said, text = step(src, os.path.join(td, 'names_kept.kicad_pcb'), '--given', src)
    check("1. what the given board has stays, and is said", copper(kept) == was and said['held'] and said['pairs'][0]['apart'][1] == 2 and "every track of theirs is the given board's" in text, text[-500:])


def the_names(_td):
    from fast_nets import link_of
    for want, *its in (
            ('PCIe', ['/PCIE_TX0_P', '/PCIE_TX0_N']), ('PCIe', ['/M.2/PERp1', '/M.2/PERn1']), ('PCIe', ['A', 'B'], ['PETp0', 'PETn0']), ('USB 3', ['/USB3_SSTX_P', '/USB3_SSTX_N']),
            ('USB 3', ['/SS_RX1+', '/SS_RX1-']), ('SATA', ['X1', 'X2'], (), ['SATA_7pin']), ('HDMI, DVI or DisplayPort', ['TMDS_D0+', 'TMDS_D0-']), ('MIPI', ['CSI0_CLK_P', 'CSI0_CLK_N']),
            ('LVDS', ['LVDS_TX1_P', 'LVDS_TX1_N']), ('Ethernet', ['/ETH_TXP', '/ETH_TXN']), ("a memory's strobe or clock", ['DDR_DQS0_P', 'DDR_DQS0_N']), ('a clock', ['REFCLK_P', 'REFCLK_N']),
            ('a clock', ['/SPICLK_P', '/SPICLK_N']), (None, ['Net-(U1-GPIO20{slash}CLK_OUT1{slash}USB_D+)', 'Net-(U1-GPIO19{slash}CLK_OUT2{slash}USB_D-)']),
            (None, ['USB_D+', 'USB_D-']), (None, ['/SS0_D+', '/SS0_D-'], ['USB3-0-DP', 'USB3-0-DM']), ('USB 3', ['/USB_SS_RXP', '/USB_SS_RXN']), (None, ['/USB2_DP', '/USB2_DM']), (None, ['CANH', 'CANL']), (None, ['CAN_TX_P', 'CAN_TX_N']), (None, ['RS485_A', 'RS485_B']), (None, ['I2S_CLK_P', 'I2S_CLK_N']),
            (None, ['IN+', 'IN-']), (None, ['Net-(U1-IO12)', 'Net-(U1-IO13)'], ['IO12/MIPI_CLKP', 'GPIO13/PCIE_TXN'])):
        got = link_of(*its)
        check(f"2. {' '.join(map(str, its))}: {want}", got == want, str(got))


def asked_for(td):
    from fast_nets import recorded_groups, save_length_groups
    from protected_nets import persist_intra_pair_tolerances
    import match_lengths as ML
    rule = '(version 1)\n(rule "equal" (condition "A.inDiffPair(\'/SENSE\')") (constraint skew (max 0.3mm) (within_diff_pairs)))\n'
    nets = rows('/USB_D', '/SENSE', '/CAN_BUS', '/PCIE_TX0')
    src = memory(td, 'asked', nets, rules=rule)
    persist_intra_pair_tolerances(PRO(src), {'/USB_D_P': {'n': '/USB_D_N', 'tolerance_mm': 0.5, 'source': 'a test'}}, verbose=False)
    out = os.path.join(td, 'asked_out.kicad_pcb')
    pcb, said, text = step(src, out)
    limits = {q['name'].split('_P')[0]: (q['limit'], q['by'], q['asked']) for q in said['pairs']}
    check('3. a pair that a rule or the pair step\'s record holds: within what that allows, by KiCad\'s mm', limits == {
        '/SENSE': (0.3, 'length', True), '/USB_D': (0.5, 'length', True), '/PCIE_TX0': (0.1, 'time', False)} and abs(off(pcb, '/SENSE')) <= 0.3 and abs(off(pcb, '/USB_D')) <= 0.5
        and abs(off(pcb, '/CAN_BUS') - 2) < 1e-6, f'{limits} {lengths(pcb)}')
    check('3. ...and no violation of the rule is left', grade(src)[0].get('diff-pair-skew-out-of-range', 0) + grade(src)[0].get('skew-out-of-range', 0) > 0 and not grade(out)[0], f'{grade(src)[0]} {grade(out)[0]}')
    # what a datasheet says, recorded by the skill
    src = memory(td, 'told', nets)
    for wrong, why in (({'a': {'nets': ['/USB_D_P', '/NO'], 'tolerance_mm': 0.1}}, "no net '/NO'"), ({'a': {'nets': ['/USB_D_P', '/USB_D_N']}}, "one of 'tolerance_mm' and 'tolerance_ps'"),
                       ({'a': {'nets': ['/USB_D_P', '/USB_D_N'], 'tolerance_mm': 0.1, 'tolerance_ps': 1}}, "one of 'tolerance_mm' and 'tolerance_ps'"),
                       ({'a': {'nets': ['/USB_D_P'], 'tolerance_ps': 1}}, 'fewer than two nets'), ({'a': {'nets': ['/USB_D_P', '/USB_D_N'], 'tolerance': 1}}, "'tolerance' is no word of a group"),
                       ({'a': {'nets': ['/USB_D_P', '/USB_D_N'], 'tolerance_ps': 1, 'by': ['/SENSE_P']}}, "'by' belong among"),
                       ({'a': {'nets': ['/USB_D_P', '/USB_D_N', '/SENSE_P'], 'tolerance_ps': 1, 'within_pairs': True}}, "'/SENSE_P' has no partner in it")):
        try:
            save_length_groups(src, wrong)
            got = 'nothing'
        except ValueError as ex:
            got = str(ex)
        check(f'3. a record that is wrong is refused with the reason ({why})', why in got and not recorded_groups(read(src), src), got)
    groups = {'the sensor': {'nets': ['/SENSE_P', '/SENSE_N'], 'tolerance_mm': 0.4, 'why': 'its datasheet, 0.4 mm'},
              'the bus': {'nets': ['/CAN_BUS_P', '/CAN_BUS_N', '/PCIE_TX0_P', '/PCIE_TX0_N'], 'tolerance_ps': 3.0, 'within_pairs': True}}
    with contextlib.redirect_stdout(io.StringIO()):
        saved = save_length_groups(src, groups)
    out = os.path.join(td, 'told_out.kicad_pcb')
    pcb, said, text = step(src, out)
    limits = {q['name'].split('_P')[0]: (q['why'], q['by'], q['asked']) for q in said['pairs']}
    ps = {q['name'].split('_P')[0]: q['limit'] * q['ps_per_mm'] for q in said['pairs']}
    check('3. what a datasheet allows goes before a name, in mm or in ps', saved and limits == {'/SENSE': ('the sensor', 'length', True), '/CAN_BUS': ('the bus', 'time', True), '/PCIE_TX0': ('the bus', 'time', True)}
          and abs(ps['/CAN_BUS'] - 3) < 0.05 and abs(off(pcb, '/SENSE')) <= 0.4 and abs(off(pcb, '/CAN_BUS')) < 0.6 and abs(off(pcb, '/USB_D') - 2) < 1e-6, f'{limits} {ps} {lengths(pcb)}')
    check('3. the record goes with the board', {n for n, *_r in recorded_groups(pcb, out)} == set(groups), str(recorded_groups(pcb, out)))


def chain(td, name, first, second, names=('/PCIE_TX0_C', '/PCIE_TX0'), rules='', **kw):
    """a pair from U1 through a capacitor in each line to J1, FIRST and SECOND: mm that the N's (above 0) or the P's (below 0) way is longer before and after it"""
    chip, plug, parts, tracks = [(f'NC{k}', -3, 0.8 * k) for k in range(9)], [(f'MC{k}', 3, 0.8 * k) for k in range(9)], {}, []
    for k, s in enumerate('PN'):
        y, one, two = 20 + 4 * k, f'{names[0]}_{s}', f'{names[1]}_{s}'
        chip.append((one, 0, y - 10))
        plug.append((two, 0, y - 10))
        parts[f'C{k + 1}'] = 30, y, [(one, -0.5, 0), (two, 0.5, 0)]
        for net, x, end, more in ((one, 10, 29.5, first), (two, 30.5, 50, second)):
            d = max(0.0, more if s == 'N' else -more) / 2
            its = [(x, y), (x + 8, y), (x + 8, y + d), (x + 11, y + d), (x + 11, y), (end, y)] if d else [(x, y), (end, y)]
            tracks += [(net, 'F.Cu', *a, *b) for a, b in zip(its, its[1:])]
    return write(os.path.join(td, name + '.kicad_pcb'), {'U1': (10, 10, chip), 'J1': (50, 10, plug), **parts}, tracks, rules=rules, **kw)


def through_parts(td):
    end_to_end = lambda pcb, a='/PCIE_TX0_C', b='/PCIE_TX0': off(pcb, a) + off(pcb, b)                      # noqa: E731
    src = chain(td, 'chain', 3.0, -1.0)
    pcb, said, text = step(src, os.path.join(td, 'chain_out.kicad_pcb'))
    q, = said['pairs']
    check('4. a pair through capacitors is one, from end to end', abs(end_to_end(read(src)) - 2) < 1e-6 and abs(end_to_end(pcb)) <= 0.1 and q['mm'][0] == [40.0, 42.0]
          and q['name'].count('+') == 2 and q['why'] == 'PCIe', f'{q} {end_to_end(pcb)}')
    check('4. ...in the half that lacks it, no further than its partner', abs(lengths(pcb)['/PCIE_TX0_P'] - lengths(read(src))['/PCIE_TX0_P']) < 1e-6 and abs(off(pcb, '/PCIE_TX0_C') - 1) <= 0.1, str(lengths(pcb)))
    # (each half held to 0.2 mm by a rule: they stay so, and nothing is left to do from end to end)
    rule = '(version 1)\n(rule "half" (condition "A.inDiffPair(\'/PCIE_TX0_C\')") (constraint skew (max 0.2mm) (within_diff_pairs)))\n'
    pcb, said, _t = step(chain(td, 'half', 3.0, -1.0, rules=rule), os.path.join(td, 'half_out.kicad_pcb'))
    check('4. a half with a rule of its own keeps to that', abs(off(pcb, '/PCIE_TX0_C')) <= 0.2, str(lengths(pcb)))
    # (as the pair step records a chain, of whatever name)
    from protected_nets import AC_CHAIN_PREFIX, persist_intra_pair_tolerances
    src = chain(td, 'recorded', 3.0, -1.0, names=('/A_C', '/A'))
    pcb, said, _t = step(src, os.path.join(td, 'recorded_not.kicad_pcb'))
    none = said['pairs'] == [] and copper(pcb) == copper(read(src))
    persist_intra_pair_tolerances(PRO(src), {AC_CHAIN_PREFIX + '/A_C+/A': {'p_nets': ['/A_C_P', '/A_P'], 'n_nets': ['/A_C_N', '/A_N'], 'bridges': ['C1', 'C2'], 'tolerance_mm': 0.15, 'source': 'a test'}},
                                  verbose=False)
    out = os.path.join(td, 'recorded_out.kicad_pcb')
    pcb, said, _t = step(src, out)
    check('4. ...and one that the pair step has recorded', none and grade(src)[0] and abs(end_to_end(pcb, '/A_C', '/A')) <= 0.15 and said['pairs'][0]['why'] == 'the pair step' and not grade(out)[0],
          f'{none} {grade(src)[0]} {said["pairs"]} {grade(out)[0]}')


def four_layers(path):
    """the board of two copper layers with two more between them"""
    with open(path, encoding='utf-8') as f:
        s = f.read()
    with open(path, 'w', encoding='utf-8') as f:
        f.write(s.replace('(31 "B.Cu" signal)', '(1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal)', 1))
    return path


def two_layers(td):
    import match_lengths as ML
    from signal_time import SignalTime
    rule = '(version 1)\n(rule "equal" (condition "A.inDiffPair(\'/PCIE_TX0\')") (constraint skew (max 0.1mm) (within_diff_pairs)))\n'
    for name, rules in (('inside', ''), ('inside_ruled', rule)):
        chip, plug = [(f'NC{k}', -3, 0.8 * k) for k in range(9)], [(f'MC{k}', 3, 0.8 * k) for k in range(9)]
        # (P on the front; N, as long, but for 2 mm at either end on an inner layer)
        tracks = [('/PCIE_TX0_P', 'F.Cu', 10, 20, 50, 20), *(('/PCIE_TX0_N', layer, a, 24, b, 24) for layer, a, b in (('F.Cu', 10, 12), ('In1.Cu', 12, 48), ('F.Cu', 48, 50)))]
        src = four_layers(write(os.path.join(td, name + '.kicad_pcb'), {'U1': (10, 10, [*chip, ('/PCIE_TX0_P', 0, 10), ('/PCIE_TX0_N', 0, 14)]), 'J1': (50, 10, [*plug, ('/PCIE_TX0_P', 0, 10), ('/PCIE_TX0_N', 0, 14)])},
                                tracks, vias=[('/PCIE_TX0_N', 12, 24), ('/PCIE_TX0_N', 48, 24)], rules=rules))
        pcb, said, text = step(src, os.path.join(td, name + '_out.kicad_pcb'))
        q, = said['pairs']
        times = SignalTime(pcb)
        ps = [times.way(n, *ML.pairs_on(pcb, src)[0].ends[n]).copper for n in ML.pairs_on(pcb, src)[0].nets] if not rules else []
        if not rules:
            check('5. one line outside, one between two planes: together by the time that their copper takes', q['by'] == 'time' and q['apart'][0] > 3 and q['apart'][1] <= 0.1
                  and abs(ps[0] - ps[1]) <= 0.1 * q['ps_per_mm'] + 1e-6 and lengths(pcb)['/PCIE_TX0_P'] > 43, f'{q} {ps} {lengths(pcb)}')
            check('5. ...and named as not side by side', q['layers'] == {'F.Cu': 36.0, 'In1.Cu': -36.0} and q['alone']
                  and 'NOT SIDE BY SIDE, for the route to mend: /PCIE_TX0_P / /PCIE_TX0_N only for 0 of 40 mm (' in text, f'{q} {text[-600:]}')
        else:
            check("5. ...but a rule in mm means KiCad's mm", q['by'] == 'length' and abs(off(pcb, '/PCIE_TX0')) <= 0.1, f'{q} {lengths(pcb)}')


def side_by_side(td):
    # (0.5 mm apart, 4 mm apart, 4 mm apart but no more than 9 mm long)
    ways = {'/PCIE_TX0': (10, 0.5, 40), '/CSI_CLK': (20, 4, 40), '/LVDS_A': (30, 4, 9)}
    parts, tracks = {}, []
    chip, plug = [(f'NC{k}', -3, 0.8 * k) for k in range(9)], []
    for n, (y, gap, mm) in ways.items():
        for s, at in (('P', y), ('N', y + gap)):
            chip.append((f'{n}_{s}', 0, at - 10))
            parts.setdefault(f'J{n[1:3]}', (10 + mm, 10, [(f'M{n[1:3]}{k}', 3, 0.8 * k) for k in range(5)]))[2].append((f'{n}_{s}', 0, at - 10))
            tracks.append((f'{n}_{s}', 'F.Cu', 10, at, 10 + mm, at))
    src = write(os.path.join(td, 'beside.kicad_pcb'), {'U1': (10, 10, chip), **parts}, tracks)
    _p, said, text = step(src, os.path.join(td, 'beside_out.kicad_pcb'))
    got = {q['name'].split('_P')[0]: (q['beside'], q['alone']) for q in said['pairs']}
    check('5. a pair on one layer whose lines run far apart is named too, a short one is not', got == {'/PCIE_TX0': ([40.0, 40.0], False), '/CSI_CLK': ([0.0, 40.0], True), '/LVDS_A': ([0.0, 9.0], False)}
          and text.count('NOT SIDE BY SIDE') == 1 and '/CSI_CLK_P / /CSI_CLK_N only for 0 of 40 mm' in text, f'{got} {text[-600:]}')


def no_ground(td):
    walls = [(f'G{x0}{dy}', 'F.Cu', x0, 4 + dy, x1, 4 + dy) for x0, x1 in ((11, 24), (25.5, 39)) for dy in (-0.45,)] + [('H', 'F.Cu', 11, 4.95, 39, 4.95)]
    nets = {'/PCIE_TX0_P': (0, 0), '/PCIE_TX0_N': (2, 14), '/CSI_CLK_P': (5, 0), '/CSI_CLK_N': (5.125, 1)}
    src = memory(td, 'walled', nets, [(w[0], w[1], w[2], w[3], w[4], w[5]) for w in walls[:2]] + [('H', 'F.Cu', 11, 4.45, 39, 4.45)])
    pcb, said, text = step(src, os.path.join(td, 'walled_out.kicad_pcb'))
    q = next(q for q in said['pairs'] if q['why'] == 'PCIe')
    d = q.get('left', {})
    check('6. a pair without ground: what its short line got, and what stands beside that', d.get('net') == '/PCIE_TX0_P' and 0 < d['given_mm'] < 5 and q['apart'][1] > 9
          and {x['net'] for x in d['in_the_way'][:3]} <= {'G11-0.45', 'G25.5-0.45', 'H'} and 'beside /PCIE_TX0_P' in text, f'{q} {text[-900:]}')
    check('6. ...and the long way round of the other', q.get('round') == {'net': '/PCIE_TX0_N', 'mm': 44.0, 'partner_mm': 30.0}
          and 'A LONG WAY ROUND, for the route to mend: /PCIE_TX0_N 44 mm where its partner takes 30' in text, f'{q} {text[-900:]}')
    check('6. ...the other pair is not held up by it', abs(off(pcb, '/CSI_CLK')) <= 0.1, str(lengths(pcb)))


def a_strobe(td):
    lane = {**T.LANE, 'DDR_DQS0_N': (9.125, 0.8)}
    out = os.path.join(td, 'strobe_out.kicad_pcb')
    pcb, said, text = step(memory(td, 'strobe', {**lane, **T.ORDERS}), out)
    now = T.arrivals(out)
    check('7. the two tracks of a strobe are equally long, and its byte with them', abs(off(pcb, 'DDR_DQS0')) <= 0.1 and T.from_lead(now, lane, 'DDR_DQS0') <= 6
          and any(q['name'].startswith('DDR_DQS0') and q['apart'][0] > 0.5 for q in said['pairs']), f'{lengths(pcb)} {said["pairs"]} {now}')
    # (30 mm of lane, its rows 0.8 mm apart, the strobe among its bits, which are 2 to 6 mm longer)
    mm = {'DDR_DQ0': 6, 'DDR_DQ1': 5, 'DDR_DQ2': 6, 'DDR_DQ3': 4, 'DDR_DQS0_P': 0, 'DDR_DQS0_N': 0, 'DDR_DQ4': 5, 'DDR_DQ5': 4, 'DDR_DQ6': 3, 'DDR_DQ7': 4, 'DDR_DM0': 2}
    for long in ('DDR_DQS0_P', 'DDR_DQS0_N'):
        ways = {n: (30 + 0.8 * k, mm[n] + 1.5 * (n == long)) for k, n in enumerate(mm)}
        ways |= {n: (y, 0) for n, y in (('DDR_A0', 60), ('DDR_A1', 64), ('DDR_BA0', 68), ('DDR_RAS', 72), ('DDR_CK_P', 76), ('DDR_CK_N', 76.5))}
        parts = {'U1': (10, 0, [(n, -more, y) for n, (y, more) in ways.items()] + [(f'NC{k}', -3, 5 + 0.8 * k) for k in range(20)]), 'U2': (40, 0, [(n, 0, y) for n, (y, _more) in ways.items()])}
        src = write(os.path.join(td, 'first' + long + '.kicad_pcb'), parts, [(n, 'F.Cu', 10 - more, y, 40, y) for n, (y, more) in ways.items()], h=100)
        _pcb, said, _text = step(src, src.replace('first', 'first_out'))
        byte, two = next(g for g in said['groups'] if g['name'].startswith('byte')), next(q for q in said['pairs'] if q['name'].startswith('DDR_DQS0'))
        check(f'7. {long} 1.5 mm longer than its partner: all nine bits in time, and the two equal', byte['apart'] == [9, 0] and two['apart'][0] > 1 and two['apart'][1] <= two['limit'],
              f"{byte['apart']} {byte['worst']} {two['apart']}")


def single_nets(td):
    from fast_nets import save_length_groups
    import match_lengths as ML
    nets = {'RX_CLK': (0, 2), **{f'RXD{k}': (1 + k, mm) for k, mm in enumerate((0, 6, 3, 1))}, **{f'TXD{k}': (6 + k, mm) for k, mm in enumerate((0, 4, 2))}}
    src, out = memory(td, 'single', nets), os.path.join(td, 'single_out.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        save_length_groups(src, {'receive': {'nets': [n for n in nets if n.startswith('RX')], 'tolerance_ps': 5, 'by': ['RX_CLK'], 'why': 'its datasheet'},
                                 'transmit': {'nets': [n for n in nets if n.startswith('TXD')], 'tolerance_mm': 0.5}})
    pcb, said, text = step(src, out)
    mm, by = lengths(pcb), {g['name']: g for g in said['groups']}
    rx = next((g for n, g in by.items() if n.startswith('receive')), {})
    check('8. nets that a datasheet holds to their clock arrive with it', rx.get('unit') == 'ps' and rx['told'] and rx['lead']['nets'] == ['RX_CLK'] and rx['apart'][0] >= 1 and rx['apart'][1] == 0
          and rx['worst'][1] <= 5 and 'Group receive, U1 to U2' in text and 'DDR3' not in text, f'{rx} {text[-900:]}')
    check('8. ...and those that it holds to one another are as long as the longest', by.get('transmit', {}).get('unit') == 'mm' and max(mm[f'TXD{k}'] for k in range(3)) - min(mm[f'TXD{k}'] for k in range(3)) <= 0.5
          and 'Group transmit: 3 net(s)' in text, f'{by.get("transmit")} {mm}')
    kinds, broken = grade(out)
    check('8. no violation, nothing open', not kinds and not broken, f'{kinds} {broken}')
    # (each net on through a resistor of its own, R0 to R3 at the ends of the nets that begin at U1)
    parts = {'U1': (10, 0, [(f'D{k}', 0, 10 + 4 * k) for k in range(4)] + [(f'NC{k}', -3, k) for k in range(5)]), 'U2': (60, 0, [(f'E{k}', 0, 10 + 4 * k) for k in range(4)] + [(f'MC{k}', 3, k) for k in range(5)]),
             **{f'R{k}': (30 + 2 * k, 10 + 4 * k, [(f'D{k}', -0.5, 0), (f'E{k}', 0.5, 0)]) for k in range(4)}}
    tracks = [t for k in range(4) for t in ((f'D{k}', 'F.Cu', 10, 10 + 4 * k, 29.5 + 2 * k, 10 + 4 * k), (f'E{k}', 'F.Cu', 30.5 + 2 * k, 10 + 4 * k, 60, 10 + 4 * k))]
    src, out = write(os.path.join(td, 'series.kicad_pcb'), parts, tracks), os.path.join(td, 'series_out.kicad_pcb')
    try:
        save_length_groups(src, {'bus': {'nets': [f'{a}{k}' for a in 'DE' for k in range(4)], 'tolerance_ps': 5}})
        got = 'nothing'
    except ValueError as ex:
        got = str(ex)
    check('8. a time is taken from one part: nets on both sides of the resistors in one group are refused', 'a time is taken from one part, and only 4 of its 8 nets go to U1' in got, got)
    with contextlib.redirect_stdout(io.StringIO()):
        save_length_groups(src, {'bus': {'nets': [f'D{k}' for k in range(4)], 'tolerance_ps': 5}})
    pcb, said, text = step(src, out)
    mm, was = lengths(pcb), lengths(read(src))
    check('8. ...the nets from one part to resistors of their own arrive there together', 'Group bus, U1 to their resistors: 4 net(s), 3 of them more than 5 ps from one another' in text
          and said['groups'][0]['apart'] == [3, 0] and said['groups'][0]['worst'][1] <= 5 and mm['D0'] > was['D0'] + 5 and all(mm[f'E{k}'] == was[f'E{k}'] for k in range(4)), f'{mm} {text[-700:]}')


def the_autorouter(td):
    import autoroute as AP
    src = memory(td, 'plan', rows('/PCIE_TX0', '/USB_D'))
    a = AP.analyze(src)
    row = next((r for r in AP.plan_steps(a)['steps'] if r['tag'] == 'lengths'), None)
    check('9. a board with a fast pair has the step in its plan', row and '1 pair(s) equally long (PCIe)' in json.dumps(row) and [q['why'] for q in a.get('equal_pairs', ())] == ['PCIe'], f'{row}')
    a = AP.analyze(memory(td, 'plan_none', rows('/USB_D', '/SENSE')))
    check('9. ...and one without has not', 'equal_pairs' not in a and 'lengths' not in [r['tag'] for r in AP.plan_steps(a)['steps']])
    twos = [{'name': 'A / B', 'limit': 0.1, 'apart': [3.0, 1.5], 'left': {}, 'round': {'net': 'A', 'mm': 40.0, 'partner_mm': 20.0}}, {'name': 'C / D', 'limit': 0.1, 'apart': [3.0, 0.0], 'beside': [2.0, 30.0], 'alone': True}]
    check('9. what the end says', AP.pairs_left(twos) == {'A / B': 1.5} and AP.pairs_badly_laid(twos) == ({'A': [40.0, 20.0]}, {'C / D': [2.0, 30.0]}))
    ended = []
    ch = SimpleNamespace(cur=None, given='the given', frame=None, grade=lambda board, before=None: {'open': 0, 'drc': 0, 'drc_by_type': {}}, end_step=lambda **kw: ended.append(kw),
                         run=lambda kind, args, tag, hold=False: ('new', {'groups': [], 'pairs': twos, 'tuned': 2, 'added_mm': 4.0}, None))
    got = AP.match_lengths(ch, {}, 'old', {'open': 0, 'drc': 0, 'drc_by_type': {}})
    check('9. ...and of the step', got[0] == 'new' and '2 -> 1 pair(s) of unequal lines' in ended[0]['result'] and "group's limits" not in ended[0]['result'] and ch.pairs == twos, str(ended))


def a_whole_chain(td):
    from fast_nets import recorded_groups, save_length_groups
    import subprocess
    # (each pair's two rows apart at its ends, so that the pair step lays one line longer than the other; nothing is laid yet)
    chip, plug = [(f'NC{k}', -3, 0.8 * k) for k in range(9)], [(f'MC{k}', 3, 0.8 * k) for k in range(9)]
    for k, n in enumerate(('/PCIE_TX0', '/USB_D', '/SENSE')):
        chip += [(f'{n}_P', 0, 6 * k), (f'{n}_N', 0, 6 * k + 0.6)]
        plug += [(f'{n}_P', 0, 6 * k + 9), (f'{n}_N', 1.5, 6 * k + 9)]
    src = write(os.path.join(td, 'bare_board.kicad_pcb'), {'U1': (10, 10, chip), 'J1': (40, 10, plug)}, [], w=60, h=50)
    with contextlib.redirect_stdout(io.StringIO()):
        save_length_groups(src, {'the sensor': {'nets': ['/SENSE_P', '/SENSE_N'], 'tolerance_mm': 0.05}})
    out = os.path.join(td, 'whole.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', T.tool('autoroute.py'), src, out], capture_output=True, text=True, encoding='utf-8', errors='replace')
    if r.returncode or 'AUTOROUTE_SUMMARY: ' not in r.stdout:
        raise AssertionError(f'BROKEN TEST: the chain failed ({r.returncode})\n{(r.stdout + r.stderr)[-1500:]}')
    summary, pcb = json.loads(r.stdout.split('AUTOROUTE_SUMMARY: ')[1].splitlines()[0]), read(out)
    steps = json.loads(next(l for l in r.stdout.splitlines() if l.startswith('AUTOROUTE_PLAN: '))[len('AUTOROUTE_PLAN: '):])
    check('9. a whole chain: the fast pair and the recorded one are equally long, the other is as it was laid', summary['open'] == 0 and summary['drc'] == 0 and summary['pairs_left'] == {}
          and abs(off(pcb, '/PCIE_TX0')) <= 0.1 and abs(off(pcb, '/SENSE')) <= 0.05 and abs(off(pcb, '/USB_D')) > 0.1, f'{lengths(pcb)} {summary}')
    check('9. ...and the record is still there', [n for n, *_r in recorded_groups(pcb, out)] == ['the sensor'] and 'the sensor' in json.dumps(steps), str(steps)[:600])


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='match_pairs_') as td_:
        for part in (by_name, the_names, asked_for, through_parts, two_layers, side_by_side, no_ground, a_strobe, single_nets, the_autorouter, a_whole_chain):
            part(td_)
    print(f'{T.N[0] - len(T.BAD)}/{T.N[0]} checks passed' + (f'; FAILED: {T.BAD}' if T.BAD else ''))
    sys.exit(1 if T.BAD else 0)
