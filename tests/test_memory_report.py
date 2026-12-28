#!/usr/bin/env python3
"""memory_report.py: whether each byte of a DDR memory runs on one layer with its strobe, and every net arrives in time.

  python3 tests/test_memory_report.py

A controller and a memory 30 mm apart, a byte of five bits with its mask and strobe pair, and addresses with the clock, each net straight along its row; the pads are
on the front, so a net on the back has a via and a millimetre of track at either end.

1. all on one layer and in time, on the front or, the whole byte with its strobe, on the back: SUCCESS, in one line; the short pieces beside the pads are no layer;
2. a bit on another layer than its strobe, one that changes its layer on the way and one that hops over 1 mm: a WARNING that names each with its layers and
   vias, and the strobe's; a piece at an end longer than a sixth of an edge is a layer of its own;
3. addresses on two layers: said, no warning;
4. a bit, an address, a clock that arrives before a strobe: out of time, named, with the speeds that allow for it, whose limits those are and what another kind of memory
   has; an address may be as late as a bit may not; the first line stays short enough for the plugin's tab; with a larger --tolerance none is;
5. a net that no track joins: said, and no success;
9. what kind of memory it is: as the names of its nets say it, or by a net that only one kind has; its own limits then, for its clock too; where the names say nothing, that is said;
6. a strobe whose two tracks run on two layers;
7. a board without a DDR: match_lengths, autoroute's last lines and its summary say no word of a memory; the check says there is none, and exits 0;
8. the same words in match_lengths' output, in autoroute's last lines and in its summary, of the board that ships, with --no-match-lengths as well;
10. a group in ps that a datasheet asks to be together is no memory: how far off its farthest net is, and its nets out of their limits, are said in autoroute's last lines, no speed of a DDR3 with it.
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import evidence, tool                                     # noqa: E402
from test_match_lengths import read, write                               # noqa: E402

N, BAD, heads = [0], [], []
BYTE = ['DDR_DQ0', 'DDR_DQ1', 'DDR_DQ2', 'DDR_DQ3', 'DDR_DQ4', 'DDR_DM0', 'DDR_DQS0_P', 'DDR_DQS0_N']
ORDERS = ['DDR_A0', 'DDR_A1', 'DDR_BA0', 'DDR_RAS', 'DDR_CKE', 'DDR_CK_P', 'DDR_CK_N']
FRONT, BACK = [('F.Cu', 30.0)], [('F.Cu', 1.0), ('B.Cu', 28.0), ('F.Cu', 1.0)]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def board(td, name, ways=(), byte=FRONT, orders=FRONT, more=0.0, bare=()):
    """every net of the BYTE and of the ORDERS along its row from U1 at x = 10 to U2 at x = 40, as [(layer, mm)] in turn; WAYS {net: its own}, {net: a detour of so many mm on
    the front}; those in BARE have no track"""
    ways, chip, chips, tracks, vias = dict(ways), [], [], [], []
    for row, n in enumerate([*BYTE, *ORDERS]):
        y, x = 4 + 2 * row, 10.0
        chip.append((n, 0, y))
        chips.append((n, 0, y))
        way = ways.get(n, byte if n in BYTE else orders)
        if n in bare:
            continue
        if isinstance(way, float):
            d, way = way / 2, FRONT
            its = [(10, y), (15, y), (15, y + d), (18, y + d), (18, y), (40, y)]
            tracks += [(n, 'F.Cu', *a, *b) for a, b in zip(its, its[1:])]
            continue
        for k, (layer, mm) in enumerate(way):
            tracks.append((n, layer, x, y, x + mm, y))
            x += mm
            vias += [(n, x, y)] if k < len(way) - 1 else []
    chip += [(f'NC{k}', -3, 5 + 0.8 * k) for k in range(20)]                # (the controller has more pads)
    return write(os.path.join(td, name + '.kicad_pcb'), {'U1': (10, 0, chip), 'U2': (40, 0, chips)}, tracks, vias=vias, h=60)


def said(path, tolerance=None):
    """(whether all is good, the lines, {group: what is said of it})"""
    from memory_report import read as report, verdict
    groups = report(read(path), path, tolerance)
    good, lines = verdict(groups)
    heads.extend(l for l in lines[:1] if 'WARNING' in l)
    return good, lines, {g['name'].split(',')[0]: g for g in groups}


def run(name, *args):
    r = subprocess.run([sys.executable, '-X', 'utf8', tool(name), *args], capture_output=True, text=True, encoding='utf-8', errors='replace')
    if 'Traceback' in r.stderr:
        raise AssertionError(f'BROKEN TEST: {name} died\n{r.stderr[-1500:]}')
    return r.returncode, r.stdout


def layers(td):
    good, lines, _g = said(board(td, 'front'))
    check('1. all on the front, in time: SUCCESS, one line', good and lines == ["DDR memory: SUCCESS, each byte on one layer with its strobe, every net in time (bits within 10 ps, addresses "
                                                                          'within 25: good for a DDR3 at 1333 Mb/s with a memory rated 1600, AMD UG933)'], str(lines))
    good, lines, g = said(board(td, 'back', byte=BACK, orders=BACK))
    check('1. all on the back: the same, and the pieces beside the pads are no layer', good and len(lines) == 1 and g['byte_lane_0']['layers']['one'] == 'B.Cu'
          and set(map(str, g['byte_lane_0']['layers']['nets'].values())) == {"[['B.Cu'], 2]"}, f"{lines} {g['byte_lane_0']['layers']}")
    own = {'DDR_DQ1': FRONT, 'DDR_DQ2': [('F.Cu', 1.0), ('B.Cu', 14.0), ('F.Cu', 15.0)],
           'DDR_DQ3': [('F.Cu', 1.0), ('B.Cu', 10.0), ('F.Cu', 1.0), ('B.Cu', 17.0), ('F.Cu', 1.0)]}
    good, lines, _g = said(board(td, 'mixed', own, byte=BACK, orders=BACK))
    line = next((l for l in lines if 'LAYERS' in l), '')
    check('2. a bit on the other layer, one that changes and one that hops: each named with its layers and vias', not good and 'WARNING, 1 of 1 byte not on one layer' in lines[0]
          and line.endswith('2 layers, its strobe on B.Cu (2 vias) with 3 of the 6 other nets; DDR_DQ1 on F.Cu (no via); DDR_DQ2 on B.Cu then F.Cu (2 vias); '
                            'DDR_DQ3 on B.Cu then F.Cu then B.Cu (4 vias)'), '\n'.join(lines))
    alone, _lines, _g = said(board(td, 'alone', {'DDR_DQ1': FRONT}, byte=BACK, orders=BACK), 60.0)
    check('2. ...and why it is warned of, with no word on times where all are in time', not alone and _lines[-1].startswith('  LAYERS: on one layer all nets of a byte run at one speed')
          and _lines[0].endswith('every net in time') and not any('TIMING' in l or 'DDR3' in l for l in _lines), str(_lines))
    for mm, on in ((2.0, ['B.Cu']), (4.0, ['F.Cu', 'B.Cu'])):
        _good, _lines, g = said(board(td, f'end{mm:g}', {'DDR_DQ0': [('F.Cu', mm), ('B.Cu', 29.0 - mm), ('F.Cu', 1.0)]}, byte=BACK, orders=BACK))
        check(f'2. a piece of {mm:g} mm beside the pad: {"no layer" if len(on) == 1 else "a layer"} of its own', g['byte_lane_0']['layers']['nets']['DDR_DQ0'] == [on, 2],
              str(g['byte_lane_0']['layers']['nets']['DDR_DQ0']))
    good, lines, g = said(board(td, 'orders', {n: BACK for n in ('DDR_A0', 'DDR_A1')}), 40.0)
    from memory_report import layers_in_words
    check('3. addresses on two layers: said, no warning', good and layers_in_words(g['command_address']) == '5 on F.Cu, 2 on B.Cu', f"{lines} {layers_in_words(g['command_address'])}")
    _good, _lines, g = said(board(td, 'orders2', {**{n: BACK for n in ('DDR_A0', 'DDR_A1')}, 'DDR_BA0': own['DDR_DQ2'], 'DDR_RAS': own['DDR_DQ3']}), 40.0)
    check('3. ...and how many of them change from layer to layer', layers_in_words(g['command_address']) == '3 on F.Cu, 2 on B.Cu, 2 from layer to layer', layers_in_words(g['command_address']))
    good, lines, _g = said(board(td, 'legs', {'DDR_DQS0_N': BACK}), 40.0)
    check('6. a strobe on two layers', not good and 'its strobe DDR_DQS0_N on B.Cu (2 vias) and DDR_DQS0_P on F.Cu (no via), 6 of the 6 other nets on F.Cu' in lines[1], str(lines))


def times(td):
    path = board(td, 'late', {'DDR_DQ4': 6.0, 'DDR_A1': 20.0})
    good, lines, _g = said(path)
    bit, address = (next((l for l in lines if l.startswith('  TIMING ' + g)), '') for g in ('byte_lane_0', 'command_address'))
    check('4. a bit and an address too late: named, with the speeds that allow for it', not good and '2 of 15 nets out of time' in lines[0]
          and '1 of 8 nets more than 10 ps from the strobe, the farthest' in bit and 'were it a DDR3, good at 1333 Mb/s with a memory rated 1866' in bit and 'beyond the 10 ps: DDR_DQ4 ' in bit
          and bit.endswith('too late') and 'DDR_A1 ' in address and 'each byte on one layer with its strobe' in lines[0], '\n'.join(lines))
    check('4. ...and what a violation is, once, whose limits those are and what is published for other memories, with no word on layers', lines[-2].startswith('  TIMING: more than 10 ps from the strobe, an address more than 25 from the clock, is a violation: ')
          and 'within that a DDR3 is good for 1333 Mb/s with a memory rated 1600 (AMD UG933)' in lines[-2] and "the speeds are a DDR3's" in lines[-1] and 'LPDDR4' in lines[-1] and 'UG863' in lines[-1]
          and sum('violation' in l for l in lines) == 1 and not any('LAYERS' in l for l in lines), '\n'.join(lines))
    for who, fine in (('DDR_A1', True), ('DDR_DQ4', False)):
        good, lines, _g = said(board(td, 'some' + who, {who: 3.0}))
        check(f"4. 18 ps too late: {'an address may be' if fine else 'a bit may not'}", good is fine and (fine or '1 of 15 nets out of time' in lines[0]), '\n'.join(lines))
    good, lines, _g = said(path, 10.0)
    check('4. one limit for both: said once, and what it is good for', 'more than 10 ps from the strobe, an address from the clock, is a violation: within that a DDR3 is good for 1333 Mb/s with a memory rated 1333'
          in '\n'.join(lines), '\n'.join(lines))
    good, lines, _g = said(path, 200.0)
    check('4. with 200 ps none is, and nothing is said of a top speed', good and len(lines) == 1 and lines[0].endswith('every net in time (within 200 ps)'), str(lines))
    good, lines, g = said(board(td, 'early', {n: 12.0 for n in BYTE}))
    check('4. a clock well before a strobe', not good and g['command_address']['lead']['after_strobes_ps'] < -40 and any(l.startswith('  TIMING command_address') and 'the clock arrives ' in l
          and "no shorter than a strobe's" in l for l in lines)
          and 'every net in time, the clock before a strobe' in lines[0], '\n'.join(lines))
    good, lines, _g = said(board(td, 'open', bare=('DDR_DQ1', 'DDR_A0')))
    check('5. two nets that no track joins', not good and lines[0].endswith('every net in time, 2 nets not joined'), str(lines))
    longest = 'DDR memory: WARNING, 10 of 10 bytes not on one layer, 120 of 130 nets out of time, the clock before a strobe'
    check('4. ...the first line is short enough for the tab', len(longest) <= 110 and all(len(l) <= len(longest) for l in heads), str(heads))


def kinds(td):
    from match_lengths import LIMITS, good_for_words, memory_kind
    plain = ['X_DQ0', 'X_DQS0_P', 'X_DQS0_N', 'X_A0', 'X_CK_P']
    for want, names in (('DDR3', ['/DDR3L/DQ0', '/DDR3L/BA0']), ('DDR2', ['/ddr2/DQ0']), ('LPDDR4', ['/LPDDR4X.CA0']), ('', ['DDR_DQ0', 'DDR_BA0', 'DDR_RAS']), ('', ['DDR3_DQ0', 'DDR4_DQ1']),
                        ('DDR4', [*plain, 'X_BA0', 'X_BG0']), ('DDR4', [*plain, 'X_BA0', 'X_ACT_N']), ('LPDDR5', [*plain, 'X_CA0', 'X_WCK0_T']), ('DDR5', [*plain, 'X_CA0', 'X_CA13']),
                        ('LPDDR4', [*plain, 'X_CA0', 'X_CA5']), ('', [*plain, 'X_CA0', 'X_CA9'])):
        check(f'9. {names[-1]}: {want or "not said"}', memory_kind(names) == want, memory_kind(names))
    path = board(td, 'plain', {'DDR_DQ4': 6.0})
    text = open(path, encoding='utf-8').read()
    _good, lines, _g = said(path)
    check('9. not said: were it a DDR3, and that the names do not say it', 'were it a DDR3, good at 1333 Mb/s' in '\n'.join(lines) and 'do not say what kind of memory it is' in lines[-1], lines[-1])
    for kind, words, off in (('DDR3', 'good for a DDR3 at 1333 Mb/s', 6.0), ('DDR5', 'within the 50 ps that AMD UG863 allows a DDR5', 6.0)):
        named = os.path.join(td, kind + '.kicad_pcb')
        with open(named, 'w', encoding='utf-8') as f:
            f.write(text.replace('"DDR_', f'"{kind}_'))
        _good, lines, g = said(named)
        check(f"9. named {kind}: its own limits, and no word of not knowing", words in '\n'.join(lines) and 'do not say' not in '\n'.join(lines) and g['byte_lane_0']['memory'] == kind, '\n'.join(lines))
    row = {'open': 0, 'good_for': [], 'lead': {'is': 'strobe'}, 'memory': 'DDR5', 'worst': [0, 51.0]}
    check('9. past its own limit; and a kind without one figure', good_for_words(row) == 'more than the 50 ps that AMD UG863 allows a DDR5'
          and good_for_words({**row, 'memory': 'DDR4', 'lead': {'is': 'clock'}}) == 'a DDR4, for whose addresses AMD UG863 has no one limit', good_for_words(row))
    early = board(td, 'early2', {n: 12.0 for n in BYTE})
    named = os.path.join(td, 'early_ddr4.kicad_pcb')
    with open(named, 'w', encoding='utf-8') as f:
        f.write(open(early, encoding='utf-8').read().replace('"DDR_', '"DDR4_'))
    good, lines, g = said(named)
    check('9. a clock 70 ps before a strobe: no fault of a DDR4, which has 149', good and -149 < g['command_address']['lead']['after_strobes_ps'] < -40 and LIMITS['DDR4'][-1] == 149, str(lines))


def fronts(td):
    path = board(td, 'fronts', {'DDR_DQ1': BACK, 'DDR_DQ4': 24.0})
    code, text = run('check_memory.py', path)
    want = [l for l in text.splitlines() if l.startswith('DDR memory') or l.startswith('  LAYERS') or l.startswith('  TIMING')]
    check('8. the check: a line a group, the verdict, exit 1', code == 1 and '  byte_lane_0, U1 to U2: 8 nets, 7 on F.Cu, 1 on B.Cu; the farthest ' in text and len(want) == 5
          and json.loads(text.split('JSON_SUMMARY: ')[1])['good'] is False, text)
    check('1. ...of a good one: exit 0', run('check_memory.py', board(td, 'fine'))[0] == 0)
    code, text = run('match_lengths.py', path, os.path.join(td, 'matched.kicad_pcb'), '--given', path)
    now = [l[2:] for l in text.splitlines() if l.startswith('  DDR memory') or l.startswith('    LAYERS') or l.startswith('    TIMING')]
    check("8. match_lengths says the same of a board that it leaves as it is", code == 0 and now == want, f'{now}\n{want}')
    check('8. ...and of each group on which layers it runs', 'byte_lane_0, U1 to U2: 8 net(s)' in text and '; 7 on F.Cu, 1 on B.Cu;' in text, text[-900:])
    ends = {}
    for name, more in (('with', []), ('without', ['--no-match-lengths'])):
        out = os.path.join(td, name + '.kicad_pcb')
        _code, text = run('autoroute.py', path, out, '--finish', '--given', path, *more)
        end = json.loads(text.split('AUTOROUTE_SUMMARY: ')[1].splitlines()[0]) if 'AUTOROUTE_SUMMARY: ' in text else {}
        last = [l[len('AUTOROUTE: '):] for l in text.splitlines() if l.startswith('AUTOROUTE: ')]
        ships = [l for l in run('check_memory.py', evidence(out, name))[1].splitlines() if l.startswith('DDR memory') or l.startswith('  LAYERS') or l.startswith('  TIMING')]
        ends[name] = end
        check(f"8. autoroute's last lines and its summary, {name} the lengths matched: what the check says of the board that ships", len(ships) == 5 and [l for l in last if l in ships] == ships
              and [l for l in end.get('memory', {}).get('said', ()) if l in ships] == ships and end['memory']['good'] is False, f"{last}\n{ships}\n{end.get('memory', {}).get('said')}")
    check('8. ...net by net as well', ends['with']['memory']['groups'][0]['layers']['nets'] and 'lengths_left' not in ends['without'], str(ends['without'])[:300])
    # (the same nets without a strobe: a synchronous DRAM)
    text0 = open(path, encoding='utf-8').read().replace('DQS', 'XX')
    plain = os.path.join(td, 'plain.kicad_pcb')
    with open(plain, 'w', encoding='utf-8') as f:
        f.write(text0)
    with open(plain[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f, open(path[:-len('kicad_pcb')] + 'kicad_pro', encoding='utf-8') as g:
        f.write(g.read())
    out = os.path.join(td, 'plain_out.kicad_pcb')
    _code, routed = run('autoroute.py', plain, out, '--finish', '--given', plain)
    _code2, matched = run('match_lengths.py', plain, os.path.join(td, 'plain_m.kicad_pcb'))
    code, checked = run('check_memory.py', plain)
    check('7. without a DDR: not a word', 'AUTOROUTE_SUMMARY: ' in routed and 'DDR' not in routed.replace('DDR_', '') and '"memory"' not in routed and 'DDR memory: ' not in matched, matched[-300:])
    check('7. ...and the check says there is none', code == 0 and 'No DDR memory on this board' in checked, checked)
    from autoroute import lines_of_lengths, memory_timing
    from fast_nets import save_length_groups
    save_length_groups(plain, {'receive': {'nets': ['DDR_DQ0', 'DDR_DQ1', 'DDR_DQ4', 'DDR_DM0'], 'tolerance_ps': 5, 'by': ['DDR_DM0'], 'why': 'its datasheet'}})
    _code, routed = run('autoroute.py', plain, os.path.join(td, 'told_out.kicad_pcb'), '--finish', '--given', plain)
    last = [l for l in routed.splitlines() if l.startswith('AUTOROUTE: receive, U1 to U2: ')]
    timing = json.loads(routed.split('AUTOROUTE_SUMMARY: ')[1].splitlines()[0])['memory_timing']
    check('10. a group that a datasheet asks to be together: said in the last lines, no word of a DDR3', len(last) == 1 and 'the net farthest from its clock arrives ' in last[0] and 'DDR3' not in routed
          and [sorted(t) for t in timing] == [['farthest_ps', 'from', 'group', 'told']], f'{last} {timing}')
    lengths, memory = {'RXD1': {'mm': -2.5, 'ps': -15.0}, 'DDR_DQ1': {'mm': 3.0, 'ps': 20.0}, 'A': {'mm': 0.4}}, {'groups': [{'left': {'DDR_DQ1': {}}}]}
    check('10. ...its nets out of their limits named, those that a memory\'s own lines name left to them', lines_of_lengths(lengths, [], memory) == [
          "out of their group's length limits: A 0.40 mm too long, RXD1 2.50 mm too short"] and lines_of_lengths({}, None, None) == [] and memory_timing(None) == [], str(lines_of_lengths(lengths, [], memory)))


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='memory_report_') as td_:
        for part in (layers, times, kinds, fronts):
            with contextlib.redirect_stderr(io.StringIO()):
                part(td_)
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
    sys.exit(1 if BAD else 0)
