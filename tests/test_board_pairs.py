#!/usr/bin/env python3
"""Which nets of a board are differential pairs: one answer for every step (board_pairs).

  python3 tests/test_board_pairs.py

1. THE NAMES tell a pair, less the couples that are none for all their names: the poles of a supply or a battery, the two ends of a chip's own capacitor,
   of a resistor a current is measured by, of a crystal, of a loudspeaker, of a motor, what a relay switches, two pins that hold a level each. The reason is given. A pair whose pins only look alike stays one.
2. NAMES AND PINS together tell one where the sign stands inside the names; names alone do not. A clock and its complement, CK and ~{CK}, are one.
3. A NET CLASS that holds nothing but couples declares pairs.
4. THE RECORD goes before all of it: exactly the recorded pairs, whatever they are called; or none.
5. EVERY FINDER gives that answer: the pair step's, the autorouter's, the fan-out's, the bus step's.
6. A couple that is none is laid as a pair only by whoever names its nets; the commands say what they leave out and why.
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'awx')]
from board_pairs import board_pairs  # noqa: E402
from circuit_record import save_circuit  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from run_utils import tool  # noqa: E402

FAILED, RUN = [], [0]


def check(what, ok, got=''):
    RUN[0] += 1
    print(f"  {'ok  ' if ok else 'FAIL'} {what}" + ('' if ok or got == '' else f'\n         {got}'))
    if not ok:
        FAILED.append(what)


def text(parts):
    """A board of PARTS [(reference, library name, [(net, pin's function, pin's type)], its value or none)], each a row of pads 8 mm below the one before"""
    nets = {net: k for k, net in enumerate(dict.fromkeys(net for _r, _l, pins, *_v in parts for net, *_ in pins), 1)}
    out = ['(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))\n (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n (net 0 "")\n']
    out += [f' (net {i} "{net}")\n' for net, i in nets.items()]
    for k, (ref, lib, pins, *value) in enumerate(parts):
        out.append(f' (footprint "{lib}" (layer "F.Cu") (at 5 {5 + 8 * k}) (property "Reference" "{ref}")' + (f' (property "Value" "{value[0]}")' if value else '') + '\n')
        for n, (net, *pin) in enumerate(pins):
            fn, kind = (*pin, None, None)[:2]
            out.append(f'  (pad "{n + 1}" smd rect (at {n * 0.5} 0) (size 0.3 0.3) (layers "F.Cu") (net {nets[net]} "{net}")'
                       + (f' (pinfunction "{fn}")' if fn else '') + (f' (pintype "{kind}")' if kind else '') + ')\n')
        out.append(' )\n')
    return ''.join(out) + f' (gr_rect (start 0 0) (end 30 {10 + 8 * len(parts)}) (stroke (width 0.1)) (layer "Edge.Cuts"))\n)\n'


@contextlib.contextmanager
def board(parts, project=None):
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text(parts))
        with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
            json.dump(project or {}, f)
        yield path


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def told(parts, project=None):
    """({(P, N)} of the pairs, {(P, N): why not})"""
    with board(parts, project) as path:
        its = board_pairs(read(path))
    return {(q.p, q.n) for q in its.pairs}, {(q.p, q.n): q.why for q in its.none}


def u(ref, *pins):
    """a chip with PINS and two more, so that no two of its pads are all it has"""
    return (ref, 'x:chip', [*pins, ('GND', 'GND', 'power_in'), (f'{ref}_EN', 'EN', 'input')])


def by_names():
    print('1. by the names, less those that are none')
    link = [u('U1', ('TX_P', 'TX+'), ('TX_N', 'TX-')), u('U2', ('TX_P', 'RX+'), ('TX_N', 'RX-'))]
    check('two chips joined by it', told(link) == ({('TX_P', 'TX_N')}, {}), told(link))
    two = ('A+', 'A-')
    for what, parts, why in (
            ("a chip's own capacitor", [u('U1', ('A+', 'C1+'), ('A-', 'C1-')), ('C1', 'x:C', [('A+',), ('A-',)])], 'the capacitor C1 lies across the two, and only U1 stands on them besides'),
            ("...a test point on each beside it", [u('U1', ('A+',), ('A-',)), ('C1', 'x:C', [('A+',), ('A-',)]), ('TP1', 'x:tp', [('A+',)]), ('TP2', 'x:tp', [('A-',)])], 'the capacitor C1 lies'),
            ("a supply's pins", [u('U1', ('A+', 'V+', 'power_in'), ('A-', 'V-', 'power_in')), u('U2', ('A+',), ('A-',))], 'the pin V+ of U1 is a supply\'s'),
            ('a relay', [('K1', 'x:relay', [('A+',), ('A-',), ('GND',)]), ('J1', 'x:plug', [('A+',), ('A-',)])], 'the relay K1 stands on them'),
            ('a battery', [('BT1', 'x:holder', [('A+',), ('A-',)]), u('U1', ('A+',), ('A-',))], 'the battery BT1 stands on them'),
            ("...by its library's name", [('J9', 'x:Battery_Cell', [('A+',), ('A-',)]), u('U1', ('A+',), ('A-',))], 'the battery J9 stands on them'),
            ('a loudspeaker', [('LS1', 'x:speaker', [('A+',), ('A-',)]), u('U1', ('A+', 'OUTP'), ('A-', 'OUTN'))], 'the loudspeaker LS1 hangs on the two'),
            ("a bank's two reference resistors", [u('U1', ('A+', 'IO_25_VRP_34'), ('A-', 'IO_0_VRN_34')), ('R1', 'x:R', [('A+',), ('GND',)]), ('R2', 'x:R', [('A-',), ('+1V5',)])], 'the pin IO_0_VRN_34 of U1 holds a level'),
            ("a converter's sense pins", [u('U1', ('A+', 'FBP'), ('A-', 'FBN')), ('R1', 'x:R', [('A+',), ('GND',)]), ('R2', 'x:R', [('A-',), ('OUT',)])], 'the pin FBN of U1 holds a level'),
            ("a motor driver's two outputs", [u('U1', ('A+', 'OUT1_3', 'output'), ('A-', 'OUT2_5', 'output')), ('J1', 'x:plug', [('A+',), ('A-',)])], 'OUT1 and OUT2 of U1 are two outputs of a driver'),
            ('the two ends of a resistor a current is measured by', [u('U1', ('A+', 'VBUS1'), ('A+', 'IN+'), ('A-', 'IN-')), ('R1', 'x:R', [('A+',), ('A-',)], 'R010'), ('J1', 'x:plug', [('A-',), ('GND',)])],
             'the resistor R1, R010, joins the two'),
            ('a crystal', [('Y1', 'x:crystal', [('A+',), ('A-',)]), u('U1', ('A+',), ('A-',))], 'the two ends of a crystal')):
        pairs, none = told(parts)
        check(f'{what}: none', not pairs and none.get(two, '').startswith(why), (pairs, none))
    for name in ('BAT', 'VBAT', 'main/BATT', 'PACK', 'CELL2'):
        pairs, none = told([u('U1', (f'{name}+',), (f'{name}-',)), ('J1', 'x:plug', [(f'{name}+',), (f'{name}-',)])])
        check(f"{name}+ and {name}-: a battery's poles", not pairs and "a battery's poles" in none.get((f'{name}+', f'{name}-'), ''), (pairs, none))
    for what, parts in (
            ('a termination across an input that nothing else drives', [u('U1', ('A+', 'RX+'), ('A-', 'RX-')), ('R1', 'x:R', [('A+',), ('A-',)], '100R')]),
            ("the lines from such a resistor's own two pads for them", [u('U1', ('A+', 'IN+'), ('A-', 'IN-')), ('R1', 'x:R', [('VIN',), ('A+',), ('A-',), ('OUT',)], 'R010')]),
            ('a capacitor across a line between two parts', [u('U1', ('A+',), ('A-',)), u('U2', ('A+',), ('A-',)), ('C1', 'x:C', [('A+',), ('A-',)])]),
            ("a transmitter's outputs", [u('U1', ('A+', 'OUT1+'), ('A-', 'OUT1-')), ('J1', 'x:plug', [('A+',), ('A-',)])]),
            ('a reference clock', [u('U1', ('A+', 'REFCLK+'), ('A-', 'REFCLK-')), ('J1', 'x:plug', [('A+', 'REFCLK+'), ('A-', 'REFCLK-')])]),
            ('pins typed as a supply and called a line', [u('U1', ('A+', 'TX+', 'power_in'), ('A-', 'TX-', 'power_in')), u('U2', ('A+',), ('A-',))]),
            ("an amplifier's inputs", [u('U1', ('A+', 'IN+'), ('A-', 'IN-')), ('R1', 'x:R', [('A+',), ('GND',)]), ('R2', 'x:R', [('A-',), ('OUT',)])]),
            ("two lines of a plug", [('J1', 'x:plug', [('A+',), ('A-',)]), u('U1', ('A+', 'A'), ('A-', 'B'))])):
        check(f'{what}: a pair', told(parts) == ({two}, {}), told(parts))
    check('ACROBAT+ is no battery', told([u('U1', ('ACROBAT+',), ('ACROBAT-',)), u('U2', ('ACROBAT+',), ('ACROBAT-',))])[0] == {('ACROBAT+', 'ACROBAT-')})


def by_pins_and_class():
    print('2. by names and pins')
    lane = [u('U1', ('/SSTXP1', 'TX1+'), ('/SSTXN1', 'TX1-')), u('J1', ('/SSTXP1', 'SSTXP1'), ('/SSTXN1', 'SSTXN1'))]
    check('the sign inside the names, and the pins say it', told(lane) == ({('/SSTXP1', '/SSTXN1')}, {}), told(lane))
    with board(lane) as path:
        q = board_pairs(read(path)).pairs[0]
    check('...what it is called, and why it is one', q.base == '/SSTX1' and q.why == 'their names and the pins SSTXP1 and SSTXN1 of J1', q)
    check('without the pins it is none', told([u('U1', ('/SSTXP1',), ('/SSTXN1',)), u('J1', ('/SSTXP1',), ('/SSTXN1',))]) == (set(), {}))
    clock = lambda *names: [u(ref, *((n,) for n in names)) for ref in ('U1', 'U2')]                              # noqa: E731
    check('a clock or a strobe and its complement', told(clock('RAM.CK', 'RAM.~{CK}', 'DDR3_LDQS', 'DDR3_~{LDQS}', 'CK0', 'CK#0'))[0]
          == {('RAM.CK', 'RAM.~{CK}'), ('DDR3_LDQS', 'DDR3_~{LDQS}'), ('CK0', 'CK#0')}, told(clock('RAM.CK', 'RAM.~{CK}', 'DDR3_LDQS', 'DDR3_~{LDQS}', 'CK0', 'CK#0')))
    check('...no other line and its complement, nor a clock that goes elsewhere than its complement', not told(clock('RESET', '~{RESET}', 'WR', 'WR#'))[0]
          and not told([u('U1', ('CK',), ('~{CK}',)), u('U2', ('CK',)), u('U3', ('~{CK}',))])[0])
    print('3. by a net class of nothing but couples')
    pins = [u('U1', ('IO_L1_P_33',), ('IO_L1_N_33',), ('IO_L2_P_33',), ('IO_L2_N_33',), ('LED',)), u('J1', ('IO_L1_P_33',), ('IO_L1_N_33',), ('IO_L2_P_33',), ('IO_L2_N_33',), ('LED',))]
    project = lambda *more: {'net_settings': {'classes': [{'name': 'Default', 'track_width': 0.2}, {'name': 'DP', 'track_width': 0.1, 'diff_pair_width': 0.1, 'diff_pair_gap': 0.2}],   # noqa: E731
                                              'netclass_patterns': [{'netclass': 'DP', 'pattern': p} for p in ('IO_L*', *more)]}}
    both = {('IO_L1_P_33', 'IO_L1_N_33'), ('IO_L2_P_33', 'IO_L2_N_33')}
    check('its nets are pairs', told(pins, project()) == (both, {}), told(pins, project()))
    check('...not where the class holds another net too, nor without it', told(pins, project('LED')) == told(pins) == (set(), {}), (told(pins, project('LED')), told(pins)))


def by_record():
    print('4. by the record')
    parts = [u('U1', ('SIG1',), ('SIG2',), ('TX_P',), ('TX_N',), ('OUT+',), ('OUT-',)), u('J1', ('SIG1',), ('SIG2',), ('TX_P',), ('TX_N',), ('OUT+',), ('OUT-',))]
    named = {('TX_P', 'TX_N'), ('OUT+', 'OUT-')}

    def recorded(said):
        with board(parts) as path:
            save_circuit(path, said, by='a test')
            its = board_pairs(read(path))
        return its, {(q.p, q.n) for q in its.pairs}
    check('nothing on record: by the names', told(parts)[0] == named, told(parts))
    its, pairs = recorded({'pair': [{'nets': ['SIG1', 'SIG2'], 'why': 'pins 1 and 2 of the network plug'}, {'nets': ['TX_P', 'TX_N'], 'why': 'the transmitter'}]})
    check('exactly those on record, whatever they are called', pairs == {('SIG1', 'SIG2'), ('TX_P', 'TX_N')} and its.recorded, its)
    check('...each with a name of its own', {q.base for q in its.pairs} == {'SIG1~SIG2', 'TX'}, its.pairs)
    check('...and what the names say besides is none, said so', [(q.p, q.n, q.why) for q in its.none] == [('OUT+', 'OUT-', 'the record of the board does not have it (a test)')], its.none)
    its, pairs = recorded({'pair': {'none': 'all lines are slow'}})
    check('none on record: none', not pairs and its.recorded and len(its.none) == 2, its)
    its, pairs = recorded({'pair': {'not known': 'no datasheet found'}})
    check('looked for and not known: by the names', pairs == named and not its.recorded, its)
    its, pairs = recorded({'power_output': [{'nets': ['OUT+', 'OUT-'], 'why': 'a motor'}]})
    check("on record as a power stage's output: none", pairs == {('TX_P', 'TX_N')} and 'the output of a power stage, on record' in its.none[0].why, its)
    with board(parts) as path:
        for nets, fault in ((['SIG1'], 'a pair has two'), (['SIG1', 'SIG1'], 'a pair has two'), (['SIG1', 'SIG2', 'TX_P'], 'a pair has two'), (['SIG1', 'SIG9'], "no net 'SIG9'")):
            try:
                save_circuit(path, {'pair': [{'nets': nets, 'why': 'x'}]}, by='a test')
                said = 'recorded'
            except ValueError as e:
                said = str(e)
            check(f'{nets} is refused', fault in said, said)


PARTS = [u('U1', ('TX_P', 'TX+'), ('TX_N', 'TX-'), ('V+', 'V+', 'power_in'), ('V-', 'V-', 'power_in'), ('USBDP', 'D+'), ('USBDM', 'D-')),
         u('J1', ('TX_P',), ('TX_N',), ('V+',), ('V-',), ('USBDP', 'D+'), ('USBDM', 'D-'))]


def every_finder():
    print('5. every finder')
    import awx_settings
    import pairs as bus
    from bga_fanout.diff_pair import find_differential_pairs as fanned
    from list_nets import find_differential_pairs as listed
    from net_queries import find_differential_pairs as asked
    from route_bus import class_pairs_setting
    want = [('TX_P', 'TX_N'), ('USBDP', 'USBDM')]
    with board(PARTS) as path:
        pcb = read(path)
        check("the autorouter's", listed(pcb) == want, listed(pcb))
        check("the pair step's", sorted((q.p_net_name, q.n_net_name) for q in asked(pcb, ['*']).values()) == want, asked(pcb, ['*']))
        got = fanned(pcb.footprints['U1'], ['*'], pcb)
        check("the fan-out's", sorted((q.p_pad.net_name, q.n_pad.net_name) for q in got.values()) == want, got)
        said = class_pairs_setting(path)
        names = [n.name for n in pcb.nets.values() if n.name]
        check("the bus step's, by the ends of the names alone", sorted(bus.pair_names(names).values()) == [('TX_P', 'TX_N'), ('V+', 'V-')], bus.pair_names(names))
        with awx_settings.given({**awx_settings.environ(), bus.DECLARED: said}):
            check("...and as it is given to each of its stages", sorted(bus.pair_names(names).values()) == want and bus.on_board(pcb) == want, (bus.pair_names(names), bus.on_board(pcb)))
    with board([u('U1', ('TX_P',), ('TX_N',)), u('J1', ('TX_P',), ('TX_N',))]) as path:
        check('...nothing where the ends of the names say all', class_pairs_setting(path) == '', class_pairs_setting(path))


def said_and_asked_for():
    print('6. what is left out is said, and laid where its nets are named')
    from net_queries import diff_pairs_selected, expand_pair_patterns, find_differential_pairs, literal_net_pattern
    with board(PARTS) as path:
        pcb = read(path)
        lines = lambda got: sorted(q.p_net_name for q in got.values())                               # noqa: E731
        check('a pattern does not select it', lines(find_differential_pairs(pcb, ['*'])) == lines(diff_pairs_selected(pcb, ['*'])) == lines(diff_pairs_selected(pcb, ['*V*', '*'])) == ['TX_P', 'USBDP'])
        check('its own name does, or its base', all(lines(diff_pairs_selected(pcb, [n])) == ['V+'] for n in ('V+', 'V-', 'V')), [lines(diff_pairs_selected(pcb, [n])) for n in ('V+', 'V-', 'V')])
        check('...as a literal, too', lines(find_differential_pairs(pcb, [literal_net_pattern('V+')])) == ['V+'])
        names, none = expand_pair_patterns(pcb, ['*'])
        check('the nets that a pattern selects go without it', not {'V+', 'V-'} & set(names) and {'TX_P', 'USBDM'} <= set(names) and [q.p for q in none] == ['V+'], (names, none))

        def run(*argv):
            r = subprocess.run([sys.executable, '-X', 'utf8', *argv], capture_output=True, text=True, encoding='utf-8', cwd=ROOT)
            if r.returncode or 'Traceback' in r.stderr:
                raise AssertionError(f'BROKEN TEST: {argv[0]} exited {r.returncode}:\n{(r.stdout + r.stderr)[-1500:]}')
            return r.stdout
        why = "the pin V+ of U1 is a supply's"
        out = run(tool('list_nets.py'), path, '--diff-pairs')
        check('the lister', 'Differential Pairs (2 found)' in out and f'  V+  /  V-: {why}' in out, out[-700:])
        out = run(tool('autoroute.py'), path, path[:-10] + '_o.kicad_pcb', '--dry-run')
        plan = json.loads(next(ln for ln in out.splitlines() if ln.startswith('AUTOROUTE_ANALYSIS: ')).split(': ', 1)[1])
        check('the autorouter', f'AUTOROUTE: V+ and V- are no pair, for all their names: {why}. Each is routed as a single line' in out and plan['pair_nets'] == ['TX_P', 'TX_N', 'USBDP', 'USBDM'], plan['pair_nets'])
        out = run(tool('route_diff.py'), path, path[:-10] + '_d.kicad_pcb', '--nets', '*')
        check('the pair step', f'No pair: V+ / V-: {why}.' in out and 'diff pair V\n' not in out and 'diff pair TX\n' in out and 'diff pair USBD\n' in out, out[:1500])
        out = run(tool('route_diff.py'), path, path[:-10] + '_e.kicad_pcb', '--nets', 'V+', 'V-')
        check('...which lays it where it is named', 'No pair' not in out and 'diff pair V\n' in out, out[:1500])


if __name__ == '__main__':
    by_names()
    by_pins_and_class()
    by_record()
    every_finder()
    said_and_asked_for()
    print(f'{RUN[0] - len(FAILED)}/{RUN[0]} checks passed')
    sys.exit(1 if FAILED else 0)
