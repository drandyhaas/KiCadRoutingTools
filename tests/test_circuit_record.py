#!/usr/bin/env python3
"""What the parts and nets of a board are stands on record, one record for all kinds (circuit_record).

An agent tells an antenna, a crystal, a switch node or a hot pad from the circuit and the datasheets; the steps have only the board file. What the agent found
out goes onto the board, and every step asks there first.

  1. a kind is refused, with every reason, where it names a part, a net or a pad the board has not, a field no row of it has, or says no why; nothing is recorded then;
  2. a kind is recorded whole: the same again changes nothing, another kind leaves it as it is, None takes it back;
  3. "none on this board" is an answer (no rows, recorded), "not known" is none (the reader goes by the board itself), nor is a kind nobody recorded;
  4. a row that names what the board no longer has is left out; where none is left, the reader goes by the board itself;
  5. a board open in KiCad has it on the open board, and a step's output carries it down the chain;
  6. the plugin: the end of a skill's RESULT line, and a plan's step that records it.

    python3 tests/test_circuit_record.py
"""
import contextlib
import io
import json
import os
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS_DIR]
import run_utils                                                 # noqa: E402
import circuit_record as cr                                      # noqa: E402

FAILS = []
BY = 'find-high-speed-nets'


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def pad(number, x, y, net, size=(0.6, 0.6)):
    return (f'\t\t(pad "{number}" smd rect (at {x} {y}) (size {size[0]} {size[1]}) (layers "F.Cu" "F.Mask" "F.Paste")' + (f' (net "{net}")' if net else '') + ')\n')


def part(ref, x, y, pads, value='', lib='lib:part'):
    return (f'\t(footprint "{lib}" (layer "F.Cu") (at {x} {y})\n\t\t(property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS"))\n'
            f'\t\t(property "Value" "{value}" (at 0 0 0) (layer "F.Fab"))\n' + ''.join(pads) + '\t)\n')


def board(td, name, parts, project=True, size=(30, 20)):
    """a two-layer board of SIZE mm with PARTS"""
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write('(kicad_pcb\n\t(version 20260206)\n\t(generator "pcbnew")\n\t(generator_version "10.0")\n\t(general (thickness 1.6))\n\t(paper "A4")\n'
                 '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user) (31 "F.Fab" user))\n'
                 '\t(setup (pad_to_mask_clearance 0))\n' + ''.join(parts)
                 + f'\t(gr_rect (start 0 0) (end {size[0]} {size[1]}) (stroke (width 0.05) (type default)) (fill no) (layer "Edge.Cuts"))\n)\n')
    if project:
        with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as fh:
            json.dump({'board': {'design_settings': {'rules': {}}}, 'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.25,
                       'via_diameter': 0.6, 'via_drill': 0.3}]}}, fh)
    return run_utils.evidence(path, 'the board')


def radio(ground='GND'):
    """a radio U1 whose pin 1 goes over L1 to the antenna E9, neither its net nor its library says so; a clock part X9; a converter U2 with its coil L2"""
    return [part('U1', 10, 10, [pad(1, 0, 0, 'N1'), pad(2, 0, 1, ground), pad(3, 0, 2, 'N3'), pad(4, 1, 2, 'N4')]), part('L1', 14, 10, [pad(1, 0, 0, 'N1'), pad(2, 1, 0, 'N2')]),
            part('E9', 18, 10, [pad(1, 0, 0, 'N2')]), part('X9', 10, 15, [pad(1, 0, 0, 'N3'), pad(2, 1, 0, 'N4')]),
            part('U2', 20, 15, [pad(1, 0, 0, 'SW'), pad(2, 0, 1, 'VIN'), pad(3, 0, 2, ground)]), part('L2', 24, 15, [pad(1, 0, 0, 'SW'), pad(2, 1, 0, 'OUT')]),
            part('C1', 20, 18, [pad(1, 0, 0, 'VIN'), pad(2, 1, 0, ground)])]


ANTENNA = {'part': 'E9', 'nets': ['N1', 'N2'], 'chip': 'U1', 'pins': ['1'], 'series': ['L1'], 'ohms': 50, 'mhz': 868, 'why': 'the radio chip sends there (data sheet, page 7)'}
NODE = {'net': 'SW', 'chip': 'U2', 'coil': 'L2', 'why': 'pin LX of the converter'}


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def save(path, kinds, by=BY, **kw):
    with contextlib.redirect_stdout(io.StringIO()):
        return cr.save_circuit(path, kinds, by=by, **kw)


def refused(path, kinds, by=BY):
    try:
        save(path, kinds, by=by)
        return 'recorded'
    except ValueError as e:
        return str(e)


def what_is_refused(td):
    print('1. what is refused')
    path = board(td, 'refused', radio())
    for what, kinds, why in (
            ('a kind there is not', {'aerial': [ANTENNA]}, 'aerial: no such kind; there are antenna, crystal'),
            ('a part the board has not', {'antenna': [dict(ANTENNA, part='AE1')]}, "antenna 1: no part 'AE1' on the board"),
            ('a net it has not', {'antenna': [dict(ANTENNA, nets=['N1', 'RF'])]}, "no net 'RF' on the board"),
            ('a pad the chip has not', {'antenna': [dict(ANTENNA, pins=['9'])]}, "no pad '9' on U1"),
            ('no why', {'antenna': [dict(ANTENNA, why=' ')]}, 'say why'),
            ('a field of another kind', {'antenna': [dict(ANTENNA, coil='L1')]}, 'coil is no field of it'),
            ('a field that is missing', {'switch_node': [{k: v for k, v in NODE.items() if k != 'coil'}]}, 'it needs coil'),
            ('an antenna without a place', {'antenna': [{'chip': 'U1', 'why': 'x'}]}, 'it needs one of part, area, nets'),
            ('one net where several stand', {'antenna': [dict(ANTENNA, nets='N1')]}, 'nets is a list'),
            ('several where one stands', {'switch_node': [dict(NODE, net=['SW'])]}, 'net is one, no list'),
            ('a number that is none', {'antenna': [dict(ANTENNA, ohms='50')]}, "ohms: '50' is no number above 0"),
            ('the current of a net, which net_current_ma has', {'supply_line': [{'nets': ['VIN'], 'ma': 900, 'why': 'x'}]}, 'ma is no field of it'),
            ('a barrier with one side', {'barrier': [{'part': 'U1', 'sides': [['1', '2']], 'why': 'x'}]}, 'a barrier has two sides at least'),
            ('a side with a pad the part has not', {'barrier': [{'part': 'U1', 'sides': [['1'], ['7']], 'why': 'x'}]}, "no pad '7' on U1"),
            ('a side that is no list', {'barrier': [{'part': 'U1', 'sides': ['1', '2'], 'why': 'x'}]}, "'1' is no list of pads"),
            ('a ground the board has not', {'domain': [{'ground': 'GND2', 'nets': ['N1'], 'why': 'x'}]}, "no net 'GND2' on the board"),
            ('a domain that nothing tells', {'domain': [{'ground': 'GND', 'why': 'x'}]}, 'it needs one of nets, parts'),
            ('an empty list', {'antenna': []}, "where there is nothing, {'none': why}"),
            ('none without a why', {'antenna': {'none': ''}}, "{'none': why} or {'not known': why}")):
        got = refused(path, kinds)
        ok(f'{what}: refused, {why}', why in got, got)
    got = refused(path, {'antenna': [dict(ANTENNA, part='AE1', nets=['RF'])], 'switch_node': [dict(NODE, coil='L7')]}, by='')
    ok('every reason at once', all(w in got for w in ('say who says so', "'AE1'", "'RF'", "'L7'")), got)
    ok('nothing recorded by a refusal', cr.on_record(parse(path), 'antenna') is None and cr.on_record(parse(path), 'switch_node') is None, '')


def a_kind_whole(td):
    print('2. a kind whole')
    path = board(td, 'whole', radio())
    ok('nobody recorded anything: the reader goes by the board itself', all(cr.on_record(parse(path), k) is None for k in cr.KINDS), '')
    ok('recorded, and the same again changes nothing', (save(path, {'antenna': [ANTENNA]}), save(path, {'antenna': [ANTENNA]})) == (True, False), '')
    got = cr.on_record(parse(path), 'antenna')
    ok('its rows as they were given, that they are recorded, and who said so', got == [ANTENNA] and got.recorded and got.by == BY, (got, getattr(got, 'by', None)))
    save(path, {'switch_node': [NODE]}, by='analyze-power-nets')
    ok('another kind by another skill leaves it as it is', cr.on_record(parse(path), 'antenna') == [ANTENNA] and cr.on_record(parse(path), 'switch_node').by == 'analyze-power-nets', '')
    save(path, {'antenna': [{'part': 'E9', 'why': 'a wire'}]})
    ok('recorded anew, it is replaced as a whole', cr.on_record(parse(path), 'antenna') == [{'part': 'E9', 'why': 'a wire'}], cr.on_record(parse(path), 'antenna'))
    bar, dom = {'part': 'U1', 'sides': [[1, 2], [3, 4]], 'mm': 6.4, 'why': 'an optocoupler'}, [{'ground': g, 'nets': [n], 'why': 'x'} for g, n in (('GND', 'N1'), ('none', 'N3'))]
    save(path, {'barrier': [bar], 'domain': dom})
    pcb = parse(path)
    ok('a barrier: the pads on its sides and the distance; what stands there, with a ground or none', (cr.on_record(pcb, 'barrier'), cr.on_record(pcb, 'domain'))
       == ([dict(bar, sides=[['1', '2'], ['3', '4']])], dom), (cr.on_record(pcb, 'barrier'), cr.on_record(pcb, 'domain')))
    save(path, {'antenna': None})
    ok('None takes it back', cr.on_record(parse(path), 'antenna') is None and cr.on_record(parse(path), 'switch_node') == [NODE], '')


def none_and_not_known(td):
    print('3. none, and not known')
    path = board(td, 'none', radio())
    save(path, {'antenna': {'none': 'a board without a radio'}, 'hot_pad': {'not known': 'no data sheet of U2 found'}})
    pcb = parse(path)
    got = cr.on_record(pcb, 'antenna')
    ok('none on this board: an answer without rows, and why', got == [] and got is not None and got.recorded and got.none == 'a board without a radio', got)
    ok('a line for the log says who said what', got.said(str) == 'none on this board, says find-high-speed-nets: a board without a radio'
       and cr.Found([ANTENNA], recorded=True, by=BY).said(lambda r: r['part']) == f"E9: {ANTENNA['why']} (recorded by {BY})"
       and 'nothing is recorded' in cr.Found([ANTENNA]).said(lambda r: r['part']), got.said(str))
    ok('not known: no answer', cr.on_record(pcb, 'hot_pad') is None and cr.not_known(pcb) == {'hot_pad': 'no data sheet of U2 found'}, cr.not_known(pcb))


def a_changed_board(td):
    print('4. a board changed since')
    path = board(td, 'changed', radio())
    second = {'part': 'L1', 'nets': ['N2'], 'why': 'a second one'}
    save(path, {'antenna': [ANTENNA, second], 'switch_node': [NODE]})
    with open(path, encoding='utf-8') as fh:
        text = fh.read()
    with open(path, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write(text.replace('"E9"', '"E10"').replace('"L2"', '"L20"'))
    pcb = parse(path)
    ok('the row of a part that is gone is left out', cr.on_record(pcb, 'antenna') == [second], cr.on_record(pcb, 'antenna'))
    ok('where none is left, no answer (it is not "none on this board")', cr.on_record(pcb, 'switch_node') is None, cr.on_record(pcb, 'switch_node'))


def down_the_chain(td):
    print('5. the open board, and down the chain')
    import tool_records

    class Open:
        """a board open in KiCad, as tool_records reads one"""
        def __init__(self, path):
            self.path, self.props = path, {}

        def GetFileName(self):
            return self.path

        def GetProperties(self):
            return self.props

        def SetProperties(self, props):
            self.props = dict(props)
    path = board(td, 'live', radio())
    live, pcb = Open(path), parse(path)
    pcb.live_records_provider = lambda: tool_records.live_namespace(live)
    save('', {'antenna': [ANTENNA]}, live=live, pcb=pcb)
    ok('recorded on the open board, and read from it by an engine', cr.on_record(pcb, 'antenna') == [ANTENNA] and 'antenna' in str(live.props), live.props)
    src, out = board(td, 'chain', radio()), os.path.join(td, 'chain_out.kicad_pcb')
    save(src, {'antenna': [ANTENNA], 'crystal': {'none': 'the chip has its own'}})
    run_utils.run_step([run_utils.tool('route.py'), src, out, '--nets', 'N1', 'N2', '--layers', 'F.Cu', 'B.Cu', '--clearance', '0.2', '--track-width', '0.25',
                        '--via-size', '0.6', '--via-drill', '0.3'], outputs=[out])
    got = cr.on_record(parse(out), 'antenna'), cr.on_record(parse(out), 'crystal')
    ok("a step's output carries it", got == ([ANTENNA], []) and got[1].recorded, got)


def the_plugin():
    print('6. the plugin')
    ok("the end of a RESULT line", cr.split_result('2.5;J1=PCIe x4 edge CIRCUIT={"antenna": {"none": "no radio"}} ') == ('2.5;J1=PCIe x4 edge', {'antenna': {'none': 'no radio'}}, ''),
       cr.split_result('2.5;J1=PCIe x4 edge CIRCUIT={"antenna": {"none": "no radio"}} '))
    ok('... nothing said of the parts', cr.split_result('2.5') == ('2.5', {}, '') and cr.split_result(None) == ('', {}, ''), '')
    ok('... what is none is told, the rest is kept', cr.split_result('2.5 CIRCUIT={"antenna": ')[:2] == ('2.5', {}) and 'no JSON' in cr.split_result('2.5 CIRCUIT={"antenna": ')[2]
       and 'object' in cr.split_result('2.5;CIRCUIT=[1]')[2], cr.split_result('2.5;CIRCUIT=[1]'))
    import types
    sys.modules.setdefault('wx', types.ModuleType('wx'))
    sys.path.insert(0, os.path.join(ROOT, 'kicad_routing_plugin'))
    from ai_plan import parse_plan_result, step_label
    steps, errors = parse_plan_result(json.dumps({'steps': [{'action': 'circuit', 'kinds': {'antenna': [ANTENNA], 'hot_pad': {'none': 'x'}}}, {'action': 'circuit'},
                                                            {'action': 'route', 'nets': ['*']}]}))
    ok('a plan records it in a step of its own, one that names no kind is dropped', [s['action'] for s in steps] == ['circuit', 'route'] and len(errors) == 1
       and 'antenna, hot pad' in step_label(1, steps[0]), (steps, errors))


def main():
    with tempfile.TemporaryDirectory() as td:
        what_is_refused(td)
        a_kind_whole(td)
        none_and_not_known(td)
        a_changed_board(td)
        down_the_chain(td)
    the_plugin()
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}):')
        for f in FAILS:
            print(f'  - {f}')
        return 1
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
