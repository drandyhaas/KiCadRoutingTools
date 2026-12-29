#!/usr/bin/env python3
"""A card's edge drawn with plain pads is told by a record on the board, and held as KiCad's own are.

KiCad marks the pads of its edge footprints (`connect`). Those of an M.2, a
SODIMM or a cartridge edge are drawn as any part's, and the router laid vias
in their contact fingers: such a card cannot be used. Their shape does not
tell them from a connector soldered at the edge, so the skill
find-high-speed-nets, which looks up what a part is, records them
(card_edges.save_card_edges).

  1. the record: refused with every reason where a part is not on the board,
     has no fingers or nobody says what it is; kept with the board, replaced
     as a whole;
  2. what is held: no via in a finger or between two, each finger's column for
     its own net, on the edge of KiCad's kind and on the one on record alike;
     nothing at the same row of pads without a record; a screw's hole of the
     part is no finger;
  3. route.py: with the record no copper in the strip and every net joined,
     its output carries the record; without it there is some (what is measured);
  4. check_drc says so of a via there, by the same record;
  5. the plugin: the end of the skill's RESULT line, a plan's step that records
     them, and the open board;
  6. with nothing on record, as when autoroute.py runs by itself, the library's
     name tells one, and only of a row to which nothing is soldered: not with
     paste on a pad, with seven, away from the edge or called a header. What is
     on record goes before every name.

    python3 tests/test_card_edges_on_record.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS_DIR]
import run_utils                                                 # noqa: E402
import test_2022_finger_band as edge                             # noqa: E402
from card_edges import from_result, recorded, save_card_edges    # noqa: E402

FAILS = []
WHY = '20-pin module edge, by its library name'


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def board(td, name, plain=True, record=None, extra='', project=True):
    """The board of the finger band's test: four fingers J1 at the bottom edge, one net's shortest way along them, one's via under them. PLAIN: its
    pads are an ordinary part's, and a screw's hole of it stands beside them. RECORD: {ref: what it is}"""
    path = edge.write_board(os.path.join(td, name + '.kicad_pcb'), extra=extra)
    if plain:
        with open(path, encoding='utf-8') as fh:
            text = fh.read()
        text = text.replace(' connect rect', ' smd rect').replace('(attr exclude_from_pos_files board_only)', '(attr smd)')
        hole = '\t\t(pad "5" thru_hole circle\n\t\t\t(at 12 -8)\n\t\t\t(size 3 3)\n\t\t\t(drill 2)\n\t\t\t(layers "*.Cu" "*.Mask")\n\t\t)\n'
        at = text.index('\t\t(pad "1" smd rect')
        with open(path, 'w', encoding='utf-8', newline='\n') as fh:
            fh.write(text[:at] + hole + text[at:])
    if project:
        with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as fh:
            json.dump({'board': {'design_settings': {'rules': {}}}, 'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.25,
                       'via_diameter': 0.6, 'via_drill': 0.3}]}}, fh)
    if record is not None:
        with contextlib.redirect_stdout(io.StringIO()):
            save_card_edges(path, record)
    return run_utils.evidence(path, 'the board')


def the_record(td):
    print('1. the record')
    path = board(td, 'record')
    for parts, why in (({'J9': WHY}, "no part 'J9'"), ({'J1': ''}, 'say what card edge it is'), ({'U1': WHY}, 'no fingers'),
                       ({'J9': WHY, 'J1': ' '}, "no part 'J9' on the board; J1: say what")):
        try:
            save_card_edges(path, parts)
            got = 'saved'
        except ValueError as e:
            got = str(e)
        ok(f'{parts}: refused, {why}', why in got, got)
    ok('nothing recorded by a refusal', recorded(edge.parse(path)) == {}, recorded(edge.parse(path)))
    with contextlib.redirect_stdout(io.StringIO()):
        first, again = save_card_edges(path, {'J1': WHY}), save_card_edges(path, {'J1': WHY})
    ok('recorded, and the same again changes nothing', (first, again) == (True, False), (first, again))
    got = recorded(edge.parse(path))
    ok('what it is and who said so stand on the board', got == {'J1': {'why': WHY, 'by': 'find-high-speed-nets'}}, got)
    with contextlib.redirect_stdout(io.StringIO()):
        save_card_edges(path, {})
    ok('{} takes it back', recorded(edge.parse(path)) == {}, recorded(edge.parse(path)))


def what_is_held(td):
    print('2. what is held')
    from net_keepouts import derive_mating_keepouts

    def of(path):
        out = {}
        for k in derive_mating_keepouts(edge.parse(path)):
            kind = k.get('finger_band') or 'finger'
            out[kind] = out.get(kind, 0) + 1
        return out
    marked, plain = of(board(td, 'marked', plain=False)), of(board(td, 'plain'))
    on_record = of(board(td, 'on_record', record={'J1': WHY}))
    ok('nothing at a row of plain pads', plain == {}, plain)
    ok('on record its strip is held as the edge that KiCad marks', on_record == marked and marked.get('column') == 4, (on_record, marked))
    ok("... and each of its fingers closed to vias, the screw's hole left out", on_record.get('finger') == 4, on_record)


def in_the_strip(path):
    """the copper check_drc finds in the strip of the fingers of the board, held to the record it carries"""
    rows, _accepted = edge.band_rows(path)
    return sorted({(r['finger_band'], r['net1']) for r in rows})


def the_route(td):
    print('3. route.py')
    for name, record in (('without', None), ('with', {'J1': WHY})):
        src, out = board(td, 'r_' + name, record=record), os.path.join(td, f'r_{name}_out.kicad_pcb')
        run_utils.run_step([run_utils.tool('route.py'), src, out, '--nets', 'SIG', 'N2', '--layers', 'F.Cu', 'B.Cu', '--clearance', '0.2',
                            '--track-width', '0.25', '--via-size', '0.6', '--via-drill', '0.3'], outputs=[out])
        r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('check_connected.py'), out, '--nets', 'SIG', 'N2'],
                           capture_output=True, text=True, env=run_utils.tool_env(), timeout=600)
        ok(f'{name} the record: both nets joined', r.returncode == 0 and 'ALL NETS FULLY CONNECTED' in r.stdout, r.stdout[-300:])
        if record:
            ok('... its output carries it', set(recorded(edge.parse(out))) == {'J1'}, recorded(edge.parse(out)))
            ok('... and no copper in the strip', in_the_strip(out) == [], in_the_strip(out))
        else:
            with contextlib.redirect_stdout(io.StringIO()):
                save_card_edges(out, {'J1': WHY})
            ok('... copper in the strip, a via among it', 'via' in {k for k, _n in in_the_strip(out)}, in_the_strip(out))


def the_check(td):
    print('4. check_drc.py')
    via = edge._via(8.0, 17.0, 'N3')
    for name, record, want in (('without', None, 0), ('with', {'J1': WHY}, 1)):
        path = board(td, 'c_' + name, record=record, extra=via)
        out = path + '.json'
        subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('check_drc.py'), path, '--json', out], capture_output=True, env=run_utils.tool_env())
        with open(run_utils.evidence(out, "check_drc's report"), encoding='utf-8') as fh:
            rows = [r for r in json.load(fh)['items'] if r.get('finger_band') == 'via']
        ok(f'{name} the record: {want} finding(s) of a via in the strip', len(rows) == want, rows)


def the_plugin(td):
    print('5. the plugin')
    ok('the end of a RESULT line', from_result('J2=M.2 key B edge; J5 = PCIe x4 edge ;') == ({'J2': 'M.2 key B edge', 'J5': 'PCIe x4 edge'}, []), '')
    ok('... with what is none of it given back', from_result('J2;=x;J3=SODIMM edge') == ({'J3': 'SODIMM edge'}, ['J2', '=x']), from_result('J2;=x;J3=SODIMM edge'))
    ok('... and nothing of an empty one', from_result('') == from_result(None) == ({}, []), '')

    import types
    sys.modules.setdefault('wx', types.ModuleType('wx'))
    sys.path.insert(0, os.path.join(ROOT, 'kicad_routing_plugin'))
    from ai_plan import parse_plan_result, step_label
    steps, errors = parse_plan_result(json.dumps({'steps': [{'action': 'card_edges', 'parts': {'J1': WHY}}, {'action': 'card_edges'},
                                                            {'action': 'route', 'nets': ['*']}]}))
    ok('a plan records them in a step of its own, one that names no part is dropped',
       [s['action'] for s in steps] == ['card_edges', 'route'] and len(errors) == 1 and 'J1' in step_label(1, steps[0]), (steps, errors))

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
    import tool_records
    path = board(td, 'live')
    live, pcb = Open(path), edge.parse(path)
    pcb.live_records_provider = lambda: tool_records.live_namespace(live)
    with contextlib.redirect_stdout(io.StringIO()):
        save_card_edges('', {'J1': WHY}, live=live, pcb=pcb)
    ok('recorded on the open board, and read from it by an engine', set(recorded(pcb)) == {'J1'} and 'card_edges' in str(live.props), (recorded(pcb), live.props))


def by_its_name(td):
    print('6. told by its name')
    from card_edges import known
    from crystals_and_antennas import told
    from net_keepouts import derive_mating_keepouts

    def row(ref, name, y=17.0, n=8, paste=()):
        pads = ''.join(f'\t\t(pad "{i + 1}" smd rect\n\t\t\t(at {i * 1.5 - 5.25:g} 0)\n\t\t\t(size 1 4)\n\t\t\t(layers "F.Cu" "F.Mask"'
                       f'{" " + chr(34) + "F.Paste" + chr(34) if i in paste else ""})\n\t\t\t(net "R{i}")\n\t\t)\n' for i in range(n))
        return f'\t(footprint "{name}"\n\t\t(layer "F.Cu")\n\t\t(at 21 {y:g})\n' + edge._ref(ref) + '\t\t(attr smd)\n' + pads + '\t)\n'
    names = ('lib:PCB-Edge_SODIMM_144', 'cartridge_edge_72', 'GB-CardEdge', 'x:M.2-M+B-Keys', 'Socket_DC-SCM-2.1_2x84', 'MAKER_EDGE_60P', 'x:pcie_x1', 'SO-DIMM', 'Gold_NGFF')
    for i, (what, part, want) in enumerate([(n, row('J7', n), {'J7'}) for n in names] + [
            ('a header', row('J7', 'x:Header_SMT_40'), set()), ('called a knowledge base', row('J7', 'x:Knowledge_PCIB'), set()),
            ('paste on one pad', row('J7', names[0], paste=(3,)), set()), ('seven pads', row('J7', names[0], n=7), set()),
            ('5 mm from the edge', row('J7', names[0], y=12.0), set())]):
        path = board(td, f'n{i}', extra=part)
        pcb = edge.parse(path)
        got = known(pcb)
        ok(f'{what}: {"a card edge" if want else "none"}', set(got) == want, got)
    path = board(td, 'named', extra=row('J7', names[0]))
    pcb = edge.parse(path)
    held = {k['ref'] for k in derive_mating_keepouts(pcb)}
    ok('its fingers are held as those of one on record', held == {'J7'}, held)
    ok("the run's log says which part, why, and that nobody recorded it", any(
        'J7: its library calls it PCB-Edge_SODIMM_144' in line and 'nothing is recorded' in line for line in told(pcb)), told(pcb))
    with contextlib.redirect_stdout(io.StringIO()):
        save_card_edges(path, {'J1': WHY})
    ok('with a record it alone counts', set(known(edge.parse(path))) == {'J1'}, known(edge.parse(path)))


def main():
    with tempfile.TemporaryDirectory() as td:
        the_record(td)
        what_is_held(td)
        the_route(td)
        the_check(td)
        the_plugin(td)
        by_its_name(td)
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
