#!/usr/bin/env python3
"""What a converter's nets and the hot pads are is asked in one place, and the record comes first (py_router/converters.py).

An agent that read the datasheets puts on record which net is a converter's switch node, which capacitor feeds it, which pad gets hot
(circuit_record). Every step that lays copper for them asks converters.nodes, .inputs and .hot_pads; the circuit, by pins, names and shapes,
is read only where nothing is on record.

1. nothing on record: what the circuit says, and the answer tells that it is not the record's;
2. on record: a node the circuit does not show (its chip calls the pin VOUT, as a regulator does) is one for every step: its short way is kept free,
   the chain names it, the patch is laid; the input is the capacitor on record, not the nearer one;
3. "none on this board": no step sees one, though the pin says SW;
4. "not known": as without a record;
5. the plan's legs (held_legs): the node's before the output's, pad to pad, as wide as the narrower end; none of a net not asked for;
6. hot pads: a pad on record gets its vias though no shape tells it; with "none" on record the exposed pad of a chip gets none.

    python3 tests/test_converters_by_record.py
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
import test_2063_thermal_array_same_net_pad_clearance as T                 # noqa: E402
from test_switch_patches import BUCK, buck, part, two                       # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + what + ('' if cond or not detail else f'  -- {detail}'))
    if not cond:
        FAILS.append(what)


def read(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def main():
    import autoroute
    import converters
    from circuit_record import save_circuit
    from net_keepouts import derive_converter_ways
    from switch_patches import patches
    td = tempfile.mkdtemp(prefix='converters_')
    try:
        n = [0]

        def board(record=None, **kw):
            n[0] += 1
            path = os.path.join(td, f'b{n[0]}.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(buck(more=part('J2', 'Connector:synth', 'synth', 3, 4, [('1', 'VIN', '', 0, 0, 1, 1)]) + kw.pop('more', ''), **kw))
            with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
                f.write('{"meta": {"version": 3}}')
            if record:
                with contextlib.redirect_stdout(io.StringIO()):
                    save_circuit(path, record, by='analyze-power-nets')
            return path, read(path)

        def seen(path, pcb):
            """what each step sees: (the reader's nodes, the ways kept free, the chain's nodes, the nets that got a patch)"""
            with contextlib.redirect_stdout(io.StringIO()):
                zones, _vias, _said = patches(pcb, path, 0.3)
                return ([x['net'] for x in converters.nodes(pcb)], [k['name'] for k in derive_converter_ways(pcb, 0.2)], autoroute.switch_node_nets(pcb)[0],
                        sorted({z.net_name for z in zones} & {'LX'}))
        ways = ['way from U1 to L1', 'way from C2 to U1', 'way from L1 to C3']
        all_, none = (['LX'], ways, ['LX'], ['LX']), ([], [], [], [])
        path, pcb = board()
        got = converters.nodes(pcb)
        ok('1. nothing on record: the circuit says it, and the answer tells so', seen(path, pcb) == all_ and got.recorded is False and got[0]['parts'] == ['L1', 'U1'], f'{seen(path, pcb)}')

        silent = [('5', 'LX', 'VOUT') if p[0] == '5' else p for p in BUCK]
        ok('2. (a pin called VOUT: the circuit does not show the node)', seen(*board(pins=silent)) == none, f'{seen(*board(pins=silent))}')
        near = two('C8', 'Capacitor_SMD:C_0402', '1u', 6.6, 8, 'VIN', 'GND', 0.5, -1.0)
        row = {'switch_node': [{'net': 'LX', 'chip': 'U1', 'coil': 'L1', 'why': 'pin 5 is the switch, figure 8'}],
               'input_loop': [{'chip': 'U1', 'pins': ['1'], 'cap': 'C2', 'why': 'the 10 uF at the input'}]}
        path, pcb = board(row, pins=silent, more=near)
        ok('2. on record it is one for every step', seen(path, pcb) == all_, f'{seen(path, pcb)}')
        got = converters.nodes(pcb), converters.inputs(pcb)
        ok('2. and the answer tells who said so', all(g.recorded and g.by == 'analyze-power-nets' for g in got), f'{[(g.recorded, g.by) for g in got]}')
        by_circuit = [i[4].component_ref for i in converters.inputs(board(more=near)[1])]
        ok('2. the capacitor on record, not the nearer one', by_circuit == ['C8'] and [i[4].component_ref for i in got[1]] == ['C2'], f'{by_circuit}')

        none_said = {'switch_node': {'none': 'the coil is a filter'}, 'input_loop': {'none': 'no converter'}}
        ok('3. "none on this board": no step sees one, though the pin says SW', seen(*board(none_said)) == none, f'{seen(*board(none_said))}')
        ok('4. "not known": as without a record', seen(*board({'switch_node': {'not known': 'no datasheet of U1'}})) == all_)

        _path, pcb = board()
        ids, config = {m.name: i for i, m in pcb.nets.items()}, SimpleNamespace(track_width=0.1)
        legs = converters.held_legs(pcb, config, list(ids.values()))
        got = [(pcb.nets[leg.net_id].name, sorted({p.component_ref for p in leg.ones}), sorted({p.component_ref for p in leg.others}), round(leg.width, 2)) for leg in legs]
        ok("5. the plan's legs: the node's first, as wide as the narrower end", got == [('LX', ['U1'], ['L1'], 0.7), ('VOUT', ['L1'], ['C3'], 0.8)], f'{got}')
        ok('5. none of a net not asked for', [pcb.nets[leg.net_id].name for leg in converters.held_legs(pcb, config, [ids['VOUT']])] == ['VOUT'])

        def vias(name, record):
            """the ground vias in the exposed pad of U1, and in the 1 mm pad of TP1"""
            src = T.stage(td, name, T.board('none'))
            if record:
                with contextlib.redirect_stdout(io.StringIO()):
                    save_circuit(src, record, by='analyze-power-nets')
            out = os.path.join(td, name + '_out.kicad_pcb')
            T.run_check([sys.executable, '-X', 'utf8', T.tool('route_planes.py'), src, out, '--nets', 'GND', '--plane-layers', 'B.Cu', '--via-size', T.VIA, '--via-drill', T.DRILL, '--grid-step', T.GRID],
                        accept=True)
            pcb = read(out)
            return tuple(sum(abs(v.x - x) <= h and abs(v.y - y) <= h for v in pcb.vias) for x, y, h in ((T.UX, T.UY, T.EP / 2), (104, 104, 0.5)))
        plain, told, no = vias('hot0', None), vias('hot1', {'hot_pad': [{'part': 'TP1', 'pad': '1', 'why': 'the shunt is soldered there'}]}), vias('hot2', {'hot_pad': {'none': 'it makes no heat'}})
        ok('6. the pad on record gets its vias, and only that', plain[0] >= 4 and plain[1] == 0 and told == (0, 1), f'{plain} {told}')
        ok('6. "none" on record: no vias under the exposed pad', no == (0, 0), f'{no}')
    finally:
        shutil.rmtree(td, ignore_errors=True)
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
