#!/usr/bin/env python3
"""Every layer no plane takes is poured too (autoroute.other_layer_pours, pour_other_layers), and a pour on a plain
layer prices no track (plane_fragility).

1. other_layer_pours: the ground on every layer but its own planes', the rails' own too; a rail on an outer layer where two of its surface
   pads or more stand, not where one does; on an inner layer only a rail with pads off its source's piece, or one left to
   tracks; nothing without a ground or a plane.
2. pour_other_layers: poured with those, on the rails' own layer beneath their pours, and the rails' own layer open to signals from then on, the ground's closed as
   it was; nothing to pour, or no board from the pour: nothing changed.
3. The fragility field: on a run that closes or prices a layer, only the pours on such layers; on one that prices none,
   every pour.
4. join_pours, the strips laid on the finished board (pour_strips), its step and grades answered by stand-ins: every layer
   but the ground's own open to them; kept where neither the open nets nor the violations grow; no strip laid, a worse
   board or a failed step: the routed board as it was; no planes: not asked.
"""
import contextlib
import io
import os
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute as AP                                        # noqa: E402
from test_rail_layers import Board, row, box                   # noqa: E402

FAILS = []
SIX = ['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu']


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def plan(**kw):
    return dict(dict(layers=SIX, layer_costs=[1.0, -1.0, 1.0, 1.0, -1.0, 1.0], grounds=['GND'], planes=[['GND', 'In1.Cu'], ['R', 'In4.Cu'], ['A', 'In4.Cu']]), **kw)


def t_which(tmp):
    print('1. which net on which layer')
    b = Board()
    row(b, 'R', [(20, 20), (24, 20)])
    row(b, 'A', [(40, 20)])
    b.part('C80', 44, 20, [(0, 0, 'A', None)], back=True)
    b.part('C81', 48, 20, [(0, 0, 'A', None)], back=True)
    row(b, 'T', [(60, 20), (64, 20)])
    pcb = b.parse(tmp)
    got = AP.other_layer_pours(pcb, plan())
    expect(got == [('GND', 'F.Cu'), ('R', 'F.Cu'), ('GND', 'In2.Cu'), ('GND', 'In3.Cu'), ('GND', 'In4.Cu'),
                   ('GND', 'B.Cu'), ('A', 'B.Cu')],
           f'ground on every layer but its own, a rail where two of its pads stand ({got})')
    got = AP.other_layer_pours(pcb, plan(rails_apart=['A'], rails_left=['T']))
    expect([n for n, l in got if l == 'In2.Cu'] == ['GND', 'A'] and ('T', 'F.Cu') in got,
           f'inside, a rail cut off from its source; one left to tracks where its pads stand ({got})')
    expect(AP.other_layer_pours(pcb, plan(grounds=[])) == [] and AP.other_layer_pours(pcb, plan(planes=[])) == [],
           'no ground, or no plane: nothing')
    expect(AP.other_layer_pours(pcb, plan(planes=[], poured=plan()['planes'])) == AP.other_layer_pours(pcb, plan()),
           'a board that came poured (the chain after a bus step): its pours stand for the planes')


def t_pour(tmp):
    print('2. poured, and the layers open')
    b = Board()
    row(b, 'R', [(20, 20), (24, 20)])
    b.parse(tmp)
    asked, said = [], []

    def pour(planes, tag, parent=None, seeds=(), keep_copper=False, beneath=()):
        asked.append((planes, tag, keep_copper, beneath))
        return None if tag == 'none' else tag
    ch = SimpleNamespace(cur=os.path.join(tmp, 'b.kicad_pcb'), decide=lambda tag, kept, why, **kw: said.append(why))
    a = plan()
    expect(AP.pour_other_layers(ch, a, pour, 'one') == 'one' and asked == [([tuple(p) for p in a['other_pours']], 'one', False, ['In4.Cu'])],
           f"the nets and layers of 1 asked for, beneath the pours of the rails' layer ({asked})")
    got = AP.costs_all_poured(a, ['1.0', '-1.0', '1.0', '1.0', '-1.0', '1.0'])
    expect(got == ['1.0', '-1.0', '1.0', '1.0', '1.0', '1.0'], f"the rails' layer open, the ground's closed ({got})")
    got = AP.costs_all_poured(a, ['1.0', '3.0', '1.0', '1.0', '3.0', '1.0'])
    expect(got == ['1.0', '3.0', '1.0', '1.0', '1.0', '1.0'],
           f"after a bus step: the ground's at the price it has there, not closed again ({got})")
    b, n = plan(grounds=[]), len(asked)
    expect(AP.pour_other_layers(ch, b, pour, 'two') is None and len(asked) == n, 'nothing to pour: nothing asked')
    expect(AP.pour_other_layers(ch, plan(), pour, 'none') is None, 'no board from the pour: none')


def t_strips(tmp):
    print('4. the strips on the finished board')
    asked, ended = [], []

    def chain(strips=2, ok=True, g=None):
        ch = SimpleNamespace(cur='in', held=None)

        def run(kind, args, tag, hold=False):
            asked.append((kind, ch.cur, args))
            ch.held = {'summary': {'strips': strips}} if ok else None
            return ('out' if ok else None), None, None
        ch.run, ch.grade = run, lambda b: g
        ch.end_step = lambda result=None, **kw: ended.append(kw)
        return ch
    was = {'open': 1, 'drc': 0}
    ch = chain(g={'open': 1, 'drc': 0})
    got = AP.join_pours(ch, plan(), ch, 'best', was)
    expect(got == (ch, 'out', {'open': 1, 'drc': 0}) and ch.cur == 'out' and asked[0][:2] == ('strips', 'best')
           and asked[0][2][-5:] == ['F.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu'] and ended[-1]['kept'] is True,
           f'run from the routed board, all but the ground\'s layer open, kept ({asked[0]})')
    for why, kw in (('a net more open', dict(g={'open': 2, 'drc': 0})), ('a violation more', dict(g={'open': 1, 'drc': 1})),
                    ('no strip laid', dict(strips=0, g=was)), ('the step failed', dict(ok=False))):
        ch = chain(**kw)
        expect(AP.join_pours(ch, plan(), ch, 'best', was) == (ch, 'best', was) and ch.cur == 'in', f'{why}: the routed board as it was')
    n = len(asked)
    expect(AP.join_pours(ch, plan(planes=[]), ch, 'best', was)[1] == 'best' and AP.join_pours(ch, plan(), ch, None, None)[1] is None
           and len(asked) == n, 'no planes, or no routed board: not asked')


def t_field(tmp):
    print('3. the fragility field')
    import plane_fragility as PF
    from routing_config import GridRouteConfig
    b = Board()
    row(b, 'GND', [(20, 20), (24, 20)])
    b.zone('GND', 'In1.Cu', box(10, 10, 40, 40))
    b.zone('GND', 'In2.Cu', box(10, 10, 40, 40))
    pcb = b.parse(tmp)
    pcb.source_path = None

    def layers(costs):
        with contextlib.redirect_stdout(io.StringIO()):
            rows = PF._compute_cells_and_states(pcb, GridRouteConfig(layers=SIX, grid_step=0.1, layer_costs=costs), False)[0]
        return {SIX[int(i)] for i in set(rows[:, 0].tolist())}
    expect(layers([1.0, -1.0, 1.0, 1.0, -1.0, 1.0]) == {'In1.Cu'}, 'a plain layer\'s pour is not priced beside a closed one\'s')
    expect(layers([1.0, 1.0, 3.0, 1.0, 1.0, 1.0]) == {'In2.Cu'}, 'nor beside a dearer one\'s')
    expect(layers([]) == {'In1.Cu', 'In2.Cu'}, 'a run that prices no layer: every pour')


def main():
    with tempfile.TemporaryDirectory(prefix='other_layers_') as tmp:
        for t in (t_which, t_pour, t_field, t_strips):
            t(tmp)
    print(f'\n{len(FAILS)} failure(s)' if FAILS else '\nPASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
