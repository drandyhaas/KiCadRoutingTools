#!/usr/bin/env python3
"""Every layer no plane takes is poured too (autoroute.other_layer_pours, pour_other_layers), and a pour on a plain
layer prices no track (plane_fragility).

1. other_layer_pours: the ground on the outer layers; a rail on an outer layer where two of its surface
   pads or more stand, not where one does; on an inner layer only a rail whose pours are in pieces, and no ground:
   ground_last names every inner layer that is no plane of the ground, the rails' own too; nothing without a
   ground or a plane. An outer layer the board came with a ground pour on: the pours there named again, to be kept, and
   the rails' patches with them. A reference gets none, whatever pour of it the board came with.
2. pour_other_layers: poured with those, a rail on an inner layer as a local pour (no sheet), and the rails' own layer
   open to signals from then on, the ground's closed as it was; nothing to pour, or no board from the pour: nothing
   changed.
2b. rails_in_pieces, which 2 reads off the board it pours on: a rail of two patches on its layer names the pads off its
   body; one patch, or two a via of the rail joins through another layer, or two one pad's reach finds ground of on two
   layers, are one body; a track across the one patch makes two of it; a pad with no pour in reach is off. The chain
   after a bus step, whose planes were poured before it, has no other word for it: its rails in pieces had the ground
   alone on every free inner layer.
3. The fragility field: on a run that closes or prices a layer, only the pours on such layers; on one that prices none,
   every pour.
4. join_pours, the inner layers' ground poured beneath all that is there, its copper as it is, then the strips laid on
   that board (pour_strips), the steps and grades answered by stand-ins: every layer
   but the ground's own open to them; kept where neither the open nets nor the violations grow; no strip laid, a worse
   board or a failed step: the board the ground was poured on, or the routed board as it was; no planes: not asked.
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
    expect(got == [('GND', 'F.Cu'), ('R', 'F.Cu'), ('GND', 'B.Cu'), ('A', 'B.Cu')],
           f'ground on the outer layers, a rail where two of its pads stand ({got})')
    expect(AP.ground_last(plan()) == [('GND', 'In2.Cu'), ('GND', 'In3.Cu'), ('GND', 'In4.Cu')]
           and AP.ground_last(plan(grounds=[])) == [] == AP.ground_last(plan(planes=[]))
           and AP.ground_last(plan(layers=['F.Cu', 'B.Cu'], planes=[['GND', 'B.Cu']])) == [],
           'at the end the ground on every inner layer but its own')
    got = AP.other_layer_pours(pcb, plan(rails_apart=['A'], rails_left=['T']))
    expect([p for p in got if p[1] in SIX[1:-1]] == [('A', 'In2.Cu'), ('A', 'In3.Cu')] and ('T', 'F.Cu') in got,
           f'inside, a rail cut off from its source; one left to tracks where its pads stand ({got})')
    expect(AP.other_layer_pours(pcb, plan(grounds=[])) == [] and AP.other_layer_pours(pcb, plan(planes=[])) == [],
           'no ground, or no plane: nothing')
    expect(AP.other_layer_pours(pcb, plan(planes=[], poured=plan()['planes'])) == AP.other_layer_pours(pcb, plan()),
           'a board that came poured (the chain after a bus step): its pours stand for the planes')
    came = plan()['planes'] + [['GND', 'F.Cu'], ['T', 'F.Cu']]
    got = [p for p in AP.other_layer_pours(pcb, plan(planes=came)) if p[1] == 'F.Cu']
    expect(got == [('GND', 'F.Cu'), ('T', 'F.Cu'), ('R', 'F.Cu')], f'a ground pour there already: kept, with a rail\'s patch on it ({got})')
    got = [p for p in AP.other_layer_pours(pcb, plan(planes=came + [['R', 'F.Cu']])) if p[1] == 'F.Cu']
    expect(got == [], f'...every rail with pads there poured already: the layer is left ({got})')
    b.part('R91', 20, 40, [(0, 0, 'R', None), (1, 0, 'GND', None)])     # (R's two resistors: a divider)
    b.part('R92', 24, 40, [(0, 0, 'R', None), (1, 0, 'A', None)])
    b.part('C93', 28, 40, [(0, 0, 'A', None), (1, 0, 'GND', None)])
    got = AP.other_layer_pours(b.parse(tmp), plan())
    expect('R' not in {n for n, _l in got} and ('A', 'B.Cu') in got, f'a reference: no patch ({got})')


def t_pour(tmp):
    print('2. poured, and the layers open')
    b = Board()
    row(b, 'R', [(20, 20), (24, 20)])
    b.zone('R', 'In4.Cu', box(18, 18, 21, 22))
    b.zone('R', 'In4.Cu', box(23, 18, 26, 22))
    b.parse(tmp)
    asked, said = [], []

    def pour(planes, tag, parent=None, keep_copper=False, beneath=(), keep_pours=False, local=()):
        asked.append((planes, tag, keep_copper, beneath, local) + ((True,) if keep_pours else ()))
        return None if tag == 'none' else tag
    ch = SimpleNamespace(cur=os.path.join(tmp, 'b.kicad_pcb'), decide=lambda tag, kept, why, **kw: said.append(why))
    a = plan()
    expect(AP.pour_other_layers(ch, a, pour, 'one') == 'one' and asked == [([tuple(p) for p in a['other_pours']], 'one', False, [], ['In2.Cu', 'In3.Cu'])],
           f"the nets and layers of 1 asked for, local pours inside ({asked})")
    expect(a['rails_apart'] == ['R'] and ['R', 'In2.Cu'] in a['other_pours'] and 'R 1' in said[0],
           f"the rail in two pieces there poured on the free inner layers too, and the plan says it ({a['rails_apart']}, {said})")
    got = AP.costs_all_poured(a, ['1.0', '-1.0', '1.0', '1.0', '-1.0', '1.0'])
    expect(got == ['1.0', '-1.0', '1.0', '1.0', '1.0', '1.0'], f"the rails' layer open, the ground's closed ({got})")
    got = AP.costs_all_poured(a, ['1.0', '3.0', '1.0', '1.0', '3.0', '1.0'])
    expect(got == ['1.0', '3.0', '1.0', '1.0', '1.0', '1.0'],
           f"after a bus step: the ground's at the price it has there, not closed again ({got})")
    came = plan(planes=plan()['planes'] + [['GND', 'F.Cu'], ['T', 'F.Cu']])
    AP.pour_other_layers(ch, came, pour, 'came')
    expect(asked[-1][3:] == ([], ['In2.Cu', 'In3.Cu'], True) and ('T', 'F.Cu') in asked[-1][0] and 'F.Cu: R;' in said[-1],
           f'an outer layer that came poured: its pours kept, the new ones above them ({asked[-1]}, {said[-1]})')
    b, n = plan(grounds=[]), len(asked)
    expect(AP.pour_other_layers(ch, b, pour, 'two') is None and len(asked) == n, 'nothing to pour: nothing asked')
    expect(AP.pour_other_layers(ch, plan(), pour, 'none') is None, 'no board from the pour: none')


def t_pieces(tmp):
    print('2b. which rails are in pieces')

    def off(zones, extra=(), rails=('R',)):
        b = Board()
        row(b, 'R', [(20, 20), (24, 20), (40, 20)])
        row(b, 'A', [(20, 60), (24, 60)])
        for net, layer, pts in zones:
            b.zone(net, layer, pts)
        b.zones += extra
        with contextlib.redirect_stdout(io.StringIO()):
            return AP.rails_in_pieces(b.parse(tmp), rails)
    left, right = box(18, 18, 26, 22), box(38, 18, 42, 22)
    two = [('R', 'In4.Cu', left), ('R', 'In4.Cu', right)]
    net = 1                                       # (R, the first net of the board)
    via = lambda x, y: f'(via (at {x} {y}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net {net}) (uuid "v{x}"))'  # noqa: E731
    cut = '(segment (start 22 17) (end 22 23) (width 0.2) (layer "In4.Cu") (net 2) (uuid "s1"))'
    expect(off(two) == {'R': 1}, f'two patches: the pad off the body ({off(two)})')
    expect(off([('R', 'In4.Cu', box(18, 18, 42, 22))]) == {}, 'one patch: one body')
    bridge = [('R', 'In2.Cu', box(24, 18, 40, 22))]
    expect(off(two + bridge, [via(25.5, 21.5), via(39, 21.5)]) == {}, 'two patches, vias of the rail joining each to a third: one body')
    expect(off(two + bridge) == {}, "...with no via yet, one pad's reach finding ground of both on two layers: one body")
    got = off([('R', 'In4.Cu', box(18, 18, 42, 22))], [cut])
    expect(got == {'R': 1}, f'a track of another net across the one patch: two ({got})')
    got = off([('R', 'In4.Cu', left), ('A', 'In4.Cu', box(18, 58, 26, 62))], rails=('R', 'A'))
    expect(got == {'R': 1}, f'a pad with no pour in reach is off; a whole rail is not named ({got})')
    expect(off(two, rails=('A',)) == {}, 'a rail not asked for, or not poured: not named')


def t_strips(tmp):
    print('4. the strips on the finished board')
    asked, ended = [], []

    def chain(strips=2, ok=True, g=None):
        ch = SimpleNamespace(cur='in', held=None)

        def run(kind, args, tag, hold=False):
            asked.append((kind, ch.cur, args))
            ch.held = {'summary': {'strips': strips}} if ok else None
            return ('out' if ok else None), None, None
        ch.run, ch.grade, ch.decide = run, lambda b: g, lambda *a_, **k_: None
        ch.end_step = lambda result=None, **kw: ended.append(kw)
        return ch
    was = {'open': 1, 'drc': 0}
    ch = chain(g={'open': 1, 'drc': 0})
    grounds = []

    def pour(planes, tag, parent=None, keep_copper=False, beneath=(), **kw):
        grounds.append((planes, keep_copper, beneath))
        return 'ground'
    last = [('GND', l) for l in ('In2.Cu', 'In3.Cu', 'In4.Cu')]
    got = AP.join_pours(ch, plan(), pour, ch, 'best', was)
    expect(got == (ch, 'out', {'open': 1, 'drc': 0}) and ch.cur == 'out' and asked[0][:2] == ('strips', 'ground')
           and grounds == [(last, True, [l for _n, l in last])]
           and asked[0][2][-5:] == ['F.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu'] and ended[-1]['kept'] is True,
           f'the inner ground beneath, then the strips on it, all but the ground\'s layer open, kept ({asked[0]}, {grounds})')
    for why, kw in (('a net more open', dict(g={'open': 2, 'drc': 0})), ('a violation more', dict(g={'open': 1, 'drc': 1})),
                    ('no strip laid', dict(strips=0, g=was)), ('the step failed', dict(ok=False))):
        ch = chain(**kw)
        expect(AP.join_pours(ch, plan(), pour, ch, 'best', was) == (ch, 'ground', was) and ch.cur == 'ground', f'{why}: the board with the ground')
        ch = chain(**kw)
        expect(AP.join_pours(ch, plan(), lambda *a_, **k_: None, ch, 'best', was) == (ch, 'best', was) and ch.cur == 'in',
               f'{why}, and no board from the pour: the routed board as it was')
    n = len(asked)
    expect(AP.join_pours(ch, plan(planes=[]), pour, ch, 'best', was)[1] == 'best' and AP.join_pours(ch, plan(), pour, ch, None, None)[1] is None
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
        for t in (t_which, t_pour, t_pieces, t_field, t_strips):
            t(tmp)
    print(f'\n{len(FAILS)} failure(s)' if FAILS else '\nPASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
