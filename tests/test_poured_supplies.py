#!/usr/bin/env python3
"""Which supplies the planes step pours (poured_supplies): by pads and stack, no reference, no net its own layer joins.

1. pour_bar: 17 pads on 4 layers, 10 on 6, 6 on 8; a stack between two takes the shallower one's, a deeper one the
   last; none on a board with no inner layer.
2. On a synthetic board: a supply (list_nets.net_roles, test_net_roles.py) with a capacitor to ground and as many pads as
   the stack asks is poured -- at the bar, not one pad short of it, whatever the net is called; one with no capacitor to
   ground is not, nor a net with one that is no supply (a reset's nine pads on eight layers); a ground never; a net SKIP
   names (poured already) not.
3. References, never by the net's name: fed by a divider (a resistor to ground, one to a supply) is one, not with an
   inductor on it (a regulator's output with its feedback divider and coil is a supply) nor with a resistor to a third
   net (a supply with a bleed resistor and pull-ups); half its chip pins reference pins by function is one; a net CALLED
   a reference with neither is not. With no pin function in the file the plan says whose reading rests on the resistors
   alone.
4. FlatGroups: pads in a clear row are one group; another net's pad between them splits it; pads on the two outer
   layers are not joined; pads further apart than a track is worth against a via are not. One or two groups: left to
   tracks and said so, three poured.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import list_nets                                              # noqa: E402
import poured_supplies as PS                                  # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


class B:
    """a board text of two-pad parts and chips, each pad named with its net and pin function"""

    def __init__(self, inner=2):
        self.nets, self.parts, self.inner = {}, [], inner

    def net(self, name):
        return self.nets.setdefault(name, len(self.nets) + 1)

    def part(self, ref, x, y, pads, back=False, size=0.4):
        """PADS: [(dx, dy, net, pin function or None[, pin type])]"""
        layer = 'B' if back else 'F'
        rows = [f'(footprint "t:p" (layer "{layer}.Cu") (uuid "{ref}") (at {x} {y}) (property "Reference" "{ref}" (at 0 0 0) '
                f'(layer "{layer}.SilkS") (uuid "{ref}-r"))']
        for i, (dx, dy, net, fn, *typ) in enumerate(pads, 1):
            f_ = (f' (pinfunction "{fn}")' if fn else '') + ''.join(f' (pintype "{t}")' for t in typ)
            rows.append(f'(pad "{i}" smd rect (at {dx} {dy}) (size {size} {size}) (layers "{layer}.Cu") '
                        f'(net {self.net(net)} "{net}"){f_} (uuid "{ref}-{i}"))')
        self.parts.append('\n'.join(rows) + ')')

    def text(self):
        layers = ''.join(f'\n    ({i} "{n}" signal)' for i, n in
                         [(0, 'F.Cu')] + [(i, f'In{i}.Cu') for i in range(1, self.inner + 1)] + [(31, 'B.Cu')])
        nets = ''.join(f'(net {i} "{n}")\n' for n, i in self.nets.items())
        edge = '(gr_rect (start 0 0) (end 100 100) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") (uuid "e"))'
        return (f'(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")\n  (layers{layers}'
                f'\n    (44 "Edge.Cuts" user)\n  )\n(net 0 "")\n{nets}' + '\n'.join(self.parts) + f'\n{edge})')

    def parse(self, tmp):
        from kicad_parser import parse_kicad_pcb
        path = os.path.join(tmp, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(self.text())
        with contextlib.redirect_stdout(io.StringIO()):
            return parse_kicad_pcb(path)


def _loads(b, net, n, x0, y0, cap=True, fn=None):
    """N pads of NET, ten millimetres apart (no two in one flat group): chips' pins, the last a capacitor to ground"""
    for i in range(n - (1 if cap else 0)):
        x, y = x0 + 10 * (i % 9), y0 + 10 * (i // 9)
        b.part(f'U{len(b.parts) + 1}', x, y, [(0, 0, net, fn), (1.2, 0, f'S{len(b.parts)}a', 'IO'), (2.4, 0, f'S{len(b.parts)}b', 'IO')])
    if cap:
        i = n - 1
        b.part(f'C{len(b.parts) + 1}', x0 + 10 * (i % 9), y0 + 10 * (i // 9), [(0, 0, net, None), (1, 0, 'GND', None)])


def t_bar():
    print('1. the bar')
    got = [PS.pour_bar(n) for n in (1, 2, 4, 5, 6, 7, 8, 10, 12)]
    expect(got == [None, None, 17, 17, 10, 10, 6, 6, 6], f'by layers ({got})')


def t_supply(tmp):
    print('2. which nets')
    b = B(inner=4)
    _loads(b, 'RAIL', 10, 3, 3)
    _loads(b, 'SHORT', 9, 3, 23, fn='VDD')
    _loads(b, 'BUTTON', 9, 3, 33)
    _loads(b, 'DATA', 12, 3, 43, cap=False)
    _loads(b, 'N17', 11, 3, 63, fn='VDD')
    _loads(b, 'GND', 12, 5, 83, cap=False)
    pcb = b.parse(tmp)
    got, said = PS.poured_supplies(pcb, 6, 0.1, 0.1)
    expect(got == ['N17', 'RAIL'], f'at the bar with a capacitor to ground, the largest first, whatever its name ({got})')
    expect(said['bar'] == 10 and PS.poured_supplies(pcb, 6, 0.1, 0.1, skip={'N17'})[0] == ['RAIL'], 'a net poured already is skipped')
    expect(PS.poured_supplies(pcb, 4, 0.1, 0.1)[0] == [], 'on 4 layers neither has the pads')
    b.inner = 6
    expect(PS.poured_supplies(b.parse(tmp), 8, 0.1, 0.1)[0] == ['N17', 'RAIL', 'SHORT'],
           'on 8 the third has, not the net of as many pads with a capacitor and nothing else of a supply')
    expect(PS.poured_supplies(pcb, 2, 0.1, 0.1) == ([], dict(bar=None, references={}, flat={}, unread=[])), 'none on 2')
    expect(said['unread'] == ['RAIL'], f"the one whose chips carry no pin function is named ({said['unread']})")


def t_reference(tmp):
    print('3. references')
    b = B(inner=4)
    _loads(b, 'RAIL', 10, 3, 3)
    _loads(b, 'HALF', 10, 3, 23)
    b.part('R1', 3, 38, [(0, 0, 'HALF', None), (1, 0, 'GND', None)])
    b.part('R2', 8, 38, [(0, 0, 'HALF', None), (1, 0, 'RAIL', None)])
    _loads(b, 'OUT', 10, 3, 43)
    b.part('R3', 13, 38, [(0, 0, 'OUT', None), (1, 0, 'GND', None)])
    b.part('R4', 18, 38, [(0, 0, 'OUT', None), (1, 0, 'RAIL', None)])
    b.part('L1', 23, 38, [(0, 0, 'OUT', None), (1, 0, 'SW', None)])
    _loads(b, 'BLED', 10, 3, 53)
    b.part('R5', 28, 38, [(0, 0, 'BLED', None), (1, 0, 'GND', None)])
    b.part('R6', 33, 38, [(0, 0, 'BLED', None), (1, 0, 'RAIL', None)])
    b.part('R7', 43, 38, [(0, 0, 'BLED', None), (1, 0, 'DATA', None)])
    _loads(b, 'PINS', 10, 3, 63, fn='DRAM_VREF_CA')
    _loads(b, 'VREF_BY_NAME', 10, 3, 83, fn='VDD')
    got, said = PS.poured_supplies(b.parse(tmp), 6, 0.1, 0.1)
    expect(said['references'] == {'HALF': 'fed by a divider', 'PINS': 'its chip pins are reference pins'},
           f"a divider's net and one on reference pins ({said['references']})")
    expect('OUT' in got, 'not one with an inductor on it')
    expect('BLED' in got, 'not one with a resistor to a third net, which it feeds')
    expect('VREF_BY_NAME' in got, "not one for the net's own name")
    text = '\n'.join(PS.supplies_lines(got, said))
    expect('references, left to tracks: HALF' in text and 'no pin function in the file' in text, 'the plan says both')
    for fn, want in (('VREFDQ', True), ('REFOUT', True), ('AREF', True), ('DDR_VREF0_502', True), ('PREF', False), ('VDD', False)):
        expect(bool(list_nets._REF_FN.search(fn)) == want, f"pin function {fn}: {'a reference' if want else 'none'}")


def t_groups(tmp):
    print('4. flat groups')

    def count(place):
        b = B()
        place(b)
        pcb = b.parse(tmp)
        return PS.FlatGroups(pcb, 0.1, 0.1).count(next(n for n in pcb.nets.values() if n.name == 'A'))
    row = lambda b: [b.part(f'C{i}', 10 + 2 * i, 10, [(0, 0, 'A', None), (0, 1, 'GND', None)]) for i in range(4)]
    expect(count(row) == 1, 'pads in a clear row: one')
    expect(count(lambda b: (row(b), b.part('U9', 13, 10, [(0, 0, 'X', None)]))) == 2, "another net's pad between two: two")
    expect(count(lambda b: (b.part('C1', 10, 10, [(0, 0, 'A', None)]), b.part('C2', 12, 10, [(0, 0, 'A', None)], back=True))) == 2,
           'one on each outer layer: two')
    import routing_defaults as D
    far = D.VIA_COST * D.GRID_STEP
    for d, want in ((far - 0.1, 1), (far + 0.1, 2)):
        expect(count(lambda b: (b.part('C1', 10, 10, [(0, 0, 'A', None)]), b.part('C2', 10 + d, 10, [(0, 0, 'A', None)]))) == want,
               f"{d:.1f} mm apart, a via worth {far:g}: {want}")
    for spots, want in ((2, False), (3, True)):
        b = B(inner=4)
        for i in range(12):
            b.part(f'C{i + 1}', 5 + 30 * (i % spots) + 1.5 * (i // spots), 10, [(0, 0, 'A', None), (0, 1, 'GND', None)])
        got, said = PS.poured_supplies(b.parse(tmp), 6, 0.1, 0.1)
        expect((got == ['A']) == want and (said['flat'] == {}) == want, f"{spots} groups: {'poured' if want else 'left to tracks'} ({got}, {said['flat']})")


def main():
    with tempfile.TemporaryDirectory(prefix='poured_supplies_') as tmp:
        t_bar()
        t_supply(tmp)
        t_reference(tmp)
        t_groups(tmp)
    print(f'\n{len(FAILS)} failure(s)' if FAILS else '\nPASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
