#!/usr/bin/env python3
"""Which layer each rail is poured on (rail_layers), by a price in vias' worth: joins and lanes.

1. propose, on a board with no array and few signals: two rails whose shortest trees cross go on two layers, one that
   crosses nothing stays on the rail layer; a rail that crosses only the dominant one stays (its sheet gives way).
2. The lanes' price: with the outer layers and the only free inner one full of signals over a rail's place, taking that
   place costs, and the crossing rails stay together where that costs more than their joins; where the signals run
   elsewhere it costs nothing.
3. price, on boards with the pours drawn: a rail in one piece pays nothing; one in two pieces the link between them (two
   vias and the gap), never more than its pads alone would; two pieces lying over one another on two layers with a pad
   on both are one body; a pad on no patch pays its way; an outline that is not the rail's body serves no pad.
4. ...as it will FILL: a neck between two vias to come, too narrow for the zone, joins nothing.
5. moves: a rail that pays more than its band would take is named, the dominant one never; one that pays nothing on a
   spare layer is tried back on the rail layer, and at one price the layering that takes less room is the better.
6. route_planes, a rail alone on a layer of local pours: its groups of pads are one pour.
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from test_poured_supplies import B as Parts                   # noqa: E402
import routing_defaults as D                                  # noqa: E402

SIX = ['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu']
V = D.VIA_COST * D.GRID_STEP
FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


class Board(Parts):
    """test_poured_supplies' board with pours drawn"""

    def __init__(self):
        super().__init__(inner=4)
        self.zones = []

    def zone(self, net, layer, pts, priority=1):
        xy = ' '.join(f'(xy {x} {y})' for x, y in pts)
        self.zones.append(f'(zone (net {self.net(net)}) (net_name "{net}") (layer "{layer}") (uuid "z{len(self.zones)}") '
                          f'(hatch edge 0.5) (priority {priority}) (connect_pads (clearance 0.1)) (min_thickness 0.2) '
                          f'(fill yes (thermal_gap 0.2) (thermal_bridge_width 0.2)) (polygon (pts {xy})))')

    def text(self):
        t = super().text()
        return t[:t.rindex(')')] + '\n' + '\n'.join(self.zones) + '\n)'


def row(b, net, points):
    for x, y in points:
        b.part(f'C{len(b.parts) + 1}', x, y, [(0, 0, net, None)])


def model(b, tmp, rails, background=None, census=None):
    from rail_layers import RailLayers
    pcb = b.parse(tmp)
    return pcb, RailLayers(pcb, census or {}, rails, background, 'In4.Cu', ['In3.Cu'], ['In1.Cu', 'In4.Cu'], 0.1, 0.1, 0.45)


def crossing():
    b = Board()
    row(b, 'A', [(20, 50), (30, 50), (40, 50)])
    row(b, 'R', [(30, 40), (31, 47), (30, 60)])
    row(b, 'FAR', [(80, 80), (85, 80), (90, 80)])
    return b


def t_propose(tmp):
    print('1. propose')
    _p, m = model(crossing(), tmp, ['A', 'R', 'FAR'])
    on = m.propose()
    expect(len({on['A'], on['R']}) == 2 and on['FAR'] == 'In4.Cu', f'two that cross on two layers, the third where it was ({on})')
    expect(m.cross['A', 'R'] == 1 and m.cross['A', 'FAR'] == 0, 'one crossing, none with the third')
    _p, m = model(crossing(), tmp, ['A', 'R', 'FAR'], background='A')
    expect(set(m.propose().values()) == {'In4.Cu'}, "a rail crossing only the dominant one's sheet stays beside it")


def t_lanes(tmp):
    print('2. the lanes')
    for x0, full in ((18, True), (60, False)):
        b = crossing()
        # (three layers' worth of tracks a fifth of a millimetre apart, and more: down past the rails, or beside them)
        for i in range(330):
            x = x0 + 24 * i / 330
            b.part(f'J{i}a', x, 5, [(0, 0, f'S{i}', None)], size=0.05)
            b.part(f'J{i}b', x, 95, [(0, 0, f'S{i}', None)], size=0.05)
        _p, m = model(b, tmp, ['A', 'R', 'FAR'])
        took = m.lanes([m.band['R']]) - m.lanes([])
        if full:
            expect(took > 2 * V and len(set(m.propose().values())) == 1,
                   f'a place the tracks fill costs {took / V:.1f} vias, more than the joins: one layer ({m.propose()})')
        else:
            expect(took < 1e-6 and m.propose()['A'] != m.propose()['R'], f'a place they do not cross costs nothing ({took:.2f})')


def box(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def t_price(tmp):
    print('3. the price of the joins')

    def pays(zones, points=((20, 50), (22, 50), (40, 50), (42, 50))):
        b = Board()
        row(b, 'A', points)
        for z in zones:
            b.zone(*z)
        pcb, m = model(b, tmp, ['A'])
        return m.price(pcb).nets['A']
    left, right = box(18, 48, 24, 52), box(38, 48, 44, 52)
    got = pays([('A', 'In4.Cu', box(18, 48, 44, 52))])
    expect(got[:3] == (0.0, 4, 4), f'one piece: nothing, every pad on it ({got})')
    got = pays([('A', 'In4.Cu', left), ('A', 'In4.Cu', right)])
    alone = 1.33 * (40 - 24 + 42 - 24)
    expect(abs(got[0] - min(2 * V + 1.33 * 14, alone)) < 0.5 and got[1] == 2,
           f'two pieces: the link, two vias and the gap ({got[0]:.1f} mm; its pads alone {alone:.1f}), two pads on the body')
    near = pays([('A', 'In4.Cu', box(18, 48, 24, 52)), ('A', 'In4.Cu', box(25, 48, 27, 52))], ((20, 50), (22, 50), (26, 50)))
    expect(abs(near[0] - 1.33 * 2.0) < 0.3, f'...or its pads alone where that is less ({near[0]:.1f} mm)')
    got = pays([('A', 'In4.Cu', box(18, 48, 30, 52)), ('A', 'In3.Cu', box(21, 48, 44, 52))])
    expect(got[0] == 0.0 and got[1] == 4, f'two layers, a pad on both: one body ({got})')
    got = pays([('A', 'In4.Cu', left)])
    expect(abs(got[0] - alone) < 0.5 and got[1] == 2, f'pads on no patch pay their ways ({got[0]:.1f} mm)')
    got = pays([('X', 'In4.Cu', box(24, 40, 38, 60), 5), ('A', 'In4.Cu', box(18, 48, 44, 52), 1)])
    expect(got[1] == 2 and got[0] > V, f"another's pour across it: cut in two, only one half its body ({got})")


def t_fill(tmp):
    print('4. as it will fill')
    for gap, whole in ((0.8, False), (3.0, True)):
        b = Board()
        row(b, 'A', [(20, 50), (22, 50), (30, 50), (32, 50)])
        b.zone('A', 'In4.Cu', box(18, 50 - gap / 2 - 0.2, 34, 50 + gap / 2 + 0.2))
        # (two pads of a poured ground across the middle: their vias to come leave GAP less a via and two clearances)
        row(b, 'GND', [(26, 50 - gap / 2), (26, 50 + gap / 2)])
        pcb, m = model(b, tmp, ['A'])
        got = m.price(pcb).nets['A']
        expect((got[1] == 4) == whole, f'vias {gap} mm apart: {"through" if whole else "cut"} ({got[1]} of 4 on the body)')


def t_moves(tmp):
    print('5. moves')
    b = crossing()
    b.zone('A', 'In4.Cu', box(18, 48, 42, 52), 1)
    b.zone('R', 'In4.Cu', box(28, 38, 33, 62), 5)
    b.zone('FAR', 'In4.Cu', box(78, 78, 92, 82), 1)
    pcb, m = model(b, tmp, ['A', 'R', 'FAR'])
    on = {n: 'In4.Cu' for n in 'A R FAR'.split()}
    expect(m.moves(on, m.price(pcb)) == [('A', 'In3.Cu')], f'the rail cut in two, to the spare layer ({m.moves(on, m.price(pcb))})')
    m.background = 'A'
    expect(m.moves(on, m.price(pcb)) == [], 'the dominant one never')
    b = crossing()
    b.zone('A', 'In4.Cu', box(18, 48, 42, 52), 1)
    b.zone('R', 'In4.Cu', box(28, 38, 33, 62), 5)
    b.zone('FAR', 'In3.Cu', box(78, 78, 92, 82), 1)
    pcb, m = model(b, tmp, ['A', 'R', 'FAR'], background='A')
    now = m.price(pcb)
    expect(('FAR', 'In4.Cu') in m.moves({'A': 'In4.Cu', 'R': 'In4.Cu', 'FAR': 'In3.Cu'}, now),
           'a rail that pays nothing on a spare layer is tried back on the rail layer')
    from rail_layers import Price
    less = Price(now.nets, now.lanes, now.taken - 10.0)
    expect(now.taken > 40 and less.beats(now) and not now.beats(less) and not now.beats(now),
           f'at one price the layering that takes less room is the better ({now.taken:.0f} mm2)')


def t_alone(tmp):
    print('6. a rail alone on a layer of local pours')
    from kicad_parser import parse_kicad_pcb
    from rail_layers import RailLayers
    b = Board()
    row(b, 'A', [(20, 20), (22, 20), (50, 20), (52, 20), (80, 60), (82, 60)])
    b.parse(tmp)
    out = os.path.join(tmp, 'out.kicad_pcb')
    r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route_planes.py'), os.path.join(tmp, 'b.kicad_pcb'), out,
                        '--nets', 'A', '--plane-layers', 'In3.Cu', '--local-layers', 'In3.Cu', '--clearance', '0.1'],
                       capture_output=True, text=True)
    expect(r.returncode == 0 and os.path.exists(out), f'poured ({r.returncode}: {r.stderr[-200:]})')
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(out)
    m = RailLayers(pcb, {}, ['A'], None, 'In4.Cu', ['In3.Cu'], ['In1.Cu', 'In4.Cu'], 0.1, 0.1, 0.45)
    got = m.price(pcb)
    area = sum(g.area for g, _c, _w in m._areas(pcb).values())
    expect(got.nets['A'][1:3] == (6, 6) and got.nets['A'][0] == 0.0, f'three groups far apart, one piece ({got.nets["A"]})')
    expect(area < 1500, f'...round its own pads, not the whole layer ({area:.0f} of 10000 mm2)')


def main():
    with tempfile.TemporaryDirectory(prefix='rail_layers_') as tmp:
        for t in (t_propose, t_lanes, t_price, t_fill, t_moves, t_alone):
            t(tmp)
    print(f'\n{len(FAILS)} failure(s)' if FAILS else '\nPASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
