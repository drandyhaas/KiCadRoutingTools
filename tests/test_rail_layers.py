#!/usr/bin/env python3
"""Which layer each rail is poured on (rail_layers), by a price in vias' worth: joins and lanes.

1. propose, on a board with no array and few signals: two rails whose shortest trees cross go on two layers, one that
   crosses nothing stays on the rail layer; a rail that crosses only the dominant one stays (its sheet gives way).
2. The lanes' price: with the outer layers and the only free inner one full of signals over a rail's place, taking that
   place costs, and the crossing rails stay together where that costs more than their joins; where the signals run
   elsewhere it costs nothing.
2'. The walls' price: a long arm across a signal's way costs it two vias, a small block the way round where that is less;
   an arm from edge to edge has no way round, one that starts at the edge only the way round its end; a signal that ends
   under a patch pays one via, one wholly under it or beside it nothing; as many times as signals pass, each for the
   share of them the layer carries.
2''. A layer given over: where many signals pass several crossing rails and the other layers have room for them, the
   tracks leave the spare layer and no wall stands on it; where they need its room it stays theirs; the board is then
   priced for the whole layer's room and no wall.
3. price, on boards with the pours drawn: a rail in one piece pays nothing; one in two pieces the link between them (two
   vias and the gap), a pad alone only its track, and one track serves all that hangs on it; two pieces lying over one another on two layers with a pad
   on both are one body; an outline that is not the rail's body serves no pad.
3'. THE SOURCE: the body is the piece the regulator's output stands on, though another holds more pads; the join of a
   piece with chips on it is as wide as their tracks side by side, with the barrels that takes, one of capacitors alone a
   plain track, and so is one of a piece with a source of its own; a source on no patch has every piece hang on it.
3''. A rail with no pour pays for its tracks, wider the more hangs on them, and a via a group; a poured one for its taps.
4. ...as it will FILL: a neck between two vias to come, too narrow for the zone, joins nothing; nor does a neck of the
   outline that one via closes, while one it stands in with room beside it does.
5. moves: a rail that pays more than its band would take is named, the dominant one never; one that pays nothing on a
   spare layer is tried back on the rail layer, and at one price the layering that takes less room is the better; a rail
   whose pour costs the others more than its tracks would is named for the tracks, one of the plan's own never.
6. route_planes, a rail alone on a layer of local pours: its groups of pads are one pour.
7. rail_search.search, on a table of prices: the plan's own rails and the uncontested first, then the contested one at a
   time, kept where the whole gets cheaper; the moves after, asked again after each; no layering poured twice; the sheet
   giving way tried where a rail is cut off from its source, and kept where cheaper; None where the first cannot be poured.
8. rail_search, a run of it on a board of six layers: the rails that cross on two layers, and its pours in memory the
   ones the pour tool writes for the same layering.
9. route_planes --sheet-yields: a rail whose corridor would cut the sheet in two is left in two pieces by default, and is
   one piece, first laid, with the sheet yielding to it.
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


def t_walls(tmp):
    print("2'. the walls")
    import shapely

    def wall(shape, ways):
        b = Board()
        row(b, 'A', [(5, 5), (6, 5)])
        for i, (p, q) in enumerate(ways):
            b.part(f'J{i}a', *p, [(0, 0, f'S{i}', None)], size=0.05)
            b.part(f'J{i}b', *q, [(0, 0, f'S{i}', None)], size=0.05)
        _p, m = model(b, tmp, ['A'])
        pays, cut = m._walls(shapely.box(*shape))
        return sum(mm for _i, _j, mm in pays), len(cut)
    way = [((50, 20), (50, 80))]
    pays, cut = wall((20, 49, 80, 51), way)
    expect(abs(pays - 2 * V) < 0.2 and cut == 1, f'an arm across its way: two vias ({pays:.1f} mm, {cut} signal)')
    pays, _c = wall((49, 49, 51, 51), way)
    expect(abs(pays - 2.0) < 0.2, f'a small block: the way round it ({pays:.1f} mm)')
    pays, _c = wall((0.5, 49, 52, 51), way)
    expect(abs(pays - 4.0) < 0.2, f'an arm from one edge: round its free end ({pays:.1f} mm)')
    pays, _c = wall((0.5, 49, 99.5, 51), way)
    expect(abs(pays - 2 * V) < 0.2, f'...from edge to edge: none, two vias ({pays:.1f} mm)')
    pays, _c = wall((20, 45, 80, 85), way)
    expect(abs(pays - V) < 0.2, f'a signal that ends under it: one via ({pays:.1f} mm)')
    expect(wall((20, 10, 80, 90), way) == (0.0, 0) and wall((60, 40, 80, 60), way) == (0.0, 0), 'wholly under it, or beside it: nothing')
    pays, cut = wall((20, 49, 80, 51), [((50 + i, 20), (50 + i, 80)) for i in range(5)])
    expect(abs(pays - 10 * V) < 1.0 and cut == 5, f'five signals: five times that ({pays / V:.1f} vias, {cut} signals)')


def t_given(tmp):
    print("2''. a layer given over")
    for wide, given in ((60, True), (14, False)):
        b = Board()
        # (two pairs of rails that cross, long arms across every signal's way)
        for k, y in enumerate((40, 60)):
            row(b, f'A{k}', [(20, y), (50, y + 1), (80, y)])
            row(b, f'R{k}', [(48, y - 8), (52, y + 8)])
        for i in range(330):
            x = 50 - wide / 2 + wide * i / 330
            b.part(f'J{i}a', x, 5, [(0, 0, f'S{i}', None)], size=0.05)
            b.part(f'J{i}b', x, 95, [(0, 0, f'S{i}', None)], size=0.05)
        b.zone('R0', 'In3.Cu', box(46, 30, 54, 50))
        b.zone('A0', 'In4.Cu', box(18, 38, 82, 43))
        pcb, m = model(b, tmp, ['A0', 'R0', 'A1', 'R1'])
        on = {'A0': 'In4.Cu', 'R0': 'In3.Cu', 'A1': 'In4.Cu', 'R1': 'In3.Cu'}
        expect(m.whole(on) == (('In3.Cu',) if given else ()), f'signals over {wide} mm: {"left to the rails" if given else "kept by the tracks"} ({m.whole(on)})')
        if given:
            kept, gone = m.price(pcb.zones), m.price(pcb.zones, ('In3.Cu',))
            expect(kept.walls > V and kept.cut['In3.Cu'] and gone.walls == 0.0 and not gone.cut and gone.taken > kept.taken,
                   f'...priced for its whole room and no wall ({kept.said(V)} / {gone.said(V)})')
    expect(m.whole({n: 'In4.Cu' for n in on}) == (), 'a spare layer no rail stands on is not given over')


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
        return m.price(pcb.zones).nets['A']
    left, right = box(18, 48, 24, 52), box(38, 48, 44, 52)
    got = pays([('A', 'In4.Cu', box(18, 48, 44, 52))])
    expect(got[:3] == (0.0, 4, 4), f'one piece: nothing, every pad on it ({got})')
    got = pays([('A', 'In4.Cu', left), ('A', 'In4.Cu', right)])
    expect(abs(got[0] - (2 * V + 1.33 * 14)) < 0.5 and got[1] == 2,
           f'two pieces: the link, two vias and the gap ({got[0]:.1f} mm), two pads on the body')
    near = pays([('A', 'In4.Cu', box(18, 48, 24, 52)), ('A', 'In4.Cu', box(25, 48, 27, 52))], ((20, 50), (22, 50), (26, 50)))
    expect(abs(near[0] - 1.33 * 2.0) < 0.3, f'...a piece of one pad: the track from the pad alone ({near[0]:.1f} mm)')
    got = pays([('A', 'In4.Cu', box(18, 48, 30, 52)), ('A', 'In3.Cu', box(21, 48, 44, 52))])
    expect(got[0] == 0.0 and got[1] == 4, f'two layers, a pad on both: one body ({got})')
    got = pays([('A', 'In4.Cu', left)])
    expect(abs(got[0] - 1.33 * (40 - 24 + 2)) < 0.5 and got[1] == 2,
           f'two pads on no patch: one track serves both, on from the nearer ({got[0]:.1f} mm)')
    got = pays([('X', 'In4.Cu', box(24, 40, 38, 60), 5), ('A', 'In4.Cu', box(18, 48, 44, 52), 1)])
    expect(got[1] == 2 and got[0] > V, f"another's pour across it: cut in two, only one half its body ({got})")


def regulator(b, ref, net, x, y):
    """a small regulator: its output pin on NET at (x, y)"""
    b.part(ref, x, y, [(0, 0, net, 'VOUT'), (0, 1, 'VRAW', 'VIN'), (0, 2, 'GND', 'GND')])


def chip(b, ref, net, x, y, pins):
    b.part(ref, x, y, [(0.8 * k, 0, net, 'VDD') for k in range(pins)] + [(0, 2, 'GND', 'VSS')])


def t_source(tmp):
    print("3'. the source")
    left, right = box(18, 48, 24, 52), box(38, 48, 48, 52)

    def pays(pins, caps=0, second=False, zones=(left, right)):
        b = Board()
        regulator(b, 'U1', 'A', 20, 50)
        b.part('C90', 22, 50, [(0, 0, 'A', None), (0, 2, 'GND', None)])
        if pins:
            chip(b, 'U2', 'A', 39, 50, pins)
        row(b, 'A', [(45 + 0.5 * k, 51) for k in range(caps)])
        if second:
            regulator(b, 'U3', 'A', 47, 49)
        for z in zones:
            b.zone('A', 'In4.Cu', z)
        pcb, m = model(b, tmp, ['A'])
        return m.price(pcb.zones).nets['A'], m, m.price(pcb.zones)
    got, m, p = pays(8)
    lanes, barrels = m._wide('A', 8)
    expect(repr(m.sources['A']) == 'regulator U1' and got[1:3] == (2, 10), f"the body is the regulator's piece: 2 of 10 pads ({got})")
    expect(abs(lanes - (0.8 + 0.1) / 0.2) < 1e-6 and barrels == 3, f'eight pins ask eight tracks side by side ({lanes}, {barrels} barrels)')
    expect(abs(got[0] - (1.33 * 14 * lanes + 2 * V * barrels)) < 0.6 and p.apart == {'A'},
           f'...and the join pays for the ground of them and the barrels at each end ({got[0]:.1f} mm)')
    got, m, p = pays(0, caps=5)
    expect(abs(got[0] - (1.33 * 14 + 2 * V)) < 0.6 and not p.apart, f'capacitors alone: a plain track ({got[0]:.1f} mm)')
    got, m, p = pays(8, second=True)
    expect(got[1] == 9 and abs(got[0] - (1.33 * 14 + 2 * V)) < 0.6 and not p.apart,
           f'a piece with a source of its own: no current to bring ({got[0]:.1f} mm, body {got[1]})')
    got, m, p = pays(8, zones=(right,))
    expect(got[1] == 1 and got[0] > 1.33 * 14 * lanes and p.apart == {'A'}, f'a source on no patch: the piece hangs on it ({got})')
    print("3''. tracks and taps")
    b = Board()
    regulator(b, 'U1', 'A', 20, 50)
    chip(b, 'U2', 'A', 40, 50, 8)
    row(b, 'B', [(20, 20), (40, 20)])
    b.zone('B', 'In4.Cu', box(18, 18, 42, 22))
    pcb, m = model(b, tmp, ['A', 'B'])
    p = m.price(pcb.zones)
    # (20 mm at eight pins' width, then the row of them, a pin less each)
    want = 1.33 * (20 * (8 + 1) / 2 + 0.8 * sum((k + 1) / 2 for k in range(1, 8))) + 2 * V
    expect(abs(p.nets['A'][0] - want) < 1.0 and p.nets['A'][3] == 0 and p.tracks == p.nets['A'][0],
           f"no pour: the tracks, as wide as what hangs on them, and a via a group ({p.nets['A'][0]:.1f} of {want:.1f} mm)")
    expect(abs(p.taps - 2 * 0.7 * V) < 1e-6 and p.joins == 0.0, f'a pour: a tap for its pads ({p.taps:.1f} mm)')


def t_fill(tmp):
    print('4. as it will fill')
    for wide, whole in ((0.9, False), (1.2, True)):
        b = Board()
        row(b, 'A', [(20, 50), (22, 50), (30, 50), (32, 50)])
        b.zone('A', 'In4.Cu', [(18, 47), (24, 47), (24, 50 - wide / 2), (28, 50 - wide / 2), (28, 47), (34, 47), (34, 53),
                               (28, 53), (28, 50 + wide / 2), (24, 50 + wide / 2), (24, 53), (18, 53)])
        pcb, m = model(b, tmp, ['A'])
        got = m.price(pcb.zones).nets['A']
        expect((got[1] == 4) == whole, f'a neck {wide} mm wide: {"a via leaves it open" if whole else "one via closes it"} ({got[1]} of 4)')
    for gap, whole in ((0.8, False), (3.0, True)):
        b = Board()
        row(b, 'A', [(20, 50), (22, 50), (30, 50), (32, 50)])
        b.zone('A', 'In4.Cu', box(18, 50 - gap / 2 - 0.2, 34, 50 + gap / 2 + 0.2))
        # (two pads of a poured ground across the middle: their vias to come leave GAP less a via and two clearances)
        row(b, 'GND', [(26, 50 - gap / 2), (26, 50 + gap / 2)])
        pcb, m = model(b, tmp, ['A'])
        got = m.price(pcb.zones).nets['A']
        expect((got[1] == 4) == whole, f'vias {gap} mm apart: {"through" if whole else "cut"} ({got[1]} of 4 on the body)')


def t_moves(tmp):
    print('5. moves')
    b = crossing()
    b.zone('A', 'In4.Cu', box(18, 48, 42, 52), 1)
    b.zone('R', 'In4.Cu', box(28, 38, 33, 62), 5)
    b.zone('FAR', 'In4.Cu', box(78, 78, 92, 82), 1)
    pcb, m = model(b, tmp, ['A', 'R', 'FAR'])
    m.fixed |= {'A', 'R', 'FAR'}
    on = {n: 'In4.Cu' for n in 'A R FAR'.split()}
    expect(m.moves(on, m.price(pcb.zones)) == [('A', 'In3.Cu')], f'the rail cut in two, to the spare layer ({m.moves(on, m.price(pcb.zones))})')
    m.background = 'A'
    expect(m.moves(on, m.price(pcb.zones)) == [], 'the dominant one never')
    b = crossing()
    b.zone('A', 'In4.Cu', box(18, 48, 42, 52), 1)
    b.zone('R', 'In4.Cu', box(28, 38, 33, 62), 5)
    b.zone('FAR', 'In3.Cu', box(78, 78, 92, 82), 1)
    pcb, m = model(b, tmp, ['A', 'R', 'FAR'], background='A')
    now = m.price(pcb.zones)
    expect(('FAR', 'In4.Cu') in m.moves({'A': 'In4.Cu', 'R': 'In4.Cu', 'FAR': 'In3.Cu'}, now),
           'a rail that pays nothing on a spare layer is tried back on the rail layer')
    from rail_layers import Price
    less = Price(now.nets, now.lanes, now.walls, now.taken - 10.0, taps=now.taps)
    expect(now.taken > 40 and less.beats(now) and not now.beats(less) and not now.beats(now),
           f'at one price the layering that takes less room is the better ({now.taken:.0f} mm2)')


    # (a chip fed across a small rail's pour: the small one had better be tracks)
    b = Board()
    regulator(b, 'U1', 'A', 20, 50)
    chip(b, 'U2', 'A', 40, 50, 8)
    row(b, 'R', [(30, 49), (30, 51)])
    b.zone('A', 'In4.Cu', box(18, 47, 48, 53), 1)
    b.zone('R', 'In4.Cu', box(28, 40, 32, 60), 5)
    pcb, m = model(b, tmp, ['A', 'R'], background='A')
    on = {'A': 'In4.Cu', 'R': 'In4.Cu'}
    expect(('R', None) in m.moves(on, m.price(pcb.zones)), f"a pour that costs another its source, named for the tracks ({m.moves(on, m.price(pcb.zones))})")
    m.fixed |= {'R'}
    expect(('R', None) not in m.moves(on, m.price(pcb.zones)), "...one of the plan's own never")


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
    got = m.price(pcb.zones)
    area = sum(g.area for g, _c, _w in m._areas(pcb.zones).values())
    expect(got.nets['A'][1:3] == (6, 6) and got.nets['A'][0] == 0.0, f'three groups far apart, one piece ({got.nets["A"]})')
    expect(area < 1500, f'...round its own pads, not the whole layer ({area:.0f} of 10000 mm2)')


def t_search():
    print('7. the search')
    from types import SimpleNamespace
    from rail_layers import Price
    from rail_search import search

    def run(prices, moves=(), proposed='xx', contested='', cut=''):
        """PRICES {the rails' layers, '-' for tracks, and a '!' where the sheet yields: price}"""
        asked = []
        name = lambda on: ''.join(on[n] or '-' for n in 'AB')

        def pour(on, whole, yields):
            key = name(on) + ('!' if yields else '')
            asked.append(key)
            return prices.get(key) and key
        m = SimpleNamespace(rail_layer='x', worth=1.0, rails=['A', 'B'], fixed=set('AB') - set(contested), whole=lambda on: (),
                            propose=lambda: dict(zip('AB', proposed)), contested=lambda n: n in contested,
                            taps=lambda n: 0.0, tracks=lambda n: {'A': 1.0, 'B': 2.0}[n],
                            cut_off=lambda on, price: list(cut) if price is not None else [],
                            moves=lambda on, price: [mv for mv in moves if on[mv[0]] != mv[1]],
                            price=lambda zones, whole: Price({'A': (prices[zones], 1, 1, 1)}, 0.0))
        return search(m, pour), asked
    got, asked = run({'xx': 9.0, 'yx': 5.0, 'xy': 7.0, 'yy': 6.0}, [('B', 'y'), ('A', 'y'), ('B', 'x'), ('A', 'x')])
    expect(got['on'] == {'A': 'y', 'B': 'x'} and got['price'].total == 5.0, f"down to the cheapest, one rail at a time ({got['on']})")
    expect(sorted(asked) == ['xx', 'xy', 'yx', 'yy'] and got['tried'] == 4, f'each layering poured once ({asked})')
    got, asked = run({'xx': 5.0, 'yx': 9.0, 'xy': None}, [('B', 'y'), ('A', 'y')])
    expect(got['on'] == {'A': 'x', 'B': 'x'} and len(asked) == 3, 'a dearer one, and one that cannot be poured, not kept')
    expect(run({})[0] is None, 'the first cannot be poured: none')
    got, asked = run({'--': 9.0, '-x': 5.0, 'xx': 7.0}, contested='AB')
    expect(got['on'] == {'A': None, 'B': 'x'} and asked == ['--', '-x', 'xx'],
           f"the contested from none up, the dearest as tracks first, one that costs the whole more left to tracks ({got['on']}, {asked})")
    got, asked = run({'xx': 9.0, 'xx!': 6.0}, cut='A')
    expect(got['yields'] == ['A'] and got['price'].total == 6.0 and asked == ['xx', 'xx!'], f"cut off from its source: the sheet gives way ({got['yields']})")
    got, asked = run({'xx': 6.0, 'xx!': 9.0}, cut='A')
    expect(got['yields'] == [] and got['price'].total == 6.0, '...not where that is the dearer')


def t_run(tmp):
    print('8. a run of it')
    import json
    from kicad_parser import parse_kicad_pcb
    from shapely.geometry import Polygon
    b = Board()
    row(b, 'A', [(20, 50), (35, 50), (50, 50), (65, 50), (80, 50)])
    row(b, 'R', [(50, 20), (52, 35), (52, 65), (50, 80)])
    row(b, 'GND', [(10, 10), (90, 90)])
    b.parse(tmp)
    board = os.path.join(tmp, 'b.kicad_pcb')
    ask, answer = os.path.join(tmp, 'ask.json'), os.path.join(tmp, 'answer.json')
    with open(ask, 'w', encoding='utf-8') as f:
        json.dump(dict(census={}, rails=['A', 'R'], background=None, rail_layer='In4.Cu', spares=['In3.Cu'],
                       planes=['In1.Cu', 'In4.Cu'], grounds=[('GND', 'In1.Cu')], track=0.1, clearance=0.1, via=0.45,
                       drill=0.2, fixed=['A'], widths={'A': 0.3}, array_vias={}, arguments=['--clearance', '0.1']), f)
    r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'rail_search.py'), board, ask, answer],
                       capture_output=True, text=True)
    expect(r.returncode == 0 and os.path.exists(answer), f'answers ({r.returncode}: {r.stderr[-300:]})')
    with open(answer, encoding='utf-8') as f:
        got = json.load(f)
    expect(set(got['on'].values()) == {'In3.Cu', 'In4.Cu'} and got['price']['joins'] == 0.0 and got['price']['tracks'] == 0.0,
           f"two rails that cross, each whole on a layer of its own ({got['on']}, {got['price']})")
    # (the same layering as the pour tool writes it, and as the search poured it)
    out = os.path.join(tmp, 'out.kicad_pcb')
    local = [l for l in set(got['on'].values()) if l != 'In4.Cu' and l not in got['whole']]
    subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route_planes.py'), board, out, '--nets', 'GND', 'A', 'R',
                    '--plane-layers', 'In1.Cu', got['on']['A'], got['on']['R'], '--clearance', '0.1',
                    *(['--local-layers', *local] if local else [])], capture_output=True)
    with contextlib.redirect_stdout(io.StringIO()):
        import rail_search
        pours = rail_search.Pours(board, parse_kicad_pcb(board), ['A', 'R'], [('GND', 'In1.Cu')], 'In4.Cu', ['--clearance', '0.1'])
        mine = pours.pour(got['on'], tuple(got['whole']))
        written = parse_kicad_pcb(out).zones

    def area(zones):
        s = {}
        for z in zones:
            s.setdefault((z.net_name, z.layer), []).append(Polygon(z.polygon))
        return s
    a, w = area(mine), area(written)
    expect(set(a) == set(w) and all(len(a[k]) == len(w[k]) and sum(p.area for p in a[k]) > 1
                                    and abs(sum(p.area for p in a[k]) - sum(p.area for p in w[k])) < 0.01 for k in a),
           f'its pours are the ones the pour tool writes ({ {k[0] + " " + k[1]: round(sum(p.area for p in v)) for k, v in a.items()} })')


def t_yields(tmp):
    print('9. the sheet gives way')
    from kicad_parser import parse_kicad_pcb
    from rail_layers import RailLayers
    b = Board()
    # (the sheet's pads in two halves; a rail from edge to edge between them, its regulator at one end, a chip at the other)
    row(b, 'S', [(x, y) for x in (10, 30, 50, 70, 90) for y in (10, 25, 75, 90)])
    regulator(b, 'U1', 'A', 1, 50)
    chip(b, 'U2', 'A', 92.4, 50, 9)
    b.parse(tmp)
    held = {}
    for flag in ((), ('--sheet-yields', 'A')):
        out = os.path.join(tmp, 'yields.kicad_pcb')
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route_planes.py'), os.path.join(tmp, 'b.kicad_pcb'), out,
                            '--nets', 'S', 'A', '--plane-layers', 'In4.Cu', 'In4.Cu', '--clearance', '0.1', *flag], capture_output=True, text=True)
        expect(r.returncode == 0 and os.path.exists(out), f'poured ({r.returncode}: {r.stderr[-200:]})')
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(out)
        m = RailLayers(pcb, {}, ['S', 'A'], 'S', 'In4.Cu', [], ['In1.Cu', 'In4.Cu'], 0.1, 0.1, 0.45)
        held[bool(flag)] = m.price(pcb.zones).nets
    expect(held[False]['A'][1] == 1 and held[False]['S'][1] == 20, f"by default the sheet is whole and the rail's chip apart from its source ({held[False]})")
    expect(held[True]['A'][1] == 10 and held[True]['A'][0] == 0.0 and held[True]['S'][1] < 20, f'...yielding, the rail is one piece ({held[True]})')


def main():
    with tempfile.TemporaryDirectory(prefix='rail_layers_') as tmp:
        for t in (t_propose, t_lanes, t_walls, t_given, t_price, t_source, t_fill, t_moves, t_alone, t_yields):
            t(tmp)
        t_search()
        t_run(tmp)
    print(f'\n{len(FAILS)} failure(s)' if FAILS else '\nPASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
