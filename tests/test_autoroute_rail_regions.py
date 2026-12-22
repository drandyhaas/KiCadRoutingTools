#!/usr/bin/env python3
"""autoroute's plane plan pours a rail two ball arrays share as a REGION of the rail layer, beside the layer's dominant
rail (autoroute.shared_rails), and every other supply the board is to pour (poured_supplies, whose rule
test_poured_supplies.py holds) too, on that layer or a spare inner one, where the whole costs least (spread_pours).

1. shared_rails on stub boards: a rail with balls on two ball arrays, SHARED_RAIL_BALLS of them in all, is a region
   -- at the bar, not one ball short of it; a reference net (two balls on each array), a rail on one array however
   many balls it has there, and a rail whose pads stand on parts that are not ball arrays are not.
3. spare_pour_layers: no inner layer to give on a stack whose planes take them all; every free inner layer but one
   otherwise, the one kept for signals the last in order (a free layer beside another free one goes first).
4. spread_pours, its pours and rail_layers' model answered by stand-ins (test_rail_layers.py holds the model): the
   layering proposed is poured, a spare layer it uses named a local layer and the layer costs as they were; a rail
   moved is kept only where the whole price falls, the moves asked again from there, no layering poured twice; the
   plan's planes, regions, plane and power nets follow the one kept, the grounds and the dominant rail where the plan
   put them, a region of the plan's moved with the rest; no pour coming out leaves the plan's own; on a stack with no
   spare layer only the rail layer is offered; with no supply nothing is asked.
6. analyze on synthetic boards with one ball array: a supply of ten pads and more -- a capacitor to ground, no name that
   reads as one -- is no plane of analyze's; on 6 layers it is a supply to pour, on 4, which ask 17, it is not.
7. analyze on every bus fixture (boards with ball arrays and a memory bus between two of them, their planes already
   poured): each region planned is a rail other than the grounds and the dominant rail, with balls on two ball arrays
   and SHARED_RAIL_BALLS of them, on the dominant rail's layer, a planned plane, a plane net and a power net; each
   supply to pour has the pads its stack asks and is no plane of analyze's; the board's own plane-sized pours stay
   kept as drawn (a region asks for no board-sized pour); --finish reads the pours and plans none. At least one
   fixture plans a region: the witness that the rule reaches a real board.
8. kept_pours: a region's local fill is the region as drawn; a plane's local fill still redraws them all.
"""
import collections
import contextlib
import gzip
import io
import json
import os
import shutil
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute as AP                                        # noqa: E402
from run_utils import evidence                               # noqa: E402
from synth import RoutingBoard                               # noqa: E402

FIXTURES = os.path.join(ROOT, 'tests', 'fixtures', 'bus_boards')
FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def _board(nets):
    """a stub board: {net name: [(ref, pads on it)]}"""
    out = {}
    for i, (name, on) in enumerate(nets.items(), 1):
        pads = [SimpleNamespace(component_ref=ref) for ref, k in on for _ in range(k)]
        out[i] = SimpleNamespace(name=name, pads=pads)
    return SimpleNamespace(nets=out)


class Board(RoutingBoard):
    """RoutingBoard with parts of several pads, a ball grid, and pours drawn; up to six inner layers"""
    _IDS = dict(RoutingBoard._IDS, **{'In%d.Cu' % i: i for i in range(1, 7)})

    def part(self, ref, x, y, pads, size=0.5):
        """PADS: [(number, dx, dy, net)]"""
        body = '\n    '.join('(pad "%s" smd circle (at %s %s) (size %s %s) (layers "F.Cu" "F.Mask") '
                             '(net %d "%s") (uuid "%s"))' % (num, dx, dy, size, size, self.net(net), net, self._uid())
                             for num, dx, dy, net in pads)
        self.items.append(
            '  (footprint "synth:Part" (layer "F.Cu") (uuid "%s") (at %s %s)\n'
            '    (property "Reference" "%s" (at 0 -2 0) (layer "F.SilkS") (uuid "%s")\n'
            '      (effects (font (size 0.5 0.5) (thickness 0.1))))\n    %s\n  )'
            % (self._uid(), x, y, ref, self._uid(), body))

    def grid(self, ref, x0, y0, rows, pitch=0.8):
        """a ball array: ROWS, a list of rows of net names"""
        self.part(ref, x0, y0, [('%s%d' % (chr(65 + r), c + 1), c * pitch, r * pitch, net)
                                for r, row in enumerate(rows) for c, net in enumerate(row)], size=0.4)

    def zone(self, net, layer, pts, priority=0):
        self.items.append(
            '  (zone (net %d) (net_name "%s") (layer "%s") (uuid "%s") (priority %d) (hatch edge 0.5)\n'
            '    (connect_pads (clearance 0.2)) (min_thickness 0.2) (filled_areas_thickness no)\n'
            '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
            '    (polygon (pts %s)))'
            % (self.net(net), net, layer, self._uid(), priority, ' '.join('(xy %s %s)' % p for p in pts)))

    def no_pour(self, layer, pts):
        self.items.append(
            '  (zone (net 0) (net_name "") (layer "%s") (uuid "%s") (hatch edge 0.5)\n'
            '    (connect_pads (clearance 0)) (min_thickness 0.25) (filled_areas_thickness no)\n'
            '    (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour not_allowed) '
            '(footprints allowed))\n'
            '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
            '    (polygon (pts %s)))' % (layer, self._uid(), ' '.join('(xy %s %s)' % p for p in pts)))


def _write(b, path):
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    return evidence(path)


def _parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def _census():
    return {'U1': ('bga', 0.8, ''), 'U2': ('bga', 0.8, ''), 'U3': ('qfn', 0.5, ''),
            'C1': (None, None, ''), 'J1': (None, None, '')}


def test_shared_rails():
    print("shared_rails")
    pcb = _board({
        'MEM': [('U1', 6), ('U2', 18), ('C1', 20)],      # the supply of both arrays
        'REF': [('U1', 2), ('U2', 2), ('C1', 7)],        # a reference: two balls each
        'CORE': [('U1', 30), ('C1', 30)],                # one array's own rail
        'IO': [('U3', 12), ('J1', 12)],                  # no ball array at all
        'BAR': [('U1', 2), ('U2', 3), ('C1', 4)],        # on both, at the bar: one more than a reference
        'FEW': [('U1', 1), ('U2', 3), ('C1', 4)],        # on both, one ball short of it
    })
    rails = [(n.name, len(n.pads)) for n in pcb.nets.values()]
    got = AP.shared_rails(pcb, rails, _census())
    bar = getattr(AP, 'SHARED_RAIL_BALLS', None)
    expect(bar == 5, f"the bar: 5 balls on the arrays in all, one more than a reference's four ({bar})")
    expect(got == ['MEM', 'BAR'], f"only the rails with {bar}+ balls on two ball arrays ({got})")
    expect(AP.shared_rails(pcb, [r for r in rails if r[0] not in ('MEM', 'BAR')], _census()) == [],
           "none when no rail stands on two ball arrays")


def test_spare_layers():
    print("spare_pour_layers")
    for n in (4, 5):
        got = AP.spare_pour_layers(n, AP.plane_layers(n))
        expect(got == [], f"{n} layers: the planes take every inner layer to give ({got})")
    for n in (6, 8, 10, 12):
        at = AP.plane_layers(n)
        free = [i for i in range(1, n - 1) if i not in at]
        got = AP.spare_pour_layers(n, at)
        kept = sorted(set(free) - set(got))
        expect(len(got) == len(free) - 1 and set(got) < set(free) and len(kept) == 1,
               f"{n} layers: every free inner layer but one given ({got} of {free}; {kept} kept for signals)")
        lone = [i for i in free if i - 1 not in free and i + 1 not in free]
        expect(not lone or kept[0] in lone, f"...the one kept a free layer with none free beside it ({kept}, {lone})")


def _spread_case(tmp, layers, prices, proposed, moves=(), supplies=('A', 'B'), fails=False, regions=()):
    """spread_pours with the plan's planes G (ground), R (the dominant rail) and REGIONS of its layer, the model answered
    by a table: PROPOSED ({rail: layer}, the rest on the rail layer), MOVES asked in turn, PRICES {the rails off the
    rail layer, as 'A:In3.Cu ...': the price}; FAILS: no pour comes out. -> (the board it returns, the plan a, the pours
    asked with their local layers, the decisions, the rail layer, what the model was built with)"""
    import rail_layers
    b = Board(w=30, h=30, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    b.part('U1', 10, 10, [(str(i), i, 0, n) for i, n in enumerate(['R', 'A', 'B', 'M', 'G'])])
    board = _write(b, os.path.join(tmp, 'spread.kicad_pcb'))
    at = AP.plane_layers(len(layers))
    rail = layers[at[1]]
    a = dict(layers=list(layers), kept_pours=False, layer_costs=[-1.0 if i in at else 1.0 for i in range(len(layers))],
             planes=[('G', layers[at[0]]), ('R', rail)] + [('G', layers[i]) for i in at[2:]] + [(n, rail) for n in regions],
             regions=[(n, rail) for n in regions], plane_nets=['G', 'R', *regions], power_nets=['G', 'R', *regions],
             grounds=['G'], supplies=list(supplies), supplies_said=dict(bar=10), track=0.1, clearance=0.1, via=0.45, fine_via=0.3, parts=[('U1', 'bga', 0.5)])
    asked, decided, built = [], [], {}

    def pour(planes, tag, parent=None, seeds=(), keep_copper=False):
        asked.append((list(planes), list(a.get('local_layers') or ())))
        if fails:
            return None
        got = os.path.join(tmp, tag + '.kicad_pcb')
        shutil.copyfile(board, got)
        return got

    class Model:
        worth = 1.0

        def __init__(self, pcb, census, rails, background, rail_layer, spares, planes, *sizes):
            *sizes, _array_vias = sizes
            built.update(rails=list(rails), background=background, rail=rail_layer, spares=list(spares),
                         planes=list(planes), sizes=tuple(sizes))
            self.rails = list(rails)

        def propose(self):
            return {n: proposed.get(n, rail) for n in self.rails}

        def moves(self, on, price):
            return [(n, l) for n, l in moves if on[n] != l]

        def price(self, pcb):
            key = ' '.join(f'{n}:{l}' for n, l in sorted(asked[-1][0]) if l != rail and n != 'G')
            return rail_layers.Price({n: (prices[key], 1, 1, 1) for n in self.rails[:1]}, 0.0)
    ch = SimpleNamespace(cur=board, decide=lambda tag, kept, why, **kw: decided.append(dict(kw, tag=tag, kept=kept,
                                                                                           why=why)))
    real, rail_layers.RailLayers = rail_layers.RailLayers, Model
    try:
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            out = AP.spread_pours(ch, a, 'start', pour)
    finally:
        rail_layers.RailLayers = real
    return out, a, asked, decided, rail, built


def test_spread(tmp):
    print("spread_pours")
    six = ('F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu')
    s = six[AP.spare_pour_layers(6, AP.plane_layers(6))[0]]

    # 1. the layering proposed, nothing better
    out, a, asked, decided, rail, built = _spread_case(tmp, six, {f'A:{s}': 5.0, f'A:{s} B:{s}': 9.0}, {'A': s}, [('B', s)])
    planes = {tuple(p) for p in a['planes']}
    expect(built['rails'] == ['R', 'A', 'B'] and built['background'] == 'R' and built['spares'] == [s]
           and built['planes'] == [six[i] for i in AP.plane_layers(6)] and built['sizes'] == (0.1, 0.1, 0.45),
           f"the model reads the rail layer's rails, the spare layers and the plan's sizes ({built})")
    expect(planes == {('G', six[1]), ('R', rail), ('A', s), ('B', rail)} and out.endswith('planes_2.kicad_pcb'),
           f"the layering proposed is poured and kept ({a['planes']})")
    expect(a['local_layers'] == [s] and asked[0][1] == [s] and a['layer_costs'][six.index(s)] == 1.0,
           "...its spare layer a local layer, still priced as a signal layer")
    expect(sorted(map(tuple, a['regions'])) == [('A', s), ('B', rail)]
           and all(n in a['plane_nets'] and n in a['power_nets'] for n in 'AB'),
           f"...each supply a region, a plane net and a power net ({a['regions']})")
    expect(len(asked) == 2 and decided[-1]['kept'] and decided[-1]['price'] == 5.0,
           f"...a dearer move tried once and not kept ({len(asked)} pours; {decided[-1]['why'][:120]})")

    # 2. a cheaper move is kept, and the moves asked again from there
    prices = {f'A:{s}': 5.0, f'A:{s} B:{s}': 3.0, f'B:{s}': 2.0, '': 8.0}
    out, a, asked, decided, rail, _b = _spread_case(tmp, six, prices, {'A': s}, [('B', s), ('A', rail), ('B', rail)])
    planes = {tuple(p) for p in a['planes']}
    expect(('B', s) in planes and ('A', rail) in planes and decided[-1]['price'] == 2.0,
           f"two moves kept one after the other, each cheaper ({a['planes']})")
    expect(len(asked) == len({tuple(sorted(p)) for p, _l in asked}), f"...no layering poured twice ({len(asked)} pours)")

    # 3. a region of the plan's moved with the rest, the grounds and the dominant rail never
    out, a, asked, decided, rail, built = _spread_case(tmp, six, {f'M:{s}': 1.0}, {'M': s}, regions=('M',))
    planes = [tuple(p) for p in a['planes']]
    expect(planes[:2] == [('G', six[1]), ('R', rail)] and ('M', s) in planes and ('M', rail) not in planes
           and built['rails'] == ['R', 'M', 'A', 'B'], f"the plan's own region on the layer kept, once ({planes})")

    # 4. no pour comes out
    out, a, asked, decided, rail, _b = _spread_case(tmp, six, {}, {'A': s}, fails=True)
    expect(out == 'start' and [tuple(p) for p in a['planes']] == [('G', six[1]), ('R', rail)] and len(asked) == 1
           and not a.get('local_layers') and not decided[-1]['kept'] and 'left unpoured' in decided[-1]['why'],
           f"no pour comes out: the plan's own stand, and it says so ({decided[-1]['why'][:80]})")

    # 5. no spare layer; no supply
    five = ('F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'B.Cu')
    out, a, asked, decided, rail, built = _spread_case(tmp, five, {'': 4.0}, {})
    expect(built['spares'] == [] and {l for n, l in a['planes'] if n in 'AB'} == {rail} and not a.get('local_layers'),
           f"a stack with no spare layer: the rail layer alone ({a['planes']})")
    out, a, asked, decided, rail, _b = _spread_case(tmp, six, {}, {}, supplies=())
    expect(out == 'start' and not asked and not decided, "no supply to pour: nothing asked")


def _analyze(board, **kw):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return AP.analyze(board, bus_step=False, **kw)


def _one_array_board(path, layers, caps=3):
    """a synthetic board with one ball array: a ground and a named rail (the dominant one, a dozen pads more off the
    array), N1 -- a supply by its capacitors to ground, whatever it is called -- on ten balls of the array, and six
    signals of a ball each"""
    b = Board(w=40, h=40, layers=layers)
    name = lambda k: ['GND', '+3V3', 'N1'][k % 3] if k < 30 else 'S%d' % k
    b.grid('U1', 12, 12, [[name(r * 6 + c) for c in range(6)] for r in range(6)])
    for i in range(12):
        b.pad('TP%d' % (i + 1), 3 + 3 * i, 36, '+3V3')
        b.pad('TP%d' % (i + 21), 3 + 3 * i, 3, 'GND')
    for i in range(caps):
        b.part('C%d' % (i + 1), 3 + 4 * i if caps > 3 else 3 + 12 * i, 30, [('1', 0, 0, 'N1'), ('2', 1, 0, 'GND')])
    return _write(b, path)


def test_analyze_one_array(tmp):
    print("analyze: a supply of many balls on one array")
    four = _analyze(_one_array_board(os.path.join(tmp, 'one4.kicad_pcb'), ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')))
    expect(four['planes'] and four['planes'][1][0] == '+3V3',
           f"4 layers: the named rail the rail layer's plane ({four['planes']})")
    expect('N1' not in [n for n, _l in four['planes']] and not four.get('regions') and four.get('supplies') == [],
           f"...the one-array supply of 13 pads no region, no plane, none to pour: 4 layers ask 17 ({four.get('supplies')})")
    many = _analyze(_one_array_board(os.path.join(tmp, 'many4.kicad_pcb'), ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'), caps=9))
    expect(many.get('supplies') == [] and 'N1' not in [n for n, _l in many['planes']],
           f"...nor with 19 pads: the planes take every inner layer ({many.get('supplies')})")
    six = _analyze(_one_array_board(os.path.join(tmp, 'one6.kicad_pcb'),
                                    ('F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu')))
    expect(six.get('supplies') == ['N1'] and 'N1' not in [n for n, _l in six['planes']],
           f"6 layers: a supply for the planes step to pour, no plane of the plan's ({six.get('supplies')}, {six['planes']})")
    expect('N1' in six['globs'], "...with the pattern that selects it, as the later steps name it")


def test_analyze_fixtures():
    print("analyze on the bus fixtures")
    from kicad_parser import parse_kicad_pcb
    with open(os.path.join(FIXTURES, 'manifest.json'), encoding='utf-8') as f:
        cases = json.load(f)['cases']
    tmp = tempfile.mkdtemp(prefix='rail_regions_')
    planned = 0
    try:
        for case in sorted(cases.values(), key=lambda c: c['board']):
            gz = os.path.join(FIXTURES, case['board'])
            stem = case['board'][:-len('.kicad_pcb.gz')]
            board = os.path.join(tmp, stem + '.kicad_pcb')
            with gzip.open(gz, 'rb') as fi, open(board, 'wb') as fo:
                shutil.copyfileobj(fi, fo)
            for ext in ('.kicad_pro', '.kicad_dru'):
                if os.path.isfile(os.path.join(FIXTURES, stem + ext)):
                    shutil.copyfile(os.path.join(FIXTURES, stem + ext), os.path.join(tmp, stem + ext))
            evidence(board)
            a = _analyze(board)
            if 'regions' not in a or 'supplies' not in a:
                expect(False, f"{case['board']}: the analysis names no regions or supplies")
                continue
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                pcb = parse_kicad_pcb(board)
            arrays = {r for r, (t, _p, _w) in AP.fanout_census(pcb).items() if t == 'bga'}
            L = a['layers']
            rail = a['planes'][1] if len(L) >= 4 and len(a['planes']) > 1 else None
            grounds = {n for n, l in a['planes'] if rail and l != rail[1]}

            def on(net):
                pads = next(n.pads for n in pcb.nets.values() if n.name == net)
                return collections.Counter(p.component_ref for p in pads if p.component_ref in arrays)
            for net, layer in a['regions']:
                planned += 1
                c = on(net)
                expect(rail is not None and net not in grounds and net != rail[0] and layer == rail[1],
                       f"a region on the dominant rail's layer, beside it ({net} on {layer}; rail {rail})")
                expect(len(c) >= 2 and sum(c.values()) >= AP.SHARED_RAIL_BALLS,
                       f"its balls on two ball arrays, {AP.SHARED_RAIL_BALLS}+ of them ({dict(c)})")
                expect((net, layer) in a['planes'] and net in a['plane_nets'] and net in a['power_nets'],
                       "the region a planned plane, a plane net and a power net")
            from poured_supplies import pour_bar
            for net in a['supplies']:
                n_pads = sum(1 for n in pcb.nets.values() if n.name == net for p in n.pads if p.pad_type != 'np_thru_hole')
                expect(n_pads >= pour_bar(len(L)) and net not in a['plane_nets'],
                       f"{stem}: a supply with the {pour_bar(len(L))} pads {len(L)} layers ask, no plane of the plan's "
                       f"({net}: {n_pads})")
            from kicad_parser import pour_zones
            zones = [z for z in pour_zones(pcb.zones) if not z.in_footprint and z.net_name]
            planes_ = [p for p in a['planes'] if p not in a['regions']]
            alone = AP.kept_pours(planes_, zones, AP._board_area(pcb.board_info))
            expect(set(alone) <= set(a['kept_pours']),
                   f"the board's own pours of the planned planes kept as drawn beside {len(a['regions'])} "
                   f"region(s) ({len(a['kept_pours'])} kept, {len(alone)} without the regions)")
            f_ = _analyze(board, finish=True)
            expect(not f_.get('regions') and not f_.get('supplies'),
                   "--finish plans no region and no supply to pour: it reads the board's pours")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    expect(planned >= 1, f"{planned} region(s) planned over the fixtures: the rule reaches a real board")


def test_kept_pours():
    print("kept pours with a region")

    def Z(net, layer, w, h):
        return SimpleNamespace(net_name=net, layer=layer, polygon=[(0, 0), (w, 0), (w, h), (0, h)])
    planes = [('GND', 'In1.Cu'), ('VCC', 'In2.Cu'), ('MEM', 'In2.Cu')]
    zones = [Z('GND', 'In1.Cu', 90, 90), Z('VCC', 'In2.Cu', 90, 90), Z('MEM', 'In2.Cu', 20, 10)]
    import inspect
    if 'regions' not in inspect.signature(AP.kept_pours).parameters:
        expect(False, "kept_pours knows no region: a region's local fill would redraw every plane")
        return
    expect(AP.kept_pours(planes, zones, 100 * 100, regions=[('MEM', 'In2.Cu')]) == sorted(planes),
           "a region's local fill is the region as drawn: all kept")
    expect(AP.kept_pours(planes, zones, 100 * 100) == [],
           "the same fill of a planned plane: redrawn, all of them")


def main():
    tmp = tempfile.mkdtemp(prefix='rail_regions_synth_')
    try:
        test_shared_rails()
        test_spare_layers()
        test_spread(tmp)
        test_analyze_one_array(tmp)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    test_analyze_fixtures()
    test_kept_pours()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: autoroute rail regions")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
