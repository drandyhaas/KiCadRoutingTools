#!/usr/bin/env python3
"""autoroute's plane plan pours a net whose balls cluster on the board's ball arrays as a REGION of the rail layer,
beside the layer's dominant rail (autoroute.clustered_nets), and the planes step spreads the poured nets over the
spare inner layers where the rail layer alone leaves balls without their own copper beneath (spread_pours).

1. clustered_nets on stub boards: a net with CLUSTER_BALLS balls or more on the board's ball arrays, on one array or
   several, is a region -- at the bar, not one ball short of it: the supply of two arrays, one array's own rail and a
   net no rule reads as a supply all are; a reference net (two balls on each array), a net whose pads stand on parts
   that are not ball arrays, and the nets SKIP names (the grounds, the dominant rail) are not. The largest first.
2. list_nets.decoupled_nets and analyze on a synthetic 4-layer board: a net DECOUPLED_CAPS capacitors hold to a
   ground is a rail -- the dominant rail's plane, a power net, said in power_net_evidence -- with one capacitor fewer
   it is none of these; a capacitor between two other nets and a two-pad part that is not a capacitor count for no
   net.
3. spare_pour_layers: no inner layer to give on a stack whose planes take them all; every free inner layer but one
   otherwise, the one kept for signals the last in order (a free layer beside another free one goes first).
4. spread_pours, its pours and its measure answered by stand-ins (the pours by a table): a second layer is taken
   when it serves CLUSTER_BALLS balls more than the rail layer alone (at the bar), and the plan's planes, regions and
   layer costs follow it; with one ball fewer the nets stay on the rail layer and the decision says why; a stack with
   no spare inner layer pours nothing more; nor does a board whose rail layer leaves fewer than CLUSTER_BALLS balls
   unserved.
5. pour_coverage on outlines (a synthetic board with pours drawn): a ball whose net's pour fills at it and at a place
   a via can stand beside it is served; one under another net's pour is not, the other net named; a rule area that
   forbids pours over a ball leaves it unserved, whatever outline covers it.
6. analyze on every bus fixture (boards with ball arrays and a memory bus between two of them, their planes already
   poured): each region planned is a net other than the grounds and the dominant rail, with CLUSTER_BALLS or more
   balls on the ball arrays, on the dominant rail's layer, a planned plane, a plane net and a power net; the board's
   own plane-sized pours stay kept as drawn (a region asks for no board-sized pour); --finish reads the pours and
   plans none. At least one fixture plans a region: the witness that the rule reaches a real board.
7. kept_pours: a region's local fill is the region as drawn; a plane's local fill still redraws them all.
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
import list_nets as LN                                        # noqa: E402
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
    """RoutingBoard with parts of several pads, a ball grid, and pours drawn"""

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


def test_clustered_nets():
    print("clustered_nets")
    census = {'U1': ('bga', 0.8, ''), 'U2': ('bga', 0.8, ''), 'U3': ('qfn', 0.5, ''),
              'C1': (None, None, ''), 'J1': (None, None, '')}
    pcb = _board({
        'MEM': [('U1', 6), ('U2', 18), ('C1', 20)],      # the supply of both arrays
        'REF': [('U1', 2), ('U2', 2), ('C1', 7)],        # a reference: two balls each
        'CORE': [('U1', 30), ('C1', 30)],                # one array's own rail
        'IO': [('U3', 12), ('J1', 12)],                  # no ball array at all
        'BAR': [('U1', 2), ('U2', 3), ('C1', 4)],        # at the bar: one more than a reference
        'FEW': [('U1', 1), ('U2', 3), ('C1', 4)],        # one ball short of it
        'N9': [('U1', 7)],                               # a net no rule reads as a supply
        'G': [('U1', 40), ('U2', 40)],                   # a ground, already a plane
        'DOM': [('U1', 20), ('U2', 20), ('C1', 40)],     # the dominant rail, already a plane
    })
    bar = getattr(AP, 'CLUSTER_BALLS', None)
    expect(bar == 5, f"the bar: 5 balls on the arrays, one more than a reference's four ({bar})")
    got = AP.clustered_nets(pcb, census, skip={'G', 'DOM'})
    expect(got == ['CORE', 'MEM', 'BAR', 'N9'],
           f"the nets with {bar}+ balls on the ball arrays, one array or two, the largest first ({got})")
    expect('N9' in got, "...a net no rule reads as a supply among them")
    expect(not {'REF', 'FEW', 'IO'} & set(got), "...a reference, one ball short, no ball array: not")
    expect(not {'G', 'DOM'} & set(got), "...nor the nets already planes")


def _decoupled_board(path, caps, other_cap=False, resistor=False):
    """a 4-layer synthetic board: a ground (G) on a dozen pads, a net N7 on a dozen, CAPS capacitors N7 to G -- and
    a capacitor N7 to another net, a two-pad part that is not a capacitor N7 to G"""
    b = Board(w=60, h=40, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    for i in range(12):
        b.pad('TP%d' % (i + 1), 4 + 4 * i, 5, 'GND')
        b.pad('TP%d' % (i + 21), 4 + 4 * i, 35, 'N7')
    for i in range(caps):
        b.part('C%d' % (i + 1), 10 + 5 * i, 20, [('1', 0, 0, 'N7'), ('2', 1, 0, 'GND')])
    if other_cap:
        b.part('C9', 40, 20, [('1', 0, 0, 'N7'), ('2', 1, 0, 'N8')])
        b.pad('TP40', 50, 25, 'N8')
    if resistor:
        b.part('R1', 45, 15, [('1', 0, 0, 'N7'), ('2', 1, 0, 'GND')])
    return _write(b, path)


def test_decoupled(tmp):
    print("decoupled nets")
    n = LN.DECOUPLED_CAPS
    held = _decoupled_board(os.path.join(tmp, 'held.kicad_pcb'), n)
    short = _decoupled_board(os.path.join(tmp, 'short.kicad_pcb'), n - 1, other_cap=True, resistor=True)
    pcb = _parse(held)
    got = LN.decoupled_nets(pcb, {'GND'})
    expect(got == {'N7': n}, f"a net {n} capacitors hold to the ground is decoupled ({got})")
    ev = LN.power_net_evidence(pcb)
    nid = next(i for i, x in pcb.nets.items() if x.name == 'N7')
    expect(ev.get(nid) == f"{n} capacitors hold it to ground", f"...said as its power evidence ({ev.get(nid)!r})")
    got = LN.decoupled_nets(_parse(short), {'GND'})
    expect(got == {}, f"with {n - 1} to the ground, one to another net and a resistor to the ground: none ({got})")
    a = _analyze(held)
    expect(a['planes'][1:2] == [('N7', 'In2.Cu')] and 'N7' in a['power_nets'],
           f"analyze: the decoupled net is the dominant rail's plane and a power net ({a['planes']})")
    a = _analyze(short)
    expect('N7' not in [p for p, _ in a['planes']] and 'N7' not in a['power_nets'],
           f"...and with one capacitor fewer it is neither ({a['planes']})")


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


def _spread_case(tmp, gain, layers, rest=6, base=25):
    """spread_pours on a synthetic ball array with the poured nets R (the dominant rail) and A, B, C (regions): the
    pours answered by a table -- the rail layer alone serves BASE balls, moving A off it GAIN more, REST never -- and
    the measure by it. -> (the board it returns, the plan a, the pours asked, the decisions)"""
    b = Board(w=30, h=30, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    rows = [['R', 'A', 'S1', 'B', 'R', 'C'], ['A', 'R', 'C', 'S2', 'B', 'R'], ['S3', 'B', 'R', 'A', 'C', 'S4'],
            ['R', 'C', 'A', 'R', 'S5', 'B'], ['B', 'S6', 'R', 'C', 'A', 'R'], ['C', 'R', 'B', 'S7', 'R', 'A']]
    b.grid('U1', 10, 10, rows)
    board = _write(b, os.path.join(tmp, 'spread.kicad_pcb'))
    rail = layers[AP.plane_layers(len(layers))[1]]
    a = dict(layers=list(layers), kept_pours=False, layer_costs=[1.0] * len(layers),
             planes=[('G', layers[1]), ('R', rail), ('A', rail), ('B', rail), ('C', rail)],
             regions=[('A', rail), ('B', rail), ('C', rail)])
    tokens = {'start': list(a['planes'])}
    asked, decided = [], []

    def pour(planes, tag, parent=None, seeds=(), keep_copper=False):
        asked.append(list(planes))
        tokens[tag] = list(planes)
        return tag

    def coverage(token, census, nets):
        moved = {n for n, l in tokens[token] if n == 'A' and l != rail}
        served = base + (gain if moved else 0)
        un = [(f'U1.A{i}', 'A', 'R') for i in range(0 if moved else gain)] + \
             [(f'U1.Z{i}', 'R', None) for i in range(rest)]
        return dict(balls=base + gain + rest, served=served, places=served, unserved=un)
    ch = SimpleNamespace(cur=board, decide=lambda tag, kept, why, **kw: decided.append(dict(kw, tag=tag, why=why)))
    real = AP.pour_coverage
    AP.pour_coverage = coverage
    try:
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            out = AP.spread_pours(ch, a, 'start', pour)
    finally:
        AP.pour_coverage = real
    return out, a, asked, decided, rail


def test_spread(tmp):
    print("spread_pours")
    six = ('F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu')
    bar = AP.CLUSTER_BALLS
    out, a, asked, decided, rail = _spread_case(tmp, bar, six)
    spare = six[AP.spare_pour_layers(6, AP.plane_layers(6))[0]]
    expect(out != 'start' and ('A', spare) in a['planes'] and ('A', spare) in a['regions'],
           f"a second layer that serves {bar} balls more is taken: A moved to it ({a['planes']})")
    expect(a['layer_costs'][six.index(spare)] == a['layer_costs'][six.index(rail)],
           "...the layer priced as the rail layer is, as every later step reads it")
    expect(decided and 'spread over 2 layers' in decided[-1]['why'] and decided[-1]['served'] == 25 + bar,
           f"...and the decision says so ({decided[-1]['why'][:160] if decided else None})")
    out, a, asked, decided, rail = _spread_case(tmp, bar - 1, six)
    expect(out == 'start' and all(l == rail for n, l in a['planes'] if n in 'ABC') and asked,
           f"one ball fewer: tried, the poured nets kept on the rail layer ({a['planes']}, {len(asked)} pour(s))")
    expect(decided and 'kept on the rail layer' in decided[-1]['why'],
           f"...said why ({decided[-1]['why'][:120] if decided else None})")
    for layers in (('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'), ('F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'B.Cu')):
        out, a, asked, decided, rail = _spread_case(tmp, bar + 3, layers)
        expect(out == 'start' and not asked and not decided,
               f"{len(layers)} layers, no spare inner layer: one layer, nothing poured more")
    out, a, asked, decided, rail = _spread_case(tmp, 2, six, rest=2)
    expect(out == 'start' and not asked, f"fewer than {bar} balls unserved: nothing to spread, nothing poured more")


def test_coverage(tmp):
    print("pour_coverage on outlines")
    b = Board(w=30, h=30, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    # (a 6 x 6 array at 1 mm, its balls A and B in a checkerboard: A's pour over its three left columns, B's over
    # its three right ones, and a rule area forbidding pours round ball C1, an A ball under A's pour)
    rows = [['A' if (r + c) % 2 == 0 else 'B' for c in range(6)] for r in range(6)]
    b.grid('U1', 10, 10, rows, pitch=1.0)
    b.zone('A', 'In2.Cu', [(5, 5), (12.5, 5), (12.5, 20), (5, 20)])
    b.zone('B', 'In2.Cu', [(12.5, 5), (20, 5), (20, 20), (12.5, 20)])
    b.no_pour('In2.Cu', [(9.4, 11.4), (10.6, 11.4), (10.6, 12.6), (9.4, 12.6)])
    board = _write(b, os.path.join(tmp, 'coverage.kicad_pcb'))
    census = AP.fanout_census(_parse(board))
    expect(census.get('U1', (None,))[0] == 'bga', f"the grid is a ball array ({census.get('U1')})")
    with contextlib.redirect_stderr(io.StringIO()):
        got = AP.pour_coverage(board, census, {'A', 'B'})
    un = {k: (n, o) for k, n, o in got['unserved']}
    expect(got['balls'] == 36, f"every ball of the poured nets counted ({got['balls']})")
    expect('U1.A1' not in un and 'U1.A4' not in un, f"a ball under its own net's pour is served ({sorted(un)[:8]})")
    expect(un.get('U1.A2') == ('B', 'A') and un.get('U1.A5') == ('A', 'B'),
           f"one under the other net's pour is not, that net named ({un.get('U1.A2')}, {un.get('U1.A5')})")
    expect(un.get('U1.C1') == ('A', None),
           f"a ball under a rule area forbidding pours is not, whatever outline covers it ({un.get('U1.C1')})")


def _analyze(board, **kw):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return AP.analyze(board, bus_step=False, **kw)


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
            if 'regions' not in a:
                expect(False, f"{case['board']}: the analysis names no regions")
                continue
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                pcb = parse_kicad_pcb(board)
            arrays = {r for r, (t, _p, _w) in AP.fanout_census(pcb).items() if t == 'bga'}
            L = a['layers']
            rail = a['planes'][1] if len(L) >= 4 and len(a['planes']) > 1 else None
            grounds = {n for n, l in a['planes'] if rail and l != rail[1]}
            for net, layer in a['regions']:
                planned += 1
                pads = next(n.pads for n in pcb.nets.values() if n.name == net)
                on = collections.Counter(p.component_ref for p in pads if p.component_ref in arrays)
                expect(rail is not None and net not in grounds and net != rail[0] and layer == rail[1],
                       f"a region on the dominant rail's layer, beside it ({net} on {layer}; rail {rail})")
                expect(sum(on.values()) >= AP.CLUSTER_BALLS,
                       f"its balls on the ball arrays, {AP.CLUSTER_BALLS}+ of them ({dict(on)})")
                expect((net, layer) in a['planes'] and net in a['plane_nets'] and net in a['power_nets'],
                       "the region a planned plane, a plane net and a power net")
            from kicad_parser import pour_zones
            zones = [z for z in pour_zones(pcb.zones) if not z.in_footprint and z.net_name]
            planes_ = [p for p in a['planes'] if p not in a['regions']]
            alone = AP.kept_pours(planes_, zones, AP._board_area(pcb.board_info))
            expect(set(alone) <= set(a['kept_pours']),
                   f"the board's own pours of the planned planes kept as drawn beside {len(a['regions'])} "
                   f"region(s) ({len(a['kept_pours'])} kept, {len(alone)} without the regions)")
            f_ = _analyze(board, finish=True)
            expect(not f_.get('regions'), "--finish plans no region: it reads the board's pours")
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
        test_clustered_nets()
        test_decoupled(tmp)
        test_spare_layers()
        test_spread(tmp)
        test_coverage(tmp)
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
