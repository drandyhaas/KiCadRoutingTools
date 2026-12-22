#!/usr/bin/env python3
"""autoroute's plane plan pours a rail two ball arrays share as a REGION of the rail layer, beside the layer's dominant
rail (autoroute.shared_rails); any other net whose balls cluster on the board's ball arrays (clustered_nets) the
planes step may pour on the inner layers no plane takes, never on a plane's layer, where a layer serves enough balls
(spread_pours).

1. shared_rails on stub boards: a rail with balls on two ball arrays, SHARED_RAIL_BALLS of them in all, is a region
   -- at the bar, not one ball short of it; a reference net (two balls on each array), a rail on one array however
   many balls it has there, and a rail whose pads stand on parts that are not ball arrays are not.
2. clustered_nets on stub boards: a net with CLUSTER_BALLS balls or more on the board's ball arrays, on one array or
   several, is one -- at the bar, not one ball short of it: the supply of two arrays, one array's own rail and a net
   no rule reads as a supply all are; a reference net, a net whose pads stand on parts that are not ball arrays, and
   the nets SKIP names (already poured on a plane's layer) are not. The largest first.
3. spare_pour_layers: no inner layer to give on a stack whose planes take them all; every free inner layer but one
   otherwise, the one kept for signals the last in order (a free layer beside another free one goes first).
4. spread_pours, its pours and its measure answered by stand-ins (the pours by a table): the spare nets go on the
   rail layer as regions when that serves CLUSTER_BALLS balls more than the plan's layering (at the bar), and the
   plan's planes, regions, plane and power nets follow it, no local layer named and the layer costs as they were;
   the nets of the balls the rail layer leaves unserved -- all of them, where the rail layer is not taken -- go on a
   spare layer as LOCAL pours when that serves CLUSTER_BALLS balls more (a second spare layer for CLUSTER_BALLS more
   than one), the spare layer named a local layer and still priced as a signal layer; one ball fewer at either stage
   pours nothing there and the decision says why; no layering asked puts a spare net on a ground's layer; a stack
   with no spare inner layer and a plan with no spare net pour nothing more.
5. pour_coverage on outlines (a synthetic board with pours drawn): a ball whose net's pour fills at it and at a place
   a via can stand beside it is served; one under another net's pour is not, the other net named; a rule area that
   forbids pours over a ball leaves it unserved, whatever outline covers it.
6. analyze on synthetic boards with one ball array: a net of many balls on that one array is no region of the rail
   layer and no plane on a 4-layer board, nor a spare net there (no spare layer: the plan is the one without it); on
   6 layers it is a spare net, still no plane of analyze's.
7. analyze on every bus fixture (boards with ball arrays and a memory bus between two of them, their planes already
   poured): each region planned is a rail other than the grounds and the dominant rail, with balls on two ball arrays
   and SHARED_RAIL_BALLS of them, on the dominant rail's layer, a planned plane, a plane net and a power net; each
   spare net has CLUSTER_BALLS balls on the arrays, is no plane, and is named only on a stack with a spare layer; the
   board's own plane-sized pours stay kept as drawn (a region asks for no board-sized pour); --finish reads the pours
   and plans none. At least one fixture plans a region: the witness that the rule reaches a real board.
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


def test_clustered_nets():
    print("clustered_nets")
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
    expect(bar == AP.SHARED_RAIL_BALLS, f"the bar: shared_rails' count ({bar})")
    got = AP.clustered_nets(pcb, _census(), skip={'G', 'DOM'})
    expect(got == ['CORE', 'MEM', 'BAR', 'N9'],
           f"the nets with {bar}+ balls on the ball arrays, one array or two, the largest first ({got})")
    expect('N9' in got, "...a net no rule reads as a supply among them")
    expect(not {'REF', 'FEW', 'IO'} & set(got), "...a reference, one ball short, no ball array: not")
    expect(not {'G', 'DOM'} & set(got), "...nor the nets SKIP names")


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


def _spread_case(tmp, layers, served, unserved=30, spare_nets=('A', 'B', 'C')):
    """spread_pours on a synthetic ball array with the plan's planes G (ground) and R (the dominant rail) and the spare
    nets SPARE_NETS: the pours answered by a table -- SERVED(on the rail layer, how many spare layers) balls of theirs
    served (SERVED(False, 0) without them), of UNSERVED + SERVED(False, 0); the balls left unserved named in turn by
    the spare nets -- and the measure by it. -> (the board it returns, the plan a, the pours asked, the decisions, the
    rail layer)"""
    b = Board(w=30, h=30, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'))
    rows = [['R', 'A', 'S1', 'B', 'R', 'C'], ['A', 'R', 'C', 'S2', 'B', 'R'], ['S3', 'B', 'R', 'A', 'C', 'S4'],
            ['R', 'C', 'A', 'R', 'S5', 'B'], ['B', 'S6', 'R', 'C', 'A', 'R'], ['C', 'R', 'B', 'S7', 'R', 'A']]
    b.grid('U1', 10, 10, rows)
    board = _write(b, os.path.join(tmp, 'spread.kicad_pcb'))
    at = AP.plane_layers(len(layers))
    rail = layers[at[1]] if len(at) > 1 else layers[at[0]]
    a = dict(layers=list(layers), kept_pours=False, layer_costs=[-1.0 if i in at else 1.0 for i in range(len(layers))],
             planes=[('G', layers[at[0]]), ('R', rail)] + [('G', layers[i]) for i in at[2:]], regions=[],
             plane_nets=['G', 'R'], power_nets=['G', 'R'], grounds=['G'], spare_nets=list(spare_nets))
    tokens = {'start': list(a['planes'])}
    asked, decided, local_asked = [], [], []

    def pour(planes, tag, parent=None, seeds=(), keep_copper=False):
        asked.append(list(planes))
        local_asked.append(list(a.get('local_layers') or ()))
        tokens[tag] = list(planes)
        return tag

    def coverage(token, census, nets):
        on = {l for m, l in tokens[token] if m in spare_nets}
        got = served(rail in on, len(on - {rail}))
        total = unserved + served(False, 0)
        names = list(spare_nets) or ['A']
        un = [(f'U1.Z{i}', names[i % len(names)], None) for i in range(total - got)]
        return dict(balls=total, served=got, places=got, unserved=un)
    ch = SimpleNamespace(cur=board, decide=lambda tag, kept, why, **kw: decided.append(dict(kw, tag=tag, kept=kept,
                                                                                           why=why)))
    real = AP.pour_coverage
    AP.pour_coverage = coverage
    try:
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            out = AP.spread_pours(ch, a, 'start', pour)
    finally:
        AP.pour_coverage = real
    a['_local_asked'] = local_asked
    return out, a, asked, decided, rail


def test_spread(tmp):
    print("spread_pours")
    six = ('F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu')
    eight = ('F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'In5.Cu', 'In6.Cu', 'B.Cu')
    bar = AP.CLUSTER_BALLS
    grounds6 = {six[i] for i in AP.plane_layers(6)} - {six[AP.plane_layers(6)[1]]}
    spare6 = six[AP.spare_pour_layers(6, AP.plane_layers(6))[0]]

    # 1. the rail layer serves them all
    out, a, asked, decided, rail = _spread_case(tmp, six, lambda r, n: 30 if r else 0)
    pl, rg = {tuple(p) for p in a['planes']}, {tuple(p) for p in a['regions']}
    expect(out != 'start' and all((n, rail) in pl and (n, rail) in rg for n in 'ABC')
           and not [n for n, l in a['planes'] if n in 'ABC' and l != rail],
           f"the rail layer serving {bar} balls more than the plan: every spare net a region of it ({a['planes']})")
    expect(all(n in a['plane_nets'] and n in a['power_nets'] for n in 'ABC'),
           "...each a plane net and a power net, as every later step reads them")
    expect(not a.get('local_layers') and a['layer_costs'] == [-1.0 if i in AP.plane_layers(6) else 1.0 for i in range(6)],
           f"...no local layer, the layer costs as they were ({a.get('local_layers')})")
    expect(decided and decided[-1]['kept'] and f'regions of the rail layer {rail}' in decided[-1]['why']
           and decided[-1]['served'] == 30, f"...and the decision says so ({decided[-1]['why'][:160] if decided else None})")

    # 2. the rail layer short of the bar: the spare layer as local pours
    out, a, asked, decided, rail = _spread_case(tmp, six, lambda r, n: (bar - 1 if r else 0) + (bar if n else 0))
    pl = {tuple(p) for p in a['planes']}
    expect(all((n, spare6) in pl for n in 'ABC') and not [n for n, l in a['planes'] if n in 'ABC' and l == rail]
           and a.get('local_layers') == [spare6],
           f"the rail layer {bar - 1} more: the spare nets local on the spare layer ({a['planes']}, {a.get('local_layers')})")
    expect(a['layer_costs'][six.index(spare6)] == 1.0, "...the spare layer still priced as a signal layer")
    expect(decided and decided[-1]['kept'] and 'local pours' in decided[-1]['why'],
           f"...said so ({decided[-1]['why'][:160] if decided else None})")

    # 3. the rail layer at the bar, leaving the bar unserved: those nets spill as local pours
    out, a, asked, decided, rail = _spread_case(
        tmp, six, lambda r, n: (30 - bar if r else 0) + (bar if n and r else 0))
    pl = {tuple(p) for p in a['planes']}
    expect(all((n, rail) in pl for n in 'ABC') and any(l == spare6 for n, l in a['planes'] if n in 'ABC')
           and a.get('local_layers') == [spare6],
           f"the rail layer leaving {bar} unserved: theirs local on the spare layer too ({a['planes']})")
    expect(decided and decided[-1]['kept'] and 'a spare layer only for the balls it leaves unserved' in decided[-1]['why'],
           f"...said so ({decided[-1]['why'][:160] if decided else None})")
    expect(not [l for la in a['_local_asked'][:1] for l in la],
           f"...the rail layer measured with no local layer ({a['_local_asked'][:1]})")

    # 4. the rail layer leaving one ball fewer than the bar: no spill
    out, a, asked, decided, rail = _spread_case(tmp, six, lambda r, n: (30 - bar + 1 if r else 0) + (bar if n else 0))
    expect(not [n for n, l in a['planes'] if n in 'ABC' and l != rail] and not a.get('local_layers')
           and len(asked) == 1, f"...one ball fewer left: no spare layer asked ({a['planes']}, {len(asked)} pour(s))")

    # 5. neither stage worth it
    out, a, asked, decided, rail = _spread_case(tmp, six, lambda r, n: (bar - 1 if r else 0) + (bar - 1 if n else 0))
    expect(out == 'start' and not [n for n, _l in a['planes'] if n in 'ABC'] and asked
           and not [n for n in a['plane_nets'] if n in 'ABC'] and not a.get('local_layers'),
           f"one ball fewer at both: tried, nothing poured more ({a['planes']}, {len(asked)} pour(s))")
    expect(decided and not decided[-1]['kept'] and 'left unpoured' in decided[-1]['why'],
           f"...said why ({decided[-1]['why'][:120] if decided else None})")

    # 6. eight layers: a second spare layer only for the bar more
    spare8 = [eight[i] for i in AP.spare_pour_layers(8, AP.plane_layers(8))]
    grounds8 = {eight[i] for i in AP.plane_layers(8)} - {eight[AP.plane_layers(8)[1]]}
    out, a, asked, decided, rail = _spread_case(tmp, eight, lambda r, n: {0: 0, 1: 20, 2: 20 + bar}.get(n, 0))
    used = {l for n, l in a['planes'] if n in 'ABC'}
    expect(len(spare8) == 2 and used == set(spare8) and sorted(a.get('local_layers') or ()) == sorted(spare8),
           f"8 layers: a second spare layer that serves {bar} more than one is taken ({a['planes']})")
    out, a, asked, decided, rail = _spread_case(tmp, eight, lambda r, n: {0: 0, 1: 20, 2: 20 + bar - 1}.get(n, 0))
    used = {l for n, l in a['planes'] if n in 'ABC'}
    expect(len(used) == 1 and used < set(spare8), f"...one fewer: the one layer kept ({a['planes']})")
    expect(asked and not [p for planes in asked for p in planes if p[0] in 'ABC' and p[1] in grounds6 | grounds8],
           "no layering asked puts a spare net on a ground's layer")

    for layers in (('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'), ('F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'B.Cu')):
        out, a, asked, decided, rail = _spread_case(tmp, layers, lambda r, n: 30 if r or n else 0)
        expect(out == 'start' and not asked and not decided,
               f"{len(layers)} layers, no spare inner layer: nothing poured more")
    out, a, asked, decided, rail = _spread_case(tmp, six, lambda r, n: 30 if r or n else 0, spare_nets=())
    expect(out == 'start' and not asked, "no spare net: nothing poured more")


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


def _one_array_board(path, layers):
    """a synthetic board with one ball array: a ground and a named rail (the dominant one, a dozen pads more off the
    array), N1 -- a net no rule reads as a supply -- on ten balls of the array, and six signals of a ball each"""
    b = Board(w=40, h=40, layers=layers)
    name = lambda k: ['GND', '+3V3', 'N1'][k % 3] if k < 30 else 'S%d' % k
    b.grid('U1', 12, 12, [[name(r * 6 + c) for c in range(6)] for r in range(6)])
    for i in range(12):
        b.pad('TP%d' % (i + 1), 3 + 3 * i, 36, '+3V3')
        b.pad('TP%d' % (i + 21), 3 + 3 * i, 3, 'GND')
    return _write(b, path)


def test_analyze_one_array(tmp):
    print("analyze: a net of many balls on one array")
    four = _analyze(_one_array_board(os.path.join(tmp, 'one4.kicad_pcb'), ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')))
    expect(four['planes'] and four['planes'][1][0] == '+3V3',
           f"4 layers: the named rail the rail layer's plane ({four['planes']})")
    expect('N1' not in [n for n, _l in four['planes']] and not four.get('regions') and four.get('spare_nets') == [],
           f"...the one-array net no region, no plane, no spare net: no spare layer ({four.get('spare_nets')})")
    six = _analyze(_one_array_board(os.path.join(tmp, 'one6.kicad_pcb'),
                                    ('F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu')))
    expect(six.get('spare_nets') == ['N1'] and 'N1' not in [n for n, _l in six['planes']],
           f"6 layers: a spare net, for the planes step to pour on the spare layer, no plane of the plan's "
           f"({six.get('spare_nets')}, {six['planes']})")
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
            if 'regions' not in a or 'spare_nets' not in a:
                expect(False, f"{case['board']}: the analysis names no regions or spare nets")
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
            spare = AP.spare_pour_layers(len(L), AP.plane_layers(len(L))) if len(L) >= 4 else []
            for net in a['spare_nets']:
                expect(sum(on(net).values()) >= AP.CLUSTER_BALLS and net not in a['plane_nets'] and spare,
                       f"{stem}: a spare net with {AP.CLUSTER_BALLS}+ balls on the arrays, no plane of the plan's, on "
                       f"a stack with a spare layer ({net}: {dict(on(net))}, {len(spare)} spare)")
            from kicad_parser import pour_zones
            zones = [z for z in pour_zones(pcb.zones) if not z.in_footprint and z.net_name]
            planes_ = [p for p in a['planes'] if p not in a['regions']]
            alone = AP.kept_pours(planes_, zones, AP._board_area(pcb.board_info))
            expect(set(alone) <= set(a['kept_pours']),
                   f"the board's own pours of the planned planes kept as drawn beside {len(a['regions'])} "
                   f"region(s) ({len(a['kept_pours'])} kept, {len(alone)} without the regions)")
            f_ = _analyze(board, finish=True)
            expect(not f_.get('regions') and not f_.get('spare_nets'),
                   "--finish plans no region and no spare net: it reads the board's pours")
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
        test_clustered_nets()
        test_spare_layers()
        test_spread(tmp)
        test_coverage(tmp)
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
