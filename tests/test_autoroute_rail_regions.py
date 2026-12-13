#!/usr/bin/env python3
"""autoroute's plane plan pours a rail two ball arrays share as a REGION of the
rail layer, beside the layer's dominant rail (autoroute.shared_rails).

1. shared_rails on stub boards: a rail with balls on two ball arrays,
   SHARED_RAIL_BALLS of them in all, is a region -- at the bar, not one ball
   short of it; a reference net (two balls on each array), a rail on one
   array however many balls it has there, and a rail whose pads stand on
   parts that are not ball arrays are not.
2. analyze on every bus fixture (boards with ball arrays and a memory bus
   between two of them, their planes already poured): each region planned is
   a rail other than GND and the dominant rail, with balls on two ball arrays
   and SHARED_RAIL_BALLS of them, on the dominant rail's layer, a plane net and
   a power net; the board's own plane-sized pours stay kept as drawn (a
   region asks for no board-sized pour); --finish reads the pours and plans
   none. At least one fixture plans a region: the witness that the rule
   reaches a real board.
3. kept_pours: a region's local fill is the region as drawn; a plane's local
   fill still redraws them all.
4. high_current_rails: a rail asked 1 mm or more (a recorded request, its
   class's width, or a current the analyze-power-nets skill traced, through
   its own width table) whose pads stand farther apart than the router's
   short power edge is a region; the same rail with its pads close, a
   low-current one, and one the board says nothing about are not.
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


def test_shared_rails():
    print("shared_rails")
    census = {'U1': ('bga', 0.8, ''), 'U2': ('bga', 0.8, ''), 'U3': ('qfn', 0.5, ''),
              'C1': (None, None, ''), 'J1': (None, None, '')}
    pcb = _board({
        'MEM': [('U1', 6), ('U2', 18), ('C1', 20)],      # the supply of both arrays
        'REF': [('U1', 2), ('U2', 2), ('C1', 7)],        # a reference: two balls each
        'CORE': [('U1', 30), ('C1', 30)],                # one array's own rail
        'IO': [('U3', 12), ('J1', 12)],                  # no ball array at all
        'BAR': [('U1', 2), ('U2', 3), ('C1', 4)],        # on both, at the bar: one more than a reference
        'FEW': [('U1', 1), ('U2', 3), ('C1', 4)],        # on both, one ball short of it
    })
    rails = [(n.name, len(n.pads)) for n in pcb.nets.values()]
    if not hasattr(AP, 'shared_rails'):
        expect(False, "autoroute plans no rail as a region (no shared_rails)")
        return
    got = AP.shared_rails(pcb, rails, census)
    bar = getattr(AP, 'SHARED_RAIL_BALLS', None)
    expect(bar == 5, f"the bar: 5 balls on the arrays in all, one more than a reference's four ({bar})")
    expect(got == ['MEM', 'BAR'], f"only the rails with {bar}+ balls on two ball arrays ({got})")
    expect(AP.shared_rails(pcb, [r for r in rails if r[0] not in ('MEM', 'BAR')], census) == [],
           "none when no rail stands on two ball arrays")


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
            for net, layer in a['regions']:
                planned += 1
                pads = next(n.pads for n in pcb.nets.values() if n.name == net)
                on = collections.Counter(p.component_ref for p in pads if p.component_ref in arrays)
                expect(rail is not None and rail[0] != a['planes'][0][0] and net not in (a['planes'][0][0], rail[0])
                       and layer == rail[1],
                       f"a region on the dominant rail's layer, beside it ({net} on {layer}; rail {rail})")
                expect(len(on) >= 2 and sum(on.values()) >= AP.SHARED_RAIL_BALLS,
                       f"its balls on two ball arrays, {AP.SHARED_RAIL_BALLS}+ of them ({dict(on)})")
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
    test_shared_rails()
    test_analyze_fixtures()
    test_kept_pours()
    test_high_current_rails()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: autoroute rail regions")
    return 0


def _pad(x, y):
    return SimpleNamespace(global_x=x, global_y=y, pad_type='smd')


def test_high_current_rails():
    print("high_current_rails")
    from routing_defaults import SHORT_POWER_EDGE_MM
    far = SHORT_POWER_EDGE_MM + 5.0
    nets = {1: ('PWR_FAR', [_pad(0, 0), _pad(far, 0), _pad(far, 2)]),
            2: ('PWR_NEAR', [_pad(0, 0), _pad(SHORT_POWER_EDGE_MM - 1, 0)]),
            3: ('LOW', [_pad(0, 0), _pad(far, 0)]),
            4: ('QUIET', [_pad(0, 0), _pad(far, 0)])}
    pcb = SimpleNamespace(nets={i: SimpleNamespace(net_id=i, name=n, pads=p)
                                for i, (n, p) in nets.items()})
    rails = [(n, len(p)) for n, p in nets.values()]
    tmp = tempfile.mkdtemp(prefix='hc_rails_')
    try:
        board = os.path.join(tmp, 'b.kicad_pcb')
        open(board, 'w').write('(kicad_pcb (version 20241229))\n')
        with open(os.path.join(tmp, 'b.kicad_pro'), 'w') as f:
            json.dump({'kicad_routing_tools': {
                'net_current_ma': {'PWR_FAR': 1500.0, 'PWR_NEAR': 1500.0, 'LOW': 120.0}}}, f)
        got = AP.high_current_rails(pcb, rails, board)
        expect(set(got) == {'PWR_FAR'},
               f"a traced 1.5 A rail spread past the short power edge is a region, "
               f"the close one, the 120 mA one and the silent one are not: {sorted(got)}")
        expect('1500 mA traced' in got.get('PWR_FAR', ''), f"its reason says why: {got}")
        with open(os.path.join(tmp, 'b.kicad_pro'), 'w') as f:
            json.dump({'kicad_routing_tools': {'power_widths': {'QUIET': 1.2, 'LOW': 0.5}}}, f)
        got = AP.high_current_rails(pcb, rails, board)
        expect(set(got) == {'QUIET'},
               f"a recorded 1.2 mm request makes a region, a 0.5 mm one does not: {sorted(got)}")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == '__main__':
    raise SystemExit(main())
