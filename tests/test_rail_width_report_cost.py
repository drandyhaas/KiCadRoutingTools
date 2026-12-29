#!/usr/bin/env python3
"""What the power-width report costs an ordinary route step, and the finishing step its answers: counted in calls.

  python3 tests/test_rail_width_report_cost.py

An ordinary step only says how many mm of its power tracks have room. That estimate asked everything the finishing step
asks, and on a net with many short tracks heaped in one spot it took longer than the routing.

1. an ordinary step: no other net's pour is asked, no joint that would only touch is looked for, and what carries no
   current is read off a net once, though two reports need it. CONTROL: the finishing step asks all of it;
2. the second reading gives the same tracks as the first, on the board parsed again, and is read anew once they changed;
3. a heap of short tracks: the finishing step unites copper only where no single piece covers the spot;
4. the copper round a track is united once for all the widths and spares asked, with the same answers as each time anew.
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import power_paths  # noqa: E402
import pour_guard  # noqa: E402
import rail_widths as rw  # noqa: E402
import route as rt  # noqa: E402
import routing_common  # noqa: E402
import shapely  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from synth import RoutingBoard  # noqa: E402

fails = []


def ok(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


@contextlib.contextmanager
def counted(*places):
    """{name: calls} of the functions (module, name) while it is open"""
    n, was = {name: 0 for _m, name in places}, [(m, name, getattr(m, name)) for m, name in places]
    for m, name, f in was:
        def g(*a, _f=f, _n=name, **k):
            n[_n] += 1
            return _f(*a, **k)
        setattr(m, name, g)
    try:
        yield n
    finally:
        for m, name, f in was:
            setattr(m, name, f)


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


ASKED = ((rw, '_grazing'), (rw, '_touching_ends'), (pour_guard.PourSplitCheck, 'squeezed'),
         (routing_common, 'branch_segment_ids'))
with tempfile.TemporaryDirectory() as td:
    src = os.path.join(td, 'b.kicad_pcb')
    b = RoutingBoard()
    for ref, x, y, net in (('J1', 5, 10, 'RAIL'), ('J2', 15, 10, 'RAIL'), ('R9', 10, 13, 'RAIL'),
                           ('U1', 5, 20, 'NEW'), ('U2', 15, 20, 'NEW'), ('G1', 25, 15, 'GND')):
        b.pad(ref, x, y, net)
    b.seg(5, 10, 10, 10, 'RAIL', w=0.1)
    b.seg(10, 10, 15, 10, 'RAIL', w=0.1)
    b.seg(10, 10, 10, 13, 'RAIL', w=0.1)
    b.items.append('  (zone (net %d) (net_name "GND") (layer "F.Cu") (uuid "synth-gnd") (hatch edge 0.5)\n'
                   '    (connect_pads (clearance 0.1)) (min_thickness 0.2)\n'
                   '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3))\n'
                   '    (polygon (pts (xy 1 1) (xy 30 1) (xy 30 28) (xy 1 28))))' % b.net('GND'))
    with open(src, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(src[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.1}]}}, f)

    judged, power_paths.pads_without_current = power_paths.pads_without_current, lambda *a, **k: {'RAIL': {('R9', '1')}}
    calls = {}
    for name, nets, more in (('ordinary', ['RAIL', 'NEW'], {}), ('finishing', ['RAIL'], {'rails_only': True})):
        out = os.path.join(td, name + '.kicad_pcb')
        with counted(*ASKED) as n, contextlib.redirect_stdout(io.StringIO()) as said:
            rt.batch_route(src, out, nets, clearance=0.1, track_width=0.1, power_nets=['RAIL'], power_nets_widths=[0.3],
                           **more)
        calls[name] = dict(n)
        if name == 'ordinary':
            ok('mm of what is under width has room' in said.getvalue(), '1. the ordinary step says what has room')
    ok(calls['ordinary'] == {'_grazing': 0, '_touching_ends': 0, 'squeezed': 0, 'branch_segment_ids': 1},
       f"1. an ordinary step asks {calls['ordinary']}")
    ok(all(calls['finishing'].values()), f"1. CONTROL: the finishing step asks {calls['finishing']}")

    # ---- 2
    memo, got = {}, []
    with counted((routing_common, 'branch_segment_ids')) as n:
        for i in range(3):
            p = read(src)
            if i == 2:
                p.segments.pop()
            ids = rt._power_branch_ids(p, p.segments, ['RAIL'], src, memo=memo)
            got.append([(s.end_x, s.end_y) for s in p.segments if id(s) in ids])
        ok(got[0] == got[1] == [(10.0, 13.0)] and got[2] == [] and n['branch_segment_ids'] == 2,
           f"2. read twice, then with that track gone: {got}, worked out {n['branch_segment_ids']} times")
    power_paths.pads_without_current = judged

    # ---- 3
    heap = RoutingBoard()
    for i in range(12):
        for j in range(12):
            heap.seg(10 + i * 0.12, 10 + j * 0.12, 10 + (i + 1) * 0.12, 10 + j * 0.12, 'RAIL', w=0.1)
        heap.seg(10 + i * 0.12, 10, 10 + i * 0.12, 11.32, 'RAIL', w=0.1)
    path = os.path.join(td, 'heap.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(heap.text())
    p = read(path)
    net = next(i for i, n_ in p.nets.items() if n_.name == 'RAIL')
    config = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.1, clearance=0.1, power_net_widths={net: 0.3})
    p.live_rules_provider = lambda: {'min_connection': 0.25}
    with counted((shapely, 'union_all')) as n:
        rw.widen_rails(p, config, [net])
    ok(n['union_all'] < len(p.segments), f"3. {len(p.segments)} tracks in a heap: {n['union_all']} unions")

# ---- 4
import test_rail_width_items as items  # noqa: E402
P, got = pour_guard.PourSplitCheck, {}
one_reading, squeezed, cut = P._knockouts, P.squeezed, P.cut
for anew in (False, True):
    said, windows = [], []

    def told(self, *a):
        r = squeezed(self, *a)
        said.append(r)
        return r

    def read_round(self, *a):
        windows.append(a)
        return one_reading(self, *a)

    def forgetting(self, *a, **k):
        self._around, self._joined = self._around and (self._around[0], {}), {}
        return cut(self, *a, **k)
    P.squeezed, P._knockouts, P.cut = told, read_round, forgetting if anew else cut
    widths = items.by_a_pour(False)
    P.squeezed, P._knockouts, P.cut = squeezed, one_reading, cut
    got[anew] = (widths, said, len(windows))
ok(got[False][:2] == got[True][:2] and any(got[False][1]) and 10 * got[False][2] < got[True][2],
   f'4. {len(got[False][1])} questions round one track: the copper united {got[False][2]} times, anew each time '
   f'{got[True][2]}, the same answers and widths {got[False][0]}')

print(f'FAILED: {len(fails)}' if fails else 'PASSED')
sys.exit(1 if fails else 0)
