#!/usr/bin/env python3
"""The last width pass (rail_widths.widen_rails, route.py's _late_rail_widths): every track of a net asked for a power
width, as wide as it fits where it lies -- and nothing else changed.

  python3 tests/test_1033_rail_widths.py

A power net's width was asked for by the search and by no other step: a plan's tap, a bus step's tie, an escape laid
before it was drawn at the run's track, with room for the whole width beside it, and shipped so.

1. a thin track with room is drawn at the net's width, whole; a net not asked stays as it is;
2. ONE tight spot is a neck and no more: wide, narrow, wide, no piece shorter than the width asked for, and the widened
   copper clean under check_drc. CONTROL: the whole track at the width breaks the clearance there;
3. what a wide track keeps its distance from: another net's track, pad, via, class clearance, a hole, the board's edge.
   CONTROL: moved away, the same track is wide;
4. another net's pour is not parted: a rail on the pour's own layer beside the last channel to a via of that pour is
   drawn as wide as the channel allows. CONTROL: beside a wider one, the width;
5. of two rails side by side the second takes the room the first has left. CONTROL: both at the width break it;
6. a wide island no longer than twice the search's taper is not drawn; a longer one is, and so is a short track that is
   wide from its pad to its via;
7. left as they are: locked and held copper, what the caller skips, a track in a rule region with a width of its own;
   a layer rule's maximum is the width there;
8. no wider than its pad's short side within the neck-down length of it. CONTROL: a wider pad;
9. route.py, end to end, on a board with nothing left to route: the rail wide, its record in --json-out; a net recorded
   for its geometry (a routed pair) left; with --defer-audits (not the last step) nothing drawn, and the
   rail recorded for the last step, which draws it though its own nets are others;
10. the GUI's write model gives the same widths as the written file, an input track leaving by the removal channel;
11. pour_cost.narrowest_strap: of two pieces of a pour, the loads on the smaller and the track it hangs by.
"""
import contextlib
import copy
import io
import json
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import check, evidence  # noqa: E402
from synth import RoutingBoard, make_net, make_pad, make_pcb, make_seg, make_via  # noqa: E402

try:
    import rail_widths as rw
except ImportError:
    print('FAIL: rail_widths: no last width pass')
    sys.exit(1)
import route as rt  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

PY = [sys.executable, '-X', 'utf8']
WANT, THIN, GAP = 0.3, 0.1, 0.1
fails = []


def ok(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


def parsed(b, td, name='b', dru=None):
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    if dru:
        with open(path[:-10] + '.kicad_dru', 'w', encoding='utf-8') as f:
            f.write(dru)
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def widened(b, td, asked=('RAIL',), skip=None, pcb=None, dru=None, stats=None, **cfg):
    """(the board after the pass, {net name: [(x0, x1, width)]}, the pairs)"""
    p = pcb or parsed(b, td, dru=dru)
    ids = {n.name: i for i, n in p.nets.items()}
    config = GridRouteConfig(layers=list(p.board_info.copper_layers), track_width=THIN, clearance=GAP,
                             power_net_widths={ids[n]: WANT for n in asked}, **cfg)
    config.board_edge_clearance = cfg.get('board_edge_clearance', 0.2)
    if dru:
        from design_rules import DesignRules
        from area_clearance import derive
        config.rules = DesignRules.from_project(p, os.path.join(td, 'b.kicad_pcb'))
        config.area_clearance = derive(config.rules, p, config)
    view = copy.copy(p)
    pairs = rw.widen_rails(view, config, [ids[n] for n in asked], skip=skip, stats=stats)
    out = {}
    for s in view.segments:
        out.setdefault(p.nets[s.net_id].name, []).append(
            (round(min(s.start_x, s.end_x), 3), round(max(s.start_x, s.end_x), 3), round(s.width, 4)))
    return view, {k: sorted(v) for k, v in out.items()}, pairs


def rail(w=THIN, y=10.0, **k):
    b = RoutingBoard()
    b.seg(5, y, 15, y, 'RAIL', w=w, **k)
    return b


td_ = tempfile.TemporaryDirectory()
td = td_.name

# ---- 1
b = rail()
b.seg(5, 20, 15, 20, 'OTHER', w=THIN)
_v, got, pairs = widened(b, td)
ok(got == {'RAIL': [(5.0, 15.0, WANT)], 'OTHER': [(5.0, 15.0, THIN)]} and len(pairs) == 1,
   f'1. the rail at its width in one piece, the net not asked as it was -- {got}')

# ---- 2
b = rail()
b.seg(10, 10.27, 10, 12, 'OTHER', w=THIN)           # its round end 0.17 mm off the rail's centre line
_v, got, pairs = widened(b, td)
r = got['RAIL']
ok(len(r) == 3 and [w for *_x, w in r][::2] == [WANT, WANT] and THIN <= r[1][2] < WANT
   and r[1][0] < 10 < r[1][1] and r[1][1] - r[1][0] < 1.0, f'2. one neck, where the other net\'s track ends -- {r}')
ok(all(b_ - a >= WANT - 1e-6 for a, b_, _w in r), '2. ...and no piece shorter than the width asked for')


DRC = [os.path.join(ROOT, 'py_router', 'check_drc.py'), '--clearance', str(GAP), '--clearance-margin-mm', '0.0005']


def redrawn(b, tracks, name):
    """the board `b` with the rail drawn as `tracks`"""
    c = copy.copy(b)
    c.items = [i for i in b.items if not ('(segment' in i and f'(net {b.net("RAIL")})' in i)]
    for x0, x1, w in tracks:
        c.seg(x0, 10, x1, 10, 'RAIL', w=w)
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(c.text())
    return evidence(path)


d = check(PY + DRC[:1] + [redrawn(b, r, 'neck')] + DRC[1:], accept=True)
ok('NO DRC VIOLATIONS FOUND' in d.stdout, '2. ...clean under check_drc')
check(PY + DRC[:1] + [redrawn(b, [(5.0, 15.0, WANT)], 'whole')] + DRC[1:], refuse='SEGMENT-SEGMENT violations (1)', code=1)
ok(True, '2. CONTROL: the whole track at its width is not')

# ---- 3
for what, lay, cfg in (
        ('a pad', lambda b, d: b.pad('R1', 10, 10 + 0.15 + d, 'OTHER', sx=0.3, sy=0.3), {}),
        ('a via', lambda b, d: b.via(10, 10 + 0.25 + d, 'OTHER', size=0.5, drill=0.3), {}),
        ('a class clearance', lambda b, d: b.seg(10, 10.05 + d + 0.12, 10, 12, 'OTHER', w=THIN), {'cls': 0.22}),
        ('a hole', lambda b, d: b.via(10, 10.15 + d + 0.07, 'OTHER', size=0.32, drill=0.3), {'hole_clearance': 0.2}),
        ('the board edge', None, {})):
    res = []
    for d in (0.2, 0.6):                            # the room of a track 0.2 wide; far off
        if lay is None:
            b = rail(y=0.2 + (0.1 if d < 0.5 else 0.5))
        else:
            b = rail()
            lay(b, d)
        p = parsed(b, td)
        kw = dict(cfg)
        if 'cls' in kw:
            kw = {'net_clearances': {next(i for i, n in p.nets.items() if n.name == 'OTHER'): kw['cls']}}
        res.append(widened(b, td, pcb=p, **kw)[1]['RAIL'])
    tight = min(w for *_x, w in res[0])
    ok(tight < WANT and res[1] == [(5.0, 15.0, WANT)], f'3. {what}: {tight:g} beside it; wide once it is away')

# ---- 4
def beside_a_pour(way_round):
    """GND's pour on In1.Cu, its via at x 10 in a bay whose mouth lies between the end of a foreign track and the
    rail; `way_round`: a wider mouth"""
    b = RoutingBoard(layers=('F.Cu', 'In1.Cu', 'B.Cu'))
    b.seg(5, 10, 15, 10, 'RAIL', w=THIN, layer='In1.Cu')
    b.pad('U1', 10, 11.5, 'GND')
    b.pad('U2', 25, 11.5, 'GND')
    for x in (10, 25):
        b.via(x, 11.5, 'GND')
        b.seg(x, 11.5, x, 11.6, 'GND')
    b.seg(8, 13, 13, 13, 'WALL', w=THIN, layer='In1.Cu')
    b.seg(13, 13, 13, 11.9 if way_round else 10.55, 'WALL', w=THIN, layer='In1.Cu')
    b.items.append('  (zone (net %d) (net_name "GND") (layer "In1.Cu") (uuid "synth-gnd") (hatch edge 0.5)\n'
                   '    (connect_pads (clearance 0.1)) (min_thickness 0.2)\n'
                   '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3))\n'
                   '    (polygon (pts (xy 9.4 9.9) (xy 30 9.9) (xy 30 20) (xy 9.4 20))))' % b.net('GND'))
    return b


stats = {}
r = widened(beside_a_pour(False), td, stats=stats)[1]['RAIL']
wide = widened(beside_a_pour(True), td)[1]['RAIL']
at = lambda r, x: next(w for a, b_, w in r if a <= x <= b_)     # noqa: E731
ok(THIN <= at(r, 13) < WANT and stats.get('pour_held') and at(wide, 13) == WANT,
   f'4. beside the last channel to a ground via {at(r, 13):g}, beside a wider one {at(wide, 13):g} -- {stats}')

# ---- 5
b = rail()
b.seg(5, 10.35, 15, 10.35, 'RAIL2', w=THIN)
_v, got, _p = widened(b, td, asked=('RAIL', 'RAIL2'))
w1, w2 = got['RAIL'][0][2], got['RAIL2'][0][2]
ok(0.35 - (w1 + w2) / 2 >= GAP - 1e-6 and w1 + w2 > 2 * THIN + 0.05 and 0.35 - WANT < GAP,
   f'5. two rails 0.35 apart: {w1:g} and {w2:g}, {0.35 - (w1 + w2) / 2:.3g} between them '
   f'(at the width both: {0.35 - WANT:.3g})')

b = RoutingBoard()
b.seg(15, 10.35, 5, 10.35, 'RAIL2', w=THIN)     # (the same board with its nets numbered the other way round)
b.seg(15, 10, 5, 10, 'RAIL', w=THIN)
_v, again, _p = widened(b, td, asked=('RAIL', 'RAIL2'))
ok(again == got, f'5. ...and the same whatever numbers the nets have -- {again}')


# ---- 6
def spots(apart):
    b = rail()
    for x in (10 - apart / 2, 10 + apart / 2):
        b.seg(x, 10.16, x, 12, 'OTHER', w=THIN)
    return widened(b, td)[1]['RAIL']


near, far = spots(1.5), spots(3.0)
mid = lambda r: max(w for a, b_, w in r if a <= 10 <= b_)       # noqa: E731
ok(mid(near) < WANT and mid(far) == WANT,
   f'6. between two necks: {mid(near):g} on an island of less than 1 mm, {mid(far):g} on a longer one')
b = RoutingBoard()
b.pad('C1', 5, 10, 'RAIL')
b.seg(5, 10, 5.7, 10, 'RAIL', w=THIN)
b.via(5.7, 10, 'RAIL')
ok(widened(b, td)[1]['RAIL'] == [(5.0, 5.7, WANT)], '6. a short track from its pad to its via is no island')

# ---- 7
b = rail(locked=True)
ok(widened(b, td)[1]['RAIL'] == [(5.0, 15.0, THIN)], '7. locked copper stays')
p = parsed(rail(), td)
p.segments[0].held_by = 'sense:R1.1'
ok(widened(None, td, pcb=p)[1]['RAIL'] == [(5.0, 15.0, THIN)], '7. held copper stays')
ok(widened(rail(), td, skip=lambda s: True)[1]['RAIL'] == [(5.0, 15.0, THIN)], '7. what the caller skips stays')
RULE = '(version 1)\n(rule "r" (layer "F.Cu") (constraint track_width (min 0.1mm) (max 0.2mm)))\n'
ok(widened(rail(), td, dru=RULE)[1]['RAIL'] == [(5.0, 15.0, 0.2)], '7. a layer rule\'s maximum is the width there')
os.remove(os.path.join(td, 'b.kicad_dru'))
b = rail()
b.items.append('  (zone (net 0) (net_name "") (layer "F.Cu") (uuid "synth-room") (name "ROOM") (hatch edge 0.5)\n'
               '    (connect_pads (clearance 0)) (min_thickness 0.25)\n'
               '    (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints allowed))\n'
               '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
               '    (polygon (pts (xy 8 5) (xy 12 5) (xy 12 15) (xy 8 15))))')
ROOM = """(version 1)\n(rule "room" (constraint track_width (min 0.1mm) (opt 0.1mm))
  (condition "A.insideArea('ROOM')"))\n"""
r = widened(b, td, dru=ROOM)[1]['RAIL']
os.remove(os.path.join(td, 'b.kicad_dru'))
ok(len(r) == 3 and r[1][2] == THIN and 8 - 2 * WANT <= r[1][0] <= 8 and 12 <= r[1][1] <= 12 + 2 * WANT
   and r[0][2] == r[2][2] == WANT, f'7. in a region with a width rule the track stays, outside it is wide -- {r}')


# ---- 8
def at_pad(side):
    b = rail()
    b.pad('U1', 5, 10, 'RAIL', sx=1.0, sy=side)
    return widened(b, td)[1]['RAIL']


r, wide = at_pad(0.2), at_pad(0.5)
ok(r[0][2] == 0.2 and r[-1][2] == WANT and 2.5 - WANT <= r[0][1] - 5 <= 2.5 + WANT and wide == [(5.0, 15.0, WANT)],
   f'8. 0.2 on the way into a pad 0.2 across, the width beyond; into one of 0.5 the width -- {r}')

# ---- 9
b = RoutingBoard()
for net, y in (('RAIL', 10), ('PAIR_P', 20)):
    b.pad(f'J{y}', 5, y, net)
    b.pad(f'U{y}', 15, y, net)
    b.seg(5, y, 15, y, net, w=THIN)
b.pad('J30', 5, 25, 'NEW')
b.pad('U30', 15, 25, 'NEW')
src = os.path.join(td, 'in.kicad_pcb')
with open(src, 'w', encoding='utf-8') as f:
    f.write(b.text())
with open(src[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
    json.dump({'kicad_routing_tools': {'protected_nets': {'PAIR_P': 'diff-pair', 'RAIL': 'bus'}}}, f)
got = {}
for name, more in (('last', []), ('not last', ['--defer-audits'])):
    out, js = os.path.join(td, name.replace(' ', '') + '.kicad_pcb'), os.path.join(td, name.replace(' ', '') + '.json')
    check(PY + [os.path.join(ROOT, 'py_router', 'route.py'), src, out, '--nets', 'RAIL', 'PAIR_P', '--track-width', str(THIN),
                '--clearance', str(GAP), '--power-nets', 'RAIL', 'PAIR_P', '--power-nets-widths', str(WANT), str(WANT),
                '--json-out', js, *more], accept=True)
    with contextlib.redirect_stdout(io.StringIO()):
        q = parse_kicad_pcb(evidence(out))
    with open(evidence(js), encoding='utf-8') as f:
        got[name] = ({q.nets[s.net_id].name: s.width for s in q.segments}, json.load(f).get('rail_widths'))
w, rec = got['last']
ok(w == {'RAIL': WANT, 'PAIR_P': THIN} and rec and rec['nets'] == ['RAIL'] and rec['under_mm_before'] == 10.0
   and rec['under_mm'] == 0.0, f'9. route.py\'s last step: the rail wide, the routed pair as it was -- {w}, {rec}')
ok(got['not last'] == ({'RAIL': THIN, 'PAIR_P': THIN}, None), f'9. a step that is not the last: {got["not last"]}')

out = os.path.join(td, 'end.kicad_pcb')
r = check(PY + [os.path.join(ROOT, 'py_router', 'route.py'), os.path.join(td, 'notlast.kicad_pcb'), out, '--nets', 'NEW',
                '--track-width', str(THIN), '--clearance', str(GAP)], accept=True)
with contextlib.redirect_stdout(io.StringIO()):
    q = parse_kicad_pcb(evidence(out))
w = {q.nets[s.net_id].name: s.width for s in q.segments}
ok(w == {'RAIL': WANT, 'PAIR_P': THIN, 'NEW': THIN} and 'rail widths' in r.stdout,
   f'9. ...which the last step draws with its own nets: {w}')
with open(out[:-10] + '.kicad_pro', encoding='utf-8') as f:
    ok(not json.load(f)['kicad_routing_tools'].get('deferred_audits'), '9. ...and clears the record')

# ---- 10
with contextlib.redirect_stdout(io.StringIO()):
    p = parse_kicad_pcb(src)
ids = {n.name: i for i, n in p.nets.items()}
config = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=THIN, clearance=GAP,
                         power_net_widths={ids['RAIL']: WANT})
laid = make_seg(5, 12, 9, 12, net_id=ids['RAIL'], width=THIN)
p.segments = p.segments + [laid]
before = [s for s in p.segments if s is not laid]
rd = {'results': [{'new_segments': [laid], 'new_vias': []}]}


def model(rd):
    gone = {id(s) for s in rd.get('segments_to_remove') or ()}
    segs = [s for s in before if id(s) not in gone] + [s for r in rd['results'] for s in r['new_segments']]
    return {i: [s for s in segs if s.net_id == i] for i in ids.values()}, {}


with contextlib.redirect_stdout(io.StringIO()):
    rec = rt._late_rail_widths(p, '', True, rd, model, None, {'RAIL': WANT}, False, config, src)
ship = sorted((s.start_y, s.width) for s in model(rd)[0][ids['RAIL']])
ok(rec['tracks'] == 2 and ship == [(10.0, WANT), (12.0, WANT)] and len(rd['segments_to_remove']) == 1
   and [s.width for s in rd['results'][0]['new_segments']] == [WANT] and laid.width == THIN,
   f'10. the GUI\'s write model: the input track replaced, the run\'s own redrawn -- {ship}')
from improvement_gate import copper_signature  # noqa: E402
seen = copper_signature(before, [], lambda i: p.nets[i].name)
rd2, own2 = {'results': [{'new_segments': [laid], 'new_vias': []}]}, {'RAIL': WANT}
with contextlib.redirect_stdout(io.StringIO()):
    rt._late_rail_widths(p, '', True, rd2, model, seen, own2, True, config, src)
ship = sorted((s.start_y, s.width) for s in model(rd2)[0][ids['RAIL']])
ok(ship == [(10.0, THIN), (12.0, WANT)], f'10. ...and under --keep-input-copper only the run\'s own -- {ship}')

# ---- 11
from kicad_parser import BoardInfo  # noqa: E402
import pour_cost  # noqa: E402
box = lambda x0, y0, x1, y1: [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]       # noqa: E731


def poured(strap, loads):
    vias = [make_via(10, 10), make_via(26, 10), make_via(27, 11)]
    pads = [make_pad(1, 26 + i, 14, ref=f'C{i}', net_name='RAIL') for i in range(loads)]
    segs = [make_seg(27, 11, q.global_x, q.global_y, width=0.1) for q in pads]
    segs += [make_seg(26, 10, 18, 10, layer='B.Cu', width=strap), make_seg(18, 10, 10, 10, layer='B.Cu', width=0.3)]
    return make_pcb(nets={1: make_net(1, 'RAIL', pads=pads)}, segments=segs, vias=vias, pads_by_net={1: pads},
                    board_info=BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 31: 'B.Cu'},
                                         copper_layers=['F.Cu', 'In1.Cu', 'B.Cu'], board_bounds=(0, 0, 40, 20)))


FILL = {('RAIL', 'In1.Cu'): [box(0, 0, 20, 20), box(24, 8, 28, 12)]}
row = pour_cost.narrowest_strap(poured(0.12, 3), FILL, ['RAIL'])
ok(row == dict(net='RAIL', width_mm=0.12, loads=3, area_mm2=16.0, pieces=1, unjoined=0),
   f'11. three loads on the smaller piece, held by the narrowest of the tracks between -- {row}')
ok(pour_cost.narrowest_strap(poured(0.12, 2), FILL, ['RAIL']) is None, '11. two loads: a tap\'s piece, not named')
ok(pour_cost.narrowest_strap(poured(0.12, 3), {('RAIL', 'In1.Cu'): [box(0, 0, 40, 20)]}, ['RAIL']) is None,
   '11. a whole pour: none')

td_.cleanup()
print(f'FAILED: {len(fails)}' if fails else 'PASSED')
sys.exit(1 if fails else 0)
