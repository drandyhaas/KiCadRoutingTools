#!/usr/bin/env python3
"""A supply load cut off its island joined WHERE IT STANDS by its way into the island, and the fab escalation not
spent on it (route_bus._cut_box, route_bus._clip_box, field_ties.way, field_ties.ways, route_bus._cut_ties).

  python3 tests/test_622_supply_cut_way.py

A group's lanes pinched a supply island off at a neck between two vias: one decoupling capacitor's pad stood a
millimetre from the rest of the island, the tie pass found it no tie at four sizes, and the whole group was routed
again a rung down for it. Three things were wrong, and each is a section here:

1. _cut_box: the balls' piece's fill is ONE ring that runs in to each via's hole and back -- no valid polygon -- and
   read as an area it was left out, the distance to it came out none and the box was the pad's own. Read by its ring
   the box reaches into the piece; a load whose copper stands over the piece is no distance from it.
2. _clip_box: the fill handed on with the box is that fill inside the box -- every point of the box reads in or out of
   it as it does of the whole ring, holes and all.
3. field_ties.way: the run from the pad to the fill is measured, not rastered -- it takes a neck that is an exact fit
   for the track, by a via of its own net, laying no new via; it takes none 0.2 um too narrow, though the grid points
   either side of the narrowest place have room; a new via stands only where it clears every layer's copper; and
   every track and via it lays clears the other nets' copper, measured here apart from the search. Another net's
   pour is no wall, but the run goes round one it can go round, and across one it cannot by the shortest crossing.
4. field_ties.ways: a second load of the island ends on the first one's way rather than laying its run again; the
   pours a way is priced over are the OTHER nets', never its own.
5. _cut_ties: a load with a way is tied by it and the pass not run; graded not clean, the same rung is tried by the
   pass alone; a load with no way goes to the pass, the others' ways kept; every try is graded at the sizes the group
   stands at.
"""
import contextlib
import math
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import field_ties as ft  # noqa: E402
import route_bus as rb  # noqa: E402
import rules  # noqa: E402
from kicad_parser import BoardInfo  # noqa: E402
from shapely.geometry import LineString, Point  # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via  # noqa: E402

fails = []


def check(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


V_, X_ = 1, 2
NETS = {V_: make_net(V_, 'V'), X_: make_net(X_, 'X')}
INFO = BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'In1.Cu', 'B.Cu'])

# ---- 1. _cut_box: a fill that is a fractured ring
load = make_pad(V_, 10.0, 10.0, ref='C1', num='2', net_name='V', size_x=0.4, size_y=0.4, layers=('B.Cu',))
# (a square with a via's hole in it, as KiCad writes one: up the left side, in along y = 10 to the hole, round it,
# back out along the same line)
RING = [(12.0, 9.0), (14.0, 9.0), (14.0, 11.0), (12.0, 11.0), (12.0, 10.0), (12.8, 10.0), (12.8, 10.2), (13.2, 10.2),
        (13.2, 9.8), (12.8, 9.8), (12.8, 10.0), (12.0, 10.0)]
clusters = [{'pads': [load], 'points': [(10.0, 10.0, 'B.Cu'), (10.4, 10.0, 'F.Cu')], 'islands': [0]},
            {'pads': [], 'points': [], 'islands': [1]}]
il = [('In1.Cu', [(9.8, 9.8), (10.6, 9.8), (10.6, 10.2), (9.8, 10.2)]), ('In1.Cu', RING)]
r_ = types.SimpleNamespace(via_size=0.3, clearance=0.1, grid=0.025)
box = rb._cut_box(load, clusters, il, [RING], r_)
g = 1.4 + 0.3 + 0.1 + 0.05
want = [round(9.8 - g, 3), round(9.8 - g, 3), round(10.6 + g, 3), round(10.2 + g, 3)]
check(box == want and box[2] > 12.0,
      f'1. the balls\' piece a fractured ring: the box still grows by the distance to it and reaches into it -- {box} '
      f'(want {want})')
over = [{'pads': [load], 'points': [(10.0, 10.0, 'B.Cu'), (13.5, 10.5, 'B.Cu')], 'islands': []},
        {'pads': [], 'points': [], 'islands': [0]}]
box = rb._cut_box(load, over, [('In1.Cu', RING)], [RING], r_)
g = 0.3 + 0.1 + 0.05
check(box == [round(10.0 - g, 3), round(10.0 - g, 3), round(13.5 + g, 3), round(10.5 + g, 3)],
      f'1. a load whose copper stands over the balls\' piece is no distance from it -- {box}')

# ---- 2. _clip_box
clip = getattr(rb, '_clip_box', None)
if clip is None:
    check(False, '2. the balls\' piece\'s fill inside the box is handed on with it (route_bus._clip_box)')
else:
    cb_ = (12.5, 9.5, 13.5, 10.6)                 # inside the ring on all four sides, the hole and its slit in it
    got = clip(RING, cb_, 0.025)
    pts = [(12.5 + 0.05 * i + 0.012, 9.5 + 0.05 * j + 0.013) for i in range(20) for j in range(22)]
    same = all(rb._in_poly_(q, RING) == rb._in_poly_(q, [tuple(v) for v in got]) for q in pts)
    some = any(rb._in_poly_(q, RING) for q in pts) and not all(rb._in_poly_(q, RING) for q in pts)
    check(bool(got) and same and some,
          f'2. every point of the box reads in or out of the clipped fill as of the whole ring, its hole too -- '
          f'{len(got)} points')
    check(min(v[0] for v in got) >= 12.5 - 0.025 - 1e-9 and max(v[0] for v in got) <= 13.5 + 0.025 + 1e-9
          and min(v[1] for v in got) >= 9.5 - 0.025 - 1e-9 and max(v[1] for v in got) <= 10.6 + 0.025 + 1e-9,
          '2. ...and nothing of it lies past the box and a grid step, on any side')
    check(clip(RING, (5.0, 5.0, 6.0, 6.0)) == [], '2. a box the fill is not in: nothing')


# ---- 3. field_ties.way
def with_rules(fn, **kw):
    saved = rules.active
    r = dict(grid=0.025, fan_track=0.15, clearance=0.1, via_size=0.45, via_drill=0.2, hole_to_hole=0.25,
             edge_clearance=None)
    r.update(kw)
    rules.active = lambda: types.SimpleNamespace(**r)
    try:
        return fn()
    finally:
        rules.active = saved


def measured(got, pcb, net, clr=0.1):
    """the copper `got` (a way's) against every other net's on `pcb`, each gap measured apart from the search: the
    smallest shortfall of a clearance (mm; <= 0 where all are kept)"""
    cu = list(pcb.board_info.copper_layers)
    worst = -1.0
    for L in cu:
        walls = [(LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]), s.width / 2) for s in pcb.segments
                 if s.net_id != net and s.layer == L]
        walls += [(Point(v.x, v.y), v.size / 2) for v in pcb.vias if v.net_id != net]
        mine = [(LineString([t['start'], t['end']]), t['width'] / 2) for t in got['tracks'] if t['layer'] == L]
        mine += [(Point(v['x'], v['y']), v['size'] / 2) for v in got['vs']]
        for a, ra in mine:
            for b, rb_ in walls:
                worst = max(worst, ra + rb_ + clr - a.distance(b))
    return worst


def chained(got, start):
    """whether the way's tracks run on from `start`, each from where the one before ended"""
    at = start
    for t in got['tracks']:
        if math.hypot(t['start'][0] - at[0], t['start'][1] - at[1]) > 1e-6:
            return False
        at = t['end']
    return True


def neck(dx=0.0, dy=0.0):
    """a load on the back, a via of its net beside it, and across every layer a wall of another net's tracks with one
    neck in it on the inner layer -- between two of that net's vias 0.8 apart less `dx`, their centres `dy` off the
    grid -- the island's fill beyond it"""
    pad = make_pad(V_, 10.02, 10.012, ref='C1', num='2', net_name='V', size_x=0.5, size_y=0.5, layers=('B.Cu',))
    y = 10.5 + dy
    vias = [make_via(10.9, 10.1, net_id=V_, size=0.45, drill=0.2),
            make_via(10.5 + dx / 2, y, net_id=X_, size=0.45, drill=0.2),
            make_via(11.3 - dx / 2, y, net_id=X_, size=0.45, drill=0.2)]
    segs = [make_seg(8.0, y, 14.0, y, layer=L, net_id=X_, width=0.15) for L in ('F.Cu', 'B.Cu')]
    segs += [make_seg(8.0, y, 10.5, y, layer='In1.Cu', net_id=X_, width=0.15),
             make_seg(11.3, y, 14.0, y, layer='In1.Cu', net_id=X_, width=0.15)]
    pcb = make_pcb(nets=NETS, segments=segs, vias=vias, board_info=INFO,
                   footprints={'C1': types.SimpleNamespace(pads=[pad])})
    fill = [('In1.Cu', [(9.5, 10.9), (12.5, 10.9), (12.5, 12.0), (9.5, 12.0)])]
    return pcb, pad, (9.0, 9.4, 13.0, 12.4), fill


way = getattr(ft, 'way', None)
if way is None:
    check(False, '3. a load cut off its island has a way into it laid (field_ties.way)')
else:
    pcb, pad, bx, fill = neck()
    got = with_rules(lambda: way(pcb, pad, bx, fill))
    inner = [t for t in got['tracks'] if t['layer'] == 'In1.Cu']
    through = any(abs(t['start'][0] - 10.9) < 1e-6 and abs(t['end'][0] - 10.9) < 1e-6
                  and min(t['start'][1], t['end'][1]) < 10.5 < max(t['start'][1], t['end'][1]) for t in inner)
    check(not got.get('why') and through and got['vs'] == [],
          f'3. a neck that is an exact fit for the track is taken, by the via of the load\'s own net, no new via -- '
          f'{got.get("why") or [(t["layer"], t["start"], t["end"]) for t in got["tracks"]]}')
    if not got.get('why'):
        end = got['tracks'][-1]['end']
        check(chained(got, (10.02, 10.012)) and got['tracks'][-1]['layer'] == 'In1.Cu'
              and rb._in_poly_(end, fill[0][1]) and got['tracks'][0]['layer'] == 'B.Cu',
              f'3. the run starts at the pad\'s centre on its layer, each track from the last one\'s end, and ends '
              f'inside the fill on the fill\'s layer -- {end}')
        at_via = lambda q: math.hypot(q[0] - 10.9, q[1] - 10.1) < 1e-6      # noqa: E731
        check(any(t['layer'] == 'B.Cu' and at_via(t['end']) for t in got['tracks']) and at_via(inner[0]['start']),
              '3. the layer changes at the net\'s own via: the back\'s track ends on it, the inner one starts there')
        check(measured(got, pcb, V_) <= 1e-6 and all(abs(t['width'] - 0.15) < 1e-9 for t in got['tracks']),
              f'3. every track at the tie\'s width and clear of the other net\'s copper, measured apart from the '
              f'search -- shortfall {measured(got, pcb, V_):.6f}')
        check(abs(got['length'] - sum(math.hypot(t['end'][0] - t['start'][0], t['end'][1] - t['start'][1])
                                      for t in got['tracks'])) < 1e-3, '3. its length is the tracks\'')
    pcb, pad, bx, fill = neck(dx=0.0002, dy=0.0125)
    got = with_rules(lambda: way(pcb, pad, bx, fill))
    check(bool(got.get('why')) and got['tracks'] == [] and got['vs'] == [],
          f'3. a neck 0.2 um too narrow, its narrowest place between two grid points that each have room: no way, and '
          f'the reason said -- {got.get("why") or [(t["layer"], t["start"], t["end"]) for t in got["tracks"]]}')
    got = with_rules(lambda: way(pcb, pad, bx, fill), fan_track=0.12)
    check(not got.get('why') and measured(got, pcb, V_) <= 1e-6,
          f'3. ...and the same neck taken by a narrower tie -- {got.get("why")}')
    got = with_rules(lambda: way(pcb, pad, bx, []))
    check(bool(got.get('why')) and got['tracks'] == [], f'3. none of the island\'s fill in the box: no way, the reason '
          f'said -- {got.get("why")}')

    # (a new via: no via of the net, the fill on the inner layer; another net's via beside the pad and its track on
    # the FRONT, a layer the run never takes, across the fill)
    pad = make_pad(V_, 10.0, 10.0, ref='C1', num='2', net_name='V', size_x=0.5, size_y=0.5, layers=('B.Cu',))
    pcb = make_pcb(nets=NETS, vias=[make_via(10.7, 10.0, net_id=X_, size=0.45, drill=0.2)],
                   segments=[make_seg(9.0, 10.0, 12.5, 10.0, layer='F.Cu', net_id=X_, width=0.15)], board_info=INFO,
                   footprints={'C1': types.SimpleNamespace(pads=[pad])})
    fill = [('In1.Cu', [(10.6, 9.4), (12.0, 9.4), (12.0, 10.6), (10.6, 10.6)])]
    got = with_rules(lambda: way(pcb, pad, (9.0, 9.0, 12.5, 11.0), fill))
    check(not got.get('why') and len(got['vs']) == 1 and measured(got, pcb, V_) <= 1e-6,
          f'3. no via of its net to change layer at: ONE new via, clear of every layer\'s copper -- the front\'s track '
          f'too, which the run never meets -- {got.get("why") or got["vs"]} shortfall '
          f'{measured(got, pcb, V_) if not got.get("why") else None}')
    if not got.get('why') and got['vs']:
        v = got['vs'][0]
        on = [t for t in got['tracks'] if math.hypot(t['end'][0] - v['x'], t['end'][1] - v['y']) < 1e-6
              or math.hypot(t['start'][0] - v['x'], t['start'][1] - v['y']) < 1e-6]
        check((v['size'], v['drill']) == (0.45, 0.2) and {t['layer'] for t in on} == {'B.Cu', 'In1.Cu'}
              and rb._in_poly_(got['tracks'][-1]['end'], fill[0][1]),
              f'3. ...of the rules\' size, a track of each layer on it, the run ending in the fill -- {v}')
    # (the same board with a hole-to-hole distance no site in the box keeps from the other net's via: no via, no way)
    far = with_rules(lambda: way(pcb, pad, (9.0, 9.0, 12.5, 11.0), fill), hole_to_hole=5.0)
    check(bool(far.get('why')) and far['vs'] == [],
          f'3. a new via\'s hole keeps the board\'s hole-to-hole distance from every other hole -- '
          f'{far.get("why") or far["vs"]}')

    # (another net's pour on the pad's layer, between the pad and the fill: one the run can go round, one it cannot)
    pad = make_pad(V_, 10.0, 10.0, ref='C1', num='2', net_name='V', size_x=0.5, size_y=0.5, layers=('B.Cu',))
    pcb = make_pcb(nets=NETS, board_info=INFO, footprints={'C1': types.SimpleNamespace(pads=[pad])})
    fill = [('B.Cu', [(12.0, 9.0), (13.0, 9.0), (13.0, 11.0), (12.0, 11.0)])]
    bx = (9.0, 9.0, 13.0, 11.0)
    block = [(10.8, 9.6), (11.2, 9.6), (11.2, 10.4), (10.8, 10.4)]
    inside = lambda got, P: any(rb._in_poly_((t['start'][0] + (t['end'][0] - t['start'][0]) * i / 50,      # noqa: E731
                                              t['start'][1] + (t['end'][1] - t['start'][1]) * i / 50), P)
                                for t in got['tracks'] for i in range(51))
    free = with_rules(lambda: way(pcb, pad, bx, fill))
    got = with_rules(lambda: way(pcb, pad, bx, fill, (), [('B.Cu', block)]))
    check(not got.get('why') and not inside(got, block) and got['across'] == 0 and got['length'] > free['length']
          and inside(free, block),
          f'3. another net\'s pour in the straight line: the run goes round it, the longer way -- {got.get("length")} '
          f'mm, {got.get("across")} mm across (no pour there: {free.get("length")} mm)')
    wall = [(10.8, 8.0), (11.2, 8.0), (11.2, 12.0), (10.8, 12.0)]
    got = with_rules(lambda: way(pcb, pad, bx, fill, (), [(L, wall) for L in INFO.copper_layers]))
    check(not got.get('why') and 0.35 <= got['across'] <= 0.5 and abs(got['length'] - free['length']) < 1e-6
          and got['vs'] == [],
          f'3. a pour there is no way round, on any layer, is no wall: crossed, straight across it -- '
          f'{got.get("across")} mm across of {got.get("length")} mm')
    got = with_rules(lambda: way(pcb, pad, bx, fill, (), [('B.Cu', wall)]))
    check(not got.get('why') and got['across'] == 0 and len(got['vs']) == 2,
          f'3. ...and one on the pad\'s layer alone is gone round by another layer -- {len(got.get("vs") or ())} vias')
    got = with_rules(lambda: way(pcb, pad, bx, fill, (), [('In1.Cu', wall)]))
    check(not got.get('why') and got['across'] == 0, '3. a pour on a layer the run is not on costs it nothing')

# ---- 4. field_ties.ways
ways = getattr(ft, 'ways', None)
if ways is None:
    check(False, '4. each cut load given its way in turn (field_ties.ways)')
else:
    pcb, pad, bx, fill = neck()
    pad2 = make_pad(V_, 10.02, 9.6, ref='C2', num='2', net_name='V', size_x=0.3, size_y=0.3, layers=('B.Cu',))
    pcb.footprints['C2'] = types.SimpleNamespace(pads=[pad2])
    laid = []
    saved = (ft._load, ft.relay)
    saved_p = ft._pours
    ft._load, ft.relay = (lambda path: pcb), (lambda board, tracks, vs: laid.append((list(tracks), list(vs))))
    ft._pours = lambda board: {}
    try:
        got = with_rules(lambda: ways('b.kicad_pcb', [('C1.2', bx, fill), ('C2.2', bx, fill), ('C9.9', bx, fill)]))
    finally:
        ft._load, ft.relay = saved
        ft._pours = saved_p
    one = with_rules(lambda: way(neck()[0], pad2, bx, fill))
    check(sorted(got['laid']) == ['C1.2', 'C2.2'] and list(got['none']) == ['C9.9']
          and len(laid) == 1 and laid[0][0] == got['tracks'] and got['segments'] == len(got['tracks']),
          f'4. each load its way, laid on the board once, a load not on the board named -- {got["laid"]} '
          f'{got["none"]}')
    check(got['laid'].get('C2.2', 9.0) < 0.6 * one.get('length', 0.0)
          and not any(t['layer'] == 'In1.Cu' for t in got['tracks'][-2:]),
          f'4. the second load ends on the first one\'s way, not through the neck again -- '
          f'{got["laid"].get("C2.2")} mm (alone {one.get("length")} mm)')
    check(measured(got, pcb, V_) <= 1e-6, '4. both ways clear of the other net\'s copper')
    everywhere = [(8.0, 8.0), (14.0, 8.0), (14.0, 13.0), (8.0, 13.0)]
    acr = {}
    for nm in ('V', 'X'):
        pcb, pad, bx, fill = neck()
        ft._load, ft.relay = (lambda path: pcb), (lambda *a: None)
        ft._pours = lambda board: {(nm, L): [everywhere] for L in INFO.copper_layers}
        try:
            acr[nm] = with_rules(lambda: ways('b.kicad_pcb', [('C1.2', bx, fill)]))['across'].get('C1.2')
        finally:
            ft._load, ft.relay = saved
            ft._pours = saved_p
    check(acr['V'] == 0 and acr['X'] > 0.5,
          f'4. a way is priced over the other nets\' pours, its own net\'s pour free -- {acr}')

# ---- 5. _cut_ties
R0 = types.SimpleNamespace(track=0.15, fan_track=0.12, via_size=0.45, via_drill=0.2, name='R0')
R1 = types.SimpleNamespace(track=0.125, fan_track=0.105, via_size=0.3, via_drill=0.15, name='R1')
pads = {'C1': make_pad(V_, 10.0, 10.0, ref='C1', num='2', net_name='V', layers=('B.Cu',)),
        'C2': make_pad(X_, 20.0, 10.0, ref='C2', num='2', net_name='X', layers=('B.Cu',))}
board_pcb = make_pcb(nets=NETS, footprints={k: types.SimpleNamespace(pads=[p]) for k, p in pads.items()})
FILL = [['In1.Cu', [[11.0, 9.0], [12.0, 9.0], [12.0, 11.0], [11.0, 11.0]]]]


def grade(cut=('C1.2 (V)',), to=True):
    return {'open': [], 'drc': {'n': 0},
            'walled': dict({'walled': [c.split(' ', 1)[0] for c in cut], 'supply_cut': list(cut),
                            'supply_cut_at': {c: [8.0, 8.0, 12.0, 12.0] for c in cut}},
                           **({'supply_cut_to': {c: FILL for c in cut}} if to else {})),
            'plane_balls': {'off': []}, 'router': {'open': []}}


CLEAN = grade(cut=())


def cut_ties(sj, way_of, passes, grades):
    """_cut_ties with the ways, the pass and the grade scripted: `way_of` {'REF.PAD': tracks laid} (a load not in it
    has no way), `passes` [(tracks, vias)] per pass run, `grades` per grade asked. Returns (its result's cut_ties or
    None, the calls in order ['way:R0', 'pass:R0', 'grade:R0' -- the rules each ran under], the pass's (nets, pads,
    boxes) per run, the lines logged)"""
    import copy_board as cb
    calls, asked, said, cur = [], [], [], [None]
    saved = (rb._standing_sizes, rb._ladder, rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, ft._pass,
             ft.floors_to_drawn, cb.copy_board, getattr(ft, 'ways', None))

    @contextlib.contextmanager
    def installed(rr):
        prev, cur[0] = cur[0], rr
        try:
            yield
        finally:
            cur[0] = prev
    name = lambda: cur[0].name if cur[0] is not None else None      # noqa: E731

    def fake_ways(board, loads):
        calls.append(f'way:{name()}')
        tr = [{'width': cur[0].fan_track}] * sum(way_of.get(k, 0) for k, _b, _f in loads)
        return {'tracks': tr, 'vs': [], 'segments': len(tr), 'vias': 0,
                'laid': {k: 1.5 for k, _b, _f in loads if way_of.get(k)},
                'none': {k: 'walled in' for k, _b, _f in loads if not way_of.get(k)}}

    def fake_pass(field, nets_, pads_, wayouts, **kw):
        calls.append(f'pass:{name()}')
        asked.append((list(nets_), [f'{p.component_ref}.{p.pad_number}' for p in pads_], list(kw.get('within') or ())))
        t, v = passes[len(asked) - 1] if len(asked) <= len(passes) else (0, 0)       # (past the script: nothing laid)
        return {'tied': [], 'segments': t, 'vias': v, 'exit': 0, 'tracks': [{'width': cur[0].fan_track}] * t,
                'vs': [{'size': cur[0].via_size, 'drill': cur[0].via_drill}] * v, 'strayed': 0}

    def fake_grade(*a, **k):
        calls.append(f'grade:{name()}')
        n_ = sum(1 for c in calls if c.startswith('grade'))
        return grades[n_ - 1] if n_ <= len(grades) else grade()                      # (past the script: not clean)
    rb._standing_sizes = lambda board, sj_, sizes: (R0, dict(sizes))
    rb._ladder = lambda board, sizes: (R0, 'fab', [R1])
    rb._installed = installed
    rb.parse_kicad_pcb_quiet = lambda path: board_pcb
    rb.board_grade = fake_grade
    ft._pass = fake_pass
    ft.ways = fake_ways
    ft.floors_to_drawn = lambda b, tr, vs: None
    cb.copy_board = lambda s, d: open(d, 'w').write('(kicad_pcb)\n')
    try:
        with tempfile.TemporaryDirectory() as td:
            step_out = os.path.join(td, 'g.kicad_pcb')
            open(step_out, 'w').write('(kicad_pcb)\n')
            got_ = rb._cut_ties(os.path.join(td, 'in.kicad_pcb'), step_out, os.path.join(td, 'g.summary.json'), sj,
                                [('U1', 'U2')], lambda *a: said.append(' '.join(str(x) for x in a)), {})
            return (got_[2]['cut_ties'] if got_ is not None else None), calls, asked, said
    finally:
        (rb._standing_sizes, rb._ladder, rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, ft._pass,
         ft.floors_to_drawn, cb.copy_board) = saved[:8]
        if saved[8] is None:
            if hasattr(ft, 'ways'):
                del ft.ways
        else:
            ft.ways = saved[8]


sj1 = {'grade': grade(), 'buses': [], 'field': None}
got, calls, asked, said = cut_ties(sj1, {'C1.2': 3}, [(0, 0), (0, 0)], [CLEAN])
check(got is not None and got.get('ways') == ['C1.2'] and got['rung'] == 0 and got['tracks'] == 3
      and calls == ['way:R0', 'grade:R0'],
      f'5. a load with a way: tied by it at the standing sizes, the pass not run, the group stands and no rung is '
      f'spent -- {got} {calls}')
got, calls, asked, said = cut_ties(sj1, {'C1.2': 3}, [(2, 0)], [grade(), CLEAN])
check(got is not None and got.get('ways') == [] and got['rung'] == 0 and got['tracks'] == 2
      and calls == ['way:R0', 'grade:R0', 'pass:R0', 'grade:R0'],
      f'5. the way laid and the board not clean: the same rung by the pass alone, on a fresh copy, and that kept -- '
      f'{got} {calls}')
sj2 = {'grade': grade(cut=('C1.2 (V)', 'C2.2 (X)')), 'buses': [], 'field': None}
got, calls, asked, said = cut_ties(sj2, {'C1.2': 3}, [(2, 0)], [CLEAN])
check(got is not None and got.get('ways') == ['C1.2'] and got['tracks'] == 5
      and calls == ['way:R0', 'pass:R0', 'grade:R0'] and asked == [(['X'], ['C2.2'], [[8.0, 8.0, 12.0, 12.0]])]
      and any('C2.2' in s_ and 'no way' in s_ and 'walled in' in s_ for s_ in said),
      f'5. one load with a way, one without: the pass for that one alone -- its net, pad and box -- on the board the '
      f'way is laid on, and why it had none said -- {got} {calls} {asked}')
got, calls, asked, said = cut_ties(sj1, {}, [(0, 0), (2, 0)], [CLEAN])
check(got is not None and got.get('ways') == [] and got['rung'] == 1
      and calls == ['way:R0', 'pass:R0', 'way:R1', 'pass:R1', 'grade:R0'],
      f'5. no load has a way: the pass as before, rung after rung -- and a finer rung\'s ties graded at the sizes the '
      f'group stands at -- {got} {calls}')
got, calls, asked, said = cut_ties({'grade': grade(to=False), 'buses': [], 'field': None}, {'C1.2': 3}, [(2, 0)],
                                   [CLEAN])
check(got is not None and calls == ['pass:R0', 'grade:R0'],
      f'5. a grade that hands on no fill: the pass alone, graded at the standing sizes -- {calls}')

print(f'{"all checks passed" if not fails else f"{len(fails)} FAILED"}')
sys.exit(1 if fails else 0)
