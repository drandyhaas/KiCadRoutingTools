#!/usr/bin/env python3
"""The bus step counts a pocket's ways out against the nets that need them, and ties what an over-full pocket holds
(awx/pocket_ways.py: full, ask, tie, way_out; awx/route_bus._pocket_ties, after the supply ties).

  python3 tests/test_622_pocket_ways.py

A decoupling capacitor between a bus's lanes: its two pads, a rail's and the ground's, in a strip of their layer
between two lanes, closed at one end, a gap one track wide between two of the bus's vias at the other, the lanes of
the other layers across it at their pitch so that no via of the chain's size fits inside. The step's walls tests ask
each pad alone, at the finest a later step draws, and read both free: each has its way out, the same one. The chain's
route step gave the gap to whichever pad it asked first, and the other net shipped open.

On a board of its own -- four layers, the ground poured on the first inner one, the rail not poured:

1. witness: the cage test, the pocket test and the via-site test read both pads free (what main says of the board);
2. the question at the chain's sizes names the part: two nets, a way for one; the pad left and the poured net named;
3. controls, each one fact changed -- a second gap (the strip open at its far end), a place for a via of the chain's
   inside the strip, both pads one net, the ground pad already joined by copper: none is over-full;
4. with a via of the finest rung's the same strip has its two ways (the one place between the lanes a small via fits);
5. the guard: the gap closed by one more via, the rail pad is caged at the chain's sizes -- the gap is the strip's
   one way out (else BROKEN TEST);
6. the ties: at the chain's via no tie inside the strip; at a finer rung's the ground pad is tied INSIDE it -- a stub
   and a via, short of the gap -- and the rail pad given its way out through the gap, a track and no via, to the
   place past it a via of the chain's fits;
7. the stage (_pocket_ties): the standing sizes tried first, then the rung below for those ties alone, the project's
   minimums lowered to what was drawn, the board graded and kept, both pads tied, nothing named walled;
8. a tie the board grades worse with is not kept, and the pocket is named: the pad left in the grade's `walled` and
   `full`;
9. no place for a via inside the strip at any rung: nothing laid, the pad named walled;
10. what the stage teaches the next lay (`first`): the poured pad of a pocket still over-full that the lanes made --
    none where every pad was tied, none where the board came with the pocket.
"""
import contextlib
import copy
import json
import math
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
os.environ.pop('AWX_RULES', None)
import field_ties as ft  # noqa: E402
import route_bus as rb  # noqa: E402
import rules  # noqa: E402
from kicad_parser import BoardInfo, Segment, Via  # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via  # noqa: E402

fails = []


def check(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


CU4 = BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 2: 'In2.Cu', 31: 'B.Cu'},
                copper_layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, 20.0, 20.0))
RAIL, GND, B1 = 1, 2, 3
CHAIN = (0.1, 0.45, 0.1)                # (track, via, clearance): the sizes the chain routes at
FINE = (0.1, 0.25, 0.1)                 # ...with the finest rung's via
GAP_X, GAP_Y = 10.0, 8.0                # the gap: between two vias 0.8 mm apart, 0.45 wide -- 0.35 mm, one track
ACROSS = {'fine': [8.1, 8.5, 8.9, 9.3, 9.7, 10.3, 10.7, 11.1, 11.5],            # one place a 0.25 via fits: y 10.0
          'none': [8.1, 8.5, 8.9, 9.3, 9.7, 10.1, 10.5, 10.9, 11.3, 11.7],      # none at any size
          'room': [8.1, 8.5, 8.9, 9.3, 10.7, 11.1, 11.5]}                       # a 0.45 via fits at y 10.0


def board(across='fine', closed=True, pad2=GND, joined=False, plug=False):
    """the capacitor C1 on F.Cu: pad 1 the rail at (10.0, 10.0), pad 2 the ground at (10.0, 10.6), 0.3 mm square; U1
    far off holds each net's other pad. The bus: on F.Cu a lane at x 9.6 from its via at (9.6, 8.0) down to y 11.6
    and (`closed`) across to x 10.8, a lane at x 10.8 from y 7.0 to 11.6, a via at (10.4, 8.0); on the two other
    signal layers lanes across the strip at the heights ACROSS[`across`]. `pad2`: the second pad's net; `joined`: a
    via of the ground in its pad; `plug`: one more bus via in the gap"""
    nm = {RAIL: 'RAIL', GND: 'GND'}
    pads = {'C1': [make_pad(RAIL, 10.0, 10.0, ref='C1', num='1', net_name='RAIL', size_x=0.3, size_y=0.3),
                   make_pad(pad2, 10.0, 10.6, ref='C1', num='2', net_name=nm[pad2], size_x=0.3, size_y=0.3)],
            'U1': [make_pad(RAIL, 3.0, 3.0, ref='U1', num='1', net_name='RAIL'),
                   make_pad(GND, 3.0, 4.0, ref='U1', num='2', net_name='GND')]}
    nets = {RAIL: make_net(RAIL, 'RAIL', pads=[]), GND: make_net(GND, 'GND', pads=[])}
    segs = [make_seg(9.6, 8.0, 9.6, 11.6, net_id=B1, layer='F.Cu', width=0.1),
            make_seg(10.8, 7.0, 10.8, 11.6, net_id=B1 + 1, layer='F.Cu', width=0.1)]
    if closed:
        segs.append(make_seg(9.6, 11.6, 10.8, 11.6, net_id=B1, layer='F.Cu', width=0.1))
    vias = [make_via(9.6, 8.0, net_id=B1, size=0.45, drill=0.25),
            make_via(10.4, 8.0, net_id=B1 + 2, size=0.45, drill=0.25)]
    if plug:
        vias.append(make_via(GAP_X, GAP_Y, net_id=B1 + 2, size=0.45, drill=0.25))
    n = B1 + 3
    for y in ACROSS[across]:
        for L in ('In2.Cu', 'B.Cu'):
            segs.append(make_seg(8.0, y, 12.0, y, net_id=n, layer=L, width=0.1))
        n += 1
    if joined:
        vias.append(make_via(10.0, 10.6, net_id=GND, size=0.25, drill=0.15))
    for i in range(B1, n):
        nets[i] = make_net(i, f'B{i}', pads=[])
    fps = {r: types.SimpleNamespace(reference=r, pads=ps) for r, ps in pads.items()}
    for ps in pads.values():
        for p in ps:
            nets[p.net_id].pads.append(p)
    zones = [types.SimpleNamespace(net_id=GND, net_name='GND', layer='In1.Cu',
                                   polygon=[(0.5, 0.5), (19.5, 0.5), (19.5, 19.5), (0.5, 19.5)])]
    return make_pcb(nets=nets, footprints=fps, segments=segs, vias=vias, board_info=CU4, zones=zones)


def bus_of(pcb):
    return sorted(n.name for i, n in pcb.nets.items() if i >= B1)


PROJ = os.path.join(ROOT, 'tests', 'no_such_board.kicad_pcb')       # (no project beside it: nothing protected)
FILL = {('GND', 'In1.Cu'): [[(0.5, 0.5), (19.5, 0.5), (19.5, 19.5), (0.5, 19.5)]]}
C1 = {'C1': ['1', '2']}

pcb = board()
names = bus_of(pcb)
fixed = rb._fixed_nets(pcb, PROJ, set(names))
rung = rb._cage_rung(pcb)

# ---- 5. the guard: the gap is the strip's one way out
if rb._caged_on(pcb, {'C1': ['1']}, fixed, CHAIN, grid=False) or \
        not rb._caged_on(board(plug=True), {'C1': ['1']}, fixed, CHAIN, grid=False):
    print('BROKEN TEST: the rail pad should be free through the gap at the chain\'s sizes and caged with the gap '
          f'plugged -- free {rb._caged_on(pcb, {"C1": ["1"]}, fixed, CHAIN, grid=False)}, plugged '
          f'{rb._caged_on(board(plug=True), {"C1": ["1"]}, fixed, CHAIN, grid=False)}')
    sys.exit(2)
check(True, '5. the guard: the rail pad is free through the gap and caged with it plugged')

# ---- 1. witness: the walls tests as they stand read both pads free
check(rb._caged_on(pcb, C1, fixed, rung, grid=False) == [],
      f'1. witness: the cage test reads both pads free at the finest rung {rung}')
check(rb._pocketed(pcb, C1, fixed, rung) == [] and rb._sites_closed(pcb, C1, fixed, rung) == [],
      '1. ...and so do the pocket test and the via-site test')

try:
    import pocket_ways as pw
except ImportError as exc:
    check(False, f'2. awx/pocket_ways.py: the pocket\'s ways counted against its nets -- no such question ({exc}); '
                 'the part is handed on with one way out for two nets')
    print(f'FAILED: {len(fails)}')
    sys.exit(1)

# ---- 2. the question at the chain's sizes
got = pw.full(pcb, PROJ, ['U1'], names, CHAIN)
pk = got[0] if got else {}
check(len(got) == 1 and pk.get('ref') == 'C1' and pk.get('layer') == 'F.Cu'
      and pk.get('nets') == {'RAIL': ['C1.1'], 'GND': ['C1.2']},
      f'2. the question names the part: {[(g["ref"], g["layer"], g["nets"]) for g in got]}')
check(len(pk.get('served') or ()) == 1 and len(pk.get('left') or ()) == 1 and len(pk.get('pads') or ()) == 1,
      f'2. ...a way for one of its two nets: served {pk.get("served")}, left {pk.get("left")} ({pk.get("pads")})')
check(pk.get('poured') == ['GND'], f'2. ...its poured net named -- {pk.get("poured")}')

# ---- 3. the controls
for what, b in (('the strip open at its far end (a second gap)', board(closed=False)),
                ('a place for a via of the chain\'s inside the strip', board(across='room')),
                ('both pads one net', board(pad2=RAIL)),
                ('the ground pad joined by copper already', board(joined=True))):
    r = pw.full(b, PROJ, ['U1'], bus_of(b), CHAIN)
    check(r == [], f'3. not over-full with {what} -- {[(g["ref"], g["left"]) for g in r]}')

# ---- 4. the finest rung's via
r = pw.full(pcb, PROJ, ['U1'], names, FINE)
check(r == [], f'4. with a 0.25 mm via the strip has its two ways -- {[(g["ref"], g["left"]) for g in r]}')
r = pw.full(board(across='none'), PROJ, ['U1'], names + ['B13'], FINE)
check(len(r) == 1, '4. ...and with no place between the lanes for any via it is over-full at that size too')


# ---- 6. the ties
def sized(fn, **kw):
    saved = rules.active
    r_ = dict(fan_track=0.1, track=0.1, clearance=0.1, via_size=0.45, via_drill=0.25, grid=0.025, hole_to_hole=0.2,
              edge_clearance=None)
    r_.update(kw)
    rules.active = lambda: types.SimpleNamespace(**r_)
    try:
        return fn()
    finally:
        rules.active = saved


t0 = sized(lambda: pw.tie(pcb, pk, FILL, 0.1, 0.45, 0.25))
check(not t0['tied'] and 'C1.2' in t0['none'], f'6. at the chain\'s via no tie inside the strip -- {t0["none"]}')
t1 = sized(lambda: pw.tie(pcb, pk, FILL, 0.1, 0.45, 0.25), via_size=0.25, via_drill=0.15, fan_track=0.09)
v = t1['vs'][0] if t1['vs'] else None
check('C1.2' in t1['tied'] and len(t1['vs']) == 1 and v['size'] == 0.25, f'6. at a 0.25 via the ground pad is tied '
      f'-- {t1["tied"]}, via {v and (v["x"], v["y"], v["size"])}, why not {t1["none"]}')
inside = v is not None and 9.6 < v['x'] < 10.8 and GAP_Y < v['y'] < 11.6 and \
    all(t['layer'] == 'F.Cu' and min(t['start'][1], t['end'][1]) > GAP_Y for t in t1['tracks'])
check(inside, '6. ...INSIDE the strip: its via between the two lanes, its stub short of the gap')
w1 = sized(lambda: pw.way_out(t1['board'], pk, FILL, 0.55)) if t1.get('board') is not None else {}
ys = [q[1] for t in w1.get('tracks') or () for q in (t['start'], t['end'])]
check('C1.1' in (w1.get('joined') or {}) and not w1.get('vs') and ys and min(ys) < GAP_Y - 0.3
      and all(t['layer'] == 'F.Cu' for t in w1['tracks']),
      f'6. the rail pad given its way out: a track through the gap to the via place past it, no via -- '
      f'{w1.get("joined")}, it ends at y {min(ys) if ys else None}, why not {w1.get("none")}')
through = [t for t in w1.get('tracks') or ()
           if min(t['start'][1], t['end'][1]) < GAP_Y < max(t['start'][1], t['end'][1])]
check(len(through) == 1 and abs(through[0]['start'][0] - GAP_X) < 0.06 and abs(through[0]['end'][0] - GAP_X) < 0.06,
      f'6. ...it crosses the vias\' line in the gap -- {[(t["start"], t["end"]) for t in through]}')


# ---- 7-9. the stage, its files and graders stood in for
def bare(b):
    """the board `b` as it came to the step: without the bus's copper"""
    p_ = copy.copy(b)
    p_.segments = [s_ for s_ in b.segments if s_.net_id < B1]
    p_.vias = [v_ for v_ in b.vias if v_.net_id < B1]
    return p_


def stage(b0, grade_of, rungs=((0.09, 0.3, 0.15), (0.08, 0.25, 0.15)), came=None):
    """_pocket_ties on the board `b0`, the group's board a name in a temporary directory: the boards kept in memory
    by path (copy_board, relay and the parsers stood in), the ladder `rungs` [(track, via, drill)] below the chain's
    sizes, the grade `grade_of(pcb)`, `came` the board the group came in with (`b0` without the bus's copper unless
    given). -> (the stage's answer, the boards, the log, the floors lowered, the sizes each tie was searched at)"""
    import copy_board as cb
    def R(tr, vi, dr):
        return types.SimpleNamespace(track=tr, fan_track=tr, clearance=0.1, via_size=vi, via_drill=dr, grid=0.025,
                                     hole_to_hole=0.2, edge_clearance=None)
    rules0, below = R(0.1, 0.45, 0.25), [R(*r_) for r_ in rungs]
    boards, said, floors = {}, [], []

    @contextlib.contextmanager
    def installed(rr):
        saved = rules.active
        rules.active = lambda: rr
        try:
            yield
        finally:
            rules.active = saved

    def relay(path, tracks, vs):
        p_ = boards[path]
        p_.segments = list(p_.segments) + [Segment(t['start'][0], t['start'][1], t['end'][0], t['end'][1], t['width'],
                                                   t['layer'], t['net_id']) for t in tracks]
        p_.vias = list(p_.vias) + [Via(v_['x'], v_['y'], v_['size'], v_['drill'], list(v_['layers']), v_['net_id'])
                                   for v_ in vs]

    def clone(src, dst):
        p_ = copy.copy(boards[src])
        p_.segments, p_.vias = list(boards[src].segments), list(boards[src].vias)
        boards[dst] = p_
    saved = (rb._standing_sizes, rb._ladder, rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, rb._tie_gate,
             ft._load, ft._pours, ft.relay, ft.floors_to_drawn, cb.copy_board)
    with tempfile.TemporaryDirectory() as td:
        step = os.path.join(td, 'g.kicad_pcb')
        boards[step] = b0
        boards[os.path.join(td, 'in.kicad_pcb')] = came if came is not None else bare(b0)
        with open(os.path.join(td, 'bus.json'), 'w') as f:
            json.dump(dict(routed=bus_of(b0)), f)
        sj = dict(grade=grade_of(b0), buses=[dict(src='U1', dest='U2', summary=os.path.join(td, 'bus.json'))])
        rb._standing_sizes = lambda board_, sj_, sizes_: (rules0, dict(sizes_))
        rb._ladder = lambda board_, sizes_: (rules0, 'fab', below)
        rb._installed = installed
        rb.parse_kicad_pcb_quiet = lambda path: boards[path]
        rb.board_grade = lambda board_, routed, *a_, **k_: grade_of(boards[routed])
        rb._tie_gate = lambda board_, base, tied, tracks, vs, g, g0, names_, **k_: (tracks, vs, [])
        ft._load = lambda path: boards[path]
        ft._pours = lambda path: FILL
        ft.relay = relay
        ft.floors_to_drawn = lambda path, tracks, vs: floors.append(
            (min([t['width'] for t in tracks], default=None), min([v_['size'] for v_ in vs], default=None)))
        cb.copy_board = clone
        try:
            out = rb._pocket_ties(os.path.join(td, 'in.kicad_pcb'), step, os.path.join(td, 'g.json'), sj,
                                  [('U1', 'U2')], said.append, {})
            return out, dict(boards), said, floors, step
        finally:
            (rb._standing_sizes, rb._ladder, rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, rb._tie_gate,
             ft._load, ft._pours, ft.relay, ft.floors_to_drawn, cb.copy_board) = saved


CLEAN = lambda b: dict(open=[], drc=dict(n=0), walled=dict(walled=[]))       # noqa: E731
if not hasattr(rb, '_pocket_ties'):
    check(False, '7. route_bus._pocket_ties: the stage after the supply ties -- no such stage')
else:
    (out, js, sj2), boards, said, floors, step = stage(board(), CLEAN)
    rec = sj2.get('pocket_ties') or {}
    b2 = boards.get(out)
    new_v = [v_ for v_ in b2.vias if v_.net_id in (RAIL, GND)]
    check(out != step and rec.get('tied') == ['C1.1', 'C1.2'] and rec.get('full') == [],
          f'7. the stage ties both pads and hands on the tied board -- tied {rec.get("tied")}, full {rec.get("full")}')
    check(rec.get('rung') == 1 and len(new_v) == 1 and new_v[0].net_id == GND and new_v[0].size == 0.3,
          f'7. ...at the first rung below the chain\'s sizes, for those ties alone: rung {rec.get("rung")}, the '
          f'ground\'s via {[(v_.x, v_.y, v_.size) for v_ in new_v]}')
    check(any('no tie inside its pocket at track 0.1 via 0.45/0.25' in s for s in said),
          '7. ...the standing sizes tried first, and said to have no place')
    check(bool(floors) and floors[-1][1] == 0.3, f'7. ...the project\'s minimums lowered to what was drawn -- {floors}')
    check(sj2['grade']['walled']['walled'] == [] and not sj2['grade']['walled'].get('full'),
          '7. ...nothing named walled in')
    check(pw.full(b2, PROJ, ['U1'], names, CHAIN) == [], '7. ...and the tied board asked again is not over-full')
    check(rec.get('first') == [], f'10. every pad tied: the next lay is taught nothing -- {rec.get("first")}')

    # ---- 8. a tie the board grades worse with
    worse = lambda b: dict(open=['RAIL'] if any(v_.net_id == GND for v_ in b.vias) else [], drc=dict(n=0),  # noqa: E731
                           walled=dict(walled=[]))
    (out, js, sj2), boards, said, floors, step = stage(board(), worse)
    rec = sj2.get('pocket_ties') or {}
    check(out == step and rec.get('tied') == [] and any('NOT KEPT' in s for s in said),
          f'8. a tie the board grades worse with is not kept -- out {os.path.basename(out)}, tied {rec.get("tied")}')
    check(sj2['grade']['walled']['walled'] == ['C1.2'] and sj2['grade']['walled'].get('full') == ['C1.2 (GND)']
          and any('WALLED IN' in s for s in said),
          f'8. ...and the pocket is named: {sj2["grade"]["walled"]}')

    # ---- 9. no place for a via inside the strip at any rung
    (out, js, sj2), boards, said, floors, step = stage(board(across='none'), CLEAN)
    rec = sj2.get('pocket_ties') or {}
    laid = [s for s in boards[step].segments if s.net_id in (RAIL, GND)] + \
        [v_ for v_ in boards[step].vias if v_.net_id in (RAIL, GND)]
    check(out == step and not laid and rec.get('tied') == [] and rec.get('tracks') == 0 and rec.get('vias') == 0,
          f'9. no via place inside at any rung: nothing laid -- tied {rec.get("tied")}')
    check(sj2['grade']['walled']['walled'] == ['C1.2'] and sj2['grade']['walled'].get('full') == ['C1.2 (GND)'],
          f'9. ...and the pad named walled in: {sj2["grade"]["walled"]}')
    check(math.isfinite(rec.get('secs', math.nan)), '9. ...the record written')

    # ---- 10. what the stage teaches the next lay
    check(rec.get('first') == ['C1.2'],
          f'10. a pocket still over-full that the lanes made: its poured pad is the next lay\'s to tie before the '
          f'lanes -- {rec.get("first")}')
    (out, js, sj2), boards, said, floors, step = stage(board(across='none'), CLEAN, came=board(across='none'))
    rec = sj2.get('pocket_ties') or {}
    check(rec.get('first') == [] and sj2['grade']['walled'].get('full') == ['C1.2 (GND)'],
          f'10. the board came with the pocket: named, and nothing taught -- {rec.get("first")}')

print(f'FAILED: {len(fails)}' if fails else 'PASSED')
sys.exit(1 if fails else 0)
