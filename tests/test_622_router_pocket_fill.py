#!/usr/bin/env python3
"""A route.py run inside the bus step answers for the pockets its routes fill (awx/route_bus.py: pockets_full,
pocket_fill, _router_step).

  python3 tests/test_622_router_pocket_fill.py

After a group's lanes are laid, the step routes the nets the lay left open with route.py -- first, before the fab
escalation, as a cheap repair that stands where it leaves the group clean -- and its router buses after it. Clean was
read as no net open, no violation, no ball walled in. A route laid past a part on its pads' layer can leave the part's
pads fewer ways out than they need at the chain's sizes -- a pocket the step's own measure (pocket_ways.full) names
-- and the round still graded clean: no rung was laid, and the chain shipped the part's nets open.

A capacitor between two of a bus's lanes on its pads' layer (the board of tests/test_622_pocket_ways.py), its strip
open at both ends: a way out for each of its two nets. The router's net R1, between two parts off the bus, is routed
past the strip's far end:

1. guard: the lay holds no over-full pocket; R1's route a tenth of a millimetre past the strip's end closes it, and
   the board then holds one (else BROKEN TEST);
2. pocket_fill: the pads the routed board leaves with no way, beyond those the lay left -- the capacitor's pad; none
   against itself; none where the lay left as many;
3. the router first (_router_step, the group not laid again) on that route, whatever ways are kept: its grade walls the
   pad in, named apart as a pocket's, the record and the log name it, and the group's key is not clean -- the fab
   escalation runs;
4. the same route a millimetre off the strip's end: nothing filled, the round clean;
5. a lay already over-full there (the strip closed by the bus), the route adding nothing: nothing counted;
6. THE WAYS THE LAY LEFT THE POCKET'S PADS ARE KEPT FOR THE ROUND AFTER, every one of them together, each its own net's
   copper in the strip and none across another's; route.py, routing round them, leaves the group clean, and they are
   taken up again, a net of theirs protected before still protected;
7. a round that fills the pocket ranks behind one that fills none (router_round_key);
8. a pad the walls test names already is walled and a lesson as before (made_walls), not one of the pocket's.
"""
import contextlib
import copy
import inspect
import json
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
os.environ.pop('AWX_RULES', None)
import copy_board as cb  # noqa: E402
import kept_ways  # noqa: E402
import pocket_ways as pw  # noqa: E402
import route_bus as rb  # noqa: E402
import rules  # noqa: E402
import whole_route as wr  # noqa: E402
from kicad_parser import BoardInfo  # noqa: E402
from protected_nets import persist_protected_nets, pro_path_for_board, read_protected_nets  # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via  # noqa: E402

fails = []


def check(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


CU4 = BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 2: 'In2.Cu', 31: 'B.Cu'},
                copper_layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, 20.0, 20.0))
RAIL, GND, B1, R1 = 1, 2, 3, 40
CHAIN = (0.1, 0.45, 0.1)                # (track, via, clearance): the sizes the chain routes at
ACROSS = [8.1, 8.5, 8.9, 9.3, 9.7, 10.3, 10.7, 11.1, 11.5]     # the other layers' lanes across the strip
ROUTE_Y = {'near': 11.8, 'far': 12.6}   # R1's run past the strip's far end (the lanes end at y 11.6)


def board(route=None, closed=False):
    """the capacitor C1 on F.Cu between the bus's lanes at x 9.6 and 10.8 (test_622_pocket_ways' strip): its top a
    gap one track wide between two of the bus's vias, its far end open (`closed`: the bus's lane across it); U1 far
    off holds C1's nets' other pads. R1 joins a pad of U3 to a pad of U4, off the bus; `route` its track on F.Cu
    along y ROUTE_Y[route], past the strip's far end"""
    nm = {RAIL: 'RAIL', GND: 'GND', R1: 'R1'}
    pads = {'C1': [make_pad(RAIL, 10.0, 10.0, ref='C1', num='1', net_name='RAIL', size_x=0.3, size_y=0.3),
                   make_pad(GND, 10.0, 10.6, ref='C1', num='2', net_name='GND', size_x=0.3, size_y=0.3)],
            'U1': [make_pad(RAIL, 3.0, 3.0, ref='U1', num='1', net_name='RAIL'),
                   make_pad(GND, 3.0, 4.0, ref='U1', num='2', net_name='GND')],
            'U3': [make_pad(R1, 2.0, 14.0, ref='U3', num='1', net_name='R1')],
            'U4': [make_pad(R1, 18.0, 14.0, ref='U4', num='1', net_name='R1')]}
    nets = {i: make_net(i, n, pads=[]) for i, n in nm.items()}
    segs = [make_seg(9.6, 8.0, 9.6, 11.6, net_id=B1, layer='F.Cu', width=0.1),
            make_seg(10.8, 7.0, 10.8, 11.6, net_id=B1 + 1, layer='F.Cu', width=0.1)]
    if closed:
        segs.append(make_seg(9.6, 11.6, 10.8, 11.6, net_id=B1, layer='F.Cu', width=0.1))
    vias = [make_via(9.6, 8.0, net_id=B1, size=0.45, drill=0.25),
            make_via(10.4, 8.0, net_id=B1 + 2, size=0.45, drill=0.25)]
    n = B1 + 3
    for y in ACROSS:
        for L in ('In2.Cu', 'B.Cu'):
            segs.append(make_seg(8.0, y, 12.0, y, net_id=n, layer=L, width=0.1))
        n += 1
    for i in range(B1, n):
        nets[i] = make_net(i, f'B{i}', pads=[])
    if route:
        y = ROUTE_Y[route]
        segs += [make_seg(2.0, 14.0, 2.0, y, net_id=R1, layer='F.Cu', width=0.1),
                 make_seg(2.0, y, 18.0, y, net_id=R1, layer='F.Cu', width=0.1),
                 make_seg(18.0, y, 18.0, 14.0, net_id=R1, layer='F.Cu', width=0.1)]
    fps = {r: types.SimpleNamespace(reference=r, pads=ps) for r, ps in pads.items()}
    for ps in pads.values():
        for p in ps:
            nets[p.net_id].pads.append(p)
    zones = [types.SimpleNamespace(net_id=GND, net_name='GND', layer='In1.Cu',
                                   polygon=[(0.5, 0.5), (19.5, 0.5), (19.5, 19.5), (0.5, 19.5)])]
    return make_pcb(nets=nets, footprints=fps, segments=segs, vias=vias, board_info=CU4, zones=zones)


def bus_of(pcb):
    return sorted(n.name for i, n in pcb.nets.items() if B1 <= i < R1)


PROJ = os.path.join(ROOT, 'tests', 'no_such_board.kicad_pcb')       # (no project beside it: nothing protected)
RULES0 = types.SimpleNamespace(track=0.1, fan_track=0.1, clearance=0.1, via_size=0.45, via_drill=0.25, grid=0.025,
                               hole_to_hole=0.2, edge_clearance=None)


def clean(*_a, **_k):
    """a board_grade with nothing open, no violation, nothing walled"""
    return {'open': [], 'router': {'open': [], 'walled': [], 'drc': 0}, 'drc': {'n': 0}, 'walled': {'walled': []}}


def open_on(pcb, buses):
    """the nets of `buses` with no track on `pcb` (route_bus.open_on stood in: a router net is laid whole or not)"""
    laid = {pcb.nets[s_.net_id].name for s_ in pcb.segments if s_.net_id in pcb.nets}
    return sorted({n_ for _s, _ds, ns_ in buses for n_ in ns_} - laid)


def router_run(lay, routed, lay_again=False, tested=False, round_ways=None, held=None):
    """_router_step on the group's board `lay` (a board in memory), route.py standing in: every run of it writes
    `routed`. The boards are kept in memory by path, the graders stood in by a clean grade, the route step's plan by
    no verdict -- only the pockets are read off the boards; `tested`: the walls test names the pocket's pad on a board
    R1 is routed on; `round_ways`: the board route.py writes from one with ways kept on it (as `routed` where None).
    `held`: the lay's protected nets. -> (its summary, its record, the log, the ways kept a round [[way]], the ways'
    files taken up -- each with the protected nets of the board left)"""
    boards, said, kept, taken = {}, [], [], []

    @contextlib.contextmanager
    def installed(rr):
        saved = rules.active
        rules.active = lambda: rr
        try:
            yield
        finally:
            rules.active = saved

    def clone(src, dst):
        p_ = copy.copy(boards[src])
        p_.segments, p_.vias = list(boards[src].segments), list(boards[src].vias)
        boards[dst] = p_
        file_of(dst, src)

    def file_of(path, like=None):
        open(path, 'a').close()
        pro = lambda b_: b_[:-len('.kicad_pcb')] + '.kicad_pro'        # noqa: E731
        with open(pro(path), 'w') as f_:
            f_.write(open(pro(like)).read() if like and os.path.isfile(pro(like)) else '{}')

    def write(src, dst, ways):
        clone(src, dst)
        boards[dst].ways = ways
        with open(kept_ways.ways_file(dst), 'w') as f_:
            json.dump({'ways': ways}, f_)
        kept.append(ways)

    def run(argv, env, log_path=None, **_k):
        ways_ = getattr(boards[argv[1]], 'ways', None)
        boards[argv[2]] = copy.copy(round_ways if ways_ and round_ways is not None else routed)
        file_of(argv[2], argv[1])
        return 0, None
    saved = (rb.parse_kicad_pcb_quiet, rb.board_grade, rb.plan_boxed_start, rb.router_args, rb.open_on,
             rb._standing_sizes, rb._installed, wr.run, cb.copy_board, kept_ways.write, rb.take_up_found)
    with tempfile.TemporaryDirectory() as td:
        step = os.path.join(td, 'g.kicad_pcb')
        boards[step] = lay
        file_of(step)
        if held:
            persist_protected_nets(pro_path_for_board(step), held, verbose=False)
        with open(os.path.join(td, 'bus.json'), 'w') as f:
            json.dump(dict(routed=bus_of(lay)), f)
        sj = dict(grade=clean(), buses=[dict(src='U1', dest='U2', summary=os.path.join(td, 'bus.json'))])
        rb.parse_kicad_pcb_quiet = lambda path: boards[path]
        def graded(board_, routed_, *_a, **_k):
            g_ = clean()
            if tested and any(s_.net_id == R1 for s_ in boards[routed_].segments):
                g_['walled']['walled'] = list(left)
            return g_
        rb.board_grade = graded
        rb.plan_boxed_start = lambda *_a, **_k: (lambda: None)
        rb.router_args = lambda *_a, **_k: []
        rb.open_on = open_on
        rb._standing_sizes = lambda board_, sj_, sizes_: (RULES0, dict(sizes_))
        rb._installed = installed
        wr.run = run
        cb.copy_board = clone
        kept_ways.write = write
        rb.take_up_found = lambda out_, js_: taken.append(js_) or []
        try:
            out = rb._router_step(os.path.join(td, 'in.kicad_pcb'), step, os.path.join(td, 'g.summary.json'), 0, sj,
                                  [('U1', 'U2')], [dict(src='U3', dest='U4', group='U1', nets=1, names=['R1'],
                                                        legs=[])],
                                  12, True, said.append, 0, {},
                                  **({'lay_again': lay_again} if 'lay_again' in inspect.signature(rb._router_step).parameters
                                     else {'one_round': not lay_again}))
            return out[3], out[4], said, kept, [(t_, read_protected_nets(pro_path_for_board(out[0]))) for t_ in taken]
        finally:
            (rb.parse_kicad_pcb_quiet, rb.board_grade, rb.plan_boxed_start, rb.router_args, rb.open_on,
             rb._standing_sizes, rb._installed, wr.run, cb.copy_board, kept_ways.write, rb.take_up_found) = saved


def over_full(pcb):
    with contextlib.redirect_stdout(sys.stderr):
        return pw.full(pcb, PROJ, ['U1'], bus_of(pcb) + ['R1'], CHAIN)


# ---- 1. guard: the lay holds no over-full pocket, the route past the strip's end makes one
lay, near, far = board(), board(route='near'), board(route='far')
full_lay, full_near, full_far = over_full(lay), over_full(near), over_full(far)
if full_lay or len(full_near) != 1 or full_far:
    print('BROKEN TEST: the strip should have two ways out on the lay, one with R1 routed past its far end and two '
          f'with R1 a millimetre off -- {[(p_["ref"], p_["pads"]) for p_ in full_lay]}, '
          f'{[(p_["ref"], p_["pads"]) for p_ in full_near]}, {[(p_["ref"], p_["pads"]) for p_ in full_far]}')
    sys.exit(2)
left = list(full_near[0]['pads'])
check(full_near[0]['ref'] == 'C1' and len(left) == 1,
      f'1. guard: R1 routed past the strip\'s end leaves C1 a way for one of its two nets -- left {left}')

# ---- 2. pocket_fill
if not hasattr(rb, 'pocket_fill'):
    check(False, '2. route_bus.pocket_fill: the pads a router\'s routes leave with no way out of a pocket -- no such '
                 'measure; a route that closes a pocket grades clean')
else:
    check(rb.pocket_fill(full_lay, full_near) == left, f'2. the pad the route leaves no way, beyond the lay\'s -- '
                                                       f'{rb.pocket_fill(full_lay, full_near)}')
    check(rb.pocket_fill(full_near, full_near) == [], '2. ...none against itself')
    other = [dict(full_near[0], pads=['C1.9'])]
    check(rb.pocket_fill(other, full_near) == [], '2. ...none where the lay left as many pads (another of them)')

# ---- 3. the router first on the route that fills the pocket
sj3, rec3, said3, *_ = router_run(lay, near)
g3 = sj3['grade']
check(rb._group_key(sj3) != (0, 0, 0) and g3['walled']['walled'] == left,
      f'3. the router first does not leave the group clean: its route fills C1\'s pocket -- key {rb._group_key(sj3)}, '
      f'walled {g3["walled"]["walled"]}')
check(g3['walled'].get('pockets') == left and rec3['rounds'][0].get('pockets') == left,
      f'3. ...the pad named apart as a pocket\'s, in the grade and the round\'s record -- '
      f'{g3["walled"].get("pockets")}, {rec3["rounds"][0].get("pockets")}')
check(any('no way out of a pocket' in s and left[0] in s for s in said3),
      '3. ...and the log names it: ' + next((s for s in said3 if 'router round 1' in s), '(no round said)'))

# ---- 4. the route a millimetre off: nothing filled
sj4, rec4, *_ = router_run(lay, far)
check(rb._group_key(sj4) == (0, 0, 0) and not sj4['grade']['walled'].get('pockets'),
      f'4. the same route a millimetre off the strip\'s end fills nothing: the round clean -- {rb._group_key(sj4)}')

# ---- 5. a lay already over-full there
sj5, *_ = router_run(board(closed=True), board(closed=True, route='near'))
check(rb._group_key(sj5) == (0, 0, 0),
      f'5. the strip closed by the bus already, the route adding nothing: nothing counted -- {rb._group_key(sj5)}')

# ---- 6. the ways the lay left the pocket's pads kept, all of them, for the round after
pads6 = {f'C1.{p.pad_number}': p for p in lay.footprints['C1'].pads if p.net_id}
own6 = lay.footprints['C1'].pads[0].net_name
sj6, rec6, said6, kept6, taken6 = router_run(lay, near, round_ways=far, held={own6: 'bus'})
ways6 = kept6[0] if kept6 else []
check(len(kept6) == 1 and {w['ball'] for w in ways6} == set(pads6),
      f'6. the ways out the lay left every pad of the pocket kept for round 2 -- {[[w["ball"] for w in k] for k in kept6]}')
check(bool(ways6) and all(t['net_id'] == pads6[w['ball']].net_id for w in ways6 for t in w['tracks'] + w['vias'])
      and all(w['tracks'] or w['vias'] for w in ways6), '6. ...each its own net\'s copper')
lines6 = [([w['tracks'][0]['start']] + [t['end'] for t in w['tracks']] if w['tracks'] else
           [(v['x'], v['y']) for v in w['vias']], w['end']) for w in ways6]
check(len(lines6) == 2 and pw.together(*lines6, CHAIN), '6. ...the two standing together at the chain\'s sizes')
check(len(rec6['rounds']) == 2 and rec6['kept'] == 2 and rb._group_key(sj6) == (0, 0, 0) and len(taken6) == 1,
      f'6. ...route.py routing round them, the group is left clean and the ways taken up -- rounds '
      f'{[(r["round"], r["pockets"], r["ways"]) for r in rec6["rounds"]]}, key {rb._group_key(sj6)}, taken up '
      f'{len(taken6)}')
check(bool(taken6) and taken6[0][1].get(own6) == 'bus' and 'router way' not in taken6[0][1].values(),
      f'6. ...the hold of the ways lifted, a pad\'s net protected before still so -- {taken6[0][1] if taken6 else None}')
sj6b, rec6b, _said, kept6b, _t = router_run(lay, near)
check(len(rec6b['rounds']) == 2 and len(kept6b) == 1 and rec6b['kept'] == 1 and rb._group_key(sj6b) == (0, 0, 1),
      f'6. ...a route that closes the pocket all the same: asked once, the rounds end, the first stands -- '
      f'{len(rec6b["rounds"])} round(s), key {rb._group_key(sj6b)}')

# ---- 7. the round that fills ranks behind the one that does not
check(rb.router_round_key(sj4['grade']) < rb.router_round_key(g3),
      f'7. a round that fills the pocket ranks behind one that fills none -- {rb.router_round_key(g3)} against '
      f'{rb.router_round_key(sj4["grade"])}')

# ---- 8. a pad the walls test names already
sj8, rec8, *_ = router_run(lay, near, tested=True)
r8 = rec8['rounds'][0]
check(r8['made_walls'] == left and not r8.get('pockets') and rb._group_key(sj8) == (0, 0, 1),
      f'8. a pad the walls test names already is walled and a lesson as before, not one of the pocket\'s -- '
      f'made_walls {r8["made_walls"]}, pockets {r8.get("pockets")}, key {rb._group_key(sj8)}')

print(f'FAILED: {len(fails)}' if fails else 'PASSED')
sys.exit(1 if fails else 0)
