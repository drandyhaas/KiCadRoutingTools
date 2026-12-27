#!/usr/bin/env python3
"""The route step's plan gives way to a net its routes wall in (net_rescue.plan_gives_way, KICAD_PLAN_TOGETHER).

  python3 tests/test_plan_gives_way.py

The routes a run's plan kept go first and no lap of the run rips one, so a net searched after them whose only way
one of them takes had none. The pass asks each net still open, after the rescue (and before it a net with a width of
its own, which the rescue would narrow), with the planned routes near its gaps taken off the board: where every gap then has a way at the run's own grid and sizes, the planned nets
those ways cross are taken up whole, the ways laid, and the nets taken up planned again together round them, once.
A net joined only in part is left exactly as it was.

The board, one copper layer, 20 x 10 mm: a foreign wall crosses it at x = 10, edge to edge, with one gap a single
track passes. Net A has a pad each side of the wall and no route. Net B's two pads stand 1 mm apart west of the wall;
its planned route runs from one round a loop whose far leg passes in front of the gap, closer to the wall than any
track and its clearance fit, and back to the other: with it standing A has no way. Net P, poured, has two pads in a
corner and no route.

1. A is joined whole, by a way of its own recorded as its result;
2. ...B is taken up whole and planned again: its loop is off the board and out of its result, and B is joined by
   copper of its own;
3. no copper of A or B stands within the clearance of another net's;
4. the board holds the walls and the results' copper and nothing else;
5. A's way is a route of the plan from then on (KEPT), and a second pass has nothing to do;
6. P, a net with a pour, is not asked: the plane finalize joins its pads by the pour;
7. a net with a third pad no way reaches -- boxed in by foreign copper -- is joined only in part, so it is left as it
   was: the board's copper and every result as before the pass, and B's planned route standing;
8. plannable_ids, which net a re-plan may take up: a signal of two pads, a power net and a net whose class keeps a larger
   clearance, never a net with a pour, a width an impedance asks, or one pad.

A net the plan laid only in part (net A with a third pad west of the wall, joined to its west pad by the plan's track,
the track laid outside any result and A held as the planned routes are; its east pad open):

9. A is asked and joined whole, B taken up and planned again, as in 1 to 3;
10. ...the part the plan laid stays, the same track, and stands in no result;
11. the run says what it asked and what came of it, and names P, here open, with the reason it was not asked;
12. with no route of this run to take up (B's copper handed to the run; A's own, which the run laid, is none for A) A
    is not asked, the board is left as it was, and the run names A with the reason.

Before the rescue other nets are moved only for what the rescue cannot give without a loss:

13. A, at the run's track, is not asked then, the board is left as it was, and the run says why;
14. A with a width of its own above the run's track is asked, joined at that width, and the run says the width.

After the rescue a gap with no way on the run's grid is asked on the rescue's finer one, at the run's sizes:

15. the gap in the wall holds a track and its clearances only between two lines of the run's grid: before the rescue
    A (of a width of its own) is refused, after it A is joined at the run's track, B planned again.

1 to 5 fail on a tree without the pass (A ships open); 7 fails on one that keeps an exchange for a net it joins in
part; 8 fails on one that leaves a power net to the search; 9, 11 and 12 fail on one that
reads a net laid in part as planned and passes it over (nothing asked, nothing said); 13 fails on one that asks every
net before the rescue.
"""
import contextlib
import io
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import BoardInfo, Zone                                  # noqa: E402
from routing_config import GridRouteConfig                                # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg                  # noqa: E402

import net_rescue                                                         # noqa: E402
import plan_together as PT                                                # noqa: E402
from rip_restore import _conflict_sweep, conflict_owner_ids               # noqa: E402

A, B, P, D, WALL, BOX = 1, 2, 3, 4, 5, 6
TRACK, CLEAR, STEP = 0.15, 0.15, 0.1
COPPER = 'F.Cu'                                          # the synthetic board's one copper layer
WALL_X, WALL_W, GAP_Y, GAP = 10.0, 0.2, 4.0, 0.6        # the wall's centre line, width; the gap's centre, clear width
LEG_X = WALL_X - WALL_W / 2 - CLEAR - TRACK / 2 - 0.015  # B's far leg: its clearance to the wall and 15 um more
BAD = []
N = [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def pad(net, name, x, y, ref):
    return make_pad(net, x, y, ref=ref, num='1', net_name=name, size_x=0.3, size_y=0.3, layers=(COPPER,))


def board(boxed_third=False, gap_y=GAP_Y, gap=GAP):
    """the board of the module's text -> (pcb, B's planned result); `boxed_third`: net D in A's place, with a third
    pad inside a closed box of foreign copper"""
    bi = BoardInfo(layers={0: COPPER}, copper_layers=[COPPER], board_bounds=(0.0, 0.0, 20.0, 10.0))
    sig = D if boxed_third else A
    name = 'D' if boxed_third else 'A'
    pads = {sig: [pad(sig, name, 1.0, gap_y, 'U1'), pad(sig, name, 19.0, gap_y, 'U2')],
            B: [pad(B, 'B', 8.0, 1.5, 'U3'), pad(B, 'B', 9.0, 1.5, 'U4')],
            P: [pad(P, 'P', 0.8, 9.2, 'U5'), pad(P, 'P', 1.6, 9.2, 'U6')], WALL: [], BOX: []}
    nets = {sig: make_net(sig, name), B: make_net(B, 'B'), P: make_net(P, 'P'), WALL: make_net(WALL, 'W'),
            BOX: make_net(BOX, 'X')}
    end = gap / 2 + WALL_W / 2                          # the wall's centre line ends this far from the gap's centre
    segs = [make_seg(WALL_X, -1.0, WALL_X, gap_y - end, net_id=WALL, width=WALL_W, layer=COPPER),
            make_seg(WALL_X, gap_y + end, WALL_X, 11.0, net_id=WALL, width=WALL_W, layer=COPPER)]
    if boxed_third:
        pads[D].append(pad(D, 'D', 16.0, 7.5, 'U7'))
        sq = [(15.4, 6.9), (16.6, 6.9), (16.6, 8.1), (15.4, 8.1), (15.4, 6.9)]
        segs += [make_seg(x1, y1, x2, y2, net_id=BOX, width=WALL_W, layer=COPPER)
                 for (x1, y1), (x2, y2) in zip(sq, sq[1:])]
    loop = [(8.0, 1.5), (8.0, 5.0), (LEG_X, 5.0), (LEG_X, 2.5), (9.0, 1.5)]
    planned = {'net_name': 'B', 'net_id': B, 'new_segments': [make_seg(x1, y1, x2, y2, net_id=B, width=TRACK,
                                                                       layer=COPPER)
                                                              for (x1, y1), (x2, y2) in zip(loop, loop[1:])],
               'new_vias': [], 'planned': True}
    for n, net in nets.items():
        net.pads = pads[n]                                  # (as the parser fills them: the plan counts a net's pads)
    pcb = make_pcb(nets=nets, segments=segs + planned['new_segments'], pads_by_net=pads, board_info=bi)
    pcb.zones = [Zone(net_id=P, net_name='P', layer=COPPER, polygon=[(0.2, 8.6), (2.2, 8.6), (2.2, 9.8), (0.2, 9.8)])]
    return pcb, planned


def cfg():
    c = GridRouteConfig()
    c.layers = [COPPER]
    c.grid_step = STEP
    c.clearance = CLEAR
    c.track_width = TRACK
    c.via_size = 0.5
    c.via_drill = 0.3
    return c


def state_of(pcb, config, planned, open_nets):
    """the run's state as the pass reads it: B routed by the plan, `open_nets` with no result"""
    return types.SimpleNamespace(pcb_data=pcb, config=config, routed_results={B: planned}, results=[planned],
                                 remaining_net_ids=list(open_nets), routed_net_ids=[B],
                                 restore_protected_net_ids={B}, working_obstacles=None, net_obstacles_cache=None,
                                 net_history={}, route_index=0)


def run(state, nets, after_rescue=True):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        out = net_rescue.plan_gives_way(state, nets, net_clearances={}, after_rescue=after_rescue)
    return out, buf.getvalue()


# --- board 1: A walled in by B's planned route ---------------------------------------------------------------------
PT.KEPT.clear()
PT.KEPT.add('B')
pcb, planned = board()
config = cfg()
old_loop = {id(s) for s in planned['new_segments']}
st = state_of(pcb, config, planned, [A, P])
summary, log = run(st, [('A', A), ('B', B), ('P', P)])
ra = st.routed_results.get(A)
parts = {n: net_rescue._net_component_info(pcb, n)[0] for n in (A, B)}
check('1. A is joined whole, by a way of its own recorded as its result',
      bool(ra) and ra.get('plan_gave_way') and not ra.get('failed_pads_info') and parts[A] == 1
      and A not in st.remaining_net_ids, f'summary {summary}, A parts {parts[A]}')
rb = st.routed_results[B]
check('2. ...B is taken up whole and planned again: its loop off the board and out of its result, B joined by its own',
      parts[B] == 1 and not old_loop & {id(s) for s in pcb.segments} and not old_loop & {id(s) for s in rb['new_segments']}
      and rb['new_segments'] and all(s.net_id == B for s in rb['new_segments']),
      f'B parts {parts[B]}, B segments now {len(rb["new_segments"])}')
foes = {n: sorted(conflict_owner_ids(pcb, config, {n}, r['new_segments'], r.get('new_vias') or ()))
        for n, r in ((A, ra or {'new_segments': []}), (B, rb))}
check('3. no copper of A or B stands within the clearance of another net\'s', not any(foes.values()), f'{foes}')
held = {id(s) for s in pcb.segments if s.net_id == WALL}
mine = {id(s) for r in (ra or {}, rb) for s in r.get('new_segments') or ()}
check('4. the board holds the walls and the results\' copper and nothing else',
      {id(s) for s in pcb.segments} == held | mine and not pcb.vias,
      f'{len(pcb.segments)} segments on the board, {len(held | mine)} expected')
again, log2 = run(st, [('A', A), ('B', B), ('P', P)])
check('5. A\'s way is a route of the plan from then on, and a second pass has nothing to do',
      'A' in PT.KEPT and (again is None or not again.get('asked')), f'second pass {again}')
check('6. P, a net with a pour, is not asked: the plane finalize joins its pads by the pour',
      summary is not None and summary.get('asked') == 1 and 'to P:' not in log, f'asked {summary and summary.get("asked")}')

# --- board 2: D, one pad of it boxed in -----------------------------------------------------------------------------
PT.KEPT.clear()
PT.KEPT.add('B')
pcb2, planned2 = board(boxed_third=True)
st2 = state_of(pcb2, cfg(), planned2, [D])
before = ([id(s) for s in pcb2.segments], [id(v) for v in pcb2.vias], [id(s) for s in planned2['new_segments']])
summary2, log3 = run(st2, [('D', D), ('B', B)])
after = ([id(s) for s in pcb2.segments], [id(v) for v in pcb2.vias],
         [id(s) for s in st2.routed_results[B]['new_segments']])
check('7. a net joined only in part is left as it was: the board, every result, and B\'s planned route standing',
      before == after and D not in st2.routed_results and summary2 and summary2.get('left') == ['D'],
      f'summary {summary2}; ' + ' '.join(ln.strip() for ln in log3.splitlines() if 'to D' in ln))

# --- board 3: A laid in part by the plan ----------------------------------------------------------------------------
def part_laid():
    """board 1 with A laid in part: a third pad west of the wall, the plan's track from it to the west pad on the board
    in no result, and A's result with the east pad's debt; P's second pad off its pour -> (pcb, planned, state, track)"""
    pcb_, planned_ = board()
    pcb_.pads_by_net[A].append(pad(A, 'A', 1.0, 6.5, 'U7'))
    pcb_.pads_by_net[P][1] = pad(P, 'P', 5.0, 9.2, 'U6')
    track = make_seg(1.0, GAP_Y, 1.0, 6.5, net_id=A, width=TRACK, layer=COPPER)
    pcb_.segments.append(track)
    st_ = state_of(pcb_, cfg(), planned_, [P])
    part = {'net_name': 'A', 'net_id': A, 'new_segments': [], 'new_vias': [], 'is_multipoint': True,
            'tap_pads_connected': 0, 'tap_pads_total': 1,
            'failed_pads_info': [{'component_ref': 'U2', 'pad_number': '1', 'x': 19.0, 'y': GAP_Y}]}
    st_.routed_results[A] = part
    st_.results.append(part)
    st_.routed_net_ids.append(A)
    st_.restore_protected_net_ids.add(A)
    PT.KEPT.clear()
    PT.KEPT.update(('A', 'B'))
    return pcb_, planned_, st_, track


ALL = [('A', A), ('B', B), ('P', P)]
pcb4, planned4, st4, track4 = part_laid()
loop4 = {id(s) for s in planned4['new_segments']}
start = {n: net_rescue._net_component_info(pcb4, n)[0] for n in (A, B, P)}
summary4, log4 = run(st4, ALL)
r4, b4 = st4.routed_results[A], st4.routed_results[B]
parts4 = {n: net_rescue._net_component_info(pcb4, n)[0] for n in (A, B)}
foes4 = {n: sorted(conflict_owner_ids(pcb4, st4.config, {n}, r['new_segments'], r.get('new_vias') or ()))
         for n, r in ((A, r4), (B, b4))}
check('9. a net the plan laid in part is asked and joined whole, the planned route before it planned again',
      start[A] == 2 and parts4 == {A: 1, B: 1} and not r4.get('failed_pads_info') and bool(r4['new_segments'])
      and not loop4 & {id(s) for s in pcb4.segments} and not any(foes4.values()),
      f'parts before {start}, after {parts4}, summary {summary4}, conflicts {foes4}')
check('10. ...the part the plan laid stays, the same track, and stands in no result',
      any(s is track4 for s in pcb4.segments) and not any(s is track4 for r in (r4, b4) for s in r['new_segments']))
check('11. the run says what it asked and what came of it, and names the open net it did not ask with the reason',
      start[P] == 2 and 'Plan gives way to A: 1 gap(s) joined (2 -> 1 part(s)); planned again B' in log4
      and 'not asked' in log4 and any('not asked' in ln and 'pour' in ln and ln.rstrip().endswith(': P')
                                      for ln in log4.splitlines())
      and summary4 is not None and list(summary4.get('not_asked') or ()) == ['P'],
      ' | '.join(ln.strip() for ln in log4.splitlines() if 'gives way' in ln))

pcb5, planned5, st5, _track5 = part_laid()
pcb5._input_copper = ({id(s) for s in pcb5.segments}, None)     # (what the run was handed: _plan_copper's mark)
spur = make_seg(1.0, 6.5, 1.6, 6.5, net_id=A, width=TRACK, layer=COPPER)     # (A's own, laid by this run's search)
pcb5.segments.append(spur)
st5.routed_results[A]['new_segments'].append(spur)
before5 = ([id(s) for s in pcb5.segments], [id(v) for v in pcb5.vias])
_summary5, log5 = run(st5, ALL)
check('12. with no route of this run to take up a net laid in part is not asked, the board stands, the net is named',
      before5 == ([id(s) for s in pcb5.segments], [id(v) for v in pcb5.vias]) and 'gives way to A' not in log5
      and any('not asked' in ln and 'no route of the plan' in ln and ln.rstrip().endswith(': A')
              for ln in log5.splitlines()),
      ' | '.join(ln.strip() for ln in log5.splitlines() if 'gives way' in ln))

# --- board 4: before the rescue -------------------------------------------------------------------------------------
PT.KEPT.clear()
PT.KEPT.add('B')
pcb6, planned6 = board()
st6 = state_of(pcb6, cfg(), planned6, [A, P])
before6 = [id(s) for s in pcb6.segments]
_s6, log6 = run(st6, ALL, after_rescue=False)
check('13. before the rescue a net at the run\'s track is not asked, the board stands, and the run says why',
      before6 == [id(s) for s in pcb6.segments] and 'gives way to A' not in log6
      and any('not asked' in ln and 'no width of its own to lose' in ln and ln.rstrip().endswith(': A')
              for ln in log6.splitlines()), ' | '.join(ln.strip() for ln in log6.splitlines() if 'gives way' in ln))
WIDE = 0.2                                                  # (the gap in the wall holds it with its clearances)
PT.KEPT.clear()
PT.KEPT.add('B')
pcb7, planned7 = board()
c7 = cfg()
c7.power_net_widths = {A: WIDE}
st7 = state_of(pcb7, c7, planned7, [A, P])
_s7, log7 = run(st7, ALL, after_rescue=False)
r7 = st7.routed_results.get(A) or {'new_segments': []}
len7, wide7 = (sum(((s.start_x - s.end_x) ** 2 + (s.start_y - s.end_y) ** 2) ** 0.5 for s in r7['new_segments']
                   if s.width >= w) for w in (0, WIDE - 1e-9))
check('14. ...a net with a width of its own is asked before it, joined at that width, and the run says the width',
      net_rescue._net_component_info(pcb7, A)[0] == 1 and wide7 > 0.8 * len7
      and f' to {WIDE:.2f} mm wide, {WIDE:.2f} asked' in log7,
      f'{wide7:.1f} of {len7:.1f} mm {WIDE} mm wide (it tapers at a pad); '
      + ' | '.join(ln.strip() for ln in log7.splitlines() if 'gives way' in ln))

# --- board 5: a gap between two lines of the run's grid -------------------------------------------------------------
def between(after_rescue, width=None):
    PT.KEPT.clear()
    PT.KEPT.add('B')
    pcb_, planned_ = board(gap_y=GAP_Y + STEP / 2, gap=TRACK + 2 * CLEAR + 0.02)
    c_ = cfg()
    if width:
        c_.power_net_widths = {A: width}
    st_ = state_of(pcb_, c_, planned_, [A, P])
    return pcb_, st_, run(st_, ALL, after_rescue=after_rescue)


pcb8, _st8, (_s8, log8) = between(False, TRACK + 0.01)
pcb9, st9, (_s9, log9) = between(True)
r9 = st9.routed_results.get(A) or {'new_segments': []}
check('15. a gap between two lines of the run\'s grid: no way before the rescue, joined after it at the run\'s track',
      net_rescue._net_component_info(pcb8, A)[0] == 2 and 'gives way to A: not joined' in log8
      and net_rescue._net_component_info(pcb9, A)[0] == net_rescue._net_component_info(pcb9, B)[0] == 1
      and {round(s.width, 4) for s in r9['new_segments']} == {TRACK}
      and not _conflict_sweep(pcb9, st9.config, {A}, r9['new_segments'], (), collect=True, tol=1e-6),
      ' | '.join(ln.strip() for ln in (log8 + log9).splitlines() if 'gives way to' in ln))

# --- plannable_ids --------------------------------------------------------------------------------------------------
pcb3, _p = board()
c3 = cfg()
c3.power_net_widths = {WALL: 0.3}
c3z = cfg()
c3z.net_layer_widths = {WALL: {COPPER: 0.3}}
pcb3.pads_by_net[WALL] = [pad(WALL, 'W', 12.0, 1.0, 'U8'), pad(WALL, 'W', 13.0, 1.0, 'U9')]
pcb3.pads_by_net[BOX] = [pad(BOX, 'X', 12.0, 2.0, 'U10'), pad(BOX, 'X', 13.0, 2.0, 'U11')]
pcb3.pads_by_net[D] = [pad(D, 'D', 14.0, 1.0, 'U12')]
pcb3.nets[D] = make_net(D, 'D')
for n in (WALL, BOX, D, A, B, P):
    if n in pcb3.nets:
        pcb3.nets[n].pads = pcb3.pads_by_net.get(n, [])
got = PT.plannable_ids(pcb3, c3, [A, B, P, WALL, BOX, D], {BOX: CLEAR * 2})
check('8. plannable_ids: a signal of two pads, a power net and one of a larger clearance, never a net with a pour, an '
      'impedance\'s width, or one pad', got == [A, B, WALL, BOX] and PT.plannable_ids(pcb3, c3z, [A, B, WALL], {}) == [A, B], f'{got}')
PT.KEPT.clear()
if BAD:
    print(log)
    print(log3)
    print(log4)
    print(log5)
    print(log6)
    print(log7)
print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
