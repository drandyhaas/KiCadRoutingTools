#!/usr/bin/env python3
"""The bus step's two cheap repairs, in turn, before the fab escalation, and its router across the planes with route.py's
own pour guard (awx/route_bus.py: cheap_first, cuts_first, _clean_grade, _cut_ties, _lay_group, router_args,
_router_step).

  python3 tests/test_622_cheap_repairs_in_turn.py

After a group's first lay the step has two cheap repairs before it routes the whole group again a rung down the fab
ladder: the loads its lanes cut off a supply island tied where they stand (_cut_ties), and the nets its lay left that
the router takes routed by route.py (_router_step, the group not laid again). Each used to wait for the other's fault
to be absent, so a lay with both got neither. And the router kept off every poured inner layer, so on a board whose inner layers are
both poured its nets went round on the surfaces.

THE SEQUENCE
1. cuts_first: the cut loads where every net open is one the router takes next (`open_ok`); None where another is;
2. cheap_first: (the cut loads, the router's leftovers) of a grade that fails on those alone -- both, either; None where
   a ball is walled in that is not the router's either (walled_nets: test_622_walled_pad_routed), a violation stands,
   or a net is open that the router does not take;
3. _cut_ties with `open_ok`: kept where the tied board grades clean but for those nets; not where another is open;
4. the group's lay with both faults: the ties first (told the router's nets), then the router ON THE TIED BOARD; left clean, that board stands and no rung is laid;
5. ...the ties tying nothing clean: the escalation from the lay, the router not asked;
6. ...the router not leaving the tied board clean: what both laid thrown away, the escalation from the lay;
7. ...a ball walled in that is not the router's, or more left than the router is asked for first: the escalation, no cheap repair.

THE ROUTER ACROSS THE PLANES
8. router_args: an inner layer carrying a pour at the price the chain gives it after a bus step
   (autoroute.PLANE_FALLBACK_COST), not kept off; a layer with no pour at 1;
   A POUR A RUN OF THE ROUTER CUT IS JUDGED AS ONE THE LANES CUT IS, by the step's grade (route.py run for real on a
   board where a signal must cross another net's pour that joins two of its pads, a routed net's pad inside it so its
   guard lets the run across, and its own audit, #1260, names the cut):
9. no pad of the pour named without a way back: the run stands, both nets joined, the pour named in the log;
10. a pad named without one is tied where it stands by the ties of the lanes' cuts (_cut_ties): the pour's two pads one
   piece again, the round standing with the tie in its record;
11. ...no tie leaving the board clean: its net asked of route.py by itself, as any pad's named walled in is (asked_alone);
12. a run route.py's improvement gate threw away for the pour it cut alone is routed again with that gate set aside;
13. ...one it threw away for a net it lost as well is not: no verdict, no lesson;
14. the same nets on a board whose pour does not span their way: nothing cut, the run stands.
17. one of the nets shut in on every layer: route.py's plan says so in its first second, and the lay is given back as it
   was -- the other net not routed, nothing graded, no net asked by itself.

A POCKET THE LANES SHUT A PAD IN
15. a lay with a net the router takes and a pocket its lanes left with fewer ways out than pads, one of them left
   apart by route.py: the escalation at once, neither repair asked; with none left apart, the repairs in turn;
16. pocket_shut: route.py asked of the pocket's nets together, by themselves; the pads it leaves apart named, none
   where it joins them all or gives no verdict; not asked of a pocket with a pad of a poured net (the pocket ties'),
   nor of one the board came in with.
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
BOARD = os.path.join(ROOT, 'kicad_files', 'qfn_interior_pads.kicad_pcb')
if not os.path.isfile(BOARD):
    raise SystemExit(f'BROKEN TEST: no board {BOARD}')
os.environ.pop('AWX_RULES', None)

import autoroute as ar  # noqa: E402
import route_bus as rb  # noqa: E402
import run_utils  # noqa: E402
from test_1260_pour_guard import _HEAD, _edge, _pad_fp, _zone  # noqa: E402

BAD, N = [], [0]
SIZES = dict(clearance_ceiling=0.1, track_width=0.15, fanout_track_width=0.12, via_size=0.45, via_drill=0.3)
quiet = lambda *a_, **k_: None       # noqa: E731


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def has(*names):
    """whether route_bus has every one of `names` (else each check that needs one FAILS, naming it)"""
    gone = [n for n in names if not hasattr(rb, n)]
    for n in gone:
        check(f'route_bus.{n} exists', False)
    return not gone


NETS = {'A': ['DP1_P'], 'B': ['DP1_N', 'DP2_N'], 'C': ['INT1']}
CUT = 'C9.1 (VCC)'


def group_sj(td, open_, cut=(CUT,), walled=(), drc=0, tag=''):
    """a group's summary: the buses of NETS, each bus's own summary beside it, the nets `open_` open, the loads `cut`
    cut off their island (walled, with their boxes) and the balls `walled` walled in for other reasons"""
    rows = []
    for d_, nets in NETS.items():
        p_ = os.path.join(td, f'{tag}{d_}.summary.json')
        json.dump({'routed': [n for n in nets if n not in open_], 'refused': {n: 'open' for n in nets if n in open_}},
                  open(p_, 'w'))
        rows.append({'src': 'U1', 'dest': d_, 'exit': 0, 'routed': len(nets), 'grade': None, 'summary': p_})
    w = {'walled': sorted([c.split(' ', 1)[0] for c in cut] + list(walled))}
    if cut:
        w.update(supply_cut=list(cut), supply_cut_at={c: [8.0, 8.0, 12.0, 12.0] for c in cut})
    return {'board': BOARD, 'buses': rows, 'grade': {'open': sorted(open_), 'drc': {'n': drc}, 'walled': w,
                                                     'plane_balls': {'off': []}, 'router': {'open': []}}}


with contextlib.redirect_stdout(io.StringIO()):
    from kicad_parser import parse_kicad_pcb
    PCB = parse_kicad_pcb(BOARD)
real_arr = rb.is_array
rb.is_array = lambda fp: False

# ---- 1. cuts_first with the router's nets
with tempfile.TemporaryDirectory() as td:
    sj = group_sj(td, {'DP2_N'})
    check('1. a load cut and a net open: no tie of the cut alone, as before', rb.cuts_first(sj) is None)
    try:
        got = rb.cuts_first(sj, ['DP2_N'])
    except TypeError as e:
        got = f'{type(e).__name__}: {e}'
    check('1. ...the cut loads where every net open is the router\'s next', got == [CUT], got)
    try:
        got = rb.cuts_first(sj, ['INT1'])
    except TypeError as e:
        got = f'{type(e).__name__}: {e}'
    check('1. ...None where a net open is not one of those', got is None, got)

# ---- 2. cheap_first
if has('cheap_first'):
    with tempfile.TemporaryDirectory() as td:
        def names(got_):
            return None if got_ is None else (list(got_[0]), sorted(n for r_ in got_[1] for n in r_['names']))
        got = names(rb.cheap_first(PCB, group_sj(td, {'DP2_N'}), 'U1'))
        check('2. a load cut and a net the router takes open: both repairs, the ties\' loads and the router\'s net',
              got == ([CUT], ['DP2_N']), got)
        got = names(rb.cheap_first(PCB, group_sj(td, set()), 'U1'))
        check('2. ...a load cut alone: the ties alone', got == ([CUT], []), got)
        got = names(rb.cheap_first(PCB, group_sj(td, {'DP2_N'}, cut=()), 'U1'))
        check('2. ...a net open alone: the router alone', got == ([], ['DP2_N']), got)
        sj = group_sj(td, {'DP2_N'}, cut=())
        sj['grade']['plane_balls']['off'] = ['U1.A1 (GND)']
        got = names(rb.cheap_first(PCB, sj, 'U1'))
        check('2. ...a net open alone beside a plane ball on no pour: the router alone all the same, as router_first '
              'asks it', got == ([], ['DP2_N']), got)
        sj = group_sj(td, {'DP2_N'})
        sj['grade']['plane_balls']['off'] = ['U1.A1 (GND)']
        check('2. ...a load cut and a net open beside a plane ball on no pour: both repairs all the same, as cuts_first asks it',
              names(rb.cheap_first(PCB, sj, 'U1')) == ([CUT], ['DP2_N']), names(rb.cheap_first(PCB, sj, 'U1')))
        check('2. ...a clean group: none', rb.cheap_first(PCB, group_sj(td, set(), cut=()), 'U1') is None)
        check('2. ...a ball walled in that is not the router\'s: none',
              rb.cheap_first(PCB, group_sj(td, {'DP2_N'}, walled=('B7',)), 'U1') is None)
        check('2. ...a violation: none', rb.cheap_first(PCB, group_sj(td, {'DP2_N'}, drc=1), 'U1') is None)
        sj = group_sj(td, {'DP2_N'})
        sj['grade']['open'].append('ELSEWHERE')
        check('2. ...a net open that the router does not take: none', rb.cheap_first(PCB, sj, 'U1') is None)

# ---- 3. _cut_ties kept on a board clean but for the router's nets
import field_ties as ft  # noqa: E402
import copy_board as cb  # noqa: E402
import types  # noqa: E402


def cut_ties(sj, grades, **kw):
    """_cut_ties with its ways, its pass and its grade scripted: each try lays one track, graded `grades` in turn.
    Returns its result's summary, or None"""
    asked = []
    R0 = types.SimpleNamespace(track=0.15, fan_track=0.12, via_size=0.45, via_drill=0.2, name='R0')
    saved = (rb._standing_sizes, rb._ladder, rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, ft._pass,
             ft.floors_to_drawn, cb.copy_board, rb._tie_gate)
    pad = types.SimpleNamespace(pad_number='1', net_id=1, component_ref='C9', global_x=10.0, global_y=10.0)
    rb._standing_sizes = lambda board, sj_, sizes: (R0, dict(sizes))
    rb._ladder = lambda board, sizes: (R0, 'fab', [])
    rb._installed = lambda rr: contextlib.nullcontext()
    rb.parse_kicad_pcb_quiet = lambda path: types.SimpleNamespace(footprints={'C9': types.SimpleNamespace(pads=[pad])})
    rb.board_grade = lambda *a, **k: (asked.append(1), grades[len(asked) - 1])[1]
    ft._pass = lambda *a, **k: {'tied': [('C9', '1')], 'segments': 1, 'vias': 0, 'exit': 0,
                                'tracks': [{'width': 0.12}], 'vs': [], 'strayed': 0}
    ft.floors_to_drawn = lambda *a: None
    cb.copy_board = lambda s, d: open(d, 'w').write('(kicad_pcb)\n')
    rb._tie_gate = lambda board, base, tied, tracks, vs, *a, **k: (tracks, vs, [])
    try:
        with tempfile.TemporaryDirectory() as td_:
            step_out = os.path.join(td_, 'g.kicad_pcb')
            open(step_out, 'w').write('(kicad_pcb)\n')
            got_ = rb._cut_ties(os.path.join(td_, 'in.kicad_pcb'), step_out, os.path.join(td_, 'g.summary.json'), sj,
                                [('U1', 'B')], quiet, {}, **kw)
            return None if got_ is None else got_[2]
    finally:
        (rb._standing_sizes, rb._ladder, rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, ft._pass,
         ft.floors_to_drawn, cb.copy_board, rb._tie_gate) = saved


def grade(open_=(), walled=()):
    return {'open': list(open_), 'drc': {'n': 0}, 'walled': {'walled': list(walled)}, 'plane_balls': {'off': []},
            'router': {'open': []}}


with tempfile.TemporaryDirectory() as td:
    sj = group_sj(td, {'DP2_N'})
    try:
        got = cut_ties(sj, [grade(open_=['DP2_N'])], open_ok=['DP2_N'])
    except TypeError as e:
        got = f'{type(e).__name__}: {e}'
    check('3. the cut tied, the board clean but for the router\'s net: kept, the net still open for the router',
          isinstance(got, dict) and got['grade']['open'] == ['DP2_N'] and got['cut_ties']['cut'] == [CUT], got)
    try:
        got = cut_ties(sj, [grade(open_=['DP2_N', 'INT1'])], open_ok=['DP2_N'])
    except TypeError as e:
        got = f'{type(e).__name__}: {e}'
    check('3. ...another net open after the ties: not kept', got is None, got)
    check('3. ...and with no router\'s nets, a net open is not kept, as before',
          cut_ties(group_sj(td, set()), [grade(open_=['DP2_N'])]) is None)

# ---- 4-7. the group's lay: the ties, then the router on the tied board
import negotiated_buses as nb_  # noqa: E402
calls, asides, SJ = [], [], [None]


def lay(board, out_, buses, *a, **kw):
    shutil.copy(board, out_)
    json.dump(SJ[0], open(kw.get('json_out') or a[3], 'w'))
    return 0, []


def tied_board(step_out):
    out_ = step_out[:-len('.kicad_pcb')] + '.cuts.kicad_pcb'
    shutil.copy(step_out, out_)
    return out_


def run_lay(td, sj0, ties_ok=True, router_clean=True, shut=(), first=()):
    """route_buses on BOARD with its group laid as `sj0` says, the ties and the router scripted, `shut` the pads of a
    pocket no repair answers (pocket_shut), `first` those of one still over-full once its pads are tied (_pocket_ties). -> (the calls in order, the summary the group hands on)"""
    calls[:], asides[:] = [], []
    SJ[0] = sj0

    def cut_ties_(cur_, out_, js_, sj_, grp_, log_, sizes_, open_ok=(), **_kw):
        calls.append(('ties', os.path.basename(out_), sorted(open_ok)))
        if not ties_ok:
            return None
        o_ = tied_board(out_)
        j_ = o_[:-len('.kicad_pcb')] + '.summary.json'
        s_ = dict(sj_, grade=dict(sj_['grade'], walled={'walled': []}), cut_ties={'cut': [CUT]})
        json.dump(s_, open(j_, 'w'))
        return o_, j_, s_

    def router_step(cur_, out_, js_, code_, sj_, grp_, router_, k_, inproc_, log_, sizes_, **kw):
        calls.append(('router', os.path.basename(out_), kw.get('lay_again', True), sorted(n for r_ in router_ for n in r_['names'])))
        g_ = dict(sj_['grade'], open=[] if router_clean else list(sj_['grade']['open']))
        s_ = dict(sj_, grade=g_, router={'open': []})
        j_ = out_[:-len('.kicad_pcb')] + '.router.summary.json'
        json.dump(s_, open(j_, 'w'))
        return out_, j_, 0, s_, {'group': grp_[0][0], 'nets': 1, 'open': []}

    def escalated(cur_, out_, js_, code_, sj_, *a, **kw):
        calls.append(('escalation', os.path.basename(out_)))
        return out_, js_, code_, sj_

    saved = (nb_.route_grouped, rb._router_step, rb._escalated, rb._cut_ties, rb._supply_ties, rb._pocket_ties,
             getattr(rb, 'pocket_shut', None))
    nb_.route_grouped, rb._router_step, rb._escalated, rb._cut_ties = lay, router_step, escalated, cut_ties_
    rb.pocket_shut = lambda *a, **k: list(shut)
    rb._supply_ties = lambda cur_, o_, j_, s_, *a, **k: (o_, j_, s_)
    rb._pocket_ties = lambda cur_, o_, j_, s_, *a, **k: (o_, j_, dict(s_, pocket_ties={'first': list(first)}) if first else s_)
    aside, rb._lanes_aside = rb._lanes_aside, lambda cur_, o_, j_, s_, *a, **k: (asides.append((s_.get('pocket_ties') or {}).get('first')) or s_, False)
    try:
        b0 = os.path.join(td, 'b.kicad_pcb')
        cb.copy_board(BOARD, b0)
        o = os.path.join(td, f'o{len(os.listdir(td))}.kicad_pcb')
        rb.route_buses(b0, o, [('U1', d_) for d_ in NETS], log=quiet, **SIZES)
        js = json.load(open(o[:-len('.kicad_pcb')] + '.bus/summary.json'))
        return list(calls), json.load(open(js['buses'][0]['group']))
    finally:
        (nb_.route_grouped, rb._router_step, rb._escalated, rb._cut_ties, rb._supply_ties, rb._pocket_ties,
         rb.pocket_shut) = saved
        rb._lanes_aside = aside


with tempfile.TemporaryDirectory() as td:
    tag = 'U1-A_B_C'
    got, sj_ = run_lay(td, group_sj(td, {'DP2_N'}))
    want = [('ties', f'{tag}.kicad_pcb', ['DP2_N']), ('router', f'{tag}.cuts.kicad_pcb', False, ['DP2_N'])]
    check('4. a load cut and a net the router takes open: the ties (told the router\'s net), then the router on '
          'the tied board, the group not laid again -- no rung', got == want, got)
    check('4. ...the board the router left clean stands, the ties\' record with it',
          sj_['grade']['open'] == [] and sj_['grade']['walled']['walled'] == [] and sj_.get('cut_ties') == {'cut': [CUT]},
          {k_: sj_.get(k_) for k_ in ('grade', 'cut_ties')})
    got, _sj = run_lay(td, group_sj(td, {'DP2_N'}), ties_ok=False)
    check('5. the ties tie nothing clean: the escalation from the lay, the router not asked first',
          got[:2] == [('ties', f'{tag}.kicad_pcb', ['DP2_N']), ('escalation', f'{tag}.kicad_pcb')], got)
    # (after an escalation the router step routes what the group's lay left, as before: the calls after it)
    got, _sj = run_lay(td, group_sj(td, {'DP2_N'}), router_clean=False)
    check('6. the router leaves the tied board open: both thrown away, the escalation from the lay',
          got[:3] == want + [('escalation', f'{tag}.kicad_pcb')], got)
    got, _sj = run_lay(td, group_sj(td, {'DP2_N'}, walled=('B7',)))
    check('7. a ball walled in that is not the router\'s: the escalation, no cheap repair',
          got[:1] == [('escalation', f'{tag}.kicad_pcb')] and not any(c_[0] == 'ties' for c_ in got), got)
    was_, rb.LAST_ASKED = rb.LAST_ASKED, 0
    try:
        got, _sj = run_lay(td, group_sj(td, {'DP2_N'}))
    finally:
        rb.LAST_ASKED = was_
    check(f'7. more left than the router is asked for first (LAST_ASKED, {was_}, twice what any other remedy is asked for: {rb.HOPELESS}): the escalation, no cheap repair',
          was_ == 2 * rb.HOPELESS and got[:1] == [('escalation', f'{tag}.kicad_pcb')] and not any(c_[0] == 'ties' for c_ in got), got)
    got, _sj = run_lay(td, group_sj(td, {'DP2_N'}), shut=['R1.3 (X)'])
    check('15. a pocket the lanes shut a pad in, beside a load cut and a net open: the escalation at once',
          got[:1] == [('escalation', f'{tag}.kicad_pcb')] and not any(c_[0] == 'ties' for c_ in got), got)
    for first in ([], ['C1.1']):
        run_lay(td, group_sj(td, {'DP2_N'}), router_clean=False, first=first)
        check('16. a pocket still over-full once its pads are tied: the lanes in its way are asked to move, each lay' if first else '16. ...none over-full: they are not asked for it',
              asides.count(['C1.1']) == (2 if first else 0) and asides[-1] == (first or None), asides)
rb.is_array = real_arr

# ---- 8. router_args: the inner pours at the chain's price
INNER_LAYERS = ('\t\t(0 "F.Cu" signal)\n\t\t(4 "In1.Cu" signal)\n\t\t(6 "In2.Cu" signal)\n\t\t(2 "B.Cu" signal)\n')


def four_layer(path):
    txt = _HEAD.replace('\t\t(0 "F.Cu" signal)\n\t\t(2 "B.Cu" signal)\n', INNER_LAYERS)
    z = _zone('GND', [(1, 1), (39, 1), (39, 29), (1, 29)]).replace('(layer "F.Cu")', '(layer "In1.Cu")')
    parts = [txt, _pad_fp('J1', 5, 15, 'SIG'), _pad_fp('J2', 35, 15, 'SIG'), _pad_fp('J3', 20, 5, 'GND')]
    corners = [(0, 0), (40, 0), (40, 30), (0, 30)]
    parts += [_edge(*corners[i], *corners[(i + 1) % 4]) for i in range(4)] + [z, ')\n']
    open(path, 'w', encoding='utf-8', newline='\n').write(''.join(parts))
    return run_utils.evidence(path, 'four-layer board')


with tempfile.TemporaryDirectory() as td:
    with contextlib.redirect_stdout(io.StringIO()):
        p4 = parse_kicad_pcb(four_layer(os.path.join(td, 'four.kicad_pcb')))
    if p4.board_info.copper_layers != ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'] or not p4.zones:
        raise SystemExit(f'BROKEN TEST: the four-layer board parses as {p4.board_info.copper_layers}, '
                         f'{len(p4.zones or [])} zone(s)')
    args = rb.router_args(p4, {})
    was = os.environ.pop(rb.ESCALATION_SETTING, None)
    free = rb.router_args(p4, {})
    os.environ[rb.ESCALATION_SETTING] = 'board'
    own = rb.router_args(p4, {})
    os.environ.pop(rb.ESCALATION_SETTING)
    if was is not None:
        os.environ[rb.ESCALATION_SETTING] = was
    check("8. ...and told the step's own policy: under the board's own rules every route of the step's keeps them too (left to route.py's default one of them set vias finer than the board allows and lowered the project's "
          'hole distance, by which the step then graded its board clean)', '--escalation' not in free and own == free + ['--escalation', 'board'], (free, own))
    costs = [float(c) for c in args[args.index('--layer-costs') + 1:args.index('--layer-costs') + 5]]
    check(f'8. the router\'s inner pour at the chain\'s price after a bus step ({ar.PLANE_FALLBACK_COST:g}), the '
          f'unpoured inner layer and the surfaces at 1', costs == [1.0, ar.PLANE_FALLBACK_COST, 1.0, 1.0], costs)


# ---- 9-13. a run of the router that cuts a pour: judged as a cut of the lanes is
# (a locked track of another net across the whole height on B.Cu: the way between the board's halves is F.Cu's)
WALL = ('\t(segment\n\t\t(start 20 0.4)\n\t\t(end 20 29.6)\n\t\t(width 0.2)\n\t\t(locked yes)\n'
        '\t\t(layer "B.Cu")\n\t\t(net "WALL")\n\t\t(uuid "00000000-0000-0000-0000-000000000001")\n\t)\n')


def ring(x, y, r):
    """locked tracks of another net round (x, y) on both layers: no way in or out"""
    q = [(x - r, y - r), (x + r, y - r), (x + r, y + r), (x - r, y + r)]
    return ''.join(f'\t(segment\n\t\t(start {a[0]} {a[1]})\n\t\t(end {b[0]} {b[1]})\n\t\t(width 0.2)\n\t\t(locked yes)\n\t\t(layer "{L}")\n'
                   f'\t\t(net "WALL")\n\t\t(uuid "00000000-0000-0000-0001-{i:011d}{k}")\n\t)\n'
                   for k, L in enumerate(('F.Cu', 'B.Cu')) for i, (a, b) in enumerate(zip(q, q[1:] + q[:1])))


def crosscut(path, span=True, more=0, shut=False):
    """SIG from J1, inside a ZONE_NET pour on F.Cu, to J2; SIG2 from J5 to J6 across that pour, whose two pads (at its
    top and bottom ends) it joins and nothing else does -- tests/test_1260_pour_cut_audit.py's board, B.Cu walled
    across -- `span` False: the pour, and its second pad, stop short of SIG2's way. `more`: so many pads more at each
    end of the pour -- a cut then takes more of its pads apart than the two nets join. `shut`: J6 with a ring round it"""
    parts = [_HEAD, _pad_fp('J1', 20, 15, 'SIG'), _pad_fp('J2', 35, 15, 'SIG'),
             _pad_fp('J3', 20, 1.2, 'ZONE_NET'), _pad_fp('J4', 20, 28.8 if span else 11, 'ZONE_NET'),
             _pad_fp('J5', 5, 21, 'SIG2'), _pad_fp('J6', 35, 21, 'SIG2'), WALL, ring(35, 21, 2) if shut else '']
    parts += [_pad_fp(f'J{10 * e + i}', 22 + 2 * i, y, 'ZONE_NET') for e, y in ((3, 1.2), (4, 28.8)) for i in range(more)]
    corners = [(0, 0), (40, 0), (40, 30), (0, 30)]
    parts += [_edge(*corners[i], *corners[(i + 1) % 4]) for i in range(4)]
    parts += [_zone('ZONE_NET', [(14, 0), (26, 0), (26, 30 if span else 18), (14, 30 if span else 18)]), ')\n']
    open(path, 'w', encoding='utf-8', newline='\n').write(''.join(parts))
    return run_utils.evidence(path, 'crosscut board')


def cut_load(pcb):
    """the pour's second pad as the step's grade names a load cut off its island (supply_cuts), where the routes part
    the two: {} or its walled grade, the piece of the pour the first pad stands on, short of the crossing, its fill"""
    if not rb.open_on(pcb, [('J3', ['J4'], ['ZONE_NET'])]):
        return {'walled': []}
    nets = {i for i, n_ in pcb.nets.items() if n_.name in ('SIG', 'SIG2')}
    y = min((min(s_.start_y, s_.end_y) for s_ in pcb.segments if s_.net_id in nets and s_.layer == 'F.Cu'
             and min(s_.start_x, s_.end_x) < 14 and max(s_.start_x, s_.end_x) > 14), default=0.0) - 0.8
    k = 'J4.1 (ZONE_NET)'
    return {'walled': ['J4.1'], 'supply_cut': [k], 'supply_cut_at': {k: [14.0, y - 4, 26.0, 29.8]},
            'supply_cut_to': {k: [['F.Cu', [[14.0, y - 4], [18.0, y - 4], [18.0, y], [14.0, y]]]]}}


def router_run(td, name, route=None, cuts=False, tie=True, lay_walled=(), **kw):
    """_router_step, the group not laid again, on the crosscut board (crosscut's `kw`), route.py run for real -- or by
    `route` --, the step's graders stood in by the router nets' own connectivity and, with `cuts`, by whether the
    pour's two pads are still one piece (cut_load); `tie` False: no tie of a cut load leaves the board clean;
    `lay_walled` the pads the group's lay had walled in. -> (what it returns, its log, route.py's own logs)"""
    import whole_route as wr
    said = []
    lay_b = crosscut(os.path.join(td, f'{name}.kicad_pcb'), **kw)
    js = lay_b[:-len('.kicad_pcb')] + '.summary.json'
    sj = {'grade': grade(walled=lay_walled), 'buses': [], 'field': None}
    json.dump(sj, open(js, 'w'))
    router = [dict(src='J1', dest='J2', group='J1', nets=1, names=['SIG'], legs=[]),
              dict(src='J5', dest='J6', group='J1', nets=1, names=['SIG2'], legs=[])]

    def graded(board_, routed_, buses_, work_, log=None, tag='', field=None, router=()):
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(routed_)
            r_open = rb.open_on(pcb, router)
            walled = cut_load(pcb) if cuts else {'walled': []}
        return dict(open=[], drc={'n': 0}, walled=walled, plane_balls={'off': []},
                    router=dict(open=r_open, walled=[], drc=0))
    saved = (rb.board_grade, rb.plan_boxed_start, rb.pockets_full, rb._cut_ties, wr.run)
    rb.board_grade = graded
    rb.plan_boxed_start = lambda *a, **k: (lambda: None)
    rb.pockets_full = lambda *a, **k: []
    if route:
        wr.run = route
    if not tie:
        rb._cut_ties = lambda *a, **k: said.append(f'asked with {sorted(a[8])} walled in all the same')
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            got = rb._router_step(lay_b, lay_b, js, 0, sj, [('J1', 'J2')], router, None, True, said.append, {},
                                  lay_again=False)
    finally:
        rb.board_grade, rb.plan_boxed_start, rb.pockets_full, rb._cut_ties, wr.run = saved
    work = lay_b[:-len('.kicad_pcb')] + '.router'
    logs = {f_: open(os.path.join(work, f_), errors='replace').read() for f_ in sorted(os.listdir(work)) if f_.endswith('.log')}
    return got, said, logs


def pour_whole(got):
    """whether the pour's two pads are one piece of copper on the board the router step handed on"""
    with contextlib.redirect_stdout(io.StringIO()):
        return rb.open_on(parse_kicad_pcb(got[0]), [('J3', ['J4'], ['ZONE_NET'])]) == []


with tempfile.TemporaryDirectory() as td:
    got9, said9, logs9 = router_run(td, 'way_back')
    if 'Pour cut (#1260): ZONE_NET' not in logs9['r1.log'] or pour_whole(got9):
        raise SystemExit('BROKEN TEST: route.py did not cut the pour on the crosscut board -- nothing to judge:\n'
                         + logs9['r1.log'][-1500:])
    check('9. a run that cut a pour, no pad of it named without a way back: it stands, both nets joined',
          got9[4]['open'] == [] and not got9[4]['mute'] and rb._group_key(got9[3]) == (0, 0, 0),
          (got9[4]['open'], got9[4]['mute'], rb._group_key(got9[3])))
    check('9. ...the log says which pour', any('pour guard names a pour its run cut' in s_ and 'ZONE_NET' in s_
                                               for s_ in said9), [s_ for s_ in said9 if 'pour' in s_])
    got10, said10, logs10 = router_run(td, 'tied', cuts=True)
    tie_ = (got10[4]['rounds'][0].get('cut_ties') or {})
    check('10. the pad the run cut off its pour named with no way back: tied where it stands by the ties of the lanes\' '
          'cuts, the pour\'s pads one piece, the round standing with both nets',
          got10[4]['open'] == [] and rb._group_key(got10[3]) == (0, 0, 0) and pour_whole(got10)
          and tie_.get('cut') == ['J4.1 (ZONE_NET)'] and tie_.get('tracks', 0) > 0,
          (got10[4]['open'], rb._group_key(got10[3]), pour_whole(got10), tie_, [s_ for s_ in said10 if 'suppl' in s_]))
    got11, said11, logs11 = router_run(td, 'no_tie', cuts=True, tie=False, lay_walled=['J4.1', 'J9.1'])
    check('11. a pad the lay had walled in for another reason may stay so on a tied board, a cut load not',
          "asked with ['J9.1'] walled in all the same" in said11, [s_ for s_ in said11 if 'asked with' in s_])
    check('11. ...where no tie leaves the board clean, its net is asked of route.py by itself as any pad\'s named walled '
          'in is, and joined so',
          [j_['pad'] for j_ in got11[4]['joined']] == ['J4.1'] and not got11[4]['rounds'][0].get('cut_ties')
          and pour_whole(got11) and rb._group_key(got11[3]) == (0, 0, 0),
          (got11[4]['joined'], pour_whole(got11), rb._group_key(got11[3])))

    # (three pads taken apart for two nets joined: route.py's improvement gate takes the board back)
    got12, said12, logs12 = router_run(td, 'gate', cuts=True, more=2)
    if '"verdict": "reject"' not in logs12['r1.log'] or '"rejected_on_excluded_plane_nets_alone": true' not in logs12['r1.log']:
        raise SystemExit('BROKEN TEST: route.py\'s improvement gate did not throw its run away for the pour alone:\n'
                         + logs12['r1.log'][-2500:])
    check('12. a run route.py\'s own gate threw away for the pour it cut alone: routed again with the gate set aside, '
          'the pad tied, the round standing',
          'r1_ungated.log' in logs12 and got12[4]['open'] == [] and not got12[4]['mute'] and pour_whole(got12)
          and rb._group_key(got12[3]) == (0, 0, 0),
          (sorted(logs12), got12[4]['open'], got12[4]['mute'], pour_whole(got12), rb._group_key(got12[3])))
    asked = []

    def lost_too(cmd, env, log_path=None, own_process=False, **kw):
        """route.py's gate throwing a run away for a net it lost as well as for the pour"""
        out_, js_ = cmd[2], cmd[cmd.index('--json-out') + 1]
        shutil.copyfile(cmd[1], out_)
        json.dump({'improvement_gate': {'verdict': 'reject', 'lost': ['OTHER'], 'worsened': [['ZONE_NET', 1, 2]],
                                        'rejected_on_excluded_plane_nets_alone': False}}, open(js_, 'w'))
        open(log_path, 'w').write('stood in\n')
        asked.append(os.path.basename(out_))
        return (0,)
    got13, said13, logs13 = router_run(td, 'lost', route=lost_too)
    check('13. ...one it threw away for a net it lost as well: not asked again, no verdict and no lesson drawn',
          asked == ['r1.kicad_pcb'] and any('its improvement gate' in m_ for m_ in got13[4]['mute'])
          and sorted(got13[4]['open']) == ['SIG', 'SIG2'], (asked, got13[4]['mute'], got13[4]['open']))
    got14, said14, logs14 = router_run(td, 'short', span=False)
    check('14. the pour short of their way: nothing cut, the run stands, both nets joined',
          got14[4]['open'] == [] and not got14[4]['mute'] and 'Pour cut' not in logs14['r1.log'],
          (got14[4]['open'], got14[4]['mute']))
    got17, said17, logs17 = router_run(td, 'shut', shut=True, lay_walled=['J6.1'])
    lay17 = os.path.join(td, 'shut.kicad_pcb')
    check('17. a net with no way at any size: the lay given back as it was, thrown away by its own key',
          got17[0] == lay17 and got17[4] is None and rb._group_key(got17[3]) == (0, 0, 1), (got17[0], got17[4], rb._group_key(got17[3])))
    check('17. ...route.py asked once, ended by its plan before it routed, the net named',
          sorted(logs17) == ['r1.log'] and 'Plan: no way for SIG2, and the run counts only whole' in logs17['r1.log']
          and not os.path.exists(os.path.join(td, 'shut.router', 'r1.kicad_pcb')) and any('no way for SIG2' in s_ for s_ in said17),
          (sorted(logs17), said17))

# ---- 16. the pocket's pads asked of route.py together
def shut_of(td, joins, poured=(), had=(), why=None):
    """pocket_shut on a board with a pocket of two pads, R1.1 (A) and R2.1 (B), a way for one of them: `joins` the nets
    route.py joins, `poured` those with a pour, `had` the pads left so on the board the group came in with, `why` its
    no verdict. -> (what it names, the nets route.py was asked)"""
    asked = []
    path = os.path.join(td, 'pocket.kicad_pcb')
    at = {'A': (10, 30, 10), 'B': (10, 30, 14)}
    parts = [_HEAD] + [_pad_fp(ref, x, y, n) for n, (x, x2, y) in at.items()
                       for ref, x in ((f'R{" AB".index(n)}', x), (f'J{" AB".index(n)}', x2))]
    parts += [_edge(0, 0, 40, 0), _edge(40, 0, 40, 30), _edge(40, 30, 0, 30), _edge(0, 30, 0, 0), ')\n']
    open(path, 'w', encoding='utf-8', newline='\n').write(''.join(parts))
    pk = dict(ref='R1+R2', refs=['R1', 'R2'], layer='F.Cu', nets={'A': ['R1.1'], 'B': ['R2.1']},
              net_of={'R1.1': 'A', 'R2.1': 'B'}, pads=['R2.1'], poured=list(poured))

    def alone(board_, to, nets, keys, args):
        asked.append(list(nets))
        txt = open(board_, encoding='utf-8').read().rstrip()
        txt = txt[:-1] + ''.join(
            f'\t(segment\n\t\t(start {at[n][0]} {at[n][2]})\n\t\t(end {at[n][1]} {at[n][2]})\n\t\t(width 0.2)\n\t\t(layer "F.Cu")\n'
            f'\t\t(net "{n}")\n\t\t(uuid "00000000-0000-0000-0000-00000000000{i}")\n\t)\n' for i, n in enumerate(joins)) + ')\n'
        open(to, 'w', encoding='utf-8', newline='\n').write(txt)
        return why
    saved = (rb.pockets_full, rb.route_alone)
    rb.pockets_full = lambda board_, path_, sj_, sizes_, names=(), of=None: \
        [pk] if of is None else [dict(pk, pads=list(had))] if had else []
    rb.route_alone = alone
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            return rb.pocket_shut(BOARD, path, {'buses': []}, {}), asked
    finally:
        rb.pockets_full, rb.route_alone = saved


if has('pocket_shut', 'route_alone'):
    with tempfile.TemporaryDirectory() as td:
        got = shut_of(td, ['A'])
        check('16. the pocket\'s two nets asked together, the pad left apart named', got == (['R2.1 (B)'], [['A', 'B']]), got)
        got = shut_of(td, ['A', 'B'])
        check('16. ...both joined: none', got == ([], [['A', 'B']]), got)
        got = shut_of(td, ['A'], why='route.py wrote no board')
        check('16. ...no verdict: none', got == ([], [['A', 'B']]), got)
        got = shut_of(td, ['A'], poured=['B'])
        check('16. ...a pad of a poured net in it: not asked', got == ([], []), got)
        got = shut_of(td, ['A'], had=['R2.1'])
        check('16. ...left so by the board the group came in with: not asked', got == ([], []), got)

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
