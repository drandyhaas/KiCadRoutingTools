#!/usr/bin/env python3
"""The bus step's two cheap repairs, in turn, before the fab escalation (awx/route_bus.py: cheap_first, cuts_first,
_clean_grade, _cut_ties, _lay_group).

  python3 tests/test_622_cheap_repairs_in_turn.py

After a group's first lay the step has two cheap repairs before it routes the whole group again a rung down the fab
ladder: the loads its lanes cut off a supply island tied where they stand (_cut_ties), and the nets its lay left that
the router takes routed by route.py (_router_step's first round). Each used to wait for the other's fault to be absent,
so a lay with both got neither.

1. cuts_first: the cut loads where every net open is one the router takes next (`open_ok`); None where another is;
2. cheap_first: (the cut loads, the router's leftovers) of a grade that fails on those alone -- both, either; None where
   a ball is walled in for another reason, a violation stands, or a net is open that the router does not take;
3. _cut_ties with `open_ok`: kept where the tied board grades clean but for those nets; not where another is open;
4. the group's lay with both faults: the ties first (told the router's nets), then the router's first round ON THE
   TIED BOARD; left clean, that board stands and no rung is laid;
5. ...the ties tying nothing clean: the escalation from the lay, the router not asked;
6. ...the router not leaving the tied board clean: what both laid thrown away, the escalation from the lay;
7. ...a ball walled in for another reason: the escalation, no cheap repair.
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

import route_bus as rb  # noqa: E402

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
        check('2. ...a load cut and a net open beside a plane ball on no pour: none, as cuts_first asks it',
              rb.cheap_first(PCB, sj, 'U1') is None)
        check('2. ...a clean group: none', rb.cheap_first(PCB, group_sj(td, set(), cut=()), 'U1') is None)
        check('2. ...a ball walled in for another reason: none',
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
calls, SJ = [], [None]


def lay(board, out_, buses, *a, **kw):
    shutil.copy(board, out_)
    json.dump(SJ[0], open(kw.get('json_out') or a[4], 'w'))
    return 0, []


def tied_board(step_out):
    out_ = step_out[:-len('.kicad_pcb')] + '.cuts.kicad_pcb'
    shutil.copy(step_out, out_)
    return out_


def run_lay(td, sj0, ties_ok=True, router_clean=True):
    """route_buses on BOARD with its group laid as `sj0` says, the ties and the router scripted. -> (the calls in
    order, the summary the group hands on)"""
    calls[:] = []
    SJ[0] = sj0

    def cut_ties_(cur_, out_, js_, sj_, grp_, log_, sizes_, open_ok=()):
        calls.append(('ties', os.path.basename(out_), sorted(open_ok)))
        if not ties_ok:
            return None
        o_ = tied_board(out_)
        j_ = o_[:-len('.kicad_pcb')] + '.summary.json'
        s_ = dict(sj_, grade=dict(sj_['grade'], walled={'walled': []}), cut_ties={'cut': [CUT]})
        json.dump(s_, open(j_, 'w'))
        return o_, j_, s_

    def router_step(cur_, out_, js_, code_, sj_, grp_, router_, k_, inproc_, log_, fr_, sizes_, one_round=False):
        calls.append(('router', os.path.basename(out_), one_round, sorted(n for r_ in router_ for n in r_['names'])))
        g_ = dict(sj_['grade'], open=[] if router_clean else list(sj_['grade']['open']))
        s_ = dict(sj_, grade=g_, router={'open': []})
        j_ = out_[:-len('.kicad_pcb')] + '.router.summary.json'
        json.dump(s_, open(j_, 'w'))
        return out_, j_, 0, s_, {'group': grp_[0][0], 'nets': 1, 'open': []}

    def escalated(cur_, out_, js_, code_, sj_, *a, **kw):
        calls.append(('escalation', os.path.basename(out_)))
        return out_, js_, code_, sj_

    saved = (nb_.route_grouped, rb._router_step, rb._escalated, rb._cut_ties, rb._supply_ties, rb._pocket_ties)
    nb_.route_grouped, rb._router_step, rb._escalated, rb._cut_ties = lay, router_step, escalated, cut_ties_
    rb._supply_ties = lambda cur_, o_, j_, s_, *a, **k: (o_, j_, s_)
    rb._pocket_ties = lambda cur_, o_, j_, s_, *a, **k: (o_, j_, s_)
    try:
        b0 = os.path.join(td, 'b.kicad_pcb')
        cb.copy_board(BOARD, b0)
        o = os.path.join(td, f'o{len(os.listdir(td))}.kicad_pcb')
        rb.route_buses(b0, o, [('U1', d_) for d_ in NETS], log=quiet, **SIZES)
        js = json.load(open(o[:-len('.kicad_pcb')] + '.bus/summary.json'))
        return list(calls), json.load(open(js['buses'][0]['group']))
    finally:
        (nb_.route_grouped, rb._router_step, rb._escalated, rb._cut_ties, rb._supply_ties, rb._pocket_ties) = saved


with tempfile.TemporaryDirectory() as td:
    tag = 'U1-A_B_C'
    got, sj_ = run_lay(td, group_sj(td, {'DP2_N'}))
    want = [('ties', f'{tag}.kicad_pcb', ['DP2_N']), ('router', f'{tag}.cuts.kicad_pcb', True, ['DP2_N'])]
    check('4. a load cut and a net the router takes open: the ties (told the router\'s net), then the router\'s first '
          'round on the tied board -- no rung', got == want, got)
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
    check('7. a ball walled in for another reason: the escalation, no cheap repair',
          got[:1] == [('escalation', f'{tag}.kicad_pcb')] and not any(c_[0] == 'ties' for c_ in got), got)
rb.is_array = real_arr

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
