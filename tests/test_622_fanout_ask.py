#!/usr/bin/env python3
"""The supply ties' gate asks the chain's own fanouts: a tie on the ground a part's escapes take is taken out
(awx/chain_fanouts.py, route_bus.fanout_ask, route_bus._fanouts_lost, route_bus._tie_gate's `stubs`,
route_bus._supply_ties' `chain`).

  python3 tests/test_622_fanout_ask.py

The chain after the bus step fans out the parts the bus step did not serve, each by a ladder of rungs: stub escapes
first, under-pad vias when a stub is dropped. A supply tie laid past the ends of two pads of a small four-sided part
took their stubs; the chain kept the part's next rung, no fanout then said where the part's escapes end, the whole
board routed on its fine grid and a rail shipped open -- on a board every measure of the bus step had passed. The bus
step now asks the chain's own fanouts (autoroute's plan and ladders, run by chain_after_bus's own main and stopped
after them) of the board without its ties and, where a tie stands on an escape's ground, of the board with them.

1. chain_fanouts.py on a board with one four-sided part: the part's rung, its escapes by net; with a track of
   another net laid across the ground of its stubs, the stub rung drops that net and a later rung is kept;
2. route_bus._fanouts_lost, the real ask: no tie on an escape's ground -- the tied board is not asked, nothing is
   lost; a tie across the stubs -- the part, and the net whose escape it lost. That part alone is fanned out then, round
   the escapes of the parts before it;
3. the gate (route_bus._tie_gate, `stubs`): the tie on the lost escape's ground goes, by the piece; a tie of the
   escape's own net and a tie off that ground stay;
4. route_bus._supply_ties with the chain's facts (`chain`): the pass's tie across an escape is taken out and the
   pass is kept with its other ties; the summary says what the ask cost;
5. an ask that does not run is said;
6. what is asked, and when: nothing where the pass ties nothing; the chain's fanouts, of the board as it stood and of the tied one, while the tied board's plan runs; and the route step's plan
   of the board as it stood only where the tied board's names somebody -- 400 s of a large board's 940 for the ties, for nothing on fifteen boards of eighteen.
"""
import contextlib
import json
import os
import subprocess
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import field_ties as ft  # noqa: E402
import route_bus as rb  # noqa: E402
import rules as _rules  # noqa: E402
from synth import make_net, make_pad, make_pcb  # noqa: E402

fails = []


def check(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


DRIVER = os.path.join(ROOT, 'awx', 'chain_fanouts.py')
FIXTURE = os.path.join(ROOT, 'kicad_files', 'qfn_diffpair_escape.kicad_pcb')     # one four-sided part, 0.5 mm pitch
RULES = types.SimpleNamespace(track=0.127, fan_track=0.127, via_size=0.45, via_drill=0.2, clearance=0.127, grid=0.05,
                              hole_to_hole=0.25, name='R')


def stage(td, name, tie=None):
    """the fixture as a bus step's board in `td`/`name` (its summary beside it, no bus), `tie` a track
    (x1, y1, x2, y2) of another net laid on its front"""
    d = os.path.join(td, name)
    os.makedirs(os.path.join(d, 'bus.bus'))
    text = open(FIXTURE).read()
    if tie:
        end = text.rstrip().rfind(')')
        text = text[:end] + (f'\t(segment (start {tie[0]} {tie[1]}) (end {tie[2]} {tie[3]}) (width 0.127) '
                             f'(layer "F.Cu") (net "TIE") (uuid "11111111-2222-3333-4444-555555555555"))\n)\n')
    b = os.path.join(d, 'bus.kicad_pcb')
    open(b, 'w').write(text)
    json.dump({'buses': []}, open(os.path.join(d, 'bus.bus', 'summary.json'), 'w'))
    return b


def ask(board, td, name):
    out = os.path.join(td, name + '.json')
    subprocess.run([sys.executable, '-X', 'utf8', DRIVER, board, board, out], capture_output=True, text=True)
    return json.load(open(out))['parts'] if os.path.isfile(out) else None


TIE = (8.9, 8.3, 10.1, 8.3)             # across the ground of the part's two stubs of one net
have = os.path.isfile(DRIVER) and hasattr(rb, 'fanout_ask')
with tempfile.TemporaryDirectory() as td:
    bare, tied = stage(td, 'bare'), stage(td, 'tied', TIE)
    # ---- 1. the chain's own fanouts, run and stopped
    if not os.path.isfile(DRIVER):
        check(False, '1. the chain\'s own fanouts can be asked of a board -- awx/chain_fanouts.py is not there: nothing '
                     'runs the chain\'s fanout of a part but the chain itself, after the bus step is over')
    else:
        a, b = ask(bare, td, 'a'), ask(tied, td, 'b')
        part = next(iter(a or {}), None)
        pa, pb = (a or {}).get(part) or {}, (b or {}).get(part) or {}
        net = next(iter(pa.get('escapes') or {}), None)
        check(bool(pa) and pa['rung'] == 0 and pa['escaped'] >= 1 and bool(net) and pa['escapes'][net]['tracks'],
              f'1. the part\'s fanout as the chain runs it: rung {pa.get("rung")}, {pa.get("escaped")} escaped, the '
              f'copper of its escapes by net ({sorted(pa.get("escapes") or {})})')
        r0 = next((r for r in pb.get('runs') or () if r['rung'] == 0), {})
        check(bool(pb) and (pb['rung'] is None or pb['rung'] > 0) and net in (r0.get('unescaped') or ()),
              f'1. ...and with a track of another net across its stubs\' ground: the stub rung drops '
              f'{r0.get("unescaped")}, rung {pb.get("rung")} is kept')

    # ---- 2. the ask itself, through the bus step's own call
    if not have or not hasattr(rb, '_fanouts_lost'):
        check(False, '2. the bus step asks the chain\'s fanouts what its ties cost them -- route_bus has no '
                     'fanout_ask / _fanouts_lost: the ties are graded by the bus step\'s own measures alone')
    else:
        saved = _rules.active
        _rules.active = lambda: RULES
        try:
            chain = dict(pre=bare, buses=[], sizes={})
            facts = rb._fan_facts({})
            fans0, _s, _w = rb.fanout_ask(bare, bare, [], facts)
            # (an ask whose driver writes no report says why, never reads as a part that lost nothing)
            fx_, _sx, why_x = rb.fanout_ask(bare[:-len('.kicad_pcb')] + '.missing.kicad_pcb', bare, [], facts)
            check(fx_ is None and bool(why_x) and 'wrote no report' in why_x,
                  f'2. an ask whose driver fails returns no parts and says why -- {fx_!r}, {why_x!r}')
            ways = rb._escape_ways(fans0, {'TIE': 9, net: 1}, RULES.clearance, RULES.grid)
            asked = []
            real = rb.fanout_ask
            rb.fanout_ask = lambda *a_, **k_: (asked.append(a_[1]), real(*a_, **k_))[1]
            tie = [dict(start=TIE[:2], end=TIE[2:], width=0.127, layer='F.Cu', net_id=9)]
            off = [dict(start=(20.0, 20.0), end=(21.0, 20.0), width=0.127, layer='F.Cu', net_id=9)]
            lost0, _s, _w = rb._fanouts_lost(chain, tied, fans0, ways, off, [], facts)
            n0 = len(asked)
            lost1, _s, _w = rb._fanouts_lost(chain, tied, fans0, ways, tie + off, [], facts)
            # (a part an ask found no worse off is not asked again while the same ties stand on its escapes)
            seen = set()
            same0, _s, _w = rb._fanouts_lost(chain, bare, fans0, ways, tie, [], facts, seen)
            n1 = len(asked)
            same1, _s, _w = rb._fanouts_lost(chain, bare, fans0, ways, tie, [], facts, seen)
            rb.fanout_ask = real
            check(lost0 == [] and n0 == 0,
                  f'2. no tie on an escape\'s ground: the tied board is not asked and nothing is lost -- {lost0}, '
                  f'{n0} ask(s)')
            check(lost1 == [(part, [net])] and n1 == 2,
                  f'2. a tie across the stubs: the part and the net whose escape the chain\'s fanout loses -- {lost1}')
            check(same0 == [] and same1 == [] and len(asked) == n1,
                  f'2. ...and a part an ask found no worse off is not asked again for the same ties -- '
                  f'{len(asked) - n1 + 1} ask(s) for two calls')
            # (U9's escapes, of a net the board has, stand where the tie did: a part before is on the board with what it laid, one after it not yet)
            u9 = {'U9': dict(escapes={'DP1_N': dict(tracks=[[*TIE, 0.127, 'F.Cu']], vias=[])})}
            rungs = []
            for others in ({**u9, part: fans0[part]}, {part: fans0[part], **u9}):
                fans1, _s, why1 = rb.fanout_ask(bare, bare, [], facts, only=[part], others=others)
                rungs.append((fans1 or {}).get(part, {}).get('rung', why1))
            fans1, _s, _w = rb.fanout_ask(bare, bare, [], facts, only=['U9'], others={**u9, part: fans0[part]})
            check(rungs[1] == 0 != rungs[0] and part not in {r for r, f in fans1.items() if f['rung'] is not None},
                  f'2. one part asked alone: round the escapes of those before it, not of those after; no other is fanned out -- rungs {rungs}, {fans1}')
        finally:
            _rules.active = saved

# ---- 3. the gate
V_, S_ = 1, 2
NETS = {V_: make_net(V_, 'V'), S_: make_net(S_, 'S')}
PCB = make_pcb(nets=NETS, footprints={})


def T(x1, y1, x2, y2, net=V_, layer='F.Cu'):
    return {'start': (x1, y1), 'end': (x2, y2), 'width': 0.12, 'layer': layer, 'net_id': net}


ESCAPE = dict(runs=[('F.Cu', [(5.0, 5.0 + 0.05 * k) for k in range(11)])], places=[], half=0.06, via=0.0,
              clearance=0.1, slack=0.0, net=S_)             # net S leaves its pad at (5, 5) straight down, half a mm
import inspect  # noqa: E402
if 'stubs' not in inspect.signature(rb._tie_gate).parameters:
    check(False, '3. the gate answers an escape the chain\'s fanout lost -- _tie_gate takes no `stubs`: a tie on a '
                 'part\'s escape ground is no thing the gate knows')
else:
    import copy_board as cb
    across = [T(4.5, 5.3, 5.5, 5.3)]                         # V's tie across the escape's ground
    own = [T(5.0, 5.0, 5.0, 5.4, net=S_)]                    # copper of the escape's own net on it
    off = [T(7.0, 5.0, 7.0, 6.0)]                            # V's tie a full 2 mm off it
    relaid = []
    saved = (ft.relay, rb.parse_kicad_pcb_quiet, cb.copy_board)
    ft.relay = lambda board, tracks, vs: relaid.append(list(tracks))
    rb.parse_kicad_pcb_quiet = lambda path: PCB
    cb.copy_board = lambda s, d: None
    g = {'open': [], 'drc': {'n': 0}, 'walled': {'walled': [], 'supply_cut': []}, 'plane_balls': {'off': []},
         'router': {'open': []}}
    try:
        tr, vs, told = rb._tie_gate('in', 'base', 'tied', across + own + off, [], g, g, [],
                                    stubs=[('U9', 'S', ESCAPE)])
        check(tr == own + off and relaid and relaid[-1] == own + off and any('U9' in s_ for s_ in told),
              f'3. the tie on the lost escape\'s ground goes; the escape\'s own net\'s copper and a tie off that ground '
              f'stay -- left {[(t["net_id"], t["start"]) for t in tr]}; {told}')
    finally:
        ft.relay, rb.parse_kicad_pcb_quiet, cb.copy_board = saved

# ---- 4. the supply ties' step with the chain's facts
if 'chain' not in inspect.signature(rb._supply_ties).parameters:
    check(False, '4. the supply ties ask the chain\'s fanouts -- _supply_ties takes no `chain`: a pass whose tie costs '
                 'a part its stub escapes is kept as it is')
else:
    import copy_board as cb
    PAD = make_pad(V_, 10.0, 10.0, ref='C1', num='2', net_name='V', layers=('F.Cu',))
    pcb4 = make_pcb(nets=NETS, footprints={'C1': types.SimpleNamespace(pads=[PAD])})
    pass_tracks = [T(4.5, 5.3, 5.5, 5.3), T(7.0, 5.0, 7.0, 6.0)]
    g = {'open': [], 'drc': {'n': 0}, 'walled': {'walled': [], 'supply_cut': []}, 'plane_balls': {'off': []},
         'router': {'open': []}}
    asks, said, state = [], [], {'tracks': list(pass_tracks)}
    part0 = {'U9': dict(rung=0, escaped=3, failed=0, runs=[dict(rung=0, escaped=3, failed=0, grazes=0, unescaped=[])],
                        escapes={'S': dict(tracks=[[5.0, 5.0, 5.0, 5.5, 0.12, 'F.Cu']], vias=[])})}

    def fake_fan(pre, path, buses, facts, escapes=True, only=(), others=None):
        tied_ = path.endswith('.ties.kicad_pcb')
        asks.append('tied' if tied_ else 'bare')
        hit = tied_ and any(t['start'] == (4.5, 5.3) for t in state['tracks'])
        return ({'U9': dict(rung=1, escaped=3, failed=0,
                            runs=[dict(rung=0, escaped=2, failed=1, grazes=0, unescaped=['S']),
                                  dict(rung=1, escaped=3, failed=0, grazes=0, unescaped=[])], escapes={})} if hit
                else part0), 1.0, None

    def fake_plan(path, pads=False):
        a_ = lambda: set()     # noqa: E731
        a_.ways, a_.pads = (lambda: {}), (lambda: set())
        return a_

    @contextlib.contextmanager
    def installed(rr):
        yield
    saved = dict(ins=rb._installed, pq=rb.parse_kicad_pcb_quiet, bg=rb.board_grade, pb=rb.plan_boxed_start,
                 pk=rb._packs, fa=rb.fanout_ask, lay=ft.lay_after, rl=ft.relay, cp=cb.copy_board, ac=_rules.active)
    rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade = installed, (lambda path: pcb4), (lambda *a_, **k_: g)
    rb.plan_boxed_start, rb._packs, rb.fanout_ask = fake_plan, (lambda path, sj_, parts: ([], [])), fake_fan
    def fake_lay(board, parts, log, packs=(), lanes=()):
        return dict(pads=[PAD], tied=[('C1', '2')], tracks=list(pass_tracks), vs=[], segments=len(pass_tracks), vias=0,
                    secs=0.0, exit=0)
    ft.lay_after = fake_lay
    ft.relay = lambda board, tracks, vs: state.update(tracks=list(tracks))
    cb.copy_board = lambda s, d: open(d, 'w').write('(kicad_pcb)\n')
    _rules.active = lambda: RULES
    try:
        with tempfile.TemporaryDirectory() as td:
            step_out = os.path.join(td, 'g.kicad_pcb')
            open(step_out, 'w').write('(kicad_pcb)\n')
            out_b, _js, sj_new = rb._supply_ties(
                os.path.join(td, 'in.kicad_pcb'), step_out, os.path.join(td, 'g.summary.json'),
                {'grade': g, 'buses': [], 'field': None}, [('U1', 'U2')],
                lambda *a_: said.append(' '.join(str(x) for x in a_)),
                chain=dict(pre=os.path.join(td, 'in.kicad_pcb'), buses=[('U1', 'U2')], sizes={}))
        st = sj_new.get('supply_ties') or {}
        check(out_b != step_out and st.get('tracks') == 1 and asks == ['bare', 'tied']
              and any('U9' in s_ and 'taken out' in s_ for s_ in said),
              f'4. the pass\'s tie across an escape is taken out and the pass is kept with its other tie; no tie '
              f'stands on an escape\'s ground then, and the chain is not asked a third time -- kept '
              f'{out_b != step_out}, {st.get("tracks")} track(s), asks {asks}; {[s_[-190:] for s_ in said][-1:]}')
        check('fanout_ask_secs' in st and st.get('fanout_ask_parts') == ['U9'],
              f'4. ...and the step\'s summary says what the ask cost -- {st.get("fanout_ask_secs")} s, parts '
              f'{st.get("fanout_ask_parts")}')
        # ---- 5. an ask that does not run is SAID: a WARNING line, the summary's reason, the step's last line
        why5 = "chain_fanouts.py wrote no report (exit 1: an error)"
        rb.fanout_ask = lambda *a_, **k_: (None, 0.0, why5)
        said.clear()
        state['tracks'] = list(pass_tracks)
        with tempfile.TemporaryDirectory() as td:
            step_out = os.path.join(td, 'g.kicad_pcb')
            open(step_out, 'w').write('(kicad_pcb)\n')
            _b5, _j5, sj5 = rb._supply_ties(
                os.path.join(td, 'in.kicad_pcb'), step_out, os.path.join(td, 'g.summary.json'),
                {'grade': g, 'buses': [], 'field': None}, [('U1', 'U2')],
                lambda *a_: said.append(' '.join(str(x) for x in a_)),
                chain=dict(pre=os.path.join(td, 'in.kicad_pcb'), buses=[('U1', 'U2')], sizes={}))
        st5 = sj5.get('supply_ties') or {}
        check(any('WARNING' in s_ and why5 in s_ for s_ in said) and st5.get('fanout_ask_failed') == why5
              and any('NOT asked' in s_ for s_ in said),
              f'5. an ask that did not run is said: a WARNING, the summary\'s reason, the last line -- '
              f'{st5.get("fanout_ask_failed")!r}; {[s_[-160:] for s_ in said][-2:]}')
        # ---- 6. WHAT IS ASKED, AND WHEN: nothing where nothing is tied; the chain's fanouts of either board while the tied board's plan runs; and that plan of the board as it stood
        # only where the tied board's names somebody, who may have had no way before
        order = []
        rb.fanout_ask = lambda pre, path, buses, facts, escapes=True, **_k: (
            order.append('fan:' + ('tied' if path.endswith('.ties.kicad_pcb') else 'bare')) or fake_fan(
                pre, path, buses, facts, escapes))

        def ties(tracks, named):
            """(what was asked, in order; whether the ties are kept) of a pass that lays `tracks`, where the plan finds no way for the nets `named` {'tied', 'bare'}"""
            def plan6(path, pads=False):
                tag_ = 'tied' if path.endswith('.ties.kicad_pcb') else 'bare'
                order.append('plan:' + tag_)
                a_ = lambda: order.append('wait:' + tag_) or set(named.get(tag_, ()))     # noqa: E731
                a_.ways, a_.pads = (lambda: {}), (lambda: set())
                return a_

            def lay6(board, parts, log, packs=(), lanes=()):
                order.append('pass')
                return dict(pads=[PAD], tied=[('C1', '2')] if tracks else [], tracks=list(tracks), vs=[], segments=len(tracks), vias=0, secs=0.0, exit=0)
            order.clear()
            rb.plan_boxed_start, ft.lay_after = plan6, lay6
            state['tracks'] = list(tracks)
            with tempfile.TemporaryDirectory() as td:
                step_out = os.path.join(td, 'g.kicad_pcb')
                open(step_out, 'w').write('(kicad_pcb)\n')
                got = rb._supply_ties(os.path.join(td, 'in.kicad_pcb'), step_out, os.path.join(td, 'g.summary.json'),
                                      {'grade': g, 'buses': [], 'field': None}, [('U1', 'U2')], lambda *a_: None,
                                      chain=dict(pre=os.path.join(td, 'in.kicad_pcb'), buses=[('U1', 'U2')], sizes={}))
            return list(order), got[0] != step_out
        asked, kept = ties([], {})
        check(asked == ['pass'] and not kept, f'6. nothing tied: nothing asked -- {asked}')
        asked, kept = ties(pass_tracks, {})
        check(kept and 'plan:bare' not in asked and asked[0] == 'pass' and max(asked.index('fan:bare'), asked.index('fan:tied')) < asked.index('wait:tied'),
              f'6. ...the plan names nobody with the ties: the board as it stood is not planned, and the fanouts are asked while that plan runs -- {asked}')
        asked, kept = ties(pass_tracks, {'tied': ['N'], 'bare': ['N']})
        check(kept and asked.count('plan:bare') == 1 and asked.index('wait:tied') < asked.index('plan:bare'),
              f'6. ...it names a net: asked then, once, and a net with no way before either is not the ties\' doing -- {asked}')
        asked, kept = ties(pass_tracks, {'tied': ['N']})
        check(not kept and asked.count('plan:bare') == 1, f'6. ...one that had a way before: the ties are not kept -- kept {kept}, {asked}')
    finally:
        (rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, rb.plan_boxed_start, rb._packs,
         rb.fanout_ask, ft.lay_after, ft.relay, cb.copy_board, _rules.active) = (
            saved[k] for k in ('ins', 'pq', 'bg', 'pb', 'pk', 'fa', 'lay', 'rl', 'cp', 'ac'))

print(f'{"FAILED: " + str(len(fails)) if fails else "ALL PASS"}')
sys.exit(1 if fails else 0)
