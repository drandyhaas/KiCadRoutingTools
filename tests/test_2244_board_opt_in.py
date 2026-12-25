#!/usr/bin/env python3
"""#2244: the passes that move other nets' routes to close a walled-in net run
only on a board routed under `--escalation board`; the default (`fab`) and
`off` paths are upstream's, the same code and no new work.

Each change, under fab and off (does not fire) and under board (fires):
  1. the switch: pair_exchange.opt_in follows the policy batch_route read at
     the top of the run.
  2. the stranded-pad unit lap (route._stranded_pad_lap): no sub-run, file
     byte-identical, the net still left open; under board a sub-run.
  3. the exchange windows (net_rescue._exchange_windows): the gap's whole box
     alone; under board the box, then the pockets round its ends.
  4. the exchange budgets: a gap boxed in by more than EXCHANGE_MAX_NETS nets is
     asked, and every ask past EXCHANGE_NOT_KEPT_BUDGET is searched, nothing is
     spent; under board the first is skipped and the asks stop at the budget.
  5. the exchange's pending-tap guard and its one-ask-per-lift-set: neither
     consulted; under board the guard refuses and a repeated lift set is not
     asked again.
  6. the rescue's exhausted-search cache: no key, a boxed pad asked twice
     searches twice; under board the second ask runs no search.
  7. the pair-unit lap's forced-link restore: the sub-runs' forced-link state
     stands as before; under board the run's own is restored.
  8. the rule floors: fab and off as before (`rules.floor`); under board the
     board's own minimum where the fab profile raised it. Hostile rows: coarse
     rules for the lap and the cache; a .kicad_dru via rule above both floors.
  9. the lap's accept: a copy that closes its net while a net already open
     loses a connection is refused, though the stranded pads fall in total;
     the same copy with that net as it was is kept.
 10. the cache reads the keep-outs binding the net: one added or lifted
     between two asks searches again, one of another net does not.
 11. the opt-in ends with its run: after a board run that returned or raised,
     a sub-run called on its own is opted out; one inside the run is in.

    python3 tests/test_2244_board_opt_in.py
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile
from types import SimpleNamespace as NS

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import fab_tiers                                                # noqa: E402
import net_rescue                                               # noqa: E402
import pair_exchange as px                                      # noqa: E402
import protected_nets                                           # noqa: E402
import rip_restore                                              # noqa: E402
import routing_defaults as defaults                             # noqa: E402
import test_k8_budgets as kb                                    # noqa: E402
import test_rescue_exhausted_cache as xc                        # noqa: E402
import test_rescue_via_floor as vf                              # noqa: E402
from synth import RoutingBoard                                  # noqa: E402
from test_stranded_unit_lap import _walled_board                # noqa: E402

FAILS = []
POLICIES = ('fab', 'off', 'board')


def check(cond, msg):
    print(('   ok   ' if cond else '   FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def row1_switch():
    print('1. the switch')
    for pol in POLICIES:
        px.opt_in_reset(pol)
        check(px.opt_in() == (pol == 'board'), f'{pol}: opt_in {px.opt_in()}')
    # the top-level run reads it from the policy the CLI/GUI set
    import route
    src = open(route.__file__, encoding='utf-8').read()
    check('_pxb.opt_in_reset(_gep2244()[0])' in src, 'batch_route resets it from get_escalation_policy')


def row2_lap(rules=(0.25, 0.2), tag=''):
    print(f'2. {tag}the stranded-pad lap')
    for pol in POLICIES:
        px.opt_in_reset(pol)
        px.budget_reset()
        calls = []
        n, log, same, tlo = kb._lap(_walled_board(wall_far=True), rules, calls)
        if pol == 'board':
            check(bool(calls) and 'Stranded-pad lap' in log, f'{tag}board: the lap runs ({len(calls)} sub-run(s))')
        else:
            check(n == 0 and not calls and same and log == '' and 'A' in (tlo or {}),
                  f'{tag}{pol}: no sub-run, no line, file byte-identical, A left open ({calls})')
            check(px.budget_spent('lap') == 0, f'{tag}{pol}: nothing spent')


def row3_windows():
    print('3. the exchange windows')
    m = defaults.RESCUE_EXCHANGE_WINDOW
    gap = (0, 0.0, 0.0, 20.0, 0.0)
    for pol in POLICIES:
        px.opt_in_reset(pol)
        w = net_rescue._exchange_windows(gap)
        if pol == 'board':
            check(len(w) == 2 and w[0] == [(-m, -m, 20 + m, m)] and len(w[1]) == 2,
                  f'board: the box, then the pockets ({w})')
        else:
            check(w == [[(-m, -m, 20 + m, m)]], f'{pol}: the whole box alone ({w})')


def row4_budgets():
    print('4. the exchange budgets')
    k = defaults.EXCHANGE_MAX_NETS
    budget = defaults.EXCHANGE_NOT_KEPT_BUDGET
    for pol in POLICIES:
        px.opt_in_reset(pol)
        px.budget_reset()
        st = kb._exchange_state(k + 1)
        out, calls, log = kb._with_fakes(lambda: net_rescue._exchange_gap(st, 1, kb.GAP, None, {}, boxes=kb.POCKETS))
        st1 = kb._exchange_state(1)
        px.budget_reset()
        outs, calls2, log2 = kb._with_fakes(
            lambda: [net_rescue._exchange_gap(st1, 1, kb.GAP, None, {}, boxes=kb.POCKETS) for _ in range(budget + 3)])
        if pol == 'board':
            check(not calls and 'exchange skipped' in log, f'board: {k + 1} nets round an end, not asked')
            check(len(calls2) == budget and 'budget spent' in log2, f'board: asks stop at {budget} ({len(calls2)})')
        else:
            check(len(calls) == 1 and log == '', f'{pol}: {k + 1} nets round an end, asked, no line ({calls})')
            check(len(calls2) == budget + 3 and log2 == '' and px.budget_spent('exchange') == 0,
                  f'{pol}: every ask searched, nothing spent ({len(calls2)})')


def _wiring_state():
    mine = kb.seg(0.0, 0.2, 4.0, 0.2, net=5)
    other = kb.seg(0.0, -3.0, 0.0, 3.0, net=7)
    pcb = NS(segments=[mine, other], vias=[], nets={1: NS(name='A'), 5: NS(name='B')}, zones=[])
    return NS(pcb_data=pcb, config=NS(via_size=0.45, clearance=0.15, track_width=0.1), net_history={}, route_index=0,
              routed_results={5: {'new_segments': [mine], 'new_vias': []}})


def row5_guard_and_asked():
    print('5. the pending-tap guard and one ask per lift set')
    gap = (0, 0.0, 0.0, 4.0, 0.0)
    boxes = [[(-1, -1, 1, 1), (3, -1, 5, 1)], [(-1, -1, 5, 1)]]
    saved = (protected_nets.exchange_refusal, rip_restore._conflict_sweep, net_rescue._attempt_edge,
             net_rescue._net_component_info, net_rescue._rejoin_parts, net_rescue._pending_taps_taken,
             net_rescue._note_rungs, net_rescue._pour_nets_reached)
    try:
        net_rescue._pour_nets_reached = lambda *_a, **_k: []
        protected_nets.exchange_refusal = lambda _p, _n: None
        rip_restore._conflict_sweep = lambda *_a, **_k: {5}
        net_rescue._note_rungs = lambda *_a, **_k: None
        for pol in POLICIES:
            px.opt_in_reset(pol)
            px.budget_reset()
            st = _wiring_state()
            calls = []
            net_rescue._attempt_edge = lambda *_a, **_k: (calls.append(1), (None, None))[1]
            asked = []
            with contextlib.redirect_stdout(io.StringIO()):
                for b in boxes:
                    net_rescue._exchange_gap(st, 1, gap, None, {}, boxes=b, asked=asked)
            want = 1 if pol == 'board' else 2
            check(len(calls) == want, f'{pol}: a second window lifting the same: {len(calls)} ask(s)')

            st = _wiring_state()
            pcb = st.pcb_data
            way = kb.seg(0.0, 0.0, 4.0, 0.0, net=1)
            net_rescue._attempt_edge = lambda *_a, **_k: ({'new_segments': [way], 'new_vias': []}, NS())
            net_rescue._net_component_info = lambda _p, n, _pcb=pcb, _w=way: (
                (1 if any(o is _w for o in _pcb.segments) else 2) if n == 1 else 1, {}, {})
            net_rescue._rejoin_parts = lambda *_a, **_k: 1
            guard = []
            net_rescue._pending_taps_taken = lambda *_a, **_k: (guard.append(1), [NS()])[1]
            with contextlib.redirect_stdout(io.StringIO()):
                out = net_rescue._exchange_gap(st, 1, gap, None, {}, boxes=boxes[1])
            if pol == 'board':
                check(guard and out is None, 'board: the guard consulted and refuses')
            else:
                check(not guard and out is not None, f'{pol}: the guard not consulted, the exchange kept')
    finally:
        (protected_nets.exchange_refusal, rip_restore._conflict_sweep, net_rescue._attempt_edge,
         net_rescue._net_component_info, net_rescue._rejoin_parts, net_rescue._pending_taps_taken,
         net_rescue._note_rungs, net_rescue._pour_nets_reached) = saved


def row6_cache(cfg, tag=''):
    print(f'6. {tag}the exhausted-search cache')
    for pol in POLICIES:
        px.opt_in_reset(pol)
        net_rescue.exhausted_reset()
        pcb = xc._load(xc._board())
        _r1, n1, _ = xc._ask(pcb, cfg)
        _r2, n2, log2 = xc._ask(pcb, cfg)
        if pol == 'board':
            check(n1 > 0 and n2 == 0, f'{tag}board: second ask runs no search ({n1}, {n2})')
        else:
            check(n1 > 0 and n2 == n1 and 'ran out before' not in log2,
                  f'{tag}{pol}: second ask searches again ({n1}, {n2})')
            check(net_rescue._exhausted_key(1, cfg, [(0, 0, 0)], [(1, 0, 0)], None) is None, f'{tag}{pol}: no key')


def row7_forced_link():
    print('7. the pair-unit lap\'s forced-link restore')
    import route
    real = route.batch_route
    saved = (route.parse_kicad_pcb, px.find_exchanges, px.shared_pad_box, px.crossers_in_box,
             route._stage_lap_board, route._strip_written_copper)
    tmp = tempfile.mkdtemp(prefix='optin-')
    try:
        path = os.path.join(tmp, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write('(kicad_pcb)\n')
        fake_pcb = NS(nets={1: NS(name='X'), 2: NS(name='Y')}, zones=[], segments=[], vias=[],
                      pads_by_net={1: [], 2: []})
        route.parse_kicad_pcb = lambda _p: fake_pcb
        px.find_exchanges = lambda _t, _i: [('X', 'Y')]
        px.shared_pad_box = lambda _a, _b: (0, 0, 1, 1)
        px.crossers_in_box = lambda *_a: []
        route._stage_lap_board = lambda a, b: shutil.copyfile(a, b)
        route._strip_written_copper = lambda *_a: (0, 0)
        for pol in POLICIES:
            px.opt_in_reset(pol)

            def fake(*_a, **_k):
                fake._forced_link_landed = ['from-a-copy']
                fake._forced_link_hints = {'Y': 'copy'}
                return True, 0, 0
            fake._targets_left_open = {'X': {'blockers': ['Y']}}
            fake._victims_left_open = None
            fake._forced_link_hints = {'X': 'hint'}
            fake._forced_link_landed = ['from-the-run']
            route.batch_route = fake
            with contextlib.redirect_stdout(io.StringIO()):
                n = route._pair_unit_lap(path, {}, lambda names: list(names))
            got = (fake._forced_link_landed, fake._forced_link_hints)
            if pol == 'board':
                check(n == 1 and got == (['from-the-run'], {'X': 'hint'}), f'board: the run\'s own restored {got}')
            else:
                check(n == 1 and got == (['from-a-copy'], {'Y': 'copy'}), f'{pol}: as before {got}')
    finally:
        route.batch_route = real
        (route.parse_kicad_pcb, px.find_exchanges, px.shared_pad_box, px.crossers_in_box,
         route._stage_lap_board, route._strip_written_copper) = saved
        shutil.rmtree(tmp, ignore_errors=True)


def row8_floors():
    print('8. the rule floors')
    for pol in ('off', 'board'):
        floors, _r, fab = vf.run(pol, vf.L4, 0.30, 0.15, 0.10)
        if pol == 'board':
            check(floors['via_diameter'] == 0.30 and floors['via_drill'] == 0.15, f'board: the board\'s own {floors}')
        else:
            check(floors['via_diameter'] == fab['via_diameter'] and floors['via_drill'] == fab['via_drill'],
                  f'off: the fab-raised floor as before {floors}')
    floors, _r, _f = vf.run('fab', vf.L4, 0.30, 0.15, 0.10)
    check(floors == {}, f'fab: no floor {floors}')
    dru = '(version 1)\n(rule big (constraint via_diameter (min 0.7mm)))\n'
    for pol in ('off', 'board'):
        floors, _r, _f = vf.run(pol, vf.L4, 0.30, 0.15, 0.10, dru)
        check(abs(floors['via_diameter'] - 0.7) < 1e-9, f'hostile: {pol}: a .kicad_dru via rule binds {floors}')


def _open_board(a_joined, b_segs):
    b = RoutingBoard(w=40, h=30, layers=('F.Cu',))
    for i, x in enumerate((10.0, 15.0, 20.0)):
        b.pad(f'U{i}', x, 10.0, 'A')
    for i, x in enumerate((10.0, 15.0, 20.0, 25.0)):
        b.pad(f'V{i}', x, 12.0, 'B')
    if a_joined:
        b.seg(10.0, 10.0, 20.0, 10.0, 'A', w=0.25)
    for x0, x1 in b_segs:
        b.seg(x0, 12.0, x1, 12.0, 'B', w=0.25)
    return b.text()


def row9_no_net_worse():
    print('9. the lap keeps no copy that costs an open net a connection')
    import route
    real = route.batch_route
    whole, less = ((10.0, 15.0), (15.0, 20.0)), ((10.0, 15.0),)
    try:
        for tag, segs, kept in (('B loses one', less, False), ('B as it was', whole, True)):
            tmp = tempfile.mkdtemp(prefix='optin-')
            path = os.path.join(tmp, 'b.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as fh:
                fh.write(_open_board(False, whole))
            before = open(path, 'rb').read()

            def fake(_i, out, _n, _segs=segs, **_k):
                with open(out, 'w', encoding='utf-8') as fh:
                    fh.write(_open_board(True, _segs))
                return True, 0, 0
            fake._targets_left_open = {'A': {'blockers': ['B']}}
            route.batch_route = fake
            px.opt_in_reset('board')
            px.budget_reset()
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                n = route._stranded_pad_lap(path, dict(track_width=0.25, clearance=0.2), lambda c: list(c))
            same = before == open(path, 'rb').read()
            check((n == 1 and not same) if kept else (n == 0 and same and 'open net(s) worse: B' in buf.getvalue()),
                  f'{tag}: {"kept" if kept else "refused, file byte-identical"} ({n}, {buf.getvalue().strip()[-90:]})')
            shutil.rmtree(tmp, ignore_errors=True)
    finally:
        route.batch_route = real


def row10_cache_bans():
    print('10. the cache reads the keep-outs binding the net')
    import net_keepouts
    px.opt_in_reset('board')

    def ban(net):
        return [{'nets': [net], 'layers': ['F.Cu'], 'tracks_allowed': False, 'vias_allowed': False,
                 'polygon': [(14.0, 5.0), (16.0, 5.0), (16.0, 15.0), (14.0, 15.0)]}]
    for tag, first, second, again in (('added', None, ban('A'), True), ('lifted', ban('A'), None, True),
                                      ('the same', ban('A'), ban('A'), False),
                                      ("another net's", None, ban('B'), False)):
        net_rescue.exhausted_reset()
        pcb = xc._load(xc._board())
        net_keepouts.attach(pcb, first)
        _r, n1, _ = xc._ask(pcb, xc._cfg())
        net_keepouts.attach(pcb, second)
        _r, n2, _ = xc._ask(pcb, xc._cfg())
        check(n1 > 0 and (n2 > 0) == again, f'{tag}: {"searches again" if again else "skipped"} ({n1}, {n2})')


def row11_scope():
    print('11. the opt-in ends with its run')
    import route
    px.opt_in_reset('fab')
    seen = []
    sub_run = px.scoped_run(lambda: seen.append(px.opt_in()))

    def body(end):
        px.opt_in_reset('board')
        sub_run()
        if end == 'raise':
            raise RuntimeError('boom')
    for end in ('return', 'raise'):
        seen.clear()
        try:
            px.scoped_run(body)(end)
        except RuntimeError:
            pass
        sub_run()
        check(seen == [True, False] and not px.opt_in(), f'{end}: in the run, then on its own {seen}')
    # the real batch_route, ended by a missing input under board
    fab_tiers.set_escalation_policy('board', {})
    try:
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            route.batch_route(os.path.join(ROOT, 'no-such.kicad_pcb'), os.path.join(ROOT, 'no-out.kicad_pcb'), ['A'])
    except (Exception, SystemExit) as e:                        # noqa: BLE001
        print(f'        (ended by {type(e).__name__})')
    check(not px.opt_in() and hasattr(route.batch_route, '__wrapped__'), 'batch_route: opted out after it')


def main():
    pol0 = fab_tiers.get_escalation_policy()
    try:
        row1_switch()
        row2_lap()
        row2_lap((0.4, 0.35), 'hostile (coarse) rules: ')
        row3_windows()
        row4_budgets()
        row5_guard_and_asked()
        row6_cache(xc._cfg())
        row6_cache(xc._cfg(track=0.5, clearance=0.4), 'hostile: ')
        row7_forced_link()
        row8_floors()
        row9_no_net_worse()
        row10_cache_bans()
        row11_scope()
    finally:
        px.opt_in_reset('fab')
        fab_tiers.set_escalation_policy(pol0[0], {})
    print('ALL PASS' if not FAILS else f'FAILED: {len(FAILS)}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
