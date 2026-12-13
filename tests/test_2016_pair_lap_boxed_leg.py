#!/usr/bin/env python3
"""Pair-unit lap, boxed-in leg: a pair leg left open with no blocker named,
walled in by its own (connected, rippable) partner's join and the row's
crossers, must still reach the lap, and the lap must route the whole set
in one sub-run.

The field case: a fine-pitch module row; one leg of a clock pair boxed at
its pad, its partner joined beside it, two neighbouring pairs and a
single-ended net crossing the row's exit. The partner is named in
--rip-existing-nets and already connected, so it sits in neither blame
channel: the leg died "boxed in" and find_exchanges never fired.

Rows:
  1. unit: find_exchanges reports an open leg whose record says boxed_in,
     though no blocker is named and its partner is connected; a leg that
     is neither boxed in nor blaming its partner is still no exchange.
     Blamed exchanges rank first, so the boxed-in legs never take a
     PAIR_CAP slot from one.
  2. unit: close_over_partners -- a crosser's eligible partner leg joins
     right after it and does not count against the cap; an ineligible
     partner stays out; nothing is listed twice.
  3. unit: inpad_escape_vias names a via sitting in a pad of its own net
     (a fanout's via-in-pad escape) and not a via beside the pad or one in
     a foreign pad.
  4. the lap routes the open leg, its partner and the crossers in ONE
     sub-run, open leg first, original order (split into a pair run and a
     crosser run, the crossers ripped the open leg again).
  5. the lap refuses its copy when the sub-run ripped a net outside the lap
     set and left it open: nothing kept, the file byte-identical.

    python3 tests/test_2016_pair_lap_boxed_leg.py
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import pair_exchange as px                                      # noqa: E402
from synth import RoutingBoard                                  # noqa: E402
from test_2016_pair_unit_lap import _row_board                  # noqa: E402

FAILS = []


def check(cond, msg):
    print(('PASS ' if cond else 'FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


def row1_boxed_in_signature():
    names = ['CK_P', 'CK_N', 'D0_P', 'D0_N', 'SDA']
    tlo = {'CK_N': {'boxed_in': True, 'blockers': []}}
    check(px.find_exchanges(tlo, names) == [('CK_N', 'CK_P')],
          'boxed-in leg, no blocker named, partner connected: an exchange')
    tlo = {'CK_N': {'boxed_in': False, 'blockers': ['SDA']}}
    check(px.find_exchanges(tlo, names) == [],
          'not boxed in, blaming a stranger only: no exchange')
    tlo = {'SDA': {'boxed_in': True, 'blockers': []}}
    check(px.find_exchanges(tlo, names) == [],
          'boxed-in net without a partner: no exchange')
    # The boxed-in signature only adds pairs: two boxed-in legs that sort
    # first never push out an exchange the blame channels found.
    names = ['A_P', 'A_N', 'B_P', 'B_N', 'USB_DP', 'USB_DM']
    tlo = {'A_N': {'boxed_in': True, 'blockers': []},
           'B_N': {'boxed_in': True, 'blockers': []},
           'USB_DP': {'boxed_in': False, 'blockers': ['USB_DM']}}
    got = px.find_exchanges(tlo, names)
    check(got == [('USB_DP', 'USB_DM'), ('A_N', 'A_P')],
          f'blamed exchange keeps its cap slot ahead of boxed-in legs {got}')


def row2_close_over_partners():
    got = px.close_over_partners(['C_N', 'SDA', 'D0_P', 'E_P'],
                                 ['C_P', 'D0_N'], cap=3)
    check(got == ['C_N', 'C_P', 'SDA', 'D0_P', 'D0_N'],
          f'partners join after their leg, cap counts pairs {got}')
    got = px.close_over_partners(['C_N', 'C_P', 'SDA'], ['C_P', 'C_N'], cap=5)
    check(got == ['C_N', 'C_P', 'SDA'], f'no net listed twice {got}')
    got = px.close_over_partners(['C_N', 'SDA'], [], cap=5)
    check(got == ['C_N', 'SDA'], f'ineligible partner stays out {got}')
    check(px.close_over_partners([], ['C_P']) == [], 'no crossers, none out')


def row3_inpad_vias():
    from kicad_parser import parse_kicad_pcb
    b = RoutingBoard(w=20, h=20)
    b.pad('U1', 5.0, 5.0, 'A', sx=0.8, sy=0.8)
    b.pad('U1', 10.0, 5.0, 'B', sx=0.8, sy=0.8)
    b.via(5.0, 5.0, 'A', size=0.3, drill=0.15)      # own pad: escape
    b.via(5.0, 8.0, 'A', size=0.3, drill=0.15)      # beside the pad
    tmp = tempfile.mkdtemp(prefix='inpad-')
    try:
        path = os.path.join(tmp, 'v.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(b.text())
        pcb = parse_kicad_pcb(path)
        kept = px.inpad_escape_vias(pcb.vias, pcb.pads_by_net)
        at = {(round(v.x, 2), round(v.y, 2)) for v in pcb.vias
              if id(v) in kept}
        check(at == {(5.0, 5.0)}, f'only the own-pad via is kept {at}')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def _lap_with_fake(victims):
    """Run the lap on the interleaved row with batch_route replaced by a
    recorder that reports success and the given victims left open."""
    import route
    calls = []
    real = route.batch_route

    def fake(inp, out, nets, **kw):
        calls.append((list(nets), kw.get('ordering_strategy')))
        fake._victims_left_open = list(victims)
        return 1, 0, 0.0
    fake._targets_left_open = {
        '/USB_D+': {'boxed_in': True, 'blockers': []}}
    fake._victims_left_open = None
    tmp = tempfile.mkdtemp(prefix='pairlap-')
    try:
        path = os.path.join(tmp, 'row.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(_row_board())
        before = open(path, 'rb').read()
        rk = dict(grid_step=0.05, track_width=0.25, clearance=0.2,
                  layers=['F.Cu', 'B.Cu'], via_size=0.6, via_drill=0.3)
        route.batch_route = fake
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            n = route._pair_unit_lap(path, rk, lambda c: list(c))
        after = open(path, 'rb').read()
        return n, buf.getvalue(), calls, before == after
    finally:
        route.batch_route = real
        shutil.rmtree(tmp, ignore_errors=True)


def row4_one_subrun():
    n, log, calls, same = _lap_with_fake([])
    check(len(calls) == 1, f'one sub-run ({len(calls)})')
    nets, order = calls[0] if calls else ([], None)
    check(nets[:2] == ['/USB_D+', '/USB_D-'] and 'VBUS' in nets,
          f'open leg, partner, then the crossers {nets}')
    check(order == 'original', f'original order ({order})')
    check(n == 1 and 'kept' in log and 'not kept' not in log,
          f'clean sub-run: kept (returned {n})')


def row5_victim_refuses():
    n, log, calls, same = _lap_with_fake(['OTHER'])
    check(n == 0 and 'not kept' in log and 'OTHER' in log,
          f'victim left open: not kept (returned {n})')
    check(same, 'victim left open: file byte-identical')


if __name__ == '__main__':
    row1_boxed_in_signature()
    row2_close_over_partners()
    row3_inpad_vias()
    row4_one_subrun()
    row5_victim_refuses()
    print('FAILED: %d' % len(FAILS) if FAILS else 'ALL PASS')
    sys.exit(1 if FAILS else 0)
