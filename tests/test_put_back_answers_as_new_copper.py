#!/usr/bin/env python3
"""Copper that goes back where it stood answers beside what was laid since to all that new copper does, in every test that lets it back.

A via of a narrow ring leaves room beside its copper that is too near to its hole. New copper is held off it by the maps and by
`check_drc.hole_rule_refusal`; a saved route put back asked copper to copper and hole to hole, in three tests of one question of which
one asked for the hole (tests/test_1934_restore_hole_rule.py, whose board this uses: a via of Y, 0.45 / 0.2, and 0.3 mm asked between
a hole and another net's copper: 0.4 mm from its middle a track of X clears the copper and not the hole, at 0.5 mm both).

1. `rip_restore._copper_conflicts`, which a victim's last restore and an escape stub ask, and `conflict_owner_ids`, which names whose
   copper stands in the way: the track and a via too near are refused, by Y; farther off, and on a board without the rule, not;
2. the plane repair's put-back beside the tap a net was taken up for (`repair_planes._tap_pad_with_ripup`): the track goes back where
   it clears the tap's hole, and is named as still to be joined where not;
3. a route that stands in the way of a new one is taken up for it where only the hole is too near (`net_rescue._exchange_gap`,
   `_give_way_net`: the search had it off the board, so nothing else asks), and is left where not;
4. all but those two, and the common test (`rip_up_reroute._saved_route_collides`), read a rule area's clearance where the two stand: 0.225 mm of
   copper distance is refused in an area that asks 0.3, 0.07 let back in one that asks 0.05 where the class asks 0.1. A track that
   only crosses such an area is asked piece by piece, as it is split when it ships: beside what stands outside it goes back.

    python3 tests/test_put_back_answers_as_new_copper.py
"""
import contextlib
import io
import os
import sys
import tempfile
from dataclasses import replace
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

import net_rescue                                                                       # noqa: E402
import repair_planes                                                                    # noqa: E402
from plane_pad_tap import TapResult                                                     # noqa: E402
from rip_restore import _copper_conflicts, conflict_owner_ids                           # noqa: E402
from rip_up_reroute import _saved_route_collides                                        # noqa: E402
from test_1934_restore_hole_rule import Y_VIA, load, saved_track, saved_via, stage      # noqa: E402
from unittest.mock import patch                                                         # noqa: E402

FAILS = []


def ok(cond, what):
    print(f"  [{'ok' if cond else 'FAIL'}] {what}")
    if not cond:
        FAILS.append(what)


def room(asked, x0):
    """A rule area on both layers from `x0` on, asking `asked` (tight above the run's 0.1: a ring, and tracks split 0.1 mm before it)"""
    from area_clearance import AreaClearance, Region
    from shapely.geometry import box
    region = Region('r', 'ROOM', asked, box(x0, 0.0, x0 + 6.0, 12.0), frozenset(['F.Cu', 'B.Cu']), 0.8 if asked > 0.1 else 0.0)
    return AreaClearance([region], ['F.Cu', 'B.Cu'], split_reach=0.1)


def beside_a_tap(board, dy, area=None):
    """(is X's track, `dy` from the middle of the pad of Y a via is set in, back on the board; the nets left to be joined again)"""
    from synth import make_pad
    pcb, cfg = load(board)
    cfg.area_clearance = area
    pcb.vias, track = [], saved_track(dy)                   # (the tap is Y's via, found for it here)
    pcb.segments, left = [track], []
    pcb.pads_by_net[1] = [make_pad(1, x, track.start_y, ref=f'T{x:g}', num='1', net_name='X', size_x=0.2, size_y=0.2) for x in (track.start_x, track.end_x)]
    pad = make_pad(2, *Y_VIA, ref='U1', num='1', net_name='Y')
    tap = TapResult(True, via=dict(x=Y_VIA[0], y=Y_VIA[1], size=0.45, drill=0.2, layers=['F.Cu', 'B.Cu'], net_id=2), clearance_used=0.1)
    with patch.object(repair_planes, 'tap_pad_with_escalation', lambda *a, **k: tap), \
            patch.object(repair_planes, '_via_site_consensus_blocker', lambda *a, **k: 1), \
            patch.object(repair_planes, 'find_via_position_blocker', lambda *a, **k: 1), contextlib.redirect_stdout(io.StringIO()):
        got = repair_planes._tap_pad_with_ripup(pad, 'F.Cu', 2, pcb, cfg, cfg, 5.0, 0.45, 0.2, 1, {2}, TapResult(False, via_blocked=True), left, False)
    assert got is tap
    return any(s is track for s in pcb.segments), left


def taken_up(name, board, dy):
    """The nets net_rescue takes up for X's way, `dy` from the middle of the via of Y, which this run has laid"""
    from synth import make_pad
    pcb, cfg = load(board)
    way, up = saved_track(dy), []
    ends = [make_pad(1, x, way.start_y, ref=f'T{x:g}', num='1', net_name='X', size_x=0.2, size_y=0.2) for x in (way.start_x, way.end_x)]
    pcb.pads_by_net[1] = pcb.nets[1].pads = ends
    state = SimpleNamespace(pcb_data=pcb, config=cfg, net_history={}, route_index=0, routed_results={2: {'new_segments': [], 'new_vias': list(pcb.vias)}})

    def again(_pcb, net, *a, **k):
        up.extend(net if isinstance(net, list) else [net])
        return 0
    more = ((2.0, way.start_x, way.start_y, way.end_x, way.end_y), None, {}) if name == '_exchange_gap' else ({}, [2])
    with patch.object(net_rescue, '_attempt_edge', lambda *a, **k: ({'new_segments': [way], 'new_vias': []}, cfg)), \
            patch.object(net_rescue, '_rejoin_parts', again), \
            patch.object(net_rescue, '_replan', lambda _pcb, _cfg, nets, *a, **k: again(_pcb, list(nets))), \
            contextlib.redirect_stdout(io.StringIO()):
        getattr(net_rescue, name)(state, 1, *more)
    return up


def main():
    with tempfile.TemporaryDirectory() as d:
        plain, ruled = stage(d, 'plain', rule=False), stage(d, 'ruled', rule=True)
        print("1. a victim's last restore")
        for what, near, far in (('track', ([saved_track(0.4)], []), ([saved_track(0.5)], [])), ('via', ([], [saved_via(0.58)]), ([], [saved_via(0.64)]))):
            pcb, cfg = load(ruled)
            ok(_copper_conflicts(pcb, cfg, {1}, *near) and conflict_owner_ids(pcb, cfg, {1}, *near) == {2}, f'a {what} too near the hole is refused, for Y')
            ok(not _copper_conflicts(pcb, cfg, {1}, *far) and not conflict_owner_ids(pcb, cfg, {1}, *far), f'a {what} clear of it goes back')
            pcb, cfg = load(plain)
            ok(not _copper_conflicts(pcb, cfg, {1}, *near), f'as the near {what} does on a board without the rule')
        print('2. beside the tap it was taken up for')
        ok(beside_a_tap(ruled, 0.4) == (False, [1]), f"the track too near the tap's hole stays off, its net to be joined again: {beside_a_tap(ruled, 0.4)}")
        ok(beside_a_tap(ruled, 0.5) == (True, []), f'the one clear of it is back: {beside_a_tap(ruled, 0.5)}')
        ok(beside_a_tap(plain, 0.4) == (True, []), f'and so is the near one without the rule: {beside_a_tap(plain, 0.4)}')
        print('3. in the way of a new one')
        for name in ('_exchange_gap', '_give_way_net'):
            got = [taken_up(name, *of) for of in ((ruled, 0.4), (ruled, 0.5), (plain, 0.4))]
            ok(got == [[2], [], []], f'{name}: Y is taken up where its hole is too near, not farther off, not without the rule: {got}')
        print('4. in a rule area')
        for what, dy, asked, x0, back in (('a tight one', 0.5, 0.3, 2.0, False), ('beside a tight one', 0.5, 0.3, 6.2, True),
                                          ('one it only crosses', 0.5, 0.3, 5.6, True),
                                          ('a relaxing one', 0.345, 0.05, 2.0, True), ('beside a relaxing one', 0.345, 0.05, 6.2, False)):
            pcb, cfg = load(plain)
            cfg.area_clearance, saved = room(asked, x0), {'new_segments': [saved_track(dy)], 'new_vias': []}
            got = (not _saved_route_collides(saved, pcb, [1], cfg.clearance, config=cfg), not _copper_conflicts(pcb, cfg, {1}, saved['new_segments'], []),
                   beside_a_tap(plain, dy, room(asked, x0))[0])
            ok(got == (back,) * 3, f"{what}: {'back' if back else 'refused'} by all three: {got}")
        pcb, cfg = load(plain)
        cfg.area_clearance, pcb.vias = room(0.3, 5.6), []
        mine, pcb.segments = saved_track(0.3), [replace(saved_track(0.0), net_id=2)]
        for what, end, back in (('outside', 5.0, True), ('inside', 6.0, False)):
            mine.end_x = end
            got = (not _saved_route_collides({'new_segments': [mine], 'new_vias': []}, pcb, [1], cfg.clearance, config=cfg),
                   not _copper_conflicts(pcb, cfg, {1}, [mine], []))
            ok(got == (back,) * 2, f"beside a track that crosses the area, {what} it: {'back' if back else 'refused'} by both: {got}")
    print(f'\nFAILED: {len(FAILS)}' if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
