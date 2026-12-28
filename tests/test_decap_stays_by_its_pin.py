#!/usr/bin/env python3
"""The clearance step after a fan-out keeps a decoupling cap by the supply pin it serves (placement.fanout_clearance._OwnPins).

The step moved a cap to the clear place it reached first, up to 3 mm from where it stood, whatever that did to its pin: caps that had
stood under their ball ended 3 and 4 mm from it, with a clear place nearer the pin a little farther to walk.

The rig: one of the repo's boards cut to a BGA and its caps, every pose on some foreign via but those in the holes cut into the
lattice; cap A stands on a via, 0.8 mm from its pin. The truth is measured on the real pads at the poses the pass returns.

1. of two clear places the one within 2 mm of the pin is taken, though the other is the shorter walk;
2. a cap that stood farther than that may move, and gets no farther;
3. with no clear place near the pin the cap clears the copper all the same, at the place that is the least too far, and is named;
4. another cap makes room by the pin before that, and the free place it goes to is by ITS pin;
5. a limit that an intent declares is the one held, in place of the 2 mm;
6. of the pass with the hold and the one without, the one that leaves fewer parts grazing is kept, and the board is left in its state;
7. the autorouter's word on the step names the cap that is too far, and reads the line that credits a moved via;
8. where a cap has to go too far, by its own move or with another part's, it is by as little as pricing every pair of poses finds
   (the rig and the search without the hold: tests/test_search_for_room.py).

    python3 tests/test_decap_stays_by_its_pin.py
"""
import contextlib
import io
import math
import os
import sys
from unittest.mock import patch

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'py_tools', 'tests')]

import placement.fanout_clearance as FC                                                 # noqa: E402
from placement.legality import footprint_at_pose, pad_rect, rect_gap                    # noqa: E402
from test_search_for_room import BGA, CAPS, limits, rig, step, tight                    # noqa: E402

A, B = 'C18', 'C19'                     # (A from +1V1 to ground, B from +3V3; the BGA's pin A1 is the corner by A)
FAILS = []


def ok(cond, what):
    print(f"  [{'ok' if cond else 'FAIL'}] {what}")
    if not cond:
        FAILS.append(what)


def to_pin(pcb, ref, pose):
    """From the cap's supply pad at the pose to the nearest pad of the BGA on that net"""
    fp = footprint_at_pose(pcb.footprints[ref], pose)
    rail = next(p.net_id for p in fp.pads if p.net_name.startswith('+'))
    return min(rect_gap(pad_rect(p), pad_rect(q)) for p in fp.pads if p.net_id == rail for q in pcb.footprints[BGA].pads if q.net_id == rail)


def at(pose, hole):
    return math.hypot(pose[0] - hole[0], pose[1] - hole[1]) < 0.35


STOOD = (145.8, 116.7, 90.0)            # (A's own place: 0.8 mm from pin A1, at 146.9, 116.9)
LEFT, ABOVE = (143.85, 116.7, 1), (147.0, 114.6, 0)       # 1.95 mm to walk, 2.6 from the pin; 2.4 to walk, 1.9 from it


def least_past(st, ref, cap, free, claims, less_than):
    """The least that `ref` and one other part together go past their claims for a clear pose each: every pair of poses priced whole"""
    seat = (cap.x, cap.y, cap.rot)
    for x, y, rot in free(ref):
        movers = []
        if st._blocked_geom(ref, cap, x, y, rot, movers) or len(movers) != 1:
            continue
        other = st.caps[movers[0]]
        oseat, mine = (other.x, other.y, other.rot), claims.past(ref, (x, y, rot))
        for pose in free(movers[0]):
            far = mine + claims.past(movers[0], pose)
            if far >= less_than:
                continue
            st.apply_pose(ref, x, y, rot)
            if st.cost(movers[0], other, *pose) != float('inf'):
                st.apply_pose(movers[0], *pose)
                if st.cost(ref, cap, x, y, rot) != float('inf'):
                    less_than = far
                st.apply_pose(movers[0], *oseat)
            st.apply_pose(ref, *seat)
    return less_than


def main():
    print('1. the clear place by the pin')
    pcb = rig({A: STOOD}, [LEFT, ABOVE])
    free, far_off, _ = step(rig({A: STOOD}, [LEFT, ABOVE]), engine=FC._repair_one_arm)
    ok(at(far_off[A], LEFT) and to_pin(pcb, A, far_off[A]) > 2.0 and not free['unresolved'],
       f'(without the hold it takes the shorter walk, {to_pin(pcb, A, far_off[A]):.2f} mm from its pin)')
    res, seat, said_near = step(pcb)
    ok(at(seat[A], ABOVE) and to_pin(pcb, A, seat[A]) <= 2.0 and not res['unresolved'] and res['far'] == {} and 'Farther' not in said_near,
       f'held, the place by its pin, {to_pin(pcb, A, seat[A]):.2f} mm off: {seat[A]}')

    print('2. a cap that stood farther off')
    off, out, aside = (143.4, 116.9, 90.0), (142.4, 116.9, 1), (144.1, 115.2, 1)
    pcb = rig({A: off}, [out, aside])
    was = to_pin(pcb, A, off)
    res, seat, _ = step(pcb)
    ok(was > 2.5 and at(seat[A], aside) and to_pin(pcb, A, seat[A]) <= was + 1e-6 and res['far'] == {},
       f'moves, and gets no farther: {was:.2f} > {to_pin(pcb, A, seat[A]):.2f} mm')

    print('3. no clear place by the pin')
    up = (145.8, 113.85, 1)             # (2.85 mm to walk, 2.3 from the pin)
    pcb = rig({A: STOOD}, [LEFT, up])
    res, seat, said_far = step(pcb)
    gap, stood = to_pin(pcb, A, seat[A]), to_pin(pcb, A, STOOD)
    ok(res['unresolved'] == [] and at(seat[A], up) and 2.0 < gap < to_pin(pcb, A, far_off[A]),
       f'it clears the copper all the same, at the place the least too far: {gap:.2f} mm')
    ok(list(res['far']) == [A] and abs(res['far'][A][0] - gap) < 1e-3 and abs(res['far'][A][1] - stood) < 1e-3
       and f'{A} {gap:.2f} mm (was {stood:.2f})' in said_far, f"and is named: {res['far']}")

    print('4. another cap makes room')
    room = (149.6, 114.55, 0)           # (B's pins on its net are the BGA's too: a place by one of them)
    poses = {A: STOOD, B: ABOVE[:2] + (0.0,)}
    pcb = rig(poses, [LEFT, ABOVE, room], on=(A,))
    res, seat, _ = step(pcb)
    ok(at(seat[A], ABOVE) and at(seat[B], room) and res['made_room'] == {A: B} and res['far'] == {} and not res['unresolved'],
       f"A by its pin, {to_pin(pcb, A, seat[A]):.2f} mm, B by its own, {to_pin(pcb, B, seat[B]):.2f}: {res['made_room']}")

    print('5. an intent that declares a limit')
    pcb = rig({A: STOOD}, [LEFT, ABOVE])
    res, seat, _ = step(pcb, intent=limits(max_pin_distance_mm=6.0))
    ok(at(seat[A], LEFT) and 'far' not in res, f'its 6 mm rule, not the 2: {to_pin(pcb, A, seat[A]):.2f} mm')

    print('6. the better of the two passes')
    for held, loose, keeps in ((['C1'], [], 'loose'), (['C1'], ['C2'], 'held'), ([], [], 'held')):
        pcb = rig({A: STOOD}, [LEFT, ABOVE])
        v, n = pcb.vias[0], len(pcb.segments)
        came = v.x

        def arm(data, decap_reach=None, far_of=None, **kw):
            print('held' if decap_reach else 'loose')
            data.vias[0].x += 1.0 if decap_reach else 2.0
            data.segments.append('held' if decap_reach else 'loose')
            return {'unresolved': held if decap_reach else loose, 'far': {'C9': [3.0, 1.0]}, 'placements': [], 'by': decap_reach}
        with patch.object(FC, '_repair_one_arm', arm):
            res, _, said = step(pcb)
        ok((bool(res['by']), v.x - came, pcb.segments[n:], said.split()) == ((True, 1.0, ['held'], ['held']) if keeps == 'held' else
                                                                          (False, 2.0, ['loose'], ['loose'])),
           f'{len(held)} left grazing with the hold and {len(loose)} without: the {keeps} pass is kept, its vias, its tracks and its words')

    print('7. what the autorouter reads of it')
    from autoroute import step_summary
    lines = said_far.replace('initial violations;', 'initial violations (1 freed by via-nudge);')
    ok(step_summary('decap', said_far, None, None)[1].endswith(f'0 unresolved; far from their supply pins: {A} {gap:.2f} mm (was {stood:.2f})')
       and step_summary('decap', lines, None, None) == step_summary('decap', said_far, None, None)
       and 'far' not in step_summary('decap', said_near, None, None)[1],
       f"{step_summary('decap', said_far, None, None)[1]}")

    print('8. the least past the claims')
    real, asked = FC._clear_by_moving_one, []

    def checked(st, ref, cap, free, clear_of, claims=None, less_than=float('inf')):
        pair = real(st, ref, cap, free, clear_of, claims=claims, less_than=less_than)
        if claims is not None:
            past = claims.past(ref, pair[:3]) + claims.past(pair[3], pair[4:]) if pair else less_than
            asked.append((pair is not None, past, least_past(st, ref, cap, free, claims, less_than)))
        return pair
    for holes in tight(7):
        with patch.object(FC, '_clear_by_moving_one', checked):
            step(rig(CAPS, holes, pitch=0.6), engine=FC._repair_one_arm, max_displacement=1.2, max_displacement_cap=2.4,
                 decap_reach=1.0, far_of=1.0)
    ok(len(asked) >= 5 and sum(a[0] for a in asked) >= 2 and all(a[1] == a[2] or abs(a[1] - a[2]) < 1e-6 for a in asked),
       f'held to 1 mm, asked {len(asked)} times and answered with a pair {sum(a[0] for a in asked)}, each time the least: '
       f'{[tuple(round(v, 3) for v in a[1:]) for a in asked]}')
    print(f'\nFAILED: {len(FAILS)}' if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
