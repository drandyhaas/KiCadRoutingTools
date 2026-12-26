#!/usr/bin/env python3
"""A piece that joins two tracks of its net is never taken out alone, however short.

Tracks run at 0, 45 and 90 degrees, so where one ends off the grid the next starts with a step of a few um at 45 degrees. Every pass
that takes copper out asks whether the net still holds together, and without such a step it does: the caps of its two neighbours
overlap. So the step went, by one pass as a loop (its ends lie in one node), by another as a link of a dead end's chain, by a third
as debris, and the two tracks shipped with their ends apart. Up to 0.010 mm none of the passes counted that as a joint lost, and
check_drc names it from 0.02 mm up; the finals of the corpus had 860 of them.

One rule for all (pcb_modification._put_back_joints), asked of every pass:

  1. the cycle prune; the real loop beside it is still opened;
  2. the pour repair's own cleanup, on a chain with a dead end behind the step;
  3. a route laid onto copper its net already has;
  4. what may go as before: a step inside a pad that holds both its ends, a hair with nothing at one end, the second of two alike.
  5. of a chain only what leads from one track to another: a piece laid along a track joins nothing, and a tail beside it was
     cut level with its end instead of at the joint.

    python3 tests/test_joining_pieces_stay.py
"""
import contextlib
import io
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from kicad_parser import BoardInfo                                                      # noqa: E402
from pcb_modification import (_put_back_joints, _soft_joint_pairs,                      # noqa: E402
                              add_route_to_pcb_data, cleanup_plane_taps_grazing,
                              prune_redundant_cycles, trim_dangles_past_body_anchor)
from synth import make_net, make_pad, make_pcb, make_seg                                # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def track(a, b, width=0.1):
    return make_seg(*a, *b, layer='F.Cu', net_id=1, width=width)


def pad(at, ref, size=0.6):
    return make_pad(1, *at, ref=ref, num='1', net_name='N', size_x=size, size_y=size, layers=['F.Cu'], pad_type='smd')


def board(tracks, pads):
    return make_pcb(segments=list(tracks), nets={1: make_net(1, 'N')}, pads_by_net={1: list(pads)},
                    board_info=BoardInfo(layers={0: 'F.Cu', 2: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, 30.0, 20.0)))


def there(pcb, s):
    return any(t is s for t in pcb.segments)


def ends_apart(pcb):
    """The largest gap (mm) from a track's end to the nearest other end or pad of the net, 0 where all meet."""
    pts = [((s.start_x, s.start_y), s) for s in pcb.segments] + [((s.end_x, s.end_y), s) for s in pcb.segments]
    goals = [((p.global_x, p.global_y), p) for p in pcb.pads_by_net[1]]
    return max(min(math.dist(p, q) for q, t in pts + goals if t is not s) for p, s in pts)


def chain(step):
    """Two pads joined by a track that ends off the grid, a STEP at 45 degrees onto it, and the track that goes on."""
    d = step / math.sqrt(2)
    a, b, c, e = (2.0, 2.0), (10.0, 2.0), (10.0 + d, 2.0 + d), (20.0, 2.0 + d)
    parts = [track(a, b), track(b, c), track(c, e)]
    return parts, [pad(a, 'P1'), pad(e, 'P2')]


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def cycles():
    print('1. the cycle prune')
    for step in (0.0057, 0.0085, 0.018):
        parts, pads = chain(step)
        y = parts[2].start_y
        loop = [track((20.0, y), (22.0, y)), track((20.0, y), (20.0, 4.0)), track((20.0, 4.0), (22.0, 4.0)), track((22.0, 4.0), (22.0, y))]
        pcb = board(parts + loop, [pads[0], pad((22.0, y), 'P2')])
        quiet(prune_redundant_cycles, [], pcb, {1})
        expect(there(pcb, parts[1]) and len(pcb.segments) == 6,
               f'a step of {step * 1000:.1f} um stays, the loop beside it is opened ({7 - len(pcb.segments)} of its tracks gone)')


def repair():
    print("2. the pour repair's cleanup")
    parts, pads = chain(0.0218)
    tail = [track((2.0, 2.0), (2.0, 6.0))]                      # (a dead end off the first pad)
    pcb = board(parts + tail, pads)
    laid = [dict(start=(s.start_x, s.start_y), end=(s.end_x, s.end_y), width=s.width, layer=s.layer, net_id=1) for s in parts + tail]
    for p in pads:                                              # the chain ends beside its pads: each piece is a link of a dead end
        p.global_x += 0.35 if p.global_x < 5 else -0.35
    out = quiet(cleanup_plane_taps_grazing, pcb, laid, {1})[0]
    expect(there(pcb, parts[1]) and any(d['end'] == (parts[1].end_x, parts[1].end_y) for d in out) and not there(pcb, tail[0]),
           f'the step of 21.8 um stays, on the board and in the list that is written; the dead end goes ({len(pcb.segments)} tracks left)')


def laid():
    print('3. a route laid onto copper that is there')
    (first, step, on), pads = chain(0.0071)
    pcb = board([first], pads)
    quiet(add_route_to_pcb_data, pcb, {'new_segments': [step, on], 'new_vias': []})
    expect(ends_apart(pcb) < 1e-6, f'ends apart by {ends_apart(pcb) * 1000:.1f} um at most, {len(pcb.segments)} tracks')


def may_go():
    print('4. what may go')
    parts, pads = chain(0.0085)
    pcb = board([*parts, track((10.0, 2.0), (parts[1].end_x, parts[1].end_y))], pads)
    quiet(prune_redundant_cycles, [], pcb, {1})
    expect(len(pcb.segments) == 3 and ends_apart(pcb) < 1e-6, f'of two steps alike one stays: {len(pcb.segments)} tracks')
    parts, pads = chain(0.0085)
    pcb = board(parts, [*pads, pad((10.0, 2.0), 'P3')])
    quiet(prune_redundant_cycles, [], pcb, {1})
    expect(not there(pcb, parts[1]), 'a step inside a pad that holds both its ends')
    (first, step, _on), pads = chain(0.0085)
    pcb = board([first], pads)
    quiet(add_route_to_pcb_data, pcb, {'new_segments': [step], 'new_vias': []})
    expect(not there(pcb, step), 'a hair with nothing at its other end')


def along():
    print('5. a piece laid along a track joins nothing')
    wide, up = track((2.0, 6.0), (6.0, 2.0), 0.3), track((5.045, 2.7), (5.045, 3.4), 0.127)
    on, over = track((4.951, 3.049), (5.0, 3.0), 0.3), track((5.0, 3.0), (5.045, 3.0), 0.3)
    kept, gone = _put_back_joints([wide, up], [on, over], [], [])
    expect([t is over for t in kept[2:]] == [True] and gone == [on],
           'the piece from the one track to the other goes back, the one along the first does not')
    pads = [pad((2.0, 6.0), 'P1'), pad((6.0, 2.0), 'P2'), pad((5.045, 2.7), 'P3', 0.2)]
    for what, tracks, want in (('with it the tail is cut level with its end', [wide, up, on, over], True),
                               ('without it, at the joint', [wide, up, over], False)):
        pcb = board([track((t.start_x, t.start_y), (t.end_x, t.end_y), t.width) for t in tracks], pads)
        quiet(trim_dangles_past_body_anchor, [{'new_segments': pcb.segments}], pcb, {1})
        soft = _soft_joint_pairs(pcb.segments, [], pads)
        expect(bool(soft) == want, f'{what}: {len(soft)} pair(s) of ends apart that touch by their caps')


if __name__ == '__main__':
    cycles()
    repair()
    laid()
    may_go()
    along()
    print(f'\n{len(FAILS)} FAILED' if FAILS else '\nPASS')
    sys.exit(1 if FAILS else 0)
