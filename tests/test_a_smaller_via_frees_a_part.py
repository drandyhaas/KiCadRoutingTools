"""A part the fan-out leaves on a via, with no clear place for either: the via is drawn at the next smaller size of the fab's
ladder (py_placer/placement/fanout_clearance.py, nudge_vias_for_unresolved).

  python3 tests/test_a_smaller_via_frees_a_part.py

The rig is test_1686's: a real board cut to a BGA and one capacitor that may not move. A via of another net stands
0.03 mm too near its pad, in a ring of vias that leave it no room to move at its size.

1. The via comes back smaller where it stood, the largest size that is clear, with no track; the part is resolved, and the
   report says what size it had.
2. Under --escalation off it keeps its size, and the part is named.
3. A via three times as wide is not made a small one.
4. Two passes over one board (decoupling caps held to their pins, then free): the second begins with the vias' own sizes."""
from __future__ import annotations

import contextlib
import io
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_1686_nudge_below_hole_floor as rig                           # noqa: E402  (its paths)
import fab_tiers                                                         # noqa: E402
from check_drc import point_to_pad_distance                              # noqa: E402
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from placement import fanout_clearance as FC                             # noqa: E402
from synth import make_via                                               # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    BAD.extend([] if ok else [what])
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(size, drill):
    """the rig with its one via `size` wide, 0.03 mm too near the capacitor's pad: (the board, the via, the pad)"""
    pcb = parse_kicad_pcb(rig.BOARD)
    for ref in list(pcb.footprints):
        if ref not in (rig.CAP, rig.BGA):
            del pcb.footprints[ref]
    pads = [p for p in pcb.footprints[rig.CAP].pads if any(str(l).endswith('.Cu') for l in p.layers)]
    pad, other = pads[0], pads[-1]
    ux, uy = pad.global_x - other.global_x, pad.global_y - other.global_y
    n = math.hypot(ux, uy)
    ux, uy = ux / n, uy / n                         # (away from the part)
    d = 0.0
    while point_to_pad_distance(pad.global_x + ux * d, pad.global_y + uy * d, pad) < size / 2 + rig.CLEAR - 0.03:
        d += 0.001
    via = make_via(pad.global_x + ux * d, pad.global_y + uy * d, net_id=rig.NET, size=size, drill=drill)
    ring, far = [], size / 2 + 0.225 + rig.CLEAR
    for k in range(24):
        a = k * math.pi / 12
        v = make_via(via.x + far * math.cos(a), via.y + far * math.sin(a), net_id=rig.NET + 1 + k, size=0.45, drill=0.2)
        if all(point_to_pad_distance(v.x, v.y, p) >= 0.225 + rig.CLEAR for p in pads):
            ring.append(v)
    pcb.vias[:], pcb.segments[:] = [via] + ring, []
    return pcb, via, pad


def run(size=0.45, drill=0.2):
    pcb, via, pad = board(size, drill)
    at, said = (via.x, via.y), io.StringIO()
    with contextlib.redirect_stdout(said):
        res = FC.repair_fanout_clearance(pcb, rig.BOARD, clearance=rig.CLEAR, allow_rotations=False, max_displacement=0.0,
                                         max_displacement_cap=0.0, near_margin=8.0)
    return res, via, (via.x, via.y) == at, point_to_pad_distance(via.x, via.y, pad) - via.size / 2, said.getvalue()


def main():
    res, via, still, gap, said = run()
    moves = res['via_moves']
    check('1. the via is drawn smaller where it stands, clear of the pad, with no track', len(moves) == 1 and still
          and moves[0][2]['size'] == via.size < 0.45 and moves[0][2]['size_was'] == 0.45 and not res['new_segments']
          and gap >= rig.CLEAR - 1e-6, f'{via.size:g}/{via.drill:g} mm, {gap:.3f} mm from the pad')
    larger = [r['via_diameter'] for r in fab_tiers.escalation_rungs(4) if via.size < r['via_diameter'] < 0.45]
    check('1. ...at the largest size that is clear', all(gap + via.size / 2 - s / 2 < rig.CLEAR for s in larger), f'larger ones {larger}')
    check('1. ...the part is resolved, and the run says so', rig.CAP in res['resolved'] and not res['unresolved']
          and 'has room at no larger size' in said)
    fab_tiers.set_escalation_policy('off')
    try:
        res, via, still, gap, said = run()
    finally:
        fab_tiers.set_escalation_policy(None)
    check('2. under --escalation off it keeps its size, the part is named', via.size == 0.45 and still and not res['via_moves']
          and res['unresolved'] == [rig.CAP], f'{via.size:g} mm, unresolved {res["unresolved"]}')
    res, via, still, gap, said = run(1.4, 0.3)
    check('3. a wide via is not made a small one', via.size == 1.4 and not any('size_was' in m[2] for m in res['via_moves']),
          f'{via.size:g} mm')

    pcb, via, _pad = board(0.45, 0.2)
    was, seen = FC._repair_one_arm, []

    def arm(pcb_data, **kw):
        seen.append((via.x, via.size, via.drill))
        if len(seen) == 1:
            via.x, via.size, via.drill = via.x + 1.0, 0.3, 0.15
            return {'unresolved': ['A'], 'far': {}}
        return {'unresolved': [], 'far': {}}
    FC._repair_one_arm = arm
    try:
        FC._held_to_own_pins(pcb, {})
    finally:
        FC._repair_one_arm = was
    check('4. the second pass begins with the vias as they came', len(seen) == 2 and seen[0] == seen[1]
          and (via.size, via.drill) == (0.45, 0.2), f'{seen}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
