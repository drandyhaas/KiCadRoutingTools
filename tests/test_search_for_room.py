#!/usr/bin/env python3
"""The clearance step's search for ONE other part that makes room (#1681, placement.fanout_clearance._clear_by_moving_one) finds what
pricing both parts whole for every pair of poses finds.

It asks each part's pose of the rest of the board once and a pair of poses only whether the two clear each other, and it is handed
the poses clear of all foreign copper, found once a part with the vias asked of all poses together (_off_the_vias). Priced whole for
every pair, the search was more than half of the step's time.

The rig: one of the repo's boards cut to a BGA and four caps, each on a via, in a lattice of foreign vias with random holes a cap
fits in. The whole pass is run with the search and with the one below that prices every pair, and must end the same: the poses, who
made room for whom, what is left grazing.

1. with no limit on the caps;
2. under an intent's decap limits, which may hang on where BOTH parts stand: a supply pin one of them serves.

    python3 tests/test_search_for_room.py
"""
import contextlib
import io
import json
import os
import random
import sys
import tempfile
import warnings
from unittest.mock import patch

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'py_tools', 'tests')]

import placement.fanout_clearance as FC                                                 # noqa: E402
from kicad_parser import parse_kicad_pcb                                                # noqa: E402
from placement import floorplan                                                         # noqa: E402
from placement.legality import footprint_at_pose                                        # noqa: E402
from synth import make_via                                                              # noqa: E402

warnings.filterwarnings('ignore', module='shapely')
BOARD = os.path.join(ROOT, 'kicad_files', 'rp2350_fpga_eensy_prePlane.kicad_pcb')
BGA, CLEAR, VIA = 'U2', 0.1, 0.3
CAPS = {'C18': (145.8, 116.7, 90.0), 'C19': (146.0, 117.9, 90.0), 'C16': (150.75, 116.59, 0.0), 'C17': (150.75, 117.33, 0.0)}


def cut(poses):
    """The board with the BGA and the caps `poses` names, each at its pose, and nothing else"""
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(BOARD)
    kept = {BGA: pcb.footprints[BGA], **{r: footprint_at_pose(pcb.footprints[r], p) for r, p in poses.items()}}
    pcb.footprints.clear()
    pcb.footprints.update(kept)
    pcb.pads_by_net.clear()
    for fp in kept.values():
        for p in fp.pads:
            pcb.pads_by_net.setdefault(p.net_id, []).append(p)
    pcb.segments[:], pcb.vias[:] = [], []
    return pcb


def rig(poses, holes, on=None, pitch=0.4, half=(0.55, 0.2)):
    """...in a lattice of vias so dense that every pose of a cap touches one, each of a net of its own, with holes
    [(x, y, upright)] a cap fits in; one via stands on a pad of each cap of `on` (all)"""
    pcb, on = cut(poses), list(on or poses)

    def free(x, y):
        return any(abs(x - hx) < half[up] + VIA / 2 + CLEAR and abs(y - hy) < half[1 - up] + VIA / 2 + CLEAR for hx, hy, up in holes)
    first = pcb.footprints[on[0]].pads[-1]
    n = round(7.2 / pitch)
    at = [(first.global_x + i * pitch, first.global_y + j * pitch) for i in range(-n, n + 1) for j in range(-n, n + 1)]
    at = [p for p in at if not free(*p)] + [(pcb.footprints[r].pads[-1].global_x, pcb.footprints[r].pads[-1].global_y) for r in on[1:]]
    pcb.vias[:] = [make_via(x, y, net_id=5000 + k, size=VIA) for k, (x, y) in enumerate(at)]
    return pcb


def step(pcb, engine=None, **kw):
    """The pass's result, where each cap ends and what it said; no via is moved for a cap"""
    seat = {r: (f.x, f.y, f.rotation) for r, f in pcb.footprints.items()}
    said = io.StringIO()
    with patch.object(FC, 'nudge_vias_for_unresolved', lambda *a, **k: ([], [])), contextlib.redirect_stdout(said):
        res = (engine or FC.repair_fanout_clearance)(pcb, pcb_file=BOARD, clearance=CLEAR, near_margin=8.0, **kw)
    seat.update({m['reference']: (m['new_x'], m['new_y'], m['new_rotation']) for m in res['placements']})
    return res, seat, said.getvalue()


def by_every_pair(st, ref, cap, free, clear_of):
    """_clear_by_moving_one, with both parts priced whole for every pair of poses"""
    poses = []
    for pose in free(ref):
        movers = []
        if not st._blocked_geom(ref, cap, *pose, movers) and len(movers) == 1:
            poses.append((FC._soft_cost(st, cap, *pose),) + tuple(pose) + (movers[0],))
    seat = (cap.x, cap.y, cap.rot)
    try:
        for _soft, x, y, rot, oref in sorted(poses):
            other = st.caps[oref]
            oseat = (other.x, other.y, other.rot)
            st.apply_pose(ref, x, y, rot)
            for _s, *pose in sorted((FC._soft_cost(st, other, *p),) + tuple(p) for p in free(oref)):
                if st.cost(oref, other, *pose) == float('inf'):
                    continue
                st.apply_pose(oref, *pose)
                held = st.cost(ref, cap, x, y, rot) != float('inf')
                st.apply_pose(oref, *oseat)
                if held:
                    return (x, y, rot, oref, *pose)
    finally:
        st.apply_pose(ref, *seat)
    return None


def tight(boards, seed=5):
    """The holes of so many boards: two random ones by the two caps on either side of the BGA"""
    rnd = random.Random(seed)
    return [[(rnd.uniform(*xs), rnd.uniform(*ys), rnd.randrange(2))
             for xs, ys in (((143.6, 146.0), (115.2, 119.4)), ((150.4, 152.4), (115.2, 118.8))) for _ in range(2)] for _ in range(boards)]


def both(boards, slow, **kw):
    """The pass on so many boards with the search and with `slow` in its place: ([how they differ], results)"""
    differ, got = [], []
    for k, holes in enumerate(tight(boards)):
        ends = []
        for search, off in ((FC._clear_by_moving_one, FC._off_the_vias), (slow, lambda st, ref, cap, at, rot: [True] * len(at))):
            with patch.object(FC, '_clear_by_moving_one', search), patch.object(FC, '_off_the_vias', off):
                res, seat, _said = step(rig(CAPS, holes, pitch=0.6), engine=FC._repair_one_arm,
                                        max_displacement=1.2, max_displacement_cap=2.4, **kw)
            ends.append((seat, res['made_room'], res['unresolved'], res.get('far')))
        got.append(res)
        if ends[0] != ends[1]:
            differ.append((k, ends[0][1:], ends[1][1:]))
    return differ, got


def limits(**decaps):
    """An intent that declares these decap limits for the rig"""
    pcb = cut(CAPS)
    with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
        with open(os.path.join(d, 'i.json'), 'w', encoding='utf-8') as f:
            json.dump(dict(floorplan.emit_intent(pcb, BOARD), decaps=decaps), f)
        return floorplan.load_intent(os.path.join(d, 'i.json'))


def main():
    fails = 0
    for what, kw in (('1. no limit on the caps', {}), ("2. an intent's limits", dict(intent=limits(max_pin_distance_mm=2.0, max_distance_mm=3.0)))):
        differ, got = both(7, by_every_pair, **kw)
        room, refused = sum(bool(r['made_room']) for r in got), sum(bool((r.get('decap') or {}).get('refused')) for r in got)
        good = not differ and room >= 2 and (not kw or refused >= 2)
        fails += not good
        print(f"  [{'ok' if good else 'FAIL'}] {what}: the same on 7 boards, a part made room on {room}"
              + (f', the limits refused a pose on {refused}' if kw else '') + (f'; DIFFER {differ[:2]}' if differ else ''))
    print(f'\nFAILED: {fails}' if fails else '\nALL PASS')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
