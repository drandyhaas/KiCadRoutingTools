#!/usr/bin/env python3
"""The route step's plan and a pad that lies on another part's: its net has the way out across that one pad (plan_together.over_pads).

A net tie for a Kelvin line stands on the shunt's pad, a module's footprint without nets over the header it plugs into. The router's
search lets the net out across that pad (PCBData.overlaid_pads: test_pad_on_a_foreign_pad.py, whose board this is, with a second shunt
whose tie draws its bridge). The plan read the pad as any other net's: the net had "no way", was routed after all the others, and took
what ground they had left it.

1. The plan has a whole way for each such net, by the crate's search and by its own.
2. A way leaves the foreign pad across its nearest side, though another is the shorter way, and has no via on it.
3. It keeps its clearance from every other pad.
4. The shunt's own net leaves beside the small pad on it, not across that.
5. The ground is the net's while it is searched, and no longer: the map and the plan's tables are as they were.

    python3 tests/test_plan_pad_on_a_foreign_pad.py
"""
import collections
import contextlib
import io
import os
import sys
import tempfile

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router'), os.path.join(ROOT, 'tests')]
import test_pad_on_a_foreign_pad as B                                    # noqa: E402  (it switches the plan off)
os.environ.pop('KICAD_PLAN_TOGETHER')
import check_drc as CD                                                   # noqa: E402
import env_knobs                                                         # noqa: E402
import grid_router                                                       # noqa: E402
import plan_together as pt                                               # noqa: E402
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from routing_config import GridRouteConfig                               # noqa: E402

BAD, N = [], [0]
CLEAR = TRACK = 0.2
KELVIN = (7, 'KELVIN')
# the second shunt, on end: the tie's pad 1 stands at the inner side of the shunt's pad, its pad 2 further in, the bridge between them;
# the line's other end straight to the left, along the pad
B.PARTS += [
    B.part('R2', 15, 15, [B.smd(1, 0, -0.9, 1.4, 1.0, B.POWER), B.smd(2, 0, 0.9, 1.4, 1.0, B.OTHER)]),
    B.part('T2', 15, 14.6, ['(net_tie_pad_groups "1, 2")',
                            '(fp_poly (pts (xy -0.125 0) (xy 0.125 0) (xy 0.125 -0.5) (xy -0.125 -0.5)) (stroke (width 0) (type solid))'
                            ' (fill yes) (layer "F.Cu"))',
                            B.smd(1, 0, 0, 0.25, 0.25, KELVIN, 'circle'), B.smd(2, 0, -0.5, 0.25, 0.25, B.POWER, 'circle')]),
    B.part('U2', 11, 14.6, [B.smd(1, 0, 0, 0.5, 0.5, KELVIN)])]
B.HEAD = B.HEAD.replace('(net 6 "STRAP")\n', '(net 6 "STRAP")\n(net 7 "KELVIN")\n')
OVER = {'LINE': 'R1.1', 'SIG': 'M1.1', 'KELVIN': 'R2.1'}                 # (net -> the foreign pad its own lies on)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def main():
    with tempfile.TemporaryDirectory() as td:
        pcb = B.quiet(parse_kicad_pcb, B.write(td, 'b'))
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=CLEAR, track_width=TRACK, via_size=0.6, via_drill=0.3, grid_step=0.1)
    env_knobs.refresh()
    ids = {n.name: i for i, n in pcb.nets.items() if n.name}
    names = ['LINE', 'SIG', 'KELVIN', 'POWER', 'OTHER']
    planned = [ids[n] for n in names]
    got, tables = {}, []
    # (how many cells of the table are a net's own, while it is searched itself and while another is)
    owned, search = collections.defaultdict(set), grid_router.plan_search

    def watched(own, *a, **k):
        its = own.take(np.arange(len(own)))
        for n in (*OVER, 'POWER'):
            owned[n, a[7] == ids[n]].add(int((its == ids[n]).sum()))
        return search(own, *a, **k)
    grid_router.plan_search = watched
    with contextlib.redirect_stdout(io.StringIO()):
        base = pt.plan_base(pcb, cfg, planned, {})
        built = base.content_digest()
        for how in (None, 'py'):
            dbg = {}
            routes, rep = pt.plan_routes(pcb, cfg, planned, base, search=how, dbg=dbg, net_clearances={})
            got[how] = pt.route_results(cfg, routes), rep
            tables.append(list(dbg['OWN']))
    results, rep = got[None]
    whole = {n for n in names if ids[n] in results and n not in rep['part']}
    check('1. a whole way for each net whose pad lies on another part\'s', set(OVER) <= whole, f'whole: {sorted(whole)}; no way: {rep["boxed"]}')
    check('1. ...by the plan\'s own search too', {ids[n] for n in OVER} <= set(got['py'][0]), f'no way: {got["py"][1]["boxed"]}')
    pads = {B.name(p): p for f in pcb.footprints.values() for p in f.pads}
    for net, foreign in OVER.items():
        its = results.get(ids[net]) or dict(new_segments=[], new_vias=[])
        near = [k for k, p in pads.items() for s in its['new_segments'] if p.net_id != ids[net] and k != foreign
                and CD.check_pad_segment_overlap(p, s, CLEAR, cfg.layers, 1e-4)[0]]
        own = next(o for o, q in pcb.overlaid_pads(ids[net]).values() if B.name(q) == foreign)[0]
        p = pads[foreign]
        # (from our pad's middle to the foreign pad's nearest side, a track's half width and the clearance past it)
        out = min(p.size_x / 2 - abs(own.global_x - p.global_x), p.size_y / 2 - abs(own.global_y - p.global_y)) + CLEAR + TRACK / 2
        on = sum(((s.end_x - s.start_x) ** 2 + (s.end_y - s.start_y) ** 2) ** 0.5 * sum(
            CD.point_to_pad_distance(s.start_x + (s.end_x - s.start_x) * k / 200, s.start_y + (s.end_y - s.start_y) * k / 200, p)
            < CLEAR + TRACK / 2 - 1e-6 for k in range(200)) / 200 for s in its['new_segments'])
        check(f'2. {net} leaves {foreign} across its nearest side', its['new_segments'] and on <= out + 0.15, f'{on:.2f} mm, the side {out:.2f} off')
        check('2. ...with no via on it', its['new_segments'] and all(CD.point_to_pad_distance(v.x, v.y, p) > v.size / 2 for v in its['new_vias']))
        check(f'3. {net} keeps its clearance from every other pad', its['new_segments'] and not near)
    # (what of the shunts' net lies within its own pad of the tie, a clearance from the small one as drawn, apart)
    its = [s for s in (results.get(ids['POWER']) or dict(new_segments=[]))['new_segments']
           if not all(CD.point_to_pad_distance(x, y, pads['T1.2']) <= 0.0 for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)))]
    check('4. the shunts\' own net keeps its clearance from the small pads on them', its and not [
        k for k in ('T1.1', 'T2.1') for s in its if CD.check_pad_segment_overlap(pads[k], s, CLEAR, cfg.layers, 1e-4)[0]])
    check('4. ...and is given no ground of theirs', len(owned['POWER', True]) == 1 and owned['POWER', True] <= owned['POWER', False],
          f'{owned["POWER", True]} cells of its own, {owned["POWER", False]} while another is searched')
    check('5. the ground is the net\'s while it is searched, and no longer', all(
        len(owned[n, False]) == 1 and min(owned[n, True], default=0) > max(owned[n, False]) for n in OVER),
        {n: (owned[n, True], owned[n, False]) for n in OVER})
    check('5. the map is as it was built, and the table of the plan\'s own search', base.content_digest() == built and tables[0] == tables[1])
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
