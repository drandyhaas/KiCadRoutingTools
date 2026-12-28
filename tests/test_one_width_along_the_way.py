#!/usr/bin/env python3
"""A track that was searched at a narrower width gets its own back wherever that clears.

  python3 tests/test_one_width_along_the_way.py

A net that finds no way at its own width is searched at its neck's, and each piece of the way that clears at its own width is drawn at it.
Whether it clears was asked on the grid, whose cells round, and exactly only in the 2.5 mm at a pad: a track of 0.1 mm with a neck of
0.0889 changed its width at every via it passed, each time in five pieces, though it had room for 0.1 all along.

1. beside vias that it clears by 3 um, and the grid refuses, the track has its own width from pad to pad; a signal's and a supply's;
2. where they stand 2 um too near it is narrow beside each, nowhere else, and clears them;
3. AREAS: one that lets tracks pass changes nothing, nor does one on another layer or for other nets; one that keeps this net's tracks out
   is kept off by the clearance;
4. RULES FOR HOLES: a hole of another net's pad or via is kept off by what such a rule asks, which may be more than its copper does.
"""
import contextlib
import io
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _d in ('py_router', 'rust_router', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, _d))

import single_ended_routing as ser                                 # noqa: E402
from kicad_parser import BoardInfo, Net, parse_kicad_pcb           # noqa: E402
from obstacle_map import build_base_obstacle_map                   # noqa: E402
from routing_config import GridCoord, GridRouteConfig              # noqa: E402
from run_utils import evidence                                     # noqa: E402
from synth import make_pad, make_pcb, make_seg, make_via           # noqa: E402

BAD, N = [], [0]
OWN, NECK, CLEAR, Y = 0.1, 0.0889, 0.1, 10.0
RADIUS, XS = 0.225, (6.0, 10.0, 14.0, 18.0)


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def config(supply=False):
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=NECK, clearance=CLEAR, grid_step=0.025, via_size=0.45, via_drill=0.2)
    if supply:
        cfg.power_net_widths = {1: OWN}
    else:
        cfg.net_track_widths = {1: OWN}
    return cfg


def board(slack, keepouts=(), vias=True):
    """net 1 from pad to pad along y = 10, vias of net 2 beside it that a track of its own width clears by SLACK"""
    pads = {1: [make_pad(1, 2.0, Y, num='1', net_name='/S'), make_pad(1, 22.0, Y, num='2', net_name='/S')], 2: [make_pad(2, 2.0, 2.0, ref='U2', net_name='/A')]}
    off = RADIUS + CLEAR + OWN / 2 + slack
    return make_pcb(pads_by_net=pads, nets={1: Net(1, '/S'), 2: Net(2, '/A')},
                    vias=[make_via(x, Y + off, net_id=2, size=2 * RADIUS, drill=0.2) for x in XS] if vias else [],
                    board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, board_bounds=(0.0, 0.0, 30.0, 30.0),
                                         copper_layers=['F.Cu', 'B.Cu'], keepouts=list(keepouts)))


def drawn(pcb, cfg):
    """the track of net 1 as the search draws it, found at its neck's width"""
    with contextlib.redirect_stdout(io.StringIO()):
        cells = build_base_obstacle_map(pcb, cfg, nets_to_route=[1])
    coord, margin = GridCoord(cfg.grid_step), cfg.track_margins_for_net(1)
    run = [make_seg(x, Y, x + 5.0, Y, width=OWN, net_id=1) for x in (2.0, 7.0, 12.0, 17.0)]
    beside = make_seg(XS[1] - 0.25, Y, XS[1] + 0.25, Y, width=OWN, net_id=1)
    grid = ser._segment_fits_wide(beside, cells, coord, 0, margin[0])
    return ser._assign_wide_route_widths(run, cfg, 1, cells, coord, cfg.layers, margin, True, None, neck_start=True, pcb_data=pcb), grid


def widths(track):
    out = {}
    for s in track:
        out[round(s.width, 4)] = round(out.get(round(s.width, 4), 0.0) + math.dist((s.start_x, s.start_y), (s.end_x, s.end_y)), 3)
    return out


def along_the_way():
    for supply in (False, True):
        got, grid = drawn(board(0.003), config(supply))
        assert not grid, 'BROKEN TEST: the grid does not refuse the own width beside a via'
        check(f"1. {'a supply' if supply else 'a signal'} has its own width from pad to pad", widths(got) == {OWN: 20.0}, widths(got))
    pcb = board(-0.002)
    got, _grid = drawn(pcb, config())
    narrow = [s for s in got if s.width < OWN - 1e-6]
    near = min(math.hypot(max(abs((s.start_x + s.end_x) / 2 - v.x) - abs(s.end_x - s.start_x) / 2, 0.0), v.y - Y) - RADIUS - s.width / 2 for s in got for v in pcb.vias)
    check('2. narrow beside each via that stands too near', widths(got).keys() == {OWN, NECK} and all(any(abs(s.start_x - x) < 1.01 or abs(s.end_x - x) < 1.01 for x in XS) for s in narrow)
          and widths(got)[NECK] <= 4.0 and all(any(min(s.start_x, s.end_x) <= x <= max(s.start_x, s.end_x) for s in narrow) for x in XS), widths(got))
    check('2. it clears them', near >= CLEAR - 1e-6, f'{near:.4f}')


def area(y0, layers=('F.Cu',), tracks=False):
    return {'polygon': [(8.0, y0), (12.0, y0), (12.0, y0 + 2.0), (8.0, y0 + 2.0)], 'holes': [], 'layers': set(layers), 'tracks_allowed': tracks, 'vias_allowed': False,
            'copper_pour_allowed': False, 'pads_allowed': True, 'footprints_allowed': True, 'in_footprint': False, 'owner': '', 'name': ''}


def areas():
    over, short = Y - 1.0, Y + CLEAR + OWN / 2 - 0.003           # (across the track; 3 um nearer than a track of its own width may come)
    for what, its, narrow in (('lets tracks pass', area(over, tracks=True), False), ('is on another layer', area(short, layers=('B.Cu',)), False), ('keeps tracks out', area(short), True)):
        got, _grid = drawn(board(0.003, [its]), config())
        check(f"3. an area beside the track that {what}: {'narrow along it alone' if narrow else 'its own width'}", (4.0 <= widths(got).get(NECK, 0.0) <= 5.01) if narrow else widths(got) == {OWN: 20.0}, widths(got))
    piece = make_seg(9.0, Y, 11.0, Y, width=OWN, net_id=1)
    for nets, fits in (({'/A'}, True), ({'/S'}, False)):
        pcb = board(0.003, vias=False)
        pcb._net_keepouts = [dict(area(short), nets=nets)]
        check(f"3. an area that binds {'this net' if not fits else 'other nets'} alone", ser._neck_zone_exact_fits(piece, pcb, 1, config()) == fits)


def holes():
    from pull_straight import rules_of
    path = os.path.join(ROOT, 'tests', 'fixtures', '1853', 'pth_fits.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(evidence(path, 'the fixture'))
        ruled = rules_of(pcb, path)
    assert ruled.hole_rules, 'BROKEN TEST: the fixture has no rule for holes'
    sig = next(i for i, n in pcb.nets.items() if n.name == 'SIG')
    hole = next(p for f in pcb.footprints.values() for p in f.pads if p.pad_type == 'thru_hole' and p.drill)
    pcb.segments, x, y = [], hole.global_x, hole.global_y

    def fits(x, half, ask, d):
        far = y + half + ask + 0.05 + d
        return ser._neck_zone_exact_fits(make_seg(x - 0.1, far, x + 0.1, far, width=0.1, net_id=sig), pcb, sig, ruled)
    pcb.vias = []
    check('4. a hole of a pad: 8 um nearer than the rule asks, 8 um farther', [fits(x, hole.drill / 2, 0.254, d) for d in (-0.008, 0.008)] == [False, True])
    pcb.vias = [make_via(x - 3.0, y, net_id=hole.net_id, size=0.4, drill=0.3)]
    ask = ruled.hole_rules.via_value(pcb.vias[0], 'F.Cu') or 0.0
    assert ask > 0.05 + ruled.clearance, f"BROKEN TEST: the rule asks no more of the via's hole ({ask}) than its copper does"
    check('4. a hole of a via, the same', [fits(x - 3.0, 0.15, ask, d) for d in (-0.008, 0.008)] == [False, True])


if __name__ == '__main__':
    along_the_way()
    areas()
    holes()
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    sys.exit(1 if BAD else 0)
