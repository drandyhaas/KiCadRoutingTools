#!/usr/bin/env python3
"""Region discovery asks whether the filler keeps an orphan patch with the
net's own copper found once, and gets the answer a scan of the board gives.

`plane_region_connector._island_kept_by_filler` walked every via and every
segment of the board for each patch it was asked about; region discovery
from the fill models (`_regions_from_fill_models`) asks about every orphan
patch of a net, on a board that does not change while it asks. It now hands
the net's vias and segments, in board order (`_net_copper`), and the test
walks those.

Checks, on random boards (vias, tracks and copper art of several nets on
several layers, pads through-hole and SMD, zones of every island-removal
mode, priorities and outlines, patches near and away from the copper):
  1. every patch gets the same answer with the net's copper as with the
     board's, for each net and layer asked;
  2. both answers occur, and the answer turns on the copper (a patch kept
     only because a via, a track end or an art end of the net is near it);
  3. `_net_copper` keeps the net's art and its tracks on every layer, in
     board order.

    python3 tests/test_island_kept_own_copper.py
"""
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import BoardInfo, Net, PCBData, Pad, Segment, Via, Zone  # noqa: E402
from routing_config import GridCoord  # noqa: E402
import plane_region_connector as prc  # noqa: E402

FAILS = []
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
STEP = 0.25


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ''))
    if not cond:
        FAILS.append(name)


def board(rnd):
    bi = BoardInfo(layers={i: L for i, L in enumerate(LAYERS)}, copper_layers=list(LAYERS))
    bi.board_bounds = (0.0, 0.0, 30.0, 30.0)
    segs, vias, pads_by_net, zones = [], [], {}, []
    for _ in range(400):
        x, y = rnd.uniform(0, 30), rnd.uniform(0, 30)
        s = Segment(x, y, x + rnd.uniform(-3, 3), y + rnd.uniform(-3, 3),
                    rnd.choice((0.15, 0.3)), rnd.choice(LAYERS), rnd.randint(1, 5))
        if rnd.random() < 0.2:
            s.graphic = True
        segs.append(s)
    for _ in range(60):
        vias.append(Via(rnd.uniform(0, 30), rnd.uniform(0, 30), 0.45, 0.2,
                        ['F.Cu', 'B.Cu'], rnd.randint(1, 5)))
    for i in range(40):
        n = rnd.randint(1, 5)
        th = rnd.random() < 0.3
        pads_by_net.setdefault(n, []).append(Pad(
            component_ref=f'R{i}', pad_number='1', global_x=rnd.uniform(0, 30),
            global_y=rnd.uniform(0, 30), local_x=0.0, local_y=0.0, size_x=0.6,
            size_y=0.6, shape='rect',
            layers=['*.Cu'] if th else [rnd.choice(LAYERS)], net_id=n,
            net_name=f'/N{n}', pad_type='thru_hole' if th else 'smd',
            drill=0.3 if th else 0.0))
    for n in range(1, 6):
        for L in LAYERS:
            x0, y0 = rnd.uniform(0, 10), rnd.uniform(0, 10)
            x1, y1 = rnd.uniform(20, 30), rnd.uniform(20, 30)
            zones.append(Zone(net_id=n, net_name=f'/N{n}', layer=L,
                              polygon=[(x0, y0), (x1, y0), (x1, y1), (x0, y1)],
                              priority=rnd.randint(0, 2),
                              island_removal_mode=rnd.choice((0, 0, 1, 2)),
                              island_area_min=rnd.choice((0.0, 0.5, 3.0))))
    nets = {n: Net(n, f'/N{n}') for n in range(1, 6)}
    return PCBData(board_info=bi, nets=nets, footprints={}, vias=vias,
                   segments=segs, pads_by_net=pads_by_net, zones=zones)


def patch(rnd, coord):
    cx, cy = coord.to_grid(rnd.uniform(0, 30), rnd.uniform(0, 30))
    w, h = rnd.randint(1, 8), rnd.randint(1, 8)
    return {(cx + i, cy + j) for i in range(w) for j in range(h)}


def main():
    rnd = random.Random(1907)
    coord = GridCoord(STEP)
    same, asked, kept, turned = True, 0, 0, 0
    for trial in range(60):
        pcb = board(rnd)
        for n in range(1, 6):
            own = prc._net_copper(pcb, n)
            for _ in range(25):
                p = patch(rnd, coord)
                L = rnd.choice(LAYERS)
                want = prc._island_kept_by_filler(pcb, n, L, p, coord, STEP)
                got = prc._island_kept_by_filler(pcb, n, L, p, coord, STEP,
                                                 own_copper=own)
                asked += 1
                kept += want
                if got != want:
                    same = False
                    print(f"  trial {trial} net {n} {L}: {got} != {want}")
                    break
                # the same patch with no copper of the net at all: an answer
                # that changes is one the copper decided
                bare = prc._island_kept_by_filler(pcb, n, L, p, coord, STEP,
                                                  own_copper=([], []))
                turned += bare != want
            if not same:
                break
        if not same:
            break
    check("1: every patch gets the same answer with the net's copper as with the board's",
          same, f"{asked} patches asked")
    check("2: both answers occur, and the copper decides some of them",
          0 < kept < asked and turned >= 20,
          f"{kept} kept of {asked}, {turned} decided by the net's copper")

    pcb = board(random.Random(5))
    vias, segs = prc._net_copper(pcb, 3)
    check("3: _net_copper holds the net's vias and segments (art and every "
          "layer) in board order",
          vias == [v for v in pcb.vias if v.net_id == 3]
          and segs == [s for s in pcb.segments if s.net_id == 3]
          and any(s.graphic for s in segs) and len({s.layer for s in segs}) == 4)

    if FAILS:
        print(f"\nFAILED: {FAILS}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
