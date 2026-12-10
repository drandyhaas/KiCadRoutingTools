#!/usr/bin/env python3
"""The plane repair's bare-pad census reads a zone-less net's grade from the
regression snapshot taken just before it, and names the same bare pads.

`repair_planes` grades every routed multi-pad net once for its #293
regression snapshot (`check_net_connectivity` with the net's tracks, vias,
pads and zones), and the bare-pad census (`check_connected.bare_pad_nets`)
graded every partially routed zone-less net again, on the same copper. With
no zones the grade reads nothing of the board but the net's own copper and
pads, so the census now takes the snapshot's grade (``graded=``).

Checks, on a routed in-repo board with tracks taken out at random (nets left
partial, some with no copper at all):
  1. the census with the snapshot's grades names the same nets and the same
     pads, in the same order, as the census grading each net itself;
  2. the grades are read (a grade handed in for a net decides its pads);
  3. partial nets do occur (the check is not of an empty census).

    python3 tests/test_bare_pad_nets_graded.py
"""
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import parse_kicad_pcb  # noqa: E402
import check_connected as cc  # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ''))
    if not cond:
        FAILS.append(name)


def snapshot(pcb, plane_ids):
    """The #293 snapshot's grades, as repair_planes takes them."""
    zones, segs, vias = {}, {}, {}
    for z in pcb.zones or []:
        zones.setdefault(z.net_id, []).append(z)
    for s in pcb.segments:
        segs.setdefault(s.net_id, []).append(s)
    for v in pcb.vias:
        vias.setdefault(v.net_id, []).append(v)
    graded = {}
    for nid, pads in pcb.pads_by_net.items():
        if nid in plane_ids or len(pads) < 2:
            continue
        if not (segs.get(nid) or vias.get(nid) or zones.get(nid)):
            continue
        r = cc.check_net_connectivity(nid, segs.get(nid, []), vias.get(nid, []),
                                      pads, zones.get(nid, []))
        if not zones.get(nid):
            graded[nid] = r
    return graded


def ids(bare):
    return [(n, [id(p) for p in pads]) for n, pads in bare.items()]


def main():
    path = os.path.join(ROOT, 'kicad_files', 'rp2350_fpga_eensy_prePlane.kicad_pcb')
    same, partial, trials = True, 0, 0
    for seed in range(6):
        pcb = parse_kicad_pcb(path)
        rnd = random.Random(seed)
        pcb.segments = [s for s in pcb.segments if rnd.random() > 0.25]
        plane_ids = {z.net_id for z in (pcb.zones or [])}
        graded = snapshot(pcb, plane_ids)
        want = cc.bare_pad_nets(pcb, exclude_net_ids=plane_ids)
        got = cc.bare_pad_nets(pcb, exclude_net_ids=plane_ids, graded=graded)
        trials += 1
        partial += sum(1 for n in want if n in graded)
        if ids(got) != ids(want):
            same = False
            print(f"  seed {seed}: {ids(got)} != {ids(want)}")
    check("1: the census reading the snapshot's grades names the same nets and pads",
          same, f"{trials} boards")
    check("3: partial nets occur", partial >= 6, f"{partial} partial nets named")

    # 2: a grade handed in decides; a zone net's is never read
    pcb = parse_kicad_pcb(path)
    rnd = random.Random(1)
    pcb.segments = [s for s in pcb.segments if rnd.random() > 0.25]
    plane_ids = {z.net_id for z in (pcb.zones or [])}
    graded = snapshot(pcb, plane_ids)
    want = cc.bare_pad_nets(pcb, exclude_net_ids=plane_ids)
    nid = next(n for n in want if n in graded)
    fake = dict(graded)
    fake[nid] = {'connected': True, 'disconnected_pads': []}
    got = cc.bare_pad_nets(pcb, exclude_net_ids=plane_ids, graded=fake)
    check("2: a grade handed in decides the net's pads", nid in want and nid not in got,
          f"net {nid}")

    if FAILS:
        print(f"\nFAILED: {FAILS}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
