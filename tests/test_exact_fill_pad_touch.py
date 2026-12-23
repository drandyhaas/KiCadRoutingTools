"""exact_clusters joins a pad to a fill island only where the island's
boundary reaches the pad's COPPER, measured on the pad's own shape.

It used to join them when any boundary sample lay within half the pad's
LONGER side of its centre -- a bounding circle. A long header finger then
reached the fill islands round its neighbours: its own island, cut off by
the tracks between the fingers, read as joined, check_connected called the
net connected, and the oracle asked no link for a pad KiCad grades open.

A pad on its own via is one cluster with it on a net that has no track either:
the vias' labels were given after the pads had asked for them, so every such
pad read as apart from its via and the fill round it.

Pure: a SimpleNamespace board, no pcbnew.
"""
import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))

from kicad_exact_fill import exact_clusters  # noqa: E402

FAILED = []


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}" + (f' -- {detail}' if detail and not ok else ''))
    if not ok:
        FAILED.append(what)


def pad(x, y, sx, sy):
    return SimpleNamespace(global_x=x, global_y=y, size_x=sx, size_y=sy, net_id=1, layers=['F.Cu'],
                           drill=0.0, pad_type='smd', shape='rect', rect_rotation=0.0, roundrect_rratio=0.0,
                           component_ref='J1', pad_number='5', net_name='GND', zone_connection=None,
                           hole_x=None, hole_y=None, local_clearance=0.0)


def box(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def clusters_of(pads, islands, vias=()):
    pcb = SimpleNamespace(segments=[], vias=list(vias), pads_by_net={1: pads}, nets={1: SimpleNamespace(name='GND')},
                          zones=[], footprints={}, board_info=SimpleNamespace(copper_layers=['F.Cu', 'B.Cu']))
    return exact_clusters(pcb, 1, islands)


def main():
    # a finger 2.8 x 0.74 mm, long along x: its copper's edge 0.37 mm off its centre in y
    finger = pad(0.0, 0.0, 2.8, 0.74)
    # island 0 stops 1.0 mm off the finger's centre, 0.63 mm off its copper: inside the old bounding circle
    # (1.4 mm + tolerance), nowhere near the copper
    near = ('F.Cu', box(-1.0, -3.0, 1.0, -1.0))
    # island 1 runs onto the finger's copper (a spoke's end on the pad)
    on = ('F.Cu', box(-0.3, 0.2, 0.3, 3.0))
    cl = clusters_of([finger], [near, on])
    with_pad = [c for c in cl if any(p is finger for p in c['pads'])]
    check('the finger is in one cluster', len(with_pad) == 1, f'{len(with_pad)}')
    isl = sorted(with_pad[0]['islands']) if with_pad else []
    check('the island that reaches its copper is joined to it', 1 in isl, f'{isl}')
    check('the island that stops 0.63 mm off its copper is not', 0 not in isl, f'{isl}')
    check('...so the net is two clusters, as KiCad grades it', len(cl) == 2, f'{len(cl)} cluster(s)')
    # a square pad of the same reach: the island its bounding circle reaches is now also measured on its copper
    sq = pad(0.0, 0.0, 0.74, 0.74)
    cl = clusters_of([sq], [('F.Cu', box(-1.0, -3.0, 1.0, -0.40))])
    joined = any(0 in c['islands'] and any(p is sq for p in c['pads']) for c in cl)
    check('an island 0.03 mm off a pad (within the 0.06 mm tolerance) is joined', joined)
    via = SimpleNamespace(x=0.0, y=0.0, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=1, via_type='through')
    cl = clusters_of([sq], [('B.Cu', box(-3.0, -3.0, 3.0, 3.0))], [via])
    check('a pad, the via in it and the fill round the via are one cluster on a net without a track', len(cl) == 1,
          f'{len(cl)} cluster(s)')
    if FAILED:
        print(f'{len(FAILED)} FAILED: ' + '; '.join(FAILED))
        sys.exit(1)
    print('ALL PASS')


if __name__ == '__main__':
    main()
