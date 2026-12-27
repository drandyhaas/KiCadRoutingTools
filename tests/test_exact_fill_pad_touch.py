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

And a pad joins every component that touches it: a through pad with a track on
each of two layers was joined to the first one in the list, so the net read as
two clusters, and as other ones when the tracks came in another order.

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


def clusters_of(pads, islands, vias=(), segs=()):
    pcb = SimpleNamespace(segments=list(segs), vias=list(vias), pads_by_net={1: pads}, nets={1: SimpleNamespace(name='GND')},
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
    def track(x, y, layer):
        return SimpleNamespace(start_x=0.0, start_y=0.0, end_x=x, end_y=y, width=0.2, layer=layer, net_id=1)
    hole = pad(0.0, 0.0, 1.6, 1.6)
    hole.drill, hole.pad_type, hole.layers = 0.8, 'thru_hole', ['*.Cu']
    two = [track(3.0, 0.0, 'F.Cu'), track(0.0, 3.0, 'B.Cu')]
    got = [clusters_of([hole], [], segs=t) for t in (two, two[::-1])]
    check('a through pad joins the tracks on both its layers, in whatever order they come', [len(c) for c in got] == [1, 1],
          f'{[len(c) for c in got]} cluster(s)')
    hole.pad_type = 'np_thru_hole'
    check('an unplated hole does not', len(clusters_of([hole], [], segs=two)) == 2)
    if FAILED:
        print(f'{len(FAILED)} FAILED: ' + '; '.join(FAILED))
        sys.exit(1)
    print('ALL PASS')


if __name__ == '__main__':
    main()
