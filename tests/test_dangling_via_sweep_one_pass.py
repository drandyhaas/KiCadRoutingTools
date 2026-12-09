#!/usr/bin/env python3
"""The dangling-via sweep (#1166) reads each net's copper off the board in
one pass a round.

`sweep_dangling_via_branches` walks its nets one by one and used to gather
each net's tracks and vias with a pass over the whole board per net -- on a
board of 10^5 tracks and ~150 nets, most of the sweep. The board's lists
change only at a round's end, so one pass a round, bucketing by net in board
order, hands every net the same lists in the same order.

On a board of many nets, each with the StickHub shape (a dangling via ending
a spur that tees into the net's trunk), a via-to-via chain, and nets the
sweep must leave alone (a via joining two layers), with the board's track
list counting the passes made over it, this test requires:
  A. every net's via and spur, and the chain's vias, go -- the chain's
     second via on the next round -- and nothing else
  B. the board's tracks are walked once in the first round (then replaced
     by the round's result), not once per net

    python3 tests/test_dangling_via_sweep_one_pass.py
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import Pad, Via, Segment, Net, PCBData, BoardInfo   # noqa: E402
from pcb_modification import sweep_dangling_via_branches              # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name
          + (f'  {detail}' if detail else ''))


class Walked(list):
    """A list that counts the passes made over it."""
    walks = 0

    def __iter__(self):
        Walked.walks += 1
        return super().__iter__()


def pad(ref, x, y, net, layer='B.Cu'):
    return Pad(component_ref=ref, pad_number='1', global_x=x, global_y=y,
               local_x=0, local_y=0, size_x=1.0, size_y=1.0, shape='rect',
               layers=[layer], net_id=net, net_name=f'N{net}', rotation=0.0)


def seg(x1, y1, x2, y2, net, layer='B.Cu', w=0.2):
    return Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2, width=w,
                   layer=layer, net_id=net)


def via(x, y, net):
    return Via(x=x, y=y, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'],
               net_id=net)


def main():
    segs, vias, pads, nets = [], [], {}, {}
    gone_s, gone_v = set(), set()
    for k in range(12):
        n = k + 1
        oy = 40 * k
        nets[n] = Net(n, f'N{n}')
        pads[n] = [pad(f'A{n}', 10, oy + 10, n), pad(f'B{n}', 30, oy + 10, n)]
        segs.append(seg(10, oy + 10, 30, oy + 10, n))           # the trunk
        if k % 3 == 0:                                          # StickHub
            v = via(15, oy + 20, n)
            spur = [seg(15, oy + 20, 15, oy + 15, n),
                    seg(15, oy + 15, 20, oy + 15, n),
                    seg(20, oy + 15, 20, oy + 10, n)]
            vias.append(v)
            segs.extend(spur)
            gone_v.add(id(v))
            gone_s |= {id(s) for s in spur}
        elif k % 3 == 1:                                        # via to via
            v1, v2 = via(15, oy + 20, n), via(25, oy + 20, n)
            ch = [seg(15, oy + 20, 20, oy + 20, n),
                  seg(20, oy + 20, 25, oy + 20, n)]
            vias.extend([v1, v2])
            segs.extend(ch)
            gone_v |= {id(v1), id(v2)}
            gone_s |= {id(s) for s in ch}
        else:                                                   # healthy
            vias.append(via(20, oy + 10, n))
            segs.append(seg(20, oy + 10, 20, oy, n, layer='F.Cu'))
            pads[n].append(pad(f'C{n}', 20, oy, n, layer='F.Cu'))
    b = PCBData(footprints={}, nets=nets, segments=Walked(segs),
                vias=list(vias),
                board_info=BoardInfo(layers={},
                                     copper_layers=['F.Cu', 'B.Cu']),
                pads_by_net=pads)
    b.zones = []
    Walked.walks = 0
    rs, rv = sweep_dangling_via_branches(b, set(nets))
    walks = Walked.walks
    check('A. the dangling vias and their branches go, nothing else',
          {id(x) for x in rv} == gone_v and {id(x) for x in rs} == gone_s,
          f'{len(rs)} segs, {len(rv)} vias')
    check('B. the tracks are walked once in the first round, not per net',
          walks <= 2, f'{walks} pass(es) over the board\'s tracks')
    if FAILS:
        print(f'FAILED: {FAILS}')
        sys.exit(1)
    print('test_dangling_via_sweep_one_pass: OK')


if __name__ == '__main__':
    main()
