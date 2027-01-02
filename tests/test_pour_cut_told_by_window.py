#!/usr/bin/env python3
"""That a change cuts a pad off its pour is told from a window that shows the part cut off whole (pour_guard.PourSplitCheck._cut_off), and that it cuts off none by the
way that leads round it, outside the window (_joined_round, a flood in the compiled router: pour_ways.rs).

A change that divides the pour in the window it is read in is read again in a
wider one, until the window holds the whole pour: more than a second of a
large ground, and every change refused was read so. Where what is left round a
pad lies whole inside a window, nothing outside joins it. That the pad was
joined to more before is read on the whole pour once, and holds while only
changes follow that parted nothing.

  1. on 46 boards at random -- a ground with pads and pours on two layers,
     tracks of other nets that close pockets round them, are laid, moved over,
     taken up -- each change is asked of two checks, one that never tells from
     a window: 2,400 answers, the plain question, `squeezed`'s, layer by layer
     and not; changes are laid that were let through, now and then one that
     was refused, and some that were never asked; now and then the last few
     are taken back together (mark, rollback): the answers are the same
  2. and four in five of the refusals were told from a window
  3. and of the changes that divide the pour in their first window and are let
     through a third and more by the way round

    python3 tests/test_pour_cut_told_by_window.py
"""
import collections
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

from kicad_parser import BoardInfo, Net, Pad, PCBData, Segment, Zone  # noqa: E402
from pour_guard import PourSplitCheck                            # noqa: E402

FAILS = []
MM = 60.0
G = 9


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


class Whole(PourSplitCheck):
    """the check that reads on until a window settles the change or holds the whole pour"""

    def _cut_off(self, *_a, **_k):
        return None

    def _joined_round(self, *_a, **_k):
        return False


class Told(PourSplitCheck):
    n = asked = joined = 0

    def _joined_round(self, *a, **k):
        yes = super()._joined_round(*a, **k)
        Told.asked, Told.joined = Told.asked + 1, Told.joined + yes
        return yes

    def _cut_off(self, *a, **k):
        hit = super()._cut_off(*a, **k)
        Told.n += bool(hit)
        return hit


def board(r):
    """a ground on both layers, 14 pads of it, some plated through, and nets 1 to 6 with no track yet"""
    pads = []
    for k in range(14):
        through = r.random() < .4
        pads.append(Pad(component_ref=f'P{k}', pad_number='1', global_x=round(r.uniform(4, MM - 4), 2), global_y=round(r.uniform(4, MM - 4), 2), local_x=0.0, local_y=0.0,
                        size_x=0.8, size_y=0.8, shape='circle', layers=['F.Cu', 'B.Cu'] if through else ['F.Cu'], net_id=G, net_name='G', drill=0.4 if through else 0.0,
                        pad_type='thru_hole' if through else 'smd'))
    ring = [(0.0, 0.0), (MM, 0.0), (MM, MM), (0.0, MM)]
    pcb = PCBData(footprints={}, nets={**{i: Net(i, f'N{i}') for i in range(1, 7)}, G: Net(G, 'G')}, segments=[], vias=[],
                  board_info=BoardInfo(layers={}, copper_layers=['F.Cu', 'B.Cu'], board_bounds=(0.0, 0.0, MM, MM)), pads_by_net={G: pads},
                  zones=[Zone(net_id=G, net_name='G', layer=L, polygon=list(ring), min_thickness=0.2, clearance=0.15) for L in ('F.Cu', 'B.Cu')])
    pcb.exact_fill_provider = lambda: {('G', L): [list(ring)] for L in ('F.Cu', 'B.Cu')}
    return pcb


def changes(r, pcb):
    """[tracks up], [tracks down] of one net on one layer: a side of a box round a pad or two, the boxes begun one among the other; a track moved over or made wider;
    one taken up"""
    boxes = []
    for _ in range(9):
        p, d, net, layer, w = r.choice(pcb.pads_by_net[G]), [r.uniform(1.2, 9) for _k in range(4)], r.randrange(1, 7), r.choice(('F.Cu', 'F.Cu', 'B.Cu')), r.choice((.15, .3))
        x0, y0, x1, y1 = p.global_x - d[0], p.global_y - d[1], p.global_x + d[2], p.global_y + d[3]
        its = [Segment(*a, w, layer, net) for a in ((x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0))]
        r.shuffle(its)
        boxes.append(its)
    while any(boxes):
        its = [s for s in pcb.segments]
        q = r.random()
        if q < .25 and its:
            s = r.choice(its)
            dx, dy, w = r.uniform(-.8, .8), r.uniform(-.8, .8), s.width * r.choice((1, 1, 2.5))
            yield [s], [Segment(s.start_x + dx, s.start_y + dy, s.end_x + dx, s.end_y + dy, w, s.layer, s.net_id)]
        elif q < .32 and its:
            yield [r.choice(its)], []
        else:
            yield [], [r.choice([b for b in boxes if b]).pop()]


def main():
    r, seen, other = random.Random(int(sys.argv[1]) if len(sys.argv) > 1 else 23), collections.Counter(), []
    for n in range(46):
        pcb, by_layer = board(r), n % 2 == 1
        a, b = (kind(pcb, lambda _n, _L: 0.15, by_layer=by_layer) for kind in (Told, Whole))
        marked, since = None, 0
        for k, (up, down) in enumerate(changes(r, pcb)):
            if marked is None and r.random() < .05:
                marked, since = list(pcb.segments), 0
                for c in (a, b):
                    c.mark()
            elif marked is not None and (since := since + 1) >= 8:
                if r.random() < .7:
                    pcb.segments[:] = marked
                    for c in (a, b):
                        c.rollback()
                    seen['taken back'] += 1
                marked = None
            if any(all(s is not t for t in pcb.segments) for s in up):
                continue                        # (one of the tracks taken back)
            net, layer = (up or down)[0].net_id, (up or down)[0].layer
            width, ask, before, Told.asked, Told.joined = max(s.width for s in up + down), 'squeezed' if r.random() < .5 else 'cut', Told.n, 0, 0
            blind = r.random() < .05 and not k % 3
            got = None if blind else [getattr(c, ask)(net, layer, width, up, down) for c in (a, b)]
            if got:
                seen['asked'] += 1
                seen['refused'] += bool(got[1])
                seen['told'] += Told.n > before
                seen['divided'] += bool(not got[1] and Told.asked)
                seen['round'] += bool(not got[1] and Told.asked and Told.joined == Told.asked)
                if bool(got[0]) != bool(got[1]):
                    other.append((n, k, by_layer, ask, got))
            if blind or not got[1] or r.random() < .06:
                gone = {id(s) for s in up}
                pcb.segments[:] = [s for s in pcb.segments if id(s) not in gone] + down
                for c in (a, b):
                    c.commit(net, up, down)
    check(f"1. {seen['asked']} changes, {seen['refused']} refused: the same answers", not other and seen['refused'] > 120 and seen['asked'] > 1800 and seen['taken back'] > 30, (dict(seen), other[:3]))
    check(f"2. {seen['told']} of the refusals told from a window", seen['told'] > .8 * seen['refused'], dict(seen))
    check(f"3. of {seen['divided']} changes that divide their window and are let through {seen['round']} told by the way round", seen['round'] > max(80, .3 * seen['divided']), dict(seen))
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
