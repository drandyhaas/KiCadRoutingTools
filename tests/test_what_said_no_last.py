#!/usr/bin/env python3
"""Whether a track may lie here is asked first of the pads and tracks that said no last (pcb_modification.track_clears_fn).

The passes that straighten tracks try many ways for a stretch, and nine in ten
run into the same few pads and tracks. For each way the distance to all copper
near it was measured anew, at places 0.02 mm apart. What said no is kept now, a
line in its copper and how near to that no such track may come, and the next
way is held against those first. Only a no comes from there, and only one the
full question gives too.

  1. 24,000 tracks among round, square, tilted and oval pads and tracks,
     tried in bundles from one point as the straightening does, at two widths
     and on two layers, nets of a class with a clearance of its own among them:
     each answer is that of a question that remembers nothing
  2. of the sweeps over pads and tracks a third and more is saved
  3. a track taken up and one laid between two questions: what said no before
     says it no longer, and the new one does

    python3 tests/test_what_said_no_last.py
"""
import copy
import math
import os
import random
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router'), TESTS_DIR]

import pcb_modification as PM                                    # noqa: E402
import single_ended_routing as SER                               # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb                # noqa: E402
from routing_config import GridRouteConfig                       # noqa: E402
from test_plane_tap_transaction import write_board               # noqa: E402

FAILS = []
CLEARANCE = 0.15


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def board(tmp, r):
    """20 x 20 mm with pads and tracks of nets A to F"""
    path = os.path.join(tmp, 'b.kicad_pcb')
    pads = [(f'P{n}', round(r.uniform(1, 19), 2), round(r.uniform(1, 19), 2), r.choice('ABCDEF'), r.choice(('F.Cu', 'B.Cu', 'th')),
             *((d, d) if r.random() < .3 else (r.choice((.3, .6, 1.2, 2.5)), r.choice((.3, .8, 1.5))))) for n in range(60) for d in (r.choice((.6, 1.6)),)]
    write_board(path, pads, [], [])
    pcb = parse_kicad_pcb(path)
    for p in (p for f in pcb.footprints.values() for p in f.pads):
        p.shape = r.choice(('rect', 'oval', 'roundrect', 'circle')) if p.size_x == p.size_y else r.choice(('rect', 'oval'))
        p.rect_rotation = r.choice((0.0, 0.0, 30.0, 45.0, -20.0))
    ids = {n.name: i for i, n in pcb.nets.items()}
    for _ in range(45):
        x, y, a, mm = r.uniform(1, 19), r.uniform(1, 19), r.randrange(8) * math.pi / 4, r.uniform(.5, 9)
        pcb.segments.append(Segment(x, y, x + mm * math.cos(a), y + mm * math.sin(a), r.choice((.15, .3, 1.0)), r.choice(('F.Cu', 'B.Cu')), ids[r.choice('ABCDEF')]))
    return pcb, ids


def ways(r, ids, bundles):
    """the tracks tried: in bundles of 40 from one point, of one net, width and layer"""
    for _ in range(bundles):
        x, y, net, w, layer = r.uniform(1, 19), r.uniform(1, 19), ids[r.choice('ABCDEF')], r.choice((.15, .3)), r.choice(('F.Cu', 'B.Cu'))
        for _k in range(40):
            a, mm = r.randrange(8) * math.pi / 4 + r.choice((0, 0, 0, .1)), r.choice((0.0, r.uniform(0, 1), r.uniform(0, 8)))
            yield x, y, x + mm * math.cos(a), y + mm * math.sin(a), layer, net, w


def main():
    r = random.Random(7)
    with tempfile.TemporaryDirectory() as tmp:
        pcb, ids = board(tmp, r)
    classes = {ids['B']: 0.3, ids['E']: 0.22}
    config = GridRouteConfig(clearance=CLEARANCE, track_width=.15, layers=['F.Cu', 'B.Cu'], net_clearances=classes)
    swept, real = [0], {n: getattr(SER, n) for n in ('_seg_foreign_pad_dist', '_seg_foreign_seg_dist')}

    def counted(fn):
        def f(*a, **k):
            swept[0] += 1
            return fn(*a, **k)
        return f

    def question(kept):
        """track_clears_fn's, that remembers KEPT of those that said no, with the sweeps it made counted"""
        def ask(*way):
            was, PM.SAID_NO_KEPT = PM.SAID_NO_KEPT, kept
            try:
                swept[0] = 0
                said = clears(*way)
                ask.swept += swept[0]
                return said
            finally:
                PM.SAID_NO_KEPT = was
        for n, fn in real.items():
            setattr(SER, n, counted(fn))
        try:
            clears, _base = PM.track_clears_fn(pcb, config, CLEARANCE, classes, 0.2)
        finally:
            for n, fn in real.items():
                setattr(SER, n, fn)
        ask.swept = 0
        return ask
    kept, plain = question(PM.SAID_NO_KEPT), question(0)
    said = [(w, kept(*w), plain(*w)) for w in ways(r, ids, 600)]
    other, yes = [s for s in said if s[1] != s[2]], sum(s[2] for s in said)
    check(f'1. {len(said)} tracks, {yes} may lie: the same answers', not other and 1000 < yes < len(said) - 10000, (yes, other[:2]))
    check('2. a third of the sweeps is saved', kept.swept < plain.swept * 2 / 3, (kept.swept, plain.swept))
    # 3. on one line over free ground a track of another net stands, is taken up, and stands elsewhere
    pcb.footprints.clear()
    pcb.pads_by_net.clear()
    across = lambda x: Segment(x, 5, x, 15, .3, 'F.Cu', ids['A'])                                  # noqa: E731
    kept, plain, got = question(PM.SAID_NO_KEPT), question(0), []
    for its in ([across(6)], [], [across(6)], [across(14)]):
        pcb.segments[:] = copy.copy(its)
        got += [(ask(4, 10, 8, 10, 'F.Cu', ids['C'], .15), ask(12, 10, 16, 10, 'F.Cu', ids['C'], .15)) for ask in (kept, plain, kept)]
    want = [(False, True)] * 3 + [(True, True)] * 3 + [(False, True)] * 3 + [(True, False)] * 3
    check('3. a track taken up says no no longer, and one laid says it at once', got == want, got)
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
