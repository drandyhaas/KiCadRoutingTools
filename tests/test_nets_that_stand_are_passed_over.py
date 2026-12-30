#!/usr/bin/env python3
"""The last look at a board's tracks goes round in laps, and a net on which a pass found nothing to do is not looked at again as long as it stands as it did
(pcb_modification.as_it_stands, `settled`).

Five passes look at a net's own copper alone before they do anything: the one that takes doubled tracks out, the one that leads ends to the middle of their pads,
the one for bits that join nothing, the one for tails, and the one that splits a track where another ends on it. Each keeps from lap to lap how a net stood that had
nothing for it.

1. doubled tracks: a net that stands as it did is passed over; one with a new track, or with one of its tracks changed where it lies, is not, nor one of which
   something was taken; and a caller that asks about a track it left out before is answered about it, though the net stands as it did;
2. ends led to a middle: a net whose ends are all there is passed over. One whose end found no way for another net's copper is asked again each time, and led as
   soon as that copper is gone, though the net itself stands as it did;
3. bits that join nothing: a net without any is passed over, and looked at once it has one;
4. tails: the same, and a net of which one was cut is looked at again; and one with a tail that stays, for a pad of the net is open still, is asked each time, for
   what its pour joins hangs on the copper of other nets too;
5. tracks to split: the same.

    python3 tests/test_nets_that_stand_are_passed_over.py
"""
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router'), os.path.join(ROOT, 'tests')]

import check_drc                                                 # noqa: E402
import geometry_utils as GU                                      # noqa: E402
import pcb_modification as PM                                    # noqa: E402
import pull_straight as PS                                       # noqa: E402
from kicad_parser import Segment                                 # noqa: E402
from test_ends_in_the_middle import W, read, write               # noqa: E402
from test_strict_collapse import _pad, _pcb, _seg                # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


class Counted:
    """FN of MODULE by the name NAME, its calls counted while the `with` lasts"""

    def __init__(self, module, name, of=lambda *a: True):
        self.module, self.name, self.of, self.n = module, name, of, 0

    def __enter__(self):
        self.real = getattr(self.module, self.name)

        def fn(*a, **k):
            self.n += bool(self.of(*a))
            return self.real(*a, **k)
        setattr(self.module, self.name, fn)
        return self

    def __exit__(self, *_):
        setattr(self.module, self.name, self.real)


def doubled():
    pads = [_pad('U1', 0, 0), _pad('U2', 10, 0)]
    a, b = _seg(0, 0, 5, 0), _seg(5, 0, 10, 0)
    pcb, settled = _pcb([a, b], [], pads), {}

    def ask(its=None):
        """(how many tracks went, how many nets were looked at)"""
        with Counted(PM, 'StrictRemovalModel') as looked:
            n, _ = PM.collapse_strict_redundant([{'new_segments': list(pcb.segments if its is None else its)}], pcb, {7}, keep_input_copper=True, settled=settled)
        return n, looked.n
    got = [ask(), ask()]
    check('1. nothing doubled: looked at once, then passed over', got == [(0, 1), (0, 0)], got)
    way = [_seg(0, 0, 5, 4), _seg(5, 4, 10, 0)]
    pcb.segments = [a, b, *way]
    got = [ask([]), ask([]), ask()]
    check('   a second way, and no track may go: passed over the next time; then, as the net stands, all may: the way goes', got == [(0, 1), (0, 0), (2, 1)], got)
    got = [ask(), ask()]
    check('   a net of which something went is looked at again', got == [(0, 1), (0, 0)], got)
    b.end_y = 0.05
    got = [ask(), ask()]
    check('   and so is one with a track changed where it lies', got == [(0, 1), (0, 0)], got)


def led(td):
    # A's end stands in its flat pad 0.45 mm beside the middle, and B's track runs so near to the pad that a track may not go on to the middle; C is where it belongs
    pads = [('A1', 10, 20, 'A', 'F.Cu', 1.2, 0.3), ('A2', 30, 20, 'A', 'F.Cu', 0.6, 0.6), ('C1', 10, 40, 'C', 'F.Cu', 0.6, 0.6), ('C2', 30, 40, 'C', 'F.Cu', 0.6, 0.6),
            ('B1', 5, 25, 'B', 'F.Cu', 0.6, 0.6)]
    path = write(os.path.join(td, 'led.kicad_pcb'), pads, [('A', 'F.Cu', 30, 20, 10.45, 20, W), ('B', 'F.Cu', 6, 20.29, 10.1, 20.29, W), ('C', 'F.Cu', 10, 40, 30, 40, W)])
    pcb = read(path)
    config, ids, settled = PS.rules_of(pcb, path), {n.name: i for i, n in pcb.nets.items()}, {}
    free = {id(s): s for s in pcb.segments}

    def ask():
        """({net: how many ends were led}, how often a pad of C was asked whether an end lies in it)"""
        with Counted(check_drc, 'point_depth_in_pad', lambda _x, _y, q: q.net_name == 'C') as looked:
            got = PS.to_middles(pcb, config, {ids['A'], ids['C']}, free, settled=settled)
        return {pcb.nets[i].name: n for i, n in got.items()}, looked.n > 0
    got = [ask(), ask()]
    check('2. no way for A, C in the middle: C is looked at once', got == [({}, True), ({}, False)], got)
    pcb.segments, pcb._foreign_seg_arr_cache = [s for s in pcb.segments if s.net_id != ids['B']], None
    got = ask()
    check("   B's track gone: A, that stands as it did, is led to the middle", got == ({'A': 1}, False), got)


def bits(td):
    pads = [('G1', 10, 20, 'G', 'F.Cu', 1.0, 1.0), ('G2', 30, 20, 'G', 'F.Cu', 1.0, 1.0)]
    path = write(os.path.join(td, 'bits.kicad_pcb'), pads, [('G', 'F.Cu', 10, 20, 30, 20, W)])
    pcb, settled = read(path), {}
    g = next(i for i, n in pcb.nets.items() if n.name == 'G')

    def ask():
        with Counted(PM, 'pieces_to_middles') as looked:
            n = PS.crumbs(pcb, {g}, {id(s): s for s in pcb.segments}, settled)
        return n, looked.n > 0
    got = [ask(), ask()]
    check('3. no bits: looked at once', got == [(0, True), (0, False)], got)
    pcb.segments = pcb.segments + [Segment(29.8, 20.3, 30.2, 20.3, W, 'F.Cu', g)]
    got = [ask(), ask(), ask()]
    check('   one more track, a bit in a pad: it goes, and then nothing is left to do', got == [(1, True), (0, True), (0, False)], got)


def tails(td):
    pads = [('T1', 10, 20, 'T', 'F.Cu', 1.0, 1.0), ('T2', 30, 20, 'T', 'F.Cu', 1.0, 1.0)]
    pcb, settled = read(write(os.path.join(td, 'tails.kicad_pcb'), pads, [('T', 'F.Cu', 10, 20, 30, 20, W)])), {}
    t = next(i for i, n in pcb.nets.items() if n.name == 'T')

    def ask(pcb=pcb):
        with Counted(GU, 'ByPlace') as looked:
            n = PS.cut_tails(pcb, {t}, {id(s): s for s in pcb.segments}, settled)
        return n > 0, looked.n > 0, len(pcb.segments)
    got = [ask(), ask()]
    check('4. no tail: looked at once', got == [(False, True, 1), (False, False, 1)], got)
    pcb.segments = pcb.segments + [Segment(20, 19, 20, 23, W, 'F.Cu', t)]
    got = [ask(), ask(), ask()]
    check('   a track that ends nowhere: it goes, and then nothing is left to do', got == [(True, True, 1), (False, True, 1), (False, False, 1)], got)
    more = read(write(os.path.join(td, 'open.kicad_pcb'), [*pads, ('T3', 50, 20, 'T', 'F.Cu', 1.0, 1.0)], [('T', 'F.Cu', 10, 20, 30, 20, W), ('T', 'F.Cu', 20, 20, 20, 25, W)]))
    settled.clear()
    got = [ask(more), ask(more)]
    check('   one that may lead to a pad still open stays, and is asked about each time', got == [(False, True, 2)] * 2, got)


def split():
    pcb, settled = _pcb([_seg(0, 0, 10, 0, w=0.325), _seg(10, 0, 12, 0, w=0.325)], [], [_pad('U1', 0, 0), _pad('U2', 12, 0)]), {}

    def ask():
        with Counted(PM, 'ByPlace') as looked:
            n = len(PM.split_kicad_dangling_hosts(pcb, {7}, settled=settled))
        return n, looked.n > 0, len(pcb.segments)
    got = [ask(), ask()]
    check('5. no track to split: looked at once', got == [(0, True, 2), (0, False, 2)], got)
    pcb.segments = pcb.segments + [_seg(5, 0, 5.1, 0.15, w=0.1), _seg(5.1, 0.15, 5.1, 5, w=0.1)]
    got = [ask(), ask(), ask()]
    check('   a short track from its middle line to its rim: it is split there, and then nothing is left to do', got == [(1, True, 5), (0, True, 5), (0, False, 5)], got)


def main():
    doubled()
    with tempfile.TemporaryDirectory() as td:
        led(td)
        bits(td)
        tails(td)
    split()
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
