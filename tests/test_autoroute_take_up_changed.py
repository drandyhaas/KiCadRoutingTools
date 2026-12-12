#!/usr/bin/env python3
"""autoroute.take_up_laid: the take-up returns the named nets to the copper they came with -- what the step CHANGED of
it is put back, not only what the step ADDED taken out.

A step that cannot finish a net may change the copper the net came with in place: route_diff's fallback layer swap
moves a pair's escape stub to another layer (the track keeps its uuid) and adds a via in the pad to reach it, and
leaves both when no swap routes the pair. Taking up only the copper whose uuid the step's input lacked removed the
via and kept the moved stub, which then stood on a layer its pad does not have: cut off the pad, the pad bare inside
its array, and the route step's plan searched the whole board for a way in, every round. Checks, on boards written
here (the step's input, and its output: one named net with a track moved to the other layer and moved and widened,
a via added, a track it did not touch; a net not named with a track moved and a via added; a second named net with
a change and an addition on each side of a box):

1. the via the step added is gone, and the track it changed is back on its input layer, at its input coordinates
   and width;
2. the named net's copper the step did not touch is as it was, and a net not named keeps what the step did to it;
3. WITHIN limits the put-back as it limits the removal: inside the box the change is put back and the addition taken
   out, outside it both stay as the step left them;
4. the decision counts the tracks put back with the tracks taken out.

    python3 tests/test_autoroute_take_up_changed.py
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute as AP                                        # noqa: E402
from kicad_parser import parse_kicad_pcb                      # noqa: E402
from run_utils import evidence                                # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def seg(x1, y1, x2, y2, net, u, layer='F.Cu', width=0.15):
    return (f'\t(segment\n\t\t(start {x1} {y1})\n\t\t(end {x2} {y2})\n\t\t(width {width})\n\t\t(layer "{layer}")\n'
            f'\t\t(net "{net}")\n\t\t(uuid "{u}")\n\t)\n')


def via(x, y, net, u):
    return (f'\t(via\n\t\t(at {x} {y})\n\t\t(size 0.45)\n\t\t(drill 0.2)\n\t\t(layers "F.Cu" "B.Cu")\n'
            f'\t\t(net "{net}")\n\t\t(uuid "{u}")\n\t)\n')


def board(items):
    pads = ''.join(f'\t\t(pad "{i}" smd rect (at 0 {i * 2}) (size 1 0.6) (layers "F.Cu") (net "{n}"))\n'
                   for i, n in enumerate(('A', 'B', 'C'), 1))
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test")\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(2 "B.Cu" signal)\n\t\t(25 "Edge.Cuts" user)\n\t)\n'
            '\t(net 0 "")\n\t(net 1 "A")\n\t(net 2 "B")\n\t(net 3 "C")\n'
            '\t(gr_rect\n\t\t(start 0 0)\n\t\t(end 60 40)\n\t\t(stroke\n\t\t\t(width 0.1)\n\t\t)\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n'
            '\t(footprint "t:u"\n\t\t(layer "F.Cu")\n\t\t(at 5 5)\n'
            '\t\t(property "Reference" "U1"\n\t\t\t(at 0 0)\n\t\t\t(layer "F.SilkS")\n\t\t)\n' + pads + '\t)\n'
            + ''.join(items) + ')\n')


class Ch:
    def __init__(self, work):
        self.work, self.n, self.said = work, 3, []

    def end_step(self):
        pass

    def decide(self, tag, kept, why, **kw):
        self.said.append((tag, kept, why, kw))


def copper(path):
    """{uuid: (kind, where)} of every track and via of the board at PATH"""
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        p = parse_kicad_pcb(path)
    name = {i: n.name for i, n in p.nets.items()}
    out = {}
    for s in p.segments:
        out[s.uuid] = ('track', name[s.net_id], round(s.start_x, 6), round(s.start_y, 6), round(s.end_x, 6),
                       round(s.end_y, 6), s.layer, round(s.width, 6))
    for v in p.vias:
        out[v.uuid] = ('via', name[v.net_id], round(v.x, 6), round(v.y, 6), round(v.size, 6), round(v.drill, 6),
                       tuple(v.layers))
    return out


def main():
    # THE STEP'S INPUT. A: an escape stub (a0) and a track (a4) the step leaves alone. C (not named): a stub. B: a stub
    # inside the box and one outside it.
    came = [seg(5, 7, 6, 7, 'A', 'a0'), seg(6, 7, 6, 12, 'A', 'a4'),
            seg(5, 11, 8, 11, 'C', 'c0'),
            seg(30, 20, 31, 20, 'B', 'b0'), seg(50, 30, 51, 30, 'B', 'b5')]
    # THE STEP'S OUTPUT: each stub moved to the other layer in place (same uuid) -- A's also lengthened and widened
    # -- and a via added in the pad to reach it; A's track a4 as it was.
    left = [seg(5, 7, 6.5, 7, 'A', 'a0', layer='B.Cu', width=0.2), seg(6, 7, 6, 12, 'A', 'a4'), via(5, 7, 'A', 'a2'),
            seg(5, 11, 8, 11, 'C', 'c0', layer='B.Cu'), via(5, 11, 'C', 'c2'),
            seg(30, 20, 31, 20, 'B', 'b0', layer='B.Cu'), via(30, 20, 'B', 'b2'),
            seg(50, 30, 51, 30, 'B', 'b5', layer='B.Cu'), via(50, 30, 'B', 'b6')]
    with tempfile.TemporaryDirectory() as td:
        before, after = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'step.kicad_pcb')
        with open(before, 'w', encoding='utf-8') as fh:
            fh.write(board(came))
        with open(after, 'w', encoding='utf-8') as fh:
            fh.write(board(left))
        with open(after[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as fh:
            fh.write('{}')
        evidence(before, "the step's input board")
        evidence(after, "the step's output board")
        was, now0 = copper(before), copper(after)
        expect(now0['a0'][6] == 'B.Cu' and 'a2' in now0 and was['a0'][6] == 'F.Cu',
               "the boards as written: A's stub moved to B.Cu by the step, a via added")

        # 1, 2, 4: net A named, no box
        ch = Ch(td)
        with contextlib.redirect_stdout(io.StringIO()):
            out = AP.take_up_laid(ch, before, after, ['A'], 'uncoupled', 'pairs')
        evidence(out, "the take-up's board")
        got = copper(out)
        expect(out != after, f"a new board ({os.path.basename(out)})")
        expect('a2' not in got, "the via the step added is gone")
        expect(got.get('a0') == was['a0'],
               f"the track the step changed is back on its input layer, coordinates and width "
               f"({got.get('a0')} vs {was['a0']})")
        expect(got.get('a4') == was['a4'], "the named net's copper the step did not touch is as it was")
        expect(got.get('c0') == now0['c0'] and got.get('c2') == now0['c2'],
               "a net not named keeps what the step did to it (its move and its via)")
        expect({k: got.get(k) for k in now0 if k.startswith('b')} == {k: v for k, v in now0.items()
                                                                     if k.startswith('b')},
               "another net not named here keeps the step's copper too")
        expect(ch.said and ch.said[0][3].get('nets') == ['A'] and '1 track(s), 1 via(s)' in ch.said[0][2],
               f"the decision counts the track put back and the via taken out ({ch.said and ch.said[0][2]})")

        # 3: net B named, with a box round its first stub only
        ch3 = Ch(td)
        with contextlib.redirect_stdout(io.StringIO()):
            out3 = AP.take_up_laid(ch3, before, after, ['B'], 'uncoupled_box', 'pairs', within=(25, 15, 35, 25))
        evidence(out3, "the boxed take-up's board")
        got3 = copper(out3)
        expect('b2' not in got3 and got3.get('b0') == was['b0'],
               "inside the box: the via taken out, the changed track put back as the input had it")
        expect(got3.get('b6') == now0['b6'] and got3.get('b5') == now0['b5'],
               f"outside the box: the via and the changed track stay as the step left them ({got3.get('b5')})")
        expect(got3.get('a0') == now0['a0'] and got3.get('a2') == now0['a2'],
               "a net not named in the boxed take-up keeps what the step did to it")
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: the take-up returns the named nets to the copper they came with, changed copper put back")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
