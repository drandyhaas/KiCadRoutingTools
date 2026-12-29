#!/usr/bin/env python3
"""A piece of track whose two ends lie in the ring of one and the same via joins nothing (pcb_modification.prune_dead_end_segments).

  python3 tests/test_a_tip_in_its_own_via.py

A fan-out leads a line out of its pin to a via, and a tip of 0.4 mm on from there on the layer the lane is to take. The lane goes another way,
and the tip was read as anchored at both ends: it held the via, the via the line, and a board shipped with 8 mm of them on a crystal's net.

1. the tip from the via's middle to its rim is taken out, and one that lies within the ring from edge to edge;
2. not one that leads a track on: from its end at the rim another goes on to a pad, or from 0.014 mm beside it;
   nor one that leads a track, whose end lies in the ring, to the via's middle, where the last look draws it;
3. nor one that ends on a pad there, or in another via's ring;
4. WHOLE: route.py on a board with such an escape beside a route that joins the net: escape, via and tip are gone, the net is joined."""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from kicad_parser import parse_kicad_pcb  # noqa: E402
from pcb_modification import prune_dead_end_segments  # noqa: E402
from run_utils import evidence, tool  # noqa: E402
from synth import RoutingBoard, make_pad, make_seg, make_via  # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail != '' else ''))


def main():
    pad, via = make_pad(1, 0, 5), make_via(5, 5, size=0.8)
    line, tip = make_seg(0, 5, 5, 5), make_seg(5, 5, 5, 5.4, layer='B.Cu')
    gone = lambda segs, vias=(via,), pads=(pad,): [i for i, s in enumerate(segs) if any(s is r for r in prune_dead_end_segments(segs, vias=list(vias), pads=list(pads))[1])]  # noqa: E731
    check("1. a tip from the via's middle to its rim goes", gone([line, tip]) == [1], gone([line, tip]))
    across = make_seg(4.7, 5, 5.35, 5, layer='B.Cu')
    check('1. one across the ring goes', gone([line, across]) == [1], gone([line, across]))
    lane, far = make_seg(5, 5.4, 5, 9, layer='B.Cu'), make_pad(1, 5, 9, num='2', layers=('B.Cu',))
    check('2. one that leads a track on stays', gone([line, tip, lane], pads=(pad, far)) == [], gone([line, tip, lane], pads=(pad, far)))
    beside = make_seg(5.01, 5.41, 5, 9, layer='B.Cu')
    check('2. one that leads a track on a hair beside its end stays', gone([line, tip, beside], pads=(pad, far)) == [], gone([line, tip, beside], pads=(pad, far)))
    ends, lead = make_seg(5, 5.1, 5, 9, layer='B.Cu'), make_seg(5, 5, 5, 5.1, layer='B.Cu')
    check("2. one that leads a track to the via's middle stays", gone([line, ends, lead], pads=(pad, far)) == [], gone([line, ends, lead], pads=(pad, far)))
    near = make_pad(1, 5, 5.7, num='2', layers=('B.Cu',))
    check('3. one that ends on a pad stays', gone([line, tip], pads=(pad, near)) == [])
    check("3. one that ends in another via's ring stays", gone([line, tip], vias=(via, make_via(5, 5.7, size=0.8))) == [])

    b = RoutingBoard(40, 20)
    b.pad('U1', 5, 10, 'OSC')
    b.pad('Y1', 5, 4, 'OSC')
    b.pad('U2', 30, 4, 'S')
    b.pad('U3', 30, 16, 'S')
    b.seg(5, 10, 5, 4, 'OSC', w=0.2)
    b.seg(5, 10, 13, 10, 'OSC', w=0.2)
    b.seg(13, 10, 13, 10.25, 'OSC', w=0.2, layer='B.Cu')
    b.via(13, 10, 'OSC', size=0.5, drill=0.3)
    with tempfile.TemporaryDirectory(prefix='tip_') as td:
        src, dst = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'out.kicad_pcb')
        with open(src, 'w', encoding='utf-8') as f:
            f.write(b.text())
        r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), src, dst, '--nets', '*', '--layers', 'F.Cu', 'B.Cu'], capture_output=True, text=True, encoding='utf-8', errors='replace')
        if r.returncode:
            raise SystemExit('BROKEN TEST: route.py\n' + (r.stdout + r.stderr)[-900:])
        with contextlib.redirect_stdout(io.StringIO()):
            p = parse_kicad_pcb(evidence(dst))
        osc = next(i for i, n in p.nets.items() if n.name == 'OSC')
        left = [(s.layer, s.start_x, s.start_y, s.end_x, s.end_y) for s in p.segments if s.net_id == osc]
        check('4. the escape is gone, its via and its tip', not any(v.net_id == osc for v in p.vias) and all(max(s[1], s[3]) < 5.5 for s in left), f'{left} {[(v.x, v.y) for v in p.vias if v.net_id == osc]}')
        check('4. ...and the net is joined', any(abs(s[2] - s[4]) > 5 for s in left), left)
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
