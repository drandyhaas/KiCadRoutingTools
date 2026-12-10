#!/usr/bin/env python3
"""The group's field ties taken out again: what the take-out leaves of a piece joined to nothing goes with it
(awx/group_ends.take_out_ties, as route_bus._tie_gate does for the ties laid after the lanes).

  python3 tests/test_622_group_tie_takeout.py

The field's ties that wall a pad in or leave a net no way are taken out by the span between pads; of a stub to a test
point that took only the run from the lane and left a via and two runs standing on the pad, joined to nothing. On a
synthetic 3-layer board (test points and parts of tests/test_622_tie_takeout_remnants.py), the untied field carries a
lane of net 1 from U1's pad; the ties are a stub from the lane's end to TP1's pad -- a run, a run on, a via, a run to
the pad -- and another net's tie between R1's pads:

1. taking out the stub's run from the lane takes the rest of the stub (its run on, its via, its run to the pad) out
   with it: none of it is in the ties returned, nor on the field written;
2. the other net's tie, which the take-out did not touch, stands -- in the ties returned and on the field;
3. the witness: with nothing taken out every tie stands.
"""
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import group_ends as ge  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from synth import board_text, footprint_text  # noqa: E402

fails = []


def check(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


LAYERS = ('\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(4 "In1.Cu" signal)\n\t\t(2 "B.Cu" signal)\n'
          '\t\t(25 "Edge.Cuts" user)\n\t)\n')
FPS = (footprint_text('TP1', 10, 10, pad_net=1) + footprint_text('U1', 20, 10, pad_net=1)
       + footprint_text('R1', 30, 10, pads=2, pad_net=2))
NAMES = {1: 'N1', 2: 'N2'}


def T(x1, y1, x2, y2, net, layer='F.Cu'):
    return {'start': (x1, y1), 'end': (x2, y2), 'width': 0.2, 'layer': layer, 'net_id': net}


def V(x, y, net):
    return {'x': x, 'y': y, 'size': 0.45, 'drill': 0.2, 'layers': ['F.Cu', 'B.Cu'], 'net_id': net}


def seg(o, k):
    return (f'\t(segment\n\t\t(start {o["start"][0]} {o["start"][1]})\n\t\t(end {o["end"][0]} {o["end"][1]})\n'
            f'\t\t(width {o["width"]})\n\t\t(layer "{o["layer"]}")\n\t\t(net {o["net_id"]})\n\t\t(uuid "l{k}")\n\t)\n')


def board(path, copper=''):
    text = board_text(FPS + copper, nets=(0, 1, 2)).replace('\t(generator "synth")\n',
                                                            '\t(generator "synth")\n' + LAYERS, 1)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)


def on_board(path):
    pcb = parse_kicad_pcb(path)
    return ({(round(s.start_x, 3), round(s.start_y, 3), round(s.end_x, 3), round(s.end_y, 3)) for s in pcb.segments},
            {(round(v.x, 3), round(v.y, 3)) for v in pcb.vias})


def key(t):
    return (t['start'][0], t['start'][1], t['end'][0], t['end'][1])


td = tempfile.mkdtemp(prefix='group_takeout.')
try:
    lane = [T(20.5, 10, 20.5, 12, 1), T(20.5, 12, 16, 12, 1)]
    untied = os.path.join(td, 'field.kicad_pcb.untied')
    board(untied, ''.join(seg(o, k) for k, o in enumerate(lane)))
    a, b = T(16, 12, 13, 12, 1), T(13, 12, 11.0, 11.0, 1)
    via, c = V(10.9, 10.85, 1), T(10.9, 10.85, 10.5, 10, 1)
    other = T(30.5, 10, 31.5, 10, 2)
    ties = {'tracks': [a, b, c, other], 'vs': [via]}
    field = os.path.join(td, 'field.kicad_pcb')
    shutil.copy(untied, field)
    said = []
    got = ge.take_out_ties(field, untied, ties, {0}, set(), NAMES, log=said.append)
    segs, vias = on_board(field)
    check([key(t) for t in got['tracks']] == [key(other)] and got['vs'] == [],
          f'1. the run from the lane taken out takes the rest of the stub with it: ties left {len(got["tracks"])} '
          f'track(s), {len(got["vs"])} via(s); said: {said}')
    check(not any(k_ in segs for k_ in map(key, (a, b, c))) and (10.9, 10.85) not in vias,
          '1. ...and none of the stub is on the field written')
    check(key(other) in segs, '2. the other net\'s tie stands on the field')
    shutil.copy(untied, field)
    got = ge.take_out_ties(field, untied, ties, set(), set(), NAMES, log=said.append)
    check(len(got['tracks']) == 4 and len(got['vs']) == 1, '3. the witness: with nothing taken out every tie stands')
finally:
    shutil.rmtree(td, ignore_errors=True)
print('group tie take-out: ' + ('FAIL' if fails else 'PASS'))
sys.exit(1 if fails else 0)
