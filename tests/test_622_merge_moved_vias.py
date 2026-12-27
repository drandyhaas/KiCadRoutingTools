#!/usr/bin/env python3
"""A via of the shared field's own copper that a bus MOVED -- ends_nudge giving a crowded end its room, the via's uuid
new -- stands on the merged board where that bus left it (awx/negotiated_buses.py: merge, field_vias,
field_via_moves) -- and clear of the lanes the other buses laid there meanwhile (stand_clear).

  python3 tests/test_622_merge_moved_vias.py

The merge takes the field's own copper -- a plane's vias, a supply's: nets no bus routes -- off the first bus's board.
A bus that moved one of those vias laid its lanes beside the via's new place; read off another board, the via stood
across them, a violation between two buses' nets on the board handed on.

1. a field via a bus's board has no more, a via of its net within FIELD_NUDGE there: a move; one further off, or of
   another net, or a bus net's own via: none;
2. the merge: the moved via where the bus left it, the field's gone -- from a bus after the first;
3. ...the first bus's own move stands as its board has it, and a later bus's move of the same via is said, not made;
4. ...no field given: the merge as before; and the tracks that ended at the via go with it: the field's off, the bus's on;
5. a via of no bus's net that stands in a bus's lane on the merged board is moved clear by what it lacks; between two
   lanes that leave it no place, or locked, it stays and the board is as it was; a bus's own via is never moved.
"""
import contextlib
import gzip
import io
import json
import math
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
FIX = os.path.join(ROOT, 'tests', 'fixtures', 'bus_boards', 'h3.kicad_pcb.gz')
if not os.path.isfile(FIX):
    raise SystemExit(f'BROKEN TEST: no fixture {FIX}')

import negotiated_buses as nb  # noqa: E402
from geometry_utils import point_to_segment_distance  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def parse(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


work = tempfile.mkdtemp()
BASE = os.path.join(work, 'base.kicad_pcb')
with gzip.open(FIX, 'rb') as fi, open(BASE, 'wb') as fo:
    shutil.copyfileobj(fi, fo)
PCB = parse(BASE)
names = {n.name for n in PCB.nets.values() if n.name}
check('(the fixture has a GND net and a free spot for the via)', 'GND' in names)
X, Y = 100.0, 100.0                   # (off every part of the fixture: the via is the field's, the lane a bus's)
BUSNET = sorted(n for n in names if n != 'GND')[0]


def via(x, y, net, u):
    return (f'\t(via\n\t\t(at {x} {y})\n\t\t(size 0.25)\n\t\t(drill 0.15)\n\t\t(layers "F.Cu" "B.Cu")\n'
            f'\t\t(net "{net}")\n\t\t(uuid "{u}")\n\t)\n')


def seg(x0, y0, x1, y1, net, u):
    return (f'\t(segment\n\t\t(start {x0} {y0})\n\t\t(end {x1} {y1})\n\t\t(width 0.1)\n\t\t(layer "In1.Cu")\n'
            f'\t\t(net "{net}")\n\t\t(uuid "{u}")\n\t)\n')


def board(name, *items):
    txt = open(BASE, encoding='utf-8').read()
    end = txt.rstrip().rfind(')')
    path = os.path.join(work, name)
    open(path, 'w', encoding='utf-8').write(txt[:end] + ''.join(items) + txt[end:])
    return path


def summary(name, dest, routed):
    path = os.path.join(work, name)
    json.dump({'src': 'S', 'dest': dest, 'routed': routed, 'refused': {}}, open(path, 'w'))
    return path


A = '00000000-0000-0000-0000-00000000000a'      # (the field's via)
B = '00000000-0000-0000-0000-00000000000b'      # (the bus's, moved)
C = '00000000-0000-0000-0000-00000000000c'      # (another bus's move of it)
FIELD = board('field.kicad_pcb', via(X, Y, 'GND', A))
MOVER = board('mover.kicad_pcb', via(X + 0.053, Y + 0.053, 'GND', B),
              seg(X - 2, Y, X + 2, Y, BUSNET, '00000000-0000-0000-0000-0000000000e1'))
OTHER = board('other.kicad_pcb', via(X, Y, 'GND', A))
FAR = board('far.kicad_pcb', via(X + 0.9, Y, 'GND', B))
WRONGNET = board('wrongnet.kicad_pcb', via(X + 0.05, Y, BUSNET, B))

# 1. the moves
fv = nb.field_vias(parse(FIELD), {BUSNET})
mv = nb.field_via_moves(fv, parse(MOVER), open(MOVER).read())
check('1. a field via a bus moved: found, with its new block and net',
      len(mv) == 1 and mv[0][0] == A and f'(uuid "{B}")' in mv[0][1] and mv[0][2] == 'GND', mv)
check('1. ...one kept where it was: no move', nb.field_via_moves(fv, parse(OTHER), open(OTHER).read()) == [])
check('1. ...one gone with a via of its net further off than FIELD_NUDGE: no move',
      nb.field_via_moves(fv, parse(FAR), open(FAR).read()) == [])
check('1. ...one gone with another net\'s via beside it: no move',
      nb.field_via_moves(fv, parse(WRONGNET), open(WRONGNET).read()) == [])
check('1. a bus net\'s own via is not the field\'s', not nb.field_vias(parse(board('busvia.kicad_pcb', via(X, Y, BUSNET, A))),
                                                                     {BUSNET})[0])


def merged(boards, field):
    out = os.path.join(work, 'out.kicad_pcb')
    said = []
    with contextlib.redirect_stdout(io.StringIO()):
        nb.merge(out, boards, 'S', log=said.append, field=field)
    return open(out, encoding='utf-8').read(), said


# 2. moved by a bus after the first
txt, said = merged([(OTHER, summary('o.json', 'O', [])), (MOVER, summary('m.json', 'M', [BUSNET]))], FIELD)
check('2. the moved via where the bus left it, the field\'s gone', f'(uuid "{B}")' in txt and f'(uuid "{A}")' not in txt
      and any('where the bus that moved them left them: GND (M)' in s_ for s_ in said), said)

# 3. moved by the first bus; and by two
txt, said = merged([(MOVER, summary('m.json', 'M', [BUSNET])), (OTHER, summary('o.json', 'O', []))], FIELD)
check('3. the first bus\'s own move stands', f'(uuid "{B}")' in txt and f'(uuid "{A}")' not in txt)
MOVER2 = board('mover2.kicad_pcb', via(X - 0.05, Y, 'GND', C))
txt, said = merged([(MOVER, summary('m.json', 'M', [BUSNET])), (MOVER2, summary('m2.json', 'M2', []))], FIELD)
check('3. ...a later bus\'s move of the same via said, not made', f'(uuid "{B}")' in txt and f'(uuid "{C}")' not in txt
      and any('the first move stands' in s_ for s_ in said), said)

# 4. no field
txt, said = merged([(OTHER, summary('o.json', 'O', [])), (MOVER, summary('m.json', 'M', [BUSNET]))], None)
check('4. no field: the merge as before (the first board\'s via)', f'(uuid "{A}")' in txt and f'(uuid "{B}")' not in txt)

# ...and its tracks with it
T = [f'00000000-0000-0000-0000-0000000000f{k}' for k in range(5)]
FIELD_T = board('field_t.kicad_pcb', via(X, Y, 'GND', A), seg(X - 1, Y - 1, X, Y, 'GND', T[0]), seg(X - 1, Y - 1, X - 2, Y - 1, 'GND', T[1]))
MOVER_T = board('mover_t.kicad_pcb', via(X + 0.4, Y, 'GND', B), seg(X - 1, Y - 1, X, Y, 'GND', T[2]).replace(f'(end {X} {Y})', f'(end {X - 0.6} {Y - 1})'),
                seg(X - 0.6, Y - 1, X + 0.4, Y, 'GND', T[3]), seg(X - 1, Y - 1, X - 2, Y - 1, 'GND', T[1]), seg(X - 2, Y, X + 2, Y, BUSNET, T[4]))
OTHER_T = board('other_t.kicad_pcb', via(X, Y, 'GND', A), seg(X - 1, Y - 1, X, Y, 'GND', T[0]), seg(X - 1, Y - 1, X - 2, Y - 1, 'GND', T[1]))
txt, said = merged([(OTHER_T, summary('o.json', 'O', [])), (MOVER_T, summary('m.json', 'M', [BUSNET.rsplit('/', 1)[-1]]))], FIELD_T)
check('4. its tracks go with it: the field\'s that ended at it off, the bus\'s to its new place on, the others as they were',
      [f'(uuid "{u}")' in txt for u in T] == [False, True, True, True, True] and txt.count('(uuid "' + T[1]) == 1, [f'(uuid "{u}")' in txt for u in T])
txt, said = merged([(MOVER_T, summary('m.json', 'M', [BUSNET])), (OTHER_T, summary('o.json', 'O', []))], FIELD_T)
check('4. ...moved by the first bus: as its board has them', [f'(uuid "{u}")' in txt for u in T] == [False, True, True, True, True])

# 5. a lane of another bus beside it
def free_spot(room=2.6):
    """a place on the fixture's board with nothing within `room` mm of it"""
    x0, y0, x1, y1 = PCB.board_info.board_bounds
    pads = [(p_.global_x, p_.global_y, max(p_.size_x, p_.size_y) / 2) for f_ in PCB.footprints.values() for p_ in f_.pads]
    pads += [(v_.x, v_.y, v_.size / 2) for v_ in PCB.vias]
    segs = [(s_.start_x, s_.start_y, s_.end_x, s_.end_y) for s_ in PCB.segments]
    for i in range(1, int((x1 - x0) * 2)):
        for j in range(1, int((y1 - y0) * 2)):
            x, y = x0 + i / 2, y0 + j / 2
            if min(x - x0, x1 - x, y - y0, y1 - y) > room and all(math.hypot(x - a, y - b) - r > room for a, b, r in pads) \
                    and all(point_to_segment_distance(x, y, *g) > room for g in segs):
                return x, y
    return None


SPOT = free_spot()
check('(the fixture has a free spot on its board)', SPOT is not None)
X, Y = SPOT or (X, Y)
CLR = 0.1
SHORT = BUSNET.rsplit('/', 1)[-1]
beside = 0.125 + 0.05 + CLR                     # (via and lane edge to edge at the rule)


def cleared(name, *items, net='GND', bus1=None):
    path = board(name, *items)
    cj = path[:-len('.kicad_pcb')] + '.conflicts.json'
    json.dump([{'type': 'via-segment', 'net1': net, 'bus1': bus1, 'net2': SHORT, 'bus2': 'M', 'layer': 'F.Cu',
                'at': [X, Y]}], open(cj, 'w'))
    json.dump({'graded_at': {'clearance': CLR, 'hole_to_hole_clearance': 0.2, 'board_edge_clearance': 0.0}},
              open(cj[:-len('.json')] + '.drc.json', 'w'))
    was, said_ = open(path, encoding='utf-8').read(), []
    n = nb.stand_clear(path, cj, log=said_.append)
    now = open(path, encoding='utf-8').read()
    v = [v_ for v_ in parse(path).vias if v_.uuid == A]
    return n, v, now == was, said_


def lane(dy, u):
    return seg(X - 2, Y + dy, X + 2, Y + dy, BUSNET, f'00000000-0000-0000-0000-0000000000e{u}').replace('In1.Cu', 'F.Cu')


n, v, same, said = cleared('near.kicad_pcb', via(X, Y, 'GND', A), lane(beside - 0.03, 1))
gap = Y + beside - 0.03 - v[0].y - 0.125 - 0.05 if v else None
check('5. a supply\'s via 0.03 mm inside a lane\'s rule: moved clear, by little more than that',
      n == 1 and len(v) == 1 and gap >= CLR - 1e-6 and abs(v[0].y - Y) < 0.05 and abs(v[0].x - X) < 0.05, (n, gap))
check('5. ...and said', any('moved clear' in s_ and 'GND via' in s_ for s_ in said), said)
n, v, same, said = cleared('between.kicad_pcb', via(X, Y, 'GND', A), lane(beside - 0.03, 1), lane(-beside + 0.02, 2))
check('5. between two lanes that leave it no place: it stays, the board as it was', n == 0 and same, (n, said))
n, v, same, said = cleared('locked.kicad_pcb', via(X, Y, 'GND', A).replace('\t\t(net ', '\t\t(locked yes)\n\t\t(net '),
                           lane(beside - 0.03, 1))
check('5. a locked one stays', n == 0 and same, (n, said))
n, v, same, said = cleared('own.kicad_pcb', via(X, Y, 'GND', A), lane(beside - 0.03, 1), bus1='O')
check('5. a via of another bus\'s net is not this step\'s to move', n == 0 and same, (n, said))

shutil.rmtree(work, ignore_errors=True)
print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
if BAD:
    print('FAILED: ' + str(len(BAD)))
    sys.exit(1)
