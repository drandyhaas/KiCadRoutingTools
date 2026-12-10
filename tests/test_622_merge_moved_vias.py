#!/usr/bin/env python3
"""A via of the shared field's own copper that a bus MOVED -- ends_nudge giving a crowded end its room, the via's uuid
new -- stands on the merged board where that bus left it (awx/negotiated_buses.py: merge, field_vias,
field_via_moves).

  python3 tests/test_622_merge_moved_vias.py

The merge takes the field's own copper -- a plane's vias, a supply's: nets no bus routes -- off the first bus's board.
A bus that moved one of those vias laid its lanes beside the via's new place; read off another board, the via stood
across them, a violation between two buses' nets on the board handed on.

1. a field via a bus's board has no more, a via of its net within FIELD_NUDGE there: a move; one further off, or of
   another net, or a bus net's own via: none;
2. the merge: the moved via where the bus left it, the field's gone -- from a bus after the first;
3. ...the first bus's own move stands as its board has it, and a later bus's move of the same via is said, not made;
4. ...no field given: the merge as before.
"""
import contextlib
import gzip
import io
import json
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
    json.dump({'dest': dest, 'routed': routed, 'refused': {}}, open(path, 'w'))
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
        nb.merge(out, boards, log=said.append, field=field)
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

shutil.rmtree(work, ignore_errors=True)
print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
if BAD:
    print('FAILED: ' + str(len(BAD)))
    sys.exit(1)
