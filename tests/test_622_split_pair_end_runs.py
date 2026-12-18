#!/usr/bin/env python3
"""A pair's end whose two legs stand on two layers keeps every ban and every separation of its runs
(awx/whole_solve.py: as_laid; awx/relayer.py: clashes, what it filters).

  python3 tests/test_622_split_pair_end_runs.py

A via end's run may be moved onto another layer by the relayer, so the lanes' solve is told which layers each run would
stand beside copper on (the bans) and which two runs come within the rule of each other (the separations: those two
ends on different layers). What stands as the fanout laid it is left out -- never the layer a run is laid on, nor two
runs laid on one layer. A pair's end was read by its first leg's layer alone: with its second leg on another layer,
stacked over a single lane's run on the first leg's layer, the pair and the single read as "two laid on one layer", the
separation was dropped, and the solve was free to take the single's layer for the pair's end -- the relayer then moved
the second leg's run onto the single's. Such an end is laid on neither layer, and keeps all of them:

1. what stands is still left out: a run's own layer is never banned, two single lanes laid on one layer are not held
   apart, a pair whole on one layer beside a single on it is not;
2. two runs laid on two layers are held apart, as ever;
3. a pair's end on two layers beside a single on its first leg's layer: held apart -- and beside one on its second
   leg's; its bans on both its legs' layers kept;
4. the geometry, read by the relayer: a pair's second leg stacked over a single's run on the first leg's layer is a
   separation it gives, and one the filter keeps;
5. the solve filters by it, reading a pair's second leg's layer beside its first's.
"""
import os
import sys
import types

try:
    from ortools.sat.python import cp_model  # noqa: F401  (whole_solve imports it)
except Exception as exc:  # pragma: no cover
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
os.environ.pop('AWX_RULES', None)

import whole_solve  # noqa: E402
import relayer  # noqa: E402
from kicad_parser import Segment  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


if not hasattr(whole_solve, 'as_laid'):
    check('a pair\'s end on two layers keeps its runs\' bans and separations (whole_solve.as_laid)', False,
          'no such rule: a pair\'s end is read by its first leg\'s layer alone')
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
    sys.exit(1)

A, B, C = 'L1', 'L2', 'L3'          # (three routing layers, by no name of a board's)
# (the ends: two singles S and T, a pair P whole on one layer, a pair Q whose legs stand on two)
ON = {('S', 1): A, ('T', 1): A, ('U', 1): B, ('P', 1): A, ('Q', 1): A, ('V', 1): B}
SECOND = {('P', 1): A, ('Q', 1): B}         # (a pair's second leg's layer)
on = ON.get
whole = lambda k: k not in SECOND or SECOND[k] == ON[k]     # noqa: E731


def laid(ban, sep):
    b_, s_ = whole_solve.as_laid(ban, sep, on, whole)
    return b_, [tuple(sorted(p_)) for p_ in s_]


# 1. what stands is left out
ban, sep = laid({('S', 1): {A, C}, ('T', 1): {A}, ('P', 1): {A, B}}, [(('S', 1), ('T', 1)), (('P', 1), ('S', 1))])
check('1. a run\'s own layer is never banned; one banned on its own layer alone has no ban',
      ban == {('S', 1): {C}, ('P', 1): {B}}, ban)
check('1. ...two singles laid on one layer, and a pair whole on a layer beside a single on it: not held apart', sep == [], sep)

# 2. two layers
_ban, sep = laid({}, [(('S', 1), ('U', 1))])
check('2. two runs laid on two layers: held apart', sep == [(('S', 1), ('U', 1))], sep)

# 3. a pair's end on two layers
_ban, sep = laid({}, [(('Q', 1), ('S', 1)), (('Q', 1), ('V', 1))])
check('3. a pair\'s end on two layers beside a single on its first leg\'s layer: held apart', (('Q', 1), ('S', 1)) in sep, sep)
check('3. ...and beside one on its second leg\'s', (('Q', 1), ('V', 1)) in sep, sep)
ban, _sep = laid({('Q', 1): {A, B, C}}, [])
check('3. ...its bans on both its legs\' layers kept: it is laid on neither', ban == {('Q', 1): {A, B, C}}, ban)

# 4. the geometry: the pair's first leg on L1 along y = 0, its second on L2 along y = 0.4 -- stacked over a single's run
# on L1 along y = 0.4 (the single a full pitch from the pair's first leg, as a fanout lays two tracks on one layer)
seg = lambda y, L, n: Segment(start_x=0.0, start_y=y, end_x=2.0, end_y=y, width=0.1, layer=L, net_id=n)  # noqa: E731
runs = {('Q', 1): ({1, 2}, [seg(0.0, A, 1), seg(0.4, B, 2)]), ('S', 1): ({3}, [seg(0.4, A, 3)])}
board = types.SimpleNamespace(segments=[s_ for _n, ss in runs.values() for s_ in ss], vias=[], footprints={})
_b, sep_geo = relayer.clashes(board, runs, [A, B, C], 0.1)
check('4. the pair\'s second leg stacked over the single\'s run: a separation the relayer gives',
      [tuple(sorted(p_)) for p_ in sep_geo] == [(('Q', 1), ('S', 1))], sep_geo)
_ban, sep = laid({}, sep_geo)
check('4. ...and the filter keeps, where the first leg\'s layer alone read the two as laid on one',
      sep == [(('Q', 1), ('S', 1))] and on(('Q', 1)) == on(('S', 1)), sep)

# 5. the solve filters by it
SRC = open(os.path.join(ROOT, 'awx', 'whole_solve.py')).read()
check('5. the solve filters its via ends\' bans and separations by it, a pair\'s second leg\'s layer read beside its first\'s',
      'VBAN, VSEP = as_laid(VBAN, VSEP, on_, lambda key: key[0] not in prs or ctx.pair_layers[key[0]][key[1]] == on_(key))'
      in SRC)

print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
sys.exit(1 if BAD else 0)
