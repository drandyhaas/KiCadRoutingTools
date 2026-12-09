#!/usr/bin/env python3
"""A lane that goes on to the destination's near face keeps inside each ring's start from the handoff line on
(awx/corridor.py: inside_rings; awx/whole_geo.py's `ringside` rows).

  python3 tests/test_622_inside_rings.py

The frame geometry lays a lane that goes round the destination in two pieces: its trunk to its ring's handoff, its ring
after it. From the handoff on it is in its ring's columns, and a lane still in the trunk's columns, on its way to the
near face, shares the board with it there with no row between the two. A ring's lanes are held to their ring's side of
its start at the handoff; the lanes of the near face were held to nothing. One that came in aslant from a side face of
the source was still on the ring's side of the start at the handoff line; a ring lane that had crossed it on another
layer took its layer a millimetre into the ring -- on the wrong side of it -- and the two were laid across each other
on that layer, a finding no round of the loop takes out.

inside_rings gives the rows: [(column, sign, offset)], each `sign * o <= sign * offset`.

1. from the handoff's column to the column before its end, against both rings' starts;
2. a lane that leaves its tooth after the handoff: from the column after its tooth's;
3. a lane that ends before the handoff: no row;
4. a lane whose own end stands beyond a ring's start: no row against that ring, the other ring's kept;
5. a lane with no end fixed in the trunk (a ring lane's trunk): no row;
6. the rows hold a lane that ends inside both starts to the span between them, and nothing else;
7. the geometry reads inside_rings for the lanes of no ring, the rows priced as a ring lane's own side of its start.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import corridor  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


# (two rings from one handoff line, column 245 of a trunk in columns of 0.1: the south ring's lanes stand at offsets
# above 6.358, the north ring's below -6.518)
RINGS = {'S': (1.0, 6.358, 245), 'N': (-1.0, -6.518, 245)}

rows = corridor.inside_rings(165, 263, 4.535, RINGS)
ks = sorted({k for k, _s, _o in rows})
check('1. from the handoff\'s column to the column before the end', ks == list(range(245, 263)), (ks[:1], ks[-1:]))
check('1. ...a row against each ring\'s start at every one of them',
      sorted(rows) == sorted([(k, 1.0, 6.358) for k in range(245, 263)] + [(k, -1.0, -6.518) for k in range(245, 263)]))

rows = corridor.inside_rings(250, 263, 4.535, RINGS)
check('2. a tooth after the handoff: from the column after it', sorted({k for k, _s, _o in rows}) == list(range(251, 263)))

check('3. an end before the handoff: no row', corridor.inside_rings(165, 240, 1.0, RINGS) == [])
check('3. ...an end at the handoff\'s column: none either', corridor.inside_rings(165, 245, 1.0, RINGS) == [])

rows = corridor.inside_rings(165, 263, 7.2, RINGS)
check('4. an end beyond the south ring\'s start: no row against it', all(s < 0 for _k, s, _o in rows), rows[:2])
check('4. ...the north ring\'s kept', sorted(rows) == [(k, -1.0, -6.518) for k in range(245, 263)])
rows = corridor.inside_rings(165, 263, -7.0, RINGS)
check('4. ...and the other way round', sorted(rows) == [(k, 1.0, 6.358) for k in range(245, 263)])

check('5. no end fixed in the trunk: no row', corridor.inside_rings(165, 245, None, RINGS) == []
      and corridor.inside_rings(165, 263, None, RINGS) == [])

rows = corridor.inside_rings(165, 263, 4.535, RINGS)
ok_ = lambda o: all(s * o <= s * o0 + 1e-12 for _k, s, o0 in rows)  # noqa: E731
check('6. a lane inside both starts: the span between them holds', ok_(6.358) and ok_(-6.518) and ok_(0.0))
check('6. ...and nothing beyond it', not ok_(6.36) and not ok_(-6.52))
check('6. one ring only: the other side open', all(s * 50.0 <= s * o0 for _k, s, o0 in
                                                  corridor.inside_rings(165, 263, 4.535, {'N': RINGS['N']})))

GEO = open(os.path.join(ROOT, 'awx', 'whole_geo.py')).read()
i = GEO.index('_cor.inside_rings(')
blk = GEO[i - 400:i + 300]
check('7. the geometry reads inside_rings for the lanes of no ring', 'if n in cls:\n            continue' in blk
      and "vT['k0'], vT['k1'], vT['o1'], rings_" in blk)
check('7. ...each ring\'s sign, start and handoff column the frame\'s own',
      'rings_ = {f_: (sg_, o0_, int(round(HK[f_] / G))) for f_, (sg_, o0_) in RING_OUT.items()}' in GEO)
check('7. ...priced as a ring lane\'s own side of its start', "le([(j, sg_)], sg_ * o0_, ('ringside', 'T', k, n))" in blk)

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
