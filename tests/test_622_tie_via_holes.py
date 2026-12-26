#!/usr/bin/env python3
"""The via that ties a ball to a pad of its own net under it (awx/fanout_from_plan.tie_vias_under) keeps the board's hole-to-hole rule.

  python3 tests/test_622_tie_via_holes.py

1. a via of its own net 0.57 mm off, holes of 0.2 mm: laid where the rule is the fab's 0.20 mm, not where the run's rule or the board's own
   (its project's min_hole_to_hole) is 0.50 -- and it says that a drill is in the way;
2. farther off than the rule asks it is laid; and where a via of the net stands in the ball already, none is.
"""
import json
import os
import sys
import tempfile
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import fanout_from_plan as FP  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def pad(ref, x, y, w, h, layer):
    return NS(component_ref=ref, pad_number='1', net_id=5, global_x=x, global_y=y, size_x=w, size_y=h, layers=[layer], drill=0, pad_type='smd',
              shape='rect', rect_rotation=0)


def laid(off, rule=None, project=None):
    """(the ties laid, what it said) for a ball at (0, 0) over a pad, a via of its net `off` from the ball"""
    ball, under = pad('U', 0.0, 0.0, 0.42, 0.42, 'F.Cu'), pad('R', 0.1, 0.07, 0.54, 0.64, 'B.Cu')
    net = NS(net_id=5, name='N', pads=[ball, under])
    with tempfile.TemporaryDirectory() as d:
        src = os.path.join(d, 'b.kicad_pcb')
        open(src, 'w').write('(kicad_pcb)')
        if project is not None:
            json.dump({'board': {'design_settings': {'rules': {'min_hole_to_hole': project}}}}, open(os.path.join(d, 'b.kicad_pro'), 'w'))
        pcb = NS(footprints={'U': NS(reference='U', pads=[ball]), 'R': NS(reference='R', pads=[under])}, segments=[], nets={5: net}, source_path=src,
                 vias=[NS(x=off[0], y=off[1], size=0.45, drill=0.2, net_id=5)])
        was, said = FP._rules.active, []
        run = was()
        FP._rules.active = lambda: NS(hole_to_hole=rule, **{k: getattr(run, k) for k in ('grid', 'clearance', 'track', 'via_size', 'via_drill')})
        try:
            return FP.tie_vias_under(pcb, ['N'], {'N': (5, net)}, {'N': ball}, [], log=said.append), said
        finally:
            FP._rules.active = was


near = (0.4, -0.4)
FP.te.VIA_SIZE, FP.te.VIA_DRILL = 0.45, 0.2
a, b, c = laid(near), laid(near, rule=0.5), laid(near, project=0.5)
check('1. by the fab\'s rule alone the via 0.57 mm off leaves it room', len(a[0]) == 1, a)
check('1. ...by the run\'s rule of 0.50 mm, or the board\'s own, it does not, and it says so', not b[0] and not c[0] and 'a drill' in b[1][0] and 'a drill' in c[1][0], (b, c))
check('2. farther off than the rule asks: laid', len(laid((0.8, 0.0), rule=0.5)[0]) == 1)
check('2. a via of the net in the ball already: none', not laid((0.0, 0.0), rule=0.5)[0])

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
