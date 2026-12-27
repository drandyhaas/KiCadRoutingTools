#!/usr/bin/env python3
"""The coupled solve builds each bus's model by that bus's own rules (awx/whole_joint.py main).

  python3 tests/test_622_joint_own_rules.py

A module reads its constants when it is first imported, and the coupled solve builds every bus's model in one process: by the settings of the first bus. The space between
a pair's two tracks is each bus's own. In a group whose first bus has no pair, every other bus's pairs were built at the width of none: the largest bus of five groups had
another model than its own solve's and was left out of the coupled solve ('NOT the same model'), and one whose count came out the same was solved with the wrong one.

Three buses, one without pairs, two with pairs of two spaces: each one's model is built at its own."""
import contextlib
import io
import json
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)

import braid  # noqa: E402
import pairs  # noqa: E402
import rules  # noqa: E402
import whole_ctx  # noqa: E402
import whole_joint as wj  # noqa: E402
import whole_solve as ws  # noqa: E402

BAD = []


def check(what, ok, got=None):
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


SAYS = 'clearance=0.1 track=0.1 via_size=0.4 via_drill=0.2 grid=0.025 hole_to_hole=0.2 edge_clearance=0.3 fan_track=0.1 lane_pitch=0.3 exit_pitch=0.3 track_floor=0.0 via_floor=0.0 drill_floor=0.0 ring_floor=0.0 pair_space='
SPACE = {'A': 0.0, 'B': 0.5, 'C': 0.35}
want = {b: rules.Rules(**{k: float(v) for k, v in (t.split('=') for t in (SAYS + str(s)).split())}).pair_gap for b, s in SPACE.items()}
built = {}


def solve(ctx, dest, *a, joint=None, **k):
    built[dest] = (pairs.GAP, braid.PP)
    v = joint.m.NewIntVar(0, 1, '')
    return types.SimpleNamespace(nv=(v.Index(), v.Index() + 1), t={}, M={'n' + dest: None}, LAYN=['F.Cu', 'B.Cu'], OBJ=0, chg={'n' + dest: ((), ())}, prs={}, VNEED=0.3, G=0.01,
                                 Q=lambda u: int(u * 100), QU=lambda u: int(u * 100), terms={}, over={}, entry={'n' + dest: 0.0}, end={'n' + dest: 1.0},
                                 lanemap=lambda: {'lanes': [], 'entry': {}, 'end': {}, 'own': {}, 'cross': [], 'W_V': ws.W_V, 'NL': 2, 'paths': {}, 'nv': [v.Index(), v.Index() + 1]})


real = whole_ctx.plan, ws.solve
whole_ctx.plan = lambda: (types.SimpleNamespace(paths={}, chi=1, M=None), [])
ws.solve = solve
said = io.StringIO()
try:
    with tempfile.TemporaryDirectory() as td:
        os.makedirs(os.path.join(td, 'r1'))
        for b, s in SPACE.items():
            f = os.path.join(td, b + '.json')
            json.dump({}, open(f, 'w'))
            json.dump([0], open(f[:-5] + '.vals.json', 'w'))
            json.dump({'bus': b, 'env': {'DEST': b, 'AWX_RULES': SAYS + str(s)}, 'solve': f, 'turn': [0, 0.0, 0.0], 'lanes': {'pieces': [[0.0, ord(b), 1.0, ord(b), 'F.Cu', 'n' + b]]}, 'plan': None},
                      open(os.path.join(td, 'r1', b + '.req.json'), 'w'))
        argv, sys.argv = sys.argv, ['whole_joint.py', td, '1']
        try:
            with contextlib.redirect_stdout(said):
                wj.main()
        except SystemExit:
            pass
        finally:
            sys.argv = argv
finally:
    whole_ctx.plan, ws.solve = real
at = {b: (g, 0.1 + g) for b, g in want.items()}
check('(the three buses\' pairs stand at three widths)', len({round(g, 6) for g in want.values()}) == 3, want)
check('each model built at its own bus\'s', sorted(built) == sorted(at) and all(abs(x - y) < 1e-9 for b in at for x, y in zip(built[b], at[b])), (built, at, said.getvalue()[-600:]))
print('PASS' if not BAD else f'{len(BAD)} FAILURE(S)')
sys.exit(1 if BAD else 0)
