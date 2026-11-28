#!/usr/bin/env python3
"""A refusal of a group bus's ends that no core names is named by the crowd diagnosis (awx/group_ends.py:
_bus_check).

  python3 tests/test_622_group_unnamed_refusal.py

The check of a bus's ends asks the whole solve for a plan under its strict rules. With no plan it reads the lanes
to teach from the windows' core, then from the rules' core. Both run on one worker in the check's work and may have
no verdict, while the proof of "no plan" comes from the solve's own workers with every window held outright -- no
assumption in it, so no core. The verdict then named no lane: nothing was learned, the same ends were refused again
and the model ended with nothing routed. The crowd diagnosis is asked there, as a bus's own ends ask it.

1. the diagnosis is asked only of a refusal that names no lane and no lane without room for a change;
2. it is the solve's own crowd diagnosis, under the check's rules;
3. its lanes are the refusal's lanes, and the run says the diagnosis named them;
4. a refusal that names lanes is left as it was (the branch sits after the rules' core has been read).
"""
import ast
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = open(os.path.join(ROOT, 'awx', 'group_ends.py'), encoding='utf-8').read()

BAD = []
N = [0]


def check(what, got, want=True):
    N[0] += 1
    if got != want:
        BAD.append(what)
    print(('ok   ' if got == want else 'FAIL ') + what + ('' if got == want else f': {got!r}, wanted {want!r}'))


fn = next(n for n in ast.parse(SRC).body if isinstance(n, ast.FunctionDef) and n.name == '_bus_check')
body = ast.get_source_segment(SRC, fn)
guard = "if not out['lanes'] and not out['nochange']:"
check("1. the diagnosis is asked only of a refusal naming no lane and no lane without room", body.count(guard), 1)
tail = body[body.index(guard):] if guard in body else ''
check("2. it is the solve's own crowd diagnosis, under the check's rules",
      "whole_solve.solve(ctx, dest_, front=b.plan.get('front') or {}, crowd=True, check=True)" in tail)
check("3. its lanes are the refusal's lanes",
      "out['crowded'] = sorted((Jc or {}).get('crowded') or [])" in tail
      and "out['lanes'] = list(out['crowded'])" in tail)
check("3. ...and the run says the diagnosis named them", "if chk.get('crowded') else ''" in SRC)
rules_read = body.find("out['nochange'] = sorted(set(out['nochange'])")
check("4. the branch sits after the rules' core has been read: a refusal that names lanes is left as it was",
      0 <= rules_read < body.find(guard))

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
