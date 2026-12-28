#!/usr/bin/env python3
"""The two full-route ways do the same: the autorouter (py_router/autoroute.py) and the plan-pcb-routing skill.

  python3 tests/test_skill_and_autoroute_same.py

1. every tool the autorouter runs is named in the skill, so that a step the autorouter gains reaches the skill in the same
   change;
2. the skill's last command is the autorouter's own last steps (`autoroute.py ... --finish --given ..`), and those run every
   step the autorouter itself ends a board with: the two plans' last rows are the same;
3. nothing a chain runs with is an environment variable of the autorouter alone: a step of its run has the environment it was
   started with, and one mark, KICAD_CHAIN_STEP: a later step does what is done once at the end. A route step of a chain run by
   hand is told the same by --defer-audits, and the skill says so there (test_last_look_once: the two do the same);
4. a chain that leaves a net open on a board with a bus runs once more with the bus step, in both ways, and the better of the
   two boards ships by the same order.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import autoroute as AP  # noqa: E402

FAILS = []


def expect(cond, what):
    print(f"  {'ok  ' if cond else 'FAIL'} {what}")
    if not cond:
        FAILS.append(what)


with open(os.path.join(ROOT, '.claude', 'skills', 'plan-pcb-routing', 'SKILL.md'), encoding='utf-8') as f:
    SKILL = f.read()
for path in sorted(AP.TOOLS.values()):
    expect(os.path.basename(path) in SKILL, f'1. the skill names {os.path.basename(path)}')

end = SKILL[SKILL.index("### Finish the board: the chain's last command"):]
expect('py_router/autoroute.py board_final.kicad_pcb board_finished.kicad_pcb --finish --given board.kicad_pcb' in end[:1500],
       "2. the skill's last command")
a = dict(planes=[('GND', 'In1.Cu')], layers=['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'], parts=[], pair_nets=[], grid=0.1, power_nets=['VCC'],
         power_widths={'VCC': 0.3}, switch_nodes=['LX'], grounds=['GND'], layer_costs=[1.0, -1.0, 1.0, 1.0], congested=False, n_nets=9,
         clearance=0.1, track=0.127, via=0.45, drill=0.2, fine_via=0.25, fine_drill=0.15, pair_gap=0.1, pair_width=0.1,
         lengths=[{'name': 'a byte', 'nets': 11, 'declared': True}])
rows = [[r['tag'] for r in AP.plan_steps(a, finish=how)['steps']] for how in (False, True)]
last = [r[max(i for i, t in enumerate(r) if t.startswith('route') and t != 'route_supplies') + 1:] for r in rows]
expect(last[0] == last[1] and len(last[0]) >= 7, f'2. ...runs the steps the autorouter ends a board with: {last}')

env = dict(AP.Chain('/nowhere', 'in.kicad_pcb').child_env())
expect(env.pop('KICAD_CHAIN_STEP', None) == '1' and env.items() <= os.environ.items(), '3. a step of the chain runs in the environment as it is, marked as a step')
told = ' '.join(SKILL[SKILL.index('does the improvement gate, but for one thing: the flag says'):][:600].split())
expect('`autoroute.py` says the same to its own route steps by a mark in their environment' in told, '3. ...and the skill says so beside --defer-audits')

more = AP.plan_steps(dict(a, parts=[('U1', 'bga', 0.8)]), by_itself=True)['steps'][-1]
told = ' '.join(SKILL[SKILL.index('### A net still open, and a bus left to the router: the chain once more'):][:2200].split())
expect(more['tag'] == AP.WITH_BUS and 'the whole chain once more from the board as it came, its buses routed whole first' in more['what'], "4. the autorouter's plan ends with it")
expect("run Step 1a on every bus of the list" in told and 'has a net open that another chain may join: not one the last command names under `as_drawn`, nor one under `no_way`' in told,
       '4. ...and the skill tells an agent to do it, on the same boards')
expect('fewer nets open, then fewer violations, then fewer joins lacking; where all three are the same, less copper, a via counted as '
       f'{AP.routing_defaults.VIA_COST * AP.routing_defaults.GRID_STEP:g} mm of track' in told, '4. ...and which of the two boards ships')
print(f'FAILED: {len(FAILS)}' if FAILS else 'PASS: the two ways do the same')
sys.exit(1 if FAILS else 0)
