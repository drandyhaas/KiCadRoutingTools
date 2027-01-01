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
4. neither runs the bus step unasked. Where the user asks for a board without it and with it, both make the second chain at the
   same place, before finer sizes are tried where the first ones leave a net open, else when the first chain is done, and the
   better of the two boards ships by the same order;
5. on a board with differential pairs the lines of a crystal at a chip that needs no fan-out lie before the pairs, in both ways.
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
last = [r[max(i for i, t in enumerate(r) if t.startswith('route') and t not in ('route_supplies', AP.AGAIN)) + 1:] for r in rows]
expect(last[0] == last[1] and len(last[0]) >= 7, f'2. ...runs the steps the autorouter ends a board with: {last}')

env = dict(AP.Chain('/nowhere', 'in.kicad_pcb').child_env())
# (with where KiCad's python was found: no setting, a step run by hand looks for it itself and finds the same)
from kicad_exact_fill import PYTHON_FOUND, find_kicad_python  # noqa: E402
expect(env.pop(PYTHON_FOUND, None) == find_kicad_python(), "3. a step of the chain is told where KiCad's python is")
expect(env.pop('KICAD_CHAIN_STEP', None) == '1' and env.items() <= os.environ.items(), '3. ...and runs in the environment as it is, marked as a step')
told = ' '.join(SKILL[SKILL.index('does the improvement gate, but for one thing: the flag says'):][:600].split())
expect('`autoroute.py` says the same to its own route steps by a mark in their environment' in told, '3. ...and the skill says so beside --defer-audits')

more = AP.plan_steps(dict(a, parts=[('U1', 'bga', 0.8)], size_rungs=[dict(name='standard', clearance=0.127, track=0.127), dict(name='floor', clearance=0.09, track=0.1)]),
                     bus_step_too=True)['steps']
unasked = [r['tag'] for r in AP.plan_steps(dict(a, parts=[('U1', 'bga', 0.8)]))['steps']]
off = ' '.join(SKILL[SKILL.index('### Buses: the bus step only where the user asks for it'):][:1500].split())
expect(not {'bus', AP.WITH_BUS} & set(unasked) and not AP.routing_defaults.BUS_STEP, f'4. the autorouter runs no bus step unasked: {unasked}')
expect('**experimental and OFF**' in off and 'Do not plan it by yourself' in off and 'as `autoroute.py` does without `--bus-step`' in off
       and '**Run it only where the user has asked for it' in ' '.join(SKILL.split()) and 'only where the user has asked for it** (Step 3, "Buses")' in ' '.join(SKILL.split()),
       '4. ...nor does an agent that follows the skill')
k = next(i for i, r in enumerate(more) if r['tag'] == AP.WITH_BUS)
told = ' '.join(SKILL[SKILL.index('### Both ways, where the user asks for it: the chain once more with the bus step'):][:3400].split())
expect([r['tag'] for r in more[k - 1:k + 2]] == ['route_p2', AP.WITH_BUS, 'route_floor_on'] and 'the whole chain once more from the board as it came, its buses routed whole first' in more[k]['what'],
       "4. the autorouter's plan has it between the first sizes and the finer ones")
expect('Only where the user has asked for the board both ways' in told and '`autoroute.py --bus-step-too`' in told and 'run Step 1a on every bus of the list' in told and 'BEFORE you try finer sizes' in told and '**a net is open that another chain may join**' in told and
       '**every net is joined**: after the finishing command' in told and 'else after the last step' in more[k]['why'],
       '4. ...and the skill tells an agent to do it there, on the same boards')
expect('and now every net is joined, with no violation, that board ships, and the first chain ends. Else go on with the first chain, if it is not finished, at the finer sizes' in told, '4. ...and what follows')
expect('fewer nets open, then fewer violations, then fewer joins lacking; where all three are the same, less copper, a via counted as '
       f'{AP.routing_defaults.VIA_COST * AP.routing_defaults.GRID_STEP:g} mm of track' in told, '4. ...and which of the two boards ships')

tags = [r['tag'] for r in AP.plan_steps(dict(a, pair_nets=['P', 'N'], lines={'U3': ['XIN', 'XOUT']}))['steps']]
told = ' '.join(SKILL[SKILL.index('also the crystals of the chips you do NOT fan out'):][:1700].split())
expect(tags.index('fanout_U3') < tags.index('diffpairs'), "5. a chip's fan-out for its crystal's lines alone comes before the pairs in the autorouter's plan")
expect('ask the fan-out of such a chip for those nets alone' in told and 'qfn_fanout.py' in told and 'before the caps' in told and '`whole_lines`' in told and '`lines_first.with_no_fanout' in told,
       '5. ...and the skill says the same')

print(f'FAILED: {len(FAILS)}' if FAILS else 'PASS: the two ways do the same')
sys.exit(1 if FAILS else 0)
