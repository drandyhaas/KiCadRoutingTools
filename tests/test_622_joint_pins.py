#!/usr/bin/env python3
"""Negotiated buses' PINNED READS: which version of another bus's lanes a stage reads is decided by the protocol, never
by the clock (awx/joint_lanes.py: the numbered versions, the marks, pins; awx/whole_route.py: joint_round_start,
joint_round_pins, joint_pins, joint_final, peer_lanes, joint_lay_turn, joint_laid_ahead, joint_lay_done).

  python3 tests/test_622_joint_pins.py

Simulated buses in threads, no routing, over two rounds, driven through whole_route's own protocol functions: each
begins its round, publishes its own plan and the round's coupled plan, runs its loop (a different number of rounds
for each bus, an exchange after every round but its last), lays in its turn and ends -- one bus after round 1 -- at
random speeds. In every interleaving:

1. the cut rules: a peer's version at a cut is its first mark at or past it; the last BARRIER is an exchange or the
   round's coupled plans, never a bus's own polish, a loop's end or its lay; a bus that ended before a round is known
   by its first mark of that round;
2. every bus reads the same versions at every stage of every round: as its round begins, after the round's coupled
   solve, each loop round's geometry and audit, its lay -- and the same buses as ended, done planning and laid ahead;
3. those versions are the rule's: the buses BEFORE a bus in the standing order at their polish of the same loop round
   (or their plan as their loop ended before it), and at their round's lay once it lays; the buses AFTER it at its
   last barrier -- never their lay; a bus that ended at its end; round 1 begins with nothing published, round 2 with
   every bus's round-1 lay; the lanes a re-solve leaves to another bus to settle (peer_lanes) those pinned versions';
4. the waits never deadlock: every run ends;
5. a loop's ends are repaired against the versions its last round read (as_read), not those the round had begun with.
"""
import json
import os
import random
import shutil
import sys
import tempfile
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if os.path.basename(
    os.path.dirname(os.path.abspath(__file__))) == 'tests' else os.getcwd()
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import joint_lanes as jl  # noqa: E402
import whole_route as wr  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


BUSES = ['B1', 'B2', 'B3']          # the standing order: B1 stands against B2 and B3, B2 against B3
LOOPS = {'B1': 1, 'B2': 3, 'B3': 2}  # each bus's loop rounds in every round
ENDS_AFTER = {'B2': 1}               # a bus whose whole route ends after round 1
ROUNDS = 2
END = jl.END
os.environ['JOINT_ORDER'] = ','.join(BUSES)     # (one setting for every thread: awx_settings.given is a stack)
wr.JOINT_POLL, wr.JOINT_WAIT = 0.001, 60


def quiet(*_a, **_k):
    pass


def publish(jd, bus, stage, laid=False):
    """a publication: one piece, its lane named for the bus and the stage"""
    jl._write(jd, bus, {'bus': bus, 'stage': stage, 'pieces': [[0, 0, 1, 1, 'F.Cu', f'{bus}/{stage}']], 'vias': [],
                        **({'laid': True} if laid else {})})


def stage_of(path):
    return json.load(open(path))['stage'] if path else None


def read(pins_):
    return {kv.split('=')[0]: stage_of(kv.split('=', 1)[1]) for kv in pins_.split(';') if '=' in kv}


def wait_for(cond):
    t0 = time.time()
    while not cond():
        if time.time() - t0 > 60:
            raise TimeoutError
        time.sleep(0.001)


def run_bus(jd, bus, seed, reads):
    rnd = random.Random(seed)
    nap = lambda: time.sleep(rnd.random() * 0.006)              # noqa: E731
    env = {'JOINT_DIR': jd, 'JOINT_BUS': bus, 'JOINT_PEERS': ','.join(BUSES), 'JOINT_ORDER': ','.join(BUSES)}
    peers = [p for p in BUSES if p != bus]
    for r in range(1, ROUNDS + 1):
        nap()
        wr.joint_round_start(env, r, quiet)
        reads[(bus, r, 'begun')] = read(env['JOINT_PINS'])
        reads[(bus, r, 'ended')] = env['JOINT_ENDED']
        routing = [p for p in peers if p not in wr._ended(env)]
        publish(jd, bus, f'own plan {r}')
        nap()
        # (the round's coupled solve: every bus still routing asks, the last runs it, each publishes its plan)
        wr.joint_pos(env, (r, 0, 0))
        open(os.path.join(jd, f'c{r}.{bus}'), 'w').close()
        wait_for(lambda: all(os.path.isfile(os.path.join(jd, f'c{r}.{p}')) for p in routing))
        nap()
        publish(jd, bus, f'coupled plan {r}')
        jl.mark(jd, bus, (r, 0, 0, 2))
        wr.joint_round_pins(env, (r, 0, 0, 2), quiet)
        reads[(bus, r, 'coupled')] = read(env['JOINT_PINS'])
        lenv = {**env, 'JOINT_ROUND': str(r), 'JOINT_LOOP': '1'}
        for i in range(1, LOOPS[bus] + 1):
            nap()
            wr.joint_pins(lenv, i, False, quiet)
            reads[(bus, r, i, 'geometry')] = read(lenv['JOINT_PINS'])
            nap()
            publish(jd, bus, f'polish {r}.{i}')
            wr.joint_step_sync(lenv, (r, 1, i), 'polish', quiet)
            wr.joint_pins(lenv, i, True, quiet)
            reads[(bus, r, i, 'audit')] = read(lenv['JOINT_PINS'])
            time.sleep(rnd.random() * 0.03)      # (a reader late or early: what it reads must not change)
            reads[(bus, r, i, 'final')] = wr.joint_final(lenv, i)
            reads[(bus, r, i, 'peer lanes')] = sorted(wr.peer_lanes(lenv))
            if i < LOOPS[bus]:
                # (the loop's exchange after round i: every bus still in the loop meets, a bus past it is not waited)
                wr.joint_pos(lenv, (r, 1, i))
                open(os.path.join(jd, f'x{r}.{i}.{bus}'), 'w').close()
                wait_for(lambda: all(os.path.isfile(os.path.join(jd, f'x{r}.{i}.{p}'))
                                     or wr.joint_gone(jd, p, (r, 1, i)) for p in routing))
        wr.joint_pos(lenv, (r, 1, wr.LOOP_END))
        wr.joint_pos(env, (r, wr.LOOP_END, wr.LOOP_END))
        nap()
        done, since = wr.joint_lay_turn(env, r, False, quiet)
        reads[(bus, r, 'lay')] = read(env['JOINT_PINS'])
        reads[(bus, r, 'since')] = since
        reads[(bus, r, 'laid final')] = wr.joint_final({**env, 'JOINT_ROUND': str(r)})
        reads[(bus, r, 'laid ahead')] = wr.joint_laid_ahead(env, r)
        nap()
        publish(jd, bus, f'laid {r}', laid=True)
        done()
        if ENDS_AFTER.get(bus) == r:
            break
    jl.mark(jd, bus, (END, 0, 0, 0))                        # (whole_route.chain: the route ended)
    open(os.path.join(jd, f'{bus}.finished'), 'w').close()   # (negotiated_buses: its process ended)


def one(seed):
    jd = tempfile.mkdtemp()
    reads = {}
    th = [threading.Thread(target=run_bus, args=(jd, b, seed * 10 + k, reads)) for k, b in enumerate(BUSES)]
    for t in th:
        t.start()
    for t in th:
        t.join(timeout=120)
    alive = any(t.is_alive() for t in th)
    shutil.rmtree(jd, ignore_errors=True)
    return reads, alive


def test_cut_rules():
    jd = tempfile.mkdtemp()
    publish(jd, 'P', 'v1')
    jl.mark(jd, 'P', (1, 0, 0, 0))
    jl.mark(jd, 'P', (1, 0, 0, 2))
    publish(jd, 'P', 'v2')
    jl.mark(jd, 'P', (1, 1, 1, 0))                   # (its polish: not a barrier)
    publish(jd, 'P', 'v3')
    jl.mark(jd, 'P', (1, 1, 1, 1))                   # (an exchange: a barrier)
    jl.mark(jd, 'P', (1, 1, END, 1))                 # (its loop ended: not a barrier)
    jl.mark(jd, 'P', (1, END, END, 2))               # (its turn to lay: not a barrier)
    publish(jd, 'P', 'v4', laid=True)
    jl.mark(jd, 'P', (1, END, END, 3))               # (laid: not a barrier)
    check('1. the last barrier: an exchange or the coupled plans, never a polish, a loop\'s end or a lay',
          jl.last_barrier(jd, 'P') == (1, 1, 1, 1), jl.last_barrier(jd, 'P'))
    check('1. a peer\'s version at a cut: its first mark at or past it',
          jl.at_cut(jd, 'P', (1, 0, 0, 0)) == 1 and jl.at_cut(jd, 'P', (1, 1, 1, 0)) == 2
          and jl.at_cut(jd, 'P', (1, 1, 2, 0)) == 3 and jl.at_cut(jd, 'P', (1, END, END, 3)) == 4
          and jl.at_cut(jd, 'P', (2, 0, 0, 0)) is None)
    check('1. ...its round-1 lay read at (1, END, END, 3), its plan as its loop ended at a later loop round',
          stage_of(jl.version_path(jd, 'P', jl.at_cut(jd, 'P', (1, END, END, 3)))) == 'v4'
          and stage_of(jl.version_path(jd, 'P', jl.at_cut(jd, 'P', (1, 1, 5, 0)))) == 'v3')
    check('1. whether it ended before round 2: not known until it begins round 2 or ends',
          jl.ended_before(jd, 'P', 2) is None)
    jl.mark(jd, 'P', (END, 0, 0, 0))
    check('1. ...its route\'s end: ended, and read at its end', jl.ended_before(jd, 'P', 2) is True
          and jl.at_cut(jd, 'P', (END, 0, 0, 0)) == 4)
    jl.mark(jd, 'Q', (2, 0, 0, 0))
    check('1. ...a bus that began round 2: not ended', jl.ended_before(jd, 'Q', 2) is False)
    check('1. the versions kept whole', stage_of(jl.version_path(jd, 'P', 2)) == 'v2'
          and json.load(open(os.path.join(jd, 'lanes', 'P.json')))['stage'] == 'v4')
    shutil.rmtree(jd, ignore_errors=True)


def test_rounds():
    first, same, ends = None, True, True
    for seed in range(12):
        reads, alive = one(seed)
        ends &= not alive
        if first is None:
            first = reads
        elif reads != first:
            same = False
            diff = sorted(str(k) for k in set(first) | set(reads) if first.get(k) != reads.get(k))
            print(f'  seed {seed}: {diff[:4]}')
    check('4. every run ends (no wait without its end)', ends)
    check('2. twelve interleavings, the same versions and the same buses read at every stage of both rounds', same)
    f = first
    check('3. round 1 begins with nothing published', all(f[(b, 1, 'begun')] == {p: None for p in BUSES if p != b}
                                                           for b in BUSES), f[('B3', 1, 'begun')])
    check('3. after the round\'s coupled solve: every bus\'s coupled plan',
          all(f[(b, 1, 'coupled')] == {p: 'coupled plan 1' for p in BUSES if p != b} for b in BUSES))
    ok = True
    for b in BUSES:
        for i in range(1, LOOPS[b] + 1):
            for p in BUSES[:BUSES.index(b)]:
                want = f'polish 1.{min(i, LOOPS[p])}'
                ok &= f[(b, 1, i, 'geometry')][p] == want and f[(b, 1, i, 'audit')][p] == want
    check('3. each loop round: the buses before at their polish of that round, or their plan as their loop ended', ok,
          {k: v for k, v in f.items() if k[0] == 'B3' and len(k) == 4})
    ok = all(f[(b, 1, i, 'geometry')][p] in ('coupled plan 1', ) + tuple(f'polish 1.{j}' for j in range(1, 4))
             for b in BUSES for i in range(1, LOOPS[b] + 1) for p in BUSES[BUSES.index(b) + 1:])
    check('3. ...the buses after it at its last barrier, never their lay', ok)
    ok = all(all(n.split('/')[0] in BUSES[BUSES.index(b) + 1:] and 'laid' not in n for n in f[(b, r, i, 'peer lanes')])
             and f[(b, r, i, 'peer lanes')] == sorted(f'{p}/{f[(b, r, i, "audit")][p]}' for p in BUSES[BUSES.index(b) + 1:]
                                                     if p in f[(b, r, i, 'audit')] and f[(b, r, i, 'audit')][p]
                                                     and not f[(b, r, i, 'audit')][p].startswith('laid'))
             for b in BUSES for r in (1, 2) for i in range(1, LOOPS[b] + 1) if (b, r, i, 'peer lanes') in f)
    check('3. the lanes another bus is to settle with: the buses after it, at the versions its pins name', ok,
          {k: v for k, v in f.items() if len(k) == 4 and k[3] == 'peer lanes'})
    check('3. done planning in a loop round: the buses before whose loop ended before it',
          f[('B2', 1, 1, 'final')] == [] and f[('B2', 1, 2, 'final')] == ['B1'] and f[('B3', 1, 2, 'final')] == ['B1']
          and f[('B3', 1, 1, 'final')] == [], {k: v for k, v in f.items() if len(k) == 4 and k[3] == 'final'})
    check('3. its lay: the buses before at their round\'s lay, the buses after not laid',
          f[('B3', 1, 'lay')] == {'B1': 'laid 1', 'B2': 'laid 1'} and f[('B1', 1, 'lay')]['B2'] != 'laid 1'
          and f[('B1', 1, 'lay')]['B3'] != 'laid 1' and f[('B2', 1, 'lay')]['B1'] == 'laid 1'
          and f[('B2', 1, 'lay')]['B3'] != 'laid 1', {b: f[(b, 1, 'lay')] for b in BUSES})
    check('3. laid ahead, the buses laid since read, done planning once laid: the buses before it',
          [f[(b, 1, 'laid ahead')] for b in BUSES] == [False, True, True]
          and [f[(b, 1, 'since')] for b in BUSES] == [[], ['B1'], ['B1', 'B2']]
          and [f[(b, 1, 'laid final')] for b in BUSES] == [[], ['B1'], ['B1', 'B2']])
    check('3. round 2: the bus that ended after round 1 known as ended by every other, read at its end',
          f[('B1', 2, 'ended')] == 'B2' and f[('B3', 2, 'ended')] == 'B2'
          and f[('B1', 2, 'begun')] == {'B2': 'laid 1', 'B3': 'laid 1'}
          and f[('B3', 2, 'begun')] == {'B1': 'laid 1', 'B2': 'laid 1'}
          and all(f[(b, 2, i, k)]['B2'] == 'laid 1' for b in ('B1', 'B3') for i in range(1, LOOPS[b] + 1)
                  for k in ('geometry', 'audit')))
    check('3. ...its copper standing in every re-solve of round 2, and no longer laid ahead of the bus after it',
          all('B2' in f[(b, 2, i, 'final')] for b in ('B1', 'B3') for i in range(1, LOOPS[b] + 1))
          and f[('B3', 2, 'since')] == ['B1'] and f[('B3', 2, 'laid final')] == ['B1', 'B2'])


def test_ends_repair():
    jd = tempfile.mkdtemp()
    env = {'JOINT_DIR': jd, 'JOINT_BUS': 'B2', 'JOINT_PEERS': 'B1,B2', 'JOINT_ORDER': ','.join(BUSES)}
    for stage, key in (('coupled plan', (1, 0, 0, 2)), ('polish', (1, 1, 1, 0)), ('as its loop ended', (1, 1, END, 1))):
        publish(jd, 'B1', stage)
        jl.mark(jd, 'B1', key)
    jl.mark(jd, 'B2', (1, 0, 0, 2))
    wr.joint_round_pins(env, (1, 0, 0, 2), quiet)
    lenv = {**env, 'JOINT_ROUND': '1', 'JOINT_LOOP': '1'}       # (the loop's own settings: whole_route.loop)
    wr.joint_pins(lenv, 2, True, quiet)
    check('5. the round began on the other bus\'s coupled plan, its loop ended on that bus\'s last',
          (read(env['JOINT_PINS']), read(lenv['JOINT_PINS'])) == ({'B1': 'coupled plan'}, {'B1': 'as its loop ended'}))
    check('5. ...and its ends are repaired against the last', read(wr.as_read(env)['JOINT_PINS']) == {'B1': 'as its loop ended'},
          read(wr.as_read(env)['JOINT_PINS']))
    check('5. a bus by itself reads as it did', wr.as_read({'BENCH': 'x'}) == {'BENCH': 'x'})
    shutil.rmtree(jd, ignore_errors=True)


if __name__ == '__main__':
    test_cut_rules()
    test_rounds()
    test_ends_repair()
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
    if BAD:
        print('FAILED: ' + str(len(BAD)))
        sys.exit(1)
