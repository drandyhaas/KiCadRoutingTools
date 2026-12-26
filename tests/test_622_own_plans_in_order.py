#!/usr/bin/env python3
"""Negotiated buses' OWN PLANS, laid out before a round's coupled solve, are laid out in the standing order: each bus's
round the own plans of the buses that stand against it (awx/whole_route.py: joint_own_plans, joint_own_laid).

  python3 tests/test_622_own_plans_in_order.py

Simulated buses in threads, no routing, each laying out at a random speed:

1. a bus reads the own plans of the buses before it in the standing order, this round's and not an older version of
   theirs, however late they come -- and nothing of the buses after it, for which it does not wait;
2. a bus before it that has no plan to lay out, or is past the round, is not waited for; one whose plan could not be
   laid out is read as nothing; one whose whole route ended before the round is left at its pin;
3. what it reads is a file that no later publication changes.
"""
import json
import os
import random
import shutil
import sys
import tempfile
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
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
os.environ['JOINT_ORDER'] = ','.join(BUSES)
wr.JOINT_POLL, wr.JOINT_WAIT = 0.001, 20


def quiet(*_a, **_k):
    pass


def env_of(jd, bus, **more):
    return {'JOINT_DIR': jd, 'JOINT_BUS': bus, 'JOINT_ORDER': ','.join(BUSES), **more}


def publish(jd, bus, stage):
    jl._write(jd, bus, {'bus': bus, 'stage': stage, 'pieces': [[0, 0, 1, 1, 'F.Cu', f'{bus}/{stage}']], 'vias': []})


def read(env):
    """{bus: the stage of the plan of it that is read}, None where it is read as nothing"""
    return {b: json.load(open(p))['stage'] if p else None
            for b, p in (kv.split('=', 1) for kv in (env.get('JOINT_PINS') or '').split(';') if '=' in kv)}


def in_threads(jd, rd, seed):
    """every bus publishes an older plan, then, at its own speed, reads the plans before it and lays out its own:
    {bus: what it read}, {bus: when it had laid out}"""
    rnd, got, done, envs = random.Random(seed), {}, {}, {}
    naps = {b: rnd.uniform(0, 0.03) for b in BUSES}
    for b in BUSES:
        publish(jd, b, 'older')

    def bus(b):
        time.sleep(naps[b])
        e = envs[b] = env_of(jd, b)
        wr.joint_own_plans(e, rd, [p for p in BUSES if p != b], quiet)
        got[b] = read(e)
        time.sleep(naps[b])
        publish(jd, b, 'own')
        wr.joint_own_laid(e, rd, {'pieces': []})
        done[b] = time.time()
        publish(jd, b, 'later')
    ts = [threading.Thread(target=bus, args=(b,), daemon=True) for b in BUSES]
    for t in ts:
        t.start()
    for t in ts:
        t.join(30)
    return got, done, envs


def main():
    top = tempfile.mkdtemp(prefix='own_plans_')
    try:
        ok, order_ok, envs = True, True, {}
        for seed in range(12):
            jd = os.path.join(top, f's{seed}')
            rd = os.path.join(jd, 'r1')
            os.makedirs(rd)
            got, done, envs = in_threads(jd, rd, seed)
            ok &= got == {'B1': {}, 'B2': {'B1': 'own'}, 'B3': {'B1': 'own', 'B2': 'own'}}
            order_ok &= len(done) == 3 and done['B1'] < done['B2'] < done['B3']
        check('each bus reads the own plans of the buses before it, this round\'s, in 12 interleavings', ok, got)
        check('...and so they are laid out one after the other in the standing order', order_ok, done)
        check('the plans before it are copper to its stages (JOINT_FOREIGN), the first bus reads none',
              envs['B3'].get('JOINT_FOREIGN') == 'all' and 'JOINT_FOREIGN' not in envs['B1'])
        check('what it reads is that version still, the bus having published since', read(envs['B3'])['B1'] == 'own')

        jd = os.path.join(top, 'some')
        rd = os.path.join(jd, 'r2')
        os.makedirs(rd)
        for b in BUSES:
            publish(jd, b, 'older')
        t0 = time.time()
        open(os.path.join(rd, 'B1.none'), 'w').close()
        wr.joint_own_laid(env_of(jd, 'B2'), rd, None)
        e = env_of(jd, 'B3')
        wr.joint_own_plans(e, rd, ['B1', 'B2'], quiet)
        check('a bus with no plan to lay out is not waited for, one that could not be laid out is read as nothing',
              'B1' not in read(e) and read(e).get('B2', 'x') is None and time.time() - t0 < 5, read(e))
        jd = os.path.join(top, 'past')
        rd = os.path.join(jd, 'r1')
        os.makedirs(rd)
        for b in BUSES:
            publish(jd, b, 'older')
        wr.joint_pos(env_of(jd, 'B1'), (2, 0, 0))
        pin = jl.version_path(jd, 'B2', 1)
        e, t0 = env_of(jd, 'B3', JOINT_ENDED='B2', JOINT_PINS=f'B2={pin}'), time.time()
        wr.joint_own_plans(e, rd, ['B1', 'B2'], quiet)
        check('a bus past the round is not waited for, one that ended before it stays at its pin',
              read(e) == {'B2': 'older'} and time.time() - t0 < 5, read(e))
        e = env_of(jd, 'B1')
        wr.joint_own_plans(e, rd, ['B2', 'B3'], quiet)
        check('the first bus of the order waits for none and is told of none', 'JOINT_PINS' not in e, e)
    finally:
        shutil.rmtree(top, ignore_errors=True)
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks ok')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
