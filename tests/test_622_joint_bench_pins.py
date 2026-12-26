#!/usr/bin/env python3
"""A negotiated bus is not held up by the layout of a bus it does not plan round.

Under the standing order a bus reads of a LATER bus its bench's copper alone, and that bench stands published as soon
as it is relayed for the round's coupled plan (joint_lanes.publish_bench, bench_path). joint_lanes.pins gives that
publication for such a peer not yet at the round's coupled plans, and still waits for a peer whose planned lanes this
bus reads (one standing against it), for any peer at any other cut, and for every peer where no standing order is set;
real_pin gives the numbered version a bench pin stands for, and who asks for every bus's lanes, whatever the order (foreign's
`every`, JOINT_EVERY), is given those of the bus whose bench alone it is pinned at. Made-up negotiation directories, no board."""
import json
import os
import shutil
import sys
import tempfile
import threading
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'awx'))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
import awx_settings  # noqa: E402
import joint_lanes as jl  # noqa: E402

FAILS = []


def check(name, ok, detail=''):
    print(('PASS  ' if ok else 'FAIL  ') + name + (f' -- {detail}' if detail and not ok else ''))
    if not ok:
        FAILS.append(name)


HAS = all(hasattr(jl, n) for n in ('bench_path', 'real_pin', 'bench_round'))
check('joint_lanes publishes a bench by itself (bench_path, real_pin, bench_round)', HAS)
if HAS:
    root = tempfile.mkdtemp(prefix='joint_bench_pins_')
    jd = os.path.join(root, 'neg')
    os.makedirs(os.path.join(jd, 'lanes'))
    BUSES, CUT = ('A', 'B', 'C', 'D'), (1, 0, 0, 2)
    doc = lambda b, stage: {'bus': b, 'stage': stage, 'pieces': [[0, 0, 1, 1, 'L', 'n']], 'vias': [], 'bench': {'pieces': [], 'vias': []}}   # noqa: E731

    def bench(b, r=1):
        os.makedirs(os.path.dirname(jl.bench_path(jd, b, r)), exist_ok=True)
        with open(jl.bench_path(jd, b, r), 'w') as f:
            json.dump({'bus': b, 'pieces': [], 'vias': [], 'bench': {'pieces': [[9, 9, 9, 9, 'L', 'x', 0.1]], 'vias': []}}, f)
    rel = lambda s: s.replace(jd + os.sep, '')      # noqa: E731
    with awx_settings.given({'JOINT_DIR': jd, 'JOINT_ORDER': ','.join(BUSES)}):
        for b in BUSES:
            jl.mark(jd, b, (1, 0, 0, 0))
            jl._write(jd, b, doc(b, 'own plan'))
            jl.mark(jd, b, (1, 0, 0, 1))
        said = []
        p = jl.pins(jd, 'A', ['B', 'C', 'D'], CUT, wait=0.3, poll=0.05, say=said.append)
        check('no bench published and no peer at the cut: waited for (here to the wait\'s end, each said)',
              len(said) == 3 and '.b' not in p, rel(p))
        for b in ('B', 'C', 'D'):
            bench(b)
        t0 = time.time()
        p = jl.pins(jd, 'A', ['B', 'C', 'D'], CUT, wait=5, poll=0.05)
        check('the first bus goes on at once with the later buses\' benches',
              time.time() - t0 < 0.5 and rel(p) == 'B=lanes/B.b/r1.json;C=lanes/C.b/r1.json;D=lanes/D.b/r1.json', rel(p))
        bench('A')

        def late():
            time.sleep(0.4)
            for b in ('A', 'B', 'C'):
                jl._write(jd, b, doc(b, 'coupled plan'))
                jl.mark(jd, b, CUT)
        th = threading.Thread(target=late)
        th.start()
        t0 = time.time()
        p = jl.pins(jd, 'D', ['A', 'B', 'C'], CUT, wait=5, poll=0.05)
        th.join()
        check('the last bus WAITS for the buses it plans round, their benches there or not, and reads their numbered versions',
              time.time() - t0 >= 0.35 and rel(p) == 'A=lanes/A.v/000002.json;B=lanes/B.v/000002.json;C=lanes/C.v/000002.json', rel(p))
        p = jl.pins(jd, 'A', ['B', 'C', 'D'], CUT, wait=5, poll=0.05)
        check('a later bus at the cut is read at its numbered version, one not there yet at its bench',
              rel(p) == 'B=lanes/B.v/000002.json;C=lanes/C.v/000002.json;D=lanes/D.b/r1.json', rel(p))
        p = jl.pins(jd, 'B', ['A', 'C', 'D'], CUT, early=(1, 1, 1, 0), wait=0.2, poll=0.05)
        check('with the loop\'s pins too: a bus before at its polish (waited for), a bus after at its bench',
              rel(p).startswith('A=lanes/A.v/') and rel(p).endswith('D=lanes/D.b/r1.json'), rel(p))

        def late2():
            time.sleep(0.3)
            jl._write(jd, 'D', doc('D', 'coupled plan'))
            jl.mark(jd, 'D', CUT)
        th = threading.Thread(target=late2)
        th.start()
        t0 = time.time()
        rp = jl.real_pin(jd, jl.bench_path(jd, 'D', 1), wait=5, poll=0.05)
        th.join()
        check('the numbered version a bench pin stands for is waited for', time.time() - t0 >= 0.25 and rel(rp) == 'lanes/D.v/000002.json', rel(rp))
        check('...and any other pin is itself', jl.real_pin(jd, os.path.join(jd, 'lanes', 'B.v', '000002.json')) ==
              os.path.join(jd, 'lanes', 'B.v', '000002.json') and jl.real_pin(jd, '') == '')
        check('a bench path is told from a numbered version', jl.bench_round(jl.bench_path(jd, 'D', 3)) == ('D', 3)
              and jl.bench_round(os.path.join(jd, 'lanes', 'D.v', '000002.json')) is None)
        pcb = types.SimpleNamespace(nets={1: types.SimpleNamespace(name='n')}, segments=[], vias=[])
        pins_ = ';'.join(f'{b}={jl.bench_path(jd, b, 1)}' for b in 'BCD')
        with awx_settings.given({'JOINT_DIR': jd, 'JOINT_BUS': 'A', 'JOINT_TURN': '0,0,0', 'JOINT_ORDER': 'A,B,C,D', 'JOINT_FOREIGN': 'all', 'JOINT_PINS': pins_}):
            n_ = jl.foreign(pcb), jl.foreign(pcb, every=True)
            with awx_settings.given({**awx_settings.environ(), 'JOINT_EVERY': '1'}):
                n_ += (jl.foreign(pcb),)
        check('the lanes of the buses after it are no copper to a bus, and given where every bus\'s are asked for, by the caller or for a whole stage', n_ == (0, 3, 3), n_)
        jl.mark(jd, 'A', (1, 1, 1, 1))
        bench('E')
        jl.mark(jd, 'E', (1, 0, 0, 0))
        p = jl.pins(jd, 'A', ['E'], (1, 1, 1, 1), wait=0.2, poll=0.05)
        check('at any other cut (a loop\'s exchange) a bench is never taken', '.b' not in p, rel(p))
    with awx_settings.given({'JOINT_DIR': jd, 'JOINT_ORDER': ''}):
        p = jl.pins(jd, 'A', ['E'], CUT, wait=0.2, poll=0.05)
        check('with no standing order a bench is never taken: every bus\'s planned lanes are copper then', '.b' not in p, rel(p))
    shutil.rmtree(root, ignore_errors=True)

# where it is wired: lanes a bus's lay left open, planned again by themselves, keep off the plans of the buses after it first, and only then are asked without them
src = open(os.path.join(HERE, '..', 'awx', 'whole_route.py'), encoding='utf-8').read()
src = src[src.index('    def mini_reroute('):src.index('    def mini_planned(')]
with_, without = src.find("mini_planned(r, dj, res, {**env_, 'JOINT_EVERY': '1'}"), src.rfind('mini_planned(r, dj, res, env_,')
check('a bus\'s few open lanes are planned again round the later buses\' plans first, then without', -1 < src.find('peer_lanes(env)') < with_ < without, (with_, without))

print(f'\n{"FAILED: " + ", ".join(FAILS) if FAILS else "ALL PASS"}')
sys.exit(1 if FAILS else 0)
