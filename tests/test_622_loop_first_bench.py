#!/usr/bin/env python3
"""A loop round whose bench is the FIRST round's again reads the first round's file (awx/whole_route.py: loop, took).

  python3 tests/test_622_loop_first_bench.py

Each solve again has its via ends laid on a bench of its own, bench{i}.kicad_pcb, new copper with new uuids. Where that
is an earlier round's bench but for the uuids, the loop names the earlier file, so that the chain's memo knows the
round's stages for the ones it has run. The first round's bench, laid by the chain before the loop, was not among those
looked at: a second round with the first round's plan again was laid as if it were new, 95 s for its pairs alone.

The loop, every stage and the relay stood in for, four rounds:
1. round 2's bench the first's but for the uuids: its stages read the first round's file, and the loop's record says so;
2. round 3's with one track more: its own file;
3. round 4's as round 3's: round 3's file (as before);
4. a board alike whose record of the ends is another is not taken for the same.
"""
import json
import os
import re
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
os.environ.pop('ROUTE_LAYERS', None)            # (two routing layers: the solve's plain path)

import whole_route as wr  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def bench(path, tracks, ends):
    """a board of `tracks` tracks, each with a uuid of its own, its record of the ends beside it"""
    with open(path, 'w') as f:
        f.write('(kicad_pcb (version 20240108) (generator "test")\n'
                + ''.join(f'  (segment (start {i} 0) (end {i} 5) (width 0.1) (layer "F.Cu") (net 1) (uuid "{uuid.uuid4()}"))\n'
                          for i in range(tracks)) + ')\n')
    with open(path[:-len('.kicad_pcb')] + '.plan.json', 'w') as f:
        json.dump({'ends': ends}, f)
    return path


def drive(td, relayed, rounds):
    """the loop on benches `relayed` {round: (tracks, ends)} -> ({round: the benches its stages read}, benches.json)"""
    read = {}

    def fake_run(argv, env, log_path=None, err=None, to=None, own_process=False):
        if argv[0] == 'stage_cache.py':
            argv = argv[argv.index('--') + 1:]
        script, args = argv[0], list(argv[1:])
        out, rc = '', 0
        if script in ('whole_geo.py', 'whole_embed.py'):
            json.dump({'cuts': [], 'vcuts': []}, open(args[1], 'w'))
        elif script == 'whole_polish.py':
            json.dump({'flips': [], 'vcuts': []}, open(args[1], 'w'))
        elif script == 'whole_gate.py':
            if '--hot' in args:
                json.dump({'hot': [{'at': [0.0, 0.0]}]}, open(args[args.index('--hot') + 1], 'w'))
            i = int(re.search(r'[\\/]p(\d+)\.json$', args[0]).group(1))
            out, rc = f'dive 0 static {10 - i} shape 0 swim 0, pitch 0 in the plan, band 0.0 mm', 1
        elif script == 'whole_solve.py':
            json.dump({'lanes': {}}, open(args[0], 'w'))
        elif script == 'ends_findings.py':
            rc = 1
        m = re.search(r'[\\/][gep](\d+)\.json$', args[1]) if len(args) > 1 else None
        if m and script in ('whole_geo.py', 'whole_embed.py', 'whole_polish.py'):
            read.setdefault(int(m.group(1)), set()).add(os.path.relpath(env['BENCH'], td).replace(os.sep, '/'))
        if log_path is not None:
            with open(log_path, 'w') as f:
                f.write('whole_solve: stood in for\n' if script == 'whole_solve.py' else '')
        return rc, out

    def relay(d, bench0, J, say, name='fo_layers', env=None):
        return bench(os.path.join(d, name + '.kicad_pcb'), *relayed[int(name[len('bench'):])])
    was = wr.run, wr.relay_ends
    wr.run, wr.relay_ends = fake_run, relay
    try:
        first = os.path.join(td, 'solve.json')
        json.dump({'lanes': {}}, open(first, 'w'))
        b1 = bench(os.path.join(td, 'first.kicad_pcb'), 3, {'A': 1})
        with open(os.path.join(td, 'loop.log'), 'w') as lf:
            wr.loop(first, os.path.join(td, 'loop'), rounds, dict(os.environ, BENCH=b1, BENCH0=b1), wr.Log(lf))
        rec = {k: os.path.relpath(v, td).replace(os.sep, '/') for k, v in json.load(open(os.path.join(td, 'loop', 'benches.json'))).items()}
    finally:
        wr.run, wr.relay_ends = was
    return read, rec


with tempfile.TemporaryDirectory() as td:
    read, rec = drive(td, {2: (3, {'A': 1}), 3: (4, {'A': 1}), 4: (4, {'A': 1})}, 4)
    check('(the first round reads the bench the chain laid)', read.get(1) == {'first.kicad_pcb'}, read.get(1))
    check('1. round 2, its bench the first round\'s but for the uuids, reads the first round\'s file', read.get(2) == {'first.kicad_pcb'}, read.get(2))
    check('1. ...and the loop\'s record of the benches says so', rec.get('2') == 'first.kicad_pcb', rec)
    check('2. round 3, a track more on its bench, reads its own', read.get(3) == {'loop/bench3.kicad_pcb'}, read.get(3))
    check('3. round 4, its bench round 3\'s, reads round 3\'s', read.get(4) == {'loop/bench3.kicad_pcb'}, read.get(4))
with tempfile.TemporaryDirectory() as td:
    read, rec = drive(td, {2: (3, {'A': 2})}, 2)
    check('4. a bench alike whose record of the ends is another is read as its own', read.get(2) == {'loop/bench2.kicad_pcb'}, read.get(2))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
