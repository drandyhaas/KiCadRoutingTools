#!/usr/bin/env python3
"""The whole-route film watches the ends' search it runs again (awx/whole_movie.py: _trace_lattice, _SearchTrace), and
the search runs as the step ran it.

  python3 tests/test_622_movie_ends_rerun.py        (about 20 s; needs ortools, as the bus step does)

The film's hooks sit on the search's own methods, so a change of the search can leave them on nothing, or in its way.
A generated board's bus is routed by the step (route_bus --keep-work), and its group's ends are run again watched:

1. what the re-run wrote is what the run wrote: group.json, the field's copper, every start's worth;
2. every start's search is there, from its first way to its last, and at its end every lane stands with an end drawn on
   both parts, each from its own ball to the edge;
3. the state the events replay to has the vias the search counted;
4. the re-run leaves the step's record of its run as it was: nothing of its own goes into events.jsonl.
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AWX = os.path.join(ROOT, 'awx')
sys.path.insert(0, AWX)

try:
    import ortools  # noqa: F401
except ImportError as exc:
    print(f'SKIP: needs ortools ({exc})')
    sys.exit(77)

fails = []


def check(ok, what):
    print(('ok   ' if ok else 'FAIL ') + what)
    if not ok:
        fails.append(what)


def step(cmd, env):
    r = subprocess.run([sys.executable, '-X', 'utf8'] + cmd, cwd=AWX, capture_output=True, text=True, timeout=1200, env=env)
    if r.returncode:
        raise SystemExit(f'BROKEN TEST: {cmd[0]} failed ({r.returncode}):\n{r.stdout[-2500:]}{r.stderr[-2500:]}')
    return r


import synth_bus as sb  # noqa: E402
import whole_movie as wm  # noqa: E402

env = dict(os.environ, ROUTE_LAYERS=','.join(sb.layer_names(3)))
with tempfile.TemporaryDirectory() as td:
    raw = os.path.join(td, 'raw.kicad_pcb')
    step(['synth_bus.py', raw, '--k', '12', '--copper', '4', '--dst-cols', '8', '--closed', '--ring-n', '3', '--ring-s', '3',
          '--ring-e', '2', '--pattern', 'reversed'], env)
    step(['route_bus.py', raw, os.path.join(td, 'out.kicad_pcb'), '--src', 'SD1', '--dest', 'SU1', '--clearance', '0.1',
          '--track-width', '0.127', '--fanout-track-width', '0.1', '--via-size', '0.25', '--via-drill', '0.15', '--keep-work'], env)
    group = os.path.join(td, 'out.bus', 'SD1-SU1.bus', 'group')
    if not os.path.isfile(os.path.join(group, 'run.json')):
        raise SystemExit(f'BROKEN TEST: the step kept no {group}')
    out = os.path.join(td, 'trace_ends.json')
    record = open(os.path.join(td, 'out.bus', 'events.jsonl')).read()
    step(['whole_movie.py', '--_trace', 'lattice', group, out], wm._lattice_env(json.load(open(os.path.join(group, 'run.json')))))
    rec = json.load(open(out))
    check('"ends"' in record and record == open(os.path.join(td, 'out.bus', 'events.jsonl')).read(), '4. the step\'s events file as the step left it')
    check(rec['identical'], f'1. the watched re-run wrote what the run wrote: {rec["same"]}')
    check(sorted(rec['starts']) == sorted(rec['starts_run']) and len(rec['start_files']) == len(rec['starts']),
          f'2. every start\'s search is watched ({len(rec["start_files"])} of them)')
    plan = json.load(open(os.path.join(group, 'group.json')))['buses']['SU1']['plan']
    for f in rec['start_files']:
        play = wm._SearchPlay(os.path.join(td, f))
        (seg,) = play.segments()
        state = play.to(seg['i1'])
        lanes = seg['buses']['']
        check(sorted(lanes) == sorted(plan['tooth_dir']) and all(k in state for k in lanes), f'2. {f}: every lane stands at the end')
        ends = vias = 0
        for k in lanes:
            for a, leg, P, via in play.body[state[k]]:
                st = seg['static'][a]
                ball = next((b for b in st['balls'] if b[1:3] == P[1:3]), None)
                on_edge = P[-2] in (0, len(st['X']) - 1) or P[-1] in (0, len(st['Y']) - 1)
                ends += leg == k and ball is not None and ball[4] == 'bus' and on_edge
                vias += via is not None
        check(ends == 2 * len(lanes), f'2. {f}: {ends} ends drawn from a bus ball to the edge, of {2 * len(lanes)}')
        last = next(e for e in reversed(play.ev) if e[0] == 'N')
        check(last[1] == 0 and last[2] == vias, f'3. {f}: the search counts {last[2]} vias, the state drawn has {vias}')

print(f'\n{"FAIL" if fails else "PASS"}: {len(fails)} failure(s)')
sys.exit(1 if fails else 0)
