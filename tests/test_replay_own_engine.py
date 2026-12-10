#!/usr/bin/env python3
"""A replay runs the tools of the checkout it is launched from, not the ones the manifest recorded.

A manifest names its tools by absolute path (<repo>/py_router/route.py). redo_stress_test.py ran whatever lived
at that path, and rewrote it only when it was DEAD (relocate_moved_scripts). Recorded on this machine, the path
is the main checkout, which exists -- so redo_diff_stage.py (and ab_replay_grade.py without --extra-remap)
launched from a git worktree replayed the MAIN checkout's engine, while "Code under test" named the worktree's
commit: an A/B of a branch against main compared main with main. The replay now rewrites a recorded repo root
that is not its own onto its own checkout (engine_remaps), unless a user --remap already rewrites it or
--recorded-engine asks for the recorded tools.

A decoy checkout stands in for the recorded one: its py_router/list_nets.py prints a marker.

    1. by default the replay runs THIS checkout's list_nets.py, and says so;
    2. --recorded-engine runs the recorded (decoy) one;
    3. a user --remap of the recorded root to another checkout wins over the default;
    4. a manifest recorded in this checkout is left alone;
    5. a hand-made manifest running a helper from a scratch folder is left alone (its folder is no checkout:
       a tool it runs is not in this one).

    python3 tests/test_replay_own_engine.py
"""
import os
import subprocess
import sys
import tempfile

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REDO = os.path.join(REPO, 'tests', 'stress', 'redo_stress_test.py')
sys.path.insert(0, os.path.join(REPO, 'tests', 'stress'))

import redo_stress_test as RST  # noqa: E402

fails = 0


def check(what, ok, detail=''):
    global fails
    print(('PASS: ' if ok else 'FAIL: ') + what + (f'  [{detail}]' if not ok and detail != '' else ''))
    fails += not ok


def decoy(root, marker):
    os.makedirs(os.path.join(root, 'py_router'), exist_ok=True)
    with open(os.path.join(root, 'py_router', 'list_nets.py'), 'w') as fh:
        fh.write(f'print("{marker}")\n')
    return root


def manifest(run, tool_root):
    os.makedirs(run, exist_ok=True)
    path = os.path.join(run, 'redo_commands.sh')
    with open(path, 'w') as fh:
        fh.write('#!/bin/bash\n# Auto-recorded stress-test command manifest (issue #132).\nset -e\n'
                 f'# cwd={run}\npython3 -X utf8 {tool_root}/py_router/list_nets.py --help\n')
    return path


def replay(man, wd, *extra):
    r = subprocess.run([sys.executable, '-X', 'utf8', REDO, man, '--verbatim', '--skip-checks',
                        '--workdir', wd, *extra], capture_output=True, text=True, timeout=600)
    return r.stdout + r.stderr


with tempfile.TemporaryDirectory(prefix='t_own_engine_') as td:
    rec = decoy(os.path.join(td, 'recorded_checkout'), 'DECOY RECORDED ENGINE')
    other = decoy(os.path.join(td, 'other_checkout'), 'DECOY REMAPPED ENGINE')
    man = manifest(os.path.join(td, 'run'), rec)
    if 'list_nets.py' not in open(man).read():
        print('BROKEN TEST: the manifest names no tool')
        sys.exit(2)

    out = replay(man, os.path.join(td, 'wd1'))
    check('1. by default this checkout\'s tool runs, not the recorded one',
          'DECOY RECORDED ENGINE' not in out and 'usage' in out.lower(), out[-600:])
    check('1. ... and the replay says so', "Engine: this checkout's tools" in out, out[-600:])

    out = replay(man, os.path.join(td, 'wd2'), '--recorded-engine')
    check('2. --recorded-engine runs the recorded tool', 'DECOY RECORDED ENGINE' in out, out[-600:])

    out = replay(man, os.path.join(td, 'wd3'), '--remap', f'{rec}/:{other}/')
    check('3. a user --remap of the recorded root wins', 'DECOY REMAPPED ENGINE' in out
          and "Engine: this checkout's tools" not in out, out[-600:])

    text = open(manifest(os.path.join(td, 'run_here'), REPO)).read()
    check('4. a manifest recorded in this checkout is left alone', RST.engine_remaps(text, []) == [])
    check('4. ... and one recorded elsewhere maps onto this checkout',
          RST.engine_remaps(open(man).read(), []) == [(rec + '/', REPO + '/')])

    # 5. A hand-made manifest running a helper from a scratch folder names no checkout: nothing is rewritten.
    helper = os.path.join(td, 'scratch', 'echo_tool.py')
    os.makedirs(os.path.dirname(helper), exist_ok=True)
    open(helper, 'w').write('print("HELPER")\n')
    text = f'#!/bin/bash\n# cwd={td}\npython3 {helper} --x\n'
    check('5. a scratch helper\'s folder is not taken for a checkout', RST.engine_remaps(text, []) == [])

print('ALL OK' if not fails else f'{fails} FAILED')
sys.exit(1 if fails else 0)
