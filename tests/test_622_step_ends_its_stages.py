#!/usr/bin/env python3
"""A bus step that is ended takes its stages with it, whoever ends it and however (awx/step_processes.py; asked in awx/bus_events.py at every word a stage says, and where the step waits for them).

A step cut off by its chain's time limit left two buses behind that waited for each other's lanes: they went on for two hours at two processors.

1. as long as the step runs, so do its stages;
2. the step killed outright, which it cannot notice: its stage ends by itself, and with it what that had started;
3. the step told to end (SIGTERM): so does a stage that says no word for minutes, a solver's;
4. a step run by hand goes on without the one that started it, as after its terminal is closed; one that a chain runs ends with the chain, and says whose it is to its stages;
5. autoroute.py tells its bus step so.

    python3 tests/test_622_step_ends_its_stages.py
"""
import os
import signal
import subprocess
import sys
import tempfile
import time

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
PATHS = f'import sys; sys.path[:0] = [{os.path.join(ROOT, "awx")!r}, {os.path.join(ROOT, "py_router")!r}]\n'
# (a stage: it has a process of its own beside it, writes both their numbers, and says what it is at -- or no word at all)
STAGE = PATHS + '''
import os, subprocess, time, bus_events
own = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(600)'])
with open(sys.argv[1] + '.part', 'w') as f:
    f.write(f'{os.getpid()} {own.pid}')
os.replace(sys.argv[1] + '.part', sys.argv[1])
while sys.argv[2] == 'says':
    bus_events.doing(f'at work {time.time()}')
    time.sleep(0.05)
time.sleep(600)
'''
# (the step: its one bus's process waited for as ever)
STEP = PATHS + f'''
import contextlib, io, os, awx_settings, bus_events, negotiated_buses as nb, step_processes
work, how = sys.argv[1:3]
step_processes.told_to_end()
with bus_events.run(work):
    jobs = [('J1', [sys.executable, '-c', {STAGE!r}, os.path.join(work, 'stage'), how], awx_settings.environ(), os.path.join(work, 'log'))]
    with contextlib.redirect_stdout(io.StringIO()):
        nb._run_all(jobs, print, {{'J1': ('U1', 'J1')}})
'''
BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    print(('ok  ' if ok else 'FAIL') + f' {what}' + ('' if ok else f': {got}'))
    if not ok:
        BAD.append(what)


def alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def until(what, secs=30.0):
    end = time.time() + secs
    while not what() and time.time() < end:
        time.sleep(0.05)
    return bool(what())


def started(work, how, by_another=None):
    """(the step's number, its stage's, that one's own process's), once all run; `by_another`: a process between, which starts it so and ends itself at once, the setting it gives the step"""
    argv = [sys.executable, '-c', STEP, work, how]
    if by_another is None:
        p = subprocess.Popen(argv, stdin=subprocess.DEVNULL)
        pid = p.pid
        KEPT.append(p)
    else:
        code = ('import os, subprocess, sys, time\n'
                f'p = subprocess.Popen({argv!r}, env={{**os.environ, **{{k: v.replace("ME", str(os.getpid())) for k, v in {by_another!r}.items()}}}}, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)\n'
                f'print(p.pid, flush=True)\nwhile not os.path.exists({os.path.join(work, "stage")!r}): time.sleep(0.05)\n')
        pid = int(subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, env=ENV).stdout)
    if not until(lambda: os.path.exists(os.path.join(work, 'stage'))):
        raise AssertionError(f'BROKEN TEST: no stage started in {work}: ' + (open(os.path.join(work, 'log')).read()[-600:] if os.path.exists(os.path.join(work, 'log')) else 'no log'))
    with open(os.path.join(work, 'stage')) as f:
        return (pid, *map(int, f.read().split()))


KEPT = []
ENV = {k: v for k, v in os.environ.items() if k not in ('BUS_STEP_PID', 'BUS_EVENTS')}


def main():
    if os.name == 'nt':
        print('SKIP: Windows ends a tree by taskkill /T')
        return 77
    os.environ.pop('BUS_STEP_PID', None)
    os.environ.pop('BUS_EVENTS', None)
    all_ = []
    try:
        with tempfile.TemporaryDirectory() as td:
            def work(name):
                os.makedirs(os.path.join(td, name))
                return os.path.join(td, name)
            its = started(work('a'), 'says')
            all_ += its
            time.sleep(1.0)
            check('1. the step runs, and all it started', all(map(alive, its)), list(map(alive, its)))
            os.kill(its[0], signal.SIGKILL)
            KEPT[-1].wait()
            check('2. killed: its stage ends by itself, and what that had started', until(lambda: not any(map(alive, its[1:]))), list(map(alive, its)))
            its = started(work('b'), 'silent')
            all_ += its
            os.kill(its[0], signal.SIGTERM)
            check('3. told to end: a stage that says nothing is ended with it', until(lambda: KEPT[-1].poll() is not None and not any(map(alive, its[1:]))), list(map(alive, its)))
            check('3. ...and the exit says of what', KEPT[-1].poll() == 128 + signal.SIGTERM, KEPT[-1].poll())
            its = started(work('c'), 'says', {})
            all_ += its
            time.sleep(1.5)
            check('4. run by hand, the one that started it gone: the step and its stage go on', all(map(alive, its)), list(map(alive, its)))
            os.kill(its[0], signal.SIGTERM)
            until(lambda: not any(map(alive, its)))
            its = started(work('d'), 'says', {'BUS_STEP_PID': 'ME'})
            all_ += its
            check('4. run by a chain that is gone: the step ends, and all it started', until(lambda: not any(map(alive, its))), list(map(alive, its)))
        src = open(os.path.join(ROOT, 'py_router', 'autoroute.py'), encoding='utf-8').read()
        at = src.index("if kind == 'bus':\n            # (its progress events")
        check('5. autoroute.py gives its bus step its own number', "env['BUS_STEP_PID'] = str(os.getpid())" in src[at:at + 700])
    finally:
        for pid in all_:
            if alive(pid):
                try:
                    os.kill(pid, signal.SIGKILL)
                except OSError:
                    pass
    print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
