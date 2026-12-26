#!/usr/bin/env python3
"""Stop ends a CLI child with EVERY process it started (child_run.stop_tree), whatever group each is in: the Autorouter,
Bus and QFN lattice tabs all stop their child by it.

A stage may have a session of its own -- the bus step's captures, so that each can be stopped by itself -- and a signal
to the child's process group does not reach it: with the child gone it ran on, minutes long, with nothing left to stop
it. The child here starts a grandchild in its own session, one in a session of its own, and one there that lets SIGTERM
pass; after stop() all are gone, the last by the SIGKILL that follows, and the tab need not look at its child again.

    python3 tests/test_stop_ends_the_whole_tree.py
"""
import os
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router')]

CHILD = r"""
import os, subprocess, sys, time
sleeper = 'import time; time.sleep(600)'
deaf = 'import signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); print("deaf", flush=True); time.sleep(600)'
none = dict(stderr=subprocess.DEVNULL)           # (its console a file of its own, as a stage's is)
ps = [subprocess.Popen([sys.executable, '-c', sleeper], stdout=subprocess.DEVNULL, **none),
      subprocess.Popen([sys.executable, '-c', sleeper], stdout=subprocess.DEVNULL, start_new_session=True, **none),
      subprocess.Popen([sys.executable, '-c', deaf], stdout=subprocess.PIPE, start_new_session=True, **none)]
ps[2].stdout.readline()
print('PIDS', os.getpid(), *(p.pid for p in ps), flush=True)
time.sleep(600)
"""


def alive(pid):
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def main():
    if os.name == 'nt':
        print('SKIP: taskkill /T follows the parents itself')
        return 77
    from kicad_routing_plugin.child_run import ChildProcess
    child = ChildProcess([sys.executable, '-c', CHILD], tempfile.gettempdir()).start()
    pids, t0 = [], time.time()
    while not pids and time.time() - t0 < 60:
        for line in child.drain()[0]:
            if line.startswith('PIDS '):
                pids = [int(x) for x in line.split()[1:]]
        time.sleep(0.05)
    if len(pids) != 4 or not all(map(alive, pids)):
        raise AssertionError(f'BROKEN TEST: the child and its three did not start ({pids})')
    child.stop()
    # (the child itself read to its end, as the tab's timer does -- and then not looked at any more)
    until = time.time() + 30
    while not child.drain()[1] and time.time() < until:
        time.sleep(0.05)
    while any(map(alive, pids)) and time.time() < until:
        time.sleep(0.1)
    left = [n for n, p in zip(('the child', 'its own in its session', 'its own in another session',
                               'its own that lets SIGTERM pass'), pids) if alive(p)]
    for p in pids:
        try:
            os.kill(p, 9)
        except OSError:
            pass
    if left:
        print(f'FAIL: still running after Stop: {", ".join(left)}')
        return 1
    print('PASS: Stop ended the child and all it started, two of them in sessions of their own')
    return 0


if __name__ == '__main__':
    sys.exit(main())
