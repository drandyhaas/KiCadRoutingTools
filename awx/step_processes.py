"""step_processes.py -- THE BUS STEP'S PROCESSES END TOGETHER. A step runs as many: its captures, the ends' search and its copies, a process a bus, a solver of its own beside one. Ended from
outside -- by hand, by a chain's time limit, by a machine short of memory -- it left them behind: nobody told them, two buses that waited for each other went on for hours at two
processors, and the chain that had run them was long over.

  stop         a process ended, and with it all that it started, itself or through another
  told_to_end  the step's own process, asked to end (SIGTERM), ends those first
  with_parent  a stage whose parent is gone ends by itself, whoever ended that one and however: asked at every word that a stage says of what it is at (bus_events)"""
import collections
import contextlib
import os
import signal
import subprocess
import sys

import awx_settings

STEP = 'BUS_STEP_PID'           # the process the whole run belongs to: it alone goes on without its parent, as a run does whose terminal is closed


def below(pid):
    """the processes that process `pid` started and those that they did, by their parents: a group of processes is no sign, some stages have one of their own"""
    of, its = collections.defaultdict(list), [pid]
    with contextlib.suppress(OSError, ValueError):          # (no ps here: none known)
        for ln in subprocess.run(['ps', '-Ao', 'pid=,ppid='], capture_output=True, text=True).stdout.splitlines():
            p, parent = map(int, ln.split()[:2])
            of[parent].append(p)
    for p in its:                                           # (it grows: theirs after them)
        its += of[p]
    return its[1:]


def stop(p):
    """the process `p` (a Popen) ended where it still runs, and with it all below it: a solver left behind goes on for minutes"""
    if p.poll() is not None:
        return
    if os.name == 'nt':
        subprocess.run(['taskkill', '/T', '/F', '/PID', str(p.pid)], capture_output=True)
    else:
        its = below(p.pid)
        p.terminate()
        _tell(its)
    try:
        p.wait(timeout=30)
    except subprocess.TimeoutExpired:
        p.kill()


def _tell(its):
    for pid in its:
        with contextlib.suppress(OSError):
            os.kill(pid, signal.SIGTERM)


def _end(code):
    """this process ended here and now, all below it first"""
    _tell(below(os.getpid()))
    with contextlib.suppress(OSError, ValueError):
        sys.stdout.flush()
    os._exit(code)


def told_to_end():
    """SIGTERM ends this process and all below it. For the step's own process alone: a stage's sits in a solver for minutes, where no word of Python's is heard, and dies of the signal at once as it is"""
    if os.name != 'nt':
        signal.signal(signal.SIGTERM, lambda *_a: _end(128 + signal.SIGTERM))


_PARENT = [os.getppid()]
if hasattr(os, 'register_at_fork'):
    os.register_at_fork(after_in_child=lambda: _PARENT.__setitem__(0, os.getppid()))


def with_parent():
    """A STAGE ENDS WITH THE PROCESS THAT STARTED IT: that gone, this one and all below it end. Not the process the run belongs to (STEP), nor one that no step has started. (Windows gives a process
    its first parent's number for good: there nothing is noticed, and `taskkill /T` ends them)"""
    step = awx_settings.get(STEP)
    if step and step != str(os.getpid()) and os.getppid() != _PARENT[0]:
        _end(1)
