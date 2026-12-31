#!/usr/bin/env python3
"""Each line a step prints stands in a file beside its log as well, behind the time, the processor time and the wait since the
line before it; the log itself is as it was; and what goes wrong with the times stops no step."""
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import step_times  # noqa: E402

LINE = re.compile(r' *(\d+\.\d\d) +(\d+\.\d\d) +(\d+\.\d\d) +(\d+|\?) MB \| (.*)')
STEP = '''
import os, sys, threading, time
sys.path.insert(0, %r)
import step_times
step_times.QUIET = 0.5
def fails(*a, **k):
    raise RuntimeError('no')
%%s
from redo_record import record_invocation
record_invocation()
def works(s):
    t = time.process_time()
    while time.process_time() - t < s:
        pass
def waits():
    time.sleep(1.2)
print('begun', os.environ.get('_KRT_STEP_TIMES'))
works(0.2)
print('worked', end=''); print(' hard')
waits()
print('waited')
sys.stdout.write('two\\nlines\\n')
''' % os.path.join(ROOT, 'py_router')


# a clock that fails once the times are begun, for the module alone
LATER = '''
WHICH = '%s'
class clocks:
    calls = 0
    def __getattr__(self, name):
        clocks.calls += name == WHICH
        return fails if clocks.calls > 2 and name == WHICH else getattr(time, name)
step_times.time = clocks()
'''


def _run(times=None, wrong=''):
    env = {k: v for k, v in os.environ.items() if k not in (step_times.ENV, 'REDO_MANIFEST')}
    if times:
        env[step_times.ENV] = times
    r = subprocess.run([sys.executable, '-c', STEP % wrong], capture_output=True, text=True, env=env)
    assert r.returncode == 0 and not r.stderr, r.stderr
    return r.stdout


def test_each_line_with_what_it_cost_and_the_log_as_it_was():
    assert not step_times.ENV.startswith(('KICAD', 'KRT_'))       # (env_knobs writes those into the log)
    with tempfile.TemporaryDirectory() as d:
        log = _run(os.path.join(d, 'a.times'))
        with open(os.path.join(d, 'a.times'), encoding='utf-8') as f:
            head, *lines = f.read().splitlines()
    assert log == _run()                            # (and the processes a step starts are not told of its file)
    assert head.split() == ['seconds', 'cpu', 'idle', 'memory']
    rows = [LINE.fullmatch(ln).groups() for ln in lines]
    quiet = [r for r in rows if r[4].startswith('... still in ')]
    assert [r[4] for r in rows if r not in quiet] == log.splitlines()
    waits = [r for r in quiet if r[4].startswith('... still in waits < <module>')]
    of = {r[4]: [float(x) for x in r[:3]] for r in rows}
    assert waits and of['waited'][2] + sum(float(r[2]) for r in waits) >= 0.6
    assert of['worked hard'][1] + sum(float(r[1]) for r in quiet) >= 0.15


def test_what_goes_wrong_with_the_times_stops_no_step():
    log = _run()
    with tempfile.TemporaryDirectory() as d:
        assert _run(os.path.join(d, 'no', 'a.times')) == log
        for wrong in ('threading.Thread.start = fails', 'step_times._megabytes = fails', 'step_times._Timed.__init__ = fails',
                      'step_times._Timed._at = fails', LATER % 'process_time', LATER % 'perf_counter'):
            assert _run(os.path.join(d, 'a.times'), wrong) == log, wrong
        _run(os.path.join(d, 'a.times'), 'step_times.start = fails')


if __name__ == '__main__':
    test_each_line_with_what_it_cost_and_the_log_as_it_was()
    test_what_goes_wrong_with_the_times_stops_no_step()
    print('ALL PASS')
