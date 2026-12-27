#!/usr/bin/env python3
"""A bus none of whose lanes was laid because the stage that lays them died says so, and of what (#2277).

  python3 tests/test_bus_says_why_no_lane.py

awx/route_lanes.py, which lays a bus's lanes in a process of its own, could not be read by an older Python. No lane was laid,
and all the console had of it was "exit 0 after 28 s"; the error stood in a log three folders down.

1. (whole_route.last_words) the last line of a stage's log with anything on it is the error it died of; an empty log is said
   to be one.
2. (negotiated_buses._run_all) the line on the console that a bus has ended gives its grade; without one, why it has no lane.
"""
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import negotiated_buses as NB                                            # noqa: E402
import whole_route as WR                                                 # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'))


with tempfile.TemporaryDirectory() as td:
    broken, log = os.path.join(td, 'stage.py'), os.path.join(td, 'stage.log')
    with open(broken, 'w') as f:
        f.write('print("on the way")\nraise ValueError("the reason")\n')
    WR.run([broken], dict(os.environ), log_path=log, own_process=True)
    check('1. a stage that died: its error', WR.last_words(log) == 'ValueError: the reason', WR.last_words(log))
    open(os.path.join(td, 'empty.log'), 'w').close()
    check('1. an empty log, or none', WR.last_words(os.path.join(td, 'empty.log')) == WR.last_words(os.path.join(td, 'none.log')) == 'it said nothing',
          WR.last_words(os.path.join(td, 'empty.log')))

    grade = 'BUS U1->U2 K=8 lanes=8/8'
    said = []
    say = lambda *lines: [sys.executable, '-c', 'print(' + repr('\n'.join(lines)) + ')']                     # noqa: E731
    none = f'  {WR.NO_LANE}SyntaxError: that line'
    jobs = [(k, argv, dict(os.environ), os.path.join(td, k + '.log'))
            for k, argv in (('laid', say(none, 'then once more', grade)), ('died', say('=== round 1', none, '  nothing laid')), ('mute', say('=== round 1')))]
    codes = NB._run_all(jobs, said.append, {k: ('S', k) for k, *_job in jobs})
    line = {k: next(ln for ln in said if ln.strip().startswith(k + ':')) for k in codes}
    check('2. a bus that was laid, if only the second time: its grade', line['laid'].endswith(grade), line['laid'])
    check('2. one with no lane: the error the stage died of', line['died'].endswith(none.strip()), line['died'])
    check('2. one whose log says neither: its exit alone', line['mute'].endswith(' s'), line['mute'])

print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
sys.exit(1 if BAD else 0)
