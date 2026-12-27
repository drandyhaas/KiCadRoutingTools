#!/usr/bin/env python3
"""A bus step that routed every bus leaves one board, OUT (awx/route_bus.py: tidy, --keep-work).

  python3 tests/test_bus_step_tidy.py

The step's stages hand one another boards in OUT's work directory, a hundred of them on a large board. No routing here: the
step's own body is a stand-in that leaves such a directory.

1. every bus routed: of the work directory the logs, the events and the summaries stay, each where it was, and no board, model or
   empty directory; OUT and its project beside it are untouched;
2. the same with keep_work: everything stays;
3. a step that left a bus unrouted: everything stays;
4. a link in the work directory goes, and what it points to stays;
5. the command line hands --keep-work on.
"""
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import route_bus as rb  # noqa: E402

BAD, NCHK = [], [0]
RECORDS = ['summary.json', 'events.jsonl', 'U1-U2.summary.json', 'U1-U2.bus/group.log', 'U1-U2.bus/solo/U2/bus.log', 'U1-U2.bus/solo/U2/bus.bus/U1-U2.summary.json']
REST = ['legs.kicad_pcb', 'legs.kicad_pro', 'U1-U2.kicad_pcb', 'U1-U2.bus/caps/U2.ends.pkl', 'U1-U2.bus/group/group.json', 'U1-U2.bus/group/shared_field.kicad_pcb',
        'U1-U2.bus/solo/U2/bus.bus/run/r1/solve.json']


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def files(d):
    return sorted(os.path.relpath(os.path.join(p, f), d) for p, _s, fs in os.walk(d) for f in fs)


def run(code, link=False, **kw):
    """(the files of OUT's directory after a step whose body ends with `code`, its directories, the directory a link in it points to)"""
    with tempfile.TemporaryDirectory() as td:
        board, d = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'o')
        os.makedirs(d)
        away = os.path.join(td, 'away')
        os.makedirs(away)
        open(os.path.join(away, 'board.kicad_pcb'), 'w').close()

        def body(_board, out, work, *_a, **_k):
            for f in [out, out.replace('.kicad_pcb', '.kicad_pro')] + [os.path.join(work, f) for f in RECORDS + REST]:
                os.makedirs(os.path.dirname(f), exist_ok=True)
                with open(f, 'w') as fh:
                    fh.write('x')
            if link:
                os.symlink(away, os.path.join(work, 'src'))
            return code, []
        was, pairs = rb._route_buses, rb.class_pairs_setting
        rb._route_buses, rb.class_pairs_setting = body, lambda *_a: ''
        try:
            got = rb.route_buses(board, os.path.join(d, 'bus.kicad_pcb'), log=lambda *_a: None, **kw)
        finally:
            rb._route_buses, rb.class_pairs_setting = was, pairs
        return got[0], files(d), sorted(s for _p, ss, _f in os.walk(d) for s in ss), os.listdir(away)


OUT = ['bus.kicad_pcb', 'bus.kicad_pro']
ALL = sorted(OUT + ['bus.bus/' + f for f in RECORDS + REST])
code, got, dirs, _a = run(0)
check('1. every bus routed: OUT, its project and the records', code == 0 and got == sorted(OUT + ['bus.bus/' + f for f in RECORDS]), got)
check('1. ...and no empty directory', dirs == ['U1-U2.bus', 'U2', 'bus.bus', 'bus.bus', 'solo'], dirs)
check('2. keep_work: everything', run(0, keep_work=True)[1] == ALL)
check('3. a bus unrouted: everything', run(1)[:2] == (1, ALL))
if hasattr(os, 'symlink') and os.name != 'nt':
    _c, got, dirs, away = run(0, link=True)
    check('4. a link goes, what it points to stays', 'src' not in dirs and away == ['board.kicad_pcb'], (dirs, away))
told = {}
was, argv = rb.route_buses, sys.argv
rb.route_buses = lambda *_a, **kw: told.update(kw) or (0, [])
rb.HANDED_ON.add(os.path.abspath('o.kicad_pcb'))
for flag in ([], ['--keep-work']):
    sys.argv = ['route_bus.py', os.path.abspath(__file__), 'o.kicad_pcb'] + flag
    try:
        rb.main()
    except SystemExit:
        pass
    check(f'5. the command line {" ".join(flag) or "without it"}', told.get('keep_work') is bool(flag), told)
rb.route_buses, sys.argv = was, argv

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
