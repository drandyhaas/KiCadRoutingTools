#!/usr/bin/env python3
"""A new run clears old work folders away, but none that is still being written to (autoroute_gui._prune_workdirs).

The Autorouter tab, the Bus tab and the lattice on the Fanout tab give each run a folder in the temp directory and keep
the newest few. They were told apart by the date of the folder alone, which a long step does not touch while it writes
further down: with two KiCad windows open the runs of one deleted the folder a step of the other was at work in.

    python3 -X utf8 tests/gui_parity/test_work_folder_in_use.py
"""
import os
import sys
import tempfile
import time

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
FAILURES = []


def check(cond, what, detail=''):
    print(('  ok    %s' if cond else '  FAIL  %s  -- ' + str(detail)) % what)
    if not cond:
        FAILURES.append(what)


def main():
    try:
        import wx  # noqa: F401
    except ImportError:
        import subprocess
        from kicad_exact_fill import find_kicad_python
        kpy = find_kicad_python()
        if kpy is None or os.path.realpath(kpy) == os.path.realpath(sys.executable):
            print('SKIP: no python with wx found')
            return 77
        return subprocess.run([kpy, '-X', 'utf8', os.path.abspath(__file__)]).returncode
    for p in ('', 'py_placer', 'py_tools'):
        sys.path.insert(0, os.path.join(REPO, p))
    from kicad_routing_plugin.autoroute_gui import _prune_workdirs
    with tempfile.TemporaryDirectory() as tmp:
        was, tempfile.tempdir = tempfile.tempdir, tmp
        try:
            now = time.time()

            def folder(name, age, written):
                """a work folder last changed AGE hours ago, a log two levels down written WRITTEN hours ago"""
                d = os.path.join(tmp, name)
                os.makedirs(os.path.join(d, 'routed.autoroute', 'step03'))
                log = os.path.join(d, 'routed.autoroute', 'step03', 'events.jsonl')
                with open(log, 'w', encoding='utf-8') as f:
                    f.write('{}\n')
                os.utime(log, (now - 3600 * written,) * 2)
                os.utime(d, (now - 3600 * age,) * 2)

            folder('krt_run_newest', 2, 2)
            folder('krt_run_second', 3, 3)
            folder('krt_run_old', 5, 4)
            folder('krt_run_at_work', 6, 0.01)      # (begun long ago, its step writing now)
            folder('other_old', 9, 9)
            _prune_workdirs(2, prefix='krt_run_')
            left = sorted(os.listdir(tmp))
            check('krt_run_newest' in left and 'krt_run_second' in left, 'the newest two are kept', left)
            check('krt_run_old' not in left, 'an old one nobody writes to is removed', left)
            check('krt_run_at_work' in left, 'the one a run is at work in stays', left)
            check('other_old' in left, "a folder of another name is not looked at", left)
        finally:
            tempfile.tempdir = was
    print('ALL PASS' if not FAILURES else f'{len(FAILURES)} FAILURE(S): {FAILURES}')
    return 1 if FAILURES else 0


if __name__ == '__main__':
    sys.exit(main())
