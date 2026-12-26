#!/usr/bin/env python3
"""The plugin's StdoutRedirector outlives the print() at work on it (gui_utils).

A tab's worker tells the UI thread that it is through and then puts the old sys.stdout back. A print() of the UI thread
may be at work on the worker's redirector just then, and in the Python KiCad ships it holds no reference of its own to
it: the object went between two writes of that one print, and KiCad with it. Here one thread does both, so it happens
every time: the callback of the first write puts the old stdout back.

Run by this Python, which shows that the redirector is held after the write and let go once the thread writes elsewhere,
and by KiCad's where there is one: a newer Python holds the reference itself and cannot show the crash.

  python3 tests/test_stdout_redirector_lifetime.py
"""
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CODE = '''
import gc, sys, threading, weakref
src = open(sys.argv[1], encoding='utf-8').read()
ns = {'threading': threading}
exec(src[src.index('_log_notes = []'):src.index('def apply_drc_settings_fix(')]    # (the package itself needs wx;
     + src[src.index('class StdoutRedirector:'):], ns)                             # ipc-migration: the module's last class)
Redirector, plain, got = ns['StdoutRedirector'], sys.stdout, []
def callback(text):
    got.append(text)
    sys.stdout = plain
    gc.collect()
sys.stdout = Redirector(callback, Redirector(lambda text: None, None))      # (a tab's log over its worker's)
held = weakref.ref(sys.stdout)
print('one', 'two', 'three')
assert got == ['one', ' ', 'two', ' ', 'three', chr(10)], got
assert held() is not None, 'let go while a print may still be at work on it'
Redirector(lambda text: None, None).write('x')
assert held() is None, 'held for good'
print('HELD THROUGH THE PRINT')
'''


def main():
    sys.path.insert(0, os.path.join(ROOT, 'py_router'))
    from kicad_locate import kicad_python_candidates
    pythons = [sys.executable] + [p for p in kicad_python_candidates() if p and os.path.isfile(p)][:1]
    bad = 0
    for py in pythons:
        r = subprocess.run([py, '-c', CODE, os.path.join(ROOT, 'kicad_routing_plugin', 'gui_utils.py')],
                           capture_output=True, text=True, timeout=60)
        good = r.returncode == 0 and 'HELD THROUGH THE PRINT' in r.stdout
        bad += not good
        print(('ok   ' if good else 'FAIL ') + py + ('' if good else f': exit {r.returncode}\n{r.stderr[-600:]}'))
    print('FAILED' if bad else 'PASSED')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
