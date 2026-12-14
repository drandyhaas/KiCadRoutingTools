#!/usr/bin/env python3
"""kicad_routing_plugin/app_nap.py: no App Nap while a GUI job runs (an NSProcessInfo activity held), and never a
raise into KiCad.

1. OFF macOS it is a no-op: begin gives None, end(None), awake, keep_awake, hold / release and hold_for_process do
   nothing and say nothing.
2. WHERE THE RUNTIME CANNOT BE HAD (its library fails to load): every call a no-op, never raising, and said ONCE.
3. ON macOS the pairs pair: begin holds an activity the system lists as this process's power assertion under the
   reason given, and end takes it away; ACTIVE counts them back to 0; awake / keep_awake end theirs in `finally` (a
   raise inside too); hold keeps one activity on a tab however often a job starts, release ends it, a second release
   does nothing; hold_for_process holds one for the process, once.
"""
import contextlib
import importlib
import io
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT]

FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if detail and not ok else ''), flush=True)
    if not ok:
        FAILS.append(name)


def fresh():
    import kicad_routing_plugin.app_nap as m
    return importlib.reload(m)


def assertions(reason):
    out = subprocess.run(['pmset', '-g', 'assertions'], capture_output=True, text=True).stdout
    return [ln for ln in out.splitlines() if f'pid {os.getpid()}(' in ln and reason in ln]


class Tab:
    pass


def main():
    print("1. off macOS: a no-op")
    real = sys.platform
    sys.platform = 'linux'
    try:
        A = fresh()
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            tok = A.begin('x')
            A.end(tok)
            with A.awake('x') as t2:
                pass
            got = A.keep_awake('x')(lambda v: v * 2)(21)
            tab = Tab()
            A.hold(tab, 'x')
            A.release(tab)
            pt = A.hold_for_process('x')
        check("begin gives None, awake yields None, keep_awake runs the function",
              tok is None and t2 is None and got == 42 and pt is None)
        check("nothing held, nothing said", A.ACTIVE == 0 and buf.getvalue() == '', buf.getvalue())
    finally:
        sys.platform = real

    print("2. the runtime cannot be had")
    import ctypes
    A = fresh()
    real_load = ctypes.cdll.LoadLibrary

    def broken(*_a, **_k):
        raise OSError('no libobjc here')
    if sys.platform == 'darwin':
        ctypes.cdll.LoadLibrary = broken
        try:
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                ok = True
                try:
                    t1 = A.begin('x')
                    t2 = A.begin('y')
                    A.end(t1)
                    with A.awake('z'):
                        pass
                except Exception:                                  # noqa: BLE001
                    ok = False
            check("no call raises, every begin gives None", ok and t1 is None and t2 is None)
            said = [ln for ln in buf.getvalue().splitlines() if ln.strip()]
            check("said once", len(said) == 1 and 'App Nap' in said[0], said)
        finally:
            ctypes.cdll.LoadLibrary = real_load
    else:
        print("  (not macOS: the runtime is never loaded; section 1 covers it)")

    print("3. on macOS the pairs pair")
    if sys.platform != 'darwin':
        print("  (not macOS: nothing to pair)")
    else:
        A = fresh()
        reason = f'krt test {os.getpid()}'
        tok = A.begin(reason)
        check("begin holds an activity", bool(tok) and A.ACTIVE == 1, (tok, A.ACTIVE))
        check("...that the system lists for this process under its reason", len(assertions(reason)) == 1,
              assertions(reason))
        A.end(tok)
        check("end takes it away", A.ACTIVE == 0 and not assertions(reason), assertions(reason))
        try:
            with A.awake(reason + ' w'):
                inside = A.ACTIVE
                raise RuntimeError('a job that fails')
        except RuntimeError:
            pass
        check("awake ends its activity in finally, a raise inside too",
              inside == 1 and A.ACTIVE == 0 and not assertions(reason + ' w'))
        seen = []
        f = A.keep_awake(reason + ' k')(lambda: seen.append(A.ACTIVE) or 'done')
        check("keep_awake holds one for the call", f() == 'done' and seen == [1] and A.ACTIVE == 0)
        tab = Tab()
        A.hold(tab, reason + ' h')
        A.hold(tab, reason + ' h')
        check("hold: one activity on a tab however often a job starts", A.ACTIVE == 1
              and len(assertions(reason + ' h')) == 1)
        A.release(tab)
        A.release(tab)
        check("release ends it; a second release does nothing", A.ACTIVE == 0 and not assertions(reason + ' h'))
        p1 = A.hold_for_process(reason + ' p')
        p2 = A.hold_for_process(reason + ' p')
        check("hold_for_process: one, once", p1 and p1 == p2 and A.ACTIVE == 1
              and len(assertions(reason + ' p')) == 1)

    print()
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s): " + '; '.join(FAILS))
        return 1
    print("PASSED")
    return 0


if __name__ == '__main__':
    sys.exit(main())
