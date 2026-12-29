#!/usr/bin/env python3
"""A KiCad process that never started says nothing of the board it was given. Under load Windows ends one before its first line (a library that
would not start, no memory: exit codes 0xC0000142, 0xC0000017, 0xC000012D), and the refill of that board was then remembered as failed for the
rest of the run, which went on with our own model of the pours. It is asked again, three times in all, and not remembered; a board that KiCad
itself refuses is, as before."""
import contextlib
import io
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))

import kicad_exact_fill as KF                                   # noqa: E402

BOARD = os.path.join(HERE, '..', 'kicad_files', 'splitflap_driver.kicad_pcb')
FAILS = []


def expect(ok, what):
    print(('  ok   ' if ok else '  FAIL ') + what)
    FAILS.extend([] if ok else [what])


def asked(codes):
    """(how often KiCad was asked, the status of the refill, what was said) where its processes end with CODES, one after the other"""
    calls, said = [], io.StringIO()

    def child(board_file, tmpdir, timeout, project_from=None, bare=False):
        rc = codes[min(len(calls), len(codes) - 1)]
        calls.append(rc)
        return (board_file if rc == 0 else None), subprocess.CompletedProcess([], rc, '', '')
    was, KF._filled_copy = KF._filled_copy, child
    try:
        with contextlib.redirect_stdout(said):
            _islands, status = KF.refill_islands_ex(BOARD)
    finally:
        KF._filled_copy = was
    return len(calls), status, said.getvalue()


def main():
    if KF._no_kicad():
        print('SKIP: no KiCad here')
        return 77
    KF.time.sleep = lambda _s: None
    KF._REFILL_FAILED.clear()
    n, status, said = asked([0xC0000142, 0xC000012D, 0])
    expect(n == 3 and status.ok, f'started at the third try: its fill counts ({n} tries, {status})')
    expect('0xC0000142' in said and said.count('once more') == 2, f'and each try that failed is said ({said.strip()!r})')
    KF._REFILL_MEMO.clear()
    n, status, said = asked([0xC0000017 - 2 ** 32])
    expect(n == 3 and not status.ok and 'three times' in said, f'never started: given up after three ({n} tries, {status})')
    n, status, _said = asked([0])
    expect(n == 1 and status.ok, f'...and the same board is asked again the next time ({n} tries, {status})')
    KF._REFILL_MEMO.clear()
    n, status, _said = asked([1])
    n2, status2, _said = asked([0])
    expect(n == 1 and n2 == 0 and not status2.ok, f'a board that KiCad refuses is asked once and remembered ({n} and {n2} tries, {status2})')
    print(f'FAIL: {len(FAILS)}' if FAILS else 'PASS: a child that did not start')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
