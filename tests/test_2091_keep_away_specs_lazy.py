#!/usr/bin/env python3
"""#2091: the keep-away splitter the GUI tabs use is numpy-free.

Both plugin tabs used to get `split_keep_away_specs` from `keep_away`, whose
module scope loads numpy even though splitting needs only `re`. The helper now
lives in `keep_away_specs`; `keep_away` re-exports it so the parser keeps its
call site, and the tabs take the lightweight module directly.

Checks:
  1. the splitter's tokenization is unchanged (`;`/whitespace separators,
     a rule with a gap and `:adjacent` stays one token);
  2. the `keep_away` re-export answers identically for every case;
  3. a subprocess importing only `keep_away_specs` loads no numpy.

    python3 tests/test_2091_keep_away_specs_lazy.py
"""
# The one subprocess below is a cheap importtime probe (milliseconds), not a
# CLI/board run, so this stays in run_all.py --fast.
RUN_ALL_FAST_OK = True

import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import keep_away                                              # noqa: E402
import keep_away_specs                                        # noqa: E402

FAILED = []

CASES = (
    (None, []),
    ("", []),
    ("a; b  c", ["a", "b", "c"]),
    (["/NET_A;/NET_B", " /NET_C"], ["/NET_A", "/NET_B", "/NET_C"]),
    ("/A:/B:0.3:adjacent", ["/A:/B:0.3:adjacent"]),
)


def check(ok, what):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}")
    if not ok:
        FAILED.append(what)


def main():
    print("1. splitter tokenization is unchanged")
    for specs, want in CASES:
        got = keep_away_specs.split_keep_away_specs(specs)
        check(got == want, f"{specs!r} -> {want!r} (got {got!r})")

    print("2. keep_away's re-export agrees for every case")
    for specs, _ in CASES:
        old = keep_away.split_keep_away_specs(specs)
        new = keep_away_specs.split_keep_away_specs(specs)
        check(old == new, f"{specs!r}: both splitters agree ({old!r} vs {new!r})")

    print("3. importing keep_away_specs loads no numpy")
    code = 'import sys; sys.path.insert(0,"py_router"); import keep_away_specs'
    proc = subprocess.run(['python3', '-X', 'importtime', '-c', code],
                          cwd=ROOT, stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, universal_newlines=True)
    numpy_lines = [ln for ln in proc.stderr.splitlines() if 'numpy' in ln]
    check(proc.returncode == 0,
          f"subprocess exits 0 (got {proc.returncode})")
    check(not numpy_lines,
          f"no numpy line in stderr (got {numpy_lines[:3]})")

    print(f"\n{'FAILED: ' + str(len(FAILED)) if FAILED else 'ALL PASS'}")
    return 1 if FAILED else 0


if __name__ == '__main__':
    sys.exit(main())
