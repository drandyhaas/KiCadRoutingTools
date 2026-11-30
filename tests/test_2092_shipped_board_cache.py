#!/usr/bin/env python3
"""#2092: the board this run ships is parsed once per file version.

The ten end-of-run passes used to re-parse the output file each time they
read it. They now share one signature-keyed cache that re-parses by itself
when a pass rewrites the file; every caller still gets its own board lists.

Checks:
  1. two reads of the same file version call the parser once;
  2. the two boards are independent (mutating one's list cannot touch the
     other's);
  3. a rewritten file is a new version and is parsed again;
  4. the routed board grades exactly as the pre-change baseline did (DRC and
     connectivity counts), so no pass saw stale copper.

    python3 tests/test_2092_shipped_board_cache.py
"""
import json
import os
import re
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import route                                                     # noqa: E402

CACHE_DIR = '/tmp/opencode/krt-002-cache'
CACHE_BOARD = os.path.join(CACHE_DIR, 'flat_hierarchy.kicad_pcb')
OUT = '/tmp/opencode/krt-002-after.kicad_pcb'
DRC_JSON = '/tmp/opencode/krt-002-after-drc.json'
# Recorded on the unmodified tree at be713c55 (see plan 002, step 0).
BASELINE_DRC = {'violations': 0, 'accepted': 1,
                'own_footprint_gaps': 1, 'unverified': 0}
BASELINE_CONNECTED_ISSUES = 0
FAILED = []


def check(ok, what):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}")
    if not ok:
        FAILED.append(what)


def run(cmd):
    p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if p.returncode:
        print(p.stdout[-3000:])
        print(p.stderr[-3000:])
    return p


def cache_checks():
    os.makedirs(CACHE_DIR, exist_ok=True)
    # never cp a bare board: its .kicad_pro sibling travels with it (#441)
    for name in ('flat_hierarchy.kicad_pcb', 'flat_hierarchy.kicad_pro'):
        shutil.copy2(os.path.join(ROOT, 'kicad_files', name),
                     os.path.join(CACHE_DIR, name))

    orig = route.parse_kicad_pcb
    calls = []

    def counting(path, *args, **kwargs):
        calls.append(path)
        return orig(path, *args, **kwargs)

    route._SHIPPED_PARSE_CACHE.clear()
    route.parse_kicad_pcb = counting
    try:
        b1 = route._shipped_board(CACHE_BOARD)
        b2 = route._shipped_board(CACHE_BOARD)
        check(len(calls) == 1,
              f"two reads of one file version parsed once (got {len(calls)})")

        check(b1 is not b2 and b1.segments is not b2.segments
              and b1.vias is not b2.vias,
              "each caller gets its own board and segment/via lists")
        n_segs, n_vias = len(b2.segments), len(b2.vias)
        b1.segments.append('sentinel')
        b1.vias.append('sentinel')
        check(len(b2.segments) == n_segs and len(b2.vias) == n_vias,
              "mutating one board's lists leaves the other's unchanged")

        with open(CACHE_BOARD, 'a', encoding='utf-8') as fh:
            fh.write('\n# krt-002 cache invalidation\n')
        route._shipped_board(CACHE_BOARD)
        check(len(calls) == 2,
              f"a rewritten file is parsed again (got {len(calls)} calls)")
    finally:
        route.parse_kicad_pcb = orig
        route._SHIPPED_PARSE_CACHE.clear()


def parity_checks():
    r = run([sys.executable, 'py_router/route.py',
             os.path.join(ROOT, 'kicad_files', 'flat_hierarchy.kicad_pcb'),
             '--output', OUT])
    check(r.returncode == 0, f"route run exits 0 (got {r.returncode})")
    if r.returncode:
        return

    d = run([sys.executable, 'py_router/check_drc.py', OUT,
             '--quiet', '--json', DRC_JSON])
    check(d.returncode == 0, f"DRC grade exits 0 (got {d.returncode})")
    if d.returncode:
        return
    with open(DRC_JSON, encoding='utf-8') as fh:
        graded = json.load(fh)
    actual_drc = {k: graded.get(k) for k in BASELINE_DRC}
    check(actual_drc == BASELINE_DRC,
          f"DRC counts match baseline {BASELINE_DRC} (got {actual_drc})")

    c = run([sys.executable, 'py_router/check_connected.py', OUT, '--quiet'])
    check(c.returncode == 0,
          f"connectivity grade exits 0 (got {c.returncode})")
    m = re.search(r'FAILED \((\d+) issues\)', c.stdout)
    actual_issues = int(m.group(1)) if m else (0 if 'OK' in c.stdout else -1)
    check(actual_issues == BASELINE_CONNECTED_ISSUES,
          f"connectivity issues match baseline "
          f"{BASELINE_CONNECTED_ISSUES} (got {actual_issues})")


def item_copy_check():
    # flat_hierarchy has no copper, so check item-level copies on a routed
    # board (with its .kicad_pro sibling in place).
    a = route._shipped_board(OUT)
    b = route._shipped_board(OUT)
    if not a.segments:
        check(False, "routed fixture has segments to copy")
        return
    x = b.segments[0].start_x
    a.segments[0].start_x = x + 1.0
    check(b.segments[0].start_x == x,
          "mutating one board's segment item leaves the other's unchanged")
    route._SHIPPED_PARSE_CACHE.clear()


def main():
    cache_checks()
    parity_checks()
    item_copy_check()
    if FAILED:
        print(f"{len(FAILED)} CHECK(S) FAILED")
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
