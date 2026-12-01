#!/usr/bin/env python3
"""#2097: one parse per copper-layer sweep, not one parse per layer.

`check_complete.py` used to spawn `check_orphan_stubs.py --layer <name>` once
per declared copper layer. The detector already scans every (net, layer) pair
in one pass, so only the file parse and the interpreter startup were repeated.
`--layer all` now does that in a single parse and prints one machine-readable
`LAYER <name>: <count>` line per declared layer; `check_complete.py` rebuilds
its per-layer exit map from those lines.

Checks, on an in-repo board:
  1. the direct detector's per-layer orphan counts (one call per layer);
  2. the `--layer all` CLI prints the same counts in the same declared order;
  3. its exit code is 1 iff some layer has orphans, else 0 (both branches);
  4. a missing board exits outside {0,1} with PARSE_FAILED, and the mapping
     helper marks EVERY layer failed for a bad exit code or a missing layer;
  5. the batch path parses the board exactly once.

    python3 tests/test_2097_orphan_stub_batch.py
"""
import contextlib
import io
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'py_tools'))

import check_complete                                            # noqa: E402
import check_orphan_stubs as cos                                 # noqa: E402
from kicad_parser import parse_kicad_pcb                         # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'flat_hierarchy.kicad_pcb')
LINE = re.compile(r'^LAYER (\S+): (\d+)$')
FAILED = []


def check(ok, what):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}")
    if not ok:
        FAILED.append(what)


def cli(board):
    """Run the real CLI as a subprocess, with the strict-parse env check_complete uses."""
    env = dict(os.environ, KRT_NO_BANNER='1')
    p = subprocess.run(
        [sys.executable, os.path.join('py_tools', 'check_orphan_stubs.py'),
         board, '--layer', 'all'],
        cwd=ROOT, capture_output=True, text=True, env=env)
    return p.returncode, p.stdout + p.stderr


def call_main(argv):
    """Invoke main() in-process; return (exit code, captured stdout)."""
    saved = sys.argv
    sys.argv = ['check_orphan_stubs.py'] + list(argv)
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            cos.main()
        code = 0
    except SystemExit as exc:
        code = exc.code
    finally:
        sys.argv = saved
    return code, buf.getvalue()


def main():
    if not os.path.isfile(BOARD):
        print(f"BROKEN TEST: fixture {BOARD} missing")
        return 2
    pcb = parse_kicad_pcb(BOARD)
    declared = list(pcb.board_info.copper_layers or [])
    check(bool(declared), "fixture declares copper layers (else the sweep is empty)")

    print("1/3. direct detector counts and the --layer all CLI agree")
    expected = {}
    for ly in declared:
        found = cos.find_orphan_stubs(BOARD, None, ly)
        expected[ly] = sum(len(pts) for layers in found.values()
                           for pts in layers.values())
    rc, out = cli(BOARD)
    matches = [LINE.match(ln.strip()) for ln in out.splitlines()
               if LINE.match(ln.strip())]
    order = [m.group(1) for m in matches]
    counts = {m.group(1): int(m.group(2)) for m in matches}
    check(order == declared, f"layer order {order} == declared {declared}")
    check(counts == expected, f"counts {counts} == direct detector {expected}")
    check(rc == (1 if any(expected.values()) else 0),
          f"exit {rc} == 1 iff any count non-zero (counts {expected})")

    print("3b. a non-zero count maps to exit 1 (both exit branches exercised)")
    orig_counts = cos.batch_layer_counts
    cos.batch_layer_counts = lambda pcb_data, net: (list(declared),
                                                    {declared[0]: 1})
    try:
        rc2, out2 = call_main([BOARD, '--layer', 'all'])
    finally:
        cos.batch_layer_counts = orig_counts
    check(rc2 == 1, f"non-zero count -> exit 1 (got {rc2})")
    check(f"LAYER {declared[0]}: 1" in out2, "the non-zero LAYER line is printed")

    print("4. a missing board fails closed and check_complete marks every layer")
    bogus = os.path.join(tempfile.mkdtemp(), 'no_such_board.kicad_pcb')
    rc3, out3 = cli(bogus)
    check(rc3 not in (0, 1), f"missing board exit {rc3} outside {{0,1}}")
    check('PARSE_FAILED' in out3, "missing board prints PARSE_FAILED")
    _hits, ran, exits = check_complete._orphan_stub_batch_result(out3, rc3, declared)
    check(ran == declared, f"ran == declared layers ({ran})")
    check(all(v == rc3 for v in exits.values()),
          f"bad exit {rc3} mapped to every layer ({exits})")
    _hits, _ran, missing_exits = check_complete._orphan_stub_batch_result(
        '', 0, declared)
    check(all(v == 2 for v in missing_exits.values()),
          f"missing LAYER lines with a 0 exit still fail closed ({missing_exits})")

    print("5. batch path parses the board exactly once")
    calls = []
    orig_load = cos.load_pcb_data

    def counting(filename):
        calls.append(filename)
        return orig_load(filename)

    cos.load_pcb_data = counting
    try:
        rc4, out4 = call_main([BOARD, '--layer', 'all'])
    finally:
        cos.load_pcb_data = orig_load
    check(len(calls) == 1, f"load_pcb_data called once (got {len(calls)})")
    check(rc4 in (0, 1), f"batch exit still a verdict ({rc4})")
    check(sum(1 for ln in out4.splitlines() if LINE.match(ln.strip()))
          == len(declared), "one LAYER line per declared layer")

    print(f"\n{'FAILED: ' + str(len(FAILED)) if FAILED else 'ALL PASS'}")
    return 1 if FAILED else 0


if __name__ == '__main__':
    sys.exit(main())
