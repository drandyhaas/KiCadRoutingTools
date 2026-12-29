#!/usr/bin/env python3
"""A gate that needs pcbnew or wx starts in KiCad's Python through one function.

Over a hundred gates each had a list of KiCad's pythons and a loop of their own,
in forty versions: some knew no versioned Windows install, most ignored
KICAD_PYTHON. tests/gui_parity/under_kicad.py is the one function now:

  1. with a python that has the modules it hands on the gate's arguments, the
     python it was started with and the exit code;
  2. where there is none it ends with 77 and SKIP, or with the gate's own code
     and NOT RUN, which no reader takes for a pass.

    python3 tests/test_gates_start_in_kicads_python.py
"""
import os
import subprocess
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
GATES = os.path.join(TESTS, 'gui_parity')
FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if not ok and detail else ''))
    if not ok:
        FAILS.append(name)


GATE = '''import os, sys
sys.path.insert(0, {gates!r})
from under_kicad import HOST_PYTHON, under_kicad
under_kicad(__file__{more})
import pcbnew
print('RAN', sys.argv[1:], HOST_PYTHON, pcbnew.MARK)
sys.exit(int(sys.argv[1]))
'''


def run(gate, *args, **env):
    return subprocess.run([sys.executable, gate, *args], capture_output=True, text=True, encoding='utf-8',
                          env={k: v for k, v in dict(os.environ, **env).items() if v is not None}, timeout=120)


def main():
    with tempfile.TemporaryDirectory(prefix='under_kicad_') as d:
        for name, more in (('skips', ''), ('refuses', ", 'pcbnew', missing=2")):
            with open(os.path.join(d, name + '.py'), 'w', encoding='utf-8') as f:
                f.write(GATE.format(gates=GATES, more=more))
        # A python without the modules, on a machine with no KiCad: each import of them fails, and so does each search.
        block = os.path.join(d, 'none')
        for name in ('pcbnew', 'wx'):
            os.makedirs(block, exist_ok=True)
            with open(os.path.join(block, name + '.py'), 'w', encoding='utf-8') as f:
                f.write("raise ImportError('blocked')\n")

        if os.name != 'nt':
            print('1. a python that has them')
            has = os.path.join(d, 'has')
            os.makedirs(has)
            for name in ('pcbnew', 'wx'):
                with open(os.path.join(has, name + '.py'), 'w', encoding='utf-8') as f:
                    f.write("MARK = 'the stand-in'\n")
            stand_in = os.path.join(d, 'python_of_kicad')
            with open(stand_in, 'w', encoding='utf-8') as f:
                f.write(f'#!/bin/sh\nPYTHONPATH="{has}" exec "{sys.executable}" "$@"\n')
            os.chmod(stand_in, 0o755)
            r = run(os.path.join(d, 'skips.py'), '5', 'a b', PYTHONPATH=block, KICAD_PYTHON=stand_in, KRT_HOST_PYTHON=None)
            want = f"RAN ['5', 'a b'] {sys.executable} the stand-in"
            check('the gate runs there with its arguments and knows the python it was started with', want in r.stdout, r.stdout + r.stderr[-600:])
            check('...and its exit code is the gate\'s', r.returncode == 5, str(r.returncode))

        print('2. no such python anywhere')
        for name, code, word in (('skips', 77, 'SKIP: no python with pcbnew and wx'), ('refuses', 2, 'NOT RUN: no python with pcbnew')):
            r = run(os.path.join(d, name + '.py'), '0', PYTHONPATH=block, KICAD_PYTHON=None, PYTHON_WITH_PCBNEW_FOUND=None)
            check(f'{name}: exit {code}, and says so', r.returncode == code and word in r.stdout and 'RAN' not in r.stdout,
                  f'{r.returncode} {r.stdout[-300:]} {r.stderr[-300:]}')
    print(f"\n{'FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS'}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
