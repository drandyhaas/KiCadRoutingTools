#!/usr/bin/env python3
"""A gate that needs pcbnew or wx starts in KiCad's Python through one function.

Over a hundred gates each had a list of KiCad's pythons and a loop of their own,
in forty versions: some knew no versioned Windows install, most ignored
KICAD_PYTHON. tests/gui_parity/under_kicad.py is the one function now:

  1. no gate looks for KiCad's python itself (the old text is the control);
  2. with a python that has the modules it hands on the gate's arguments, the
     python it was started with and the exit code;
  3. where there is none it ends with 77 and SKIP, or with the gate's own code
     and NOT RUN, which no reader takes for a pass.

    python3 tests/test_gates_start_in_kicads_python.py
"""
import glob
import os
import re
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


#: A list of KiCad's pythons, or a search or a restart that is not the function's.
OWN = re.compile(r'KICAD_PYTHONS|kicad_python_candidates|find_kicad_python|reexec_into_kicad|os\.exec|Python\.framework')
#: The function; the runner, which lays out the KiCad it is told to use; and the
#: gate that has a half to run without KiCad's python and so asks for itself.
MAY = {'under_kicad.py', 'run_gui_parity.py', 'test_engine_kwarg_parity.py'}
OLD = "KICAD_PYTHONS = [\n    '/usr/bin/python3',\n]\n"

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
    print('1. no gate looks for KiCad\'s python itself')
    check('control: the old list is seen', bool(OWN.search(OLD)))
    own, through = [], 0
    for path in sorted(glob.glob(os.path.join(GATES, '*.py'))):
        with open(path, encoding='utf-8') as f:
            text = f.read()
        if os.path.basename(path) not in MAY:
            through += 'under_kicad(__file__' in text
            own += [f'{os.path.basename(path)}: {m.group(0)}' for m in OWN.finditer(text)]
    check('the scan reached the gates', through >= 100, f'{through} start through the function')
    check('none has a search of its own', not own, '; '.join(own[:8]))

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
            print('2. a python that has them')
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

        print('3. no such python anywhere')
        for name, code, word in (('skips', 77, 'SKIP: no python with pcbnew and wx'), ('refuses', 2, 'NOT RUN: no python with pcbnew')):
            r = run(os.path.join(d, name + '.py'), '0', PYTHONPATH=block, KICAD_PYTHON=None, PYTHON_WITH_PCBNEW_FOUND=None)
            check(f'{name}: exit {code}, and says so', r.returncode == code and word in r.stdout and 'RAN' not in r.stdout,
                  f'{r.returncode} {r.stdout[-300:]} {r.stderr[-300:]}')
    print(f"\n{'FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS'}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
