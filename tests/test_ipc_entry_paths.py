#!/usr/bin/env python3
"""The plugin's entry point, as KiCad launches it, finds the engine.

KiCad runs `kicad_routing_plugin/ipc_entry.py` with the plugin venv's python,
from wherever it likes. The entry reads the board (`kicad_parser`, in
py_router/ since the #522 layout) before it imports the dialog, whose module
is what put py_router on sys.path -- so in KiCad 11.0.0-rc1's GUI the
plugin died on `No module named 'kicad_parser'` before any window opened.
The gates never saw it: they set up their own path.

The entry module is loaded in an ISOLATED interpreter (-I: no PYTHONPATH, no
user site, no script dir) from another directory, its main() not called;
then the modules it and the dialog read must import: kicad_parser,
kicad_ipc_adapter, routing_defaults (py_router), and the placement package
(py_placer).
"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENTRY = os.path.join(ROOT, 'kicad_routing_plugin', 'ipc_entry.py')

PROBE = r"""
import importlib.util, sys
spec = importlib.util.spec_from_file_location('ipc_entry', sys.argv[1])
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
bad = []
for name in ('kicad_parser', 'kicad_ipc_adapter', 'routing_defaults', 'placement'):
    try:
        __import__(name)
    except ImportError as e:
        bad.append(f'{name}: {e}')
print('IMPORT FAILED: ' + '; '.join(bad) if bad else 'ALL IMPORT')
sys.exit(1 if bad else 0)
"""


def main():
    with tempfile.TemporaryDirectory() as elsewhere:
        r = subprocess.run([sys.executable, '-I', '-c', PROBE, ENTRY],
                           capture_output=True, text=True, cwd=elsewhere)
    out = (r.stdout + r.stderr).strip()
    ok = r.returncode == 0 and 'ALL IMPORT' in out
    print(('  [ok] ' if ok else '  [FAIL] ')
          + 'loading ipc_entry puts the engine on sys.path: ' + out[-400:])
    print('ALL OK' if ok else '1 FAILED')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
