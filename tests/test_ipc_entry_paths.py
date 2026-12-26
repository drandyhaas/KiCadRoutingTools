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

The engine's kicad-cli is the one of the KiCad the plugin talks to, which
alone is sure to read the copies that KiCad writes; one named in KICAD_CLI
before stands, and a KiCad that names none leaves the search to the engine.

It runs with a documents folder that holds no plugin: with the user's own,
each call of KiCad 11's deletes the environment this plugin runs in.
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


CLI = r"""
import importlib.util, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(sys.argv[1])), 'py_router'))
spec = importlib.util.spec_from_file_location('ipc_entry', sys.argv[1])
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
m._log = lambda msg: None
from kicad_oracle import find_kicad_cli
own, other, bad = sys.argv[2], sys.argv[3], []

class KiCad:
    def __init__(self, path): self.path = path
    def get_kicad_binary_path(self, name):
        if self.path is None: raise RuntimeError('not known to this KiCad')
        assert name == 'kicad-cli', name
        return self.path

for what, before, kicad, want in (("the running KiCad's", None, own, own), ('one that is set stands', other, own, other),
                                  ('a KiCad that names none', None, None, None), ('a path with nothing there', None, own + '.gone', None)):
    os.environ.pop('KICAD_CLI', None)
    if before: os.environ['KICAD_CLI'] = before
    m.use_this_kicads_cli(KiCad(kicad))
    if os.environ.get('KICAD_CLI') != want or (want and find_kicad_cli(warn=False) != want):
        bad.append(f'{what}: {os.environ.get("KICAD_CLI")}')
os.environ['KICAD_DOCUMENTS_HOME'] = before = os.path.dirname(own)
m.hide_plugins_from_kicad_cli()
docs = os.environ['KICAD_DOCUMENTS_HOME']
if docs == before or not os.path.isdir(docs) or any('plugins' in d and f for d, _s, f in os.walk(docs)):
    bad.append(f'the documents folder of its children: {docs}')
print('WRONG: ' + '; '.join(bad) if bad else "THE KICAD'S OWN")
sys.exit(1 if bad else 0)
"""


def kicad_cli(elsewhere):
    paths = [os.path.join(elsewhere, n) for n in ('own-kicad-cli', 'other-kicad-cli')]
    for p in paths:
        open(p, 'w').close()
    r = subprocess.run([sys.executable, '-I', '-c', CLI, ENTRY, *paths], capture_output=True, text=True, cwd=elsewhere)
    out = (r.stdout + r.stderr).strip()
    ok = r.returncode == 0 and "THE KICAD'S OWN" in out
    print(('  [ok] ' if ok else '  [FAIL] ') + "the engine's kicad-cli is the running KiCad's: " + out[-400:])
    return ok


def main():
    with tempfile.TemporaryDirectory() as elsewhere:
        cli_ok = kicad_cli(elsewhere)
        r = subprocess.run([sys.executable, '-I', '-c', PROBE, ENTRY],
                           capture_output=True, text=True, cwd=elsewhere)
    out = (r.stdout + r.stderr).strip()
    ok = r.returncode == 0 and 'ALL IMPORT' in out
    print(('  [ok] ' if ok else '  [FAIL] ')
          + 'loading ipc_entry puts the engine on sys.path: ' + out[-400:])
    print('ALL OK' if ok and cli_ok else 'FAILED')
    return 0 if ok and cli_ok else 1


if __name__ == '__main__':
    sys.exit(main())
