#!/usr/bin/env python3
"""The IPC entry gives a PCM install's Rust router its canonical name.

The PCM zip ships every platform's binary under a platform-suffix name
(package_pcm.ALL_BINARIES); `import grid_router` finds only grid_router.so
(.pyd on Windows). Main's root __init__ copies the right one into place for
the SWIG build; the IPC port deleted that file, so the IPC build installed
from its zip in KiCad 11.0.0-rc1 refused every route with "Rust router
module not found". `ipc_entry.resolve_rust_binary` does it now.

On a temp rust_router/ holding every platform-suffix name: the one for this
platform becomes the canonical file, byte for byte; a canonical file already
there is left alone; a directory with no binary for this platform gives None.
"""
import importlib.util
import os
import platform
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
FAILS = []


def check(name, ok, detail=''):
    print(('  [ok] ' if ok else '  [FAIL] ') + name
          + ('' if ok or not detail else '  -- ' + str(detail)))
    if not ok:
        FAILS.append(name)


def main():
    import package_pcm
    spec = importlib.util.spec_from_file_location(
        'ipc_entry_under_test', os.path.join(ROOT, 'kicad_routing_plugin', 'ipc_entry.py'))
    ie = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ie)
    resolve = getattr(ie, 'resolve_rust_binary', None)
    check('ipc_entry has resolve_rust_binary', callable(resolve))
    if not callable(resolve):
        print(f'{len(FAILS)} FAILED')
        return 1
    canon = 'grid_router.pyd' if sys.platform == 'win32' else 'grid_router.so'
    mine = {('darwin', 'arm64'): 'grid_router-macos-arm64.so',
            ('darwin', 'x86_64'): 'grid_router-macos-x86_64.so',
            ('linux', 'x86_64'): 'grid_router-linux-x86_64.so',
            ('win32', 'amd64'): 'grid_router-windows-x86_64.pyd'}.get(
        ('linux' if sys.platform.startswith('linux') else sys.platform,
         platform.machine().lower()))
    if mine is None:
        print('SKIP: no PCM binary is built for this platform')
        return 77
    with tempfile.TemporaryDirectory() as d:
        for name in package_pcm.ALL_BINARIES:
            with open(os.path.join(d, name), 'w') as fh:
                fh.write(name)
        got = resolve(d)
        check(f'{mine} becomes {canon}', got == os.path.join(d, canon)
              and open(os.path.join(d, canon)).read() == mine, got)
        with open(os.path.join(d, canon), 'w') as fh:
            fh.write('dev build')
        resolve(d)
        check('a canonical file already there is left alone',
              open(os.path.join(d, canon)).read() == 'dev build')
    with tempfile.TemporaryDirectory() as d:
        check('no binary for this platform: None', resolve(d) is None)
    print('ALL OK' if not FAILS else f'{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
