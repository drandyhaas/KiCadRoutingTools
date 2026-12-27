#!/usr/bin/env python3
"""build_router.py builds the router unstripped on a Mac, and as cargo does by itself anywhere else.

  python3 tests/test_build_router_unstripped_on_a_mac.py

The strip tool of a Rust from before 1.100 puts a library's string table where macOS 27 does not accept it whenever the library
imports an odd number of symbols, as the router does: a router built from source with such a Rust compiled, and did not load
("mis-aligned LINKEDIT string pool").

1. the command cargo gets on each platform;
2. on a Mac with a router built here: its string table begins at a multiple of 8.
"""
import contextlib
import io
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import build_router  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f': {got}'))


def asked(platform):
    """the command build_from_source gives cargo on `platform`; the build itself is refused, so nothing is built or copied"""
    got = []

    class Refused:
        returncode = 1
    was = build_router.subprocess.run, sys.platform
    build_router.subprocess.run = lambda cmd, **_k: got.append(cmd) or Refused
    sys.platform = platform
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            build_router.build_from_source(ROOT, os.path.join(ROOT, 'rust_router'))
    except SystemExit:
        pass
    finally:
        build_router.subprocess.run, sys.platform = was
    return got


got = asked('darwin')
check('1. on a Mac cargo is told not to strip', got == [['cargo', 'build', '--release', '--config', 'profile.release.strip="none"']], got)
for name in ('linux', 'win32'):
    got = asked(name)
    check(f'1. on {name} cargo is asked as ever', got == [['cargo', 'build', '--release']], got)
lib = os.path.join(ROOT, 'rust_router', 'grid_router.so')
if sys.platform == 'darwin' and os.path.isfile(lib):
    m = re.search(r'LC_SYMTAB.*?stroff (\d+)', subprocess.run(['otool', '-l', lib], capture_output=True, text=True).stdout, re.S)
    check('2. the installed router\'s string table begins at a multiple of 8', bool(m) and int(m[1]) % 8 == 0, m and m[1])
print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
