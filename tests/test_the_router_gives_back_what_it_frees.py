#!/usr/bin/env python3
"""The compiled router's allocator gives freed memory back at once (#419: MIMALLOC_PURGE_DELAY=0, py_router/rust_alloc.py) -- in every program.

It reads the setting once, as the router loads. The commands that route asked it for its version first, before the setting was made, and so it never held
in them: on a board of 35 million cells the pair step held 2.3 GB at its peak where 2.1 do.

1. every module that loads the router makes the setting on a line before;
2. the commands themselves, asked for their help alone: the setting stands as the router is first loaded;
3. an operator's own value is kept.

    python3 tests/test_the_router_gives_back_what_it_frees.py
"""
import ast
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BAD = []

#: Loads the router's file once, in a process of its own, to read its version / to be measured: nothing is routed there.
ALONE = {'install_plugin.py', 'rust_router/microbench.py'}


def check(what, ok, got=''):
    print(f"  {'ok' if ok else 'FAIL'}: {what}" + ('' if ok else f' -- {got}'))
    if not ok:
        BAD.append(what)


def loads(path):
    """(the first line that loads the router, the first that makes the setting) of a module, None each where there is none; what only a type checker reads is no load"""
    tree = ast.parse(open(os.path.join(ROOT, path), encoding='utf-8').read())
    typed = {id(n) for t in ast.walk(tree) if isinstance(t, ast.If) and getattr(t.test, 'id', '') == 'TYPE_CHECKING' for n in ast.walk(t)}
    at = {'grid_router': [], 'rust_alloc': []}
    for n in ast.walk(tree):
        if isinstance(n, (ast.Import, ast.ImportFrom)) and id(n) not in typed:
            for name in [a.name for a in n.names] if isinstance(n, ast.Import) else [n.module]:
                if name in at:
                    at[name].append(n.lineno)
    return min(at['grid_router'], default=None), min(at['rust_alloc'], default=None)


SEE = """
import os, runpy, sys
sys.path[:0] = [os.path.join(sys.argv[1], d) for d in ('py_router', 'rust_router')]
class See:
    seen = False
    def find_spec(self, name, path=None, target=None):
        if name == 'grid_router' and not self.seen:
            self.seen = True
            sys.stderr.write('SEEN %s\\n' % os.environ.get('MIMALLOC_PURGE_DELAY'))
sys.meta_path.insert(0, See())
sys.argv = [sys.argv[2], '--help']
runpy.run_path(sys.argv[0], run_name='__main__')
"""


def seen(program, **env):
    env = {**{k: v for k, v in os.environ.items() if k != 'MIMALLOC_PURGE_DELAY'}, **env}
    r = subprocess.run([sys.executable, '-c', SEE, ROOT, os.path.join(ROOT, program)], capture_output=True, text=True, env=env, timeout=120)
    return [line.split()[1] for line in r.stderr.splitlines() if line.startswith('SEEN ')]


def main():
    here = [os.path.relpath(os.path.join(d, f), ROOT).replace(os.sep, '/') for top in ('awx', 'kicad_routing_plugin', 'py_placer', 'py_router', 'py_tools')
            for d, _dirs, fs in os.walk(os.path.join(ROOT, top)) for f in fs if f.endswith('.py')]
    at = {p: loads(p) for p in here if p not in ALONE}
    late = sorted(p for p, (router, setting) in at.items() if router and not (setting and setting < router))
    check('1. every module that loads the router makes the setting before', not late, late)
    check('1. ...and there are such modules', sum(bool(r) for r, _s in at.values()) > 15)
    for program in ('route.py', 'route_diff.py', 'route_planes.py'):
        got = seen('py_router/' + program)
        check(f'2. {program}: made as the router loads', got == ['0'], got)
    got = seen('py_router/route.py', MIMALLOC_PURGE_DELAY='500')
    check("3. an operator's own value is kept", got == ['500'], got)
    print('PASS' if not BAD else f'{len(BAD)} FAILED')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
