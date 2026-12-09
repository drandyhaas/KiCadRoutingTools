#!/usr/bin/env python3
"""A function that reads `mod.attr` for a module its file imports only inside functions imports it in its own scope.

  python3 tests/test_function_imports_in_scope.py

Much of awx/ and py_router/ imports a sibling module inside the function that uses it (a lazy import, kept off the
module's import time). A function that forgets the import reads the name as unbound and raises NameError -- but only
when that line runs, so a branch the test boards never reach ships it: route_bus._cage_ties read
`field_ties._off` with no `import field_ties`, and the bus step died there on the first board whose tie gate asked
it (the supply-tie gate's cage, a walled ball with tie copper in view).

For every .py under awx/, py_router/, py_tools/ and kicad_routing_plugin/: the modules a file imports only inside
functions; every function that reads an attribute of one of them imports it itself, or binds the name some other way (an argument,
an assignment), or a function enclosing it binds it (a closure). A file that does not parse is a failure too.
"""
import ast
import glob
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DIRS = ('awx', 'py_router', 'py_tools', 'kicad_routing_plugin')


def _imported(node):
    return {(a.asname or a.name).split('.')[0]
            for sub in ast.walk(node) if isinstance(sub, (ast.Import, ast.ImportFrom)) for a in sub.names}


def _args(a):
    return ({x.arg for x in a.posonlyargs + a.args + a.kwonlyargs}
            | {x.arg for x in (a.vararg, a.kwarg) if x is not None})


def _bound(fn):
    """the names FN binds: its imports, its arguments and its lambdas', its assignments"""
    return (_imported(fn) | _args(fn.args)
            | set().union(*(_args(s.args) for s in ast.walk(fn) if isinstance(s, ast.Lambda)))
            | {s.id for s in ast.walk(fn) if isinstance(s, ast.Name) and isinstance(s.ctx, ast.Store)})


def misses(path):
    """[(line, function, module)] -- a function reading module.attr with the module in no scope of its own"""
    tree = ast.parse(open(path, encoding='utf-8').read(), path)
    top = set()
    for node in tree.body:
        if not isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            top |= _imported(node)
    funcs = [n for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]
    lazy = set().union(*(_imported(f) for f in funcs)) - top if funcs else set()
    if not lazy:
        return []
    parent = {ch: n for n in ast.walk(tree) for ch in ast.iter_child_nodes(n)}
    out = []
    for fn in funcs:
        scope = _bound(fn)
        p = parent.get(fn)
        while p is not None:
            if isinstance(p, (ast.FunctionDef, ast.AsyncFunctionDef)):
                scope |= _bound(p)          # (a closure reads its enclosing functions' names)
            p = parent.get(p)
        for s in ast.walk(fn):
            if (isinstance(s, ast.Attribute) and isinstance(s.value, ast.Name) and s.value.id in lazy
                    and s.value.id not in scope):
                out.append((s.lineno, fn.name, s.value.id))
    return sorted(set(out))


def main():
    files = sorted(f for d in DIRS for f in glob.glob(os.path.join(ROOT, d, '**', '*.py'), recursive=True))
    if len(files) < 100:
        raise SystemExit(f'BROKEN TEST: only {len(files)} files found under {DIRS}')
    bad = []
    for f in files:
        try:
            for line, fn, mod in misses(f):
                bad.append(f'{os.path.relpath(f, ROOT)}:{line} {fn}() reads {mod}.<attr> and never imports {mod}')
        except SyntaxError as e:
            bad.append(f'{os.path.relpath(f, ROOT)}: does not parse ({e})')
    for b in bad:
        print('FAIL: ' + b)
    print(f'{len(files)} file(s) read; ' + ('FAIL' if bad else 'PASS: every lazily imported module is imported '
                                             'where it is read'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
