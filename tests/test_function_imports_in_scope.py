#!/usr/bin/env python3
"""A function that reads `mod.attr` for a module its file imports only inside functions imports it in its own scope.

  python3 tests/test_function_imports_in_scope.py

Much of awx/ and py_router/ imports a sibling module inside the function that uses it (a lazy import, kept off the
module's import time). A function that forgets the import reads the name as unbound and raises NameError -- but only
when that line runs, so a branch the test boards never reach ships it: route_bus._cage_ties read
`field_ties._off` with no `import field_ties`, and the bus step died there on the first board whose tie gate asked
it (the supply-tie gate's cage, a walled ball with tie copper in view).

For every .py under awx/, py_router/, py_tools/ and kicad_routing_plugin/: the modules a file imports only inside
functions (a name a function declares global and binds counts as the module's); every function that reads an
attribute of one of them binds the name in its own scope -- an import, an argument, an assignment -- or a function
enclosing it does (a closure). An import in a function nested inside counts for that function only. A file that does
not parse is a failure too.

A lint, not a scope analysis: an import after the read, or in one branch of an if, counts as binding the name; a
name imported bare (`from m import f`) and read bare is not checked.
"""
import ast
import glob
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DIRS = ('awx', 'py_router', 'py_tools', 'kicad_routing_plugin')


_SCOPES = (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)


def _own(fn):
    """the nodes of FN's own scope: its body without the bodies of the functions and classes nested in it (a lambda's
    body is read as FN's, leniently: it reads FN's names)"""
    out, todo = [], list(ast.iter_child_nodes(fn))
    while todo:
        n = todo.pop()
        out.append(n)
        if not isinstance(n, _SCOPES):
            todo.extend(ast.iter_child_nodes(n))
    return out


def _imports(nodes):
    return {(a.asname or a.name).split('.')[0]
            for n in nodes if isinstance(n, (ast.Import, ast.ImportFrom)) for a in n.names}


def _args(a):
    return ({x.arg for x in a.posonlyargs + a.args + a.kwonlyargs}
            | {x.arg for x in (a.vararg, a.kwarg) if x is not None})


def misses(path):
    """[(line, function, module)] -- a function reading module.attr with the module in no scope of its own"""
    tree = ast.parse(open(path, encoding='utf-8').read(), path)
    funcs = [n for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]
    if not funcs:
        return []
    own = {id(f): _own(f) for f in funcs}
    # (module level: what the module's own body imports, and a name a function declares global and binds there)
    top = _imports(_own(tree))
    for f in funcs:
        glob = {g for n in own[id(f)] if isinstance(n, ast.Global) for g in n.names}
        top |= glob & (_imports(own[id(f)]) | {n.id for n in own[id(f)]
                                                if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)})
    lazy = set().union(*(_imports(own[id(f)]) for f in funcs)) - top
    if not lazy:
        return []
    bound = {}
    for f in funcs:
        nodes = own[id(f)]
        bound[id(f)] = (_imports(nodes) | _args(f.args)
                        | set().union(*(_args(n.args) for n in nodes if isinstance(n, ast.Lambda)))
                        | {n.id for n in nodes if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)}
                        | {n.name for n in nodes if isinstance(n, _SCOPES)})
    parent = {ch: n for n in ast.walk(tree) for ch in ast.iter_child_nodes(n)}
    out = []
    for f in funcs:
        scope = set(bound[id(f)])
        p = parent.get(f)
        while p is not None:
            if isinstance(p, (ast.FunctionDef, ast.AsyncFunctionDef)):
                scope |= bound[id(p)]          # (a closure reads its enclosing functions' names)
            p = parent.get(p)
        for n in own[id(f)]:
            if (isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id in lazy
                    and n.value.id not in scope):
                out.append((n.lineno, f.name, n.value.id))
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
