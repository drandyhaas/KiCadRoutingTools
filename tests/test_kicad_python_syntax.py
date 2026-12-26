#!/usr/bin/env python3
"""The code KiCad's own Python runs must parse under the oldest one KiCad bundles: CPython 3.9.

KiCad 10 on macOS bundles Python 3.9.13. The plugin (kicad_routing_plugin/) and the engine (py_router/, py_placer/)
run in that interpreter, and the Fanout tab's QFN lattice runs awx/qfn_lattice.py in a child under it when no other
Python is picked -- so every module the lattice can import (its static import closure in awx/ and py_router/,
imports inside functions included) is held to the same floor. So is the rest of awx/: the bus
step runs its stages under the Python that started it (the router's own; in the plugin's Bus tab KiCad's, unless
another is picked), and README's floor is 3.9: a backslash in an f-string of awx/route_lanes.py, which the lattice
does not import, kept the bus step from laying any lane there. One nested same-quote f-string (Python 3.12's PEP 701)
in awx/lattice_ends.py made the whole lattice unloadable there, with nothing in the suite to say so.

Two checks:
  exact     where a KiCad Python older than 3.10 is installed here, every file is compiled by it, in a child;
  fallback  everywhere (the suite's cloud image has no KiCad): the source is tokenized and parsed by this Python,
            and an f-string expression that reuses its enclosing f-string's quote or holds a backslash (both
            legal only from 3.12), a `match` statement or an `except*` is refused.
"""
import ast
import glob
import io
import os
import subprocess
import sys
import tokenize

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, 'py_router'))

FLOOR = (3, 9)
LATTICE_ENTRY = 'awx/qfn_lattice.py'
IMPORT_ROOTS = ('awx', 'py_router')


def _rel(p):
    return os.path.relpath(p, REPO).replace(os.sep, '/')


def lattice_closure():
    """Every awx/ and py_router/ file awx/qfn_lattice.py can import, imports inside functions included."""
    def resolve(name):
        head = name.split('.')[0]
        for r in IMPORT_ROOTS:
            for p in (os.path.join(REPO, r, head + '.py'), os.path.join(REPO, r, head, '__init__.py')):
                if os.path.exists(p):
                    return p
        return None
    seen, todo = set(), [os.path.join(REPO, LATTICE_ENTRY)]
    while todo:
        f = todo.pop()
        if f in seen:
            continue
        seen.add(f)
        with open(f, encoding='utf-8') as fh:
            tree = ast.parse(fh.read(), f)
        for n in ast.walk(tree):
            if isinstance(n, ast.Import):
                names = [a.name for a in n.names]
            elif isinstance(n, ast.ImportFrom) and n.module and n.level == 0:
                names = [n.module]
            else:
                continue
            for m in names:
                p = resolve(m)
                if p and p not in seen:
                    todo.append(p)
    return seen


def files_held():
    files = set(lattice_closure())
    for pat in ('kicad_routing_plugin/*.py', 'py_router/**/*.py', 'py_placer/**/*.py', 'awx/**/*.py'):
        files.update(glob.glob(os.path.join(REPO, pat), recursive=True))
    return sorted(files)


def _fstring_problems(src):
    """(line, why) for each f-string expression only Python 3.12+ parses: a quote of an enclosing f-string reused
    inside it, or a backslash in it. Needs this Python's own f-string tokens (3.12+)."""
    if not hasattr(tokenize, 'FSTRING_START'):
        return []
    out, stack = [], []                       # stack: the delimiter of each open f-string
    for tok in tokenize.generate_tokens(io.StringIO(src).readline):
        if tok.type == tokenize.FSTRING_START:
            q = tok.string.lstrip('rRfFbBuU')
            if stack and any(q == d or (len(d) == 1 and q[0] == d) for d in stack):
                out.append((tok.start[0], 'an f-string inside an f-string reuses its quote %s' % q))
            stack.append(q)
        elif tok.type == tokenize.FSTRING_END:
            if stack:
                stack.pop()
        elif stack and tok.type != tokenize.FSTRING_MIDDLE:
            if tok.type == tokenize.STRING:
                body = tok.string.lstrip('rRfFbBuU')
                q = body[:3] if body[:3] in ('"""', "'''") else body[:1]
                if any(q == d or (len(d) == 1 and q[0] == d) for d in stack):
                    out.append((tok.start[0], 'a string inside an f-string reuses its quote %s' % q))
            if '\\' in tok.string and tok.type != tokenize.NL:
                out.append((tok.start[0], 'a backslash inside an f-string expression'))
    return out


def fallback_problems(path):
    with open(path, encoding='utf-8') as fh:
        src = fh.read()
    out = []
    try:
        ast.parse(src, path, feature_version=FLOOR)
    except SyntaxError as e:
        out.append((e.lineno, e.msg))
    out += _fstring_problems(src)
    return out


def old_kicad_pythons():
    """KiCad Pythons installed here older than 3.10, as (path, (major, minor))."""
    try:
        from kicad_locate import kicad_python_candidates
        cands = kicad_python_candidates()
    except Exception:
        return []
    found = []
    for c in cands:
        if not os.path.isfile(c):
            continue
        try:
            r = subprocess.run([c, '-c', 'import sys; print(*sys.version_info[:2])'], capture_output=True,
                               text=True, timeout=60)
            v = tuple(int(x) for x in r.stdout.split())
        except Exception:
            continue
        if len(v) == 2 and v < (3, 10) and all(os.path.realpath(c) != os.path.realpath(p) for p, _ in found):
            found.append((c, v))
    return found


COMPILE_ALL = r"""
import sys
bad = 0
for f in sys.argv[1:]:
    try:
        compile(open(f, encoding='utf-8').read(), f, 'exec')
    except SyntaxError as e:
        bad += 1
        print('%s:%s: %s' % (f, e.lineno, e.msg))
print('COMPILED %d BAD %d' % (len(sys.argv) - 1, bad))
"""


def main():
    files = files_held()
    closure = lattice_closure()
    print('%d files held to Python %d.%d (the lattice closure: %d of them)' % ((len(files),) + FLOOR + (len(closure),)))
    fails = 0

    for py, v in old_kicad_pythons():
        r = subprocess.run([py, '-c', COMPILE_ALL] + files, capture_output=True, text=True, timeout=600)
        lines = [l for l in r.stdout.splitlines() if l.strip()]
        tail = lines[-1] if lines else ''
        if not tail.startswith('COMPILED'):
            print('BROKEN TEST: the compile child under %s printed no verdict: %s' % (py, (r.stderr or '')[-400:]))
            return 1
        for l in lines[:-1]:
            print('FAIL (exact, Python %d.%d): %s' % (v + (l.replace(REPO + os.sep, ''),)))
        bad = int(tail.split()[-1])
        print('exact: %s (Python %d.%d) compiled %d, %d failed' % ((py,) + v + (len(files), bad)))
        fails += bad

    n_fb = 0
    for f in files:
        for line, why in fallback_problems(f):
            n_fb += 1
            print('FAIL (fallback): %s:%s: %s' % (_rel(f), line, why))
    print('fallback: %d files tokenized and parsed at Python %d.%d, %d problem(s)%s'
          % ((len(files),) + FLOOR + (n_fb, '' if hasattr(tokenize, 'FSTRING_START')
                                       else ' (this Python predates f-string tokens; that part not run)')))
    fails += n_fb

    # The fallback must still see what it is for: a witness of each kind it refuses.
    witnesses = {
        'nested quote': "x = f'{'a'}'\n",
        'backslash': 'x = f"{chr(10) + \'\\n\'}"\n',
        'match': 'match x:\n    case 1:\n        pass\n',
    }
    for name, src in witnesses.items():
        if name != 'match' and not hasattr(tokenize, 'FSTRING_START'):
            continue
        try:
            ast.parse(src, feature_version=FLOOR)
            got = _fstring_problems(src)
        except SyntaxError as e:
            got = [(e.lineno, e.msg)]
        if not got:
            print('BROKEN TEST: the fallback does not refuse its own %s witness' % name)
            return 1
    if 'awx/lattice_ends.py' not in {_rel(f) for f in closure}:
        print('BROKEN TEST: the lattice closure no longer reaches awx/lattice_ends.py -- the import walk is wrong')
        return 1

    print('PASS' if not fails else 'FAIL: %d problem(s)' % fails)
    return 0 if not fails else 1


if __name__ == '__main__':
    sys.exit(main())
