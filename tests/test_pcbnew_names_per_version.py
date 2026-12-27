#!/usr/bin/env python3
"""Every name of KiCad's Python bindings the plugin uses is there in every
KiCad it promises to run in, or the code asks for it first.

The gates run in one KiCad, the one installed. A name it has and an older or a
newer one lacks is an AttributeError there: BOARD_ITEM.SetUuid came in 10.0.6
and Apply died half way in every KiCad before it; ZONE.SetDoNotAllowCopperPour
left with KiCad 10 and the Planes tab lost its keep-outs. names.txt (fixtures/
pcbnew_names; record.py writes it) holds what the bindings of each recorded
version have and the others lack, so this needs no KiCad at all.

A use of such a name passes where the same function asks for it, by
hasattr(x, 'NAME') or getattr(x, 'NAME', ...), or where ASKED names the
function and says who asks. A `try` around it does not count: it keeps the
step alive and the thing undone.

    python3 tests/test_pcbnew_names_per_version.py
"""
import ast
import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RECORD = os.path.join(ROOT, 'tests', 'fixtures', 'pcbnew_names', 'names.txt')
CODE = ('kicad_routing_plugin', 'py_router', 'py_placer', 'py_tools')

#: (file, function): who asks before it uses these names.
ASKED = {
    ('kicad_routing_plugin/gui_utils.py', 'bar_the_pour'):
        "KiCad 9's name of the switch, taken where KiCad 10's is not there",
    ('py_router/kicad_parser.py', '_pcbnew_via_protection_attrs'):
        'pcbnew_via_protection_attrs calls it where pcbnew_protection_accessors_usable found every name',
    ('py_router/kicad_parser.py', 'unconnected_layer_mode_from_pcbnew'):
        "KiCad 9 has the modes on PADSTACK alone: there GetRemoveUnconnected answers",
    ('py_router/kicad_parser.py', 'pad_to_die_from_pcbnew'):
        "KiCad 9 has no pad delay, neither here nor in its file: 0",
    ('py_router/kicad_parser.py', '_pcbnew_paste_graphics'):
        'KiCad 9 says IsFilled where 10 says IsAnyFill, and is asked that',
    ('py_router/kicad_parser.py', 'pcbnew_graphic_copper'):
        'the same two names of a shape',
}
FAILS = []


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'\n       {detail}' if detail else ''))


def read_record():
    """([versions], {name: the versions that have it})"""
    versions, have, where = [], {}, ()
    with open(RECORD, encoding='utf-8') as f:
        for line in f:
            if line.startswith('versions '):
                versions = line.split()[1:]
            elif line.startswith('in '):
                where = tuple(line.split()[1:])
            elif line.startswith('  '):
                have.update((n, where) for n in line.split())
    return versions, have


def uses(source, have):
    """[(line, function, name)] of the uses in SOURCE of a name some version lacks that nothing in its function asks for"""
    tree = ast.parse(source)
    module = {'pcbnew'} | {a.asname for n in ast.walk(tree) if isinstance(n, ast.Import)
                           for a in n.names if a.name == 'pcbnew' and a.asname}
    out = []

    def walk(node, functions, asked):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            functions = functions + (node.name,)
            asked = asked | {c.args[1].value for c in ast.walk(node)
                             if isinstance(c, ast.Call) and isinstance(c.func, ast.Name) and c.func.id in ('hasattr', 'getattr')
                             and len(c.args) > 1 and isinstance(c.args[1], ast.Constant)}
        if isinstance(node, ast.Attribute):
            of_module = isinstance(node.value, ast.Name) and node.value.id in module
            name = ('pcbnew.' if of_module else '.') + node.attr
            if name in have and node.attr not in asked:
                out.append((node.lineno, functions[0] if functions else '', name))
        for child in ast.iter_child_nodes(node):
            walk(child, functions, asked)
    walk(tree, (), set())
    return out


def code_files():
    for d in CODE:
        for folder, dirs, files in os.walk(os.path.join(ROOT, d)):
            dirs[:] = [x for x in dirs if x != '__pycache__']
            for f in files:
                if f.endswith('.py'):
                    yield os.path.join(folder, f)


def main():
    versions, have = read_record()
    with open(os.path.join(ROOT, 'metadata.json'), encoding='utf-8') as f:
        oldest = json.load(f)['versions'][-1]['kicad_version']
    print(f"1. the record: {len(have)} names differ between KiCad {', '.join(versions)}")
    check(f'it begins with the oldest version the package promises ({oldest})',
          bool(versions) and versions[0].startswith(oldest), versions[0] if versions else 'no versions')

    print('2. what it is for')
    for what, name, src in (
            ('Apply before 10.0.6', '.SetUuid', 'def f(item, k):\n    item.SetUuid(k)\n'),
            ('a call KiCad 10 renamed, inside a try', '.SetDoNotAllowCopperPour',
             'def f(zone):\n    try:\n        zone.SetDoNotAllowCopperPour(True)\n    except Exception:\n        pass\n'),
            ('a name of the module, by another name', 'pcbnew.VIATYPE_BLIND', 'import pcbnew as p\nx = p.VIATYPE_BLIND\n')):
        check(f'{what}: seen', [u[2] for u in uses(src, have)] == [name], str(uses(src, have)))
    check('a function that asks first: passed',
          not uses("def f(item, k):\n    if hasattr(item, 'SetUuid'):\n        item.SetUuid(k)\n", have))

    print('3. the code')
    found, needed = [], set()
    for path in sorted(code_files()):
        with open(path, encoding='utf-8') as f:
            source = f.read()
        if 'pcbnew' not in source:
            continue
        rel = os.path.relpath(path, ROOT).replace(os.sep, '/')
        for line, function, name in uses(source, have):
            if (rel, function) in ASKED:
                needed.add((rel, function))
            else:
                lack = [v for v in versions if v not in have[name]]
                found.append(f"{rel}:{line} {function}: {re.sub('^[.]', '', name)} is not in KiCad {', '.join(lack)}")
    check('no name is used that a supported KiCad lacks', not found, '\n       '.join(found))
    stale = sorted(set(ASKED) - needed)
    check('every row of ASKED is needed', not stale, str(stale) if stale else '')
    print('\nFAILED: ' + ', '.join(FAILS) if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
