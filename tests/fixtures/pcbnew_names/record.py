#!/usr/bin/env python3
"""Record which names KiCad's Python bindings have in some versions and not in
others, for tests/test_pcbnew_names_per_version.py.

    python3 tests/fixtures/pcbnew_names/record.py PYTHON [PYTHON ..]

Each PYTHON is the one inside a KiCad (macOS: KiCad.app/Contents/Frameworks/
Python.framework/Versions/Current/bin/python3; the app may lie anywhere, it is
never started). names.txt is written anew from all of them, so give them all:
the oldest version metadata.json promises, the newest, and any between them
where the bindings changed. Only names that differ are kept.
"""
import json
import os
import subprocess
import sys
import textwrap

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'names.txt')
ASK = '''
import json, pcbnew
mod = {n for n in dir(pcbnew) if n[0] != '_' and not n.endswith('_swigregister')}
# (KiCad's own members begin with a capital or m_; the others are SWIG's and collide with every program's fields)
mem = {m for n in mod for c in [getattr(pcbnew, n)] if isinstance(c, type) for m in dir(c) if m[0].isupper() or m[:2] == 'm_'}
print('NAMES ' + json.dumps([pcbnew.GetBuildVersion(), sorted(mod), sorted(mem)]))
'''


def main(pythons):
    has = {}
    for py in pythons:
        r = subprocess.run([py, '-c', ASK], capture_output=True, text=True)
        rows = [ln for ln in r.stdout.splitlines() if ln.startswith('NAMES ')]
        if len(rows) != 1:
            print(f'{py} gave no names:\n{r.stderr[-1500:]}')
            return 1
        version, mod, mem = json.loads(rows[0][len('NAMES '):])
        has[version] = {'pcbnew.' + n for n in mod} | {'.' + n for n in mem}
    versions = sorted(has, key=lambda v: [int(x) for x in v.split('-')[0].split('.')])
    groups = {}
    for name in sorted(set().union(*has.values())):
        where = tuple(v for v in versions if name in has[v])
        if len(where) < len(versions):
            groups.setdefault(where, []).append(name)
    with open(OUT, 'w', encoding='utf-8', newline='\n') as f:
        f.write('# Names of KiCad\'s Python bindings that some of these versions have and others lack: `pcbnew.NAME` of the\n'
                '# module, `.NAME` of any of its classes. Written by record.py; read by tests/test_pcbnew_names_per_version.py.\n'
                'versions ' + ' '.join(versions) + '\n')
        for where, names in sorted(groups.items(), key=lambda g: [versions.index(v) for v in g[0]]):
            f.write('\nin ' + ' '.join(where) + '\n')
            f.write(textwrap.fill(' '.join(names), 118, initial_indent='  ', subsequent_indent='  ', break_long_words=False, break_on_hyphens=False) + '\n')
    print(f"{OUT}: {' '.join(versions)}; {sum(map(len, groups.values()))} names differ")
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]) if len(sys.argv) > 1 else print(__doc__) or 2)
