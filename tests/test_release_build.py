#!/usr/bin/env python3
"""release_build.py: the machine that makes a release builds the routers for its own platform, GitHub the others.

  python3 tests/test_release_build.py

Nothing is built, pushed or published here.

1. WHO BUILDS WHAT: a Mac both of the Macs' routers, a Windows its own, a Linux its own where it has docker to build it in; any other none;
2. THE TAG says it, in a line of its message, and what is left for GitHub is the rest: all four for a tag that says nothing, and for no
   tag; a name that no router has ends it. Asked as the workflow asks, of a tag in a repository;
3. THE WORKFLOW takes its matrix from there, builds only where something is left, and packs and publishes only where nothing was built
   elsewhere; each router it may be asked for has all that its steps read;
4. ONE LIST: the four routers are those that the package takes and the plugin looks for;
5. no router names a folder of the machine it was built on: one that does is told;
6. the package leaves the script out, as the other tools of a release.
"""
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
import package_pcm                                                       # noqa: E402
import release_build as RB                                               # noqa: E402

N, BAD = [0], []


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


ALL = [t['target_name'] for t in RB.TARGETS]
macs = ['macos-arm64', 'macos-x86_64']
check('1. a Mac builds both of the Macs\'', RB.mine('Darwin', 'arm64') == macs == RB.mine('Darwin', 'x86_64'))
check('1. a Windows its own', RB.mine('Windows', 'AMD64') == ['windows-x86_64'])
check('1. a Linux its own where it has docker, else none', RB.mine('Linux', 'x86_64', docker=True) == ['linux-x86_64'] and RB.mine('Linux', 'x86_64', docker=False) == [])
check('1. a machine whose router nobody ships: none', RB.mine('Linux', 'aarch64', docker=True) == [] and RB.mine('Windows', 'ARM64') == [])

with tempfile.TemporaryDirectory(prefix='release_') as td:
    env = {**os.environ, 'GIT_AUTHOR_NAME': 'a', 'GIT_AUTHOR_EMAIL': 'a@b', 'GIT_COMMITTER_NAME': 'a', 'GIT_COMMITTER_EMAIL': 'a@b', 'GIT_CONFIG_GLOBAL': os.devnull}
    git = lambda *a: subprocess.run(['git', *a], cwd=td, env=env, check=True, capture_output=True, text=True).stdout          # noqa: E731
    git('init', '-q')
    git('commit', '-q', '--allow-empty', '-m', 'one')
    git('tag', '-a', 'v1.0.0', '-m', 'v1.0.0 - nothing said')
    git('tag', '-a', 'v1.0.1', '-m', f'v1.0.1 - a summary\n\n{RB.HERE}{" ".join(macs)}')
    git('tag', '-a', 'v1.0.2', '-m', f'v1.0.2 - a summary\n\n{RB.HERE}{" ".join(ALL)}')
    left = lambda tag: [t['target_name'] for t in RB.matrix(tag, cwd=td)[0]['include']]                                       # noqa: E731
    check('2. a tag that says nothing: all four are left', left('v1.0.0') == ALL and RB.matrix('v1.0.0', cwd=td)[1] == [])
    check('2. a tag of a Mac: the other two', left('v1.0.1') == ['linux-x86_64', 'windows-x86_64'] and RB.matrix('v1.0.1', cwd=td)[1] == macs, left('v1.0.1'))
    check('2. a tag that names all: nothing', left('v1.0.2') == [])
check('2. no tag, a run by hand: all four', [t['target_name'] for t in RB.matrix()[0]['include']] == ALL)
try:
    RB.said_in(RB.HERE + 'macos-arm65')
    told = ''
except SystemExit as e:
    told = str(e)
check('2. a name that no router has ends it', 'macos-arm65' in told, told)
r = subprocess.run([sys.executable, str(ROOT / 'release_build.py'), '--matrix'], capture_output=True, text=True)
said = dict(l.split('=', 1) for l in r.stdout.splitlines())
check('2. what the workflow reads: three lines', r.returncode == 0 and set(said) == {'matrix', 'left', 'here'} and said['left'] == 'yes' and said['here'] == ''
      and [t['target_name'] for t in json.loads(said['matrix'])['include']] == ALL, r.stdout + r.stderr[-300:])

flow = (ROOT / '.github' / 'workflows' / 'release.yml').read_text(encoding='utf-8')
job = {name: flow[flow.index(f'\n  {name}:\n'):] for name in ('validate', 'build', 'package', 'release')}
job = {name: re.split(r'\n  \w+:\n', text[1:])[0] if name != 'release' else text for name, text in ((n, '\n' + t.split('\n', 2)[2]) for n, t in job.items())}
check('3. the matrix comes from the script', "python3 release_build.py --matrix --tag" in job['validate'] and 'matrix: ${{ fromJSON(needs.validate.outputs.matrix) }}' in job['build'])
check('3. the tag is fetched whole before it is read', job['validate'].index('git fetch --force origin "${GITHUB_REF}:${GITHUB_REF}"') < job['validate'].index('--matrix --tag'))
check('3. it builds only what is left, packs and publishes only where it built all', "if: needs.validate.outputs.left == 'yes'" in job['build']
      and "if: needs.validate.outputs.here == ''" in job['package'] and re.search(r'needs: \[build, package\]', job['release']) is not None)
read = set(re.findall(r'\$\{\{ (?:!)?matrix\.(\w+)', flow)) | set(re.findall(r'if: (?:\$\{\{ !)?matrix\.(\w+)', flow))
optional = {'manylinux_image', 'max_glibc'}
check('3. each router has all that its steps read', read and all(read - optional <= set(t) for t in RB.TARGETS), sorted(read))
check('4. the four are those that the package takes', sorted(t['artifact_dst'] for t in RB.TARGETS) == sorted(package_pcm.ALL_BINARIES), package_pcm.ALL_BINARIES)
check('5. a router that names a folder of this machine is told', RB.own_paths(b'..' + str(Path.home()).encode() + b'/x') and RB.own_paths(str(ROOT).encode()) and not RB.own_paths(b'/cargo/registry /src/rust_router'))
check('6. the package leaves it out', 'release_build.py' in package_pcm.ROOT_EXCLUDE)

print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
sys.exit(1 if BAD else 0)
