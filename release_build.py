#!/usr/bin/env python3
"""Make a release: this machine builds the router for its own platform, GitHub builds the others.

    python3 release_build.py --release -m "short summary"   the whole of it, from the release commit to the published release
    python3 release_build.py --binaries                     this machine's routers alone, checked, into dist/routers
    python3 release_build.py --matrix [--tag vX.Y.Z]        (GitHub's workflow asks this what is left for it to build)

GitHub can be short of machines of one kind for hours, and gives a build up after a quarter of an hour without one; a Mac builds
both of its routers in a minute. So the machine that makes the release builds for its own platform and says so in the tag, in a
line that begins with HERE; the workflow leaves those out, and leaves the packing and publishing to this script, which has all four
routers in the end. On a machine that builds none (a Linux without docker) the tag says nothing, and GitHub does all of it.

--release goes on where it stopped: run it again after a build at GitHub had to be started anew.
"""
from __future__ import annotations

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': [], 'kind': 'utility'}

import argparse
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent
REPO = 'drandyhaas/KiCadRoutingTools'
WORKFLOW = 'release.yml'
#: what the line of a tag begins with that names the routers its maker builds
HERE = 'Routers built by the maker of this release: '
#: pyo3's extension-module needs these on macOS, so that Python's symbols are found in the interpreter when the router is loaded
MAC = '-C link-arg=-undefined -C link-arg=dynamic_lookup'
#: THE FOUR ROUTERS, as the workflow's matrix has them.
#: Linux is built inside manylinux_2_28 (glibc 2.28), not on the machine itself: a router needs at least the glibc it was built
#: against, and every newer one has the older symbols, so this one loads on any x86_64 Linux from Ubuntu 20.04, Debian 10, RHEL 8.
#: The Mac with an Intel processor is built from one with an Apple one: GitHub has few of the old ones left.
TARGETS = [
    dict(os='ubuntu-latest', target_name='linux-x86_64', artifact_src='rust_router/target/release/libgrid_router.so',
         artifact_dst='grid_router-linux-x86_64.so', cargo_target='', extra_rustflags='',
         manylinux_image='quay.io/pypa/manylinux_2_28_x86_64', max_glibc='2.28'),
    dict(os='macos-15', target_name='macos-arm64', artifact_src='rust_router/target/release/libgrid_router.dylib',
         artifact_dst='grid_router-macos-arm64.so', cargo_target='', extra_rustflags=MAC),
    dict(os='macos-15', target_name='macos-x86_64', artifact_src='rust_router/target/x86_64-apple-darwin/release/libgrid_router.dylib',
         artifact_dst='grid_router-macos-x86_64.so', cargo_target='x86_64-apple-darwin', extra_rustflags=MAC),
    dict(os='windows-latest', target_name='windows-x86_64', artifact_src='rust_router/target/release/grid_router.dll',
         artifact_dst='grid_router-windows-x86_64.pyd', cargo_target='', extra_rustflags=''),
]
#: the oldest macOS that a router has to load on
OLDEST_MACOS = {'macos-arm64': (11, 0), 'macos-x86_64': (10, 12)}


def run(*cmd, cwd=ROOT, **kw):
    """the words a command prints; it ends the script where it fails"""
    r = subprocess.run([str(c) for c in cmd], cwd=cwd, capture_output=True, text=True, **kw)
    if r.returncode:
        sys.exit(f"ERROR: {' '.join(map(str, cmd))[:200]}\n{(r.stdout + r.stderr).strip()[-1500:]}")
    return r.stdout.strip()


def mine(system=None, machine=None, docker=None):
    """the names of the routers this machine builds: those of its own platform"""
    system, machine = system or platform.system(), (machine or platform.machine()).lower()
    if system == 'Darwin':
        return ['macos-arm64', 'macos-x86_64']
    if machine not in ('x86_64', 'amd64'):
        return []
    if system == 'Windows':
        return ['windows-x86_64']
    # (only in the container: built on the machine itself it would load on none that is older)
    return ['linux-x86_64'] if system == 'Linux' and (shutil.which('docker') is not None if docker is None else docker) else []


def said_in(message):
    """the names of the routers that the MESSAGE of a tag says its maker builds"""
    line = next((l for l in message.splitlines() if l.startswith(HERE)), '')
    names, known = line[len(HERE):].split() if line else [], {t['target_name'] for t in TARGETS}
    if set(names) - known:
        sys.exit(f'ERROR: the tag names a router that is none of {sorted(known)}: {line}')
    return names


def tag_message(tag, cwd=ROOT):
    return run('git', 'tag', '-l', '--format=%(contents)', tag, cwd=cwd)


def matrix(tag=None, cwd=ROOT):
    """(the workflow's matrix: what is left to build, the names of what is not)"""
    here = said_in(tag_message(tag, cwd)) if tag else []
    return {'include': [t for t in TARGETS if t['target_name'] not in here]}, here


def crate_version(tree=ROOT):
    return re.search(r'^version = "([^"]+)"', (Path(tree) / 'rust_router' / 'Cargo.toml').read_text(encoding='utf-8'), re.M).group(1)


def own_paths(data):
    """the folders of this machine that the bytes of a router name: none may, they go to everybody"""
    return [p for p in {str(Path.home()), str(ROOT)} if p.encode() in data or p.replace('\\', '/').encode() in data]


def build(name, out):
    """the router NAME of a clean copy of what is committed, built and checked: its file in OUT"""
    t = next(t for t in TARGETS if t['target_name'] == name)
    dst, cargo = Path(out) / t['artifact_dst'], shutil.which('cargo') or str(Path.home() / '.cargo' / 'bin' / 'cargo')
    dst.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='router_') as td:
        run('git', 'worktree', 'add', '--detach', td + '/src', 'HEAD')
        try:
            src, home = Path(td).resolve() / 'src', Path.home()
            if t.get('manylinux_image'):
                run('docker', 'run', '--rm', '-v', f'{src}:/io', '-w', '/io', '-e', f'HOST_UID={os.getuid()}', '-e', f'HOST_GID={os.getgid()}', t['manylinux_image'], 'bash', '-euo', 'pipefail', '-c',
                    'curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain stable; source "$HOME/.cargo/env"; export PATH=/opt/python/cp39-cp39/bin:$PATH; '
                    'cargo build --release --manifest-path rust_router/Cargo.toml; chown -R "$HOST_UID:$HOST_GID" rust_router/target')
            else:
                if t['cargo_target']:
                    # (does nothing where the toolchain has it)
                    run(Path(cargo).with_name('rustup' + Path(cargo).suffix), 'target', 'add', t['cargo_target'])
                # (a router carries the paths of its sources: ours are nobody's business)
                flags = ' '.join([t['extra_rustflags'], *(f'--remap-path-prefix={a}={b}' for a, b in ((home / '.cargo', '/cargo'), (home / '.rustup', '/rustup'), (src, '/src')))]).strip()
                run(cargo, 'build', '--release', '--manifest-path', 'rust_router/Cargo.toml', *(['--target', t['cargo_target']] if t['cargo_target'] else []),
                    cwd=src, env={**os.environ, 'RUSTFLAGS': flags})
            shutil.copy2(src / t['artifact_src'], dst)
            version = crate_version(src)
        finally:
            subprocess.run(['git', 'worktree', 'remove', '--force', td + '/src'], cwd=ROOT, capture_output=True)
    if name.startswith('macos'):
        run('install_name_tool', '-id', '@rpath/libgrid_router.dylib', dst)
        run('codesign', '-f', '-s', '-', dst)
        run('codesign', '-v', dst)
        least = re.search(r'(?:LC_BUILD_VERSION[^L]*?minos|LC_VERSION_MIN_MACOSX[^L]*?version) (\d+)\.(\d+)', run('otool', '-l', dst))
        if not least or tuple(map(int, least.groups())) > OLDEST_MACOS[name]:
            sys.exit(f"ERROR: {dst.name} asks for macOS {'.'.join(least.groups()) if least else '?'}, and has to load on {'.'.join(map(str, OLDEST_MACOS[name]))}")
    if t.get('max_glibc'):
        need = max((tuple(map(int, v.split('.'))) for v in re.findall(r'GLIBC_([0-9.]+)', run('objdump', '-T', dst))), default=(0,))
        if need > tuple(map(int, t['max_glibc'].split('.'))):
            sys.exit(f"ERROR: {dst.name} needs glibc {'.'.join(map(str, need))}, above {t['max_glibc']}")
    data = dst.read_bytes()
    if own_paths(data):
        sys.exit(f'ERROR: {dst.name} names folders of this machine: {own_paths(data)}')
    if version.encode() not in data:
        sys.exit(f'ERROR: {dst.name} does not say that it is {version}')
    if name.endswith('arm64' if platform.machine() == 'arm64' else 'x86_64'):
        with tempfile.TemporaryDirectory(prefix='load_') as td:
            shutil.copy2(dst, Path(td) / ('grid_router' + dst.suffix))
            said = run(sys.executable, '-c', f'import sys; sys.path.insert(0, {td!r}); import grid_router; print(grid_router.__version__)', cwd=td)
        if said != version:
            sys.exit(f'ERROR: {dst.name} loads as {said}, not {version}')
    print(f'  {dst.name}: {dst.stat().st_size} bytes, version {version}', flush=True)
    return dst


def the_run(tag):
    """(number, status, conclusion) of the workflow's latest run for the TAG, None before there is one"""
    got = json.loads(run('gh', 'run', 'list', '--repo', REPO, '--workflow', WORKFLOW, '--branch', tag, '--limit', '1', '--json', 'databaseId,status,conclusion'))
    return (got[0]['databaseId'], got[0]['status'], got[0]['conclusion']) if got else None


def wait_for(tag, minutes=120):
    """the number of the workflow's run for the TAG once all it has to do is done"""
    end = time.time() + 60 * minutes
    while time.time() < end:
        r = the_run(tag)
        if r and r[1] == 'completed':
            if r[2] != 'success':
                sys.exit(f"ERROR: GitHub's run {r[0]} ended with {r[2]}. Look at it (gh run view {r[0]}), start again what failed (gh run rerun {r[0]} --failed), then run this again")
            return r[0]
        time.sleep(20)
    sys.exit(f"ERROR: GitHub's run for {tag} is not done after {minutes} minutes: run this again later")


def pack(tag, routers, dist):
    """(the package, the metadata.json that goes with it) of the TAG with the four ROUTERS, in DIST: by the repository's own scripts, in a clean copy"""
    version = tag[1:]
    with tempfile.TemporaryDirectory(prefix='pack_') as td:
        run('git', 'worktree', 'add', '--detach', td + '/src', tag)
        try:
            src = Path(td).resolve() / 'src'
            run(sys.executable, 'package_pcm.py', '--binary-dir', Path(routers).resolve(), '--out-dir', src / 'dist', cwd=src)
            run(sys.executable, 'update_metadata.py', '--sidecar', src / 'dist' / f'KiCadRoutingTools-{version}.zip.meta.json', '--repo', REPO, cwd=src)
            its = [src / 'dist' / f'KiCadRoutingTools-{version}.zip', src / 'metadata.json']
            return [Path(shutil.copy2(f, Path(dist) / f.name)) for f in its]
        finally:
            subprocess.run(['git', 'worktree', 'remove', '--force', td + '/src'], cwd=ROOT, capture_output=True)


def release(summary, dist, go):
    version = (ROOT / 'VERSION').read_text(encoding='utf-8').strip()
    tag, routers = f'v{version}', Path(dist) / 'routers'
    print(run(sys.executable, 'check_release_version.py', '--tag', tag))
    if run('git', 'status', '--porcelain', '--untracked-files=no'):
        sys.exit('ERROR: something is not committed')
    if subprocess.run(['gh', 'release', 'view', tag, '--repo', REPO], capture_output=True).returncode == 0:
        sys.exit(f'{tag} is published already')
    head, there = run('git', 'rev-parse', 'HEAD'), run('git', 'ls-remote', '--tags', 'origin', f'refs/tags/{tag}')
    if there:
        run('git', 'fetch', '--force', 'origin', f'refs/tags/{tag}:refs/tags/{tag}')
        if run('git', 'rev-list', '-n', '1', tag) != head:
            sys.exit(f'ERROR: {tag} is at GitHub, on another commit than this one')
        here = said_in(tag_message(tag))
        print(f'{tag} is at GitHub: going on. Built here: {" ".join(here) or "none"}')
    else:
        here = mine()
        print(f'Built here: {" ".join(here) or "none"}; by GitHub: {" ".join(t["target_name"] for t in TARGETS if t["target_name"] not in here)}')
    for name in here:
        if not (routers / next(t for t in TARGETS if t['target_name'] == name)['artifact_dst']).exists() or not there:
            build(name, routers)
    if not there:
        if not summary:
            sys.exit('ERROR: -m "short summary" says what the release brings')
        text = f'{tag} - {summary}' + (f'\n\n{HERE}{" ".join(here)}' if here else '')
        if not go:
            sys.exit(f'Nothing pushed. With --go: main and the tag\n{text}')
        run('git', 'tag', '-f', '-a', tag, '-m', text)
        run('git', 'push', '--atomic', 'origin', 'HEAD:main', f'refs/tags/{tag}')
        print(f'main and {tag} pushed', flush=True)
    number = wait_for(tag)
    if here:
        for t in TARGETS:
            if t['target_name'] not in here and not (routers / t['artifact_dst']).exists():
                run('gh', 'run', 'download', number, '--repo', REPO, '-n', t['artifact_dst'], '-D', routers)
        files = [*(routers / t['artifact_dst'] for t in TARGETS), *pack(tag, routers, dist)]
        if not go:
            sys.exit('Not published. With --go: ' + ', '.join(f.name for f in files))
        run('gh', 'release', 'create', tag, '--repo', REPO, '--verify-tag', '--title', tag, '--generate-notes', *files)
    # (as a user gets it)
    meta = json.loads(urllib.request.urlopen(f'https://github.com/{REPO}/releases/download/{tag}/metadata.json').read())['versions'][-1]
    with urllib.request.urlopen(meta['download_url']) as f:
        got = hashlib.sha256(f.read()).hexdigest()
    if meta['version'] != version or got != meta['download_sha256']:
        sys.exit(f"ERROR: the published package is not the one its metadata names: {meta['version']} {got}")
    print(f'{tag} is out: https://github.com/{REPO}/releases/tag/{tag}')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    what = p.add_mutually_exclusive_group(required=True)
    what.add_argument('--release', action='store_true', help="the whole release of what is committed here: this machine's routers, the tag, GitHub's routers, the package")
    what.add_argument('--binaries', action='store_true', help="this machine's routers alone, into DIST/routers")
    what.add_argument('--matrix', action='store_true', help="what is left for GitHub to build, as lines for the workflow's outputs")
    p.add_argument('--tag', help='with --matrix: the tag whose message names the routers its maker builds')
    p.add_argument('--go', action='store_true', help='with --release: push and publish. Without it everything is built, and it says what it would do')
    p.add_argument('-m', '--message', default='', help='with --release: what it brings, in a few words, for the tag')
    p.add_argument('--dist', default=str(ROOT / 'dist'), metavar='DIR', help='where the files go (default: dist)')
    a = p.parse_args()
    if a.matrix:
        left, here = matrix(a.tag)
        print('matrix=' + json.dumps(left))
        print('left=' + ('yes' if left['include'] else 'no'))
        print('here=' + ' '.join(here))
    elif a.binaries:
        names = mine() or sys.exit('This machine builds none: GitHub does')
        for name in names:
            build(name, Path(a.dist) / 'routers')
    else:
        release(a.message, a.dist, a.go)


if __name__ == '__main__':
    main()
