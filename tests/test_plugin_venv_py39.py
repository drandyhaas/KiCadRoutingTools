#!/usr/bin/env python3
"""The plugin's requirements install on macOS's own Python 3.9 with its own pip.

KiCad 11 provisions the IPC plugin's venv from requirements.txt with the
interpreter its preferences name -- /usr/bin/python3 on macOS by default,
which is Python 3.9.6 with pip 21.2.4. There `pyobjc-framework-Cocoa`'s
newest cp39 wheel (12.0) pulls `pyobjc-core>=12.0`, whose only candidate for
3.9 is the YANKED 12.0 sdist; that pip takes a yanked release when nothing
else matches, the sdist does not build, and the whole venv failed to install
(measured on 11.0.0-rc1's machine: `pip install -r requirements.txt` exit 1
in pyobjc-core's build). A newer pip refuses the yanked core and backtracks
to pyobjc 11.1, the last release for 3.9 -- the pair the file must pin there.

  1. (always) requirements.txt read for a darwin Python 3.9 (its markers
     evaluated): pyobjc-framework-Cocoa and pyobjc-core are both held below
     12, and for a darwin Python 3.12 Cocoa is not held at all;
  2. (--install, macOS only) a fresh venv from /usr/bin/python3 with the pip
     it ships, `pip install -r requirements.txt`, must exit 0 and import
     what the plugin imports (kipy, wx, numpy, scipy, shapely, PIL, AppKit).

Exit 0 pass, 1 fail, 77 SKIP (no `packaging` to read markers with; --install
off macOS or without a 3.9 /usr/bin/python3).
"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REQ = os.path.join(ROOT, 'requirements.txt')
FAILS = []


def check(name, ok, detail=''):
    print(('  [ok] ' if ok else '  [FAIL] ') + name
          + ('' if ok or not detail else '  -- ' + str(detail)))
    if not ok:
        FAILS.append(name)


def _packaging():
    try:
        from packaging.requirements import Requirement
        from packaging.version import Version
    except ImportError:
        try:
            from pip._vendor.packaging.requirements import Requirement
            from pip._vendor.packaging.version import Version
        except ImportError:
            return None, None
    return Requirement, Version


def requirements_for(env, Requirement):
    """{name: [specifier, ...]} of every requirement whose marker holds in ENV."""
    out = {}
    with open(REQ, encoding='utf-8') as fh:
        for line in fh:
            bare = line.split('#', 1)[0].strip()
            if not bare:
                continue
            r = Requirement(bare)
            if r.marker is not None and not r.marker.evaluate(env):
                continue
            out.setdefault(r.name.lower(), []).append(r.specifier)
    return out


def held_below(specs, version, Version):
    """True when every version >= VERSION is refused by one of SPECS."""
    probe = [Version(v) for v in (version, version + '.0.1', '13.0', '99')]
    return all(any(not s.contains(p, prereleases=True) for s in specs) for p in probe)


def install_leg():
    py = '/usr/bin/python3'
    if sys.platform != 'darwin' or not os.path.exists(py):
        print('SKIP: --install needs macOS and its /usr/bin/python3')
        return 77
    ver = subprocess.run([py, '-c', 'import sys; print("%d.%d" % sys.version_info[:2])'],
                         capture_output=True, text=True).stdout.strip()
    if ver != '3.9':
        print(f'SKIP: /usr/bin/python3 is {ver}, not the 3.9 this guards')
        return 77
    work = tempfile.mkdtemp(prefix='krt_venv39_')
    venv = os.path.join(work, 'venv')
    subprocess.run([py, '-m', 'venv', venv], check=True)
    vpy = os.path.join(venv, 'bin', 'python')
    pipv = subprocess.run([vpy, '-m', 'pip', '--version'], capture_output=True,
                          text=True).stdout.strip()
    print(f'  fresh venv {venv}: {pipv}')
    r = subprocess.run([vpy, '-m', 'pip', 'install', '-r', REQ],
                       capture_output=True, text=True, timeout=1800)
    tail = (r.stdout + r.stderr).strip().splitlines()[-4:]
    check('pip install -r requirements.txt exits 0', r.returncode == 0, tail)
    r = subprocess.run([vpy, '-c', 'import kipy, wx, numpy, scipy, shapely, PIL, AppKit'],
                       capture_output=True, text=True)
    check('the plugin\'s imports load', r.returncode == 0, r.stderr[-400:])
    return 0


def main():
    Requirement, Version = _packaging()
    if Requirement is None:
        print('SKIP: no `packaging` (nor pip\'s vendored copy) to read markers with')
        return 77
    base = {'sys_platform': 'darwin', 'platform_system': 'Darwin',
            'os_name': 'posix', 'implementation_name': 'cpython',
            'platform_python_implementation': 'CPython'}
    print('1. requirements.txt for a darwin Python 3.9 (KiCad 11\'s /usr/bin/python3)')
    r39 = requirements_for(dict(base, python_version='3.9',
                                python_full_version='3.9.6'), Requirement)
    for name in ('pyobjc-framework-cocoa', 'pyobjc-core'):
        check(f'{name} held below 12', name in r39
              and held_below(r39[name], '12.0', Version), r39.get(name))
    r312 = requirements_for(dict(base, python_version='3.12',
                                 python_full_version='3.12.8'), Requirement)
    check('for a darwin Python 3.12, Cocoa is listed and not held below 12',
          'pyobjc-framework-cocoa' in r312
          and not held_below(r312['pyobjc-framework-cocoa'], '12.0', Version),
          r312.get('pyobjc-framework-cocoa'))
    if '--install' in sys.argv[1:]:
        print('2. a fresh venv from /usr/bin/python3, its own pip')
        if install_leg() == 77:
            return 77
    print()
    print('ALL OK' if not FAILS else f'{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
