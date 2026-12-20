#!/usr/bin/env python3
"""The PCM catalogue entry of the IPC build: a second entry, for KiCad 11+.

The plugin ships as two builds of one PCM package: the SWIG build (`main`,
KiCad 9 and 10, `runtime: swig`) and the IPC build (this branch, KiCad 11
and later, `runtime: ipc`). metadata.json lists both; package_pcm.py builds
this tree's zip (`build_runtime`: the IPC manifest plugin.json is here) from
the entry for VERSION and that runtime.

  1. metadata.json: every IPC entry declares kicad_version 11.0 or later and
     no maximum, and has a SWIG entry beside it for the same version where
     main released one; no SWIG entry's range reaches 11 once it declares a
     maximum; VERSION has exactly one entry of this tree's runtime, whose
     download_url is the -ipc zip (check_release_version agrees);
  2. package_pcm's inner metadata for VERSION: one entry, runtime ipc,
     kicad_version 11.0, no download_* fields; the zip name ends -ipc;
     update_metadata patches the IPC entry, never the SWIG one of the same
     version;
  3. both validate against KiCad 11's OWN pcm.v1 and pcm.v2 schemas (from a
     KiCad 11 install: $KICAD_PCM_SCHEMAS, else the schemas directory of a
     KiCad 11 bundle kicad_locate finds), with jsonschema.

Exit 0 pass, 1 fail, 77 SKIP when 1-2 pass but no KiCad 11 schemas or no
jsonschema were found to run 3 with (said by name -- not a pass).
"""
import copy
import glob
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router')]
FAILS = []


def check(name, ok, detail=''):
    print(('  [ok] ' if ok else '  [FAIL] ') + name
          + ('' if ok or not detail else '  -- ' + str(detail)))
    if not ok:
        FAILS.append(name)


def vtuple(s):
    return tuple(int(p) for p in str(s).split('.'))


def schema_dir():
    """A directory holding KiCad 11's pcm.v1/v2 schemas, or None."""
    cands = []
    if os.environ.get('KICAD_PCM_SCHEMAS'):
        cands.append(os.environ['KICAD_PCM_SCHEMAS'])
    try:
        import kicad_locate
        for app in kicad_locate.darwin_bundle_patterns(os.path.expanduser('~')):
            for b in glob.glob(app):
                cands.append(os.path.join(b, 'Contents', 'SharedSupport', 'schemas'))
    except Exception:                                        # noqa: BLE001
        pass
    cands += glob.glob(os.path.expanduser('~/krt/k11/KiCad/KiCad.app/Contents/SharedSupport/schemas'))
    cands += ['/usr/share/kicad/schemas', '/usr/local/share/kicad/schemas']
    cands += glob.glob(r'C:\Program Files\KiCad\*\share\kicad\schemas')
    for d in cands:
        if os.path.isfile(os.path.join(d, 'pcm.v2.schema.json')):
            return d
    return None


def main():
    import package_pcm as P
    meta = json.loads(Path(ROOT, 'metadata.json').read_text())
    version = Path(ROOT, 'VERSION').read_text().strip()
    runtime = P.build_runtime()
    print(f'1. metadata.json (VERSION {version}, this tree builds runtime {runtime})')
    check('this tree is the IPC build (plugin.json)', runtime == 'ipc')
    ipc = [v for v in meta['versions'] if P.entry_runtime(v) == 'ipc']
    swig = [v for v in meta['versions'] if P.entry_runtime(v) == 'swig']
    check('there is an IPC entry', bool(ipc))
    check('every IPC entry is for KiCad 11.0 or later, with no maximum',
          all(vtuple(v['kicad_version']) >= (11, 0) and 'kicad_version_max' not in v
              for v in ipc), [(v['version'], v.get('kicad_version')) for v in ipc])
    check('no SWIG entry that declares a maximum reaches KiCad 11',
          all(vtuple(v['kicad_version_max']) < (11, 0)
              for v in swig if 'kicad_version_max' in v),
          [(v['version'], v.get('kicad_version_max')) for v in swig])
    swig_versions = {v['version'] for v in swig}
    check('the IPC entries ride beside the SWIG ones (a second entry of one package)',
          bool(swig_versions) and all(
              v['version'] in swig_versions or vtuple(v['version']) > max(map(vtuple, swig_versions))
              for v in ipc), sorted(swig_versions)[-3:])
    try:
        entry = P.version_entry(meta, version, runtime)
    except ValueError as e:
        entry = None
        check(f'one {runtime} entry for {version}', False, e)
    if entry is not None:
        check(f'its download_url is the {P.zip_name_for(version, runtime)} asset',
              entry.get('download_url', '').endswith(
                  f'/releases/download/v{version}/{version and P.zip_name_for(version, runtime)}'),
              entry.get('download_url'))
    r = subprocess.run([sys.executable, os.path.join(ROOT, 'check_release_version.py')],
                       capture_output=True, text=True, cwd=ROOT)
    check('check_release_version agrees', r.returncode == 0, (r.stdout + r.stderr)[-300:])

    print('2. package_pcm / update_metadata')
    stage = Path(tempfile.mkdtemp(prefix='krt_pcm_'))
    inner = None
    try:
        P.write_top_level(stage, version)
        inner = json.loads((stage / 'metadata.json').read_text())
        iv = inner['versions']
        check('the zip\'s metadata has one entry: the IPC one for VERSION, KiCad 11.0',
              len(iv) == 1 and iv[0]['version'] == version and iv[0]['runtime'] == 'ipc'
              and iv[0]['kicad_version'] == '11.0', iv)
        check('... with no download_* field',
              not any(k.startswith('download_') or k == 'install_size' for k in iv[0]))
    except Exception as e:                                   # noqa: BLE001
        check('write_top_level builds the inner metadata', False, repr(e))
    check('the IPC zip is named apart', P.zip_name_for(version, 'ipc').endswith('-ipc.zip')
          and P.zip_name_for(version, 'swig') == f'KiCadRoutingTools-{version}.zip')
    # update_metadata: a sidecar for the IPC zip patches the IPC entry only,
    # on a metadata that also has a SWIG entry of the same version
    work = Path(tempfile.mkdtemp(prefix='krt_pcm_upd_'))
    m2 = copy.deepcopy(meta)
    twin = copy.deepcopy(entry or {'version': version, 'status': 'testing',
                                   'kicad_version': '9.0'})
    twin.update(runtime='swig', kicad_version='9.0', kicad_version_max='10.99',
                download_url=f'https://example.invalid/v{version}/KiCadRoutingTools-{version}.zip')
    m2['versions'].append(twin)
    (work / 'metadata.json').write_text(json.dumps(m2, indent=2))
    side = work / 'side.json'
    side.write_text(json.dumps({'version': version, 'runtime': 'ipc',
                                'filename': P.zip_name_for(version, 'ipc'),
                                'download_sha256': 'a' * 64, 'download_size': 123,
                                'install_size': 456}))
    r = subprocess.run([sys.executable, os.path.join(ROOT, 'update_metadata.py'),
                        '--metadata', str(work / 'metadata.json'), '--sidecar', str(side),
                        '--repo', 'owner/repo'], capture_output=True, text=True)
    got = json.loads((work / 'metadata.json').read_text())
    pi = [v for v in got['versions'] if v['version'] == version and P.entry_runtime(v) == 'ipc']
    ps = [v for v in got['versions'] if v['version'] == version and P.entry_runtime(v) == 'swig']
    check('update_metadata patches the IPC entry and leaves the SWIG twin',
          r.returncode == 0 and pi and pi[-1]['download_sha256'] == 'a' * 64
          and pi[-1]['download_url'].endswith(P.zip_name_for(version, 'ipc'))
          and all(v['download_sha256'] != 'a' * 64 for v in ps),
          (r.stdout + r.stderr)[-300:])

    print('3. KiCad 11\'s own PCM schemas')
    d = schema_dir()
    try:
        import jsonschema
    except ImportError:
        jsonschema = None
    if FAILS:
        pass
    elif d is None or jsonschema is None:
        print('SKIP: ' + ('no KiCad 11 pcm schemas found (set KICAD_PCM_SCHEMAS)'
                          if d is None else 'no jsonschema') + ' -- 1 and 2 passed, '
              'the schema validation did not run')
        return 77
    else:
        print(f'  schemas: {d}')
        for name in ('pcm.v1.schema.json', 'pcm.v2.schema.json'):
            schema = json.loads(Path(d, name).read_text())
            for what, doc in (('metadata.json (the catalogue entry)', meta),
                              ('the zip\'s metadata.json', inner)):
                if doc is None:
                    continue
                errs = sorted(jsonschema.Draft7Validator(schema).iter_errors(doc),
                              key=lambda e: list(e.path))
                check(f'{what} validates against {name}', not errs,
                      [f"{list(e.path)}: {e.message[:120]}" for e in errs[:3]])
    print()
    print('ALL OK' if not FAILS else f'{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
