#!/usr/bin/env python3
"""A QFN LATTICE'S RUNG CLASSES switch route_diff's per-pair geometry on for no pair but one of their own nets
(py_router/route_diff.py `_per_pair`). A lattice part laid at a smaller rung declares a net class on its rung lanes'
nets (`lattice_rung_<part>`, recorded with its members in `qfn_lattice_parts`); once any net is in a class of its own,
route_diff builds every pair at per-pair geometry, which floors the pair at the fab tier's nominal width and gap (0.127
mm on two layers) instead of the 0.1 / 0.1 asked -- pairs the lattice never touched lost their launches. The board's
own classes still switch it on as before, and a pair with a net in a rung class keeps it.

  python3 tests/test_pair_geometry_lattice_rung.py

A two-layer synthetic board (tests/oracle/constraint_agreement.py): pair /X_P, /X_N between two pads each, net C on a
pad of its own; route_diff.py at --track-width 0.1 --diff-pair-gap 0.1 --clearance 0.1.

1. C in a LATTICE RUNG CLASS (the class, and the qfn_lattice_parts record naming C a rung member): the pair is built
   at the call's 0.1 mm, no class geometry for it. Fails before: built at 0.127.
2. C in a class of the BOARD's own (the same class, no record): per-pair geometry as before -- the pair at 0.127.
3. THE PAIR'S OWN NETS in the rung class (the record naming them): per-pair geometry as before -- at 0.127.
"""
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests', 'oracle'), os.path.join(ROOT, 'tests')]
import constraint_agreement as ca  # noqa: E402
import run_utils  # noqa: E402

SEG = re.compile(r'\(segment\s*\(start ([0-9.-]+) ([0-9.-]+)\)\s*\(end ([0-9.-]+) ([0-9.-]+)\)'
                 r'\s*\(width ([0-9.]+)\)\s*\(layer "([^"]+)"\)\s*\(net (\d+)\)', re.S)
GEOM = '#435: building diff obstacle map for class geometry'
RUNG = {'name': 'lattice_rung_U9', 'clearance': 0.1, 'track_width': 0.1, 'via_diameter': 0.4, 'via_drill': 0.2,
        'priority': 0}
FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def board(path, patterns, members=None):
    """the fixture; `members`: the nets a qfn_lattice_parts record names a rung's (None: no record)"""
    fps = [{'ref': 'U1', 'x': 10, 'y': 10, 'net_id': 1, 'net_name': '/X_P', 'size': 0.5},
           {'ref': 'U2', 'x': 10, 'y': 11, 'net_id': 2, 'net_name': '/X_N', 'size': 0.5},
           {'ref': 'U3', 'x': 30, 'y': 10, 'net_id': 1, 'net_name': '/X_P', 'size': 0.5},
           {'ref': 'U4', 'x': 30, 'y': 11, 'net_id': 2, 'net_name': '/X_N', 'size': 0.5},
           {'ref': 'U9', 'x': 20, 'y': 30, 'net_id': 3, 'net_name': 'C', 'size': 0.5}]
    saved = dict(ca.NETS)
    ca.NETS.clear()
    ca.NETS.update({1: '/X_P', 2: '/X_N', 3: 'C'})
    try:
        ca.write_board(path, footprints=fps, classes=[dict(RUNG)], patterns=patterns)
    finally:
        ca.NETS.clear()
        ca.NETS.update(saved)
    if members is not None:
        from protected_nets import persist_qfn_lattice_parts
        persist_qfn_lattice_parts(path[:-len('.kicad_pcb')] + '.kicad_pro',
                                  {'U9': {'lanes': len(members), 'out': len(members), 'stubbed': [], 'open': [],
                                          'sizes': {'clearance': 0.12, 'track_width': 0.12, 'via_diameter': 0.45, 'via_drill': 0.2},
                                          'rungs': [{'clearance': 0.1, 'track_width': 0.1, 'via_diameter': 0.4, 'via_drill': 0.2,
                                                     'nets': len(members), 'members': list(members)}]}},
                                  verbose=False)
    run_utils.evidence(path, 'the fixture board')


def route(src, out):
    return subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_diff.py'), src, out,
                           '--nets', '/X_P', '/X_N', '--track-width', '0.1', '--diff-pair-gap', '0.1', '--clearance', '0.1',
                           '--via-size', '0.4', '--via-drill', '0.2'],
                          capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=ROOT)


def widths(path):
    return sorted({round(float(w), 4) for *_xy, w, _l, n in SEG.findall(open(path).read()) if int(n) in (1, 2)})


def arm(td, tag, patterns, members, want, geometry):
    src, out = os.path.join(td, tag + '.kicad_pcb'), os.path.join(td, tag + '_out.kicad_pcb')
    board(src, patterns, members)
    r = route(src, out)
    ok(f'{tag}: route_diff runs', r.returncode == 0 and os.path.exists(out), (r.stdout + r.stderr)[-600:])
    if not os.path.exists(out):
        return
    ok(f'{tag}: ' + ('class geometry is built for the pair (per-pair, as before)' if geometry
                     else 'no class geometry is built for the pair (it keeps the call\'s)'),
       (GEOM in r.stdout) == geometry, [ln for ln in r.stdout.splitlines() if '#435' in ln][:2])
    w = widths(out)
    ok(f'{tag}: the pair\'s copper is {want} mm', w == [want], w)


def main():
    with tempfile.TemporaryDirectory(prefix='pair_rung_') as td:
        print('1. another net in a lattice rung class')
        arm(td, 'rung', [('C', RUNG['name'])], ['C'], 0.1, False)
        print('2. the same class, the board\'s own (no lattice record)')
        arm(td, 'own', [('C', RUNG['name'])], None, 0.127, True)
        print('3. the pair\'s own nets in the rung class')
        arm(td, 'pair', [('/X_*', RUNG['name'])], ['/X_P', '/X_N'], 0.127, True)
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
