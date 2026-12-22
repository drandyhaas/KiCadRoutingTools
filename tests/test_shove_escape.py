#!/usr/bin/env python3
"""Shove escape (shove_escape, route._shove_escape_stage): a pad walled in by
its neighbours' tracks is joined by moving the pieces of those tracks that are
in the way. Runs under --escalation board only (#2244).

The field case: scalenode-cm4, a 0.4 mm pitch connector whose pads were left
open behind a neighbour's track although the board's rules have room for all.

Rows:
  1. default path: under `fab` and `off` the stage closes none, the file is
     byte-identical and shove_escape is not even imported; route.py calls it
     behind the same gate; KICAD_SHOVE_ESCAPE=0 disables it under `board`.
  2. board: A walled in by B's track is joined, B stays whole, held copper is
     where it was, no temporary file stays.
  3. hostile (coarse) rules: the same board under limits twice as wide and a
     .kicad_dru that asks still more of one net. What is laid keeps to them.
  4. held copper round the far pad: nothing kept, file byte-identical.
  5. an exception inside the stage: file byte-identical, no temporary file.
  6. _tie: a path that ends on a pad's edge runs on to the pad's centre; not
     where that tie would come too near another net.
  7. KiCad's verdict: a rule the router does not grade (shortest track piece)
     refuses the result; so do a new finding, a connection lost elsewhere and
     no verdict at all; without kicad-cli the stage does not run.
  8. nets the run holds: one its --nets negates, one it matched itself.
  9. the user's files named like the stage's own stay; a failing last step
     leaves the board as it was.
 10. the run's failure lists and count after a closed net.
  In rows 2 and 3 kicad-cli's own DRC under the board's project finds nothing
  open and nothing wrong (skipped, said so, where there is no kicad-cli).

    python3 tests/test_shove_escape.py
"""
import contextlib
import glob
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import pair_exchange as px                                      # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

FAILS = []


def check(cond, msg):
    print(('PASS ' if cond else 'FAIL ') + msg)
    if not cond:
        FAILS.append(msg)


FINE = dict(clearance=0.15, track=0.2, via=0.5, drill=0.3, ring=0.1)
COARSE = dict(clearance=0.3, track=0.4, via=1.0, drill=0.5, ring=0.25)
DRU = '(version 1)\n(rule wide (condition "A.NetName == \'A\'") ' \
      '(constraint track_width (min 0.5mm)))\n'


def _board(r, wall_far=False, vias=False):
    """Two layers. HOLD: a held rectangle (x 10..30, y 5..25) on both. A: pads
    at (20, 8) and (20, 22). B: a track right under A's top pad and round it,
    on both layers, so that A has no exit without moving B. With `vias` B runs
    on F.Cu only and A's pads stand so near the rectangle that nothing passes
    behind them: one of the two nets has to change layer."""
    b = RoutingBoard(w=40, h=30)
    b.pad('U1', 20.0, 6.0 if vias else 8.0, 'A')
    b.pad('U2', 20.0, 24.0 if vias else 22.0, 'A')
    b.pad('U3', 12.0, 10.0, 'B', tht=True, sx=1.6, sy=1.6)
    b.pad('U4', 28.0, 10.0, 'B', tht=True, sx=1.6, sy=1.6)
    for l in ('F.Cu', 'B.Cu'):
        if l == 'F.Cu' or not vias:
            b.seg(12.0, 10.0, 28.0, 10.0, 'B', w=r['track'], layer=l)
        b.ring([(10.0, 5.0), (30.0, 5.0), (30.0, 25.0), (10.0, 25.0)], 'HOLD_' + l,
               w=0.5, layer=l, locked=True)
        if wall_far:
            b.ring([(18.0, 20.0), (22.0, 20.0), (22.0, 24.0), (18.0, 24.0)],
                   'HOLD_FAR_' + l, w=0.5, layer=l, locked=True)
    return b.text()


def _project(r):
    return {'board': {'design_settings': {
        'rules': {'min_clearance': r['clearance'], 'min_track_width': r['track'],
                  'min_via_diameter': r['via'],
                  'min_through_hole_diameter': r['drill'],
                  'min_via_annular_width': r['ring'],
                  'min_hole_clearance': 0.25, 'min_hole_to_hole': 0.25,
                  'min_copper_edge_clearance': 0.5},
        # a footprint of a synthetic board is in no library
        'rule_severities': {'lib_footprint_issues': 'ignore'}}},
        'net_settings': {'classes': [{
            'name': 'Default', 'clearance': r['clearance'],
            'track_width': r['track'], 'via_diameter': r['via'],
            'via_drill': r['drill']}], 'meta': {'version': 4}},
        'meta': {'filename': 'b.kicad_pro', 'version': 3}}


def _stage(tmp, r=FINE, pol='board', dru=None, wall_far=False,
           vias=False, negated=()):
    """(nets closed, log, file unchanged, path) of the stage on the board."""
    import route
    from design_rules import install_design_rules
    from kicad_parser import parse_kicad_pcb
    from routing_config import GridRouteConfig
    path = os.path.join(tmp, 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(_board(r, wall_far, vias))
    with open(path[:-4] + '_pro', 'w', encoding='utf-8') as fh:
        json.dump(_project(r), fh)
    if dru:
        with open(path[:-4] + '_dru', 'w', encoding='utf-8') as fh:
            fh.write(dru)
    was = open(path, 'rb').read()
    px.opt_in_reset(pol)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        from fab_tiers import set_escalation_policy
        set_escalation_policy(pol)
        cfg = GridRouteConfig(track_width=r['track'], clearance=r['clearance'],
                              via_size=r['via'], via_drill=r['drill'],
                              layers=['F.Cu', 'B.Cu'])
        cfg.hole_to_hole_clearance = 0.25
        cfg.board_edge_clearance = 0.5
        run = parse_kicad_pcb(path)
        install_design_rules(cfg, path, run)
        from protected_nets import stash_hands_off
        stash_hands_off(run, negated)
        n = len(route._shove_escape_stage(path, cfg, project_from=path,
                                          run_pcb=run))
    return n, buf.getvalue(), open(path, 'rb').read() == was, path


def _left(tmp):
    return [os.path.basename(f) for f in glob.glob(os.path.join(tmp, '*.shove*'))]


def _copper(path):
    """[(net name, layer, width)] of the tracks, [(net, size, drill)] of the
    vias, set of the held items' geometry."""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(path)
    nm = {i: n.name for i, n in p.nets.items()}
    held = {(s.start_x, s.start_y, s.end_x, s.end_y, s.layer)
            for s in p.segments if nm.get(s.net_id, '').startswith('HOLD')}
    return ([(nm.get(s.net_id), s.layer, s.width) for s in p.segments],
            [(nm.get(v.net_id), v.size, v.drill) for v in p.vias], held)


def _referee(path):
    """kicad-cli's (open, errors) of the board under its project, or None."""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    out = path + '.drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-error',
                    '-o', out, path], capture_output=True, timeout=120,
                   creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    with open(out, encoding='utf-8') as fh:
        d = json.load(fh)
    return (len(d.get('unconnected_items', [])),
            sorted(v['type'] for v in d['violations']))


def _in_tmp(fn):
    tmp = tempfile.mkdtemp(prefix='shove-')
    try:
        return fn(tmp)
    finally:
        px.opt_in_reset('fab')
        shutil.rmtree(tmp, ignore_errors=True)


def row1_default_path(tmp):
    print('1. default path')
    sys.modules.pop('shove_escape', None)
    for pol in ('fab', 'off'):
        n, log, same, _p = _stage(tmp, pol=pol)
        check(n == 0 and same and 'Shove' not in log
              and 'shove_escape' not in sys.modules and not _left(tmp),
              f'{pol}: nothing ran, file byte-identical')
    os.environ['KICAD_SHOVE_ESCAPE'] = '0'
    try:
        n, log, same, _p = _stage(tmp)
        check(n == 0 and same and 'Shove' not in log,
              'board with KICAD_SHOVE_ESCAPE=0: nothing ran')
    finally:
        del os.environ['KICAD_SHOVE_ESCAPE']
    with open(os.path.join(ROOT, 'py_router', 'route.py'), encoding='utf-8') as fh:
        src = fh.read()
    calls = re.findall(r'(?<!def )_shove_escape_stage\(', src)
    gated = re.findall(r'if _pxs2244\.opt_in\(\):\s+_nsh = set\('
                       r'_shove_escape_stage\(', src)
    check(len(calls) == 1 and len(gated) == 1,
          f'route.py: {len(calls)} call, {len(gated)} behind opt_in()')
    users = [f for f in glob.glob(os.path.join(ROOT, 'py_*', '**', '*.py'),
                                  recursive=True)
             if re.search(r'import shove_escape|from shove_escape',
                          open(f, encoding='utf-8').read())]
    check([os.path.basename(f) for f in users] == ['route.py'],
          f'imported by route.py only {users}')


def _closed(tmp, tag, r, dru, a_min, want_vias=False):
    n, log, same, path = _stage(tmp, r=r, dru=dru, vias=want_vias)
    check(n == 1 and not same and 'kept --' in log,
          f'{tag}: closed {n} ({log.strip()[-200:]})')
    segs, vias, held = _copper(path)
    with open(path + '.in.kicad_pcb', 'w', encoding='utf-8') as fh:
        fh.write(_board(r, vias=want_vias))
    check(held == _copper(path + '.in.kicad_pcb')[2], f'{tag}: held copper as it was')
    low = [s for s in segs if s[2] < (a_min if s[0] == 'A' else r['track']) - 1e-6]
    check(not low and any(s[0] == 'A' for s in segs),
          f'{tag}: no track under its net\'s minimum {low}')
    low = [v for v in vias if v[1] < r['via'] - 1e-6 or v[2] < r['drill'] - 1e-6]
    check(not low and bool(vias) == want_vias,
          f'{tag}: {len(vias)} via(s), none under the minimum {low}')
    check(not _left(tmp), f'{tag}: no temporary file {_left(tmp)}')
    got = _referee(path)
    if got is None:
        print(f'SKIP {tag}: no kicad-cli')
    else:
        check(got == (0, []), f'{tag}: kicad-cli DRC (open, errors) {got}')


def row2_board(tmp):
    print('2. board rules')
    _closed(tmp, 'board', FINE, None, FINE['track'])
    _closed(tmp, 'board, vias', FINE, None, FINE['track'], want_vias=True)


def row3_hostile(tmp):
    print('3. hostile rules')
    _closed(tmp, 'coarse', COARSE, DRU, 0.5)
    _closed(tmp, 'coarse, vias', COARSE, DRU, 0.5, want_vias=True)


def row4_held(tmp):
    print('4. held copper')
    n, log, same, _p = _stage(tmp, wall_far=True)
    check(n == 0 and same and not _left(tmp) and '1 open pad(s)' in log,
          f'nothing kept, byte-identical ({n}, {log.strip()[-120:]})')


def row5_exception(tmp):
    print('5. an exception')
    import shove_escape as sh
    real = sh.changes

    def boom(_bd):
        raise RuntimeError('boom')
    sh.changes = boom
    try:
        n, log, same, _p = _stage(tmp)
    finally:
        sh.changes = real
    check(n == 0 and same and not _left(tmp) and 'boom' in log,
          f'byte-identical, said so ({n}, {log.strip()[-90:]})')


def row6_tie(_tmp):
    print('6. the tie to the pad centre')
    import types
    import shove_escape as sh
    pad = types.SimpleNamespace(layers={0}, r=0.0, x=0.0, y=0.0, polys=[
        [(-0.4, -0.1), (0.4, -0.1), (0.4, 0.1), (-0.4, 0.1)]])
    grp = [{'pads': [pad], 'segs': [], 'vias': []}]
    for tag, near, want in (('free', [], 1), ('blocked', ['x'], 0)):
        bd = types.SimpleNamespace(
            rules=types.SimpleNamespace(track=lambda _n: 0.1), segs=[],
            conflicts=lambda _t, _near=near: _near)
        got = sh._tie(bd, 1, [('t', 0, [(0.4, 0.0), (0.4, 2.0)])], grp)
        ends = [(t.x2, t.y2) for t in got]
        check(ends == [(0.0, 0.0)] * want and bd.segs == got,
              f'{tag}: ties {ends}')


def row7_kicad(tmp):
    print("7. KiCad's verdict")
    from collections import Counter
    import kicad_oracle as ko
    import route
    if ko.find_kicad_cli(warn=False):
        n, log, same, _p = _stage(tmp, dru=(
            '(version 1)\n(rule long (constraint track_segment_length '
            '(min 50mm)))\n'))
        check(n == 0 and same and 'new track_segment_length' in log,
              f'a rule only KiCad grades: not kept ({log.strip()[-160:]})')
    none = (Counter(), {}, Counter({'A': 1}))
    bad = ('t', 'u1', 'u2')
    real, find = route._shove_kicad_drc, ko.find_kicad_cli
    ko.find_kicad_cli = lambda warn=True: 'kicad-cli'
    try:
        for tag, after, want in (
                ('clean', (Counter(), {}, Counter()), 1),
                ('a new finding', (Counter({bad: 1}), {bad: {'B'}},
                                   Counter()), 0),
                ('a pour cut elsewhere', (Counter(), {}, Counter({'GND': 1})),
                 0),
                ('A still open', (Counter(), {}, Counter({'A': 1})), 0),
                ('no verdict', None, 0)):
            route._shove_kicad_drc = lambda p, _f, _c, _a=after: (
                _a if '.shove-' in p else none)
            n, log, same, _p = _stage(tmp)
            check(n == want and same == (not want) and not _left(tmp),
                  f'{tag}: closed {n}')
        ko.find_kicad_cli = lambda warn=True: None
        n, log, same, _p = _stage(tmp)
        check(n == 0 and same and 'no kicad-cli' in log,
              'without kicad-cli: not run, said so')
    finally:
        route._shove_kicad_drc, ko.find_kicad_cli = real, find


def row8_held_by_the_run(tmp):
    print('8. nets the run holds')
    import protected_nets as pn
    n, log, same, _p = _stage(tmp, negated=('B',))
    check(n == 0 and same and '1 open pad(s)' in log, '--nets "!B": B stays')
    pn.note_protection_candidates({'B': 'match group'})
    try:
        n, log, same, _p = _stage(tmp)
    finally:
        pn.consume_protection_candidates()
    check(n == 0 and same and '1 open pad(s)' in log,
          'B matched by this run: B stays')


def row9_files(tmp):
    print("9. the user's files, the last step")
    import route
    mine = [os.path.join(tmp, 'b.shove' + e) for e in ('.notes', '.kicad_pcb')]
    for f in mine:
        with open(f, 'w', encoding='utf-8') as fh:
            fh.write('mine')
    real = os.replace

    def full(*_a, **_k):
        raise OSError('no space left')
    route.os.replace = full
    try:
        n, log, same, _p = _stage(tmp)
    finally:
        route.os.replace = real
    check(n == 0 and same and 'no space left' in log,
          f'last step fails: board as it was ({log.strip()[-90:]})')
    check(sorted(_left(tmp)) == ['b.shove.kicad_pcb', 'b.shove.notes']
          and all(open(f, encoding='utf-8').read() == 'mine' for f in mine),
          f'only the user\'s files are left {_left(tmp)}')


def row10_settle(_tmp):
    print('10. the failure lists')
    from route import _shove_settle
    n1, i1, n2, i2 = ['A', 'C'], [1, 3], ['D'], [4]
    mp = [{'net_name': 'A', 'net_id': 1}, {'net_name': 'E', 'net_id': 5}]
    got = _shove_settle({1, 9}, [(n1, i1), (n2, i2)], mp)
    check(got == 1 and (n1, i1, n2, i2) == (['C'], [3], ['D'], [4])
          and [m['net_id'] for m in mp] == [5],
          'A (1) leaves both lists and counts once; 9, not of this run, does '
          'not count')


def main():
    for row in (row1_default_path, row2_board, row3_hostile, row4_held,
                row5_exception, row6_tie, row7_kicad, row8_held_by_the_run,
                row9_files, row10_settle):
        _in_tmp(row)
    print(f'\n{len(FAILS)} failure(s)')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
