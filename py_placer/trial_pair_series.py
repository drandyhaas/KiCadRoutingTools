#!/usr/bin/env python3
"""Trial-route rigid translations of a differential pair's two series parts (#2183).

Run from the repository root on a placement before routing the selected
nets. Supply a board_score length file and the name of a two-leg, two-net
series group. Use total mode or pin_pair with explicit pads for all four
nets. Each named path must touch its series part. The matcher also has to
pass its own checks, which may use total copper on older routers or under
a binding KiCad skew rule. Other groups in the file must also pass before
a suggestion is made. Each offset is an absolute displacement in mm from
the input. The original pose is always tried first.

  python3 py_placer/trial_pair_series.py placed.kicad_pcb trials \
      --length-groups groups.json --group pair --offset 0 2 \
      --layers F.Cu B.Cu --track-width 0.15 --diff-pair-gap 0.25

The new directory holds inputs, routes, logs and report.json. This is a
bounded search. No passing trial says nothing about untried poses. Check
the complete design before copying a suggestion into a placement run.
"""
import _path  # noqa: F401
import argparse
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import sys

from board_score import LENGTH_GROUP_KEYS, score_length
from copy_board import copy_board
from kicad_parser import parse_kicad_pcb
from net_queries import literal_net_pattern, pin_pair_pads
from placement.reconcile import discover_mechanical, load_mechanical
from placement.pair_series import junction_geometry, pair_junctions, split_reasons
from reference_plane import reference_plane_report

KRT_TOOL = {'scope': ['placement', 'combined'], 'kind': 'conditional'}
ROOT = Path(__file__).resolve().parents[1]


def _target(pcb, groups, name):
    if not isinstance(groups, dict) or not isinstance(groups.get(name), dict):
        raise ValueError(f'no length group {name!r}')
    for label, g in groups.items():
        if not isinstance(g, dict) or set(g) - LENGTH_GROUP_KEYS:
            raise ValueError(f'invalid group or unknown key in {label}')
        if ('nets' in g) == ('chains' in g) or g.get('mode', 'total') not in ('total', 'pin_pair'):
            raise ValueError(f'{label}: invalid members or mode')
        members = g['chains'] if 'chains' in g else [g['nets']]
        if members != 'auto':
            if not (isinstance(members, list) and members and all(
                    isinstance(leg, list) and leg and all(isinstance(n, str) and n for n in leg)
                    and len(set(leg)) == len(leg) for leg in members)):
                raise ValueError(f'{label}: invalid nets or chains')
            paths = [min(tuple(leg), tuple(reversed(leg))) for leg in members]
            if len(set(paths)) != len(paths):
                raise ValueError(f'{label}: repeated chain')
            count = len(paths) if 'chains' in g else len(g['nets'])
            if count < 2 and g.get('min_mm') is None and g.get('max_mm') is None:
                raise ValueError(f'{label}: a single member needs a bound')
        for k in ('min_mm', 'max_mm', 'tolerance_mm'):
            if k not in g or (g[k] is None and k != 'tolerance_mm'):
                continue
            if type(g[k]) not in (int, float) or not math.isfinite(g[k]) or g[k] < 0:
                raise ValueError(f'{label}: invalid {k}')
        lo, hi = g.get('min_mm'), g.get('max_mm')
        if lo is not None and hi is not None and lo > hi:
            raise ValueError(f'{label}: min_mm exceeds max_mm')
    group = groups[name]
    if 'nets' in group or (group.get('mode') != 'pin_pair' and 'pads' in group):
        raise ValueError('the trial group needs explicit chains and pads require pin_pair mode')
    for junction in pair_junctions(pcb)[0]:
        legs = [[pcb.nets[i].name for i in side] for side in zip(*junction.pair_nets)]
        if group.get('chains') in (legs, legs[::-1], [leg[::-1] for leg in legs],
                                   [leg[::-1] for leg in legs[::-1]]):
            if group.get('mode') == 'pin_pair':
                pads = group.get('pads')
                if not isinstance(pads, dict) or set(pads) != {n for leg in legs for n in leg}:
                    raise ValueError('pin_pair needs explicit pads for all four nets')
                for pair in junction.pair_nets:
                    for nid, ref in zip(pair, (junction.p_ref, junction.n_ref)):
                        net = pcb.nets[nid].name
                        names = pads[net]
                        if not (isinstance(names, list) and len(names) == 2 and
                                all(isinstance(s, str) and s for s in names)):
                            raise ValueError(f'{net}: name two copper pads')
                        endpoints = pin_pair_pads(pcb, nid, names)
                        if ref not in {p.component_ref for p in endpoints}:
                            raise ValueError(f'{net}: lane must include series part {ref}')
            return junction
    raise ValueError('chains do not describe one detected series junction')


def _run(folder, row, script, *args):
    argv = [str(ROOT / script), *map(str, args)]
    row['commands'].append(shlex.join(['python3', '-X', 'utf8', *argv]))
    # Trial commands and their temporary paths do not belong in a live manifest.
    env = dict(os.environ)
    env.pop('REDO_MANIFEST', None)
    env.pop('PLACEMENT_MANIFEST', None)
    with (folder / 'trial.log').open('a', encoding='utf-8') as log:
        print(row['commands'][-1], file=log, flush=True)
        rc = subprocess.run([sys.executable, '-X', 'utf8', *argv], env=env,
                            stdout=log, stderr=subprocess.STDOUT).returncode
    row['checks'][Path(script).stem] = rc
    return rc == 0


def _trial(a, pcb, junction, refs, nets, spec, group, index, offset):
    folder = a.directory / str(index)
    folder.mkdir()
    placed, routed = folder / 'pose.kicad_pcb', folder / 'route.kicad_pcb'
    dx, dy = offset
    row = {'offset_mm': offset, 'commands': [], 'checks': {}, 'eligible': False,
           'log': str(folder / 'trial.log')}

    def run(script, *args):
        return _run(folder, row, script, *args)

    intent = ['--intent', a.intent] if a.intent else []
    ops = []
    for ref in refs:
        f = pcb.footprints[ref]
        ops.extend(['set', ref, round(f.x + dx, 6), round(f.y + dy, 6)])
    # Refuse pre-routed members before allowing unrelated copper to stay.
    if index:
        if not run('py_placer/place_pose.py', a.board, placed, '--strict-legal',
                   '--allow-routed', *intent, *ops):
            return dict(row, reason='pose refused')
    else:
        copy_board(str(a.board), str(placed))
    pose = parse_kicad_pcb(str(placed))
    reasons = split_reasons(junction_geometry(pose, junction))
    if reasons:
        return dict(row, reason=', '.join(reasons))
    if not run('py_tools/check_assembly.py', placed, '--baseline', a.board, *intent):
        return dict(row, reason='assembly check failed')
    if a.intent:
        plan = folder / 'floorplan.json'
        mech = discover_mechanical(str(a.board))
        if not run('py_tools/check_floorplan.py', placed, *intent, '--json', plan,
                   *(['--mechanical', mech] if mech else [])):
            return dict(row, reason='floorplan check failed')
        # Include warnings, e.g. a driver proximity limit.
        findings = json.loads(plan.read_text(encoding='utf-8'))['violations']
        if findings:
            return dict(row, reason='floorplan findings', findings=findings)
    # Keep every existing project floor. For a standalone board let the
    # router create a project on the copy so KiCad sees the trial rules.
    row['project_rules'] = 'input' if a.board.with_suffix('.kicad_pro').is_file() else 'trial'
    preserve = ['--no-fix-drc-settings'] if row['project_rules'] == 'input' else []
    lanes = []
    if group.get('mode') == 'pin_pair':
        lanes = ['--diff-pair-intra-lane',
                 *(f"{net}={':'.join(group['pads'][net])}" for net in nets)]
    if not run('py_router/route_diff.py', placed, routed, '--nets', *nets, *lanes,
               *preserve, '--layers', *a.layers, '--track-width', a.track_width,
               '--diff-pair-gap', a.diff_pair_gap, '--diff-pair-intra-match',
               '--ac-couple-match', '--length-match-tolerance', group.get('tolerance_mm', 0.1),
               '--json-out', folder / 'matcher.json'):
        return dict(row, reason='routing failed')
    if not routed.with_suffix('.kicad_pro').is_file():
        return dict(row, reason='missing trial project rules')
    route = json.loads((folder / 'matcher.json').read_text(encoding='utf-8'))
    row['matcher'] = [r for r in route.get('ac_coupled_xnets', [])
                      if set(r['p_nets'] + r['n_nets']) == set(nets)]
    drc = run('py_router/check_drc.py', routed)
    # A placement normally still has bare nets. Check the routed board
    # and explicitly require every member of this junction to be connected.
    connected = run('py_router/check_connected.py', routed, '--routed-only')
    row['checks']['routed_only'] = row['checks']['check_connected']
    selected = run('py_router/check_connected.py', routed, '--nets',
                   *(literal_net_pattern(n) for n in nets))
    grades = score_length(str(routed), str(spec))['groups']
    row.update(board=str(routed), groups=grades)
    bad = [name for name, g in grades.items() if not g.get('pass') or g.get('missing_nets')]
    result = grades[a.group]
    if 'spread_mm' not in result:
        return dict(row, reason='chain unmeasured')
    paths = {k: v['track_mm'] for k, v in result['chains'].items()}
    row['skew_to_remove_mm'] = max(0, round(result['spread_mm'] - result['tolerance_mm'], 4))
    if group.get('max_mm') is not None:
        row['remaining_mm'] = {k: round(group['max_mm'] - v, 4) for k, v in paths.items()}
    if not (drc and connected and selected):
        return dict(row, reason='DRC or connectivity failed')
    if bad:
        return dict(row, reason='length groups did not pass', failed=bad)
    if len(row['matcher']) != 1 or row['matcher'][0]['status'] not in (
            'matched', 'within-tolerance'):
        return dict(row, reason='no verified AC match')
    pairs = {(r['p_net'], r['n_net']): r for r in route.get('pair_reports', [])}
    for side in zip(nets[::2], nets[1::2]):
        pair = pairs.get(side, {})
        copper = pair.get('copper') or {}
        if pair.get('outcome') != 'coupled' or copper.get('error') or not copper.get('coupled'):
            return dict(row, reason=f'no verified coupled route on {side[0]} and {side[1]}')
    if a.require_reference:
        board = parse_kicad_pcb(str(routed))
        ids = [i for i, n in board.nets.items() if n.name in nets]
        ref = reference_plane_report(board, ids)
        row['reference'] = t = ref['totals']
        if ref['unmodelled_zones'] or t['length_mm'] <= 0 or any(
                t[k] for k in ('void_mm', 'partial_crossings', 'reference_changes', 'unreferenced_mm')):
            return dict(row, reason='reference continuity unproven')
    if index:
        row['replay'] = shlex.join(['python3', '-X', 'utf8', str(ROOT / 'py_placer/place_pose.py'),
                                    str(a.board), str(a.directory / 'retry.kicad_pcb'),
                                    '--strict-legal', '--allow-routed', *intent, *map(str, ops)])
    return dict(row, eligible=True)


def search(a):
    groups = a.length_groups.read_bytes()
    doc = json.loads(groups.decode('utf-8'))
    pcb = parse_kicad_pcb(str(a.board))
    j = _target(pcb, doc, a.group)
    refs = [j.p_ref, j.n_ref]
    ids = [i for pair in j.pair_nets for i in pair]
    nets = [pcb.nets[i].name for i in ids]
    if any(item.net_id in ids for items in (pcb.segments, pcb.vias) for item in items):
        raise ValueError('route trials need a placement without copper on the selected nets')
    offsets = [(0., 0.)] + (a.offset or [(0, 2), (0, -2), (2, 0), (-2, 0)])
    if len(offsets) > 17 or not all(math.isfinite(x) for pair in offsets for x in pair):
        raise ValueError('give at most 16 finite offsets')
    if not all(math.isfinite(x) and x > 0 for x in (a.track_width, a.diff_pair_gap)):
        raise ValueError('track width and gap must be positive')
    a.directory.mkdir(parents=True)
    spec = a.directory / 'groups.json'
    spec.write_bytes(groups)
    locked = [r for r in refs if pcb.footprints[r].locked]
    mech = discover_mechanical(str(a.board))
    fixed = []
    if mech:
        facts = load_mechanical(mech)
        fixed = [r for r in refs if r in facts['poses'] or r in facts['edges']]
    rows = []
    for i, offset in enumerate(offsets[:1] if locked or fixed else offsets):
        rows.append(_trial(a, pcb, j, refs, nets, spec, doc[a.group], i, offset))
    passing = [i for i, r in enumerate(rows) if r['eligible']]
    best = min(passing, key=lambda i: math.hypot(*offsets[i]), default=None)
    return {'refs': refs, 'locked': locked, 'mechanical': fixed, 'trials': rows, 'best': best,
            'decision': 'keep' if best == 0 else 'suggest' if best else 'no verified pose',
            'replay': rows[best]['replay'] if best else None}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('board', type=Path)
    p.add_argument('directory', type=Path, help='new trial directory')
    p.add_argument('--length-groups', required=True, type=Path)
    p.add_argument('--group', required=True)
    p.add_argument('--offset', type=float, nargs=2, action='append', metavar=('DX', 'DY'))
    p.add_argument('--layers', nargs='+', required=True)
    p.add_argument('--track-width', type=float, required=True)
    p.add_argument('--diff-pair-gap', type=float, required=True)
    p.add_argument('--intent')
    p.add_argument('--require-reference', action='store_true')
    a = p.parse_args()
    try:
        report = search(a)
    except (ValueError, KeyError, TypeError, OSError, OverflowError) as ex:
        p.error(str(ex))
    path = a.directory / 'report.json'
    path.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    if any(r.get('project_rules') == 'trial' for r in report['trials']):
        print('No input project. Verify the generated trial rules before applying a move.')
    print(f"{report['decision']} for {', '.join(report['refs'])}. See {path}")
    if report['replay']:
        print(report['replay'])
    return 0 if report['best'] is not None else 4


if __name__ == '__main__':
    sys.exit(main())
