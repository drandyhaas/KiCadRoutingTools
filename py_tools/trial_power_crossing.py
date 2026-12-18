#!/usr/bin/env python3
"""Compare one signal crossing against explicit pour voltage budgets (#2186).

Start from the power-routed board with the selected signal still bare.
Use check_power_drop's loads format with max_drop_mv on every watched net.
Each trial starts from the same saved input. Only the signal is requested.
A failing crossing gets one retry with higher costs on the affected pour
layers. Connectivity covers the signal, watched rails and routed copper.
Other bare nets can wait for later routing. Use solid pours only.

    python3 py_tools/trial_power_crossing.py power.kicad_pcb trials \
        --signal SIG --layers F.Cu B.Cu --loads loads.json \
        --track-width 0.2 --via-size 0.6 --via-drill 0.3 --same-net-pad-clearance 0.1

The new directory holds both routes, command logs and report.json.
Exit 0 means a checked route met the modeled budgets, 4 means none did,
and 2 means invalid input. No output is promoted to the input board.
"""
import _path  # noqa: F401
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time

from check_drc import pad_copper_layers
from copy_board import copy_board
from kicad_parser import pad_zone_connection, parse_kicad_pcb
from net_queries import expand_net_patterns, literal_net_pattern
from plane_fill_model import release_fill_models
from power_drop import read_loads, solve_net

KRT_TOOL = {'scope': ['routing', 'combined'], 'kind': 'conditional'}
ROOT = Path(__file__).resolve().parents[1]


def _loads(path):
    model = read_loads(str(path))
    for name, spec in model.items():
        limit = spec.get('max_drop_mv')
        if type(limit) not in (int, float) or not math.isfinite(limit) or limit < 0:
            raise ValueError(f'{name}: give a finite nonnegative max_drop_mv')
        if not spec['sources'] or not spec['loads'] or not all(
                math.isfinite(v) for v in spec['loads'].values()):
            raise ValueError(f'{name}: specify sources and finite loads')
        if set(spec['sources']).intersection(spec['loads']):
            raise ValueError(f'{name}: a source cannot also be a load')
    return model


def _unsupported_fill(board):
    # Hatch geometry is outside the fill model.
    if re.search(r'\(\s*mode\s+"?hatch"?\s*\)', Path(board).read_text(encoding='utf-8')):
        return 'hatched fill is not modeled'
    rules = Path(board).with_suffix('.kicad_dru')
    if not rules.is_file():
        return None
    text = rules.read_text(encoding='utf-8')
    if 'zone_connection' not in text:
        return None
    from design_rules import validate_dru_structure
    from kicad_dru import _parse_nodes, _tokenize
    try:
        validate_dru_structure(text)
    except ValueError as exc:
        return f'invalid custom rules: {exc}'
    # measure() independently requires solid zones and solid pad connections.
    # An override to solid is therefore a no-op, whatever its scope. Inspect
    # every clause, including repeated constraints, without guessing which
    # conditions KiCad will match or interpreting comments as rules.
    for rule in _parse_nodes(_tokenize(text)):
        for clause in rule[2:]:
            if (clause[:2] == ['constraint', 'zone_connection']
                    and clause[2:] != ['solid']):
                return f'custom zone connection in rule {rule[1]!r} is not modeled'


def measure(board, model, mesh):
    """Solve on a fresh parse for each copper state, even on restore."""
    start = time.monotonic()
    unsupported = _unsupported_fill(board)
    pcb = parse_kicad_pcb(str(board))
    by_name = {n.name: i for i, n in pcb.nets.items()}
    rails, calls = {}, 0
    try:
        for name, spec in model.items():
            row = rails[name] = dict(spec, status='unresolved')
            nid = by_name.get(name)
            if not nid:
                row['reason'] = 'unknown rail'
                continue
            if any(s.net_id == nid and getattr(s, 'graphic', False) for s in pcb.segments):
                row['reason'] = 'graphic copper on watched rail is not in the model'
                continue
            if unsupported:
                row['reason'] = unsupported
                continue
            zones = [z for z in pcb.zones if z.net_id == nid]
            pads = pcb.pads_by_net.get(nid, ())
            if any(z.pad_connection != 'solid' or any(
                    z.layer in pad_copper_layers(p, pcb.board_info.copper_layers)
                    and pad_zone_connection(p, z) != 'solid' for p in pads) for z in zones):
                row['reason'] = 'only solid pad-to-pour connections are modeled'
                continue
            calls += 1
            r = solve_net(pcb, nid, spec['sources'], spec['loads'], pour_mesh_mm=mesh)
            row['solve'] = r
            if not r['complete'] or r['max_drop_mv'] is None or any(
                    not math.isfinite(load['drop_mv']) for load in r['loads']):
                row['reason'] = 'incomplete load model or disconnected pads'
                continue
            if (not zones or Counter(z.layer for z in zones) !=
                    Counter(p['layer'] for p in r['pours'])):
                row['reason'] = 'missing or incomplete modeled fill'
                continue
            worst = max(r['loads'], key=lambda load: load['drop_mv'])
            margin = spec['max_drop_mv'] - worst['drop_mv']
            row.update(worst_load=worst['pad'], drop_mv=worst['drop_mv'],
                       margin_mv=round(margin, 6), over=r['over'],
                       status='pass' if margin >= 0 and not r['over'] else 'fail')
    finally:
        release_fill_models(pcb)
    return {'rails': rails, 'solves': calls, 'solve_seconds': round(time.monotonic() - start, 4)}


def _fixed(pcb, signal):
    """Reject a retry that moved other copper, a pour boundary or the endpoints."""
    def name(item):
        net = pcb.nets.get(item.net_id)
        return net.name if net else ''

    return (Counter((name(s), s.layer, s.start_x, s.start_y, s.end_x, s.end_y, s.width)
                    for s in pcb.segments if name(s) != signal),
            Counter((name(v), v.x, v.y, v.size, v.drill, tuple(v.layers))
                    for v in pcb.vias if name(v) != signal),
            Counter((name(z), z.layer, tuple(z.polygon), z.clearance, z.min_thickness,
                     z.priority, z.pad_connection, tuple(map(tuple, z.holes or [])),
                     z.island_removal_mode, z.island_area_min) for z in pcb.zones),
            Counter((ref, p.pad_number, name(p), p.global_x, p.global_y, f.layer)
                    for ref, f in pcb.footprints.items() for p in f.pads))


def _command(row, tool, *args):
    argv = [str(ROOT / 'py_router' / tool), *map(str, args)]
    cmd = shlex.join(['python3', '-X', 'utf8', *argv])
    env = dict(os.environ)
    env.pop('REDO_MANIFEST', None)
    with open(row['log'], 'a', encoding='utf-8') as log:
        print(cmd, file=log, flush=True)
        rc = subprocess.run([sys.executable, '-X', 'utf8', *argv], env=env,
                            stdout=log, stderr=subprocess.STDOUT).returncode
    row['commands'].append({'command': cmd, 'exit': rc})
    return rc == 0


def _route(a, source, model, fixed, label, avoid=()):
    start = time.monotonic()
    board = a.directory / f'{label}.kicad_pcb'
    row = {'board': str(board), 'log': str(board.with_suffix('.log')),
           'commands': [], 'eligible': False, 'solves': 0, 'avoid_layers': sorted(avoid)}
    extra = []
    if a.same_net_pad_clearance is not None:
        extra += ['--same-net-pad-clearance', a.same_net_pad_clearance]
    if avoid:
        # Soft layer costs apply to this signal alone. No rail is rerouted.
        extra += ['--layer-costs', *(35 if layer in avoid else 1 for layer in a.layers),
                  '--via-cost', 4]
    ok = _command(row, 'route.py', source, board, '--nets', a.signal,
                  '--no-fix-drc-settings', '--layers', *a.layers,
                  '--track-width', a.track_width, '--via-size', a.via_size,
                  '--via-drill', a.via_drill, '--strict-sizes', '--escalation', 'off', *extra)
    if not ok or not board.is_file():
        return dict(row, reason='routing failed')
    pcb = parse_kicad_pcb(str(board))
    if _fixed(pcb, a.signal) != fixed:
        return dict(row, reason='other copper, pour or pad geometry changed')
    signal_id = next((i for i, n in pcb.nets.items() if n.name == a.signal), None)
    signal = [s for s in pcb.segments if s.net_id == signal_id]
    if not signal:
        return dict(row, reason='signal not routed')
    row['signal_mm'] = round(math.fsum(math.hypot(s.start_x - s.end_x, s.start_y - s.end_y)
                                       for s in signal), 4)
    row['signal_layers'] = sorted({s.layer for s in signal})
    row['signal_vias'] = sum(v.net_id == signal_id for v in pcb.vias)
    row['drc'] = _command(row, 'check_drc.py', board)
    row['routed_connected'] = _command(row, 'check_connected.py', board, '--routed-only')
    row['selected_connected'] = _command(row, 'check_connected.py', board, '--nets',
                                         *(literal_net_pattern(n) for n in (a.signal, *model)))
    row['connected'] = row['routed_connected'] and row['selected_connected']
    row.update(measure(board, model, a.pour_mesh_mm))
    row['elapsed_seconds'] = round(time.monotonic() - start, 4)
    row['eligible'] = (row['drc'] and row['connected']
                       and all(r['status'] == 'pass' for r in row['rails'].values()))
    return row


def compare(a):
    model = _loads(a.loads)
    pcb = parse_kicad_pcb(str(a.board))
    ids = {n.name: i for i, n in pcb.nets.items()}
    if not ids.get(a.signal) or a.signal in model or len(pcb.pads_by_net.get(ids[a.signal], ())) < 2:
        raise ValueError('name one foreign signal net on this board')
    # route.py recognizes exact board names, including !BUS[0]. Escaping
    # brackets here would turn the leading ! into an exclusion.
    if a.signal.strip() != a.signal or expand_net_patterns(pcb, [a.signal], quiet=True) != [a.signal]:
        raise ValueError('the route pattern must select only the named signal')
    if any(c.net_id == ids[a.signal] for cs in (pcb.segments, pcb.vias, pcb.zones) for c in cs):
        raise ValueError('start before routing the signal')
    if len(set(a.layers)) != len(a.layers) or not set(a.layers) <= set(pcb.board_info.copper_layers):
        raise ValueError('select distinct copper layers on the board')
    fixed = _fixed(pcb, a.signal)
    if a.directory.exists():
        raise ValueError('trial directory already exists')
    a.directory.mkdir(parents=True)
    source = a.directory / 'power.kicad_pcb'
    copy_board(str(a.board), str(source))
    base = measure(source, model, a.pour_mesh_mm)
    report = {'signal': a.signal, 'requested_mesh_mm': a.pour_mesh_mm, 'power': base,
              'trials': [], 'selected': None, 'solves': base['solves']}
    if any(r['status'] != 'pass' for r in base['rails'].values()):
        return dict(report, reason='power stage already failed or unresolved')
    first = _route(a, source, model, fixed, 'direct')
    report['trials'].append(first)
    report['solves'] += first['solves']
    if first['eligible']:
        return dict(report, selected=first['board'])
    rails = first.get('rails', {})
    if not rails or any(r['status'] == 'unresolved' for r in rails.values()):
        return dict(report, reason='direct route or measurement unavailable')
    affected = {n for n, r in rails.items() if r['status'] == 'fail'}
    if not affected:
        return dict(report, reason='direct route failed DRC or connectivity')
    first['drop_increase_mv'] = {n: round(r['drop_mv'] - base['rails'][n]['drop_mv'], 6)
                                 for n, r in rails.items()}
    layers = {p['layer'] for n in affected for p in rails[n]['solve']['pours']}
    avoid = layers.intersection(first['signal_layers'])
    if not avoid or not set(a.layers) - avoid:
        return dict(report, reason='no alternative routing layer for this crossing')
    retry = _route(a, source, model, fixed, 'retry', avoid)
    report['trials'].append(retry)
    report['solves'] += retry['solves']
    if retry['eligible']:
        worse = _regressions(rails, retry['rails'])
        if not worse:
            return dict(report, selected=retry['board'])
        retry.update(eligible=False, regressed=worse)
    return dict(report, reason='no checked improvement across all watched rails')


def _regressions(before, after):
    return [name for name, old in before.items()
            if name not in after or after[name]['status'] != 'pass'
            or after[name]['drop_mv'] > old['drop_mv']]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('board', type=Path)
    p.add_argument('directory', type=Path, help='new trial directory')
    p.add_argument('--signal', required=True)
    p.add_argument('--loads', required=True, type=Path)
    p.add_argument('--layers', nargs='+', required=True)
    p.add_argument('--track-width', type=float, required=True)
    p.add_argument('--via-size', type=float, required=True)
    p.add_argument('--via-drill', type=float, required=True)
    p.add_argument('--same-net-pad-clearance', type=float)
    p.add_argument('--pour-mesh-mm', type=float, default=0.25)
    a = p.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in
               (a.track_width, a.via_size, a.via_drill, a.pour_mesh_mm)):
        p.error('give finite positive dimensions')
    if a.same_net_pad_clearance is not None and not (
            math.isfinite(a.same_net_pad_clearance) and a.same_net_pad_clearance > 0):
        p.error('give a positive same-net pad clearance')
    try:
        report = compare(a)
    except (OSError, ValueError, OverflowError) as ex:
        p.error(str(ex))
    path = a.directory / 'report.json'
    path.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(f"{report.get('reason') or report['selected']}. See {path}")
    return 0 if report['selected'] else 4


if __name__ == '__main__':
    sys.exit(main())
