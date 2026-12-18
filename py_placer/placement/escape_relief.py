"""Advisory rigid moves of one explicitly movable part on an escape cut (#2184)."""
from contextlib import redirect_stdout
import io
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

from copy_board import SIBLING_EXTS, copy_board
from kicad_parser import parse_kicad_pcb
from net_queries import literal_net_pattern
from route_summary import merge_route_summaries
from .escape_flow import part_flow
from .reconcile import discover_mechanical, load_mechanical

ROOT = Path(__file__).resolve().parents[2]


def _run(script, *args):
    env = dict(os.environ)
    env.pop('REDO_MANIFEST', None)
    env.pop('PLACEMENT_MANIFEST', None)
    return subprocess.run([sys.executable, '-X', 'utf8', str(ROOT / script), *map(str, args)],
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, encoding='utf-8',
                          errors='replace', env=env)


def _blocker_summary(dropped):
    """Rank the fanout tool's observations by affected pads, then via sites.

    Each site reports one obstacle. A pad can hit the same obstacle both
    directly and on the way to the via. Count it once for that obstacle.
    """
    stub_path = "the pad-to-via stub's path"
    prefix = stub_path + " ("
    rows = {}
    for drop in dropped:
        for reason, count in drop['blockers'].items():
            named_stub = reason.startswith(prefix) and reason.endswith(')')
            label = reason[len(prefix):-1] if named_stub else reason
            row = rows.setdefault(label, dict(blocker=label, pads=set(), sites=0, stub_sites=0))
            row['pads'].add(drop['pad'])
            row['sites'] += count
            if named_stub or reason == stub_path:
                row['stub_sites'] += count
    for row in rows.values():
        row['pads'] = sorted(row['pads'])
    return sorted(rows.values(), key=lambda r: (-len(r['pads']), -r['sites'], r['blocker']))


def _retry(args, board, f):
    """Retry fanout and route the demand nets. A fanout count alone can miss an open pad."""
    common = ['--track-width', f.rules['track_mm'], '--clearance', f.rules['clearance_mm'],
              '--via-size', f.rules['via_mm'], '--strict-sizes', '--escalation', 'off',
              '--no-fix-drc-settings']
    fab = []
    if args.fab_tier:
        fab += ['--fab-tier', args.fab_tier]
    if args.fab_overrides:
        fab += ['--fab-overrides', args.fab_overrides]
    common += fab
    fanout, route = board.parent / 'fanout.kicad_pcb', board.parent / 'route.kicad_pcb'
    layers = ['--layers', *f.layers]
    flags = layers if args.retry_fanout == 'bga' else ['--escape-method', 'underpad']
    result = _run(f'py_router/{args.retry_fanout}_fanout.py', board, '--component', f.ref,
                  '--output', fanout, *flags, *common)
    doc = next((json.loads(line[14:]) for line in result.stdout.splitlines()
                if line.startswith('JSON_SUMMARY: ')), {})
    out = {'fanout_exit': result.returncode, 'verified': False,
           **{k: doc.get(k) for k in ('requested', 'escaped', 'failed', 'dropped_blockers')}}
    if out['dropped_blockers']:
        out['blocker_summary'] = _blocker_summary(out['dropped_blockers'])
    if result.returncode or not fanout.is_file() or not doc.get('requested'):
        out['reason'] = result.stdout[-500:] or 'no fanout result'
        return out
    if not f.deficit or not f.nets:
        return out
    routed = _run('py_router/route.py', fanout, route, '--nets', *f.nets, *layers, *common)
    out['route_exit'] = routed.returncode
    if not route.is_file():
        out['reason'] = routed.stdout[-500:] or 'no route'
        return out
    # A connected escape can still carry a fabrication requirement. The
    # temporary board and its routing log disappear at the end of the probe.
    summary = merge_route_summaries(routed.stdout) or {}
    if summary.get('via_in_pad'):
        out['via_in_pad'] = summary['via_in_pad']
    drc = _run('py_router/check_drc.py', route, *fab)
    joined = _run('py_router/check_connected.py', route, '--nets',
                  *(literal_net_pattern(n) for n in f.nets))
    other = _run('py_router/check_connected.py', route, '--routed-only')
    out.update(drc_exit=drc.returncode, connected_exit=joined.returncode,
               routed_only_exit=other.returncode)
    out['verified'] = (doc.get('failed') == 0 and not doc.get('dropped_pads')
                       and not any((routed.returncode, drc.returncode, joined.returncode,
                                    other.returncode))
                       and 'NO DRC VIOLATIONS' in drc.stdout
                       and all('ALL NETS FULLY CONNECTED' in c.stdout for c in (joined, other)))
    return out


def _bounds(fp, extra):
    """Pad extent plus a conservative halo for the flow window and stamp radius."""
    pads = fp.pads
    r = extra + max(math.hypot(p.size_x, p.size_y) for p in pads) / 2
    return (min(p.global_x for p in pads) - r, min(p.global_y for p in pads) - r,
            max(p.global_x for p in pads) + r, max(p.global_y for p in pads) + r)


def _neighbors(pcb, ref, target, offsets, rules):
    margin = rules['margin_mm'] + rules['cell_mm'] + rules['via_mm'] + rules['clearance_mm']
    x0, y0, x1, y1 = _bounds(pcb.footprints[ref], margin)
    for name, fp in pcb.footprints.items():
        if name == target or not fp.pads:
            continue
        a, b, c, d = _bounds(fp, 0)
        if any(a <= x1 + dx and b <= y1 + dy and c >= x0 + dx and d >= y0 + dy
               for dx, dy in [(0, 0), *offsets]):
            yield name


def _changes(before, after):
    return {'before': before.deficit, 'after': after.deficit,
            'recovered': sorted(set(before.stranded) - set(after.stranded)),
            'introduced': sorted(set(after.stranded) - set(before.stranded)),
            'new_unstartable': sorted(set(after.unstartable) - set(before.unstartable))}


def _probe(args, board, f, before, rules, offset, folder):
    dx, dy = offset
    fp = board.footprints[args.try_move]
    x, y = round(fp.x + dx, 6), round(fp.y + dy, 6)
    row = {'offset_mm': [dx, dy], 'position_mm': [x, y], 'eligible': False}
    placed = folder / 'pose.kicad_pcb'
    intent = ['--intent', args.intent] if args.intent else []
    flags = ['--strict-legal', '--clearance', str(f.rules['clearance_mm']),
             '--board-edge-clearance', str(f.rules['edge_clearance_mm']), *intent,
             'set', fp.reference, str(x), str(y)]
    moved = _run('py_placer/place_pose.py', args.board, placed, *flags)
    if moved.returncode:
        return dict(row, reason='pose refused', detail=moved.stdout[-500:])
    if _run('py_tools/check_assembly.py', placed, '--baseline', args.board,
            '--clearance', f.rules['clearance_mm'], *intent).returncode:
        return dict(row, reason='assembly check failed')
    if intent:
        plan = folder / 'plan.json'
        mech = discover_mechanical(args.board)
        check = _run('py_tools/check_floorplan.py', placed, *intent, '--json', plan,
                     *(['--mechanical', mech] if mech else []))
        if check.returncode or json.loads(plan.read_text(encoding='utf-8'))['violations']:
            return dict(row, reason='floorplan check failed or has findings')
    trial = parse_kicad_pcb(str(placed))
    changes = {r: _changes(old, part_flow(trial, r, str(placed), **rules))
               for r, old in before.items()}
    row.update(changes.pop(f.ref), neighbors=changes)
    if row['after'] >= f.deficit:
        return dict(row, reason='no capacity recovered')
    if any(v['after'] > v['before'] or v['introduced'] or v['new_unstartable']
           for v in [row, *changes.values()]):
        return dict(row, reason='moves the deficit or closes another exit')
    if args.retry_fanout:
        row['retry'] = _retry(args, placed, f)
        if not row['retry']['verified']:
            return dict(row, reason='routing retry did not verify the move')
    src = Path(args.board).absolute()
    suffix = 1
    while True:
        dest = src.with_name(f'{src.stem}-relief-{suffix}.kicad_pcb')
        if not any(os.path.lexists(dest.with_suffix(ext))
                   for ext in ('.kicad_pcb', *SIBLING_EXTS)):
            break
        suffix += 1
    replay = shlex.join(['python3', str(ROOT / 'py_placer/place_pose.py'), str(src), str(dest),
                         *flags])
    return dict(row, eligible=True, replay=replay)


def search(args, pcb, f):
    """Return all probes, ordered by evidence, without changing the placement verdict."""
    ref = args.try_move
    out = {'ref': ref, 'trials': [], 'advisory': True, 'best': None}
    offsets = args.offset or [(x * dist, y * dist) for dist in (0.3, 0.8)
                              for x, y in ((1, 0), (-1, 0), (0, 1), (0, -1))]
    if len(offsets) > 16 or not all(math.isfinite(x) for pair in offsets for x in pair):
        raise ValueError('give at most 16 finite offsets')
    if not f.deficit:
        if args.retry_fanout and any(f.routed_set_aside):
            with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
                src = Path(tmp) / 'source.kicad_pcb'
                copy_board(args.board, str(src))
                out['fanout'] = _retry(args, src, f)
        return dict(out, reason='no proven deficit. Check routed copper and fanout order first')
    if f.cut_refs == (f.ref,):
        return dict(out, reason='the cut is the target part itself')
    if ref == f.ref or ref not in f.cut_refs or ref not in pcb.footprints:
        return dict(out, reason='no permitted movable part on this cut')
    if not pcb.footprints[ref].pads:
        return dict(out, reason=f'{ref} has no pads to probe')
    if pcb.footprints[ref].locked:
        return dict(out, reason=f'{ref} is locked')
    mech = discover_mechanical(args.board)
    if mech:
        facts = load_mechanical(mech)
        if ref in facts['poses'] or ref in facts['edges']:
            return dict(out, reason=f'{ref} is mechanically constrained')
    if any(f.routed_set_aside):
        return dict(out, reason='retry on the placement before routing')
    rules = dict(track_width=f.rules['track_mm'], clearance=f.rules['clearance_mm'],
                 via_diameter=f.rules['via_mm'], edge_clearance=f.rules['edge_clearance_mm'],
                 layers=f.layers, margin_mm=f.rules['margin_mm'], rule_sources=f.rule_sources)
    with redirect_stdout(io.StringIO()):
        before = {f.ref: f}
        for name in _neighbors(pcb, ref, f.ref, offsets, f.rules):
            before[name] = part_flow(pcb, name, args.board, **rules)
        for offset in offsets:
            with tempfile.TemporaryDirectory() as tmp:
                out['trials'].append(_probe(args, pcb, f, before, rules, offset, Path(tmp)))
    out['trials'].sort(key=lambda row: (not row['eligible'], row.get('after', math.inf),
                                       math.hypot(*row['offset_mm'])))
    if out['trials'][0]['eligible']:
        out['best'] = out['trials'][0]
    else:
        out['reason'] = 'no acceptable relief in the tested offsets'
    return out
