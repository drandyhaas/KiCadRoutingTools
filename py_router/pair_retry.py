"""File selection for a guarded route_diff retry (#2197).

Work on a copy. Measure the input's recorded paths on both boards, even
when only one half of a chain was selected. A lower total elsewhere cannot
buy a lost pass, a removed record or a new open.
"""
from collections import Counter
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from chain_length import measure_chain
from copy_board import copy_board, copy_siblings, SIBLING_EXTS
from improvement_gate import net_connectivity_map
from kicad_parser import parse_kicad_pcb
from protected_nets import AC_CHAIN_PREFIX, INTRA_KEY
from route_summary import apply_improvement_gate, write_summary_file


def _records(board):
    pro = board.with_suffix('.kicad_pro')
    from tool_records import effective_namespace
    # The effective copy may be embedded in the PCB. Still refuse an
    # unreadable project instead of relying on the reader's empty fallback.
    if pro.is_file():
        project = json.loads(pro.read_text(encoding='utf-8'))
        if not isinstance(project, dict) or not isinstance(project.get('kicad_routing_tools', {}), dict):
            raise ValueError('invalid project or tool records')
    records = effective_namespace(str(board)).get(INTRA_KEY, {})
    if not isinstance(records, dict):
        raise ValueError('invalid intra-pair records')
    return records


def _paths(key, record):
    if key.startswith(AC_CHAIN_PREFIX):
        return record['p_nets'], record['n_nets'], record.get('pads')
    other = record['n']
    lane = record.get('lane')
    return [key], [other], ({key: lane['p'], other: lane['n']} if lane else None)


def _skew(pcb, paths):
    p, n, pads = paths
    if not p or len(p) != len(n) or (pads is not None and set(pads) != set(p + n)):
        raise ValueError('incomplete recorded pair')
    if len(p) == 1:
        # check_drc compares ordinary pairs before display rounding. AC
        # chains use the rounded side totals from measure_chain instead.
        from net_queries import net_match_length
        ids = {net.name: nid for nid, net in pcb.nets.items()}
        if p[0] not in ids or n[0] not in ids:
            return None
        a, b = [net_match_length(pcb, ids[name], 'pin_pair' if pads else 'total',
                                 pads=(pads or {}).get(name)) for name in (p[0], n[0])]
        return None if a is None or b is None else abs(a - b)
    lengths = []
    for side in (p, n):
        chain = measure_chain(pcb, side, 'pin_pair' if pads else 'total', pads=pads)
        if chain['unbridged'] or chain['track_mm'] is None:
            return None
        lengths.append(chain['track_mm'])
    return round(abs(lengths[0] - lengths[1]), 4)


def compare_records(before, after, records, current, selected):
    rows = []
    for key, record in sorted(records.items()):
        paths = _paths(key, record)
        if not selected.intersection(paths[0] + paths[1]):
            continue
        limit = float(record['tolerance_mm'])
        if not math.isfinite(limit) or limit < 0:
            raise ValueError(f'invalid tolerance on {key}')
        old = _skew(before, paths)
        new = _skew(after, paths)
        reason = None
        if key not in current:
            reason = 'record removed'
        elif (_paths(key, current[key]) != paths
              or not 0 <= float(current[key]['tolerance_mm']) <= limit):
            reason = 'requirement changed'
        elif old is not None and new is None:
            reason = 'measurement lost'
        elif old is not None and old <= limit + 1e-6 and new > limit + 1e-6:
            reason = 'pass lost'
        rows.append(dict(key=key, before_mm=old, after_mm=new, tolerance_mm=limit,
                         p_nets=paths[0], n_nets=paths[1], pads=paths[2], reason=reason))
    return rows


def _opens(pcb):
    return {pcb.nets[nid].name: grade for nid, grade in net_connectivity_map(pcb).items()}


def _drc(board):
    dst = board.with_suffix('.drc.json')
    r = subprocess.run([sys.executable, str(Path(__file__).with_name('check_drc.py')),
                        str(board), '--json', str(dst)], stdout=subprocess.DEVNULL)
    if r.returncode not in (0, 1) or not dst.is_file():
        raise ValueError('DRC did not complete')
    report = json.loads(dst.read_text(encoding='utf-8'))
    errors = [item for item in report['items'] if not item.get('accepted')]
    if len(errors) != report['violations'] or bool(errors) != bool(r.returncode):
        raise ValueError('incomplete DRC evidence')
    return Counter(json.dumps(item, sort_keys=True) for item in errors)


def _impedance(board, pcb, names, gaps):
    """Measure the same per-net crossings as board_score. Compare side gaps
    on fresh KiCad fills only, never a stored input vs an unfilled trial."""
    from net_queries import literal_net_pattern
    tools = Path(__file__).resolve().parents[1] / 'py_tools'
    if tools.is_dir() and str(tools) not in sys.path:
        sys.path.append(str(tools))
    from check_impedance import analyze_impedance
    from kicad_exact_fill import write_filled_board

    with tempfile.TemporaryDirectory(dir=board.parent) as tmp:
        if gaps:
            filled = Path(tmp) / 'filled.kicad_pcb'
            copy_siblings(str(board), str(filled))
            status = write_filled_board(str(board), str(filled), project_from=str(board))
            if not status.ok:
                raise ValueError(f'coplanar guard needs a KiCad refill: {status.reason}')
            pcb = parse_kicad_pcb(str(filled))
        report = analyze_impedance(
            pcb, net_patterns=[literal_net_pattern(n) for n in sorted(names)],
            net_declared_gaps={i: gaps[n.name] for i, n in pcb.nets.items() if n.name in gaps},
            fill_source='auto' if gaps else 'model', require_stored_fill=bool(gaps))
        return {r.net_name: r for r in report.nets if r.net_name in names}


def compare_planes(source, trial, before, after, selected):
    """Check selected tracks and other controlled nets whose reference or
    side pour a retry can cut. Keep before/after values per net, never totals."""
    from protected_nets import read_impedance_specs, impedance_graded
    specs = read_impedance_specs(str(source.with_suffix('.kicad_pro')))
    controlled = {name for name, spec in specs.items() if impedance_graded(spec)}
    from kicad_parser import pour_zones
    pours = {z.net_id for z in pour_zones(before.zones) if z.net_id and z.polygon}
    routed = {before.nets[s.net_id].name for s in before.segments
              if s.net_id and s.net_id not in pours}
    names = (controlled | selected) & routed
    gaps = {}
    for name in controlled & routed:
        gap = float(specs[name].get('coplanar_gap') or 0)
        if not math.isfinite(gap) or gap < 0:
            raise ValueError(f'invalid coplanar gap for {name}')
        if gap:
            gaps[name] = gap
    if not names or not (before.zones or after.zones or gaps):
        return []
    old = _impedance(source, before, names, gaps)
    new = _impedance(trial, after, names, gaps)
    now = read_impedance_specs(str(trial.with_suffix('.kicad_pro')))
    problems = []
    for name in sorted(names):
        a, b = old.get(name), new.get(name)
        reasons = []
        if name in gaps:
            spec = now.get(name)
            if not impedance_graded(spec) or float(spec.get('coplanar_gap') or 0) != gaps[name]:
                reasons.append('coplanar requirement changed')
        if a is None or b is None:
            reasons.append('missing measurement')
        else:
            if len(b.crossings) > len(a.crossings) or b.length_over_void_mm > a.length_over_void_mm + 1e-6:
                reasons.append('reference plane regressed')
            if name in gaps:
                if not a.outer_length_mm or not b.outer_length_mm:
                    reasons.append('missing coplanar measurement')
                elif b.promise_broken and (not a.promise_broken or
                        b.length_no_ground_mm > a.length_no_ground_mm + 1e-6 or
                        b.length_gap_wrong_mm > a.length_gap_wrong_mm + 1e-6):
                    reasons.append('coplanar gap regressed')
        if reasons:
            problems.append(dict(net=name, reasons=reasons, before=_plane_row(a), after=_plane_row(b)))
    return problems


def _plane_row(net):
    if net is not None:
        return dict(crossings=len(net.crossings), void_mm=net.length_over_void_mm,
                    no_ground_mm=net.length_no_ground_mm, wrong_gap_mm=net.length_gap_wrong_mm)


def _files(path):
    return [path.with_suffix(ext) for ext in (*SIBLING_EXTS, '.kicad_pcb')]


class PairRetry:
    """Stage input, output and JSON until the CLI finishes all project writes."""
    def __init__(self, args, selected):
        if not args.force_reroute or args.skip_routing or args.schematic_dir or args.overwrite:
            raise ValueError('requires --force-reroute, a separate output and no schematic edits')
        self.source, self.output = Path(args.input_file), Path(args.output_file)
        self.json_out = args.json_out
        if self.output.suffix != '.kicad_pcb':
            raise ValueError('expected a .kicad_pcb output')
        files = _files(self.source) + _files(self.output)
        if self.json_out:
            dst = Path(self.json_out)
            if (dst.exists() and not dst.is_file()) or not dst.parent.is_dir():
                raise ValueError(f'invalid JSON destination {dst}')
            files.append(dst)
        # samefile catches existing hard links. Also reserve case variants
        # of not-yet-written paths on case-insensitive volumes.
        existing = [p for p in files if p.exists()]
        if (len({str(p.resolve()).casefold() for p in files}) != len(files)
                or any(p.samefile(q) for i, p in enumerate(existing) for q in existing[:i])):
            raise ValueError('input, output, siblings and JSON must have separate paths')
        for target in _files(self.output):
            if target.exists() and not target.is_file():
                raise ValueError(f'not a file: {target}')
        self.tmp = tempfile.TemporaryDirectory(dir=self.output.parent, prefix='pair-retry-')
        folder = Path(self.tmp.name)
        self.before = folder / 'before.kicad_pcb'
        self.trial = folder / 'trial.kicad_pcb'
        self.summary = folder / 'report.json'
        copy_board(str(self.source), str(self.before))
        self.selected = set(selected)
        self.records = _records(self.before)
        work = folder / 'input.kicad_pcb'
        copy_board(str(self.before), str(work))
        copy_siblings(str(self.before), str(self.trial))
        args.input_file = str(work)
        args.output_file = str(self.trial)
        args.json_out = str(self.summary)

    def evaluate(self):
        before, after = parse_kicad_pcb(str(self.before)), parse_kicad_pcb(str(self.trial))
        rows = compare_records(before, after, self.records, _records(self.trial), self.selected)
        old, new = _opens(before), _opens(after)
        lost = sorted(name for name, g in old.items()
                      if name not in new or (g[0] and not new[name][0])
                      or new[name][2] > g[2] or new[name][1] > g[1])
        # A retry may have lowered the written floors. Check its copper a
        # second time against the original project and original rules.
        original = self.before.with_name('original_rules.kicad_pcb')
        copy_board(str(self.before), str(original))
        original.write_bytes(self.trial.read_bytes())
        baseline = _drc(self.before)
        errors = (_drc(original) | _drc(self.trial)) - baseline
        reasons = [f"{r['key']} {r['reason']}" for r in rows if r['reason']]
        members = {n for r in rows for n in r['p_nets'] + r['n_nets']}
        planes = compare_planes(self.before, self.trial, before, after, self.selected | members)
        for row in planes:
            reasons.extend(f"{row['net']} {reason}" for reason in row['reasons'])
        if lost:
            reasons.append('connectivity regressed')
        if errors:
            reasons.append('new DRC violation')
        return dict(verdict='reject' if reasons else 'accept', reasons=reasons, protected=rows,
                    new_drc=sum(errors.values()), connectivity_regressions=lost,
                    plane_regressions=planes)

    def finish(self):
        try:
            gate = self.evaluate()
        except Exception as exc:  # no unverified trial may be published
            gate = dict(verdict='reject', reasons=[f'could not verify retry: {exc}'])
        gate['selected'] = str(self.output)
        board = self.before if gate['verdict'] == 'reject' else self.trial
        doc = json.loads(self.summary.read_text(encoding='utf-8')) if self.summary.is_file() else {}
        apply_improvement_gate(doc, gate)
        # Publish siblings first and the board last. Do not copy through a
        # symlink or leave a stale rules file beside the selected PCB.
        pairs = list(zip(_files(board), _files(self.output)))
        for src, dst in pairs:
            if not src.is_file() and dst.exists():
                raise ValueError(f'unexpected existing sibling {dst}')
        backups, written = [], []
        try:
            for src, dst in pairs:
                if not src.is_file():
                    continue
                if dst.exists():
                    backup = src.with_name('previous' + dst.name)
                    os.replace(dst, backup)
                    backups.append((backup, dst))
                os.replace(src, dst)
                written.append(dst)
        except OSError:
            for dst in written:
                dst.unlink()
            for backup, dst in backups:
                os.replace(backup, dst)
            raise
        self.tmp.cleanup()
        print(f"Guarded pair retry {gate['verdict']} -> {self.output}", *gate['reasons'])
        print('JSON_IMPROVEMENT_GATE: ' + json.dumps(gate))
        if self.json_out:
            write_summary_file(self.json_out, doc)


def stage_retry(args, nets, parser):
    try:
        return PairRetry(args, nets)
    except (OSError, ValueError) as exc:
        parser.error(f'--preserve-passing: {exc}')
