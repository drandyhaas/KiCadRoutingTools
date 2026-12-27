"""Diagnostic length history over one seed's saved routing steps (#2185)."""
import json
import math
from pathlib import Path
import shlex
import tempfile

import _path  # noqa: F401
from board_score import LENGTH_GROUP_KEYS, score_length
from board_store import sha256_file
from copy_board import copy_board
from redo_record import env_prefix_tokens


def _reading(row):
    """Use the grader's verdict, even when the displayed margins round to zero."""
    result = {k: row[k] for k in ('unjoined_nets', 'missing_nets', 'unbridged',
                                  'measured_pads', 'ambiguous_pair', 'out_of_bounds',
                                  'pad_to_die_mm') if row.get(k)}
    if 'spread_mm' not in row:
        result.update(status='unmeasured', reason=row.get('skipped') or
                      row.get('unbridged') or row.get('missing_nets'))
        return result
    lengths = row.get('lengths_mm') or {
        k: v['track_mm'] for k, v in row['chains'].items()}
    # A measured failure still counts when a different member is missing.
    # A partial pass, however, cannot qualify a board for retry.
    status = 'fail' if not row['pass'] else 'unmeasured' if row.get('missing_nets') else 'pass'
    result.update(status=status, lengths_mm=lengths, spread_mm=row['spread_mm'],
                  skew_margin_mm=round(row['tolerance_mm'] - row['spread_mm'], 4))
    for bound, sign in (('max', 1), ('min', -1)):
        limit = row.get(bound + '_mm')
        if limit is not None:
            result[bound + '_margin_mm'] = {
                k: round(sign * (limit - v), 4) for k, v in lengths.items()}
    if row.get('chains'):
        result['chains'] = row['chains']
    return result


class LengthHistory:
    """One spec snapshot per invocation. Each ranking arm gets a separate timeline."""

    def __init__(self, run, path):
        raw = Path(path).read_bytes()
        spec = json.loads(raw.decode('utf-8'))
        if not isinstance(spec, dict) or not spec:
            raise ValueError('expected a nonempty object of named length groups')
        for name, g in spec.items():
            if not name.strip() or not isinstance(g, dict) or set(g) - LENGTH_GROUP_KEYS:
                raise ValueError(f'{name}: invalid group or unknown key')
            if g.get('mode', 'total') not in ('total', 'pin_pair'):
                raise ValueError(f'{name}: unsupported length mode')
            if ('nets' in g) == ('chains' in g):
                raise ValueError(f'{name}: supply nets or chains')
            lanes = g['chains'] if 'chains' in g else [g['nets']]
            if lanes != 'auto':
                if not (isinstance(lanes, list) and lanes and all(
                        isinstance(lane, list) and lane
                        and all(isinstance(n, str) and n for n in lane) for lane in lanes)):
                    raise ValueError(f'{name}: invalid list of nets or chains')
                members = [tuple(lane) for lane in lanes] if 'chains' in g else g['nets']
                if len(set(members)) != len(members):
                    raise ValueError(f'{name}: repeated net or chain')
                if len(members) < 2 and g.get('min_mm') is None and g.get('max_mm') is None:
                    raise ValueError(f'{name}: a single member needs a length bound')
            pads = g.get('pads')
            if pads is not None and not (
                    g.get('mode') == 'pin_pair' and isinstance(pads, dict)
                    and all(isinstance(pair, list) and len(pair) == 2
                            and all(isinstance(x, str) and x for x in pair)
                            for pair in pads.values())):
                raise ValueError(f'{name}: pads needs pin_pair mode and two pad names per net')
            for key in ('tolerance_mm', 'min_mm', 'max_mm'):
                if key not in g or (key != 'tolerance_mm' and g[key] is None):
                    continue
                value = g[key]
                if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
                    raise ValueError(f'{name}: invalid {key}')
            lo, hi = g.get('min_mm'), g.get('max_mm')
            if lo is not None and hi is not None and lo > hi:
                raise ValueError(f'{name}: min_mm exceeds max_mm')
        self.root = Path(tempfile.mkdtemp(prefix='length-history-', dir=run))
        self.spec = self.root / 'groups.json'
        self.spec.write_bytes(raw)
        self.digest = sha256_file(self.spec)

    def snapshot(self, tag, step, src, cmd, replay):
        """Capture a step before another command can modify its input in place."""
        folder = self.root / tag
        folder.mkdir(exist_ok=True)
        board = folder / f'step_{step}.kicad_pcb'
        files = copy_board(src, str(board))
        hashes = {Path(p).name: sha256_file(p) for p in files}
        command = ' '.join(env_prefix_tokens(replay) + [shlex.quote(a) for a in cmd])
        return step, board, command, hashes

    def trace(self, tag, outputs, error=None):
        """Grade the archived outputs, including any prefix of a stopped chain."""
        folder = self.root / tag
        report = folder / 'history.json'
        steps, events, pending, last_pass = [], [], {}, {}
        gaps, missing, measured = [], {}, {}
        checkpoint = None
        for step, board, command, hashes in outputs:
            if sha256_file(self.spec) != self.digest:
                raise ValueError('length spec changed while tracing')
            if any(sha256_file(folder / p) != digest for p, digest in hashes.items()):
                raise ValueError(f'archived step {step} changed while tracing')
            grade = score_length(str(board), str(self.spec), include_lengths=True)
            groups = {name: _reading(row) for name, row in grade['groups'].items()}
            current = {'step': step, 'command': command, 'board': board.name,
                       'sha256': hashes, 'groups': groups}
            for name, reading in groups.items():
                # A failed group can lose connectivity too. Record a gap once
                # on entry and close it on the next complete measurement, even
                # when the group still fails. This is separate from pass loss.
                if reading['status'] == 'unmeasured' or reading.get('missing_nets'):
                    if name in measured and name not in missing:
                        previous, status = measured[name]
                        gap = {'group': name, 'step': step, 'last_measured_step': previous,
                               'previous_status': status}
                        gaps.append(gap)
                        missing[name] = gap
                else:
                    if name in missing:
                        missing.pop(name).update(measured_again_at=step,
                                                 new_status=reading['status'])
                    measured[name] = (step, reading['status'])
                if reading['status'] == 'pass':
                    for event in pending.pop(name, {}).values():
                        event['recovered_at'] = step
                    last_pass[name] = current
                elif name in last_pass:
                    # Lost coverage and a measured failure can both occur before recovery.
                    losses = pending.setdefault(name, {})
                    if reading['status'] in losses:
                        continue
                    prior = last_pass[name]
                    event = {'step': step, 'group': name, 'to': reading['status'],
                             'command': command, 'last_passing_step': prior['step'],
                             'before': prior['groups'][name], 'after': reading}
                    losses[reading['status']] = event
                    events.append(event)
            steps.append(current)
            if all(g['status'] == 'pass' for g in groups.values()):
                checkpoint = current

        if sha256_file(self.spec) != self.digest:
            raise ValueError('length spec changed while tracing')
        if not steps:
            raise ValueError('no board-producing step to trace')
        retry = None
        if checkpoint:
            retry = shlex.join(['python3', 'py_router/copy_board.py',
                                str(folder / checkpoint['board']), str(folder / 'retry.kicad_pcb')])
        statuses = {row['status'] for row in steps[-1]['groups'].values()}
        final = 'fail' if 'fail' in statuses else 'unmeasured' if 'unmeasured' in statuses else 'pass'
        summary = {'report': str(report), 'spec_sha256': self.digest, 'events': events,
                   'final': final, 'last_passing_step': checkpoint and checkpoint['step'],
                   'measurement_gaps': gaps,
                   'last_passing_by_group': {
                       name: {'step': prev['step'], 'board': str(folder / prev['board'])}
                       for name, prev in last_pass.items()},
                   'retry': retry}
        if error:
            summary.update(final='incomplete', last_verdict=final, error=error)
        report.write_text(json.dumps(dict(summary, steps=steps), indent=2) + '\n', encoding='utf-8')
        return summary
