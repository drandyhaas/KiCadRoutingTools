"""One bounded retry for an AC match contradicted by final copper (#2196)."""
from copy import copy

from chain_length import measure_chain
from pcb_modification import bump_copper_epoch


def reading(board, row):
    """Signed chain lengths, using the same pad paths as the final grade."""
    pads = row.get('pads')

    def length(nets):
        m = measure_chain(board, nets, 'pin_pair' if pads else 'total', pads=pads)
        return None if m['unbridged'] else m['track_mm']

    p, n = length(row['p_nets']), length(row['n_nets'])
    delta = None if p is None or n is None else round(p - n, 4)
    return dict(p_mm=p, n_mm=n, signed_mm=delta,
                skew_mm=None if delta is None else abs(delta))


def _pair_regression(board, trial, path):
    # A skew violation is filed against the shorter member, which may be
    # untouched. An obstacle can also change an unrelated uncoupled length.
    from check_drc import _pair_rule_pass

    def grade(pcb):
        findings = []
        summary = _pair_rule_pass(path, pcb, None, findings, quiet=True) or {}
        return findings, summary

    previous, before = grade(board)
    current, after = grade(trial)
    # Allow unchanged findings elsewhere. Conservatively refuse changed
    # findings, including a different short member in a failing skew group.
    return (any(row not in previous for row in current)
            or not set(after.get('unmeasured', ())).issubset(before.get('unmeasured', ()))
            or after.get('not_graded') != before.get('not_graded')
            or any(after.get(key, 0) < before.get(key, 0)
                   for key in ('skew_graded', 'uncoupled_graded', 'chains_graded')))


def _veto(board, trial, nid, cfg, path):
    from check_drc import run_drc
    from net_queries import net_pads_joined, literal_net_pattern, net_self_overlap
    from reference_plane import reference_plane_report
    if not path:
        return 'no project path for DRC'
    if not net_pads_joined(trial, nid):
        return 'disconnected member'
    overlap, _ = net_self_overlap(trial, nid)
    if overlap is None or overlap > 1e-9:
        return 'unverified or overlapping copper'
    # Check clearance and per-net rules on the edited tracks first.
    errors = run_drc(path, pcb_data=trial, clearance=cfg.clearance,
                     net_patterns=[literal_net_pattern(board.nets[nid].name)],
                     net_clearances={board.nets[k].name: v for k, v in
                                     (cfg.net_clearances or {}).items() if k in board.nets},
                     board_edge_clearance=cfg.board_edge_clearance,
                     hole_clearance=cfg.hole_clearance, clearance_margin=0,
                     via_hole_clearance=cfg.via_hole_clearance or None,
                     quiet=True, print_summary=False)
    if any(not e.get('accepted') for e in errors):
        return 'DRC finding on changed member'
    if _pair_regression(board, trial, path):
        return 'pair rule regression or lost measurement'
    if board.zones:
        before, after = [reference_plane_report(b, [nid]) for b in (board, trial)]
        if before['unmodelled_zones'] or after['unmodelled_zones']:
            return 'unmodelled reference'
        for key in ('crossings', 'partial_crossings', 'reference_changes', 'void_mm'):
            if after['totals'][key] > before['totals'][key]:
                return 'reference regression'
    return None


def _lost_coupling(board, trial, pairs, results, config, pair_geom):
    # A new obstacle can break another pair's coupled run without
    # changing either of its track lengths.
    from diff_pair_custody import measure_pair_copper

    def geometry(pair):
        geom = (pair_geom or {}).get(pair.p_net_id)
        return geom.widest() if geom else (config.track_width, config.diff_pair_gap)

    old, new = [measure_pair_copper(b, pairs, results, geometry) for b in (board, trial)]
    return any(name not in new or rec.get('error') or new[name].get('error')
               or (rec['coupled'] and not new[name]['coupled'])
               or (rec.get('alongside') and not (new[name]['coupled'] or new[name].get('alongside')))
               for name, rec in old.items())


def retry_chain(row, chain, results, board, config, pair_geom, path, pairs, original_ids):
    """Try one bump search per leg of the shorter side. Only commit the
    first verified improvement, to the result and the board together."""
    from length_matching import _lengthen_net_with_meanders, intra_pair_config
    from net_queries import calculate_route_length

    before = reading(board, row)
    row['after_cleanup'] = before
    skew, tol = before['skew_mm'], row['tolerance_mm']
    if row['status'] not in ('within-tolerance', 'matched') or (skew is not None and skew <= tol):
        return
    report = row['rematch'] = dict(kept=False, attempts=[], final=before)
    if skew is None:
        report['reason'] = 'unmeasured member'
        return
    shorter_p = before['signed_mm'] < 0
    for member in chain.members:
        p, n = member.p_net_id, member.n_net_id
        nid, mate = (p, n) if shorter_p else (n, p)
        result = results.get(nid) or {}
        old = result.get('new_segments') or []
        segs = [s for s in old if s.net_id == nid]
        attempt = dict(net=board.nets[nid].name)
        report['attempts'].append(attempt)
        ids = {id(s) for s in segs}
        if (not segs or ids & original_ids or result.get('leg_results')
                or any(getattr(s, 'locked', False) for s in segs)
                or not ids.issubset({id(s) for s in board.segments})):
            attempt['reason'] = 'fixed or unsupported geometry'
            continue
        cfg = intra_pair_config(config, p, tol, pair_geom)
        # Keep the fixed part of the path constant. Only the length gain
        # on the edited tracks matters, then remeasure the complete path.
        current = calculate_route_length(segs, [], board)
        changed, _, bumps = _lengthen_net_with_meanders(
            segs, nid, mate, [], 0.0, current, current + skew, skew, cfg, board)
        if not bumps:
            attempt['reason'] = 'no room'
            continue
        trial = copy(board)
        trial.segments = [s for s in board.segments if id(s) not in ids] + changed
        bump_copper_epoch(trial)
        measured = reading(trial, row)
        attempt['measurement'] = measured
        if measured['skew_mm'] is None or measured['skew_mm'] >= skew:
            attempt['reason'] = 'no measured improvement'
            continue
        try:
            reason = _veto(board, trial, nid, cfg, path)
            if not reason and _lost_coupling(board, trial, pairs, results, config, pair_geom):
                reason = 'coupling lost or unverified'
        except Exception as exc:
            # A failed optional verification must never publish the trial.
            reason = f'verification failed: {type(exc).__name__}: {exc}'
        if reason:
            attempt['reason'] = reason
            continue
        result['new_segments'] = [s for s in old if s.net_id != nid] + changed
        board.segments = trial.segments
        bump_copper_epoch(board)
        report.update(kept=True, final=measured)
        return
    report['reason'] = 'no verified improvement'
