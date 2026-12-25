#!/usr/bin/env python3
"""Write features.json from a KiCad board and optionally score RF nets.

    python3 py_router/extract_rf_features.py board.kicad_pcb --out-dir DIR

Uses the published feature definitions. Does not modify the input board.
Without a local LightGBM model copy, features are written and scoring is
skipped.
"""
from __future__ import annotations

KRT_TOOL = {'scope': ['routing'], 'kind': 'utility'}

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from kicad_parser import parse_kicad_pcb  # noqa: E402
from rf_board_features import (  # noqa: E402
    band_features, features_for_rf_net, features_from_board, write_features,
)
from rf_nets import collect_rf_nets  # noqa: E402
from rf_surrogate import load_surrogate, match_model_freq_mhz  # noqa: E402


def _score_row(surrogate, feat: dict, band: str | None, freq_hz: float) -> dict:
    row = dict(feat)
    row.update(band_features(band))
    if surrogate is None:
        return {'ok': False, 'reason': 'published models are not loaded',
                'freq_hz': freq_hz}
    return surrogate.predict_row(row, freq_hz)


def score_board(pcb, pcb_path: str, *, band: str | None = None,
                surrogate=None) -> dict:
    """Per-RF-net features and predictions. Does not write the board."""
    census = collect_rf_nets(pcb, pcb_path)
    nets = []
    for rf in census.nets:
        feat = features_for_rf_net(pcb, rf.net_id, band=band)
        freqs = list(rf.rules.frequencies_hz or (rf.rules.f_max_hz,))
        preds = []
        for freq in freqs:
            preds.append(_score_row(surrogate, feat, band, float(freq)))
        nets.append({
            'net': rf.name,
            'class': rf.class_name,
            'frequencies_hz': freqs,
            'features': feat,
            'predictions': preds,
        })
    return {
        'board': os.path.abspath(pcb_path),
        'band': band,
        'errors': list(census.errors),
        'nets': nets,
        'models_loaded': surrogate is not None,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description='Extract RF surrogate features from a KiCad board.')
    ap.add_argument('board')
    ap.add_argument('--out-dir', required=True,
                    help='directory for features.json files; created if needed')
    ap.add_argument('--band', default=None,
                    help='band string for band_covers_* and abs_S11_ideal_*; '
                         'omit to leave those keys unset')
    ap.add_argument('--routes', default=None,
                    help='optional routes.json whose copper is the RF path')
    ap.add_argument('--placement', default=None,
                    help='optional placement.json with route_recipe')
    ap.add_argument('--model-dir', default=None)
    args = ap.parse_args(argv)

    if not os.path.isfile(args.board):
        print(f'board not found: {args.board}', file=sys.stderr)
        return 3
    os.makedirs(args.out_dir, exist_ok=True)

    pcb = parse_kicad_pcb(args.board)
    placement = None
    routes = None
    if args.placement:
        with open(args.placement, encoding='utf-8') as fh:
            placement = json.load(fh)
    if args.routes:
        with open(args.routes, encoding='utf-8') as fh:
            routes = json.load(fh)

    if routes is not None or placement is not None:
        feat = features_from_board(
            pcb, routes=routes, placement=placement, band=args.band)
        write_features(os.path.join(args.out_dir, 'features.json'), feat)
        print(f'wrote {os.path.join(args.out_dir, "features.json")}')
    else:
        board_feat = features_from_board(pcb, band=args.band)
        write_features(os.path.join(args.out_dir, 'features.json'), board_feat)
        print(f'wrote {os.path.join(args.out_dir, "features.json")}')

    surrogate = load_surrogate(args.model_dir, download=False)
    report = score_board(pcb, args.board, band=args.band, surrogate=surrogate)
    for row in report['nets']:
        safe = ''.join(ch if ch.isalnum() or ch in '-_' else '_'
                       for ch in row['net'])
        net_path = os.path.join(args.out_dir, f'features_{safe}.json')
        write_features(net_path, row['features'])
        print(f'wrote {net_path}')
        for pred in row['predictions']:
            freq = pred.get('freq_hz')
            if pred.get('ok'):
                print(f"  {row['net']} {freq:g} Hz: "
                      f"dS11={pred['dS11_dB']:.4f} dB  "
                      f"dS21={pred['dS21_dB']:.4f} dB")
            else:
                mhz = match_model_freq_mhz(freq) if freq is not None else None
                print(f"  {row['net']} {freq}: {pred.get('reason')}"
                      + ('' if mhz is None else ''))
    score_path = os.path.join(args.out_dir, 'score.json')
    with open(score_path, 'w', encoding='utf-8') as fh:
        json.dump(report, fh, indent=2)
        fh.write('\n')
    print(f'wrote {score_path}')
    if report['errors']:
        for err in report['errors']:
            print(f'RF: {err}', file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
