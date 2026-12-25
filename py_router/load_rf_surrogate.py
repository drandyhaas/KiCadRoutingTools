#!/usr/bin/env python3
"""Download the published RF LightGBM models and print their MAE.

    python3 py_router/load_rf_surrogate.py

Fetches ``models/v22_final/`` from the Hugging Face dataset
``Supermag/rf-surrogate-openems`` into a local directory that is not
committed (default ``.rf_surrogate/models/v22_final``). Prints the
published LightGBM MAE next to the figures in the dataset README.

The models predict dB deltas from a family anchor. They are not trained
by this script. LightGBM is optional; without it the download still
stores the files and the MAE table is read from the manifest.
"""
from __future__ import annotations

KRT_TOOL = {'scope': ['routing'], 'kind': 'utility'}

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from rf_surrogate import (  # noqa: E402
    GEOMETRY_FEATURE_KEYS, default_model_dir, download_models, format_mae_table,
    lightgbm_available, load_manifest, load_surrogate, models_present,
    published_mae_rows,
)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description='Download published RF LightGBM models and print MAE.')
    ap.add_argument(
        '--model-dir', default=None,
        help='directory for the published files '
             '(default: $KICAD_RF_SURROGATE_DIR or .rf_surrogate/models/v22_final)')
    ap.add_argument(
        '--force', action='store_true',
        help='re-download even when the local files already exist')
    ap.add_argument(
        '--no-download', action='store_true',
        help='do not fetch; require the files to be present already')
    args = ap.parse_args(argv)

    model_dir = os.path.abspath(args.model_dir or default_model_dir())
    if args.no_download:
        if not models_present(model_dir):
            print(f'published models not found in {model_dir}', file=sys.stderr)
            return 2
    else:
        try:
            download_models(model_dir, force=bool(args.force))
        except Exception as e:
            print(f'download failed: {e}', file=sys.stderr)
            return 2

    manifest = load_manifest(model_dir)
    keys = list(manifest.get('feature_keys') or [])
    print(f'models: {model_dir}')
    print(f'feature_keys: {len(keys)} (expected {len(GEOMETRY_FEATURE_KEYS)})')
    if tuple(keys) != GEOMETRY_FEATURE_KEYS:
        print('manifest feature_keys do not match the loader list',
              file=sys.stderr)
        return 2
    print(format_mae_table(published_mae_rows(manifest)))
    if not lightgbm_available():
        print('LightGBM is not installed; files are stored, prediction is off')
        return 0
    surrogate = load_surrogate(model_dir, download=False)
    if surrogate is None:
        print('could not load LightGBM boosters', file=sys.stderr)
        return 2
    print(f'loaded {len(surrogate.boosters)} LightGBM model(s)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
