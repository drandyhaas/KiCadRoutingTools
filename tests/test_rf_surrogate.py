#!/usr/bin/env python3
"""Published RF surrogate loader: feature order, frequency match, optional deps."""
from __future__ import annotations

import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import check  # noqa: E402
import rf_surrogate as S  # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def test_feature_keys():
    print('v22_comp feature list')
    expect(len(S.GEOMETRY_FEATURE_KEYS) == 43,
           f'43 geometry keys, got {len(S.GEOMETRY_FEATURE_KEYS)}')
    expect(len(S.FEATURE_KEYS) == 89, f'89 keys, got {len(S.FEATURE_KEYS)}')
    expect(len(set(S.FEATURE_KEYS)) == 89, 'feature keys unique')
    expect(S.FEATURE_KEYS[0] == 'rf_path_length_mm', 'first key is path length')
    expect(S.FEATURE_KEYS[42] == 'Z_proxy_max', 'geometry ends at Z_proxy_max')
    expect(S.FEATURE_KEYS[-1] == 'comp_move_disp_mean_mm',
           'last key is component move displacement')
    expect('comp_x_mean' in S.FEATURE_KEYS, 'placement x is a model input')
    expect('comp_rot_abs_mean' in S.FEATURE_KEYS, 'rotation is a model input')
    expect('rf_path_length_mm' in S.FEATURE_KEYS, 'RF path length is a model input')


def test_feature_vector_missing_is_zero():
    print('missing features score as 0.0')
    row = S.feature_vector({'rf_path_length_mm': 20.0, 'feat_bend_count': 2})
    expect(len(row) == 89, 'vector length 89')
    expect(row[0] == 20.0, 'bare name rf_path_length_mm')
    expect(row[1] == 2.0, 'parquet feat_bend_count')
    expect(row[2] == 0.0, 'absent shuntC_via_min_mm scores as 0.0')
    filled = S.feature_vector({k: 0 for k in S.FEATURE_KEYS})
    expect(all(v == 0.0 for v in filled), 'explicit zeros stay zero')


def test_freq_match():
    print('frequency match, no extrapolation')
    expect(S.match_model_freq_mhz(145e6) == 145, '145 MHz')
    expect(S.match_model_freq_mhz(435e6) == 435, '435 MHz')
    expect(S.match_model_freq_mhz(870e6) == 870, '870 MHz')
    expect(S.match_model_freq_mhz(1296e6) == 1296, '1296 MHz')
    expect(S.match_model_freq_mhz(144e6) == 145, '144 MHz uses 145')
    expect(S.match_model_freq_mhz(450e6) == 435, '450 MHz uses 435')
    expect(S.match_model_freq_mhz(1305e6) == 1296, '1305 MHz is within 5 percent of 1296')
    expect(S.match_model_freq_mhz(1270e6) == 1296, '1270 MHz is within 5 percent of 1296')
    expect(S.match_model_freq_mhz(1361e6) is None, '1361 MHz is beyond 5 percent of 1296')
    expect(S.match_model_freq_mhz(2.4e9) is None, '2.4 GHz has no model')


def test_absent_models_are_noop():
    print('missing models return None')
    missing = os.path.join(ROOT, '.rf_surrogate', 'does-not-exist')
    got = S.load_surrogate(missing, download=False)
    expect(got is None, 'load_surrogate without files is None')


def test_load_when_present():
    print('load published models when present')
    model_dir = os.environ.get('KICAD_RF_SURROGATE_DIR') or S.default_model_dir()
    if not S.lightgbm_available():
        print('  skip LightGBM not installed')
        return
    if not S.models_present(model_dir):
        print(f'  skip models not in {model_dir}')
        return
    sur = S.load_surrogate(model_dir, download=False)
    expect(sur is not None, 'loaded surrogate')
    if sur is None:
        return
    expect(len(sur.boosters) == 8, 'eight boosters')
    feats = {k: 0.0 for k in S.GEOMETRY_FEATURE_KEYS}
    feats['rf_path_length_mm'] = 20.0
    feats['Z_proxy_mean'] = 50.0
    pred = sur.predict_row(feats, 435e6)
    expect(pred.get('ok') is True, '435 MHz prediction ok')
    expect('dS11_dB' in pred and 'dS21_dB' in pred, 'dS11 and dS21 present')
    miss = sur.predict_row(feats, 2.4e9)
    expect(miss.get('ok') is False, '2.4 GHz refused')
    expect('no published' in (miss.get('reason') or ''), 'refusal names the gap')
    man = S.load_manifest(model_dir)
    rows = S.published_mae_rows(man)
    expect(len(rows) == 8, 'eight MAE rows')
    for row in rows:
        expect(abs(float(row['published_mae']) - float(row['readme_mae'])) < 5e-4,
               f"{row['target']} published MAE matches README")


def test_cli_help():
    print('load_rf_surrogate.py --help')
    r = check([sys.executable, os.path.join(ROOT, 'py_router',
                                            'load_rf_surrogate.py'),
               '--help'], accept=True)
    expect('LightGBM' in r.stdout, 'help mentions LightGBM')
    expect('--model-dir' in r.stdout, 'help mentions --model-dir')


def main():
    test_feature_keys()
    test_feature_vector_missing_is_zero()
    test_freq_match()
    test_absent_models_are_noop()
    test_load_when_present()
    test_cli_help()
    if FAILS:
        print(f'{len(FAILS)} failure(s)')
        return 1
    print('all passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
