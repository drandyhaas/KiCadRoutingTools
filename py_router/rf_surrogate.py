"""Published RF surrogate: load models and score a feature row.

The weights live on Hugging Face
(``Supermag/rf-surrogate-openems``). Scoring uses ``models/v22_comp/``,
whose inputs are the 43 geometry features plus component placement,
rotation, and RF-path fields. The older ``models/v22_final/`` LightGBM
files remain a 43-feature download. The weights are CC-BY-NC-SA-4.0 and
are not stored in this repository. LightGBM is an optional dependency.

Each model predicts a dB delta from a family anchor (``dS11_*`` /
``dS21_*``), not an absolute S-parameter. Use the numbers only to compare
layouts of the same RF path. Frequencies other than 145, 435, 870 and
1296 MHz have no published model; this module does not extrapolate.
"""
from __future__ import annotations

import json
import os
import urllib.request
from typing import Dict, List, Mapping, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(HERE)

DATASET_ID = 'Supermag/rf-surrogate-openems'
DATASET_RESOLVE = (
    'https://huggingface.co/datasets/Supermag/rf-surrogate-openems/resolve/main'
)
MODEL_SUBDIR = 'models/v22_final'
MLP_SUBDIR = 'models/v22_comp'
MLP_FILES: Tuple[str, ...] = ('manifest.json', 'mlp_multi.npz')
MANIFEST_NAME = 'manifest.json'

#: MLP output order published in models/v22_comp/manifest.json.
MLP_OUTPUTS: Tuple[str, ...] = (
    'dS21_145', 'dS11_145',
    'dS21_435', 'dS11_435',
    'dS21_870', 'dS11_870',
    'dS21_1296', 'dS11_1296',
)

#: Training-column order of the 43-feature LightGBM models. Names match
#: ``features.json`` / the parquet ``feat_`` prefix.
GEOMETRY_FEATURE_KEYS: Tuple[str, ...] = (
    'rf_path_length_mm',
    'bend_count',
    'shuntC_via_min_mm',
    'shuntC_via_mean_mm',
    'return_via_count_along_path',
    'return_via_min_mm',
    'return_via_mean_mm',
    'ground_pour_gap_under_rf',
    'closest_LL_spacing_mm',
    'stub_length_total_mm',
    'stub_count',
    'Z_proxy_mean',
    'Z_proxy_std',
    'inout_separation_mm',
    'inductor_pair_min_mm',
    'inductor_pair_min_angle_deg',
    'pa_to_match_mm',
    'pour_gap_proxy',
    'z50_width_rel_error',
    'n_segments',
    'n_vias',
    'n_footprints',
    'Z_step_count',
    'Z_step_largest_ohm',
    'Z_step_sum_abs_ohm',
    'Gamma_step_sum_abs',
    'Gamma_step_max_abs',
    'beta_l_145MHz',
    'beta_l_435MHz',
    'Z_step_pos_beta_l_145_mean',
    'Z_step_pos_beta_l_435_mean',
    'stub_beta_l_145MHz',
    'stub_beta_l_435MHz',
    'pad_Z_step_count',
    'via_Z_step_count',
    'width_Z_step_count',
    'band_covers_145',
    'band_covers_870',
    'abs_S11_ideal_145',
    'abs_S11_ideal_870',
    'width_mm',
    'Z_proxy_min',
    'Z_proxy_max',
)

#: models/v22_comp inputs: 43 geometry features, then placement, rotation,
#: and RF-path component columns. Manifest ``feature_keys``.
FEATURE_KEYS: Tuple[str, ...] = GEOMETRY_FEATURE_KEYS + (
    'comp_board_missing',
    'comp_place_missing',
    'comp_value_missing_frac',
    'comp_kind_missing_frac',
    'comp_rf_path_missing',
    'comp_n',
    'comp_n_capacitor',
    'comp_n_inductor',
    'comp_n_resistor',
    'comp_n_ferrite',
    'comp_n_ic',
    'comp_n_transistor',
    'comp_n_diode',
    'comp_n_connector',
    'comp_n_filter',
    'comp_n_crystal',
    'comp_n_switch',
    'comp_n_mechanical',
    'comp_n_other',
    'comp_rf_n',
    'comp_rf_n_capacitor',
    'comp_rf_n_inductor',
    'comp_rf_n_resistor',
    'comp_rf_C_log_mean',
    'comp_rf_C_log_min',
    'comp_rf_C_log_max',
    'comp_rf_L_log_mean',
    'comp_rf_L_log_min',
    'comp_rf_L_log_max',
    'comp_rf_R_log_mean',
    'comp_rf_R_log_min',
    'comp_rf_R_log_max',
    'comp_rf_value_known_frac',
    'comp_x_mean',
    'comp_y_mean',
    'comp_x_std',
    'comp_y_std',
    'comp_span_x',
    'comp_span_y',
    'comp_rot_abs_mean',
    'comp_rot_nonzero_frac',
    'comp_bottom_frac',
    'comp_nn_mean_mm',
    'comp_rf_nn_mean_mm',
    'comp_moves_n',
    'comp_move_disp_mean_mm',
)

#: Check frequencies the published LightGBM models cover, Hz -> MHz label.
MODEL_FREQ_MHZ: Dict[int, int] = {
    145_000_000: 145,
    435_000_000: 435,
    870_000_000: 870,
    1_296_000_000: 1296,
}

MODEL_FILES: Tuple[str, ...] = tuple(
    f'lgbm_{target}_{mhz}.txt'
    for mhz in (145, 435, 870, 1296)
    for target in ('dS11', 'dS21')
) + (MANIFEST_NAME,)

#: README LightGBM MAE column, keyed like the published target names.
README_LIGHTGBM_MAE: Dict[str, float] = {
    'dS21_145': 0.0407,
    'dS11_145': 0.0051,
    'dS21_435': 0.0466,
    'dS11_435': 0.0558,
    'dS21_870': 0.2044,
    'dS11_870': 0.0375,
    'dS21_1296': 0.2238,
    'dS11_1296': 0.0330,
}

_FREQ_MATCH_HZ = 1.0  # class frequencies are exact MHz values


def default_model_dir() -> str:
    """Local directory for the published LightGBM files (not committed)."""
    env = os.environ.get('KICAD_RF_SURROGATE_DIR')
    if env:
        return os.path.abspath(env)
    return os.path.join(REPO_ROOT, '.rf_surrogate', 'models', 'v22_final')


def default_mlp_dir() -> str:
    """Local directory for the published MLP files (not committed)."""
    env = os.environ.get('KICAD_RF_SURROGATE_MLP_DIR')
    if env:
        return os.path.abspath(env)
    return os.path.join(REPO_ROOT, '.rf_surrogate', 'models', 'v22_comp')


def mlp_present(model_dir: Optional[str] = None) -> bool:
    d = model_dir or default_mlp_dir()
    return all(os.path.isfile(os.path.join(d, name)) for name in MLP_FILES)


def lightgbm_available() -> bool:
    try:
        import lightgbm  # noqa: F401
    except ImportError:
        return False
    return True


def models_present(model_dir: Optional[str] = None) -> bool:
    d = model_dir or default_model_dir()
    return all(os.path.isfile(os.path.join(d, name)) for name in MODEL_FILES)


def _download(url: str, dest: str) -> None:
    parent = os.path.dirname(dest)
    if parent:
        os.makedirs(parent, exist_ok=True)
    tmp = dest + '.part'
    urllib.request.urlretrieve(url, tmp)
    os.replace(tmp, dest)


def download_models(model_dir: Optional[str] = None,
                    force: bool = False) -> str:
    """Fetch the published LightGBM files into ``model_dir``. Returns that dir."""
    d = model_dir or default_model_dir()
    os.makedirs(d, exist_ok=True)
    for name in MODEL_FILES:
        dest = os.path.join(d, name)
        if not force and os.path.isfile(dest) and os.path.getsize(dest) > 0:
            continue
        url = f'{DATASET_RESOLVE}/{MODEL_SUBDIR}/{name}'
        _download(url, dest)
    return _check_lgbm_manifest(d)


def download_mlp(model_dir: Optional[str] = None, force: bool = False) -> str:
    """Fetch the published MLP files. Downloads only those model files."""
    d = model_dir or default_mlp_dir()
    os.makedirs(d, exist_ok=True)
    for name in MLP_FILES:
        dest = os.path.join(d, name)
        if not force and os.path.isfile(dest) and os.path.getsize(dest) > 0:
            continue
        url = f'{DATASET_RESOLVE}/{MLP_SUBDIR}/{name}'
        _download(url, dest)
    man = load_manifest(d)
    keys = tuple(man.get('feature_keys') or ())
    if keys != FEATURE_KEYS:
        raise RuntimeError(
            'published MLP manifest feature_keys do not match the v22_comp feature list')
    return d


def _check_lgbm_manifest(d: str) -> str:
    man = load_manifest(d)
    keys = tuple(man.get('feature_keys') or ())
    if keys != GEOMETRY_FEATURE_KEYS:
        raise RuntimeError(
            'published manifest feature_keys do not match the 43-feature list '
            f'this loader expects ({len(keys)} keys in manifest)')
    return d


def load_manifest(model_dir: Optional[str] = None) -> dict:
    path = os.path.join(model_dir or default_model_dir(), MANIFEST_NAME)
    with open(path, encoding='utf-8') as fh:
        return json.load(fh)


def feature_vector(features: Mapping[str, object],
                   keys: Optional[Sequence[str]] = None) -> List[float]:
    """One row in published-model order. Missing / None become 0.0.

    Accepts either bare ``features.json`` names or parquet ``feat_*`` names.
    The dataset feature definitions say a missing or null value becomes
    0.0 at score time. ``features.json`` itself keeps the null.
    """
    row: List[float] = []
    for key in (keys or FEATURE_KEYS):
        if key in features:
            val = features[key]
        elif ('feat_' + key) in features:
            val = features['feat_' + key]
        else:
            val = None
        if val is None:
            row.append(0.0)
            continue
        try:
            row.append(float(val))
        except (TypeError, ValueError):
            row.append(0.0)
    return row


def match_model_freq_mhz(freq_hz: float) -> Optional[int]:
    """Published model frequency in MHz, or None when none is within 5 percent.

    An exact target is used as-is. Otherwise the nearest target is used when
    the net frequency is within 5 percent of that target. Beyond that, the
    net is not scored.
    """
    if freq_hz is None:
        return None
    freq = float(freq_hz)
    for hz, mhz in MODEL_FREQ_MHZ.items():
        if abs(freq - float(hz)) <= _FREQ_MATCH_HZ:
            return mhz
    best = None
    best_delta = None
    for hz, mhz in MODEL_FREQ_MHZ.items():
        delta = abs(freq - float(hz))
        if delta <= 0.05 * float(hz) and (best is None or delta < best_delta):
            best = mhz
            best_delta = delta
    return best


def exact_model_freq_mhz(freq_hz: float) -> Optional[int]:
    """The published target when ``freq_hz`` is that target, else None."""
    if freq_hz is None:
        return None
    freq = float(freq_hz)
    for hz, mhz in MODEL_FREQ_MHZ.items():
        if abs(freq - float(hz)) <= _FREQ_MATCH_HZ:
            return mhz
    return None


class RfSurrogate:
    """Loaded LightGBM boosters for the eight published dS targets."""

    def __init__(self, model_dir: str, manifest: dict, boosters: dict):
        self.model_dir = model_dir
        self.manifest = manifest
        self.boosters = boosters

    def predict_row(self, features: Mapping[str, object], freq_hz: float
                    ) -> dict:
        """Predict dS11 and dS21 at ``freq_hz``.

        Returns a dict with ``ok``, and either ``dS11_dB`` / ``dS21_dB`` or
        ``reason`` when the frequency has no published model.
        """
        mhz = match_model_freq_mhz(freq_hz)
        if mhz is None:
            return {
                'ok': False,
                'reason': (
                    f'no published LightGBM target for {freq_hz:g} Hz; '
                    'models exist only at 145, 435, 870 and 1296 MHz'
                ),
                'freq_hz': freq_hz,
            }
        vec = [feature_vector(features, GEOMETRY_FEATURE_KEYS)]
        out = {
            'ok': True,
            'freq_hz': float(freq_hz),
            'freq_mhz': mhz,
            'dS11_dB': float(self.boosters[f'dS11_{mhz}'].predict(vec)[0]),
            'dS21_dB': float(self.boosters[f'dS21_{mhz}'].predict(vec)[0]),
            'note': (
                'dB delta from the family anchor; compare only layouts of '
                'the same RF path'
            ),
        }
        return out

    def predict_rows(self, rows: Sequence[Mapping[str, object]], freq_hz: float
                     ) -> List[dict]:
        return [self.predict_row(row, freq_hz) for row in rows]


class RfMlp:
    """Published multi-output MLP. Features are scaled with the published scaler."""

    def __init__(self, model_dir: str, manifest: dict, weights: dict, device: str):
        self.model_dir = model_dir
        self.manifest = manifest
        self.weights = weights
        self.device = device
        self.kind = 'MLP'
        self.model_file = os.path.join(model_dir, 'mlp_multi.npz')

    def predict_rows(self, rows: Sequence[Mapping[str, object]], freq_hz: float
                     ) -> List[dict]:
        mhz = match_model_freq_mhz(freq_hz)
        if mhz is None:
            reason = (
                f'no published model target for {freq_hz:g} Hz; '
                'models exist only at 145, 435, 870 and 1296 MHz'
            )
            return [{'ok': False, 'reason': reason, 'freq_hz': freq_hz}
                    for _ in rows]
        if not rows:
            return []
        import numpy as np
        x = np.asarray([feature_vector(row) for row in rows], dtype=np.float64)
        mean = self.weights['scaler_mean']
        scale = self.weights['scaler_scale']
        x = (x - mean) / scale
        y = _mlp_forward(x, self.weights, self.device)
        y = y * self.weights['y_scale'] + self.weights['y_mean']
        i21 = MLP_OUTPUTS.index(f'dS21_{mhz}')
        i11 = MLP_OUTPUTS.index(f'dS11_{mhz}')
        out = []
        for rec in y:
            out.append({
                'ok': True,
                'freq_hz': float(freq_hz),
                'freq_mhz': mhz,
                'dS11_dB': float(rec[i11]),
                'dS21_dB': float(rec[i21]),
                'note': (
                    'dB delta from the family anchor; compare only layouts of '
                    'the same RF path'
                ),
            })
        return out

    def predict_row(self, features: Mapping[str, object], freq_hz: float) -> dict:
        return self.predict_rows([features], freq_hz)[0]


def _mlp_forward(x, weights, device: str):
    """N -> 128 -> 128 -> 64 -> 8, ReLU, dropout off. GPU when device is cuda."""
    import numpy as np
    if device == 'cuda':
        import torch
        t = torch.as_tensor(x, dtype=torch.float64, device='cuda')
        for i in range(4):
            w = torch.as_tensor(weights[f'W{i}'], dtype=torch.float64, device='cuda')
            b = torch.as_tensor(weights[f'b{i}'], dtype=torch.float64, device='cuda')
            t = t @ w + b
            if i < 3:
                t = torch.relu(t)
        return t.detach().cpu().numpy()
    h = np.asarray(x, dtype=np.float64)
    for i in range(4):
        h = h @ weights[f'W{i}'] + weights[f'b{i}']
        if i < 3:
            h = np.maximum(h, 0.0)
    return h


def load_mlp(model_dir: Optional[str] = None, download: bool = False):
    """Load the published MLP onto the GPU when CUDA is available."""
    d = model_dir or default_mlp_dir()
    if download and not mlp_present(d):
        download_mlp(d)
    if not mlp_present(d):
        return None
    import numpy as np
    man = load_manifest(d)
    keys = tuple(man.get('feature_keys') or ())
    if keys != FEATURE_KEYS:
        raise RuntimeError('published MLP manifest feature_keys do not match FEATURE_KEYS')
    raw = np.load(os.path.join(d, 'mlp_multi.npz'))
    weights = {k: raw[k] for k in raw.files}
    mean = weights.get('scaler_mean')
    if mean is None or int(mean.shape[0]) != len(FEATURE_KEYS):
        raise RuntimeError(
            f'published MLP scaler width does not match the {len(FEATURE_KEYS)}-feature list')
    device = 'cpu'
    try:
        import torch
        if torch.cuda.is_available():
            device = 'cuda'
    except ImportError:
        device = 'cpu'
    model = RfMlp(d, man, weights, device)
    model.device_note = (
        'GPU' if device == 'cuda' else
        'CPU (CUDA is not available)'
    )
    return model


def load_scoring_model(download: bool = True):
    """Load the published v22_comp MLP, which reads placement and rotation.

    Raises RuntimeError when that model cannot be loaded. The 43-feature
    LightGBM files do not carry placement or rotation, so they are not a
    scoring fallback.
    """
    if not mlp_present():
        if download:
            download_mlp()
    if not mlp_present():
        raise RuntimeError('published v22_comp MLP files are not present')
    model = load_mlp(download=False)
    if model is None:
        raise RuntimeError('published MLP files are present but could not be loaded')
    return model


def load_surrogate(model_dir: Optional[str] = None,
                   download: bool = False) -> Optional[RfSurrogate]:
    """Load published models, or None when LightGBM or the files are absent.

    ``download=True`` fetches missing files first. A missing optional
    dependency or a missing local copy returns None so callers can keep
    their current behaviour.
    """
    if not lightgbm_available():
        return None
    d = model_dir or default_model_dir()
    if download:
        download_models(d)
    if not models_present(d):
        return None
    import lightgbm as lgb
    manifest = load_manifest(d)
    keys = tuple(manifest.get('feature_keys') or ())
    if keys != GEOMETRY_FEATURE_KEYS:
        raise RuntimeError(
            'published manifest feature_keys do not match GEOMETRY_FEATURE_KEYS')
    boosters = {}
    for mhz in (145, 435, 870, 1296):
        for target in ('dS11', 'dS21'):
            name = f'{target}_{mhz}'
            path = os.path.join(d, f'lgbm_{name}.txt')
            boosters[name] = lgb.Booster(model_file=path)
            nfeat = int(boosters[name].num_feature())
            if nfeat != len(GEOMETRY_FEATURE_KEYS):
                raise RuntimeError(
                    f'{path}: expected {len(GEOMETRY_FEATURE_KEYS)} features, '
                    f'model has {nfeat}')
    return RfSurrogate(d, manifest, boosters)


def published_mae_rows(manifest: Optional[dict] = None) -> List[dict]:
    """Published LightGBM CV MAE next to the dataset README figures."""
    man = manifest or {}
    targets = man.get('targets') or {}
    rows = []
    for name, readme in README_LIGHTGBM_MAE.items():
        rec = targets.get(name) or {}
        gate = rec.get('gate_score') or {}
        published = gate.get('mae_mean')
        rows.append({
            'target': name,
            'published_mae': published,
            'readme_mae': readme,
            'n': rec.get('n'),
            'train_mae': rec.get('train_mae'),
        })
    return rows


def format_mae_table(rows: Sequence[Mapping[str, object]]) -> str:
    lines = [
        f'{"target":<12} {"published LightGBM MAE":>24} '
        f'{"README LightGBM MAE":>20} {"n":>6} {"train MAE":>12}',
    ]
    for row in rows:
        pub = row.get('published_mae')
        train = row.get('train_mae')
        n = row.get('n')
        pub_s = f'{float(pub):.4f}' if pub is not None else '-'
        train_s = f'{float(train):.4f}' if train is not None else '-'
        n_s = str(n) if n is not None else '-'
        lines.append(
            f'{row["target"]:<12} {pub_s:>24} '
            f'{float(row["readme_mae"]):>20.4f} {n_s:>6} {train_s:>12}'
        )
    return '\n'.join(lines)


def parquet_feature_row(record: Mapping[str, object]) -> Dict[str, object]:
    """Bare feature names from a parquet / features.json mapping."""
    out = {}
    for key in GEOMETRY_FEATURE_KEYS:
        if key in record:
            out[key] = record[key]
        elif ('feat_' + key) in record:
            out[key] = record['feat_' + key]
        else:
            out[key] = None
    return out
