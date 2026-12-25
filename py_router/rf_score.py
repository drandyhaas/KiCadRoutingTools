"""Score RF layouts with the published model and keep the comparison local.

The model is turned on by the caller. With it on, a model that cannot load
is an error. Scores compare candidates for the same RF net only: higher
dS21 and lower dS11. A frequency with no published target is reported and
not scored. The score never overrides DRC, connectivity, or a lock.
"""
from __future__ import annotations

import json
import os
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

from rf_board_features import features_for_rf_net, features_from_estimated_path
from rf_nets import parse_rf_netclass
from rf_surrogate import exact_model_freq_mhz, load_scoring_model, match_model_freq_mhz

#: Cost added to a placement objective. Lower is better: dS11 - dS21.
RF_COST_WEIGHT = 20.0


class ScoreSession:
    def __init__(self, model):
        self.model = model
        self.candidates = 0
        self.changed = 0
        self.unmatched: List[str] = []
        self.nearby: List[str] = []

    def note_unmatched(self, net: str, freq_hz: float) -> None:
        text = f'{net} at {freq_hz:g} Hz has no matching model target'
        if text not in self.unmatched:
            self.unmatched.append(text)
            print(f'RF surrogate: {text}; not scored')

    def note_nearby(self, net: str, freq_hz: float, mhz: int) -> None:
        text = f'{net} at {freq_hz:g} Hz scored with the {mhz} MHz target'
        if text not in self.nearby:
            self.nearby.append(text)
            print(f'RF surrogate: {text}')

    def summary_lines(self) -> List[str]:
        kind = getattr(self.model, 'kind', type(self.model).__name__)
        device = getattr(self.model, 'device_note', getattr(self.model, 'device', '?'))
        model_file = getattr(self.model, 'model_file', getattr(self.model, 'model_dir', '?'))
        lines = [
            f'RF surrogate: model file {model_file}',
            f'RF surrogate: model type {kind}',
            f'RF surrogate: device {device}',
            'RF surrogate: inputs include component placement, rotation, and RF copper path',
            f'RF surrogate: candidates scored {self.candidates}',
            f'RF surrogate: model changed the choice {self.changed} time(s)',
        ]
        for text in self.nearby:
            lines.append(f'RF surrogate: {text}')
        for text in self.unmatched:
            lines.append(f'RF surrogate: {text}')
        return lines

    def print_summary(self) -> None:
        for line in self.summary_lines():
            print(line)


def require_model():
    """Load the published model or raise. Used when the model option is on."""
    return load_scoring_model(download=True)


def rank_key(pred: Mapping) -> Tuple:
    """Sort key: scored first, then higher dS21, then lower dS11."""
    if not pred or not pred.get('ok'):
        return (1, 0.0, 0.0)
    return (0, -float(pred['dS21_dB']), float(pred['dS11_dB']))


def better(a: Mapping, b: Mapping) -> bool:
    """True when prediction a beats b for the same RF net."""
    return rank_key(a) < rank_key(b)


def cost_of(pred: Mapping) -> Optional[float]:
    if not pred or not pred.get('ok'):
        return None
    return float(pred['dS11_dB']) - float(pred['dS21_dB'])


def net_frequency_hz(pcb, board_path: str, net_name: str) -> Optional[float]:
    """Class frequency of one net, or None when the board names none."""
    from list_nets import net_class_memberships, read_design_rules
    nets = {nid: n.name for nid, n in pcb.nets.items() if n.name}
    try:
        memberships = net_class_memberships(
            board_path, nets, design_rules=read_design_rules(board_path))
    except Exception:
        return None
    nid = next((i for i, n in nets.items() if n == net_name), None)
    if nid is None:
        return None
    found = []
    for cname in memberships.get(nid) or ():
        hz = parse_rf_netclass(cname)
        if hz is not None:
            found.append(hz)
    if not found:
        return None
    return max(found)


def class_width_mm(board_path: str, net_name: str, default: float = 0.3) -> float:
    """Track width of the net's class, else ``default``."""
    pro = board_path[:-len('.kicad_pcb')] + '.kicad_pro' if board_path.endswith('.kicad_pcb') else ''
    if not pro or not os.path.isfile(pro):
        return default
    try:
        with open(pro, encoding='utf-8') as fh:
            doc = json.load(fh)
    except (OSError, ValueError):
        return default
    settings = doc.get('net_settings') or {}
    classes = {c.get('name'): c for c in (settings.get('classes') or []) if c.get('name')}
    patterns = settings.get('netclass_patterns') or settings.get('netclass_assignments') or []
    chosen = None
    bare = net_name[1:] if net_name.startswith('/') else net_name
    for row in patterns:
        if isinstance(row, dict):
            pat, cname = row.get('pattern'), row.get('netclass')
        else:
            continue
        if not pat or not cname:
            continue
        import fnmatch
        if fnmatch.fnmatch(net_name, pat) or fnmatch.fnmatch(bare, pat):
            if chosen is None or len(pat) >= len(chosen[0]):
                chosen = (pat, cname)
    if chosen and chosen[1] in classes:
        w = classes[chosen[1]].get('track_width')
        if w:
            return float(w)
    default_cls = classes.get('Default') or {}
    if default_cls.get('track_width'):
        return float(default_cls['track_width'])
    return default


def rf_nets_on_board(pcb, board_path: str) -> List[dict]:
    """RF nets with class frequency and class width. Unclassed nets are omitted."""
    from rf_nets import collect_rf_nets, is_rf_net_name
    rows = []
    try:
        census = collect_rf_nets(pcb, board_path)
    except Exception:
        census = None
    if census is not None and census.nets:
        for rf in census.nets:
            rows.append({
                'name': rf.name,
                'net_id': rf.net_id,
                'freq_hz': float((rf.rules.frequencies_hz or (rf.rules.f_max_hz,))[0]),
                'width_mm': class_width_mm(board_path, rf.name),
            })
        return rows
    for nid, net in pcb.nets.items():
        if net.name and is_rf_net_name(net.name):
            freq = net_frequency_hz(pcb, board_path, net.name)
            rows.append({
                'name': net.name,
                'net_id': nid,
                'freq_hz': freq,
                'width_mm': class_width_mm(board_path, net.name),
            })
    return rows


def score_feature_rows(session: ScoreSession, rows: Sequence[Mapping],
                       freq_hz: float, net) -> List[dict]:
    names = [net] if isinstance(net, str) else list(net)
    label = names[0] if names else '?'
    mhz = match_model_freq_mhz(freq_hz)
    if mhz is None:
        for name in names or [label]:
            session.note_unmatched(name, freq_hz)
        return [{'ok': False, 'reason': 'no matching model target', 'freq_hz': freq_hz}
                for _ in rows]
    if exact_model_freq_mhz(freq_hz) is None:
        for name in names or [label]:
            session.note_nearby(name, freq_hz, mhz)
    preds = session.model.predict_rows(rows, freq_hz)
    session.candidates += len(preds)
    return preds


def score_real_copper(session: ScoreSession, pcb, net_id: int, net: str,
                      freq_hz: float) -> dict:
    feat = features_for_rf_net(pcb, net_id, band=None)
    return score_feature_rows(session, [feat], freq_hz, net)[0]


def estimated_features(pcb, net_id: int, width_mm: float, pad_xy) -> Optional[dict]:
    return features_from_estimated_path(pcb, net_id, width_mm, pad_xy=pad_xy, band=None)
