"""RF net classes: names, frequency, geometry, and post-route grade.

Nets named ``RF_*`` (``RF_in``, ``RF_att``, ``RF_out``, ``RF_PA``, ...) are
RF nets. Their frequency is the net-class name ``RF_<freq>`` in RF notation,
where the unit letter is the decimal point: ``RF_145M``, ``RF_435M``,
``RF_2G4``, ``RF_10G``. A dual-band class lists several frequencies
joined by ``_`` (``RF_145_435M`` is 145 MHz and 435 MHz; a unitless
segment inherits the unit of the next segment that has one). Design
rules use the highest. An RF net with no such class is an error; there
is no default frequency.

Optional ``rf_rules.toml`` beside the ``.kicad_pcb`` may set per class
``impedance`` (50 ohm), ``line`` (cpwg | microstrip | stripline),
``harmonic`` (3) and ``max_vias`` (2), and a board-wide ``material``
(``board``, ``fr4``, ``ro4350b``, ``tlx``, ``fr408hr``, ``rt5880``,
``ro3003``, ``ro4003``, ``aln``). Parsing the class name is enough to
run.
"""
from __future__ import annotations

import math
import os
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

C_M_S = 299792458.0
C_MM_S = C_M_S * 1000.0

#: One frequency token: ``145M``, ``2G4``, ``10G`` -- unit letter is the
#: decimal point. A dual-band class may list several, e.g. ``RF_145_435M``
#: (145 MHz and 435 MHz; a unitless segment inherits the unit of the next
#: segment that has one). Design frequency uses the highest.
_RF_CLASS_RE = re.compile(r'^RF_([0-9A-Za-z_]+)$')
_RF_SEG_RE = re.compile(r'^(\d+)([kKMGT]?)(\d*)$')
_UNIT_HZ = {'k': 1e3, 'K': 1e3, 'M': 1e6, 'G': 1e9, 'T': 1e12}

DEFAULT_IMPEDANCE = 50.0
DEFAULT_LINE = 'cpwg'
DEFAULT_HARMONIC = 3
DEFAULT_MAX_VIAS = 2
DEFAULT_NET_PATTERN = 'RF_*'
DEFAULT_MATERIAL = 'board'
LINE_KINDS = ('cpwg', 'microstrip', 'stripline')
SETTINGS_DEFAULTS = {
    'net_pattern': DEFAULT_NET_PATTERN,
    'via_fence': True,
    'return_vias': True,
    'lock_first': True,
    'auto_place_cans': False,
    # Off by default: can membership from export-netlist sheetpaths
    # (schematic hierarchy pages) is opt-in; see docs/api-rf.md.
    'sheet_can_membership': False,
    'material': DEFAULT_MATERIAL,
}
SETTINGS_KEYS = tuple(SETTINGS_DEFAULTS)


def _load_toml(path: str) -> dict:
    try:
        import tomllib
        with open(path, 'rb') as fh:
            return tomllib.load(fh)
    except ImportError:
        pass
    try:
        import tomli
        with open(path, 'rb') as fh:
            return tomli.load(fh)
    except ImportError as e:
        raise RuntimeError(
            f"reading {path} needs Python 3.11+ (tomllib) or the tomli package"
        ) from e


def is_rf_net_name(name: Optional[str], pattern: str = DEFAULT_NET_PATTERN) -> bool:
    """True for a net matching the RF net pattern (default ``RF_*``).

    A leading ``/`` on the KiCad name is optional: ``RF_in`` and ``/RF_in``
    both match ``RF_*``.
    """
    if not name:
        return False
    pat = (pattern or DEFAULT_NET_PATTERN).strip() or DEFAULT_NET_PATTERN
    if pat == DEFAULT_NET_PATTERN:
        n = name[1:] if name.startswith('/') else name
        return n.startswith('RF_')
    from design_rules import netclass_pattern_matches
    if netclass_pattern_matches(pat, name):
        return True
    if name.startswith('/') and netclass_pattern_matches(pat, name[1:]):
        return True
    if not name.startswith('/') and netclass_pattern_matches(pat, '/' + name):
        return True
    return False


def collect_non_rf_net_names(pcb, pattern: str = DEFAULT_NET_PATTERN) -> List[str]:
    """Net names on ``pcb`` that do not match the RF net pattern."""
    pat = (pattern or DEFAULT_NET_PATTERN).strip() or DEFAULT_NET_PATTERN
    names = []
    for net in (getattr(pcb, 'nets', None) or {}).values():
        if not getattr(net, 'name', None):
            continue
        if is_rf_net_name(net.name, pat):
            continue
        names.append(net.name)
    return sorted(set(names))


def parse_rf_freq_token(token: str, default_unit: Optional[str] = None
                        ) -> Optional[float]:
    """RF-notation frequency token (``145M``, ``2G4``, ``10G``, or ``145``) to Hz.

    The unit letter is the decimal point: digits before it are the integer
    part, digits after it the fraction. A unitless token (``145``) uses
    ``default_unit`` when given. Returns None if the token is not RF
    notation.
    """
    if not token:
        return None
    m = _RF_SEG_RE.match(token.strip())
    if not m:
        return None
    whole, unit, frac = m.group(1), m.group(2), m.group(3)
    if not unit:
        if not default_unit or frac:
            return None
        unit = default_unit
    scale = _UNIT_HZ[unit]
    if frac:
        value = float(whole + '.' + frac)
    else:
        value = float(whole)
    return value * scale


def parse_rf_netclass_freqs(name: Optional[str]) -> Optional[Tuple[float, ...]]:
    """Frequencies (Hz) from ``RF_<freq>`` or ``RF_<freq>_<freq>...``.

    Examples: ``RF_145M`` -> (145e6,); ``RF_145_435M`` -> (145e6, 435e6);
    ``RF_2G4`` -> (2.4e9,). Unitless leading segments inherit the unit of
    the next segment that carries one (so ``145_435M`` is 145 MHz and
    435 MHz). Returns None if the name is not an RF frequency class.
    """
    if not name:
        return None
    m = _RF_CLASS_RE.match(name.strip())
    if not m:
        return None
    body = m.group(1)
    if not body or body.startswith('_') or body.endswith('_') or '__' in body:
        return None
    segs = body.split('_')
    # Walk right-to-left so a unitless segment picks up the unit of a
    # later (higher-index) neighbour: RF_145_435M -> 145 inherits M.
    units: List[Optional[str]] = [None] * len(segs)
    inherit = None
    for i in range(len(segs) - 1, -1, -1):
        sm = _RF_SEG_RE.match(segs[i])
        if not sm:
            return None
        u = sm.group(2) or None
        if u:
            inherit = u
        elif not inherit:
            return None
        units[i] = u or inherit
    out: List[float] = []
    for seg, unit in zip(segs, units):
        hz = parse_rf_freq_token(seg, default_unit=unit)
        if hz is None or hz <= 0:
            return None
        out.append(hz)
    return tuple(out)


def _class_name_for_hz(hz: float) -> str:
    """An ``RF_<freq>`` class name for a frequency given on the command line."""
    mhz = float(hz) / 1e6
    if abs(mhz - round(mhz)) < 1e-6 and mhz >= 1:
        return f'RF_{int(round(mhz))}M'
    ghz = float(hz) / 1e9
    text = f'{ghz:.3f}'.rstrip('0').rstrip('.')
    if '.' in text:
        whole, frac = text.split('.', 1)
        return f'RF_{whole}G{frac}'
    return f'RF_{text}G'


def parse_rf_netclass(name: Optional[str]) -> Optional[float]:
    """Highest Hz from a net-class name ``RF_<freq>...``, or None if not one."""
    freqs = parse_rf_netclass_freqs(name)
    if not freqs:
        return None
    return max(freqs)


def format_hz(hz: float) -> str:
    if hz >= 1e9:
        v = hz / 1e9
        return (f"{v:g} GHz")
    if hz >= 1e6:
        return f"{hz / 1e6:g} MHz"
    if hz >= 1e3:
        return f"{hz / 1e3:g} kHz"
    return f"{hz:g} Hz"


def format_freqs(freqs: Sequence[float]) -> str:
    """Human label for one or more design frequencies."""
    if not freqs:
        return ""
    if len(freqs) == 1:
        return format_hz(freqs[0])
    return " / ".join(format_hz(f) for f in freqs)


def rf_rules_sidecar(pcb_path: Optional[str]) -> Optional[str]:
    """Path of ``rf_rules.toml`` next to the board (whether or not it exists)."""
    if not pcb_path:
        return None
    return os.path.join(os.path.dirname(os.path.abspath(pcb_path)), 'rf_rules.toml')


def rf_rules_path(pcb_path: Optional[str]) -> Optional[str]:
    """``rf_rules.toml`` next to the board, if that file exists."""
    p = rf_rules_sidecar(pcb_path)
    return p if p and os.path.isfile(p) else None


@dataclass
class RfClassRules:
    name: str
    f_max_hz: float
    impedance: float = DEFAULT_IMPEDANCE
    line: str = DEFAULT_LINE
    harmonic: int = DEFAULT_HARMONIC
    max_vias: int = DEFAULT_MAX_VIAS
    #: All frequencies named by the class (``RF_145_435M`` -> both). Design
    #: rules (fence pitch, f_d) use ``f_max_hz`` = max of these.
    frequencies_hz: Tuple[float, ...] = ()

    def __post_init__(self):
        if not self.frequencies_hz:
            self.frequencies_hz = (self.f_max_hz,)

    @property
    def f_d_hz(self) -> float:
        return self.f_max_hz * self.harmonic


def _parse_class_row(name: str, row: dict, path: str) -> dict:
    rec = {}
    if 'impedance' in row:
        rec['impedance'] = float(row['impedance'])
    if 'line' in row:
        line = str(row['line']).strip().lower()
        if line not in LINE_KINDS:
            raise ValueError(
                f"{path}: {name}: line must be one of {LINE_KINDS}, got {line!r}")
        rec['line'] = line
    if 'harmonic' in row:
        rec['harmonic'] = int(row['harmonic'])
        if rec['harmonic'] < 1:
            raise ValueError(f"{path}: {name}: harmonic must be >= 1")
    if 'max_vias' in row:
        rec['max_vias'] = int(row['max_vias'])
        if rec['max_vias'] < 0:
            raise ValueError(f"{path}: {name}: max_vias must be >= 0")
    return rec


def _parse_settings(data: dict, path: str) -> dict:
    src = data.get('settings') if isinstance(data.get('settings'), dict) else data
    out = dict(SETTINGS_DEFAULTS)
    if 'net_pattern' in src and src['net_pattern'] not in (None, ''):
        out['net_pattern'] = str(src['net_pattern']).strip() or DEFAULT_NET_PATTERN
    for key in ('via_fence', 'return_vias', 'lock_first', 'auto_place_cans',
                'sheet_can_membership'):
        if key in src:
            out[key] = bool(src[key])
    if 'material' in src and src['material'] not in (None, ''):
        from rf_materials import require
        out['material'] = require(src['material']).key
    return out


def load_rf_rules_file(path: Optional[str]) -> Tuple[Dict[str, dict], dict]:
    """(per-class overrides, settings) from ``rf_rules.toml``. Missing -> ({}, defaults)."""
    if not path or not os.path.isfile(path):
        return {}, dict(SETTINGS_DEFAULTS)
    data = _load_toml(path)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a TOML table at the top level")
    settings = _parse_settings(data, path)
    nested = data.get('netclass') or data.get('class')
    rows = nested if isinstance(nested, dict) else data
    if not isinstance(rows, dict):
        raise ValueError(f"{path}: netclass table must be a table of class names")
    out = {}
    for name, row in rows.items():
        if name in SETTINGS_KEYS or name in ('settings', 'netclass', 'class'):
            continue
        if not isinstance(row, dict):
            continue
        rec = _parse_class_row(str(name), row, path)
        if rec:
            out[str(name)] = rec
    return out, settings


def load_rf_rules_toml(path: Optional[str]) -> Dict[str, dict]:
    """Per-class overrides from ``rf_rules.toml``. Missing file -> {}."""
    classes, _settings = load_rf_rules_file(path)
    return classes


def save_rf_rules_toml(path: str, classes: Dict[str, dict],
                       settings: Optional[dict] = None) -> None:
    """Write ``rf_rules.toml`` (settings at the top, then one table per class)."""
    s = dict(SETTINGS_DEFAULTS)
    if settings:
        s.update({k: settings[k] for k in SETTINGS_KEYS if k in settings})
    lines = [
        f'net_pattern = {_toml_str(s["net_pattern"])}',
        f'via_fence = {_toml_bool(s["via_fence"])}',
        f'return_vias = {_toml_bool(s["return_vias"])}',
        f'lock_first = {_toml_bool(s["lock_first"])}',
        f'auto_place_cans = {_toml_bool(s["auto_place_cans"])}',
        f'sheet_can_membership = {_toml_bool(s["sheet_can_membership"])}',
        f'material = {_toml_str(s.get("material") or DEFAULT_MATERIAL)}',
        '',
    ]
    for name in sorted(classes):
        row = classes[name] or {}
        lines.append(f'[{_toml_key(name)}]')
        z = float(row.get('impedance', DEFAULT_IMPEDANCE))
        line = str(row.get('line', DEFAULT_LINE))
        harm = int(row.get('harmonic', DEFAULT_HARMONIC))
        mv = int(row.get('max_vias', DEFAULT_MAX_VIAS))
        lines.append(f'impedance = {z:g}')
        lines.append(f'line = {_toml_str(line)}')
        lines.append(f'harmonic = {harm}')
        lines.append(f'max_vias = {mv}')
        lines.append('')
    from route_summary import publish_text_file
    publish_text_file(path, '\n'.join(lines).rstrip() + '\n')


def _toml_bool(v) -> str:
    return 'true' if v else 'false'


def _toml_str(v) -> str:
    return '"' + str(v).replace('\\', '\\\\').replace('"', '\\"') + '"'


def _toml_key(name: str) -> str:
    if re.match(r'^[A-Za-z0-9_]+$', name):
        return name
    return _toml_str(name)


def apply_toml(class_name: str, f_max_hz: float, overrides: Dict[str, dict],
               frequencies_hz: Optional[Sequence[float]] = None) -> RfClassRules:
    rec = overrides.get(class_name) or {}
    freqs = tuple(frequencies_hz) if frequencies_hz else (
        parse_rf_netclass_freqs(class_name) or (f_max_hz,))
    return RfClassRules(
        name=class_name,
        f_max_hz=float(max(freqs) if freqs else f_max_hz),
        impedance=float(rec.get('impedance', DEFAULT_IMPEDANCE)),
        line=str(rec.get('line', DEFAULT_LINE)),
        harmonic=int(rec.get('harmonic', DEFAULT_HARMONIC)),
        max_vias=int(rec.get('max_vias', DEFAULT_MAX_VIAS)),
        frequencies_hz=tuple(freqs),
    )


@dataclass
class RfNet:
    name: str
    net_id: int
    class_name: str
    rules: RfClassRules


@dataclass
class RfCensus:
    nets: List[RfNet] = field(default_factory=list)
    errors: List[str] = field(default_factory=list)
    rules_path: Optional[str] = None
    settings: dict = field(default_factory=lambda: dict(SETTINGS_DEFAULTS))

    @property
    def names(self) -> List[str]:
        return [n.name for n in self.nets]

    def by_class(self) -> Dict[str, List[RfNet]]:
        out: Dict[str, List[RfNet]] = {}
        for n in self.nets:
            out.setdefault(n.class_name, []).append(n)
        return out


def rf_freq_classes(pcb_path: Optional[str], design_rules=None
                    ) -> List[Tuple[str, float, Tuple[float, ...]]]:
    """``(class_name, f_max_hz, frequencies_hz)`` for every RF freq class."""
    from list_nets import read_design_rules
    if not pcb_path:
        return []
    dr = design_rules if design_rules is not None else read_design_rules(pcb_path)
    out = []
    for name in (dr.get('classes') or {}):
        freqs = parse_rf_netclass_freqs(name)
        if freqs:
            out.append((name, max(freqs), freqs))
    out.sort(key=lambda ch: ch[0])
    return out


def collect_rf_nets(pcb, pcb_path: Optional[str] = None,
                    design_rules=None, net_pattern: Optional[str] = None,
                    class_overrides: Optional[Dict[str, dict]] = None,
                    explicit: Optional[Sequence[Tuple[str, float]]] = None) -> RfCensus:
    """RF nets on PCB. Errors list RF nets that have no ``RF_<freq>`` class.

    ``explicit`` is ``[(net name, frequency Hz), ...]`` for boards whose nets
    are not named ``RF_*`` or have no ``RF_<freq>`` class. Those nets are
    taken as named, at the given frequency.
    """
    from list_nets import net_class_memberships, read_design_rules

    census = RfCensus()
    path = pcb_path or getattr(pcb, 'source_path', None)
    census.rules_path = rf_rules_path(path)
    try:
        overrides, toml_settings = load_rf_rules_file(census.rules_path)
    except (OSError, ValueError, RuntimeError) as e:
        census.errors.append(str(e))
        overrides, toml_settings = {}, dict(SETTINGS_DEFAULTS)
    if class_overrides:
        for name, rec in class_overrides.items():
            merged = dict(overrides.get(name) or {})
            merged.update(rec)
            overrides[name] = merged
    pattern = (net_pattern if net_pattern is not None
               else toml_settings.get('net_pattern') or DEFAULT_NET_PATTERN)
    census.settings = dict(toml_settings)
    census.settings['net_pattern'] = pattern

    nets = {nid: n.name for nid, n in pcb.nets.items() if n.name}
    if path:
        dr = design_rules if design_rules is not None else read_design_rules(path)
        memberships = net_class_memberships(path, nets, design_rules=dr)
    else:
        memberships = {}

    wanted = {}
    if explicit:
        by_name = {}
        for nid, name in nets.items():
            by_name[name] = nid
            if name.startswith('/'):
                by_name.setdefault(name[1:], nid)
            else:
                by_name.setdefault('/' + name, nid)
        for raw_name, hz in explicit:
            nid = by_name.get(raw_name)
            if nid is None:
                census.errors.append(f"RF net {raw_name!r} is not on this board")
                continue
            wanted[nid] = float(hz)

    for nid, name in nets.items():
        if wanted:
            if nid not in wanted:
                continue
        elif not is_rf_net_name(name, pattern):
            continue
        classes = set(memberships.get(nid) or ())
        freq_classes = []
        for cname in classes:
            hz = parse_rf_netclass(cname)
            if hz is not None:
                freq_classes.append((cname, hz))
        if nid in wanted:
            hz = wanted[nid]
            cname = freq_classes[0][0] if freq_classes else _class_name_for_hz(hz)
            census.nets.append(RfNet(
                name=name, net_id=nid, class_name=cname,
                rules=apply_toml(cname, hz, overrides, frequencies_hz=(hz,))))
            continue
        if not freq_classes:
            shown = ', '.join(sorted(classes)) if classes else 'Default only'
            census.errors.append(
                f"RF net {name!r} has no RF_<freq> net class (membership: {shown}). "
                f"Name the class RF_145M, RF_435M, RF_2G4, RF_10G, ... "
                f"(the unit letter is the decimal point). There is no default frequency.")
            continue
        freqs = {hz for _n, hz in freq_classes}
        if len(freqs) > 1:
            # KiCad unions every matching pattern (RF_* and RF_vhf_* both
            # match RF_vhf_in). Prefer the class whose matching pattern is
            # the longest, so RF_vhf_* wins over RF_*.
            from design_rules import netclass_pattern_matches
            patterns = (dr.get('patterns') or []) if path else []

            def _pat_len(cname):
                return max((len(pat) for pat, cn in patterns
                            if cn == cname and pat
                            and netclass_pattern_matches(pat, name)), default=0)

            freq_classes.sort(key=lambda ch: _pat_len(ch[0]), reverse=True)
            if _pat_len(freq_classes[0][0]) == _pat_len(freq_classes[1][0]):
                census.errors.append(
                    f"RF net {name!r} is in more than one RF_<freq> class "
                    f"({', '.join(sorted(c for c, _h in freq_classes))}); "
                    f"those frequencies disagree.")
                continue
        cname, hz = freq_classes[0]
        freqs = parse_rf_netclass_freqs(cname) or (hz,)
        census.nets.append(RfNet(
            name=name, net_id=nid, class_name=cname,
            rules=apply_toml(cname, hz, overrides, frequencies_hz=freqs)))
    census.nets.sort(key=lambda n: n.name)
    return census


def lambda_eff_mm(f_d_hz: float, epsilon_eff: float) -> float:
    """Guided wavelength at design frequency, millimetres."""
    if f_d_hz <= 0 or epsilon_eff <= 0:
        return 0.0
    return C_MM_S / (f_d_hz * math.sqrt(epsilon_eff))


@dataclass
class LayerGeometry:
    layer: str
    width_mm: float
    gap_mm: float
    epsilon_eff: float
    dielectric_height_mm: float
    line: str
    z0: float
    board_rule: bool = False
    neck_min_mm: float = 0.0
    reference_layer: str = ''
    between_layers: tuple = ()


def geometry_for_rules(pcb, rules: RfClassRules,
                       gap_hint: float = 0.15,
                       material: Optional[str] = None) -> Dict[str, LayerGeometry]:
    """Per-layer width and CPWG gap from the stackup and the class rules.

    ``material`` overlays a laminate preset (see ``rf_materials``) on
    core/prepreg Er for this calculation only.
    """
    if material:
        from rf_materials import apply_material
        pcb = apply_material(pcb, material)
    from impedance import (
        calculate_width_for_impedance, cpwg_epsilon_eff, cpwg_geometry_for_z0,
        get_layer_epsilon_eff, get_layer_impedance_params, microstrip_width_for_z0,
        stripline_asymmetric_width_for_z0, stripline_width_for_z0,
        is_asymmetric_stripline,
    )
    out = {}
    layers = list(pcb.board_info.copper_layers or [])
    z0 = rules.impedance
    for layer in layers:
        params = get_layer_impedance_params(pcb, layer)
        if params is None or params.dielectric_height <= 0:
            continue
        h = params.dielectric_height
        t = params.copper_thickness
        er = params.dielectric_constant
        line = rules.line
        if line == 'stripline' and params.is_outer_layer:
            line = 'microstrip'
        if line == 'microstrip' and not params.is_outer_layer:
            line = 'stripline'
        if line == 'cpwg' and not params.is_outer_layer:
            line = 'stripline'
        w, s, ee = 0.0, gap_hint, er
        if line == 'cpwg':
            w, s = cpwg_geometry_for_z0(z0, h, t, er, gap_hint=gap_hint)
            if w > 0 and s > 0:
                ee = cpwg_epsilon_eff(w, s, h, t, er)
        elif line == 'microstrip':
            w = microstrip_width_for_z0(z0, h, t, er)
            s = gap_hint
            if w > 0:
                ee = get_layer_epsilon_eff(pcb, layer, width=w, side_gap=s)
        else:
            if is_asymmetric_stripline(params):
                w = stripline_asymmetric_width_for_z0(
                    z0, params.height_above, params.height_below, t, er)
            else:
                w = stripline_width_for_z0(z0, h, t, er)
            s = gap_hint
            ee = er
        if w <= 0:
            # Last try: board helper (microstrip/stripline/CPWG as it decides).
            cop = s if line == 'cpwg' else 0.0
            got = calculate_width_for_impedance(pcb, layer, z0, coplanar_gap=cop)
            w = float(got.get('calculated_width_mm') or 0.0)
            if w > 0:
                ee = get_layer_epsilon_eff(pcb, layer, width=w, side_gap=s)
        out[layer] = LayerGeometry(
            layer=layer, width_mm=w, gap_mm=s, epsilon_eff=ee or er,
            dielectric_height_mm=h, line=line, z0=z0)
    return out


def rf_clearance_mm(geom: LayerGeometry) -> float:
    """Clearance from an RF trace to a non-RF net: max(3W, 3h)."""
    return max(3.0 * geom.width_mm, 3.0 * geom.dielectric_height_mm)


def keep_away_specs(census: RfCensus, geom_by_class: Dict[str, Dict[str, LayerGeometry]],
                    surface: str = 'F.Cu') -> List[str]:
    """``AGGRESSOR:VICTIM:GAP:adjacent`` rules, one per RF class."""
    specs = []
    for cname, nets in census.by_class().items():
        geom = (geom_by_class.get(cname) or {}).get(surface)
        if geom is None:
            layers = geom_by_class.get(cname) or {}
            geom = next(iter(layers.values()), None)
        if geom is None or not nets:
            continue
        gap = rf_clearance_mm(geom)
        names = ','.join(n.name for n in nets)
        specs.append(f"{names}:*:{gap:.4f}:adjacent")
    return specs


def lambda_for_class(pcb, rules: RfClassRules,
                     geom: Optional[Dict[str, LayerGeometry]] = None,
                     layer: str = 'F.Cu') -> float:
    g = (geom or geometry_for_rules(pcb, rules)).get(layer)
    if g is None:
        return 0.0
    return lambda_eff_mm(rules.f_d_hz, g.epsilon_eff)


# ---------------------------------------------------------------------------
# Grade a routed RF net
# ---------------------------------------------------------------------------

_PAD_JOIN_MM = 0.05
_ANGLE_EPS_DEG = 8.0


def _pt(x, y, nd=3):
    return (round(x, nd), round(y, nd))


def _seg_ends(s):
    return (_pt(s.start_x, s.start_y), _pt(s.end_x, s.end_y))


def _vec(a, b):
    return (b[0] - a[0], b[1] - a[1])


def _heading_deg(dx, dy):
    if abs(dx) < 1e-12 and abs(dy) < 1e-12:
        return None
    return math.degrees(math.atan2(dy, dx)) % 360.0


def _turn_deg(h1, h2):
    """Signed turn in (-180, 180]: how much heading changes from h1 to h2."""
    return (h2 - h1 + 180.0) % 360.0 - 180.0


def _pad_points(pcb, net_id):
    pts = []
    for pad in pcb.pads_by_net.get(net_id, []):
        pts.append((pad.global_x, pad.global_y, max(pad.size_x, pad.size_y) / 2.0))
    return pts


def _at_terminal(x, y, pads, vias, slop=0.15):
    for px, py, r in pads:
        if math.hypot(x - px, y - py) <= r + slop:
            return True
    for v in vias:
        if math.hypot(x - v.x, y - v.y) <= v.size / 2.0 + slop:
            return True
    return False


def _seg_near_pad(seg, pads, zone_mm: float) -> bool:
    """True when either end of ``seg`` lies within ``zone_mm`` of a pad centre."""
    if zone_mm <= 0 or not pads:
        return False
    for x, y in ((seg.start_x, seg.start_y), (seg.end_x, seg.end_y)):
        for px, py, _r in pads:
            if math.hypot(x - px, y - py) <= zone_mm + 1e-9:
                return True
    return False


def grade_rf_net(pcb, rf: RfNet, geom: Dict[str, LayerGeometry],
                 surface: str = 'F.Cu') -> List[str]:
    """Reasons this RF net's copper fails the RF rules. Empty = ok."""
    reasons = []
    segs = [s for s in pcb.segments if s.net_id == rf.net_id and not getattr(s, 'graphic', False)]
    vias = [v for v in pcb.vias if v.net_id == rf.net_id]
    pads = _pad_points(pcb, rf.net_id)
    if len(vias) > rf.rules.max_vias:
        reasons.append(
            f"{len(vias)} via(s); max_vias is {rf.rules.max_vias}")
    g0 = geom.get(surface) or (next(iter(geom.values())) if geom else None)
    if g0 and g0.width_mm > 0:
        # Trunk must stay at the RF design width. Pad-entry neck-down (and its
        # taper) may be narrower within NECKDOWN_LENGTH of a pad — same zone
        # route.py uses for power/impedance necks. Wider-than-design copper
        # is never accepted.
        try:
            from routing_defaults import NECKDOWN_LENGTH
            neck_zone = float(NECKDOWN_LENGTH)
        except Exception:
            neck_zone = 2.5
        want = g0.width_mm
        tol = max(0.02, 0.08 * want)
        bad = []
        for s in segs:
            if s.width <= 0:
                continue
            if abs(s.width - want) <= tol:
                continue
            board_rule = bool(getattr(g0, 'board_rule', False))
            if (s.width < want and not board_rule
                    and _seg_near_pad(s, pads, neck_zone)):
                continue
            neck_min = float(getattr(g0, 'neck_min_mm', 0.0) or 0.0)
            if (board_rule and neck_min > 0
                    and neck_min - tol <= s.width < want):
                mx = 0.5 * (s.start_x + s.end_x)
                my = 0.5 * (s.start_y + s.end_y)
                try:
                    from rf_board_route import point_in_ic
                    if point_in_ic(pcb, mx, my):
                        continue
                except Exception:
                    pass
            bad.append(round(s.width, 3))
        if bad:
            seen = sorted(set(bad))
            reasons.append(
                f"track width is not constant (expected {want:.3f} mm, saw "
                f"{sorted({round(s.width, 3) for s in segs if s.width > 0})}; "
                f"non-pad-entry widths {seen})")

    # Graph of endpoints
    from collections import defaultdict
    at = defaultdict(list)
    for i, s in enumerate(segs):
        a, b = _seg_ends(s)
        at[a].append((i, b, s))
        at[b].append((i, a, s))
    for pt, arms in at.items():
        if len(arms) >= 3:
            if not _at_terminal(pt[0], pt[1], pads, vias):
                reasons.append(f"T-junction or stub-join at ({pt[0]}, {pt[1]})")
        if len(arms) == 1:
            if not _at_terminal(pt[0], pt[1], pads, vias, slop=0.25):
                reasons.append(f"stub end at ({pt[0]}, {pt[1]})")
        if len(arms) == 2:
            # Pad/via landings are already a discontinuity; a multipoint net
            # that visits a stub pad often meets two arms there at whatever
            # angle the other pads dictate (including a near-hairpin grid
            # entry). Flag corners on free copper only -- same terminal
            # exemption stubs and T-junctions already use.
            if _at_terminal(pt[0], pt[1], pads, vias, slop=0.25):
                continue
            (i1, p1, s1), (i2, p2, s2) = arms
            h1 = _heading_deg(*_vec(pt, p1))
            h2 = _heading_deg(*_vec(pt, p2))
            if h1 is None or h2 is None:
                continue
            # Interior path turn is 180 - angle between the two outgoing vectors
            # when walking through: turn from arriving along -v1 to leaving v2.
            h_in = (h1 + 180.0) % 360.0
            turn = abs(_turn_deg(h_in, h2))
            w = max(s1.width, s2.width, (g0.width_mm if g0 else 0.2))
            if turn > 180.0 - _ANGLE_EPS_DEG:
                continue  # almost straight
            if 90.0 - _ANGLE_EPS_DEG <= turn <= 90.0 + _ANGLE_EPS_DEG:
                reasons.append(
                    f"90-degree corner at ({pt[0]}, {pt[1]}); use a mitre or an arc (radius >= 3W={3 * w:.2f} mm)")
            elif turn > 90.0 + _ANGLE_EPS_DEG:
                reasons.append(
                    f"acute corner ({turn:.0f} deg) at ({pt[0]}, {pt[1]})")

    # Reference plane voids
    if g0 and getattr(g0, 'board_rule', False) and getattr(g0, 'reference_layer', ''):
        try:
            from rf_board_route import grade_chosen_reference
            reasons.extend(grade_chosen_reference(pcb, rf, {
                'reference': g0.reference_layer,
                'between': list(g0.between_layers or ()),
                'width_mm': g0.width_mm,
            }))
        except Exception as e:
            reasons.append(f"reference-plane check failed ({e})")
    else:
      try:
        from reference_plane import reference_plane_report
        rep = reference_plane_report(pcb, net_ids={rf.net_id})
        row = (rep.get('by_net') or {}).get(rf.name) or {}
        if row.get('crossings') or row.get('void_mm', 0) > 0.2:
            reasons.append(
                f"reference-plane void: {row.get('crossings', 0)} crossing(s), "
                f"{row.get('void_mm', 0):.3f} mm over no pour")
        if row.get('reference_changes'):
            reasons.append(
                f"reference plane changes net {row['reference_changes']} time(s)")
        t = rep.get('totals') or {}
        if t.get('unreferenced_mm', 0) > 0.5 and not row.get('crossings'):
            # Track on a layer with no poured neighbour.
            um = t.get('unreferenced_mm', 0)
            if um > 0.5:
                copper = list(pcb.board_info.copper_layers or [])
                need = []
                for s in segs:
                    i = copper.index(s.layer) if s.layer in copper else -1
                    if i < 0:
                        continue
                    for j in (i - 1, i + 1):
                        if 0 <= j < len(copper) and copper[j] not in need:
                            need.append(copper[j])
                # B.Cu is always the lowest copper layer: its reference is the
                # copper immediately above it (last inner), never a layer below.
                if copper and copper[-1] == 'B.Cu' and any(
                        s.layer == 'B.Cu' for s in segs):
                    above = copper[-2] if len(copper) >= 2 else None
                    hint = (
                        f" (B.Cu is the bottom copper; pour GND on "
                        f"{above or 'the last inner'} above it"
                        f"{'; also ' + '/'.join(n for n in need if n != above) if need else ''})"
                    )
                elif any(s.layer == 'F.Cu' for s in segs) and copper:
                    below = copper[1] if len(copper) >= 2 else None
                    hint = (
                        f" (pour GND on {below or 'In1.Cu'} under F.Cu"
                        f"{'; also ' + '/'.join(need) if need else ''})"
                    )
                else:
                    hint = (f" (pour GND on "
                            f"{'/'.join(need) or 'the adjacent copper'})")
                reasons.append(
                    f"{um:.3f} mm of track has no adjacent poured reference plane"
                    + hint)
      except Exception as e:
        reasons.append(f"reference-plane check failed ({e})")

    # Other nets under the RF trace on the adjacent layer
    copper = list(pcb.board_info.copper_layers or [])
    adj = {}
    for i, layer in enumerate(copper):
        adj[layer] = [copper[j] for j in (i - 1, i + 1) if 0 <= j < len(copper)]
    rf_ids = {rf.net_id}
    gnd_ids = set()
    for n in pcb.nets.values():
        nm = (n.name or '').upper()
        if nm in ('GND', 'GNDA', 'AGND', 'PGND', 'DGND') or nm.endswith('GND'):
            gnd_ids.add(n.net_id)
    from geometry_utils import point_to_segment_distance
    for s in segs:
        layers = adj.get(s.layer) or []
        if not layers:
            continue
        length = math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
        if length < 0.05:
            continue
        n = max(2, int(length / 0.4))
        w = s.width / 2.0
        for k in range(n + 1):
            t = k / n
            x = s.start_x + t * (s.end_x - s.start_x)
            y = s.start_y + t * (s.end_y - s.start_y)
            for other in pcb.segments:
                if other.net_id in rf_ids or other.net_id in gnd_ids:
                    continue
                if other.layer not in layers:
                    continue
                if getattr(other, 'graphic', False):
                    continue
                d = point_to_segment_distance(
                    x, y, other.start_x, other.start_y, other.end_x, other.end_y)
                if d < w + other.width / 2.0 + 0.05:
                    oname = pcb.nets.get(other.net_id)
                    reasons.append(
                        f"foreign net {(oname.name if oname else other.net_id)!r} under the "
                        f"trace on adjacent {other.layer}")
                    break
            else:
                continue
            break
        else:
            continue
        break

    return reasons


def grade_rf_board(pcb, census: RfCensus,
                   geom_by_class: Dict[str, Dict[str, LayerGeometry]]) -> List[dict]:
    """[{net, class, reasons}] for every RF net that fails."""
    out = []
    for rf in census.nets:
        reasons = grade_rf_net(pcb, rf, geom_by_class.get(rf.class_name) or {})
        if reasons:
            out.append({'net': rf.name, 'class': rf.class_name, 'reasons': reasons})
    return out


def stamp_rf_ground_pads_solid(content: str, pcb, census: RfCensus) -> str:
    """Prefer solid pour ties on RF parts that have no ``zone_connect`` yet.

    Inserts a footprint-level ``(zone_connect 2)`` only when the footprint
    block has none. Never rewrites an existing ``(zone_connect N)`` — a pad
    or footprint that deliberately uses ``(zone_connect 0)`` (no zone join)
    must stay that way.
    """
    rf_ids = {n.net_id for n in census.nets}
    refs = set()
    for fp in pcb.footprints.values():
        if any(p.net_id in rf_ids for p in fp.pads):
            refs.add(fp.reference)
        name = (fp.footprint_name or '') + ' ' + (fp.reference or '')
        if 'shield' in name.lower() or 'SHIELD' in (fp.footprint_name or ''):
            refs.add(fp.reference)
    if not refs:
        return content

    def _footprint_blocks(text: str) -> List[str]:
        blocks = []
        i, n = 0, len(text)
        key = '(footprint '
        while True:
            j = text.find(key, i)
            if j < 0:
                break
            depth, k = 0, j
            while k < n:
                ch = text[k]
                if ch == '(':
                    depth += 1
                elif ch == ')':
                    depth -= 1
                    if depth == 0:
                        blocks.append(text[j:k + 1])
                        i = k + 1
                        break
                k += 1
            else:
                break
        return blocks

    out = content
    for block in _footprint_blocks(content):
        keep = False
        for ref in refs:
            if f'(property "Reference" "{ref}"' in block or f'(fp_text reference "{ref}"' in block:
                keep = True
                break
        if not keep:
            continue
        # Leave deliberate zone_connect alone (pad or footprint level).
        if '(zone_connect ' in block:
            continue
        new_block = re.sub(
            r'(\(attr [^\)]+\))',
            r'\1\n\t\t(zone_connect 2)',
            block, count=1)
        if new_block != block:
            out = out.replace(block, new_block, 1)
    return out
