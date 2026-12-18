"""RF laminate presets used for RF width, gap and wavelength.

Selecting a material overlays that laminate's Dk and dissipation factor on
the board's core/prepreg stackup layers for RF geometry only. Copper
thicknesses and dielectric heights stay as the board declared. ``board``
keeps the stackup as written. The board file is not rewritten.
"""
from __future__ import annotations

import copy
import re
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class RfLaminate:
    """One selectable RF PCB material."""
    key: str
    name: str
    epsilon_r: float
    loss_tangent: float
    dk_note: str
    aliases: Tuple[str, ...] = ()


# ``board``: no overlay. The rest are typical published values used for
# impedance (design Dk when the vendor publishes one separately from a
# process Dk). They are not a substitute for the fab's own coupon.
BOARD = RfLaminate(
    key='board',
    name='Board stackup',
    epsilon_r=0.0,
    loss_tangent=0.0,
    dk_note='use epsilon_r and loss_tangent from the .kicad_pcb stackup',
    aliases=('stackup', 'from-board', 'pcb'),
)

# KiCad's default FR-4 stackup; IPC-typical around 1 GHz.
FR4 = RfLaminate(
    key='fr4',
    name='FR-4',
    epsilon_r=4.5,
    loss_tangent=0.020,
    dk_note='typical FR-4, ~1 GHz (KiCad default stackup)',
    aliases=('fr-4', 'standard fr4', 'standard-fr4', 'standard_fr4'),
)

# Rogers RO4350B: process Dk 3.48 / Df 0.0037 at 10 GHz (datasheet).
RO4350B = RfLaminate(
    key='ro4350b',
    name='Rogers RO4350B',
    epsilon_r=3.48,
    loss_tangent=0.0037,
    dk_note='process Dk @ 10 GHz',
    aliases=('rogers 4350b', 'rogers ro4350b', '4350b', 'ro4350'),
)

# Taconic TLX family; TLX-8 is the common RF grade.
TLX = RfLaminate(
    key='tlx',
    name='Taconic TLX',
    epsilon_r=2.55,
    loss_tangent=0.0019,
    dk_note='TLX-8 @ 10 GHz',
    aliases=('taconic tlx', 'taconic-tlx', 'tlx-8', 'tlx8'),
)

# Isola FR408HR @ 1 GHz.
FR408HR = RfLaminate(
    key='fr408hr',
    name='Isola FR408HR',
    epsilon_r=3.68,
    loss_tangent=0.0092,
    dk_note='Isola FR408HR @ 1 GHz',
    aliases=('isola fr408hr', 'isola-fr408hr', 'fr-408hr', 'fr408'),
)

# Rogers RT/duroid 5880 @ 10 GHz.
RT5880 = RfLaminate(
    key='rt5880',
    name='RT/duroid 5880',
    epsilon_r=2.20,
    loss_tangent=0.0009,
    dk_note='Rogers RT/duroid 5880 @ 10 GHz',
    aliases=('rt/duroid 5880', 'rt duroid 5880', 'rtduroid5880',
             'duroid 5880', 'duroid5880', '5880'),
)

# Rogers RO3003 @ 10 GHz.
RO3003 = RfLaminate(
    key='ro3003',
    name='Rogers RO3003',
    epsilon_r=3.00,
    loss_tangent=0.0010,
    dk_note='Rogers RO3003 @ 10 GHz',
    aliases=('rogers ro3003', 'rogers 3003', '3003'),
)

# Rogers RO4003C (sold as RO4003): process Dk 3.38 / Df 0.0027 at 10 GHz.
RO4003 = RfLaminate(
    key='ro4003',
    name='Rogers RO4003C',
    epsilon_r=3.38,
    loss_tangent=0.0027,
    dk_note='process Dk @ 10 GHz',
    aliases=('rogers ro4003', 'rogers 4003', 'ro4003c', '4003c', '4003'),
)

# Aluminum nitride ceramic PCB, typical published Dk.
ALN = RfLaminate(
    key='aln',
    name='Aluminum Nitride',
    epsilon_r=8.8,
    loss_tangent=0.0005,
    dk_note='typical AlN ceramic PCB',
    aliases=('aluminum nitride', 'aluminium nitride',
             'aluminum nitride pcb', 'aln pcb'),
)

LAMINATES: Tuple[RfLaminate, ...] = (
    BOARD, FR4, RO4350B, TLX, FR408HR, RT5880, RO3003, RO4003, ALN,
)
MATERIAL_KEYS: Tuple[str, ...] = tuple(m.key for m in LAMINATES)
SELECTABLE_KEYS: Tuple[str, ...] = tuple(
    m.key for m in LAMINATES if m.key != BOARD.key)

DEFAULT_MATERIAL = BOARD.key

_DIELECTRIC_TYPES = frozenset({'core', 'prepreg', 'dielectric'})


def _norm(s: str) -> str:
    t = str(s).strip().lower()
    t = t.replace('\u00ae', '')  # registered-mark in RT/duroid
    t = re.sub(r'[^a-z0-9]+', ' ', t)
    return ' '.join(t.split())


def _alias_map():
    out = {}
    for m in LAMINATES:
        keys = (m.key, m.name) + m.aliases
        for a in keys:
            out[_norm(a)] = m
            out[_norm(a).replace(' ', '')] = m
            out[_norm(a).replace(' ', '-')] = m
            out[_norm(a).replace(' ', '_')] = m
    return out


_ALIASES = _alias_map()


def lookup(name: Optional[str]) -> Optional[RfLaminate]:
    """Resolve a material name, key or alias. Empty/None is ``board``."""
    if name is None:
        return BOARD
    raw = str(name).strip()
    if not raw:
        return BOARD
    n = _norm(raw)
    if n in _ALIASES:
        return _ALIASES[n]
    compact = n.replace(' ', '')
    if compact in _ALIASES:
        return _ALIASES[compact]
    return None


def require(name: Optional[str]) -> RfLaminate:
    """lookup, or ValueError listing known keys."""
    m = lookup(name)
    if m is None:
        known = ', '.join(MATERIAL_KEYS)
        raise ValueError(
            f"unknown RF material {name!r}; known keys: {known}")
    return m


def known_names() -> str:
    return ', '.join(MATERIAL_KEYS)


def describe(m: RfLaminate) -> str:
    if m.key == BOARD.key:
        return f"{m.name} ({m.dk_note})"
    return (f"{m.name}  Dk={m.epsilon_r:g}  Df={m.loss_tangent:g}  "
            f"({m.dk_note})")


def is_laminate_dielectric(layer) -> bool:
    """True for core/prepreg (not copper, mask or silk)."""
    t = (getattr(layer, 'layer_type', None) or '').lower()
    if t in _DIELECTRIC_TYPES:
        return True
    n = (getattr(layer, 'name', None) or '').lower()
    return n.startswith('dielectric')


def stackup_material_conflict(pcb, name: Optional[str]) -> Optional[str]:
    """Return a conflict message when ``name`` disagrees with the board stackup.

    ``board`` / empty never conflicts. A stackup with no dielectric material
    name and no usable epsilon_r also never conflicts (the overlay is the
    only source). Otherwise a named laminate that resolves to a different
    key, or an epsilon_r more than 10% off the preset Dk, is a conflict.
    """
    spec = require(name)
    if spec.key == BOARD.key:
        return None
    declared = []
    for ly in list(getattr(getattr(pcb, 'board_info', None), 'stackup', None) or []):
        if not is_laminate_dielectric(ly):
            continue
        mat = (getattr(ly, 'material', None) or '').strip()
        er = getattr(ly, 'epsilon_r', None)
        try:
            er_f = float(er) if er not in (None, '') else None
        except (TypeError, ValueError):
            er_f = None
        if mat or (er_f and er_f > 0):
            declared.append((mat, er_f))
    if not declared:
        return None
    for mat, er in declared:
        other = lookup(mat) if mat else None
        if other is not None and other.key not in (BOARD.key, spec.key):
            return (
                f"stackup declares {mat!r} ({other.key}) but material "
                f"overlay is {spec.key}; widths would use Dk={spec.epsilon_r:g} "
                f"instead of the board's laminate")
        if er and spec.epsilon_r > 0 and abs(er - spec.epsilon_r) / spec.epsilon_r > 0.10:
            if other is None or other.key != spec.key:
                label = mat or 'dielectric'
                return (
                    f"stackup {label} epsilon_r={er:g} differs from material "
                    f"{spec.key} Dk={spec.epsilon_r:g} by more than 10%")
    return None


def apply_material(pcb, name: Optional[str]):
    """Copy of ``pcb`` whose laminate layers carry this material's Dk/Df.

    ``board`` / empty returns ``pcb`` unchanged. Copper thickness and
    dielectric height are not changed. Raises ValueError if ``name`` is
    unknown. Callers that overlay a preset should check
    ``stackup_material_conflict`` first when the board already declares a
    laminate.
    """
    spec = require(name)
    if spec.key == BOARD.key:
        return pcb
    pcb2 = copy.copy(pcb)
    info = copy.copy(pcb.board_info)
    layers = []
    for ly in list(pcb.board_info.stackup or []):
        ly2 = copy.copy(ly)
        if is_laminate_dielectric(ly2):
            ly2.epsilon_r = spec.epsilon_r
            ly2.loss_tangent = spec.loss_tangent
            ly2.material = spec.name
        layers.append(ly2)
    info.stackup = layers
    pcb2.board_info = info
    return pcb2
