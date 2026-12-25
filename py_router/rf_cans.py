"""Suggest design-brief ``cans[]`` rows and autoplace RF-net members in cans.

A shield can is a footprint whose name looks like an RF shield, or whose
pads form a one-net fence around an open interior (#1722). Parts that carry
RF-stage pads (``RF_*``, ``RF1``/``RF2``/``RFC``, ``PA_UHF_*`` / ``PA_VHF_*``
path nets, and similar) belong **in** the can; every other part stays
**out** (the compiled keep-out refuses them). Passives already standing
inside the zone that do not carry an RF-stage net may be listed as
``either``. A can whose zone holds an RF IC but no ``RF_*`` pads still
claims that IC and its matching chain (PA / switch front-ends).

``interior_height_mm`` and ``source`` are required by the design brief --
they are never guessed here. Writing the rows into the board's
``.design-brief.json`` is what ``place_simple`` / ``check_floorplan
--emit-intent`` already consume; ``seat_rf_cans`` also packs RF-stage
members into each can's zone (IC-first; wrong-can and off-seed ICs move).
Can membership prefers electrical front-end role (``PA_UHF`` / ``PA_VHF`` /
strict ``RF_*`` / switch / filter) over current pose, so a scrambled board
still maps UHF PA→SH2, VHF PA→SH4, RFIC/att→SH3, switch/filter→SH1.
"""
from __future__ import annotations

import json
import math
import os
import re
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Set, Tuple, Union

ProgressCallback = Union[
    Callable[[str, Optional[int]], None],
    Callable[[str, str, int, int, str, str], None],
]

from rf_nets import DEFAULT_NET_PATTERN, is_rf_net_name

#: Footprint / value substrings that name an RF shield can (case-folded).
_SHIELD_HINTS = (
    'shield', 'rf_shielding', 'rf-shield', 'bmi-s', 'shc-', 'canshield',
    'shieldcan', 'emi_shield', 'emi-shield',
)
_FRAME_BAND_FRAC = 0.18
_DEFAULT_WALL_MM = 1.0
_GRID_CLEARANCE_MM = 0.4
_PACK_STEP_MM = 0.25
#: Cap grid density so a large can (e.g. 36 mm) cannot explode into ~20k sites.
_PACK_MAX_AXIS = 24
_INDUCTOR_ORTHO_TOL_DEG = 20.0
_INDUCTOR_SPREAD_DEG = (0.0, 45.0, 90.0)
_INDUCTOR_SPREAD_TOL_DEG = 18.0
_POSE_EPS = 1e-4
#: Can-span fraction: an IC farther than this from its matched IC-first seed
#: reseats (greedy seed→IC). ~12% of the shorter zone edge.
_IC_SEED_TOL_FRAC = 0.12
#: Power / control nets that must not join RF-stage membership chains.
_POWER_OR_CTRL_NET_RE = re.compile(
    r'(?i)^(\+?\d|GND|AGND|DGND|PGND|VCC|VDD|VEE|VSS|VBAT|VBUS|'
    r'PA_EN|PA_TEMP|ATT_(CLK|DATA|LE)|.*IRQ.*|.*RESET.*|'
    r'SPI_|I2S_|NSS|PTT|DIO\d|TCXO|BAND_SEL|TR_SW|.*_EN\d*)')
#: RF path nets beyond strict ``RF_*`` (can membership / packing only).
_RF_STAGE_EXTRA_RE = re.compile(
    r'(?i)^(RF\d+|RFC|RF[-_]?antenna.*|'
    r'PA_(UHF|VHF)_(IN|OUT)|'
    r'UHF|VHF|VHF\{slash\}UHF-OUT|VHF/UHF-OUT)$')
#: Antenna / antenna-port nets (coupler ↔ edge connector). Leading ``/``
#: optional: ``RF_antenna``, ``/RF_antenna``, ``RF-antenna``.
_ANTENNA_NET_RE = re.compile(r'(?i)^RF[-_]?antenna')
#: KiCad export-netlist class tokens that mark RF-stage copper (membership).
#: Routing still requires ``RF_<freq>``; these classes only expand can census.
_RF_STAGE_CLASS_RE = re.compile(r'(?i)^(RF_.+|PA_MATCH)$')
#: Edge connectors / mounting — never force into a can when outside every zone.
_OUTSIDE_SKIP_REF_RE = re.compile(r'^(J|MH|H|TP)\d', re.I)


def _net_token(name: Optional[str]) -> str:
    """Strip a leading KiCad ``/`` from a net name."""
    if not name:
        return ''
    n = str(name).strip()
    return n[1:] if n.startswith('/') else n


def is_antenna_net_name(name: Optional[str]) -> bool:
    """True for ``RF_antenna`` / ``/RF_antenna`` / ``RF-antenna`` path nets."""
    return bool(_ANTENNA_NET_RE.match(_net_token(name)))


def _antenna_port_point(pcb) -> Optional[Tuple[float, float]]:
    """Board position of an edge connector on an antenna net, if any.

    Prefers ``J*`` footprints that share ``RF_antenna`` (or hyphenated /
    slash-prefixed spellings) with another part — typically the SMA/antenna
    port the directional coupler must sit near.
    """
    ant_nets: Set[str] = set()
    for fp in (pcb.footprints or {}).values():
        for p in fp.pads or ():
            if is_antenna_net_name(getattr(p, 'net_name', None)):
                ant_nets.add(getattr(p, 'net_name') or '')
    if not ant_nets:
        return None
    ports: List[Tuple[str, object]] = []
    for ref, fp in (pcb.footprints or {}).items():
        if not _OUTSIDE_SKIP_REF_RE.match(_unqualified_ref(ref) or ref):
            continue
        if not re.match(r'^J\d', _unqualified_ref(ref) or ref, re.I):
            continue
        if any((getattr(p, 'net_name', None) or '') in ant_nets
               for p in fp.pads or ()):
            ports.append((ref, fp))
    if not ports:
        return None
    ports.sort(key=lambda t: t[0])
    fp = ports[0][1]
    return (float(fp.x), float(fp.y))


def _shares_antenna_net(pcb, ref: str) -> bool:
    fp = pcb.footprints.get(ref)
    if fp is None:
        return False
    return any(is_antenna_net_name(getattr(p, 'net_name', None))
               for p in fp.pads or ())


def _zone_point_toward(
    zone: Tuple[float, float, float, float],
    target: Tuple[float, float],
    wall_gap: float = _DEFAULT_WALL_MM,
) -> Tuple[float, float]:
    """Usable-zone point on the side facing ``target`` (antenna port bias)."""
    ux0, uy0, ux1, uy1 = _usable_zone(zone, wall_gap)
    cx, cy = 0.5 * (ux0 + ux1), 0.5 * (uy0 + uy1)
    tx, ty = target
    inset_x = 0.22 * max(0.5, ux1 - ux0)
    inset_y = 0.22 * max(0.5, uy1 - uy0)
    if abs(tx - cx) >= abs(ty - cy):
        x = (ux1 - inset_x) if tx >= cx else (ux0 + inset_x)
        y = cy
    else:
        x = cx
        y = (uy1 - inset_y) if ty >= cy else (uy0 + inset_y)
    return (x, y)


@dataclass
class ShieldCan:
    ref: str
    zone: Tuple[float, float, float, float]  # xmin, ymin, xmax, ymax
    side: str  # 'F' or 'B'
    name: str
    how: str  # 'name' | 'fence'


@dataclass
class CanSuggestion:
    cans: List[dict] = field(default_factory=list)
    rf_refs: List[str] = field(default_factory=list)
    outside_refs: List[str] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)


def _fp_side(fp) -> str:
    layer = (getattr(fp, 'layer', None) or 'F.Cu').upper()
    return 'B' if layer.startswith('B') else 'F'


def is_locked(fp) -> bool:
    """True when the user pinned this footprint (KiCad ``locked``)."""
    return bool(getattr(fp, 'locked', False))


def _name_blob(fp) -> str:
    bits = [
        getattr(fp, 'footprint_name', None) or '',
        getattr(fp, 'value', None) or '',
        getattr(fp, 'reference', None) or '',
    ]
    return ' '.join(bits).lower()


def _is_fence_pads(pads) -> bool:
    """True when pads are a one-net ring with an open interior (#1722)."""
    copper = [p for p in (pads or ())
              if (getattr(p, 'drill', 0) or 0) > 0
              or (getattr(p, 'pad_type', '') or '') != 'np_thru_hole']
    nets = {p.net_id for p in copper if getattr(p, 'net_id', 0)}
    if len(copper) < 4 or len(nets) != 1 or not min(nets) > 0:
        return False
    xs = [p.local_x for p in copper]
    ys = [p.local_y for p in copper]
    x0, x1 = min(xs), max(xs)
    y0, y1 = min(ys), max(ys)
    inset = _FRAME_BAND_FRAC * min(x1 - x0, y1 - y0)
    if inset <= 0:
        return False
    ix0, iy0, ix1, iy1 = x0 + inset, y0 + inset, x1 - inset, y1 - inset
    if any(ix0 < p.local_x < ix1 and iy0 < p.local_y < iy1 for p in copper):
        return False
    mid_y = [p for p in copper if iy0 < p.local_y < iy1]
    mid_x = [p for p in copper if ix0 < p.local_x < ix1]
    return (any(p.local_x <= ix0 for p in mid_y)
            and any(p.local_x >= ix1 for p in mid_y)
            and any(p.local_y <= iy0 for p in mid_x)
            and any(p.local_y >= iy1 for p in mid_x))


def is_shield_can_footprint(fp) -> Optional[str]:
    """Return ``'name'`` / ``'fence'`` when this footprint is a shield can."""
    blob = _name_blob(fp)
    if any(h in blob for h in _SHIELD_HINTS):
        return 'name'
    if _is_fence_pads(getattr(fp, 'pads', None) or ()):
        return 'fence'
    return None


def _zone_from_pads(fp) -> Optional[Tuple[float, float, float, float]]:
    pads = getattr(fp, 'pads', None) or ()
    if len(pads) < 2:
        return None
    xs = [p.global_x for p in pads]
    ys = [p.global_y for p in pads]
    x0, x1 = min(xs), max(xs)
    y0, y1 = min(ys), max(ys)
    # Interior: inset by ~half a pad pitch band so the zone is under the lid,
    # not on the wall pads.
    inset = max(0.3, 0.5 * _FRAME_BAND_FRAC * min(x1 - x0, y1 - y0))
    if (x1 - x0) < 2 * inset + 1.0 or (y1 - y0) < 2 * inset + 1.0:
        inset = 0.2
    return (x0 + inset, y0 + inset, x1 - inset, y1 - inset)


def _zone_from_courtyard_ring(fp) -> Optional[Tuple[float, float, float, float]]:
    """Prefer an open courtyard ring (outer + inner) as KiCad RF_Shielding does."""
    # Footprint graphics are not always exposed as courtyards on PCBData; the
    # pad-ring zone is the reliable fallback. When body geometry is available
    # through placement, callers may replace the zone.
    return None


def can_zone(fp) -> Optional[Tuple[float, float, float, float]]:
    return _zone_from_courtyard_ring(fp) or _zone_from_pads(fp)


def find_shield_cans(pcb) -> List[ShieldCan]:
    """Every shield-can footprint on the board with a readable interior zone."""
    out: List[ShieldCan] = []
    for ref, fp in sorted((pcb.footprints or {}).items()):
        how = is_shield_can_footprint(fp)
        if not how:
            continue
        zone = can_zone(fp)
        if not zone:
            continue
        x0, y0, x1, y1 = zone
        if x1 - x0 < 1.0 or y1 - y0 < 1.0:
            continue
        name = re.sub(r'[^A-Za-z0-9_]+', '', ref) or 'RF'
        out.append(ShieldCan(
            ref=ref, zone=(x0, y0, x1, y1), side=_fp_side(fp),
            name=name, how=how))
    return out


def rf_component_refs(pcb, net_pattern: str = DEFAULT_NET_PATTERN) -> Set[str]:
    """Footprint refs that have at least one pad on a strict ``RF_*`` net."""
    refs: Set[str] = set()
    for fp in (pcb.footprints or {}).values():
        for p in fp.pads or ():
            if is_rf_net_name(getattr(p, 'net_name', None), net_pattern):
                refs.add(fp.reference)
                break
    return refs


def is_rf_stage_net_name(name: Optional[str],
                         pattern: str = DEFAULT_NET_PATTERN) -> bool:
    """True for RF path nets used in can membership (broader than routing).

    Includes strict ``RF_*`` (routing contract) plus common front-end path
    names that never get an ``RF_<freq>`` class: ``RF1``/``RF2``/``RFC``,
    ``PA_UHF_IN`` / ``PA_VHF_OUT``, antenna / band path nets. Control and
    power nets stay out.
    """
    if not name:
        return False
    if is_rf_net_name(name, pattern):
        return True
    n = name[1:] if name.startswith('/') else name
    if _POWER_OR_CTRL_NET_RE.match(n):
        return False
    return bool(_RF_STAGE_EXTRA_RE.match(n))


def is_rf_stage_net_class(class_field: Optional[str]) -> bool:
    """True when a KiCad export-netlist ``(class ...)`` marks RF-stage copper.

    Tokens are comma-separated (``RF_50,RF_435M``). Any ``RF_*`` or
    ``PA_MATCH`` token qualifies. Used only for can membership, not routing.
    """
    if not class_field:
        return False
    for tok in str(class_field).split(','):
        t = tok.strip()
        if t and _RF_STAGE_CLASS_RE.match(t):
            return True
    return False


def find_export_netlist(pcb_path: Optional[str],
                        *, fallback_path: Optional[str] = None
                        ) -> Optional[str]:
    """Sibling KiCad export netlist (``board.net``) when present.

    ``fallback_path`` is tried when ``pcb_path`` has no sibling (GUI autoplace
    stages a temp ``.kicad_pcb`` whose ``.net`` stays next to the real board).
    """
    for path in (pcb_path, fallback_path):
        if not path:
            continue
        base, _ = os.path.splitext(os.path.abspath(path))
        cand = base + '.net'
        if os.path.isfile(cand):
            return cand
    return None


def parse_export_netlist(path: str) -> Dict[str, dict]:
    """Parse a KiCad Eeschema export ``.net`` into ``{net_name: {class, refs}}``.

    Handles the multiline ``(nets (net (code) (name) (class) (node (ref))...))``
    form from KiCad 6+. Returns ``{}`` when the file has no nets section.
    """
    if not path or not os.path.isfile(path):
        return {}
    with open(path, encoding='utf-8') as fh:
        text = fh.read()
    m = re.search(r'\(nets\b', text)
    if not m:
        return {}
    # KiCad writes multiline ``(net`` blocks; tolerate tabs or spaces.
    blocks = re.split(r'\(\s*net\b', text[m.start():])
    out: Dict[str, dict] = {}
    for block in blocks[1:]:
        # Skip the ``(nets`` opener fragment if present.
        if block.lstrip().startswith('s'):
            continue
        name_m = re.search(r'\(name\s+"([^"]*)"\)', block)
        if not name_m:
            name_m = re.search(r'\(name\s+([^\s)"]+)\)', block)
        if not name_m:
            continue
        class_m = re.search(r'\(class\s+"([^"]*)"\)', block)
        refs = set(re.findall(r'\(ref\s+"([^"]+)"\)', block))
        out[name_m.group(1)] = {
            'class': class_m.group(1) if class_m else '',
            'refs': refs,
        }
    return out


def parse_export_netlist_sheetpaths(path: str) -> Dict[str, str]:
    """Map each ``(comp (ref …) (sheetpath (names \"…\")))`` to its sheet path.

    Hierarchical schematic pages land in the KiCad export ``.net`` as
    sheetpaths (for example ``/RF power amp VHF/``). Returns ``{}`` when the
    file is missing or has no components. Root-sheet comps use ``/`` or ``\"\"``.
    """
    if not path or not os.path.isfile(path):
        return {}
    with open(path, encoding='utf-8') as fh:
        text = fh.read()
    out: Dict[str, str] = {}
    for block in re.split(r'\(\s*comp\b', text)[1:]:
        ref_m = re.search(r'\(ref\s+"([^"]+)"\)', block)
        if not ref_m:
            continue
        sheet_m = re.search(
            r'\(sheetpath\s+\(names\s+"([^"]*)"\)', block)
        out[ref_m.group(1)] = sheet_m.group(1) if sheet_m else ''
    return out


def sheet_can_membership_enabled(
        pcb_path: Optional[str],
        requested: Optional[bool] = None) -> bool:
    """Whether schematic sheetpaths may drive shield-can membership.

    An explicit ``requested`` (CLI ``--sheet-cans`` / RF-tab checkbox) wins
    when not None. Otherwise ``sheet_can_membership`` in ``rf_rules.toml``
    decides; absent file/key is off.
    """
    if requested is not None:
        return bool(requested)
    from rf_nets import load_rf_rules_file, rf_rules_path
    path = rf_rules_path(pcb_path)
    if not path:
        return False
    _classes, settings = load_rf_rules_file(path)
    return bool(settings.get('sheet_can_membership', False))


def _sheet_member_eligible(ref: str, can_refs: Set[str]) -> bool:
    """True when a footprint may join a can via sheetpath membership."""
    if ref in can_refs:
        return False
    ur = _unqualified_ref(ref) or ref
    if _OUTSIDE_SKIP_REF_RE.match(ur):
        return False
    if re.match(r'^(FID|G)\d', ur, re.I):
        return False
    return True


def _apply_sheet_can_membership(
    pcb,
    cans: List[ShieldCan],
    assignment: Dict[str, List[str]],
    claimed: Set[str],
    can_refs: Set[str],
    sheetpaths: Dict[str, str],
    stage_refs: Set[str],
) -> List[str]:
    """Move / add parts onto the unique shield can that shares their sheet.

    Only sheets that carry exactly one detected can footprint are used
    (ambiguous multi-can sheets are left to electrical clustering). Returns
    note strings for the suggestion.
    """
    notes: List[str] = []
    if not sheetpaths or not cans:
        return notes
    sheet_to_cans: Dict[str, List[str]] = {}
    for ref, sheet in sheetpaths.items():
        if ref in can_refs:
            sheet_to_cans.setdefault(sheet or '', []).append(ref)
    # Only unique can-per-sheet mappings.
    sheet_owner: Dict[str, str] = {}
    for sheet, refs in sheet_to_cans.items():
        uniq = sorted({r for r in refs if r in can_refs})
        if len(uniq) == 1:
            sheet_owner[sheet] = uniq[0]
        elif len(uniq) > 1:
            notes.append(
                f"Sheet {sheet!r}: {len(uniq)} shield cans "
                f"({', '.join(uniq)}); sheet membership skipped for that page")

    if not sheet_owner:
        return notes

    added = 0
    moved = 0
    for ref, sheet in sheetpaths.items():
        owner = sheet_owner.get(sheet or '')
        if owner is None:
            continue
        if ref not in (pcb.footprints or {}):
            continue
        if not _sheet_member_eligible(ref, can_refs):
            continue
        # Drop from any other can's list.
        for other, lst in assignment.items():
            if other == owner:
                continue
            if ref in lst:
                lst.remove(ref)
                moved += 1
        if ref not in assignment[owner]:
            assignment[owner].append(ref)
            added += 1
        claimed.add(ref)
        stage_refs.add(ref)

    if added or moved:
        pages = ', '.join(
            f"{s or '/'}->{c}" for s, c in sorted(sheet_owner.items()))
        notes.append(
            f"Sheet-path can membership: {added} part(s) added, "
            f"{moved} reassigned ({pages})")
    return notes


def netlist_rf_stage_refs(netlist: Dict[str, dict],
                          pattern: str = DEFAULT_NET_PATTERN) -> Set[str]:
    """Refs on nets that are RF-stage by name or by export-netlist class."""
    refs: Set[str] = set()
    for name, row in (netlist or {}).items():
        cls = row.get('class') or ''
        if is_rf_stage_net_name(name, pattern) or is_rf_stage_net_class(cls):
            refs |= set(row.get('refs') or ())
    return refs


def netlist_rf_stage_net_names(netlist: Dict[str, dict],
                               pattern: str = DEFAULT_NET_PATTERN) -> Set[str]:
    """Net names that qualify as RF-stage via name or export class."""
    names: Set[str] = set()
    for name, row in (netlist or {}).items():
        cls = row.get('class') or ''
        if is_rf_stage_net_name(name, pattern) or is_rf_stage_net_class(cls):
            names.add(name)
    return names


def rf_stage_component_refs(
    pcb,
    net_pattern: str = DEFAULT_NET_PATTERN,
    *,
    netlist: Optional[Dict[str, dict]] = None,
    pcb_path: Optional[str] = None,
    netlist_pcb_path: Optional[str] = None,
) -> Set[str]:
    """RF-stage refs for can membership: board pads ∪ export-netlist classes.

    Board pads use ``is_rf_stage_net_name``. When a sibling ``.net`` (or an
    explicit ``netlist`` dict) is available, every ref on an RF-class net
    (``RF_50``, ``RF_435M``, ``PA_MATCH``, ...) is included even when the
    net name is a local ``Net-(...)`` matching stub. ``netlist_pcb_path`` is
    the board whose ``.net`` sibling to prefer when ``pcb_path`` is a staged
    temp copy.
    """
    refs: Set[str] = set()
    for fp in (pcb.footprints or {}).values():
        for p in fp.pads or ():
            if is_rf_stage_net_name(getattr(p, 'net_name', None), net_pattern):
                refs.add(fp.reference)
                break
    doc = netlist
    if doc is None:
        path = pcb_path or getattr(pcb, 'source_path', None)
        npath = find_export_netlist(path, fallback_path=netlist_pcb_path)
        if npath:
            doc = parse_export_netlist(npath)
    if doc:
        board_refs = set(pcb.footprints or {})
        refs |= (netlist_rf_stage_refs(doc, net_pattern) & board_refs)
    return refs


def _is_power_or_ctrl_net(name: Optional[str]) -> bool:
    if not name:
        return True
    n = name[1:] if name.startswith('/') else name
    if n.upper() in ('GND', 'AGND', 'DGND', 'PGND'):
        return True
    return bool(_POWER_OR_CTRL_NET_RE.match(n))


def _point_in_zone(x: float, y: float,
                   zone: Tuple[float, float, float, float]) -> bool:
    x0, y0, x1, y1 = zone
    return x0 <= x <= x1 and y0 <= y <= y1


def _fp_in_zone(fp, zone) -> bool:
    return _point_in_zone(fp.x, fp.y, zone)


def _can_centre(can: ShieldCan) -> Tuple[float, float]:
    return (0.5 * (can.zone[0] + can.zone[2]),
            0.5 * (can.zone[1] + can.zone[3]))


def _fp_net_ids(fp, *, skip_power: bool = True) -> Set[int]:
    out: Set[int] = set()
    for p in fp.pads or ():
        nid = getattr(p, 'net_id', 0) or 0
        if nid <= 0:
            continue
        if skip_power and _is_power_or_ctrl_net(getattr(p, 'net_name', None)):
            continue
        out.add(nid)
    return out


def _expand_matching_ics(
    pcb, stage_refs: Set[str], can_refs: Set[str],
) -> Set[str]:
    """Add ICs that share a non-power net with staged matching passives.

    PA amps often expose only ``Net-(U1-…)`` pads; the stage census sees the
    ``PA_*`` stub first. Pulling the amp into ``stage_refs`` before clustering
    keeps C1 with U1 instead of attaching C1 to a nearby RFIC by geometry.
    """
    expanded = set(stage_refs)
    stage_nets: Set[int] = set()
    for ref in stage_refs:
        fp = pcb.footprints.get(ref)
        if fp is not None:
            stage_nets |= _fp_net_ids(fp)
    if not stage_nets:
        return expanded
    for ref, fp in (pcb.footprints or {}).items():
        if ref in expanded or ref in can_refs:
            continue
        if is_locked(fp) or not is_ic_footprint(fp, ref):
            continue
        if _fp_net_ids(fp) & stage_nets:
            expanded.add(ref)
    return expanded


def _claim_front_end_ics(
    pcb,
    cans: Sequence[ShieldCan],
    assignment: Dict[str, List[str]],
    claimed: Set[str],
    can_refs: Set[str],
) -> None:
    """Fill cans that have stage passives but no IC yet with a front-end IC.

    Prefer an in-zone IC that shares a non-power net with an assigned member.
    If none share (PA matching often uses a series of local nets between the
    ``PA_*`` stub and the amp), claim the largest unlocked ``U*`` IC already
    inside the zone. Enable FETs (``Q*``) are not ICs here.
    """
    for c in cans:
        members = list(assignment[c.ref])
        has_ic = any(
            is_ic_footprint(pcb.footprints.get(r) or object(), r)
            for r in members)
        if has_ic or not members:
            continue
        member_nets: Set[int] = set()
        for ref in members:
            fp = pcb.footprints.get(ref)
            if fp is not None:
                member_nets |= _fp_net_ids(fp)
        shared: List[Tuple[str, object]] = []
        zone_ics: List[Tuple[str, object]] = []
        for ref, fp in (pcb.footprints or {}).items():
            if ref in can_refs or ref in claimed:
                continue
            if _fp_side(fp) != c.side or not _fp_in_zone(fp, c.zone):
                continue
            if is_locked(fp) or not is_ic_footprint(fp, ref):
                continue
            zone_ics.append((ref, fp))
            if member_nets and (_fp_net_ids(fp) & member_nets):
                shared.append((ref, fp))
        candidates = shared or zone_ics
        if not candidates:
            continue
        candidates.sort(key=lambda t: (
            -len([p for p in (t[1].pads or ()) if getattr(p, 'net_id', 0)]),
            t[0]))
        ref, _fp = candidates[0]
        if ref not in claimed:
            assignment[c.ref].append(ref)
            claimed.add(ref)


def _front_end_keys(fp, ref: str) -> Set[str]:
    """Family tags so PA / RFIC / switch ICs do not merge across stages.

    All strict ``RF_*`` pads share one ``rf`` family (U10/U11/U12). Dual-PA
    mux and RF1/RF2/RFC switches get a unique ``ic:<ref>`` so they never glue
    every front-end into one can. Amps with only local ``Net-(…)`` pads also
    get a unique key; their matching passives attach by BFS.
    """
    has_rf = False
    has_pa_uhf = False
    has_pa_vhf = False
    has_sw = False
    has_ant = False
    for p in getattr(fp, 'pads', None) or ():
        name = (getattr(p, 'net_name', None) or '').strip()
        if not name:
            continue
        tok = _net_token(name)
        # Antenna before RF_*: ``RF_antenna`` matches the RF_* routing
        # pattern but must not glue the coupler into the attenuator/RFIC
        # front-end family.
        if is_antenna_net_name(name) or re.match(
                r'(?i)^(VHF[{]?slash[}]?UHF-OUT|VHF/UHF-OUT)$', tok):
            has_ant = True
        elif is_rf_net_name(name) or re.match(r'(?i)^RF_', tok):
            has_rf = True
        elif re.match(r'(?i)^PA_UHF_', tok):
            has_pa_uhf = True
        elif re.match(r'(?i)^PA_VHF_', tok):
            has_pa_vhf = True
        elif re.match(r'(?i)^(RF\d+|RFC)$', tok):
            has_sw = True
    # Switch / band mux: isolate (do not inherit both PA families).
    if has_sw or (has_pa_uhf and has_pa_vhf):
        return {f'ic:{ref}'}
    keys: Set[str] = set()
    if has_rf:
        keys.add('rf')
    if has_pa_uhf:
        keys.add('pa_uhf')
    if has_pa_vhf:
        keys.add('pa_vhf')
    if has_ant:
        keys.add('ant')
    if not keys:
        keys.add(f'ic:{ref}')
    return keys


def _ics_same_front_end(fp_a, ref_a: str, fp_b, ref_b: str) -> bool:
    """True when two ICs share an RF/PA family key."""
    ka = _front_end_keys(fp_a, ref_a)
    kb = _front_end_keys(fp_b, ref_b)
    return bool(ka & kb)


def _stage_clusters(pcb, stage_refs: Set[str]) -> List[List[str]]:
    """IC-rooted RF front-end chains (do not glue every stage into one can).

    ICs merge only when they share an RF/PA family (e.g. U10+U11 on ``RF_*``,
    not U1 ``PA_UHF`` with U2 ``PA_VHF``). Passives BFS out from each IC group
    along shared non-power nets and stop at another IC group.
    """
    refs = sorted(r for r in stage_refs if pcb.footprints.get(r) is not None)
    if not refs:
        return []
    ics = [
        r for r in refs
        if is_ic_footprint(pcb.footprints[r], r)
    ]
    passives = [r for r in refs if r not in ics]

    # Adjacency via shared non-power nets.
    net_to_refs: Dict[int, List[str]] = {}
    for ref in refs:
        for nid in _fp_net_ids(pcb.footprints[ref]):
            net_to_refs.setdefault(nid, []).append(ref)
    adj: Dict[str, Set[str]] = {r: set() for r in refs}
    for group in net_to_refs.values():
        for i, a in enumerate(group):
            for b in group[i + 1:]:
                adj[a].add(b)
                adj[b].add(a)

    # Merge ICs that share a front-end family.
    parent = {r: r for r in ics}

    def _find(a: str) -> str:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def _union(a: str, b: str) -> None:
        ra, rb = _find(a), _find(b)
        if ra != rb:
            parent[rb] = ra

    for a in ics:
        for b in adj.get(a, ()):
            if b not in parent:
                continue
            if _ics_same_front_end(
                    pcb.footprints[a], a, pcb.footprints[b], b):
                _union(a, b)
    # Merge ICs that share a family even without a direct edge (RF_* chain
    # with matching passives between U10/U11/U12).
    for i, a in enumerate(ics):
        for b in ics[i + 1:]:
            if _find(a) == _find(b):
                continue
            if _ics_same_front_end(
                    pcb.footprints[a], a, pcb.footprints[b], b):
                _union(a, b)

    ic_groups: Dict[str, List[str]] = {}
    for r in ics:
        ic_groups.setdefault(_find(r), []).append(r)
    ic_root_of: Dict[str, str] = {}
    for root, members in ic_groups.items():
        for m in members:
            ic_root_of[m] = root

    clusters: Dict[str, List[str]] = {root: list(members)
                                      for root, members in ic_groups.items()}
    claimed_passive: Dict[str, str] = {}

    # BFS from each IC group into passives; stop at foreign ICs.
    for root, members in ic_groups.items():
        queue = list(members)
        seen = set(members)
        while queue:
            cur = queue.pop(0)
            for nxt in adj.get(cur, ()):
                if nxt in seen:
                    continue
                if nxt in ic_root_of:
                    continue  # foreign or own IC already in group
                if nxt in claimed_passive and claimed_passive[nxt] != root:
                    continue
                seen.add(nxt)
                claimed_passive[nxt] = root
                clusters[root].append(nxt)
                queue.append(nxt)

    # Unclaimed passives: attach to nearest IC by geometry, else own cluster.
    leftovers: List[str] = []
    for ref in passives:
        if ref in claimed_passive:
            continue
        fp = pcb.footprints[ref]
        if not ics:
            leftovers.append(ref)
            continue
        best_ic = min(
            ics,
            key=lambda ir: (
                math.hypot(fp.x - pcb.footprints[ir].x,
                           fp.y - pcb.footprints[ir].y),
                ir))
        root = ic_root_of[best_ic]
        claimed_passive[ref] = root
        clusters[root].append(ref)

    out = [sorted(v) for v in clusters.values()]
    if leftovers:
        # Passive-only connected components among leftovers.
        parent_l = {r: r for r in leftovers}

        def _find_l(a: str) -> str:
            while parent_l[a] != a:
                parent_l[a] = parent_l[parent_l[a]]
                a = parent_l[a]
            return a

        for a in leftovers:
            for b in adj.get(a, ()):
                if b in parent_l:
                    parent_l[_find_l(b)] = _find_l(a)
        buckets: Dict[str, List[str]] = {}
        for r in leftovers:
            buckets.setdefault(_find_l(r), []).append(r)
        out.extend(sorted(v) for v in buckets.values())

    def _rank(members: List[str]) -> Tuple[int, int, str]:
        n_ic = sum(
            1 for r in members
            if is_ic_footprint(pcb.footprints.get(r) or object(), r))
        return (-n_ic, -len(members), min(members))

    return sorted(out, key=_rank)


#: Preferred can slot (0-based among same-side cans sorted by ref) per
#: electrical front-end role. With SH1..SH4 this yields the usual map:
#: switches/filter→SH1, UHF PA→SH2, RFIC/att→SH3, VHF PA→SH4 — even when
#: parts are physically piled in the wrong cans.
_ROLE_CAN_SLOT = {
    'switch': 0,
    'filter': 0,
    'pa_uhf': 1,
    'rf': 2,
    'pa_vhf': 3,
}
#: Roles that may share one can (switch + filter under SH1).
_ROLE_SHARE = {
    frozenset({'switch', 'filter'}),
    frozenset({'switch'}),
    frozenset({'filter'}),
}


def _cluster_pad_net_names(pcb, members: Sequence[str]) -> Set[str]:
    names: Set[str] = set()
    for ref in members:
        fp = pcb.footprints.get(ref)
        if fp is None:
            continue
        for p in fp.pads or ():
            n = getattr(p, 'net_name', None)
            if n:
                names.add(n)
    return names


def _cluster_role(pcb, members: Sequence[str]) -> str:
    """Electrical front-end role for a stage cluster (scramble-proof).

    Prefers strict ``RF_*`` (attenuator / RFIC), then single-band ``PA_UHF`` /
    ``PA_VHF`` matching, then switch / filter / antenna-port path nets.
    Geometry is not used.
    """
    names = _cluster_pad_net_names(pcb, members)
    # Strict RF_* excluding antenna-port spellings (those are filter/coupler).
    has_rf = any(
        is_rf_net_name(n) and not is_antenna_net_name(n) for n in names)
    has_pa_uhf = any(re.match(r'(?i)^PA_UHF_', _net_token(n)) for n in names)
    has_pa_vhf = any(re.match(r'(?i)^PA_VHF_', _net_token(n)) for n in names)
    has_sw = any(re.match(r'(?i)^(RF\d+|RFC)$', _net_token(n)) for n in names)
    has_filter = any(
        re.match(r'^FL\d', _unqualified_ref(r) or r, re.I) for r in members)
    has_ant = any(is_antenna_net_name(n) for n in names) or any(
        re.match(r'(?i)^(VHF[{]?slash[}]?UHF-OUT|VHF/UHF-OUT)$', _net_token(n))
        for n in names)
    # Dual-band mux / PA combiner is a switch, not a single-band PA.
    if has_pa_uhf and has_pa_vhf:
        return 'switch'
    # Antenna coupler / LPF before RF_* so RF_antenna does not land in RFIC.
    if (has_filter or has_ant) and not has_sw:
        return 'filter'
    if has_rf:
        return 'rf'
    if has_pa_uhf:
        return 'pa_uhf'
    if has_pa_vhf:
        return 'pa_vhf'
    if has_sw:
        return 'switch'
    return 'other'


def _roles_may_share(a: str, b: str) -> bool:
    return frozenset({a, b}) in _ROLE_SHARE or a == b


def _preferred_can_for_role(
    same_side: Sequence[ShieldCan], role: str,
    *,
    antenna_pt: Optional[Tuple[float, float]] = None,
    can_roles: Optional[Dict[str, Set[str]]] = None,
) -> Optional[ShieldCan]:
    """Can for a front-end role.

    Name slots (SH1..SH4) are the default. Antenna-path ``filter`` clusters
    (coupler on ``RF_antenna`` ↔ J-port) prefer the can nearest that port so
    U3 is not parked in a far can just because the slot table said SH1.
    """
    if role not in _ROLE_CAN_SLOT or not same_side:
        return None
    roles_here = can_roles or {}
    if role == 'filter' and antenna_pt is not None:
        ax, ay = antenna_pt

        def _compatible(c: ShieldCan) -> bool:
            existing = roles_here.get(c.ref) or set()
            if not existing:
                return True
            return all(_roles_may_share(role, e) for e in existing)

        return min(same_side, key=lambda c: (
            0 if _compatible(c) else 1,
            math.hypot(ax - _can_centre(c)[0], ay - _can_centre(c)[1]),
            c.ref))
    ordered = sorted(same_side, key=lambda c: c.ref)
    idx = min(_ROLE_CAN_SLOT[role], len(ordered) - 1)
    return ordered[idx]


def _assign_stage_clusters(
    pcb,
    cans: Sequence[ShieldCan],
    stage_refs: Set[str],
    can_refs: Set[str],
    *,
    assign_unplaced: bool,
) -> Tuple[Dict[str, List[str]], List[str], Set[str]]:
    """Map each RF-stage chain to one can; return assignment, unassigned, claimed.

    Electrical role (PA_UHF / PA_VHF / RF_* / switch / filter) picks the can
    slot among SH1..SH4 before geometry. Scrambled poses therefore cannot
    glue a UHF PA into the RFIC can just because the amp currently sits there.
    """
    assignment: Dict[str, List[str]] = {c.ref: [] for c in cans}
    unassigned: List[str] = []
    claimed: Set[str] = set()
    used_cans: Set[str] = set()
    can_roles: Dict[str, Set[str]] = {c.ref: set() for c in cans}
    clusters = _stage_clusters(pcb, stage_refs)
    antenna_pt = _antenna_port_point(pcb)

    for members in clusters:
        # Skip connector-only clusters that should stay outside.
        if all(_OUTSIDE_SKIP_REF_RE.match(_unqualified_ref(r) or r)
               for r in members):
            unassigned.extend(members)
            continue
        fps = [(r, pcb.footprints[r]) for r in members if pcb.footprints.get(r)]
        if not fps:
            continue
        side = _fp_side(fps[0][1])
        same_side = [c for c in cans if c.side == side] or list(cans)
        role = _cluster_role(pcb, [r for r, _fp in fps])
        preferred = _preferred_can_for_role(
            same_side, role, antenna_pt=antenna_pt, can_roles=can_roles)

        # Anchor on the largest IC (pad count) for distance tie-breaks only.
        ic_fps = [(r, fp) for r, fp in fps if is_ic_footprint(fp, r)]
        n_ic = len(ic_fps)
        if ic_fps:
            anchor = max(
                ic_fps,
                key=lambda rf: (len(getattr(rf[1], 'pads', None) or ()), rf[0]))[1]
            ax, ay = float(anchor.x), float(anchor.y)
        else:
            ax = sum(fp.x for _r, fp in fps) / len(fps)
            ay = sum(fp.y for _r, fp in fps) / len(fps)

        def _score(c: ShieldCan) -> Tuple:
            inside = sum(1 for _r, fp in fps
                         if _fp_in_zone(fp, c.zone))
            cx, cy = _can_centre(c)
            dist = math.hypot(ax - cx, ay - cy)
            # One IC front-end per can when possible; switch+filter may share.
            taken = 0
            if n_ic and c.ref in used_cans:
                existing = can_roles.get(c.ref) or set()
                if role != 'other' and existing and all(
                        _roles_may_share(role, e) for e in existing):
                    taken = 0
                else:
                    taken = 1
            if preferred is not None:
                role_miss = 0 if c.ref == preferred.ref else 1
                # Antenna-path filter: prefer near-port can; taken still
                # secondary so an occupied RFIC can yields to the next-nearest.
                if role == 'filter' and antenna_pt is not None:
                    ant_d = math.hypot(
                        antenna_pt[0] - cx, antenna_pt[1] - cy)
                    return (taken, role_miss, ant_d, -inside, dist, c.ref)
                # Role before geometry so a piled board still maps front-ends.
                return (role_miss, taken, -inside, dist, c.ref)
            return (taken, -inside, dist, c.ref)

        best = min(same_side, key=_score)
        # If assign_unplaced is off and no member is inside any can, leave out.
        if not assign_unplaced:
            if not any(_fp_in_zone(fp, c.zone)
                       for c in same_side for _r, fp in fps):
                unassigned.extend(members)
                continue
        for ref in members:
            if ref in claimed:
                continue
            if _OUTSIDE_SKIP_REF_RE.match(_unqualified_ref(ref) or ref):
                # Keep connectors out even inside a chain.
                unassigned.append(ref)
                continue
            assignment[best.ref].append(ref)
            claimed.add(ref)
        if any(is_ic_footprint(pcb.footprints.get(r) or object(), r)
               for r in members):
            used_cans.add(best.ref)
            if role != 'other':
                can_roles[best.ref].add(role)

    # Orphans (should be none): nearest can.
    for ref in sorted(stage_refs):
        if ref in claimed or ref in unassigned:
            continue
        fp = pcb.footprints.get(ref)
        if fp is None:
            continue
        if _OUTSIDE_SKIP_REF_RE.match(_unqualified_ref(ref) or ref):
            unassigned.append(ref)
            continue
        if not assign_unplaced and not any(
                c.side == _fp_side(fp) and _fp_in_zone(fp, c.zone)
                for c in cans):
            unassigned.append(ref)
            continue
        # Role-tagged orphans still prefer their slot.
        role = _cluster_role(pcb, [ref])
        same_side = [c for c in cans if c.side == _fp_side(fp)] or list(cans)
        preferred = _preferred_can_for_role(
            same_side, role, antenna_pt=antenna_pt, can_roles=can_roles)
        if preferred is not None:
            best = preferred
        else:
            best = _nearest_can(cans, fp, prefer_empty_of=assignment)
        assignment[best.ref].append(ref)
        claimed.add(ref)
        if is_ic_footprint(fp, ref) and role != 'other':
            used_cans.add(best.ref)
            can_roles[best.ref].add(role)
    return assignment, unassigned, claimed


def _nearest_can(cans: Sequence[ShieldCan], fp,
                 *, prefer_empty_of: Optional[Dict[str, List[str]]] = None
                 ) -> ShieldCan:
    """Nearest same-side can; when ``prefer_empty_of`` is set, bias to cans
    with fewer assigned ICs so unplaced front-ends do not all pile on one.
    """
    same_side = [c for c in cans if c.side == _fp_side(fp)] or list(cans)

    def _ic_count(c: ShieldCan) -> int:
        n = 0
        for r in (prefer_empty_of or {}).get(c.ref, ()):
            ur = _unqualified_ref(r) or r
            if re.match(r'^U\d', ur, re.I):
                n += 1
        return n

    if prefer_empty_of is None:
        return min(same_side, key=lambda c: (
            math.hypot(fp.x - _can_centre(c)[0], fp.y - _can_centre(c)[1]),
            c.ref))
    return min(same_side, key=lambda c: (
        _ic_count(c),
        math.hypot(fp.x - _can_centre(c)[0], fp.y - _can_centre(c)[1]),
        c.ref))


def suggest_cans(
    pcb,
    *,
    interior_height_mm: float,
    source: str,
    net_pattern: str = DEFAULT_NET_PATTERN,
    wall_mm: Optional[float] = None,
    assign_unplaced: bool = True,
    pcb_path: Optional[str] = None,
    netlist: Optional[Dict[str, dict]] = None,
    netlist_pcb_path: Optional[str] = None,
    sheet_can_membership: Optional[bool] = None,
) -> CanSuggestion:
    """Build ``cans[]`` rows: RF-stage parts ``in``, support ``either``.

    When several cans share a face, RF-stage parts are grouped into IC-rooted
    front-end chains (shared RF/PA family) and each chain is assigned to one
    can -- prefer an unused can, then geometry. Unplaced parts prefer cans
    that still lack an RF IC.
    Edge connectors outside every zone are left outside (not forced into a
    can). Membership unions board RF-stage pad names with the sibling KiCad
    export ``.net`` (RF-class / ``PA_MATCH`` nets). ``netlist_pcb_path`` is
    the real board when ``pcb_path`` is a staged temp (GUI autoplace).
    ``rf_refs`` lists the membership set used for seating.

    When ``sheet_can_membership`` is on (explicit True, or ``rf_rules.toml``
    ``sheet_can_membership = true``), parts that share a hierarchical
    sheetpath with exactly one detected shield can are forced into that can
    -- including support parts the RF-net census missed (for example a PA
    supply choke on the RF power-amp page). Off by default.
    """
    if interior_height_mm is None or float(interior_height_mm) <= 0:
        raise ValueError("interior_height_mm must be > 0 (datasheet room under the lid)")
    if not (source or '').strip():
        raise ValueError("source is required (where interior_height_mm came from)")
    height = float(interior_height_mm)
    src = source.strip()
    cans = find_shield_cans(pcb)
    path = pcb_path or getattr(pcb, 'source_path', None)
    doc = netlist
    netlist_path = None
    if doc is None:
        netlist_path = find_export_netlist(
            path, fallback_path=netlist_pcb_path)
        if netlist_path:
            doc = parse_export_netlist(netlist_path)
    elif path or netlist_pcb_path:
        # Caller passed a parsed nets dict; still locate the file for sheets.
        netlist_path = find_export_netlist(
            path, fallback_path=netlist_pcb_path)
    stage_refs = rf_stage_component_refs(
        pcb, net_pattern, netlist=doc, pcb_path=path,
        netlist_pcb_path=netlist_pcb_path)
    can_refs = {c.ref for c in cans}
    stage_refs -= can_refs
    # PA amps often only carry local Net-(U1-…) pads; pull them into the
    # census when they share a net with an already-staged matching stub.
    stage_refs = _expand_matching_ics(pcb, stage_refs, can_refs)
    sug = CanSuggestion(rf_refs=sorted(stage_refs))
    if doc:
        sug.notes.append(
            f"RF-stage census: {len(stage_refs)} part(s) from board pads"
            f"{' + ' + os.path.basename(netlist_path) if netlist_path else ' + netlist'}")
    if not cans:
        sug.notes.append(
            "No shield-can footprint found (name hint or fence pad ring). "
            "Add a can footprint or declare cans[] by hand.")
        sug.outside_refs = sorted(
            r for r, fp in (pcb.footprints or {}).items()
            if r not in stage_refs and r not in can_refs)
        return sug

    # Assign RF-stage parts by connected front-end chains (shared signal nets),
    # not one-by-one geometry. A scrambled board that sprinkled U10/U11/U12
    # into different cans must still keep that RFIC chain as one can's ``in``.
    assignment, unassigned, claimed = _assign_stage_clusters(
        pcb, cans, stage_refs, can_refs,
        assign_unplaced=assign_unplaced)
    # Recover PA/switch ICs when only matching stubs were classed RF.
    _claim_front_end_ics(pcb, cans, assignment, claimed, can_refs)
    use_sheets = sheet_can_membership_enabled(path, sheet_can_membership)
    if use_sheets and netlist_path:
        sheetpaths = parse_export_netlist_sheetpaths(netlist_path)
        sheet_notes = _apply_sheet_can_membership(
            pcb, cans, assignment, claimed, can_refs, sheetpaths, stage_refs)
        sug.notes.extend(sheet_notes)
        sug.rf_refs = sorted(stage_refs)
    elif use_sheets and not netlist_path:
        sug.notes.append(
            "sheet_can_membership is on but no sibling .net export was found; "
            "export the netlist from Eeschema (File > Export > Netlist) beside "
            "the board to enable schematic-page can membership")
    claimed = {r for refs in assignment.values() for r in refs}
    unassigned = [r for r in unassigned if r not in claimed]
    # Support parts already inside that touch an RF-stage net may stay as
    # ``either``. Sharing only GND / power with an RF part is not enough.
    stage_net_names = set()
    if doc:
        stage_net_names = netlist_rf_stage_net_names(doc, net_pattern)
    rf_signal_ids: Set[int] = set()
    for fp in (pcb.footprints or {}).values():
        for p in fp.pads or ():
            nname = getattr(p, 'net_name', None)
            if (is_rf_stage_net_name(nname, net_pattern)
                    or (nname in stage_net_names)):
                nid = getattr(p, 'net_id', 0) or 0
                if nid > 0:
                    rf_signal_ids.add(nid)

    def _touches_rf_signal(fp) -> bool:
        for p in fp.pads or ():
            nid = getattr(p, 'net_id', 0) or 0
            if nid in rf_signal_ids:
                return True
        return False

    either_by: Dict[str, List[str]] = {c.ref: [] for c in cans}
    for ref, fp in (pcb.footprints or {}).items():
        if ref in can_refs or ref in claimed or ref in stage_refs:
            continue
        if not _touches_rf_signal(fp):
            continue
        for c in cans:
            if _fp_side(fp) == c.side and _fp_in_zone(fp, c.zone):
                either_by[c.ref].append(ref)
                break

    for c in cans:
        members = {
            c.side: {
                'in': sorted(assignment[c.ref]),
                'either': sorted(either_by[c.ref]),
            }
        }
        row = {
            'name': c.name,
            'ref': c.ref,
            'zone': [round(v, 4) for v in c.zone],
            'side': c.side,
            'interior_height_mm': height,
            'source': src,
            'members': members,
            'context': {
                'derived_from': 'rf_cans.suggest_cans',
                'detection': c.how,
            },
        }
        if netlist_path:
            row['context']['netlist'] = os.path.basename(netlist_path)
        if wall_mm is not None:
            row['wall_mm'] = float(wall_mm)
        sug.cans.append(row)
        sug.notes.append(
            f"{c.ref} ({c.how}): in={members[c.side]['in']} "
            f"either={members[c.side]['either']}")

    out_set = set()
    for ref, fp in (pcb.footprints or {}).items():
        if ref in can_refs or ref in claimed:
            continue
        if any(ref in either_by[c.ref] for c in cans):
            continue
        out_set.add(ref)
    out_set.update(unassigned)
    sug.outside_refs = sorted(out_set)
    if unassigned:
        sug.notes.append(
            f"RF parts not assigned (outside cans / connectors / assign_unplaced off): "
            f"{unassigned}")
    return sug


def design_brief_path(pcb_path: str) -> str:
    base, _ = os.path.splitext(os.path.abspath(pcb_path))
    return base + '.design-brief.json'


def load_brief(path: str) -> dict:
    if not path or not os.path.isfile(path):
        return {}
    with open(path, encoding='utf-8') as fh:
        data = json.load(fh)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a JSON object")
    return data


def merge_cans_into_brief(brief: dict, cans: Sequence[dict],
                          *, replace: bool = True) -> dict:
    """Return a copy of ``brief`` with ``cans`` merged in.

    When ``replace`` is True, existing rows whose ``ref`` (or ``name``) matches
    a suggested can are replaced; other rows are kept. When False, only append
    cans whose ref/name is new.
    """
    out = dict(brief) if brief else {}
    existing = list(out.get('cans') or [])
    if not isinstance(existing, list):
        existing = []
    by_key = {}
    order = []
    for row in existing:
        if not isinstance(row, dict):
            continue
        key = str(row.get('ref') or row.get('name') or '')
        by_key[key] = dict(row)
        order.append(key)
    for row in cans:
        key = str(row.get('ref') or row.get('name') or '')
        if not key:
            continue
        if key in by_key:
            if replace:
                by_key[key] = dict(row)
        else:
            by_key[key] = dict(row)
            order.append(key)
    out['cans'] = [by_key[k] for k in order if k in by_key]
    return out


def write_brief_cans(pcb_path: str, cans: Sequence[dict],
                     *, brief_path: Optional[str] = None,
                     replace: bool = True) -> str:
    """Merge ``cans`` into the board's design brief and write it. Returns path."""
    from route_summary import publish_text_file

    path = brief_path or design_brief_path(pcb_path)
    brief = load_brief(path)
    merged = merge_cans_into_brief(brief, cans, replace=replace)
    text = json.dumps(merged, indent=2, sort_keys=False) + '\n'
    publish_text_file(path, text)
    return path


def _report_progress(progress: Optional[ProgressCallback], message: str,
                     *, index: int = 0, total: int = 0) -> None:
    if not progress:
        return
    pct = max(0, min(100, int(100 * index / total))) if total > 0 else None
    try:
        progress(message, pct)
    except TypeError:
        try:
            progress(message)
        except TypeError:
            try:
                progress('seat', index, total, '', message)
            except Exception:
                pass
        except Exception:
            pass
    except Exception:
        pass


def _ensure_placer_on_path() -> None:
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    placer = os.path.join(root, 'py_placer')
    if placer not in __import__('sys').path:
        __import__('sys').path.insert(0, placer)


def _unqualified_ref(ref: str) -> str:
    m = re.match(r'^(.+?)(?:~\d+)?$', ref or '')
    return m.group(1) if m else ref


def is_ferrite_bead(fp, ref: str) -> bool:
    """Ferrite bead / CM choke heuristic (placement near power branch)."""
    blob = _name_blob(fp)
    if any(t in blob for t in ('bead', 'ferrite', 'cm choke', 'commonmode')):
        return True
    ur = _unqualified_ref(ref)
    if re.match(r'^FB\d', ur or '', re.I):
        return True
    v = (getattr(fp, 'value', '') or '').lower()
    return 'bead' in v or 'ferrite' in v


def is_ic_footprint(fp, ref: str) -> bool:
    """Active / RF IC heuristic (not passives)."""
    if is_ferrite_bead(fp, ref) or is_inductor_footprint(fp, ref):
        return False
    ur = _unqualified_ref(ref)
    if re.match(r'^(R|C|L|FB)\d', ur or '', re.I):
        return False
    blob = _name_blob(fp)
    if re.match(r'^U\d', ur or '', re.I):
        if 'cap' in blob and 'ic' not in blob:
            return False
        return True
    fn = (getattr(fp, 'footprint_name', '') or '').lower()
    if any(t in fn for t in (
            'qfn', 'bga', 'vqfn', 'wqfn', 'dfn', 'wlcsp', 'soic', 'tssop',
            'msop', 'pga', ':ic_', 'rf_transceiver', 'rf_amp', 'lna', 'pa_')):
        return True
    pads = [p for p in (getattr(fp, 'pads', None) or ())
            if getattr(p, 'net_id', 0)]
    return len(pads) >= 4 and bool(re.match(r'^U', ur or '', re.I))


def is_capacitor_footprint(fp, ref: str) -> bool:
    ur = _unqualified_ref(ref)
    if re.match(r'^C\d', ur or '', re.I):
        return True
    blob = _name_blob(fp)
    return 'capacitor' in blob or ':c_' in blob


def is_resistor_footprint(fp, ref: str) -> bool:
    ur = _unqualified_ref(ref)
    if re.match(r'^R\d', ur or '', re.I):
        return True
    return 'resistor' in _name_blob(fp)


def is_inductor_footprint(fp, ref: str) -> bool:
    """Chip / wire inductor heuristic for RF can seating."""
    if is_ferrite_bead(fp, ref):
        return False
    ur = _unqualified_ref(ref)
    if not re.match(r'^L\d', ur or '', re.I):
        blob = _name_blob(fp)
        if 'inductor' not in blob and 'power_inductor' not in blob:
            return False
    blob = _name_blob(fp)
    v = (getattr(fp, 'value', '') or '').replace(' ', '').lower()
    if v and re.search(r'\d(\.\d+)?[pnum\u00b5]?h', v):
        return True
    fn = (getattr(fp, 'footprint_name', '') or '').lower()
    if 'inductor' in fn or ':l_' in fn:
        return True
    pads = [p for p in (getattr(fp, 'pads', None) or ()) if getattr(p, 'net_id', 0)]
    return len(pads) == 2 and bool(re.match(r'^L\d', ur or '', re.I))


def _inductor_axis_deg(fp, rotation: float) -> float:
    """Magnetic axis angle (deg, mod 180) for a two-pad chip inductor."""
    pads = [p for p in (fp.pads or ()) if getattr(p, 'net_id', 0)]
    if len(pads) < 2:
        return float(rotation or 0.0) % 180.0
    p0, p1 = pads[0], pads[1]
    dx = p1.local_x - p0.local_x
    dy = p1.local_y - p0.local_y
    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        return float(rotation or 0.0) % 180.0
    ang = math.degrees(math.atan2(dy, dx)) + float(rotation or 0.0)
    return ang % 180.0


def _axes_orthogonal(a: float, b: float, tol: float = _INDUCTOR_ORTHO_TOL_DEG) -> bool:
    d = abs((a - b) % 180.0)
    if d > 90.0:
        d = 180.0 - d
    return abs(d - 90.0) <= tol


def _unique_axes(axes: Sequence[float], tol: float = 1.0) -> List[float]:
    """Deduplicate winding axes (mod 180). Peer lists often list the same
    inductor twice (fixed + just-placed); duplicates must not flip the
    two-peer spread path into accepting a parallel third."""
    out: List[float] = []
    for raw in axes:
        a = float(raw) % 180.0
        if any(min(abs(a - s), 180.0 - abs(a - s)) <= tol for s in out):
            continue
        out.append(a)
    return out


def _axis_near_target(axis: float, target: float, tol: float) -> bool:
    """True when ``axis`` is within ``tol`` of ``target`` on a 180° circle."""
    d = abs((axis - target) % 180.0)
    if d > 90.0:
        d = 180.0 - d
    return d <= tol


def _inductor_spread_violation(ax: float, peer_axes: Sequence[float],
                               tol: float = _INDUCTOR_SPREAD_TOL_DEG) -> bool:
    """True when ``ax`` does not extend a 0/45/90 (or orthogonal) set."""
    uniq = _unique_axes(peer_axes)
    if not uniq:
        return False
    if len(uniq) == 1:
        return not _axes_orthogonal(ax, uniq[0], tol)
    # Two+ distinct peers: prefer a third slot at 0/45/90 relative to the first.
    base = uniq[0]
    occupied = {_rel_mod180(a, base) for a in uniq}
    cand = _rel_mod180(ax, base)
    if any(min(abs(cand - o), 180.0 - abs(cand - o)) <= tol for o in occupied):
        return True
    slots = [s for s in _INDUCTOR_SPREAD_DEG
             if all(min(abs(s - o), 180.0 - abs(s - o)) > tol for o in occupied)]
    if not slots:
        # All spread slots taken; require orthogonal to every unique peer.
        return any(not _axes_orthogonal(ax, p, tol) for p in uniq)
    return all(min(abs(cand - s), 180.0 - abs(cand - s)) > tol for s in slots)


def _rel_mod180(a: float, base: float) -> float:
    return round(((a - base) % 180.0), 1)


def _usable_zone(zone: Tuple[float, float, float, float],
                 wall_gap: float) -> Tuple[float, float, float, float]:
    x0, y0, x1, y1 = zone
    return (x0 + wall_gap, y0 + wall_gap, x1 - wall_gap, y1 - wall_gap)


def _ic_seed_positions(zone: Tuple[float, float, float, float],
                       wall_gap: float, count: int) -> List[Tuple[float, float]]:
    """Centre poses for 1..N ICs inside the can (before legality search)."""
    if count <= 0:
        return []
    ux0, uy0, ux1, uy1 = _usable_zone(zone, wall_gap)
    cx = 0.5 * (ux0 + ux1)
    cy = 0.5 * (uy0 + uy1)
    w = max(0.5, ux1 - ux0)
    h = max(0.5, uy1 - uy0)
    long_horiz = w >= h
    if count == 1:
        return [(cx, cy)]
    if count == 2:
        if long_horiz:
            return [(ux0 + 0.25 * w, cy), (ux1 - 0.25 * w, cy)]
        return [(cx, uy0 + 0.25 * h), (cx, uy1 - 0.25 * h)]
    if count == 3:
        if long_horiz:
            return [(ux0 + 0.2 * w, cy), (cx, cy), (ux1 - 0.2 * w, cy)]
        return [(cx, uy0 + 0.2 * h), (cx, cy), (cx, uy1 - 0.2 * h)]
    if count == 4:
        return [
            (ux0 + 0.25 * w, uy0 + 0.25 * h),
            (ux1 - 0.25 * w, uy0 + 0.25 * h),
            (ux0 + 0.25 * w, uy1 - 0.25 * h),
            (ux1 - 0.25 * w, uy1 - 0.25 * h),
        ]
    # >4: grid with gutter for passives / tracks
    nx = max(2, min(_PACK_MAX_AXIS, int(math.ceil(math.sqrt(count)))))
    ny = max(2, int(math.ceil(count / nx)))
    gutter = max(min(_PACK_STEP_MM, w / max(nx * 3, 1)), _GRID_CLEARANCE_MM)
    sites: List[Tuple[float, float]] = []
    for iy in range(ny):
        for ix in range(nx):
            if len(sites) >= count:
                break
            x = ux0 + (ix + 0.5) * (w - gutter) / nx + 0.5 * gutter
            y = uy0 + (iy + 0.5) * (h - gutter) / ny + 0.5 * gutter
            sites.append((x, y))
    return sites[:count]


def _pad_global_xy(fp, pad, x: float, y: float, rot: float
                   ) -> Tuple[float, float]:
    rad = math.radians(rot)
    cos_a, sin_a = math.cos(rad), math.sin(rad)
    gx = x + pad.local_x * cos_a - pad.local_y * sin_a
    gy = y + pad.local_x * sin_a + pad.local_y * cos_a
    return gx, gy


def _rf_pad_positions(fp, pose: Tuple[float, float, float],
                      net_pattern: str = DEFAULT_NET_PATTERN
                      ) -> List[Tuple[float, float, str]]:
    x, y, rot = pose
    out: List[Tuple[float, float, str]] = []
    for p in fp.pads or ():
        name = getattr(p, 'net_name', None)
        if (is_rf_stage_net_name(name, net_pattern)
                or is_rf_net_name(name, net_pattern)):
            gx, gy = _pad_global_xy(fp, p, x, y, rot)
            out.append((gx, gy, str(name or '')))
    return out


def _shared_net_refs(pcb, ref_a: str, ref_b: str) -> Set[int]:
    fp_a = pcb.footprints.get(ref_a)
    fp_b = pcb.footprints.get(ref_b)
    if fp_a is None or fp_b is None:
        return set()
    na = {p.net_id for p in fp_a.pads or () if getattr(p, 'net_id', 0) > 0}
    nb = {p.net_id for p in fp_b.pads or () if getattr(p, 'net_id', 0) > 0}
    return na & nb


def _dist_to_placed(
    pcb,
    ref: str,
    placed: Dict[str, Tuple[float, float, float]],
    net_pattern: str = DEFAULT_NET_PATTERN,
) -> float:
    fp = pcb.footprints.get(ref)
    if fp is None:
        return 1e9
    best = 1e9
    for pref, ppose in placed.items():
        pfp = pcb.footprints.get(pref)
        if pfp is None:
            continue
        if _shared_net_refs(pcb, ref, pref):
            best = min(best, math.hypot(fp.x - ppose[0], fp.y - ppose[1]))
        for gx, gy, _ in _rf_pad_positions(pfp, ppose, net_pattern):
            best = min(best, math.hypot(fp.x - gx, fp.y - gy))
    return best


def _placement_order_chain(
    pcb,
    refs: List[str],
    placed: Dict[str, Tuple[float, float, float]],
    net_pattern: str = DEFAULT_NET_PATTERN,
) -> List[str]:
    """Order passives: matching at RF pin, then along shared-net neighbours."""
    pending = list(refs)
    order: List[str] = []
    known = dict(placed)
    while pending:
        nxt = min(
            pending,
            key=lambda r: (
                _dist_to_placed(pcb, r, known, net_pattern),
                -_part_area_hint(pcb, r),
            ),
        )
        pending.remove(nxt)
        order.append(nxt)
        fp = pcb.footprints.get(nxt)
        if fp is not None:
            known[nxt] = (fp.x, fp.y, float(fp.rotation or 0))
    return order


def _part_area_hint(pcb, ref: str) -> float:
    fp = pcb.footprints.get(ref)
    if fp is None:
        return 1.0
    try:
        ctx = _seat_context(pcb)
        return _part_area(ctx, ref)
    except Exception:
        return 1.0


def _anchor_for_ref(
    pcb,
    ref: str,
    placed: Dict[str, Tuple[float, float, float]],
    zone: Tuple[float, float, float, float],
    net_pattern: str = DEFAULT_NET_PATTERN,
) -> Tuple[float, float]:
    """Placement seed: neighbour on a shared RF/signal net, else can centre."""
    cx = 0.5 * (zone[0] + zone[2])
    cy = 0.5 * (zone[1] + zone[3])
    best = (cx, cy)
    best_d = 1e9
    fp = pcb.footprints.get(ref)
    if fp is None:
        return best
    for pref, ppose in placed.items():
        if not _shared_net_refs(pcb, ref, pref):
            continue
        pfp = pcb.footprints.get(pref)
        if pfp is None:
            continue
        for gx, gy, _ in _rf_pad_positions(pfp, ppose, net_pattern):
            d = math.hypot(fp.x - gx, fp.y - gy)
            if d < best_d:
                best_d, best = d, (gx, gy)
        d = math.hypot(fp.x - ppose[0], fp.y - ppose[1])
        if d < best_d:
            best_d, best = d, (ppose[0], ppose[1])
    return best


def _sites_near_anchor(
    zone: Tuple[float, float, float, float],
    step: float,
    anchor: Tuple[float, float],
    *,
    max_sites: int = 160,
) -> List[Tuple[float, float]]:
    ax, ay = anchor
    sites: List[Tuple[float, float, float]] = []
    rings = max(3, int(math.ceil(max(zone[2] - zone[0], zone[3] - zone[1]) / step)))
    for ring in range(rings):
        rad = step * (ring + 0.5)
        if ring == 0:
            sites.append((ax, ay, 0.0))
            continue
        n = max(6, ring * 8)
        for i in range(n):
            ang = 2.0 * math.pi * i / n
            x = ax + rad * math.cos(ang)
            y = ay + rad * math.sin(ang)
            if not _point_in_zone(x, y, zone):
                continue
            sites.append((x, y, math.hypot(x - ax, y - ay)))
    sites.sort(key=lambda t: t[2])
    if len(sites) < max_sites:
        sites.extend(
            (x, y, math.hypot(x - ax, y - ay) + 0.01)
            for x, y in _sorted_sites(zone, step)[:max_sites])
        sites.sort(key=lambda t: t[2])
    out: List[Tuple[float, float]] = []
    seen = set()
    for x, y, _ in sites:
        key = (round(x, 3), round(y, 3))
        if key in seen:
            continue
        seen.add(key)
        out.append((x, y))
        if len(out) >= max_sites:
            break
    return out


def _looks_digital_footprint(fp) -> bool:
    dig = re.compile(r'(clk|clock|spi|i2c|sda|scl|uart|gpio|/mcu|digital)',
                     re.I)
    for p in fp.pads or ():
        name = getattr(p, 'net_name', None) or ''
        if dig.search(str(name)):
            return True
    blob = _name_blob(fp)
    return 'mcu' in blob or 'stm32' in blob or 'fpga' in blob


def _site_placement_cost(
    pcb,
    ref: str,
    pose: Tuple[float, float, float],
    zone: Tuple[float, float, float, float],
    anchor: Tuple[float, float],
    digital_penalty: Sequence[Tuple[float, float]],
    *,
    antenna_pt: Optional[Tuple[float, float]] = None,
) -> float:
    x, y, _ = pose
    cost = math.hypot(x - anchor[0], y - anchor[1])
    # Soft: stay away from digital parts outside the can cluster.
    for dx, dy in digital_penalty:
        d = math.hypot(x - dx, y - dy)
        if d < 4.0:
            cost += (4.0 - d) * 3.0
    # Soft: prefer interior over hugging the wall (rework clearance).
    ux0, uy0, ux1, uy1 = _usable_zone(zone, _DEFAULT_WALL_MM)
    margin = min(x - ux0, ux1 - x, y - uy0, uy1 - y)
    if margin < 0.8:
        cost += (0.8 - margin) * 5.0
    # Antenna-port parts (coupler on RF_antenna): pull toward the J-port.
    if antenna_pt is not None and _shares_antenna_net(pcb, ref):
        cost += 0.55 * math.hypot(x - antenna_pt[0], y - antenna_pt[1])
    return cost


@dataclass
class _SeatCtx:
    bounds: Dict[str, object]
    parts: Dict[str, object]
    clearance: float
    model: object
    rect_gap: object
    rotate_local_bounds: object
    pcb_path: Optional[str]


def _seat_context(pcb) -> _SeatCtx:
    _ensure_placer_on_path()
    from placement.legality import (PadClearanceModel, build_part_pads,
                                    part_local_bounds, rect_gap,
                                    rotate_local_bounds)
    import routing_defaults
    from list_nets import board_default_netclass_clearance

    pcb_path = getattr(pcb, 'source_path', None)
    clearance = (board_default_netclass_clearance(pcb_path)
                 or routing_defaults.CLEARANCE)
    model = PadClearanceModel.for_board(pcb, clearance, pcb_path)
    if not model.active:
        model = None
    parts = build_part_pads(pcb.footprints, clearance, model)
    return _SeatCtx(
        bounds=part_local_bounds(pcb, pcb_path),
        parts=parts,
        clearance=float(clearance),
        model=model,
        rect_gap=rect_gap,
        rotate_local_bounds=rotate_local_bounds,
        pcb_path=pcb_path,
    )


def _grow_rect(box: Tuple[float, float, float, float], margin: float
               ) -> Tuple[float, float, float, float]:
    return (box[0] - margin, box[1] - margin, box[2] + margin, box[3] + margin)


def _court_at(ctx: _SeatCtx, ref: str, x: float, y: float, rot: float
              ) -> Optional[Tuple[float, float, float, float]]:
    lb = ctx.bounds.get(ref)
    if lb is None:
        return None
    lx0, ly0, lx1, ly1 = ctx.rotate_local_bounds(*lb.local, rot)
    return (x + lx0, y + ly0, x + lx1, y + ly1)


def _part_area(ctx: _SeatCtx, ref: str) -> float:
    lb = ctx.bounds.get(ref)
    if lb is None:
        return 1.0
    x0, y0, x1, y1 = lb.local
    return max(0.1, (x1 - x0) * (y1 - y0))


def _zone_contains_box(zone: Tuple[float, float, float, float],
                       box: Tuple[float, float, float, float],
                       inset: float) -> bool:
    x0, y0, x1, y1 = zone
    return (box[0] >= x0 + inset - _POSE_EPS and box[1] >= y0 + inset - _POSE_EPS
            and box[2] <= x1 - inset + _POSE_EPS
            and box[3] <= y1 - inset + _POSE_EPS)


def _pads_illegal(ctx: _SeatCtx, ref_a: str, pose_a: Tuple[float, float, float],
                  ref_b: str, pose_b: Tuple[float, float, float]) -> bool:
    pa = ctx.parts.get(ref_a)
    pb = ctx.parts.get(ref_b)
    if pa is None or pb is None:
        return False
    xa, ya, ra = pose_a
    xb, yb, rb = pose_b
    rects_a = pa.pad_rects(xa, ya, ra)
    rects_b = pb.pad_rects(xb, yb, rb)
    model = ctx.model
    for i, ra_box in enumerate(rects_a):
        a_net = ra_box[4] if len(ra_box) > 4 else 0
        for j, rb_box in enumerate(rects_b):
            b_net = rb_box[4] if len(rb_box) > 4 else 0
            if a_net > 0 and a_net == b_net:
                continue
            req = ctx.clearance
            if model is not None and pa.pad_floors and pb.pad_floors:
                req = model.pair(pa.pad_floors[i], pb.pad_floors[j])
            if ctx.rect_gap(ra_box[:4], rb_box[:4]) < req - 1e-6:
                return True
    return False


def _pair_overlap(ctx: _SeatCtx, ref_a: str, pose_a: Tuple[float, float, float],
                  ref_b: str, pose_b: Tuple[float, float, float]) -> bool:
    ba = _court_at(ctx, ref_a, *pose_a)
    bb = _court_at(ctx, ref_b, *pose_b)
    if ba is None or bb is None:
        return _pads_illegal(ctx, ref_a, pose_a, ref_b, pose_b)
    half = 0.5 * ctx.clearance
    if ctx.rect_gap(_grow_rect(ba, half), _grow_rect(bb, half)) < -1e-6:
        return True
    return _pads_illegal(ctx, ref_a, pose_a, ref_b, pose_b)


def _pose_legal(ctx: _SeatCtx, ref: str, pose: Tuple[float, float, float],
                others: Dict[str, Tuple[float, float, float]],
                zone: Tuple[float, float, float, float],
                wall_gap: float) -> bool:
    box = _court_at(ctx, ref, *pose)
    if box is None:
        return False
    if not _zone_contains_box(zone, box, wall_gap):
        return False
    for oref, opose in others.items():
        if oref == ref:
            continue
        if _pair_overlap(ctx, ref, pose, oref, opose):
            return False
    return True


def _inductor_violation(fp, ref: str, rot: float,
                        axes: Sequence[float]) -> bool:
    uniq = _unique_axes(axes)
    if not uniq:
        return False
    if not is_inductor_footprint(fp, ref):
        return False
    ax = _inductor_axis_deg(fp, rot)
    if len(uniq) >= 2:
        return _inductor_spread_violation(ax, uniq)
    return not _axes_orthogonal(ax, uniq[0])


def _allowed_rotations(fp, ref: str,
                       peer_axes: Sequence[float]) -> List[float]:
    cur = float(getattr(fp, 'rotation', 0) or 0) % 360.0
    uniq = _unique_axes(peer_axes)
    if is_ferrite_bead(fp, ref):
        cands = [0.0, 90.0, 180.0, 270.0]
        if uniq:
            good = [r for r in cands
                    if _axes_orthogonal(
                        _inductor_axis_deg(fp, r), uniq[0], 25.0)]
            return good or cands
        return [cur] + [r for r in cands if abs(r - cur) > 0.5]
    if is_capacitor_footprint(fp, ref):
        base = [0.0, 90.0, 180.0, 270.0]
        if all(abs(r - cur) > 0.5 for r in base):
            base.insert(0, cur)
        return base
    if not is_inductor_footprint(fp, ref):
        if is_ic_footprint(fp, ref):
            base = [0.0, 90.0, 180.0, 270.0]
            if all(abs(r - cur) > 0.5 for r in base):
                base.insert(0, cur)
            return base
        return [cur]
    cands = [0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0]
    if not uniq:
        if all(min(abs(r - cur), abs(r - cur + 360), abs(r - cur - 360)) > 0.5
               for r in (0.0, 90.0, 180.0, 270.0)):
            cands.insert(0, cur)
        else:
            cands = [cur] + [r for r in cands if abs(r - cur) > 0.5]
        return cands
    if len(uniq) >= 2:
        good = [r for r in cands
                if not _inductor_spread_violation(
                    _inductor_axis_deg(fp, r), uniq)]
        return good or cands
    good = [r for r in cands
            if _axes_orthogonal(_inductor_axis_deg(fp, r), uniq[0])]
    return good or cands


def _pack_axis_counts(zone: Tuple[float, float, float, float],
                      step: float) -> Tuple[int, int]:
    x0, y0, x1, y1 = zone
    raw_x = max(1, int(math.floor((x1 - x0) / max(step, 1e-6))) + 1)
    raw_y = max(1, int(math.floor((y1 - y0) / max(step, 1e-6))) + 1)
    return min(raw_x, _PACK_MAX_AXIS), min(raw_y, _PACK_MAX_AXIS)


def _sorted_sites(zone: Tuple[float, float, float, float],
                  step: float) -> List[Tuple[float, float]]:
    """Sites nearest the can centre first; axis count capped for large cans."""
    x0, y0, x1, y1 = zone
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    sites: List[Tuple[float, float, float]] = []
    nx, ny = _pack_axis_counts(zone, step)
    for ix in range(nx):
        for iy in range(ny):
            x = x0 + (ix + 0.5) * (x1 - x0) / nx if nx > 1 else cx
            y = y0 + (iy + 0.5) * (y1 - y0) / ny if ny > 1 else cy
            sites.append((x, y, math.hypot(x - cx, y - cy)))
    sites.sort(key=lambda t: t[2])
    return [(x, y) for x, y, _ in sites]


def _obstacles_near_zone(
    pcb,
    zone: Tuple[float, float, float, float],
    side: str,
    skip: Set[str],
    margin: float,
) -> Dict[str, Tuple[float, float, float]]:
    """Footprints that can collide with a seat inside ``zone`` (not the whole board)."""
    x0, y0, x1, y1 = zone
    out: Dict[str, Tuple[float, float, float]] = {}
    for ref, fp in (pcb.footprints or {}).items():
        if ref in skip or _fp_side(fp) != side:
            continue
        # Cheap centre test expanded by margin; misses only huge parts far away.
        if (fp.x < x0 - margin or fp.x > x1 + margin
                or fp.y < y0 - margin or fp.y > y1 + margin):
            continue
        out[ref] = (fp.x, fp.y, float(fp.rotation or 0))
    return out


def _pack_cost(placed: Dict[str, Tuple[float, float, float]],
               zone: Tuple[float, float, float, float]) -> float:
    if len(placed) < 2:
        return 0.0
    cx = 0.5 * (zone[0] + zone[2])
    cy = 0.5 * (zone[1] + zone[3])
    refs = list(placed.keys())
    dist = 0.0
    for i, ra in enumerate(refs):
        xa, ya, _ = placed[ra]
        dist += math.hypot(xa - cx, ya - cy)
        for rb in refs[i + 1:]:
            xb, yb, _ = placed[rb]
            dist += math.hypot(xa - xb, ya - yb)
    return dist


def _rf_pad_xy_at(fp, pose, net_id):
    """Pad centres of ``net_id`` with ``fp`` at ``pose``."""
    from kicad_parser import local_to_global
    x, y, rot = pose
    pts = []
    for pad in fp.pads:
        if int(getattr(pad, 'net_id', 0) or 0) != int(net_id):
            continue
        lx = getattr(pad, 'local_x', None)
        ly = getattr(pad, 'local_y', None)
        if lx is None or ly is None:
            continue
        pts.append(local_to_global(x, y, rot, float(lx), float(ly)))
    return pts


def _rf_pick_pose(pcb, ref, legal_poses, session, board_path):
    """Among legal poses, keep the geometric best unless the model ranks another.

    Candidates are scored in one batch per RF net. A frequency with no model
    target is reported and does not change the geometric choice. Legality has
    already been decided by the caller.
    """
    from rf_score import (
        class_width_mm, estimated_features, net_frequency_hz, rank_key,
        score_feature_rows,
    )
    fp = pcb.footprints.get(ref)
    if fp is None or not legal_poses:
        return None
    geo = min(legal_poses, key=lambda row: row[1])[0]
    path = board_path or getattr(pcb, 'source_path', None) or ''
    net_ids = sorted({int(p.net_id) for p in fp.pads if getattr(p, 'net_id', 0)})
    scored_any = False
    best_pose = geo
    best_key = None
    # One candidate row per legal pose, per RF net on the part.
    per_net = []
    for nid in net_ids:
        net = pcb.nets.get(nid)
        if net is None or not net.name:
            continue
        freq = net_frequency_hz(pcb, path, net.name) if path else None
        if freq is None:
            continue
        width = class_width_mm(path, net.name) if path else 0.3
        rows = []
        poses = []
        for pose, _cost in legal_poses:
            # Pads of other parts stay at their board pose; this part moves.
            pts = _rf_pad_xy_at(fp, pose, nid)
            for other in pcb.footprints.values():
                if other is fp:
                    continue
                for pad in other.pads:
                    if int(getattr(pad, 'net_id', 0) or 0) == nid:
                        pts.append((float(pad.global_x), float(pad.global_y)))
            feat = estimated_features(pcb, nid, width, pts)
            if feat is None:
                rows = []
                break
            rows.append(feat)
            poses.append(pose)
        if not rows:
            continue
        preds = score_feature_rows(session, rows, float(freq), net.name)
        if not any(p.get('ok') for p in preds):
            continue
        scored_any = True
        per_net.append((poses, preds))
    if not scored_any:
        return geo
    # Sum the per-net rank: higher dS21, then lower dS11, same net only.
    totals = {pose: [0.0, 0.0] for pose, _c in legal_poses}
    for poses, preds in per_net:
        for pose, pred in zip(poses, preds):
            if not pred.get('ok'):
                continue
            totals[pose][0] += -float(pred['dS21_dB'])
            totals[pose][1] += float(pred['dS11_dB'])
    ranked = sorted(totals, key=lambda pose: (totals[pose][0], totals[pose][1]))
    best_pose = ranked[0]
    if best_pose != geo:
        session.changed += 1
    return best_pose


def _pack_members(
    ctx: _SeatCtx,
    pcb,
    zone: Tuple[float, float, float, float],
    side: str,
    to_place: List[str],
    fixed: Dict[str, Tuple[float, float, float]],
    wall_gap: float,
    step: float,
    *,
    progress: Optional[ProgressCallback] = None,
    member_modes: Optional[Dict[str, str]] = None,
    progress_state: Optional[Dict[str, int]] = None,
    vacate: Optional[Set[str]] = None,
    antenna_pt: Optional[Tuple[float, float]] = None,
    rf_session=None,
    board_path: Optional[str] = None,
) -> Dict[str, Tuple[float, float, float]]:
    if not to_place:
        return {}
    can_refs = {c.ref for c in find_shield_cans(pcb)}
    # ``vacate`` = unlocked RF ``in`` members of every can: their current
    # poses leave when packing finishes, so they must not block sites here
    # via ``_obstacles_near_zone`` (wrong-can piles otherwise fill the zone).
    skip = set(to_place) | set(fixed) | can_refs | set(vacate or ())
    near = _obstacles_near_zone(
        pcb, zone, side, skip, margin=max(8.0, wall_gap + 5.0))
    others_fixed = dict(fixed)
    others_fixed.update(near)
    if antenna_pt is None:
        antenna_pt = _antenna_port_point(pcb)

    digital_penalty: List[Tuple[float, float]] = []
    for ref, fp in (pcb.footprints or {}).items():
        if ref in skip or _fp_side(fp) != side:
            continue
        if _looks_digital_footprint(fp):
            digital_penalty.append((fp.x, fp.y))

    peer_axes: List[float] = []
    for ref, pose in others_fixed.items():
        fp = pcb.footprints.get(ref)
        if fp is not None and is_inductor_footprint(fp, ref):
            peer_axes.append(_inductor_axis_deg(fp, pose[2]))

    placed: Dict[str, Tuple[float, float, float]] = {}
    fallback_sites = _sorted_sites(zone, step)

    def _is_priority_seat(ref: str) -> bool:
        fp_p = pcb.footprints.get(ref)
        if fp_p is None:
            return False
        if is_ic_footprint(fp_p, ref):
            return True
        # RF filters (FL*) seat with ICs so a crowded switch can still
        # holds the filter instead of leaving it in the wrong can.
        return bool(re.match(r'^FL\d', _unqualified_ref(ref) or ref, re.I))

    ics = [r for r in to_place if _is_priority_seat(r)]
    passives = [r for r in to_place if r not in ics]
    ic_order = sorted(ics, key=lambda r: -_part_area(ctx, r))
    ic_seeds = _ic_seed_positions(zone, wall_gap, len(ic_order))
    # Chain order first (matching stubs near their IC), then large passives
    # before tiny ones so an air-core choke / big matching L still fits when
    # the can is crowded (sheet-membership PA pages often add those).
    chain = _placement_order_chain(pcb, passives, dict(others_fixed))
    chain_rank = {r: i for i, r in enumerate(chain)}
    passive_order = sorted(
        passives,
        key=lambda r: (-_part_area(ctx, r), chain_rank.get(r, 10**9)))
    order = ic_order + passive_order
    modes = member_modes or {}

    def _place_ref(ref: str, site_list: List[Tuple[float, float]],
                   anchor: Tuple[float, float],
                   pick_best: bool) -> Tuple[float, float, float]:
        fp_l = pcb.footprints.get(ref)
        if fp_l is None:
            return (anchor[0], anchor[1], 0.0)
        # peer_axes already tracks fixed + earlier-in-pack inductors; dedupe
        # so a parallel duplicate cannot trip the three-inductor spread path.
        axes_now = _unique_axes(peer_axes)
        trial_fixed = {**others_fixed, **placed}
        rots = _allowed_rotations(fp_l, ref, axes_now)
        if is_inductor_footprint(fp_l, ref) and len(axes_now) >= 2:
            base_ax = axes_now[0]

            def _rot_spread_rank(r: float) -> float:
                rel = (_inductor_axis_deg(fp_l, r) - base_ax) % 180.0
                for i, target in enumerate(_INDUCTOR_SPREAD_DEG):
                    if _axis_near_target(rel, target, _INDUCTOR_SPREAD_TOL_DEG):
                        used = any(_axis_near_target(
                            (a - base_ax) % 180.0, target, _INDUCTOR_SPREAD_TOL_DEG)
                            for a in axes_now)
                        return float(i) + (1.0 if used else 0.0)
                return 9.0

            rots = sorted(rots, key=_rot_spread_rank)
        if (progress and is_inductor_footprint(fp_l, ref) and len(rots) > 1):
            _report_progress(
                progress, f"rotating {ref} for best match",
                index=progress_state['i'] if progress_state else 0,
                total=(progress_state or {}).get('total') or 0)
        best: Optional[Tuple[float, float, float]] = None
        best_cost = 1e18
        legal_poses: List[Tuple[Tuple[float, float, float], float]] = []
        tried = 0
        score_choice = rf_session is not None and pick_best
        for x, y in site_list:
            for rot in rots:
                tried += 1
                if progress and tried % 120 == 0:
                    _report_progress(
                        progress,
                        f"placing {ref}: tried {tried} sites",
                        index=(progress_state or {}).get('i') or 0,
                        total=(progress_state or {}).get('total') or 0)
                pose = (x, y, rot)
                if not _pose_legal(ctx, ref, pose, trial_fixed, zone, wall_gap):
                    continue
                if _inductor_violation(fp_l, ref, rot, axes_now):
                    continue
                if not pick_best and not score_choice:
                    return pose
                cost = _site_placement_cost(
                    pcb, ref, pose, zone, anchor, digital_penalty,
                    antenna_pt=antenna_pt)
                if score_choice:
                    legal_poses.append((pose, cost))
                    continue
                if cost < best_cost:
                    best_cost, best = cost, pose
        if score_choice and legal_poses:
            chosen = _rf_pick_pose(
                pcb, ref, legal_poses, rf_session, board_path)
            if chosen is not None:
                return chosen
        if best is not None:
            return best
        widen = list(site_list)
        if is_inductor_footprint(fp_l, ref):
            widen = _sites_near_anchor(
                zone, max(step, _PACK_STEP_MM) * 1.75, anchor, max_sites=220)
            widen.extend(site_list)
        for x, y in widen:
            for rot in rots:
                pose = (x, y, rot)
                if not _pose_legal(ctx, ref, pose, trial_fixed, zone, wall_gap):
                    continue
                if _inductor_violation(fp_l, ref, rot, axes_now):
                    continue
                return pose
        # Full-grid rescue for inductors (and any leftover failure): the
        # near-anchor + first-30 fallback sites cluster on the IC seed, so a
        # large air-core choke placed right after the PA IC would otherwise
        # keep its outside pose even though the can still has room.
        if is_inductor_footprint(fp_l, ref):
            for x, y in _sorted_sites(zone, step):
                for rot in rots:
                    pose = (x, y, rot)
                    if (_pose_legal(ctx, ref, pose, trial_fixed, zone, wall_gap)
                            and not _inductor_violation(fp_l, ref, rot, axes_now)):
                        return pose
        # No legal site: keep the part where it stood. Dumping to the can
        # centre stacks failures on top of each other (PA matching L's).
        return (float(fp_l.x), float(fp_l.y), float(fp_l.rotation or 0))

    for idx_ic, ref in enumerate(ic_order):
        fp = pcb.footprints.get(ref)
        if fp is None:
            continue
        if progress_state is not None:
            progress_state['i'] += 1
            i = progress_state['i']
            n = progress_state.get('total') or 0
            verb = modes.get(ref, 'placing')
            _report_progress(
                progress, f"{verb} component {i} out of {n}: {ref}",
                index=i, total=n)
        seed = ic_seeds[idx_ic] if idx_ic < len(ic_seeds) else (
            0.5 * (zone[0] + zone[2]), 0.5 * (zone[1] + zone[3]))
        # Coupler on RF_antenna: seed on the can face toward the J-port.
        if antenna_pt is not None and _shares_antenna_net(pcb, ref):
            seed = _zone_point_toward(zone, antenna_pt, wall_gap)
        sites_ic = [seed] + [s for s in _sites_near_anchor(zone, step, seed)
                             if s != seed][:80]
        sites_ic.extend(fallback_sites[:40])
        anchor = seed
        pose = _place_ref(ref, sites_ic, anchor, pick_best=True)
        placed[ref] = pose
        if is_inductor_footprint(fp, ref):
            peer_axes.append(_inductor_axis_deg(fp, pose[2]))

    for ref in passive_order:
        fp = pcb.footprints.get(ref)
        if fp is None:
            continue
        if progress_state is not None:
            progress_state['i'] += 1
            i = progress_state['i']
            n = progress_state.get('total') or 0
            verb = modes.get(ref, 'placing')
            _report_progress(
                progress, f"{verb} component {i} out of {n}: {ref}",
                index=i, total=n)
        anchor = _anchor_for_ref(pcb, ref, placed, zone)
        if is_ferrite_bead(fp, ref):
            # Prefer nearer the can power-entry side (centre line).
            ux0, uy0, ux1, uy1 = _usable_zone(zone, wall_gap)
            anchor = (0.5 * (ux0 + ux1), uy0 + 0.15 * (uy1 - uy0))
        if antenna_pt is not None and _shares_antenna_net(pcb, ref):
            anchor = _zone_point_toward(zone, antenna_pt, wall_gap)
        sites_p = _sites_near_anchor(zone, step, anchor)
        sites_p.extend(fallback_sites[:30])
        pick_best = (
            is_ic_footprint(fp, ref)
            or _shares_antenna_net(pcb, ref)
            or (is_capacitor_footprint(fp, ref) and not is_inductor_footprint(fp, ref))
        )
        pose = _place_ref(ref, sites_p, anchor, pick_best=pick_best)
        placed[ref] = pose
        if is_inductor_footprint(fp, ref):
            peer_axes.append(_inductor_axis_deg(fp, pose[2]))
    return placed


def _collect_fixed_in_can(
    pcb,
    zone: Tuple[float, float, float, float],
    side: str,
    skip: Set[str],
    can_ref: str,
    *,
    can_refs: Optional[Set[str]] = None,
) -> Dict[str, Tuple[float, float, float]]:
    """Footprints that stay put while packing ``can_ref``.

    ``skip`` is every unlocked RF ``in`` member across *all* cans (not only
    this can's to_place): parts currently piled in the wrong can must vacate
    and must not block the rightful front-end from seating.
    """
    shields = set(can_refs or ()) | {can_ref}
    fixed: Dict[str, Tuple[float, float, float]] = {}
    for ref, fp in (pcb.footprints or {}).items():
        if ref in skip or ref in shields:
            continue
        if _fp_side(fp) != side:
            continue
        if is_locked(fp) or _fp_in_zone(fp, zone):
            fixed[ref] = (fp.x, fp.y, float(fp.rotation or 0))
    return fixed


def _ic_seed_tolerance(zone: Tuple[float, float, float, float]) -> float:
    w = max(0.5, zone[2] - zone[0])
    h = max(0.5, zone[3] - zone[1])
    return _IC_SEED_TOL_FRAC * min(w, h)


def _has_strict_rf_pad(fp, net_pattern: str = DEFAULT_NET_PATTERN) -> bool:
    for p in getattr(fp, 'pads', None) or ():
        if is_rf_net_name(getattr(p, 'net_name', None), net_pattern):
            return True
    return False


def _strict_rf_ic_refs(
    pcb,
    in_refs: Set[str],
    net_pattern: str = DEFAULT_NET_PATTERN,
) -> List[str]:
    """ICs among ``in_refs`` that carry a strict ``RF_*`` pad (routing RF)."""
    out: List[str] = []
    for r in sorted(in_refs):
        fp = pcb.footprints.get(r)
        if fp is None or not is_ic_footprint(fp, r):
            continue
        if _has_strict_rf_pad(fp, net_pattern):
            out.append(r)
    return out


def _ic_seed_assignment(
    pcb,
    zone: Tuple[float, float, float, float],
    in_refs: Set[str],
    wall_gap: float = _DEFAULT_WALL_MM,
    net_pattern: str = DEFAULT_NET_PATTERN,
) -> Dict[str, Tuple[float, float]]:
    """Greedy seed→IC map for strict-``RF_*`` ICs only (IC-first layout)."""
    ic_refs = _strict_rf_ic_refs(pcb, in_refs, net_pattern)
    seeds = _ic_seed_positions(zone, wall_gap, len(ic_refs))
    remaining = list(ic_refs)
    assigned: Dict[str, Tuple[float, float]] = {}
    for sx, sy in seeds:
        if not remaining:
            break
        best = min(
            remaining,
            key=lambda r: math.hypot(
                (pcb.footprints[r].x - sx), (pcb.footprints[r].y - sy)))
        assigned[best] = (sx, sy)
        remaining.remove(best)
    return assigned


def _ic_off_seed(
    pcb,
    ref: str,
    zone: Tuple[float, float, float, float],
    in_refs: Set[str],
    wall_gap: float = _DEFAULT_WALL_MM,
    net_pattern: str = DEFAULT_NET_PATTERN,
) -> bool:
    """True when a strict-``RF_*`` IC is off its matched IC-first seed.

    PA / switch ICs recovered via stage nets or the export netlist stay put
    when already inside the can -- only routing ``RF_*`` ICs force reseat.
    """
    fp = pcb.footprints.get(ref)
    if fp is None or not is_ic_footprint(fp, ref):
        return False
    if not _has_strict_rf_pad(fp, net_pattern):
        return False
    assigned = _ic_seed_assignment(
        pcb, zone, in_refs, wall_gap=wall_gap, net_pattern=net_pattern)
    seed = assigned.get(ref)
    if seed is None:
        return True
    tol = _ic_seed_tolerance(zone)
    return math.hypot(fp.x - seed[0], fp.y - seed[1]) > tol


def _needs_seat_fix(
    ctx: _SeatCtx,
    pcb,
    ref: str,
    zone: Tuple[float, float, float, float],
    side: str,
    in_refs: Set[str],
    fixed: Dict[str, Tuple[float, float, float]],
    *,
    wall_gap: float = _DEFAULT_WALL_MM,
) -> bool:
    fp = pcb.footprints.get(ref)
    if fp is None:
        return False
    pose = (fp.x, fp.y, float(fp.rotation or 0))
    # Courtyard / pad overlap always forces a fix.
    for oref in in_refs:
        if oref == ref:
            continue
        ofp = pcb.footprints.get(oref)
        if ofp is None:
            continue
        opose = (ofp.x, ofp.y, float(ofp.rotation or 0))
        if _pair_overlap(ctx, ref, pose, oref, opose):
            return True
    for oref, opose in fixed.items():
        if oref == ref:
            continue
        ofp = pcb.footprints.get(oref)
        if ofp is None:
            continue
        if _pair_overlap(ctx, ref, pose, oref, opose):
            return True
    # Inductor ortho / 0-45-90: only for strict RF_* matching (L on RF_in…).
    # PA matching inductors (local Net-(…) stubs) stay put — reshuffling them
    # for ortho filled cans with stacked parts at the can centre.
    if is_inductor_footprint(fp, ref) and _has_strict_rf_pad(fp):
        inductor_axes = []
        for oref, opose in fixed.items():
            if oref == ref:
                continue
            ofp = pcb.footprints.get(oref)
            if ofp is not None and is_inductor_footprint(ofp, oref):
                inductor_axes.append(_inductor_axis_deg(ofp, opose[2]))
        for oref in in_refs:
            if oref == ref:
                continue
            ofp = pcb.footprints.get(oref)
            if ofp is not None and is_inductor_footprint(ofp, oref):
                inductor_axes.append(
                    _inductor_axis_deg(ofp, float(ofp.rotation or 0)))
        if _inductor_violation(fp, ref, pose[2], inductor_axes):
            return True
    # AN rule 1: strict RF_* ICs belong on the IC-first seed grid.
    if _ic_off_seed(pcb, ref, zone, in_refs, wall_gap=wall_gap):
        return True
    return False


def proposed_placements(
    pcb,
    suggestion: CanSuggestion,
    *,
    pitch_mm: float = 2.0,
    wall_gap_mm: float = _DEFAULT_WALL_MM,
    progress: Optional[ProgressCallback] = None,
    rf_session=None,
    board_path: Optional[str] = None,
) -> List[dict]:
    """Placement dicts for ``write_placed_output``: seat RF ``in`` members.

    ICs (``U*`` / QFN / BGA / similar) are seated first on a can-centred grid
    (1 centre, 2/3 along the long axis, 4 quarters, then a coarse grid). RF
    matching and chain passives pack from each IC's RF-stage pad outward along
    shared nets. Chip inductors target orthogonal axes; three close inductors aim
    for 0° / 45° / 90° spread when rotation search allows. Caps try short-track
    orientations; ferrite beads bias toward the can power-entry side with their
    bypass cap nearby. Courtyard / pad clearance honours net classes and
    ``.kicad_dru`` when present.     Locked footprints stay put. Every unlocked ``in`` member is packed
    (outside and already-inside); if no legal site exists the part keeps its
    pose (never dumped on the can centre). Inductor ortho applies only to
    strict ``RF_*`` matching. Non-RF strangers are not pushed.
    """
    placements: List[dict] = []
    if not suggestion.cans:
        return placements
    try:
        ctx = _seat_context(pcb)
    except Exception:
        ctx = None

    def _note(text: str) -> None:
        if text not in suggestion.notes:
            suggestion.notes.append(text)

    step = min(pitch_mm, _PACK_STEP_MM) if pitch_mm > 0 else _PACK_STEP_MM

    # Count every unlocked RF ``in`` member up front so the UI always has an
    # N-of-M denominator (even when some are already seated and only checked).
    scan_refs: List[str] = []
    for row in suggestion.cans:
        side = str(row['side'])
        members = (row.get('members') or {}).get(side) or {}
        for ref in sorted(str(r) for r in (members.get('in') or ())):
            fp = pcb.footprints.get(ref)
            if fp is None or is_locked(fp):
                continue
            if ref not in scan_refs:
                scan_refs.append(ref)
    if progress:
        if scan_refs:
            _report_progress(
                progress,
                f"Autoplacing {len(scan_refs)} RF component(s)",
                index=0, total=len(scan_refs))
        else:
            _report_progress(
                progress, 'No unlocked RF components to seat',
                index=0, total=0)

    seat_jobs: List[dict] = []
    checked: Set[str] = set()
    for row in suggestion.cans:
        zone = tuple(row['zone'])
        side = str(row['side'])
        can_ref = str(row['ref'])
        members = (row.get('members') or {}).get(side) or {}
        in_refs = {str(r) for r in (members.get('in') or ())}
        outside: List[str] = []
        inside: List[str] = []
        for ref in sorted(in_refs):
            fp = pcb.footprints.get(ref)
            if fp is None:
                continue
            if is_locked(fp):
                if not _fp_in_zone(fp, zone):
                    _note(f"{ref} is locked and outside {can_ref}'s zone: "
                          f"left in place (RF part not seated in the can)")
                continue
            if ref not in checked:
                checked.add(ref)
                _report_progress(
                    progress,
                    f"checking component {len(checked)} out of "
                    f"{len(scan_refs)}: {ref}",
                    index=len(checked), total=len(scan_refs) or 1)
            if not _fp_in_zone(fp, zone):
                outside.append(ref)
            else:
                inside.append(ref)

        # Autoplace packs every unlocked ``in`` member for this can (outside
        # first, then already-inside). Cluster membership already put the
        # whole RF/PA/switch chain on one can; packing must seat them, not
        # skip "already legal" poses that left the board scrambled.
        to_place = list(outside) + [r for r in inside if r not in outside]
        if not to_place:
            continue
        if ctx is None:
            _note(f"{can_ref}: seating geometry unavailable; left RF parts in place")
            continue
        outside_set = set(outside)
        member_modes = {
            ref: ('placing' if ref in outside_set else 'reorienting')
            for ref in to_place
        }
        # Vacate every unlocked RF ``in`` member (all cans): a pile of the
        # wrong front-end currently inside this zone must not block seating.
        all_can_refs = {str(r['ref']) for r in suggestion.cans}
        fixed = _collect_fixed_in_can(
            pcb, zone, side, set(scan_refs), can_ref,
            can_refs=all_can_refs)
        seat_jobs.append({
            'zone': zone, 'side': side, 'to_place': to_place,
            'fixed': fixed, 'member_modes': member_modes,
        })

    progress_state = {'i': 0, 'total': sum(len(j['to_place']) for j in seat_jobs)}
    if progress and progress_state['total'] == 0:
        _report_progress(
            progress,
            'No RF components need placing or reorienting',
            index=len(scan_refs), total=len(scan_refs) or 1)
    elif progress and progress_state['total'] > 0:
        _report_progress(
            progress,
            f"Seating {progress_state['total']} RF component(s)",
            index=0, total=progress_state['total'])

    vacate_refs = set(scan_refs)
    antenna_pt = _antenna_port_point(pcb)
    for job in seat_jobs:
        packed = _pack_members(
            ctx, pcb, job['zone'], job['side'], job['to_place'], job['fixed'],
            wall_gap_mm, step,
            progress=progress,
            member_modes=job['member_modes'],
            progress_state=progress_state,
            vacate=vacate_refs,
            antenna_pt=antenna_pt,
            rf_session=rf_session,
            board_path=board_path)
        to_place = job['to_place']
        for ref in to_place:
            pose = packed.get(ref)
            fp = pcb.footprints.get(ref)
            if pose is None or fp is None:
                continue
            ox, oy, orot = fp.x, fp.y, float(fp.rotation or 0)
            nx, ny, nrot = pose
            if (abs(ox - nx) < _POSE_EPS and abs(oy - ny) < _POSE_EPS
                    and abs(orot - nrot) < 0.5):
                continue
            placements.append({
                'reference': ref,
                'new_x': round(nx, 4),
                'new_y': round(ny, 4),
                'new_rotation': round(nrot, 4),
            })
    return placements


def auto_place_enabled(pcb_path: Optional[str],
                       requested: Optional[bool] = None) -> bool:
    """Whether RF can seating may run.

    An explicit ``requested`` (the CLI ``--place``, the RF tab checkbox) wins
    when True. Otherwise the ``auto_place_cans`` key of the board's
    ``rf_rules.toml`` decides, and it is off when the file or key is absent.
    """
    if requested:
        return True
    from rf_nets import load_rf_rules_file, rf_rules_path
    path = rf_rules_path(pcb_path)
    if not path:
        return False
    _classes, settings = load_rf_rules_file(path)
    return bool(settings.get('auto_place_cans', False))


def seat_rf_cans(
    input_file: str,
    output_file: str,
    *,
    interior_height_mm: float,
    source: str,
    net_pattern: str = DEFAULT_NET_PATTERN,
    write_brief: bool = True,
    brief_path: Optional[str] = None,
    pitch_mm: float = 2.0,
    dry_run: bool = False,
    progress: Optional[ProgressCallback] = None,
    netlist_pcb_path: Optional[str] = None,
    sheet_can_membership: Optional[bool] = None,
    rf_surrogate: bool = False,
) -> dict:
    """Suggest cans, optionally write the brief, and seat RF members in cans.

    ``netlist_pcb_path`` is the project board when ``input_file`` is a staged
    temp snapshot (so the sibling ``.net`` is still found). Returns a summary
    dict (cans, placements, brief path, notes).
    ``sheet_can_membership`` follows ``suggest_cans`` (None = ``rf_rules.toml``).
    """
    from kicad_parser import parse_kicad_pcb

    _report_progress(progress, 'Detecting shield cans and RF members',
                     index=0, total=1)
    pcb = parse_kicad_pcb(input_file)
    pcb.source_path = input_file
    sug = suggest_cans(
        pcb, interior_height_mm=interior_height_mm, source=source,
        net_pattern=net_pattern, pcb_path=input_file,
        netlist_pcb_path=netlist_pcb_path,
        sheet_can_membership=sheet_can_membership)
    _report_progress(
        progress,
        f"Found {len(sug.cans)} can(s), {len(sug.rf_refs)} RF part(s)",
        index=1, total=1)
    summary = {
        'cans': sug.cans,
        'rf_refs': sug.rf_refs,
        'outside_refs': sug.outside_refs,
        'notes': sug.notes,
        'brief': None,
        'placements': [],
        'output': None,
    }
    brief = None
    if write_brief and sug.cans:
        brief = write_brief_cans(input_file, sug.cans, brief_path=brief_path)
        summary['brief'] = brief
    rf_session = None
    if rf_surrogate:
        from rf_score import ScoreSession, require_model
        rf_session = ScoreSession(require_model())
    placements = proposed_placements(
        pcb, sug, pitch_mm=pitch_mm, progress=progress,
        rf_session=rf_session, board_path=input_file)
    summary['placements'] = placements
    if rf_session is not None:
        rf_session.print_summary()
    if dry_run or not placements:
        return summary
    # placement writer lives under py_placer
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    placer = os.path.join(root, 'py_placer')
    if placer not in __import__('sys').path:
        __import__('sys').path.insert(0, placer)
    from placement.writer import write_placed_output
    tmp_out = f'{output_file}.{os.getpid()}.tmp'
    write_placed_output(input_file, tmp_out, placements, pcb_data=pcb)
    os.replace(tmp_out, output_file)
    summary['output'] = output_file
    return summary
