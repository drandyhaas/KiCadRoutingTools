"""RF width from the board rules, and the GND layer that makes 50 ohm.

Used only when the board's own .kicad_dru or net class sets both a width
and a clearance for the RF net. Boards without that rule keep the
calculated geometry.
"""
from __future__ import annotations

import math
import os
import re
import subprocess
from typing import Dict, List, Optional, Sequence, Tuple

CLEAR_EXTRA_MM = 0.25
Z0_TOL = 0.10
FENCE_PITCH_MM = 3.0


def _dru_path(pcb_path: str) -> str:
    return os.path.splitext(pcb_path)[0] + '.kicad_dru'


def _mm(text: str) -> Optional[float]:
    m = re.search(r'([0-9.]+)\s*mm', text)
    return float(m.group(1)) if m else None


def _dru_rules(pcb_path: str) -> List[str]:
    path = _dru_path(pcb_path)
    if not os.path.isfile(path):
        return []
    try:
        text = open(path, encoding='utf-8').read()
    except OSError:
        return []
    return re.findall(r'\(rule\b.*?(?=\n\(rule\b|\Z)', text, re.S)


def _class_in_condition(condition: str, class_name: str) -> bool:
    if not class_name:
        return False
    return (f"'{class_name}'" in condition) or (f'"{class_name}"' in condition)


def dru_width_clearance(pcb_path: str, class_name: str) -> Tuple[Optional[float], Optional[float], Optional[float]]:
    """(outside width, outside clearance, inside neck min) from .kicad_dru."""
    width = clearance = neck = None
    for rule in _dru_rules(pcb_path):
        cond_m = re.search(r'\(condition\s+"([^"]*)"\)', rule)
        cond = cond_m.group(1) if cond_m else ''
        if class_name and cond and not _class_in_condition(cond, class_name):
            continue
        outside = 'intersectsCourtyard' not in cond or '!A.intersectsCourtyard' in cond or '!B.intersectsCourtyard' in cond
        inside = 'intersectsCourtyard' in cond and '!A.intersectsCourtyard' not in cond and '&& A.intersectsCourtyard' in cond
        wm = re.search(r'\(constraint\s+track_width\s+\(min\s+([^)]+)\)(?:\s+\(opt\s+([^)]+)\))?', rule)
        if wm:
            opt = _mm(wm.group(2) or '') if wm.group(2) else None
            mn = _mm(wm.group(1))
            if inside and mn:
                neck = mn if neck is None else min(neck, mn)
            elif outside and (opt or mn):
                width = opt or mn
        cm = re.search(r'\(constraint\s+clearance\s+\(min\s+([^)]+)\)', rule)
        if cm and outside and 'intersectsCourtyard' in cond and '!A.intersectsCourtyard' in cond:
            clearance = _mm(cm.group(1))
        elif cm and not cond:
            clearance = clearance or _mm(cm.group(1))
    return width, clearance, neck


def net_class_name(pcb_path: str, net_name: str) -> str:
    from design_rules import netclass_pattern_matches
    from list_nets import read_design_rules
    dr = read_design_rules(pcb_path)
    assigned = (dr.get('assignments') or {}).get(net_name)
    if assigned:
        return assigned
    hits = []
    bare = net_name[1:] if net_name.startswith('/') else net_name
    for pattern, cname in dr.get('patterns') or ():
        if (netclass_pattern_matches(pattern, net_name)
                or netclass_pattern_matches(pattern, bare)):
            hits.append(cname)
    nond = [c for c in hits if c and c != 'Default']
    return nond[-1] if nond else (hits[-1] if hits else 'Default')


def board_width_gap(pcb_path: str, net_name: str) -> Optional[dict]:
    """Board width and clearance when both are set. None: no RF width rule."""
    from list_nets import read_design_rules
    cname = net_class_name(pcb_path, net_name)
    dru_w, dru_c, neck = dru_width_clearance(pcb_path, cname)
    dr = read_design_rules(pcb_path)
    cls = (dr.get('classes') or {}).get(cname) or {}
    width = dru_w
    clearance = dru_c
    if width is None and cname != 'Default' and cls.get('track_width'):
        width = float(cls['track_width'])
    if clearance is None and cname != 'Default' and cls.get('clearance'):
        clearance = float(cls['clearance'])
    if not width or not clearance:
        return None
    return {
        'class_name': cname,
        'width_mm': float(width),
        'clearance_mm': float(clearance),
        'neck_min_mm': float(neck) if neck else 0.0,
    }


def dielectric_between(pcb, layer_a: str, layer_b: str) -> Tuple[float, float]:
    """Dielectric height and thickness-weighted Er between two copper layers."""
    stack = list(pcb.board_info.stackup or [])
    names = [L.name for L in stack]
    if layer_a not in names or layer_b not in names:
        return 0.0, 4.5
    i, j = names.index(layer_a), names.index(layer_b)
    if i > j:
        i, j = j, i
    h = 0.0
    er_h = 0.0
    for L in stack[i + 1:j]:
        if L.layer_type == 'copper':
            continue
        th = float(L.thickness or 0.0)
        if th <= 0:
            continue
        er = float(L.epsilon_r or 0.0) or 4.5
        h += th
        er_h += th * er
    return h, (er_h / h if h else 4.5)


def copper_thickness(pcb, layer: str) -> float:
    for L in pcb.board_info.stackup or []:
        if L.name == layer and L.layer_type == 'copper':
            return float(L.thickness or 0.035)
    return 0.035


def impedance_at_width(pcb, signal: str, reference: str, width: float) -> float:
    from impedance import microstrip_z0
    h, er = dielectric_between(pcb, signal, reference)
    if h <= 0 or width <= 0:
        return 0.0
    return float(microstrip_z0(width, h, copper_thickness(pcb, signal), er))


def choose_reference(pcb, signal: str, width: float, z0_target: float) -> Optional[dict]:
    """Nearest copper layer whose impedance at ``width`` is within 10% of target."""
    copper = list(pcb.board_info.copper_layers or [])
    if signal not in copper:
        return None
    si = copper.index(signal)
    candidates = []
    for ref in copper:
        if ref == signal:
            continue
        z0 = impedance_at_width(pcb, signal, ref, width)
        if z0 <= 0:
            continue
        if abs(z0 - z0_target) <= Z0_TOL * z0_target + 1e-9:
            candidates.append((abs(copper.index(ref) - si), ref, z0))
    if not candidates:
        return None
    candidates.sort()
    _dist, ref, z0 = candidates[0]
    ri = copper.index(ref)
    lo, hi = (si, ri) if si < ri else (ri, si)
    between = copper[lo + 1:hi]
    nearest = copper[si + 1] if ri > si and si + 1 < len(copper) else (
        copper[si - 1] if si > 0 else None)
    return {
        'reference': ref,
        'z0': z0,
        'between': between,
        'nearest': nearest,
        'cleared': bool(between),
    }


def apply_board_geometry(pcb, pcb_path: str, census, geom_by_class: dict) -> Dict[str, dict]:
    """Override calculated geometry when the board sets RF width and clearance.

    Returns {net name: decision}. A net with a board width and no 50 ohm
    layer is recorded with reference None.
    """
    decisions = {}
    for rf in census.nets:
        rule = board_width_gap(pcb_path, rf.name)
        if rule is None:
            continue
        geom = geom_by_class.get(rf.class_name) or {}
        signal = (pcb.board_info.copper_layers or ['F.Cu'])[0]
        choice = choose_reference(pcb, signal, rule['width_mm'], rf.rules.impedance or 50.0)
        for layer, g in geom.items():
            g.width_mm = rule['width_mm']
            g.gap_mm = rule['clearance_mm']
            g.board_rule = True
            g.neck_min_mm = rule['neck_min_mm']
            if choice:
                # Reference is chosen for the layer the track is on. Outer
                # faces use the same stack walk from that face.
                local = choose_reference(
                    pcb, layer, rule['width_mm'], rf.rules.impedance or 50.0)
                if local:
                    g.reference_layer = local['reference']
                    g.between_layers = tuple(local['between'])
                    g.z0 = local['z0']
                    g.dielectric_height_mm = dielectric_between(
                        pcb, layer, local['reference'])[0]
        decisions[rf.name] = {
            'width_mm': rule['width_mm'],
            'gap_mm': rule['clearance_mm'],
            'neck_min_mm': rule['neck_min_mm'],
            'class_name': rule['class_name'],
            'reference': None if choice is None else choice['reference'],
            'z0': None if choice is None else choice['z0'],
            'between': [] if choice is None else list(choice['between']),
            'signal': signal,
        }
        if choice is None:
            print(f"RF net {rf.name}: width={rule['width_mm']:.3f} mm; "
                  f"no layer gives {rf.rules.impedance or 50:g} ohm at that width; "
                  f"left unrouted")
        else:
            print(f"RF net {rf.name}: width={rule['width_mm']:.3f} mm  "
                  f"gap={rule['clearance_mm']:.3f} mm  "
                  f"reference={choice['reference']}  "
                  f"Z0={choice['z0']:.2f} ohm")
    return decisions


def _outline(pcb) -> List[Tuple[float, float]]:
    rings = [r for r in (pcb.board_info.board_outlines or []) if len(r) >= 3]
    if rings:
        return [(float(x), float(y)) for x, y in rings[0]]
    outline = pcb.board_info.board_outline or []
    if len(outline) >= 3:
        return [(float(x), float(y)) for x, y in outline]
    b = pcb.board_info.board_bounds
    if not b:
        return []
    return [(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])]


def _append_sexpr(path: str, blocks: Sequence[str]) -> None:
    if not blocks:
        return
    with open(path, encoding='utf-8') as fh:
        text = fh.read()
    last = text.rfind(')')
    if last < 0:
        raise RuntimeError(f'no closing parenthesis in {path}')
    text = text[:last] + '\n' + '\n'.join(blocks) + '\n' + text[last:]
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text)


def _layer_has_gnd(pcb, layer: str, gnd_name: str) -> bool:
    for z in pcb.zones or []:
        if getattr(z, 'layer', None) != layer and layer not in (getattr(z, 'layers', None) or []):
            continue
        if getattr(z, 'keepout', False):
            continue
        name = getattr(z, 'net_name', None) or ''
        if name == gnd_name or name.upper() == 'GND':
            return True
    return False


def ensure_gnd_plane(path: str, pcb, layer: str, gnd_id: int, gnd_name: str) -> bool:
    """Add a GND zone on ``layer`` when that layer has none. Returns True if added."""
    if _layer_has_gnd(pcb, layer, gnd_name):
        return False
    outline = _outline(pcb)
    if len(outline) < 3:
        return False
    from kicad_parser import pcb_uses_name_nets
    from kicad_writer import generate_zone_sexpr
    sexpr = generate_zone_sexpr(
        gnd_id, gnd_name, layer, outline,
        clearance=0.2, use_net_name=pcb_uses_name_nets(pcb))
    _append_sexpr(path, [sexpr])
    print(f"RF: GND plane on {layer}")
    return True


def _ic_boxes(pcb) -> List[Tuple[float, float, float, float]]:
    boxes = []
    for ref, fp in (pcb.footprints or {}).items():
        raw = fp.reference or ref
        if not str(raw).startswith('U'):
            continue
        xs, ys = [], []
        for pad in fp.pads or []:
            hx = float(pad.size_x or 0) / 2.0
            hy = float(pad.size_y or 0) / 2.0
            xs.extend((pad.global_x - hx, pad.global_x + hx))
            ys.extend((pad.global_y - hy, pad.global_y + hy))
        if not xs:
            xs = [fp.x - 1.0, fp.x + 1.0]
            ys = [fp.y - 1.0, fp.y + 1.0]
        boxes.append((min(xs) - 0.4, min(ys) - 0.4, max(xs) + 0.4, max(ys) + 0.4))
    return boxes


def _pa_match_ids(pcb, pcb_path: str) -> set:
    ids = set()
    for nid, net in (pcb.nets or {}).items():
        if not net.name:
            continue
        if net_class_name(pcb_path, net.name) == 'PA_MATCH':
            ids.add(nid)
    return ids


def _protected(x, y, boxes, pcb, pa_ids) -> bool:
    for x0, y0, x1, y1 in boxes:
        if x0 <= x <= x1 and y0 <= y <= y1:
            return True
    for nid in pa_ids:
        for pad in pcb.pads_by_net.get(nid, []) or []:
            if math.hypot(x - pad.global_x, y - pad.global_y) <= max(pad.size_x, pad.size_y) / 2.0 + 0.4:
                return True
    for seg in pcb.segments or []:
        if seg.net_id not in pa_ids or getattr(seg, 'graphic', False):
            continue
        # distance to segment
        dx, dy = seg.end_x - seg.start_x, seg.end_y - seg.start_y
        L2 = dx * dx + dy * dy
        if L2 <= 1e-12:
            d = math.hypot(x - seg.start_x, y - seg.start_y)
        else:
            t = max(0.0, min(1.0, ((x - seg.start_x) * dx + (y - seg.start_y) * dy) / L2))
            d = math.hypot(x - (seg.start_x + t * dx), y - (seg.start_y + t * dy))
        if d <= seg.width / 2.0 + 0.4:
            return True
    return False


def _strip_polygon(seg, half: float) -> List[Tuple[float, float]]:
    dx, dy = seg.end_x - seg.start_x, seg.end_y - seg.start_y
    length = math.hypot(dx, dy)
    if length < 1e-6:
        return []
    ux, uy = dx / length, dy / length
    px, py = -uy, ux
    x0, y0, x1, y1 = seg.start_x, seg.start_y, seg.end_x, seg.end_y
    return [
        (x0 + px * half - ux * half, y0 + py * half - uy * half),
        (x1 + px * half + ux * half, y1 + py * half + uy * half),
        (x1 - px * half + ux * half, y1 - py * half + uy * half),
        (x0 - px * half - ux * half, y0 - py * half - uy * half),
    ]


def _clip_strip(seg, half, boxes, pcb, pa_ids) -> List[List[Tuple[float, float]]]:
    """Strip pieces whose centre is not under an IC or a PA_MATCH net."""
    dx, dy = seg.end_x - seg.start_x, seg.end_y - seg.start_y
    length = math.hypot(dx, dy)
    if length < 0.05:
        return []
    n = max(1, int(math.ceil(length / 0.4)))
    pieces = []
    run = None
    for k in range(n + 1):
        t = k / n
        x = seg.start_x + t * dx
        y = seg.start_y + t * dy
        blocked = _protected(x, y, boxes, pcb, pa_ids)
        if not blocked:
            if run is None:
                run = [k, k]
            else:
                run[1] = k
        elif run is not None:
            pieces.append(run)
            run = None
    if run is not None:
        pieces.append(run)
    out = []
    for a, b in pieces:
        if b <= a:
            continue
        t0, t1 = a / n, b / n
        fake = type(seg)(
            start_x=seg.start_x + t0 * dx, start_y=seg.start_y + t0 * dy,
            end_x=seg.start_x + t1 * dx, end_y=seg.start_y + t1 * dy,
            width=seg.width, layer=seg.layer, net_id=seg.net_id)
        poly = _strip_polygon(fake, half)
        if poly:
            out.append(poly)
    return out


def clear_between_layers(path, pcb, pcb_path, census, decisions, thermal_bottom: bool) -> List[dict]:
    """Copper-pour keepouts on the layers between each RF track and its reference.

    Returns the cleared strips, for the fence.
    """
    from kicad_parser import pcb_uses_name_nets
    from kicad_writer import generate_keepout_zone_sexpr
    from thermal_bottom import thermal_layer
    boxes = _ic_boxes(pcb)
    pa_ids = _pa_match_ids(pcb, pcb_path)
    thermal = thermal_layer(pcb) if thermal_bottom else None
    use_names = pcb_uses_name_nets(pcb)
    blocks = []
    strips = []
    rf_ids = {n.net_id: n.name for n in census.nets}
    for seg in pcb.segments or []:
        if seg.net_id not in rf_ids or getattr(seg, 'graphic', False):
            continue
        dec = decisions.get(rf_ids[seg.net_id])
        if not dec or not dec.get('between'):
            continue
        # Between-layers are those between THIS track's layer and the
        # reference chosen for that layer.
        local = choose_reference(pcb, seg.layer, dec['width_mm'], 50.0)
        between = list(local['between']) if local else list(dec['between'])
        if thermal:
            between = [L for L in between if L != thermal]
        if not between:
            continue
        half = (seg.width + 2.0 * dec['gap_mm'] + 2.0 * CLEAR_EXTRA_MM) / 2.0
        for poly in _clip_strip(seg, half, boxes, pcb, pa_ids):
            name = f"rf-clear-{rf_ids[seg.net_id]}"
            blocks.append(generate_keepout_zone_sexpr(
                between, poly, name, use_net_name=use_names))
            strips.append({'poly': poly, 'layers': between, 'half': half, 'seg': seg})
    if blocks:
        _append_sexpr(path, blocks)
        print(f"RF: cleared {len(blocks)} strip(s) on the layers between the track and its reference")
    return strips


def refill_zones(path: str) -> None:
    """Refill zones with KiCad and save the filled board."""
    cmd = ['kicad-cli', 'pcb', 'drc', '--refill-zones', '--save-board',
           '--format', 'json', '--output', path + '.drc.json', path]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode not in (0, 5) and not os.path.isfile(path):
        raise RuntimeError(proc.stderr or proc.stdout or 'zone refill failed')
    # kicad-cli returns non-zero when DRC finds items; the refill still saved.
    if proc.returncode not in (0, 5):
        # Still accept a saved board; a later grade reports real failures.
        if 'Saved' not in (proc.stdout or '') and proc.returncode != 0:
            print(f"RF: zone refill exit {proc.returncode}")
            if proc.stderr:
                print(proc.stderr)


def fence_cleared_strips(pcb, strips, gnd_id, via_size, via_drill, clearance) -> list:
    """GND vias along both edges of each cleared strip, pitch 3 mm or less."""
    if gnd_id is None or not strips:
        return []
    placed = []
    existing = [(v.x, v.y, v.size) for v in (pcb.vias or [])]
    pitch = FENCE_PITCH_MM
    offset_extra = via_size / 2.0 + clearance
    for strip in strips:
        seg = strip['seg']
        dx, dy = seg.end_x - seg.start_x, seg.end_y - seg.start_y
        length = math.hypot(dx, dy)
        if length < 0.2:
            continue
        ux, uy = dx / length, dy / length
        px, py = -uy, ux
        half = strip['half'] + offset_extra
        n = max(1, int(math.ceil(length / pitch)))
        for side in (-1.0, 1.0):
            for k in range(n + 1):
                t = k / n
                x = seg.start_x + t * dx + side * px * half
                y = seg.start_y + t * dy + side * py * half
                if any(math.hypot(x - vx, y - vy) < (via_size + vs) / 2.0 + clearance
                       for vx, vy, vs in existing):
                    continue
                placed.append({
                    'x': x, 'y': y, 'size': via_size, 'drill': via_drill,
                    'layers': [pcb.board_info.copper_layers[0],
                               pcb.board_info.copper_layers[-1]],
                    'net_id': gnd_id,
                    'via_type': 'through',
                })
                existing.append((x, y, via_size))
    return placed


def grade_chosen_reference(pcb, rf, decision) -> List[str]:
    """Reference-plane reasons against the chosen layer, not the nearest."""
    if not decision or not decision.get('reference'):
        return []
    from reference_plane import FillReader, _Holes, _zone_clearance
    reader = FillReader(pcb)
    ref = decision['reference']
    between = decision.get('between') or []
    segs = [s for s in pcb.segments if s.net_id == rf.net_id and not getattr(s, 'graphic', False)]
    reasons = []
    missing = 0.0
    uncleared = 0.0
    boxes = _ic_boxes(pcb)
    clr = {}
    for z in getattr(pcb, 'zones', None) or ():
        clr[z.layer] = max(clr.get(z.layer, 0.0), _zone_clearance(z))
    holes = {}

    def holes_on(layer):
        if layer not in holes:
            holes[layer] = _Holes(pcb, layer, clr.get(layer, 0.0))
        return holes[layer]

    for seg in segs:
        length = math.hypot(seg.end_x - seg.start_x, seg.end_y - seg.start_y)
        if length < 0.05:
            continue
        n = max(2, int(length / 0.4))
        local = choose_reference(pcb, seg.layer, decision['width_mm'], 50.0)
        layer_ref = local['reference'] if local else ref
        layer_between = local['between'] if local else between
        for k in range(n + 1):
            t = k / n
            x = seg.start_x + t * (seg.end_x - seg.start_x)
            y = seg.start_y + t * (seg.end_y - seg.start_y)
            names = reader.nets_at(layer_ref, [x], [y])
            got = str(names[0]).upper() if names and names[0] else ''
            if got not in ('GND', 'GNDA') and not got.endswith('GND'):
                # A void inside one via, hole or pad clearance is not a split
                # in the reference plane (reference_plane.py).
                if not holes_on(layer_ref).one_covers([(x, y)], 0.0):
                    missing += length / n
            under_ic = any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in boxes)
            if under_ic:
                continue
            for layer in layer_between:
                got = reader.nets_at(layer, [x], [y])
                if got and got[0]:
                    uncleared += length / n
                    break
    if missing > 0.2:
        reasons.append(
            f"{missing:.3f} mm of track has no GND copper on reference {ref}")
    if uncleared > 0.2:
        reasons.append(
            f"{uncleared:.3f} mm of track still has copper on a layer between "
            f"the track and reference {ref}")
    return reasons


def point_in_ic(pcb, x, y) -> bool:
    return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in _ic_boxes(pcb))
