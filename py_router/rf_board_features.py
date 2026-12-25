"""KiCad-board features for the published RF surrogate.

Definitions are the dataset file ``feature_definitions.md``
(Supermag/rf-surrogate-openems). Board extraction follows the KiCad
extractor rules in that file, not ``impedance.py`` and not the campaign
recipe constants.

A missing or null value stays null in ``features.json``. The published
scorer turns that null into 0.0. This module does not invent
``width_mm``: the KiCad extractor does not write it.

``inductor_pair_min_angle_deg`` and ``pa_to_match_mm`` are model inputs
that ``feature_definitions.md`` does not spell out. They are filled with
the same rules as the named extractor ``features_from_pcb`` that wrote
the reannotated sample rows.
"""
from __future__ import annotations

import json
import math
from typing import Dict, List, Mapping, Optional, Sequence, Tuple

C0_MM_S = 299792458000.0
ER_EFF_DEFAULT = 3.55
Z_HEIGHT_MM = 1.6
Z_ER = 4.4
Z50_WIDTH_MM = 0.3
RETURN_VIA_NEAR_MM = 3.0
PATH_SAMPLES = 24
BEND_COS_MAX = 0.95
STUB_GAP_MM = 0.05
STEP_NEAR_MM = 1.5
PAD_Z_FACTOR = 0.7
VIA_Z_DELTA_OHM = 15.0
Z_STEP_SMALL_OHM = 0.5
Z_STEP_LARGE_OHM = 5.0
NO_VIA_SENTINEL_MM = 999.0

#: Ideal |S11| table from feature_definitions.md. A real board uses this
#: table once a band string is known. It is not computed from copper.
IDEAL_S11 = {
    'VHF': {'145': 0.68287054869476, '870': 0.9999999871505357},
    'UHF': {'145': 0.9903576479755712, '870': 0.8732454109888759},
    'VHF+UHF': {'145': 0.9903576479755712, '870': 0.8732454109888759},
}


class _Foot:
    __slots__ = ('ref', 'x', 'y', 'rot')

    def __init__(self, ref: str, x: float, y: float, rot: float):
        self.ref = ref
        self.x = float(x)
        self.y = float(y)
        self.rot = float(rot)


def band_key(band: str) -> str:
    """Map a band string the way the published scorer does."""
    b = (band or '').upper()
    if 'VHF' in b and 'UHF' not in b:
        return 'VHF'
    if 'VHF' in b and 'UHF' in b:
        return 'VHF+UHF'
    return 'UHF'


def band_features(band: Optional[str]) -> Dict[str, Optional[float]]:
    """``band_covers_*`` and ``abs_S11_ideal_*`` from a known band string.

    An absent band leaves every key null. The frequency of an RF class is
    not treated as a band string.
    """
    if not band:
        return {
            'band_covers_145': None,
            'band_covers_870': None,
            'abs_S11_ideal_145': None,
            'abs_S11_ideal_870': None,
        }
    key = band_key(band)
    ideal = IDEAL_S11[key]
    return {
        'band_covers_145': 1.0 if key in ('VHF', 'VHF+UHF') else 0.0,
        'band_covers_870': 1.0 if key in ('UHF', 'VHF+UHF') else 0.0,
        'abs_S11_ideal_145': float(ideal['145']),
        'abs_S11_ideal_870': float(ideal['870']),
    }


def _dist(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _seg_len(s: Mapping) -> float:
    return math.hypot(float(s['x2']) - float(s['x1']),
                      float(s['y2']) - float(s['y1']))


def _point_to_seg(px: float, py: float, s: Mapping) -> float:
    x1, y1 = float(s['x1']), float(s['y1'])
    x2, y2 = float(s['x2']), float(s['y2'])
    dx, dy = x2 - x1, y2 - y1
    length2 = dx * dx + dy * dy
    if length2 < 1e-18:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / length2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def _sample_path_points(segments: Sequence[Mapping], n: int = PATH_SAMPLES
                        ) -> List[Tuple[float, float]]:
    if not segments:
        return []
    lengths = [_seg_len(s) for s in segments]
    total = sum(lengths) or 1e-9
    pts: List[Tuple[float, float]] = []
    for k in range(n):
        target = (k + 0.5) / n * total
        acc = 0.0
        for s, length in zip(segments, lengths):
            if acc + length >= target or s is segments[-1]:
                t = 0.0 if length < 1e-12 else (target - acc) / length
                t = max(0.0, min(1.0, t))
                pts.append((
                    float(s['x1']) + t * (float(s['x2']) - float(s['x1'])),
                    float(s['y1']) + t * (float(s['y2']) - float(s['y1'])),
                ))
                break
            acc += length
    return pts


def z_proxy(width_mm: float, h_mm: float = Z_HEIGHT_MM, er: float = Z_ER
            ) -> float:
    """Microstrip Z proxy used by the KiCad extractor. Not impedance.py."""
    w = max(float(width_mm), 0.05)
    u = w / h_mm
    if u <= 1:
        z = (60.0 / math.sqrt(er)) * math.log(8.0 / u + 0.25 * u)
    else:
        z = ((120.0 * math.pi / math.sqrt(er))
             / (u + 1.393 + 0.667 * math.log(u + 1.444)))
    return float(z)


def _beta_rad_per_mm(f_hz: float, er_eff: float = ER_EFF_DEFAULT) -> float:
    lam_mm = C0_MM_S / (float(f_hz) * math.sqrt(er_eff))
    return 2.0 * math.pi / max(lam_mm, 1e-12)


def _gamma_step(z_a: float, z_b: float) -> float:
    za, zb = max(float(z_a), 1.0), max(float(z_b), 1.0)
    return abs((zb - za) / (zb + za + 1e-12))


def _ordered_through_polyline(through: Sequence[Mapping]) -> List[dict]:
    """Path order used by the KiCad extractor for impedance-step features.

    ``feature_definitions.md`` says the extractor orders through segments
    and does not restate the order. The named extractor starts at the
    leftmost endpoint and walks nearest unused endpoints.
    """
    if not through:
        return []
    unused = [dict(s) for s in through]
    best_i, best_x, flip = 0, 1e99, False
    for i, s in enumerate(unused):
        for fl, x in ((False, float(s['x1'])), (True, float(s['x2']))):
            if x < best_x:
                best_i, best_x, flip = i, x, fl
    ordered = []
    cur = unused.pop(best_i)
    if flip:
        cur = {**cur, 'x1': cur['x2'], 'y1': cur['y2'],
               'x2': cur['x1'], 'y2': cur['y1']}
    ordered.append(cur)
    tip = (float(cur['x2']), float(cur['y2']))
    while unused:
        j_best, d_best, flip_best = 0, 1e99, False
        for j, s in enumerate(unused):
            d1 = _dist(tip, (float(s['x1']), float(s['y1'])))
            d2 = _dist(tip, (float(s['x2']), float(s['y2'])))
            if d1 < d_best:
                j_best, d_best, flip_best = j, d1, False
            if d2 < d_best:
                j_best, d_best, flip_best = j, d2, True
        s = unused.pop(j_best)
        if flip_best:
            s = {**s, 'x1': s['x2'], 'y1': s['y2'],
                 'x2': s['x1'], 'y2': s['y1']}
        ordered.append(s)
        tip = (float(s['x2']), float(s['y2']))
    return ordered


def _median_width(widths: Sequence[float]) -> float:
    """Extractor median: the upper middle width when the count is even."""
    ordered = sorted(widths)
    return float(ordered[len(ordered) // 2])


def _net_name(pcb, net_id) -> str:
    if pcb is None:
        return ''
    net = (getattr(pcb, 'nets', None) or {}).get(net_id)
    if net is None:
        return ''
    return str(getattr(net, 'name', '') or '')


def _is_ground_via(via: Mapping) -> bool:
    net = via.get('net', '')
    if net == 0 or net == '0':
        return True
    text = str(net).upper()
    return text in ('GND', '0')


def _board_footprints(pcb) -> List[_Foot]:
    out = []
    for fp in (getattr(pcb, 'footprints', None) or {}).values():
        ref = getattr(fp, 'reference', None) or ''
        if not ref:
            continue
        out.append(_Foot(ref, fp.x, fp.y, getattr(fp, 'rotation', 0.0) or 0.0))
    return out


def _board_segments(pcb, net_id: Optional[int] = None) -> List[dict]:
    out = []
    for seg in getattr(pcb, 'segments', None) or []:
        if getattr(seg, 'graphic', False):
            continue
        if net_id is not None and int(seg.net_id) != int(net_id):
            continue
        out.append({
            'x1': float(seg.start_x),
            'y1': float(seg.start_y),
            'x2': float(seg.end_x),
            'y2': float(seg.end_y),
            'width': float(seg.width),
            'net': int(seg.net_id),
        })
    return out


def _board_vias(pcb) -> List[dict]:
    out = []
    for via in getattr(pcb, 'vias', None) or []:
        out.append({
            'x': float(via.x),
            'y': float(via.y),
            'net': _net_name(pcb, via.net_id) or int(via.net_id),
            'net_id': int(via.net_id),
        })
    return out


def routes_for_rf_net(pcb, net_id: int) -> dict:
    """RF-net copper as routes, with every board via so ground vias stay visible.

    ``feature_definitions.md`` says to pass the RF copper when it is known.
    Return-via features are defined on ground vias. A via list that held
    only the RF net would contain no ground via, and the extractor would
    then treat every remaining via as ground.
    """
    return {
        'segments': _board_segments(pcb, net_id=net_id),
        'vias': _board_vias(pcb),
    }


def _select_copper(pcb, routes: Optional[Mapping], placement: Optional[Mapping]
                   ) -> Tuple[List[dict], List[dict]]:
    routes = routes or {}
    placement = placement or {}
    route_segs = list(routes.get('segments') or [])
    route_vias = list(routes.get('vias') or [])
    gen = str(placement.get('generator_version')
              or (placement.get('family') or {}).get('generator')
              or '')
    route_gen = str(routes.get('generator') or '')
    use_routes = bool(route_segs) and (
        gen.startswith('v2') or route_gen.startswith('v2')
        or route_gen in ('v21', 'v2')
        or bool(routes.get('board_rf_copper'))
    )
    if use_routes:
        segments = route_segs
        vias = route_vias if route_vias else (_board_vias(pcb) if pcb else [])
        return segments, vias
    if pcb is None:
        return route_segs, route_vias
    segments = _board_segments(pcb) or route_segs
    vias = _board_vias(pcb) or route_vias
    return segments, vias


def _ground_vias(vias: Sequence[Mapping]) -> List[Mapping]:
    gnd = [v for v in vias if _is_ground_via(v)]
    if not gnd:
        return list(vias)
    return gnd


def reflection_features(through: Sequence[Mapping], stubs: Sequence[Mapping],
                        vias: Sequence[Mapping], footprints: Sequence[_Foot]
                        ) -> dict:
    ordered = _ordered_through_polyline(through)
    samples: List[Tuple[float, float, float, float]] = []
    acc = 0.0
    for s in ordered:
        length = _seg_len(s)
        width = float(s.get('width') or 0.3)
        z = z_proxy(width)
        x1, y1 = float(s['x1']), float(s['y1'])
        x2, y2 = float(s['x2']), float(s['y2'])
        samples.append((acc, x1, y1, z))
        samples.append((acc + 0.5 * length, 0.5 * (x1 + x2), 0.5 * (y1 + y2), z))
        acc += length
        samples.append((acc, x2, y2, z))
    cleaned: List[Tuple[float, float, float, float]] = []
    for samp in samples:
        if (not cleaned or abs(samp[0] - cleaned[-1][0]) > 1e-4
                or abs(samp[3] - cleaned[-1][3]) > 0.5):
            cleaned.append(samp)
    samples = cleaned
    path_len = acc if ordered else 0.0

    pad_pts = [(f.x, f.y) for f in footprints]
    via_pts = [(float(v['x']), float(v['y'])) for v in vias]

    def _near_any(x, y, pts) -> bool:
        return any(math.hypot(x - px, y - py) <= STEP_NEAR_MM for px, py in pts)

    pert = []
    for s_mm, x, y, z in samples:
        zz = z
        if _near_any(x, y, pad_pts):
            zz = z * PAD_Z_FACTOR
        if _near_any(x, y, via_pts):
            zz = zz + VIA_Z_DELTA_OHM
        pert.append((s_mm, x, y, zz))
    samples = pert

    dz_vals = []
    g_steps = []
    step_s = []
    pad_steps = 0
    via_steps = 0
    width_steps = 0
    for i in range(len(samples) - 1):
        s0, x0, y0, z0 = samples[i]
        s1, x1, y1, z1 = samples[i + 1]
        dz = abs(z1 - z0)
        if dz < Z_STEP_SMALL_OHM:
            continue
        dz_vals.append(dz)
        g_steps.append(_gamma_step(z0, z1))
        step_s.append(0.5 * (s0 + s1))
        mx, my = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        near_pad = (_near_any(mx, my, pad_pts) or _near_any(x0, y0, pad_pts)
                    or _near_any(x1, y1, pad_pts))
        near_via = (_near_any(mx, my, via_pts) or _near_any(x0, y0, via_pts)
                    or _near_any(x1, y1, via_pts))
        if near_pad:
            pad_steps += 1
        if near_via:
            via_steps += 1
        if dz >= Z_STEP_LARGE_OHM and not near_pad and not near_via:
            width_steps += 1
    for i in range(len(ordered) - 1):
        w0 = float(ordered[i].get('width') or 0.3)
        w1 = float(ordered[i + 1].get('width') or 0.3)
        if abs(z_proxy(w1) - z_proxy(w0)) >= Z_STEP_LARGE_OHM:
            width_steps += 1

    large = [i for i, dz in enumerate(dz_vals) if dz >= Z_STEP_LARGE_OHM]
    beta145 = _beta_rad_per_mm(145e6)
    beta435 = _beta_rad_per_mm(435e6)
    stub_len = sum(_seg_len(s) for s in stubs)

    def _mean_beta_pos(beta: float) -> Optional[float]:
        if not large or path_len <= 0:
            return None
        return float(sum(beta * step_s[i] for i in large) / len(large))

    return {
        'Z_step_count': int(sum(1 for dz in dz_vals if dz >= Z_STEP_LARGE_OHM)),
        'Z_step_largest_ohm': float(max(dz_vals)) if dz_vals else 0.0,
        'Z_step_sum_abs_ohm': float(sum(dz_vals)) if dz_vals else 0.0,
        'Gamma_step_sum_abs': float(sum(g_steps)) if g_steps else 0.0,
        'Gamma_step_max_abs': float(max(g_steps)) if g_steps else 0.0,
        'beta_l_145MHz': float(beta145 * path_len),
        'beta_l_435MHz': float(beta435 * path_len),
        'Z_step_pos_beta_l_145_mean': _mean_beta_pos(beta145),
        'Z_step_pos_beta_l_435_mean': _mean_beta_pos(beta435),
        'stub_beta_l_145MHz': float(beta145 * stub_len),
        'stub_beta_l_435MHz': float(beta435 * stub_len),
        'pad_Z_step_count': int(pad_steps),
        'via_Z_step_count': int(via_steps),
        'width_Z_step_count': int(width_steps),
    }


def features_from_board(pcb, *, routes: Optional[Mapping] = None,
                        placement: Optional[Mapping] = None,
                        band: Optional[str] = None) -> dict:
    """Fill ``features.json`` fields from a parsed KiCad board.

    ``routes`` is the RF copper when that copper is known. Without routes,
    every parsed track and via is used. Footprints are every referenced
    footprint on the board.
    """
    placement = placement or {}
    recipe = placement.get('route_recipe') or {}
    footprints = _board_footprints(pcb) if pcb is not None else []
    inductors = [f for f in footprints if f.ref.startswith('L')]
    caps = [f for f in footprints if f.ref.startswith('C')]
    ics = [f for f in footprints if f.ref.startswith('U')]

    segments, vias = _select_copper(pcb, routes, placement)
    through = [s for s in segments if s.get('kind') in (None, 'through')]
    stubs = [s for s in segments if s.get('kind') == 'stub_or_open']
    if not through and segments:
        through = list(segments)
        stubs = []

    path_len = sum(_seg_len(s) for s in through) + sum(_seg_len(s) for s in stubs)
    stub_len = sum(_seg_len(s) for s in stubs)
    stub_count = 0
    if stubs:
        stub_count = 1
        for i in range(len(stubs) - 1):
            gap = _dist((float(stubs[i]['x2']), float(stubs[i]['y2'])),
                        (float(stubs[i + 1]['x1']), float(stubs[i + 1]['y1'])))
            if gap > STUB_GAP_MM:
                stub_count += 1
    if recipe.get('add_stub') or recipe.get('n_stubs'):
        stub_count = max(stub_count, int(recipe.get('n_stubs') or 1))

    bends = 0
    by_net: Dict[object, list] = {}
    for s in through:
        by_net.setdefault(s.get('net', 0), []).append(s)
    for segs in by_net.values():
        for i in range(len(segs) - 1):
            a, c = segs[i], segs[i + 1]
            v1 = (float(a['x2']) - float(a['x1']), float(a['y2']) - float(a['y1']))
            v2 = (float(c['x2']) - float(c['x1']), float(c['y2']) - float(c['y1']))
            n1 = math.hypot(*v1) or 1.0
            n2 = math.hypot(*v2) or 1.0
            dot = (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)
            if dot < BEND_COS_MAX:
                bends += 1

    gnd_vias = _ground_vias(vias)
    c_via = []
    for cap in caps:
        if not gnd_vias:
            c_via.append(NO_VIA_SENTINEL_MM)
            continue
        c_via.append(min(math.hypot(cap.x - float(v['x']), cap.y - float(v['y']))
                         for v in gnd_vias))

    path_pts = _sample_path_points(through or segments, n=PATH_SAMPLES)
    via_dists: List[float] = []
    return_count = 0
    path_copper = through or segments
    for via in gnd_vias:
        if not path_copper:
            break
        dmin = min(_point_to_seg(float(via['x']), float(via['y']), s)
                   for s in path_copper)
        if dmin <= RETURN_VIA_NEAR_MM:
            return_count += 1
        via_dists.append(dmin)
    along_dists = []
    for px, py in path_pts:
        if not gnd_vias:
            along_dists.append(NO_VIA_SENTINEL_MM)
            continue
        along_dists.append(min(math.hypot(px - float(v['x']), py - float(v['y']))
                               for v in gnd_vias))

    pair_d = []
    pair_ang = []
    for i in range(len(inductors)):
        for j in range(i + 1, len(inductors)):
            pair_d.append(_dist((inductors[i].x, inductors[i].y),
                                (inductors[j].x, inductors[j].y)))
            dang = abs((inductors[i].rot - inductors[j].rot) % 180.0)
            pair_ang.append(min(dang, 180.0 - dang))

    # Named extractor rules for the two model keys the public definitions omit.
    pa = ics[0] if ics else (footprints[0] if footprints else None)
    match_parts = inductors[:3] + caps[:3]
    pa_match = 0.0
    if pa and match_parts:
        pa_match = min(_dist((pa.x, pa.y), (m.x, m.y)) for m in match_parts)

    if footprints:
        xs = [f.x for f in footprints]
        inout = abs(max(xs) - min(xs))
    else:
        inout = 0.0

    widths = [float(s['width']) for s in segments if s.get('width')]
    w_err = 0.0
    z_vals: List[float] = []
    if widths:
        med = _median_width(widths)
        w_err = abs(med - Z50_WIDTH_MM) / Z50_WIDTH_MM
        z_vals = [z_proxy(w) for w in widths]

    broken = bool(recipe.get('broken_ground'))
    pour_gap = 1.0 if broken else 0.0
    if broken or not along_dists:
        gap_under = NO_VIA_SENTINEL_MM
    else:
        gap_under = float(sum(along_dists) / len(along_dists))

    shunt_min = min(c_via) if c_via else None
    if recipe.get('shunt_via_offset_mm') is not None:
        shunt_min = float(recipe['shunt_via_offset_mm'])

    closest_ll = min(pair_d) if pair_d else None
    refl = reflection_features(through or segments, stubs, vias, footprints)

    z_mean = (sum(z_vals) / len(z_vals)) if z_vals else None
    if z_vals and len(z_vals) > 1:
        z_std = math.sqrt(sum((z - z_mean) ** 2 for z in z_vals) / len(z_vals))
    elif z_vals:
        z_std = 0.0
    else:
        z_std = None

    out = {
        'band': band,
        'rf_path_length_mm': path_len,
        'bend_count': bends,
        'shuntC_via_min_mm': shunt_min,
        'shuntC_via_mean_mm': (sum(c_via) / len(c_via)) if c_via else None,
        'return_via_count_along_path': return_count,
        'return_via_min_mm': min(via_dists) if via_dists else None,
        'return_via_mean_mm': ((sum(along_dists) / len(along_dists))
                               if along_dists else None),
        'ground_pour_gap_under_rf': gap_under,
        'closest_LL_spacing_mm': closest_ll,
        'stub_length_total_mm': stub_len,
        'stub_count': stub_count,
        'Z_proxy_mean': z_mean,
        'Z_proxy_std': z_std,
        'Z_proxy_min': min(z_vals) if z_vals else None,
        'Z_proxy_max': max(z_vals) if z_vals else None,
        'inout_separation_mm': inout,
        'inductor_pair_min_mm': closest_ll,
        'inductor_pair_min_angle_deg': min(pair_ang) if pair_ang else None,
        'pa_to_match_mm': pa_match,
        'pour_gap_proxy': pour_gap,
        'z50_width_rel_error': w_err,
        'n_segments': len(segments),
        'n_vias': len(vias),
        'n_footprints': len(footprints),
    }
    out.update(refl)
    out.update(component_features_for_board(pcb, placement))
    return out


def features_for_rf_net(pcb, net_id: int, *, band: Optional[str] = None) -> dict:
    """Features for one RF net. Path copper is that net; vias are the board."""
    routes = routes_for_rf_net(pcb, net_id)
    routes['board_rf_copper'] = True
    return features_from_board(pcb, routes=routes, band=band)


def _mst_segments(points: Sequence[Tuple[float, float]], width: float, net_id: int
                  ) -> List[dict]:
    """Straight pad-to-pad segments of a minimum spanning tree."""
    pts = list(points)
    if len(pts) < 2:
        return []
    used = {0}
    segs = []
    while len(used) < len(pts):
        best = None
        for i in used:
            for j, pj in enumerate(pts):
                if j in used:
                    continue
                d = _dist(pts[i], pj)
                if best is None or d < best[0]:
                    best = (d, i, j)
        _d, i, j = best
        used.add(j)
        segs.append({
            'x1': float(pts[i][0]), 'y1': float(pts[i][1]),
            'x2': float(pts[j][0]), 'y2': float(pts[j][1]),
            'width': float(width),
            'net': int(net_id),
        })
    return segs


def features_from_estimated_path(pcb, net_id: int, width_mm: float, *,
                                 pad_xy: Optional[Sequence[Tuple[float, float]]] = None,
                                 band: Optional[str] = None) -> Optional[dict]:
    """Features of an estimated pad-to-pad path at ``width_mm``.

    Used before copper exists. The path is the minimum spanning tree of the
    net's pad centres. Units match ``features_for_rf_net``. Returns None
    when the net has fewer than two pads.
    """
    if pad_xy is None:
        pads = []
        net = (getattr(pcb, 'nets', None) or {}).get(net_id)
        for pad in (getattr(net, 'pads', None) or []):
            pads.append((float(pad.global_x), float(pad.global_y)))
        pad_xy = pads
    # Collapse pads that share a centre so a stacked pair is one node.
    uniq = []
    for pt in pad_xy:
        if not any(_dist(pt, q) < 1e-6 for q in uniq):
            uniq.append((float(pt[0]), float(pt[1])))
    segs = _mst_segments(uniq, width_mm, net_id)
    if not segs:
        return None
    routes = {
        'segments': segs,
        'vias': _board_vias(pcb),
        'board_rf_copper': True,
    }
    return features_from_board(pcb, routes=routes, band=band)


#: Component columns of models/v22_comp, in manifest order after the 43
#: geometry keys. Definitions are tools/v22_comp_features.py
#: legacy_component_feature_dict and tools/board_components.py.
LEGACY_COMP_FEATURE_KEYS: Tuple[str, ...] = (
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

_KIND_COUNT_KEYS = {
    'capacitor': 'comp_n_capacitor',
    'inductor': 'comp_n_inductor',
    'resistor': 'comp_n_resistor',
    'ferrite': 'comp_n_ferrite',
    'ic': 'comp_n_ic',
    'transistor': 'comp_n_transistor',
    'diode': 'comp_n_diode',
    'connector': 'comp_n_connector',
    'filter': 'comp_n_filter',
    'crystal': 'comp_n_crystal',
    'switch': 'comp_n_switch',
    'mechanical': 'comp_n_mechanical',
    'other': 'comp_n_other',
}

_KIND_RULES = (
    (r'^FB\d+', 'ferrite'),
    (r'^FL\d+', 'filter'),
    (r'^C\d+', 'capacitor'),
    (r'^L\d+', 'inductor'),
    (r'^R\d+', 'resistor'),
    (r'^U\d+', 'ic'),
    (r'^Q\d+', 'transistor'),
    (r'^D\d+', 'diode'),
    (r'^(J|P)\d+', 'connector'),
    (r'^(Y|X)\d+', 'crystal'),
    (r'^(SW|S)\d+', 'switch'),
    (r'^(H|MH|MK)\d+', 'mechanical'),
    (r'^(TP|FID)\d*', 'mechanical'),
)

_SI_UNIT = {
    'p': 1e-12,
    'n': 1e-9,
    'u': 1e-6,
    'µ': 1e-6,
    'm': 1e-3,
    'k': 1e3,
    'K': 1e3,
    'M': 1e6,
    'meg': 1e6,
    'g': 1e9,
}


def _side_of(layer: str) -> str:
    blob = (layer or '').lower()
    if blob.startswith('b') or 'bottom' in blob:
        return 'bottom'
    return 'top'


def _kind_of(reference: str, footprint: str, value: str, lib_id: str = '') -> Optional[str]:
    import re
    ref = (reference or '').strip()
    for rule, kind in _KIND_RULES:
        if re.match(rule, ref, re.I):
            return kind
    blob = f'{footprint} {value} {lib_id}'.lower()
    if 'capacitor' in blob or blob.startswith('device:c'):
        return 'capacitor'
    if 'inductor' in blob or 'ferrite' in blob:
        return 'inductor'
    if 'resistor' in blob or 'device:r' in blob:
        return 'resistor'
    if 'connector' in blob or 'sma' in blob or 'usb' in blob:
        return 'connector'
    if 'crystal' in blob or 'oscillator' in blob:
        return 'crystal'
    if 'filter' in blob or 'saw' in blob:
        return 'filter'
    if 'mounting' in blob or 'hole' in blob or 'via' in blob:
        return 'mechanical'
    if ref:
        return 'other'
    return None


def _parse_si_value(value: Optional[str], kind: Optional[str]) -> Optional[float]:
    import re
    if kind not in {'capacitor', 'inductor', 'ferrite', 'resistor'}:
        return None
    if not value:
        return None
    text = str(value).strip()
    if not text or text.upper() in {'VAL**', 'C', 'R', 'L'}:
        return None
    text = text.replace(',', '.')
    m = re.search(
        r'(?i)(?<![A-Z])(\d+(?:\.\d+)?)\s*([pnuµmkKMg]|meg)?\s*([fh]|ohm|r)?',
        text,
    )
    if not m:
        m2 = re.search(r'(?i)(\d+)([pnuµmkKMg])(\d+)', text)
        if not m2:
            return None
        whole, prefix, frac = m2.group(1), m2.group(2), m2.group(3)
        num = float(f'{whole}.{frac}')
        scale = _SI_UNIT.get(prefix, _SI_UNIT.get(prefix.lower(), 1.0) if prefix != 'M' else 1e6)
        return num * scale
    num = float(m.group(1))
    prefix = m.group(2)
    scale = 1.0
    if prefix:
        if prefix == 'M':
            scale = 1e6
        elif prefix == 'm' and kind == 'resistor':
            scale = 1e-3
        else:
            scale = _SI_UNIT.get(prefix, _SI_UNIT.get(prefix.lower(), 1.0))
    if prefix is None and kind == 'capacitor' and num >= 1:
        return None
    if prefix is None and kind == 'inductor' and num >= 1:
        return None
    return num * scale


def _rf_net_ids(pcb) -> set:
    """Net ids treated as RF on this board."""
    ids = set()
    if pcb is None:
        return ids
    from rf_nets import is_rf_net_name
    path = getattr(pcb, 'source_path', None)
    try:
        from rf_nets import collect_rf_nets
        census = collect_rf_nets(pcb, path)
        for rf in census.nets:
            ids.add(int(rf.net_id))
    except Exception:
        pass
    for nid, net in (getattr(pcb, 'nets', None) or {}).items():
        if getattr(net, 'name', None) and is_rf_net_name(net.name):
            ids.add(int(nid))
    return ids


def board_component_records(pcb) -> List[dict]:
    """Footprint records in the training writer's field names.

    A footprint is on the RF path when one of its pads sits on an RF net.
    Training samples take that membership from the chain file; a live board
    has no chain, so the net connection is the membership.
    """
    if pcb is None:
        return []
    rf_ids = _rf_net_ids(pcb)
    records = []
    for fp in (getattr(pcb, 'footprints', None) or {}).values():
        ref = getattr(fp, 'reference', None) or ''
        raw_value = (getattr(fp, 'value', None) or '').strip()
        value = None if raw_value in {'', '~'} else raw_value
        footprint = getattr(fp, 'footprint_name', None) or None
        kind = _kind_of(ref, footprint or '', value or '')
        rf_path = False
        for pad in getattr(fp, 'pads', None) or ():
            if int(getattr(pad, 'net_id', 0) or 0) in rf_ids:
                rf_path = True
                break
        records.append({
            'reference': ref or None,
            'footprint': footprint,
            'x_mm': float(fp.x),
            'y_mm': float(fp.y),
            'rotation_deg': float(fp.rotation),
            'side': _side_of(getattr(fp, 'layer', '') or ''),
            'kind': kind,
            'type': footprint,
            'value': value,
            'value_si': _parse_si_value(value, kind),
            'rf_path': bool(rf_path),
            'source': 'kicad_pcb',
        })
    return records


def _placed(parts: Sequence[Mapping]) -> List[Mapping]:
    return [p for p in parts if p.get('x_mm') is not None and p.get('y_mm') is not None]


def _mean(xs: Sequence[float]) -> float:
    return float(sum(xs) / len(xs)) if xs else 0.0


def _std(xs: Sequence[float]) -> float:
    if len(xs) < 2:
        return 0.0
    mu = _mean(xs)
    return math.sqrt(sum((x - mu) ** 2 for x in xs) / len(xs))


def _nn_mean(parts: Sequence[Mapping]) -> Optional[float]:
    pts = _placed(parts)
    if len(pts) < 2:
        return None
    if len(pts) > 250:
        pts = pts[:250]
    acc = 0.0
    for i, a in enumerate(pts):
        best = math.inf
        ax, ay = float(a['x_mm']), float(a['y_mm'])
        for j, b in enumerate(pts):
            if i == j:
                continue
            d = math.hypot(ax - float(b['x_mm']), ay - float(b['y_mm']))
            if d < best:
                best = d
        acc += best
    return acc / len(pts)


def _centroid_disp_mean(parts: Sequence[Mapping]) -> float:
    pts = _placed(parts)
    if not pts:
        return 0.0
    xs = [float(p['x_mm']) for p in pts]
    ys = [float(p['y_mm']) for p in pts]
    cx, cy = _mean(xs), _mean(ys)
    return _mean([math.hypot(x - cx, y - cy) for x, y in zip(xs, ys)])


def legacy_component_feature_dict(place: Mapping) -> Dict[str, float]:
    """v22_comp component columns, including the nearest-neighbor naming."""
    board = place.get('board_components')
    rf_parts = place.get('components')
    if not isinstance(board, list):
        board = rf_parts if isinstance(rf_parts, list) else []
    if not isinstance(rf_parts, list):
        rf_parts = [p for p in board if p.get('rf_path')]
    moves = place.get('moves_mm_deg') or {}
    out = {k: 0.0 for k in LEGACY_COMP_FEATURE_KEYS}
    out['comp_moves_n'] = float(len(moves))
    disps = []
    for mv in moves.values():
        if isinstance(mv, dict):
            disps.append(math.hypot(float(mv.get('dx') or 0.0), float(mv.get('dy') or 0.0)))
    out['comp_move_disp_mean_mm'] = _mean(disps)

    if not board:
        out['comp_board_missing'] = 1.0
        out['comp_place_missing'] = 1.0
        out['comp_value_missing_frac'] = 1.0
        out['comp_kind_missing_frac'] = 1.0
        out['comp_rf_path_missing'] = 1.0
        return out

    n = len(board)
    out['comp_n'] = float(n)
    n_value_missing = 0
    n_kind_missing = 0
    for part in board:
        if part.get('value') in (None, ''):
            n_value_missing += 1
        kind = part.get('kind')
        if not kind:
            n_kind_missing += 1
            kind = 'other'
        key = _KIND_COUNT_KEYS.get(kind, 'comp_n_other')
        out[key] += 1.0
    out['comp_value_missing_frac'] = n_value_missing / n
    out['comp_kind_missing_frac'] = n_kind_missing / n

    placed = _placed(board)
    if not placed:
        out['comp_place_missing'] = 1.0
    else:
        xs = [float(p['x_mm']) for p in placed]
        ys = [float(p['y_mm']) for p in placed]
        rots = [abs(float(p.get('rotation_deg') or 0.0)) for p in placed]
        out['comp_x_mean'] = _mean(xs)
        out['comp_y_mean'] = _mean(ys)
        out['comp_x_std'] = _std(xs)
        out['comp_y_std'] = _std(ys)
        out['comp_span_x'] = max(xs) - min(xs)
        out['comp_span_y'] = max(ys) - min(ys)
        out['comp_rot_abs_mean'] = _mean(rots)
        out['comp_rot_nonzero_frac'] = sum(1.0 for r in rots if r > 1e-6) / len(rots)
        out['comp_bottom_frac'] = sum(1.0 for p in placed if p.get('side') == 'bottom') / len(placed)
        out['comp_nn_mean_mm'] = _centroid_disp_mean(placed)

    if not rf_parts:
        out['comp_rf_path_missing'] = 1.0
        return out

    out['comp_rf_n'] = float(len(rf_parts))
    known = 0
    buckets = {'capacitor': [], 'inductor': [], 'ferrite': [], 'resistor': []}
    for part in rf_parts:
        kind = part.get('kind')
        if kind == 'capacitor':
            out['comp_rf_n_capacitor'] += 1.0
        elif kind in ('inductor', 'ferrite'):
            out['comp_rf_n_inductor'] += 1.0
        elif kind == 'resistor':
            out['comp_rf_n_resistor'] += 1.0
        si = part.get('value_si')
        if si is None:
            continue
        known += 1
        if kind in buckets:
            buckets[kind].append(float(si))
        elif kind == 'ferrite':
            buckets['inductor'].append(float(si))
    out['comp_rf_value_known_frac'] = known / len(rf_parts)
    logs = [math.log10(v) for v in buckets['capacitor'] if v is not None and v > 0.0]
    c_mean, c_min, c_max = (_mean(logs), min(logs), max(logs)) if logs else (0.0, 0.0, 0.0)
    logs = [math.log10(v) for v in (buckets['inductor'] + buckets['ferrite']) if v is not None and v > 0.0]
    l_mean, l_min, l_max = (_mean(logs), min(logs), max(logs)) if logs else (0.0, 0.0, 0.0)
    logs = [math.log10(v) for v in buckets['resistor'] if v is not None and v > 0.0]
    r_mean, r_min, r_max = (_mean(logs), min(logs), max(logs)) if logs else (0.0, 0.0, 0.0)
    out['comp_rf_C_log_mean'] = c_mean
    out['comp_rf_C_log_min'] = c_min
    out['comp_rf_C_log_max'] = c_max
    out['comp_rf_L_log_mean'] = l_mean
    out['comp_rf_L_log_min'] = l_min
    out['comp_rf_L_log_max'] = l_max
    out['comp_rf_R_log_mean'] = r_mean
    out['comp_rf_R_log_min'] = r_min
    out['comp_rf_R_log_max'] = r_max
    rf_nn = _nn_mean(rf_parts)
    out['comp_rf_nn_mean_mm'] = 0.0 if rf_nn is None else rf_nn
    return out


def component_features_for_board(pcb, placement: Optional[Mapping] = None) -> Dict[str, float]:
    """Component columns for one board.

    A placement document that already carries ``board_components`` is used
    as the writer uses it. Otherwise the live footprints supply place,
    rotation, and RF-path membership.
    """
    place = dict(placement or {})
    if not isinstance(place.get('board_components'), list):
        records = board_component_records(pcb)
        place['board_components'] = records
        if not isinstance(place.get('components'), list):
            place['components'] = [p for p in records if p.get('rf_path')]
    return legacy_component_feature_dict(place)


def write_features(path: str, feat: Mapping) -> None:
    with open(path, 'w', encoding='utf-8') as fh:
        json.dump(feat, fh, indent=2)
        fh.write('\n')


def load_json(path: str) -> dict:
    with open(path, encoding='utf-8') as fh:
        return json.load(fh)
