#!/usr/bin/env python3
"""Constraint-agreement harness (#530 section 0): does KiCad's DRC enforce the
value design_rules.DesignRules resolves?

For each fixture row a tiny synthetic board is written with a probe pair
placed at exactly KRT_resolved - EPS and again at KRT_resolved + EPS, then
`kicad-cli pcb drc --format json --severity-all` grades both. AGREEMENT is
"the -EPS probe is flagged with the expected violation type and the +EPS
probe is not". Any other outcome brackets KiCad's real threshold, which a
short bisection then reports so the row's failure names the number KiCad
actually enforces.

The rows are the tier boundaries of pcbnew/drc/drc_engine.cpp::EvalRules,
one per boundary the resolver encodes (tests/test_design_rules.py uses the
same names). This file IS the specification for that order: a boundary the
resolver gets wrong fails here against the real engine, not against a
recollection.

    python3 tests/oracle/constraint_agreement.py            # every row
    python3 tests/oracle/constraint_agreement.py --row pad_override_below_class
    python3 tests/oracle/constraint_agreement.py --keep     # keep the boards

Skips with a note (exit 0) where kicad-cli is not installed, mirroring
kicad_oracle.py; tests/test_530_constraint_agreement.py wraps it for
run_all.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from design_rules import DesignRules, RuleItem  # noqa: E402

EPS = 0.01  # mm; comfortably above KiCad's 1 nm resolution, below any fixture step
W = 0.2     # probe track width (mm)

# violation types kicad-cli reports per constraint kind
VIOLATION_TYPES = {
    'clearance': {'clearance'},
    'track_width': {'track_width'},
    'via_diameter': {'via_diameter'},
    'hole_size': {'drill_out_of_range', 'hole_size'},
    'hole_to_hole': {'hole_near_hole', 'hole_to_hole'},
    'hole_clearance': {'hole_clearance'},
    'edge_clearance': {'copper_edge_clearance'},
    'diff_pair_gap': {'diff_pair_gap_out_of_range'},
}


# --------------------------------------------------------------------------
# Board writer
# --------------------------------------------------------------------------

DEFAULT_CLASS = {
    "bus_width": 12, "clearance": 0.2, "diff_pair_gap": 0.25, "diff_pair_via_gap": 0.25,
    "diff_pair_width": 0.2, "line_style": 0, "microvia_diameter": 0.3, "microvia_drill": 0.2,
    "name": "Default", "pcb_color": "rgba(0, 0, 0, 0.000)", "priority": 2147483647,
    "schematic_color": "rgba(0, 0, 0, 0.000)", "track_width": 0.2, "via_diameter": 0.6,
    "via_drill": 0.3, "wire_width": 6,
}

NETS = {1: 'A', 2: 'B', 3: 'C'}
PAIR_NETS = {4: 'D_P', 5: 'D_N'}        # on a board with tuning profiles


def _fp(ref, x, y, net_id, net_name, pad_clearance=None, size=1.0, layer='F.Cu'):
    clr = f" (clearance {pad_clearance})" if pad_clearance is not None else ""
    return f'''
  (footprint "Probe:Pad" (layer "{layer}") (at {x} {y})
    (property "Reference" "{ref}" (at 0 -1.5 0) (layer "F.SilkS") (hide yes)
      (effects (font (size 1 1) (thickness 0.15))))
    (property "Value" "P" (at 0 1.5 0) (layer "F.Fab") (hide yes)
      (effects (font (size 1 1) (thickness 0.15))))
    (attr smd)
    (pad "1" smd rect (at 0 0) (size {size} {size}) (layers "{layer}") (net {net_id} "{net_name}"){clr})
  )'''


def write_board(path, *, segments=(), vias=(), footprints=(), rules=None, classes=None,
                patterns=(), assignments=None, dru=None, edge=(0, 0, 40, 40),
                profiles=(), severities=None):
    """segments: (x1,y1,x2,y2,width,layer,net); vias: (x,y,size,drill,net);
    footprints: dicts for _fp. rules: rules.min_* dict. classes: extra class
    dicts (Default is always complete). patterns: [(glob, class)]. profiles:
    KiCad 10 tuning profiles (`_profile`). severities: over the defaults."""
    nets = ''.join(f'\n  (net {i} "{n}")'
                   for i, n in {**NETS, **(PAIR_NETS if profiles else {})}.items())
    segs = ''.join(f'\n  (segment (start {a} {b}) (end {c} {d}) (width {w}) (layer "{l}") (net {n}))'
                   for a, b, c, d, w, l, n in segments)
    vs = ''.join(f'\n  (via (at {x} {y}) (size {s}) (drill {d}) (layers "F.Cu" "B.Cu") (net {n}))'
                 for x, y, s, d, n in vias)
    fps = ''.join(_fp(**f) for f in footprints)
    x0, y0, x1, y1 = edge
    text = f'''(kicad_pcb (version 20240108) (generator "krt_agreement") (generator_version "8.0")
  (general (thickness 1.6) (legacy_teardrops no))
  (paper "A4")
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 ""){nets}
  (gr_rect (start {x0} {y0}) (end {x1} {y1}) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts"))
{segs}{vs}{fps}
)
'''
    open(path, 'w', encoding='utf-8').write(text)
    base = os.path.splitext(path)[0]
    cls = [dict(c) for c in (classes or [])]
    if not any(c['name'] == 'Default' for c in cls):
        cls.insert(0, dict(DEFAULT_CLASS, **({'tuning_profile': ''} if profiles else {})))
    proj = {
        "board": {"design_settings": {
            "rules": {"min_clearance": 0.0, "min_track_width": 0.0, "min_via_diameter": 0.0,
                      "min_via_annular_width": 0.0, "min_through_hole_diameter": 0.0,
                      "min_hole_to_hole": 0.0, "min_hole_clearance": 0.0,
                      "min_copper_edge_clearance": 0.0, "min_connection": 0.0,
                      "min_microvia_diameter": 0.0, "min_microvia_drill": 0.0,
                      **(rules or {})},
            "rule_severities": {"track_dangling": "ignore", "unconnected_items": "ignore",
                                "lib_footprint_issues": "ignore", "lib_footprint_mismatch": "ignore",
                                "footprint_type_mismatch": "ignore", "missing_courtyard": "ignore",
                                "silk_over_copper": "ignore", "solder_mask_bridge": "ignore",
                                "footprint_filters_mismatch": "ignore",
                                **(severities or {})}}},
        "meta": {"filename": os.path.basename(base) + ".kicad_pro", "version": 1},
        # (5: KiCad 10's own; it drops a class's profile from an older one)
        "net_settings": {"classes": cls, "meta": {"version": 5 if profiles else 3},
                         "netclass_patterns": [{"pattern": p, "netclass": c} for p, c in patterns],
                         **({"netclass_assignments": assignments} if assignments else {})},
        **({"tuning_profiles": {"meta": {"version": 0},
                                "tuning_profiles_impedance_geometric": list(profiles)}}
           if profiles else {}),
    }
    json.dump(proj, open(base + ".kicad_pro", "w"), indent=2)
    dru_path = base + ".kicad_dru"
    if dru:
        open(dru_path, 'w').write("(version 1)\n" + dru + "\n")
    elif os.path.exists(dru_path):
        os.remove(dru_path)


def pcb_data_for(path):
    from tuning_profiles import names_a_profile
    nets = {**NETS, **(PAIR_NETS if names_a_profile(path) else {})}
    return SimpleNamespace(nets={i: SimpleNamespace(name=n) for i, n in nets.items()},
                           board_info=SimpleNamespace(copper_layers=['F.Cu', 'B.Cu']),
                           groups={}, source_path=path)


# --------------------------------------------------------------------------
# kicad-cli
# --------------------------------------------------------------------------

def find_kicad_cli():
    try:
        from kicad_oracle import find_kicad_cli as _f
        return _f()
    except Exception:                                          # noqa: BLE001
        return shutil.which('kicad-cli')


def kicad_violations(cli, board):
    out = board + '.drc.json'
    r = subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all',
                        '--output', out, board], capture_output=True, text=True, timeout=120)
    if not os.path.exists(out):
        raise RuntimeError(f"kicad-cli produced no report (rc={r.returncode}): {r.stderr[:300]}")
    data = json.load(open(out))
    return [(v.get('type'), v.get('description', '')) for v in data.get('violations', [])]


# --------------------------------------------------------------------------
# Rows
# --------------------------------------------------------------------------

def _pair_tracks(gap, layer='F.Cu', nets=(1, 2)):
    """Two parallel 10 mm tracks with copper-edge gap `gap`."""
    y2 = 10 + W + gap
    return [(5, 10, 15, 10, W, layer, nets[0]), (5, y2, 15, y2, W, layer, nets[1])]


def _pad_and_track(gap, pad_clearance, pad_net=1, track_net=2):
    """A 1 mm SMD pad at (10,10) with a track running below it at edge gap `gap`."""
    y = 10 + 0.5 + gap + W / 2
    return ([{'ref': 'U1', 'x': 10, 'y': 10, 'net_id': pad_net, 'net_name': NETS[pad_net],
              'pad_clearance': pad_clearance}],
            [(5, y, 15, y, W, 'F.Cu', track_net)])


def _profile(name, layers, differential=False):
    """A tuning profile as KiCad 10 stores one; layers: {layer: (width, gap)} mm."""
    return {"profile_name": name, "type": int(differential), "target_impedance": 50.0,
            "enable_time_domain_tuning": False, "via_prop_delay": 0, "via_overrides": [],
            "layer_entries": [{"signal_layer": l, "top_reference_layer": "",
                               "bottom_reference_layer": "", "delay": 0,
                               "width": round(w * 1e6), "diff_pair_gap": round(g * 1e6)}
                              for l, (w, g) in layers.items()]}


class Row:
    def __init__(self, name, kind, krt, geometry, board_kw, note='', since=0):
        self.name, self.kind, self.krt_fn, self.geometry, self.board_kw, self.note, self.since = \
            name, kind, krt, geometry, board_kw, note, since


def _rows():
    rows = []

    def add(name, kind, board_kw, krt, geometry, note='', since=0):
        rows.append(Row(name, kind, krt, geometry, board_kw, note, since))

    # -- clearance rows -------------------------------------------------
    def cl(a=1, b=2, layer='F.Cu'):
        return lambda dr: dr.resolve('clearance', dr.item_for_net(a, 'track', layer),
                                     dr.item_for_net(b, 'track', layer), layer).min

    add('netclass_alone', 'clearance',
        dict(classes=[], rules={}),
        cl(), lambda v: dict(segments=_pair_tracks(v)),
        'Default class clearance 0.2, nothing else')
    add('netclass_pairwise_max', 'clearance',
        dict(classes=[{'name': 'HV', 'clearance': 0.5, 'priority': 0}], patterns=[('A', 'HV')]),
        cl(), lambda v: dict(segments=_pair_tracks(v)),
        'net A in HV(0.5) vs net B in Default(0.2) -> max')
    add('rule_tightens_class', 'clearance',
        dict(dru='(rule "t" (constraint clearance (min 0.3mm)))'),
        cl(), lambda v: dict(segments=_pair_tracks(v)),
        'unconditioned rule 0.3 over class 0.2')
    add('rule_relaxes_below_class', 'clearance',
        dict(dru='(rule "r" (constraint clearance (min 0.12mm)))', rules={'min_clearance': 0.05}),
        cl(), lambda v: dict(segments=_pair_tracks(v)),
        'rule 0.12 below class 0.2, board min 0.05 -> the rule wins (last match)')
    add('board_min_clearance_floors_class', 'clearance',
        dict(classes=[{'name': 'T', 'clearance': 0.1, 'priority': 0}], patterns=[('A', 'T'), ('B', 'T')],
             rules={'min_clearance': 0.25}),
        cl(), lambda v: dict(segments=_pair_tracks(v)),
        'class T 0.1 (both nets) but board min_clearance 0.25 -> the board minimum floors a CLASS')
    add('board_min_clearance_vs_rule', 'clearance',
        dict(dru='(rule "r" (constraint clearance (min 0.12mm)))', rules={'min_clearance': 0.25}),
        cl(), lambda v: dict(segments=_pair_tracks(v)),
        'rule 0.12 with board min_clearance 0.25: measured on KiCad 10.0.0 the RULE wins '
        '(the post-loop floor applies to net-class values and pad overrides only)')
    add('netclass_scoped_rule', 'clearance',
        dict(classes=[{'name': 'HV', 'clearance': 0.2, 'priority': 0}], patterns=[('A', 'HV')],
             dru='(rule "hv" (constraint clearance (min 0.4mm)) (condition "A.NetClass == \'HV\' || B.NetClass == \'HV\'"))'),
        cl(), lambda v: dict(segments=_pair_tracks(v)),
        'rule binds the HV pair at 0.4')
    add('netclass_scoped_rule_nonmember', 'clearance',
        dict(classes=[{'name': 'HV', 'clearance': 0.2, 'priority': 0}], patterns=[('A', 'HV')],
             dru='(rule "hv" (constraint clearance (min 0.4mm)) (condition "A.NetClass == \'HV\' || B.NetClass == \'HV\'"))'),
        cl(2, 3), lambda v: dict(segments=_pair_tracks(v, nets=(2, 3))),
        'the B-C pair is not HV: class 0.2')
    add('layer_scoped_rule_on_layer', 'clearance',
        dict(dru='(rule "b" (layer "B.Cu") (constraint clearance (min 0.3mm)))'),
        cl(layer='B.Cu'), lambda v: dict(segments=_pair_tracks(v, layer='B.Cu')),
        '(layer B.Cu) rule binds on B.Cu')
    add('layer_scoped_rule_off_layer', 'clearance',
        dict(dru='(rule "b" (layer "B.Cu") (constraint clearance (min 0.3mm)))'),
        cl(layer='F.Cu'), lambda v: dict(segments=_pair_tracks(v, layer='F.Cu')),
        '(layer B.Cu) rule does not bind on F.Cu')
    add('netname_condition', 'clearance',
        dict(dru='(rule "n" (constraint clearance (min 0.35mm)) (condition "A.NetName == \'A\' || B.NetName == \'A\'"))'),
        cl(), lambda v: dict(segments=_pair_tracks(v)),
        'NetName condition')
    add('multi_class_priority', 'clearance',
        dict(classes=[{'name': 'P1', 'clearance': 0.4, 'priority': 0},
                      {'name': 'P2', 'clearance': 0.6, 'priority': 1}],
             patterns=[('A', 'P1'), ('A*', 'P2')]),
        cl(), lambda v: dict(segments=_pair_tracks(v)),
        'net A matches P1 (priority 0) and P2 (priority 1): the aggregate takes P1')

    # -- class/type-scoped rows (#1491): resolved by the router's and the
    # grader's own channel (kicad_dru.ScopedClearanceRules), with the class
    # value where it binds nothing ---------------------------------------------
    def scoped(a=1, b=2, ta='track', tb='track', ptb=None):
        def f(dr):
            from kicad_dru import ScopedClearanceRules, is_scoped_clearance_rule
            sc = ScopedClearanceRules(dr, [r for r in dr.rules if is_scoped_clearance_rule(r)])
            got = sc.pair_value(a, ta, b, tb, None, ptb)
            if got is not None:
                return got[0]
            ia = dr.item_for_net(a, ta, 'F.Cu')
            ib = dr.item_for_net(b, tb, 'F.Cu', **({'pad_type': ptb} if ptb else {}))
            return dr.resolve('clearance', ia, ib, 'F.Cu').min
        return f

    _csi = dict(classes=[{'name': 'CSI', 'clearance': 0.2, 'priority': 0}],
                patterns=[('A', 'CSI'), ('B', 'CSI')],
                dru='(rule "csi gap" (constraint clearance (min 0.3mm)) '
                    '(condition "A.NetClass == \'CSI\' && B.NetClass == \'CSI\'"))')
    add('scoped_class_pair_tightens', 'clearance', _csi,
        scoped(), lambda v: dict(segments=_pair_tracks(v)),
        'class-pair rule 0.3 over the CSI class 0.2 (#1491)')
    _hs = dict(classes=[{'name': 'HS', 'clearance': 0.5, 'priority': 0}],
               patterns=[('B', 'HS')], rules={'min_clearance': 0.05},
               dru='(rule "hs pad escape" (constraint clearance (min 0.2mm)) '
                   '(condition "A.NetClass == \'HS\' && B.Type == \'Pad\'"))')

    def _hs_pad(v):
        fps, segs = _pad_and_track(v, None)
        return dict(footprints=fps, segments=segs)
    add('scoped_type_pad_relaxes', 'clearance', _hs,
        scoped(2, 1, 'track', 'pad', 'smd'), _hs_pad,
        'an HS track (class 0.5) against a pad: the Type-scoped rule relaxes it to 0.2 (#1491)')
    add('scoped_type_pad_not_track', 'clearance', _hs,
        scoped(2, 1), lambda v: dict(segments=_pair_tracks(v, nets=(2, 1))),
        'the same rule does not bind two tracks: the HS class 0.5 holds (#1491)')

    # -- a layer rule (#498) against a scoped rule: KiCad's last match in FILE
    # order, through the very calls check_drc composes (resolve_pair, then
    # apply_layer_rules over the layer channel's own map) ----------------------
    def ordered(a=1, b=2, ta='track', tb='track', ptb=None, layer='F.Cu'):
        def f(dr):
            from kicad_dru import (ScopedClearanceRules, apply_layer_rules,
                                   read_board_layer_clearances)
            pcb = pcb_data_for(dr._board)
            lcl, _ = read_board_layer_clearances(dr._board, pcb.board_info.copper_layers)
            sc = ScopedClearanceRules.for_board(pcb, dr._board)
            base = max(dr.class_value(a, 'clearance') or 0.0,
                       dr.class_value(b, 'clearance') or 0.0)
            if sc is not None:
                base, lcl = sc.resolve_pair(a, ta, b, tb, None, ptb, base, lcl)
            return apply_layer_rules(base, lcl, layer=layer)
        return f

    _layer_f = '(rule "f" (layer "F.Cu") (constraint clearance (min {}mm)))'
    _csi_rule = ('(rule "csi gap" (constraint clearance (min 0.3mm)) '
                 '(condition "A.NetClass == \'CSI\' && B.NetClass == \'CSI\'"))')
    _hs_rule = ('(rule "hs pad escape" (constraint clearance (min 0.2mm)) '
                '(condition "A.NetClass == \'HS\' && B.Type == \'Pad\'"))')

    def _csi_dru(dru):
        return dict(_csi, rules={'min_clearance': 0.05}, dru=dru)

    add('layer_rule_then_scoped_rule', 'clearance',
        _csi_dru(f'{_layer_f.format(0.15)} {_csi_rule}'),
        ordered(), lambda v: dict(segments=_pair_tracks(v)),
        'F.Cu rule 0.15, then the CSI class-pair rule 0.3: the later scoped rule wins (#1491)')
    add('scoped_rule_then_layer_rule', 'clearance',
        _csi_dru(f'{_csi_rule} {_layer_f.format(0.15)}'),
        ordered(), lambda v: dict(segments=_pair_tracks(v)),
        'the CSI class-pair rule 0.3, then the F.Cu rule 0.15: the later layer rule wins (#1491)')
    add('layer_rule_then_scoped_pad_rule', 'clearance',
        dict(_hs, dru=f'{_layer_f.format(0.4)} {_hs_rule}'),
        ordered(2, 1, 'track', 'pad', 'smd'), _hs_pad,
        'F.Cu rule 0.4, then the HS pad rule 0.2: an HS track to a pad relaxes to 0.2 (#1491)')
    add('scoped_pad_rule_then_layer_rule', 'clearance',
        dict(_hs, dru=f'{_hs_rule} {_layer_f.format(0.4)}'),
        ordered(2, 1, 'track', 'pad', 'smd'), _hs_pad,
        'the HS pad rule 0.2, then the F.Cu rule 0.4: the later layer rule wins (#1491)')

    # -- pad override rows (KiCad returns before rules) ---------------------
    def cl_pad(dr):
        return dr.resolve('clearance',
                          dr.item_for_net(2, 'track', 'F.Cu'),
                          RuleItem(type='pad', net_id=1, net_name='A', layers=frozenset({'F.Cu'}),
                                   netclasses=dr.memberships.get(1, frozenset()),
                                   effective_class=dr.effective_class(1),
                                   footprint_ref='U1', pad_type='smd', clearance_override=dr._pad_clr),
                          'F.Cu').min

    def pad_geom(pad_clr):
        def g(v):
            fps, segs = _pad_and_track(v, pad_clr)
            return dict(footprints=fps, segments=segs)
        return g

    add('pad_override_below_class', 'clearance',
        dict(classes=[], rules={'min_clearance': 0.05}, _pad_clr=0.1),
        cl_pad, pad_geom(0.1),
        'pad (clearance 0.1) under a 0.2 class, board min 0.05 -> 0.1 (override replaces)')
    add('pad_override_below_board_min', 'clearance',
        dict(classes=[], rules={'min_clearance': 0.15}, _pad_clr=0.1),
        cl_pad, pad_geom(0.1),
        'pad override 0.1 floored at board min_clearance 0.15')
    add('pad_override_beats_rule', 'clearance',
        dict(dru='(rule "t" (constraint clearance (min 0.4mm)))', rules={'min_clearance': 0.05},
             _pad_clr=0.1),
        cl_pad, pad_geom(0.1),
        'pad override 0.1 wins over an unconditioned 0.4 rule (early return)')

    # -- part-scoped rows (#2071): a net kept away from ONE part, by
    # `B.Reference == 'X'` or KiCad's own `B.memberOfFootprint('X')`, read by
    # the resolver on that part's pads (the routing keep-out and check_drc's
    # pair grade both resolve through it) --------------------------------------
    def cl_part(dr):
        return dr.resolve('clearance', dr.item_for_net(2, 'track', 'F.Cu'),
                          RuleItem(type='pad', net_id=1, net_name='A',
                                   layers=frozenset({'F.Cu'}),
                                   netclasses=frozenset(dr.class_constituents(1)),
                                   effective_class=dr.effective_class(1),
                                   footprint_ref='U1', pad_type='smd', pad_number='1'),
                          'F.Cu').min

    def _part(cond):
        return dict(rules={'min_clearance': 0.05},
                    dru=f'(rule "part" (constraint clearance (min 0.5mm)) (condition "{cond}"))')

    for _nm, _cond, _note in (
            ('part_reference_rule', "A.NetName == 'B' && B.Reference == 'U1'",
             "net B kept 0.5 from U1's pad by B.Reference"),
            ('part_reference_rule_swapped', "A.Reference == 'U1' && B.NetName == 'B'",
             'the same with the sides swapped (KiCad tries both orders)'),
            ('part_member_rule', "A.NetName == 'B' && B.memberOfFootprint('U1')",
             "net B kept 0.5 from U1's pad by memberOfFootprint()"),
            ('part_reference_other_part', "A.NetName == 'B' && B.Reference == 'U2'",
             'a rule naming a part that is not there binds nothing: class 0.2'),
            ('part_reference_case', "A.NetName == 'B' && B.Reference == 'u1'",
             'the reference compared case-insensitively, as a net name is'),
            ('part_reference_wildcard', "A.NetName == 'B' && B.Reference == 'U*'",
             "a '*' literal on the right is a wildcard, as for a net name"),
            ('part_reference_not_equal', "A.NetName == 'B' && B.Reference != 'U2'",
             "!= binds a pad of another part, never the track (undefined there)")):
        add(_nm, 'clearance', _part(_cond), cl_part, pad_geom(None), _note)

    # -- size rows ---------------------------------------------------------
    def tw(dr):
        return dr.resolve('track_width', dr.item_for_net(1, 'track', 'F.Cu'), None, 'F.Cu').min

    add('board_min_track_width', 'track_width',
        dict(rules={'min_track_width': 0.2}),
        tw, lambda v: dict(segments=[(5, 10, 15, 10, v, 'F.Cu', 1)]),
        'board min_track_width alone')
    add('rule_lowers_track_min_below_board', 'track_width',
        dict(rules={'min_track_width': 0.2}, dru='(rule "n" (constraint track_width (min 0.1mm)))'),
        tw, lambda v: dict(segments=[(5, 10, 15, 10, v, 'F.Cu', 1)]),
        'a rule may take track_width BELOW the board minimum (no post-loop floor)')
    add('rule_raises_track_min', 'track_width',
        dict(rules={'min_track_width': 0.2}, dru='(rule "w" (constraint track_width (min 0.5mm)))'),
        tw, lambda v: dict(segments=[(5, 10, 15, 10, v, 'F.Cu', 1)]),
        'rule 0.5 over board 0.2')
    add('netclass_width_is_not_a_minimum', 'track_width',
        dict(rules={'min_track_width': 0.1}, classes=[{'name': 'W', 'track_width': 0.5, 'clearance': 0.2, 'priority': 0}],
             patterns=[('A', 'W')]),
        tw, lambda v: dict(segments=[(5, 10, 15, 10, v, 'F.Cu', 1)]),
        'class W track_width 0.5 is a draw default; DRC floor is the board 0.1')

    def vd(dr):
        return dr.resolve('via_diameter', dr.item_for_net(1, 'via', 'F.Cu'), None, 'F.Cu').min

    add('board_min_via_diameter', 'via_diameter',
        dict(rules={'min_via_diameter': 0.5, 'min_through_hole_diameter': 0.2}),
        vd, lambda v: dict(vias=[(10, 10, v, 0.2, 1)]),
        'board min_via_diameter alone')
    add('rule_lowers_via_min_below_board', 'via_diameter',
        dict(rules={'min_via_diameter': 0.5, 'min_through_hole_diameter': 0.15},
             dru='(rule "v" (constraint via_diameter (min 0.3mm)) (condition "A.Type == \'Via\'"))'),
        vd, lambda v: dict(vias=[(10, 10, v, 0.15, 1)]),
        'a Type-scoped via rule below the board minimum wins')

    # -- tuning profiles (#1936): KiCad 10's implicit rules between the net
    # classes and the custom rules, graded where their severity is on or where
    # a custom rule of the kind matches the item too ---------------------------
    graded = {'severities': {'tuning_profile_track_geometries': 'error'}}
    # (their classes with every key KiCad writes: 10.0.0 drops one that lacks any)
    one = dict(classes=[dict(DEFAULT_CLASS, name='S', track_width=0.25, priority=0,
                             tuning_profile='P50')], patterns=[('A', 'S')],
               profiles=[_profile('P50', {'F.Cu': (0.3, 0)})])

    def pair(cls_gap=0.25, **kw):
        return dict(classes=[dict(DEFAULT_CLASS, name='D', track_width=0.25, priority=0,
                                  diff_pair_width=W, diff_pair_gap=cls_gap,
                                  tuning_profile='P90')],
                    patterns=[('D_*', 'D')], rules={'min_clearance': 0.05},
                    profiles=[_profile('P90', {'F.Cu': (W, kw.pop('gap', 0.3))}, True)], **kw)

    def width(end):
        return lambda dr: getattr(dr.resolve('track_width', dr.item_for_net(1, 'track', 'F.Cu'),
                                             None, 'F.Cu'), end)

    def gap(end):
        return lambda dr: getattr(dr.resolve(
            'diff_pair_gap', dr.item_for_net(4, 'track', 'F.Cu'),
            dr.item_for_net(5, 'track', 'F.Cu'), 'F.Cu'), end)

    def over(limit, draw):
        """The probes of a MAXIMUM: beyond it at -EPS, inside it at +EPS."""
        return lambda v: draw(round(2 * limit - v, 4))

    def track(v):
        return dict(segments=[(5, 10, 15, 10, v, 'F.Cu', 1)])

    def coupled(v, layer='F.Cu'):
        return dict(segments=_pair_tracks(v, layer, nets=(4, 5)))
    wide = '(rule "w" (constraint track_width (max 1mm)))'
    thin = '(rule "w" (constraint track_width (min 0.1mm)))'
    add('profile_width_is_a_minimum', 'track_width', dict(one, dru=wide), width('min'), track,
        'profile 0.3 over class 0.25; a rule of the kind matches and leaves the minimum open',
        since=10)
    add('profile_width_is_a_maximum', 'track_width', dict(one, dru=thin), width('max'),
        over(0.3, track), 'the same, and the rule leaves the maximum open', since=10)
    add('profile_severity_grades_it', 'track_width', dict(one, **graded), width('max'),
        over(0.3, lambda v: dict(segments=[(5, 10, 15, 10, max(v, 0.3), 'F.Cu', 1)])),
        'no custom rule: the severity alone', since=10)
    add('profile_leaves_other_layers', 'track_width',
        dict(one, dru=wide, rules={'min_track_width': 0.15}),
        lambda dr: dr.resolve('track_width', dr.item_for_net(1, 'track', 'B.Cu'), None,
                              'B.Cu').min,
        lambda v: dict(segments=[(5, 10, 15, 10, v, 'B.Cu', 1)]),
        'a layer without an entry: the board minimum', since=10)
    add('profile_gap_is_a_minimum', 'diff_pair_gap',
        pair(dru='(rule "g" (constraint diff_pair_gap (max 2mm)))'), gap('min'), coupled,
        'profile gap 0.3 over class gap 0.25', since=10)
    add('profile_gap_is_a_maximum', 'diff_pair_gap', dict(pair(), **graded), gap('max'),
        over(0.3, lambda v: coupled(max(v, 0.3))), 'the severity alone', since=10)

    def cl_pair(layer):
        return lambda dr: dr.resolve('clearance', dr.item_for_net(4, 'track', layer),
                                     dr.item_for_net(5, 'track', layer), layer).min
    any_rule = '(rule "c" (constraint clearance (min 0.4mm)) (condition "A.NetName == \'C\'"))'
    add('profile_gap_is_no_clearance', 'clearance', dict(pair(gap=0.1), **graded),
        cl_pair('F.Cu'), coupled,
        'profile gap 0.1 under class clearance 0.2: KiCad takes the class clearance straight',
        since=10)
    add('profile_gap_is_the_clearance_1', 'clearance',
        dict(pair(gap=0.1, dru=any_rule), **graded), cl_pair('F.Cu'), coupled,
        '...but on a board with a custom clearance rule, whomever it binds, the profile gap',
        since=10)
    add('profile_gap_is_the_clearance_2', 'clearance', dict(pair(0.15, gap=0.1), **graded),
        cl_pair('F.Cu'), coupled, '...or with a class whose own pair gap is under its clearance',
        since=10)
    add('profile_gap_on_its_layer_only', 'clearance', dict(pair(0.15, gap=0.1), **graded),
        cl_pair('B.Cu'), lambda v: coupled(v, 'B.Cu'),
        'a layer without an entry: the class pair gap 0.15', since=10)
    return rows


# --------------------------------------------------------------------------
# Runner
# --------------------------------------------------------------------------

def _flagged(viols, kind):
    types = VIOLATION_TYPES[kind]
    return [v for v in viols if v[0] in types]


def run_row(row, cli, workdir, keep=False):
    d = os.path.join(workdir, row.name)
    os.makedirs(d, exist_ok=True)
    board = os.path.join(d, 'probe.kicad_pcb')
    kw = dict(row.board_kw)
    pad_clr = kw.pop('_pad_clr', None)
    # 1. the resolver's answer on a board with NO probe copper (rules only)
    write_board(board, **kw)
    dr = DesignRules.from_project(pcb_data_for(board), board)
    dr._pad_clr = pad_clr
    dr._board = board
    krt = row.krt_fn(dr)
    result = {'row': row.name, 'kind': row.kind, 'krt': krt, 'note': row.note}
    if krt is None:
        result['verdict'] = 'NO-VALUE'
        return result
    # 2. probe at -EPS and +EPS
    verdicts = {}
    for sign, label in ((-1, 'minus'), (+1, 'plus')):
        v = round(krt + sign * EPS, 4)
        write_board(board, **kw, **row.geometry(v))
        viols = kicad_violations(cli, board)
        verdicts[label] = bool(_flagged(viols, row.kind))
        result[f'{label}_types'] = sorted({t for t, _ in viols})
    result['minus_flagged'] = verdicts['minus']
    result['plus_flagged'] = verdicts['plus']
    if verdicts['minus'] and not verdicts['plus']:
        result['verdict'] = 'AGREE'
    else:
        # bisect KiCad's real threshold in [krt/4, krt*3] to name the number
        lo, hi = max(0.02, krt * 0.25), krt * 3.0
        for _ in range(12):
            mid = round((lo + hi) / 2, 4)
            write_board(board, **kw, **row.geometry(mid))
            if _flagged(kicad_violations(cli, board), row.kind):
                lo = mid
            else:
                hi = mid
        result['kicad'] = round((lo + hi) / 2, 3)
        result['verdict'] = 'DISAGREE'
    if not keep:
        shutil.rmtree(d, ignore_errors=True)
    return result


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--row', action='append', help='run only this row (repeatable)')
    ap.add_argument('--keep', action='store_true', help='keep the probe boards')
    ap.add_argument('--workdir', default=None)
    ap.add_argument('--json-out', default=None)
    args = ap.parse_args(argv)
    cli = find_kicad_cli()
    if not cli:
        print("SKIP: kicad-cli not found (set KICAD_CLI); the agreement harness needs KiCad")
        return 0
    workdir = args.workdir or tempfile.mkdtemp(prefix='krt_agree_')
    said = subprocess.run([cli, 'version'], capture_output=True, text=True).stdout.strip()
    major = int(said.split('.')[0]) if said.split('.')[0].isdigit() else 0
    rows = [r for r in _rows() if r.since <= major]
    if args.row:
        rows = [r for r in rows if r.name in set(args.row)]
    results = []
    bad = 0
    print(f"kicad-cli: {cli} ({said})\n{'row':38} {'kind':13} {'KRT':>7} {'-eps':>5} {'+eps':>5}  verdict")
    for row in rows:
        try:
            res = run_row(row, cli, workdir, keep=args.keep)
        except Exception as e:                                 # noqa: BLE001
            res = {'row': row.name, 'kind': row.kind, 'verdict': f'ERROR {e}'}
        results.append(res)
        v = res.get('verdict')
        if v != 'AGREE':
            bad += 1
        extra = f"  KiCad enforces ~{res['kicad']}" if 'kicad' in res else ''
        print(f"{res['row']:38} {res['kind']:13} {str(res.get('krt')):>7} "
              f"{str(res.get('minus_flagged', '-')):>5} {str(res.get('plus_flagged', '-')):>5}  "
              f"{v}{extra}")
        if v not in ('AGREE',):
            print(f"      {row.note}")
    if args.json_out:
        json.dump(results, open(args.json_out, 'w'), indent=2)
    print(f"\n{len(rows) - bad}/{len(rows)} rows agree with KiCad's DRC engine"
          + (f"  (boards kept in {workdir})" if args.keep else ''))
    return 1 if bad else 0


if __name__ == '__main__':
    raise SystemExit(main())
