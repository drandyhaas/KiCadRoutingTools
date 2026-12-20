#!/usr/bin/env python3
"""RF net-class names, optional rf_rules.toml, and geometry from the stackup."""
from __future__ import annotations

import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import check  # noqa: E402
import rf_nets as R  # noqa: E402
import impedance as I  # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def test_freq_parse():
    print("RF frequency notation")
    expect(R.parse_rf_freq_token('144M') == 144e6, "144M = 144 MHz")
    expect(R.parse_rf_freq_token('450M') == 450e6, "450M = 450 MHz")
    expect(R.parse_rf_freq_token('145M') == 145e6, "145M = 145 MHz")
    expect(R.parse_rf_freq_token('435M') == 435e6, "435M = 435 MHz")
    expect(abs(R.parse_rf_freq_token('2G4') - 2.4e9) < 1, "2G4 = 2.4 GHz")
    expect(R.parse_rf_freq_token('10G') == 10e9, "10G = 10 GHz")
    expect(R.parse_rf_netclass('RF_144M') == 144e6, "class RF_144M")
    expect(R.parse_rf_netclass('RF_450M') == 450e6, "class RF_450M")
    expect(R.parse_rf_netclass('RF_145M') == 145e6, "class RF_145M")
    expect(R.parse_rf_netclass('RF_2G4') == 2.4e9, "class RF_2G4")
    expect(R.parse_rf_netclass_freqs('RF_145_435M') == (145e6, 435e6),
           "dual-band RF_145_435M freqs")
    expect(R.parse_rf_netclass('RF_145_435M') == 435e6,
           "dual-band f_max is the highest")
    expect(R.parse_rf_netclass_freqs('RF_144M_450M') == (144e6, 450e6),
           "dual-band with unit on each segment")
    expect(R.format_freqs((145e6, 435e6)) == '145 MHz / 435 MHz',
           "format_freqs dual")
    expect(R.parse_rf_netclass('Default') is None, "Default is not an RF class")
    expect(R.parse_rf_netclass('RF_PA') is None, "RF_PA has no frequency")
    expect(R.parse_rf_netclass('RF_50') is None, "RF_50 has no unit letter")
    expect(R.parse_rf_netclass_freqs('RF__145M') is None, "double underscore")
    expect(R.is_rf_net_name('RF_in'), "RF_in")
    expect(R.is_rf_net_name('/RF_out'), "/RF_out")
    expect(not R.is_rf_net_name('GND'), "GND is not RF")
    expect(not R.is_rf_net_name('RF'), "RF without underscore is not RF_*")
    dual = R.apply_toml('RF_145_435M', 435e6, {})
    expect(dual.frequencies_hz == (145e6, 435e6), str(dual.frequencies_hz))
    expect(dual.f_max_hz == 435e6, "apply_toml f_max")


def test_toml(td):
    print("rf_rules.toml defaults and overrides")
    path = os.path.join(td, 'rf_rules.toml')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('[RF_435M]\nimpedance = 75\nline = "microstrip"\nharmonic = 2\nmax_vias = 1\n')
    ov = R.load_rf_rules_toml(path)
    rules = R.apply_toml('RF_435M', 435e6, ov)
    expect(rules.impedance == 75, "toml impedance")
    expect(rules.line == 'microstrip', "toml line")
    expect(rules.harmonic == 2, "toml harmonic")
    expect(rules.max_vias == 1, "toml max_vias")
    dflt = R.apply_toml('RF_145M', 145e6, ov)
    expect(dflt.impedance == 50 and dflt.line == 'cpwg' and dflt.harmonic == 3
           and dflt.max_vias == 2, "class with no toml row uses defaults")
    expect(R.load_rf_rules_toml(None) == {}, "missing file is empty")
    R.save_rf_rules_toml(path, {'RF_435M': {
        'impedance': 50, 'line': 'cpwg', 'harmonic': 3, 'max_vias': 2,
    }}, {'net_pattern': 'RF_vhf_*', 'via_fence': False, 'return_vias': True,
         'lock_first': False, 'material': 'ro4350b'})
    _classes, settings = R.load_rf_rules_file(path)
    expect(settings['net_pattern'] == 'RF_vhf_*', str(settings))
    expect(settings['via_fence'] is False, str(settings))
    expect(settings['lock_first'] is False, str(settings))
    expect(settings['return_vias'] is True, str(settings))
    expect(settings['material'] == 'ro4350b', str(settings))


def _tiny_board(td, netclass='RF_435M', extra_net='RF_in'):
    """Minimal 2-layer board with one RF net and a named net class in .kicad_pro."""
    pcb = os.path.join(td, 'b.kicad_pcb')
    pro = os.path.join(td, 'b.kicad_pro')
    with open(pcb, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_pcb
  (version 20241229)
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
  (setup (stackup
    (layer "F.Cu" (type "copper") (thickness 0.035))
    (layer "dielectric 1" (type "core") (thickness 0.2) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))
    (layer "B.Cu" (type "copper") (thickness 0.035))
  ))
  (net 0 "")
  (net 1 "{extra_net}")
  (net 2 "GND")
  (footprint "R_0402_1005Metric" (layer "F.Cu") (at 10 10)
    (property "Reference" "R1" (at 0 -1.2) (layer "F.SilkS") (uuid "a"))
    (pad "1" smd rect (at -0.5 0) (size 0.5 0.6) (layers "F.Cu") (net 1 "{extra_net}"))
    (pad "2" smd rect (at 0.5 0) (size 0.5 0.6) (layers "F.Cu") (net 2 "GND"))
  )
  (gr_line (start 0 0) (end 20 0) (stroke (width 0.05) (type solid)) (layer "Edge.Cuts"))
  (gr_line (start 20 0) (end 20 20) (stroke (width 0.05) (type solid)) (layer "Edge.Cuts"))
  (gr_line (start 20 20) (end 0 20) (stroke (width 0.05) (type solid)) (layer "Edge.Cuts"))
  (gr_line (start 0 20) (end 0 0) (stroke (width 0.05) (type solid)) (layer "Edge.Cuts"))
)
''')
    with open(pro, 'w', encoding='utf-8') as fh:
        fh.write('''{
  "net_settings": {
    "classes": [
      {"name": "Default", "clearance": 0.2, "track_width": 0.2,
       "via_diameter": 0.6, "via_drill": 0.3},
      {"name": "%s", "clearance": 0.2, "track_width": 0.3,
       "via_diameter": 0.6, "via_drill": 0.3}
    ],
    "netclass_patterns": [{"netclass": "%s", "pattern": "RF_*"}]
  }
}
''' % (netclass, netclass))
    return pcb


def test_collect_non_rf(td):
    print("collect_non_rf_net_names")
    from kicad_parser import parse_kicad_pcb
    pcb_path = _tiny_board(td)
    pcb = parse_kicad_pcb(pcb_path)
    names = R.collect_non_rf_net_names(pcb)
    expect(names == ['GND'], f"non-RF {names}")


def test_route_remaining_dry_run(td):
    print("route_remaining_nets dry-run")
    pcb_path = _tiny_board(td)
    r = check([sys.executable,
               os.path.join(ROOT, 'py_router', 'route_remaining_nets.py'),
               pcb_path, os.path.join(td, 'out.kicad_pcb'), '--dry-run'],
              refuse='', code=0)
    expect(r.returncode == 0, f"exit {r.returncode}")
    expect('nets: 1' in r.stdout or 'net_count' in r.stdout, r.stdout[:400])


def test_collect(td):
    print("collect_rf_nets")
    from kicad_parser import parse_kicad_pcb
    pcb_path = _tiny_board(td)
    pcb = parse_kicad_pcb(pcb_path)
    c = R.collect_rf_nets(pcb, pcb_path)
    expect(not c.errors, f"no errors: {c.errors}")
    expect(c.names == ['RF_in'], f"nets {c.names}")
    expect(c.nets[0].class_name == 'RF_435M', c.nets[0].class_name if c.nets else 'none')
    expect(abs(c.nets[0].rules.f_max_hz - 435e6) < 1, "f_max from class name")
    expect(abs(c.nets[0].rules.f_d_hz - c.nets[0].rules.f_max_hz * 3) < 1,
           f"f_d = f_max * 3 ({c.nets[0].rules.f_d_hz} vs {c.nets[0].rules.f_max_hz} * {c.nets[0].rules.harmonic})")

    pcb2 = os.path.join(td, 'no_class.kicad_pcb')
    import shutil
    shutil.copy2(pcb_path, pcb2)
    with open(pcb2[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as fh:
        fh.write('''{
  "net_settings": {
    "classes": [{"name": "Default", "clearance": 0.2, "track_width": 0.2,
                 "via_diameter": 0.6, "via_drill": 0.3}],
    "netclass_patterns": []
  }
}
''')
    c2 = R.collect_rf_nets(parse_kicad_pcb(pcb2), pcb2)
    expect(bool(c2.errors), "RF net without RF_<freq> class is an error")
    expect(any('no RF_<freq>' in e for e in c2.errors), str(c2.errors))
    expect(c2.nets == [], "do not invent a default frequency")


def test_geometry(td):
    print("CPWG geometry from stackup")
    from kicad_parser import parse_kicad_pcb
    pcb_path = _tiny_board(td)
    pcb = parse_kicad_pcb(pcb_path)
    rules = R.RfClassRules(name='RF_435M', f_max_hz=435e6)
    geom = R.geometry_for_rules(pcb, rules)
    expect('F.Cu' in geom, "F.Cu geometry")
    g = geom['F.Cu']
    expect(g.width_mm > 0, f"width {g.width_mm}")
    expect(g.gap_mm > 0, f"gap {g.gap_mm}")
    expect(g.line == 'cpwg', g.line)
    lam = R.lambda_eff_mm(rules.f_d_hz, g.epsilon_eff)
    expect(lam > 10, f"lambda_eff {lam} mm at {rules.f_d_hz} Hz")
    w2, s2 = I.cpwg_geometry_for_z0(50.0, 0.2, 0.035, 4.5)
    expect(w2 > 0 and s2 > 0, f"cpwg_geometry_for_z0 {w2} {s2}")
    z = I.cpwg_z0(w2, s2, 0.2, 0.035, 4.5)
    expect(abs(z - 50) < 2, f"round-trip Z0 {z}")


def test_example_board_is_not_the_corpus():
    print("rf_test_board is nested, not a corpus board")
    from run_utils import corpus_boards
    names = {os.path.basename(p) for p in corpus_boards()}
    expect('rf_test_board.kicad_pcb' not in names,
           f"nested example leaked into corpus: {sorted(names)}")


def test_example_board():
    print("rf_test_board census")
    from kicad_parser import parse_kicad_pcb
    path = os.path.join(ROOT, 'kicad_files', 'rf_test_board', 'rf_test_board.kicad_pcb')
    pcb = parse_kicad_pcb(path)
    c = R.collect_rf_nets(pcb, path)
    expect(not c.errors, f"no errors: {c.errors}")
    uhf = {'RF_in', 'RF_thru', 'RF_att', 'RF_att_out', 'RF_lpf', 'RF_out'}
    vhf = {'RF_vhf_in', 'RF_vhf_out'}
    expect(set(c.names) == uhf | vhf, f"names {c.names}")
    by = {n.name: n.class_name for n in c.nets}
    expect(all(by[n] == 'RF_450M' for n in uhf), f"UHF class {by}")
    expect(all(by[n] == 'RF_144M' for n in vhf), f"VHF class {by}")
    expect(len(pcb.board_info.copper_layers) == 4,
           str(pcb.board_info.copper_layers))
    # Autoroute RF wiring is a later PR; census alone proves the example board.


def test_cli_help():
    print("route_rf.py --help")
    r = check([sys.executable, os.path.join(ROOT, 'py_router', 'route_rf.py'),
               '--help'], accept=True)
    expect('RF_' in r.stdout, "help mentions RF_")
    expect('--net-pattern' in r.stdout, "help mentions --net-pattern")
    expect('--no-via-fence' in r.stdout, "help mentions --no-via-fence")
    expect('--no-return-vias' in r.stdout, "help mentions --no-return-vias")
    expect('--no-lock' in r.stdout, "help mentions --no-lock")
    expect('--material' in r.stdout, "help mentions --material")
    expect('--force-material' in r.stdout, "help mentions --force-material")
    expect('ro4350b' in r.stdout, "help lists ro4350b")


def test_materials(td):
    print("RF laminate presets")
    import json
    from kicad_parser import parse_kicad_pcb
    from rf_materials import (
        LAMINATES, SELECTABLE_KEYS, apply_material, lookup, require,
    )
    expect(lookup('FR-4').key == 'fr4', 'FR-4 alias')
    expect(lookup('Rogers 4350B').key == 'ro4350b', 'Rogers 4350B alias')
    expect(lookup('Taconic TLX').key == 'tlx', 'Taconic TLX alias')
    expect(lookup('Isola FR408HR').key == 'fr408hr', 'Isola FR408HR alias')
    expect(lookup('RT/duroid 5880').key == 'rt5880', 'RT/duroid 5880 alias')
    expect(lookup('RO3003').key == 'ro3003', 'RO3003 alias')
    expect(lookup('RO4003').key == 'ro4003', 'RO4003 alias')
    expect(lookup('Aluminum Nitride PCB').key == 'aln', 'AlN alias')
    expect(lookup(None).key == 'board', 'empty is board')
    expect(lookup('not-a-laminate') is None, 'unknown is None')
    want_keys = {'board', 'fr4', 'ro4350b', 'tlx', 'fr408hr',
                 'rt5880', 'ro3003', 'ro4003', 'aln'}
    expect({m.key for m in LAMINATES} == want_keys, str([m.key for m in LAMINATES]))

    pcb_path = _tiny_board(td)
    pcb = parse_kicad_pcb(pcb_path)
    rules_144 = R.RfClassRules(name='RF_144M', f_max_hz=144e6)
    rules_450 = R.RfClassRules(name='RF_450M', f_max_hz=450e6)
    widths = {}
    for key in SELECTABLE_KEYS:
        spec = require(key)
        gpcb = apply_material(pcb, key)
        die = [ly for ly in gpcb.board_info.stackup
               if (ly.layer_type or '').lower() == 'core']
        expect(bool(die), f"{key} overlay has a core")
        expect(abs(die[0].epsilon_r - spec.epsilon_r) < 1e-12,
               f"{key} Er {die[0].epsilon_r} vs {spec.epsilon_r}")
        expect(abs(die[0].loss_tangent - spec.loss_tangent) < 1e-12,
               f"{key} Df {die[0].loss_tangent}")
        g144 = R.geometry_for_rules(pcb, rules_144, material=key)['F.Cu']
        g450 = R.geometry_for_rules(pcb, rules_450, material=key)['F.Cu']
        expect(g144.width_mm > 0, f"{key} 144 MHz width {g144.width_mm}")
        expect(abs(g144.width_mm - g450.width_mm) < 1e-9,
               f"{key} width is Z0 not frequency")
        lam144 = R.lambda_eff_mm(rules_144.f_d_hz, g144.epsilon_eff)
        lam450 = R.lambda_eff_mm(rules_450.f_d_hz, g450.epsilon_eff)
        expect(lam144 > lam450 > 0, f"{key} lambda {lam144} vs {lam450}")
        ratio = lam144 / lam450
        expect(abs(ratio - (450.0 / 144.0)) < 0.02,
               f"{key} lambda ratio {ratio} vs 450/144")
        widths[key] = g144.width_mm
        print(f"  {key}: Dk={spec.epsilon_r:g}  W={g144.width_mm:.4f} mm  "
              f"lambda_144={lam144:.1f} mm  lambda_450={lam450:.1f} mm")

    order = sorted(SELECTABLE_KEYS, key=lambda k: require(k).epsilon_r,
                   reverse=True)
    for a, b in zip(order, order[1:]):
        expect(widths[a] < widths[b] - 1e-6,
               f"higher Er narrower: {a} {widths[a]:.4f} < {b} {widths[b]:.4f}")

    w_board = R.geometry_for_rules(pcb, rules_144, material='board')['F.Cu'].width_mm
    w_fr4 = widths['fr4']
    expect(abs(w_board - w_fr4) < 1e-9, "board stackup Er 4.5 matches fr4")

    rf = os.path.join(ROOT, 'py_router', 'route_rf.py')
    from rf_materials import stackup_material_conflict
    # Tiny board stackup is FR4 / Er 4.5 — fr4 and board match; others need force.
    expect(stackup_material_conflict(pcb, 'fr4') is None, 'fr4 matches FR4 stackup')
    expect(stackup_material_conflict(pcb, 'board') is None, 'board never conflicts')
    expect(stackup_material_conflict(pcb, 'ro4350b') is not None,
           'ro4350b conflicts with FR4 stackup')
    for key in list(want_keys):
        jpath = os.path.join(td, f'{key}.json')
        out = os.path.join(td, f'{key}.kicad_pcb')
        argv = [sys.executable, '-X', 'utf8', rf, pcb_path, out,
                '--dry-run', '--material', key, '--json-out', jpath]
        if key not in ('board', 'fr4'):
            argv.append('--force-material')
        r = check(argv, accept=True)
        expect(r.returncode == 0, f"--material {key} exit {r.returncode}")
        with open(jpath, encoding='utf-8') as fh:
            doc = json.load(fh)
        expect(doc.get('material', {}).get('key') == key,
               f"json material {doc.get('material')}")
        geom = ((doc.get('geometry') or {}).get('RF_435M') or {}).get('F.Cu') or {}
        expect(float(geom.get('width_mm') or 0) > 0, f"{key} dry-run width {geom}")
    r_conflict = check([sys.executable, '-X', 'utf8', rf, pcb_path,
                        os.path.join(td, 'conflict.kicad_pcb'),
                        '--dry-run', '--material', 'ro4350b'],
                       refuse='stackup', code=2)
    expect(r_conflict.returncode == 2,
           f"mismatched material exit {r_conflict.returncode}")
    r_bad = check([sys.executable, '-X', 'utf8', rf, pcb_path,
                   os.path.join(td, 'bad.kicad_pcb'),
                   '--dry-run', '--material', 'unobtainium'],
                  refuse='unknown RF material', code=2)
    expect(r_bad.returncode == 2, f"unknown material exit {r_bad.returncode}")


def test_cli_missing_class(td):
    print("route_rf refuses an RF net with no RF_<freq> class")
    pcb = _tiny_board(td)
    pro = pcb[:-len('.kicad_pcb')] + '.kicad_pro'
    with open(pro, 'w', encoding='utf-8') as fh:
        fh.write('''{
  "net_settings": {
    "classes": [{"name": "Default", "clearance": 0.2, "track_width": 0.2,
                 "via_diameter": 0.6, "via_drill": 0.3}],
    "netclass_patterns": []
  }
}
''')
    out = os.path.join(td, 'out.kicad_pcb')
    r = check([sys.executable, '-X', 'utf8',
               os.path.join(ROOT, 'py_router', 'route_rf.py'),
               pcb, out],
              refuse='no RF_<freq>', code=2)
    expect(r.returncode == 2, f"exit 2, got {r.returncode}")


def test_rf_route_layers_includes_bottom(td):
    """SMD RF on F.Cu still offers B.Cu as the lowest copper escape face."""
    print("route_rf: F.Cu+B.Cu (B.Cu always lowest)")
    from kicad_parser import parse_kicad_pcb
    from route_rf import _rf_route_layers, _copper_pad_layers
    pcb_path = _tiny_board(td, extra_net='RF_OUT')
    pcb = parse_kicad_pcb(pcb_path)
    c = R.collect_rf_nets(pcb, pcb_path)
    expect(len(c.nets) == 1, f"nets {c.names}")
    layers = list(pcb.board_info.copper_layers or ['F.Cu', 'B.Cu'])
    expect(layers[-1] == 'B.Cu', f"B.Cu is lowest, got {layers}")
    pad_l = _copper_pad_layers(pcb, [c.nets[0].net_id])
    expect(pad_l == {'F.Cu'}, f"pads on F.Cu, got {pad_l}")
    route, allow = _rf_route_layers(pcb, c.nets, layers, line='cpwg')
    expect(route == ['F.Cu', 'B.Cu'] and allow is True,
           f"F+B with switch, got {route} switch={allow}")
    expect(route[-1] == 'B.Cu', f"B.Cu last in route layers, got {route}")


def test_rf_route_layers_stripline_uses_inners(td):
    """Stripline routes on inner copper, not only F.Cu/B.Cu by name."""
    print("route_rf: stripline uses inner layers")
    from types import SimpleNamespace
    from route_rf import _rf_route_layers
    layers = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
    pcb = SimpleNamespace(
        pads_by_net={1: [SimpleNamespace(layers=['F.Cu'])]},
        board_info=SimpleNamespace(copper_layers=layers),
    )
    nets = [SimpleNamespace(net_id=1)]
    route, allow = _rf_route_layers(pcb, nets, layers, line='stripline')
    expect('In1.Cu' in route or 'In2.Cu' in route,
           f"stripline includes an inner, got {route}")
    expect(route[0] == 'F.Cu', f"top pad keeps a via hop, got {route}")
    expect(allow is True, f"switch on for stripline+pad hop, got {allow}")
    # No pad layers: inners only.
    pcb2 = SimpleNamespace(
        pads_by_net={},
        board_info=SimpleNamespace(copper_layers=layers),
    )
    route2, _ = _rf_route_layers(pcb2, nets, layers, line='stripline')
    expect(route2 == ['In1.Cu', 'In2.Cu'], f"inners only, got {route2}")


def test_stamp_preserves_zone_connect_zero(td):
    """Existing (zone_connect 0) must not be rewritten to solid."""
    print("stamp_rf_ground_pads_solid: preserve zone_connect 0")
    from kicad_parser import parse_kicad_pcb
    pcb_path = _tiny_board(td, extra_net='RF_OUT')
    with open(pcb_path, encoding='utf-8') as fh:
        text = fh.read()
    # Pad 2 is GND; declare no zone join.
    text = text.replace(
        '(pad "2" smd rect (at 0.5 0) (size 0.5 0.6) (layers "F.Cu") (net 2 "GND"))',
        '(pad "2" smd rect (at 0.5 0) (size 0.5 0.6) (layers "F.Cu") '
        '(net 2 "GND") (zone_connect 0))',
        1)
    with open(pcb_path, 'w', encoding='utf-8') as fh:
        fh.write(text)
    pcb = parse_kicad_pcb(pcb_path)
    c = R.collect_rf_nets(pcb, pcb_path)
    stamped = R.stamp_rf_ground_pads_solid(text, pcb, c)
    expect('(zone_connect 0)' in stamped, 'zone_connect 0 kept')
    expect(stamped.count('(zone_connect 2)') == 0,
           'no solid stamp over an existing zone_connect')


def test_grade_corners_skip_pad_terminals(td):
    """Hairpin at a pad landing is not an RF corner; free-copper acute is."""
    print("grade_rf_net: pad landings exempt from corner checks")
    from kicad_parser import Segment, parse_kicad_pcb
    pcb_path = _tiny_board(td, extra_net='RF_OUT')
    pcb = parse_kicad_pcb(pcb_path)
    c = R.collect_rf_nets(pcb, pcb_path)
    expect(len(c.nets) == 1, f"nets {c.names}")
    rf = c.nets[0]
    # R1 pad 1 is at (9.5, 10) (footprint at 10,10, pad at -0.5).
    pad_x, pad_y = 9.5, 10.0
    # Hairpin at the pad: two arms leave nearly the same way (169 deg turn).
    pcb.segments = [
        Segment(start_x=pad_x, start_y=pad_y, end_x=pad_x - 2.0, end_y=pad_y,
                width=0.2, layer='F.Cu', net_id=rf.net_id),
        Segment(start_x=pad_x, start_y=pad_y, end_x=pad_x - 1.9, end_y=pad_y + 0.3,
                width=0.2, layer='F.Cu', net_id=rf.net_id),
    ]
    geom = R.geometry_for_rules(pcb, rf.rules)
    reasons = R.grade_rf_net(pcb, rf, geom)
    corner = [r for r in reasons if 'corner' in r]
    expect(corner == [], f"pad hairpin not a corner: {corner}")

    # Same hairpin in free copper (away from the pad) must still fail.
    pcb.segments = [
        Segment(start_x=15.0, start_y=15.0, end_x=13.0, end_y=15.0,
                width=0.2, layer='F.Cu', net_id=rf.net_id),
        Segment(start_x=15.0, start_y=15.0, end_x=13.1, end_y=15.3,
                width=0.2, layer='F.Cu', net_id=rf.net_id),
    ]
    reasons2 = R.grade_rf_net(pcb, rf, geom)
    expect(any('acute corner' in r for r in reasons2),
           f"free-copper hairpin flagged: {reasons2}")


def test_grade_allows_pad_entry_neck(td):
    """Pad-entry neck narrower than design width is OK; trunk neck is not."""
    print("grade_rf_net: pad-entry neck-down allowed")
    from kicad_parser import Segment, parse_kicad_pcb
    from rf_nets import LayerGeometry
    pcb_path = _tiny_board(td, extra_net='RF_OUT')
    pcb = parse_kicad_pcb(pcb_path)
    c = R.collect_rf_nets(pcb, pcb_path)
    rf = c.nets[0]
    pad_x, pad_y = 9.5, 10.0
    design = 0.25
    geom = {'F.Cu': LayerGeometry(
        layer='F.Cu', width_mm=design, gap_mm=0.15, epsilon_eff=3.0,
        dielectric_height_mm=0.1, line='cpwg', z0=50.0)}
    # Neck at the pad, then full width on the trunk.
    pcb.segments = [
        Segment(start_x=pad_x, start_y=pad_y, end_x=pad_x - 1.0, end_y=pad_y,
                width=0.12, layer='F.Cu', net_id=rf.net_id),
        Segment(start_x=pad_x - 1.0, start_y=pad_y, end_x=pad_x - 5.0, end_y=pad_y,
                width=design, layer='F.Cu', net_id=rf.net_id),
    ]
    reasons = R.grade_rf_net(pcb, rf, geom)
    width_fail = [r for r in reasons if 'track width is not constant' in r]
    expect(width_fail == [], f"pad neck accepted: {reasons}")

    # Same narrow width far from any pad must fail.
    pcb.segments = [
        Segment(start_x=20.0, start_y=20.0, end_x=25.0, end_y=20.0,
                width=0.12, layer='F.Cu', net_id=rf.net_id),
    ]
    reasons2 = R.grade_rf_net(pcb, rf, geom)
    expect(any('track width is not constant' in r for r in reasons2),
           f"trunk neck flagged: {reasons2}")


def test_rf_neck_floor():
    print("route_rf._rf_neck_floor_mm")
    import route_rf as RR
    from fab_tiers import fab_floor_min
    from kicad_parser import parse_kicad_pcb
    example = os.path.join(
        os.path.dirname(__file__), '..', 'kicad_files',
        'rf_test_board', 'rf_test_board.kicad_pcb')
    if not os.path.isfile(example):
        print("  skip (no rf_test_board)")
        return
    pcb = parse_kicad_pcb(example)
    n_cu = len(pcb.board_info.copper_layers or []) or 2
    floor = RR._rf_neck_floor_mm(pcb, 0.25)
    expect(floor > 0, f"floor {floor}")
    expect(floor < 0.25 - 1e-9, f"floor {floor} < design 0.25")
    adv = float(fab_floor_min(n_cu).get('track_width') or 0.0)
    at_adv = RR._rf_neck_floor_mm(pcb, adv)
    expect(abs(at_adv - adv) < 1e-9,
           f"at advanced floor stays {at_adv} vs {adv}")


def main():
    test_freq_parse()
    test_rf_neck_floor()
    with tempfile.TemporaryDirectory() as td:
        for name in ('toml', 'collect', 'geom', 'cli', 'mat', 'grade'):
            os.makedirs(os.path.join(td, name), exist_ok=True)
        test_toml(os.path.join(td, 'toml'))
        test_collect_non_rf(os.path.join(td, 'collect'))
        test_collect(os.path.join(td, 'collect'))
        test_geometry(os.path.join(td, 'geom'))
        test_materials(os.path.join(td, 'mat'))
        test_cli_missing_class(os.path.join(td, 'cli'))
        test_rf_route_layers_includes_bottom(os.path.join(td, 'grade'))
        test_rf_route_layers_stripline_uses_inners(os.path.join(td, 'grade'))
        test_stamp_preserves_zone_connect_zero(os.path.join(td, 'grade'))
        test_grade_corners_skip_pad_terminals(os.path.join(td, 'grade'))
        test_grade_allows_pad_entry_neck(os.path.join(td, 'grade'))
    test_example_board()
    test_example_board_is_not_the_corpus()
    test_cli_help()
    if FAILS:
        print(f"{len(FAILS)} FAIL")
        for f in FAILS:
            print(' ', f)
        return 1
    print("ALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
