#!/usr/bin/env python3
"""RF shield-can suggestion and RF-member autoplace into cans."""
from __future__ import annotations

import json
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import check  # noqa: E402
import rf_cans as C  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def _pad(num, x, y, net='""', netname=''):
    nn = f'\n\t\t\t(net {net} {netname})' if netname else f'\n\t\t\t(net {net})'
    return (
        f'\t\t(pad "{num}" smd rect\n'
        f'\t\t\t(at {x} {y})\n'
        f'\t\t\t(size 0.6 0.6)\n'
        f'\t\t\t(layers "F.Cu" "F.Paste" "F.Mask")'
        f'{nn}\n'
        f'\t\t\t(uuid "{uuid.uuid4()}")\n'
        f'\t\t)\n'
    )


def _fp(name, ref, x, y, pads_sexpr, value='', locked=False, rot=0):
    lock = '\t\t(locked yes)\n' if locked else ''
    at = f'{x} {y} {rot}' if rot else f'{x} {y}'
    return (
        f'\t(footprint "{name}"\n'
        f'\t\t(layer "F.Cu")\n'
        f'{lock}'
        f'\t\t(uuid "{uuid.uuid4()}")\n'
        f'\t\t(at {at})\n'
        f'\t\t(property "Reference" "{ref}"\n'
        f'\t\t\t(at 0 -1.5 0)\n'
        f'\t\t\t(layer "F.SilkS")\n'
        f'\t\t\t(uuid "{uuid.uuid4()}")\n'
        f'\t\t\t(effects (font (size 1 1) (thickness 0.15)))\n'
        f'\t\t)\n'
        f'\t\t(property "Value" "{value or name}"\n'
        f'\t\t\t(at 0 1.5 0)\n'
        f'\t\t\t(layer "F.Fab")\n'
        f'\t\t\t(uuid "{uuid.uuid4()}")\n'
        f'\t\t\t(effects (font (size 1 1) (thickness 0.15)))\n'
        f'\t\t)\n'
        f'{pads_sexpr}'
        f'\t)\n'
    )


def _board(td, locked=(), extra_rf_outside=False, u1_xy=(35, 35)):
    """40x40 board: shield SH1 over centre, RF amp U1 (default outside the
    zone), digital U2 outside, stray R1 inside without RF net. ``locked`` names
    refs to pin; ``extra_rf_outside`` adds an RF part U3 outside the zone;
    ``u1_xy`` sets U1's initial pose."""
    # Shield fence pads on GND around a 16x16 interior centred at (20,20)
    shield_pads = ''.join(
        _pad(str(i + 1), lx, ly, '1', '"GND"')
        for i, (lx, ly) in enumerate([
            (-9, -9), (-3, -9), (3, -9), (9, -9),
            (9, -3), (9, 3), (9, 9), (3, 9),
            (-3, 9), (-9, 9), (-9, 3), (-9, -3),
        ])
    )
    u1_pads = (
        _pad('1', -1, 0, '2', '"RF_in"')
        + _pad('2', 1, 0, '1', '"GND"')
    )
    u2_pads = (
        _pad('1', -1, 0, '3', '"/GPIO1"')
        + _pad('2', 1, 0, '1', '"GND"')
    )
    r1_pads = (
        _pad('1', -0.5, 0, '1', '"GND"')
        + _pad('2', 0.5, 0, '1', '"GND"')
    )
    body = (
        _fp('RF_Shielding:Shield_18x18mm', 'SH1', 20, 20, shield_pads,
            value='Shield')
        + _fp('Package_SO:SOIC-8', 'U1', u1_xy[0], u1_xy[1], u1_pads,
              value='RFAMP', locked='U1' in locked)
        + _fp('Package_SO:SOIC-8', 'U2', 5, 5, u2_pads, value='MCU',
              locked='U2' in locked)
        + _fp('Resistor_SMD:R_0603', 'R1', 18, 18, r1_pads, value='10k',
              locked='R1' in locked)
    )
    if extra_rf_outside:
        body += _fp('Package_SO:SOIC-8', 'U3', 5, 35, u1_pads, value='RFAMP2',
                    locked='U3' in locked)
    pcb = os.path.join(td, 'b.kicad_pcb')
    with open(pcb, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_pcb
  (version 20241229)
  (general (thickness 1.6))
  (layers
    (0 "F.Cu" signal)
    (2 "B.Cu" signal)
    (25 "Edge.Cuts" user)
  )
  (net 0 "")
  (net 1 "GND")
  (net 2 "RF_in")
  (net 3 "/GPIO1")
{body}
  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1) (type default))
    (fill none) (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))
)
''')
    pro = os.path.join(td, 'b.kicad_pro')
    with open(pro, 'w', encoding='utf-8') as fh:
        fh.write('''{
  "net_settings": {
    "classes": [
      {"name": "Default", "clearance": 0.2, "track_width": 0.2,
       "via_diameter": 0.6, "via_drill": 0.3},
      {"name": "RF_145_435M", "clearance": 0.2, "track_width": 0.3,
       "via_diameter": 0.6, "via_drill": 0.3}
    ],
    "netclass_patterns": [{"netclass": "RF_145_435M", "pattern": "RF_*"}]
  }
}
''')
    return pcb


def test_suggest_and_place(td):
    print("suggest_cans + seat")
    pcb_path = _board(td)
    pcb = parse_kicad_pcb(pcb_path)
    cans = C.find_shield_cans(pcb)
    expect(len(cans) == 1, f"one shield can, got {cans}")
    expect(cans[0].ref == 'SH1', cans[0].ref if cans else None)
    sug = C.suggest_cans(
        pcb, interior_height_mm=2.5, source='test datasheet')
    expect(len(sug.cans) == 1, f"one can row {sug.cans}")
    row = sug.cans[0]
    members = row['members']['F']
    expect(members['in'] == ['U1'], f"in={members['in']}")
    # R1 is GND-only inside the zone: not either (GND alone is not RF-adjacent).
    expect(members['either'] == [], f"either={members['either']}")
    expect('R1' in sug.outside_refs and 'U2' in sug.outside_refs,
           f"outside={sug.outside_refs}")
    expect(row['interior_height_mm'] == 2.5, str(row['interior_height_mm']))
    brief = C.write_brief_cans(pcb_path, sug.cans)
    expect(os.path.isfile(brief), brief)
    with open(brief, encoding='utf-8') as fh:
        doc = json.load(fh)
    expect(doc['cans'][0]['ref'] == 'SH1', str(doc['cans']))

    out = os.path.join(td, 'placed.kicad_pcb')
    summary = C.seat_rf_cans(
        pcb_path, out, interior_height_mm=2.5, source='test datasheet')
    expect(summary.get('output') == out, str(summary.get('output')))
    expect(os.path.isfile(out), 'placed board exists')
    placed = parse_kicad_pcb(out)
    u1 = placed.footprints['U1']
    zone = tuple(sug.cans[0]['zone'])
    expect(zone[0] <= u1.x <= zone[2] and zone[1] <= u1.y <= zone[3],
           f"U1 inside zone at ({u1.x},{u1.y}) zone={zone}")
    u2 = placed.footprints['U2']
    # U2 started outside; should stay outside (or be pushed if it wandered in)
    expect(not (zone[0] <= u2.x <= zone[2] and zone[1] <= u2.y <= zone[3]),
           f"U2 outside zone at ({u2.x},{u2.y})")
    r1 = placed.footprints['R1']
    orig_r1 = pcb.footprints['R1']
    expect(abs(orig_r1.x - r1.x) < 1e-6 and abs(orig_r1.y - r1.y) < 1e-6,
           f"R1 not pushed (stranger stays) at ({r1.x},{r1.y})")
    expect(zone[0] <= r1.x <= zone[2] and zone[1] <= r1.y <= zone[3],
           f"R1 still inside zone at ({r1.x},{r1.y})")
    # RF member already inside the can is not reshuffled.
    sub = os.path.join(td, 'inside_rf')
    os.makedirs(sub)
    pcb_in = parse_kicad_pcb(_board(sub, u1_xy=(20, 20)))
    sug_in = C.suggest_cans(pcb_in, interior_height_mm=2.5, source='test')
    refs_in = {p['reference'] for p in C.proposed_placements(pcb_in, sug_in)}
    expect('U1' not in refs_in,
           f"RF part already inside not moved, got {sorted(refs_in)}")


def _in_zone(fp, zone):
    return zone[0] <= fp.x <= zone[2] and zone[1] <= fp.y <= zone[3]


def test_locked_parts_stay(td):
    print("locked parts are never moved")
    # Locked RF part outside the zone; unlocked U1 outside is still seated.
    pcb_path = _board(td, locked=('U3',), extra_rf_outside=True)
    pcb = parse_kicad_pcb(pcb_path)
    expect(pcb.footprints['U3'].locked, "parser reads U3 lock")
    expect(not pcb.footprints['U1'].locked, "U1 not locked")
    sug = C.suggest_cans(pcb, interior_height_mm=2.5, source='test datasheet')
    placements = C.proposed_placements(pcb, sug)
    refs = {p['reference'] for p in placements}
    expect('U3' not in refs, f"no pose for locked U3, got {sorted(refs)}")
    expect('R1' not in refs, f"non-RF R1 not moved, got {sorted(refs)}")
    expect('U1' in refs, f"unlocked RF part outside seated, got {sorted(refs)}")
    notes = ' '.join(sug.notes)
    expect('U3 is locked and outside' in notes, f"U3 skip disclosed: {sug.notes}")
    again = len(sug.notes)
    C.proposed_placements(pcb, sug)
    expect(len(sug.notes) == again, "notes not duplicated on a second call")

    out = os.path.join(td, 'locked_out.kicad_pcb')
    summary = C.seat_rf_cans(
        pcb_path, out, interior_height_mm=2.5, source='test datasheet')
    expect('U3 is locked and outside' in ' '.join(summary['notes']),
           "summary notes carry the skip")
    placed = parse_kicad_pcb(out)
    a, b = pcb.footprints['U3'], placed.footprints['U3']
    expect(abs(a.x - b.x) < 1e-6 and abs(a.y - b.y) < 1e-6,
           f"U3 unmoved ({a.x},{a.y}) -> ({b.x},{b.y})")
    zone = tuple(sug.cans[0]['zone'])
    expect(_in_zone(placed.footprints['R1'], zone), "R1 stranger still inside zone")
    expect(_in_zone(placed.footprints['U1'], zone), "U1 seated inside zone")

    # A locked RF part already inside the zone stays put.
    sub = os.path.join(td, 'inside')
    os.makedirs(sub)
    pcb2 = parse_kicad_pcb(_board(sub, locked=('U1',), u1_xy=(20, 20)))
    sug2 = C.suggest_cans(pcb2, interior_height_mm=2.5, source='t')
    refs2 = {p['reference'] for p in C.proposed_placements(pcb2, sug2)}
    expect('U1' not in refs2, f"locked U1 not moved, got {sorted(refs2)}")

    # A locked shield can that a caller names as a member is not moved either.
    sug3 = C.suggest_cans(pcb, interior_height_mm=2.5, source='t')
    sug3.cans[0]['members']['F']['in'].append('SH1')
    pcb.footprints['SH1'].locked = True
    refs3 = {p['reference'] for p in C.proposed_placements(pcb, sug3)}
    expect('SH1' not in refs3, f"locked can not moved, got {sorted(refs3)}")


def _cli(args):
    return check([sys.executable, '-X', 'utf8',
                  os.path.join(ROOT, 'py_router', 'suggest_rf_cans.py')] + args,
                 accept=True)


def test_auto_place_toggle(td):
    print("auto-place is off by default; --place and the sidecar turn it on")
    from rf_nets import SETTINGS_DEFAULTS, load_rf_rules_file, save_rf_rules_toml
    expect(SETTINGS_DEFAULTS['auto_place_cans'] is False, "default is off")
    expect(SETTINGS_DEFAULTS['sheet_can_membership'] is False,
           "sheet membership default off")

    pcb_path = _board(td)
    toml = os.path.join(td, 'rf_rules.toml')
    expect(C.auto_place_enabled(pcb_path) is False, "no sidecar: off")
    expect(C.auto_place_enabled(pcb_path, requested=True) is True,
           "explicit request: on")
    save_rf_rules_toml(toml, {}, {})
    expect(load_rf_rules_file(toml)[1]['auto_place_cans'] is False,
           "saved default round-trips off")
    expect(load_rf_rules_file(toml)[1]['sheet_can_membership'] is False,
           "sheet membership saved default off")
    expect(C.auto_place_enabled(pcb_path) is False, "sidecar default: off")

    base = ['--interior-height', '2.5', '--source', 'cli test']

    # Output board named but placement not requested: brief only, no seat.
    out = os.path.join(td, 'off_out.kicad_pcb')
    r = _cli([pcb_path, out] + base)
    expect(r.returncode == 0, f"exit {r.returncode}: {r.stdout[-300:]}")
    expect(not os.path.exists(out), "off: no board written, nothing seated")
    expect(os.path.isfile(C.design_brief_path(pcb_path)),
           "off: design brief still written")

    # Sidecar on: seats without --place.
    save_rf_rules_toml(toml, {}, {'auto_place_cans': True})
    expect(load_rf_rules_file(toml)[1]['auto_place_cans'] is True,
           "sidecar key round-trips on")
    expect(C.auto_place_enabled(pcb_path) is True, "sidecar on")
    out_on = os.path.join(td, 'on_out.kicad_pcb')
    r = _cli([pcb_path, out_on] + base)
    expect(r.returncode == 0 and os.path.isfile(out_on),
           f"sidecar on seats: exit {r.returncode}")
    expect(_in_zone(parse_kicad_pcb(out_on).footprints['U1'],
                    (12.62, 12.62, 27.38, 27.38)), "U1 seated in the can")

    # Sidecar on but no output board: nothing to seat into, brief only.
    r = _cli([pcb_path] + base)
    expect(r.returncode == 0, f"no output board: exit {r.returncode}")

    # Sidecar off again, --place still seats.
    save_rf_rules_toml(toml, {}, {'auto_place_cans': False})
    out_flag = os.path.join(td, 'flag_out.kicad_pcb')
    r = _cli([pcb_path, out_flag, '--place'] + base)
    expect(r.returncode == 0 and os.path.isfile(out_flag),
           f"--place seats with the sidecar off: exit {r.returncode}")


def test_cli(td):
    print("suggest_rf_cans.py CLI")
    pcb_path = _board(td)
    jpath = os.path.join(td, 'sum.json')
    out = os.path.join(td, 'cli_out.kicad_pcb')
    r = check([sys.executable, '-X', 'utf8',
               os.path.join(ROOT, 'py_router', 'suggest_rf_cans.py'),
               pcb_path, out,
               '--interior-height', '2.5',
               '--source', 'cli test',
               '--place', '--json-out', jpath],
              accept=True)
    expect(r.returncode == 0, f"exit {r.returncode}: {r.stdout[-500:]}")
    with open(jpath, encoding='utf-8') as fh:
        doc = json.load(fh)
    expect(len(doc.get('cans') or []) == 1, str(doc.get('cans')))
    expect('U1' in (doc.get('rf_refs') or []), str(doc.get('rf_refs')))


def _board_two_inductors(td, l2_rot=0.0):
    shield_pads = ''.join(
        _pad(str(i + 1), lx, ly, '1', '"GND"')
        for i, (lx, ly) in enumerate([
            (-9, -9), (-3, -9), (3, -9), (9, -9),
            (9, -3), (9, 3), (9, 9), (3, 9),
            (-3, 9), (-9, 9), (-9, 3), (-9, -3),
        ])
    )
    ind = 'Inductor_SMD:L_0805_2012Metric'
    l1_pads = (
        _pad('1', -0.75, 0, '2', '"RF_in"')
        + _pad('2', 0.75, 0, '1', '"GND"')
    )
    l2_pads = (
        _pad('1', -0.75, 0, '4', '"RF_out"')
        + _pad('2', 0.75, 0, '1', '"GND"')
    )
    body = (
        _fp('RF_Shielding:Shield_18x18mm', 'SH1', 20, 20, shield_pads,
            value='Shield')
        + _fp(ind, 'L1', 5, 35, l1_pads, value='3.3nH')
        + _fp(ind, 'L2', 8, 35, l2_pads, value='3.3nH', rot=l2_rot)
    )
    pcb = os.path.join(td, 'ind.kicad_pcb')
    with open(pcb, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_pcb
  (version 20241229)
  (general (thickness 1.6))
  (layers
    (0 "F.Cu" signal)
    (25 "Edge.Cuts" user)
  )
  (net 0 "")
  (net 1 "GND")
  (net 2 "RF_in")
  (net 4 "RF_out")
{body}
  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1) (type default))
    (fill none) (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))
)
''')
    pro = os.path.join(td, 'ind.kicad_pro')
    with open(pro, 'w', encoding='utf-8') as fh:
        fh.write('''{
  "net_settings": {
    "classes": [
      {"name": "Default", "clearance": 0.2, "track_width": 0.2,
       "via_diameter": 0.6, "via_drill": 0.3},
      {"name": "RF_145M", "clearance": 0.2, "track_width": 0.3,
       "via_diameter": 0.6, "via_drill": 0.3}
    ],
    "netclass_patterns": [{"netclass": "RF_145M", "pattern": "RF_*"}]
  }
}
''')
    return pcb


def test_pack_no_overlap_and_inductor_orthogonal(td):
    print("pack: no courtyard overlap, inductors ~90 degrees")
    pcb_path = _board_two_inductors(td)
    pcb = parse_kicad_pcb(pcb_path)
    pcb.source_path = pcb_path
    sug = C.suggest_cans(pcb, interior_height_mm=2.5, source='test')
    places = C.proposed_placements(pcb, sug)
    expect(len(places) >= 2, f"seated both inductors, got {places}")
    ctx = C._seat_context(pcb)
    poses = {}
    for p in places:
        poses[p['reference']] = (p['new_x'], p['new_y'], p['new_rotation'])
    for ref in ('L1', 'L2'):
        if ref not in poses:
            fp = pcb.footprints[ref]
            poses[ref] = (fp.x, fp.y, float(fp.rotation or 0))
    gap = ctx.rect_gap(
        C._grow_rect(C._court_at(ctx, 'L1', *poses['L1']), 0.5 * ctx.clearance),
        C._grow_rect(C._court_at(ctx, 'L2', *poses['L2']), 0.5 * ctx.clearance),
    )
    expect(gap >= -1e-6, f"L1/L2 courtyards do not overlap, gap={gap}")
    a1 = C._inductor_axis_deg(pcb.footprints['L1'], poses['L1'][2])
    a2 = C._inductor_axis_deg(pcb.footprints['L2'], poses['L2'][2])
    expect(C._axes_orthogonal(a1, a2), f"inductor axes {a1:.1f} vs {a2:.1f}")


def test_hv_clearance_respected(td):
    print("pack: high net-class clearance between HV pads")
    shield_pads = ''.join(
        _pad(str(i + 1), lx, ly, '1', '"GND"')
        for i, (lx, ly) in enumerate([
            (-9, -9), (9, -9), (9, 9), (-9, 9),
        ])
    )
    # Two 0805 caps on RF nets that map to different HV classes
    c1 = _pad('1', -0.5, 0, '2', '"/HV_A"') + _pad('2', 0.5, 0, '1', '"GND"')
    c2 = _pad('1', -0.5, 0, '3', '"/HV_B"') + _pad('2', 0.5, 0, '1', '"GND"')
    body = (
        _fp('RF_Shielding:Shield_18x18mm', 'SH1', 20, 20, shield_pads,
            value='Shield')
        + _fp('Capacitor_SMD:C_0805', 'C1', 6, 35, c1, value='10p')
        + _fp('Capacitor_SMD:C_0805', 'C2', 7, 35, c2, value='10p')
    )
    pcb = os.path.join(td, 'hv.kicad_pcb')
    with open(pcb, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_pcb (version 20241229) (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "GND") (net 2 "/HV_A") (net 3 "/HV_B")
{body}
  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1)) (fill none)
    (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))
)
''')
    pro = os.path.join(td, 'hv.kicad_pro')
    with open(pro, 'w', encoding='utf-8') as fh:
        fh.write('''{
  "net_settings": {
    "classes": [
      {"name": "Default", "clearance": 0.2, "track_width": 0.2,
       "via_diameter": 0.6, "via_drill": 0.3},
      {"name": "HV", "clearance": 1.0, "track_width": 0.5,
       "via_diameter": 0.8, "via_drill": 0.4}
    ],
    "netclass_assignments": [
      {"netclass": "HV", "netname": "/HV_A"},
      {"netclass": "HV", "netname": "/HV_B"}
    ]
  }
}
''')
    pcb_o = parse_kicad_pcb(pcb)
    pcb_o.source_path = pcb
    sug = C.suggest_cans(pcb_o, interior_height_mm=2.0, source='test')
    # C1/C2 are not RF nets -- only add them as in members for this unit test
    sug.cans[0]['members']['F']['in'] = ['C1', 'C2']
    places = C.proposed_placements(pcb_o, sug)
    expect(len(places) == 2, f"placed both caps, got {places}")
    ctx = C._seat_context(pcb_o)
    p1 = next(p for p in places if p['reference'] == 'C1')
    p2 = next(p for p in places if p['reference'] == 'C2')
    expect(not C._pads_illegal(ctx, 'C1', (p1['new_x'], p1['new_y'], 0.0),
                                'C2', (p2['new_x'], p2['new_y'], 0.0)),
           "HV pad clearance satisfied")


def _board_ic_pack(td, refs):
    """Shield can with SOIC RF ICs named in refs, starting outside the zone."""
    shield_pads = ''.join(
        _pad(str(i + 1), lx, ly, '1', '"GND"')
        for i, (lx, ly) in enumerate([
            (-9, -9), (-3, -9), (3, -9), (9, -9),
            (9, -3), (9, 3), (9, 9), (3, 9),
            (-3, 9), (-9, 9), (-9, 3), (-9, -3),
        ])
    )
    body = _fp('RF_Shielding:Shield_18x18mm', 'SH1', 20, 20, shield_pads,
               value='Shield')
    slots = [(5, 36), (8, 36), (11, 36), (14, 36)]
    for i, ref in enumerate(refs):
        x, y = slots[i % len(slots)]
        pads = (
            _pad('1', -1, 0, str(2 + i), f'"RF_{i}"')
            + _pad('2', 1, 0, '1', '"GND"')
        )
        body += _fp('Package_SO:SOIC-8', ref, x, y, pads, value='RFIC')
    pcb = os.path.join(td, 'ic.kicad_pcb')
    nets = '\n'.join(
        f'  (net {2 + i} "RF_{i}")' for i in range(len(refs)))
    with open(pcb, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_pcb (version 20241229) (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "GND")
{nets}
{body}
  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1)) (fill none)
    (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))
)
''')
    pro = os.path.join(td, 'ic.kicad_pro')
    with open(pro, 'w', encoding='utf-8') as fh:
        fh.write('''{
  "net_settings": {
    "classes": [
      {"name": "Default", "clearance": 0.2, "track_width": 0.2,
       "via_diameter": 0.6, "via_drill": 0.3},
      {"name": "RF_145M", "clearance": 0.2, "track_width": 0.3,
       "via_diameter": 0.6, "via_drill": 0.3}
    ],
    "netclass_patterns": [{"netclass": "RF_145M", "pattern": "RF_*"}]
  }
}
''')
    return pcb


def test_ic_first_seeding(td):
    print("IC-first can seating: 1 / 2 / 4 IC layouts")
    zone = (12.62, 12.62, 27.38, 27.38)
    for n, refs in ((1, ('U1',)), (2, ('U1', 'U2')), (4, ('U1', 'U2', 'U3', 'U4'))):
        sub = os.path.join(td, f'ic{n}')
        os.makedirs(sub, exist_ok=True)
        pcb_path = _board_ic_pack(sub, refs)
        pcb = parse_kicad_pcb(pcb_path)
        pcb.source_path = pcb_path
        sug = C.suggest_cans(pcb, interior_height_mm=2.5, source='test')
        places = {p['reference']: p for p in C.proposed_placements(pcb, sug)}
        for ref in refs:
            expect(ref in places, f"{n} ICs: seated {ref}, got {sorted(places)}")
            fp = pcb.footprints[ref]
            px = places[ref]['new_x']
            py = places[ref]['new_y']
            expect(zone[0] <= px <= zone[2] and zone[1] <= py <= zone[3],
                   f"{ref} inside zone at ({px},{py})")
        seeds = C._ic_seed_positions(zone, C._DEFAULT_WALL_MM, n)
        expect(len(seeds) == n, f"seed count {len(seeds)} for n={n}")
        if n == 1:
            cx = 0.5 * (zone[0] + zone[2])
            cy = 0.5 * (zone[1] + zone[3])
            u1 = places['U1']
            expect(abs(u1['new_x'] - cx) < 2.5 and abs(u1['new_y'] - cy) < 2.5,
                   f"one IC near centre ({u1['new_x']},{u1['new_y']})")
        if n >= 2:
            xs = sorted(places[r]['new_x'] for r in refs)
            expect(xs[-1] - xs[0] > 1.0, f"{n} ICs spread along axis")


def _board_three_inductors(td):
    shield_pads = ''.join(
        _pad(str(i + 1), lx, ly, '1', '"GND"')
        for i, (lx, ly) in enumerate([
            (-9, -9), (9, -9), (9, 9), (-9, 9),
        ])
    )
    ind = 'Inductor_SMD:L_0805_2012Metric'
    body = _fp('RF_Shielding:Shield_18x18mm', 'SH1', 20, 20, shield_pads,
               value='Shield')
    for i, ref in enumerate(('L1', 'L2', 'L3')):
        pads = (
            _pad('1', -0.75, 0, str(2 + i), f'"RF_{i}"')
            + _pad('2', 0.75, 0, '1', '"GND"')
        )
        body += _fp(ind, ref, 5 + i, 35, pads, value='2.2nH')
    pcb = os.path.join(td, 'l3.kicad_pcb')
    with open(pcb, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_pcb (version 20241229) (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "GND") (net 2 "RF_0") (net 3 "RF_1") (net 4 "RF_2")
{body}
  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1)) (fill none)
    (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))
)
''')
    pro = os.path.join(td, 'l3.kicad_pro')
    with open(pro, 'w', encoding='utf-8') as fh:
        fh.write('''{
  "net_settings": {
    "classes": [
      {"name": "Default", "clearance": 0.2, "track_width": 0.2,
       "via_diameter": 0.6, "via_drill": 0.3},
      {"name": "RF_145M", "clearance": 0.2, "track_width": 0.3,
       "via_diameter": 0.6, "via_drill": 0.3}
    ],
    "netclass_patterns": [{"netclass": "RF_145M", "pattern": "RF_*"}]
  }
}
''')
    return pcb


def test_three_inductor_spread(td):
    print("three inductors: 0/45/90 axis spread when feasible")
    pcb_path = _board_three_inductors(td)
    pcb = parse_kicad_pcb(pcb_path)
    pcb.source_path = pcb_path
    sug = C.suggest_cans(pcb, interior_height_mm=2.5, source='test')
    places = C.proposed_placements(pcb, sug)
    expect(len(places) >= 3, f"seated three inductors, got {places}")
    poses = {}
    for p in places:
        poses[p['reference']] = (p['new_x'], p['new_y'], p['new_rotation'])
    for ref in ('L1', 'L2', 'L3'):
        if ref not in poses:
            fp = pcb.footprints[ref]
            poses[ref] = (fp.x, fp.y, float(fp.rotation or 0))
    axes = sorted(C._inductor_axis_deg(pcb.footprints[r], poses[r][2])
                    for r in ('L1', 'L2', 'L3'))
    base = axes[0]
    rels = sorted({round((a - base) % 180, 0) for a in axes})
    import math
    has_spread = len(rels) >= 3
    pairwise_ortho = C._axes_orthogonal(axes[0], axes[1])
    separated = math.hypot(
        poses['L3'][0] - poses['L2'][0],
        poses['L3'][1] - poses['L2'][1]) > 0.5
    spread_ok = has_spread or (pairwise_ortho and separated)
    expect(spread_ok, f"inductor axes rel={rels} abs={axes}")


def test_progress_callback_reports_phases(td):
    print("progress: placing / rotating phases during pack")
    pcb_path = _board_two_inductors(td)
    pcb = parse_kicad_pcb(pcb_path)
    pcb.source_path = pcb_path
    sug = C.suggest_cans(pcb, interior_height_mm=2.5, source='test')
    messages = []

    def on_progress(message, percent=None):
        messages.append(str(message))

    C.proposed_placements(pcb, sug, progress=on_progress)
    joined = '\n'.join(messages)
    expect('checking component' in joined,
           f'reports checking N of M, got: {joined[:400]}')
    expect('placing component' in joined or 'reorienting component' in joined,
           f'reports placing or reorienting N of M, got: {joined[:400]}')
    expect(any('rotating' in m and 'for best match' in m for m in messages),
           f'reports inductor rotation, got: {joined[:400]}')


def test_pack_keeps_pose_when_no_legal_site(td):
    print("pack fallback keeps original pose (no can-centre stack)")
    # Tiny usable zone + a fixed obstacle so the only sites collide; the
    # moved inductor must stay at its start, not jump to the can centre.
    shield_pads = ''.join(
        _pad(str(i + 1), lx, ly, '1', '"GND"')
        for i, (lx, ly) in enumerate([
            (-4, -4), (4, -4), (4, 4), (-4, 4),
        ])
    )
    # Large fixed RF IC fills the interior; L1 starts outside and must seat.
    # After seating fails to find clearance, keep L1's last legal attempt —
    # assert we never emit two parts at the identical can centre.
    u1 = (_pad('1', -1.5, 0, '2', '"RF_in"')
          + _pad('2', 1.5, 0, '1', '"GND"'))
    l1 = (_pad('1', -0.75, 0, '3', '"RF_out"')
          + _pad('2', 0.75, 0, '1', '"GND"'))
    body = (
        _fp('RF_Shielding:Shield_8x8mm', 'SH1', 20, 20, shield_pads,
            value='Shield')
        + _fp('Package_SO:SOIC-8', 'U1', 20, 20, u1, value='RFAMP', locked=True)
        + _fp('Inductor_SMD:L_0805_2012Metric', 'L1', 5, 35, l1, value='3.3nH')
    )
    pcb = os.path.join(td, 'keep.kicad_pcb')
    with open(pcb, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_pcb (version 20241229) (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "GND") (net 2 "RF_in") (net 3 "RF_out")
{body}
  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1)) (fill none)
    (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))
)
''')
    with open(os.path.join(td, 'keep.kicad_pro'), 'w', encoding='utf-8') as fh:
        fh.write('''{"net_settings":{"classes":[
          {"name":"Default","clearance":0.2,"track_width":0.2,
           "via_diameter":0.6,"via_drill":0.3},
          {"name":"RF_145M","clearance":0.2,"track_width":0.3,
           "via_diameter":0.6,"via_drill":0.3}],
          "netclass_patterns":[{"netclass":"RF_145M","pattern":"RF_*"}]}}''')
    pcb_o = parse_kicad_pcb(pcb)
    pcb_o.source_path = pcb
    sug = C.suggest_cans(pcb_o, interior_height_mm=2.0, source='test')
    places = {p['reference']: p for p in C.proposed_placements(pcb_o, sug)}
    # Locked U1 must not move; if L1 is placed, it must not coincide with U1.
    expect('U1' not in places, f"locked U1 unmoved, got {places}")
    if 'L1' in places:
        u1 = pcb_o.footprints['U1']
        d = ((places['L1']['new_x'] - u1.x) ** 2
             + (places['L1']['new_y'] - u1.y) ** 2) ** 0.5
        expect(d > 0.05, f"L1 not stacked on U1/can centre, d={d}")


def test_cli_refuses_without_height():
    print("CLI requires --interior-height")
    r = check([sys.executable,
               os.path.join(ROOT, 'py_router', 'suggest_rf_cans.py'),
               'board.kicad_pcb'],
              refuse='interior-height', code=2)
    expect(r.returncode == 2, f"exit {r.returncode}")


def _shield_pads():
    return ''.join(
        _pad(str(i + 1), lx, ly, '1', '"GND"')
        for i, (lx, ly) in enumerate([
            (-9, -9), (-3, -9), (3, -9), (9, -9),
            (9, -3), (9, 3), (9, 9), (3, 9),
            (-3, 9), (-9, 9), (-9, 3), (-9, -3),
        ])
    )


def _board_four_cans_piled(td):
    """2x2 cans: PA stages in SH2/SH4 (local IC nets + PA_* matching),
    switches in SH1 (RF2), RFIC+atts piled in SH3 (RF_*). Mirrors the
    sdr-repeater failure mode where SH2/SH4 looked empty and placements=0."""
    body = (
        _fp('RF_Shielding:Shield_18x18mm', 'SH1', 50, 20, _shield_pads(),
            value='Shield')
        + _fp('RF_Shielding:Shield_18x18mm', 'SH2', 20, 20, _shield_pads(),
              value='Shield')
        + _fp('RF_Shielding:Shield_18x18mm', 'SH3', 20, 50, _shield_pads(),
              value='Shield')
        + _fp('RF_Shielding:Shield_18x18mm', 'SH4', 50, 50, _shield_pads(),
              value='Shield')
    )
    # SH1: switch on RF2 (not RF_*)
    sw = (_pad('1', -1, 0, '10', '"RF2"')
          + _pad('2', 1, 0, '1', '"GND"'))
    body += _fp('Package_SO:SOIC-8', 'U6', 50, 20, sw, value='SW')
    # SH2: PA IC with local nets + matching cap on PA_UHF_IN
    pa_u = (_pad('1', -1, 0, '11', '"Net-(U1-RF)"')
            + _pad('2', 1, 0, '1', '"GND"')
            + _pad('3', 0, -1, '12', '"+5V"')
            + _pad('4', 0, 1, '1', '"GND"'))
    c_uhf = (_pad('1', -0.5, 0, '13', '"PA_UHF_IN"')
             + _pad('2', 0.5, 0, '11', '"Net-(U1-RF)"'))
    body += _fp('Package_DFN_QFN:QFN-16', 'U1', 20, 20, pa_u, value='PAUHF')
    body += _fp('Capacitor_SMD:C_0402', 'C1', 18, 18, c_uhf, value='10p')
    # SH4: VHF PA similarly
    pa_v = (_pad('1', -1, 0, '14', '"Net-(U2-RF)"')
            + _pad('2', 1, 0, '1', '"GND"')
            + _pad('3', 0, -1, '12', '"+5V"')
            + _pad('4', 0, 1, '1', '"GND"'))
    c_vhf = (_pad('1', -0.5, 0, '15', '"PA_VHF_IN"')
             + _pad('2', 0.5, 0, '14', '"Net-(U2-RF)"'))
    body += _fp('Package_DFN_QFN:QFN-16', 'U2', 50, 50, pa_v, value='PAVHF')
    body += _fp('Capacitor_SMD:C_0402', 'C2', 48, 48, c_vhf, value='10p')
    # SH3: three RF_* ICs piled near each other (not on IC-first seeds)
    for i, (ref, net, xy) in enumerate((
            ('U10', 'RF_IN', (17, 48)),
            ('U11', 'RF_IN_ATT', (20, 48)),
            ('U12', 'RF_OUT', (23, 48)))):
        pads = (_pad('1', -1, 0, str(2 + i), f'"{net}"')
                + _pad('2', 1, 0, '1', '"GND"'))
        body += _fp('Package_SO:SOIC-8', ref, xy[0], xy[1], pads, value='RFIC')
    pcb = os.path.join(td, 'four.kicad_pcb')
    with open(pcb, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_pcb (version 20241229) (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "GND") (net 2 "RF_IN") (net 3 "RF_IN_ATT") (net 4 "RF_OUT")
  (net 10 "RF2") (net 11 "Net-(U1-RF)") (net 12 "+5V") (net 13 "PA_UHF_IN")
  (net 14 "Net-(U2-RF)") (net 15 "PA_VHF_IN")
{body}
  (gr_rect (start 0 0) (end 70 70) (stroke (width 0.1)) (fill none)
    (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))
)
''')
    pro = os.path.join(td, 'four.kicad_pro')
    with open(pro, 'w', encoding='utf-8') as fh:
        fh.write('''{
  "net_settings": {
    "classes": [
      {"name": "Default", "clearance": 0.2, "track_width": 0.2,
       "via_diameter": 0.6, "via_drill": 0.3},
      {"name": "RF_435M", "clearance": 0.2, "track_width": 0.3,
       "via_diameter": 0.6, "via_drill": 0.3}
    ],
    "netclass_patterns": [{"netclass": "RF_435M", "pattern": "RF_*"}]
  }
}
''')
    return pcb


def test_four_cans_stage_membership_and_reseat(td):
    print("four cans: PA/switch stage membership + piled IC reseat")
    expect(C.is_rf_stage_net_name('PA_UHF_IN'), 'PA_UHF_IN is stage')
    expect(C.is_rf_stage_net_name('RF2'), 'RF2 is stage')
    expect(not C.is_rf_net_name('PA_UHF_IN'), 'PA_UHF_IN is not strict RF_*')
    expect(not C.is_rf_stage_net_name('PA_EN'), 'PA_EN is not stage')

    pcb_path = _board_four_cans_piled(td)
    pcb = parse_kicad_pcb(pcb_path)
    pcb.source_path = pcb_path
    sug = C.suggest_cans(pcb, interior_height_mm=2.5, source='test')
    by_ref = {row['ref']: row for row in sug.cans}
    expect(set(by_ref) == {'SH1', 'SH2', 'SH3', 'SH4'},
           f"four cans, got {sorted(by_ref)}")

    def _in(ref):
        return set((by_ref[ref].get('members') or {}).get('F', {}).get('in') or ())

    expect('U6' in _in('SH1'), f"SH1 claims switch, in={sorted(_in('SH1'))}")
    expect('U1' in _in('SH2') and 'C1' in _in('SH2'),
           f"SH2 claims PA front-end, in={sorted(_in('SH2'))}")
    expect({'U10', 'U11', 'U12'} <= _in('SH3'),
           f"SH3 keeps RF ICs, in={sorted(_in('SH3'))}")
    expect('U2' in _in('SH4') and 'C2' in _in('SH4'),
           f"SH4 claims VHF PA, in={sorted(_in('SH4'))}")
    expect(_in('SH2') and _in('SH4'), "SH2/SH4 are not empty")
    # Pad-only path (no .net): PA IC still claimed even when it shares no
    # direct net with the PA_* stubs (series of local nets in between).
    sug_pad = C.suggest_cans(
        pcb, interior_height_mm=2.5, source='test', netlist={})
    by_pad = {row['ref']: row for row in sug_pad.cans}

    def _in_pad(ref):
        return set((by_pad[ref].get('members') or {}).get('F', {}).get('in') or ())

    expect('U1' in _in_pad('SH2'),
           f"pad-only still claims U1 into SH2, got {sorted(_in_pad('SH2'))}")
    expect('U2' in _in_pad('SH4'),
           f"pad-only still claims U2 into SH4, got {sorted(_in_pad('SH4'))}")

    places = C.proposed_placements(pcb, sug)
    moved = {p['reference'] for p in places}
    expect({'U10', 'U11', 'U12'} & moved,
           f"piled SH3 ICs reseat off seeds, got {sorted(moved)}")
    expect(len(places) > 0, f"placements > 0, got {len(places)}")


def test_scrambled_rfic_chain_stays_one_can(td):
    """RF_* ICs sprinkled into different cans still assign as one chain."""
    print("scrambled RFIC chain → one can + pack unlocked in")
    pcb_path = _board_four_cans_piled(td)
    # Sprinkle U10/U11/U12 into SH4 / SH2 / SH1 (fixture piled at 17/20/23,48).
    text = open(pcb_path, encoding='utf-8').read()
    text = text.replace('(at 17 48)', '(at 50 50)', 1)  # U10 → SH4
    text = text.replace('(at 20 48)', '(at 20 20)', 1)  # U11 → SH2
    text = text.replace('(at 23 48)', '(at 50 20)', 1)  # U12 → SH1
    with open(pcb_path, 'w', encoding='utf-8') as fh:
        fh.write(text)
    pcb = parse_kicad_pcb(pcb_path)
    pcb.source_path = pcb_path
    # Sanity: ICs sit in different can zones
    cans = {c.ref: c for c in C.find_shield_cans(pcb)}
    expect(C._fp_in_zone(pcb.footprints['U10'], cans['SH4'].zone), 'U10 in SH4')
    expect(C._fp_in_zone(pcb.footprints['U11'], cans['SH2'].zone), 'U11 in SH2')
    expect(C._fp_in_zone(pcb.footprints['U12'], cans['SH1'].zone), 'U12 in SH1')

    sug = C.suggest_cans(pcb, interior_height_mm=2.5, source='test')
    by_ref = {row['ref']: row for row in sug.cans}

    def _in(ref):
        return set((by_ref[ref].get('members') or {}).get('F', {}).get('in') or ())

    homes = [ref for ref in ('SH1', 'SH2', 'SH3', 'SH4')
             if {'U10', 'U11', 'U12'} <= _in(ref)]
    expect(len(homes) == 1,
           f"RFIC chain in exactly one can, homes={homes} "
           f"SH1={sorted(_in('SH1'))} SH2={sorted(_in('SH2'))} "
           f"SH3={sorted(_in('SH3'))} SH4={sorted(_in('SH4'))}")
    places = C.proposed_placements(pcb, sug)
    moved = {p['reference'] for p in places}
    # At least the two ICs that are outside the chosen can must move.
    home = homes[0]
    outside_ics = {'U10', 'U11', 'U12'} - {
        r for r in ('U10', 'U11', 'U12')
        if C._fp_in_zone(pcb.footprints[r],
                         tuple(by_ref[home]['zone']))
    }
    expect(outside_ics <= moved,
           f"wrong-can RF ICs move into {home}, outside={sorted(outside_ics)} "
           f"moved={sorted(moved)}")


def test_antenna_coupler_prefers_can_near_port(td):
    """Filter/coupler on RF_antenna sits in the can nearest the J-port."""
    print("antenna coupler → can nearest J1 (not far SH slot)")
    expect(C.is_antenna_net_name('RF_antenna'), 'RF_antenna')
    expect(C.is_antenna_net_name('/RF_antenna'), '/RF_antenna')
    expect(C.is_antenna_net_name('RF-antenna'), 'RF-antenna')
    expect(not C.is_antenna_net_name('RF_ATT'), 'RF_ATT is not antenna port')

    # Four cans; J1+U3 on RF_antenna at the right. Coupler must claim the
    # nearer right-hand can (SH2), not the name-slot SH1 on the left.
    body = (
        _fp('RF_Shielding:Shield_18x18mm', 'SH1', 20, 20, _shield_pads(),
            value='Shield')
        + _fp('RF_Shielding:Shield_18x18mm', 'SH2', 50, 20, _shield_pads(),
              value='Shield')
        + _fp('RF_Shielding:Shield_18x18mm', 'SH3', 20, 50, _shield_pads(),
              value='Shield')
        + _fp('RF_Shielding:Shield_18x18mm', 'SH4', 50, 50, _shield_pads(),
              value='Shield')
    )
    # Antenna SMA outside to the right of SH2.
    j1 = (_pad('1', 0, 0, '20', '"/RF_antenna"')
          + _pad('2', 1, 0, '1', '"GND"'))
    body += _fp('Connector_Coaxial:SMA', 'J1', 70, 20, j1, value='ANT')
    # Coupler currently piled in far SH1, but on RF_antenna with J1.
    u3 = (_pad('1', -1, 0, '20', '"/RF_antenna"')
          + _pad('2', 1, 0, '1', '"GND"')
          + _pad('3', 0, 1, '21', '"VHF/UHF-OUT"'))
    body += _fp('Package_SO:SOIC-8', 'U3', 20, 20, u3, value='COUPLER')
    # Occupant RFIC chain keeps SH3 busy so filter cannot share it.
    for i, (ref, net, xy) in enumerate((
            ('U10', 'RF_IN', (17, 48)),
            ('U11', 'RF_IN_ATT', (20, 48)),
            ('U12', 'RF_OUT', (23, 48)))):
        pads = (_pad('1', -1, 0, str(2 + i), f'"{net}"')
                + _pad('2', 1, 0, '1', '"GND"'))
        body += _fp('Package_SO:SOIC-8', ref, xy[0], xy[1], pads, value='RFIC')
    pcb_path = os.path.join(td, 'ant.kicad_pcb')
    with open(pcb_path, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_pcb (version 20241229) (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "GND") (net 2 "RF_IN") (net 3 "RF_IN_ATT") (net 4 "RF_OUT")
  (net 20 "/RF_antenna") (net 21 "VHF/UHF-OUT")
{body}
  (gr_rect (start 0 0) (end 80 70) (stroke (width 0.1)) (fill none)
    (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))
)
''')
    pcb = parse_kicad_pcb(pcb_path)
    pcb.source_path = pcb_path
    pt = C._antenna_port_point(pcb)
    expect(pt is not None and abs(pt[0] - 70) < 0.1,
           f"antenna port at J1, got {pt}")
    sug = C.suggest_cans(pcb, interior_height_mm=2.5, source='test')
    by = {row['ref']: row for row in sug.cans}

    def _in(ref):
        return set((by[ref].get('members') or {}).get('F', {}).get('in') or ())

    expect('U3' in _in('SH2'),
           f"U3 near J1 → SH2, got SH1={sorted(_in('SH1'))} "
           f"SH2={sorted(_in('SH2'))} SH3={sorted(_in('SH3'))}")
    expect({'U10', 'U11', 'U12'} <= _in('SH3'),
           f"RFIC still SH3, got {sorted(_in('SH3'))}")
    places = C.proposed_placements(pcb, sug)
    u3p = next((p for p in places if p['reference'] == 'U3'), None)
    expect(u3p is not None, f"U3 moves toward antenna can, places={places}")
    if u3p:
        expect(u3p['new_x'] > 40,
               f"U3 seated on right (near J1), x={u3p['new_x']}")


def test_scrambled_roles_ignore_wrong_can_geometry(td):
    """Fully swapped front-ends still map by electrical role, not pose.

    sdr-repeater failure: UHF PA sitting in SH3 must still claim SH2, VHF PA
    in SH1 still claims SH4, RFIC pile in SH2 still claims SH3, switch in SH4
    still claims SH1 — and packing must move them (placements > 0).
    """
    print("scrambled roles → SH1 switch / SH2 UHF / SH3 RF / SH4 VHF")
    pcb_path = _board_four_cans_piled(td)
    pcb = parse_kicad_pcb(pcb_path)
    pcb.source_path = pcb_path
    # Move parts in-memory (file has duplicate can/part coords).
    # Homes: U6@SH1(50,20), U1@SH2(20,20), U10-12@SH3(20,50), U2@SH4(50,50).
    moves = {
        'U6': (50.0, 50.0),   # → SH4
        'U1': (20.0, 50.0),   # → SH3
        'C1': (18.0, 48.0),
        'U2': (50.0, 20.0),   # → SH1
        'C2': (48.0, 18.0),
        'U10': (17.0, 18.0),  # → SH2
        'U11': (20.0, 20.0),
        'U12': (23.0, 18.0),
    }
    for ref, (x, y) in moves.items():
        fp = pcb.footprints[ref]
        dx, dy = x - fp.x, y - fp.y
        fp.x, fp.y = x, y
        for p in fp.pads or ():
            p.global_x = float(p.global_x) + dx
            p.global_y = float(p.global_y) + dy
    cans = {c.ref: c for c in C.find_shield_cans(pcb)}
    expect(C._fp_in_zone(pcb.footprints['U1'], cans['SH3'].zone),
           'U1 piled in SH3')
    expect(C._fp_in_zone(pcb.footprints['U2'], cans['SH1'].zone),
           'U2 piled in SH1')
    expect(C._fp_in_zone(pcb.footprints['U6'], cans['SH4'].zone),
           'U6 piled in SH4')
    expect(C._fp_in_zone(pcb.footprints['U10'], cans['SH2'].zone),
           'U10 piled in SH2')

    sug = C.suggest_cans(pcb, interior_height_mm=2.5, source='test')
    by_ref = {row['ref']: row for row in sug.cans}

    def _in(ref):
        return set((by_ref[ref].get('members') or {}).get('F', {}).get('in') or ())

    expect('U6' in _in('SH1'), f"switch→SH1, got {sorted(_in('SH1'))}")
    expect('U1' in _in('SH2') and 'C1' in _in('SH2'),
           f"UHF PA→SH2, got {sorted(_in('SH2'))}")
    expect({'U10', 'U11', 'U12'} <= _in('SH3'),
           f"RFIC→SH3, got {sorted(_in('SH3'))}")
    expect('U2' in _in('SH4') and 'C2' in _in('SH4'),
           f"VHF PA→SH4, got {sorted(_in('SH4'))}")
    places = C.proposed_placements(pcb, sug)
    moved = {p['reference'] for p in places}
    expect(len(places) > 0, f"placements > 0, got {len(places)}")
    expect({'U1', 'U2', 'U6', 'U10', 'U11', 'U12'} & moved,
           f"wrong-can ICs move, moved={sorted(moved)}")


def test_netlist_rf_class_membership(td):
    print("export netlist: PA_MATCH / RF_ class expands can membership")
    expect(C.is_rf_stage_net_class('RF_50,PA_MATCH'), 'RF_50+PA_MATCH')
    expect(C.is_rf_stage_net_class('PA_MATCH'), 'PA_MATCH alone')
    expect(C.is_rf_stage_net_class('RF_435M'), 'RF_435M')
    expect(not C.is_rf_stage_net_class('Default'), 'Default not stage')
    expect(not C.is_rf_stage_net_class('high-power'), 'high-power not stage')

    # Minimal export .net: local matching stub classed PA_MATCH (no PA_* name).
    net_path = os.path.join(td, 'stub.net')
    with open(net_path, 'w', encoding='utf-8') as fh:
        fh.write('''(export (version "E")
  (nets
    (net
      (code "1")
      (name "GND")
      (class "Default")
      (node (ref "U1") (pin "2"))
    )
    (net
      (code "2")
      (name "Net-(U1-RF)")
      (class "RF_50,PA_MATCH")
      (node (ref "U1") (pin "1"))
      (node (ref "C1") (pin "1"))
    )
    (net
      (code "3")
      (name "RF_OUT")
      (class "RF_50,RF_435M")
      (node (ref "U12") (pin "1"))
      (node (ref "R15") (pin "1"))
    )
  )
)
''')
    doc = C.parse_export_netlist(net_path)
    expect('Net-(U1-RF)' in doc and 'RF_OUT' in doc, f"parsed nets {sorted(doc)}")
    refs = C.netlist_rf_stage_refs(doc)
    expect({'U1', 'C1', 'U12', 'R15'} <= refs, f"netlist stage refs {sorted(refs)}")

    # Board: only local net names on pads (no PA_UHF_IN / RF_* on U1/C1).
    # Without netlist, U1/C1 would not be stage; with netlist they are.
    shield = _shield_pads()
    u1 = (_pad('1', -1, 0, '2', '"Net-(U1-RF)"')
          + _pad('2', 1, 0, '1', '"GND"'))
    c1 = (_pad('1', -0.5, 0, '2', '"Net-(U1-RF)"')
          + _pad('2', 0.5, 0, '1', '"GND"'))
    body = (
        _fp('RF_Shielding:Shield_18x18mm', 'SH1', 20, 20, shield, value='Shield')
        + _fp('Package_DFN_QFN:QFN-16', 'U1', 20, 20, u1, value='PA')
        + _fp('Capacitor_SMD:C_0402', 'C1', 18, 18, c1, value='10p')
    )
    pcb_path = os.path.join(td, 'nl.kicad_pcb')
    with open(pcb_path, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_pcb (version 20241229) (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "GND") (net 2 "Net-(U1-RF)")
{body}
  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1)) (fill none)
    (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))
)
''')
    # Sibling .net next to the board (same basename).
    sibling = os.path.join(td, 'nl.net')
    with open(sibling, 'w', encoding='utf-8') as fh:
        fh.write(open(net_path, encoding='utf-8').read())

    pcb = parse_kicad_pcb(pcb_path)
    # Force pad-name-only census (parse sets source_path → would find sibling .net).
    board_only = C.rf_stage_component_refs(pcb, netlist={})
    expect('U1' not in board_only and 'C1' not in board_only,
           f"board pads alone miss local PA stub, got {sorted(board_only)}")
    with_nl = C.rf_stage_component_refs(pcb, pcb_path=pcb_path)
    expect({'U1', 'C1'} <= with_nl,
           f"sibling .net adds PA_MATCH refs, got {sorted(with_nl)}")

    sug = C.suggest_cans(
        pcb, interior_height_mm=2.5, source='test', pcb_path=pcb_path)
    inn = set((sug.cans[0].get('members') or {}).get('F', {}).get('in') or ())
    expect({'U1', 'C1'} <= inn, f"can in members from netlist, got {sorted(inn)}")
    expect(any('netlist' in (n or '') or '.net' in (n or '') for n in sug.notes),
           f"notes disclose netlist census: {sug.notes}")

    # Staged temp board (GUI autoplace): .net stays next to the real board.
    staged_dir = os.path.join(td, 'staged')
    os.makedirs(staged_dir, exist_ok=True)
    staged = os.path.join(staged_dir, 'snap.kicad_pcb')
    with open(staged, 'w', encoding='utf-8') as fh:
        fh.write(open(pcb_path, encoding='utf-8').read())
    expect(C.find_export_netlist(staged) is None,
           "staged path alone has no .net")
    expect(C.find_export_netlist(staged, fallback_path=pcb_path) == sibling,
           "fallback finds project .net")
    sug_st = C.suggest_cans(
        parse_kicad_pcb(staged), interior_height_mm=2.5, source='test',
        pcb_path=staged, netlist_pcb_path=pcb_path)
    inn_st = set((sug_st.cans[0].get('members') or {}).get('F', {}).get('in') or ())
    expect({'U1', 'C1'} <= inn_st,
           f"staged+fallback netlist membership, got {sorted(inn_st)}")


def test_sheet_can_membership(td):
    print("schematic sheetpaths assign PA support parts into the page's can")
    from rf_nets import SETTINGS_DEFAULTS, load_rf_rules_file, save_rf_rules_toml
    expect(SETTINGS_DEFAULTS['sheet_can_membership'] is False,
           "sheet membership default off")
    expect(C.sheet_can_membership_enabled(None) is False, "no board: off")

    # Two cans on two sheets. L6 only on +5V (missed by RF census) but shares
    # the VHF PA sheet with SH2; U1 is on the UHF sheet with SH1.
    shield = _shield_pads()
    u1 = (_pad('1', -1, 0, '2', '"PA_UHF_IN"')
          + _pad('2', 1, 0, '1', '"GND"'))
    u2 = (_pad('1', -1, 0, '3', '"PA_VHF_IN"')
          + _pad('2', 1, 0, '1', '"GND"'))
    l6 = (_pad('1', -0.5, 0, '4', '"+5V"')
          + _pad('2', 0.5, 0, '5', '"Net-(L6-Pad2)"'))
    body = (
        _fp('RF_Shielding:Shield_18x18mm', 'SH1', 20, 20, shield, value='Shield')
        + _fp('RF_Shielding:Shield_18x18mm', 'SH2', 60, 20, shield, value='Shield')
        + _fp('Package_DFN_QFN:QFN-16', 'U1', 50, 50, u1, value='PA_UHF')
        + _fp('Package_DFN_QFN:QFN-16', 'U2', 70, 50, u2, value='PA_VHF')
        + _fp('Inductor_SMD:L_0805', 'L6', 80, 50, l6, value='56nH')
    )
    pcb_path = os.path.join(td, 'sheets.kicad_pcb')
    with open(pcb_path, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_pcb (version 20241229) (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (25 "Edge.Cuts" user))
  (net 0 "") (net 1 "GND") (net 2 "PA_UHF_IN") (net 3 "PA_VHF_IN")
  (net 4 "+5V") (net 5 "Net-(L6-Pad2)")
{body}
  (gr_rect (start 0 0) (end 100 60) (stroke (width 0.1)) (fill none)
    (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))
)
''')
    sibling = os.path.join(td, 'sheets.net')
    with open(sibling, 'w', encoding='utf-8') as fh:
        fh.write('''(export (version "E")
  (components
    (comp (ref "SH1")
      (sheetpath (names "/RF power amp/") (tstamps "/1/")))
    (comp (ref "U1")
      (sheetpath (names "/RF power amp/") (tstamps "/1/")))
    (comp (ref "SH2")
      (sheetpath (names "/RF power amp VHF/") (tstamps "/2/")))
    (comp (ref "U2")
      (sheetpath (names "/RF power amp VHF/") (tstamps "/2/")))
    (comp (ref "L6")
      (sheetpath (names "/RF power amp VHF/") (tstamps "/2/")))
  )
  (nets
    (net (code "1") (name "GND") (class "Default")
      (node (ref "U1") (pin "2")) (node (ref "U2") (pin "2")))
    (net (code "2") (name "PA_UHF_IN") (class "PA_MATCH")
      (node (ref "U1") (pin "1")))
    (net (code "3") (name "PA_VHF_IN") (class "PA_MATCH")
      (node (ref "U2") (pin "1")))
    (net (code "4") (name "+5V") (class "high-power")
      (node (ref "L6") (pin "1")))
    (net (code "5") (name "Net-(L6-Pad2)") (class "Default")
      (node (ref "L6") (pin "2")))
  )
)
''')
    paths = C.parse_export_netlist_sheetpaths(sibling)
    expect(paths.get('L6') == '/RF power amp VHF/', f"L6 sheet {paths.get('L6')}")
    expect(paths.get('SH2') == '/RF power amp VHF/', f"SH2 sheet {paths.get('SH2')}")

    pcb = parse_kicad_pcb(pcb_path)
    off = C.suggest_cans(
        pcb, interior_height_mm=2.5, source='test', pcb_path=pcb_path,
        sheet_can_membership=False)
    off_by = {c['ref']: set((c.get('members') or {}).get('F', {}).get('in') or ())
              for c in off.cans}
    expect('L6' not in off_by.get('SH1', set()) | off_by.get('SH2', set()),
           f"off: L6 not in cans, got {off_by}")

    on = C.suggest_cans(
        pcb, interior_height_mm=2.5, source='test', pcb_path=pcb_path,
        sheet_can_membership=True)
    on_by = {c['ref']: set((c.get('members') or {}).get('F', {}).get('in') or ())
             for c in on.cans}
    expect('L6' in on_by.get('SH2', set()),
           f"on: L6 in SH2 (VHF page), got {on_by}")
    expect('U1' in on_by.get('SH1', set()),
           f"on: U1 in SH1 (UHF page), got {on_by}")
    expect('U2' in on_by.get('SH2', set()),
           f"on: U2 in SH2, got {on_by}")
    expect(any('Sheet-path' in (n or '') for n in on.notes),
           f"notes disclose sheet membership: {on.notes}")

    toml = os.path.join(td, 'rf_rules.toml')
    save_rf_rules_toml(toml, {}, {'sheet_can_membership': True})
    expect(load_rf_rules_file(toml)[1]['sheet_can_membership'] is True,
           "sidecar key round-trips on")
    expect(C.sheet_can_membership_enabled(pcb_path) is True, "sidecar enables")
    via_toml = C.suggest_cans(
        pcb, interior_height_mm=2.5, source='test', pcb_path=pcb_path)
    via_in = set()
    for c in via_toml.cans:
        via_in |= set((c.get('members') or {}).get('F', {}).get('in') or ())
    expect('L6' in via_in, f"toml alone pulls L6 in, got {sorted(via_in)}")


def main():
    with tempfile.TemporaryDirectory() as td:
        for name in ('a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j', 'j2',
                     'j3', 'jant', 'k', 'l', 'm'):
            os.makedirs(os.path.join(td, name), exist_ok=True)
        test_suggest_and_place(os.path.join(td, 'a'))
        test_locked_parts_stay(os.path.join(td, 'b'))
        test_cli(os.path.join(td, 'c'))
        test_auto_place_toggle(os.path.join(td, 'd'))
        test_pack_no_overlap_and_inductor_orthogonal(os.path.join(td, 'e'))
        test_hv_clearance_respected(os.path.join(td, 'f'))
        test_progress_callback_reports_phases(os.path.join(td, 'g'))
        test_ic_first_seeding(os.path.join(td, 'h'))
        test_three_inductor_spread(os.path.join(td, 'i'))
        test_four_cans_stage_membership_and_reseat(os.path.join(td, 'j'))
        test_scrambled_rfic_chain_stays_one_can(os.path.join(td, 'j2'))
        test_scrambled_roles_ignore_wrong_can_geometry(os.path.join(td, 'j3'))
        test_antenna_coupler_prefers_can_near_port(os.path.join(td, 'jant'))
        test_netlist_rf_class_membership(os.path.join(td, 'k'))
        test_pack_keeps_pose_when_no_legal_site(os.path.join(td, 'l'))
        test_sheet_can_membership(os.path.join(td, 'm'))
    test_cli_refuses_without_height()
    if FAILS:
        print(f"{len(FAILS)} FAIL")
        for f in FAILS:
            print(' ', f)
        return 1
    print("ALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
