#!/usr/bin/env python3
"""Write rf_test_board.kicad_pcb / .kicad_sch / .kicad_pro (run from this dir)."""
from __future__ import annotations

import os
import textwrap
import uuid as uuidlib

HERE = os.path.dirname(os.path.abspath(__file__))


def u():
    return str(uuidlib.uuid4())


def prop(name, value, at='0 0', layer='F.Fab', hide=True):
    hid = '\n\t\t(hide yes)' if hide else ''
    return f'''\t\t(property "{name}" "{value}"
\t\t\t(at {at} 0)
\t\t\t(layer "{layer}"){hid}
\t\t\t(uuid "{u()}")
\t\t\t(effects
\t\t\t\t(font
\t\t\t\t\t(size 1 1)
\t\t\t\t\t(thickness 0.15)
\t\t\t\t)
\t\t\t)
\t\t)'''


def pad(num, x, y, sx, sy, layers, net, npt=False, drill=0):
    kind = 'thru_hole' if drill else 'smd'
    d = f'\n\t\t\t(drill {drill})' if drill else ''
    npt_s = '\n\t\t\t(remove_unused_layers no)' if drill else ''
    net_s = f'\n\t\t\t(net {net[0]} "{net[1]}")' if net else ''
    return f'''\t\t(pad "{num}" {kind} roundrect
\t\t\t(at {x} {y})
\t\t\t(size {sx} {sy}){d}
\t\t\t(layers {layers})
\t\t\t(roundrect_rratio 0.25){net_s}
\t\t\t(uuid "{u()}")
\t\t)'''


def chip(ref, value, x, y, net1, net2, rot=0, fp='R_0402_1005Metric'):
    layers = '"F.Cu" "F.Mask" "F.Paste"'
    return f'''\t(footprint "{fp}"
\t\t(layer "F.Cu")
\t\t(uuid "{u()}")
\t\t(at {x} {y} {rot})
{prop("Reference", ref, "0 -1.2", "F.SilkS", False)}
{prop("Value", value, "0 1.2", "F.Fab", False)}
\t\t(attr smd)
{pad("1", -0.5, 0, 0.5, 0.6, layers, net1)}
{pad("2", 0.5, 0, 0.5, 0.6, layers, net2)}
\t)'''


def sma(ref, x, y, net_sig, net_gnd, rot=0):
    """Edge SMA: signal pad inward, two GND pads. Body hangs off the outline."""
    layers = '"F.Cu" "F.Mask" "F.Paste"'
    return f'''\t(footprint "SMA_Edge"
\t\t(layer "F.Cu")
\t\t(uuid "{u()}")
\t\t(at {x} {y} {rot})
{prop("Reference", ref, "0 -3.5", "F.SilkS", False)}
{prop("Value", "SMA", "0 3.5", "F.Fab", False)}
\t\t(attr smd)
{pad("1", 2.0, 0, 2.0, 1.2, layers, net_sig)}
{pad("2", 0.0, -2.5, 2.5, 1.5, layers, net_gnd)}
{pad("3", 0.0, 2.5, 2.5, 1.5, layers, net_gnd)}
\t)'''


def relay(ref, x, y, nets, rot=0):
    """Omron G6K-2F-Y style 8-pad DPDT. nets: dict pad->(id,name)."""
    layers = '"F.Cu" "F.Mask" "F.Paste"'
    # 2x4, 2.54 pitch, 7.62 row
    pos = {
        '1': (-3.81, -1.27), '2': (-1.27, -1.27), '3': (1.27, -1.27), '4': (3.81, -1.27),
        '8': (-3.81, 1.27), '7': (-1.27, 1.27), '6': (1.27, 1.27), '5': (3.81, 1.27),
    }
    pads = '\n'.join(pad(n, pos[n][0], pos[n][1], 1.4, 1.0, layers, nets[n])
                     for n in '12345678')
    return f'''\t(footprint "Relay_DPDT_Omron_G6K-2F-Y"
\t\t(layer "F.Cu")
\t\t(uuid "{u()}")
\t\t(at {x} {y} {rot})
{prop("Reference", ref, "0 -4", "F.SilkS", False)}
{prop("Value", "G6K-2F-Y", "0 4", "F.Fab", False)}
\t\t(attr smd)
{pads}
\t)'''


def sot23(ref, x, y, n1, n2, n3, rot=0):
    layers = '"F.Cu" "F.Mask" "F.Paste"'
    return f'''\t(footprint "SOT-23"
\t\t(layer "F.Cu")
\t\t(uuid "{u()}")
\t\t(at {x} {y} {rot})
{prop("Reference", ref, "0 -2.2", "F.SilkS", False)}
{prop("Value", "NPN", "0 2.2", "F.Fab", False)}
\t\t(attr smd)
{pad("1", -0.95, -1.0, 0.8, 0.7, layers, n1)}
{pad("2", 0.95, -1.0, 0.8, 0.7, layers, n2)}
{pad("3", 0.0, 1.1, 0.8, 0.7, layers, n3)}
\t)'''


def header(ref, x, y, nets, rot=90):
    """1x04 2.54 mm THT. nets list of 4 (id,name)."""
    layers = '"*.Cu" "*.Mask"'
    pads = []
    for i, net in enumerate(nets, start=1):
        pads.append(pad(str(i), 0, (i - 2.5) * 2.54, 1.7, 1.7, layers, net,
                        drill=1.0))
    return f'''\t(footprint "PinHeader_1x04_P2.54mm"
\t\t(layer "F.Cu")
\t\t(uuid "{u()}")
\t\t(at {x} {y} {rot})
{prop("Reference", ref, "2.5 0", "F.SilkS", False)}
{prop("Value", "HDR", "-2.5 0", "F.Fab", False)}
\t\t(attr through_hole)
{chr(10).join(pads)}
\t)'''


def shield(ref, x, y, net_gnd):
    """Project-local Laird BMI-S-102: pad 1 is the ground frame."""
    layers = '"F.Cu" "F.Mask" "F.Paste"'
    # Corners and mid-sides of the 16.5 mm can (from the copied footprint).
    spots = [
        (-8.15, -8.15, 1, 1), (-8.15, 0, 1, 3.8), (-8.15, 8.15, 1, 1),
        (8.15, -8.15, 1, 1), (8.15, 0, 1, 3.8), (8.15, 8.15, 1, 1),
        (0, -8.15, 3.8, 1), (0, 8.15, 3.8, 1),
    ]
    pads = '\n'.join(pad('1', px, py, sx, sy, layers, net_gnd) for px, py, sx, sy in spots)
    return f'''\t(footprint "rf_test_board:Shield_Laird_BMI-S_BMI-S-102_16.5x16.5x3.6mm"
\t\t(layer "F.Cu")
\t\t(uuid "{u()}")
\t\t(at {x} {y})
{prop("Reference", ref, "0 -10", "F.SilkS", False)}
{prop("Value", "BMI-S-102", "0 10", "F.Fab", False)}
\t\t(attr smd)
{pads}
\t)'''


def net_block():
    names = [
        '', 'GND', '+5V', 'RF_in', 'RF_thru', 'RF_att', 'RF_att_out',
        'RF_lpf', 'RF_out', 'RF_vhf_in', 'RF_vhf_out',
        'K1_COIL', 'K2_COIL', 'CTRL1', 'CTRL2',
    ]
    return '\n'.join(f'\t(net {i} "{n}")' for i, n in enumerate(names)), {
        n: (i, n) for i, n in enumerate(names)
    }


LAYERS = '''\t(layers
\t\t(0 "F.Cu" signal)
\t\t(4 "In1.Cu" signal)
\t\t(6 "In2.Cu" signal)
\t\t(2 "B.Cu" signal)
\t\t(9 "F.Adhes" user "F.Adhesive")
\t\t(11 "B.Adhes" user "B.Adhesive")
\t\t(13 "F.Paste" user)
\t\t(15 "B.Paste" user)
\t\t(5 "F.SilkS" user "F.Silkscreen")
\t\t(7 "B.SilkS" user "B.Silkscreen")
\t\t(1 "F.Mask" user)
\t\t(3 "B.Mask" user)
\t\t(17 "Dwgs.User" user "User.Drawings")
\t\t(19 "Cmts.User" user "User.Comments")
\t\t(21 "Eco1.User" user "User.Eco1")
\t\t(23 "Eco2.User" user "User.Eco2")
\t\t(25 "Edge.Cuts" user)
\t\t(27 "Margin" user)
\t\t(31 "F.CrtYd" user "F.Courtyard")
\t\t(29 "B.CrtYd" user "B.Courtyard")
\t\t(35 "F.Fab" user)
\t\t(33 "B.Fab" user)
\t)'''


def write_pcb(path, N):
    ox, oy = 100.0, 80.0
    w, h = 60.0, 40.0
    # Outline
    e = [
        (ox, oy), (ox + w, oy), (ox + w, oy + h), (ox, oy + h), (ox, oy)
    ]
    edges = []
    for (x1, y1), (x2, y2) in zip(e, e[1:]):
        edges.append(
            f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) '
            f'(stroke (width 0.05) (type solid)) (layer "Edge.Cuts") (uuid "{u()}"))')
    G = N['GND']
    fps = [
        sma('J1', ox + 0.5, oy + 12, N['RF_in'], G, 0),
        sma('J2', ox + w - 0.5, oy + 12, N['RF_out'], G, 180),
        sma('J3', ox + 0.5, oy + 32, N['RF_vhf_in'], G, 0),
        sma('J4', ox + w - 0.5, oy + 32, N['RF_vhf_out'], G, 180),
        # K1: COM=3 RF_in, NC=4 RF_thru, NO=2 RF_att, coil 1-8
        relay('K1', ox + 14, oy + 12, {
            '1': N['K1_COIL'], '8': N['+5V'],
            '3': N['RF_in'], '4': N['RF_thru'], '2': N['RF_att'],
            '6': G, '5': G, '7': G,
        }),
        relay('K2', ox + 32, oy + 12, {
            '1': N['K2_COIL'], '8': N['+5V'],
            '3': N['RF_lpf'], '4': N['RF_thru'], '2': N['RF_att_out'],
            '6': G, '5': G, '7': G,
        }),
        # 6 dB pi: 150 / 37.4 / 150 ohm (approx)
        chip('R1', '150', ox + 22, oy + 8, N['RF_att'], G),
        chip('R2', '37.4', ox + 23, oy + 12, N['RF_att'], N['RF_att_out']),
        chip('R3', '150', ox + 22, oy + 16, N['RF_att_out'], G),
        # LPF inside the can: C-L-C
        chip('C1', '10p', ox + 44, oy + 10, N['RF_lpf'], G, fp='C_0402_1005Metric'),
        chip('L1', '27n', ox + 46, oy + 12, N['RF_lpf'], N['RF_out'], fp='L_0402_1005Metric'),
        chip('C2', '10p', ox + 44, oy + 14, N['RF_out'], G, fp='C_0402_1005Metric'),
        shield('SH1', ox + 46, oy + 12, G),
        # VHF 0-ohm so RF_vhf_in / RF_vhf_out are two nets
        chip('R0', '0', ox + 30, oy + 32, N['RF_vhf_in'], N['RF_vhf_out']),
        # Drivers
        sot23('Q1', ox + 14, oy + 24, N['CTRL1'], G, N['K1_COIL']),
        chip('RB1', '4k7', ox + 10, oy + 24, N['CTRL1'], G),
        chip('D1', '1N4148', ox + 18, oy + 24, N['K1_COIL'], N['+5V'], fp='D_SOD-123'),
        sot23('Q2', ox + 32, oy + 24, N['CTRL2'], G, N['K2_COIL']),
        chip('D2', '1N4148', ox + 36, oy + 24, N['K2_COIL'], N['+5V'], fp='D_SOD-123'),
        chip('RB2', '4k7', ox + 28, oy + 24, N['CTRL2'], G),
        header('J5', ox + 8, oy + 38, [N['+5V'], G, N['CTRL1'], N['CTRL2']], 0),
    ]
    nets, _ = net_block()
    body = f'''(kicad_pcb
\t(version 20241229)
\t(generator "pcbnew")
\t(generator_version "9.0")
\t(general
\t\t(thickness 1.6)
\t)
\t(paper "A4")
\t(title_block
\t\t(title "RF test board")
\t\t(comment 1 "UHF 450 MHz path + VHF 144 MHz hop; unrouted input for route_rf.py")
\t)
{LAYERS}
\t(setup
\t\t(stackup
\t\t\t(layer "F.Cu" (type "copper") (thickness 0.035))
\t\t\t(layer "dielectric 1" (type "prepreg") (thickness 0.2) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))
\t\t\t(layer "In1.Cu" (type "copper") (thickness 0.035))
\t\t\t(layer "dielectric 2" (type "core") (thickness 1.065) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))
\t\t\t(layer "In2.Cu" (type "copper") (thickness 0.035))
\t\t\t(layer "dielectric 3" (type "prepreg") (thickness 0.2) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))
\t\t\t(layer "B.Cu" (type "copper") (thickness 0.035))
\t\t\t(copper_finish "None")
\t\t\t(dielectric_constraints no)
\t\t)
\t\t(pad_to_mask_clearance 0)
\t)
{nets}
{chr(10).join(fps)}
{chr(10).join(edges)}
)
'''
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(body)


def write_pro(path):
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(textwrap.dedent('''\
        {
          "board": {
            "design_settings": {
              "defaults": {
                "board_outline_line_width": 0.05,
                "copper_line_width": 0.2,
                "other_line_width": 0.1
              },
              "meta": { "version": 2 },
              "rule_severities": { "clearance": "error" },
              "rules": {
                "min_clearance": 0.15,
                "min_connection": 0.0,
                "min_copper_edge_clearance": 0.2,
                "min_hole_clearance": 0.25,
                "min_hole_to_hole": 0.25,
                "min_microvia_diameter": 0.2,
                "min_microvia_drill": 0.1,
                "min_resolved_spokes": 2,
                "min_silk_clearance": 0.0,
                "min_text_height": 0.8,
                "min_text_thickness": 0.08,
                "min_through_hole_diameter": 0.3,
                "min_track_width": 0.15,
                "min_via_annular_width": 0.07,
                "min_via_diameter": 0.45,
                "solder_mask_to_copper_clearance": 0.0,
                "use_height_for_length_calcs": true
              }
            }
          },
          "meta": { "filename": "rf_test_board.kicad_pro", "version": 3 },
          "net_settings": {
            "classes": [
              {
                "name": "Default",
                "clearance": 0.2,
                "track_width": 0.2,
                "via_diameter": 0.6,
                "via_drill": 0.3,
                "diff_pair_width": 0.2,
                "diff_pair_gap": 0.25,
                "microvia_diameter": 0.3,
                "microvia_drill": 0.1
              },
              {
                "name": "RF_450M",
                "clearance": 0.2,
                "track_width": 0.3,
                "via_diameter": 0.6,
                "via_drill": 0.3,
                "diff_pair_width": 0.2,
                "diff_pair_gap": 0.25,
                "microvia_diameter": 0.3,
                "microvia_drill": 0.1
              },
              {
                "name": "RF_144M",
                "clearance": 0.2,
                "track_width": 0.5,
                "via_diameter": 0.6,
                "via_drill": 0.3,
                "diff_pair_width": 0.2,
                "diff_pair_gap": 0.25,
                "microvia_diameter": 0.3,
                "microvia_drill": 0.1
              }
            ],
            "meta": { "version": 4 },
            "netclass_assignments": null,
            "netclass_patterns": [
              { "netclass": "RF_144M", "pattern": "RF_vhf_*" },
              { "netclass": "RF_450M", "pattern": "RF_*" }
            ]
          },
          "schematic": { "legacy_lib_dir": "", "legacy_lib_list": [] }
        }
        '''))


def write_sch(path):
    # A sheet that names the same nets so the project opens; symbols are boxes.
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(f'''(kicad_sch
\t(version 20250114)
\t(generator "eeschema")
\t(generator_version "9.0")
\t(uuid "{u()}")
\t(paper "A4")
\t(title_block
\t\t(title "RF test board")
\t\t(comment 1 "J1 RF_in -> K1 -> thru or 6 dB pi -> K2 -> LPF in SH1 -> J2 RF_out")
\t\t(comment 2 "J3 RF_vhf_in -> L1/L4 hop -> J4 RF_vhf_out; J5 +5V GND CTRL1 CTRL2")
\t)
\t(lib_symbols)
\t(text "UHF 450 MHz: J1 SMA RF_in - K1 G6K - RF_thru or R1/R2/R3 6dB pi - K2 - C1/L1/C2 LPF in SH1 - J2 SMA RF_out"
\t\t(exclude_from_sim no) (at 140 40 0)
\t\t(effects (font (size 1.5 1.5)) (justify left))
\t\t(uuid "{u()}")
\t)
\t(text "VHF 144 MHz: J3 SMA RF_vhf_in - R0 - J4 SMA RF_vhf_out (route L1-L4-L1 across the UHF path)"
\t\t(exclude_from_sim no) (at 140 50 0)
\t\t(effects (font (size 1.5 1.5)) (justify left))
\t\t(uuid "{u()}")
\t)
\t(text "K1/K2 coil drivers: Q1/Q2 NPN, RB1/RB2 4k7, D1/D2 flyback, Rcoil pull-up to +5V; J5 header"
\t\t(exclude_from_sim no) (at 140 60 0)
\t\t(effects (font (size 1.5 1.5)) (justify left))
\t\t(uuid "{u()}")
\t)
\t(sheet_instances
\t\t(path "/" (page "1"))
\t)
\t(embedded_fonts no)
)
''')


def write_fp_lib_table(path):
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('''(fp_lib_table
  (version 7)
  (lib (name "rf_test_board")(type "KiCad")(uri "${KIPRJMOD}/rf_test_board.pretty")(options "")(descr "Project-local footprints"))
)
''')


def main():
    _, N = net_block()
    write_pcb(os.path.join(HERE, 'rf_test_board.kicad_pcb'), N)
    write_pro(os.path.join(HERE, 'rf_test_board.kicad_pro'))
    write_sch(os.path.join(HERE, 'rf_test_board.kicad_sch'))
    write_fp_lib_table(os.path.join(HERE, 'fp-lib-table'))
    print('wrote rf_test_board.{kicad_pcb,kicad_pro,kicad_sch} and fp-lib-table')


if __name__ == '__main__':
    main()
