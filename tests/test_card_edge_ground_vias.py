#!/usr/bin/env python3
"""A ground finger of a card's edge has its via straight ahead of it (plan_together: tap_start's `finger`).

A pad of a poured net is given a via by the route step's plan, within 1 mm of the pad's middle. A finger is longer than
that, and no via may stand among the fingers: the finger's via had no place there, and the finger ran to whatever ground
via stood within 5 mm, or out, down a via, and back under the fingers on the ground's own layer.

A four-layer card, GND poured on In1.Cu, a row of nine fingers 4.3 mm long at a pitch of 1 mm: GND, a signal or two, GND ..
each signal with its partner above. Routed by route.py, all nets in one step:

  1. every ground finger has a ground via in its own column, before its inner end and within 2 mm of it;
  2. none among the fingers, and no track of any net under them on a layer without a finger;
  3. every signal is joined.

    python3 tests/test_card_edge_ground_vias.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS]

import test_2022_finger_band as edge                             # noqa: E402
from kicad_parser import parse_kicad_pcb                         # noqa: E402

NETS = ('GND', 'S1', 'S2', 'GND', 'S3', 'GND', 'S4', 'S5', 'GND')
X0, PITCH, LENGTH, MIDDLE = 6.0, 1.0, 4.3, 16.0                  # (the board 20 mm high: the fingers end 1.85 mm short of its edge)
INNER = MIDDLE - LENGTH / 2.0
failures = []


def ok(label, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {label}{(': ' + str(detail)) if detail else ''}")
    if not cond:
        failures.append(label)


def board(path):
    head = edge.HEAD.replace('\t\t(2 "B.Cu" signal)\n', '\t\t(4 "In1.Cu" signal)\n\t\t(6 "In2.Cu" signal)\n\t\t(2 "B.Cu" signal)\n')
    assert head != edge.HEAD
    plug = ['\t(footprint "Test:Plug"\n\t\t(layer "F.Cu")\n\t\t(at 0 0)\n', edge._ref('J1'), '\t\t(attr exclude_from_pos_files board_only)\n']
    for i, net in enumerate(NETS):
        plug.append(f'\t\t(pad "{i + 1}" connect rect\n\t\t\t(at {X0 + i * PITCH:g} {MIDDLE:g})\n\t\t\t(size 0.6 {LENGTH:g})\n'
                    f'\t\t\t(layers "F.Cu" "F.Mask")\n\t\t\t(net "{net}")\n\t\t)\n')
    plug.append('\t)\n')
    parts = [head, *plug] + [edge._pad(f'U{i}', 2.0 + 3.0 * i, 3.0, f'S{i}') for i in range(1, 6)]
    corners = [(0, 0), (20, 0), (20, 20), (0, 20)]
    parts += [edge._edge(*corners[i], *corners[(i + 1) % 4]) for i in range(4)]
    parts.append('\t(zone\n\t\t(net "GND")\n\t\t(layer "In1.Cu")\n\t\t(hatch edge 0.5)\n\t\t(connect_pads\n\t\t\t(clearance 0.2)\n\t\t)\n'
                 '\t\t(min_thickness 0.2)\n\t\t(fill yes\n\t\t\t(thermal_gap 0.3)\n\t\t\t(thermal_bridge_width 0.3)\n\t\t)\n'
                 '\t\t(polygon\n\t\t\t(pts\n\t\t\t\t(xy 0.5 0.5) (xy 19.5 0.5) (xy 19.5 19.5) (xy 0.5 19.5)\n\t\t\t)\n\t\t)\n\t)\n)\n')
    with open(path, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write(''.join(parts))
    return path


def main():
    with tempfile.TemporaryDirectory() as tmp:
        src, out, said = board(os.path.join(tmp, 'card.kicad_pcb')), os.path.join(tmp, 'out.kicad_pcb'), os.path.join(tmp, 'said.json')
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), src, out, '--nets', '*',
                            '--clearance', '0.15', '--track-width', '0.15', '--via-size', '0.5', '--via-drill', '0.3',
                            '--grid-step', '0.1', '--layers', 'F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu', '--layer-costs', '1.0', '-1.0', '1.0', '1.0',
                            '--json-out', said], capture_output=True, text=True, timeout=600)
        if r.returncode or not os.path.isfile(out):
            print(r.stdout[-3000:], r.stderr[-1500:])
            ok('route.py runs', False, f'exit {r.returncode}')
            return
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(out)
        name = {i: n.name for i, n in pcb.nets.items()}
        vias = [(v.x, v.y) for v in pcb.vias if name.get(v.net_id) == 'GND']
        without = [i + 1 for i, net in enumerate(NETS) if net == 'GND' and not any(
            abs(x - (X0 + i * PITCH)) <= PITCH / 2.0 and INNER - 2.0 <= y < INNER for x, y in vias)]
        ok('every ground finger has a ground via straight ahead of it', not without,
           f'fingers without: {without}; ground vias at {sorted((round(x, 2), round(y, 2)) for x, y in vias)}' if without else '')
        ok('no via stands among the fingers', not any(
            v.y > INNER and X0 - PITCH / 2.0 < v.x < X0 + (len(NETS) - 0.5) * PITCH for v in pcb.vias))
        ok('no track runs under them', not any(s.layer != 'F.Cu' and max(s.start_y, s.end_y) > INNER + 1e-6 for s in pcb.segments))
        with open(said, encoding='utf-8') as fh:
            doc = json.load(fh)
        ok('every signal is joined', not (doc.get('failed_single') or []) and not (doc.get('open_single') or []),
           (doc.get('failed_single'), doc.get('open_single')))


if __name__ == '__main__':
    main()
    print('PASS' if not failures else f'FAILED ({len(failures)}): {failures}')
    sys.exit(1 if failures else 0)
