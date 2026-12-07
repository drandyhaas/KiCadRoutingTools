#!/usr/bin/env python3
"""Phase 3 spans a plane net's groups as the board has them, not as Phase 1
planned them.

A multipoint net's MST is planned in Phase 1 over the groups its existing
copper and its pour fill join at that moment. Every other net's main route
is laid between that plan and the net's Phase 3. A track across the pour
cuts a planned group in two; the cut-off pads then stood in no MST edge and
counted as connected through a group that no longer held them, so Phase 3
routed nothing for them and the step shipped them open.

The board (built here): a B.Cu GND pour strip holding GND pads TP1 (left
end) and TP4 (right end), GND pad TP2 on bare board right of the strip, and
a SIG net whose two pads face each other across the middle of the strip.
Routed in the order GND, SIG: GND's Phase 1 plans {TP1, TP4} + {TP2} and
routes its one edge; SIG then crosses the strip between TP1 and TP4; GND's
Phase 3 has no planned edge left.

Checks:
  A. the step ends with every GND pad connected (authoritative grade)
  B. Phase 3 says it re-spanned the groups, and routed the edge
  C. with no cut (SIG not routed) Phase 3 re-spans nothing

    python3 tests/test_phase3_respans_cut_pour.py
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from run_utils import evidence                          # noqa: E402

FAILS = []
CUT_X = 155.0
TP1, TP4, TP2 = (151.0, 101.0), (159.0, 101.0), (163.0, 101.0)
RESPAN = 'split the planned groups'


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


_N = [0]


def _uid():
    _N[0] += 1
    return '00000000-0000-4000-8000-%012d' % _N[0]


def board_text():
    def tp_fp(ref, x, y, net='GND'):
        return (f'\t(footprint "test:TP" (layer "B.Cu") (uuid "{_uid()}") (at {x} {y})\n'
                f'\t\t(property "Reference" "{ref}" (at 0 -1 0) (layer "B.SilkS") '
                f'(uuid "{_uid()}") (effects (font (size 0.5 0.5) (thickness 0.1)) '
                '(justify mirror)))\n'
                '\t\t(pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "B.Cu" "B.Mask") '
                f'(net "{net}") (uuid "{_uid()}"))\n\t)\n')
    return ('(kicad_pcb\n\t(version 20260206)\n\t(generator "test_phase3_respan")\n'
            '\t(generator_version "10.0")\n'
            '\t(general (thickness 1.6) (legacy_teardrops no))\n\t(paper "A4")\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(2 "B.Cu" signal)\n'
            '\t\t(1 "F.Mask" user)\n\t\t(3 "B.Mask" user)\n\t\t(25 "Edge.Cuts" user)\n\t)\n'
            '\t(setup (pad_to_mask_clearance 0))\n'
            '\t(net 0 "")\n\t(net 1 "GND")\n\t(net 2 "SIG")\n'
            + tp_fp('TP1', *TP1) + tp_fp('TP4', *TP4) + tp_fp('TP2', *TP2)
            + tp_fp('TP5', CUT_X, 99.0, 'SIG') + tp_fp('TP6', CUT_X, 103.0, 'SIG')
            + f'\t(gr_rect (start 145 95) (end 168 107) (stroke (width 0.05) (type default)) '
            f'(fill no) (layer "Edge.Cuts") (uuid "{_uid()}"))\n'
            f'\t(zone (net "GND") (layer "B.Cu") (uuid "{_uid()}") (hatch edge 0.5)\n'
            '\t\t(connect_pads yes (clearance 0.2)) (min_thickness 0.2)\n'
            '\t\t(fill yes (thermal_gap 0.2) (thermal_bridge_width 0.2) '
            '(island_removal_mode 0))\n'
            '\t\t(polygon (pts (xy 150 100) (xy 160 100) (xy 160 102) (xy 150 102)))\n'
            '\t)\n)\n')


def route(board, out, nets):
    # --quick: the main pass and Phase 3 alone -- no plane finalize, whose
    # repair would hide what Phase 3 left open.
    r = subprocess.run(
        [sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'),
         board, out, '--nets', *nets, '--ordering', 'original',
         '--layers', 'F.Cu', 'B.Cu', '--clearance', '0.2', '--track-width', '0.2',
         '--quick', '2', '--no-bga-zones'],
        capture_output=True, text=True, encoding='utf-8')
    return r.returncode, r.stdout + r.stderr


def open_pads(path, net_name):
    from kicad_parser import parse_kicad_pcb
    from check_connected import check_net_connectivity
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(evidence(path, 'routed board'))
    nid = next(n for n, net in pcb.nets.items() if net.name == net_name)
    res = check_net_connectivity(
        nid, [s for s in pcb.segments if s.net_id == nid],
        [v for v in pcb.vias if v.net_id == nid],
        [p for fp in pcb.footprints.values() for p in fp.pads if p.net_id == nid],
        [z for z in pcb.zones if z.net_id == nid], pcb_data=pcb)
    return pcb, nid, list(res['disconnected_pads'])


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='tp3respan_') as d:
        board = os.path.join(d, 'strip.kicad_pcb')
        with open(board, 'w', encoding='utf-8', newline='\n') as f:
            f.write(board_text())

        print('A/B. a track laid after the plan cuts the pour')
        out = os.path.join(d, 'cut.kicad_pcb')
        code, log = route(board, out, ['GND', 'SIG'])
        check('the route step ran', code == 0 and os.path.isfile(out),
              f'exit {code}: {log[-300:]}')
        pcb, gnd, opens = open_pads(out, 'GND')
        sig = next(n for n, net in pcb.nets.items() if net.name == 'SIG')
        crossing = [s for s in pcb.segments if s.net_id == sig and s.layer == 'B.Cu'
                    and min(s.start_y, s.end_y) < 101.0 < max(s.start_y, s.end_y)
                    and 150.0 < s.start_x < 160.0]
        check('precondition: SIG crosses the strip between TP1 and TP4',
              bool(crossing), f'{len(crossing)} segment(s)')
        check('every GND pad is connected at the end of the step', not opens,
              f'open: {opens}')
        check('Phase 3 re-spanned the groups', RESPAN in log)

        print('C. no cut, no re-span')
        out2 = os.path.join(d, 'whole.kicad_pcb')
        code2, log2 = route(board, out2, ['GND'])
        check('the route step ran', code2 == 0 and os.path.isfile(out2),
              f'exit {code2}: {log2[-300:]}')
        check('Phase 3 keeps the plan when nothing cut it', RESPAN not in log2)
        check('every GND pad is connected', not open_pads(out2, 'GND')[2])
    print()
    if FAILS:
        print(f'FAILED: {len(FAILS)} check(s)')
        for f in FAILS:
            print('  - ' + f)
        sys.exit(1)
    print('ALL PASS')
