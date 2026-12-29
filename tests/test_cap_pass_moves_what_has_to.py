#!/usr/bin/env python3
"""The step that clears the parts beneath an array off its fan-out (place_fanout_clearance.py) moves what has to move, by the least that serves.

  python3 tests/test_cap_pass_moves_what_has_to.py

A PART THAT HAS TO MOVE IS OFFERED EVERY ANGLE AT ONCE. The board: a ball array on the front, a capacitor from V to GND beneath it on the back, one of its pads on another net's via. The tracks of the
back leave two pockets it fits into. The near one, 1.7 mm off, holds a via of V under the place of its GND pad: turned by 180 degrees it stands
there with its V pad on V's own via. The far one, 1.9 mm off, is empty.

1. it goes to the near one, turned, and its V pad stands on the via of V;
2. unturned (--no-rotate) only the far one is left: the near one does not fit it so, and that is what it got before;
3. a second capacitor beside it, on nothing foreign, stays as it is.

WHAT STANDS ON NOTHING FOREIGN STAYS where the designer put it. The same array, its back empty but for a capacitor from V to GND:
4. with a via of V 0.5 mm past its V pad, which it would save by a move: it stays;
5. with a ball of V near it and no via: it stays;
6. a resistor that has to move, another net's via on its V pad, a ball of V above it and the pin its signal leads to below: it goes no farther from that
   pin than it stood.

ONE THAT HAS NO PLACE WHILE THE OTHERS STAND gets one when they move on, each to a clear place of its own. The back closed by tracks but for four
pockets in a row, each two mm from the next and so within a part's reach of its neighbours alone, capacitors in three, the first of them on a track:
7. all three move on by one pocket, the fourth is taken, nothing is left on foreign copper, and the two that made room are named.
"""
import contextlib
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d in ('py_router', 'py_placer', 'tests'):
    sys.path.insert(0, os.path.join(ROOT, d))

NEAR, FAR = (12.0, 13.7), (12.0, 10.1)          # (the middles of the two pockets; the capacitor stands at (12, 12))
BAD, N = [], [0]


def check(what, ok, more=''):
    N[0] += 1
    BAD.extend([what] * (not ok))
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {more}' if more else ''))


def board(path, pockets=(NEAR, FAR, (12, 12), (9.6, 12)), parts=(('C1', 12, 12), ('C2', 9.6, 12)), vias=((12.1, 11.6, 'X'), (12, 14.1, 'V')), more=(), x0=8.8, x1=15.2):
    """the array, PARTS beneath it on the back, each a capacitor from V to GND, and the back closed by tracks of W from X0 to X1 but for the POCKETS"""
    nets = {n: i + 1 for i, n in enumerate(('V', 'GND', 'X', 'W'))}
    out = ['(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")', '\t(general (thickness 1.6))',
           '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (31 "F.CrtYd" user) (29 "B.CrtYd" user))', '\t(net 0 "")']
    out += [f'\t(net {i} "{n}")' for n, i in nets.items()]
    balls = ''.join(f'\t\t(pad "{"ABCDEFGHJ"[r]}{c + 1}" smd circle (at {0.8 * c:g} {0.8 * r:g}) (size 0.4 0.4) (layers "F.Cu") (net {nets["W"]} "W"))\n' for r in range(9) for c in range(9))
    out.append('\t(footprint "synth:BGA81" (layer "F.Cu") (uuid "u1") (at 8.8 8.8)\n\t\t(property "Reference" "U1" (at 0 0 0) (layer "F.CrtYd"))\n' + balls + '\t)')
    for ref, x, y in parts:
        pads = ''.join(f'\t\t(pad "{k}" smd rect (at 0 {dy}) (size 0.4 0.5) (layers "B.Cu") (net {nets[n]} "{n}"))\n' for k, dy, n in ((1, -0.35, 'V'), (2, 0.35, 'GND')))
        out.append(f'\t(footprint "synth:C" (layer "B.Cu") (uuid "{ref}") (at {x} {y})\n\t\t(property "Reference" "{ref}" (at 0 0 0) (layer "B.CrtYd"))\n{pads}\t)')
    via = lambda x, y, n: f'\t(via (at {x} {y}) (size 0.3) (drill 0.15) (layers "F.Cu" "B.Cu") (net {nets[n]}))'               # noqa: E731
    out += [via(*v) for v in vias]
    out += [f'\t(segment (start {ax} {ay}) (end {bx} {by}) (width 0.1) (layer "B.Cu") (net {nets["X"]}))' for ax, ay, bx, by in more]
    # (0.3 mm apart)
    free = [(x - .36, y - .76, x + .36, y + .76) for x, y in pockets]
    for i in range(24):
        y, x = 8.9 + 0.3 * i, x0
        for a, _b, c, _d in sorted(q for q in free if q[1] - 0.03 < y < q[3] + 0.03):
            out.append(f'\t(segment (start {x} {y:.2f}) (end {a - 0.05:.2f} {y:.2f}) (width 0.1) (layer "B.Cu") (net {nets["W"]}))')
            x = c + 0.05
        out.append(f'\t(segment (start {x:.2f} {y:.2f}) (end {x1} {y:.2f}) (width 0.1) (layer "B.Cu") (net {nets["W"]}))')
    out.append('\t(gr_rect (start 0 0) (end 24 24) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts"))\n)')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(out) + '\n')


def open_back(path, ref='C1', other='GND', vias=(), v_ball=(0, 0), pin=None):
    """the array with a ball of V at V_BALL (column, row) and nothing on the back but the part REF from V to OTHER at (12, 12), its V pad above, and VIAS [(x, y, net)]; PIN: where a chip on the
    back has a pin of OTHER"""
    nets = {n: i + 1 for i, n in enumerate(('V', 'GND', 'X', 'W', 'S'))}
    ball = lambda c, r: ('V', ' (pinfunction "VDD") (pintype "power_in")') if (c, r) == v_ball else ('W', '')                 # noqa: E731
    out = ['(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")', '\t(general (thickness 1.6))',
           '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (31 "F.CrtYd" user) (29 "B.CrtYd" user))', '\t(net 0 "")']
    out += [f'\t(net {i} "{n}")' for n, i in nets.items()]
    balls = ''.join(f'\t\t(pad "{"ABCDEFGHJ"[r]}{c + 1}" smd circle (at {0.8 * c:g} {0.8 * r:g}) (size 0.4 0.4) (layers "F.Cu") (net {nets[ball(c, r)[0]]} "{ball(c, r)[0]}"){ball(c, r)[1]})\n'
                    for r in range(9) for c in range(9))
    out.append('\t(footprint "synth:BGA81" (layer "F.Cu") (uuid "u1") (at 8.8 8.8)\n\t\t(property "Reference" "U1" (at 0 0 0) (layer "F.CrtYd"))\n' + balls + '\t)')
    pads = ''.join(f'\t\t(pad "{k}" smd rect (at 0 {dy}) (size 0.4 0.5) (layers "B.Cu") (net {nets[n]} "{n}"))\n' for k, dy, n in ((1, -0.35, 'V'), (2, 0.35, other)))
    out.append(f'\t(footprint "synth:{ref[0]}" (layer "B.Cu") (uuid "{ref}") (at 12 12)\n\t\t(property "Reference" "{ref}" (at 0 0 0) (layer "B.CrtYd"))\n{pads}\t)')
    if pin:
        pads = ''.join(f'\t\t(pad "{k + 1}" smd rect (at {0.8 * k:g} 0) (size 0.4 0.4) (layers "B.Cu") (net {nets[other if not k else "W"]} "{other if not k else "W"}"))\n' for k in range(5))
        out.append(f'\t(footprint "synth:SOT" (layer "B.Cu") (uuid "u2") (at {pin[0]} {pin[1]})\n\t\t(property "Reference" "U2" (at 0 0 0) (layer "B.CrtYd"))\n{pads}\t)')
    out += [f'\t(via (at {x} {y}) (size 0.3) (drill 0.15) (layers "F.Cu" "B.Cu") (net {nets[n]}))' for x, y, n in ((20, 20, 'W'), *vias)]
    out.append('\t(gr_rect (start 0 0) (end 24 24) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts"))\n)')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(out) + '\n')


def main():
    from kicad_parser import parse_kicad_pcb
    from placement.fanout_clearance import repair_fanout_clearance

    room = []

    def run(path, **kw):
        """({part: (x, y, angle)}, [what is left on foreign copper]) of the pass on the board"""
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            pcb = parse_kicad_pcb(path)
            got = repair_fanout_clearance(pcb, path, clearance=0.1, **kw)
        room.append(got['made_room'])
        return {**{r: (f.x, f.y, 0.0) for r, f in pcb.footprints.items() if r[0] in 'CR'},
                **{m['reference']: (round(m['new_x'], 3), round(m['new_y'], 3), m['new_rotation'] % 360) for m in got['placements']}}, got['unresolved']
    with tempfile.TemporaryDirectory(prefix='cap_turns_') as td:
        f = os.path.join(td, 'b.kicad_pcb')
        board(f)
        at, left = run(f)
        off = lambda q, p: math.hypot(q[0] - p[0], q[1] - p[1])                                                           # noqa: E731
        check('1. turned into the near pocket, its V pad on the via of V', off(at['C1'], NEAR) < 0.25 and at['C1'][2] == 180 and not left, f'{at} {left}')
        plain, left = run(f, allow_rotations=False)
        check('2. unturned only the far pocket takes it', off(plain['C1'], FAR) < 0.25 and plain['C1'][2] == 0 and not left, f'{plain} {left}')
        check('3. what stands on nothing foreign stays', at['C2'] == (9.6, 12.0, 0.0), f"{at['C2']}")
        for what, kw in (
                ('4. a via of its net 0.5 mm past its pad: it stays', dict(vias=[(12, 10.9, 'V')])),
                ('5. a ball of its net near, no via: it stays', dict(v_ball=(5, 2)))):
            open_back(f, **kw)
            at, left = run(f)
            check(what, not left and at['C1'] == (12.0, 12.0, 0.0), f"{at['C1']}")
        open_back(f, ref='R1', other='S', vias=[(12, 11.65, 'X')], v_ball=(4, 2), pin=(12, 14))
        at, left = run(f)
        gap = lambda q: math.hypot(max(abs(12 - q[0]) - 0.4, 0), max(abs(14 - q[1] - 0.35) - 0.45, 0))                       # noqa: E731
        check('6. a resistor that has to move goes no farther from its pin', not left and at['R1'][:2] != (12.0, 12.0) and gap(at['R1']) <= gap((12, 12)) + 0.02, f"{at['R1']}: {gap((12, 12)):.2f} > {gap(at['R1']):.2f} mm")
        row = [(9 + 2 * k, 12) for k in range(4)]
        board(f, pockets=row, parts=[(f'C{k + 1}', *row[k]) for k in range(3)], vias=[(22, 22, 'W')], more=[(8.8, 11.6, 9.2, 11.6)], x0=4, x1=20)
        at, left = run(f)
        check('7. three move on by one place each', not left and all(off(at[f'C{k + 1}'], row[k + 1]) < 0.1 for k in range(3)) and room[-1] == {'C1': 'C2, C3'}, f'{at} {left} {room[-1]}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
