#!/usr/bin/env python3
"""The bus step's finder leaves out an array it has no lattice for, and says why.

The search of the ends lays its tracks on the lattice of the array's rows, read
along the board's axes. An array turned by 45 degrees stands there in rows 0.7 of
its pitch apart: at a pitch of 0.5 mm no track passes a via between two of them.
The bus was taken, its search ended with an error, and nothing was laid; the
finder (route_bus.bus_plan) and with it --find, the plugin's Bus tab and the
autorouter's plan had promised a bus. A module's few large lands inside its rim
made it a ball array too, with the same end.

  1. two arrays of 0.5 mm pitch sharing twelve nets: one along the axes is taken;
     turned by 45 degrees it is left, with the distance between its rows
  2. of 1.0 mm pitch and turned, it is taken: a track passes there
  3. asked at a wide via, an array is still taken where a finer rung of the step's
     own ladder leaves it a lattice, and left at that via where there is no rung
     below (--escalation off)
  4. a part with a rim of pins round four square lands wider than the pins' pitch
     is no ball array

    python3 tests/test_622_array_with_no_lattice.py
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), TESTS_DIR]

from kicad_parser import parse_kicad_pcb                         # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {what}{'' if ok else ': ' + str(detail)}")
    if not ok:
        FAILS.append(what)


def part(ref, x, y, turn, pads):
    """`pads` [(number, x, y, size x, size y, shape, net id, net name)], the part turned by `turn` degrees"""
    out = [f'\t(footprint "T:{ref}" (layer "F.Cu") (at {x} {y} {turn})',
           f'\t\t(property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.1))))']
    for n, px, py, sx, sy, shape, i, net in pads:
        out.append(f'\t\t(pad "{n}" smd {shape} (at {px:g} {py:g} {turn}) (size {sx} {sy}) (layers "F.Cu" "F.Mask")' + (f' (net {i} "{net}")' if net else '') + ')')
    return out + ['\t)']


def grid(pitch, ball, nets, n=8):
    """an n x n array, `nets` on its balls row by row from the third row in, supplies between"""
    pads, k = [], 0
    for r in range(n):
        for c in range(n):
            net = nets[k] if 2 <= c < n - 2 and k < len(nets) else ('GND' if (r + c) % 2 else 'VDD')
            k += net in nets
            pads.append((f'{"ABCDEFGH"[r]}{c + 1}', (c - (n - 1) / 2) * pitch, (r - (n - 1) / 2) * pitch, ball, ball, 'circle', net))
    return pads


def board(path, parts):
    ids = {}
    for _r, _x, _y, _t, pads in parts:
        for p in pads:
            ids.setdefault(p[6], len(ids) + 1)
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")', '\t(general (thickness 1.6))',
         '\t(paper "A4")', '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) '
         '(1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))', '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in ids.items()]
    for ref, x, y, turn, pads in parts:
        L += part(ref, x, y, turn, [(*p[:6], ids[p[6]], p[6]) for p in pads])
    for a, b in (((0, 0), (60, 0)), ((60, 0), (60, 40)), ((60, 40), (0, 40)), ((0, 40), (0, 0))):
        L.append(f'\t(gr_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts"))')
    with open(path, 'w') as f:
        f.write('\n'.join(L + [')']) + '\n')
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def main():
    import fab_tiers
    import route_bus as rb
    bus = [f'D{k}' for k in range(12)]
    fine = dict(clearance=.1, track_width=.1, via_size=.25, via_drill=.15)
    with tempfile.TemporaryDirectory() as tmp:
        def plan(turn, pitch, ball, sizes=fine, name='b', **escalation):
            path = os.path.join(tmp, name + '.kicad_pcb')
            pcb = board(path, [('U1', 15, 20, turn, grid(pitch, ball, bus)), ('U2', 42, 20, 0, grid(1.0, .4, bus[::-1]))])
            with contextlib.redirect_stdout(io.StringIO()):
                p = rb.bus_plan(pcb, rb.resolve_rules(path, log=lambda *a, **k: None, **sizes), **escalation)
            return [(b['src'], b['dest']) for b in p['buses']], [b['why'] for b in p['left']]
        took, left = plan(0, .5, .25)
        check('1. an array of 0.5 mm pitch along the axes is taken', len(took) == 1 and not left, (took, left))
        took, left = plan(45, .5, .25)
        check('   turned by 45 degrees it is left', not took and len(left) == 1, (took, left))
        check('   and the finder says why', left and "U1's rows of balls stand 0.35" in left[0] and '45 degrees' in left[0], left)
        took, left = plan(45, 1.0, .4)
        check('2. of 1.0 mm pitch and turned it is taken', len(took) == 1 and not left, (took, left))
        wide = dict(fine, via_size=.45, via_drill=.2)
        took, left = plan(0, .5, .25, wide)
        check('3. asked at a wide via it is taken: the ladder has a finer one', len(took) == 1, (took, left))
        was = fab_tiers.get_escalation_policy()
        took, left = plan(0, .5, .25, wide, escalation='off')
        check('   with no rung below that via (--escalation off) it is left', not took and len(left) == 1, (took, left))
        check("   and the asker's own policy stands", fab_tiers.get_escalation_policy() == was, fab_tiers.get_escalation_policy())
        plan(0, .5, .25, wide)
        for policy, n in (('off', 0), ('fab', 1)):
            r = subprocess.run([sys.executable, '-X', 'utf8', rb.__file__, os.path.join(tmp, 'b.kicad_pcb'), '--find', '--clearance', '.1', '--track-width', '.1',
                                '--via-size', '.45', '--via-drill', '.2', '--escalation', policy], capture_output=True, text=True)
            check(f'   so does the command line: --find --escalation {policy}, {n} bus(es)',
                  r.returncode == 0 and r.stdout.count('--bus U') == n and ('stand 0.500 mm apart' in r.stdout) == (n == 0), (r.stdout, r.stderr[-300:]))
        rim = [(k + 1, -6 + .8 * (k % 15), (-6.8, 6.8)[k // 15], .4, 1.2, 'rect', f'N{k}') for k in range(30)] + \
              [(31 + k, (-6.8, 6.8)[k // 15], -6 + .8 * (k % 15), 1.2, .4, 'rect', f'M{k}') for k in range(30)]
        lands = [(61 + k, x, y, 3.2, 3.2, 'rect', n) for k, (x, y, n) in enumerate(((-2, -2, 'GND'), (2, -2, 'VDD'), (-2, 2, 'VDD'), (2, 2, 'GND')))]
        pcb = board(os.path.join(tmp, 'module.kicad_pcb'), [('U3', 20, 20, 0, rim + lands)])
        check('4. a rim of pins round four large lands is no ball array', not rb.is_array(pcb.footprints['U3']))
    print('PASS' if not FAILS else f'FAIL: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
