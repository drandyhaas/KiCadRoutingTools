#!/usr/bin/env python3
"""A via end's run moved onto another layer is held off that layer's copper at the rule itself, the copper read as
check_drc grades it, and the bus step's own DRC grades at KiCad's tolerance (awx/relayer.py clashes;
awx/whole_route.py DRC_TOL).

  python3 tests/test_622_relayer_moved_run_rule.py

The relayer moves a via end's run (its stub from the via out) onto the layer the solve chose, the same path, and the
solve chose it among the layers relayer.clashes left it: each layer whose copper comes within the rule of the run is
banned. The test held every layer at the rule less SLACK (0.01 mm, the fanout's grid laying a hair under the rule),
and read a pad as its square box -- so a run moved onto the back stood 0.0819 from a capacitor's pad there, 0.09
asked, and the step's own check_drc, at a tolerance of 10% of the clearance, passed what KiCad's DRC failed.

On a synthetic four-layer board, a run of net A on In2.Cu (0.0762 wide) from its via out, the rule 0.09:
1. a rectangular pad of another net on B.Cu 0.0819 off the run: B.Cu banned, the pad named;
2. a track of another net 0.0819 off it on In1.Cu: In1.Cu banned; the same track on In2.Cu, the run's own layer, is
   the fanout's relation (SLACK): not banned there;
3. a rectangular pad 0.0905 off the run (over the rule): no layer banned;
4. a round ball whose square box comes 0.047 from the run's end and whose copper 0.094: not banned (the pad's copper,
   not its box);
5. a custom pad whose outline comes 0.05 from the run, its anchor 0.45 off: banned (its outline); the same pad
   turned away from the run, its outline 0.41 off: not banned -- read as the box round its anchor the parser gives
   it, it came 0.05 off;
6. two runs 0.085 apart (0.005 under the rule) laid on two layers: a pair kept on different layers; laid on one
   layer, the fanout's relation: not a pair;
7. the step's DRC tolerance is KiCad's own, every check_drc the bus step runs passes it, and on the board with the
   run moved onto B.Cu beside case 1's pad it finds the violation the old tolerance passed.
"""
import contextlib
import io
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if os.path.basename(
    os.path.dirname(os.path.abspath(__file__))) == 'tests' else os.getcwd()
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)

import relayer  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
CLEAR, W = 0.09, 0.0762
NETS = ['', 'A', 'P', 'C']
HEAD = ('(kicad_pcb (version 20240108) (generator "synth") (generator_version "8.0")\n'
        '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
        '  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) '
        '(37 "F.SilkS" user) (39 "F.Mask" user) (38 "B.Mask" user) (44 "Edge.Cuts" user))\n'
        '  (setup (pad_to_mask_clearance 0))')
EDGE = ('  (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) '
        '(uuid "edge"))')


def seg(x1, y1, x2, y2, net, layer, uid):
    return (f'  (segment (start {x1:.4f} {y1:.4f}) (end {x2:.4f} {y2:.4f}) (width {W}) (layer "{layer}") '
            f'(net {net}) (uuid "{uid}"))')


def via(x, y, net, uid):
    return f'  (via (at {x:.4f} {y:.4f}) (size 0.25) (drill 0.15) (layers "F.Cu" "B.Cu") (net {net}) (uuid "{uid}"))'


def fp(ref, x, y, side, pad):
    return (f'  (footprint "synth:{ref}" (layer "{side}") (uuid "{ref}") (at {x:.4f} {y:.4f})\n'
            f'    (property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS") (uuid "{ref}-r")\n'
            f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n    {pad}\n  )')


def run_a(layer='In2.Cu'):
    """net A's run: from its end at (11, 10) back along y = 10 to its via at (10, 10)"""
    return [via(10, 10, 1, 'va'), seg(11, 10, 10.5, 10, 1, layer, 'a1'), seg(10.5, 10, 10, 10, 1, layer, 'a2')]


def rect_pad(gap, side='B.Cu'):
    """a 0.46 x 0.40 pad of P below the run, its top edge `gap` off the run's copper"""
    cy = 10 + W / 2 + gap + 0.20
    return fp('C1', 10.6, cy, side, f'(pad "1" smd rect (at 0 0) (size 0.46 0.40) (layers "{side}" "{side[0]}.Mask") '
                                    f'(net 2 "P") (uuid "c1-1"))')


def board(items, tmp, name='b.kicad_pcb'):
    p = os.path.join(tmp, name)
    with open(p, 'w', encoding='utf-8') as f:
        f.write(HEAD + '\n' + '\n'.join([f'  (net {i} "{n}")' for i, n in enumerate(NETS)] + items + [EDGE]) + '\n)\n')
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return p, parse_kicad_pcb(p)


def runs_of(pcb, ends):
    """{(net, 0): ({id}, its run to its via)} for each (net, end point, layer)"""
    out = {}
    for nm, pt, L in ends:
        nid = next(i for i, n in pcb.nets.items() if n.name == nm)
        out[(nm, 0)] = ({nid}, relayer.run_to_via(pcb, nid, pt, L) or [])
    return out


def banned(items, tmp):
    _p, pcb = board(items, tmp)
    why = {}
    ban, _sep = relayer.clashes(pcb, runs_of(pcb, [('A', (11, 10), 'In2.Cu')]), LAYERS, CLEAR, why=why)
    return sorted(ban.get(('A', 0), ())), why


def main():
    tmp = tempfile.mkdtemp()
    _p, pcb = board(run_a(), tmp)
    r_ = runs_of(pcb, [('A', (11, 10), 'In2.Cu')])[('A', 0)][1]
    check('the fixture: net A\'s run reaches its via, two segments on In2.Cu', len(r_) == 2, len(r_))

    b, why = banned(run_a() + [rect_pad(0.0819)], tmp)
    check('1. a pad of another net 0.0819 off the run on B.Cu (0.09 the rule): B.Cu banned', b == ['B.Cu'], b)
    check('1. ...the pad named', 'C1.1' in str(why.get((('A', 0), 'B.Cu'))), why)

    trk = lambda L: seg(10.2, 10 + W + 0.0819, 10.9, 10 + W + 0.0819, 2, L, 'p1')   # noqa: E731
    b, _w = banned(run_a() + [trk('In1.Cu')], tmp)
    check('2. a track of another net 0.0819 off it on In1.Cu: In1.Cu banned', b == ['In1.Cu'], b)
    b, _w = banned(run_a() + [trk('In2.Cu')], tmp)
    check('2. the same track on In2.Cu, the layer the run is laid on: the fanout\'s relation, not banned', b == [], b)

    b, _w = banned(run_a() + [rect_pad(0.0905)], tmp)
    check('3. a pad 0.0905 off the run (over the rule): no layer banned', b == [], b)

    d = 0.175           # a 0.23 ball beyond the run's end, its centre (d, d) off it
    ball = fp('U1', 11 + d, 10 + d, 'F.Cu', '(pad "A1" smd circle (at 0 0) (size 0.23 0.23) (layers "F.Cu" "F.Mask") '
                                             '(net 2 "P") (uuid "u1-a1"))')
    b, _w = banned(run_a() + [ball], tmp)
    check('4. a round ball whose box comes 0.047 from the run and whose copper 0.094: not banned', b == [], b)

    y0 = 10 + W / 2 + 0.05 - 10.5

    def cust(sgn):
        pts = [(-0.3, sgn * y0), (0.3, sgn * y0), (0.3, -sgn * 0.1), (-0.3, -sgn * 0.1)]
        poly = ' '.join(f'(xy {x:.4f} {y:.4f})' for x, y in pts)
        return fp('U2', 10.5, 10.5, 'F.Cu', '(pad "1" smd custom (at 0 0) (size 0.1 0.1) (layers "F.Cu" "F.Mask") '
                                            '(net 2 "P") (options (clearance outline) (anchor circle)) '
                                            f'(primitives (gr_poly (pts {poly}) (width 0) (fill yes))) (uuid "u2-1"))')
    _p, pcb = board(run_a() + [cust(1)], tmp)
    p_ = pcb.footprints['U2'].pads[0]
    check('5. the fixture: the custom pad carries its outline', bool(getattr(p_, 'polygons', None)))
    b, _w = banned(run_a() + [cust(1)], tmp)
    check('5. a custom pad whose outline comes 0.05 from the run, its anchor 0.45 off: F.Cu banned', b == ['F.Cu'], b)
    _p, pcb = board(run_a() + [cust(-1)], tmp)
    p_ = pcb.footprints['U2'].pads[0]
    check('5. the fixture: the pad turned away, the box round its anchor reaching 0.05 from the run',
          abs(p_.global_y - p_.size_y / 2 - (10 + W / 2 + 0.05)) < 1e-6, (p_.global_y, p_.size_y))
    b, _w = banned(run_a() + [cust(-1)], tmp)
    check('5. ...its outline 0.41 off: not banned', b == [], b)

    yc = 10 + W + 0.085
    for LC, want in (('In1.Cu', True), ('In2.Cu', False)):
        _p, pcb = board(run_a() + [via(12, yc, 3, 'vc'), seg(10.2, yc, 12, yc, 3, LC, 'c1')], tmp)
        _ban, sep = relayer.clashes(pcb, runs_of(pcb, [('A', (11, 10), 'In2.Cu'), ('C', (10.2, yc), LC)]), LAYERS,
                                    CLEAR)
        got = (('A', 0), ('C', 0)) in [tuple(sorted(s_)) for s_ in sep]
        check(f'6. two runs 0.085 apart laid on In2.Cu and {LC}: '
              + ('a pair kept on different layers' if want else 'the fanout\'s relation, not a pair'), got == want, sep)

    import whole_route as wr
    from net_queries import KICAD_DRC_EPSILON_MM
    tol = getattr(wr, 'DRC_TOL', None)
    check('7. the bus step\'s DRC tolerance (whole_route.DRC_TOL) is KiCad\'s own',
          tol is not None and tol[0] == '--clearance-margin-mm' and abs(float(tol[1]) - KICAD_DRC_EPSILON_MM) < 1e-12,
          tol if tol is not None else 'no DRC_TOL: the step grades at a fraction of the clearance')
    left = []
    for f in ('route_bus.py', 'whole_route.py', 'group_ends.py', 'negotiated_buses.py', 'fanout_from_plan.py'):
        src = open(os.path.join(ROOT, 'awx', f), encoding='utf-8').read()
        left += [f'{f}: {m_.group(0)}' for m_ in re.finditer(r"'--clearance-margin'", src)]
    check('7. every check_drc the bus step runs passes it: no fraction of the clearance left', not left, left)
    p, _pcb = board(run_a('B.Cu') + [rect_pad(0.0819)], tmp, 'moved.kicad_pcb')
    found = {}
    for nm, args in (('step', list(tol or ('--clearance-margin', '0.1'))), ('fraction', ['--clearance-margin', '0.1'])):
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'check_drc.py'), p, '--clearance',
                            str(CLEAR), '--nets', 'A', '--no-size-checks', *args], capture_output=True, text=True)
        txt = r.stdout + r.stderr
        m = re.search(r'FOUND (\d+) DRC VIOLATIONS', txt)
        found[nm] = int(m.group(1)) if m else (0 if 'NO DRC VIOLATIONS' in txt else None)
    check('7. the run moved onto B.Cu beside the pad: the step\'s DRC finds it', (found['step'] or 0) > 0, found)
    check('7. ...which 10% of the clearance passed', found['fraction'] == 0, found)
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
