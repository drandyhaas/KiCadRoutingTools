#!/usr/bin/env python3
"""THE LATTICE GIVES A PIN BESIDE ITS PART'S OWN THERMAL PAD NO VIA (qfn_fanout.lattice_method.by_thermal_pad).

  python3 tests/test_qfn_lattice_pins_by_their_thermal_pad.py

The plan of all nets ties a supply's pin to its part's thermal pad where that is of its net, a quarter of a millimetre away, with no
via of its own. The lattice of a fine-pitch part still gave each such pin a via, on the thermal pad's edge: one more hole beside
those the pad has, and the plan found the pin served.

A 0.5 mm QFN-32 at 0.2 mm track and clearance, vias of 0.6 mm, the ground poured inside, its thermal pad on the ground with four
plated holes; two signals and three ground pins on its north face, a rail's two pins on the east.

1. The fan-out: no via for a ground pin, the rail's pins have theirs, both lanes out.
2. route.py on the board as fanned: every ground pin joined to the thermal pad by a track, none by a via, nothing open.
3. A locked track of another net between that row and the thermal pad: no way to tie them. The plan gives each a via of its own,
   and the lanes have the room before that: the lattice's vias had shut one of the two in.
4. The ground poured nowhere: the plan ties no such pin, and the lattice serves them as it did.
"""
import contextlib
import io
import json
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import evidence, tool  # noqa: E402
from test_qfn_lattice_ties import BODY, _pins  # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(('ok   ' if good else 'FAIL ') + what + (f' -- got {str(detail)[:500]}' if detail != '' and not good else ''))


def board(path, nets, wall=False, poured=True):
    """U1, a QFN-32 at (20, 20) whose pins carry NETS ({number: net}), its thermal pad 33 the ground's with four holes; each signal's test pad straight out of its pin;
    WALL: a locked track of another net between its north row and that pad; POURED: the ground on the first inner layer"""
    ids = iter(range(1, 10 ** 6))
    u = lambda: '00000000-0000-4000-8000-%012d' % next(ids)        # noqa: E731
    names = ['', 'GND', 'V', 'W', *sorted(set(nets.values()) - {'V', 'GND'})]
    net = lambda n: f'(net {names.index(n)} "{n}")' if n else ''    # noqa: E731

    def part(ref, x, y, pads):
        out = f'  (footprint "t:{ref}" (layer "F.Cu") (uuid "{u()}") (at {x:g} {y:g})\n    (property "Reference" "{ref}" (at 0 -4 0) (layer "F.SilkS") (uuid "{u()}"))\n'
        for k, px, py, sx, sy, n, hole in pads:
            kind, on = (f'thru_hole circle (at {px:g} {py:g}) (size {sx:g} {sy:g}) (drill {hole:g})', '"*.Cu"') if hole else (f'smd rect (at {px:g} {py:g}) (size {sx:g} {sy:g})', '"F.Cu" "F.Mask"')
            out += f'    (pad "{k}" {kind} (layers {on}) {net(n)} (uuid "{u()}"))\n'
        return out + '  )\n'
    its = [part('U1', 20, 20, [(k, x, y, sx, sy, nets.get(k, ''), 0) for k, x, y, sx, sy in _pins()] + [(33, 0, 0, 3.0, 3.0, 'GND', 0)]
                + [(33, x, y, 0.5, 0.5, 'GND', 0.3) for x in (-0.8, 0.8) for y in (-0.8, 0.8)])]
    for k, x, y, _sx, _sy in _pins():
        if nets.get(k, 'V') not in ('V', 'GND'):
            out = lambda v: v + 5 * (v > BODY / 2 - 1e-6) - 5 * (v < -BODY / 2 + 1e-6)        # noqa: E731
            its.append(part(f'TP{k}', 20 + out(x), 20 + out(y), [(1, 0, 0, 0.5, 0.5, nets[k], 0)]))
    its.append(part('C1', 30, 10, [(1, -0.5, 0, 0.6, 0.6, 'V', 0), (2, 0.5, 0, 0.6, 0.6, 'GND', 0)]))
    pts = '(xy 1 1) (xy 39 1) (xy 39 39) (xy 1 39)'
    if wall:
        its.append(f'  (segment (start 17.8 18.2) (end 22.2 18.2) (width 0.1) (locked yes) (layer "F.Cu") (net {names.index("W")}) (uuid "{u()}"))\n')
    for n, layer in (('GND', 'In1.Cu'), ('V', 'In2.Cu'))[not poured:]:
        its.append(f'  (zone (net {names.index(n)}) (net_name "{n}") (layer "{layer}") (uuid "{u()}") (hatch edge 0.5) (connect_pads (clearance 0.2)) (min_thickness 0.2)\n'
                   f'    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts {pts})) (filled_polygon (layer "{layer}") (pts {pts})))\n')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "t") (generator_version "9.0") (general (thickness 1.6)) (paper "A4")\n'
                 '  (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))\n'
                 '  (setup (pad_to_mask_clearance 0))\n' + ''.join(f'  (net {i} "{n}")\n' for i, n in enumerate(names)) + ''.join(its)
                 + f'  (gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) (uuid "{u()}"))\n)\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as fh:
        json.dump({'board': {'design_settings': {'rules': {'min_hole_to_hole': 0.25, 'min_copper_edge_clearance': 0.3}}},
                   'net_settings': {'classes': [dict(name='Default', clearance=0.2, track_width=0.2, via_diameter=0.6, via_drill=0.3)]}}, fh)


def run(script, *argv):
    r = subprocess.run([sys.executable, '-X', 'utf8', tool(script), *argv], capture_output=True, text=True, encoding='utf-8')
    m = re.findall(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    if not m:
        raise SystemExit(f'BROKEN TEST: {script} (exit {r.returncode}): {(r.stdout + r.stderr)[-800:]}')
    return json.loads(m[-1])


def led(path):
    """{pin of U1: (how many vias of its net the tracks from it come to, whether they come to the thermal pad)}"""
    from check_drc import point_to_pad_distance as far
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(evidence(path, 'the board'))
    ends = lambda s: ((s.start_x, s.start_y), (s.end_x, s.end_y))                                                      # noqa: E731
    ep, out = max((q for q in p.footprints['U1'].pads if q.pad_number == '33'), key=lambda q: q.size_x), {}
    for q in p.footprints['U1'].pads:
        if q.net_id and q.pad_number != '33':
            left, at = [s for s in p.segments if s.net_id == q.net_id], []
            vias = [v for v in p.vias if v.net_id == q.net_id and far(v.x, v.y, q) <= 0]
            here = [s for s in left if min(far(*e, q) for e in ends(s)) <= 0]
            while here:
                at += here
                left = [s for s in left if not any(s is o for o in here)]
                here = [s for s in left if any(math.dist(e, o) < 0.01 for e in ends(s) for a in here for o in ends(a))]
            vias += [v for v in p.vias if v.net_id == q.net_id and any(math.dist(e, (v.x, v.y)) < v.size / 2 for s in at for e in ends(s))]
            out[int(q.pad_number)] = (len({(v.x, v.y) for v in vias}), any(far(*e, ep) <= 0 for s in at for e in ends(s)))
    return out


def main():
    pins = _pins()
    north = [k for _x, k in sorted((x, k) for k, x, y, _sx, _sy in pins if y < -BODY / 2 + 1e-6)]
    east = [k for _y, k in sorted((y, k) for k, x, y, _sx, _sy in pins if x > BODY / 2 - 1e-6)]
    nets = {**dict(zip(north[1:], ('GND', 'S', 'GND', 'T', 'GND'))), east[2]: 'V', east[5]: 'V'}
    ground, rail = ([k for k, n in nets.items() if n == x] for x in ('GND', 'V'))
    size = ['--clearance', '0.2', '--via-size', '0.6', '--via-drill', '0.3', '--escalation', 'off']
    whole = lambda js: not any(js.get(k) for k in ('open_nets', 'failed_single', 'open_single', 'failed_multipoint'))      # noqa: E731

    def both(td, tag, **kw):
        """that board fanned out and routed: (the part's row, led of the one, the route's summary, led of the other)"""
        raw, fan, done = (os.path.join(td, tag + n + '.kicad_pcb') for n in ('raw', 'fan', 'done'))
        board(raw, nets, **kw)
        js = run('qfn_fanout.py', raw, '--output', fan, '--component', 'U1', '--nets', '*', '!GND', '!V', '--method', 'lattice', '--width', '0.2', '--grid-step', '0.05', *size)
        route = run('route.py', fan, done, '--nets', '*', '--track-width', '0.2', '--grid-step', '0.05', *size)
        return js['fanout_paths']['U1'], led(fan), route, led(done)
    with tempfile.TemporaryDirectory() as td:
        r, at, js, then = both(td, 'a')
        check('1. both lanes out', r['path'] == 'lattice' and r['out'] == r['lanes'] == 2, r)
        check('1. no via for a pin beside the thermal pad', [at[k][0] for k in ground] == [0, 0, 0], at)
        check("1. ...and the rail's pins have theirs", all(at[k][0] for k in rail), at)
        check('2. routed: each of them joined to the pad by a track, by no via', [then[k] for k in ground] == [(0, True)] * 3, then)
        check('2. ...and nothing open', whole(js), js)
        r, at, js, then = both(td, 'b', wall=True)
        check('3. a wall before the thermal pad: both lanes are out, with no via of those pins in their way', r['path'] == 'lattice' and r['out'] == r['lanes'] == 2, r)
        check('3. ...and each of them has a via of its own when the board is routed, and nothing is open', [then[k] for k in ground] == [(1, False)] * 3 and whole(js), (at, then, js))
        r, at, js, then = both(td, 'c', poured=False)
        check('4. the ground in no pour: served by the lattice as it was', all(at[k][0] or at[k][1] for k in ground) and whole(js), (at, then, js))
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
