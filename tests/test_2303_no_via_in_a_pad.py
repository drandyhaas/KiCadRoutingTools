#!/usr/bin/env python3
"""A rule against a via in or beside a pad (#2303).

`(constraint physical_hole_clearance (min 0.35mm))` on `A.Type == 'Via' && B.Type == 'Pad' && B.Pad_Type == 'SMD' &&
B.Fabrication_Property != 'Heatsink pad'`: no step read the property, and none kept the distance. KiCad measures it from
the hole's edge to the outline of anything on a layer the hole passes, whatever the nets, 0 in a pad of the via's own net.

1. The property: a pad's in the file, by KiCad's names, compared as KiCad compares them; none on a track or a via.
2. check_drc finds what kicad-cli 10.0.6 found on small boards, at its distances (recorded; 9.0.9, 10.0.0 and 10.0.9 alike).
3. route.py: a pad boxed in on its layer, with room for a via in it alone, stays open and the rule is named; as a heatsink
   pad it is joined by one. Pads without a net stand on both boards.
4. An array led out by each method: no via the rule forbids, and at a distance the gaps between the balls allow every
   net out.
5. A part with pads on four sides, by the lattice: the same.
6. The step that moves capacitors: a via of its own net in a capacitor's pad is a fault, and the pad is moved off its hole;
   without the rule it is none.
7. A board without such a rule has no region of it, and one of another kind of pad alone keeps no via off this one.
8. A pad whose outline crosses itself is read, every part of it.

    python3 tests/test_2303_no_via_in_a_pad.py
"""
import contextlib
import io
import json
import math
import os
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
import design_rules as DR                                                # noqa: E402
from check_drc import physical_hole_grade, run_drc                       # noqa: E402
from kicad_parser import Via, parse_kicad_pcb                            # noqa: E402
from net_keepouts import derive_hole_spacings                            # noqa: E402
from run_utils import tool                                               # noqa: E402

BAD, N = [], [0]
SMD = "A.Type == 'Via' && B.Type == 'Pad' && B.Pad_Type == 'SMD'"
NOT_HEAT = SMD + " && B.Fabrication_Property != 'Heatsink pad'"
NET = {'A': 1, 'B': 2, 'C': 3}


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {str(detail)[:400]}' if detail and not ok else ''))


def rule(least, condition=None, name='v', layer=''):
    return f'(rule "{name}" {layer and f"(layer {layer}) "}(constraint physical_hole_clearance (min {least}mm))' + (f' (condition "{condition}"))' if condition else ')')


def uid():
    return str(uuid.uuid4())


def part(ref, x, y, *pads, turn=0):
    """a footprint of PADS (number, dx, dy, width, height, {its layers, net, kind, drill, shape, prop})"""
    out = f'(footprint "t:{ref}" (layer "F.Cu") (uuid "{uid()}") (at {x} {y} {turn}) (property "Reference" "{ref}" (at 0 0) (layer "F.Fab") (uuid "{uid()}"))\n'
    for n, dx, dy, w, h, k in pads:
        net = k.get('net', 'A')
        out += (f' (pad "{n}" {k.get("kind", "smd")} {k.get("shape", "rect")} (at {dx:g} {dy:g} {turn}) (size {w} {h}) ' + (f'(drill {k["drill"]}) ' if 'drill' in k else '')
                + (f'(property pad_prop_{k["prop"]}) ' if 'prop' in k else '') + f'(layers {k.get("layers", chr(34) + "F.Cu" + chr(34) + " " + chr(34) + "F.Mask" + chr(34))}) '
                + (f'(net {NET[net]} "{net}") ' if net else '') + f'(uuid "{uid()}"))\n')
    return out + ')\n'


def pad(ref, x, y, w=1.0, h=1.0, turn=0, **k):
    return part(ref, x, y, ('1', 0, 0, w, h, k), turn=turn)


def via(x, y, net='A', layers=('F.Cu', 'B.Cu'), kind=''):
    return f'(via {kind} (at {x} {y}) (size 0.6) (drill 0.3) (layers "{layers[0]}" "{layers[1]}") (net {NET[net]}) (uuid "{uid()}"))\n'


def track(x, y, x2, y2, net='A'):
    return f'(segment (start {x} {y}) (end {x2} {y2}) (width 0.2) (layer "F.Cu") (net {NET[net]}) (uuid "{uid()}"))\n'


def board(td, items, dru, box=(3, 3, 40, 37)):
    at = os.path.join(td, 'b.kicad_pcb')
    text = ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0") (general (thickness 1.6)) (paper "A4")\n'
            '(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.Paste" user) (25 "Edge.Cuts" user))\n'
            '(setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "A") (net 2 "B") (net 3 "C")\n' + ''.join(items)
            + '(gr_rect (start %g %g) (end %g %g) (stroke (width 0.05) (type default)) (fill no) (layer "Edge.Cuts") (uuid "%s"))\n)\n' % (*box, uid()))
    pro = {'board': {'design_settings': {'rules': {'min_clearance': 0.1}}},
           'net_settings': {'classes': [dict(name='Default', clearance=0.15, track_width=0.2, via_diameter=0.6, via_drill=0.3)]}}
    for end, what in (('pcb', text), ('pro', json.dumps(pro)), ('dru', '(version 1)\n' + dru + '\n')):
        with open(at[:-3] + end, 'w', encoding='utf-8') as fh:
            fh.write(what)
    return at


def read(at):
    with contextlib.redirect_stdout(io.StringIO()):
        p = parse_kicad_pcb(at)
        return p, DR.DesignRules.from_project(p, at, copper_layers=list(p.board_info.copper_layers))


def gaps(at_or_items, dru=None):
    """the distances of what check_drc finds by the rule"""
    with tempfile.TemporaryDirectory() as td:
        p, dr = read(board(td, at_or_items, dru))
        return sorted(round(r['gap_mm'], 3) for r in physical_hole_grade(p, dr, list(p.board_info.copper_layers), 0.0)[0])


def test_property():
    said = {'': 'None', 'bga': 'BGA pad', 'fiducial_glob': 'Fiducial, global to board', 'fiducial_loc': 'Fiducial, local to footprint', 'testpoint': 'Test point pad',
            'heatsink': 'Heatsink pad', 'castellated': 'Castellated pad', 'mechanical': 'Mechanical pad', 'pressfit': 'Press-fit pad'}
    with tempfile.TemporaryDirectory() as td:
        p, dr = read(board(td, [pad(f'P{k}', 5 + 3 * k, 10, **({'prop': t} if t else {})) for k, t in enumerate(said)], rule(1)))
    its = {t: dr.item_for_pad(p.footprints[f'P{k}'].pads[0]) for k, t in enumerate(said)}
    track_, via_ = dr.item_for_net(1, 'track', 'F.Cu'), dr.item_for_net(1, 'via', 'F.Cu', via_type='through')

    def bound(cond):
        ast = DR.parse_condition(cond)
        return {t for t, i in its.items() if DR._eval(ast, i, None, None)}, any(DR._eval(ast, i, None, None) for i in (track_, via_))
    check("1. each pad reads its property by KiCad's name", all(bound(f"A.Fabrication_Property == '{w}'") == ({t}, False) for t, w in said.items()))
    rest = set(said) - {'heatsink'}
    check('1. compared as a net name is, and on a track or a via neither == nor != holds', bound("A.Fabrication_Property == 'heat*'") == ({'heatsink'}, False)
          and bound("A.Fabrication_Property != 'Heatsink pad'") == (rest, False) and bound("!(A.Fabrication_Property == 'Heatsink pad')") == (rest, True)
          and bound('A.Fabrication_Property') == (set(), False))


def test_grade():
    P, H = pad('P', 22, 20), ('1', 0, 0, 1.2, 1.2, dict(kind='thru_hole', shape='circle', drill=0.6, layers='"*.Cu" "*.Mask"'))
    paste = lambda *at: part('P', *at, ('', 0, 0, 1, 1, dict(layers='"F.Paste"', net=None)))                                            # noqa: E731
    heat, near = ('EP', 0, 0, 4, 4, dict(prop='heatsink')), [via(20, 20), P]
    window = lambda **k: [('', dx, dy, 1, 1, dict(layers='"F.Paste"', net=None, **k)) for dx in (-1, 1) for dy in (-1, 1)]             # noqa: E731
    for what, items, dru, his in (
            ('a pad of the via\'s own net', near, rule(5), [1.35]), ('...of another', [via(20, 20), pad('P', 22, 20, net='B')], rule(5), [1.35]),
            ('a via in a pad of its net', [via(20, 20), pad('P', 20.2, 20)], rule(5), [0.0]), ('a track of its net that ends on it', [via(20, 20), track(20, 20, 24, 20)], rule(5), [0.0]),
            ('two vias', [via(20, 20), via(21, 20)], rule(5), [0.55, 0.55]), ('a plated pad: both holes', [via(20, 20), part('T', 22, 20, H)], rule(5), [1.25, 1.4]),
            ('a pad turned by 45 degrees', [via(20, 20), pad('P', 22, 20, turn=45)], rule(5), [1.143]), ('exactly at the rule', near, rule(1.35, SMD), []),
            ('a third of a micron short', near, rule(1.3503, SMD), [1.35]), ('the last rule counts', near, rule(2, SMD) + rule(1, SMD, 'w'), []),
            ('a rule for the back', near, rule(2, SMD, layer='"B.Cu"'), []), ('a blind via above a pad on the back', [via(20, 20, layers=('F.Cu', 'In1.Cu'), kind='blind'), pad('P', 22, 20, layers='"B.Cu"')], rule(5), []),
            ('a pad of paste alone', [via(20, 20), paste(22, 20)], rule(5, SMD), [1.35]), ('...under a rule for the front copper', [via(20, 20), paste(22, 20)], rule(5, SMD, layer='"F.Cu"'), []),
            ('a thermal pad', [via(20.5, 20.5), part('P', 20, 20, heat)], rule(0.35, NOT_HEAT), []), ('...its paste in windows of their own', [via(20.5, 20.5), part('P', 20, 20, heat, *window())], rule(0.35, NOT_HEAT), [0.0]),
            ('...the windows with the property', [via(20.5, 20.5), part('P', 20, 20, heat, *window(prop='heatsink'))], rule(0.35, NOT_HEAT), [])):
        got = gaps(items, dru)
        check(f'2. {what}: {his or "nothing"}', len(got) == len(his) and all(abs(a - b) < 2e-3 for a, b in zip(got, his)), got)
    got = {}
    for word in ('', ' (severity warning)'):
        with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
            got[word] = [(r.get('accepted'), r.get('severity_source')) for r in run_drc(board(td, near, rule(5)[:-1] + word + ')'), 0.15) if r['type'] == 'physical-hole']
    check('2. a rule that only warns makes a warning, by its name', got == {'': [(None, None)], ' (severity warning)': [('severity-warning', "rule 'v'")]}, got)


def boxed(**k):
    """net A: a pad fenced in on the front by net C, and one free; two pads without a net"""
    fence = ((0, -1.0, 3.0, 0.4), (0, 1.0, 3.0, 0.4), (-1.2, 0, 0.4, 1.4), (1.2, 0, 0.4, 1.4))
    return [pad('J1', 12, 20, 1.2, 1.2, **k), pad('J2', 28, 20)] + [pad(f'B{i}', 12 + dx, 20 + dy, w, h, net='C') for i, (dx, dy, w, h) in enumerate(fence)] + [
        pad(f'N{i}', 30 + 3 * i, 30, net=None) for i in range(2)]


def test_route():
    for prop in (None, 'heatsink'):
        with tempfile.TemporaryDirectory() as td:
            at, out, js = board(td, boxed(**({'prop': prop} if prop else {})), rule(0.35, NOT_HEAT)), os.path.join(td, 'o.kicad_pcb'), os.path.join(td, 'j.json')
            r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), at, out, '--nets', 'A', '--json-out', js], capture_output=True, text=True, encoding='utf-8')
            if not os.path.exists(js):
                raise SystemExit(f'BROKEN TEST: route.py wrote no summary (exit {r.returncode}): {(r.stdout + r.stderr)[-800:]}')
            J, (p, dr) = json.load(open(js, encoding='utf-8')), read(out)
            rows = physical_hole_grade(p, dr, list(p.board_info.copper_layers), 0.0)[0]
        held = (J.get('design_rules') or {}).get('held_open') or []
        named = [h for h in held if h['rule'] == 'v' and h['kind'] == 'physical_hole_clearance' and h['nets'] == ['A']]
        if prop:
            check('3. the same as a heatsink pad: joined, by a via in it', len(p.vias) >= 2 and min(math.dist((v.x, v.y), (12, 20)) for v in p.vias) < 0.6 and not rows and not held, (len(p.vias), rows[:2], held))
        else:
            check('3. a pad with room for a via in it alone: no via, and the rule is named with its net', not p.vias and named, (len(p.vias), held))
        check('3. ...said to be held, not NOT honoured', 'keeps it from' in r.stdout and "'v': NOT honoured" not in r.stdout, [x for x in r.stdout.splitlines() if "'v'" in x][:3])


def test_array():
    from test_pairs_leave_side_by_side import Fan
    for method in ('auto', 'channel', 'underpad', 'dogbone'):
        for least, want in ((0.25, 64), (0.35, 52)):
            with tempfile.TemporaryDirectory() as td:
                f = Fan({}, escape_method=method, rules=(td, rule(least, SMD)))
                f.pcb.vias = [Via(x=v['x'], y=v['y'], size=v['size'], drill=v['drill'], layers=['F.Cu', 'B.Cu'], net_id=v['net_id']) for v in f.vias]
                dr = DR.DesignRules.from_project(f.pcb, f.pcb.source_path, copper_layers=f.pcb.board_info.copper_layers)
                rows = physical_hole_grade(f.pcb, dr, f.pcb.board_info.copper_layers, 0.0)[0]
            out = {f.name[t['net_id']] for t in f.tracks}
            check(f'4. {method}, {least} mm: {want} of 64 nets out, no via inside the rule', len(out) == want and not rows, (len(out), len(rows)))


def test_lattice():
    from qfn_fanout import generate_qfn_fanout
    n, pitch, pads, far, nets = 12, 0.5, [], [], {'A': 1, 'B': 2, 'C': 3}
    for k in range(4 * n):
        side, i = divmod(k, n)
        along, away, net = (i - (n - 1) / 2) * pitch, n * pitch / 2 + 0.6, f'Q{k + 1}'
        dx, dy = ((-away, along), (along, away), (away, -along), (-along, -away))[side]
        nets[net] = NET[net] = len(nets) + 1
        a = 2 * math.pi * k / (4 * n) + math.pi * 1.02
        pads.append((str(k + 1), dx, dy, *((0.8, 0.25) if side in (0, 2) else (0.25, 0.8)), dict(net=net)))
        far.append((str(k + 1), round(20 * math.cos(a), 3), round(-20 * math.sin(a), 3), 0.5, 0.5, dict(net=net, layers='"B.Cu" "B.Mask"')))
    with tempfile.TemporaryDirectory() as td:
        at = board(td, [''.join(f'(net {i} "{m}")\n' for m, i in nets.items() if i > 3), part('U1', 50, 50, *pads), part('J1', 50, 50, *far)], rule(0.35, SMD), (20, 20, 80, 80))
        text = open(at, encoding='utf-8').read().replace('(4 "In1.Cu" signal) (6 "In2.Cu" signal) ', '')
        with open(at, 'w', encoding='utf-8') as fh:
            fh.write(text)
        p, dr = read(at)
        with contextlib.redirect_stdout(io.StringIO()):
            tracks, vias, failed = generate_qfn_fanout(p.footprints['U1'], p, net_filter=['*'], layer='F.Cu', track_width=0.1, clearance=0.1, method='lattice', via_size=0.45, via_drill=0.2)[:3]
        p.vias = [Via(x=v['x'], y=v['y'], size=v['size'], drill=v['drill'], layers=['F.Cu', 'B.Cu'], net_id=v['net_id']) for v in vias]
        rows = physical_hole_grade(p, dr, ['F.Cu', 'B.Cu'], 0.0)[0]
    check('5. four sides, by the lattice: every net out with vias, none inside the rule', not failed and len({t['net_id'] for t in tracks}) == 4 * n and vias and not rows, (failed, len(vias), len(rows)))


def test_capacitor():
    import test_1914_cap_pass_via_hole as rig_
    from check_drc import point_to_pad_distance
    from placement.fanout_clearance import repair_fanout_clearance
    from placement.legality import footprint_at_pose
    for with_rule in (True, False):
        rig = rig_._Rig(dru='(version 1)\n' + rule(0.25, SMD) + '\n' if with_rule else None)
        try:
            rig.via.net_id, rig.via.x, rig.via.y = rig.pad.net_id, rig.pad.global_x, rig.pad.global_y
            st = rig.state()
            cap = st.caps[rig_.CAP]
            charged = st.via_penalty(cap, cap.x, cap.y, cap.rot, st.cap_vias[rig_.CAP], ref=rig_.CAP)
            with contextlib.redirect_stdout(io.StringIO()):
                got = repair_fanout_clearance(rig.pcb, rig.path, clearance=rig_.CLEAR)
            pose = {m['reference']: m for m in got.get('placements') or ()}.get(rig_.CAP)
            fp = footprint_at_pose(rig.fp, (pose['new_x'], pose['new_y'], pose['new_rotation'])) if pose else rig.fp
            off = min(point_to_pad_distance(rig.via.x, rig.via.y, p) - rig.via.drill / 2 for p in fp.pads)
            resolved = rig_.CAP in (got.get('resolved') or ())
        finally:
            rig.close()
        if with_rule:
            check('6. a via of its own net in a pad of the capacitor: a fault, as deep as its hole and the distance', abs(charged - (rig_.DRILL / 2 + 0.25)) < 1e-6, charged)
            check('6. ...which the step resolves: the pad stands off the hole', resolved and off >= 0.25 - 1e-6, (resolved, off))
        else:
            check('6. ...without the rule it is none', charged == 0 and not resolved, (charged, resolved))


def test_inert():
    with tempfile.TemporaryDirectory() as td:
        p, dr = read(board(td, boxed(), '(rule "c" (constraint clearance (min 0.2mm)) (condition "A.NetName == \'B\'"))'))
        check('7. no such rule: no region', derive_hole_spacings(dr, p) == [])
    with tempfile.TemporaryDirectory() as td:
        p, dr = read(board(td, boxed(), rule(0.35, "A.Type == 'Via' && B.Fabrication_Property == 'Heatsink pad'")))
        check('7. a rule on another kind of pad: no region', derive_hole_spacings(dr, p) == [] and 'binds no via' in str(dr.rules[0].honoured), dr.rules[0].honoured)


def test_outline():
    """a pad whose outline crosses itself (a touch pad drawn so) broke the reading of every pad's distance"""
    from shapely.geometry import Polygon
    from net_keepouts import _pad_copper_rings
    from synth import make_pad
    square, bow = [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)], [(0, 0), (2, 2), (2, 0), (0, 2)]
    star = [(0, 2), (1.2, -1.6), (-1.9, 0.6), (1.9, 0.6), (-1.2, -1.6)]
    sizes = [round(sum(Polygon(r).area for r in _pad_copper_rings(make_pad(1, 0, 0, shape='custom', polygons=its))), 2)
             for its in ([square], [bow], [star, square])]
    check('8. a pad whose outline crosses itself is read, every part of it', sizes[:2] == [1.0, 2.0] and sizes[2] > 4, sizes)


if __name__ == '__main__':
    for test in (test_property, test_grade, test_route, test_array, test_lattice, test_capacitor, test_inert, test_outline):
        test()
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed' + (' -- FAILED: ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
