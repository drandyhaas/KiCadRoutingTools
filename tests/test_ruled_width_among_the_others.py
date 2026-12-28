#!/usr/bin/env python3
"""Nets a rule of the board holds to a wider track than the run's are led out and planned with all the others.

A `.kicad_dru` rule may set a track_width minimum for some nets above the run's track: a memory's lines at 0.14 mm for
their impedance on a board routed at 0.1. The fan-out spaces every escape for one width, so it left those nets out, and the
joint plan left them to the search. On a board with 140 such nets a hundred balls in the middle of two arrays had no way
out: after an hour it was still open. Now the part is spaced for the wider track where that leaves fewer nets without an
escape (design_rules.fanout_at_rule_width), and the plan finds such a net at the run's track with so much more clearance
(plan_together.rule_width); each track is drawn at its own net's width.

1. An 8 x 8 array, 0.8 mm pitch, ten of its nets held at 0.2 mm, the call's track 0.1: every ball out, those ten at
   0.2, the others at 0.1, no two nets nearer than the clearance.
2. The ten held at 0.3 mm, which does not pass between two balls: they are left out as before, the others laid as
   without them, and the array is laid once.
3. Which lay is kept: the one that leaves fewer nets without an escape, those left out counted; a complete one at once.
4. A part with pads on four sides, three of its nets held at 0.2 mm: led out with the others.
5. route.py, ten nets through one gap with little to spare, five of them held at 0.2 mm: all ten planned
   together, each at its own width, clear of each other.
6. The same without --track-width, where a step draws each net as the board's rules do, by layer: the outer layers have a rule of their own for those
   five, at least 0.25 mm; and at least the net class's 0.15 with an optimum of 0.25, which is no width of the run's track held in the rule's window. Each
   time all ten are planned together and those five drawn at the optimum. Widths by layer that are none of the rules' -- an impedance's, a tuning
   profile's -- are held along the whole route: such a net stays the search's.

    python3 tests/test_ruled_width_among_the_others.py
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
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import bga_fanout                                                        # noqa: E402
import design_rules                                                      # noqa: E402
from geometry_utils import segment_to_segment_distance as piece_gap      # noqa: E402
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from run_utils import tool                                               # noqa: E402
from test_pairs_leave_side_by_side import Fan                            # noqa: E402

CLEAR, TRACK = 0.1, 0.1
BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {str(detail)[:400]}' if detail and not ok else ''))


def rule(names, least):
    return ('(rule "wide"\n  (constraint track_width (min %gmm))\n  (condition "%s"))'
            % (least, ' || '.join(f"A.NetName == '{n}'" for n in names)))


def near(tracks, clear=CLEAR):
    """pairs of tracks of two nets on one layer nearer than the clearance, as wide as they are drawn"""
    return [(t['net_id'], u['net_id']) for i, t in enumerate(tracks) for u in tracks[:i] if t['layer'] == u['layer'] and t['net_id'] != u['net_id']
            and piece_gap(*t['start'], *t['end'], *u['start'], *u['end']) < (t['width'] + u['width']) / 2 + clear - 1e-4]


def widths(fan, names, ruled=True):
    return sorted({round(t['width'], 3) for t in fan.tracks if (fan.name[t['net_id']] in names) == ruled})


def test_array():
    ten = [f'S{1 + 8 * j + i}' for j in (3, 4) for i in range(2, 7)]
    with tempfile.TemporaryDirectory() as td:
        f = Fan({}, rules=(td, rule(ten, 0.2)))
        out = {f.name[t['net_id']] for t in f.tracks}
        check('1. ten nets of an array held at 0.2 mm: every ball out', not f.failed and len(out) == 64 and set(ten) <= out, (len(out), f.failed))
        check('1. ...those ten at 0.2 mm, the others at 0.1', widths(f, ten) == [0.2] and widths(f, ten, False) == [TRACK], (widths(f, ten), widths(f, ten, False)))
        check('1. ...none nearer another than the clearance', not near(f.tracks), near(f.tracks)[:4])
    lays, was = [], bga_fanout._bga_fanout_held
    bga_fanout._bga_fanout_held = lambda *a: lays.append(a) or was(*a)
    try:
        with tempfile.TemporaryDirectory() as td:
            f = Fan({}, rules=(td, rule(ten, 0.3)))
    finally:
        bga_fanout._bga_fanout_held = was
    out = {f.name[t['net_id']] for t in f.tracks}
    check('2. held at 0.3 mm, which does not pass between two balls: left out, the others laid, at one go',
          not f.failed and len(out) == 54 and not out & set(ten) and len(lays) == 1, (len(out), f.failed, len(lays)))


def test_choice():
    with tempfile.TemporaryDirectory() as td:
        pcb = Fan({}, rules=(td, rule(['S1', 'S2', 'S3'], 0.2))).pcb
        part = pcb.footprints['U1']
        track = lambda w: dict(net_id=1, layer='F.Cu', width=w, start=(0, 0), end=(1, 0))            # noqa: E731

        def kept(wide, own, passes=True):
            """(the lays asked for, the width of the one kept) where the lay at 0.2 mm leaves the nets WIDE without an escape and that at the call's OWN"""
            asked = []

            def lay(w):
                asked.append(w)
                return [dict(track(w))], [], list(wide if w > TRACK else own)
            with contextlib.redirect_stdout(io.StringIO()):
                got = design_rules.fanout_at_rule_width(pcb, part, ['*'], TRACK, lay, lambda w: passes)
            return asked, got[0][0]['width']
        check('3. every net out at the wider spacing: kept at once', kept([], []) == ([0.2], 0.2), kept([], []))
        check('3. two without an escape there, two of the others and the three left out here: the wider',
              kept(['S7', 'S8'], ['S7', 'S9'])[1] == 0.2, kept(['S7', 'S8'], ['S7', 'S9']))
        check('3. ...as many as here: the call\'s own', kept(['S5', 'S6', 'S7'], [])[1] == TRACK, kept(['S5', 'S6', 'S7'], []))
        check('3. a width that does not pass between two balls is not laid', kept([], [], False) == ([TRACK], TRACK), kept([], [], False))


HEAD = ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0") (general (thickness 0.27)) (paper "A4")\n'
        '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user))\n'
        '(setup (pad_to_mask_clearance 0))\n')


def write(td, parts, box, dru, width=None):
    """a board of PARTS [(ref, x, y, [(number, dx, dy, sx, sy, net)])] on F.Cu with an outline BOX and the rules DRU; WIDTH: of four layers, its net class at that track
    and clearance"""
    U, nets = (lambda: str(uuid.uuid4())), {}
    for _r, _x, _y, pads in parts:
        for *_a, net in pads:
            nets.setdefault(net, len(nets) + 1)
    t = (HEAD.replace('(2 "B.Cu"', '(4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu"') if width else HEAD) + '(net 0 "")\n' + ''.join(f'(net {i} "{n}")\n' for n, i in nets.items())
    for ref, x, y, pads in parts:
        t += f'(footprint "t:{ref}" (layer "F.Cu") (uuid "{U()}") (at {x} {y}) (attr smd) (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS") (uuid "{U()}"))\n'
        t += ''.join(f'  (pad "{n}" smd rect (at {dx:g} {dy:g}) (size {sx:g} {sy:g}) (layers "F.Cu" "F.Mask") (net {nets[net]} "{net}") (uuid "{U()}"))\n'
                     for n, dx, dy, sx, sy, net in pads) + ')\n'
    t += '(gr_rect (start %g %g) (end %g %g) (stroke (width 0.05) (type solid)) (fill no) (layer "Edge.Cuts") (uuid "%s"))\n)\n' % (*box, U())
    at = os.path.join(td, 'b.kicad_pcb')
    for end, text in (('pcb', t), ('dru', '(version 1)\n' + dru + '\n')):
        with open(at[:-3] + end, 'w', encoding='utf-8') as fh:
            fh.write(text)
    if width:
        with open(at[:-3] + 'pro', 'w', encoding='utf-8') as fh:
            json.dump({'net_settings': {'classes': [dict(name='Default', clearance=width, track_width=width, via_diameter=0.5, via_drill=0.3)]}}, fh)
    return at


def test_four_sides():
    from qfn_fanout import generate_qfn_fanout
    pads, far = [], []
    for k in range(32):
        side, i = divmod(k, 8)
        along, away = (i - 3.5) * 0.5, 2.5
        dx, dy = ((-away, along), (along, away), (away, -along), (-along, -away))[side]
        pads.append((str(k + 1), dx, dy, *((0.8, 0.25) if side in (0, 2) else (0.25, 0.8)), f'Q{k + 1}'))
        far.append((str(k + 1), -12 + 0.75 * k, 14, 0.4, 0.4, f'Q{k + 1}'))
    three = ['Q3', 'Q12', 'Q21']
    with tempfile.TemporaryDirectory() as td:
        at = write(td, [('U1', 50, 50, pads), ('J1', 50, 50, far)], (30, 30, 70, 70), rule(three, 0.2))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(at)
            tracks, _vias, failed = generate_qfn_fanout(pcb.footprints['U1'], pcb, net_filter=['*'], layer='F.Cu', track_width=TRACK, clearance=CLEAR)[:3]
    name = {i: n.name for i, n in pcb.nets.items()}
    out = {name[t['net_id']] for t in tracks}
    wide = sorted({round(t['width'], 3) for t in tracks if name[t['net_id']] in three})
    check('4. three nets of a part with pads on four sides held at 0.2 mm: led out with the others, at their width',
          not failed and len(out) == 32 and wide == [0.2], (len(out), failed, wide))


ODD = [f'/A{k}' for k in range(1, 10, 2)]


def through_a_gap(need, dru, *args, width=None):
    """(the plan's (planned, asked), the tracks, {net id: name}, each net's length) of ten nets /A0../A9 from one side of a wall to the other through its one
    gap, NEED wide, by route.py with ARGS on a board with the rules DRU (WIDTH: write's)"""
    left = [(str(k + 1), 0, (k - 4.5) * 0.6, 0.6, 0.3, f'/A{k}') for k in range(10)]
    wall = [('1', 0, -(need + 14) / 2, 1.0, 14, '/W'), ('2', 0, (need + 14) / 2, 1.0, 14, '/W')]
    with tempfile.TemporaryDirectory() as td:
        at = write(td, [('J1', 85, 100, left), ('J2', 115, 100, left), ('W1', 100, 100, wall)], (80, 100 - need / 2 - 14.3, 120, 100 + need / 2 + 14.3), dru, width)
        out = os.path.join(td, 'out.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), at, out, '--nets', '/A*', '--layers', 'F.Cu', *args], capture_output=True, text=True, encoding='utf-8')
        if not os.path.exists(out):
            raise SystemExit(f'BROKEN TEST: route.py wrote no board (exit {r.returncode}): {(r.stdout + r.stderr)[-800:]}')
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(out)
    m = re.search(r'^Plan: (\d+) of (\d+) net', r.stdout, re.M)
    tracks = [dict(net_id=s.net_id, layer=s.layer, width=s.width, start=(s.start_x, s.start_y), end=(s.end_x, s.end_y)) for s in pcb.segments]
    name = {i: n.name for i, n in pcb.nets.items()}
    mm = {f'/A{k}': sum(math.dist(t['start'], t['end']) for t in tracks if name[t['net_id']] == f'/A{k}') for k in range(10)}
    return m and tuple(map(int, m.groups())), tracks, name, mm


def drawn(tracks, name, names, own=True):
    return sorted({round(t['width'], 3) for t in tracks if (name[t['net_id']] in names) == own})


# (ten nets, a wall with one gap of their tracks and clearances and nine grid steps more: they have to lie on rows of the grid)
SPARE = 0.9
NEED = 5 * 0.2 + 5 * TRACK + 11 * CLEAR + SPARE


def test_plan():
    plan, tracks, name, mm = through_a_gap(NEED, rule(ODD, 0.2), '--track-width', str(TRACK), '--clearance', str(CLEAR))
    check('5. ten nets through one gap, five held at 0.2 mm: all ten planned together', plan == (10, 10), plan)
    check('5. ...all laid, those five at 0.2 mm, the others at 0.1', min(mm.values()) > 29 and drawn(tracks, name, ODD) == [0.2] and drawn(tracks, name, ODD, False) == [TRACK],
          (mm, drawn(tracks, name, ODD), drawn(tracks, name, ODD, False)))
    check('5. ...clear of each other', not near(tracks), [(name[a], name[b]) for a, b in near(tracks)][:4])


def by_layer(names, least):
    """a rule of the outer layers' own, with an optimum of 0.25"""
    return rule(names, least).replace('(constraint', '(layer outer)\n  (constraint').replace('mm))', 'mm) (opt 0.25mm))', 1)


def test_by_layer():
    w = 0.15                           # (the net class's track and clearance: above what any fab asks)
    plan, tracks, name, mm = through_a_gap(5 * 0.25 + 5 * w + 11 * w + SPARE, by_layer(ODD, 0.25), width=w)
    check('6. no --track-width, a rule of the outer layers for those five, at least 0.25 mm: all ten planned together', plan == (10, 10), plan)
    check('6. ...all laid, those five at 0.25 mm, the others at the class\'s, clear of each other', min(mm.values()) > 29 and drawn(tracks, name, ODD) == [0.25]
          and drawn(tracks, name, ODD, False) == [w] and not near(tracks, w), (mm, drawn(tracks, name, ODD), drawn(tracks, name, ODD, False), near(tracks, w)[:3]))
    plan, tracks, name, mm = through_a_gap(5 * 0.25 + 5 * w + 11 * w + 3.0, by_layer(ODD, w), width=w)
    wide = sum(math.dist(t['start'], t['end']) for t in tracks if name[t['net_id']] in ODD and t['width'] > 0.25 - 1e-6) / max(sum(mm[n] for n in ODD), 1)
    check('6. at least the class\'s 0.15 with an optimum of 0.25: all ten planned together', plan == (10, 10), plan)
    check('6. ...and laid, those five at 0.25 mm as good as all along, clear of each other', min(mm.values()) > 29 and wide > 0.9 and not near(tracks, w),
          (mm, round(wide, 2), drawn(tracks, name, ODD), near(tracks, w)[:3]))


def test_no_rule_of_it():
    """whether a net of a width by layer is held to it along its whole route, so that a way found at the run's track is none for it"""
    import plan_together as PT
    from routing_config import GridRouteConfig
    layers = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
    with tempfile.TemporaryDirectory() as td:
        at = write(td, [('J1', 85, 100, [('1', 0, 0, 0.5, 0.5, '/A1')]), ('J2', 95, 100, [('1', 0, 0, 0.5, 0.5, '/A1')])], (80, 90, 100, 110), by_layer(['/A1'], 0.2), 0.15)
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(at)
        rules = design_rules.DesignRules.from_project(pcb, at, copper_layers=layers)
        nid = next(i for i, n in pcb.nets.items() if n.name == '/A1')
        by = rules.track_draw_widths(nid, layers)[1]
        held = lambda w: PT._held_wide(GridRouteConfig(track_width=0.15, clearance=0.15, layers=layers, rules=rules, net_layer_widths={nid: w}, net_track_widths={nid: 0.15}), nid)     # noqa: E731
        check('6. the widths by layer the rules draw are a wish; others, an impedance\'s, are held', by == {'F.Cu': 0.25, 'In1.Cu': 0.15, 'In2.Cu': 0.15, 'B.Cu': 0.25}
              and not held(by) and held({**by, 'In1.Cu': 0.18}), (by, held(by), held({**by, 'In1.Cu': 0.18})))
        rules.profile_widths = lambda *_a, **_k: {'F.Cu': 0.25}
        check('6. ...and so are a tuning profile\'s', held(by))


if __name__ == '__main__':
    for test in (test_array, test_choice, test_four_sides, test_plan, test_by_layer, test_no_rule_of_it):
        test()
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed' + (' -- FAILED: ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
