#!/usr/bin/env python3
"""A PAD WITH AN OUTLINE OF ITS OWN IS KEPT OFF BY THE SAME RULES AS A PLAIN ONE (single_ended_routing._custom_pad_min_dist).

  python3 tests/test_a_drawn_pad_keeps_the_rules.py

The passes that move finished copper ask how far a piece of track, or a via, stands from the pads of other nets, each pad's own clearance, its class, a rule area and
its mask opening counted in. A `.kicad_dru` rule by net class or kind of item was counted for plain pads alone: a board whose rule keeps tracks 0.2 mm off
everything had one moved to 0.175 mm of an inductor's drawn pad.

1. The same rectangle as a plain pad and as a drawn one: the same answers, for a track and for a via, under no rule, a rule for tracks, one of the outer layers
   for tracks, one of a class, one that asks less than the class, and with a clearance of the pad's own.
2. The smoothing: a track is not pulled into the clearance such a rule asks of a drawn pad; where it asks less, it is pulled straight.
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
from kicad_dru import install_track_clearances  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from single_ended_routing import _pt_foreign_pad_dist, _seg_foreign_pad_dist  # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(('ok   ' if good else 'FAIL ') + what + (f' -- got {str(detail)[:400]}' if detail != '' and not good else ''))


def board(path, rule='', own=0.0, tracks=(), hv=0.1):
    """net B's pad at (10, 10), 2 mm by 1, plain, and at (10, 30) the same drawn; TRACKS of net A; RULE: the board's rules file; OWN: the pads' own clearance; HV: the clearance of B's class"""
    mine = f' (clearance {own})' if own else ''
    part = lambda ref, y, pad: f'  (footprint "t:{ref}" (layer "F.Cu") (at 10 {y})\n    (property "Reference" "{ref}" (at 0 -2 0) (layer "F.SilkS"))\n    {pad}\n  )\n'      # noqa: E731
    ends = sorted({(x, y) for x0, y0, x1, y1 in tracks for x, y in ((x0, y0), (x1, y1))})
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6))\n  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (25 "Edge.Cuts" user))\n  (net 0 "")\n  (net 1 "A")\n  (net 2 "B")\n'
                 + part('P1', 10, f'(pad "1" smd rect (at 0 0) (size 2 1) (layers "F.Cu") (net 2 "B"){mine})')
                 + part('D1', 30, f'(pad "1" smd custom (at 0 0) (size 0.4 0.4) (layers "F.Cu") (net 2 "B"){mine} (options (clearance outline) (anchor rect))\n      (primitives (gr_poly (pts (xy -1 -0.5) (xy 1 -0.5) (xy 1 0.5) (xy -1 0.5)) (width 0) (fill yes))))')
                 + ''.join(f'  (footprint "t:T{k}" (layer "F.Cu") (at {x} {y})\n    (property "Reference" "T{k}" (at 0 -2 0) (layer "F.SilkS"))\n    (pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu") (net 1 "A"))\n  )\n' for k, (x, y) in enumerate((ends[0], ends[-1]) if ends else ()))
                 + ''.join(f'  (segment (start {a} {b}) (end {c} {d}) (width 0.2) (layer "F.Cu") (net 1) (uuid "00000000-0000-4000-8000-{k:012d}"))\n' for k, (a, b, c, d) in enumerate(tracks))
                 + '  (gr_rect (start 0 0) (end 20 40) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))\n)\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as fh:
        json.dump({'net_settings': {'classes': [dict(name='Default', clearance=0.1, track_width=0.2, priority=2147483647), dict(name='HV', clearance=hv, track_width=0.2, priority=0)],
                                    'netclass_patterns': [dict(netclass='HV', pattern='B')]}}, fh)
    with open(path[:-3] + 'dru', 'w', encoding='utf-8') as fh:
        fh.write('(version 1)\n' + rule)
    with contextlib.redirect_stdout(io.StringIO()):
        pcb, cfg = parse_kicad_pcb(path), GridRouteConfig()
        cfg.clearance, cfg.track_width, cfg.layers = 0.1, 0.2, ['F.Cu', 'B.Cu']
        cfg.set_net_clearances({1: 0.1, 2: hv}, [1])
        install_track_clearances(cfg, None, path, pcb, routed_net_ids=[1])
    return pcb, cfg


TRACK = '''(rule "t" (constraint clearance (min {}mm)) (condition "A.Type == 'track'"))\n'''
RULES = (('no rule', '', 0.0, 0.1, 0.0), ('a rule for tracks', TRACK.format(0.25), 0.0, 0.1, 0.15), ('...of the outer layers', TRACK.format(0.25).replace(' (condition', ' (layer outer) (condition'), 0.0, 0.1, 0.15),
         ("a rule of the pad's class", '''(rule "h" (constraint clearance (min 0.5mm)) (condition "A.NetClass == 'HV'"))\n''', 0.0, 0.1, 0.4),
         ('one that asks less than the class', TRACK.format(0.15), 0.0, 0.3, 0.05), ('a clearance of its own beside the rule', TRACK.format(0.25), 0.4, 0.1, 0.3))
WAYS = [(7.0, 9.2, 13.0, 9.2), (7.0, 8.0, 9.4, 10.4 - 1.6), (11.3, 9.0, 11.3, 11.0), (8.0, 8.6, 9.0, 9.1), (10.0, 9.1, 10.05, 9.1)]
with tempfile.TemporaryDirectory() as td:
    at = os.path.join(td, 'a.kicad_pcb')
    for what, rule, own, hv, more in RULES:
        pcb, cfg = board(at, rule, own=own, hv=hv)
        rows = []
        for x0, y0, x1, y1 in WAYS:
            ask = lambda dy, **kw: _seg_foreign_pad_dist(pcb, 1, x0, y0 + dy, x1, y1 + dy, 'F.Cu', base_clearance=0.1, **kw)          # noqa: B023,E731
            rows.append((ask(0, net_clearances=cfg.net_clearances, config=cfg), ask(20, net_clearances=cfg.net_clearances, config=cfg), ask(0)))
        spots = [[_pt_foreign_pad_dist(pcb, 1, 10.7, y, 'F.Cu', base_clearance=0.1, net_clearances=cfg.net_clearances, config=cfg, own_type=t) for y in (9.0, 29.0)] for t in ('via', 'track')]
        check(f'1. {what}: the drawn pad as the plain one, for tracks', all(abs(a - b) < 1e-9 for a, b, _r in rows), rows)
        check('1. ...for a via, and for the end of a track', all(abs(a - b) < 1e-9 for a, b in spots), spots)
        if not own:
            check(f'1. ...by {more:g} mm nearer than it stands', all(abs(r - b - more) < 1e-9 for _a, b, r in rows), rows)

    # ---- 2
    from pcb_modification import smooth_octolinear_chains
    detour = [(5, 29.2, 5, 28), (5, 28, 15, 28), (15, 28, 15, 29.2)]      # (straight, the track would stand 0.2 mm from the pad's edge at 29.5)
    for what, rule, straight in (('a rule of 0.25 mm for tracks', TRACK.format(0.25), False), ('one of 0.15 mm', TRACK.format(0.15), True)):
        pcb, cfg = board(at, rule, tracks=detour)
        with contextlib.redirect_stdout(io.StringIO()):
            smooth_octolinear_chains([], pcb, clearance=0.1, keep_input_copper=False, net_clearances=cfg.net_clearances, config=cfg)
        from check_drc import segment_pad_gap
        pad = pcb.footprints['D1'].pads[0]
        gap = min(segment_pad_gap(s.start_x, s.start_y, s.end_x, s.end_y, pad) - s.width / 2 for s in pcb.segments if s.net_id == 1)
        check(f'2. {what}: ' + ('pulled straight past the drawn pad' if straight else 'not pulled into it'), abs(gap - 0.2) < 1e-6 if straight else gap >= 0.25 - 1e-6, round(gap, 4))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
