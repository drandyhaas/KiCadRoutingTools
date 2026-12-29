#!/usr/bin/env python3
"""A pair's own vias keep the board's copper-to-hole distance from each other.

The obstacle maps hold a route off other nets' holes at that distance
(#1853/#1914), but the copper one pair route lays (P, N and the GND vias
beside them) is in no map while it is placed. Its spacing was the via ring
plus the net clearance alone, so where the board asks more from a hole than
ring + clearance, every layer change broke the hole rule: with a via of
0.7/0.4, clearance 0.1524 and hole distance 0.3048 a USB pair stood 0.3024
from its partner's via holes, 8 hole_clearance errors on one board.

The board is #1207's: a pair from an F.Cu part to a B.Cu part, so it must
change layers, with a GND pad. Via 0.45/0.3 (ring 0.075), clearance 0.13.

  1. Board Setup 0.35: every hole of the pair's and the GND vias stands 0.35
     off the other nets' tracks and vias.
  2. A .kicad_dru rule naming the pair (0.40) binds it; a rule naming another
     net (0.60) does not widen it.
  3. A rule that lets the pair stand nearer (0.10) than Board Setup's 0.35
     keeps the spacing of a board without a hole distance.
  4. Control: a distance the ring and the clearance cover (0.20) lays the
     same copper as none.
  5. A crossover's barrel is held off the other leg the same way.
  6. In a channel too narrow for the spacing the hole distance asks at the last
     via, the pair still goes through coupled, as it does without the distance.

    python3 tests/test_pair_vias_keep_board_hole_distance.py
"""
import contextlib
import importlib.util
import io
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from geometry_utils import point_to_segment_distance_seg      # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb         # noqa: E402

BASE, VIA, DRILL, TRACK, GAP = 0.13, 0.45, 0.3, 0.12, 0.154
failures = []
quiet = threading.Lock()     # redirect_stdout swaps the whole process's stdout


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail else ''}")
    if not ok:
        failures.append(label)


def _rule(name, value, net):
    return (f'(rule "{name}" (constraint hole_clearance (min {value}mm))'
            f' (condition "A.NetName == \'{net}\' || B.NetName == \'{net}\'"))\n')


def channel(width):
    """Walls of another net on every layer, `width` between their centrelines, round the pair."""
    lo, hi = 8 - width / 2, 8 + width / 2
    return ''.join(
        f'  (segment (start {a} {b}) (end {c} {d}) (width 0.2) (layer "{layer}") (net 4))\n'
        for layer in ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')
        for a, b, c, d in ((2, lo, 28, lo), (2, hi, 28, hi), (2, lo, 2, hi), (28, lo, 28, hi)))


def route(hole, rules='', walls='', gnd=True):
    """Route the pair; -> (its copper, the nearest hole-to-copper distance
    between two nets, the P-to-N via distance, the log's end)."""
    spec = importlib.util.spec_from_file_location(
        't1207', os.path.join(ROOT, 'tests', 'test_1207_gnd_vias_pair_class.py'))
    t = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(t)
    proj = json.loads(json.dumps(t.PROJECT))
    for c in proj['net_settings']['classes']:
        c.update(track_width=TRACK, diff_pair_width=TRACK, diff_pair_gap=GAP, clearance=BASE)
    # (KiCad's own default, 0.25, holds where the project names none)
    proj['board']['design_settings']['rules']['min_hole_clearance'] = hole
    with tempfile.TemporaryDirectory(prefix='tpairhole_') as d:
        src, out = os.path.join(d, 'b.kicad_pcb'), os.path.join(d, 'out.kicad_pcb')
        with open(src, 'w') as f:
            f.write(t.BOARD.rstrip()[:-1] + walls + ')\n')
        with open(os.path.join(d, 'b.kicad_pro'), 'w') as f:
            json.dump(proj, f)
        if rules:
            with open(os.path.join(d, 'b.kicad_dru'), 'w') as f:
                f.write('(version 1)\n' + rules)
        r = subprocess.run(
            [sys.executable, '-X', 'utf8', 'py_router/route_diff.py', src,
             '--nets', '/D_*', '--layers', 'F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu',
             '--track-width', str(TRACK), '--diff-pair-gap', str(GAP),
             '--clearance', str(BASE), '--via-size', str(VIA), '--via-drill', str(DRILL),
             '--escalation', 'board', '--output', out],
            cwd=ROOT, capture_output=True, text=True, encoding='utf-8', errors='replace')
        log = r.stdout + r.stderr
        if 'Diff pairs:    1/1 routed' not in log or not os.path.isfile(out):
            return None, 0.0, 0.0, log[-500:]
        with quiet, contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(out)
    near = min([point_to_segment_distance_seg(v.x, v.y, s) - v.drill / 2 - s.width / 2
                for v in pcb.vias for s in pcb.segments if s.net_id != v.net_id]
               + [math.hypot(v.x - w.x, v.y - w.y) - v.drill / 2 - w.size / 2
                  for v in pcb.vias for w in pcb.vias if v.net_id != w.net_id])
    pn = min((math.hypot(a.x - b.x, a.y - b.y)
              for a in pcb.vias for b in pcb.vias if (a.net_id, b.net_id) == (2, 3)), default=0.0)
    copper = sorted([(v.net_id, round(v.x, 4), round(v.y, 4)) for v in pcb.vias]
                    + [(s.net_id, s.layer, round(s.start_x, 4), round(s.start_y, 4),
                        round(s.end_x, 4), round(s.end_y, 4)) for s in pcb.segments], key=str)
    if {v.net_id for v in pcb.vias} != ({1, 2, 3} if gnd else {2, 3}):
        return None, near, pn, 'the wrong nets have vias'
    return copper, near, pn, ''


def main():
    # P to N where each via clears the partner's track, which runs on beside it
    # half a pair pitch off the centreline
    def pitch(hole):
        return 2 * (hole + DRILL / 2 + TRACK / 2 - (TRACK + GAP) / 2)

    with ThreadPoolExecutor(max_workers=2) as pool:     # (a second or two each)
        jobs = [pool.submit(route, *a) for a in (
            (0.0,), (0.35,), (0.2, _rule('pair', 0.4, '/D_P') + _rule('other', 0.6, 'GPIO1')),
            (0.35, _rule('near', 0.1, '/D_P')), (0.2,),
            (0.35, '', channel(2.0), False))]     # (no room for GND vias there)
        board, floor, named, nearer, covered, narrow = [j.result() for j in jobs]
    plain, near, plain_pn, log = board
    check('no hole distance: the pair routes', plain is not None, log)

    got, near, pn, log = floor
    check('Board Setup 0.35: every hole keeps it from the other nets',
          got is not None and near >= 0.35 - 1e-4, log or f'nearest {near:.4f}')
    check('and the P/N vias stand no further apart than it asks',
          pn <= pitch(0.35) + 2e-3, f'{pn:.4f}, want {pitch(0.35):.4f}')

    got, near, pn, log = named
    check('a rule naming the pair binds its vias',
          got is not None and near >= 0.4 - 1e-4, log or f'{pn:.4f}, want {pitch(0.4):.4f}')
    check('a rule naming another net does not', pn <= pitch(0.4) + 2e-3, f'{pn:.4f}')

    got, near, pn, log = nearer
    check('a rule that lets the pair stand nearer than Board Setup is followed',
          got is not None and pn == plain_pn, log or f'{pn:.4f}, {plain_pn:.4f} without')

    got, near, pn, log = covered
    check('control: a distance ring + clearance covers changes no copper',
          got is not None and got == plain, log)

    got, near, pn, log = narrow
    check('a 2.0 mm channel: the pair goes through coupled and keeps the distance',
          got is not None and near >= 0.35 - 1e-4, log or f'nearest {near:.4f}')

    from diff_pair_crossover import _intra_clear
    leg = [Segment(-1.0, 0.45, 1.0, 0.45, TRACK, 'F.Cu', 3)]
    via = [Via(x=0.0, y=0.0, size=VIA, drill=DRILL, layers=['F.Cu', 'B.Cu'], net_id=2)]
    args = (leg, via, 2, 3, VIA, BASE, VIA + BASE)
    check('a crossover barrel clear of the other leg by ring + clearance only is refused '
          'where the hole asks more', _intra_clear(*args) and not _intra_clear(*args, 0.35 - 0.075))

    print('FAILED: ' + ', '.join(failures) if failures else 'PASS')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
