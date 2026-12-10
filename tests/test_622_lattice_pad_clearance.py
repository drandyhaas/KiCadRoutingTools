#!/usr/bin/env python3
"""The ball array's lattice keeps another net's vias and tracks off a pad by the pad's OWN clearance where it declares
one above the board's (lattice_array.pad_more), as check_drc grades it.

  python3 tests/test_622_lattice_pad_clearance.py

The lattice is where the bus step's lanes and vias at a ball array stand. It measured every pad of another net at the
board's clearance alone, so a pad that declares more -- a test point's 0.2 mm, a part whose every pad asks 0.12 mm --
had a via of another net laid inside its clearance: a DRC violation the step itself made, and so a whole rung of
the fab escalation for one via. On a 4-layer board's 0.8 mm ball array (an 11 x 11 BGA) with a decoupling cap's pad
on the back, beneath the array, given a clearance of its own (0.3 mm, above the 0.1 mm the lattice is read at):

1. no via site a via of another net may take (site_ok, or site_nets of another net) stands within the via's half and
   the pad's clearance of the pad's copper;
2. no point a track may stand on (free) on the pad's layer stands within the track's half and the pad's clearance;
3. everything farther off is as it was: the other layers' points, and the sites and points out of that reach;
4. the witness: without the pad's clearance the same lattice has via sites and points inside that reach, so checks 1-2
   can fail;
5. pad_more: what a pad asks above the clearance, 0 where it declares none or less.
"""
import contextlib
import io
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from kicad_parser import parse_kicad_pcb                      # noqa: E402
from check_drc import point_to_pad_distance                  # noqa: E402
import lattice_array as RE                                    # noqa: E402
from run_utils import evidence                               # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'glasgow_revC.kicad_pcb')
REF, CAP, PIN = 'U30', 'C21', '1'
OWN = 0.3                       # (the cap pad's own clearance, above the lattice's)
RULES = {'fan_track': 0.1, 'track': 0.1, 'clearance': 0.1, 'via_size': 0.3, 'via_drill': 0.15, 'grid': 0.025,
         'pair_gap': 0.1}
fails = []


def check(ok, what):
    print(('PASS: ' if ok else 'FAIL: ') + what)
    if not ok:
        fails.append(what)


def lattice(pcb):
    with contextlib.redirect_stdout(io.StringIO()):
        return RE.Array(pcb, REF, list(pcb.board_info.copper_layers), RULES, (150.0, 95.0))


def main():
    evidence(BOARD, 'fixture board')
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(BOARD)
    if REF not in pcb.footprints or len(pcb.footprints[REF].pads) != 121:
        raise SystemExit(f'BROKEN TEST: {REF} is not the 121-ball array this test is about')
    pad = next((p for p in pcb.footprints[CAP].pads if p.pad_number == PIN), None) if CAP in pcb.footprints else None
    if pad is None or (pad.local_clearance or 0.0) > RULES['clearance']:
        raise SystemExit(f'BROKEN TEST: {CAP}.{PIN} is not a pad with no clearance of its own above the lattice\'s')
    xs = [p.global_x for p in pcb.footprints[REF].pads]
    ys = [p.global_y for p in pcb.footprints[REF].pads]
    if not (min(xs) <= pad.global_x <= max(xs) and min(ys) <= pad.global_y <= max(ys)):
        raise SystemExit(f'BROKEN TEST: {CAP}.{PIN} is not beneath {REF}')
    layer = pad.layers[0]
    r_v = RULES['via_size'] / 2 + OWN
    r_t = RULES['fan_track'] / 2 + OWN

    def gap(A, q):
        return point_to_pad_distance(A.X[q[0]], A.Y[q[1]], pad)

    def census(A):
        foreign = [q for q in A.site_ok if gap(A, q) < r_v - 1e-6] + \
                  [q for q, n_ in A.site_nets.items() if n_ != pad.net_id and gap(A, q) < r_v - 1e-6]
        return foreign, [q for q in A.free[layer] if gap(A, q) < r_t - 1e-6]

    before = lattice(pcb)
    pad.local_clearance = OWN
    try:
        after = lattice(pcb)
    finally:
        pad.local_clearance = 0.0
    v1, t1 = census(after)
    v0, t0 = census(before)
    check(not v1, f'1: no via site of another net within {r_v:.3f} mm of {CAP}.{PIN} ({len(v1)} left)')
    check(not t1, f'2: no track point on {layer} within {r_t:.3f} mm of {CAP}.{PIN} ({len(t1)} left)')
    far_v = lambda A, S: {q for q in S if gap(A, q) >= r_v + 1e-6}           # noqa: E731
    far_t = lambda A, S: {q for q in S if gap(A, q) >= r_t + 1e-6}           # noqa: E731
    others = all(after.free[l_] == before.free[l_] for l_ in before.free if l_ != layer)
    check(others and far_t(after, after.free[layer]) == far_t(before, before.free[layer])
          and far_v(after, after.site_ok) == far_v(before, before.site_ok)
          and {q: n_ for q, n_ in after.site_nets.items() if gap(after, q) >= r_v + 1e-6}
          == {q: n_ for q, n_ in before.site_nets.items() if gap(before, q) >= r_v + 1e-6},
          '3: every point and site out of that reach as it was, and the other layers\' points')
    check(v0 and t0, f'4: the witness -- without its clearance, {len(v0)} via site(s) and {len(t0)} track point(s) '
                     f'stand in that reach')
    from types import SimpleNamespace as NS
    check(abs(RE.pad_more(NS(local_clearance=0.2), 0.1) - 0.1) < 1e-12 and RE.pad_more(NS(local_clearance=0.0), 0.1) == 0.0
          and RE.pad_more(NS(local_clearance=0.05), 0.1) == 0.0 and RE.pad_more(NS(), 0.1) == 0.0,
          '5: pad_more -- the clearance a pad asks above the board\'s, 0 for none or less')
    print('lattice pad clearance: ' + ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
