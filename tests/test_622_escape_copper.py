#!/usr/bin/env python3
"""The board's copper as a track of a fanout's own clearance reads it (awx/escape_plan.py: own_via, Copper, dedupe), which
the bus step asks for a ball's way kept and for a pocket's ways out (route_bus).

  python3 tests/test_622_escape_copper.py

On a board of its own -- a 5 x 5 ball array at 0.8 mm pitch, four copper layers, every ball netted, its nine inner balls
dog-boned -- at clearance 0.09, escape track 0.12, vias 0.45/0.3:

1. own_via: a dog-boned ball's own via; none for a bare one, however near another net's via stands;
2. seg_clear: a run along a ball line on a layer the balls are not on is clear; a hair nearer another net's via than the
   via's radius, the clearance and half a track is not, and says what stopped it; a net's own via stops it nowhere;
3. ...a pad stops a run on its own layer alone, a segment too;
4. path_clear: every leg asked;
5. dedupe: a leg shorter than the relayer's tolerance is no leg, the path still ends on its exit.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402
_rules.install(_rules.Rules(clearance=0.09, track=0.15, via_size=0.45, via_drill=0.3, fan_track=0.12,
                            hole_to_hole=0.25, source='test'))
import escape_moves as em  # noqa: E402
import escape_plan as ep  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

N, PITCH = 5, 0.8


def board(extra='', nc=()):
    nets = '\n'.join(f'  (net {i + 1} "N{i}")' for i in range(N * N))
    pads = '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size 0.4 0.4) '
                     f'(layers "F.Cu" "F.Mask") (net {i + 1} "N{i}"))' for i in range(N * N))
    # (each ball's net a second pad on J1, 30 mm off -- a ball whose net has none is a no-connect; N0 meets U2 too)
    jpads = '\n'.join(f'    (pad "{i}" smd rect (at {i * 1.0:.3f} 0) (size 0.5 0.5) (layers "F.Cu" "F.Mask") '
                      f'(net {i + 1} "N{i}"))' for i in range(1, N * N) if i not in nc)
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (net {N * N + 1} "OTHER")
  (footprint "BGA" (layer "F.Cu") (at 0 0)
    (property "Reference" "U1" (at 0 0) (layer "F.SilkS"))
{pads}
  )
  (footprint "BGA2" (layer "F.Cu") (at 20 0)
    (property "Reference" "U2" (at 0 0) (layer "F.SilkS"))
    (pad "1" smd circle (at 0 0) (size 0.4 0.4) (layers "F.Cu" "F.Mask") (net 1 "N0"))
  )
  (footprint "CONN" (layer "F.Cu") (at -30 30)
    (property "Reference" "J1" (at 0 0) (layer "F.SilkS"))
{jpads}
  )
{extra}
)
"""


def parse(text):
    d = tempfile.mkdtemp()
    p = os.path.join(d, 'b.kicad_pcb')
    with open(p, 'w') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(p), p


fails = []


def check(cond, msg):
    if not cond:
        fails.append(msg)
        print('FAIL', msg)


# the dog-boned field: each inner ball's via (x, y, net) and its stub (x0, y0, x1, y1, net) on F.Cu
VIAS = [[1.2, 0.4, 7], [2.0, 0.4, 8], [2.8, 0.4, 9], [1.2, 2.0, 12], [1.2, 2.8, 17], [2.8, 2.0, 14], [2.0, 2.8, 18], [2.8, 2.8, 19], [2.0, 2.0, 13]]
STUBS = [[0.8, 0.8, 1.2, 0.4, 7], [1.6, 0.8, 2.0, 0.4, 8], [2.4, 0.8, 2.8, 0.4, 9], [0.8, 1.6, 1.2, 2.0, 12], [0.8, 2.4, 1.2, 2.8, 17], [2.4, 1.6, 2.8, 2.0, 14], [1.6, 2.4, 2.0, 2.8, 18], [2.4, 2.4, 2.8, 2.8, 19], [1.6, 1.6, 2.0, 2.0, 13]]

vtxt = '\n'.join(f'  (via (at {x:.4f} {y:.4f}) (size 0.45) (drill 0.3) (layers "F.Cu" "B.Cu") (net {n}))'
                 for x, y, n in VIAS)
stxt = '\n'.join(f'  (segment (start {x0:.4f} {y0:.4f}) (end {x1:.4f} {y1:.4f}) (width 0.12) (layer "F.Cu") '
                 f'(net {n}))' for x0, y0, x1, y1, n in STUBS)
pcb, path = parse(board(vtxt + '\n' + stxt))
r = _rules.active()
copper = ep.Copper(pcb, r.fan_track, r.fan_clear)
grid = em.grid_of(pcb.footprints['U1'])
pad = next(p for p in pcb.footprints['U1'].pads if p.pad_number == str(1 * N + 2))     # row 1, column 2
site = ep.own_via(pcb, pad, pad.net_id, grid)
check(site is not None, '1: the ball has its dog-bone via')
bare = pcb.footprints['U1'].pads[0]
check(ep.own_via(pcb, bare, bare.net_id, grid) is None, '1: a bare ball has none')
nid, bar = pad.net_id, 0.45 / 2 + r.fan_clear + r.fan_track / 2
# (the ball line between rows 1 and 2: y = 0.8, its nearest foreign vias 0.4 off)
ok, why = copper.seg_clear((site[0], 0.8), (6.0, 0.8), 'B.Cu', nid)
check(ok, f'2: along a ball line on B.Cu: {why}')
fx, fy, fn = next(v for v in VIAS if v[2] != nid and abs(v[1] - site[1]) < 1e-9)
for d, want in ((bar + 0.01, True), (bar - 0.01, False)):
    ok, why = copper.seg_clear((fx - 0.05, fy + d), (fx + 0.05, fy + d), 'In1.Cu', nid)
    check(ok is want, f'2: {d:.3f} off another net\'s via: {ok} {why}')
    check(ok or why.startswith(f'via {fn} '), f'2: ...what stopped it: {why}')
check(copper.seg_clear(site, (site[0], site[1] + 0.01), 'In1.Cu', nid)[0], '2: its own via')
other = next(p for p in pcb.footprints['U1'].pads if p.net_id == 1)
at = (other.global_x, other.global_y)
check(not copper.seg_clear((at[0] - 0.1, at[1]), (at[0] + 0.1, at[1]), 'F.Cu', nid)[0], '3: a pad on its layer')
check(copper.seg_clear((at[0] - 0.1, at[1]), (at[0] + 0.1, at[1]), 'B.Cu', nid)[0], '3: ...and none on another')
sx0, sy0, sx1, sy1, sn = next(q for q in STUBS if q[4] != nid)
mid = ((sx0 + sx1) / 2, (sy0 + sy1) / 2)
check(copper.seg_clear(mid, mid, 'F.Cu', nid) != (True, '') and copper.seg_clear(mid, mid, 'F.Cu', sn)[0], '3: a segment, but its own')
check(copper.path_clear([(site[0], 0.8), (6.0, 0.8)], 'B.Cu', nid)
      and not copper.path_clear([(site[0], 0.8), (6.0, 0.8), (fx, fy)], 'B.Cu', nid), '4: every leg of a path')
check(ep.dedupe([(0, 0), (1, 0), (1 + ep._END_TOL / 2, 0)]) == [(0, 0), (1 + ep._END_TOL / 2, 0)], '5: a hair of a leg is none')
print('FAILED' if fails else 'PASS')
sys.exit(1 if fails else 0)
