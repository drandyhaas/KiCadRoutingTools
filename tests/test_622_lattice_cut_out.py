#!/usr/bin/env python3
"""The lattice ends give a ball the bare array leaves no via place a way out of the array of its own
(awx/lattice_ends.py prepare, CUT_OUT; awx/lattice_group.py draws it).

  python3 tests/test_622_lattice_cut_out.py

A ball of another signal net whose every via place is taken before any lane is laid -- each diagonal site under a
pad of another part on the back, or another ball's -- has no via. The chain fans out no array the bus step has
served, and its router's own track may not pass the gaps between two balls the step's fan-out track passes, so
such a ball left bare ships walled in. prepare names it a lane of its own (R.others, R.cutout), whose way out of
the array is found on the bare array before the bus's lanes and drawn with them:

1. a ball with no via place on the bare array is named, under its net and pad ('#net.pad'), with its pad;
2. a ball of the same kind with a via place is not; a POURED net's ball with its sites covered, and no ball of its
   net diagonally beside it to hang on (prepare's hang), is named as well -- no drop to its pour stands beside it,
   and its way out leads to a via beyond the array;
3. with CUT_OUT off nothing is named;
4. its way out on the bare array: from its ball to the array's ring, on the pads' layer, with no via;
5. that way stands on no via place another ball's item needs alone.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.09, track=0.15, via_size=0.45, via_drill=0.3, fan_track=0.12, hole_to_hole=0.25,
                            source='test'))
import lattice_array as RE  # noqa: E402
import lattice_ends as FL  # noqa: E402

# (a poured ball with no via place is first given its drop to a via on its pour where one is in reach, as one is
# under this fixture's pour: the drop is tests/test_622_lattice_drop_lane.py's; held off here, the stage tested here
# meets the balls it met)
FL.DROP = False
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
RULES = {'clearance': 0.09, 'track': 0.15, 'via_size': 0.45, 'via_drill': 0.3, 'fan_track': 0.12, 'hole_to_hole': 0.25,
         'grid': 0.025}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
N, PITCH, X0, Y0 = 8, 0.8, 10.0, 10.0
CUT, FREE, PLANE = 3 * N + 3, 3 * N + 5, 5 * N + 3      # (row 3 col 3: its four sites covered; row 3 col 5; row 5 col 3)
# (the balls diagonally beside ball PLANE: none of its net, so nothing to hang it on)
NOT_GND = {CUT, FREE} | {PLANE + a_ * N + c_ for a_ in (-1, 1) for c_ in (-1, 1)}


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board():
    """an 8 x 8 ball array: GND on a diagonal lattice of balls (its pour on In1.Cu), sixteen bus nets, the rest a net
    each with a test point off the array; on the back, a pad of another net (AUX) on each of the four via sites beside
    ball CUT, and on each beside ball PLANE (a GND ball)"""
    names = ['GND', 'AUX'] + [f'B{i}' for i in range(16)]
    net_of, k = {}, 0
    for i in range(N * N):
        r, c = divmod(i, N)
        if i == PLANE or (i not in NOT_GND and (r + 2 * c) % 5 == 0):
            net_of[i] = 'GND'
        elif i not in (CUT, FREE) and k < 16 and 1 <= r < N - 1 and (r + c) % 2:
            net_of[i] = f'B{k}'
            k += 1
        else:
            names.append(f'S{i}')
            net_of[i] = names[-1]
    num = {nm: i + 1 for i, nm in enumerate(names)}
    balls = '\n'.join(f'    (pad "{i}" smd circle (at {(i % N) * PITCH:.3f} {(i // N) * PITCH:.3f}) (size 0.4 0.4) '
                      f'(layers "F.Cu" "F.Mask") (net {num[net_of[i]]} "{net_of[i]}"))' for i in range(N * N))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    backs = []
    for b in (CUT, PLANE):
        r, c = divmod(b, N)
        for a_ in (-1, 1):
            for c_ in (-1, 1):
                x, y = X0 + (c + c_ / 2) * PITCH, Y0 + (r + a_ / 2) * PITCH
                backs.append(f'''  (footprint "t:TPB" (layer "B.Cu") (at {x:.3f} {y:.3f})
    (property "Reference" "TB{len(backs)}" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.36 0.36) (layers "B.Cu" "B.Mask") (net {num['AUX']} "AUX"))
  )''')
    tps = '\n'.join(f'''  (footprint "t:TP" (layer "F.Cu") (at {30 + (j % 8) * 1.5} {4 + (j // 8) * 1.5})
    (property "Reference" "TP{j}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") (net {num[nm]} "{nm}"))
  )''' for j, nm in enumerate(n_ for n_ in names if n_.startswith('S') or n_ == 'AUX'))
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "F.Cu") (at {X0} {Y0})
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{balls}
  )
{chr(10).join(backs)}
{tps}
  (zone (net {num['GND']}) (net_name "GND") (layer "In1.Cu") (uuid "z-gnd")
    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))
    (polygon (pts (xy 2 2) (xy 50 2) (xy 50 30) (xy 2 30))))
  (gr_rect (start 0 0) (end 52 32) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def array(pcb):
    R = RE.Array(pcb, 'U1', LAYERS, RULES, (40.0, 12.8))
    bus_pads = {('U1', p.pad_number) for p in pcb.footprints['U1'].pads if pcb.nets[p.net_id].name.startswith('B')}
    with contextlib.redirect_stdout(io.StringIO()):
        FL.prepare(R, pcb, LAYERS, RULES, bus_pads, {z.net_id for z in pcb.zones}, 1.0)
    return R


with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    with open(path, 'w') as f:
        f.write(board())
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    pad = {p.pad_number: p for p in pcb.footprints['U1'].pads}
    key_of = lambda i: '#%d.%s' % (pad[str(i)].net_id, i)    # noqa: E731

    assert FL.OTHERS_VIA and FL.CUT_OUT, 'the test reads the defaults: every other ball a via, a cut-off one a way out'
    R = array(pcb)
    cut = R.ball[str(CUT)]
    check('0. the fixture: the bare array gives ball CUT no via place, ball FREE one',
          any(b_ == cut for _n, b_ in R.unserved0) and not any(b_ == R.ball[str(FREE)] for _n, b_ in R.unserved0),
          R.unserved0)
    check('1. a ball with no via place is named a lane of its own, under its net and pad, with its pad',
          R.cutout.get(key_of(CUT)) == cut and R.others.get(key_of(CUT)) == (pad[str(CUT)].net_id, [pad[str(CUT)]]),
          (R.cutout, R.others.get(key_of(CUT))))
    # (a poured net's balls a strap ties are ONE item, at its first ball: ball PLANE's group is named there)
    gnd = pad[str(PLANE)].net_id
    grp = [b_ for n_, b_ in R.unserved0 if n_ == gnd]
    num_of = {R.ball[p_.pad_number]: p_.pad_number for p_ in pcb.footprints['U1'].pads}
    key_p = '#%d.%s' % (gnd, num_of[grp[0]]) if len(grp) == 1 else None
    check('2. a ball with a via place is not named; a poured net\'s ball with its sites covered is: balls CUT and PLANE\'s '
          'group', key_p is not None and sorted(R.cutout) == sorted([key_of(CUT), key_p]) and R.cutout[key_p] == grp[0]
          and R.others.get(key_p) == (gnd, [pad[num_of[grp[0]]]]), (sorted(R.cutout), grp))

    FL.CUT_OUT = False
    try:
        R_off = array(pcb)
    finally:
        FL.CUT_OUT = True
    check('3. with CUT_OUT off nothing is named', not R_off.cutout and key_of(CUT) not in R_off.others,
          (R_off.cutout, key_of(CUT) in R_off.others))

    pl = R.pad_layer
    inner = [l_ for l_ in LAYERS if l_ != pl]
    r = FL.route(R, key_of(CUT), pad[str(CUT)], pad[str(CUT)].net_id, LAYERS, pl, inner, lambda L, p: 0.0, set())
    end = r['exit'][1] if r else None
    check('4. its way out on the bare array: from its ball to the array\'s ring, on the pads\' layer, with no via',
          r is not None and r['pts'][0][1] == cut and r['via'] is None and all(L == pl for L, _p in r['pts'])
          and (min(end) <= 0 or end[0] >= R.ni - 1 or end[1] >= R.nj - 1), r)
    alone = {s for it, ss in R.resv.items.items() if len(ss) == 1 for s in ss}
    check('5. that way stands on no via place another ball\'s item needs alone',
          r is not None and not ({p for _L, p in r['pts']} & alone), r and sorted({p for _L, p in r['pts']} & alone))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
