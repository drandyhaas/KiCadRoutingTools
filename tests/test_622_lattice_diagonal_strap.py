#!/usr/bin/env python3
"""The lattice ends hang a poured net's ball the bare array gives no via place on a DIAGONAL STRAP to a ball of its net
beside it that the array serves (awx/lattice_ends.py prepare, hang; supply_copper draws it, read_back reads it).

  python3 tests/test_622_lattice_diagonal_strap.py

Where an array alternates two supplies ball by ball, a ball's own net stands only on its diagonals: no strap along a
row or a column reaches it, and with every via place beside it barred -- by pads of other parts beneath -- it was
sent out of the array on a lane of its own, or left with no copper. A strap from ball to ball across the four balls'
gap, through the site they share, on the pads' layer, joins it to its neighbour's via.

An 8 x 8 ball array, its middle four rows and columns two poured nets alternating ball by ball; pads of another net
beneath bar every via place of some balls:
0. the fixture: four poured balls the bare array gives no via place;
1. ball HUB, its own net's balls diagonally round it served, hangs on one of them; ball TIP, whose only ball of its
   net diagonally beside it is HUB, hangs on HUB -- a chain ending at a served ball;
2. neither is sent out of the array, nor left among the items the matching does not seat, nor among the plan's
   balls; the site under each strap is no point for a track on the pads' layer and no place for any net's via;
3. ball LONE, no ball of its net diagonally beside it, is sent out on a lane of its own as before;
4. ball KEEP's one strap would take the one via place ball ONLY has: not hung -- every item the matching seats
   without the hang it seats with it, and the plan cuts off no ball it did not;
5. the straps drawn: ball to ball, on the pads' layer, at the field's track, and the hung balls read back joined to a
   via off the drawn copper;
6. a strap wide enough to come within the clearance of the cell's two other balls is refused (_strap_clear), one
   that keeps it is not -- the bound from the pitch, the pad and the clearance.
"""
import contextlib
import io
import math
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
N, PITCH, X0, Y0, BALL = 8, 0.8, 10.0, 10.0, 0.4
# (balls, each (row, col). The two poured nets alternate over rows and columns 2..5, P where row + col is even. TIP's
# only P ball diagonally beside it is HUB; LONE is a P ball with none; KEEP's only one is MATE, and the site between
# them is the one via place ball ONLY -- of another net, first in the array's order -- has)
TIP, HUB, LONE, KEEP, MATE, ONLY = (2, 2), (3, 3), (6, 1), (5, 5), (4, 4), (4, 5)
CORE = range(2, 6)


def sites(b):
    """the four via places round ball b, (row, col) in pitches"""
    return [(b[0] + dr / 2, b[1] + dc / 2) for dr in (-1, 1) for dc in (-1, 1)]


def between(a, b):
    return ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)


# (the places barred beneath: every one of TIP's, HUB's and LONE's; KEEP's and ONLY's but the one they share)
BARRED = sorted({s for b in (TIP, HUB, LONE) for s in sites(b)}
                | {s for b in (KEEP, ONLY) for s in sites(b) if s != between(KEEP, MATE)})


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def net_of(b):
    if b in (LONE,):
        return 'P'
    if b == ONLY:
        return 'G'
    if b[0] in CORE and b[1] in CORE:
        return 'P' if (b[0] + b[1]) % 2 == 0 else 'Q'
    return f'S{b[0] * N + b[1]}'


def board(cu):
    """the fixture on the copper layers `cu` (the first the balls', the last the one beneath)"""
    balls = sorted(((r, c) for r in range(N) for c in range(N)), key=lambda b: (b != ONLY, b))    # (ONLY first)
    names = ['P', 'Q', 'G', 'AUX'] + sorted({net_of(b) for b in balls} - {'P', 'Q', 'G'})
    num = {nm: i + 1 for i, nm in enumerate(names)}
    pads = '\n'.join(f'    (pad "{r * N + c + 1}" smd circle (at {c * PITCH:.3f} {r * PITCH:.3f}) (size {BALL} {BALL}) '
                     f'(layers "{cu[0]}") (net {num[net_of((r, c))]} "{net_of((r, c))}"))' for r, c in balls)
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    backs = '\n'.join(f'''  (footprint "t:B" (layer "{cu[-1]}") (at {X0 + c * PITCH:.3f} {Y0 + r * PITCH:.3f})
    (property "Reference" "B{k}" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.36 0.36) (layers "{cu[-1]}") (net {num['AUX']} "AUX"))
  )''' for k, (r, c) in enumerate(BARRED))
    tps = '\n'.join(f'''  (footprint "t:TP" (layer "{cu[0]}") (at {30 + (j % 8) * 1.5} {4 + (j // 8) * 1.5})
    (property "Reference" "TP{j}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "{cu[0]}") (net {num[nm]} "{nm}"))
  )''' for j, nm in enumerate(n_ for n_ in names if n_ not in ('P', 'Q')))
    zones = '\n'.join(f'''  (zone (net {num[nm]}) (net_name "{nm}") (layer "{L}") (uuid "z-{nm}")
    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))
    (polygon (pts (xy 2 2) (xy 50 2) (xy 50 30) (xy 2 30))))''' for nm, L in (('P', cu[1]), ('Q', cu[2])))
    layers = ' '.join(f'({k} "{L}" signal)' for k, L in zip((0, 1, 2, 31), cu))
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers {layers} (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "{cu[0]}") (at {X0} {Y0})
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{pads}
  )
{backs}
{tps}
{zones}
  (gr_rect (start 0 0) (end 52 32) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def array(pcb, hang=True):
    """the array prepared -- with the hang, or (hang False) as the bare array stood without it"""
    layers = list(pcb.board_info.copper_layers)
    R = RE.Array(pcb, 'U1', layers, RULES, (40.0, 12.8))
    keep = FL.hang
    if not hang:
        FL.hang = lambda *a, **k: ({}, [])
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            FL.prepare(R, pcb, layers, RULES, set(), {z.net_id for z in pcb.zones}, 1.0)
    finally:
        FL.hang = keep
    return R


with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    # (the stackup's copper layers, as a board of four names them: written once, read back off the board below)
    with open(path, 'w') as f:
        f.write(board(['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']))
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    pad_at = {(round((p.global_y - Y0) / PITCH), round((p.global_x - X0) / PITCH)): p for p in pcb.footprints['U1'].pads}
    R0, R = array(pcb, hang=False), array(pcb)
    pt = {rc: R.ball[p.pad_number] for rc, p in pad_at.items()}
    rc_of = {v: k for k, v in pt.items()}
    pl = R.pad_layer
    poured = {z.net_id for z in pcb.zones}
    un_p0 = sorted(rc_of[b_] for n_, b_ in R0.unserved0 if n_ in poured)
    check('0. the fixture: the bare array gives balls TIP, HUB, LONE and KEEP no via place, and no other poured ball',
          un_p0 == sorted([TIP, HUB, LONE, KEEP]), un_p0)

    hung = {rc_of[b_]: rc_of[t_] for b_, t_ in R.hung.items()}
    hub_on = hung.get(HUB)
    check('1. HUB hangs on a ball of its net diagonally beside it that the array serves; TIP hangs on HUB',
          hub_on is not None and abs(hub_on[0] - HUB[0]) == 1 and abs(hub_on[1] - HUB[1]) == 1
          and net_of(hub_on) == 'P' and pt[hub_on] in R.sup and pt[hub_on] not in R.un0 and hung.get(TIP) == HUB
          and sorted(hung) == sorted([TIP, HUB]), hung)

    items_un = {rc_of[b_] for _n, b_ in R.unserved0}
    out_ = {rc_of[b_] for b_ in R.cutout.values()}
    mid = [((pt[a][0] + pt[b][0]) // 2, (pt[a][1] + pt[b][1]) // 2) for a, b in ((TIP, HUB), (HUB, hub_on)) if b]
    check('2. neither is sent out of the array, left unseated or among the plan\'s balls; the site under each strap is '
          'no track\'s point on the pads\' layer and no net\'s via place',
          not ({TIP, HUB} & (items_un | out_)) and pt[TIP] not in R.sup and pt[HUB] not in R.sup
          and all(m_ not in R.free[pl] and not any(R.valid(m_, n_) for n_ in pcb.nets) for m_ in mid),
          (items_un & {TIP, HUB}, out_ & {TIP, HUB}, [(m_, m_ in R.free[pl]) for m_ in mid]))

    check('3. LONE, with no ball of its net diagonally beside it, is sent out on a lane of its own',
          LONE in out_ and LONE not in hung, (sorted(out_), hung))

    seat0 = {it for it in R0.resv.items if it not in set(R0.unserved0)}
    seat1 = {it for it in R.resv.items if it not in set(R.unserved0)}
    hung_items = {it for it in R0.resv.items if it[1] in R.hung}
    check('4. KEEP\'s one strap would take ONLY\'s one via place: not hung -- every item seated without the hang is '
          'seated with it, and the plan cuts off no ball it did not',
          KEEP not in hung and KEEP in out_ and (seat0 - hung_items) <= seat1
          and set(R.un0) <= set(R0.un0) - set(R.hung),
          (KEEP in hung, sorted(seat0 - hung_items - seat1, key=str), sorted(set(R.un0) - set(R0.un0))))

    tracks, vias, _left = FL.supply_copper(R, RULES)
    xy = lambda b: tuple(R.xy(pt[b]))    # noqa: E731
    want = [(xy(TIP), xy(HUB))] + ([(xy(HUB), xy(hub_on))] if hub_on else [])
    got_ = [t_ for t_ in tracks if (t_['start'], t_['end']) in want]
    with contextlib.redirect_stdout(io.StringIO()):
        lost = FL.read_back([R], tracks, vias)
    pads_ = [('U1', pad_at[b].pad_number, pad_at[b].global_x, pad_at[b].global_y, BALL / 2, pl, pad_at[b].net_id)
             for b in (TIP, HUB)]
    check('5. the straps drawn ball to ball on the pads\' layer at the field\'s track; the hung balls read back joined to '
          'a via off the drawn copper',
          len(got_) == len(want) and all(t_['layer'] == pl and abs(t_['width'] - RULES['fan_track']) < 1e-9
                                         and t_['net_id'] == pad_at[TIP].net_id for t_ in got_)
          and not FL.joined(pads_, tracks, vias) and not lost, (got_, FL.joined(pads_, tracks, vias), lost))

    # (the bound: the cell's other two balls stand sqrt(2) half pitches off the strap's line, less their pad, less the
    # clearance -- each side of a strap of width w)
    room = 2 * (math.sqrt(2) * PITCH / 2 - BALL / 2 - RULES['clearance'])
    a_, b_ = pt[TIP], pt[HUB]
    check('6. a strap within the clearance of the cell\'s two other balls refused, one that keeps it not',
          FL._strap_clear(R, pcb, pad_at[TIP].net_id, a_, b_, room - 0.01, RULES, [])
          and not FL._strap_clear(R, pcb, pad_at[TIP].net_id, a_, b_, room + 0.01, RULES, []), room)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
