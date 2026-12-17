#!/usr/bin/env python3
"""A poured ball with no via place on its pour, no strap and no hang, whose net no track may leave it by, is joined by a
zone of its net on the pads' layer to a ball of its net the array serves (awx/pour_join.py, run by group_ends.main;
awx/lattice_ends.py prepare reads the zone back as the board's copper and the ball as joined).

  python3 tests/test_622_ball_layer_pour_join.py

The rule: where the width the board's rules bind a poured net to is more than the room two neighbouring balls leave
(the pitch less the pad and two clearances), no lane of the ball's own can obey them; a zone has no track width, and
the ball is joined by one -- its outline the shortest path through the gaps grown by half that room, its minimum width
the room -- where every other ball keeps what it had. A net whose track fits keeps its lane of its own.

An 8 x 8 ball array, few of its balls on a net; beneath it, pads of another net over every via place of balls STARVE
and FITS, each of a poured net with no ball of its net beside it; TARGET, a ball of STARVE's net some gaps off, served:
0. the fixture: the bare array gives STARVE and FITS no via place, and no strap or hang reaches them;
1. STARVE's net bound wider than the room: a zone of its net on the pads' layer joins it to TARGET, known by its own
   uuid, its minimum width the room, filled before every other zone of the layer -- its neck and length recorded and
   said;
2. the lattice reads it back: the zone is the board's copper (no track point of the pads' layer under it), STARVE is
   joined (out of the plan's balls, out of the matching, no lane of its own), and TARGET still served;
3. FITS, whose net's track fits the room, keeps its lane of its own and no zone;
4. the drawn copper read back counts STARVE joined through the zone;
5. the checks a join passes refuse one that costs a seat, cuts a ball off, takes a ball off its pour, leaves the ball
   unjoined or its target cut off, or takes another net's ball's way out of the array -- and pass the join above.
"""
import contextlib
import io
import json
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
import pour_join as PJ  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
RULES = {'clearance': 0.09, 'track': 0.15, 'via_size': 0.45, 'via_drill': 0.3, 'fan_track': 0.12, 'hole_to_hole': 0.25,
         'grid': 0.025}
N, PITCH, X0, Y0, BALL = 8, 0.8, 10.0, 10.0, 0.4
ROOM = 2 * PITCH / 2 - BALL - 2 * RULES['clearance']        # (the room two neighbouring balls leave)
# (balls, (row, col): STARVE and TARGET of net P, FITS of net G; every via place of STARVE and FITS under another net's
# pads on the far face)
STARVE, TARGET, FITS = (3, 2), (3, 5), (6, 5)
NET = {STARVE: 'P', TARGET: 'P', FITS: 'G', (1, 1): 'G'}


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def board(cu):
    """the fixture on the copper layers `cu` (the first the balls', the last the far face)"""
    names = ['P', 'G', 'AUX']
    num = {nm: i + 1 for i, nm in enumerate(names)}
    pads = []
    for r in range(N):
        for c in range(N):
            nm = NET.get((r, c))
            net = f' (net {num[nm]} "{nm}")' if nm else ''
            pads.append(f'    (pad "{r * N + c + 1}" smd circle (at {c * PITCH:.3f} {r * PITCH:.3f}) (size {BALL} {BALL}) '
                        f'(layers "{cu[0]}"){net})')
    backs = []
    for b in (STARVE, FITS):
        for dr in (-0.5, 0.5):
            for dc in (-0.5, 0.5):
                backs.append(f'''  (footprint "t:B" (layer "{cu[-1]}") (at {X0 + (b[1] + dc) * PITCH:.3f} {Y0 + (b[0] + dr) * PITCH:.3f})
    (property "Reference" "B{len(backs)}" (at 0 -1) (layer "B.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.36 0.36) (layers "{cu[-1]}") (net {num['AUX']} "AUX"))
  )''')
    tps = '\n'.join(f'''  (footprint "t:TP" (layer "{cu[0]}") (at {30 + j * 1.5} 4)
    (property "Reference" "TP{j}" (at 0 -1) (layer "F.SilkS"))
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "{cu[0]}") (net {num[nm]} "{nm}"))
  )''' for j, nm in enumerate(names))
    zones = '\n'.join(f'''  (zone (net {num[nm]}) (net_name "{nm}") (layer "{L}") (uuid "z-{nm}")
    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1)
    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))
    (polygon (pts (xy 2 2) (xy 50 2) (xy 50 30) (xy 2 30))))''' for nm, L in (('P', cu[1]), ('G', cu[2])))
    layers = ' '.join(f'({k} "{L}" signal)' for k, L in zip((0, 1, 2, 31), cu))
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers {layers} (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
  (footprint "t:BGA" (layer "{cu[0]}") (at {X0} {Y0})
    (property "Reference" "U1" (at 0 -2) (layer "F.SilkS"))
{chr(10).join(pads)}
  )
{chr(10).join(backs)}
{tps}
{zones}
  (gr_rect (start 0 0) (end 52 32) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


def arrays_of(path, work):
    """the board's one array prepared as the lattice prepares it -- pour_join's reading"""
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
        layers = list(pcb.board_info.copper_layers)
        R = RE.Array(pcb, 'U1', layers, RULES, (40.0, 12.8))
        poured = {z.net_id for z in pcb.zones if not FL.is_join_zone(z)}
        FL.prepare(R, pcb, layers, RULES, set(), poured, 1.0)
    return pcb, {'U1': R}, RULES, poured


def walled_of(path, work):
    """the other nets' balls with no way out of the array: none here -- the fixture's other balls are on no net"""
    return {'U1': []}


def fill_of(path, keys, net_name):
    """KiCad's own fill stands in here by the zone's outline holding both pads (the step asks KiCad, _fill_joins)"""
    from shapely.geometry import Point, Polygon
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    pads = {f'U1.{p.pad_number}': p for p in pcb.footprints['U1'].pads}
    return any(all(Polygon(z.polygon).contains(Point(pads[k].global_x, pads[k].global_y)) for k in keys)
               for z in pcb.zones if FL.is_join_zone(z) and z.net_name == net_name), 'no zone holds both pads'


# (THE BOARD'S RULES, as the step reads them: net P bound wider than the room two balls leave, every other net at the
# field's own track)
_width = FL.strap_width
FL.strap_width = lambda pcb, net, rules: (ROOM * 1.5 if pcb.nets[net].name == 'P' else rules['fan_track'])

with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    # (the stackup's copper layers, as a board of four names them: written once, read back off the board below)
    with open(path, 'w') as f:
        f.write(board(['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']))
    pcb0, arr0, _r, poured = arrays_of(path, td)
    R0 = arr0['U1']
    pt = {rc: R0.ball[str(rc[0] * N + rc[1] + 1)] for rc in NET}
    check('0. the fixture: the bare array gives STARVE and FITS no via place, and nothing reaches them',
          pt[STARVE] in R0.un0 and pt[FITS] in R0.un0 and not R0.hung, (sorted(R0.un0), R0.hung))

    said = []
    out = os.path.join(td, 'out')
    os.makedirs(out)
    got = PJ.join_on(path, arrays_of, walled_of, fill_of, out, said.append)
    rec = json.load(open(os.path.join(out, 'pour_joins.json')))
    with contextlib.redirect_stdout(io.StringIO()):
        pcb1 = parse_kicad_pcb(got)
    joins = [z for z in pcb1.zones if FL.is_join_zone(z)]
    pl = R0.pad_layer
    j = rec['joined'][0] if rec['joined'] else {}
    check('1. a zone of the ball\'s net on the pads\' layer joins STARVE to TARGET: its own uuid, its minimum width the '
          'room, filled first on its layer; its neck and length recorded and said',
          len(joins) == 1 and joins[0].net_name == 'P' and joins[0].layer == pl
          and abs((joins[0].min_thickness or 0) - ROOM) < 1e-6 and joins[0].pad_connection == 'solid'
          and all((joins[0].priority or 0) > (z.priority or 0) for z in pcb1.zones if z.layer == pl and z is not joins[0])
          and j.get('ball') == f'U1.{STARVE[0] * N + STARVE[1] + 1}' and j.get('reaches') == f'U1.{TARGET[0] * N + TARGET[1] + 1}'
          and abs(j.get('neck_mm', 0) - round(ROOM, 4)) < 1e-6 and j.get('length_mm', 0) > 2 * PITCH
          and any('pour join' in s_ for s_ in said), (len(joins), rec, said))

    _p1, arr1, _r1, _pn1 = arrays_of(got, td)
    R1 = arr1['U1']
    from shapely.geometry import Point, Polygon
    Z = Polygon(joins[0].polygon) if joins else None
    under = [q for q in R1.free[pl] if Z is not None and Z.contains(Point(R1.xy(q)))]
    items1 = {it[1] for it in R1.resv.items}
    check('2. the lattice reads it back: the zone is copper (no track point under it), STARVE joined -- out of the plan, '
          'the matching and the lanes of their own -- and TARGET served',
          R1.joins and R1.pour_joined.get(pt[STARVE]) == pt[TARGET] and pt[STARVE] not in R1.sup
          and pt[STARVE] not in items1 and pt[STARVE] not in set(R1.cutout.values()) and not under
          and pt[TARGET] in R1.sup and pt[TARGET] not in R1.un0,
          (R1.pour_joined, pt[STARVE] in R1.sup, pt[STARVE] in items1, under[:3]))

    check('3. FITS, its net\'s track fitting the room, keeps its lane of its own and no zone',
          pt[FITS] in set(R1.cutout.values()) and pt[FITS] not in R1.pour_joined, (R1.cutout, R1.pour_joined))

    tracks, vias, _left = FL.supply_copper(R1, RULES)
    with contextlib.redirect_stdout(io.StringIO()):
        lost = FL.read_back([R1], tracks, vias)
    check('4. the drawn copper read back counts STARVE joined through the zone', not lost, lost)

    before, after = PJ._state(arr0, poured), PJ._state(arr1, poured)
    seat_, hj_, cut_, pour_ = after['U1']
    other = next(b for b in sorted(pour_) if b != pt[TARGET])
    st, gl = pt[STARVE], pt[TARGET]
    worse = {'seat': (set(), hj_, cut_, pour_), 'cut': (seat_, hj_, cut_ | {other}, pour_),
             'pour': (seat_, hj_, cut_, pour_ - {other}), 'unjoined': (seat_, hj_ - {st}, cut_, pour_),
             'target': (seat_, hj_, cut_ | {gl}, pour_)}
    refused = {k_: bool(PJ._holds(before, {'U1': v_}, 'U1', st, gl)) for k_, v_ in worse.items()}
    refused['way out'] = bool(PJ._walled_new({'U1': ['#1.A1']}, {'U1': ['#1.A1', '#2.A2']}))
    check('5. the checks refuse a join that costs a seat, cuts a ball off, takes one off its pour, leaves the ball '
          'unjoined or its target cut off, or takes a way out -- and pass the join above',
          all(refused.values()) and not PJ._holds(before, after, 'U1', st, gl), refused)
FL.strap_width = _width

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
