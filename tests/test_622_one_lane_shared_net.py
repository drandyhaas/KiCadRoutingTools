#!/usr/bin/env python3
"""A net that several buses of one group would lay is ONE bus's lane (awx/route_bus.py: bus_claims, lane_owners,
group_buses, lane_view; awx/negotiated_buses.py: buses_setting).

  python3 tests/test_622_one_lane_shared_net.py

A net with a ball on the source array and one on each of two destination arrays was a lane of both buses: two teeth
out of one source ball, each bus's own grade reading the other's end of the net as a piece of its own left open, both
lanes put back. On a board of three ball arrays -- a source, two destinations either side of its middle row -- with
nets to one destination, nets to the other, and nets with a ball on all three:

1. each bus claims the shared nets (bus_claims): the fixture is the case;
2. lane_owners gives each shared net to ONE bus -- the one whose end ball is nearest the source ball; a tie to the
   earlier bus of the group, whichever way the group is ordered; a pair whole, to the bus its two legs together
   are nearest, though one leg alone is nearer the other; a bus alone has nothing to share;
3. every bus's process of the group reads the group's buses (negotiated_buses.buses_setting -> route_bus.group_buses);
4. THE STEP'S OWN ENTRY: a bus's ends capture, run as the group runs it, holds the nets it owns and none another bus
   of the group lays;
5. lane_view: the copper that stands on a pull pad alone is left out of the lanes' connectivity -- that piece and
   nothing else; a piece joined to the lane stays; with no pull pad the board is read as it is.
"""
import contextlib
import io
import json
import os
import pickle
import sys
try:
    import ortools  # noqa: F401  (the bus step plans with CP-SAT)
except ImportError as exc:
    # ipc-migration's requirements.txt leaves OR-Tools out (its protobuf
    # cannot share the plugin's venv with kicad-python's), as its siblings
    # say: a declared SKIP, not a failure
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
os.environ.pop('AWX_RULES', None)

import rules as _rules  # noqa: E402

_rules.install(_rules.Rules(clearance=0.1, track=0.1, via_size=0.45, via_drill=0.2, fan_track=0.1, hole_to_hole=0.25,
                            source='test'))
import awx_settings  # noqa: E402
import negotiated_buses as nb  # noqa: E402
import route_bus as rb  # noqa: E402
import run_utils  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
N, PITCH = 4, 0.8
# (the destinations D2 and D3 mirror each other about the source's row 2)
ORG = {'S1': (10.0, 10.0), 'D2': (20.0, 6.0), 'D3': (20.0, 14.8)}
# net: {part: (row, col)}
NETS = {'X2_1': {'S1': (0, 1), 'D2': (0, 1)}, 'X2_2': {'S1': (0, 2), 'D2': (0, 2)},
        'X3_0': {'S1': (1, 0), 'D3': (3, 0)}, 'X3_1': {'S1': (1, 1), 'D3': (3, 1)},
        'A0': {'S1': (0, 0), 'D2': (3, 0), 'D3': (0, 0)},       # nearer D2
        'A1': {'S1': (3, 1), 'D2': (3, 1), 'D3': (0, 1)},       # nearer D3
        'A2': {'S1': (2, 2), 'D2': (3, 2), 'D3': (0, 2)},       # as near the one as the other
        'CK_P': {'S1': (1, 3), 'D2': (3, 3), 'D3': (0, 3)},     # alone nearer D2 ...
        'CK_N': {'S1': (3, 3), 'D2': (2, 3), 'D3': (1, 3)}}     # ... the pair together nearer D3
BUS2, BUS3 = ('S1', 'D2'), ('S1', 'D3')


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def xy(ref, rc):
    return ORG[ref][0] + rc[1] * PITCH, ORG[ref][1] + rc[0] * PITCH


def board(copper=''):
    names = sorted(NETS)
    num = {nm: i + 1 for i, nm in enumerate(names)}
    at = {(ref, rc): nm for nm, ps in NETS.items() for ref, rc in ps.items()}
    fps = []
    for ref, (x0, y0) in ORG.items():
        pads = []
        for r in range(N):
            for c in range(N):
                nm = at.get((ref, (r, c)))
                pads.append(f'    (pad "{r * N + c}" smd circle (at {c * PITCH:.3f} {r * PITCH:.3f}) (size 0.4 0.4) '
                            f'(layers "F.Cu" "F.Mask")' + (f' (net {num[nm]} "{nm}")' if nm else '') + ')')
        fps.append(f'  (footprint "t:BGA" (layer "F.Cu") (at {x0} {y0})\n'
                   f'    (property "Reference" "{ref}" (at 0 -2) (layer "F.SilkS"))\n' + '\n'.join(pads) + '\n  )')
    nets = '\n'.join(f'  (net {i} "{nm}")' for nm, i in num.items())
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
{nets}
""" + '\n'.join(fps) + f"""
{copper}
  (gr_rect (start 0 0) (end 40 30) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
""", num


def parsed(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def seg(a, b, layer, net):
    return (f'  (segment (start {a[0]:.3f} {a[1]:.3f}) (end {b[0]:.3f} {b[1]:.3f}) (width 0.1) (layer "{layer}") '
            f'(net {net}))')


def via(a, net):
    return f'  (via (at {a[0]:.3f} {a[1]:.3f}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net {net}))'


with tempfile.TemporaryDirectory() as td:
    path = os.path.join(td, 'b.kicad_pcb')
    txt, NUM = board()
    with open(path, 'w', encoding='utf-8') as f:
        f.write(txt)
    pcb = parsed(path)
    shared = ['A0', 'A1', 'A2', 'CK_N', 'CK_P']

    # 1, 2
    if not hasattr(rb, 'lane_owners'):
        check('route_bus.lane_owners -- which ONE bus of a group lays a net several of its buses would -- exists (this '
              'code lays such a net as a lane of each: two teeth out of one source ball, each lane put back for the '
              'other bus\'s end of its net)', False)
    else:
        c2, c3 = rb.bus_claims(pcb, *BUS2)[0], rb.bus_claims(pcb, *BUS3)[0]
        check('1. (the fixture) each of the two buses would lay the five shared nets',
              set(shared) <= set(c2) and set(shared) <= set(c3), (c2, c3))
        own = rb.lane_owners(pcb, [BUS2, BUS3])
        check('2. every shared net has one owner, and no other net has', sorted(own) == shared, sorted(own))
        check('2. a net nearer the first destination is its bus\'s lane', own.get('A0') == BUS2, own.get('A0'))
        check('2. a net nearer the second destination is that bus\'s lane', own.get('A1') == BUS3, own.get('A1'))
        check('2. a tie is the earlier bus\'s', own.get('A2') == BUS2, own.get('A2'))
        rev = rb.lane_owners(pcb, [BUS3, BUS2])
        check('2. ...whichever way the group is ordered: the other way round, the other bus\'s',
              rev.get('A2') == BUS3 and all(rev.get(n_) == own.get(n_) for n_ in shared if n_ != 'A2'), rev)
        check('2. a pair goes whole, to the bus its two legs together are nearest -- one leg alone is nearer the other',
              own.get('CK_P') == BUS3 and own.get('CK_N') == BUS3, (own.get('CK_P'), own.get('CK_N')))
        check('2. a bus alone shares nothing', rb.lane_owners(pcb, [BUS2]) == {}, rb.lane_owners(pcb, [BUS2]))

        # 3
        with awx_settings.given({**awx_settings.environ(), **nb.buses_setting([BUS2, BUS3])}):
            got = rb.group_buses()
        check('3. a bus\'s process reads the group\'s buses as the group gave them, in its order', got == [BUS2, BUS3], got)
        with awx_settings.given({k_: v_ for k_, v_ in awx_settings.environ().items() if k_ != nb.GROUP_BUSES}):
            check('3. a bus by itself has no group', rb.group_buses() == [], rb.group_buses())

    # 4. the step's own entry: each bus's ends capture, run as negotiated_buses runs it
    launch = {}
    for bus in (BUS2, BUS3):
        caps = os.path.join(td, 'caps_' + bus[1])
        os.makedirs(caps)
        env = {**os.environ, 'GROUP_ENDS_LATTICE': '1', 'ENDS_ONLY': '1', 'ENDS_CAPTURE': caps,
               'GROUP_BUSES': json.dumps([list(BUS2), list(BUS3)]), 'PYTHONDONTWRITEBYTECODE': '1'}
        env.pop('AWX_RULES', None)
        run_utils.check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'awx', 'route_bus.py'), path,
                         os.path.join(td, f'out_{bus[1]}.kicad_pcb'), '--src', bus[0], '--dest', bus[1], '--rounds', '1',
                         '--inproc', '--clearance-ceiling', '0.1', '--track-width', '0.1', '--fanout-track-width',
                         '0.1', '--via-size', '0.45', '--via-drill', '0.2'], accept=True, env=env,
                        cwd=os.path.join(ROOT, 'awx'))
        with open(run_utils.evidence(os.path.join(caps, bus[1] + '.ends.pkl'), 'the bus\'s ends capture'), 'rb') as f:
            launch[bus] = sorted(pickle.load(f)['st']['launch'])
    check('4. the first bus\'s capture holds its own nets and the shared nets it owns',
          launch[BUS2] == ['A0', 'A2', 'X2_1', 'X2_2'], launch[BUS2])
    check('4. the second bus\'s capture holds its own nets and the shared nets it owns',
          launch[BUS3] == ['A1', 'CK_N', 'CK_P', 'X3_0', 'X3_1'], launch[BUS3])
    check('4. no net is a lane of both buses', not set(launch[BUS2]) & set(launch[BUS3]),
          sorted(set(launch[BUS2]) & set(launch[BUS3])))

    # 5. lane_view: the lane of A0 laid from the source to the first destination; its pad on the second off its net
    #    (the step's view), that pad's own way out -- a stub and a via -- on the board all the same
    a_s, a_d, a_f = xy('S1', NETS['A0']['S1']), xy('D2', NETS['A0']['D2']), xy('D3', NETS['A0']['D3'])
    v_f = (a_f[0] + 0.4, a_f[1] + 0.4)
    lane = seg(a_s, a_d, 'F.Cu', NUM['A0'])
    stub = seg(a_f, v_f, 'F.Cu', NUM['A0']) + '\n' + via(v_f, NUM['A0'])
    other = seg(xy('S1', NETS['X2_1']['S1']), xy('D2', NETS['X2_1']['D2']), 'F.Cu', NUM['X2_1'])
    far_pad = [p_ for p_ in pcb.footprints['D3'].pads if p_.pad_number == '0']
    pulled = {'D3.0': 'A0'}

    def step_view(name, copper):
        p_ = os.path.join(td, name)
        t_, held_ = rb.unpull(board(copper)[0], far_pad)
        assert len(held_) == 1, held_
        with open(p_, 'w', encoding='utf-8') as f_:
            f_.write(t_)
        return p_

    def pieces(p_, net):
        """(tracks, vias) of `net` on the board at p_"""
        b_ = parsed(p_)
        i_ = next(k_ for k_, n_ in b_.nets.items() if n_.name == net)
        return (sorted((s_.layer, round(s_.start_x, 3), round(s_.start_y, 3), round(s_.end_x, 3), round(s_.end_y, 3))
                       for s_ in b_.segments if s_.net_id == i_),
                sorted((round(v_.x, 3), round(v_.y, 3)) for v_ in b_.vias if v_.net_id == i_))

    if not hasattr(rb, 'lane_view'):
        check('route_bus.lane_view -- the lanes\' connectivity read without the copper that stands on a pull pad alone '
              '-- exists (this code reads the stub pad\'s own way out as a piece of the lane\'s net left open)', False)
    else:
        b1 = step_view('lay.kicad_pcb', '\n'.join((lane, stub, other)))
        v1 = rb.lane_view(b1, pulled, os.path.join(td, 'lay_lanes.kicad_pcb'))
        check('5. (the fixture) the lane and the far pad\'s own way out are two pieces of one net on the step\'s board',
              pieces(b1, 'A0') == ([('F.Cu', round(a_s[0], 3), round(a_s[1], 3), round(a_d[0], 3), round(a_d[1], 3)),
                                    ('F.Cu', round(a_f[0], 3), round(a_f[1], 3), round(v_f[0], 3), round(v_f[1], 3))],
                                   [(round(v_f[0], 3), round(v_f[1], 3))]), pieces(b1, 'A0'))
        check('5. the copper that stands on the pull pad alone is left out of the view: the lane is the net\'s one piece',
              v1 != b1 and pieces(v1, 'A0') == ([('F.Cu', round(a_s[0], 3), round(a_s[1], 3), round(a_d[0], 3),
                                                  round(a_d[1], 3))], []), pieces(v1, 'A0'))
        check('5. ...and nothing else is: another net\'s lane as it was', pieces(v1, 'X2_1') == pieces(b1, 'X2_1'),
              pieces(v1, 'X2_1'))
        check('5. the view carries the board\'s project beside it or none',
              os.path.isfile(v1[:-len('.kicad_pcb')] + '.kicad_pro') == os.path.isfile(b1[:-len('.kicad_pcb')] + '.kicad_pro'))
        b2 = step_view('joined.kicad_pcb', '\n'.join((lane, stub, seg(v_f, a_d, 'F.Cu', NUM['A0']))))
        v2 = rb.lane_view(b2, pulled, os.path.join(td, 'joined_lanes.kicad_pcb'))
        check('5. a piece on the pull pad that is joined to the lane stays: the board is read as it is', v2 == b2, v2)
        check('5. with no pull pad the board is read as it is',
              rb.lane_view(b1, {}, os.path.join(td, 'none.kicad_pcb')) == b1)
        check('5. a pull pad with no copper of its own changes nothing',
              rb.lane_view(step_view('bare.kicad_pcb', lane), pulled, os.path.join(td, 'bare_lanes.kicad_pcb'))
              == os.path.join(td, 'bare.kicad_pcb'))

print(f'\n{NCHK[0] - len(BAD)} of {NCHK[0]} checks passed')
if BAD:
    print(f'FAILED: {len(BAD)}')
    sys.exit(1)
