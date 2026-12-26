#!/usr/bin/env python3
"""A row part's ring cut chosen by ROOM first, crossings second (awx/whole_frame.py: build's cut with no ends-model
cut, room_cut, ring_over, ring_room, Group.cut_order; the count itself: tests/test_622_round_room.py).

  python3 tests/test_622_row_cut_room.py

A bus to a row part has no cut from its ends (a row part's lattice hands none): the frame takes the group's
own. Taken on crossings alone, the cut can send the lanes round the side where the part stands against the board's
edge, along a strip with no room for them, where the other way round has room. On a board of its own -- a source of
eight pins in a column, a QFN 8 mm east of it with the board's edge 0.5 mm past its east pads, four routing layers,
eight lanes from the source's pins to the QFN's south pins, the source's pins in the reverse of the berths' order
along that face -- this pins:

1. the fixture: the frame reads the QFN as a group of one, its cuts off the front are the gaps between the south
   berths and the one round its north, and on crossings alone (Group.cut_order's first) most lanes go round the north
   and down the strip along the edge;
2. ring_over: that cut's rings overfill the strip (lanes over, in lane pitches, past its room on all four layers), and
   the cut that takes every lane round the south fits; a strip that holds them is not called over;
3. build takes the cut that fits (room first): every lane round the south, the frame's cut_room saying no lane over;
4. ...the fewest crossings among the cuts that fit: with the board's edge far off every cut fits, and build takes the
   crossings' own;
5. a cut the ends hand the frame (the sidecar's point) is taken as it is, room or not;
6. ONE PLAN, ONE FRAME: the room is read off where the via ends stand, and a plan's via ends are then moved onto its
   layers (the relayer), so the solve says its frame's cut (the plan's 'dcut'), the bench relayed from the plan
   carries it in its sidecar with the plan's lanes (whole_route.keep_frame_cut), and build takes it for those lanes
   with nothing measured -- and measures as ever for other lanes, or with none carried.
"""
import contextlib
import io
import json
import os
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
os.environ.pop('AWX_RULES', None)
os.environ.update(ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', DEST='U3')
for k_ in ('BENCH', 'NETS', 'FEEDBACK', 'INCREMENTAL', 'STAGE_CACHE', 'TAUT_MEMO', 'GROUP_ENDS', 'ENDS_CAPTURE',
           'FANOUT_NETS', 'ENDS_BLOCKED', 'JOINT_FOREIGN'):
    os.environ.pop(k_, None)

try:
    import rules as _rules  # noqa: E402
    _rules.install(_rules.Rules(clearance=0.1, track=0.1, via_size=0.45, via_drill=0.2, fan_track=0.1,
                                hole_to_hole=0.2, edge_clearance=0.2, source='test'))
    import braid as bd  # noqa: E402
    import whole_ctx  # noqa: E402
    import whole_frame as wf  # noqa: E402
    import awx_settings  # noqa: E402
    from kicad_parser import parse_kicad_pcb  # noqa: E402
    from kicad_writer import add_tracks_and_vias_to_pcb  # noqa: E402
except ImportError as exc:
    print('SKIP: %s' % exc)
    sys.exit(77)

BAD = []
N = [0]


def check(what, got, want=True):
    N[0] += 1
    if got != want:
        BAD.append(what)
    print(('ok   ' if got == want else 'FAIL ') + what + ('' if got == want else f': {got!r}, wanted {want!r}'))


K = 8                                   # lanes
SRC_X, SRC_Y0, SRC_P = 0.0, 0.0, 0.8    # the source's pins: a column at x 0, every 0.8 mm
QX, QY = 9.0, 2.8                       # the QFN's centre
TIGHT = QX + 2.45 + 0.45 + 0.5          # the board's edge half a millimetre past the QFN's east pads: one lane's room a layer
ORDER = [K - 1] + list(range(K - 1))   # lane k leaves the source's pin ORDER[k]: the westmost berth's lane last


def board(edge_x):
    """the board: the source's column, the QFN-32 (0.5 mm, eight pins a side, an exposed pad), the board's east edge
    at `edge_x`"""
    nets = ['(net 0 "")']
    nid = {}

    def net(nm):
        if nm not in nid:
            nid[nm] = len(nets)
            nets.append(f'(net {len(nets)} "{nm}")')
        return f'(net {nid[nm]} "{nm}")'
    lanes = [f'L{k}' for k in range(K)]
    src = []
    for k, nm in enumerate(lanes):
        y = SRC_Y0 + SRC_P * ORDER[k]
        src.append(f'    (pad "{k + 1}" smd rect (at 0 {y:.3f}) (size 0.6 0.4) (layers "F.Cu" "F.Mask") {net(nm)})')
    q, n = [], 1
    for i in range(8):
        a = -1.75 + 0.5 * i
        for (x, y, sx, sy, side) in ((-2.45, a, 0.9, 0.28, 'W'), (a, 2.45, 0.28, 0.9, 'S'), (2.45, -a, 0.9, 0.28, 'E'),
                                     (-a, -2.45, 0.28, 0.9, 'N')):
            nm = lanes[i] if side == 'S' else f'Q{n}'
            q.append(f'    (pad "{n}" smd rect (at {x:.3f} {y:.3f}) (size {sx} {sy}) (layers "F.Cu" "F.Mask") {net(nm)})')
            n += 1
    q.append(f'    (pad "{n}" smd rect (at 0 0) (size 3.3 3.3) (layers "F.Cu" "F.Mask") {net("GND")})')
    fps = (f'  (footprint "SRC" (layer "F.Cu") (at {SRC_X} 0)\n    (property "Reference" "U1" (at 0 0) (layer "F.SilkS"))\n'
           + '\n'.join(src) + '\n  )\n'
           + f'  (footprint "QFN" (layer "F.Cu") (at {QX} {QY})\n    (property "Reference" "U3" (at 0 0) (layer "F.SilkS"))\n'
           + '\n'.join(q) + '\n  )')
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  {chr(10).join('  ' + n_ for n_ in nets)}
{fps}
  (gr_rect (start -3 -4) (end {edge_x:.3f} 10) (layer "Edge.Cuts") (width 0.1))
)
""", lanes


def bench(edge_x, cut=None, frame_cut=None):
    """the frame's bench on the board with its east edge at `edge_x`: each lane's tooth 0.4 mm east of its source pin,
    its berth 0.35 mm south of its QFN pin's outer end, both stubs on F.Cu (a cut the ends hand the frame:
    `cut`, its point; the cut of the plan the bench was relayed from: `frame_cut`, the sidecar's)"""
    text, lanes = board(edge_x)
    td = tempfile.mkdtemp()
    path = os.path.join(td, 'b.kicad_pcb')
    open(path, 'w').write(text)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    ends, tracks = {}, []
    for k, nm in enumerate(lanes):
        nid = next(i for i, n_ in pcb.nets.items() if n_.name == nm)
        sp = next(p for p in pcb.footprints['U1'].pads if p.net_id == nid)
        dp = next(p for p in pcb.footprints['U3'].pads if p.net_id == nid)
        t, b = (sp.global_x + 0.4, sp.global_y), (dp.global_x, dp.global_y + 0.45 + 0.35)
        ends[nm] = [list(t), list(b)]
        tracks += [{'start': (sp.global_x, sp.global_y), 'end': t, 'width': 0.1, 'layer': 'F.Cu', 'net_id': nid},
                   {'start': (dp.global_x, dp.global_y), 'end': b, 'width': 0.1, 'layer': 'F.Cu', 'net_id': nid}]
    plan = {'ends': ends, 'nets': lanes, 'chi': 1, 'tooth_layer': {nm: 'F.Cu' for nm in lanes},
            'dest_layer': {nm: 'F.Cu' for nm in lanes}, 'tooth_dir': {nm: [1, 0] for nm in lanes},
            'stub_dir': {nm: [0, 1] for nm in lanes}}
    if cut is not None:
        plan['dest_cut'] = ['P', float(cut[0]), float(cut[1])]
    if frame_cut is not None:
        plan['frame_cut'] = frame_cut
    laid = os.path.join(td, 'fo.kicad_pcb')
    json.dump(plan, open(os.path.join(td, 'fo.plan.json'), 'w'))
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        add_tracks_and_vias_to_pcb(path, laid, tracks, [], [], net_id_to_name={i: n_.name for i, n_ in pcb.nets.items()})
        with awx_settings.given({**awx_settings.environ(), 'BENCH': laid, 'NETS': ','.join(lanes), 'DEST': 'U3'}):
            return whole_ctx.plan()[0]


def frame(ctx, **kw):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return wf.build(ctx, 'U3', **kw)


def main():
    import collections
    S = lambda F_: collections.Counter(F_.cls.values()).get('S', 0)       # noqa: E731  (lanes round the south)
    tight = bench(TIGHT)
    F = frame(tight)
    G = F.group
    check('1. the QFN is a group of one', G is not None)
    if G is None:
        return 1
    # (the cut on crossings alone: Group.score, the crossings' arithmetic every tree has)
    lanes = sorted(F.M, key=lambda n: (wf.perim_s(F.tooth[n], F.SB, None), F.M.index(n)))
    x0, s0 = G.score({n: [F.way[n]] for n in F.M}, {n: i for i, n in enumerate(lanes)}, {n: 0 for n in F.M})
    print('   room first: classes', dict(collections.Counter(F.cls.values())), 'cut_room', getattr(F, 'cut_room', None))
    check('3. build takes the cut that fits: every lane round the south', S(F), K)
    rule = hasattr(wf, 'ring_over') and hasattr(wf, 'room_cut')
    check('the rule is in whole_frame (room_cut, ring_over)', rule)
    if rule:
        F0 = frame(tight, _cut=s0)
        c0 = collections.Counter(F0.cls.values())
        print(f'   crossings-first cut: {x0} crossings, classes {dict(c0)}, lanes over {wf.ring_over(tight, F0)}')
        check('1. on crossings alone most lanes go round the north', c0.get('N', 0) > K // 2)
        check('2. ring_over: that cut overfills the strip by two lanes or more', wf.ring_over(tight, F0) >= 2)
        order = G.cut_order({n: [F.way[n]] for n in F.M}, {n: (wf.perim_s(F.tooth[n], F.SB, None), F.M.index(n))
                                                          for n in F.M}, {n: 0 for n in F.M})
        check('1. cut_order\'s first is the crossings\' cut', (order[0][0], round(order[0][2], 6)), (x0, round(s0, 6)))
        south = [s_ for _x, _i, s_ in order if S(frame(tight, _cut=s_)) == K]
        check('2. one cut takes every lane round the south', len(south), 1)
        if south:
            check('2. ...and its rings fit', wf.ring_over(tight, frame(tight, _cut=south[0])), 0)
        check('3. ...its cut_room: no lane over', (getattr(F, 'cut_room', None) or (None,))[0], 0)
        wide = bench(TIGHT + 0.35)
        check('2. ...and the same strip 0.35 mm wider, two lanes\' room a layer for its seven, is not over',
              wf.ring_over(wide, frame(wide, _cut=s0)), 0)
    roomy = bench(QX + 12.0)
    Fr = frame(roomy)
    lr = sorted(Fr.M, key=lambda n: (wf.perim_s(Fr.tooth[n], Fr.SB, None), Fr.M.index(n)))
    xr, sr = Fr.group.score({n: [Fr.way[n]] for n in Fr.M}, {n: i for i, n in enumerate(lr)}, {n: 0 for n in Fr.M})
    check('4. the edge far off: the crossings\' own cut', round(Fr.dcut, 6), round(sr, 6))
    if rule:
        check('4. ...measured once, no lane over', getattr(Fr, 'cut_room', None), (0, xr, 1))
    Fp = frame(bench(TIGHT, cut=G.pt(s0)))
    check('5. the ends\' cut is taken as it is: most lanes round the north', S(Fp) < K // 2)
    check('5. ...and nothing measured', getattr(Fp, 'cut_room', None), None)
    # 6. one plan, one frame
    import json
    import whole_route as wr
    import whole_solve as ws
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        J = ws.solve(roomy, 'U3')
    check('6. the solve has a plan on the roomy board', J is not None)
    if J is not None:
        check('6. the plan says its frame\'s cut', J.get('dcut'), float(Fr.dcut))
    Fk = frame(bench(TIGHT, frame_cut={'lanes': sorted(F.M), 's': s0}))
    check('6. the carried cut is taken for its lanes: most lanes round the north', S(Fk) < K // 2)
    check('6. ...the cut itself, nothing measured', (Fk.dcut, getattr(Fk, 'cut_room', None)), (s0, None))
    Fo = frame(bench(TIGHT, frame_cut={'lanes': sorted(F.M)[:-1], 's': s0}))
    check('6. a cut carried for other lanes is not this frame\'s: measured, every lane round the south',
          (S(Fo), (getattr(Fo, 'cut_room', None) or (None,))[0]), (K, 0))
    td = tempfile.mkdtemp()
    a, b = os.path.join(td, 'a.kicad_pcb'), os.path.join(td, 'b.kicad_pcb')
    for f_ in (a, b):
        json.dump({'ends': {}, 'chi': 1}, open(os.path.splitext(f_)[0] + '.plan.json', 'w'))
    side = lambda f_: json.load(open(os.path.splitext(f_)[0] + '.plan.json')).get('frame_cut')    # noqa: E731
    wr.keep_frame_cut(b, a, {'dcut': s0, 'launch': list(reversed(sorted(F.M)))})
    check('6. keep_frame_cut: the relayed bench\'s sidecar carries the cut and the plan\'s lanes', side(b),
          {'lanes': sorted(F.M), 's': s0})
    check('6. ...the bench it was relayed from does not', side(a), None)
    wr.keep_frame_cut(a, a, {'dcut': s0, 'launch': sorted(F.M)})
    check('6. ...nor a bench no end moved on (the fanout\'s own)', side(a), None)
    json.dump({'ends': {}, 'chi': 1}, open(os.path.splitext(b)[0] + '.plan.json', 'w'))
    wr.keep_frame_cut(b, a, {'launch': sorted(F.M)})
    check('6. ...nor one relayed from a plan with no group cut', side(b), None)
    print(f'{N[0] - len(BAD)}/{N[0]} checks')
    if BAD:
        print('FAIL:', '; '.join(BAD))
        return 1
    print('PASS: a row part\'s ring cut by room first -- the crossings\' cut overfilling the strip along the board\'s '
          'edge loses to the one with room, the crossings\' own where every cut fits, the ends\' cut as handed, '
          'and a relayed bench framed at its plan\'s cut')
    return 0


if __name__ == '__main__':
    sys.exit(main())
