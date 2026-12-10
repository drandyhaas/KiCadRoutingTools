#!/usr/bin/env python3
"""A bus step's PULL PAD is its lane's own copper to the whole route, and foreign copper to every other lane.

  python3 tests/test_622_pull_pads_own.py

A net with a pad beside its two ends (a pull, a termination, a test point) is laid by the bus step as a lane: the
step reads that pad off its net (route_bus.unpull), so the lane is laid and graded two-ended, and hands the map on as
its PULLED setting ({REF.PAD: the lane's name}), which the lay's grade reads (whole_route.drc_count: the net's copper
on its own pull pad is no violation). The bench every whole-route stage reads (braid.setup) must read it the same way,
or the smooth audit and the lay hold the lane off its own pad as off another net's copper, and a lane whose way to its
berth runs beside its own pull pad is refused there and left open.

On a board of its own -- a source part and a destination part, two lanes between them (LANE and OTHER), and a
two-pad part standing across the lanes' way: the near pad with no net, LANE's pull pad as the bus step leaves it,
across the line both lanes would run; the far one on a third net, clear of it -- with PULLED naming the near pad
LANE's, this pins:

1. the bench as setup reads it: the pull pad on LANE's net (the pad itself, and among LANE's pads where the obstacle
   builders find a net's pads), not among LANE's own two ends (net.pads); without PULLED, as before: no net;
2. the smooth audit (plan_audit.check_static): a LANE line across the pad has no finding against it;
   the same line as OTHER's has one, named the pad;
3. the lay (connect.connect, the router every lane is laid by): LANE straight across the pad's place, its copper on
   the pad; OTHER between the same two points kept the clearance off it;
4. a pair's stops (pairs.pair_waypoints, which the lay routes a pair through): on a second board, a pair between the
   two parts and a two-pad part beside its way, one pad for each leg. With both pads read off the nets and PULLED
   naming them the legs' (a termination the bus step lays the pair past, two-ended), the bench holds each its leg's
   copper and the part is NO stop; the same part with its pads on the legs' own nets is one, as before.
"""
import contextlib
import io
import json
import math
import os
import sys
import tempfile
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)        # (the default rules: the test's distances are drawn from them)
os.environ.pop('PULLED', None)

import braid as bd  # noqa: E402
import connect as cn  # noqa: E402
import plan_audit as pa  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

PAD = '(pad "{n}" smd rect (at {x} {y}) (size 0.5 0.5) (layers "F.Cu"){net})'
BOARD = """(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
  (net 1 "LANE")
  (net 2 "OTHER")
  (net 3 "THIRD")
  (footprint "SRC" (layer "F.Cu") (at 0 0)
    (property "Reference" "S1" (at 0 0) (layer "F.SilkS"))
    {s1}
    {s2})
  (footprint "DST" (layer "F.Cu") (at 10 0)
    (property "Reference" "D1" (at 0 0) (layer "F.SilkS"))
    {d1}
    {d2})
  (footprint "R0402" (layer "F.Cu") (at 5 {ry})
    (property "Reference" "R1" (at 0 0) (layer "F.SilkS"))
    {r1}
    {r2})
  (segment (start 0 0) (end 1 0) (width 0.15) (layer "F.Cu") (net 1))
  (segment (start 10 0) (end 9 0) (width 0.15) (layer "F.Cu") (net 1))
  (segment (start 0 -3) (end 1 -3) (width 0.15) (layer "F.Cu") (net 2))
  (segment (start 10 -3) (end 9 -3) (width 0.15) (layer "F.Cu") (net 2))
  (gr_line (start -5 -10) (end 15 -10) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start 15 -10) (end 15 10) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start 15 10) (end -5 10) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start -5 10) (end -5 -10) (layer "Edge.Cuts") (width 0.1))
)
"""
PAIR_BOARD = """(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
  (net 1 "LANE_P")
  (net 2 "LANE_N")
  (footprint "SRC" (layer "F.Cu") (at 0 0)
    (property "Reference" "S1" (at 0 0) (layer "F.SilkS"))
    {s1}
    {s2})
  (footprint "DST" (layer "F.Cu") (at 10 0)
    (property "Reference" "D1" (at 0 0) (layer "F.SilkS"))
    {s1}
    {s2})
  (footprint "R0402" (layer "F.Cu") (at 5 3)
    (property "Reference" "T1" (at 0 0) (layer "F.SilkS"))
    {t1}
    {t2})
  (segment (start 0 -0.5) (end 1 -0.5) (width 0.15) (layer "F.Cu") (net 1))
  (segment (start 10 -0.5) (end 9 -0.5) (width 0.15) (layer "F.Cu") (net 1))
  (segment (start 0 0.5) (end 1 0.5) (width 0.15) (layer "F.Cu") (net 2))
  (segment (start 10 0.5) (end 9 0.5) (width 0.15) (layer "F.Cu") (net 2))
  (gr_line (start -5 -10) (end 15 -10) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start 15 -10) (end 15 10) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start 15 10) (end -5 10) (layer "Edge.Cuts") (width 0.1))
  (gr_line (start -5 10) (end -5 -10) (layer "Edge.Cuts") (width 0.1))
)
"""


def pair_board_text(on_nets):
    """the pair's board: the part's pads on the legs' own nets (`on_nets`), else on none (read off them)"""
    net = lambda i, n: f' (net {i} "{n}")'                                           # noqa: E731
    return PAIR_BOARD.format(
        s1=PAD.format(n=1, x=0, y=-0.5, net=net(1, 'LANE_P')), s2=PAD.format(n=2, x=0, y=0.5, net=net(2, 'LANE_N')),
        t1=PAD.format(n=1, x=-0.5, y=0, net=net(1, 'LANE_P') if on_nets else ''),
        t2=PAD.format(n=2, x=0.5, y=0, net=net(2, 'LANE_N') if on_nets else ''))


def pair_stops(td, on_nets, pulled):
    """the part's pads as the pair's stops on the bench setup reads: [(pad_p, pad_n) as REF.PAD], and the legs' ids
    each pad is read on"""
    path = os.path.join(td, f'pair_{int(on_nets)}.kicad_pcb')
    open(path, 'w').write(pair_board_text(on_nets))
    json.dump({'ends': {'LANE_P': [[1.0, -0.5], [9.0, -0.5]], 'LANE_N': [[1.0, 0.5], [9.0, 0.5]]},
               'tooth_layer': {'LANE_P': 'F.Cu', 'LANE_N': 'F.Cu'}, 'dest_layer': {'LANE_P': 'F.Cu', 'LANE_N': 'F.Cu'},
               'tooth_dir': {'LANE_P': [1.0, 0.0], 'LANE_N': [1.0, 0.0]},
               'stub_dir': {'LANE_P': [-1.0, 0.0], 'LANE_N': [-1.0, 0.0]}},
              open(path[:-len('.kicad_pcb')] + '.plan.json', 'w'))
    if pulled is None:
        os.environ.pop('PULLED', None)
    else:
        os.environ['PULLED'] = json.dumps(pulled)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            ctx, _g = bd.setup(path, ['LANE_P', 'LANE_N'], 'D1', lambda *a: None)
    finally:
        os.environ.pop('PULLED', None)
    from pairs import pair_waypoints
    pid, nid = ctx.byname['LANE_P'][0], ctx.byname['LANE_N'][0]
    ways = pair_waypoints(ctx.pcb, pid, nid, 'S1', 'D1')
    read_on = {f'T1.{q.pad_number}': q.net_id for q in ctx.pcb.footprints['T1'].pads}
    return ([tuple(f'{q.component_ref}.{q.pad_number}' for q in w) for w in ways],
            read_on, (pid, nid))


RY = 0.2           # the pull pad's centre: its copper across the lanes' line (y = 0), its other pad a millimetre below


def board_text():
    net = lambda i, n: f' (net {i} "{n}")'                                           # noqa: E731
    return BOARD.format(
        s1=PAD.format(n=1, x=0, y=0, net=net(1, 'LANE')), s2=PAD.format(n=2, x=0, y=-3, net=net(2, 'OTHER')),
        d1=PAD.format(n=1, x=0, y=0, net=net(1, 'LANE')), d2=PAD.format(n=2, x=0, y=-3, net=net(2, 'OTHER')),
        ry=RY, r1=PAD.format(n=1, x=0, y=1.0, net=net(3, 'THIRD')), r2=PAD.format(n=2, x=0, y=0, net=''))


def plan_sidecar(path):
    """the fanout's plan beside the bench: each lane's tooth and berth (its escape's ends), their layers and ways"""
    json.dump({'ends': {'LANE': [[1.0, 0.0], [9.0, 0.0]], 'OTHER': [[1.0, -3.0], [9.0, -3.0]]},
               'tooth_layer': {'LANE': 'F.Cu', 'OTHER': 'F.Cu'}, 'dest_layer': {'LANE': 'F.Cu', 'OTHER': 'F.Cu'},
               'tooth_dir': {'LANE': [1.0, 0.0], 'OTHER': [1.0, 0.0]},
               'stub_dir': {'LANE': [-1.0, 0.0], 'OTHER': [-1.0, 0.0]}},
              open(path[:-len('.kicad_pcb')] + '.plan.json', 'w'))


def read_bench(path, pulled):
    """the bench as every whole-route stage reads it (braid.setup), under PULLED (None: unset)"""
    if pulled is None:
        os.environ.pop('PULLED', None)
    else:
        os.environ['PULLED'] = json.dumps(pulled)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            ctx, _g = bd.setup(path, ['LANE', 'OTHER'], 'D1', lambda *a: None)
    finally:
        os.environ.pop('PULLED', None)
    return ctx


def pull_pad(pcb):
    return next(q for q in pcb.footprints['R1'].pads if str(q.pad_number) == '2')


def audit_rows(ctx, lane):
    """the audit's static findings for `lane` on a line along y = 0 from x = 1 to x = 9 (past the pull pad)"""
    cfg = NS(track_width=0.15, clearance=0.1, grid_step=0.025, layers=['F.Cu', 'B.Cu'])
    actx = NS(cfg=cfg, pcb=ctx.pcb, pairs={}, base_segments=[], base_vias=[], byname=ctx.byname,
              net_key=ctx.net_key)
    cor = NS(members=[lane], virtual_of=lambda names: [((1.0, 0.0), (9.0, 0.0), 'F.Cu')])
    with contextlib.redirect_stdout(io.StringIO()):
        return pa.check_static(actx, [cor])


def lay(ctx, lane, a, b):
    """the lane laid by the router from a to b on F.Cu: its segments, or None"""
    cfg = cn.make_config(ctx.pcb, 0.15, 0.1, 0.45, 0.3, grid_step=0.05)
    with contextlib.redirect_stdout(io.StringIO()):
        got = cn.connect(ctx.pcb, ctx.byname[lane][0], a, 'F.Cu', b, 'F.Cu', cfg, margin=2.0)
    return None if got is None else got[0]


def gap_to_pad(segs, pd):
    """the copper gap from a lane's segments (their edges) to the pad's copper; negative: on it"""
    from pairs import seg_pad_distance
    return min(seg_pad_distance((s.start_x, s.start_y), (s.end_x, s.end_y), pd) - s.width / 2 for s in segs)


def main():
    fails = []
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'bench.kicad_pcb')
        open(path, 'w').write(board_text())
        plan_sidecar(path)
        raw = parse_kicad_pcb(path)
        if pull_pad(raw).net_id != 0 or len(raw.nets[1].pads) != 2:
            print('BROKEN TEST: the board should carry the pull pad with no net and LANE two-ended')
            return 2
        ctx0 = read_bench(path, None)
        ctx = read_bench(path, {'R1.2': 'LANE'})
        lane_id, other_id = ctx.byname['LANE'][0], ctx.byname['OTHER'][0]
        # 1
        pd0, pd = pull_pad(ctx0.pcb), pull_pad(ctx.pcb)
        if pd0.net_id != 0:
            fails.append(f'without PULLED: the pull pad read on net {pd0.net_id}, want none, as the board has it')
        if pd.net_id != lane_id:
            fails.append(f'the bench under PULLED reads the pull pad on net {pd.net_id}, want LANE\'s ({lane_id}): '
                         f'its lane\'s own copper')
        if not any(q is pd for q in ctx.pcb.pads_by_net.get(lane_id, ())) \
                or any(q is pd for q in ctx.pcb.pads_by_net.get(0, ())):
            fails.append('the pull pad is not among LANE\'s pads where the obstacle builders find a net\'s pads '
                         '(pads_by_net), or is still among the pads of no net')
        if len(ctx.pcb.nets[lane_id].pads) != 2:
            fails.append(f'LANE carries {len(ctx.pcb.nets[lane_id].pads)} pads of its own (net.pads), want its two '
                         f'ends: the pull pad is no end of the lane')
        # 2
        own_rows = [r for r in audit_rows(ctx, 'LANE') if 'R1.2' in r[3]]
        other_rows = [r for r in audit_rows(ctx, 'OTHER') if 'R1.2' in r[3]]
        if own_rows:
            fails.append(f'the audit holds LANE off its own pull pad: {own_rows}')
        if not other_rows:
            fails.append('the audit finds OTHER\'s line past the pull pad clean: the pad is foreign copper to it')
        base_rows = [r for r in audit_rows(ctx0, 'LANE') if 'R1.2' in r[3]]
        if not base_rows:
            fails.append('BROKEN TEST: without PULLED the audit should find LANE\'s line short of the pad')
        # 3
        segs = lay(ctx, 'LANE', (1.0, 0.0), (9.0, 0.0))
        if segs is None:
            fails.append('the router refused LANE\'s straight way past its own pull pad')
        elif gap_to_pad(segs, pd) >= 0.0:
            fails.append(f'the router held LANE {gap_to_pad(segs, pd):.3f} mm off its own pull pad, want it run '
                         f'straight across it, from tooth to berth')
        segs_o = lay(ctx, 'OTHER', (2.0, 0.0), (8.0, 0.0))
        if segs_o is None:
            fails.append('the router refused OTHER round the pull pad')
        elif gap_to_pad(segs_o, pd) < 0.1 - 1e-6:
            fails.append(f'the router laid OTHER {gap_to_pad(segs_o, pd):.3f} mm off the pull pad, inside the '
                         f'clearance: the pad is foreign copper to it')
        # 4
        ways, read_on, (pid, nid) = pair_stops(td, False, {'T1.1': 'LANE_P', 'T1.2': 'LANE_N'})
        if read_on != {'T1.1': pid, 'T1.2': nid}:
            fails.append(f'the bench under PULLED reads the pair\'s pull pads on nets {read_on}, want each its '
                         f'leg\'s ({pid}, {nid})')
        if ways:
            fails.append(f'the pair\'s pull pads, each its leg\'s copper on the bench, read as a stop the lay routes '
                         f'the pair through: {ways}; the bus step lays the pair past them, two-ended')
        ways_own, _r, _ids = pair_stops(td, True, None)
        if ways_own != [('T1.1', 'T1.2')]:
            fails.append(f'the part with its pads on the legs\' own nets is no stop of the pair: {ways_own}, want '
                         f'[(T1.1, T1.2)]')
    for f in fails:
        print(f'  FAIL: {f}')
    if fails:
        return 1
    print('PASS: a pull pad PULLED names is its lane\'s own copper on the bench every stage reads -- the audit and '
          'the lay let the lane run onto it -- and foreign to every other lane; no end of its lane, and no stop of '
          'a pair')
    return 0


if __name__ == '__main__':
    sys.exit(main())
