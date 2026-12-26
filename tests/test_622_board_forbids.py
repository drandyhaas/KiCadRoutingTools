#!/usr/bin/env python3
"""What the BOARD forbids, known to every stage between a bus's ends and its lay (awx/board_rules.py): the holes routed in
the board, and a pad's own clearance.

  python3 tests/test_622_board_forbids.py

The group's ends and the router's map hold a lane off a slot by the board's edge clearance and off a fiducial by the
clearance the fiducial itself asks. The frame, the solve, the geometry, the polish and the audit between them read neither:
a lane was planned through a slot beside its part round after round, every audit clean, and the lay found no way for it.
On a made board -- two lanes straight from one part to another, a slot across the line of one and a fiducial beside the
other -- this pins:

1. board_rules: the slot, and how far copper keeps off it (the board's edge clearance; the run's where that is more); how
   much more than the clearance a pad keeps a lane off (its own, a bare hole's wall), nothing for one that asks less;
2. the shared list of areas (plan_audit.keepout_areas): the slot on it, after the board's rule areas, on every layer, by
   the edge's clearance -- turned over with the board;
3. the plan of a bus (whole_solve, whole_geo) goes round both, and no layer is asked to change for the slot;
4. the audit names a lane, and a via, that does not; the polish moves a lane a little too near off them;
5. the board's OWN EDGE holds a via as a slot does (a lane's window alone kept its middle in, and a via is wider): the audit names one too near it, and
   the polish moves it in;
6. a lane planned over another net's track is moved off it on the side it lies on, not over its middle;
7. a via planned beside an area that keeps vias alone off is moved off it."""
import contextlib
import io
import json
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
from kicad_parser import parse_kicad_pcb  # noqa: E402

CLR, TRK, EDGE, OWN = 0.1, 0.1, 0.3, 0.3
RULES = (f'clearance={CLR} track={TRK} via_size=0.45 via_drill=0.2 grid=0.025 hole_to_hole=0.25 edge_clearance={EDGE} '
         f'fan_track=0.1 lane_pitch=0.3 exit_pitch=0.32 track_floor=0.0 via_floor=0.0 drill_floor=0.0 ring_floor=0.0')
LANES = {'A': 0.0, 'B': 3.0}                        # each lane's line, y; the slot across A's, the fiducial beside B's
SLOT = [(9.6, -0.6), (10.4, -0.6), (10.4, 0.5), (9.6, 0.5)]
FID, FR = (10.0, 3.62), 0.35                        # its edge 0.27 from B's line: 0.05 + 0.1 would do, 0.05 + 0.3 is asked
BAR = 1.5                                           # (6, 7) a track of no net across A's way, 0.4 wide, its middle here
fails = []


def check(what, got, want=True):
    print(f'{"ok  " if got == want else "FAIL"} {what}' + ('' if got == want else f': {got}, wanted {want}'))
    if got != want:
        fails.append(what)


def board(path, area=False, bar=False):
    pads = lambda side: ''.join(f'    (pad "{i}" smd rect (at 0 {y}) (size 0.4 0.4) (layers "F.Cu") (net {i} "{n}"))\n'      # noqa: E731
                                for i, (n, y) in enumerate(LANES.items(), 1))
    part = lambda ref, x: (f'  (footprint "P" (layer "F.Cu") (at {x} 0)\n    (property "Reference" "{ref}" (at 0 0) '        # noqa: E731
                           f'(layer "F.SilkS"))\n{pads(ref)}  )\n')
    line = lambda a, b: f'  (gr_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (layer "Edge.Cuts") (width 0.05))\n'         # noqa: E731
    ring = lambda ps: ''.join(line(a, b) for a, b in zip(ps, ps[1:] + ps[:1]))      # noqa: E731
    fid = (f'  (footprint "F" (layer "F.Cu") (at {FID[0]} {FID[1]})\n    (property "Reference" "FID1" (at 0 0) (layer "F.SilkS"))\n'
           f'    (pad "1" smd circle (at 0 0) (size {2 * FR} {2 * FR}) (layers "F.Cu") (clearance {OWN})))\n')
    ko = ('  (zone (net 0) (net_name "") (layers "F.Cu") (hatch edge 0.5) (keepout (tracks not_allowed) (vias not_allowed) '
          '(pads allowed) (copperpour allowed) (footprints allowed))\n    (polygon (pts (xy 2 -6) (xy 4 -6) (xy 4 -5) (xy 2 -5))))\n')
    segs = ''.join(f'  (segment (start {x0} {y}) (end {x1} {y}) (width 0.1) (layer "F.Cu") (net {i}))\n'
                   for i, y in enumerate(LANES.values(), 1) for x0, x1 in ((0, 1), (20, 19)))
    if bar:
        segs += f'  (segment (start 5 {BAR}) (end 7 {BAR}) (width 0.4) (layer "F.Cu") (net 0))\n'
        ko = ko.replace('tracks not_allowed', 'tracks allowed').replace('xy 2 -6) (xy 4 -6) (xy 4 -5) (xy 2 -5', 'xy 12 -3) (xy 14 -3) (xy 14 -2) (xy 12 -2')
    with open(path, 'w') as f:
        f.write('(kicad_pcb (version 20240108) (generator "test")\n  (general (thickness 1.6))\n'
                '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n  (net 0 "")\n'
                + ''.join(f'  (net {i} "{n}")\n' for i, n in enumerate(LANES, 1)) + part('S1', 0) + part('D1', 20) + fid + segs
                + (ko if area or bar else '') + ring([(-5, -8), (25, -8), (25, 11), (-5, 11)]) + ring(SLOT) + ')\n')
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def dist(pieces, box):
    """the least distance of a lane's drawn pieces to a box (0 inside)"""
    out = math.inf
    for x0, y0, x1, y1, _L in pieces:
        k = max(1, int(math.hypot(x1 - x0, y1 - y0) / 0.01))
        for i in range(k + 1):
            x, y = x0 + (x1 - x0) * i / k, y0 + (y1 - y0) * i / k
            out = min(out, math.hypot(max(box[0] - x, 0, x - box[2]), max(box[1] - y, 0, y - box[3])))
    return out


def main():
    import board_rules
    import plan_audit
    import rules
    with tempfile.TemporaryDirectory() as td:
        path = os.path.join(td, 'bench.kicad_pcb')
        pcb = board(path, area=True)
        rules.install(rules.Rules(clearance=CLR, track=TRK, via_size=0.45, via_drill=0.2, edge_clearance=EDGE))
        fid = pcb.footprints['FID1'].pads[0]
        plain = pcb.footprints['S1'].pads[0]
        # 1
        if hasattr(board_rules, 'pad_off'):
            check('1. the hole routed in the board, once', len(board_rules.cutouts(pcb)), 1)
            check('1. copper keeps the edge\'s clearance off it', board_rules.edge_clear(pcb), EDGE)
            check('1. a fiducial that asks 0.3 keeps a lane 0.2 more than the clearance off',
                  round(board_rules.pad_off(pcb, fid, CLR), 6), round(OWN - CLR, 6))
            check('1. a pad that asks nothing, and one that asks less than the run\'s clearance, none',
                  (board_rules.pad_off(pcb, plain, CLR), board_rules.pad_off(pcb, fid, 0.35)), (0.0, 0.0))
        else:
            check('1. board_rules knows a pad\'s own clearance and the holes routed in the board', False)
        # 2
        areas, own = plan_audit.keepout_areas(pcb, ['F.Cu', 'B.Cu']), plan_audit.keepout_clearances(pcb, ['F.Cu', 'B.Cu'])
        check('2. the areas: the rule area, then the slot on every layer by the edge\'s clearance',
              [(tuple(round(v, 2) for v in a[3]), len(a[2]), c) for a, c in zip(areas, own)],
              [((2.0, -6.0, 4.0, -5.0), 1, None), ((9.6, -0.6, 10.4, 0.5), 2, EDGE)])
        from bga_fanout.flip_frame import mirror_axis, to_front_frame
        cy = mirror_axis(pcb)
        with contextlib.redirect_stdout(io.StringIO()):
            over = to_front_frame(pcb, 'D1')[0]
        got = [tuple(round(v, 2) for v in a[3]) for a in plan_audit.keepout_areas(over, ['F.Cu', 'B.Cu'])][-1:]
        check('2. ...turned over with the board', got, [(9.6, round(2 * cy - 0.5, 2), 10.4, round(2 * cy + 0.6, 2))])

        # 3, 4: the stages themselves
        board(path)
        ends = {n: [[1.0, y], [19.0, y]] for n, y in LANES.items()}
        with open(path[:-len('.kicad_pcb')] + '.plan.json', 'w') as f:
            json.dump({'ends': ends, 'tooth_layer': dict.fromkeys(LANES, 'F.Cu'), 'dest_layer': dict.fromkeys(LANES, 'F.Cu'),
                       'tooth_dir': dict.fromkeys(LANES, [1, 0]), 'stub_dir': dict.fromkeys(LANES, [-1, 0])}, f)
        env = dict(os.environ, BENCH=path, NETS=','.join(LANES), DEST='D1', AWX_RULES=RULES, STAGE_CACHE='0')
        env.pop('ROUTE_LAYERS', None)

        def stage(*argv):
            p = subprocess.run([sys.executable, *argv], cwd=os.path.join(ROOT, 'awx'), env=env, capture_output=True, text=True)
            if p.returncode != 0:
                raise SystemExit(f'BROKEN TEST: {argv[0]} ended {p.returncode}: {(p.stderr or p.stdout)[-900:]}')
            return p.stdout
        sj, gj, pj = (os.path.join(td, f) for f in ('s.json', 'g.json', 'p.json'))
        stage('whole_solve.py', sj)
        stage('whole_geo.py', sj, gj)
        geo = json.load(open(gj))
        slot = (9.6, -0.6, 10.4, 0.5)
        a, b = (geo['lanes'][n]['pieces'] for n in LANES)
        check('3. the plan passes the slot by the edge\'s clearance and half a track', dist(a, slot) >= EDGE + TRK / 2 - 0.013)
        check('3. ...the fiducial by the clearance it asks', round(dist(b, (*FID, *FID)) - FR, 3) >= OWN + TRK / 2 - 0.013)
        check('3. ...and changes no layer for either', len(geo['vias']), 0)
        lines = lambda plan, what: [ln for ln in stage('whole_audit.py', plan, what).splitlines()      # noqa: E731
                                    if ln.startswith(('STATIC A', 'STATIC B', 'DIVE A', 'DIVE B'))]
        check('4. the audit passes that plan', lines(gj, 'static'), [])

        def given(pts_a, pts_b, vias=()):
            """a plan of the lanes through these points on F.Cu, `vias` [(lane, x, y)] in it"""
            pl = {n: [[*p, *q, 'F.Cu'] for p, q in zip(ps, ps[1:])] for n, ps in (('A', pts_a), ('B', pts_b))}
            out = os.path.join(td, 'given.json')
            with open(out, 'w') as f:
                json.dump({'lanes': {n: {'xy': ps, 'pieces': pl[n]} for n, ps in (('A', pts_a), ('B', pts_b))},
                           'vias': [list(v) for v in vias], 'changes': {}, 'islands': {}, 'island_boxes': {}, 'flips': [],
                           'rules': {'grid': 0.025, 'track': TRK, 'clear': CLR, 'lane_min': 0.225}}, f)
            return out
        straight = given([[1.0, 0.0], [19.0, 0.0]], [[1.0, 3.0], [19.0, 3.0]])
        found = lines(straight, 'static')
        check('4. the audit names a lane through the slot and one too near the fiducial',
              (any(x.startswith('STATIC A') and 'keepout K0' in x for x in found),
               any(x.startswith('STATIC B') and 'FID1' in x for x in found)), (True, True))
        near = given([[1.0, 0.0], [7.0, 0.0], [9.0, 0.8], [11.0, 0.8], [13.0, 0.0], [19.0, 0.0]], [[1.0, 3.0], [19.0, 3.0]])
        before = lines(near, 'static')
        # (a via of A's 0.45 mm before the slot: the clearance and its half size are 0.325, the edge's and that 0.525)
        dive = given([[1.0, 0.0], [9.15, 0.0], [9.15, 1.5], [19.0, 0.0]], [[1.0, 3.0], [19.0, 3.0]], [('A', 9.15, 0.0)])
        check('4. the audit names a via too near the slot', any('keep-out' in x for x in lines(dive, 'dives')))
        stage('whole_polish.py', near, pj)
        check('4. the polish moves lanes 0.05 and 0.08 mm too near off both', (len(before), lines(pj, 'static')), (2, []))
        # (the edge at y -8: the edge's clearance and a via's half size are 0.525, half a track's 0.35)
        named = {}
        for y in (-7.6, -7.4):
            low = given([[1.0, 0.0], [9.0, y], [19.0, 0.0]], [[1.0, 3.0], [19.0, 3.0]], [('A', 9.0, y)])
            named[y] = any('board edge' in x for x in lines(low, 'dives'))
        check('5. the audit names a via 0.40 mm from the edge, none 0.60 mm from it', named, {-7.6: True, -7.4: False})
        low = given([[1.0, 0.0], [9.0, -7.6], [19.0, 0.0]], [[1.0, 3.0], [19.0, 3.0]], [('A', 9.0, -7.6)])
        doc = json.load(open(low))
        doc['lanes']['A']['pieces'][1][4] = 'B.Cu'
        json.dump(doc, open(low, 'w'))
        stage('whole_polish.py', low, pj)
        vias = [v[1:3] for v in json.load(open(pj))['vias'] if v[0] == 'A']
        check('5. the polish moves it in', (len(vias), bool(vias) and vias[0][1] >= -8 + EDGE + 0.225 - 1e-6, lines(pj, 'dives')), (1, True, []))
        # 6, 7: over another net's track, and beside an area that keeps vias alone off
        board(path, bar=True)
        for y, way in ((BAR + 0.12, 1), (BAR - 0.12, -1)):
            over = given([[1.0, 0.0], [4.0, y], [8.0, y], [19.0, 0.0]], [[1.0, 3.0], [19.0, 3.0]])
            stage('whole_polish.py', over, pj)
            at = [(q[1] + q[3]) / 2 for q in json.load(open(pj))['lanes']['A']['pieces'] if min(q[0], q[2]) < 6.0 < max(q[0], q[2])]
            check(f'6. a lane that lies in another net\'s track, {"above" if way > 0 else "below"} its middle, leaves it on that side',
                  (len(at), bool(at) and way * (at[0] - BAR) >= 0.2 + CLR + TRK / 2 - 1e-6), (1, True))
        by = given([[1.0, 0.0], [13.0, -1.88], [19.0, 0.0]], [[1.0, 3.0], [19.0, 3.0]], [('A', 13.0, -1.88)])
        doc = json.load(open(by))
        doc['lanes']['A']['pieces'][1][4] = 'B.Cu'
        json.dump(doc, open(by, 'w'))
        before = lines(by, 'dives')
        stage('whole_polish.py', by, pj)
        vias = [v[1:3] for v in json.load(open(pj))['vias'] if v[0] == 'A']
        check('7. a via too near an area that keeps vias alone off is moved off it', (len(before), len(vias), bool(vias) and vias[0][1] >= -2 + 0.225 - 1e-6), (1, 1, True))
    print('FAIL: ' + '; '.join(fails) if fails else
          'PASS: a slot in the board and a pad\'s own clearance are held by every stage from the frame to the audit')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
