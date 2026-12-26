#!/usr/bin/env python3
"""The frame the chain after the bus step routes in (py_router/board_frame.py, autoroute.field_frame).

1. THE REASON (the witness). A ball array 0.064285 mm off the 0.1 mm grid on x and 0.058 mm on y, the field the
   bus step lays round it -- a via beside every ball, a half pitch off on each axis -- and the chain's sizes (0.1 mm
   track at 0.1 mm clearance, 0.45 mm vias, 0.8 mm pitch: 0.025 mm to spare either side of a channel's middle). On
   the map the plan's search reads (the exact via stamp), the 0.1 mm grid has no free cell in the channel between two
   neighbouring vias: the ball column it runs along is 0.036 mm off the nearest grid line. On the board shifted by
   field_frame's shift the channel's middle is a grid line, and its cell is free.
2. array_frame picks the shift that puts the rows and columns on the grid, the smaller one of the two (here
   +0.035715 / +0.042, not -0.064285 / -0.058); an array with no channel (no spare) has no say.
3. shift_text / shift_board: every board-global point moves (a footprint's placement, a track, a via, a board zone
   and a zone the footprint owns -- KiCad keeps those in board coordinates), a footprint's own points (its pads,
   its graphics) do not; the shifted board verifies, a board shifted by anything else is named, and a board
   shifted and shifted back is the board it was, to the digit.
4. analyze: with the bus step planned, the arrays it serves give the frame (the in-repo board's 0.8 mm array, a
   half grid step off on x: 0.05 mm); the fine-pitch parts' pins are put on the grid of that frame
   (lattice_plan's origin).
5. run_plan with a scripted chain: the frame step runs right after the bus step, before any fanout, shifting by the
   frame; said as a decision; leave_frame shifts the routed board back by the opposite shift.
6. Without a bus step (a board of its own: an 0.8 mm array whose balls stand 0.064285 / 0.058 mm off the 0.1 mm
   grid, its inner rings wired to a two-row part): the arrays the chain fans out give the frame, of the grid the
   board routes on -- none on a board on the fine grid whose arrays lie inside their spare of it (the in-repo board
   of 4.), and none, the analysis and plan as the board's own, for the same board with its array on the grid. The
   frame never costs the board the coarse grid: with a four-sided 0.5 mm part on the grid that may not move
   (--keep-placement) the board routes coarse in its own frame; free to move, the part is put on the frame's grid.
7. End to end, autoroute.py on that board with no bus step: the summary names the frame, the frame step runs before
   the fanout and the shift back last, and the board ships in its own frame -- every footprint where the input had
   it, every via of the array's nets where the chain laid it shifted back by the frame (standing against its
   ball as it stood in the frame), every net connected.
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import autoroute as AP                                        # noqa: E402
import board_frame as BF                                      # noqa: E402
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence                                # noqa: E402

BUS = os.path.join(ROOT, 'kicad_files', 'orangecrab_ext_pll.kicad_pcb')
QFN = os.path.join(ROOT, 'kicad_files', 'haasoscope_pro_max_test.kicad_pcb')
FAILS = []

X0, Y0, PITCH, N = '10.064285', '10.058', 0.8, 5          # the array's first ball, its pitch, N x N balls
TRACK, CLR, VIA, DRILL = 0.1, 0.1, 0.45, 0.2


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def board_text():
    """The array U1 (N x N balls, net k+1 each), a via beside every ball (+p/2, +p/2), a track, a board zone and a
    zone U1 owns"""
    nets = ['(net 0 "")'] + [f'(net {k + 1} "B{k}")' for k in range(N * N)]
    pads, vias = [], []
    for i in range(N):
        for j in range(N):
            k = i * N + j
            pads.append(f'(pad "{k}" smd circle (at {i * PITCH:.6f} {j * PITCH:.6f}) (size 0.4 0.4) '
                        f'(layers "F.Cu" "F.Mask") (net {k + 1} "B{k}"))')
            vias.append(f'(via (at {float(X0) + i * PITCH + PITCH / 2:.6f} {float(Y0) + j * PITCH + PITCH / 2:.6f}) '
                        f'(size {VIA}) (drill {DRILL}) (layers "F.Cu" "B.Cu") (net {k + 1}))')
    return f'''(kicad_pcb (version 20240108) (generator "t") (generator_version "8.0")
  (general (thickness 1.6) (legacy_teardrops no))
  (paper "A4")
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  {" ".join(nets)}
  (footprint "t:BGA" (layer "F.Cu") (uuid "00000000-0000-0000-0000-000000000001") (at {X0} {Y0})
    (property "Reference" "U1" (at 0 -2 0) (layer "F.SilkS") (uuid "00000000-0000-0000-0000-000000000002"))
    (fp_line (start -0.5 -0.5) (end 3.7 -0.5) (stroke (width 0.1) (type solid)) (layer "F.SilkS")
             (uuid "00000000-0000-0000-0000-000000000003"))
    {" ".join(pads)}
    (zone (net 0) (net_name "") (layer "B.Cu") (uuid "00000000-0000-0000-0000-000000000004") (hatch edge 0.5)
      (connect_pads (clearance 0)) (min_thickness 0.25) (keepout (tracks not_allowed) (vias allowed) (pads allowed)
      (copperpour allowed) (footprints allowed)) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))
      (polygon (pts (xy 10.5 10.5) (xy 11.5 10.5) (xy 11.5 11.5)))))
  (segment (start 20.100000 20.200000) (end 21.300000 20.200000) (width 0.1) (layer "F.Cu") (net 1)
           (uuid "00000000-0000-0000-0000-000000000005"))
  {" ".join(vias)}
  (zone (net 1) (net_name "B0") (layer "B.Cu") (uuid "00000000-0000-0000-0000-000000000006") (hatch edge 0.5)
    (connect_pads (clearance 0.2)) (min_thickness 0.2) (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))
    (polygon (pts (xy 25 25) (xy 30 25) (xy 30 30) (xy 25 30))))
  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.05) (type default)) (fill none) (layer "Edge.Cuts")
           (uuid "00000000-0000-0000-0000-000000000007"))
)
'''


def _parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def channel_cell_free(path, grid):
    """Is a cell of GRID free in the channel between the vias of balls (1, 2) and (2, 2) -- the two beside each
    other along x -- on the plan's map (the exact via stamp), for a net of neither? The channel runs along ball
    column 2 (its middle), between the vias' rows."""
    from routing_config import GridRouteConfig
    from obstacle_map import build_base_obstacle_map
    pcb = _parse(path)
    u1 = pcb.footprints['U1']
    col = next(p for p in u1.pads if p.pad_number == str(2 * N + 2)).global_x       # ball (2, 2)
    vy = next(v for v in pcb.vias if v.net_id == N + 3).y                           # ball (1, 2)'s via row
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=TRACK, clearance=CLR, grid_step=grid,
                          via_size=VIA, via_drill=DRILL)
    probe = 1                                                                       # ball (0, 0): far away
    with contextlib.redirect_stdout(io.StringIO()):
        om = build_base_obstacle_map(pcb, cfg, [probe], via_exact=True)
    gy = round(vy / grid)
    lo, hi = round((col - PITCH / 2) / grid), round((col + PITCH / 2) / grid)
    free = [gx for gx in range(lo, hi + 1) if not om.is_blocked(gx, gy, 1)]
    return free, col


def test_reason(tmp):
    print("THE REASON: the 0.1 mm grid passes the field's channel only in the arrays' frame")
    src = os.path.join(tmp, 'field.kicad_pcb')
    with open(src, 'w', encoding='utf-8') as fh:
        fh.write(board_text())
    free, col = channel_cell_free(src, AP.GRID_COARSE)
    off = abs(col - round(col / AP.GRID_COARSE) * AP.GRID_COARSE)
    spare = (PITCH - VIA - TRACK - 2 * CLR) / 2
    expect(off > spare + 1e-9 and not free,
           f"in the board's own frame the channel's middle is {off:.6f} mm off the grid, past its {spare:g} mm spare, "
           f"and no cell between the two vias is free ({free})")
    fr = AP.field_frame(_parse(src), {'U1': VIA}, TRACK, CLR)
    expect(fr is not None, f"field_frame gives a frame ({fr})")
    dst = os.path.join(tmp, 'field_frame.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        BF.shift_board(src, dst, *AP.frame_text(fr))
    free2, col2 = channel_cell_free(dst, AP.GRID_COARSE)
    on = round(col2 / AP.GRID_COARSE)
    expect(abs(col2 - on * AP.GRID_COARSE) < 1e-6 and on in free2,
           f"shifted by ({fr['dx']}, {fr['dy']}) mm the channel's middle is a grid line and its cell is free ({free2})")
    return src


def test_array_frame(src):
    print("array_frame: the shift that puts the rows and columns on the grid")
    pcb = _parse(src)
    spare = (PITCH - VIA - TRACK - 2 * CLR) / 2
    dx, dy, said = BF.array_frame(pcb, {'U1': spare}, 0.1)
    expect((round(dx, 6), round(dy, 6)) == (0.035715, 0.042),
           f"the smaller shift of the two that puts them on the grid ({dx}, {dy})")
    expect(said['x'] == (N, N) and said['y'] == (N, N) and said['arrays'] == ['U1'],
           f"...every column and row of the array on it, said ({said})")
    dx0, dy0, said0 = BF.array_frame(pcb, {'U1': -0.01}, 0.1)
    expect((dx0, dy0) == (0.0, 0.0) and said0['arrays'] == [],
           f"an array with no spare in its channels has no say ({dx0}, {dy0})")
    fr = AP.field_frame(pcb, {'U1': 0.8}, TRACK, CLR)
    expect(fr is not None and fr['dx'] == 0.035715,
           "field_frame reads the field's own via (the commonest inside the array), not the one it is given")
    fv = AP.field_vias(['A'], 0.3, [('A', 'bga', 0.8), ('B', 'bga', 0.8), ('C', 'bga', 0.5), ('D', 'qfn', 0.4)],
                       0.45, 0.25)
    expect(fv == {'A': 0.3, 'B': 0.45, 'C': 0.25},
           f"field_vias: a served array its bus step's via, another array its fanout's, no four-sided part ({fv})")


def test_shift(src, tmp):
    print("shift_text / shift_board: the board's points move, a footprint's own do not; exact both ways")
    txt = open(src, encoding='utf-8').read()
    out = BF.shift_text(txt, '0.035715', '0.042')
    expect('(at 10.100000 10.100000)' in out, "the footprint's placement moves (to 10.1 10.1)")
    expect('(at 0.800000 1.600000)' in out and '(start -0.5 -0.5)' in out,
           "its pads and graphics, local to it, keep their values")
    expect('(xy 10.535715 10.542000)' in out, "a zone the footprint owns moves (board coordinates)")
    expect('(xy 25.035715 25.042000)' in out and '(start 20.135715 20.242000)' in out,
           "a board zone and a track move, to the nanometre")
    back = BF.shift_text(out, '-0.035715', '-0.042')
    expect('(start 20.100000 20.200000)' in back and '(at 10.064285 10.058000)' in back,
           "shifted and shifted back, every point is where it was (a number written to the nanometre, the same "
           "digits)")
    dst = os.path.join(tmp, 'shifted.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        BF.shift_board(src, dst, '0.035715', '0.042')
    a, b = _parse(src), _parse(dst)
    expect(BF._mismatches(a, b, 0.035715, 0.042) == [], "the shifted board verifies: every pad, track, via, zone")
    bad = BF._mismatches(a, b, 0.035715, 0.05)
    expect(bad and any(x.startswith('pad') for x in bad) and 'track' in bad and 'via' in bad,
           f"...and a board shifted by anything else is named ({len(bad)} items)")


def test_analyze():
    print("analyze: the frame of the arrays the bus step serves; the fine-pitch pins on its grid")
    with contextlib.redirect_stdout(io.StringIO()):
        a = AP.analyze(BUS, bus_step=True)
    bus = a.get('bus') or {}
    if bus.get('missing') or not bus.get('buses'):
        expect('frame' not in a, f"no bus step to run, no frame ({bus.get('missing')})")
    else:
        fr = a.get('frame') or {}
        from bga_fanout.grid import analyze_bga_grid
        pcb_ = _parse(BUS)
        pitch = {r: min(g.pitch_x, g.pitch_y) for r in bus['arrays']
                 for g in [analyze_bga_grid(pcb_.footprints[r])] if g}
        coarse = sorted(r for r, p in pitch.items() if p > 0.6)
        expect((fr.get('dx'), fr.get('dy')) == (0.05, 0.0) and coarse and fr.get('arrays') == coarse,
               f"the 0.8 mm array a half step off on x gives the frame, the 0.5 mm one (no spare) no say ({fr})")
    with contextlib.redirect_stdout(io.StringIO()):
        a2 = AP.analyze(BUS, bus_step=False)
    expect(a2['grid'] == AP.GRID_FINE and 'frame' not in a2,
           f"without the bus step the board routes on the fine grid, inside whose spare its arrays lie: no frame "
           f"({a2['grid']}, {a2.get('frame')})")
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = _parse(QFN)
    fine = [(r, t) for r, (t, p, _w) in AP.fanout_census(pcb).items() if t and p <= AP.GRID_FINE_PITCH]
    m0, _w0 = AP.lattice_plan(pcb, fine, 0.1)
    m1, _w1 = AP.lattice_plan(pcb, fine, 0.1, origin=(0.03, 0.0))
    expect(len(fine) == 1 and m0 == {} and m1 == {fine[0][0]: [-0.03, 0.0]},
           f"a part on the grid moves back by the frame's shift, its pins on the frame's grid ({m0}, {m1})")


class Scripted(AP.ChainEvents):
    """Chain.run replaced: every step produces <tag>.kicad_pcb"""

    def __init__(self):
        self.cur, self.calls, self.steps, self.frame = 'in', [], [], None
        self.work, self.baseline, self.env = '.', None, {}

    def run(self, kind, args, tag, parent=None, hold=False):
        self.end_step()
        self.calls.append((kind, tag, list(args), parent))
        self.steps.append({'tag': tag, 'ok': True, 'result': 'ran'})
        s = {'escaped': 10, 'failed': 0} if kind in ('bga', 'qfn') else {}
        return f'{tag}.kicad_pcb', s, {}

    def accept(self, out):
        if out:
            self.cur = out

    def grade(self, board):
        return {'open': 0, 'drc': 0, 'open_nets': []}

    def drc_nets(self, board):
        return set()

    def check_drc(self, board):
        return {'violations': 0, 'items': []}


def test_run_plan():
    print("run_plan: the frame step after the bus step, before the fanouts; leave_frame shifts back")
    with contextlib.redirect_stdout(io.StringIO()):
        a = AP.analyze(BUS, bus_step=True)
    a['planes'] = []
    served = list(a['bus']['arrays']) if a.get('bus') else []
    a['frame'] = {'dx': -0.05, 'dy': 0.0, 'on': 22, 'of': 22, 'arrays': served[-1:]}
    saved = (AP.Chain, AP.bus_step, AP.route_passes)
    made = []
    try:
        AP.Chain = lambda *a_, **k_: (made.append(Scripted()), made[-1])[1]
        AP.bus_step = lambda ch, a_: {'served': served, 'nets': [], 'names': []}
        AP.route_passes = lambda ch, *a_, **k_: (ch, ch.cur, None)
        with contextlib.redirect_stdout(io.StringIO()):
            ch, final, _g = AP.run_plan('in', 'out', a, '.', effort_factor=2.0)
        tags = [t for _k, t, _a, _p in ch.calls]
        fr = next((args for kind, t, args, _p in ch.calls if t == 'frame'), None)
        expect(fr == ['{IN}', '{OUT}', '--shift', '-0.05', '0'],
               f"the frame step shifts by the frame ({fr})")
        first_fan = min((i for i, t in enumerate(tags) if t.startswith('fanout_')), default=len(tags))
        expect('frame' in tags and tags.index('frame') < first_fan, f"...before any fanout ({tags[:4]})")
        expect(ch.frame == a['frame'] and [d for d in ch.decisions if d['tag'] == 'frame' and d['kept']],
               "...the chain stands in it, said as a decision")
        with contextlib.redirect_stdout(io.StringIO()):
            back = AP.leave_frame(ch, final)
        last = ch.calls[-1]
        expect(last[1] == 'frame_back' and last[2][-2:] == ['0.05', '0'] and last[3] == 'frame'
               and back == 'frame_back.kicad_pcb',
               f"leave_frame shifts the routed board back by the opposite shift ({last})")
    finally:
        AP.Chain, AP.bus_step, AP.route_passes = saved


PLAIN_X0, PLAIN_Y0, PLAIN_N = '10.064285', '10.058', 7     # the plain board's array: first ball, N x N balls


def plain_text(x0=PLAIN_X0, y0=PLAIN_Y0, qfn_at=None):
    """A 4-layer board with no bus step to plan: U1, PLAIN_N x PLAIN_N balls at 0.8 mm from (X0, Y0), each ball of
    its inner rings wired to a pad of J1 (two rows of pads, not fanned out); QFN_AT: a four-sided 0.5 mm part U2 there,
    its pins wired to J2 (at 20.15 30.15 its pins on the 0.1 mm grid)"""
    nets, fps, k = ['(net 0 "")'], [], 0
    u1, j1 = [], []
    n = PLAIN_N
    for i in range(n):
        for j in range(n):
            net = ''
            if min(i, j, n - 1 - i, n - 1 - j) > 0:
                k += 1
                nets.append(f'(net {k} "S{k}")')
                net = f' (net {k} "S{k}")'
                r, c = divmod(len(j1), 2)
                j1.append(f'(pad "{len(j1) + 1}" smd rect (at {c * 2.0:.4f} {r * 1.0:.4f}) (size 1.2 0.6) '
                          f'(layers "F.Cu" "F.Paste" "F.Mask"){net})')
            u1.append(f'(pad "{chr(65 + j)}{i + 1}" smd circle (at {i * PITCH:.4f} {j * PITCH:.4f}) (size 0.4 0.4) '
                      f'(layers "F.Cu" "F.Paste" "F.Mask"){net})')
    fps.append(f'(footprint "t:BGA" (layer "F.Cu") (at {x0} {y0})\n'
               f'    (property "Reference" "U1" (at 0 -2 0) (layer "F.SilkS"))\n    ' + '\n    '.join(u1) + ')')
    fps.append('(footprint "t:Pads" (layer "F.Cu") (at 30.1 8.1)\n'
               '    (property "Reference" "J1" (at 0 -2 0) (layer "F.SilkS"))\n    ' + '\n    '.join(j1) + ')')
    if qfn_at:
        q, j2, side, qp = [], [], 8, 0.5
        pins = []
        for s in range(side):
            o = -(side - 1) * qp / 2 + s * qp
            pins += [(o, -2.0, 0.25, 0.8), (2.0, o, 0.8, 0.25), (-o, 2.0, 0.25, 0.8), (-2.0, -o, 0.8, 0.25)]
        for m, (px, py, w, h) in enumerate(pins):
            k += 1
            nets.append(f'(net {k} "Q{m}")')
            q.append(f'(pad "{m + 1}" smd rect (at {px:.4f} {py:.4f}) (size {w} {h}) (layers "F.Cu" "F.Paste" '
                     f'"F.Mask") (net {k} "Q{m}"))')
            r, c = divmod(m, 2)
            j2.append(f'(pad "{m + 1}" smd rect (at {c * 2.0:.4f} {r * 1.0:.4f}) (size 1.2 0.6) '
                      f'(layers "F.Cu" "F.Paste" "F.Mask") (net {k} "Q{m}"))')
        fps.append(f'(footprint "t:QFN" (layer "F.Cu") (at {qfn_at[0]} {qfn_at[1]})\n'
                   '    (property "Reference" "U2" (at 0 -3 0) (layer "F.SilkS"))\n    ' + '\n    '.join(q) + ')')
        fps.append('(footprint "t:Pads" (layer "F.Cu") (at 30.1 22.1)\n'
                   '    (property "Reference" "J2" (at 0 -2 0) (layer "F.SilkS"))\n    ' + '\n    '.join(j2) + ')')
    return ('(kicad_pcb (version 20240108) (generator "t") (generator_version "8.0")\n'
            '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
            '  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal)\n'
            '    (35 "F.Paste" user) (37 "F.SilkS" user) (39 "F.Mask" user) (44 "Edge.Cuts" user))\n'
            '  (setup (pad_to_mask_clearance 0))\n  ' + '\n  '.join(nets) + '\n  ' + '\n  '.join(fps) + '\n'
            '  (gr_rect (start 0 0) (end 40 40) (stroke (width 0.05) (type default)) (fill none) (layer "Edge.Cuts"))\n'
            ')\n')


def _write(path, text):
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text)
    return path


def test_plain(tmp):
    print("without a bus step: the frame of the arrays the chain fans out, on the grid the board routes on")
    off = _write(os.path.join(tmp, 'plain_off.kicad_pcb'), plain_text())
    with contextlib.redirect_stdout(io.StringIO()):
        a = AP.analyze(off, bus_step=False)
        plan = AP.plan_steps(a)
    fr = a.get('frame') or {}
    expect(a['parts'] == [('U1', 'bga', PITCH)] and a['grid'] == AP.GRID_COARSE
           and (fr.get('dx'), fr.get('dy'), fr.get('grid')) == (0.035715, 0.042, AP.GRID_COARSE)
           and (fr.get('on'), fr.get('of')) == (2 * PLAIN_N, 2 * PLAIN_N),
           f"the array the chain fans out gives the frame of the coarse grid the board routes on ({fr})")
    tags = [r['tag'] for r in plan['steps']]
    expect('frame' in tags and tags.index('frame') < tags.index('fanout_U1'),
           f"the plan shifts the board before the fanout ({tags[:3]})")

    on = _write(os.path.join(tmp, 'plain_on.kicad_pcb'), plain_text('10.1', '10.1'))
    saved = AP.field_frame
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            a_on = AP.analyze(on, bus_step=False)
            plan_on = AP.plan_steps(a_on)
            AP.field_frame = lambda *a_, **k_: None          # (the board's own frame, as before the frame)
            a_own = AP.analyze(on, bus_step=False)
            plan_own = AP.plan_steps(a_own)
    finally:
        AP.field_frame = saved
    expect('frame' not in a_on and a_on == a_own and plan_on == plan_own,
           "the same board with its array on the grid: no frame, the analysis and plan its own frame gives")

    qfn = _write(os.path.join(tmp, 'plain_qfn.kicad_pcb'), plain_text(qfn_at=('20.15', '30.15')))
    with contextlib.redirect_stdout(io.StringIO()):
        held = AP.analyze(qfn, bus_step=False, keep_placement=True)
        free = AP.analyze(qfn, bus_step=False)
    expect('frame' not in held and held['grid'] == AP.GRID_COARSE and held['lattice_parts'] == ['U2'],
           f"a 0.5 mm part on the grid that may not move: the board routes coarse in its own frame "
           f"({held['grid']}, {held.get('frame')}, {held['fine_why']!r})")
    mv = (free.get('moves') or {}).get('U2', [None, None])[:2]
    expect(free.get('frame') and free['grid'] == AP.GRID_COARSE and mv == [-0.035715, -0.042],
           f"free to move, it is put on the frame's grid: moved back by the shift ({mv})")
    return off


def _scan(path):
    pcb = _parse(path)
    return pcb, {r: (fp.x, fp.y, fp.rotation) for r, fp in pcb.footprints.items()}


def test_plain_run(src, tmp):
    print("end to end without a bus step: routed in the frame, shipped in the board's own")
    out = os.path.join(tmp, 'plain_routed.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'autoroute.py'), src, out,
                        '--no-bus-step'], capture_output=True, text=True, timeout=1800)
    summ = [ln for ln in r.stdout.splitlines() if ln.startswith('AUTOROUTE_SUMMARY: ')]
    summ = json.loads(summ[-1][len('AUTOROUTE_SUMMARY: '):]) if summ else {}
    expect(r.returncode == 0 and summ.get('frame') == [0.035715, 0.042],
           f"autoroute exits 0 and its summary names the frame (rc={r.returncode}, {summ.get('frame')})")
    if r.returncode:
        print(r.stdout[-3000:], r.stderr[-3000:])
        return
    evidence(out, 'routed board')
    tags = list(dict.fromkeys(json.loads(ln.split(': ', 1)[1])['tag'] for ln in r.stdout.splitlines()
                              if ln.startswith('AUTOROUTE_STEP: ') and '"running"' in ln))
    expect('frame' in tags and 'fanout_U1' in tags and tags.index('frame') < tags.index('fanout_U1')
           and tags[-1] == 'frame_back',
           f"the frame step runs before the fanout, the shift back last ({tags})")
    with open(os.path.join(out + '.autoroute', 'plan.json'), encoding='utf-8') as fh:
        rec = json.load(fh)
    expect(rec['steps'][-1]['tag'] == 'frame_back' and os.path.basename(rec['final']).endswith('_frame_back.kicad_pcb')
           and rec['steps'][-1]['argv'][2] == rec['final'],
           f"the run's record ends with the shift back, on the board that ships ({rec['steps'][-1]['tag']}, {rec['final']})")
    pin, at_in = _scan(src)
    pout, at_out = _scan(out)
    expect(at_out == at_in, "every footprint ships where the input had it")
    # the routed board the chain shipped from, in its frame: the shipped board's copper is its copper shifted back,
    # each via where it stood against the balls
    routed = os.path.join(out + '.autoroute', summ.get('final_step') or '')
    evidence(routed, 'the routed board in the frame')
    pfr, _ = _scan(routed)
    u1 = pin.footprints['U1']
    nets = {p.net_id for p in u1.pads if p.net_id}
    balls = [(p.global_x, p.global_y) for p in u1.pads if p.net_id]
    dx, dy = summ['frame']

    def key(v, ox=0.0, oy=0.0):
        return (round(v.x - ox, 6), round(v.y - oy, 6))
    shipped = sorted(key(v) for v in pout.vias if v.net_id in nets)
    framed = sorted(key(v, dx, dy) for v in pfr.vias if v.net_id in nets)
    expect(shipped and shipped == framed,
           f"the vias of the array's nets ship where the chain laid them, shifted back by the frame ({len(shipped)})")

    def against(vs, ox, oy):
        out_ = []
        for v in vs:
            bx, by = min(balls, key=lambda b: (b[0] + ox - v.x) ** 2 + (b[1] + oy - v.y) ** 2)
            out_.append((round(v.x - bx - ox, 6), round(v.y - by - oy, 6)))
        return sorted(out_)
    expect(against([v for v in pout.vias if v.net_id in nets], 0, 0)
           == against([v for v in pfr.vias if v.net_id in nets], dx, dy),
           "...each standing against its ball as it stood in the frame")
    from check_connected import run_connectivity_check
    with contextlib.redirect_stdout(io.StringIO()):
        issues = run_connectivity_check(out, quiet=True)
    opened = sorted({i.get('net_name') for i in issues})
    expect(summ.get('open') == 0 and not opened,
           f"every net of the shipped board connected (check_connected: {opened}; the chain's grade "
           f"{summ.get('open')} open)")


class Refusing(Scripted):
    """Scripted, but place_pose refuses the steps tagged in REFUSE"""

    def __init__(self, refuse):
        super().__init__()
        self.refuse = set(refuse)

    def run(self, kind, args, tag, parent=None, hold=False):
        out, s, m = super().run(kind, args, tag, parent=parent, hold=hold)
        if kind == 'qfn':
            s = dict(s, off_grid_ends=[])            # (every escape on the grid it ran on)
        return (None, {}, {}) if tag in self.refuse else (out, s, m)


def test_align_refused(tmp):
    print("run_plan: the align the frame needs refused -- the board's own frame, never the fine grid for the frame")
    cases = [('on its grid in its own frame', ('20.15', '30.15'), ['align'], ['align'], AP.GRID_COARSE),
             ('a move from its own grid', ('20.17', '30.15'), ['align'], ['align', 'align_own'], AP.GRID_COARSE),
             ('...that move refused too', ('20.17', '30.15'), ['align', 'align_own'], ['align', 'align_own'],
              AP.GRID_FINE)]
    saved = (AP.Chain, AP.route_passes)
    try:
        for what, at, refuse, poses, grid in cases:
            src = _write(os.path.join(tmp, 'refused.kicad_pcb'), plain_text(qfn_at=at))
            with contextlib.redirect_stdout(io.StringIO()):
                a = AP.analyze(src, bus_step=False)
            own = a.get('own_frame') or {}
            made = []
            AP.Chain = lambda *a_, **k_: (made.append(Refusing(refuse)), made[-1])[1]
            AP.route_passes = lambda ch, *a_, **k_: (ch, ch.cur, None)
            with contextlib.redirect_stdout(io.StringIO()):
                ch, _final, _g = AP.run_plan(src, 'out', a, tmp, effort_factor=2.0)
            tags = [t for _k, t, _a, _p in ch.calls]
            said = [d for d in ch.decisions if d['tag'] == 'align']
            expect([t for t in tags if t.startswith('align')] == poses and 'frame' not in tags
                   and a['grid'] == grid and ch.frame is None and said
                   and said[-1]['kept'] == (grid == AP.GRID_COARSE) and own.get('frame') is None,
                   f"{what}: place_pose runs {poses}, the board routes on {grid:g} mm in its own frame "
                   f"({tags[:4]}, {a['grid']}, {said[-1]['why'] if said else None})")
    finally:
        AP.Chain, AP.route_passes = saved


def main():
    with tempfile.TemporaryDirectory() as tmp:
        src = test_reason(tmp)
        test_array_frame(src)
        test_shift(src, tmp)
        plain = test_plain(tmp)
        test_align_refused(tmp)
        test_plain_run(plain, tmp)
    test_analyze()
    test_run_plan()
    if FAILS:
        print(f"\nFAILED: {len(FAILS)} check(s)")
        return 1
    print("\nAll checks passed")
    return 0


if __name__ == '__main__':
    sys.exit(main())
