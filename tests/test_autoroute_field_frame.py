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
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import autoroute as AP                                        # noqa: E402
import board_frame as BF                                      # noqa: E402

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
    expect('frame' not in a2, "without the bus step there is no frame")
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


def main():
    with tempfile.TemporaryDirectory() as tmp:
        src = test_reason(tmp)
        test_array_frame(src)
        test_shift(src, tmp)
    test_analyze()
    test_run_plan()
    if FAILS:
        print(f"\nFAILED: {len(FAILS)} check(s)")
        return 1
    print("\nAll checks passed")
    return 0


if __name__ == '__main__':
    sys.exit(main())
