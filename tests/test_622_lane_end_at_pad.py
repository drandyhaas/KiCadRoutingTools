#!/usr/bin/env python3
"""A lane's end is read back along its stub to a barrel -- and no further than the pad it serves (awx/relayer.py);
a keep-out's bar is the area's own clearance where it has one (awx/plan_audit.py).

  python3 tests/test_622_lane_end_at_pad.py

The whole route reads each lane's end on the board: a stub that runs back to a via (or a through-hole pin) is a VIA
end, and the plan may put it on any layer -- the relayer then moves the stub there. A surface pad may carry, beside
the lane's stub, a neck to a via that ties it to another pad of its net. Read THROUGH the pad, that via made the
stub's end a via end: the plan chose it an inner layer, the stub and the neck were both moved there, and the pad was
left with no copper on its own layer -- the lane laid end to end, the net open.

A keep-out with a clearance of its own (mask artwork: the mask's registration, no copper there) is stamped by the
router at that clearance. Held to the copper clearance in the plan's audit, a lane the router laid in its band, with
no violation, was a finding of every audit of a loop that then stopped.

1. a stub from its free end straight back to a via: a via end, the stub its run;
2. a stub that reaches a surface pad of its net, the pad's neck going on to a via: NOT a via end;
3. ...the same from the neck's side: the neck's own run ends at the pad too;
4. a through-hole pin is a barrel still: a stub that runs back to one is a via end;
5. a pad of ANOTHER net lying on the stub's line does not end the chain;
6. keepout_clearances: a rule area has none (the copper clearance), mask artwork its own; keepout_areas' rows are
   unchanged, one a clearance.
"""
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import plan_audit as pa  # noqa: E402
import relayer as rl  # noqa: E402
from synth import make_net, make_pad, make_pcb, make_seg, make_via  # noqa: E402

n_ok = n_all = 0


def check(ok, what):
    global n_ok, n_all
    n_all += 1
    n_ok += bool(ok)
    print(('ok   ' if ok else 'FAIL ') + what)


def said(got):
    """a run, briefly"""
    if isinstance(got, tuple):
        got = got[0]
    return 'no run' if got is None else f'{len(got)} track(s)'


def board(pads, segs, vias):
    """a board of the nets 1 and 2 with these pads, tracks and vias"""
    nets = {1: make_net(1, 'A'), 2: make_net(2, 'B')}
    for p in pads:
        nets[p.net_id].pads.append(p)
    return make_pcb(nets=nets, segments=segs, vias=vias)


# ---- 1. a stub straight back to a via
stub = make_seg(0.0, 0.0, 1.0, 0.0, width=0.1)
pcb = board([], [stub], [make_via(1.0, 0.0, size=0.3)])
got = rl.run_to_via(pcb, 1, (0.0, 0.0), 'F.Cu')
check(got == [stub], f'1. a stub that runs back to a via is a via end, the stub its run -- {said(got)}')

# ---- 2, 3. a pad between the stub and its neck's via
pad = make_pad(1, 1.0, 0.0, size_x=0.3, size_y=0.3, net_name='A')
neck = make_seg(1.0, 0.0, 1.4, 0.4, width=0.1)
pcb = board([pad], [stub, neck], [make_via(1.4, 0.4, size=0.3)])
got = rl.run_to_via(pcb, 1, (0.0, 0.0), 'F.Cu')
check(got is None, f"2. a stub that reaches its net's surface pad is no via end, whatever leaves the pad beyond -- {said(got)}")
got = rl.run_to_via(pcb, 1, (1.4, 0.4), 'F.Cu', with_via=True)
check(got is None or got[0] == [],
      f"3. read from the via, nothing is a run to it either: no free end stands there -- {said(got)}")

# ---- 4. a through-hole pin is a barrel
pin = make_pad(1, 1.0, 0.0, size_x=0.6, size_y=0.6, net_name='A', layers=('*.Cu',), drill=0.3, pad_type='thru_hole')
pcb = board([pin], [stub], [])
got = rl.run_to_via(pcb, 1, (0.0, 0.0), 'F.Cu')
check(got == [stub], f'4. a stub that runs back to a through-hole pin is a via end still -- {said(got)}')

# ---- 5. another net's pad on the line
other = make_pad(2, 0.5, 0.0, size_x=0.2, size_y=0.2, net_name='B')
pcb = board([other], [stub], [make_via(1.0, 0.0, size=0.3)])
got = rl.run_to_via(pcb, 1, (0.0, 0.0), 'F.Cu')
check(got == [stub], f"5. another net's pad on the stub's line does not end the chain -- {said(got)}")

# ---- 6. a keep-out's own clearance
sq = lambda x0, y0, s: [(x0, y0), (x0 + s, y0), (x0 + s, y0 + s), (x0, y0 + s)]  # noqa: E731
area = {'polygon': sq(0, 0, 2), 'holes': [], 'layers': {'F.Cu'}, 'tracks_allowed': False}
art = {'polygon': sq(5, 0, 2), 'holes': [], 'layers': {'F.Cu'}, 'tracks_allowed': False, 'mask_artwork': True,
       'clearance': 0.05}
open_ = {'polygon': sq(9, 0, 2), 'holes': [], 'layers': {'F.Cu'}, 'tracks_allowed': True}
pcb = types.SimpleNamespace(board_info=types.SimpleNamespace(keepouts=[area, art, open_], mask_keepouts=False))
layers = ['F.Cu', 'B.Cu']
check(pa.keepout_clearances(pcb, layers) == [None, 0.05],
      f"6. a rule area has no clearance of its own, mask artwork has -- {pa.keepout_clearances(pcb, layers)}")
rows = pa.keepout_areas(pcb, layers)
check(len(rows) == 2 and all(len(r) == 4 for r in rows) and rows[1][3] == (5.0, 0.0, 7.0, 2.0),
      '6. ...and the areas themselves are read as before: polygon, holes, layers, box; one that allows tracks is none')

print(f'{n_ok}/{n_all} checks passed')
sys.exit(0 if n_ok == n_all else 1)
