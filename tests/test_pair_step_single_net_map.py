#!/usr/bin/env python3
"""A single net of the pair step is routed on its own map, with nothing else open.

A net may pass some copper that is foreign to every other net: a part's own
drawn copper on its pad, another part's pad that its own lies on. The rows of
that copper are stamped into the base map and recorded on the board, and taken
off the map the net is routed on. The pair step builds a base map for single
nets (a member of a pair that does not couple) and, after it, one for the
pairs' centre lines, stamped wider by half a pair. That one's record replaced
the first's on the board, so the wider rows were taken off the single nets' map,
which does not hold them: cells of other pads near by opened, and a track was
laid 0.05 mm from a pad.

Here a pair too short to couple, so both members go single: the map each is
given is the one built for it afresh, cell for cell.

    python3 tests/test_pair_step_single_net_map.py
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router')]

RUN_ALL_TIMEOUT = 120

# U1.1 (D_P) lies on copper its own part draws, U1.3 (OTHER) stands beside it
BOARD = '''(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))
(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
(net 0 "") (net 1 "/D_P") (net 2 "/D_N") (net 3 "OTHER")
(footprint "t:U" (layer "F.Cu") (at 10 10)
  (property "Reference" "U1" (at 0 -3 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
  (fp_poly (pts (xy -0.5 -0.15) (xy 0.1 -0.15) (xy 0.1 0.15) (xy -0.5 0.15))
   (stroke (width 0) (type solid)) (fill solid) (layer "F.Cu"))
  (pad "1" smd rect (at 0 0) (size 0.3 0.3) (layers "F.Cu") (net 1 "/D_P"))
  (pad "2" smd rect (at 0 0.6) (size 0.3 0.3) (layers "F.Cu") (net 2 "/D_N"))
  (pad "3" smd rect (at 0 -0.6) (size 0.3 0.3) (layers "F.Cu") (net 3 "OTHER")))
(footprint "t:J" (layer "F.Cu") (at 11.2 10)
  (property "Reference" "J1" (at 0 -3 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
  (pad "1" smd rect (at 0 0) (size 0.3 0.3) (layers "F.Cu") (net 1 "/D_P"))
  (pad "2" smd rect (at 0 0.6) (size 0.3 0.3) (layers "F.Cu") (net 2 "/D_N"))
  (pad "3" smd rect (at 0 -0.6) (size 0.3 0.3) (layers "F.Cu") (net 3 "OTHER")))
(gr_rect (start 6 6) (end 16 14) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)))
)
'''


def main():
    import routing_context as RC
    from obstacle_map import build_base_obstacle_map
    from route_diff import batch_route_diff_pairs
    built, seen = RC.build_single_ended_obstacles, []

    def spy(base, pcb, config, *a, **k):
        got = built(base, pcb, config, *a, **k)
        with RC._run_lift_records_kept(pcb):
            own = built(build_base_obstacle_map(pcb, config, [1, 2], static_base=True), pcb, config, *a, **k)     # (stamped in bits, as the step's)
        lifted = bool((getattr(pcb, '_graphic_own_pad_lift', None) or {}).get(a[3]) is not None)
        seen.append((pcb.nets[a[3]].name, lifted, got[0].content_digest() == own[0].content_digest()))
        return got
    RC.build_single_ended_obstacles = spy
    try:
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            path = os.path.join(d, 'in.kicad_pcb')
            with open(path, 'w', encoding='utf-8', newline='\n') as f:
                f.write(BOARD)
            batch_route_diff_pairs(path, os.path.join(d, 'out.kicad_pcb'), ['/D_P', '/D_N'],
                                   layers=['F.Cu', 'B.Cu'], track_width=0.15, clearance=0.15,
                                   diff_pair_gap=0.15, grid_step=0.05)
    finally:
        RC.build_single_ended_obstacles = built
    rows = {
        'both members are routed single': {n for n, _, _ in seen} == {'/D_P', '/D_N'},
        "one of them passes its own part's copper": any(lifted for _, lifted, _ in seen),
        'each on the map built for it, cell for cell': bool(seen) and all(same for _, _, same in seen),
    }
    for what, ok in rows.items():
        print(f'  {"PASS" if ok else "FAIL"}: {what}')
    return 0 if all(rows.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
