#!/usr/bin/env python3
"""Smoothing also straightens a net that is still unfinished.

run_post_route_cleanup keeps every copper-removing pass off unfinished nets
(protect_net_ids, #473): a piece that looks redundant now may be what the
next step joins onto. Smoothing used to be kept off them too. A plane net
left open by a fine-pitch step then carried its one-cell grid staircase into
every later step. Smoothing keeps every chain end (pad, via, junction, loose
end) and refuses a rewrite that leaves the net less connected, so it is safe.

  1. an unfinished net's staircase is straightened; its pad and its loose end
     are still there, and it is in no more pieces than before;
  2. with smoothing off, the same cleanup leaves the copper as it was;
  3. route.py finishes the net from the smoothed copper.

    python3 tests/test_smooth_unfinished_nets.py
"""
import contextlib
import io
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import parse_kicad_pcb               # noqa: E402
from check_connected import check_net_connectivity    # noqa: E402
from cleanup_pipeline import run_post_route_cleanup    # noqa: E402
from routing_config import GridRouteConfig             # noqa: E402

FAILS = []
W = 0.2
CLR = 0.15
PAD_A = (20.0, 30.0)
PAD_B = (34.0, 25.0)   # in line past the loose end: the next step joins there
LOOSE_END = (25.0, 25.0)


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name
          + (f"  {detail}" if detail else ''))
    if not cond:
        FAILS.append(name)


def staircase():
    """Pad A to the loose end in 0.1 mm steps: right, up, right, up..."""
    pts = [PAD_A]
    x, y = PAD_A
    while x < LOOSE_END[0] - 1e-9:
        x = round(x + 0.1, 4)
        pts.append((x, y))
        y = round(y - 0.1, 4)
        pts.append((x, y))
    return [(a[0], a[1], b[0], b[1]) for a, b in zip(pts, pts[1:])]


def write_board(path, segs):
    seg_txt = ''.join(f'\n  (segment (start {a} {b}) (end {c} {d}) (width {W}) '
                      f'(layer "F.Cu") (net "U"))' for a, b, c, d in segs)
    fps = ''.join(f'''
  (footprint "T:Q" (layer "F.Cu") (at {x} {y})
    (property "Reference" "{ref}" (at 0 -1.5 0) (layer "F.SilkS"))
    (attr smd)
    (pad "1" smd rect (at 0 0) (size 0.2 0.2) (layers "F.Cu") (net "U")))'''
                  for ref, (x, y) in (('A1', PAD_A), ('B1', PAD_B)))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(f'''(kicad_pcb (version 20250114) (generator "pcbnew") (generator_version "10.0")
  (general (thickness 1.6))
  (paper "A4")
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "")
  (net 1 "U")
  (gr_rect (start 10 15) (end 45 40) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts")){fps}{seg_txt}
)
''')


def pieces(pcb, nid):
    ss = [s for s in pcb.segments if s.net_id == nid]
    vs = [v for v in pcb.vias if v.net_id == nid]
    return check_net_connectivity(nid, ss, vs, list(pcb.pads_by_net.get(nid, [])),
                                  zones=None, pcb_data=pcb)['num_components']


def has_end(pcb, nid, pt):
    return any(math.hypot(x - pt[0], y - pt[1]) < 1e-3
               for s in pcb.segments if s.net_id == nid
               for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)))


def longest_diagonal(segs):
    """Length of the longest 45-degree segment (the staircase's own bearing)."""
    return max([math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in segs
                if abs(abs(s.end_x - s.start_x) - abs(s.end_y - s.start_y)) < 1e-6
                and abs(s.end_x - s.start_x) > 1e-6] or [0.0])


def cleanup(src, smooth):
    pcb = parse_kicad_pcb(src)
    nid = next(i for i, n in pcb.nets.items() if n.name == 'U')
    before = (len([s for s in pcb.segments if s.net_id == nid]), pieces(pcb, nid))
    cfg = GridRouteConfig(clearance=CLR, track_width=W, via_size=0.6, via_drill=0.3,
                          layers=['F.Cu', 'B.Cu'], grid_step=0.1)
    with contextlib.redirect_stdout(io.StringIO()):
        run_post_route_cleanup([], pcb, {nid}, cfg, phantom=False, smooth=smooth,
                               strict_collapse=False, protect_net_ids={nid})
    return pcb, nid, before


def main():
    with tempfile.TemporaryDirectory() as tmp:
        src = os.path.join(tmp, 'in.kicad_pcb')
        write_board(src, staircase())

        print("1. unfinished net, smoothing on")
        pcb, nid, (n0, p0) = cleanup(src, smooth=True)
        segs = [s for s in pcb.segments if s.net_id == nid]
        check("the input is a long staircase", n0 >= 100, f"{n0} segments")
        diag = longest_diagonal(segs)
        check("the staircase is straightened", len(segs) <= 6 and diag > 6.5,
              f"{n0} -> {len(segs)} segments, longest diagonal {diag:.2f} mm")
        check("copper still starts on pad A", has_end(pcb, nid, PAD_A))
        check("the loose end is kept", has_end(pcb, nid, LOOSE_END))
        check("no more pieces than before", pieces(pcb, nid) <= p0,
              f"{p0} -> {pieces(pcb, nid)}")
        check("every segment is octolinear", all(
            abs(s.end_x - s.start_x) < 1e-6 or abs(s.end_y - s.start_y) < 1e-6
            or abs(abs(s.end_x - s.start_x) - abs(s.end_y - s.start_y)) < 1e-6
            for s in segs))
        smoothed = [(s.start_x, s.start_y, s.end_x, s.end_y) for s in segs]

        print("2. smoothing off: the protected net's copper is left alone")
        pcb2, nid2, (n2, _) = cleanup(src, smooth=False)
        check("no segment removed or added",
              len([s for s in pcb2.segments if s.net_id == nid2]) == n2)

        print("3. route.py finishes the net from the smoothed copper")
        mid = os.path.join(tmp, 'mid.kicad_pcb')
        out = os.path.join(tmp, 'out.kicad_pcb')
        write_board(mid, smoothed)
        env = dict(os.environ, KICAD_RIP_PREEXISTING='0')
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route.py'),
                            mid, out, '--nets', 'U', '--track-width', str(W),
                            '--clearance', str(CLR), '--grid-step', '0.1',
                            '--layers', 'F.Cu', 'B.Cu'],
                           capture_output=True, text=True, env=env, timeout=600)
        check("route.py ran", r.returncode == 0 and os.path.exists(out),
              f"rc={r.returncode} {r.stderr[-300:]}")
        if os.path.exists(out):
            fin = parse_kicad_pcb(out)
            fid = next(i for i, n in fin.nets.items() if n.name == 'U')
            check("the net is finished: one piece", pieces(fin, fid) == 1,
                  f"{pieces(fin, fid)} pieces")
            fsegs = [s for s in fin.segments if s.net_id == fid]
            check("it joined onto the smoothed copper and kept its diagonal",
                  longest_diagonal(fsegs) > 6.5,
                  f"longest diagonal {longest_diagonal(fsegs):.2f} mm, {len(fsegs)} segments")

    if FAILS:
        print(f"FAILED: {len(FAILS)}")
        return 1
    print("ALL OK")
    return 0


if __name__ == '__main__':
    sys.exit(main())
