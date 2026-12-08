#!/usr/bin/env python3
"""A QFN fan whose tips can each take a via (KICAD_QFN_VIA_TIPS=1).

  python3 tests/test_qfn_via_tips.py [-v]

On a 0.4 mm pitch the fan's tips end closer together than a via beside a
track needs (half the via, the clearance, half the track), and the middle
tips of a side end shortest, between their neighbours. A net that leaves its
tip sideways, or drops its via there, then closes the next pin's only way
out. With the switch on, every tip of a side ends at one depth and adjacent
tips stand `via_tip_pitch` apart, so each net can change layer at its own
tip without entering its neighbour's lane.

Fixture: a 48-pin QFN at 0.4 mm pitch with nothing near it. Checks:

  1. `via_tip_pitch` is half the via + the clearance + half the track, taken
     up to the grid.
  2. CONTROL -- with the switch off, adjacent tips of a side stand closer
     than that. Without this the checks below could pass on any fan.
  3. With the switch on: adjacent tips of every side stand at least that far
     apart along the edge, all tips of a side end at one depth, and adjacent
     stubs keep a track and a clearance between centre lines.
"""
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from run_utils import tool  # noqa: E402

N, PITCH, ROW, PAD_L = 12, 0.4, 2.8, 0.8
CX, CY = 100.0, 100.0
TRACK, CLEAR, VIA, GRID = 0.2, 0.15, 0.6, 0.1


def board():
    pads, n = [], 0
    for side in ('L', 'B', 'R', 'T'):
        for k in range(N):
            o = -PITCH * (N - 1) / 2 + PITCH * k
            px, py, sx, sy = {'L': (-ROW, o, PAD_L, 0.2), 'R': (ROW, -o, PAD_L, 0.2),
                              'B': (o, ROW, 0.2, PAD_L), 'T': (-o, -ROW, 0.2, PAD_L)}[side]
            n += 1
            pads.append(f'    (pad "{n}" smd rect (at {px} {py}) (size {sx} {sy}) '
                        f'(layers "F.Cu") (net {n} "/P{n}"))')
    nets = '\n'.join(f'  (net {i} "/P{i}")' for i in range(1, 4 * N + 1))
    edges = ''.join(f'  (gr_line (start {a} {b}) (end {c} {d}) (layer "Edge.Cuts") '
                    f'(width 0.1))\n' for a, b, c, d in ((80, 80, 120, 80), (120, 80, 120, 120),
                                                         (120, 120, 80, 120), (80, 120, 80, 80)))
    return ('(kicad_pcb (version 20240108) (generator test)\n'
            '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n'
            '  (net 0 "")\n' + nets + '\n' + edges
            + f'  (footprint "Package_DFN_QFN:QFN-48_6x6mm_P0.4mm" (at {CX} {CY}) '
              f'(layer "F.Cu")\n    (attr smd)\n'
              f'    (fp_text reference "U1" (at 0 -4) (layer "F.SilkS") '
              f'(uuid "aaaaaaaa-0000-0000-0000-000000000001"))\n'
            + '\n'.join(pads) + '\n  )\n)\n')


def fan(src, out, on):
    env = dict(os.environ)
    env.pop('KICAD_QFN_VIA_TIPS', None)
    if on:
        env['KICAD_QFN_VIA_TIPS'] = '1'
    r = subprocess.run([sys.executable, tool('qfn_fanout.py'), src, '--component', 'U1',
                        '--output', out, '--width', str(TRACK), '--clearance', str(CLEAR),
                        '--via-size', str(VIA), '--via-drill', '0.3',
                        '--grid-step', str(GRID), '--nets', '*'],
                       capture_output=True, text=True, cwd=ROOT, env=env)
    text = r.stdout + r.stderr
    assert r.returncode == 0 and os.path.isfile(out), text[-1500:]
    return text


def seg_dist(a, b):
    def pt(s, px, py):
        dx, dy = s[2] - s[0], s[3] - s[1]
        l2 = dx * dx + dy * dy
        t = max(0.0, min(1.0, ((px - s[0]) * dx + (py - s[1]) * dy) / l2)) if l2 > 1e-12 else 0.0
        return math.hypot(px - (s[0] + t * dx), py - (s[1] + t * dy))
    return min(pt(b, a[0], a[1]), pt(b, a[2], a[3]), pt(a, b[0], b[1]), pt(a, b[2], b[3]))


def sides(path):
    """{side: [(along-edge offset, depth, [stub segments])] sorted by pad offset}"""
    from kicad_parser import parse_kicad_pcb
    p = parse_kicad_pcb(path)
    out = {}
    for pad in p.footprints['U1'].pads:
        segs = [(s.start_x, s.start_y, s.end_x, s.end_y) for s in p.segments if s.net_id == pad.net_id]
        assert segs, f"pad {pad.pad_number} has no stub"
        dx, dy = pad.global_x - CX, pad.global_y - CY
        if abs(dx) > abs(dy):
            key, ex, ey = ('R' if dx > 0 else 'L'), (1 if dx > 0 else -1), 0
        else:
            key, ex, ey = ('B' if dy > 0 else 'T'), 0, (1 if dy > 0 else -1)
        ends = [(x, y) for s in segs for x, y in ((s[0], s[1]), (s[2], s[3]))]
        tip = max(ends, key=lambda q: (q[0] - CX) * ex + (q[1] - CY) * ey)
        along = (tip[0] - CX) * abs(ey) + (tip[1] - CY) * abs(ex)
        depth = (tip[0] - CX) * ex + (tip[1] - CY) * ey
        pad_off = dx * abs(ey) + dy * abs(ex)
        out.setdefault(key, []).append((pad_off, along, depth, segs))
    for rows in out.values():
        rows.sort()
    return out


def main():
    verbose = '-v' in sys.argv
    from qfn_fanout.geometry import via_tip_pitch
    assert abs(via_tip_pitch(0.6, 0.2, 0.15, 0.1) - 0.6) < 1e-9
    assert abs(via_tip_pitch(0.6, 0.2, 0.15) - 0.55) < 1e-9
    assert abs(via_tip_pitch(0.45, 0.1, 0.1, 0.05) - 0.4) < 1e-9
    need = via_tip_pitch(VIA, TRACK, CLEAR, GRID)
    print(f"PASS via_tip_pitch: {need:g} mm for a {VIA} mm via beside a {TRACK} mm track at {CLEAR} mm")

    with tempfile.TemporaryDirectory() as wd:
        src = os.path.join(wd, 'qfn.kicad_pcb')
        open(src, 'w').write(board())
        from synth import with_partner_pads
        with_partner_pads(src, src, (81.5, 81.5), cols=4, pitch=0.8)

        off = os.path.join(wd, 'off.kicad_pcb')
        fan(src, off, False)
        gaps = [abs(b[1] - a[1]) for rows in sides(off).values() for a, b in zip(rows, rows[1:])]
        assert min(gaps) < need - 0.05, (
            f"CONTROL: the plain fan must end tips closer than {need:g} mm "
            f"(closest {min(gaps):.3f}), or nothing below is tested")
        print(f"PASS control: the plain fan's closest tips are {min(gaps):.2f} mm apart")

        on = os.path.join(wd, 'on.kicad_pcb')
        text = fan(src, on, True)
        if verbose:
            print(text)
        assert 'Via-ready tips' in text, text[-800:]
        for key, rows in sorted(sides(on).items()):
            assert len(rows) == N, (key, len(rows))
            gaps = [b[1] - a[1] for a, b in zip(rows, rows[1:])]
            assert all(abs(g) >= need - 1e-6 for g in gaps), (key, gaps)
            depths = {round(r[2], 4) for r in rows}
            assert len(depths) == 1, f"side {key}: tips end at {sorted(depths)}"
            for a, b in zip(rows, rows[1:]):
                d = min(seg_dist(s, t) for s in a[3] for t in b[3])
                assert d >= TRACK + CLEAR - 0.005, (key, a[0], b[0], d)
            print(f"PASS side {key}: {N} tips {min(abs(g) for g in gaps):.2f} mm apart at one depth, "
                  f"adjacent stubs clear")
    print("ALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
