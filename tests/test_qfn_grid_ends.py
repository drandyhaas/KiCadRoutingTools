#!/usr/bin/env python3
"""qfn_fanout ends every stub it can on the routing grid (qfn_fanout._grid_end).

One stub ending off the grid sends autoroute's whole board to the finer grid
(four times the cells): the decision after the fanouts reads the fanout's
JSON_SUMMARY.off_grid_ends. #446's snap walks a shortened fan inward only, and
a fan cut back to its bend ends at the bend, the pad's half length plus the
extension out, which no grid line need pass through. Checks:

1. _grid_end against a brute-force search over random ends, bases and
   blocked points: the point it returns is on the grid, at most one grid step
   from the end, its leg clears, it is not inside the pad, and no grid point
   that qualifies is nearer the end; None only when none qualifies.
2. End to end on an in-repo QFN (pins on the 0.1 mm grid, bends 0.025 mm off
   it): a track of another net laid across the escapes just past one pin's
   bend cuts that pin's fan back to the bend. The stub then ends ON the grid
   (the grid point nearest its bend that clears, outside its pad), the
   fanout names no off-grid end for it, and its copper keeps the clearance
   from that track. Before the fix the bend was the end, and the fanout named
   it off the grid.

    python3 tests/test_qfn_grid_ends.py
"""
import json
import math
import os
import random
import re
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import contextlib                                              # noqa: E402
import io                                                      # noqa: E402
import qfn_fanout                                              # noqa: E402
from kicad_parser import parse_kicad_pcb                       # noqa: E402
from run_utils import evidence                                 # noqa: E402

FAILS = []
BOARD = os.path.join(ROOT, 'kicad_files', 'haasoscope_pro_max_test.kicad_pcb')


def _fine_qfn(board):
    """the board's one fine-pitch four-sided part (autoroute's census): the part the test fans out"""
    import autoroute
    with contextlib.redirect_stdout(io.StringIO()):
        census = autoroute.fanout_census(parse_kicad_pcb(board))
    refs = [r for r, (t, p, _w) in census.items() if t == 'qfn' and p <= autoroute.GRID_FINE_PITCH]
    assert len(refs) == 1, refs
    return refs[0]


REF = _fine_qfn(BOARD)
GRID, WIDTH, CLEAR = 0.1, 0.1, 0.1


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ''))
    if not cond:
        FAILS.append(name)


def on_grid(v, g=GRID):
    return abs(v / g - round(v / g)) < 1e-6


def test_grid_end():
    print("_grid_end")
    fn = getattr(qfn_fanout, '_grid_end', None)
    if fn is None:
        check("qfn_fanout moves an off-grid end onto the grid (_grid_end)", False)
        return
    rnd = random.Random(7)
    bad = []
    for _ in range(3000):
        g = rnd.choice((0.05, 0.1, 0.2))
        end = (rnd.uniform(-3, 3), rnd.uniform(-3, 3))
        base = (end[0] + rnd.uniform(-0.6, 0.6), end[1] + rnd.uniform(-0.6, 0.6))
        pad = (base[0] + rnd.uniform(-0.3, 0.3), base[1] + rnd.uniform(-0.3, 0.3), rnd.uniform(0, 0.3))
        blocked = {(round(end[0] / g) + rnd.randint(-2, 2), round(end[1] / g) + rnd.randint(-2, 2))
                   for _k in range(rnd.randint(0, 6))}

        def clears(a, b):
            return (round(b[0] / g), round(b[1] / g)) not in blocked

        def inside(q):
            return abs(q[0] - pad[0]) <= pad[2] and abs(q[1] - pad[1]) <= pad[2]
        got = fn(base, end, g, clears, inside)
        best = None
        for i in range(math.floor(end[0] / g) - 2, math.floor(end[0] / g) + 4):
            for j in range(math.floor(end[1] / g) - 2, math.floor(end[1] / g) + 4):
                q = (i * g, j * g)
                d = math.hypot(q[0] - end[0], q[1] - end[1])
                if d > g + 1e-9 or inside(q) or math.hypot(q[0] - base[0], q[1] - base[1]) < 1e-9 \
                        or not clears(base, q):
                    continue
                if best is None or d < best - 1e-9:
                    best = d
        if best is None:
            if got is not None:
                bad.append(('none qualifies, got', got))
            continue
        if got is None:
            bad.append(('one qualifies, got None', end))
            continue
        d = math.hypot(got[0] - end[0], got[1] - end[1])
        if not (on_grid(got[0], g) and on_grid(got[1], g)) or d > g + 1e-9 or inside(got) \
                or not clears(base, got) or d > best + 1e-9:
            bad.append((got, end, d, best))
    check("on the grid, within a step, clear, out of the pad, the nearest such", not bad, str(bad[:3]))


def fanout(board, out):
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'qfn_fanout.py'),
                        board, '--component', REF, '--output', out, '--width', str(WIDTH),
                        '--clearance', str(CLEAR), '--grid-step', str(GRID), '--method', 'stubs'],
                       capture_output=True, text=True)
    m = re.search(r'^JSON_SUMMARY: (\{.*\})$', r.stdout, re.M)
    return r, (json.loads(m.group(1)) if m else None)


def parse(path):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def stubs_of(pcb):
    """{pad number: (pad, [its stub's segments, pad first])}"""
    out = {}
    for q in pcb.footprints[REF].pads:
        segs = [s for s in pcb.segments if s.net_id == q.net_id]
        first = [s for s in segs if math.hypot(s.start_x - q.global_x, s.start_y - q.global_y) < 1e-4]
        if not first:
            continue
        chain = [first[0]]
        while True:
            nxt = [s for s in segs if s not in chain
                   and math.hypot(s.start_x - chain[-1].end_x, s.start_y - chain[-1].end_y) < 1e-4]
            if not nxt:
                break
            chain.append(nxt[0])
        out[q.pad_number] = (q, chain)
    return out


def seg_dist(a, b, c, d):
    def pt(p, q, r):
        vx, vy = r[0] - q[0], r[1] - q[1]
        L2 = vx * vx + vy * vy
        u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - q[0]) * vx + (p[1] - q[1]) * vy) / L2))
        return math.hypot(p[0] - q[0] - u * vx, p[1] - q[1] - u * vy)
    return min(pt(a, c, d), pt(b, c, d), pt(c, a, b), pt(d, a, b))


def test_end_to_end():
    print(f"end to end, {REF} of an in-repo board, a track across one pin's escape past its bend")
    evidence(BOARD)
    with tempfile.TemporaryDirectory() as td:
        out0 = os.path.join(td, 'plain.kicad_pcb')
        r0, s0 = fanout(BOARD, out0)
        check("the plain fanout prints a summary", s0 is not None, r0.stdout[-300:] if s0 is None else '')
        if s0 is None:
            return
        pcb0 = parse(out0)
        # a pin escaping along y, on a grid column, whose bend is off the grid and whose fan leans away
        pick = None
        for num, (q, chain) in sorted(stubs_of(pcb0).items(), key=lambda t: t[0]):
            if len(chain) < 2:
                continue
            a = chain[0]
            if abs(a.end_x - a.start_x) < 1e-6 and on_grid(a.start_x) and not on_grid(a.end_y) \
                    and abs(chain[1].end_x - chain[1].start_x) > 0.2:
                pick = (num, q, a)
                break
        check("a pin on a grid column with its bend off the grid", pick is not None)
        if pick is None:
            return
        num, q, a = pick
        sgn = 1.0 if a.end_y > a.start_y else -1.0
        bend = a.end_y
        past = (math.floor(bend / GRID) + 1) * GRID if sgn > 0 else (math.ceil(bend / GRID) - 1) * GRID
        # the track leaves even the grid point past the bend its clearance, and no fan any room
        yt = past + sgn * (WIDTH + CLEAR + 0.005)
        other = next(n for i, n in pcb0.nets.items()
                     if i and n.name and all(p.component_ref != REF for p in n.pads))
        seg = (f'\t(segment (start {q.global_x - 0.5:.4f} {yt:.4f}) (end {q.global_x + 0.5:.4f} {yt:.4f}) '
               f'(width {WIDTH}) (layer "{a.layer}") (net {other.net_id}) (uuid "{uuid.uuid4()}"))\n')
        txt = open(BOARD, encoding='utf-8').read().rstrip()
        assert txt.endswith(')')
        board = os.path.join(td, 'crossed.kicad_pcb')
        with open(board, 'w', encoding='utf-8') as f:
            f.write(txt[:-1] + seg + ')\n')
        pro = os.path.splitext(BOARD)[0] + '.kicad_pro'
        if os.path.isfile(pro):
            with open(pro, encoding='utf-8') as fi, open(os.path.join(td, 'crossed.kicad_pro'), 'w',
                                                         encoding='utf-8') as fo:
                fo.write(fi.read())
        out = os.path.join(td, 'out.kicad_pcb')
        r, s = fanout(board, out)
        check("the crossed fanout prints a summary", s is not None, r.stdout[-300:] if s is None else '')
        if s is None:
            return
        name = f'{REF}.{num}'
        check(f"{name}: escaped as before", s.get('failed') == s0.get('failed'),
              f"{s.get('escaped')}/{s.get('requested')} vs {s0.get('escaped')}/{s0.get('requested')}")
        check(f"{name}: not named off the grid", name not in (s.get('off_grid_ends') or []),
              str(s.get('off_grid_ends')))
        pcb = parse(out)
        got = stubs_of(pcb).get(num)
        check(f"{name}: its stub is there", got is not None)
        if got is None:
            return
        _q, chain = got
        end = (chain[-1].end_x, chain[-1].end_y)
        check(f"{name}: its stub ends on the grid", on_grid(end[0]) and on_grid(end[1]), str(end))
        tr = [x for x in pcb.segments if x.net_id == other.net_id and abs(x.start_y - yt) < 1e-6]
        gap = min(seg_dist((c.start_x, c.start_y), (c.end_x, c.end_y), (t.start_x, t.start_y),
                           (t.end_x, t.end_y)) - c.width / 2 - t.width / 2 for c in chain for t in tr)
        check(f"{name}: its copper keeps the clearance from the track", gap >= CLEAR - 1e-6, f"{gap:.4f} mm")


def main():
    test_grid_end()
    test_end_to_end()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: qfn grid ends")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
