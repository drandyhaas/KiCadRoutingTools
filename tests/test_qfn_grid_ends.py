#!/usr/bin/env python3
"""qfn_fanout ends every stub it can on the routing grid (qfn_fanout.geometry
escape).

One stub ending off the grid sends autoroute's whole board to the finer grid
(four times the cells): the decision after the fanouts reads the fanout's
JSON_SUMMARY.off_grid_ends. A stub cut back to its straight escape ended at the
pad's half length plus the extension out, which no grid line need pass through.

End to end on an in-repo QFN (pins on the 0.1 mm grid, the ends of their straight
escapes 0.025 mm off it): a track of another net laid across the escapes just
past the end of one pin's straight escape cuts its stub back. The stub then ends
ON the grid (the grid point nearest that end that clears, outside its pad), the
fanout names no off-grid end for it, it runs at multiples of 45 degrees and its
copper keeps the clearance from that track.
(tests/test_qfn_fan_at_45.py searches every way of single pins among random
obstacles.)

    python3 tests/test_qfn_grid_ends.py
"""
import json
import math
import os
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
    print(f"end to end, {REF} of an in-repo board, a track across one pin's escape")
    evidence(BOARD)
    with tempfile.TemporaryDirectory() as td:
        out0 = os.path.join(td, 'plain.kicad_pcb')
        r0, s0 = fanout(BOARD, out0)
        check("the plain fanout prints a summary", s0 is not None, r0.stdout[-300:] if s0 is None else '')
        if s0 is None:
            return
        pcb0 = parse(out0)
        # a pin escaping along y, on a grid column, the end of its straight escape off the grid and its stub going on past
        # it (qfn_fanout.py's default --extension)
        import routing_defaults
        pick = None
        for num, (q, chain) in sorted(stubs_of(pcb0).items(), key=lambda t: t[0]):
            a, end = chain[0], chain[-1]
            sgn = 1.0 if a.end_y > a.start_y else -1.0
            bend = q.global_y + sgn * (q.size_y / 2 + routing_defaults.QFN_EXTENSION)
            if q.size_y > q.size_x and on_grid(a.start_x) and not on_grid(bend) and (end.end_y - bend) * sgn > 0.3:
                pick = (num, q, a, sgn, bend)
                break
        check("a pin on a grid column with its straight escape's end off the grid", pick is not None)
        if pick is None:
            return
        num, q, a, sgn, bend = pick
        past = (math.floor(bend / GRID) + 1) * GRID if sgn > 0 else (math.ceil(bend / GRID) - 1) * GRID
        # the track leaves the grid point past that end its clearance, and nothing beyond it any room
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
        check(f"{name}: its stub ends on the grid, just past its pad", on_grid(end[0]) and on_grid(end[1])
              and 0 < (end[1] - q.global_y) * sgn - q.size_y / 2 <= GRID + 0.05, str(end))
        check(f"{name}: every piece at a multiple of 45 degrees", all(
            min(abs(c.end_x - c.start_x), abs(c.end_y - c.start_y),
                abs(abs(c.end_x - c.start_x) - abs(c.end_y - c.start_y))) < 1e-3 for c in chain))
        tr = [x for x in pcb.segments if x.net_id == other.net_id and abs(x.start_y - yt) < 1e-6]
        gap = min(seg_dist((c.start_x, c.start_y), (c.end_x, c.end_y), (t.start_x, t.start_y),
                           (t.end_x, t.end_y)) - c.width / 2 - t.width / 2 for c in chain for t in tr)
        check(f"{name}: its copper keeps the clearance from the track", gap >= CLEAR - 1e-6, f"{gap:.4f} mm")


def main():
    test_end_to_end()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: qfn grid ends")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
