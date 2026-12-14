#!/usr/bin/env python3
"""STACKED TWINS JOINED IN THE BODY (qfn_fanout's lattice method; awx/lattice_array.py plan_twin_joins, twin_joins,
twin_lane_owner, lane_dest_pads; awx/lattice_qfn.py's body ban).

  python3 tests/test_qfn_lattice_twin_joins.py

The board: a 0.5 mm 32-pin quad part on the front and the same part on the back at the same place, turned a face round
(pin n of each on perpendicular faces), every net on both, each signal net also going to a test point round the board
(test_qfn_lattice_stacked_twin's ALTERNATE board). `qfn_fanout.py --method lattice` on the front part, then on the back:

1. JOINS: the front part's step joins its twin's pins in the body -- a third of the shared signal nets at least (the
   twin turned a face round, not mirrored, puts every crossing of two pins' axes on one of two diagonals), each by one via
   inside both parts' rows, a track from each pin's pad on that pin's layer to it -- and says so (fanout_paths'
   twin_joins).
2. ONE LANE: a joined net leaves the two parts by one lane at most -- from one of its two pins, never both.
3. THE BODY IS THE JOINS': no track of a shared signal net not joined there -- a lane -- runs inside the body, on either
   layer, after both steps (the supply copper of the parts' ground pins aside).
4. CLEAN: both steps' copper clears the board (check_drc), and every lane of both parts is out.
5. TODAY'S BEHAVIOUR WHERE THE TWIN WAS FANNED FIRST: the back part fanned by the stub fanout, the front part's
   lattice lays no join.
Cases 1-3 fail on the code before the rule (no join; both pins of every net laned out).
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402
import test_qfn_lattice_stacked_twin as ST  # noqa: E402

QFN = os.path.join(ROOT, 'py_router', 'qfn_fanout.py')
FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def fanout(board, out, ref, method='lattice'):
    """qfn_fanout.py on part `ref` of `board` -> `out`: its JSON_SUMMARY"""
    clr, trk, via, drill = ST.ALT
    argv = [sys.executable, '-X', 'utf8', QFN, board, '--output', out, '--component', ref, '--method', method,
            '--clearance', str(clr), '--width', str(trk), '--via-size', str(via), '--via-drill', str(drill)]
    r = run_utils.check(argv, accept=True)
    run_utils.evidence(out, f'{ref}\'s fanout board')
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')), None)
    ok(f'{os.path.basename(out)}: a JSON_SUMMARY', line is not None, r.stdout[-300:])
    return json.loads(line[len('JSON_SUMMARY: '):]) if line else {}


def on_pad(p, x, y):
    return abs(x - p.global_x) <= p.size_x / 2 + 1e-3 and abs(y - p.global_y) <= p.size_y / 2 + 1e-3


def joined_through_via(pcb, net, pa, pb, body):
    """pins pa and pb of `net` joined by its copper inside the body (and on the two pads), one via of it there: the
    via, else None"""
    x0, y0, x1, y1 = body
    vias = [v for v in pcb.vias if v.net_id == net and x0 < v.x < x1 and y0 < v.y < y1]
    if len(vias) != 1:
        return None
    v = vias[0]
    segs = [s for s in pcb.segments if s.net_id == net]
    # (union-find over the net's track ends, the via and the two pads)
    parent = {}

    def f(a):
        while parent.setdefault(a, a) != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def u(a, b):
        parent[f(a)] = f(b)

    def key(x, y):
        return (round(x, 3), round(y, 3))
    for s in segs:
        a, b = key(s.start_x, s.start_y), key(s.end_x, s.end_y)
        u(('L', s.layer, a), ('L', s.layer, b))
        for x, y, k in ((s.start_x, s.start_y, a), (s.end_x, s.end_y, b)):
            if s.layer == 'F.Cu' and on_pad(pa, x, y):
                u(('L', s.layer, k), 'pa')
            if s.layer == 'B.Cu' and on_pad(pb, x, y):
                u(('L', s.layer, k), 'pb')
            if abs(x - v.x) < 1e-3 and abs(y - v.y) < 1e-3:
                u(('L', s.layer, k), 'via')
    return v if f('pa') == f('via') == f('pb') else None


def leaves_out(pcb, p, face):
    """whether a track of pin p's net leaves its pad outward, past the pad's outer end (face: the pin's face)"""
    nx, ny = {'N': (0, -1), 'S': (0, 1), 'W': (-1, 0), 'E': (1, 0)}[face]
    outer = (p.global_x * nx + p.global_y * ny) + (p.size_x if nx else p.size_y) / 2
    for s in pcb.segments:
        if s.net_id != p.net_id:
            continue
        for (xa, ya), (xb, yb) in (((s.start_x, s.start_y), (s.end_x, s.end_y)), ((s.end_x, s.end_y), (s.start_x, s.start_y))):
            if on_pad(p, xa, ya) and xb * nx + yb * ny > outer + 1e-3:
                return True
    return False


def face(p):
    """a pin's face of the fixture's quad parts, both centred on (30, 30)"""
    dx, dy = p.global_x - 30.0, p.global_y - 30.0
    return ('E' if dx > 0 else 'W') if abs(dx) > abs(dy) else ('S' if dy > 0 else 'N')


def main():
    with tempfile.TemporaryDirectory(prefix='twin_joins_') as td:
        return run(td)


def run(td):
    import shapely
    alt = os.path.join(td, 'alt.kicad_pcb')
    ST.alternate_board(alt)
    o1, o2 = os.path.join(td, 'u1.kicad_pcb'), os.path.join(td, 'u1_u2.kicad_pcb')
    j1 = fanout(alt, o1, 'U1')
    j2 = fanout(o1, o2, 'U2')
    p0, p2 = ST.parse(alt), ST.parse(o2)
    # (the shared signal nets, each pin's face, and the body inside both parts' rows -- read here off the fixture)
    sh = {}
    for n in p0.nets:
        pa = [p for p in p0.footprints['U1'].pads if p.net_id == n]
        pb = [p for p in p0.footprints['U2'].pads if p.net_id == n]
        if len(pa) == 1 and len(pb) == 1:
            sh[n] = (pa[0], face(pa[0]), pb[0], face(pb[0]))
    inner = min(abs(p.global_x - 30.0) - p.size_x / 2 for p in p0.footprints['U1'].pads if p.size_x > p.size_y)
    body = (30.0 - inner, 30.0 - inner, 30.0 + inner, 30.0 + inner)
    ok('the two parts share 28 signal nets, and a body inside both parts\' rows', len(sh) == 28 and body is not None,
       f'{len(sh)} shared, body {body}')

    print('1. joins')
    tj = ((j1.get('fanout_paths') or {}).get('U1') or {}).get('twin_joins') or {}
    said = tj.get('U2') or []
    ok('the front part\'s step says it joined its twin\'s pins (fanout_paths twin_joins)', len(said) >= 8,
       f'{len(said)} said: {tj}')
    names = {n: p0.nets[n].name for n in sh}
    joined = {}
    for n, (pa, fa, pb, fb) in sh.items():
        v = joined_through_via(p2, n, pa, pb, body)
        if v is not None:
            joined[n] = v
    ok('each net it names is joined by one via in the body, a track from each pin on its pads\' layer',
       sorted(names[n] for n in joined) == sorted(said), f'joined {sorted(names[n] for n in joined)} said {sorted(said)}')

    print('2. one lane')
    both = []
    for n in joined:
        pa, fa, pb, fb = sh[n]
        if leaves_out(p2, pa, fa) and leaves_out(p2, pb, fb):
            both.append(names[n])
    ok('no joined net leaves by both its pins', not both, f'{len(both)}: {both[:6]}')
    none_ = [names[n] for n in joined
             if not (leaves_out(p2, sh[n][0], sh[n][1]) or leaves_out(p2, sh[n][2], sh[n][3]))]
    ok('every joined net (each has a test point) leaves by one of its pins', not none_, f'{none_[:6]}')
    lanes = (j1['fanout_paths']['U1']['lanes'], j2['fanout_paths']['U2']['lanes'])
    ok('the two parts lay one lane a joined net, both a net not joined', sum(lanes) == len(joined) + 2 * (len(sh) - len(joined)),
       f'lanes {lanes}, joined {len(joined)} of {len(sh)}')

    print('3. the body')
    box = shapely.box(*body)
    stray = [f'{names.get(s.net_id, s.net_id)} on {s.layer}' for s in p2.segments
             if s.net_id in sh and s.net_id not in joined and box.intersection(shapely.LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)])).length > 1e-3]
    ok('no track of a net not joined there runs inside the body', not stray, f'{len(stray)}: {stray[:6]}')

    print('4. clean')
    from check_drc import run_drc
    with contextlib.redirect_stdout(io.StringIO()):
        rows = run_drc(o2, clearance=ST.ALT[0], quiet=True, max_print=0, print_summary=False)
    bad = [r for r in rows if not r.get('accepted')]
    ok('both steps\' copper clears the board (check_drc)', not bad, f'{len(bad)}: {bad[:3]}')
    nw = (j1['fanout_paths']['U1'].get('no_way'), j2['fanout_paths']['U2'].get('no_way'))
    ok('every lane of both parts out', not nw[0] and not nw[1], f'{nw}')

    print('5. the twin fanned first')
    s1, s2 = os.path.join(td, 's_u2.kicad_pcb'), os.path.join(td, 's_u2_u1.kicad_pcb')
    fanout(alt, s1, 'U2', method='stubs')
    j3 = fanout(s1, s2, 'U1')
    ok('the front part lays no join with a twin the stub fanout fanned before',
       not ((j3.get('fanout_paths') or {}).get('U1') or {}).get('twin_joins'), f'{(j3.get("fanout_paths") or {}).get("U1")}')
    ps = ST.parse(s2)
    ok('...and no via of a shared net in the body',
       not [v for v in ps.vias if v.net_id in sh and body[0] < v.x < body[2] and body[1] < v.y < body[3]
            and not any(abs(v.x - w.x) < 1e-3 and abs(v.y - w.y) < 1e-3 for w in ST.parse(s1).vias)])
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
