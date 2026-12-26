#!/usr/bin/env python3
"""THE LATTICE'S LANE ENDS ON THE ROUTE'S GRID, and autoroute's grid read off the board.

The lattice runs on a lattice of its part's own pitch, so its lanes end off the route's grid; the route reaches such
an end only by a connector from the grid point beside it, and autoroute, finding one, routes the whole board on its
finer grid. The stub fanout ends its stubs on --grid-step and says which it could not (JSON_SUMMARY off_grid_ends);
the lattice did neither, and autoroute read a fanout that said nothing as one whose escapes end off the grid.

1. A 0.5 mm QFN-32 on four layers (tests/stress/qfn_synth), its pins off the 0.1 mm grid along their rows: the lattice
   lays the part, every end of the copper it laid that no other copper of its net meets (qfn_fanout.copper_tips) is
   on the 0.1 mm grid or named in off_grid_ends, the summary says off_grid_ends (as the stub fanout does) and how many
   ends it moved, no track longer than a grid step slants, and the board is DRC-clean at the step's clearance. The
   witness: the step with no grid step leaves the ends where the lattice ran them -- off the grid. And no track slants
   where every second pad of a row stands 0.03 mm off its even pitch, as on a part drawn on another grid: a lane
   starts on its own pad's line and steps onto the lattice's inside the pad.
2. A pair left to the route as two stubs cut flush keeps them flush: on the pair bench every such pair's two ends
   stand at one depth along their way out, on the grid.
3. Lanes laid a clearance apart that leave SIDEWAYS, all off the grid by the same hair (_grid_tips itself, no lattice
   run): side by side their steps at 45 degrees stand nearer than the lanes, and every one of them was refused. Bundles
   of 2 to 12 in the four directions, free, beside a track that shuts them in on one side, between two at their ends,
   and with a pair among them: every end on the grid, every piece at a multiple of 45 degrees, no two lanes nearer than
   they were laid.
4. autoroute's grid is read off the board each fanout wrote, whatever it says (autoroute.fanout_tips_off_grid, run_plan
   with a scripted chain whose fanout writes real boards): a fanout whose summary says nothing of its ends, its ends
   on the grid, routes the board on the coarse grid -- before, the board went to the fine one ("no fanout says where
   its escapes end"); a fanout whose summary says every end is on the grid, one end off it on its board, routes it on
   the fine grid, the end named. A fanout nothing was wanted of leaves the board on the coarse grid: every net on the
   part a plane's (it asks for no net and escapes none), or every pin with its way on the board already (it counts
   their nets as escaped and lays nothing) -- both were read as a fanout that failed. One that failed, no net of those
   asked escaped, still routes the board on the fine grid.

    python3 tests/test_qfn_lattice_grid_tips.py
"""
import contextlib
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS = []
QFN = os.path.join(ROOT, 'py_router', 'qfn_fanout.py')
GRID = 0.1


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def bench(td, family, seed=0):
    raw = os.path.join(td, f'{family}.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                    '--family', family, '--order', 'shuffle', '--seed', str(seed), '--fill', '0.5'],
                   check=True, capture_output=True)
    run_utils.evidence(raw, f'the generated {family} bench')
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        return raw, json.load(fh)


def fanout(board, out, spec, *extra):
    argv = [sys.executable, '-X', 'utf8', QFN, board, '--output', out, '--component', spec['ref'], '--method', 'lattice',
            '--clearance', str(spec['clearance']), '--width', str(spec['track']), '--via-size', str(spec['via']),
            '--via-drill', str(spec['drill'])] + list(extra)
    r = run_utils.check(argv, accept=True)
    run_utils.evidence(out, 'the fanout\'s board')
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')), None)
    ok(f'{os.path.basename(out)}: a JSON_SUMMARY', line is not None, r.stdout[-300:])
    return json.loads(line[len('JSON_SUMMARY: '):]) if line else {}


def on_grid(pt, g=GRID):
    return all(abs(v / g - round(v / g)) < 1e-6 for v in pt)


def new_tips(before, after):
    """(the board after, the TIPS of the copper it carries that `before` does not: [(segment, (x, y))], each end of
    such a track that no other copper of its net meets on its layer -- another track's end or run, a via, a pad).
    The test's own reading, not the engine's"""
    from check_connected import _point_in_pad
    pa, pb = parse(before), parse(after)
    had = {(s.layer, s.net_id, round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4))
           for s in pa.segments}
    new = [s for s in pb.segments
           if (s.layer, s.net_id, round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4)) not in had]

    def dist(o, x, y):
        dx, dy = o.end_x - o.start_x, o.end_y - o.start_y
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 < 1e-18 else max(0.0, min(1.0, ((x - o.start_x) * dx + (y - o.start_y) * dy) / L2))
        return math.hypot(x - o.start_x - t * dx, y - o.start_y - t * dy)
    out = []
    for s in new:
        for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            if any(o is not s and o.net_id == s.net_id and o.layer == s.layer and dist(o, x, y) < 1e-4
                   for o in pb.segments):
                continue
            if any(v.net_id == s.net_id and math.hypot(v.x - x, v.y - y) <= v.size / 2 for v in pb.vias):
                continue
            if any(p.net_id == s.net_id and (s.layer in p.layers or '*.Cu' in p.layers) and _point_in_pad(x, y, p, 1e-4)
                   for fp in pb.footprints.values() for p in fp.pads):
                continue
            out.append((s, (x, y)))
    return pb, out


def names(pb, tips, ref):
    """each tip's pad on `ref` ('REF.PAD'), the pad of its net nearest it"""
    out = []
    for s, (x, y) in tips:
        p = min((q for q in pb.footprints[ref].pads if q.net_id == s.net_id),
                key=lambda q: math.hypot(q.global_x - x, q.global_y - y), default=None)
        out.append(f'{ref}.{p.pad_number}' if p is not None else pb.nets[s.net_id].name)
    return out


def drc(board, clearance):
    from check_drc import run_drc
    with contextlib.redirect_stdout(io.StringIO()):
        rows = run_drc(board, clearance=clearance, quiet=True, max_print=0, print_summary=False)
    return [r for r in rows if not r.get('accepted')]


def slanted(before, after):
    """the tracks `after` has beyond `before`, longer than a grid step, at no multiple of 45 degrees"""
    from geometry_utils import odd_angle_tracks
    return [(round(d, 3), round(off, 4), s.layer, (s.start_x, s.start_y), (s.end_x, s.end_y))
            for d, off, s in odd_angle_tracks(parse(after), GRID, aside=1e-4, before=parse(before))]


def uneven(raw, by=0.03):
    """RAW's part with every second pad of a row moved BY along it, the board beside it"""
    def moved(m):
        x, y = float(m.group(3)), float(m.group(4))
        if int(m.group(2)) % 2 == 0:
            x, y = (x, y + by) if abs(x) > abs(y) else (x + by, y)
        return f'{m.group(1)}{m.group(2)}" smd rect (at {x:g} {y:g})'
    with open(raw) as fh:
        text, n = re.subn(r'(\(pad ")(\d+)" smd rect \(at (-?[\d.]+) (-?[\d.]+)\)', moved, fh.read())
    assert n >= 32, n
    out = raw[:-len('.kicad_pcb')] + '_uneven.kicad_pcb'
    with open(out, 'w') as fh:
        fh.write(text)
    if os.path.exists(raw[:-len('pcb')] + 'pro'):
        shutil.copy(raw[:-len('pcb')] + 'pro', out[:-len('pcb')] + 'pro')
    return out


def lane_ends(td):
    print('1. the lattice ends its lanes on the grid and says which it could not')
    raw, spec = bench(td, 'q32p5L4')
    ref = spec['ref']
    pcb = parse(raw)
    ok('the bench\'s pins stand off the grid along their rows',
       any(not on_grid((p.global_x, p.global_y)) for p in pcb.footprints[ref].pads if p.net_id))
    out = os.path.join(td, 'grid.kicad_pcb')
    js = fanout(raw, out, spec, '--grid-step', str(GRID))
    r = (js.get('fanout_paths') or {}).get(ref) or {}
    ok('the lattice laid the part', r.get('path', '').startswith('lattice'), r.get('path'))
    ok('the summary says off_grid_ends, as the stub fanout\'s does', isinstance(js.get('off_grid_ends'), list),
       sorted(js))
    pb, tips = new_tips(raw, out)
    off = names(pb, [t for t in tips if not on_grid(t[1])], ref)
    ok('every tip of the copper laid on the grid, or named', tips and set(off) <= set(js.get('off_grid_ends') or ()),
       (len(tips), off, js.get('off_grid_ends')))
    ok('...most of them on it', tips and len(off) * 4 <= len(tips), (len(off), len(tips)))
    g = r.get('grid_ends') or {}
    ok('the part\'s record says how many ends it moved onto the grid', g.get('grid_step') == GRID and g.get('moved', 0) > 0, g)
    bad = drc(out, spec['clearance'])
    ok('DRC-clean at the step\'s clearance', not bad, [(b.get('type'), b.get('message', '')[:80]) for b in bad[:4]])
    ok('no track of it slants', not slanted(raw, out), slanted(raw, out)[:4])
    out0 = os.path.join(td, 'nogrid.kicad_pcb')
    js0 = fanout(raw, out0, spec, '--grid-step', '0')
    _pb0, tips0 = new_tips(raw, out0)
    ok('witness: with no grid step the lattice\'s ends stand off the grid', 'off_grid_ends' not in js0
       and sum(1 for t in tips0 if not on_grid(t[1])) > len(off), (len(tips0), js0.get('off_grid_ends')))


def uneven_rows(td):
    print('   a part whose pads alternate about their pitch')
    raw, spec = bench(td, 'q32p5L4', seed=1)
    raw, out = uneven(raw), os.path.join(td, 'uneven_out.kicad_pcb')
    js = fanout(raw, out, spec, '--grid-step', str(GRID))
    r = (js.get('fanout_paths') or {}).get(spec['ref']) or {}
    ok('the lattice lays it', r.get('path', '').startswith('lattice'), r)
    ok('no track of it slants', not slanted(raw, out), slanted(raw, out)[:4])
    ok('every end on the grid', js.get('off_grid_ends') == [], js.get('off_grid_ends'))
    bad = drc(out, spec['clearance'])
    ok('DRC-clean at the step\'s clearance', not bad, [(b.get('type'), b.get('message', '')[:80]) for b in bad[:4]])


def pairs_flush(td):
    print('2. a pair left to the route as two stubs cut flush stays flush')
    raw, spec = bench(td, 'q32p5dp', seed=1)
    ref = spec['ref']
    out = os.path.join(td, 'pairs.kicad_pcb')
    js = fanout(raw, out, spec, '--grid-step', str(GRID))
    r = (js.get('fanout_paths') or {}).get(ref) or {}
    left = r.get('pairs_left_to_route') or []
    ok('the bench leaves pairs to the route', left, r)
    pb, tips = new_tips(raw, out)
    by = {}
    for s, pt in tips:
        by.setdefault(pb.nets[s.net_id].name, []).append((s, pt))
    pads = {p.net_name: p for p in pb.footprints[ref].pads if p.net_id}
    flush = 0
    for nm in left:
        a, b = nm.split('/')
        if len(by.get(a, ())) != 1 or len(by.get(b, ())) != 1:
            continue
        (sa, ta), (sb, tb) = by[a][0], by[b][0]
        pa, pb_ = pads[a], pads[b]
        # (the way out: from the pad's middle to its tip, the larger axis)
        ua = (ta[0] - pa.global_x, ta[1] - pa.global_y)
        ax = 0 if abs(ua[0]) >= abs(ua[1]) else 1
        ub = (tb[0] - pb_.global_x, tb[1] - pb_.global_y)
        if (0 if abs(ub[0]) >= abs(ub[1]) else 1) != ax:
            continue
        # (a pair cut flush: its pads' middles at one depth, the two stubs as long)
        if abs((pa.global_x, pa.global_y)[ax] - (pb_.global_x, pb_.global_y)[ax]) > 1e-6:
            continue
        laid = abs(ua[ax]) - abs(ub[ax])
        if abs(ta[ax] - tb[ax]) < 1e-6:
            flush += 1
            ok(f'{nm}: its two ends at one depth, on the grid', on_grid(ta) and on_grid(tb), (ta, tb))
        elif abs(laid) > 1e-6:
            # (a pair whose legs must cross, each cut at its own first bend: not flush by design)
            continue
    ok('...a flush pair among them', flush > 0, (left, {k: v[0][1] for k, v in by.items() if k in str(left)}))


class Chain:
    """run_plan's chain, scripted: every step writes its board -- a copy of the one before, the fanout's that copy and
    one track of the part's net (TIP: its end; None: no track) -- and the fanout says SAID of its ends (None: nothing)
    and COUNTS of its nets"""

    def __init__(self, src, work, ref, tip, said, counts):
        import autoroute as AP
        self.__class__ = type('Scripted', (Chain, AP.ChainEvents), {})
        self.cur, self.calls, self.steps, self.frame = src, [], [], None
        self.work, self.baseline, self.env = work, None, {}
        self.ref, self.tip, self.said, self.counts = ref, tip, said, counts

    def run(self, kind, args, tag, parent=None, hold=False):
        from copy_board import copy_board
        self.end_step()
        self.calls.append((kind, tag, list(args), parent))
        self.steps.append({'tag': tag, 'ok': True, 'result': 'ran'})
        out = os.path.join(self.work, f'{tag}.kicad_pcb')
        if kind == 'qfn' and self.tip is None:
            with contextlib.redirect_stdout(io.StringIO()):
                copy_board(self.cur, out)
            s = dict(self.counts)
        elif kind == 'qfn':
            from kicad_writer import add_tracks_and_vias_to_pcb
            pcb = parse(self.cur)
            p = next(q for q in pcb.footprints[self.ref].pads if q.net_id and len(pcb.nets[q.net_id].pads) > 1)
            tr = [{'start': (p.global_x, p.global_y), 'end': self.tip(p), 'width': 0.1, 'layer': 'F.Cu',
                   'net_id': p.net_id}]
            with contextlib.redirect_stdout(io.StringIO()):
                add_tracks_and_vias_to_pcb(self.cur, out, tr, [], [],
                                           net_id_to_name={i: n.name for i, n in pcb.nets.items()})
            s = dict(self.counts)
            if self.said is not None:
                s['off_grid_ends'] = list(self.said)
        else:
            with contextlib.redirect_stdout(io.StringIO()):
                copy_board(self.cur, out)
            s = {'escaped': 10, 'failed': 0} if kind == 'bga' else {}
        return out, s, {}

    def accept(self, out):
        if out:
            self.cur = out

    def grade(self, board):
        return {'open': 0, 'drc': 0, 'open_nets': []}

    def drc_nets(self, board):
        return set()

    def check_drc(self, board):
        return {'violations': 0, 'items': []}


def bundle(n, turn, hair, walls=(), pairs=()):
    """N lanes 0.2 mm apart (0.1 mm wide, 0.1 mm clearance), each up from its pin and then out sideways, turned by TURN
    quarter turns, their ends off the grid by HAIR; WALLS: [(side, from, to)] tracks of another net along them, a
    clearance beside the first lane (side -1) or the last (+1), between two places along the lanes, their end at 0.
    (what _grid_tips makes of them: its tracks, the ends it names, how many it moved; the tracks laid; the walls')"""
    import types

    import qfn_fanout
    from kicad_parser import BoardInfo, Footprint, Segment
    from qfn_fanout.lattice_method import _grid_tips
    from synth import make_net, make_pad, make_pcb

    def at(x, y):
        for _ in range(turn):
            x, y = -y, x
        return (round(100 + x + hair[0], 6), round(50 + y + hair[1], 6))
    lanes, pads, x0, y0 = [], [], -3.0, 1.0
    for k in range(n):
        x, y = 0.5 * k, y0 + 0.2 * k
        way = [at(x, 0.0), at(x, y), at(x0, y)]
        lanes += [dict(start=a, end=b, width=0.1, layer='F.Cu', net_id=k + 1) for a, b in zip(way, way[1:])]
        pads.append(make_pad(k + 1, *way[0], num=str(k + 1), ref='U1', size_x=0.3, size_y=0.3))
    segs = []
    for side, a, b in walls:
        y = y0 - 0.2 if side < 0 else y0 + 0.2 * n
        (xa, ya), (xb, yb) = at(x0 + a, y), at(x0 + b, y)
        segs.append(Segment(xa, ya, xb, yb, 0.1, 'F.Cu', n + 1))
    board = make_pcb(nets={k: make_net(k, f'N{k}') for k in range(1, n + 2)}, segments=segs,
                     footprints={'U1': Footprint(reference='U1', footprint_name='row', x=0.0, y=0.0, rotation=0.0,
                                                 layer='F.Cu', pads=pads)},
                     board_info=BoardInfo(layers={0: 'F.Cu', 31: 'B.Cu'}, copper_layers=['F.Cu', 'B.Cu'],
                                          board_bounds=(60, 10, 140, 90)))
    ctx = types.SimpleNamespace(a={'grid_step': GRID}, QF=qfn_fanout, h2h=0.2, edge=0.0, rules=None)
    out, left, moved = _grid_tips(ctx, board, ['U1'], lanes, [], lambda _net: 0.1, pairs=pairs)
    return out, left, moved, lanes, segs


def bundles():
    print('3. lanes a clearance apart that leave sideways, all off the grid by one hair')
    from geometry_utils import off_eight_directions, segment_to_segment_distance as gap
    ends = lambda t: (*t['start'], *t['end'])
    along = lambda a, b: [(-1, a, b), (1, a, b)]
    for what, walls, pairs in (('free', (), ()), ('a track beside the first', ((-1, -2.0, 2.6),), ()),
                               ('a track beside the last', ((1, -2.0, 2.6),), ()),
                               ('between two tracks at their ends', along(-2.0, 0.6), ()), ('a pair among them', (), ((1, 2),))):
        bad = []
        for n, turns in ((2, 4), (3, 4), (6, 2), (12, 1)):
            for turn in range(turns):
                for hair in ((0.035, 0.033), (-0.04, 0.05), (0.013, -0.005)):
                    out, left, moved, was, wall = bundle(n, turn, hair, walls, pairs)
                    seen = f'{n} lanes, turned by {turn}, off by {hair}'
                    first = {t['net_id']: t['start'] for t in reversed(was)}
                    last = {t['net_id']: [x for x in out if x['net_id'] == t['net_id']] for t in was}
                    tips = {k: [p for x in ts for p in (x['start'], x['end'])
                                if p != first[k] and sum(p in (y['start'], y['end']) for y in ts) == 1] for k, ts in last.items()}
                    if left or moved != n:
                        bad.append((seen, 'left off the grid', left))
                    elif any(len(v) != 1 or not on_grid(v[0]) for v in tips.values()):
                        bad.append((seen, 'a lane broken or its end off the grid', tips))
                    elif any(off_eight_directions(t['end'][0] - t['start'][0], t['end'][1] - t['start'][1]) > 2e-6 for t in out):
                        bad.append((seen, 'a piece at another angle'))
                    elif any(gap(*ends(a), *ends(b)) < 0.2 - 1e-5 for i, a in enumerate(out) for b in out[:i] if a['net_id'] != b['net_id']) \
                            or any(gap(*ends(a), s.start_x, s.start_y, s.end_x, s.end_y) < 0.2 - 1e-5 for a in out for s in wall):
                        bad.append((seen, 'nearer than they were laid'))
        ok(f'{what}: every end on the grid, at 45 degrees, as far apart as laid', not bad, (len(bad), bad[:2]))


def route_grid(td):
    print('4. autoroute reads the fanout\'s ends off the board it wrote')
    import autoroute as AP
    raw, spec = bench(td, 'q32p5L4', seed=2)
    ref = spec['ref']
    with contextlib.redirect_stdout(io.StringIO()):
        a0 = AP.analyze(raw, bus_step=False)
    ok('the analysis fans the part out on the coarse grid, its ends to be read after',
       a0['grid'] == AP.GRID_COARSE and ref in (a0.get('lattice_parts') or ()), (a0['grid'], a0.get('lattice_parts')))

    def out_to(p, d):
        # (a point straight out of the pad, a millimetre and more past it, on or off the grid)
        c = pcbc.footprints[ref]
        dx, dy = p.global_x - c.x, p.global_y - c.y
        L = math.hypot(dx, dy)
        x, y = p.global_x + dx / L * 1.5, p.global_y + dy / L * 1.5
        return (round(round(x / GRID) * GRID + d, 6), round(round(y / GRID) * GRID + d, 6))
    pcbc = parse(raw)
    laid = {'requested': 10, 'escaped': 10, 'failed': 0}
    cases = [('its summary silent, every end on the grid', lambda p: out_to(p, 0.0), None, laid, AP.GRID_COARSE, ''),
             ('its summary says every end on the grid, one end off it on its board', lambda p: out_to(p, 0.03), [], laid,
              AP.GRID_FINE, f'{ref}.'),
             ('no net asked for, every one a plane\'s', None, None, {'requested': 0, 'escaped': 0, 'failed': 0},
              AP.GRID_COARSE, ''),
             ('every pin with its way on the board already, nothing laid', None, None, dict(laid, had_their_way=10),
              AP.GRID_COARSE, ''),
             ('a fanout that failed', None, None, {'requested': 10, 'escaped': 0, 'failed': 10}, AP.GRID_FINE,
              'left a board to read')]
    saved = (AP.Chain, AP.route_passes)
    try:
        for what, tip, said, counts, grid, why in cases:
            work = tempfile.mkdtemp(dir=td)
            a = json.loads(json.dumps(a0))
            a['parts'] = [tuple(x) for x in a['parts']]
            made = []
            AP.Chain = lambda *a_, **k_: (made.append(Chain(raw, work, ref, tip, said, counts)), made[-1])[1]
            AP.route_passes = lambda ch, *a_, **k_: (ch, ch.cur, None)
            with contextlib.redirect_stdout(io.StringIO()):
                ch, _final, _g = AP.run_plan(raw, 'out', a, work, effort_factor=2.0)
            said_ = [d for d in ch.decisions if d['tag'] == 'route']
            ok(f'{what}: the board routes on {grid:g} mm', a['grid'] == grid and said_,
               (a['grid'], said_[-1]['why'] if said_ else None))
            if why and said_:
                ok('...and says why', why in said_[-1]['why'], said_[-1]['why'])
            fan_ = [d for d in ch.decisions if d['tag'] == f'fanout_{ref}']
            if counts.get('had_their_way'):
                ok('...the fanout\'s line says how many had their way', '10 of them had their way already' in fan_[-1]['why'],
                   fan_[-1]['why'])
            shutil.rmtree(work, ignore_errors=True)
    finally:
        AP.Chain, AP.route_passes = saved


def main():
    with tempfile.TemporaryDirectory() as td:
        lane_ends(td)
        uneven_rows(td)
        pairs_flush(td)
        bundles()
        route_grid(td)
    if FAILS:
        print(f'FAILED: {len(FAILS)} check(s)')
        return 1
    print('PASS: the lattice\'s lane ends on the grid, autoroute\'s grid read off the board')
    return 0


if __name__ == '__main__':
    sys.exit(main())
