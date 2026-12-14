#!/usr/bin/env python3
"""A DIFF PAIR THE QFN LATTICE LAYS IS LEFT TO THE ROUTE (awx/qfn_lattice.py leave_pairs_to_route): the lattice lays the
pair's whole way -- the plan every other lane is laid round -- but ships only each leg's STUB, out of its pad on the
pads' layer as far as its straight start (its ball, then on to the fan's first row), no via, the two legs in their
pins' order; the route after couples the pair from there. A pair the lattice dived with its two vias side by side, its
legs not crossing, is kept as laid. Carried to the boundary, a pair's legs left route_diff no room in front of a near
destination, a hand it could not cross back, or crossed legs on vias it could not use.

  python3 tests/test_qfn_lattice_pair_stubs.py

On the generated pair bench q56p4dp/random/1 (tests/stress/qfn_synth, a 0.4 mm QFN-56 with four diff pairs), at the
bench's sizes:
1. awx/qfn_lattice.py: every pair but the one dived side by side ships its legs' stubs alone -- each leg's copper a
   chain out of its pad on the pads' layer no longer than its stub, no via of its net, the two legs' ends in their
   pins' order -- and its record says it was left to the route ('drawn' 'stubs', 'the coupled route from its pins');
   the pair dived side by side keeps its vias and its record says nothing of stubs.
2. qfn_fanout's lattice method (in this process): fanout_paths' pairs_left_to_route names the pairs left so, and the
   copper it returns for them is their stubs.
Fails before: the legs run on past their stubs to the lattice's boundary, on vias and other layers.
"""
import contextlib
import io
import json
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests', 'stress', 'qfn_synth'), os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'),
                os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

BENCH = 'q56p4dp/random/1'
FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def stub_reach(pcb, ref, rules):
    """{net name: (its pad, the pads' layer, its stub's reach)} for every leg of a pair both of whose nets are lanes of
    `ref` -- read off the part's lattice itself: the pad's middle to its ball, then on out to its face's first row of
    fan vias"""
    import lattice_qfn as LQ
    with contextlib.redirect_stdout(io.StringIO()):
        Q = LQ.QfnLanes(pcb, ref, list(pcb.board_info.copper_layers), rules, log=lambda *a, **k: None)
    R, out = Q.R, {}
    from list_nets import find_differential_pairs
    for pn, nn in find_differential_pairs(pcb):
        if pn not in Q.pad or nn not in Q.pad:
            continue
        for k in (pn, nn):
            p = Q.pad[k]
            b = R.xy(R.ball[p.pad_number])
            f = R.pin_face[p.pad_number]
            d = {'W': (-1, 0), 'E': (1, 0), 'N': (0, -1), 'S': (0, 1)}[f]
            reach = math.hypot(b[0] - p.global_x, b[1] - p.global_y) + max(
                0.0, R.geo['r0'][f] + R.fans[f][3] - abs((b[0] - R.c[0]) * d[0] + (b[1] - R.c[1]) * d[1]))
            out[k] = (p, R.pad_layer, reach)
    return out


def chain(tracks, start):
    """the length of the tracks (dicts or Segments: start/end, layer) as one chain from `start`; None where they are not
    one chain from it"""
    def ends(t):
        return ((round(t[0], 5), round(t[1], 5)), (round(t[2], 5), round(t[3], 5)))
    left = [ends(t) for t in tracks]
    cur, run = (round(start[0], 5), round(start[1], 5)), 0.0
    while left:
        nxt = [e for e in left if cur in e]
        if not nxt:
            return None, cur
        e = nxt[0]
        left.remove(e)
        far = e[1] if e[0] == cur else e[0]
        run += math.hypot(far[0] - cur[0], far[1] - cur[1])
        cur = far
    return run, cur


def check_stubs(what, legs, net_tracks, net_vias, pairs):
    """each pair of `pairs` [(P, N)]: its legs' copper (net name -> [(x0, y0, x1, y1, layer)], -> via count) the stubs"""
    for pn, nn in pairs:
        tips = {}
        for k in (pn, nn):
            pad, layer, reach = legs[k]
            ts = net_tracks.get(k, [])
            off = [t for t in ts if t[4] != layer]
            ok(f'{what}: {k} has no via', net_vias.get(k, 0) == 0, f'{net_vias.get(k, 0)} via(s)')
            ok(f'{what}: {k}\'s copper stays on the pads\' layer {layer}', not off, f'{len(off)} track(s) on {sorted({t[4] for t in off})}')
            run, tip = chain(ts, (pad.global_x, pad.global_y))
            ok(f'{what}: {k}\'s copper is one chain out of its pad', run is not None, f'breaks at {tip}')
            if run is not None:
                ok(f'{what}: {k} runs no further than its stub ({reach:.3f} mm)', run <= reach + 1e-3,
                   f'its copper runs {run:.3f} mm, {run - reach:.3f} mm past its stub')
            tips[k] = tip
        a, b = legs[pn][0], legs[nn][0]
        u = (b.global_x - a.global_x, b.global_y - a.global_y)
        d = (tips[nn][0] - tips[pn][0], tips[nn][1] - tips[pn][1])
        ok(f'{what}: {pn}/{nn} ends in its pins\' order', d[0] * u[0] + d[1] * u[1] > 0, (tips[pn], tips[nn]))


def main():
    import qfn_bench as QB
    import qfn_lattice
    with tempfile.TemporaryDirectory(prefix='pair_stubs_') as td:
        with contextlib.redirect_stdout(io.StringIO()):
            raw, spec = QB.build(BENCH, td)
        run_utils.evidence(raw, 'the generated pair bench')
        pcb = parse(raw)
        ref = spec['ref']
        sizes = dict(clearance=spec['clearance'], track_width=spec['track'], via_diameter=spec['via'], via_drill=spec['drill'])
        rules = qfn_lattice.lattice_rules(sizes, qfn_lattice.grid_for(pcb, ref), {})
        legs = stub_reach(pcb, ref, rules)
        ok('the bench\'s four pairs are lanes of the part', len(legs) == 8, sorted(legs))

        print('1. awx/qfn_lattice.py at the bench\'s sizes')
        out, js = os.path.join(td, 'lat.kicad_pcb'), os.path.join(td, 'lat.json')
        with contextlib.redirect_stdout(io.StringIO()) as buf:
            rc = qfn_lattice.main([raw, out, '--component', ref, '--clearance', str(spec['clearance']), '--track-width',
                                   str(spec['track']), '--via-size', str(spec['via']), '--via-drill', str(spec['drill']),
                                   '--json-out', js])
        ok('qfn_lattice exits 0', rc == 0, buf.getvalue()[-300:])
        run_utils.evidence(out, 'the lattice\'s board')
        with open(js) as fh:
            prs = json.load(fh)['parts'][ref]['pairs']
        kept = [tuple(v['nets']) for v in prs.values() if v.get('nets') and v.get('together') and v.get('vias') == 'side by side'
                and not v.get('crossed') and not v.get('legs_cross')]
        left = [tuple(v['nets']) for v in prs.values() if v.get('nets') and tuple(v['nets']) not in kept]
        ok('one pair dived with its vias side by side, its legs not crossing, the others not', len(kept) == 1 and len(left) == 3,
           {k: (v.get('vias'), v.get('crossed'), v.get('legs_cross')) for k, v in prs.items()})
        b = parse(out)
        name = {i: n.name for i, n in b.nets.items()}
        tracks, vias = {}, {}
        for s in b.segments:
            tracks.setdefault(name.get(s.net_id), []).append((s.start_x, s.start_y, s.end_x, s.end_y, s.layer))
        for v in b.vias:
            vias[name.get(v.net_id)] = vias.get(name.get(v.net_id), 0) + 1
        check_stubs('the lattice', legs, tracks, vias, left)
        for pn, nn in kept:
            ok(f'the lattice: {pn}/{nn}, dived side by side, keeps its vias', vias.get(pn, 0) == 1 and vias.get(nn, 0) == 1,
               (vias.get(pn), vias.get(nn)))
        for v in prs.values():
            if v.get('nets') and tuple(v['nets']) in left:
                ok(f'the lattice: {"/".join(v["nets"])}\'s record says it was left to the route',
                   v.get('drawn') == 'stubs' and 'the coupled route from its pins' in (v.get('left_to_route') or []),
                   (v.get('drawn'), v.get('left_to_route')))
            elif v.get('nets'):
                ok(f'the lattice: {"/".join(v["nets"])}\'s record says nothing of stubs', 'drawn' not in v, v.get('drawn'))

        print('2. qfn_fanout\'s lattice method at the bench\'s sizes')
        import qfn_fanout
        from qfn_fanout import lattice_method as LM
        board = parse(raw)
        with contextlib.redirect_stdout(io.StringIO()):
            got = qfn_fanout.generate_qfn_fanout(board.footprints[ref], board, method='lattice', clearance=spec['clearance'],
                                                 track_width=spec['track'], via_size=spec['via'], via_drill=spec['drill'])
        part = LM.LAST_PARTS.get(ref) or {}
        ok('the lattice laid the part', part.get('path') in ('lattice', 'lattice+stubs'), part.get('path'))
        named = part.get('pairs_left_to_route') or []
        ok('fanout_paths names the pairs left to the route', len(named) >= 1, part)
        mleft = [tuple(next(v['nets'] for v in prs.values() if v.get('nets') and '/'.join(v['nets']) == nm_)) for nm_ in named
                 if any(v.get('nets') and '/'.join(v['nets']) == nm_ for v in prs.values())]
        ok('...each a pair of the part', len(mleft) == len(named), named)
        ids = {n.name: i for i, n in board.nets.items()}
        rid = {i: n for n, i in ids.items()}
        tracks, vias = {}, {}
        for t in got[0]:
            st, en = t['start'], t['end']
            tracks.setdefault(rid.get(t['net_id']), []).append((st[0], st[1], en[0], en[1], t['layer']))
        for v in got[1]:
            vias[rid.get(v['net_id'])] = vias.get(rid.get(v['net_id']), 0) + 1
        check_stubs('the method', legs, tracks, vias, mleft)
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
