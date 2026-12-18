#!/usr/bin/env python3
"""A PAIR LEFT TO THE ROUTE SHIPS ITS LEGS' STRAIGHT STARTS ONLY (awx/qfn_lattice.py leave_pairs_to_route):
each leg's stub runs out of its pad along its pin's way out of the part and is cut at the leg's first bend -- never a
jog toward its mate, never the start of a crossing -- so the two stubs end side by side at the pins' spacing, pointing
the way the pins do, and the route after reads the pair's hand and attaches its legs from there.

  python3 tests/test_qfn_lattice_pair_stubs_straight.py

On the generated pair benches (tests/stress/qfn_synth, BENCHES), each laid by awx/qfn_lattice.py's lay_part at the
bench's sizes:
1. THE WITNESS: the legs as laid bend inside their stubs' reach -- cut by reach alone (the cut before), some pair's stub
   ends on a track that leaves its pin's way out.
2. THE FIX: every pair left to the route ships, for each leg, only tracks on the pads' layer along its pin's way out
   (collinear with it, pointing out of the part), one chain from its pad no longer than its stub's reach, no via; and
   the two legs' tips stand at the pins' own offset (side by side, the pins' order and spacing).
"""
import contextlib
import io
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests', 'stress', 'qfn_synth'), os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'),
                os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

BENCHES = ('q56p4dp/random/1', 'q32p5dp/random/0')
FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def off_axis(tracks, leg):
    """the tracks of a leg's stub that leave its pin's way out (not collinear with it, or pointing back into the part)"""
    dx, dy = leg['dir']
    bad = []
    for t in tracks:
        (x0, y0), (x1, y1) = t['start'], t['end']
        ln = math.hypot(x1 - x0, y1 - y0)
        if ln < 1e-9:
            continue
        # (each track read from its end nearer the pad)
        px, py = leg['pad']
        if math.hypot(x1 - px, y1 - py) < math.hypot(x0 - px, y0 - py):
            x0, y0, x1, y1 = x1, y1, x0, y0
        if abs((x1 - x0) * dy - (y1 - y0) * dx) > 1e-6 * ln or (x1 - x0) * dx + (y1 - y0) * dy <= 0.0:
            bad.append(((round(x0, 3), round(y0, 3)), (round(x1, 3), round(y1, 3))))
    return bad


def tip(tracks, leg):
    """the stub's far end from its pad (its pad's middle where it ships none)"""
    px, py = leg['pad']
    pts = [p for t in tracks for p in (t['start'], t['end'])]
    return max(pts, key=lambda p: math.hypot(p[0] - px, p[1] - py)) if pts else (px, py)


def main():
    import qfn_bench as QB
    import qfn_lattice as QL
    import lattice_array as RE
    witnessed = 0
    with tempfile.TemporaryDirectory(prefix='pair_straight_') as td:
        for b in BENCHES:
            print(f'{b}:')
            with contextlib.redirect_stdout(io.StringIO()):
                raw, spec = QB.build(b, td)
            run_utils.evidence(raw, 'the generated pair bench')
            pcb = parse(raw)
            ref = spec['ref']
            rows = sorted(r for r, fp in pcb.footprints.items() if r != ref and len(fp.pads) > 4 and RE.qfn_geometry(fp) is not None)
            sizes = dict(clearance=spec['clearance'], track_width=spec['track'], via_diameter=spec['via'], via_drill=spec['drill'])
            rules = QL.lattice_rules(sizes, QL.grid_for(pcb, ref), {})
            with contextlib.redirect_stdout(io.StringIO()):
                rep, cop = QL.lay_part(pcb, ref, rules, partners=rows or None, plan=True, log=lambda *a, **k: None)
            # (each leg's pin's way out of the part, read off the part's faces -- not off the lattice's own report)
            faces = RE.qfn_geometry(pcb.footprints[ref])['faces']
            way = {p.pad_number: RE._NRM[f] for f, ps in faces.items() for p in ps}
            legs = {k: dict(v, dir=list(way[v['pin']])) for k, v in (rep.get('legs') or {}).items()}
            pairs = {nm: v for nm, v in (rep.get('pairs') or {}).items() if len(v.get('nets') or []) == 2
                     and all(k in legs for k in v['nets']) and not QL.kept_as_laid(v)}
            ok(f'{b}: pairs left to the route', bool(pairs), sorted((rep.get('pairs') or {})))
            by = {}
            for t in cop['tracks']:
                by.setdefault(t['net_id'], []).append(t)
            # (1. the witness: the legs cut by reach alone)
            for nm, v in sorted(pairs.items()):
                for k in v['nets']:
                    old = QL._stub_of(by.get(legs[k]['net_id'], []), dict(legs[k], dir=None))
                    if off_axis(old, legs[k]):
                        witnessed += 1
            # (2. the fix)
            cop2, left = QL.leave_pairs_to_route(rep, {'tracks': list(cop['tracks']), 'vias': list(cop['vias'])})
            ok(f'{b}: every such pair left to the route', sorted(left) == sorted(pairs), (left, sorted(pairs)))
            by2, vias2 = {}, {}
            for t in cop2['tracks']:
                by2.setdefault(t['net_id'], []).append(t)
            for v_ in cop2['vias']:
                vias2[v_['net_id']] = vias2.get(v_['net_id'], 0) + 1
            for nm, v in sorted(pairs.items()):
                pn, nn = v['nets']
                tips = {}
                for k in (pn, nn):
                    leg, ts = legs[k], by2.get(legs[k]['net_id'], [])
                    ok(f'{b}: {k} ships no via', not vias2.get(leg['net_id']), vias2.get(leg['net_id']))
                    ok(f'{b}: {k}\'s stub stays on the pads\' layer', all(t['layer'] == leg['layer'] for t in ts),
                       sorted({t['layer'] for t in ts}))
                    bad = off_axis(ts, leg)
                    ok(f'{b}: {k}\'s stub runs straight out along its pin\'s way out', not bad, bad)
                    run = sum(math.hypot(t['end'][0] - t['start'][0], t['end'][1] - t['start'][1]) for t in ts)
                    ok(f'{b}: {k}\'s stub no longer than its reach ({leg["reach"]:.3f} mm)', run <= leg['reach'] + 1e-6, run)
                    tips[k] = tip(ts, leg)
                pp, np_ = legs[pn]['pad'], legs[nn]['pad']
                u = (np_[0] - pp[0], np_[1] - pp[1])
                d = (tips[nn][0] - tips[pn][0], tips[nn][1] - tips[pn][1])
                # (the tips side by side at the pins' offset: the offset between them across the pins' way out is the
                # pins' own)
                dx, dy = legs[pn]['dir']
                across = abs((d[0] - u[0]) * dy - (d[1] - u[1]) * dx)
                ok(f'{b}: {pn}/{nn} ends side by side at its pins\' spacing, in their order', across < 1e-6
                   and d[0] * u[0] + d[1] * u[1] > 0, (tips[pn], tips[nn], pp, np_))
        ok('the witness: some leg as laid bends inside its stub\'s reach (the stub cut by reach alone leaves its way out)',
           witnessed > 0, witnessed)
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
