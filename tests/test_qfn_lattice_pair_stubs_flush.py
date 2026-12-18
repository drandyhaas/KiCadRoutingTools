#!/usr/bin/env python3
"""A PAIR LEFT TO THE ROUTE SHIPS ITS TWO STUBS FLUSH (awx/qfn_lattice.py leave_pairs_to_route, _flush): both legs are
cut at ONE depth along the pins' way out -- the shorter of the two straight starts, never inside the pads (a stub
shorter than its pad runs on to the pad's outer edge, a track wholly in its own pad) -- so the two ends stand abreast,
square to the way out, and the route after reads the pair's hand from a line across the pins, not a slanted one.

  python3 tests/test_qfn_lattice_pair_stubs_flush.py

1. THE WITNESS (a pair built here, its legs bending at different depths): each leg cut at its own first bend leaves
   the ends staggered; flush, both stubs end at the shorter leg's depth.
2. A leg bending at its pad's middle (a straight start of nought): both stubs run to the pads' outer edge, less a
   track's half width -- inside the pads, never a bare pad and a stub.
3. A pad narrower than the track gives no such floor: both cut at the shorter straight start.
4. A corner pair (its legs on two faces): both cut at one length along their own ways out.
5. The other nets' copper is untouched; the pair's vias are gone.
6. On the generated pair benches (tests/stress/qfn_synth), every pair left to the route ships two stubs whose tips
   stand at one depth along the pins' way out --
8. -- but a pair whose legs must cross (its pins stand the other way round from its destination), which keeps each
   leg cut at its own first bend, where the lattice began the crossing.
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

FAILS = []
W = 0.1


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def tr(a, b, net, layer='F.Cu'):
    return {'start': a, 'end': b, 'width': W, 'layer': layer, 'net_id': net}


def leg(net, pin, pad, d, pad_out=0.275, pad_across=0.25):
    return {'net_id': net, 'pin': pin, 'pad': list(pad), 'layer': 'F.Cu', 'reach': 1.1, 'dir': list(d),
            'pad_out': pad_out, 'pad_across': pad_across}


def tips(cop, legs):
    """each leg's stub tip: its tracks' point farthest from its pad (its pad's middle where it ships none)"""
    out = {}
    for k, lg in legs.items():
        px, py = lg['pad']
        pts = [p for t in cop['tracks'] if t['net_id'] == lg['net_id'] for p in (t['start'], t['end'])]
        out[k] = max(pts, key=lambda p: math.hypot(p[0] - px, p[1] - py)) if pts else (px, py)
    return out


def depth(p, d):
    return p[0] * d[0] + p[1] * d[1]


def lay(legs, tracks, vias=()):
    import qfn_lattice as QL
    rep = {'legs': legs, 'pairs': {'P/N': {'nets': ['P', 'N'], 'together': True, 'vias': 'none'}}}
    cop, left = QL.leave_pairs_to_route(rep, {'tracks': list(tracks), 'vias': list(vias)})
    return cop, left, rep


def main():
    down = (0.0, 1.0)
    # (1. the witness: P runs straight 0.9 mm then bends, N bends at its pad's edge, 0.225 mm out)
    legs = {'P': leg(1, '1', (0.0, 0.0), down), 'N': leg(2, '2', (0.5, 0.0), down)}
    tracks = [tr((0.0, 0.0), (0.0, 0.225), 1), tr((0.0, 0.225), (0.0, 0.9), 1), tr((0.0, 0.9), (0.2, 1.1), 1),
              tr((0.5, 0.0), (0.5, 0.225), 2), tr((0.5, 0.225), (0.3, 0.425), 2),
              tr((1.0, 0.0), (1.0, 1.0), 3)]
    vias = [{'x': 0.2, 'y': 1.1, 'size': 0.4, 'drill': 0.2, 'layers': ['F.Cu', 'B.Cu'], 'net_id': 1},
            {'x': 1.0, 'y': 1.0, 'size': 0.4, 'drill': 0.2, 'layers': ['F.Cu', 'B.Cu'], 'net_id': 3}]
    cop, left, rep = lay(legs, tracks, vias)
    t = tips(cop, legs)
    ok('the pair is left to the route', left == ['P/N'], left)
    ok('1. the two stubs end abreast, square to the way out', abs(depth(t['P'], down) - depth(t['N'], down)) < 1e-6, t)
    ok('1. ...at the shorter leg\'s depth (0.225 mm)', abs(depth(t['N'], down) - 0.225) < 1e-6 and abs(depth(t['P'], down) - 0.225) < 1e-6, t)
    ok('1. the record names the common depth', abs(rep['pairs']['P/N'].get('stub_mm', -1) - 0.225) < 1e-6, rep['pairs']['P/N'])
    # (5. the other nets' copper untouched, the pair's vias gone)
    ok('5. another net\'s track is kept as laid', tr((1.0, 0.0), (1.0, 1.0), 3) in cop['tracks'], cop['tracks'])
    ok('5. the pair\'s via is dropped, another net\'s kept', [v['net_id'] for v in cop['vias']] == [3], cop['vias'])
    ok('5. every pair stub on the pads\' layer, along its pin\'s way out',
       all(t_['layer'] == 'F.Cu' and abs(t_['end'][0] - t_['start'][0]) < 1e-9 for t_ in cop['tracks'] if t_['net_id'] in (1, 2)),
       cop['tracks'])
    # (2. N bends at its pad's middle: its straight start is nought)
    tracks2 = [tr((0.0, 0.0), (0.0, 0.9), 1), tr((0.0, 0.9), (0.2, 1.1), 1), tr((0.5, 0.0), (0.3, 0.2), 2)]
    cop, left, rep = lay(legs, tracks2)
    t = tips(cop, legs)
    ok('2. a leg bending at its pad\'s middle: both stubs end at the pads\' edge less a half track (0.225 mm)',
       abs(depth(t['P'], down) - 0.225) < 1e-6 and abs(depth(t['N'], down) - 0.225) < 1e-6, t)
    ok('2. ...the stub it is given runs straight out of its pad\'s middle',
       [((t_['start']), t_['end']) for t_ in cop['tracks'] if t_['net_id'] == 2] == [((0.5, 0.0), (0.5, 0.225))], cop['tracks'])
    # (3. a pad narrower than the track: no floor, both at the shorter straight start)
    legs3 = {'P': leg(1, '1', (0.0, 0.0), down, pad_across=0.05), 'N': leg(2, '2', (0.5, 0.0), down, pad_across=0.05)}
    tracks3 = [tr((0.0, 0.0), (0.0, 0.9), 1), tr((0.0, 0.9), (0.2, 1.1), 1), tr((0.5, 0.0), (0.5, 0.1), 2),
               tr((0.5, 0.1), (0.3, 0.3), 2)]
    cop, left, rep = lay(legs3, tracks3)
    t = tips(cop, legs3)
    ok('3. a pad narrower than the track: both cut at the shorter straight start (0.1 mm)',
       abs(depth(t['P'], down) - 0.1) < 1e-6 and abs(depth(t['N'], down) - 0.1) < 1e-6, t)
    # (4. a corner pair: P out of the south face, N out of the east one)
    legs4 = {'P': leg(1, '1', (0.0, 0.0), down), 'N': leg(2, '2', (0.6, -0.6), (1.0, 0.0))}
    tracks4 = [tr((0.0, 0.0), (0.0, 0.8), 1), tr((0.0, 0.8), (0.2, 1.0), 1), tr((0.6, -0.6), (1.1, -0.6), 2),
               tr((1.1, -0.6), (1.3, -0.4), 2)]
    cop, left, rep = lay(legs4, tracks4)
    t = tips(cop, legs4)
    ok('4. a corner pair: both cut at one length along their own ways out (0.5 mm)',
       abs(math.hypot(t['P'][0], t['P'][1]) - 0.5) < 1e-6 and abs(math.hypot(t['N'][0] - 0.6, t['N'][1] + 0.6) - 0.5) < 1e-6, t)
    # (6. the generated pair benches, laid by the lattice)
    import qfn_bench as QB
    import qfn_lattice as QL
    import lattice_array as RE
    from kicad_parser import parse_kicad_pcb
    n_pairs = n_crossed = 0
    with tempfile.TemporaryDirectory(prefix='pair_flush_') as td:
        for b in ('q56p4dp/random/1', 'q32p5dp/random/0'):
            with contextlib.redirect_stdout(io.StringIO()):
                raw, spec = QB.build(b, td)
                pcb = parse_kicad_pcb(raw)
            run_utils.evidence(raw, 'the generated pair bench')
            ref = spec['ref']
            rows = sorted(r for r, fp in pcb.footprints.items() if r != ref and len(fp.pads) > 4 and RE.qfn_geometry(fp) is not None)
            sizes = dict(clearance=spec['clearance'], track_width=spec['track'], via_diameter=spec['via'], via_drill=spec['drill'])
            rules = QL.lattice_rules(sizes, QL.grid_for(pcb, ref), {})
            with contextlib.redirect_stdout(io.StringIO()):
                rep, cop = QL.lay_part(pcb, ref, rules, partners=rows or None, plan=True, log=lambda *a, **k: None)
            legs = rep.get('legs') or {}
            by = {}
            for t_ in cop['tracks']:
                by.setdefault(t_['net_id'], []).append(t_)
            cop2, left = QL.leave_pairs_to_route(rep, cop)
            for nm in left:
                v = rep['pairs'][nm]
                pn, nn = v['nets']
                two = {k: legs[k] for k in (pn, nn)}
                t = tips(cop2, two)
                if v.get('crossed') or v.get('legs_cross'):
                    # (8. a pair whose legs must cross keeps each leg cut at its own first bend)
                    n_crossed += 1
                    own = {k: tips({'tracks': QL._stub_of(by.get(legs[k]['net_id'], []), legs[k])}, {k: legs[k]})[k] for k in (pn, nn)}
                    ok(f'8. {b}: {nm} (its legs must cross) keeps each leg\'s own first bend',
                       all(math.hypot(t[k][0] - own[k][0], t[k][1] - own[k][1]) < 1e-6 for k in (pn, nn)), (t, own))
                    continue
                if legs[pn]['dir'] != legs[nn]['dir']:
                    continue
                n_pairs += 1
                d = legs[pn]['dir']
                ok(f'6. {b}: {nm} ends abreast', abs(depth(t[pn], d) - depth(t[nn], d)) < 1e-6, t)
    ok('6. the benches leave pairs to the route', n_pairs > 0, n_pairs)
    ok('8. the benches carry pairs whose legs must cross', n_crossed > 0, n_crossed)
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
