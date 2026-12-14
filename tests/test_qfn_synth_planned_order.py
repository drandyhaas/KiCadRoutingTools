#!/usr/bin/env python3
"""The synthetic QFN bench's PLANNED order and its real-board dials (tests/stress/qfn_synth/synth_qfn.py), checked on
the generated boards themselves -- no routing.

  python3 tests/test_qfn_synth_planned_order.py

1. planned:0 asks no crossing: every lane pin carries its own net (a synth net is named after the pin it was built
   for), crossings_asked is 0, nothing is swapped, and the FLAT set is every lane but those the construction itself
   rules out (a destination on the other side only, a lane a too-close part stands across).
2. planned:X>0 swaps round(X * lanes / 2) pairs of a part's lane pins: crossings_asked is the cyclic order flips of the
   lanes read off the board's own pin nets, no swapped net is flat, and min_vias is what its rule says, recomputed
   here from the pads: one via for each lane whose pads share no copper layer and no plated hole, plus -- the part a
   hole the route cannot cross (pad gaps and the ring round the exposed pad narrower than the floor's track and two
   clearances) -- the lanes to edge-connector pads less the longest set of them in one cyclic order.
3. The old lists' boards are byte-identical (md5 of a few, at the runner's fill and at none).
Fails without the planned order (synth_qfn.py refuses an unknown order).
"""
import bisect
import contextlib
import hashlib
import io
import json
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

SYNTH = os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py')
DIALS = ['--near', '--row2', '--multipad', '--kinds']
def gen(out, fam, order, seed, fill, extra=()):
    r = subprocess.run([sys.executable, '-X', 'utf8', SYNTH, out, '--family', fam, '--order', order, '--seed', str(seed),
                        '--fill', str(fill)] + list(extra), capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, f'synth_qfn.py {fam} {order} {seed} failed: {r.stderr[-800:]}'
    run_utils.evidence(out, 'the generated board')
    return json.load(open(out[:-len('.kicad_pcb')] + '.json'))


def parse(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def cyc_cross(seq):
    n = len(seq)
    return min((sum(1 for i in range(n) for j in range(i + 1, n) if seq[(i + k) % n] > seq[(j + k) % n]) for k in range(n)),
               default=0)


def cyc_lis(seq):
    best = 0
    for k in range(len(seq)):
        t = []
        for v in seq[k:] + seq[:k]:
            i = bisect.bisect_left(t, v)
            t[i:i + 1] = [v]
        best = max(best, len(t))
    return best


def lane_pins(pcb, spec):
    """{part: [(pin number, net)]} of the lane pins in pin order (a U2 pin on a U1 net -- a bundle's far end -- is
    U1's lane, not U2's)"""
    out = {}
    lanes = set(spec['lane_nets'])
    for ref, pre in (('U1', 'S'), ('U2', 'T')):
        fp = pcb.footprints.get(ref)
        if fp is None:
            continue
        rows = sorted((int(p.pad_number), p.net_name) for p in fp.pads if p.net_name in lanes)
        out[ref] = [(n, net) for n, net in rows if ref == 'U1' or net.startswith(pre)]
    return out


def crossings(pcb, spec):
    tot = 0
    for ref, rows in lane_pins(pcb, spec).items():
        pre = 'S' if ref == 'U1' else 'T'
        own = sorted(int(net[1:]) for _n, net in rows if net.startswith(pre))
        rank = {v: i for i, v in enumerate(own)}
        tot += cyc_cross([rank[int(net[1:])] for _n, net in rows if net.startswith(pre)])
    return tot


def min_vias(pcb, spec):
    """the rule, from the pads alone: (other-side lanes, edge bound, the part a hole)"""
    lanes = spec['lane_nets']
    by = {}
    for fp in pcb.footprints.values():
        for p in fp.pads:
            if p.net_name:
                by.setdefault(p.net_name, []).append((fp, p))
    cu = lambda p: None if p.drill else frozenset(l for l in p.layers if l.endswith('.Cu'))
    other = sorted(n for n in lanes if all(cu(p) is not None for _f, p in by[n]) and not frozenset.intersection(*[cu(p) for _f, p in by[n]]))
    u1 = pcb.footprints['U1']
    rows = [p for p in u1.pads if max(p.size_x, p.size_y) < 2.0]
    ep = [p for p in u1.pads if max(p.size_x, p.size_y) >= 2.0]
    nl = len(pcb.board_info.copper_layers)
    floor = 0.30 if nl == 2 else 0.0762 + 2 * 0.09
    def gap(a, b):
        dx = max(abs(a.global_x - b.global_x) - (a.size_x + b.size_x) / 2, 0)
        dy = max(abs(a.global_y - b.global_y) - (a.size_y + b.size_y) / 2, 0)
        return math.hypot(dx, dy)
    neigh = min(min(gap(a, b) for b in rows if b is not a) for a in rows)
    ring = min(gap(a, ep[0]) for a in rows) if ep else None
    hole = neigh < floor and ring is not None and ring < floor
    cx = sum(p.global_x for p in u1.pads) / len(u1.pads)
    cy = sum(p.global_y for p in u1.pads) / len(u1.pads)
    G = []
    for n in lanes:
        if n in other:
            continue
        pads = by[n]
        mine = [p for f, p in pads if f.reference == 'U1']
        edge = [p for f, p in pads if 'Edge_synth' in f.footprint_name]
        if len(mine) == 1 and edge and all(cu(p) == frozenset({'F.Cu'}) for _f, p in pads):
            G.append((math.atan2(edge[0].global_y - cy, edge[0].global_x - cx), math.atan2(mine[0].global_y - cy, mine[0].global_x - cx)))
    bound = 0
    if hole and G:
        G.sort()
        rk = {a: i for i, a in enumerate(sorted(g[1] for g in G))}
        bound = len(G) - cyc_lis([rk[g[1]] for g in G])
    return other, bound, hole, len(G)


def main():
    with tempfile.TemporaryDirectory() as td:
        # 1. planned:0 -- no crossing asked, the flat set full
        for fam, seed, extra in (('q56p4', 0, DIALS), ('q32p5', 1, DIALS + ['--class-via']), ('q48p4', 2, ['--near'])):
            out = os.path.join(td, f'{fam}_p0.kicad_pcb')
            spec = gen(out, fam, 'planned:0', seed, 0.5, extra)
            pcb = parse(out)
            assert spec['lane_nets'], f'{fam}: no lanes'
            for ref, rows in lane_pins(pcb, spec).items():
                pre = 'S' if ref == 'U1' else 'T'
                wrong = [(n, net) for n, net in rows if net.startswith(pre) and int(net[1:]) != n]
                assert not wrong, f'{fam} planned:0: {ref} pins carry other pins\' nets {wrong[:4]}'
            assert spec['crossings_asked'] == 0 == crossings(pcb, spec), f'{fam} planned:0 asks crossings {spec["crossings_asked"]}'
            assert spec['swapped'] == [], f'{fam} planned:0 swapped {spec["swapped"]}'
            other, bound, _h, _g = min_vias(pcb, spec)
            want_flat = sorted(set(spec['lane_nets']) - set(other) - set(spec['blocked']))
            assert spec['flat_nets'] == want_flat, f'{fam} planned:0: flat {len(spec["flat_nets"])} != {len(want_flat)}'
            assert len(spec['flat_nets']) >= 0.8 * len(spec['lane_nets']), f'{fam} planned:0: only {len(spec["flat_nets"])} of {len(spec["lane_nets"])} flat'
            assert spec['min_vias'] == len(other) + bound, f'{fam} planned:0: min_vias {spec["min_vias"]} != {len(other)} + {bound}'
            print(f'  planned:0 {fam}: {len(spec["lane_nets"])} lanes, {len(spec["flat_nets"])} flat, crossings 0, '
                  f'min_vias {spec["min_vias"]} (other side {len(other)})')
        # 2. planned:X>0 -- the crossings and min_vias its rule says (an edge-bound bench among them)
        seen_edge = 0
        for fam, x, seed, extra in (('q56p4', '0.1', 1, DIALS), ('q48p5hole', '0.2', 7, ['--near', '--multipad', '--kinds']),
                                    ('q32p5hole', '0.3', 5, ['--near', '--multipad', '--kinds']), ('q64p5', '0.3', 2, DIALS)):
            out = os.path.join(td, f'{fam}_p{x}.kicad_pcb')
            spec = gen(out, fam, 'planned:' + x, seed, 0.5, extra)
            pcb = parse(out)
            nl = sum(len(v) for v in lane_pins(pcb, spec).values())
            assert len(spec['swapped']) == round(float(x) * nl / 2), f'{fam} planned:{x}: {len(spec["swapped"])} swaps for {nl} lanes'
            cr = crossings(pcb, spec)
            assert cr > 0 and spec['crossings_asked'] == cr, f'{fam} planned:{x}: crossings_asked {spec["crossings_asked"]}, board {cr}'
            sw = {n for pr in spec['swapped'] for n in pr}
            assert not sw & set(spec['flat_nets']), f'{fam} planned:{x}: swapped nets counted flat {sorted(sw & set(spec["flat_nets"]))}'
            other, bound, hole, ng = min_vias(pcb, spec)
            assert hole == spec['min_vias_rule']['u1_hole'], f'{fam}: the part a hole {hole} vs the spec {spec["min_vias_rule"]["u1_hole"]}'
            assert other == spec['min_vias_rule']['other_side'], f'{fam}: other side {other} vs {spec["min_vias_rule"]["other_side"]}'
            assert bound == spec['min_vias_rule']['edge_bound'], f'{fam}: edge bound {bound} vs {spec["min_vias_rule"]["edge_bound"]}'
            assert spec['min_vias'] == len(other) + bound, f'{fam} planned:{x}: min_vias {spec["min_vias"]} != {len(other)} + {bound}'
            seen_edge += bound
            print(f'  planned:{x} {fam}: {nl} lanes, {len(spec["swapped"])} swaps, crossings {cr}, min_vias {spec["min_vias"]} '
                  f'(other side {len(other)}, edge {bound} of {ng} edge lanes, hole {hole})')
        assert seen_edge > 0, 'no bench exercised the edge-crossing bound'
        # 3. the old lists' boards unchanged
        for (fam, order, seed, fill), want in OLD_MD5.items():
            out = os.path.join(td, f'old_{fam}.kicad_pcb')
            gen(out, fam, order, seed, fill)
            got = tuple(hashlib.md5(open(out[:-len('.kicad_pcb')] + e, 'rb').read()).hexdigest() for e in ('.kicad_pcb', '.kicad_pro', '.json'))
            assert got == want, f'{fam}/{order}/{seed} fill {fill}: the old board changed {got} != {want}'
        print(f'  {len(OLD_MD5)} old-list boards byte-identical')
    print('PASS')
    return 0


# (family, order, seed, fill) -> md5 of the board, its project and its spec as the old lists made them before the planned
# order existed (the runner builds at fill 0.5)
OLD_MD5 = {
    ('q56p4', 'random', 0, 0.5): ('530cc3e983d317e65123e1ad3d97674a', '720cbaa4efdf7515e0fdcd49adcbe11f', '54fb1a478b0b3d59787c0779a71dfaca'),
    ('q32p5dp', 'conn:1', 0, 0.5): ('d886aec0a3f256c745c0823805e96fff', 'c75d87fd13a6e0fc9449a99b6be95380', 'bcde306dde692b3540621d3898e5e485'),
    ('q68p4L8', 'conn:3', 0, 0.5): ('04b66168b4fa240be64f4c2a8d306d6f', '489e5ecca187aa3de5f924c825f53dc2', '376d1ede2ec70a5b7fe53f4fa0c214c5'),
    ('q64p5', 'wrap:0.3', 1, 0.5): ('48d14ceaaf3fad06638c735683a50619', '720cbaa4efdf7515e0fdcd49adcbe11f', '8a77385cb8d58762e1c2daed3502547b'),
    ('q20noep', 'shuffle', 1, 0): ('3f1edd6f64389c04068caecae1bb1af5', '720cbaa4efdf7515e0fdcd49adcbe11f', 'd9aded4fc2c567b81c10d79ad348baea'),
}

if __name__ == '__main__':
    sys.exit(main())
