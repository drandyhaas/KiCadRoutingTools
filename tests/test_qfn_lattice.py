#!/usr/bin/env python3
"""awx/qfn_lattice.py, the QFN lattice fanout (opt-in), on a generated bench (tests/stress/qfn_synth/synth_qfn.py): a
0.5 mm QFN-32 whose 28 signal nets all go to one connector, dealt at random.

1. TWO LATTICES: the QFN's and the connector's, each the other's partner -- every lane of both out, each lattice's own
   audit clean, and the board written DRC-clean at the bench's sizes.
2. KEEP-OUT: a rule area keeping tracks and vias off a band in front of the QFN's north face on the far copper layer
   -- no copper of the lattice in it, every lane still out (on the pads' layer past the band), and check_drc finds no
   keep-out violation. The witness: with the areas not read (lattice_array.QfnArray.reads_keepouts False) the same run
   lays copper in the band, so the band is in the way.
3. TYPE VII: a via the lattice lays in a pad or a paste opening of its net ships declared filled and capped, and
   check_drc finds no via in paste unprotected. The bench is written as a KiCad 10 file: an older format cannot carry
   the declaration per via (fab_notes.PER_VIA_PROTECTION_MIN_VERSION), and the stamp then only discloses it.
4. PAIRS: a 0.5 mm QFN-64 on four layers with four diff pairs (DP<i>_P / DP<i>_N, a net class of their own width and
   gap), each going to a part of two pads in an order of its own -- some whose pins stand the other way round, whose
   legs must cross inside. Every pair leaves side by side on one layer, no other lane between them, in the order its
   destination asks: by the lattice's own report (laid together, its legs within the pair's pitch of each other) and by
   the bench's own reading of the exits (qfn_bench.pair_exits). A crossed pair is among them, and its legs cross. The
   legs are drawn at the step's track width, and the board is DRC-clean. The witness: with pairs off
   (lattice_qfn.PAIRS 0) the bench's reading finds pairs that do not.
5. A PAIR BOUND FOR BARE PADS on one layer leaves on that layer (lattice_qfn.pair_dest_layer), on a 0.5 mm QFN-32
   two-layer pair bench, DRC-clean; the witness: with the rule off a pair leaves on the other layer.
6. A PAIR WITH A LEG NOT OUT is worth less than its legs out on two layers with another lane left in (the state's worth).
7. A PAIR'S FIRST LEG OFF ITS MATE'S FRONT (lattice_qfn.QfnLanes.front): a pair that keeps its order never has its first
   leg run across in front of its mate's pin. On a 0.4 mm QFN-48 bench (built with its pours) whose nets go to two
   two-row connectors, every pair of every part is laid together, DRC-clean; the witness: with the front not kept, a
   pair's first leg boxes its mate in and the pair is laid apart.
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def lattice(board, out, comps, spec, extra=()):
    """awx/qfn_lattice.py in this process (main); its JSON"""
    import qfn_lattice
    js = out[:-len('.kicad_pcb')] + '.json'
    argv = [board, out] + [x for r in comps for x in ('--component', r)] + [
        '--clearance', str(spec['clearance']), '--track-width', str(spec['track']), '--via-size', str(spec['via']),
        '--via-drill', str(spec['drill']), '--json-out', js] + list(extra)
    with contextlib.redirect_stdout(io.StringIO()) as buf:
        rc = qfn_lattice.main(argv)
    ok(f'qfn_lattice exits 0 on {os.path.basename(out)}', rc == 0, buf.getvalue()[-400:])
    run_utils.evidence(out, 'the lattice\'s board')
    with open(js) as fh:
        return json.load(fh)


def drc(board, spec):
    from check_drc import run_drc
    with contextlib.redirect_stdout(io.StringIO()):
        rows = run_drc(board, clearance=spec['clearance'], quiet=True, max_print=0, print_summary=False)
    return [r for r in rows if not r.get('accepted')]


BAND = 1.2      # (mm: the keep-out band's depth, from just past the QFN's north pads' outer ends)


def add_keepout(src, dst, pcb):
    """`src` with a rule area keeping tracks and vias off a band across the QFN's north face, on the far copper layer"""
    fp = pcb.footprints['U1']
    ys = [p.global_y - p.size_y / 2 for p in fp.pads]
    xs = [p.global_x for p in fp.pads]
    y1 = min(ys) - 0.25
    x0, x1 = min(xs) - 1.0, max(xs) + 1.0
    poly = [(x0, y1 - BAND), (x1, y1 - BAND), (x1, y1), (x0, y1)]
    far = pcb.board_info.copper_layers[-1]
    zone = (f'  (zone (net 0) (net_name "") (layers "{far}") (uuid "00000000-0000-4000-8000-0000000fa11e") (name "band")\n'
            '    (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25) (filled_areas_thickness no)\n'
            '    (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour allowed) (footprints allowed))\n'
            '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
            '    (polygon (pts ' + ' '.join(f'(xy {x:.4f} {y:.4f})' for x, y in poly) + ')))\n')
    with open(src) as fh:
        text = fh.read()
    with open(dst, 'w') as fh:
        fh.write(text[:text.rstrip().rfind(')')] + zone + ')\n')
    from copy_board import copy_siblings
    copy_siblings(src, dst)
    return poly


def in_band(board, poly, layer, before):
    """the lattice's copper (what `board` has that `before` has not) in the band: its tracks on `layer`, and its vias"""
    import shapely
    area = shapely.Polygon(poly)
    p, b = parse(board), parse(before)
    old = {(round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4), s.layer) for s in b.segments}
    hits = []
    for s in p.segments:
        if s.layer != layer or (round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4), s.layer) in old:
            continue
        if area.distance(shapely.LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)])) < s.width / 2 + 1e-6:
            hits.append(('track', s.layer, round(s.start_x, 3), round(s.start_y, 3)))
    for v in p.vias:
        if area.distance(shapely.Point(v.x, v.y)) < v.size / 2 + 1e-6:
            hits.append(('via', round(v.x, 3), round(v.y, 3)))
    return hits


def pair_bench(td, family, order):
    """a generated pair bench: (board path, spec, parsed board)"""
    raw = os.path.join(td, f'{family}.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                    '--family', family, '--order', order, '--seed', '0', '--fill', '0.5'], check=True, capture_output=True)
    run_utils.evidence(raw, f'the generated {family} bench')
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        spec = json.load(fh)
    return raw, spec, parse(raw)


def lanes_of(pcb, spec):
    """the QFN's lanes (lattice_qfn.QfnLanes) as the CLI builds the first part's, prepared, not laid"""
    import lattice_qfn
    import qfn_lattice
    sz = dict(clearance=spec['clearance'], track_width=spec['track'], via_diameter=spec['via'], via_drill=spec['drill'])
    was = lattice_qfn.PLAN_TARGETS
    try:
        lattice_qfn.PLAN_TARGETS = 1
        return lattice_qfn.QfnLanes(pcb, spec['ref'], list(pcb.board_info.copper_layers),
                                    qfn_lattice.lattice_rules(sz, qfn_lattice.grid_for(pcb, spec['ref']), {}), log=lambda *a, **k: None)
    finally:
        lattice_qfn.PLAN_TARGETS = was


def pair_on_its_pads_layer():
    """5. A PAIR BOUND FOR BARE PADS LEAVES ON THEIR LAYER: a pair whose two destination pads stand on one copper layer, on
    a part with no lattice of its own, leaves the lattice on that layer where it can be laid there (lattice_qfn.
    pair_dest_layer, a pair out on another layer is not as a pair should be) -- the route after then reaches its pads
    with no via in them. On a two-layer bench a pair bound for pads on the pads' layer leaves on the far layer otherwise,
    its vias side by side (the witness: the rule off).
    6. A PAIR WITH A LEG NOT OUT IS THE WORST A PAIR CAN STAND: with as many lanes out, the state that leaves a pair's
    leg in is worth less than the one that leaves another lane in and the pair out but not as a pair"""
    import lattice_qfn
    print('5. a pair bound for bare pads leaves on their layer')
    with tempfile.TemporaryDirectory() as td:
        raw, spec, pcb = pair_bench(td, 'q32p5dp', 'random')
        names = {n.name: n for n in pcb.nets.values()}

        def dest_layer(net):
            n_ = names[net]
            me = [p for p in n_.pads if p.component_ref == spec['ref']]
            q = min((p for p in n_.pads if p.component_ref != spec['ref']),
                    key=lambda q_: ((q_.global_x - me[0].global_x) ** 2 + (q_.global_y - me[0].global_y) ** 2, q_.component_ref))
            ls = [l_ for l_ in q.layers if l_ in pcb.board_info.copper_layers]
            return ls[0] if len(ls) == 1 and not q.drill else None

        def bound(g):
            """{pair: (its destination's layer, the layer it leaves on)} of the pairs bound for bare pads it can reach"""
            pad_layer = pcb.footprints[spec['ref']].pads[0].layers[0]
            out = {}
            for k, v in (g['parts'][spec['ref']].get('pairs') or {}).items():
                dl = {dest_layer(n_) for n_ in v['nets']}
                if len(dl) == 1 and None not in dl and not (v.get('crossed') and dl == {pad_layer}):
                    out[k] = (dl.pop(), v.get('layer'))
            return out
        g = lattice(raw, os.path.join(td, 'pads.kicad_pcb'), [spec['ref']], spec)
        b = bound(g)
        ok('the bench has pairs bound for bare pads on one layer', len(b) >= 1, b)
        ok('each leaves on its destination\'s layer', b and all(d == L for d, L in b.values()), b)
        bad = drc(os.path.join(td, 'pads.kicad_pcb'), spec)
        ok('DRC-clean at the bench\'s sizes', not bad, [(r_.get('type'), r_.get('message', '')[:80]) for r_ in bad[:5]])
        was = lattice_qfn.QfnLanes.pair_dest_layer
        try:
            lattice_qfn.QfnLanes.pair_dest_layer = lambda self, key: None
            g0 = lattice(raw, os.path.join(td, 'pads_off.kicad_pcb'), [spec['ref']], spec)
        finally:
            lattice_qfn.QfnLanes.pair_dest_layer = was
        b0 = bound(g0)
        ok('witness: the rule off, a pair leaves on another layer', any(d != L for d, L in b0.values()), b0)
        print('6. a pair with a leg not out is the worst a pair can stand')
        Q = lanes_of(pcb, spec)
        Q.solve()
        E = Q.exits()
        key = next((k for k in Q.pairs if k[0] in E and k[1] in E), None)
        lone = next((j for j in Q.lanes if j in E and j not in Q.mate), None)
        ok('a pair out and a lane out to trade', key is not None and lone is not None, (key, lone))
        if key is not None and lone is not None:
            other = next(L for L in Q.lays if L != E[key[1]][0])
            leg_in = {k: e for k, e in E.items() if k != key[1]}
            lane_in = {k: e for k, e in E.items() if k != lone}
            lane_in[key[1]] = (other,) + tuple(E[key[1]][1:])
            ex0 = Q.exits
            try:
                Q.exits = lambda: leg_in
                w_leg = Q.est()
                Q.exits = lambda: lane_in
                w_lane = Q.est()
            finally:
                Q.exits = ex0
            ok('as many lanes out either way', w_leg[0] == w_lane[0], (w_leg, w_lane))
            ok(f'a pair\'s leg left in is worth less than its legs out on two layers and a lane in ({w_leg[:2]} > {w_lane[:2]})',
               w_leg > w_lane, (w_leg, w_lane))


def first_leg_off_mates_front():
    """7. A PAIR'S FIRST LEG OFF ITS MATE'S FRONT: while a pair that keeps its order is laid together, its first leg keeps
    off the way straight out of its mate's pin to the boundary (lattice_qfn.QfnLanes.front) -- run across in front of
    it, the first boxes its mate in behind it, out of reach of the pair's tube, and the pair is laid apart. On a bench
    built as qfn_bench builds it (its pours laid), every pair of every part is laid together; with the front not kept
    (the witness) one is laid apart"""
    import lattice_qfn
    sys.path.insert(0, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth'))
    import qfn_bench
    print('7. a pair\'s first leg keeps off its mate\'s front')
    with tempfile.TemporaryDirectory() as td:
        with contextlib.redirect_stdout(io.StringIO()):
            raw, spec = qfn_bench.build('q48p4dp/conn:2/0', td)
        run_utils.evidence(raw, 'the built q48p4dp bench')
        pcb = parse(raw)
        import lattice_array as RE
        rows = sorted(r for r, fp in pcb.footprints.items() if r != spec['ref'] and len(fp.pads) > 4 and RE.qfn_geometry(fp) is not None)
        ok('the bench\'s nets go to row parts with lattices of their own', len(rows) >= 2, rows)

        def apart(g):
            return sorted(f'{ref}:{k}' for ref, r_ in g['parts'].items() for k, v in (r_.get('pairs') or {}).items()
                          if 'together' in v and not v['together'])
        g = lattice(raw, os.path.join(td, 'front.kicad_pcb'), [spec['ref']] + rows, spec)
        n_pairs = sum(1 for r_ in g['parts'].values() for v in (r_.get('pairs') or {}).values() if 'together' in v)
        ok(f'every pair of every part laid together ({n_pairs})', n_pairs >= len(spec['pairs']) and not apart(g), apart(g))
        bad = drc(os.path.join(td, 'front.kicad_pcb'), spec)
        ok('DRC-clean at the bench\'s sizes', not bad, [(r_.get('type'), r_.get('message', '')[:80]) for r_ in bad[:5]])
        was = lattice_qfn.QfnLanes.front
        try:
            lattice_qfn.QfnLanes.front = lambda self, k: set()
            g0 = lattice(raw, os.path.join(td, 'nofront.kicad_pcb'), [spec['ref']] + rows, spec)
        finally:
            lattice_qfn.QfnLanes.front = was
        ok('witness: the front not kept, a pair is laid apart', apart(g0), apart(g0))


def main():
    with tempfile.TemporaryDirectory() as td:
        raw = os.path.join(td, 'q32_conn.kicad_pcb')
        subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                        '--family', 'q32p5', '--order', 'conn:1', '--seed', '0', '--fill', '0.5'], check=True, capture_output=True)
        run_utils.evidence(raw, 'the generated bench')
        # (a KiCad 10 file, which can carry a via's capping and filling)
        with open(raw) as fh:
            text = fh.read()
        assert '(version 20241229)' in text
        with open(raw, 'w') as fh:
            fh.write(text.replace('(version 20241229)', '(version 20260206)').replace('(generator_version "9.0")', '(generator_version "10.0")'))
        with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
            spec = json.load(fh)
        pcb = parse(raw)

        print('1. two lattices: the QFN and its connector')
        out = os.path.join(td, 'two.kicad_pcb')
        g = lattice(raw, out, ['U1', 'J1'], spec)
        for ref in ('U1', 'J1'):
            r_ = g['parts'][ref]
            ok(f'{ref}: every lane out ({r_["lanes"]} lanes)', r_['lanes'] > 0 and not r_['no_way'], r_['no_way'])
            ok(f'{ref}: the lattice\'s audit clean', r_['audit'] == 0, r_['audit'])
        p = parse(out)
        ok('the board carries the lattices\' copper', len(p.segments) > len(pcb.segments) + 50 and len(p.vias) > 10,
           (len(p.segments), len(p.vias)))
        bad = drc(out, spec)
        ok('DRC-clean at the bench\'s sizes', not bad, [(r_.get('type'), r_.get('message', '')[:80]) for r_ in bad[:5]])

        print('2. a keep-out band in front of the QFN\'s north face')
        kb = os.path.join(td, 'band.kicad_pcb')
        poly = add_keepout(raw, kb, pcb)
        ok('the band is read as a keep-out', any(k_.get('name') == 'band' for k_ in parse(kb).board_info.keepouts))
        import lattice_array as RE
        was = RE.QfnArray.reads_keepouts
        try:
            RE.QfnArray.reads_keepouts = False
            blind = os.path.join(td, 'band_blind.kicad_pcb')
            lattice(kb, blind, ['U1'], spec)
            hits0 = in_band(blind, poly, pcb.board_info.copper_layers[-1], kb)
        finally:
            RE.QfnArray.reads_keepouts = was
        ok('witness: not read, the lattice lays copper in the band', len(hits0) > 0, hits0[:3])
        seen = os.path.join(td, 'band_read.kicad_pcb')
        g2 = lattice(kb, seen, ['U1'], spec)
        hits = in_band(seen, poly, pcb.board_info.copper_layers[-1], kb)
        ok('read, no copper of the lattice in the band', not hits, hits[:5])
        ok('read, every lane still out', not g2['parts']['U1']['no_way'], g2['parts']['U1']['no_way'])
        kos = [r_ for r_ in drc(seen, spec) if r_.get('type') == 'keepout']
        ok('check_drc finds no keep-out violation', not kos, kos[:3])

        print('3. the vias the lattice lays in solder')
        rec = g.get('via_protection') or {}
        ok('the lattice laid vias in a pad or a paste opening (the case is exercised)', rec.get('count', 0) > 0, rec)
        ok('every one stamped filled and capped', rec.get('stamped', 0) + rec.get('protected', 0) == rec.get('count', 0)
           and not rec.get('unprotected'), rec)
        stamped = [v for v in parse(out).vias if (v.tenting_attrs or {}).get('capping') and (v.tenting_attrs or {}).get('filling')]
        ok('...and the board written carries it', len(stamped) == rec.get('stamped', -1), (len(stamped), rec.get('stamped')))
        vip = [r_ for r_ in drc(out, spec) if r_.get('type') == 'via-in-paste']
        ok('check_drc finds no via in paste unprotected', not vip, vip[:3])
        # (the witness: the same board with the declarations struck out is graded as shipping them unprotected)
        with open(out) as fh:
            text = fh.read()
        bare = os.path.join(td, 'two_bare.kicad_pcb')
        with open(bare, 'w') as fh:
            fh.write(text.replace('(capping yes)', '').replace('(filling yes)', ''))
        from copy_board import copy_siblings
        copy_siblings(out, bare)
        vip0 = [r_ for r_ in drc(bare, spec) if r_.get('type') == 'via-in-paste']
        ok('witness: struck out, check_drc finds them', len(vip0) == rec.get('count', -1), (len(vip0), rec.get('count')))
    print('4. a pair leaves side by side on one layer, in its order')
    with tempfile.TemporaryDirectory() as td:
        sys.path.insert(0, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth'))
        import qfn_bench
        import lattice_qfn
        raw = os.path.join(td, 'q64_pairs.kicad_pcb')
        subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                        '--family', 'q64p5dp', '--order', 'wrap:0.3', '--seed', '0', '--fill', '0.5'], check=True, capture_output=True)
        run_utils.evidence(raw, 'the generated pair bench')
        with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
            spec = json.load(fh)
        pcb = parse(raw)
        ok('the bench carries pairs the router reads as pairs', len(spec['pairs']) == 4, spec.get('pairs'))
        out = os.path.join(td, 'pairs.kicad_pcb')
        g = lattice(raw, out, ['U1'], spec)
        rep = g['parts']['U1'].get('pairs') or {}
        ok('every pair is laid as one', len(rep) == len(spec['pairs']), sorted(rep))
        bad = {k: v.get('why') for k, v in rep.items() if not (v.get('ok') and v.get('together'))}
        ok('each leaves side by side on one layer, in its order, laid together (the lattice\'s report)', not bad, bad)
        ex = qfn_bench.pair_exits(g, pcb, spec)
        bad = {k: v for k, v in ex.items() if any(x not in ('ok', 'undecided') for x in v.values())}
        ok('...and so read off the exits (qfn_bench.pair_exits)', len(ex) == len(spec['pairs']) and not bad, (ex, bad))
        crossed = [k for k, v in rep.items() if v.get('crossed')]
        ok('a pair whose legs must cross is among them, and they cross', crossed and all(rep[k].get('legs_cross') for k in crossed),
           {k: (v.get('crossed'), v.get('legs_cross')) for k, v in rep.items()})
        ids = {n.name: i for i, n in pcb.nets.items()}
        w = {round(s_.width, 4) for s_ in parse(out).segments if s_.net_id in {ids[n] for pr in spec['pairs'] for n in pr}}
        ok(f'the legs drawn at the step\'s track width ({spec["track"]}), not the class\'s ({spec["pair_width"]})', w == {spec['track']}, w)
        bad = drc(out, spec)
        ok('DRC-clean at the bench\'s sizes', not bad, [(r_.get('type'), r_.get('message', '')[:80]) for r_ in bad[:5]])
        was = lattice_qfn.PAIRS
        try:
            lattice_qfn.PAIRS = 0
            g0 = lattice(raw, os.path.join(td, 'nopairs.kicad_pcb'), ['U1'], spec)
        finally:
            lattice_qfn.PAIRS = was
        ex0 = qfn_bench.pair_exits(g0, pcb, spec)
        ok('witness: pairs off, the exits read otherwise', any(x not in ('ok', 'undecided') for v in ex0.values() for x in v.values()), ex0)
    pair_on_its_pads_layer()
    first_leg_off_mates_front()
    print('PASS' if not FAILS else f'FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
