#!/usr/bin/env python3
"""SUPPLY AND LOCAL PINS SERVED ON THEIR OWN LAYER (awx/lattice_qfn.py FRONT_FLAT, RAIL_VIA):

  1. A pin whose net's other pads all stand right in front of its face, on the pads' layer (the nearest in the room the
     face's fan of vias would take, every one nearer than a change of layer needs room) takes no via: it is drawn its
     straight start alone, on the pads' layer, and no other net's copper runs across its way straight out.
  2. The way out of a GROUND not poured yet is drawn only where it takes a via or ends at a pad of its net: laid on the
     pads' layer alone and ending short of its net's pads it is not drawn, and its pins are left to the pour. Any other
     supply without a pour has only tracks to join its pins: its way is drawn as far as it goes. Only on a board with
     inner copper: on a two-layer board every rail's way is drawn.

  python3 tests/test_qfn_lattice_supply_flat.py

The bench: a generated four-layer 0.5 mm QFN-32 (tests/stress/qfn_synth, family q32p5L4, its rail net unpoured),
with the two-pad part one east pin's net goes to moved right in front of that pin, its pad 0.6 mm past the pin's
outer end -- inside the room the face's fan of vias takes.

1. THE RULE (the lattice CLI): the pin's net has no via and no copper off the pads' layer, its copper ends within its
   start, and no other net's track on the pads' layer runs across its way to the pad in front; the rail's ways are
   drawn on the pads' layer, ending free past the part; the same rail under a ground's name has no track that ends
   free. qfn_fanout's lattice method: the same.
2. THE WITNESSES: FRONT_FLAT off gives that pin a via in front of its face; RAIL_VIA off lays the ground's ways out on
   the pads' layer too, each ending free past the part -- the bench is the case.
3. TWO LAYERS: the same family on two copper layers (q32p5) -- its rail's ways laid on the pads' layer with no via are
   drawn (each ending free past the part) and none is reported stopped: part 2 is off there.
"""
import contextlib
import io
import json
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests'),
                os.path.join(ROOT, 'tests', 'stress', 'qfn_synth')]
import run_utils  # noqa: E402

FAILS = []
BENCH = 'q32p5L4/shuffle/0'
BENCH_2L = 'q32p5/shuffle/0'
PIN = '20'
GAP = 0.6           # (the moved pad's near side past the pin's outer end)


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def fixture(td):
    """the generated bench, the part PIN's net goes to moved right in front of PIN"""
    import qfn_bench as QB
    raw, spec = QB.build(BENCH, td)
    run_utils.evidence(raw, 'the generated bench')
    pcb = parse(raw)
    fp = pcb.footprints[spec['ref']]
    p = next(q for q in fp.pads if q.pad_number == PIN)
    rail = next(n for n in spec['supply_nets'] if n not in {z for z, _l in spec['pours']})
    # (the part PIN's net goes to: a two-pad part, its pad of the net first along x -- moved so that pad stands GAP past
    # the pin's outer end, straight out of the east face)
    q = next(q for q in pcb.nets[p.net_id].pads if q.component_ref != spec['ref'])
    dst_fp = pcb.footprints[q.component_ref]
    assert abs(q.global_y - dst_fp.y) < 1e-6 and q.global_x < dst_fp.x, 'the bench\'s part is not as this test reads it'
    off = dst_fp.x - q.global_x
    x = p.global_x + p.size_x / 2 + GAP + q.size_x / 2 + off
    t = open(raw).read()
    at = f'(at {dst_fp.x:g} {dst_fp.y:g})'
    import re
    blk = re.search(r'\(footprint [^\n]*\(at ([-\d.]+) ([-\d.]+)\)\n\s*\(property "Reference" "' + re.escape(q.component_ref) + '"', t)
    assert blk, at
    t = t[:blk.start(1) - 4] + f'(at {x:.4f} {p.global_y:.4f})' + t[blk.end(2) + 1:]
    dst = os.path.join(td, 'front.kicad_pcb')
    with open(dst, 'w') as fh:
        fh.write(t)
    from copy_board import copy_siblings
    copy_siblings(raw, dst)
    run_utils.evidence(dst, 'the bench with the part moved in front')
    return dst, spec, p.net_name, rail


def lattice_cli(board, out, spec, front_flat=None, rail_via=None):
    """awx/qfn_lattice.py on `board` -> `out` (lattice_qfn's knobs set first where given): its JSON"""
    js = out[:-len('.kicad_pcb')] + '.json'
    args = [board, out, '--component', spec['ref'], '--clearance', str(spec['clearance']), '--track-width', str(spec['track']),
            '--via-size', str(spec['via']), '--via-drill', str(spec['drill']), '--json-out', js]
    sets = ''.join(f'lattice_qfn.{k} = {v}; ' for k, v in (('FRONT_FLAT', front_flat), ('RAIL_VIA', rail_via)) if v is not None)
    code = ('import sys; sys.path[:0] = [%r, %r]; import lattice_qfn; %simport qfn_lattice; sys.exit(qfn_lattice.main(%r))') % (
        os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), sets, args)
    run_utils.check([sys.executable, '-X', 'utf8', '-c', code], accept=True, cwd=ROOT)
    run_utils.evidence(js, 'the lattice\'s JSON')
    with open(js) as fh:
        return json.load(fh)


def net_copper(pcb, name):
    nid = next(i for i, n in pcb.nets.items() if n.name == name)
    return nid, [s for s in pcb.segments if s.net_id == nid], [v for v in pcb.vias if v.net_id == nid]


def free_ends(pcb, name):
    """the ends of `name`'s tracks on no pad of its, no via of its and no other track of its"""
    nid, segs, vias = net_copper(pcb, name)
    pads = [p for fp in pcb.footprints.values() for p in fp.pads if p.net_id == nid]
    cnt = {}
    for s in segs:
        for q in ((round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4))):
            cnt[q] = cnt.get(q, 0) + 1
    return [(x, y) for (x, y), c in cnt.items() if c == 1
            and not any(abs(x - p.global_x) <= p.size_x / 2 + 1e-3 and abs(y - p.global_y) <= p.size_y / 2 + 1e-3 for p in pads)
            and not any(abs(x - v.x) < 1e-3 and abs(y - v.y) < 1e-3 for v in vias)]


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def check_flat(out, spec, net):
    """the pin served on the pads' layer: no via, its copper on the pads' layer within its start, its way to the pad in
    front crossed by no other net's track there"""
    pcb = parse(out)
    fp = pcb.footprints[spec['ref']]
    p = next(q for q in fp.pads if q.pad_number == PIN)
    pl = next(l_ for l_ in p.layers if l_.endswith('.Cu'))
    _nid, segs, vias = net_copper(pcb, net)
    ok(f'{net}: no via', not vias, [(v.x, v.y) for v in vias])
    ok(f'{net}: its copper on the pads\' layer alone', segs and all(s.layer == pl for s in segs), [s.layer for s in segs])
    x_out = p.global_x + p.size_x / 2
    reach = max([max(s.start_x, s.end_x) for s in segs] or [x_out])
    ok(f'{net}: its copper ends short of the pad in front', reach < x_out + GAP - 1e-6, reach)
    bar = spec['track'] + spec['clearance']
    cross = [(s.start_x, s.start_y, s.end_x, s.end_y) for s in pcb.segments if s.layer == pl and s.net_id != p.net_id
             and min(seg_dist(x, p.global_y, s.start_x, s.start_y, s.end_x, s.end_y)
                     for x in [x_out + GAP * t / 10 for t in range(11)]) < bar - 1e-6]
    ok(f'{net}: no other net\'s track across its way to the pad in front', not cross, cross)


def main():
    with tempfile.TemporaryDirectory(prefix='supply_flat_') as td:
        board, spec, net, rail = fixture(td)
        ref = spec['ref']

        # (the same board, its rail a second ground by its name, not poured either)
        ground, agnd = os.path.join(td, 'ground.kicad_pcb'), 'AGND'
        with open(board) as fh:
            t = fh.read()
        assert f'"{rail}"' in t and f'"{agnd}"' not in t
        with open(ground, 'w') as fh:
            fh.write(t.replace(f'"{rail}"', f'"{agnd}"'))
        from copy_board import copy_siblings
        copy_siblings(board, ground)

        def stopped(js):
            return (((js.get('parts') or {}).get(ref) or {}).get('rails') or {}).get('stopped')

        print('1. the lattice CLI: the pin served on its own layer, the rail\'s ways drawn, a ground\'s pins left bare')
        out = os.path.join(td, 'cli.kicad_pcb')
        js = lattice_cli(board, out, spec)
        check_flat(out, spec, net)
        fe = free_ends(parse(out), rail)
        ok(f'{rail}\'s ways drawn, ending free past the part, none stopped', bool(fe) and not stopped(js), (fe, stopped(js)))
        out_g = os.path.join(td, 'cli_ground.kicad_pcb')
        js = lattice_cli(ground, out_g, spec)
        fe = free_ends(parse(out_g), agnd)
        ok(f'the same net a ground: no copper of {agnd} ends free, its ways reported stopped', not fe and stopped(js),
           (fe, stopped(js)))

        print('2. qfn_fanout\'s lattice method: the same')
        for src, name, drawn in ((board, rail, True), (ground, agnd, False)):
            out2 = os.path.join(td, f'method_{drawn}.kicad_pcb')
            r = run_utils.check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'qfn_fanout.py'), src,
                                 '--output', out2, '--component', ref, '--method', 'lattice', '--clearance', str(spec['clearance']),
                                 '--width', str(spec['track']), '--via-size', str(spec['via']), '--via-drill', str(spec['drill'])],
                                accept=True)
            run_utils.evidence(out2, 'the fanout\'s board')
            line = next((ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')), None)
            rec = ((json.loads(line[len('JSON_SUMMARY: '):]).get('fanout_paths') or {}).get(ref) or {}) if line else {}
            ok('the part laid by the lattice', rec.get('path') == 'lattice', rec.get('path'))
            check_flat(out2, spec, net)
            fe2 = free_ends(parse(out2), name)
            ok(f'{name}: ' + ('its ways drawn, ending free past the part' if drawn else 'no copper of it ends free'),
               bool(fe2) == drawn, fe2)

        print('3. the witnesses: each rule off')
        out3 = os.path.join(td, 'w_flat.kicad_pcb')
        lattice_cli(board, out3, spec, front_flat=0)
        _n, _s, v3 = net_copper(parse(out3), net)
        ok(f'FRONT_FLAT off: {net} takes a via in front of its face', bool(v3), v3)
        out4 = os.path.join(td, 'w_rail.kicad_pcb')
        lattice_cli(ground, out4, spec, rail_via=0)
        fe4 = free_ends(parse(out4), agnd)
        ok(f'RAIL_VIA off: {agnd}\'s ways laid on the pads\' layer, ending free past the part', bool(fe4), fe4)
        print('4. two copper layers: part 2 off')
        import qfn_bench as QB
        raw2, spec2 = QB.build(BENCH_2L, td)
        run_utils.evidence(raw2, 'the generated two-layer bench')
        pcb2 = parse(raw2)
        ok('the bench has two copper layers', len(pcb2.board_info.copper_layers) == 2, pcb2.board_info.copper_layers)
        rail2 = next(n for n in spec2['supply_nets'] if n not in {z for z, _l in spec2['pours']})
        out5 = os.path.join(td, 'two_layer.kicad_pcb')
        js5 = lattice_cli(raw2, out5, spec2)
        rails5 = ((js5.get('parts') or {}).get(spec2['ref']) or {}).get('rails') or {}
        ok('no rail way reported stopped', rails5.get('laid') and not rails5.get('stopped'), rails5)
        fe5 = free_ends(parse(out5), rail2)
        ok(f'{rail2}\'s ways drawn on the pads\' layer, ending past the part', bool(fe5), fe5)
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
