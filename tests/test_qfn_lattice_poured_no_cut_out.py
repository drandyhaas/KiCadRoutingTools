#!/usr/bin/env python3
"""A POURED PIN WITH NO VIA PLACE GETS NO LANE: a row part's supply pin of a poured net that its lattice gives no via
site (inward the exposed pad is another net's, outward another part's pads stand right in front of it) is left to the
route, unserved and named (lay_part's supply 'left', qfn_fanout's ``supply_left``) -- not given a lane of its own out to
the lattice's boundary, which ends there with no via among the parts in front (awx/lattice_array.py QfnArray's
cut_out_poured, read by lattice_ends.prepare's cut-out).

  python3 tests/test_qfn_lattice_poured_no_cut_out.py

The bench: a generated 0.5 mm QFN-32 (tests/stress/qfn_synth, family q32p5: its exposed pad and one pour of the ground
net) with its rail net poured too, and a no-net two-pad part straight out of each west corner pin of the rail, its pad
0.05 mm past the pin's outer end -- no via of the rail fits beside the north-west pin, inward or outward.

1. THE DEFECT GONE (the lattice CLI and qfn_fanout's lattice method): the pin is named unserved, and none of the rail's
   copper ends free -- every end of its tracks on its pad, a via or another of its tracks.
2. THE WITNESS: the same bench with the cut-out kept for a poured pin (QfnArray.cut_out_poured True, the behaviour
   before) draws the pin a lane of its own that ends free past the part -- the bench is the case.
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests'),
                os.path.join(ROOT, 'tests', 'stress', 'qfn_synth')]
import run_utils  # noqa: E402

FAILS = []
PIN = '1'


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def fixture(td):
    """the generated bench, its rail poured too, and the parts right in front of the rail's west corner pins"""
    import qfn_bench as QB
    raw, spec = QB.build('q32p5/shuffle/0', td)
    run_utils.evidence(raw, 'the generated q32p5 bench')
    pcb = parse(raw)
    fp = pcb.footprints[spec['ref']]
    rail = next(n for n in spec['supply_nets'] if n not in {z for z, _l in spec['pours']})
    pins = [p for p in fp.pads if p.net_name == rail]
    x0 = min(p.global_x for p in fp.pads)
    west = sorted((p for p in pins if abs(p.global_x - x0) < 0.02), key=lambda p: p.global_y)
    # (the parts on the QFN's own side, their pads on its pins' layers -- read off the part)
    side, silk, lays = fp.layer, fp.ref_label.layer, ' '.join(f'"{l}"' for l in west[0].layers)
    t = open(raw).read()
    nid = re.search(r'\(net (\d+) "' + re.escape(rail) + r'"\)', t).group(1)
    # (the rail poured: the ground pour's zone block again, its net the rail's)
    i = t.index('(zone')
    d, k = 0, i
    while True:
        if t[k] == '(':
            d += 1
        elif t[k] == ')':
            d -= 1
            if d == 0:
                break
        k += 1
    z = t[i:k + 1]
    z2 = re.sub(r'\(net \d+\)', f'(net {nid})', z, count=1)
    z2 = re.sub(r'\(net_name "[^"]*"\)', f'(net_name "{rail}")', z2, count=1)
    z2 = re.sub(r'\(uuid "[^"]*"\)', '(uuid "00000000-0000-4000-8000-0000000fa000")', z2, count=1)
    t = t[:k + 1] + '\n\t' + z2 + t[k + 1:]
    blocks = []
    for j, p in enumerate(west):
        u = f'00000000-0000-4000-8000-0000000fb{j:01d}'
        x = p.global_x - p.size_x / 2 - 0.05 - 0.3 - 0.5
        blocks.append(f'  (footprint "Resistor_SMD:R_0402_1005Metric" (layer "{side}") (uuid "{u}a0") (at {x:.4f} {p.global_y:.4f})\n'
                      f'    (property "Reference" "X{j + 1}" (at 0 -2 0) (layer "{silk}") (uuid "{u}b0")\n'
                      f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n'
                      f'    (pad "1" smd rect (at -0.5 0) (size 0.6 0.55) (layers {lays}) (uuid "{u}c0"))\n'
                      f'    (pad "2" smd rect (at 0.5 0) (size 0.6 0.55) (layers {lays}) (uuid "{u}d0"))\n'
                      f'  )\n')
    k = t.rfind(')')
    dst = os.path.join(td, 'poured_crowded.kicad_pcb')
    with open(dst, 'w') as fh:
        fh.write(t[:k] + ''.join(blocks) + t[k:])
    from copy_board import copy_siblings
    copy_siblings(raw, dst)
    run_utils.evidence(dst, 'the crowded bench')
    return dst, spec, rail


def free_ends(board, net_name):
    """the ends of `net_name`'s tracks on no pad of its, no via of its and no other track of its: [(x, y)]"""
    pcb = parse(board)
    nid = next(i for i, n in pcb.nets.items() if n.name == net_name)
    pads = [p for fp in pcb.footprints.values() for p in fp.pads if p.net_id == nid]
    vias = [(v.x, v.y) for v in pcb.vias if v.net_id == nid]
    segs = [s for s in pcb.segments if s.net_id == nid]
    cnt = {}
    for s in segs:
        for q in ((round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4))):
            cnt[q] = cnt.get(q, 0) + 1
    out = []
    for (x, y), c in cnt.items():
        if c > 1:
            continue
        if any(abs(x - p.global_x) <= p.size_x / 2 + 1e-3 and abs(y - p.global_y) <= p.size_y / 2 + 1e-3 for p in pads):
            continue
        if any(abs(x - vx) < 1e-3 and abs(y - vy) < 1e-3 for vx, vy in vias):
            continue
        out.append((x, y))
    return out


def lattice_cli(board, out, spec, cut_out_poured=None):
    """awx/qfn_lattice.py on `board` -> `out`: its JSON (QfnArray.cut_out_poured set first where given)"""
    js = out[:-len('.kicad_pcb')] + '.json'
    args = [board, out, '--component', spec['ref'], '--clearance', str(spec['clearance']), '--track-width', str(spec['track']),
            '--via-size', str(spec['via']), '--via-drill', str(spec['drill']), '--json-out', js]
    if cut_out_poured is None:
        argv = [sys.executable, '-X', 'utf8', os.path.join(ROOT, 'awx', 'qfn_lattice.py')] + args
    else:
        code = ('import sys; sys.path[:0] = [%r, %r]; import lattice_array; lattice_array.QfnArray.cut_out_poured = %r; '
                'import qfn_lattice; sys.exit(qfn_lattice.main(%r))') % (
            os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), cut_out_poured, args)
        argv = [sys.executable, '-X', 'utf8', '-c', code]
    run_utils.check(argv, accept=True, cwd=ROOT)
    run_utils.evidence(js, 'the lattice\'s JSON')
    with open(js) as fh:
        return json.load(fh)


def main():
    with tempfile.TemporaryDirectory(prefix='no_cut_out_') as td:
        board, spec, rail = fixture(td)
        ref = spec['ref']

        print('1. the lattice CLI: the pin left to the route, no copper of the rail ending free')
        out = os.path.join(td, 'cli.kicad_pcb')
        js = lattice_cli(board, out, spec)
        left = ((js.get('parts') or {}).get(ref) or {}).get('supply', {}).get('left') or []
        ok(f'{ref}.{PIN} named unserved', PIN in left, left)
        fe = free_ends(out, rail)
        ok('none of the rail\'s copper ends free', not fe, fe)

        print('2. qfn_fanout\'s lattice method: the same, and its record names the pin')
        out2 = os.path.join(td, 'method.kicad_pcb')
        r = run_utils.check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'qfn_fanout.py'), board,
                             '--output', out2, '--component', ref, '--method', 'lattice', '--clearance', str(spec['clearance']),
                             '--width', str(spec['track']), '--via-size', str(spec['via']), '--via-drill', str(spec['drill'])],
                            accept=True)
        run_utils.evidence(out2, 'the fanout\'s board')
        line = next((ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')), None)
        rec = ((json.loads(line[len('JSON_SUMMARY: '):]).get('fanout_paths') or {}).get(ref) or {}) if line else {}
        ok('the part laid by the lattice', rec.get('path') in ('lattice', 'lattice+stubs'), rec.get('path'))
        ok(f'its record names {ref}.{PIN} in supply_left', PIN in (rec.get('supply_left') or []), rec.get('supply_left'))
        fe2 = free_ends(out2, rail)
        ok('none of the rail\'s copper ends free', not fe2, fe2)

        print('3. the witness: a cut-out lane for the poured pin (the behaviour before)')
        out3 = os.path.join(td, 'witness.kicad_pcb')
        lattice_cli(board, out3, spec, cut_out_poured=True)
        fe3 = free_ends(out3, rail)
        ok('the rail\'s pin drawn a lane that ends free past the part', bool(fe3), fe3)
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
