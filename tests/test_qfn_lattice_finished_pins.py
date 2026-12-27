#!/usr/bin/env python3
"""THE LATTICE LEAVES OUT A PIN WHOSE WAY OUT THE BOARD CARRIES ALREADY (qfn_fanout.lattice_method._finished).

The bus step lays a row part of its buses whole, every pin's way past the part's rim. The chain's fanout of that part
after it laid each pin a second lane beside the finished one, or searched every size for a way the pin's own copper
shut: the lattice closes the points beside every track of the board. The stub fanout asks first (#1834); the lattice
asks the same question of the same copper (qfn_fanout.pads_with_their_way).

A 0.5 mm QFN-32 on four layers (tests/stress/qfn_synth):
1. every pin escaped by the stub fanout, then the lattice: nothing laid but the exposed pad's via, which that fanout
   gives none; and once more on that board, its note of the lattice's parts taken off: nothing laid at all, read off the
   copper alone, the part named already-laid, the step's counts the pins', none failed;
2. half the nets escaped, then the lattice: no copper on a net of those, a lane for every other pin, DRC-clean, the
   pins left out named in the part's record;
3. half the nets with a track that ends inside the part's rim: those pins get their lanes all the same.

    python3 tests/test_qfn_lattice_finished_pins.py
"""
import os
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from test_qfn_lattice_grid_tips import FAILS, GRID, bench, drc, fanout, ok, parse  # noqa: E402


def laid(before, after):
    """the nets whose copper AFTER has more of than BEFORE: {name: how many tracks and vias}"""
    def count(p):
        out = {}
        for x in list(p.segments) + list(p.vias):
            out[p.nets[x.net_id].name] = out.get(p.nets[x.net_id].name, 0) + 1
        return out
    a, b = count(parse(before)), count(parse(after))
    return {n: k - a.get(n, 0) for n, k in b.items() if k > a.get(n, 0)}


def without_notes(board, out):
    """BOARD written to OUT with none of the tool's own records on it, and no project beside it"""
    with open(board) as fh:
        text = fh.read()
    bare = re.sub(r'\n\t\(property "kicad_routing_tools" "(?:[^"\\]|\\.)*"\s*\)', '', text)
    assert 'qfn_lattice_parts' not in bare, 'the note is still on the board'
    with open(out, 'w') as fh:
        fh.write(bare)
    return out


def main():
    with tempfile.TemporaryDirectory() as td:
        raw, spec = bench(td, 'q32p5L4')
        ref, grid = spec['ref'], ('--grid-step', str(GRID))
        pcb = parse(raw)
        nets = sorted({p.net_name for p in pcb.footprints[ref].pads if p.net_id and len(pcb.nets[p.net_id].pads) > 1})
        path = lambda js: (js.get('fanout_paths') or {}).get(ref) or {}

        print('1. every pin has its way')
        stubs, out = os.path.join(td, 'stubs.kicad_pcb'), os.path.join(td, 'all.kicad_pcb')
        first = fanout(raw, stubs, spec, *grid, '--method', 'stubs')
        done = set(laid(raw, stubs))
        ok('the stub fanout escaped the part', len(done) > 20 and not first.get('failed'), (len(done), first.get('failed')))
        js = fanout(stubs, out, spec, *grid)
        ep = max(pcb.footprints[ref].pads, key=lambda p: p.size_x * p.size_y).net_name
        ok('nothing laid but the exposed pad\'s', set(laid(stubs, out)) <= {ep}, laid(stubs, out))
        ok('...the step counts the pins escaped, none failed', js.get('escaped') >= first.get('escaped') and not js.get('failed'),
           (first.get('escaped'), js.get('escaped'), js.get('failed')))
        again, out2 = without_notes(out, os.path.join(td, 'again.kicad_pcb')), os.path.join(td, 'again_out.kicad_pcb')
        js = fanout(again, out2, spec, *grid)
        ok('once more, no note to go by: nothing laid at all', not laid(again, out2), laid(again, out2))
        ok('...the part named already-laid, its pins named', path(js).get('path') == 'already-laid' and path(js).get('finished'),
           path(js))
        ok('...the step counts them escaped, none failed', js.get('escaped') >= first.get('escaped') and not js.get('failed'),
           (first.get('escaped'), js.get('escaped'), js.get('failed')))

        print('2. half of them do')
        half = [n for n in nets if n in done][::2]
        part, out = os.path.join(td, 'half.kicad_pcb'), os.path.join(td, 'rest.kicad_pcb')
        fanout(raw, part, spec, *grid, '--method', 'stubs', '--nets', *half)
        have = set(laid(raw, part))
        ok('the stub fanout escaped half', have == set(half), (len(have), len(half)))
        js = fanout(part, out, spec, *grid)
        new = laid(part, out)
        ok('no copper on a net that had its way', not have & set(new), sorted(have & set(new)))
        ok('...a lane for the others', path(js).get('path', '').startswith('lattice') and len(new) >= len(done - have) - 2,
           (path(js).get('path'), len(new), len(done - have)))
        ok('...the pins left out named', set((path(js).get('finished') or {}).values()) == have,
           (len(path(js).get('finished') or {}), len(have)))
        bad = drc(out, spec['clearance'])
        ok('...DRC-clean at the step\'s clearance', not bad, [(b.get('type'), b.get('message', '')[:80]) for b in bad[:4]])

        print('3. half of them have a track that ends inside the rim')
        short, out = os.path.join(td, 'short.kicad_pcb'), os.path.join(td, 'short_out.kicad_pcb')
        cx, cy = pcb.footprints[ref].x, pcb.footprints[ref].y
        rows = []
        for p in pcb.footprints[ref].pads:
            if p.net_name in half:
                w, h = min(p.size_x, p.size_y), max(p.size_x, p.size_y)
                dx, dy = (0.0, -0.3 * h if p.global_y > cy else 0.3 * h) if p.size_y > p.size_x else (-0.3 * h if p.global_x > cx else 0.3 * h, 0.0)
                net = f'"{p.net_name}"' if '(net "' in open(raw).read() else str(p.net_id)
                rows.append(f'\t(segment (start {p.global_x:.4f} {p.global_y:.4f}) (end {p.global_x + dx:.4f} {p.global_y + dy:.4f}) '
                            f'(width {min(0.1, w / 2):g}) (layer "F.Cu") (net {net}))')
        with open(raw) as fh:
            text = fh.read().rstrip()
        with open(short, 'w') as fh:
            fh.write(text[:-1] + '\n' + '\n'.join(rows) + '\n)\n')
        ok('the tracks stand on the board', len(laid(raw, short)) == len(half), (len(laid(raw, short)), len(half)))
        js = fanout(short, out, spec, *grid)
        ok('no pin left out', path(js).get('path', '').startswith('lattice') and not path(js).get('finished'),
           (path(js).get('path'), path(js).get('finished')))
    if FAILS:
        print(f'FAILED: {len(FAILS)} check(s)')
        return 1
    print('PASS: the lattice leaves out the pins whose way the board carries already')
    return 0


if __name__ == '__main__':
    sys.exit(main())
