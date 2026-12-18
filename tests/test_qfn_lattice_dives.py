#!/usr/bin/env python3
"""A LANE WHOSE DESTINATION STANDS UNDER ITS OWN PINS DIVES THERE (qfn_fanout.lattice_method._dives): a signal pin whose
lane's destination -- the nearest pad of its net on another part -- is a surface pad on the far side, its middle inside
the part's pins, goes down at its pin (a via in its pad where the board lets a via stand in a pad of its net, else one
just past its pad's end on its own axis) instead of running out to the lattice's boundary; the lattice lays no lane for
it and keeps its lanes off the dive.

The bench: a 0.5 mm QFN-32 on four layers (tests/stress/qfn_synth), pin 4's resistor turned over onto the far side and
set under the pin, its pad of pin 4's net right under pin 4's pad.

1. IN THE PAD: the lattice lays the part, pin 4 dived 'in pad' -- a via of its net in its pad, standing in the
   resistor's pad below, so the net is joined there --, no lane of pin 4's net out to the boundary, the board
   DRC-clean at the step's clearance.
2. BESIDE THE PAD: the same with the step's same-net pad clearance active (no via in a pad of its net): pin 4 dived
   'beside' -- a via of its net just past its pad's end on its own axis, a track from the pad to it --, DRC-clean.
3. THE WITNESS: the resistor where the bench put it, on the pins' side out in front of the part -- no dive, pin 4's lane
   laid as before.

    python3 tests/test_qfn_lattice_dives.py
"""
import contextlib
import io
import json
import math
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS = []
QFN = os.path.join(ROOT, 'py_router', 'qfn_fanout.py')
PIN = '4'                   # (a signal pin between two signal pins: no supply pin's via site beside it)
VIA = 0.4                   # (a via a pin's pad holds at the bench's pitch and clearance)


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def bench(td):
    raw = os.path.join(td, 'q32.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                    '--family', 'q32p5L4', '--order', 'shuffle', '--seed', '0', '--fill', '0.5'],
                   check=True, capture_output=True)
    run_utils.evidence(raw, 'the generated bench')
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        return raw, json.load(fh)


def under(raw, td, spec):
    """the bench with the resistor of pin 4's net turned over onto the far side, its pad of that net right under pin 4"""
    pcb = parse(raw)
    ref = spec['ref']
    pin = next(p for p in pcb.footprints[ref].pads if p.pad_number == PIN)
    res = next(f for r, f in pcb.footprints.items() if r != ref and any(p.net_id == pin.net_id for p in f.pads))
    own = next(p for p in res.pads if p.net_id == pin.net_id)
    with open(raw) as fh:
        t = fh.read()
    i = t.find(f'(property "Reference" "{res.reference}"')
    s = t.rfind('(footprint ', 0, i)
    d, e = 0, s
    for j in range(s, len(t)):
        d += {'(': 1, ')': -1}.get(t[j], 0)
        if d == 0:
            e = j + 1
            break
    b = t[s:e]
    lx, ly = own.local_x, own.local_y
    at = (round(pin.global_x - lx, 4), round(pin.global_y - ly, 4))
    b = re.sub(r'^\(footprint ("[^"]*") \(layer "F\.Cu"\)(.*?)\(at [-\d.]+ [-\d.]+\)',
               lambda m: f'(footprint {m.group(1)} (layer "B.Cu"){m.group(2)}(at {at[0]} {at[1]})', b, count=1, flags=re.S)
    b = b.replace('"F.Cu" "F.Mask" "F.Paste"', '"B.Cu" "B.Mask" "B.Paste"').replace('(layer "F.SilkS")', '(layer "B.SilkS")')
    out = os.path.join(td, 'under.kicad_pcb')
    with open(out, 'w') as fh:
        fh.write(t[:s] + b + t[e:])
    from copy_board import copy_siblings
    copy_siblings(raw, out)
    run_utils.evidence(out, 'the bench with the resistor under pin 4')
    return out, res.reference


def fanout(board, out, spec, *extra):
    argv = [sys.executable, '-X', 'utf8', QFN, board, '--output', out, '--component', spec['ref'], '--method', 'lattice',
            '--clearance', str(spec['clearance']), '--width', str(spec['track']), '--via-size', str(VIA),
            '--via-drill', str(spec['drill']), '--grid-step', '0.1'] + list(extra)
    r = run_utils.check(argv, accept=True)
    run_utils.evidence(out, 'the fanout\'s board')
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')), None)
    ok(f'{os.path.basename(out)}: a JSON_SUMMARY', line is not None, r.stdout[-300:])
    return json.loads(line[len('JSON_SUMMARY: '):]) if line else {}


def drc(board, clearance):
    from check_drc import run_drc
    with contextlib.redirect_stdout(io.StringIO()):
        rows = run_drc(board, clearance=clearance, quiet=True, max_print=0, print_summary=False)
    return [r for r in rows if not r.get('accepted')]


def copper_of(board, net_name):
    pcb = parse(board)
    nid = next(i for i, n in pcb.nets.items() if n.name == net_name)
    return pcb, [s for s in pcb.segments if s.net_id == nid], [v for v in pcb.vias if v.net_id == nid]


def main():
    with tempfile.TemporaryDirectory() as td:
        raw, spec = bench(td)
        ref = spec['ref']
        board, rname = under(raw, td, spec)
        pcb = parse(board)
        pin = next(p for p in pcb.footprints[ref].pads if p.pad_number == PIN)
        dest = next(p for p in pcb.footprints[rname].pads if p.net_id == pin.net_id)
        ok('the bench: the resistor on the far side, its pad of pin 4\'s net under pin 4',
           'B.Cu' in dest.layers and abs(dest.global_x - pin.global_x) < 1e-3 and abs(dest.global_y - pin.global_y) < 1e-3,
           (dest.layers, dest.global_x, dest.global_y, pin.global_x, pin.global_y))

        print('1. in the pad')
        out = os.path.join(td, 'in_pad.kicad_pcb')
        js = fanout(board, out, spec)
        r = (js.get('fanout_paths') or {}).get(ref) or {}
        ok('the lattice laid the part, pin 4 dived in its pad', r.get('path', '').startswith('lattice')
           and (r.get('dives') or {}).get(PIN) == 'in pad', (r.get('path'), r.get('dives')))
        p1, segs, vias = copper_of(out, pin.net_name)
        ok('...a via of its net in its pad, standing in the resistor\'s pad below', any(
            abs(v.x - pin.global_x) <= pin.size_x / 2 and abs(v.y - pin.global_y) <= pin.size_y / 2
            and abs(v.x - dest.global_x) <= dest.size_x / 2 and abs(v.y - dest.global_y) <= dest.size_y / 2 for v in vias),
            [(v.x, v.y) for v in vias])
        far = max([math.hypot(x - pin.global_x, y - pin.global_y) for s in segs
                   for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))] or [0.0])
        ok('...no lane of its net out to the boundary', far < 1e-6, far)
        bad = drc(out, spec['clearance'])
        ok('DRC-clean at the step\'s clearance', not bad, [(b.get('type'), b.get('message', '')[:80]) for b in bad[:4]])

        print('2. beside the pad, the step\'s same-net pad clearance active')
        out2 = os.path.join(td, 'beside.kicad_pcb')
        js2 = fanout(board, out2, spec, '--same-net-pad-clearance', '0.1')
        r2 = (js2.get('fanout_paths') or {}).get(ref) or {}
        ok('pin 4 dived beside its pad', (r2.get('dives') or {}).get(PIN) == 'beside', (r2.get('path'), r2.get('dives')))
        _p2, segs2, vias2 = copper_of(out2, pin.net_name)
        hl = max(pin.size_x, pin.size_y) / 2
        ok('...a via of its net just past its pad\'s end on its axis, a track to it', segs2 and any(
            hl < math.hypot(v.x - pin.global_x, v.y - pin.global_y) <= hl + spec['clearance'] + VIA / 2 + 1e-6
            and (abs(v.x - pin.global_x) < 1e-6 or abs(v.y - pin.global_y) < 1e-6) for v in vias2),
            ([(v.x, v.y) for v in vias2], len(segs2)))
        bad2 = drc(out2, spec['clearance'])
        ok('DRC-clean', not bad2, [(b.get('type'), b.get('message', '')[:80]) for b in bad2[:4]])

        print('3. the witness: the resistor out in front of the part, on the pins\' side')
        out3 = os.path.join(td, 'front.kicad_pcb')
        js3 = fanout(raw, out3, spec)
        r3 = (js3.get('fanout_paths') or {}).get(ref) or {}
        _p3, segs3, _v3 = copper_of(out3, pin.net_name)
        ok('no dive, pin 4\'s lane laid', not (r3.get('dives') or {}) and segs3, (r3.get('dives'), len(segs3)))
    if FAILS:
        print(f'FAILED: {len(FAILS)} check(s)')
        return 1
    print('PASS: a lane whose destination stands under its pins dives there')
    return 0


if __name__ == '__main__':
    sys.exit(main())
