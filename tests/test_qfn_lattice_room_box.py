#!/usr/bin/env python3
"""THE ROOM BEFORE THE FAN: a face of a QFN whose fan at the step's via is deeper than the room the board leaves in
front of it has its lattice's boundary at that room -- no nearer than the fan of the finest rung needs -- and not at the
step's fan depth past the parts in front of the face (awx/lattice_array.py QfnArray, rule 'fan_rung', set by
qfn_fanout's lattice method from the escalation policy's rungs).

  python3 tests/test_qfn_lattice_room_box.py

Every lane of the part runs out to the boundary and ends there. Where the boundary stands past the parts in front of a
face, the lanes' ends stand beyond them, side by side, in the room the route step needs to take them (and the other
nets) on along the face: whichever lane it takes last finds the others' routes across its end, and rip-up cannot free
it -- the walls next to the end are the neighbours' fanout copper, which a route step does not rip.

On a generated 0.5 mm QFN-32 (tests/stress/qfn_synth/synth_qfn.py, family q32p5: track 0.2, clearance 0.15, via
0.5 mm -- a fan 1.1 mm deep; at the finest rung 0.55 mm), two no-net two-pad parts lie out from the east face's
northern half, their inner pads 0.6 mm past the pins (the room the board leaves there, less a track's bar: 0.35 mm).

1. THE DEFECT GONE: `qfn_fanout.py --method lattice` lays the part, every lane out, DRC-clean; the step names the east
   face held to its room (`fanout_paths` `room_faces`: the step's fan depth, the boundary's); and no lane's copper on
   the east face stands further past the pins than the finest rung's fan (and a lattice step). Before, the boundary
   stood at the step's fan depth there, and the face's lanes ended 1.1 mm past the pins -- past the inner pads of the
   parts in front of the face.
2. THE WITNESS, ROOM ENOUGH: the bench as generated (its nearest parts 2 mm and more past the pins) holds no face to its
   room: the boundary stands at the step's fan on every face, as before.
3. THE WITNESS, NO RUNG: under `--escalation off` there is no finer rung to lay a lane at, and the east face stands at
   the step's fan as before.
4. PARTS A LITTLE FURTHER OUT (1 mm past the pins): the east face stands at its room -- past the finest rung's fan and
   short of the step's -- every lane out, DRC-clean.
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
QFN = os.path.join(ROOT, 'py_router', 'qfn_fanout.py')


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def bench(td):
    raw = os.path.join(td, 'q32p5.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                    '--family', 'q32p5', '--order', 'shuffle', '--seed', '0', '--fill', '0.5'], check=True, capture_output=True)
    run_utils.evidence(raw, 'the generated q32p5 bench')
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        return raw, json.load(fh)


def east_face(pcb, ref):
    """the east face's pads (those whose centre stands at the part's largest x) and their outer end"""
    fp = pcb.footprints[ref]
    x1 = max(p.global_x for p in fp.pads)
    ps = [p for p in fp.pads if abs(p.global_x - x1) < 0.02 and p.size_x > p.size_y]
    return ps, max(p.global_x + p.size_x / 2 for p in ps)


def crowded(raw, dst, spec, gap=0.6):
    """`raw` with no-net two-pad parts in front of the east face's northern half -- each lying out from the face (its
    pads 1 mm apart along x), its inner pad `gap` mm past the pins' outer ends, 1.5 mm apart along the face (a lane's
    way between two) --; its siblings carried"""
    pcb = parse(raw)
    ps, x_out = east_face(pcb, spec['ref'])
    # (the parts on the QFN's own side, their pads on its pins' layers -- read off the part)
    fp = pcb.footprints[spec['ref']]
    side, silk, lays = fp.layer, fp.ref_label.layer, ' '.join(f'"{l}"' for l in ps[0].layers)
    ys = sorted(p.global_y for p in ps)
    x = x_out + gap + 0.3 + 0.5
    blocks = []
    y = ys[0]
    i = 0
    while y <= (ys[0] + ys[-1]) / 2 + 1e-6:
        u = f'00000000-0000-4000-8000-0000000fe{i:01d}'
        blocks.append(f'  (footprint "Resistor_SMD:R_0402_1005Metric" (layer "{side}") (uuid "{u}a0") (at {x:.4f} {y:.4f})\n'
                      f'    (property "Reference" "X{i + 1}" (at 0 -2 0) (layer "{silk}") (uuid "{u}b0")\n'
                      f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n'
                      f'    (pad "1" smd rect (at -0.5 0) (size 0.6 0.55) (layers {lays}) (uuid "{u}c0"))\n'
                      f'    (pad "2" smd rect (at 0.5 0) (size 0.6 0.55) (layers {lays}) (uuid "{u}d0"))\n'
                      f'  )\n')
        y += 1.5
        i += 1
    with open(raw) as fh:
        t = fh.read()
    k = t.rfind(')')
    with open(dst, 'w') as fh:
        fh.write(t[:k] + ''.join(blocks) + t[k:])
    from copy_board import copy_siblings
    copy_siblings(raw, dst)
    run_utils.evidence(dst, 'the crowded bench')
    return dst, len(blocks)


def fanout(board, out, spec, *extra):
    """qfn_fanout.py --method lattice on `board` -> `out`: its JSON_SUMMARY"""
    argv = [sys.executable, '-X', 'utf8', QFN, board, '--output', out, '--component', spec['ref'], '--method', 'lattice',
            '--clearance', str(spec['clearance']), '--width', str(spec['track']), '--via-size', str(spec['via']),
            '--via-drill', str(spec['drill'])] + list(extra)
    r = run_utils.check(argv, accept=True)
    run_utils.evidence(out, 'the fanout\'s board')
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')), None)
    ok(f'{os.path.basename(out)}: a JSON_SUMMARY', line is not None, r.stdout[-300:])
    return json.loads(line[len('JSON_SUMMARY: '):]) if line else {}


def east_reach(out, spec, x_out):
    """how far past the east pins' outer ends the part's lane copper leaving the east face reaches (mm)"""
    pcb = parse(out)
    fp = pcb.footprints[spec['ref']]
    ps, _x = east_face(pcb, spec['ref'])
    nets = {p.net_id for p in ps if p.net_id}
    y0, y1 = min(p.global_y for p in ps) - 0.3, max(p.global_y for p in ps) + 0.3
    far = 0.0
    for s in pcb.segments:
        if s.net_id not in nets:
            continue
        for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            if y0 <= y <= y1 and x > x_out:
                far = max(far, x - x_out)
    return far, fp


def fan(spec, track, via, drill):
    from lattice_array import fan_depth
    return fan_depth(8, spec['pitch'], dict(clearance=spec['clearance'], track=track, fan_track=track, via_size=via,
                                            via_drill=drill, hole_to_hole=0.25))[0]


def drc(board, clearance):
    from check_drc import run_drc
    with contextlib.redirect_stdout(io.StringIO()):
        rows = run_drc(board, clearance=clearance, quiet=True, max_print=0, print_summary=False)
    return [r for r in rows if not r.get('accepted')]


def main():
    import fab_tiers
    with tempfile.TemporaryDirectory(prefix='room_box_') as td:
        raw, spec = bench(td)
        ref = spec['ref']
        step_fan = fan(spec, spec['track'], spec['via'], spec['drill'])
        fine = fab_tiers.escalation_rungs(len(spec['layers']))[-1]
        fine_fan = fan(spec, min(spec['track'], fine['track_width']), min(spec['via'], fine['via_diameter']),
                       min(spec['drill'], fine['via_drill']))
        ok(f'the step\'s fan ({step_fan:g} mm) is deeper than the finest rung\'s ({fine_fan:g} mm)', step_fan > fine_fan + 0.2,
           (step_fan, fine_fan))
        x_out = east_face(parse(raw), ref)[1]

        print('1. parts right in front of the east face: its boundary at the room, not at the step\'s fan')
        board, n = crowded(raw, os.path.join(td, 'crowded.kicad_pcb'), spec)
        ok(f'{n} part(s) stand in front of the east face', n >= 2, n)
        out = os.path.join(td, 'crowded_lat.kicad_pcb')
        js = fanout(board, out, spec)
        r = (js.get('fanout_paths') or {}).get(ref) or {}
        ok('the lattice laid the part, every lane out', r.get('path') in ('lattice', 'lattice+stubs')
           and r.get('lanes') and not r.get('open'), {k: r.get(k) for k in ('path', 'lanes', 'out', 'stubbed', 'open', 'why')})
        rf = (r.get('room_faces') or {}).get('E')
        ok('the step names the east face held to its room (the step\'s fan depth -> the boundary\'s)',
           rf is not None and abs(rf[0] - step_fan) < 1e-3 and rf[1] < step_fan - 0.2, r.get('room_faces'))
        far, _fp = east_reach(out, spec, x_out)
        step_grid = 0.1
        ok(f'no lane on the east face ends further past its pins than the finest rung\'s fan ({fine_fan:g} mm) and a step',
           far <= fine_fan + step_grid + 1e-6, f'{far:.3f} mm past the pins')
        bad = drc(out, js.get('min_clearance_used') or spec['clearance'])
        ok('DRC-clean at the floors the step wrote', not bad, [(x.get('type'), x.get('message', '')[:80]) for x in bad[:4]])

        print('2. the witness: room enough in front of every face')
        out2 = os.path.join(td, 'plain_lat.kicad_pcb')
        js2 = fanout(raw, out2, spec)
        r2 = (js2.get('fanout_paths') or {}).get(ref) or {}
        ok('the lattice laid the part', r2.get('path') in ('lattice', 'lattice+stubs'), r2.get('path'))
        ok('no face held to its room', not r2.get('room_faces'), r2.get('room_faces'))
        far2, _fp = east_reach(out2, spec, x_out)
        ok(f'the east face\'s lanes reach the step\'s fan ({step_fan:g} mm)', far2 >= step_fan - 1e-6, f'{far2:.3f} mm')

        print('3. the witness: no finer rung (--escalation off)')
        out3 = os.path.join(td, 'crowded_off.kicad_pcb')
        js3 = fanout(board, out3, spec, '--escalation', 'off')
        r3 = (js3.get('fanout_paths') or {}).get(ref) or {}
        ok('no face held to its room', not r3.get('room_faces'), r3.get('room_faces'))
        if r3.get('path') in ('lattice', 'lattice+stubs'):
            far3, _fp = east_reach(out3, spec, x_out)
            ok(f'the east face\'s lanes reach the step\'s fan ({step_fan:g} mm)', far3 >= step_fan - 1e-6, f'{far3:.3f} mm')
        print('4. parts a little further out: the east face stands at its room, between the two fans')
        board4, n4 = crowded(raw, os.path.join(td, 'crowded4.kicad_pcb'), spec, gap=1.0)
        out4 = os.path.join(td, 'crowded4_lat.kicad_pcb')
        js4 = fanout(board4, out4, spec)
        r4 = (js4.get('fanout_paths') or {}).get(ref) or {}
        ok('the lattice laid the part, every lane out', r4.get('path') in ('lattice', 'lattice+stubs')
           and r4.get('lanes') and not r4.get('open'), {k: r4.get(k) for k in ('path', 'lanes', 'out', 'stubbed', 'open', 'why')})
        rf4 = (r4.get('room_faces') or {}).get('E')
        ok(f'the east face stands at its room, past the finest rung\'s fan ({fine_fan:g} mm) and short of the step\'s',
           rf4 is not None and fine_fan + 0.05 < rf4[1] < step_fan - 0.05, r4.get('room_faces'))
        bad4 = drc(out4, js4.get('min_clearance_used') or spec['clearance'])
        ok('DRC-clean at the floors the step wrote', not bad4, [(x.get('type'), x.get('message', '')[:80]) for x in bad4[:4]])
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
