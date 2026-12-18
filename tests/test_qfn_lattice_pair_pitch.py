#!/usr/bin/env python3
"""A pair's legs in the QFN lattice stand at THE STEP'S OWN PITCH -- its track width and clearance --, not at its net
class's diff pair width and gap (awx/lattice_qfn.py QfnLanes.pair_geometry): the route after couples a pair at the
sizes its own step is given, and a pair laid apart at another pitch is laid again by it.

  python3 tests/test_qfn_lattice_pair_pitch.py

On a generated 0.5 mm QFN-32 pair bench (tests/stress/qfn_synth/synth_qfn.py, family q32p5dp): three diff pairs of a
net class DIFF whose diff pair width and gap (0.15 / 0.2 mm) are not the step's (0.1 / 0.1 mm).

1. awx/qfn_lattice.py at --track-width 0.1 --clearance 0.1: every pair's pitch 0.2 mm, its legs drawn 0.1 mm, its
   width and gap read from the step (the pair report's `source`), and the pairs' copper 0.1 mm wide.
2. qfn_fanout's lattice method (`--method lattice`, in this process) at --width 0.1 --clearance 0.1: the lattice is
   laid with the pairs at 0.2 mm.
3. A RUNG: the lattice laid finer than the step (an escalated rung, 0.08 / 0.08, its hand-over pitch the step's 0.2)
   keeps the pairs at the step's 0.2 mm, their legs drawn at the rung's 0.08.
Each fails on the class's pitch (0.1 + 0.2 = 0.3, at the rung 0.28).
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
STEP = dict(clearance=0.1, track=0.1)


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def pitches(rep):
    """{pair: (pitch, drawn width, source)} off a lattice report's pairs"""
    return {k: (v.get('pitch'), v.get('width'), v.get('source')) for k, v in (rep.get('pairs') or {}).items() if 'pitch' in v}


def main():
    with tempfile.TemporaryDirectory(prefix='pair_pitch_') as td:
        raw = os.path.join(td, 'q32p5dp.kicad_pcb')
        subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                        '--family', 'q32p5dp', '--order', 'random', '--seed', '0', '--fill', '0.5'], check=True, capture_output=True)
        run_utils.evidence(raw, 'the generated pair bench')
        with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
            spec = json.load(fh)
        ok('the bench\'s pairs have a class width and gap other than the step\'s',
           len(spec['pairs']) == 3 and (spec['pair_width'], spec['pair_gap']) != (STEP['track'], STEP['clearance']),
           (spec.get('pairs'), spec.get('pair_width'), spec.get('pair_gap')))
        want = round(STEP['track'] + STEP['clearance'], 4)

        print('1. awx/qfn_lattice.py at the step\'s sizes')
        import qfn_lattice
        out = os.path.join(td, 'lat.kicad_pcb')
        js = os.path.join(td, 'lat.json')
        with contextlib.redirect_stdout(io.StringIO()) as buf:
            rc = qfn_lattice.main([raw, out, '--component', 'U1', '--clearance', str(STEP['clearance']), '--track-width',
                                   str(STEP['track']), '--via-size', str(spec['via']), '--via-drill', str(spec['drill']), '--json-out', js])
        ok('qfn_lattice exits 0', rc == 0, buf.getvalue()[-300:])
        run_utils.evidence(out, 'the lattice\'s board')
        with open(js) as fh:
            rep = json.load(fh)['parts']['U1']
        got = pitches(rep)
        ok(f'every pair at the step\'s pitch ({want} mm), its legs drawn {STEP["track"]} mm',
           len(got) == 3 and all(abs(p - want) < 1e-6 and abs(w - STEP['track']) < 1e-6 for p, w, _s in got.values()), got)
        ok('...read from the step, not the net class', got and all('step' in s and 'netclass' not in s for _p, _w, s in got.values()), got)
        pcb = parse(out)
        ids = {n.name: i for i, n in pcb.nets.items()}
        w = {round(s.width, 4) for s in pcb.segments if s.net_id in {ids[n] for pr in spec['pairs'] for n in pr}}
        ok(f'the pairs\' copper {STEP["track"]} mm wide', w == {STEP['track']}, w)

        print('2. qfn_fanout\'s lattice method at the step\'s sizes')
        import qfn_fanout
        from qfn_fanout import lattice_method as LM
        QL, _RE = LM._lattice_modules()
        seen = []
        was = QL.lay_part

        def spy(*a, **k):
            got_ = was(*a, **k)
            seen.append(got_[0])
            return got_
        QL.lay_part = spy
        try:
            board = parse(raw)
            with contextlib.redirect_stdout(io.StringIO()):
                qfn_fanout.generate_qfn_fanout(board.footprints['U1'], board, method='lattice', clearance=STEP['clearance'],
                                               track_width=STEP['track'], via_size=spec['via'], via_drill=spec['drill'], grid_step=0.1)
        finally:
            QL.lay_part = was
        path = (LM.LAST_PARTS.get('U1') or {}).get('path')
        ok('the lattice laid the part', path in ('lattice', 'lattice+stubs') and seen, path)
        got = pitches(seen[0]) if seen else {}
        ok(f'its pairs at the step\'s pitch ({want} mm)', len(got) == 3 and all(abs(p - want) < 1e-6 for p, _w, _s in got.values()), got)

        print('3. a rung finer than the step')
        rung = dict(clearance=0.08, track_width=0.08, via_diameter=spec['via'], via_drill=spec['drill'])
        rules = qfn_lattice.lattice_rules(rung, qfn_lattice.grid_for(board, 'U1'), {}, handoff=want)
        with contextlib.redirect_stdout(io.StringIO()):
            rep_r, _cop = QL.lay_part(raw, 'U1', rules, plan=True, log=lambda *a, **k: None)
        got = pitches(rep_r)
        ok(f'the pairs at the step\'s pitch ({want} mm), their legs at the rung\'s 0.08 mm',
           len(got) == 3 and all(abs(p - want) < 1e-6 and abs(w - 0.08) < 1e-6 for p, w, _s in got.values()), got)
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
