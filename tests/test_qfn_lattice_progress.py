#!/usr/bin/env python3
"""The QFN fan-out's PROGRESS, on generated benches (tests/stress/qfn_synth/synth_qfn.py): what a front-end's status
line and bar hear while the lattice lays a part (qfn_fanout/lattice_method.py's PROGRESS, QfnLanes' and QfnArray's
ticks), and what the stub fanout's passes report.

1. THE LATTICE (a 0.5 mm QFN-32 on four layers, `--method auto`): the step's progress_callback hears the run as ONE
   rising fraction -- every report a fraction report (progress_stages.WHOLE), never falling, ending at the whole --
   many reports, each label the part's ('QFN U1: ...') and saying where the run is: the lattice's preparation, each
   start of its five, the passes, the clearance check, the end.
2. REPORTING CHANGES NOTHING: the same tracks, vias and failed nets with the callback as without it.
3. THE STUB FANOUT (the same part on two layers: `auto` lays it by the stubs): its passes heard as one rising
   fraction too (progress_stages.loops), the labels keeping their counts. And where the lattice method hands a part
   to the stubs (`--method lattice` with vias in the pads asked for), a status line says so and why.
4. A CLI RUN AS A FRONT-END'S CHILD: `qfn_fanout.py` under KICAD_PROGRESS_LINES=1 prints KRT_PROGRESS lines that
   parse back to rising fraction reports; without the knob it prints none; the output board's copper is the same.
5. THE FANOUT TAB'S LATTICE CHILD (`awx/qfn_lattice.py`) under the knob prints its rounds' lattice progress as
   KRT_PROGRESS lines.
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]

FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {str(detail)[:400]}" if detail and not ok else ''), flush=True)
    if not ok:
        FAILS.append(name)
    return bool(ok)


def bench(tmp, family, name):
    raw = os.path.join(tmp, name + '.kicad_pcb')
    r = subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                        '--family', family, '--order', 'shuffle', '--seed', '0', '--fill', '0.5'],
                       capture_output=True, text=True)
    if r.returncode or not os.path.isfile(raw):
        raise AssertionError(f"BROKEN TEST: synth_qfn.py failed: {r.stdout[-600:]}{r.stderr[-600:]}")
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        return raw, json.load(fh)


def key(tracks, vias):
    return (sorted((round(t['start'][0], 6), round(t['start'][1], 6), round(t['end'][0], 6), round(t['end'][1], 6),
                    t['net_id'], t['layer'], round(t['width'], 6)) for t in tracks),
            sorted((round(v['x'], 6), round(v['y'], 6), v.get('net_id'), round(v.get('size') or 0, 6),
                    round(v.get('drill') or 0, 6)) for v in vias))


def fan(board, spec, cb, **more):
    """the engine on a freshly parsed board: ((tracks, vias) key, failed, LAST_PARTS row)"""
    from kicad_parser import parse_kicad_pcb
    import qfn_fanout
    from qfn_fanout import lattice_method
    pcb = parse_kicad_pcb(board)
    fp = pcb.footprints[spec['ref']]
    tr, vi, failed = qfn_fanout.generate_qfn_fanout(
        fp, pcb, layer=fp.layer, track_width=spec['track'], clearance=spec['clearance'], via_size=spec['via'],
        via_drill=spec['drill'], progress_callback=cb, **more)
    return key(tr, vi), sorted(failed), dict(lattice_method.LAST_PARTS.get(spec['ref']) or {})


def file_copper(path):
    from kicad_parser import parse_kicad_pcb
    p = parse_kicad_pcb(path)
    return (sorted((round(s.start_x, 5), round(s.start_y, 5), round(s.end_x, 5), round(s.end_y, 5), s.layer, s.net_id,
                    round(s.width, 5)) for s in p.segments),
            sorted((round(v.x, 5), round(v.y, 5), v.net_id, round(v.size, 5)) for v in p.vias))


def main():
    import contextlib
    import io
    from progress_stages import WHOLE, is_fraction, parse_line
    tmp = tempfile.mkdtemp(prefix='krt_qfn_progress_')
    b4, s4 = bench(tmp, 'q32p5L4', 'q32L4')
    b2, s2 = bench(tmp, 'q32p5', 'q32L2')
    env = dict(os.environ)
    env.pop('KICAD_QFN_METHOD', None)
    if os.environ.get('KICAD_QFN_METHOD'):
        raise AssertionError("BROKEN TEST: KICAD_QFN_METHOD is set; this test grades the default method")

    print("1. the lattice: one rising fraction, informative labels")
    got = []
    with contextlib.redirect_stdout(io.StringIO()):
        k_cb, f_cb, row = fan(b4, s4, lambda c, t, m: got.append((c, t, m)))
    check("the lattice laid the part", row.get('path') == 'lattice', row)
    check("many reports", len(got) >= 15, len(got))
    check("every report a fraction report", got and all(is_fraction(t) for _c, t, _m in got), got[:3])
    vals = [c for c, _t, _m in got]
    check("the fraction never falls", all(b >= a for a, b in zip(vals, vals[1:])), vals)
    check("it rises through the run, to the whole", len(set(vals)) >= 10 and vals[-1] == WHOLE, vals[-5:])
    labels = [m for _c, _t, m in got]
    check("every label the part's", all(m.startswith(f"QFN {s4['ref']}: ") for m in labels), labels[:3])
    for words in ('preparing the lattice', 'lattice start 1/5', 'lattice start 5/5', 'pass 1/4', 'lanes',
                  'checking that the copper clears the board', 'the lattice laid'):
        check(f"a label says '{words}'", any(words in m for m in labels), sorted(set(labels))[:20])

    print("2. reporting changes nothing")
    with contextlib.redirect_stdout(io.StringIO()):
        k_no, f_no, _row = fan(b4, s4, None)
    check("the same copper and failed nets with the callback as without", (k_cb, f_cb) == (k_no, f_no),
          f"{len(k_cb[0])}/{len(k_no[0])} tracks, {len(k_cb[1])}/{len(k_no[1])} vias")
    check("the copper carries vias (a lattice's, not a stub fan's)", len(k_cb[1]) > 0)

    print("3. the stub fanout: its passes as one rising fraction")
    got2 = []
    with contextlib.redirect_stdout(io.StringIO()):
        _k2, _f2, row2 = fan(b2, s2, lambda c, t, m: got2.append((c, t, m)))
    check("two layers: auto lays it by the stubs", row2.get('path') == 'stubs', row2)
    counted = [(c, m) for c, t, m in got2 if t and is_fraction(t) and m.endswith(')')]
    check("its counted reports arrive as fraction reports, label '... (i/N)'", len(counted) >= 5, got2[:6])
    v2 = [c for c, t, _m in got2 if t]
    check("the fraction never falls", v2 and all(b >= a for a, b in zip(v2, v2[1:])), v2)
    got3 = []
    with contextlib.redirect_stdout(io.StringIO()):
        _k3, _f3, row3 = fan(b4, s4, lambda c, t, m: got3.append((c, t, m)), method='lattice',
                             escape_method='underpad')
    check("the lattice method hands the part to the stubs (vias in the pads asked for)",
          row3.get('path') == 'stubs' and row3.get('fallback') == 'via-in-pad', row3)
    check("...and a status line says so, and why",
          any('the stub fanout lays the part (via-in-pad)' in m for _c, _t, m in got3), [m for _c, _t, m in got3][:4])

    print("4. a CLI run as a front-end's child: KRT_PROGRESS lines")
    outs = {}
    for knob in ('1', ''):
        out = os.path.join(tmp, f'cli_{knob or "off"}.kicad_pcb')
        e = dict(env, KICAD_PROGRESS_LINES=knob)
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'qfn_fanout.py'), b4, '--output', out,
                            '--component', s4['ref'], '--width', str(s4['track']), '--clearance', str(s4['clearance']),
                            '--via-size', str(s4['via']), '--via-drill', str(s4['drill'])],
                           capture_output=True, text=True, env=e, cwd=tmp)
        if r.returncode or not os.path.isfile(out):
            raise AssertionError(f"BROKEN TEST: qfn_fanout.py failed (exit {r.returncode}): {r.stdout[-800:]}"
                                 f"{r.stderr[-800:]}")
        outs[knob] = (r.stdout, out)
    lines = [parse_line(ln) for ln in outs['1'][0].splitlines()]
    lines = [x for x in lines if x is not None]
    check("with the knob: KRT_PROGRESS lines, fraction reports", len(lines) >= 10 and all(is_fraction(t) for _c, t, _m in lines),
          len(lines))
    lv = [c for c, _t, _m in lines]
    check("...rising", all(b >= a for a, b in zip(lv, lv[1:])) and lv[-1] == WHOLE, lv[-5:])
    check("without the knob: none", not any(parse_line(ln) for ln in outs[''][0].splitlines()))
    check("the same copper either way", file_copper(outs['1'][1]) == file_copper(outs[''][1]))

    print("5. the Fanout tab's lattice child (awx/qfn_lattice.py)")
    out = os.path.join(tmp, 'child.kicad_pcb')
    r = subprocess.run([sys.executable, '-u', '-X', 'utf8', os.path.join(ROOT, 'awx', 'qfn_lattice.py'), b4, out,
                        '--component', s4['ref']], capture_output=True, text=True,
                       env=dict(env, KICAD_PROGRESS_LINES='1'), cwd=tmp)
    if r.returncode or not os.path.isfile(out):
        raise AssertionError(f"BROKEN TEST: qfn_lattice.py failed (exit {r.returncode}): {r.stdout[-800:]}{r.stderr[-800:]}")
    cl = [x for x in (parse_line(ln) for ln in r.stdout.splitlines()) if x is not None]
    check("its rounds' lattice progress as KRT_PROGRESS lines",
          len(cl) >= 10 and any(f"round 1/1, {s4['ref']}: lattice start 1/5" in m for _c, _t, m in cl),
          [m for _c, _t, m in cl][:5])

    print()
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s): " + '; '.join(FAILS))
        return 1
    print("PASSED")
    return 0


if __name__ == '__main__':
    sys.exit(main())
