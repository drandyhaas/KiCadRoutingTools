#!/usr/bin/env python3
"""qfn_fanout's AUTO METHOD (`--method auto`, the KICAD_QFN_METHOD knob's `auto`; lattice_method.auto_stubs_reason),
on generated benches (tests/stress/qfn_synth/synth_qfn.py): the lattice where the board has a copper layer between its
outer two, the stub fanout where it has none -- the lattice moves a lane it cannot keep on the pads' layer to another
layer, and on a board of two copper layers the one other layer is the far side.

1. A BOARD OF TWO COPPER LAYERS (a 0.5 mm QFN-32): `--method auto` takes the stub fanout -- path `stubs`, fallback
   `layers`, said on a QFN_FANOUT_PATH line -- and lays the very copper `--method stubs` lays. The same with the knob
   and no --method. The witness: `--method lattice` on the same board takes the lattice.
2. A BOARD WITH INNER COPPER LAYERS (a 0.5 mm QFN-64 on four): `--method auto` takes the lattice, every lane out, and
   lays the very copper `--method lattice` lays.
3. THE RULE reads the board's copper layers and nothing else: `auto_stubs_reason` gives a reason on two layers and
   None on four.
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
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


def bench(td, family):
    raw = os.path.join(td, f'{family}.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                    '--family', family, '--order', 'shuffle', '--seed', '0', '--fill', '0.5'], check=True,
                   capture_output=True)
    run_utils.evidence(raw, f'the generated {family} bench')
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        return raw, json.load(fh)


def fanout(board, out, spec, *extra, env=None):
    """qfn_fanout.py on `board` -> `out`: (its JSON_SUMMARY, its output)"""
    argv = [sys.executable, '-X', 'utf8', QFN, board, '--output', out, '--component', spec['ref'],
            '--clearance', str(spec['clearance']), '--width', str(spec['track']), '--via-size', str(spec['via']),
            '--via-drill', str(spec['drill'])] + list(extra)
    r = run_utils.check(argv, accept=True, env=env)
    run_utils.evidence(out, 'the fanout\'s board')
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')), None)
    ok(f'{os.path.basename(out)}: a JSON_SUMMARY', line is not None, r.stdout[-300:])
    return (json.loads(line[len('JSON_SUMMARY: '):]) if line else {}), r.stdout


def path_of(js, ref):
    return (js.get('fanout_paths') or {}).get(ref) or {}


def copper(path):
    p = parse(path)
    return (sorted((round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4), s.layer)
                   for s in p.segments), sorted((round(v.x, 4), round(v.y, 4)) for v in p.vias))


def two_layers(td):
    print('1. a board of two copper layers: the stub fanout')
    raw, spec = bench(td, 'q32p5')
    ref = spec['ref']
    ok('the bench has two copper layers', len(parse(raw).board_info.copper_layers) == 2)
    js, out = fanout(raw, os.path.join(td, 'auto.kicad_pcb'), spec, '--method', 'auto')
    r = path_of(js, ref)
    ok('--method auto takes the stub fanout', r.get('path') == 'stubs' and r.get('fallback') == 'layers', r)
    ok('...and says so on a QFN_FANOUT_PATH line', any(ln.startswith(f'QFN_FANOUT_PATH {ref}: stubs') for ln in
                                                      out.splitlines()), [ln for ln in out.splitlines() if 'QFN_FANOUT' in ln])
    ok('the step ran as auto', js.get('fanout_method') == 'auto', js.get('fanout_method'))
    js_s, _ = fanout(raw, os.path.join(td, 'stubs.kicad_pcb'), spec, '--method', 'stubs')
    ok('...with the very copper --method stubs lays',
       copper(os.path.join(td, 'auto.kicad_pcb')) == copper(os.path.join(td, 'stubs.kicad_pcb')))
    js_k, _ = fanout(raw, os.path.join(td, 'knob.kicad_pcb'), spec, env=dict(os.environ, KICAD_QFN_METHOD='auto'))
    rk = path_of(js_k, ref)
    ok('the knob alone does the same', rk.get('path') == 'stubs' and rk.get('fallback') == 'layers'
       and copper(os.path.join(td, 'knob.kicad_pcb')) == copper(os.path.join(td, 'stubs.kicad_pcb')), rk)
    js_l, _ = fanout(raw, os.path.join(td, 'lat.kicad_pcb'), spec, '--method', 'lattice')
    ok('witness: --method lattice on the same board takes the lattice', path_of(js_l, ref).get('path') == 'lattice',
       js_l.get('fanout_paths'))


def inner_layers(td):
    print('2. a board with inner copper layers: the lattice')
    raw, spec = bench(td, 'q64p5')
    ref = spec['ref']
    ok('the bench has inner copper layers', len(parse(raw).board_info.copper_layers) > 2)
    js, _ = fanout(raw, os.path.join(td, 'auto4.kicad_pcb'), spec, '--method', 'auto')
    r = path_of(js, ref)
    ok('--method auto takes the lattice, every lane out', r.get('path') == 'lattice' and r.get('lanes')
       and r.get('out') == r.get('lanes'), r)
    js_l, _ = fanout(raw, os.path.join(td, 'lat4.kicad_pcb'), spec, '--method', 'lattice')
    ok('...with the very copper --method lattice lays',
       copper(os.path.join(td, 'auto4.kicad_pcb')) == copper(os.path.join(td, 'lat4.kicad_pcb')))


def the_rule():
    print('3. the rule reads the board\'s copper layers')
    from qfn_fanout import lattice_method

    def board(layers):
        return types.SimpleNamespace(board_info=types.SimpleNamespace(copper_layers=layers))
    ok('two copper layers: a reason', bool(lattice_method.auto_stubs_reason(board(['top', 'bottom']))))
    ok('four copper layers: none', lattice_method.auto_stubs_reason(board(['top', 'a', 'b', 'bottom'])) is None)
    ok('auto is a method', lattice_method.resolve_method('auto') == 'auto')


def main():
    with tempfile.TemporaryDirectory() as td:
        two_layers(td)
    with tempfile.TemporaryDirectory() as td:
        inner_layers(td)
    the_rule()
    print(f'\n{len(FAILS)} failure(s)' + (': ' + '; '.join(FAILS) if FAILS else ''))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
