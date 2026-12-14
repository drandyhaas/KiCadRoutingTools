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
4. AUTO IS THE DEFAULT: a step with no --method and no knob runs as `auto` -- on the two-layer bench the stub fanout
   (fallback `layers`) with the very copper `--method stubs` lays, on the four-layer bench the lattice with the very
   copper `--method lattice` lays. The witness: `--method stubs` still forces the stub fanout on four layers.
5. ONE DEFAULT ON EVERY FRONT (lattice_method.DEFAULT_METHOD): the CLI's --method defaults to None and offers
   lattice_method.METHODS; the engine's `method` defaults to None and resolves it to DEFAULT_METHOD; the GUI's
   fanout call passes the config's qfn_method, which no plugin control or saved setting carries, so None; and
   manifest_to_plan converts a recorded step with no --method to a plan step with no qfn_method (an explicit one is
   carried), so a replayed plan takes the same default.
6. A RUN STARTS WITH NONE OF THE LAST RUN'S RECORDS: the GUI fans many parts in one process and declares
   lattice_method.LAST_RUNGS after each, so a rung an earlier part kept must not be declared again by a later run --
   generate_qfn_fanout empties LAST_RUNGS and LAST_IGNORED as it starts, on every path.
"""
import ast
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


def no_knob():
    """this environment without the KICAD_QFN_METHOD knob: a step that names no method takes the default"""
    env = dict(os.environ)
    env.pop('KICAD_QFN_METHOD', None)
    return env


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
    fresh_records(raw, spec)
    print('4. auto is the default: two copper layers')
    js_d, _ = fanout(raw, os.path.join(td, 'default.kicad_pcb'), spec, env=no_knob())
    rd = path_of(js_d, ref)
    ok('no --method, no knob: the step runs as auto', js_d.get('fanout_method') == 'auto', js_d.get('fanout_method'))
    ok('...the stub fanout, with the very copper --method stubs lays', rd.get('path') == 'stubs'
       and rd.get('fallback') == 'layers'
       and copper(os.path.join(td, 'default.kicad_pcb')) == copper(os.path.join(td, 'stubs.kicad_pcb')), rd)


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
    print('4. auto is the default: inner copper layers')
    js_d, _ = fanout(raw, os.path.join(td, 'default4.kicad_pcb'), spec, env=no_knob())
    rd = path_of(js_d, ref)
    ok('no --method, no knob: the step runs as auto', js_d.get('fanout_method') == 'auto', js_d.get('fanout_method'))
    ok('...the lattice, with the very copper --method lattice lays', rd.get('path') == 'lattice'
       and copper(os.path.join(td, 'default4.kicad_pcb')) == copper(os.path.join(td, 'lat4.kicad_pcb')), rd)
    js_s, _ = fanout(raw, os.path.join(td, 'stubs4.kicad_pcb'), spec, '--method', 'stubs', env=no_knob())
    ok('witness: --method stubs still forces the stub fanout here', path_of(js_s, ref).get('path') == 'stubs'
       and not path_of(js_s, ref).get('fallback'), path_of(js_s, ref))


def the_rule():
    print('3. the rule reads the board\'s copper layers')
    from qfn_fanout import lattice_method

    def board(layers):
        return types.SimpleNamespace(board_info=types.SimpleNamespace(copper_layers=layers))
    ok('two copper layers: a reason', bool(lattice_method.auto_stubs_reason(board(['top', 'bottom']))))
    ok('four copper layers: none', lattice_method.auto_stubs_reason(board(['top', 'a', 'b', 'bottom'])) is None)
    ok('auto is a method', lattice_method.resolve_method('auto') == 'auto')


def fresh_records(raw, spec):
    print("6. a run starts with none of the last run's records")
    import qfn_fanout
    from qfn_fanout import lattice_method as LM
    pcb = parse(raw)
    for how in ('stubs', 'auto', 'lattice'):
        LM.LAST_RUNGS['U_EARLIER'] = {'sizes': {}, 'nets': ['N'], 'net_ids': [1]}
        LM.LAST_IGNORED[:] = ['--nets EARLIER']
        with contextlib.redirect_stdout(io.StringIO()):
            qfn_fanout.generate_qfn_fanout(pcb.footprints[spec['ref']], pcb, method=how, clearance=spec['clearance'],
                                           track_width=spec['track'], via_size=spec['via'], via_drill=spec['drill'],
                                           grid_step=0.1)
        ok(f"--method {how}: an earlier run's kept rung is not this run's", 'U_EARLIER' not in LM.LAST_RUNGS,
           sorted(LM.LAST_RUNGS))
        ok(f"--method {how}: nor its ignored settings", '--nets EARLIER' not in LM.LAST_IGNORED, LM.LAST_IGNORED)


def _call(tree, pred):
    """the first ast.Call in `tree` for which pred(call) holds, else None"""
    return next((n for n in ast.walk(tree) if isinstance(n, ast.Call) and pred(n)), None)


def _kw(call, name):
    return next((k.value for k in call.keywords if k.arg == name), None)


def one_default():
    print('5. one default on every front')
    import inspect
    import env_knobs
    import qfn_fanout
    from qfn_fanout import lattice_method
    ok('the default is auto', lattice_method.DEFAULT_METHOD == 'auto', lattice_method.DEFAULT_METHOD)
    ok('...and one of the methods', lattice_method.DEFAULT_METHOD in lattice_method.METHODS, lattice_method.METHODS)
    was = getattr(env_knobs, 'QFN_METHOD', '')
    try:
        env_knobs.QFN_METHOD = ''
        ok('engine: no method and no knob resolves to the default',
           lattice_method.resolve_method(None) == lattice_method.DEFAULT_METHOD, lattice_method.resolve_method(None))
        env_knobs.QFN_METHOD = 'stubs'
        ok('engine: the knob outranks the default', lattice_method.resolve_method(None) == 'stubs')
        ok('engine: a named method outranks the knob', lattice_method.resolve_method('lattice') == 'lattice')
    finally:
        env_knobs.QFN_METHOD = was
    sig = inspect.signature(qfn_fanout.generate_qfn_fanout)
    ok("engine: generate_qfn_fanout's method defaults to None", sig.parameters['method'].default is None)

    # the CLI: --method defaults to None (the engine resolves it) and offers the engine's methods
    with open(os.path.join(ROOT, 'py_router', 'qfn_fanout', '__init__.py'), encoding='utf-8') as fh:
        cli = ast.parse(fh.read())
    arg = _call(cli, lambda c: isinstance(c.func, ast.Attribute) and c.func.attr == 'add_argument'
                and c.args and isinstance(c.args[0], ast.Constant) and c.args[0].value == '--method')
    ok('CLI: a --method flag', arg is not None)
    if arg is not None:
        d = _kw(arg, 'default')
        ok('CLI: --method defaults to None, so the engine default applies',
           isinstance(d, ast.Constant) and d.value is None, ast.dump(d) if d is not None else 'no default=')
        ch = _kw(arg, 'choices')
        ok("CLI: --method's choices are lattice_method.METHODS", ch is not None and 'METHODS' in ast.unparse(ch),
           ast.unparse(ch) if ch is not None else 'no choices=')

    # the GUI: the fanout call passes the config's qfn_method, and nothing in the plugin sets one
    gui_path = os.path.join(ROOT, 'kicad_routing_plugin', 'fanout_gui.py')
    with open(gui_path, encoding='utf-8') as fh:
        gui = ast.parse(fh.read())
    kw = [k for n in ast.walk(gui) if isinstance(n, ast.Call) for k in n.keywords if k.arg == 'method']
    ok("GUI: the fanout call's method is config.get('qfn_method')",
       len(kw) == 1 and ast.unparse(kw[0].value) == "config.get('qfn_method')",
       [ast.unparse(k.value) for k in kw])
    plug = os.path.join(ROOT, 'kicad_routing_plugin')
    hits = []
    for name in sorted(os.listdir(plug)):
        if name.endswith('.py'):
            with open(os.path.join(plug, name), encoding='utf-8') as fh:
                hits += [(name, i) for i, ln in enumerate(fh, 1) if 'qfn_method' in ln and 'config.get(' not in ln]
    ok('GUI: no control or saved setting carries a qfn_method, so a GUI run passes None', not hits, hits)

    # manifest_to_plan: no --method -> no qfn_method; an explicit one is carried
    sys.path.insert(0, os.path.join(ROOT, 'tests', 'stress'))
    import manifest_to_plan as m2p
    ok("manifest_to_plan: qfn_fanout's --method maps to qfn_method",
       m2p.TOOL_FLAG_PARAMS.get('qfn_fanout.py', {}).get('--method') == 'qfn_method')
    base = ['python3', 'py_router/qfn_fanout.py', 'a.kicad_pcb', '--output', 'b.kicad_pcb', '--component', 'U1']
    with contextlib.redirect_stdout(io.StringIO()):
        bare = m2p.parse_command(list(base))
        named = m2p.parse_command(base + ['--method', 'stubs'])
    ok('manifest_to_plan: a step with no --method carries no qfn_method',
       'qfn_method' not in (bare.get('params') or {}), bare)
    ok('manifest_to_plan: an explicit --method is carried', (named.get('params') or {}).get('qfn_method') == 'stubs',
       named)


def main():
    with tempfile.TemporaryDirectory() as td:
        two_layers(td)
    with tempfile.TemporaryDirectory() as td:
        inner_layers(td)
    the_rule()
    one_default()
    print(f'\n{len(FAILS)} failure(s)' + (': ' + '; '.join(FAILS) if FAILS else ''))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
