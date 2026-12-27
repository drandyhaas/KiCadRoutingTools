#!/usr/bin/env python3
"""The chain's own process stays small: it reads the board, plans, and then waits for its steps, holding what it imported
through all of them. What only the steps need -- the router, scipy -- is not among that.

  python3 tests/test_the_chain_reads_light.py

A process of its own makes the plan (autoroute.analyze) of a board with a converter, and one asks which supplies of a board of
four layers are poured (poured_supplies); each is then asked what it holds:

1. neither the planes step (route_planes) nor the search (single_ended_routing), nor scipy, which comes with it;
2. and it did read what the pads' shapes are for: the converter's nets, the supply;
3. a pad's shape is one function, whoever asks for it.
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer', 'tests')]
from test_poured_supplies import B, _loads                              # noqa: E402
from test_switch_patches import buck                                    # noqa: E402

FAILS = []
ASK = '''import contextlib, io, json, sys
sys.path.insert(0, sys.argv[1])
with contextlib.redirect_stdout(io.StringIO()):
    if sys.argv[3] == 'plan':
        import autoroute
        plan = autoroute.analyze(sys.argv[2])
        read = [plan['switch_nodes'], plan['coil_outputs']]
    else:
        from kicad_parser import parse_kicad_pcb
        from poured_supplies import poured_supplies
        read = poured_supplies(parse_kicad_pcb(sys.argv[2]), 4, 0.1, 0.1)[0]
print(json.dumps([sorted({'route_planes', 'single_ended_routing', 'route', 'scipy'} & set(sys.modules)), read]))
'''


def ok(what, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + what + ('' if cond or not detail else f'  -- {detail}'))
    if not cond:
        FAILS.append(what)


def ask(text, what, td):
    path = os.path.join(td, what + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    r = subprocess.run([sys.executable, '-c', ASK, os.path.join(ROOT, 'py_router'), path, what], capture_output=True, text=True)
    return json.loads(r.stdout.splitlines()[-1]) if r.returncode == 0 else (['no answer: ' + r.stderr[-300:]], None)


def main():
    four = B(inner=2)
    _loads(four, 'RAIL', 20, 3, 3, fn='VDD')
    with tempfile.TemporaryDirectory(prefix='light_') as td:
        for what, text, read in (('plan', buck(), [['LX'], ['VOUT']]), ('supplies', four.text(), ['RAIL'])):
            heavy, got = ask(text, what, td)
            ok(f'1. the {what}: no router, no scipy', not heavy, str(heavy))
            ok(f'2. the {what}: read', got == read, str(got))
    import geometry_utils
    import route_planes
    ok('3. one function', all(getattr(route_planes, '_' + n) is getattr(geometry_utils, n)
                              for n in ('pad_copper_shape', 'grow_shape', 'shape_geom')))
    if FAILS:
        print(f'{len(FAILS)} FAILED')
        sys.exit(1)
    print('all checks passed')


if __name__ == '__main__':
    main()
