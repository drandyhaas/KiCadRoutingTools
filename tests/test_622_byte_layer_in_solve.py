#!/usr/bin/env python3
"""The lanes of a memory's byte pay for leaving their byte's layer, in the lanes' own solve too (awx/whole_solve.py, awx/one_layer.py: stay).

  python3 tests/test_622_byte_layer_in_solve.py

The search for a group's ends brings a byte in on one layer (test_622_one_layer.py). An end with a via in its array stands on every layer, and which of them its lane runs on is the solve's to
choose: of eleven tracks that came in on one layer it left three there, the others wherever two that cross stood apart. So those lanes pay there as in the search for a track off its byte's layer.

On a generated bus of sixteen lanes on four layers, its ends recorded (tests/fixtures/crowded_ends), the plan's `stay` read from the file beside the board as the bus step writes it:

1. nothing said: the solve's own layers, whatever they are, and nothing about bytes in its words;
2. five lanes that ran on one layer are asked for on another: all five run on that one from end to end, and the bus takes no more vias for it;
3. all sixteen asked for on one layer, where most of them cross: those that stay cross nobody there, the others go elsewhere rather than dive, and the bus has its plan;
4. a price that is worth less than the vias that leaving saves: they leave;
5. where the search's ends gave a byte's lane another layer than its fellows', nothing is asked of it, nor of a byte that has no layer;
6. with a ground plane and a supply's on the two inner layers, nobody is put into one for a byte's sake: a lane that would have to go there so that a byte's lane stays, does not.
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

try:
    import ortools  # noqa: F401  (the lanes' solve is a CP-SAT solve)
except ImportError as exc:
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AWX = os.path.join(ROOT, 'awx')
sys.path[:0] = [AWX, os.path.join(ROOT, 'py_router')]

if os.environ.get('_STAY_CHILD'):
    # (a child a question: the bench from the environment, the solve imported under it)
    import contextlib
    import io
    os.chdir(AWX)
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        import whole_ctx
        import whole_solve
        ctx, _cs = whole_ctx.plan()
        J = whole_solve.solve(ctx, os.environ['DEST'])
    print(json.dumps({'layers': J and J['layers'], 'cross': J and [k.split('|') for k in J['cross']], 'changes': J and {n: len(c) for n, c in J['changes'].items()},
                      'said': [l.strip() for l in said.getvalue().splitlines() if 'whole_solve:' in l or 'pay for leaving' in l]}))
    sys.exit(0)

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def poured(text):
    """the board with a pour of ground on one inner layer and one of a supply on the other"""
    end = text.rstrip().rindex(')')
    return text[:end] + ''.join(f'\t(zone (net "{net}") (layer "{L}") (uuid "{L}") (hatch edge 0.5) (connect_pads (clearance 0.1)) (min_thickness 0.1) (fill yes)\n'
                                '\t\t(polygon (pts (xy -20 -20) (xy 60 -20) (xy 60 60) (xy -20 60))))\n' for net, L in (('GND', 'In1.Cu'), ('+3V3', 'In2.Cu'))) + text[end:]


def solved(stay, some=None, planes=False):
    """the solve's answer where the plan beside the board says `stay` {lane: [layer, vias]}, for all its lanes or `some`; with PLANES the inner layers are poured"""
    with tempfile.TemporaryDirectory(prefix='byte_layer_') as td:
        fix = os.path.join(ROOT, 'tests', 'fixtures', 'crowded_ends')
        for f in os.listdir(fix):
            shutil.copyfile(os.path.join(fix, f), os.path.join(td, f))
        if planes:
            with open(os.path.join(td, 'bench.kicad_pcb'), encoding='utf-8') as f:
                text = poured(f.read())
            with open(os.path.join(td, 'bench.kicad_pcb'), 'w', encoding='utf-8') as f:
                f.write(text)
        with open(os.path.join(td, 'bench.plan.json'), encoding='utf-8') as f:
            plan = json.load(f)
        if stay:
            plan['stay'] = stay
        with open(os.path.join(td, 'bench.plan.json'), 'w', encoding='utf-8') as f:
            json.dump(plan, f)
        nets = some or [l.strip() for l in open(os.path.join(td, 'bench.nets')) if l.strip()]
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.abspath(__file__)], capture_output=True, text=True, timeout=1800,
                           env=dict(os.environ, _STAY_CHILD='1', BENCH=os.path.join(td, 'bench.kicad_pcb'), NETS=','.join(nets), DEST='SD1', ROUTE_LAYERS='F.Cu,B.Cu,In1.Cu,In2.Cu', OMP_NUM_THREADS='1'))
        if r.returncode or not r.stdout.strip():
            raise SystemExit(f'BROKEN TEST: the solve died:\n{r.stderr[-2000:]}')
        return json.loads(r.stdout.strip().splitlines()[-1])


def runs(J, L):
    """the lanes that run on layer L alone"""
    return sorted(n for n, its in J['layers'].items() if its == [L])


def vias(J):
    """what the solve says of its vias: laid, less those dropped"""
    import re
    m = re.search(r'vias (\d+)(?: \(and (\d+) via end)?', next(l for l in J['said'] if 'whole_solve:' in l))
    return int(m.group(1)) - int(m.group(2) or 0)


def main():
    J0 = solved(None)
    check('1. nothing said: a plan, and no word of bytes', J0['layers'] and not any('pay for leaving' in l for l in J0['said']), J0['said'])
    inner = max(('In1.Cu', 'In2.Cu'), key=lambda L: len(runs(J0, L)))
    five, other = runs(J0, inner), {'In1.Cu': 'In2.Cu', 'In2.Cu': 'In1.Cu'}[inner]
    J1 = solved({n: [other, 3.4] for n in five})
    check(f'2. the {len(five)} lanes of one layer asked for on another: all there from end to end', len(five) > 2 and set(five) <= set(runs(J1, other)), (five, J1['layers']))
    check('2. ...for no via more, and said', vias(J1) <= vias(J0) and any(f'{len(five)} lanes' in l and f'{len(five)} on {other}' in l for l in J1['said']), (vias(J0), vias(J1), J1['said']))
    J2 = solved({n: [inner, 3.4] for n in J0['layers']})
    on = runs(J2, inner)
    check('3. all asked for on one layer: those that stay cross nobody there', len(on) >= len(five) and not [c for c in J2['cross'] if set(c) <= set(on)], (on, J2['cross']))
    check('3. ...and nobody dives for it', not any(J2['changes'].values()), J2['changes'])
    # (the five by themselves have the pads' own layer free, where a lane needs neither of its vias)
    cheap, dear = (solved({n: [inner, price] for n in five}, five) for price in (0.5, 3.4))
    check('4. with nobody else there they save two vias each on the pads\' own layer, and go where staying is worth half a via', bool(cheap['layers']) and len(runs(cheap, 'F.Cu')) > 2, cheap['layers'])
    check('4. ...and stay where it is worth 3.4', runs(dear, inner) == five, dear['layers'])
    import one_layer
    lay = {'a': 'I', 'b': 'I', 'c': 'I', 'd': 'F', 'e': 'I', 'x': 'I'}
    plan = {'nets': list('abcdex'), 'tooth_layer': lay, 'dest_layer': {**lay, 'e': 'F'}}
    got = one_layer.stay(plan, {k: 'N' + k for k in 'abcdex'}, [{'nets': ['Na', 'Nb', 'Nc', 'Nd', 'Ne', 'Nz'], 'layer': 'I', 'price': 3.4, 'cost': {'F': 1.0, 'I': 2.0}},
                                                                    {'nets': ['Nx'], 'layer': None, 'price': 3.4, 'cost': {}}])
    check('5. asked of the three that came in on their byte\'s layer at both parts, of no other, and nothing of a byte without a layer', got == {k: ['I', 3.4] for k in 'abc'}, got)
    # (SYN00 crosses SYN01, the byte's, and two that stand on the pads' layer)
    four, inside = ['SYN00', 'SYN01', 'SYN13', 'SYN15'], lambda J: sorted(n for n, its in J['layers'].items() if {'In1.Cu', 'In2.Cu'} & set(its))
    alone, asked = solved(None, four, True), solved({'SYN01': ['B.Cu', 3.4]}, four, True)
    check('6. planes inside, nothing said: nobody runs in one', bool(alone['layers']) and not inside(alone), alone['layers'])
    check('6. ...and nobody is put into one for a byte\'s sake', bool(asked['layers']) and any('pay for leaving' in l for l in asked['said']) and not inside(asked), (asked['layers'], asked['said']))
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
