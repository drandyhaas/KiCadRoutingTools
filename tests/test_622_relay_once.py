#!/usr/bin/env python3
"""One plan's relayed bench is made once (awx/whole_route.py: relay_ends, RELAID).

  python3 tests/test_622_relay_once.py

A bus relays its own plan for the others to couple with, the coupled plan and its round's: two of them are nearly always one plan's.

1. asked again under another name: the same files to the byte and the same words, no run moved and no ball asked again; under its own name too;
2. another board, project, plan sidecar, layer, frame's cut, rule, or another ball taken as walled: made anew;
3. a relay that walls a ball in is made anew each time, and names what it banned each time;
4. a bench that was written to since is made anew.
"""
import dataclasses
import json
import os
import shutil
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
os.environ.pop('AWX_RULES', None)
import relayer  # noqa: E402
import route_bus  # noqa: E402
import rules  # noqa: E402
import whole_route as wr  # noqa: E402
from test_circuit_record import board, pad, part  # noqa: E402

BAD, N, ran, walls = [], [0], [], {}


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def relay(bench, out, moves, log=print, stays=()):
    """the relayer's: the board and what stands beside it, new copper with an id of its own"""
    ran.append('relayer')
    for e in wr.bench_files(bench):
        shutil.copyfile(bench[:-len('.kicad_pcb')] + e, out[:-len('.kicad_pcb')] + e)
    with open(out) as f:
        text = f.read()
    with open(out, 'w') as f:
        f.write(text.rstrip()[:-1] + f'\t(segment (start 1 1) (end 2 1) (width 0.2) (layer "B.Cu") (net "A") (uuid "{uuid.uuid4()}"))\n)\n')
    log(f'relayer: {len(moves)} via end(s) moved')
    return [m[0] for m in moves], []


def made(before, *_a, **_k):
    ran.append('walls')
    return dict(walls)


relayer.relayer, route_bus.walls_made = relay, made
with tempfile.TemporaryDirectory() as td:
    pins = [pad(k, 0, k, 'A' if k == 1 else f'N{k}', (0.5, 0.5)) for k in range(1, 18)]
    bench = board(td, 'bench', [part('U1', 5, 5, pins), part('U2', 20, 5, pins)])
    stem, J = bench[:-len('.kicad_pcb')], {'layers': {'A': ['B.Cu', 'F.Cu']}, 'launch': ['A']}
    with open(stem + '.kicad_pro', 'w') as f:
        f.write('{}')

    def plan(**more):
        with open(stem + '.plan.json', 'w') as f:
            json.dump({'ends': {'A': [[5, 6], [20, 6], 'U2']}, 'tooth_layer': {'A': 'F.Cu'}, 'dest_layer': {'A': 'F.Cu'}, **more}, f)
    plan()

    def ask(name='fo_layers', J=J, **env):
        """(what ran, the files made, the words, the settings after)"""
        ran.clear()
        said = []
        got = wr.relay_ends(td, bench, J, said.append, name=name, env=env)
        return list(ran), wr.bench_files(got), said, env
    anew = ['relayer', 'walls']
    # 1.
    first, again = ask('joint_solo_layers'), ask()
    check('1. made once', first[0] == anew and first[2] and again == ([], *first[1:]), (first, again))
    check('1. ...under its own name too, its files all there', ask() == again and set(first[1]) == {'.kicad_pcb', '.kicad_pro', '.plan.json'}, first[1])
    # 2.
    with open(stem + '.kicad_pro', 'w') as f:
        f.write('{"net_settings": {}}')
    check('2. another project', ask()[0] == anew and ask()[0] == [])
    plan(chi=1)
    check('2. another plan sidecar', ask()[0] == anew and ask()[0] == [])
    with open(bench, 'a') as f:
        f.write('\n')
    check('2. another board', ask()[0] == anew and ask()[0] == [])
    check('2. another layer', ask(J={**J, 'layers': {'A': ['B.Cu', 'B.Cu']}})[0] == anew)
    cut = ask(J={**J, 'dcut': 1.5})
    check('2. another cut of the frame, and it stands in the sidecar', cut[0] == anew and json.load(open(os.path.join(td, 'fo_layers.plan.json')))['frame_cut']['s'] == 1.5, cut)
    check('2. ...its files written over by another plan\'s: made anew, no cut in them', ask()[0] == anew and 'frame_cut' not in json.load(open(os.path.join(td, 'fo_layers.plan.json'))))
    check('2. a ball taken as walled', ask(WALLS_STAND='U1.3')[0] == anew)
    was = rules.active()
    rules.ACTIVE = dataclasses.replace(was, track=was.track * 2)
    check('2. another track', ask()[0] == anew)
    rules.ACTIVE = was
    # 3.
    plan(chi=1, walled=True)
    walls['U1.1'] = ['A']
    one, two = ask(), ask('bench2')
    check('3. a ball walled in: asked each time, its layer banned each time', one[0] == two[0] == anew and one[3] == two[3] and set(one[3]) == {'WALLS_LAST', 'VBAN_WALLS'}
          and one[2] == two[2] and len(one[2]) == 2, (one, two))
    walls.clear()
    # 4.
    plan(chi=1, more=1)
    ask()
    with open(os.path.join(td, 'fo_layers.kicad_pcb'), 'a') as f:
        f.write('\n')
    check('4. written to since: made anew', ask('bench3')[0] == anew and ask('bench4')[0] == [])
print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
