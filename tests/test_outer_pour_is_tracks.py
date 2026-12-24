#!/usr/bin/env python3
"""A net poured only on the outer layers is a net of tracks to the route step (kicad_parser.plane_net_ids; route.py;
plan_together, net_rescue.plan_gives_way).

  python3 tests/test_outer_pour_is_tracks.py

A net with a pour was a PLANE to the route step wherever its pour lay: never planned, no route of the plan gave way to
it, no later pass took its copper up. That holds for a pour a via joins from wherever a pad stands. A small supply
poured round its own parts on an outer layer has pads its pour does not reach, or that a track seals off from it, and
its tracks stand in the way as any net's do. Measured: a regulator's supply pin shut in by the track that joined the
two pins either side of it, a net poured on the pads' own layer alone and so no net of the plan; and an enable pin's
net boxed in by the one via of a small supply no later pass might take up.

The boards are test_plan_taps_cut's: four copper layers, 20 x 20 mm.

1. plane_net_ids: the nets poured on an inner layer; on a board that pours none, every poured net.
2. The plan routes a net poured on the front alone, its two pads outside its pour, and not the net with the inner pour.
3. route.py --rip-existing-nets: the front-poured net's track is eligible for rip-up, the plane's is not.
4. A pin of it between two pads of S at the board's edge, which the shortest way of S shuts in, is joined, and every net
   is whole on the board written.
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import tool                                               # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def lib():
    """test_plan_taps_cut's board writer, its boards and its plan (its own checks run only when it is started)"""
    path = os.path.join(ROOT, 'tests', 'test_plan_taps_cut.py')
    src = open(path, encoding='utf-8').read()
    out = {'__name__': 'lib', '__file__': path}
    exec(compile(src[:src.index('\n#: check 6: each board')], path, 'exec'), out)
    return out


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def route(b_in, out, *argv, plan=True):
    env = {k: v for k, v in os.environ.items() if not k.startswith('KICAD_PLAN')}
    if plan:
        env.update(KICAD_PLAN_TOGETHER='1', KICAD_PLAN_TAPS='1', KICAD_PLAN_TAPS_CUT='3')
    r = subprocess.run([sys.executable, tool('route.py'), b_in, out, '--clearance', '0.15', '--track-width', '0.15',
                        '--via-size', '0.5', '--via-drill', '0.3', '--grid-step', '0.1', '--layers', 'F.Cu', 'In1.Cu',
                        'In2.Cu', 'B.Cu', *argv], env=env, capture_output=True, text=True, encoding='utf-8', errors='replace')
    return r.stdout + r.stderr


def open_nets(board):
    from check_connected import run_connectivity_check
    return sorted({i['net_name'] for i in quiet(run_connectivity_check, board, quiet=True)})


def main():
    from kicad_parser import parse_kicad_pcb, plane_net_ids
    L = lib()
    full = L['FULL']
    corner = [(1.0, 1.0), (4.0, 1.0), (4.0, 4.0), (1.0, 4.0)]
    # V: two pads far apart, a patch of front pour round the first; R: a plane inside
    pads = [('V1', 2.5, 2.5, 'V', 'F.Cu', 0.4, 0.4), ('V2', 16.0, 2.5, 'V', 'F.Cu', 0.4, 0.4),
            ('R1', 2.5, 10.0, 'R', 'F.Cu', 0.4, 0.4), ('R2', 16.0, 10.0, 'R', 'F.Cu', 0.4, 0.4),
            ('S1', 3.0, 16.0, 'S', 'F.Cu', 0.4, 0.4), ('S2', 6.0, 16.0, 'S', 'F.Cu', 0.4, 0.4)]
    with tempfile.TemporaryDirectory(prefix='outer_pour_') as td:
        b = os.path.join(td, 'a.kicad_pcb')

        def planes(zones):
            L['write_board'](b, pads, zones)
            pcb = quiet(parse_kicad_pcb, b)
            return {pcb.nets[n].name for n in plane_net_ids(pcb)}
        both, outer = planes([('V', 'F.Cu', corner), ('R', 'In1.Cu', full)]), planes([('V', 'F.Cu', corner)])
        check('1. the nets poured inside have a plane; on a board that pours nothing inside, every poured net',
              both == {'R'} and outer == {'V'} and planes([]) == set(), f'{both}, {outer}')

        L['write_board'](b, pads, [('V', 'F.Cu', corner), ('R', 'In1.Cu', full)])
        _taps, routes, said = L['plan'](b, ['V', 'R', 'S'])
        check('2. the plan routes the net poured on the front alone, and not the one with a plane',
              sorted(routes) == ['S', 'V'], f'{sorted(routes)}; {said[:1]}')

        L['write_board'](b, pads, [('V', 'F.Cu', corner), ('R', 'In1.Cu', full)],
                         tracks=[('V', 'F.Cu', 2.5, 2.5, 16.0, 2.5, 0.15), ('R', 'F.Cu', 2.5, 10.0, 3.5, 10.0, 0.15)])
        log = route(b, os.path.join(td, 'a_out.kicad_pcb'), '--nets', 'S', '--rip-existing-nets', '*', plan=False)
        said = [ln.strip() for ln in log.splitlines() if 'eligible for rip-up' in ln]
        check('3. its track is eligible for rip-up, the plane\'s is not',
              len(said) == 1 and said[0].endswith('rip-up: V'), ' | '.join(said) or log[-400:])

        # V2 stands between two pads of S at the board's edge, too close to them for a via of its own: S's shortest way
        # shuts it in, and only a plan of both leaves it one
        shut = [('V1', 2.5, 2.5, 'V', 'F.Cu', 0.4, 0.4), ('S1', 9.5, 0.6, 'S', 'F.Cu', 0.3, 0.6), ('V2', 10.0, 0.6, 'V', 'F.Cu', 0.3, 0.6),
                ('S2', 10.5, 0.6, 'S', 'F.Cu', 0.3, 0.6), ('T1', 3.0, 16.0, 'T', 'F.Cu', 0.4, 0.4), ('T2', 6.0, 16.0, 'T', 'F.Cu', 0.4, 0.4),
                ('R1', 2.5, 10.0, 'R', 'F.Cu', 0.4, 0.4)]
        L['write_board'](b, shut, [('V', 'F.Cu', corner), ('R', 'In1.Cu', full)])
        out = os.path.join(td, 'b_out.kicad_pcb')
        log = route(b, out, '--nets', 'V', 'S', 'T')
        check('4. a pin of it that the shortest way of its neighbours shuts in is joined', os.path.isfile(out) and not {'V', 'S', 'T'} & set(open_nets(out)),
              (f'open {open_nets(out)}' if os.path.isfile(out) else log[-600:]))
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
