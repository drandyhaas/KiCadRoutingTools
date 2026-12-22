#!/usr/bin/env python3
"""route_bus --group-from (negotiated_buses.found_here): a group's ends found by an ends-only run are taken only on the
board they were found on.

  python3 tests/test_group_from_board.py

The ends-only run finds each group's ends on the field the groups before it left -- their ends, not their lanes --
so a group laid after another is given a board its found ends never saw; laying them would stand their field in for
the board the group before handed on, and that group's lanes would be lost. So:

1. group_ends_only records the board its ends were found on beside them (FOUND_ON);
2. a byte-for-byte copy of that board elsewhere is the same board: the ends hold there;
3. a board with one track more is another board: they do not;
4. route_grouped given such ends on the board they were found on lays them as found -- no capture, its field the
   found one;
5. on another board it finds its own (the capture made again), the reason said;
6. ends with no record of their board are found again too.
The group_ends model and the lay are stand-ins here (a field written, a call recorded): found_here reads nothing else.
"""
import os
import shutil
import subprocess
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from synth import RoutingBoard               # noqa: E402
import negotiated_buses as nb                # noqa: E402

LAYERS = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')


def board(path, track=False):
    """the same parts and copper every time; `track`: one track more"""
    b = RoutingBoard(w=40, h=30, layers=LAYERS)
    b.net('NA')
    for i, x in enumerate((5, 10, 15)):
        b.pad('R%d' % i, x, 8, 'NA')
    b.seg(5, 8, 10, 8, 'NA', w=0.2)
    if track:
        b.seg(10, 8, 15, 8, 'NA', w=0.2)
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(b.text())
    return path


def main():
    tmp = tempfile.mkdtemp(prefix='group_from_')
    bad = []
    a = board(os.path.join(tmp, 'a.kicad_pcb'))
    a2 = os.path.join(tmp, 'copy', 'a.kicad_pcb')
    os.makedirs(os.path.dirname(a2))
    shutil.copy2(a, a2)
    b = board(os.path.join(tmp, 'b.kicad_pcb'), track=True)
    buses = [('U1', 'X')]
    calls = dict(capture=[], lay=[])
    saved = dict(subprocess=nb.subprocess, _capture_all=nb._capture_all, route_on_field=nb.route_on_field,
                 _pour_joins=nb._pour_joins)

    def fake_run(argv, cwd=None, env=None, stdout=None, stderr=None):
        """group_ends.py: the group directory and its field (the board as it came)"""
        group = argv[6]
        os.makedirs(group, exist_ok=True)
        shutil.copy2(argv[7].split('=', 1)[1], os.path.join(group, 'shared_field.kicad_pcb'))
        return types.SimpleNamespace(returncode=0)

    def fake_capture(jobs, files, log, src=None):
        calls['capture'].append(src)
        return {n_: capture_ok[0] for n_ in files}

    def fake_lay(board_, field, out, *a_, **k_):
        calls['lay'].append((board_, field, open(field, encoding='utf-8').read()))
        return 0, []
    capture_ok = [True]
    nb.subprocess = types.SimpleNamespace(run=fake_run, STDOUT=subprocess.STDOUT)
    nb._capture_all, nb.route_on_field, nb._pour_joins = fake_capture, fake_lay, (lambda *a_: None)
    try:
        # 1. the ends found on A, their board recorded
        out = os.path.join(tmp, 'ends', 'U1-X.ends.kicad_pcb')
        os.makedirs(os.path.dirname(out))
        code, group, _w = nb.group_ends_only(a, out, buses, log=lambda *x: None)
        if code or not group or not os.path.isfile(os.path.join(group, nb.FOUND_ON)):
            bad.append(f'1. the ends-only run recorded no board beside its ends (exit {code}, {group})')
        # 2. a copy of A elsewhere is A
        here, why = nb.found_here(group, a2)
        if not here:
            bad.append(f'2. a byte-for-byte copy of the board the ends were found on was refused: {why}')
        # 3. one track more is another board
        here, why = nb.found_here(group, b)
        if here or 'another board' not in why:
            bad.append(f'3. a board with a track more took the ends found on another: {here} {why}')
        # 4. laid as found on the board they were found on
        capture_ok[0] = False
        calls['capture'].clear()
        calls['lay'].clear()
        said = []
        nb.GROUP_FROM.clear()
        nb.GROUP_FROM['U1'] = group
        code, _g = nb.route_grouped(a2, os.path.join(tmp, 'lay4', 'bus.kicad_pcb'), buses, rounds=1, log=said.append)
        if calls['capture'] or len(calls['lay']) != 1 or \
                calls['lay'][0][2] != open(os.path.join(group, 'shared_field.kicad_pcb'), encoding='utf-8').read():
            bad.append(f"4. ends found on this board were not laid as found: captures {calls['capture']}, "
                       f"lays {len(calls['lay'])}")
        if not any('as found on this board before' in s for s in said):
            bad.append(f'4. the lay did not say it took the ends as found: {said}')
        # 5. another board: found again, the reason said
        calls['capture'].clear()
        calls['lay'].clear()
        said = []
        nb.GROUP_FROM['U1'] = group
        code, _g = nb.route_grouped(b, os.path.join(tmp, 'lay5', 'bus.kicad_pcb'), buses, rounds=1, log=said.append)
        if calls['capture'] != ['U1'] or calls['lay']:
            bad.append(f"5. ends found on another board were laid: captures {calls['capture']}, lays {len(calls['lay'])}")
        if not any('found on another board' in s and 'found again here' in s for s in said):
            bad.append(f'5. the reason was not said: {said}')
        # 6. no record of the board: found again
        os.remove(os.path.join(group, nb.FOUND_ON))
        calls['capture'].clear()
        said = []
        nb.GROUP_FROM['U1'] = group
        nb.route_grouped(a2, os.path.join(tmp, 'lay6', 'bus.kicad_pcb'), buses, rounds=1, log=said.append)
        if calls['capture'] != ['U1'] or not any('no record of the board' in s for s in said):
            bad.append(f"6. ends with no record of their board were laid: captures {calls['capture']}, {said}")
    finally:
        for k_, v_ in saved.items():
            setattr(nb, k_, v_)
        nb.GROUP_FROM.clear()
        shutil.rmtree(tmp, ignore_errors=True)
    for b_ in bad:
        print('FAIL:', b_)
    print('test_group_from_board:', 'FAIL' if bad else 'PASS')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
