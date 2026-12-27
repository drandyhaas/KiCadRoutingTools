#!/usr/bin/env python3
"""The bus step's work folders: a group of buses is named by all of them, and a bus to a row of small parts by every one of those. Five
buses to 56 resistors made a name of 282 characters, which no file system takes: the step died of it and laid nothing. A bus is found in the
group's plan under the name its capture's file has, however long its own is; its folder and its summary are named so too, and one from chip to
chip by both its parts."""
import json
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'awx'), os.path.join(HERE, '..', 'py_router')]

import negotiated_buses as nb                                   # noqa: E402
import route_bus as rb                                          # noqa: E402
from group_ends import bus_key, bus_nets                        # noqa: E402
from lattice_capture import LONGEST, file_name                  # noqa: E402

FAILS = []


def expect(ok, what):
    print(('  ok   ' if ok else '  FAIL ') + what)
    FAILS.extend([] if ok else [what])


def main():
    for name in ('U4-U35', 'U3-J1_U7_R1+R2+R3', 'U1-TP4~2'):
        expect(file_name(name, '_.-+~') == name, f'{name}: a name that fits stays as it is')
    expect(file_name('R1+R2') == 'R1_R2', 'a character no file name may have becomes a _')
    row = lambda k: '+'.join(f'R{i}' for i in range(200 + k, 256 + k))                       # noqa: E731
    one, two = (file_name(f'U12-{row(k)}', '_.-+~') for k in (0, 1000))
    long = file_name('U12-' + row(0)[:-1] + '9', '_.-+~')
    expect(len(one) <= LONGEST and one.startswith('U12-R200+R201'), f'a long one is cut, its beginning kept ({len(one)} characters: {one})')
    expect(len({one, two, long}) == 3, 'two that begin alike stay two')
    with tempfile.TemporaryDirectory() as tmp:
        for ext in ('.kicad_pcb', '.rung2.kicad_pcb', '.pocket_ask.kicad_pcb', '.summary.json'):
            open(os.path.join(tmp, one + ext), 'w').close()
        expect(len(os.listdir(tmp)) == 4, 'and a file system takes it with what the stages add')
    with tempfile.TemporaryDirectory() as tmp:
        dests = ['U35', 'R1+R2', 'TP4~2', '+'.join(f'C{100 + i}' for i in range(32))]
        with open(os.path.join(tmp, 'group.json'), 'w') as f:
            json.dump({'buses': {file_name(d): {'plan': {'nets': [str(i)]}} for i, d in enumerate(dests)}}, f)
        expect([bus_nets(tmp, d) for d in dests] == [[str(i)] for i in range(4)] and len(bus_key(dests[3])) <= LONGEST < len(dests[3]),
               'a bus finds its plan by its destination, one to 32 small parts too')
    many = ('U1', '+'.join(f'C{100 + i}' for i in range(64)))
    expect([rb.bus_name(b, 'U1') for b in (('U1', 'U2'), ('U1', 'R1+R2'), ('U2', 'U3'))] == ['U2', 'R1+R2', 'U2-U3'], 'a bus off the source is called by its destination, one from chip to chip by both')
    with tempfile.TemporaryDirectory() as tmp:
        board = os.path.join(tmp, 'in.kicad_pcb')
        with open(board, 'w') as f:
            f.write('(kicad_pcb (version 20240108) (generator "t"))\n')
        for bus in (many, ('U2', 'U3')):
            name, argv, _env, _log = nb._bus_job(tmp, 'neg', bus, board, {}, None, True, {}, 'U1')
            for path in (argv[argv.index('--json-out') + 1], os.path.join(os.path.dirname(argv[5]), 'bus.kicad_pcb')):
                os.makedirs(os.path.dirname(path), exist_ok=True)
                open(path, 'w').close()
            got = nb._bus_out(tmp, 'neg', bus, 'U1')
            expect(got is not None and len(max(got[1].split(os.sep), key=len)) < 200 and bus_key(name) == file_name(name),
                   f'a bus to {len(bus[1].split("+"))} part(s), {name[:24]}: its folder made, what it wrote there found again')
    print(f'FAIL: {len(FAILS)}' if FAILS else 'PASS: work names')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
