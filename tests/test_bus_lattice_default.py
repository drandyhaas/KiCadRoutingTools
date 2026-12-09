#!/usr/bin/env python3
"""The bus step finds its ends on the ball lattice by default (awx_settings.group_ends_lattice).

  python3 tests/test_bus_lattice_default.py

The lattice (lattice_group.solve) is the configuration every validation of the bus step on the test boards ran; the
older ends model (the menus) finds no option for two of the in-repo bus fixture's balls and routes nothing there.

1. with GROUP_ENDS_LATTICE unset (or empty) the step uses the lattice; with 0, off, false or no (any case, spaces
   round it) the menus; with 1, on, true, yes the lattice;
2. a value given for the call (awx_settings.given) answers as the environment does;
3. one definition: no module under awx/ reads GROUP_ENDS_LATTICE but awx_settings -- group_ends, negotiated_buses and
   route_bus ask group_ends_lattice().
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
import awx_settings                                           # noqa: E402

fails = []


def check(ok, what):
    print(('PASS: ' if ok else 'FAIL: ') + what)
    if not ok:
        fails.append(what)


def main():
    saved = os.environ.pop('GROUP_ENDS_LATTICE', None)
    try:
        check(awx_settings.group_ends_lattice() is True, '1: unset -- the lattice')
        for v, want in (('', True), ('0', False), ('1', True), ('off', False), ('FALSE', False), (' no ', False),
                        ('on', True), ('true', True), ('yes', True)):
            os.environ['GROUP_ENDS_LATTICE'] = v
            check(awx_settings.group_ends_lattice() is want, f'1: GROUP_ENDS_LATTICE={v!r} -- '
                  + ('the lattice' if want else 'the menus'))
        os.environ.pop('GROUP_ENDS_LATTICE', None)
        with awx_settings.given({'GROUP_ENDS_LATTICE': '0'}):
            check(awx_settings.group_ends_lattice() is False, '2: given 0 for the call -- the menus')
        with awx_settings.given({}):
            check(awx_settings.group_ends_lattice() is True, '2: given nothing for the call -- the lattice')
    finally:
        os.environ.pop('GROUP_ENDS_LATTICE', None)
        if saved is not None:
            os.environ['GROUP_ENDS_LATTICE'] = saved
    readers, askers = [], []
    for name in sorted(os.listdir(os.path.join(ROOT, 'awx'))):
        if not name.endswith('.py') or name == 'awx_settings.py':
            continue
        with open(os.path.join(ROOT, 'awx', name), encoding='utf-8') as f:
            text = f.read()
        if re.search(r"""get\(\s*['"]GROUP_ENDS_LATTICE['"]""", text):
            readers.append(name)
        if 'group_ends_lattice()' in text:
            askers.append(name)
    check(not readers, f'3: no module reads GROUP_ENDS_LATTICE itself ({readers})')
    check({'group_ends.py', 'negotiated_buses.py', 'route_bus.py'} <= set(askers),
          f'3: the three readers ask group_ends_lattice() ({askers})')
    print('bus lattice default: ' + ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
