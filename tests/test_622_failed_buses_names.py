#!/usr/bin/env python3
"""The buses of a group that failed ALONE (route_bus._failed_buses), on a board whose nets carry a sheet path.

  python3 tests/test_622_failed_buses_names.py

The fab escalation routes again only the buses whose nets the group's board has open, the others' copper kept; the
whole group is laid again only where its result is not open nets of its buses alone. The group's grade names an open
net by its FULL name (open_on: '/SHEET/NET'), a bus's summary by the whole route's name (coherent_nets.net_keys: the
sheet path off where no other net's name ends so). On a fixture board whose nets carry a sheet path, with a group of
two buses and summaries of their own, this pins:

1. one bus's net open: that bus alone, by the grade's full name read against its summary's names;
2. a net of each bus open: both buses;
3. an open net neither bus has: the whole group's (None);
4. a violation, or a walled ball, beside the open net: the whole group's (None).
"""
import contextlib
import gzip
import io
import json
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)

import route_bus as rb  # noqa: E402
from coherent_nets import net_keys  # noqa: E402

FIX = os.path.join(ROOT, 'tests', 'fixtures', 'bus_boards', 'h616.kicad_pcb.gz')


def main():
    print('=' * 60)
    print('the buses of a group that failed alone, on a board whose nets carry a sheet path')
    td = tempfile.mkdtemp(prefix='failed_buses.')
    try:
        board = os.path.join(td, 'input.kicad_pcb')
        with gzip.open(FIX, 'rb') as fi, open(board, 'wb') as fo:
            shutil.copyfileobj(fi, fo)
        with contextlib.redirect_stdout(io.StringIO()):
            keys = net_keys(rb.parse_kicad_pcb_quiet(board))
        # (two buses of the fixture's nets with a sheet path: their full names, and the names their summaries give)
        full = sorted(n for n, k in keys.items() if n.startswith('/') and n != k)
        if len(full) < 4:
            raise SystemExit(f'BROKEN TEST: the fixture has {len(full)} net(s) with a sheet path, want 4: {full}')
        a_full, b_full = full[:2], full[2:4]
        grp = [('SRC', 'A'), ('SRC', 'B')]
        buses = []
        for dest, names in (('A', a_full), ('B', b_full)):
            p = os.path.join(td, f'{dest}.summary.json')
            json.dump({'routed': [keys[n] for n in names]}, open(p, 'w'))
            buses.append({'src': 'SRC', 'dest': dest, 'summary': p})

        def failed(open_, drc=0, walled=()):
            sj = {'board': board, 'buses': buses,
                  'grade': {'open': list(open_), 'drc': {'n': drc}, 'walled': {'walled': list(walled)}}}
            return rb._failed_buses(sj, grp)
        fails = []
        got = failed([a_full[0]])
        (print if got == [('SRC', 'A')] else lambda m: fails.append(m))(
            f'{"ok  " if got == [("SRC", "A")] else ""} 1. {a_full[0]} open (the summary names it {keys[a_full[0]]}): '
            f'{got}, want [SRC->A]')
        got = failed([a_full[1], b_full[0]])
        (print if got == grp else lambda m: fails.append(m))(
            f'{"ok  " if got == grp else ""} 2. a net of each bus open: {got}, want both')
        other = next(n for n in keys if n not in a_full + b_full and n)
        got = failed([a_full[0], other])
        (print if got is None else lambda m: fails.append(m))(
            f'{"ok  " if got is None else ""} 3. an open net no bus has ({other}) beside one of A\'s: {got}, want None')
        got_d, got_w = failed([a_full[0]], drc=1), failed([a_full[0]], walled=['X.1'])
        (print if got_d is None and got_w is None else lambda m: fails.append(m))(
            f'{"ok  " if got_d is None and got_w is None else ""} 4. a violation / a walled ball beside A\'s open net: '
            f'{got_d} / {got_w}, want None / None')
    finally:
        shutil.rmtree(td, ignore_errors=True)
    for f in fails:
        print('FAIL:', f)
    if fails:
        sys.exit(1)
    print('PASS: the buses whose nets are open, by the grade\'s full names read as the summaries name them; the whole '
          'group where the result is not open nets of its buses alone')


if __name__ == '__main__':
    main()
