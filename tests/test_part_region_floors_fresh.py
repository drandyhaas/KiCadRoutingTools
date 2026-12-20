#!/usr/bin/env python3
"""A fan-out's rule-region floors follow the part where it stands now, and the
rules file as it reads now (area_clearance.part_region_floors).

The fan-out engines floor their one clearance and one width at the rule regions
a part's pads stand in, and remember the answer per (board, part, layers,
sizes). The CLI asks once per process; the GUI keeps one PCBData across its
steps and moves a part in it in place (gui_utils.sync_footprint_positions_from_
board), so a part fanned out, moved, and fanned out again read the floors of
where it had stood -- and a rules file edited between two runs was not read at
all. The answer is now remembered per pose and per rules file as well.

The fixture is tests/fixtures/1843/room_tight: a rule area ROOM whose rule asks
clearance 0.3 mm, part P1's pads in it, part P2's outside it. At a run
clearance of 0.2 mm:

  1. P1 is floored at 0.3 mm and P2 is left at 0.2 mm (the fixture);
  2. P2 moved into ROOM in place, as the GUI's sync moves it: 0.3 mm;
  3. P2 moved back: 0.2 mm;
  4. the rules file rewritten to ask 0.45 mm: P1 at 0.45 mm.

    python3 tests/test_part_region_floors_fresh.py
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, TESTS)
from run_utils import evidence  # noqa: E402

FIX = os.path.join(TESTS, 'fixtures', '1843')
FAILS = []


def ok(cond, msg, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}" + ('' if cond else f'  -- {detail}'))
    if not cond:
        FAILS.append(msg)


def move(fp, dx):
    """`fp` moved by `dx` mm in place, its pads with it, as the GUI's sync does."""
    fp.x += dx
    for p in fp.pads:
        p.global_x += dx


def main():
    from kicad_parser import parse_kicad_pcb
    from area_clearance import part_region_floors
    td = tempfile.mkdtemp(prefix='tprf_')
    try:
        for ext in ('.kicad_pcb', '.kicad_pro', '.kicad_dru'):
            shutil.copy(os.path.join(FIX, 'room_tight' + ext), os.path.join(td, 'room' + ext))
        board = os.path.join(td, 'room.kicad_pcb')
        dru = os.path.join(td, 'room.kicad_dru')
        evidence(board, 'the room board')
        evidence(dru, 'its rules file')
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(board)
        p1, p2 = pcb.footprints['P1'], pcb.footprints['P2']

        def clr(fp):
            return part_region_floors(pcb, fp, ['F.Cu'], 0.2, 0.15)[0]

        a, b = clr(p1), clr(p2)
        ok(abs(a - 0.3) < 1e-9 and abs(b - 0.2) < 1e-9,
           '1. the fixture: P1 in ROOM is floored at 0.3 mm, P2 outside it left at 0.2 mm',
           f'P1 {a}, P2 {b}')
        move(p2, -10.0)
        got = clr(p2)
        ok(abs(got - 0.3) < 1e-9, '2. P2 moved into ROOM in place: floored at 0.3 mm', f'{got}')
        move(p2, 10.0)
        got = clr(p2)
        ok(abs(got - 0.2) < 1e-9, '3. P2 moved back out: 0.2 mm again', f'{got}')
        with open(dru, encoding='utf-8') as f:
            text = f.read()
        if '0.3mm' not in text:
            ok(False, 'the fixture: its rule asks 0.3mm', text)
        else:
            with open(dru, 'w', encoding='utf-8', newline='\n') as f:
                f.write(text.replace('0.3mm', '0.45mm'))
            st = os.stat(dru)
            os.utime(dru, ns=(st.st_atime_ns, st.st_mtime_ns + 1_000_000_000))
            got = clr(p1)
            ok(abs(got - 0.45) < 1e-9, '4. the rules file rewritten to 0.45 mm: P1 at 0.45 mm',
               f'{got}')
    finally:
        shutil.rmtree(td, ignore_errors=True)
    print(f"{'PASS' if not FAILS else 'FAIL'}: {4 - len(FAILS)}/4")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
