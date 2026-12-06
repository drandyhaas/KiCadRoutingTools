#!/usr/bin/env python3
"""detect_package_type does not call a pin field a ball array.

Three kinds of part used to read as BGA, and each was walled behind a BGA
exclusion zone (no track between its pins) and priced as a ball field:

1. A 2-D grid of PLATED THROUGH-HOLE pins -- a 3-row board connector, a
   module's pin field, a Feather double header -- or an exposed pad whose
   thermal-via field forms the grid. Every pin is reachable on every layer.
2. An ICSP header: 'ICSP' (in-circuit serial programming) contains 'CSP'.
3. An LFCSP: a lead-frame chip-scale package is a QFN (perimeter pads and an
   exposed pad), and the 'CSP' in its name made it a BGA.

Ball arrays stay BGA: an SMD ball grid by geometry, and the name forms
(BGA, WLCSP, CSP, LGA).

    python3 tests/test_package_type_pin_grids.py
"""
import os
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import detect_package_type  # noqa: E402

FAILS = []


def check(name, got, want):
    ok = got == want
    print(("  ok   " if ok else "  FAIL ") + f"{name}: {got}" + ("" if ok else f" (want {want})"))
    if not ok:
        FAILS.append(name)


def pad(x, y, w, h, drill=0.0, shape='circle', layers=None):
    return SimpleNamespace(local_x=x, local_y=y, global_x=x, global_y=y, size_x=w, size_y=h,
                           drill=drill, shape=shape,
                           pad_type='thru_hole' if drill else 'smd', net_id=1,
                           layers=layers or (['*.Cu', '*.Mask'] if drill else ['F.Cu', 'F.Mask']))


def fp(name, pads):
    return SimpleNamespace(footprint_name=name, pads=pads, rotation=0.0)


def grid(nx, ny, pitch, size, drill=0.0, shape='circle'):
    return [pad(i * pitch, j * pitch, size, size, drill, shape)
            for i in range(nx) for j in range(ny)]


def main():
    # 1. through-hole pin grids
    check("3x8 through-hole connector", detect_package_type(
        fp('lib:Conn_24pin_3row', grid(8, 3, 3.4, 2.7, drill=1.9, shape='oval')
           + [pad(-4, 1, 2.8, 5.8, drill=5.5, shape='oval')])), 'OTHER')
    check("4x6 through-hole module pin field", detect_package_type(
        fp('lib:Module_PinField', grid(6, 4, 2.54, 1.7, drill=1.0))), 'OTHER')
    therm = ([pad(-3.0 + i * 1.2, -4.0, 0.8, 1.2, shape='rect') for i in range(4)]
             + grid(7, 6, 0.9, 0.45, drill=0.3))
    check("power package with a thermal-via grid", detect_package_type(
        fp('lib:PG-HSOF-8_ThermalVias', therm)), 'OTHER')
    # 2. ICSP headers
    check("ICSP 2x3 header", detect_package_type(
        fp('keyboard_parts:AVR_ICSP_3x2', grid(3, 2, 2.54, 1.7, drill=1.0))), 'OTHER')
    check("ICSP pogo strip", detect_package_type(
        fp('lib:ICSP PIC Pogo (5w)', [pad(i * 2.54, 0, 1.7, 1.7, drill=1.0) for i in range(5)])),
        'OTHER')
    # 3. LFCSP
    check("LFCSP-24 with exposed pad", detect_package_type(
        fp('Package_CSP:LFCSP-24-1EP_4x4mm_P0.5mm_EP2.3x2.3mm',
           [pad(-2.0, -1.25 + i * 0.5, 0.8, 0.25, shape='rect') for i in range(6)]
           + [pad(0, 0, 2.3, 2.3, shape='rect')])), 'QFN')
    # ball arrays stay BGA
    check("SMD ball grid by geometry", detect_package_type(
        fp('lib:SomeArray', grid(10, 10, 0.8, 0.4))), 'BGA')
    for name in ('Package_BGA:BGA-256_17x17mm', 'Package_CSP:WLCSP-36_2.5x2.5mm',
                 'Package_CSP:CSP-8_1x2mm', 'Package_LGA:LGA-12_2x2mm'):
        check(f"name {name.split(':')[1]}", detect_package_type(fp(name, grid(3, 3, 0.5, 0.25))),
              'BGA')
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: pin fields are not ball arrays")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
