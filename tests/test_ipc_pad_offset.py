#!/usr/bin/env python3
"""The live (kipy) build puts an OFFSET pad's copper where the text parser
does: the padstack's copper offset folded into the position, rotated by the
pad's absolute angle, and a drilled pad's hole kept at the anchor.

A pad's copper may stand off its anchor (`(drill D (offset X Y))`, a
castellated module's paddles). The text parser and main's pcbnew builder
fold the offset into `global_x/global_y` (the COPPER centre) and record the
hole in `hole_x/hole_y` (#324/#325); the kipy builder read only the anchor,
so on a real KiCad 11 such a pad came back 0.235 mm off the text parse's
(the api-server lane on an in-repo board: 33 pad-position differences, 0
once folded), its copper modelled at the hole.

For a drilled rect pad with an offset, in a footprint at 0 / 90 / 210
degrees, `kicad_parser._build_pad_from_kipy` over a kipy Pad built from the
same numbers gives the text parse's global_x/global_y and hole_x/hole_y.

Needs kipy; exits 77 with SKIP: without it.
"""
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router')]
FAILS = []

LOCAL = (-16.51, 8.89)      # the pad's anchor in the footprint frame
OFFSET = (0.0, 0.235)       # its copper offset, pad frame
SIZE = (1.6, 2.07)
DRILL = 1.1
FP_AT = (148.5, 105.005)


def check(name, ok, detail=''):
    print(('  [ok] ' if ok else '  [FAIL] ') + name
          + ('' if ok or not detail else '  -- ' + str(detail)))
    if not ok:
        FAILS.append(name)


def board_text(fp_rot, pad_rot):
    return f"""(kicad_pcb
\t(version 20260206)
\t(generator "pcbnew")
\t(general (thickness 1.6))
\t(layers
\t\t(0 "F.Cu" signal)
\t\t(2 "B.Cu" signal)
\t\t(25 "Edge.Cuts" user)
\t)
\t(footprint "lib:paddle"
\t\t(layer "F.Cu")
\t\t(uuid "00000000-0000-0000-0000-00000000f001")
\t\t(at {FP_AT[0]} {FP_AT[1]} {fp_rot})
\t\t(property "Reference" "U1" (at 0 0 0) (layer "F.SilkS")
\t\t\t(uuid "00000000-0000-0000-0000-00000000f002"))
\t\t(pad "1" thru_hole rect
\t\t\t(at {LOCAL[0]} {LOCAL[1]} {pad_rot})
\t\t\t(size {SIZE[0]} {SIZE[1]})
\t\t\t(drill {DRILL}
\t\t\t\t(offset {OFFSET[0]} {OFFSET[1]})
\t\t\t)
\t\t\t(layers "*.Cu" "*.Mask")
\t\t\t(net "SIG")
\t\t\t(uuid "00000000-0000-0000-0000-00000000f003")
\t\t)
\t)
)
"""


def main():
    try:
        import kipy  # noqa: F401
        from kipy.board_types import Pad
        from kipy.geometry import Vector2
        from kipy.proto.board import board_types_pb2 as bt
    except ImportError:
        print("SKIP: kipy not importable -- run under a python with kicad-python")
        return 77
    import kicad_ipc_adapter as A
    import kicad_parser as KP

    def nm(mm):
        return int(round(mm * 1e6))

    d = tempfile.mkdtemp(prefix='krt_padoff_')
    for fp_rot in (0, 90, 210):
        pad_rot = fp_rot            # the file's pad angle is absolute
        path = os.path.join(d, f'b{fp_rot}.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(board_text(fp_rot, pad_rot))
        tp = KP.parse_kicad_pcb(path).footprints['U1'].pads[0]
        ax, ay = KP.local_to_global(FP_AT[0], FP_AT[1], fp_rot, LOCAL[0], LOCAL[1])
        p = Pad()
        p.number = '1'
        p.position = Vector2.from_xy(nm(ax), nm(ay))
        p.pad_type = bt.PT_PTH
        p.padstack.layers = [bt.BL_F_Cu, bt.BL_B_Cu]
        p.padstack.proto.angle.value_degrees = pad_rot
        cls = p.padstack.proto.copper_layers
        cl = cls[0] if len(cls) else cls.add()
        cl.layer = bt.BL_F_Cu
        cl.shape = bt.PSS_RECTANGLE
        cl.size.x_nm, cl.size.y_nm = nm(SIZE[0]), nm(SIZE[1])
        cl.offset.x_nm, cl.offset.y_nm = nm(OFFSET[0]), nm(OFFSET[1])
        p.padstack.proto.drill.diameter.x_nm = nm(DRILL)
        p.padstack.proto.drill.diameter.y_nm = nm(DRILL)
        lp = KP._build_pad_from_kipy(p, 'U1', FP_AT[0], FP_AT[1], fp_rot,
                                     A.layer_name_for, lambda n: (1, 'SIG'),
                                     ['F.Cu', 'B.Cu'])
        got = (round(lp.global_x, 6), round(lp.global_y, 6),
               None if lp.hole_x is None else (round(lp.hole_x, 6), round(lp.hole_y, 6)))
        want = (round(tp.global_x, 6), round(tp.global_y, 6),
                None if tp.hole_x is None else (round(tp.hole_x, 6), round(tp.hole_y, 6)))
        check(f'footprint at {fp_rot}: copper centre and hole as the text parse',
              got == want, f'live {got} text {want}')
        check(f'footprint at {fp_rot}: the copper stands {math.hypot(*OFFSET)} mm off the hole',
              lp.hole_x is not None and abs(math.hypot(lp.global_x - lp.hole_x,
                                                       lp.global_y - lp.hole_y)
                                            - math.hypot(*OFFSET)) < 1e-6)
    print()
    print('ALL OK' if not FAILS else f'{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
