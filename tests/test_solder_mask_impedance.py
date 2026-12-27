"""Solder mask in the microstrip impedance models, against a 2-D field solve.

KiCad's stackup gives each outer layer a solder mask (10 um, er 3.3 by
default). The mask coats the trace's top and side walls and the bare
dielectric beside it, filling air the fringing field ran through, so it LOWERS
an outer layer's impedance: 2-5% for KiCad's default mask on 0.1 mm prepreg,
up to 8% on a pair with 25 um of mask. The models read no mask, so every
masked outer-layer width came out too wide.

Reference values: the finite-volume Laplace solve behind
test_coupled_microstrip_field_reference.py, with a conformal mask (thickness
c, permittivity em) over the trace, its side walls and the bare dielectric;
Richardson-extrapolated from two cell sizes. Each row is (geometry, bare Z,
masked Z), both from the same grid.

Invariants:
1. Single-ended: the mask's Z ratio within 0.5% of the field solve's, and
   the masked Z0 within 1%.
2. Pair (Zdiff): the mask's Z ratio within 0.75%, the masked Zdiff within
   3.5% (the bare coupled model's own tolerance).
3. mask_t == 0 is bit-identical to the bare call on both models.
4. The masked width solver round-trips its target, and is narrower than bare.
5. The parser reads F.Mask/B.Mask thickness and epsilon_r (KiCad's 3.3 when
   none is declared), leaves them out of the stackup, and the layer params
   carry them to outer layers only; nominal_stackup's mask entries are read
   too.

    python3 tests/test_solder_mask_impedance.py
"""
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import impedance as I  # noqa: E402
import kicad_parser as K  # noqa: E402

failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


# (w, h, t, er, mask_t, mask_er) -> field-solved bare Z0, masked Z0 (ohms)
SINGLE = [
    ((0.18, 0.0994, 0.035, 4.1, 0.010, 3.3), 49.23, 47.90),
    ((0.18, 0.0994, 0.035, 4.1, 0.025, 3.8), 49.23, 46.46),
    ((0.35, 0.20, 0.035, 4.3, 0.010, 3.3), 50.66, 49.84),
    ((0.15, 0.20, 0.018, 4.3, 0.020, 3.5), 77.68, 74.27),
    ((0.60, 0.36, 0.035, 4.4, 0.015, 3.6), 52.44, 51.63),
    ((2.90, 1.51, 0.035, 4.5, 0.010, 3.3), 48.87, 48.73),
    ((0.50, 1.51, 0.035, 4.5, 0.025, 3.8), 106.11, 104.10),
    ((0.30, 0.10, 0.070, 3.6, 0.020, 3.3), 37.51, 36.25),
]
# (w, s, h, t, er, mask_t, mask_er) -> field-solved bare Zdiff, masked Zdiff
PAIR = [
    ((0.15, 0.15, 0.0994, 0.035, 4.1, 0.010, 3.3), 94.66, 91.09),
    ((0.15, 0.15, 0.0994, 0.035, 4.1, 0.025, 3.8), 94.66, 86.83),
    ((0.20, 0.20, 0.20, 0.035, 4.3, 0.010, 3.3), 109.77, 106.43),
    ((0.30, 0.50, 0.20, 0.035, 4.3, 0.020, 3.5), 103.87, 100.38),
    ((1.133, 0.325, 1.51, 0.035, 4.5, 0.010, 3.3), 92.94, 91.80),
    ((0.12, 0.10, 0.10, 0.018, 3.8, 0.015, 3.3), 106.61, 99.44),
    ((0.25, 0.15, 0.12, 0.050, 4.2, 0.012, 4.0), 76.30, 73.22),
]

STACKUP = """(kicad_pcb (version 20240108) (generator "pcbnew")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (38 "B.Mask" user) (39 "F.Mask" user))
  (setup
    (stackup
      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.02) (epsilon_r 3.8))
      (layer "F.Cu" (type "copper") (thickness 0.035))
      (layer "dielectric 1" (type "core") (thickness 0.2) (material "FR4") (epsilon_r 4.3) (loss_tangent 0.02))
      (layer "B.Cu" (type "copper") (thickness 0.035))
      (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))
    )
  )
)
"""


def main():
    print('1. single-ended against the field solve')
    for (w, h, t, er, c, em), zb, zm in SINGLE:
        k0, k1 = I.microstrip_z0(w, h, t, er), I.microstrip_z0(w, h, t, er, c, em)
        ratio_err = (k1 / k0) / (zm / zb) - 1
        abs_err = k1 / zm - 1
        check(f'w {w} h {h} t {t} mask {c}/{em}: {k1:.2f} vs {zm:.2f} ohm '
              f'(mask {100 * (zm / zb - 1):+.1f}%)',
              abs(ratio_err) < 0.005 and abs(abs_err) < 0.01,
              f'ratio {100 * ratio_err:+.2f}%, abs {100 * abs_err:+.2f}%')

    print('2. pairs against the field solve')
    for (w, s, h, t, er, c, em), zb, zm in PAIR:
        k0 = I.differential_microstrip_z0(w, s, h, t, er)[0]
        k1 = I.differential_microstrip_z0(w, s, h, t, er, c, em)[0]
        ratio_err = (k1 / k0) / (zm / zb) - 1
        abs_err = k1 / zm - 1
        check(f'w {w} s {s} h {h} mask {c}/{em}: {k1:.2f} vs {zm:.2f} ohm '
              f'(mask {100 * (zm / zb - 1):+.1f}%)',
              abs(ratio_err) < 0.0075 and abs(abs_err) < 0.035,
              f'ratio {100 * ratio_err:+.2f}%, abs {100 * abs_err:+.2f}%')

    print('3. no mask is the bare model, bit for bit')
    same = all(I.microstrip_z0(w, h, t, er) == I.microstrip_z0(w, h, t, er, 0.0, 3.3)
               for (w, h, t, er, _c, _e), _a, _b in SINGLE)
    check('microstrip_z0(mask_t=0) == microstrip_z0()', same)
    same = all(I.differential_microstrip_z0(w, s, h, t, er)
               == I.differential_microstrip_z0(w, s, h, t, er, 0.0, 3.3)
               for (w, s, h, t, er, _c, _e), _a, _b in PAIR)
    check('differential_microstrip_z0(mask_t=0) == differential_microstrip_z0()', same)

    print('4. width solvers')
    wb = I.microstrip_width_for_z0(50.0, 0.1, 0.035, 4.3)
    wm = I.microstrip_width_for_z0(50.0, 0.1, 0.035, 4.3, mask_t=0.01, mask_er=3.3)
    zr = I.microstrip_z0(wm, 0.1, 0.035, 4.3, 0.01, 3.3)
    check(f'50 ohm masked width {wm:.4f} round-trips ({zr:.2f})', abs(zr - 50.0) < 0.1)
    check(f'...and is narrower than bare {wb:.4f}', wm < wb)
    wb = I.differential_microstrip_width_for_z0(100.0, 0.15, 0.1, 0.035, 4.1)
    wm = I.differential_microstrip_width_for_z0(100.0, 0.15, 0.1, 0.035, 4.1,
                                                mask_t=0.01, mask_er=3.3)
    zr = I.differential_microstrip_z0(wm, 0.15, 0.1, 0.035, 4.1, 0.01, 3.3)[0]
    check(f'100 ohm pair masked width {wm:.4f} round-trips ({zr:.2f})', abs(zr - 100.0) < 0.5)
    check(f'...and is narrower than bare {wb:.4f}', wm < wb)

    print('5. the board\'s masks reach the outer layers')
    masks = K.extract_solder_masks(STACKUP)
    check('F.Mask 0.02 mm er 3.8, B.Mask 0.01 mm at KiCad\'s default 3.3',
          masks == {'F.Mask': (0.02, 3.8), 'B.Mask': (0.01, 3.3)}, str(masks))
    check('the stackup still leaves the masks out',
          [l.name for l in K.extract_stackup(STACKUP)] == ['F.Cu', 'dielectric 1', 'B.Cu'])
    check('a mask of no thickness is absent',
          K.extract_solder_masks(STACKUP.replace('(thickness 0.01)', '')) == {'F.Mask': (0.02, 3.8)})
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'masked.kicad_pcb')
        with open(path, 'w') as f:
            f.write(STACKUP)
        pcb = K.parse_kicad_pcb(path)
    check('parse_kicad_pcb carries them', pcb.board_info.solder_masks == masks,
          str(pcb.board_info.solder_masks))
    pf = I.get_layer_impedance_params(pcb, 'F.Cu')
    pb = I.get_layer_impedance_params(pcb, 'B.Cu')
    check('F.Cu reads F.Mask, B.Cu reads B.Mask',
          (pf.mask_thickness, pf.mask_er, pb.mask_thickness, pb.mask_er) == (0.02, 3.8, 0.01, 3.3))
    r = I.calculate_impedance_for_layer(pcb, 'F.Cu', 0.3, 0.15)
    check('calculate_impedance_for_layer applies it',
          r['z0'] == I.microstrip_z0(0.3, 0.2, 0.035, 4.3, 0.02, 3.8)
          and r['zdiff'] == I.differential_microstrip_z0(0.3, 0.15, 0.2, 0.035, 4.3, 0.02, 3.8)[0])
    w = I.calculate_width_for_impedance(pcb, 'F.Cu', 50.0)
    check('calculate_width_for_impedance solves the masked model',
          abs(w['verified_z0'] - 50.0) < 0.1
          and w['calculated_width_mm'] < I.microstrip_width_for_z0(50.0, 0.2, 0.035, 4.3))
    pcb.board_info.solder_masks = {}
    pcb.board_info.stackup = I.nominal_stackup(4)
    pf = I.get_layer_impedance_params(pcb, 'F.Cu')
    pi = I.get_layer_impedance_params(pcb, 'In1.Cu')
    check('nominal_stackup\'s mask entries reach F.Cu, not In1.Cu',
          (pf.mask_thickness, pf.mask_er) == (I.NOMINAL_MASK_THICKNESS_MM, 3.3)
          and pi.mask_thickness == 0.0)

    if failures:
        print(f'FAILED ({len(failures)}): ' + ', '.join(failures))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
