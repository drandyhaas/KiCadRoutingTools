"""microstrip_z0 against a 2-D field solve.

Reference values: capacitance of a single microstrip from a finite-volume
Laplace solve on a graded grid (walls 30 h away, first-order Richardson
extrapolation of two cell sizes), the solver behind
test_coupled_microstrip_field_reference.py. No solder mask.

Before this test, microstrip_z0 divided Z01(ur) by Hammerstad-Jensen's
thickness-REDUCED er_eff, er_eff * (Z01(u1) / Z01(ur))^2. That reduction is
for the propagation constant only (Qucs msline: z = zr / sqrt(e);
e = e * sqr(z1 / zr)), and with it Z0 read 1-5% high, worst on thin prepreg.

Invariants:
1. Each row within 1% of the field solve.
2. t == 0 is untouched: a near-zero thickness gives what t == 0 gives.
3. The width solver round-trips its target.

    python3 tests/test_microstrip_field_reference.py
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'py_router'))
import impedance as I  # noqa: E402

failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


# (w, h, t, er) -> field-solved Z0, ohms
ROWS = [
    ((0.18, 0.0994, 0.035, 4.1), 49.25),
    ((0.10, 0.0994, 0.035, 4.1), 65.15),
    ((0.35, 0.20, 0.035, 4.3), 50.68),
    ((0.15, 0.20, 0.018, 4.3), 77.69),
    ((0.60, 0.36, 0.035, 4.4), 52.45),
    ((2.90, 1.51, 0.035, 4.5), 48.87),
    ((0.50, 1.51, 0.035, 4.5), 106.12),
    ((0.10, 0.20, 0.035, 4.3), 86.89),
    ((1.00, 0.20, 0.035, 4.3), 25.53),
    ((0.30, 0.10, 0.070, 3.6), 37.52),
    ((0.20, 0.0994, 0.001, 4.1), 49.80),
    ((3.00, 1.51, 0.001, 4.5), 48.30),
]


def main():
    print('1. against the field solve')
    worst = 0.0
    for (w, h, t, er), ref in ROWS:
        z = I.microstrip_z0(w, h, t, er)
        err = z / ref - 1
        worst = max(worst, abs(err))
        check(f'w {w} h {h} t {t} er {er}: {z:.2f} vs {ref:.2f} ohm', abs(err) < 0.01,
              f'{100 * err:+.1f}%')
    print(f'  worst {100 * worst:.1f}%')
    print('2. thickness is continuous at zero')
    z0, z1 = I.microstrip_z0(0.2, 0.1, 0.0, 4.3), I.microstrip_z0(0.2, 0.1, 1e-9, 4.3)
    check(f'{z1:.6f} vs {z0:.6f} ohm', abs(z1 / z0 - 1) < 1e-4)
    print('3. width solver')
    for h in (0.1, 0.2, 1.51):
        w = I.microstrip_width_for_z0(50.0, h, 0.035, 4.3)
        got = I.microstrip_z0(w, h, 0.035, 4.3)
        check(f'h {h}: 50 ohm -> {w:.4f} mm -> {got:.2f} ohm', abs(got - 50.0) < 0.25)
    if failures:
        print(f'FAIL: {len(failures)}: ' + '; '.join(failures))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
