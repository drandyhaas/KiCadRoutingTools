"""How fast a signal runs on a layer: impedance.microstrip_delay_epsilon_eff and what reads it.

An outer layer used to be timed by the flat (er + 1) / 2, a track of no width with no mask over it: 21 % faster
than an inner layer of the same er (4.3), where Micron's design guide says 10 % and a field solve 11 to 19 %.

Reference values: `ee` of a single track from a finite-volume Laplace solve on a graded grid (walls 25 h away,
Richardson extrapolation of two cell sizes), with the copper's thickness and a conformal solder mask; that solver
gives test_microstrip_field_reference.py's impedances to 0.1 %.

Published: Micron TN-41-13 (Rev. B 08/13), page 11: "For inner layer propagation, velocity is about 6.5 ps/mm"
and "usually amounts to a 10% decrease in propagation delay for traces on the outer layers".

    python3 tests/test_signal_speed.py
"""
import contextlib
import io
import math
import os
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import impedance as I  # noqa: E402
from kicad_parser import Segment, StackupLayer, parse_kicad_pcb  # noqa: E402

failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


# (w, h, t, er, mask, its er) -> field-solved er_eff bare, and under the mask
ROWS = [
    ((0.100, 0.10, 0.035, 4.3, 0.010, 3.3), 2.866, 3.091),
    ((0.100, 0.10, 0.035, 4.3, 0.025, 3.8), 2.866, 3.362),
    ((0.100, 0.20, 0.035, 4.3, 0.010, 3.3), 2.785, 2.970),
    ((0.100, 0.20, 0.035, 4.3, 0.025, 3.8), 2.785, 3.206),
    ((0.150, 0.10, 0.035, 4.3, 0.020, 3.5), 2.996, 3.327),
    ((0.100, 0.08, 0.035, 4.1, 0.020, 3.8), 2.790, 3.232),
    ((0.127, 0.21, 0.035, 4.4, 0.010, 3.3), 2.886, 3.054),
    ((0.200, 0.20, 0.035, 4.5, 0.010, 3.3), 3.070, 3.210),
    ((0.200, 1.51, 0.035, 4.5, 0.010, 3.3), 2.885, 2.963),
    ((0.100, 1.51, 0.035, 4.5, 0.025, 3.8), 2.807, 3.061),
    ((0.100, 0.10, 0.018, 4.3, 0.015, 3.5), 2.951, 3.281),
]


def board(er=4.3, h=0.1, t=0.035, mask=(0.02, 3.5), stackup=True, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')):
    """as much of a PCBData as the speeds are read from"""
    its = []
    for k, name in enumerate(layers):
        its += [StackupLayer(f'dielectric {k}', 'prepreg', h, er)] if k else []
        its.append(StackupLayer(name, 'copper', t))
    return SimpleNamespace(board_info=SimpleNamespace(
        stackup=its if stackup else [], copper_layers=list(layers), board_thickness=None,
        solder_masks={'F.Mask': mask, 'B.Mask': mask} if mask else {}))


def main():
    print('1. an outer layer against the field solve')
    for (w, h, t, er, mt, me), bare, masked in ROWS:
        a, b = I.microstrip_delay_epsilon_eff(w, h, t, er), I.microstrip_delay_epsilon_eff(w, h, t, er, mt, me)
        check(f'w {w} h {h} er {er}: bare {a:.3f} for {bare}, mask {mt} mm {b:.3f} for {masked}',
              abs(a / bare - 1) < 0.01 and abs(b / masked - 1) < 0.025, f'{100 * (a / bare - 1):+.1f}%, {100 * (b / masked - 1):+.1f}%')

    print('2. inner and outer layers, against what is published')
    inner = I.get_layer_ps_per_mm(board(er=3.8), 'In1.Cu')
    check(f'an inner layer at er 3.8: {inner:.2f} ps/mm (Micron: about 6.5)', abs(inner - 6.5) < 0.05)
    for mask in ((0.01, 3.3), (0.025, 3.8)):
        pcb = board(mask=mask)
        less = 1 - I.get_layer_ps_per_mm(pcb, 'F.Cu', width=0.1) / I.get_layer_ps_per_mm(pcb, 'In1.Cu', width=0.1)
        check(f'under {1000 * mask[0]:.0f} um of mask an outer layer has {100 * less:.0f} % less delay (Micron: usually 10 %)', 0.10 < less < 0.17)
    check('the bare flat (er + 1) / 2 had 21 % less', abs(1 - math.sqrt((4.3 + 1) / 2 / 4.3) - 0.215) < 0.001)

    print('3. what the speed is read from')
    pcb = board()
    at = lambda w: I.get_layer_epsilon_eff(pcb, 'F.Cu', w)                                                     # noqa: E731
    check('a wider track has more of its field in the board: slower', at(0.1) < at(0.2) < at(0.4) < 4.3)
    check('no width: that of a nominal track', at(0.0) == at(I.NOMINAL_TRACE_WIDTH_MM))
    check('an inner layer has the same speed at every width', I.get_layer_epsilon_eff(pcb, 'In1.Cu', 0.1) == I.get_layer_epsilon_eff(pcb, 'In1.Cu', 0.4) == 4.3)
    track = lambda w, layer='F.Cu': Segment(0, 0, 10, 0, w, layer, 1)                                          # noqa: E731
    ps = lambda *s: I.calculate_route_propagation_time_ps(list(s), [], pcb)                                    # noqa: E731
    check('a route is timed at the width of each of its tracks',
          abs(ps(track(0.1), track(0.4)) - 10 * (I.get_layer_ps_per_mm(pcb, 'F.Cu', width=0.1) + I.get_layer_ps_per_mm(pcb, 'F.Cu', width=0.4))) < 1e-9
          and ps(track(0.1)) < ps(track(0.4)))

    print('4. a board that declares no stackup: a nominal one')
    for names in (('F.Cu', 'B.Cu'), ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'), ('F.Cu', 'GND', 'PWR', 'B.Cu')):
        pcb = board(stackup=False, layers=names, mask=None)
        out, back = I.get_layer_ps_per_mm(pcb, names[0]), I.get_layer_ps_per_mm(pcb, names[-1])
        check(f'{len(names)} layers, {names[1]}: outer {out:.2f} ps/mm', out == back and 5.5 < out < 6.2)
        check('  every inner one slower', all(I.get_layer_ps_per_mm(pcb, n) > 1.1 * out for n in names[1:-1]))
        check('  a barrel in its dielectric', abs(I.get_via_barrel_epsilon_eff(pcb, names[0], names[-1]) - I.NOMINAL_EPSILON_R) < 1e-9)
    over = lambda pcb: [round(s.thickness, 3) for s in I.delay_stackup(pcb) if s.layer_type in ('core', 'prepreg')]             # noqa: E731
    check("KiCad's even split of four layers, which nobody set: the outer ones 0.2 mm over the next", over(board(h=0.48, er=4.5)) == [0.2, 1.04, 0.2])
    check('...but one with another er than the 4.5 it fills in was set by somebody', over(board(h=0.48, er=4.2)) == [0.48] * 3)
    check('a dielectric of 0.01 mm is no stackup either', over(board(h=0.01)) == [0.2, 1.04, 0.2])
    check('eight layers 0.186 mm apart are as declared', over(board(h=0.186, er=4.5, layers=[f'L{k}' for k in range(8)])) == [0.186] * 7)
    check('and so are two 1.51 mm apart', over(board(h=1.51, er=4.5, layers=('F.Cu', 'B.Cu'))) == [1.51])
    check('a layer that is on no board', I.get_layer_epsilon_eff(board(), 'In9.Cu') == 4.0)
    check('no board at all: a nominal outer layer', 5.5 < I.calculate_route_propagation_time_ps([track(0.2)]) / 10 < 6.0)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', 'routed_output.kicad_pcb'))
    got = {name: I.get_layer_ps_per_mm(pcb, name, width=0.1) for name in pcb.board_info.copper_layers}
    check(f"a real board, its own stackup and mask: F.Cu {got['F.Cu']:.2f}, In1.Cu {got['In1.Cu']:.2f} ps/mm",
          abs(got['F.Cu'] / got['In1.Cu'] - 0.853) < 0.005)

    if failures:
        print(f'FAIL: {len(failures)}: ' + '; '.join(failures))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
