"""How long a signal takes along a net's copper: signal_time.

The reference values are edges sent through whole meanders: every arm a line coupled to every other one, their
inductance and capacitance from a 2-D field solve (the solver of test_signal_speed.py), the tops joining them end to end,
the time read at half the edge's height. Published: H. Johnson, "Serpentine Delays", EDN, 5 February 2001: "the net
reduction in delay can be as great as four times the NEXT coefficient"; his example, 8 mil tracks 8 mil apart 5 mil over
a plane, has 6 % of it.

    python3 tests/test_signal_time.py
"""
import contextlib
import io
import math
import os
import random
import sys
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import signal_time as T  # noqa: E402
from impedance import calculate_route_propagation_time_ps, get_layer_impedance_params, shared_field  # noqa: E402
from kicad_parser import Segment, StackupLayer, Via, parse_kicad_pcb  # noqa: E402
from net_queries import pin_pair_path_length, way_between  # noqa: E402

failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


OUTER, INNER = dict(h=0.1, t=0.035), dict(h=0.12, t=0.018, planes=0.6)
#: (arms, mm of each, mm between two, rise time ps, layer) -> % of the copper's delay lost; tracks of 0.1 mm, er 4.3
MEANDERS = [
    ((4, 1.0, 0.1, 100, OUTER), 22.9), ((12, 1.0, 0.1, 100, OUTER), 25.5), ((6, 2.0, 0.1, 100, OUTER), 28.8),
    ((6, 4.0, 0.1, 100, OUTER), 23.9), ((4, 8.0, 0.1, 100, OUTER), 17.6), ((4, 16.0, 0.1, 100, OUTER), 10.3),
    ((4, 16.0, 0.1, 150, OUTER), 14.3), ((4, 8.0, 0.1, 60, OUTER), 11.5),
    ((12, 1.0, 0.2, 100, OUTER), 12.7), ((6, 2.0, 0.2, 100, OUTER), 12.8), ((6, 4.0, 0.2, 100, OUTER), 12.2),
    ((12, 1.0, 0.3, 100, OUTER), 6.7), ((6, 2.0, 0.3, 100, OUTER), 7.1),
    ((12, 1.0, 0.1, 100, dict(h=0.2, t=0.035)), 38.5), ((6, 2.0, 0.2, 100, dict(h=0.2, t=0.035)), 26.5),
    ((6, 2.0, 0.3, 100, dict(h=0.2, t=0.035)), 16.2),
    ((4, 1.0, 0.1, 100, INNER), 25.0), ((6, 2.0, 0.1, 100, INNER), 29.8), ((6, 4.0, 0.1, 100, INNER), 23.4),
    ((4, 16.0, 0.1, 100, INNER), 7.6), ((12, 1.0, 0.2, 100, INNER), 14.0), ((6, 2.0, 0.3, 100, INNER), 8.2),
]
#: (mm wide, mm over the plane, copper, er, mask, its er, mm between the two) -> % that a pair is faster than one track
PAIRS = [
    ((0.100, 0.10, 0.035, 4.3, 0.010, 3.3, 0.15), 5.0), ((0.100, 0.10, 0.035, 4.3, 0.025, 3.8, 0.10), 3.6),
    ((0.100, 0.10, 0.035, 4.3, 0.010, 3.3, 0.30), 2.9), ((0.100, 0.20, 0.035, 4.3, 0.010, 3.3, 0.20), 5.2),
    ((0.127, 0.21, 0.035, 4.4, 0.010, 3.3, 0.19), 5.6), ((0.150, 0.10, 0.018, 4.3, 0.020, 3.5, 0.15), 3.5),
    ((0.200, 0.20, 0.035, 4.5, 0.020, 3.5, 0.20), 4.9), ((0.127, 1.51, 0.035, 4.5, 0.010, 3.3, 0.19), 4.8),
]


def board(h, t, er=4.3, mask=(0.01, 3.3), planes=None):
    """as much of a PCBData as the times are read from, and the layer to ask"""
    its = [StackupLayer('F.Cu', 'copper', t)]
    for name, mm in ([('In1.Cu', planes - h - t), ('B.Cu', h)] if planes else [('B.Cu', h)]):
        its += [StackupLayer('to ' + name, 'prepreg', mm, er), StackupLayer(name, 'copper', t)]
    names = [s.name for s in its if s.layer_type == 'copper']
    return SimpleNamespace(board_info=SimpleNamespace(stackup=its, copper_layers=names, board_thickness=None, board_filename='',
                                                      solder_masks={'F.Mask': mask, 'B.Mask': mask})), names[1 if planes else 0]


def meander(arms, mm, apart, layer, width=0.1):
    out, pitch = [], width + apart
    for k in range(arms):
        x, (y, v) = k * pitch, ((0.0, mm) if k % 2 == 0 else (mm, 0.0))
        out += [Segment(x, y, x, v, width, layer, 1)] + ([Segment(x, v, x + pitch, v, width, layer, 1)] if k < arms - 1 else [])
    return out


def copper(tracks, times):
    return sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) * times.per_mm(s.layer, s.width) for s in tracks)


def main():
    print('1. a meander against edges sent through it')
    off, edge = [], T.EDGE
    for (arms, mm, apart, rise, layer), lost in MEANDERS:
        pcb, name = board(**layer)
        T.EDGE = float(rise)
        times, tracks = T.SignalTime(pcb), meander(arms, mm, apart, name)
        got = 100 * (1 - times.of(times.in_turn(tracks)) / copper(tracks, times))
        off.append(got - lost)
        check(f"{arms} arms of {mm:g} mm, {apart} mm apart, {'inner' if 'planes' in layer else 'outer'} layer {layer['h']} mm off its plane, "
              f"edge {rise} ps: {got:.1f} % less, for {lost}", abs(off[-1]) < 7.1)
    T.EDGE = edge
    rms = math.sqrt(sum(d * d for d in off) / len(off))
    check(f'in all within {rms:.1f} % rms', rms < 3)

    print('2. the published example: 8 mil tracks, 8 mil apart, 5 mil over a plane')
    pcb, name = board(h=5 * 0.0254, t=0.035)
    times, tracks = T.SignalTime(pcb), meander(8, 2.5, 8 * 0.0254, name, 8 * 0.0254)
    got = 100 * (1 - times.of(times.in_turn(tracks)) / copper(tracks, times))
    check(f'{got:.1f} % less: more than twice, and less than four times, its near-end crosstalk of 6 %', 12 < got < 24)

    print('3. a pair on an outer layer against the field solve')
    for (w, h, t, er, mt, me, gap), faster in PAIRS:
        pcb, name = board(h=h, t=t, er=er, mask=(mt, me))
        times = T.SignalTime(pcb)
        one, two = (T.Way([(object(), 0.0, y, 20.0, y, name, w, 20 * times.per_mm(name, w))]) for y in (0.0, w + gap))
        got = 100 * (1 - times.of(one, two) / times.of(one))
        check(f'{w} mm wide, {h} mm over the plane, {gap} mm apart: {got:.1f} % faster, for {faster}', abs(got - faster) < 1.6)
    pcb, name = board(**INNER)
    times = T.SignalTime(pcb)
    one, two = (T.Way([(object(), 0.0, y, 20.0, y, name, 0.1, 20 * times.per_mm(name, 0.1))]) for y in (0.0, 0.2))
    check('on an inner layer no faster', abs(times.of(one, two) / times.of(one) - 1) < 1e-9)
    p = get_layer_impedance_params(pcb, name)
    check('and what two tracks share there is the same of either field', shared_field(p, 0.1, 0.2)[0] == shared_field(p, 0.1, 0.2)[1])
    wide = [float(shared_field(p, w, 2 * w)[0]) for w in (0.05, 0.1, 0.15, 0.2, 0.4, 1.0)]
    check('less and less of it the wider they are, to strips far wider than they stand off their planes',
          all(0 <= b < a < 0.5 for a, b in zip(wide, wide[1:])), str(wide))

    print('4. what is beside what')
    pcb, name = board(**OUTER)
    times = T.SignalTime(pcb)
    tracks = meander(8, 1.0, 0.1, name)
    whole = times.of(times.in_turn(tracks))
    random.seed(5)
    mixed = [Segment(s.end_x, s.end_y, s.start_x, s.start_y, s.width, s.layer, 1) if random.random() < 0.5 else s
             for s in random.sample(tracks, len(tracks))]
    check('tracks in any order, drawn either way round: the same time', abs(times.of(times.in_turn(mixed)) - whole) < 1e-9)
    check('and by calculate_route_propagation_time_ps', abs(calculate_route_propagation_time_ps(mixed, [], pcb) - whole) < 1e-9)
    far = [Segment(0, 0, 40, 0, 0.1, name, 1), Segment(40, 0, 40, 0.2, 0.1, name, 1), Segment(40, 0.2, 0, 0.2, 0.1, name, 1)]
    got = 1 - times.of(times.in_turn(far)) / copper(far, times)
    check(f'a track that comes back beside itself after 40 mm: only the end where it turns, {100 * got:.1f} %', 0.02 < got < 0.05)
    same = [Segment(0, 0, 5, 0, 0.1, name, 1), Segment(5, 0, 5, 9, 0.1, name, 1), Segment(5, 9, 10, 9, 0.1, name, 1)]
    check('a track that bends and never runs beside itself: its copper', abs(times.of(times.in_turn(same)) - copper(same, times)) < 1e-9)
    for pitch, less in ((0.2, 0.75), (0.3, 0.87), (0.4, 0.93)):
        got = times.rate(name, 0.1, pitch, 2.0) / times.per_mm(name, 0.1)
        check(f'a mm of meander, arms {pitch} mm from middle to middle, delays as {got:.2f} mm of straight track', abs(got - less) < 0.04)
    check("a pair's meander: hardly less than its copper", 0.93 < times.rate(name, 0.1, 0.5, 2.0, apart=0.2) / (times.of(
        T.Way([(object(), 0.0, 0.0, 20.0, 0.0, name, 0.1, 20 * times.per_mm(name, 0.1))]),
        T.Way([(object(), 0.0, 0.2, 20.0, 0.2, name, 0.1, 20 * times.per_mm(name, 0.1))])) / 20) <= 1.0)

    print('5. a net of a real board, from pad to pad')
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(os.path.join(ROOT, 'kicad_files', 'routed_output.kicad_pcb'))
    times, seen = T.SignalTime(pcb), 0
    for n, pads in sorted(pcb.pads_by_net.items()):
        mm = pin_pair_path_length(pcb, n, *pads) if n and len(pads) == 2 else None
        if mm is None or seen == 12:
            continue
        way = times.way(n, *pads)
        its = way_between(pcb, n, *pads)
        gaps = [math.dist(a[3:5], b[1:3]) for a, b in zip(its, its[1:])]
        vias = sum(isinstance(p[5], tuple) for p in its)
        seen += 1
        if abs(sum(p[6] for p in its) - mm) > 1e-6 or max(gaps, default=0) > 0.03 or not 5.5 * mm * 0.6 < times.of(way) < 7.5 * mm:
            check(f'{pcb.nets[n].name}: {mm:.3f} mm in {len(its)} pieces, {vias} of them steps in a barrel, {times.of(way):.1f} ps', False)
    check(f'{seen} nets: the pieces of the way follow one another and sum to its length', seen == 12)
    a, b = SimpleNamespace(die_delay=7.0, die_length=0.0), SimpleNamespace(die_delay=0.0, die_length=2.0)
    net, pads = next((n, p) for n, p in sorted(pcb.pads_by_net.items()) if n and len(p) == 2 and pin_pair_path_length(pcb, n, *p))
    bare = times.way(net, *pads)
    for pad, its in zip(pads, (a, b)):
        pad.die_delay, pad.die_length = its.die_delay, its.die_length
    check('and the ways inside the two parts, given in ps or in mm', abs(times.way(net, *pads).die - bare.die - 7.0 - 2 * times.per_mm(
        pcb.board_info.copper_layers[1], bare.pieces[0][6])) < 0.1)

    print('6. a straight piece drawn anew')
    pcb, name = board(**OUTER)
    times = T.SignalTime(pcb)
    was = [Segment(0, 0, 5, 0, 0.1, name, 1), Segment(5, 0, 10, 0, 0.1, name, 1), Segment(10, 0, 12, 2, 0.1, name, 1)]
    way = times.in_turn(was)
    way = T.Way(way.pieces)
    new = [Segment(0, 0, 4, 0, 0.1, name, 1), Segment(4, 0, 4, 1, 0.1, name, 1), Segment(4, 1, 6, 1, 0.1, name, 1),
           Segment(6, 1, 6, 0, 0.1, name, 1), Segment(6, 0, 10, 0, 0.1, name, 1)]
    for turned in (new, [Segment(s.end_x, s.end_y, s.start_x, s.start_y, s.width, s.layer, 1) for s in reversed(new)]):
        got = times.redrawn(way, was[:2], turned)
        ends = [p[1:5] for p in got.pieces]
        check('its pieces lie in turn whichever way round they are drawn', [math.dist(a[2:], b[:2]) for a, b in zip(ends, ends[1:])] == [0.0] * 5
              and abs(got.mm - way.mm - 2) < 1e-9)
    check('a via between two layers joins them', len(times.in_turn([Segment(0, 0, 3, 0, 0.1, 'F.Cu', 1), Segment(3.05, 0, 9, 0, 0.1, 'B.Cu', 1)],
                                                                 [Via(3.0, 0.0, 0.3, 0.15, ['F.Cu', 'B.Cu'], 1)]).begins) == 2
          and times.in_turn([Segment(0, 0, 3, 0, 0.1, 'F.Cu', 1), Segment(3.05, 0, 9, 0, 0.1, 'B.Cu', 1)],
                            [Via(3.0, 0.0, 0.3, 0.15, ['F.Cu', 'B.Cu'], 1)]).begins[1] < 100)

    if failures:
        print(f'FAIL: {len(failures)}: ' + '; '.join(failures))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
