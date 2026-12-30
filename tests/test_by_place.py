"""A net's copper looked up by place (geometry_utils.ByPlace) misses nothing.

Whoever asks what stands at a point measures only what `near` hands back. On random tracks, vias and pads -- round, long, tilted, with an
outline of their own beside their middle, with another copper on one layer, with a ring that joins along its middle line -- it is compared with
the plain look at every one of them, by the exact distances the passes ask: what they would take is handed back, in the order it was put in,
also while tracks come and go.
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_router'))
from check_drc import point_to_pad_distance, segment_to_pad_copper_distance  # noqa: E402
from geometry_utils import ByPlace, point_to_segment_distance, segment_to_segment_distance  # noqa: E402
from kicad_parser import Pad, Segment, Via, pad_on_layer  # noqa: E402

LAYERS = ['F.Cu', 'In1.Cu', 'B.Cu']


def outline(rng, x, y):
    """a polygon that may lie wholly beside (x, y)"""
    x, y, n = x + rng.uniform(-4, 4), y + rng.uniform(-4, 4), rng.randint(3, 9)
    turns = sorted(rng.uniform(0, 2 * math.pi) for _ in range(n))
    return [(x + rng.uniform(0.2, 3) * math.cos(a), y + rng.uniform(0.2, 3) * math.sin(a)) for a in turns]


def pad(rng, span):
    x, y, w, h = rng.uniform(-span, span), rng.uniform(-span, span), rng.uniform(0.1, 3), rng.uniform(0.1, 3)
    p = Pad(component_ref='U1', pad_number='1', global_x=x, global_y=y, local_x=0, local_y=0, size_x=w, size_y=h, shape=rng.choice(['rect', 'circle', 'oval', 'roundrect']),
            layers=['F.Cu', 'B.Cu'], net_id=1, net_name='N')
    kind = rng.choice(['plain', 'tilted', 'custom', 'stack', 'stack', 'ring'])
    if p.shape == 'roundrect':
        p.roundrect_rratio = rng.uniform(0, 0.5)
    if kind == 'tilted':
        p.rect_rotation = rng.uniform(-89, 90)
    if kind in ('custom', 'ring'):
        p.shape, p.polygons = 'custom', [outline(rng, x, y) for _ in range(rng.randint(1, 3))]
    if kind == 'ring':
        p.join_polygons = [outline(rng, x, y)]
    if kind == 'stack':
        p.layer_copper = {'B.Cu': rng.choice([(w / 2, 2 * h, 'oval', 30.0, 0.0), (w, h, 'custom', 0.0, 0.0, [outline(rng, x, y)])])}
    return p


def track(rng, span):
    x, y, mm = rng.uniform(-span, span), rng.uniform(-span, span), rng.choice([0.0, 0.05, 0.5, 5.0, 40.0])
    return Segment(x, y, x + rng.uniform(-mm, mm), y + rng.uniform(-mm, mm), rng.choice([0.0, 0.1, 0.25, 2.0]), rng.choice(LAYERS), 1)


def via(rng, span):
    return Via(rng.uniform(-span, span), rng.uniform(-span, span), rng.choice([0.25, 0.6, 1.2]), 0.2, ['F.Cu', 'B.Cu'], 1)


def off(it, a, b):
    """how far the copper of IT stands from the line from A to B, on the layer on which it comes nearest"""
    if isinstance(it, Segment):
        d = point_to_segment_distance(*a, it.start_x, it.start_y, it.end_x, it.end_y) if a == b else segment_to_segment_distance(*a, *b, it.start_x, it.start_y, it.end_x, it.end_y)
        return d - it.width / 2
    if isinstance(it, Via):
        return point_to_segment_distance(it.x, it.y, *a, *b) - it.size / 2
    its = [it, *(pad_on_layer(it, layer, joins=True) for layer in LAYERS)]
    return min(point_to_pad_distance(*a, p) if a == b else segment_to_pad_copper_distance(*a, *b, p) for p in its)


def main():
    asked = found = handed = plain = bad = 0
    for trial in range(400):
        rng = random.Random(trial)
        span, make = rng.choice([2, 10, 60]), rng.choice([pad, track, via])
        its = [make(rng, span) for _ in range(rng.randint(0, 60))]
        by = ByPlace(its)
        for _ in range(40):
            if its and rng.random() < 0.3:          # (one goes, or one comes)
                by.drop(its.pop(rng.randrange(len(its))))
            if rng.random() < 0.3:
                its.append(make(rng, span))
                by.add(its[-1])
            if [id(i) for i in by.its] != [id(i) for i in its]:
                bad += 1
                print(f'FAIL trial {trial}: what is there is not what was put in and not taken out')
            # (a point on the very line between two cells as often as not)
            a = tuple(rng.choice([rng.uniform(-span, span), float(rng.randint(-span, span))]) for _ in range(2))
            b = a if rng.random() < 0.6 else tuple(v + rng.uniform(-5, 5) for v in a)
            r = rng.choice([0.0, 0.05, 0.1, 1.0])
            want, got = [i for i in its if off(i, a, b) <= r], by.near(r, *{a, b})
            asked, found, handed, plain = asked + 1, found + len(want), handed + len(got), plain + len(its)
            order = {id(i): k for k, i in enumerate(its)}
            at = [order.get(id(i), -1) for i in got]
            if at != sorted(set(at)) or -1 in at:
                bad += 1
                print(f'FAIL trial {trial}: handed back twice, or after it was taken out, or not in the order they were put in')
            lost = [i for i in want if all(i is not g for g in got)]
            if lost:
                bad += 1
                print(f'FAIL trial {trial}: {len(lost)} within {r} mm of {a} to {b} not handed back, the first {lost[0]}')
    print(f'{asked} looks, {found} things found, {handed} handed back of {plain}, {bad} wrong')
    if not found or handed > plain / 2:
        print('FAIL: nothing was found, or the look by place spares nothing: this tests nothing')
        return 1
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
