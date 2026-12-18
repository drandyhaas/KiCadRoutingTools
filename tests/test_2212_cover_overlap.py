"""Partial cell coverage must agree in the height verdict and least-room report."""
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / sub) for sub in ('py_placer', 'py_router')]
from placement import heights as H


class PartialCell(unittest.TestCase):
    def test_slide(self):
        pcb = SimpleNamespace(footprints={r: SimpleNamespace(pads=[object()]) for r in ('J', 'R')})
        cover = dict(connector='J', side='F', axis_deg=0, width_mm=4., offset_mm=0.,
                     length_mm=10., underside_mm=2., source='test')
        pts = np.array([(x, y) for x in (-.375, -.125, .125, .375) for y in (-.125, .125)])
        top = np.where(pts[:, 0] < .25, 3., 1.)
        base = H.Heights(top={'J': (1., 'model'), 'R': (3., 'model')},
                         covers={}, bodies={'R': (pts, top)}, reached={'ZZ': 'none'})
        h = H.with_declared(base, {'covers': [cover], 'heights': []}, pcb)
        occ = (-.5, -.25, .5, .25)
        for angle in (0, 90, 180, 270, 37):
            t = math.radians(angle)
            j = (0., 0., angle)
            for i in range(-35, -8):
                x = i / 100
                pose = (x*math.cos(t) + math.sin(t), math.cos(t) - x*math.sin(t), angle)
                area = h.pair('J', j, (-.1, -.1, .1, .1), 'F', 'R', pose, occ, 'F', inside=False)
                room = h.under_declared('J', j, 'R', pose, occ)
                self.assertAlmostEqual(area, max(0., x+.25)*.5)
                self.assertEqual(room['room_mm'], -1. if x > -.25 else 1.)

    def test_rotated(self):
        from shapely import box
        from shapely.affinity import rotate
        r = (0., -1., 1., 1.)
        for angle in (-45, 37, 90, 135):
            for x in (-.16, -.12, 0., .1, .2):
                square = rotate(box(x-.125, -.125, x+.125, .125), angle)
                actual = H.cell_overlap(np.array([[x, 0.]]), r, angle)
                self.assertAlmostEqual(actual[0], square.intersection(box(*r)).area)


if __name__ == '__main__':
    unittest.main()
