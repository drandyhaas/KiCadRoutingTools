"""Reversal, transverse approaches, and hidden local excursions (#2209/2210/2213)."""
import json
import math
import unittest
from tempfile import TemporaryDirectory
from types import SimpleNamespace

from test_1630_pair_class_one_gap import build
from kicad_parser import parse_kicad_pcb
from check_impedance import shipped_impedance, NetImpedance, BoardImpedanceReport, format_report, report_to_dict


def seg(x, y, u, v, w=.15, layer='F.Cu'):
    return SimpleNamespace(start_x=x, start_y=y, end_x=u, end_y=v, width=w, layer=layer)


def arc(net, r, w=.15):
    """A 90 degree KiCad track arc about (115, 125)."""
    m = r * math.sqrt(.5)
    return (f'  (arc (start 115 {125 - r:.6f}) (mid {115 + m:.6f} {125 - m:.6f})'
            f' (end {115 + r:.6f} 125) (width {w}) (layer "F.Cu") (net {net}) (uuid "a{net}"))\n')


def span(segs):
    return math.fsum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in segs)


class Spans(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with TemporaryDirectory() as d:
            build(d, True)
            cls.board = parse_kicad_pcb(d + '/x.kicad_pcb')

    def read(self, p, n, step=.15, rows=None):
        return shipped_impedance(self.board, p, n, dict(ohms=90, differential=True, pair_gap=.12),
                                 step, runs=rows)

    def test_partial_and_reversal(self):
        for size in [.14, .15, .16, 20.]:
            for height, off in [(.37, False), (.38, True)]:
                mate = seg(-1, height, .04, height)
                for step in [.01, .15]:
                    ans = self.read([seg(0, 0, size, 0)], [mate], step)
                    self.assertEqual(ans, self.read([seg(size, 0, 0, 0)], [mate], step))
                    self.assertEqual(ans[0] > 99., off)
                    self.assertAlmostEqual(ans[1], .04)

    def test_non_parallel_and_unsupported(self):
        p = seg(0, 0, 20, 0)
        for q in (seg(10, .27, 10, 20.27), seg(0, .27, 20, .27, layer='B.Cu'),
                  seg(0, .27, 20, .27, .16), seg(20, .27, 40, .27)):
            self.assertEqual(self.read([p], [q]), (0., 0.))
        q = seg(0, .27, 20, .27)
        self.assertAlmostEqual(self.read([p], [q])[1], 20)
        self.assertEqual(self.read([p], [q, q]), (0., 0.))

    def test_arc_pair(self):
        # A 90 degree bend at r = 10 mm: the parser reads 25 and 26 chords.
        with TemporaryDirectory() as d:
            path = build(d, True)
            with open(path, encoding='utf-8') as f:
                text = f.read()
            with open(path, 'w', encoding='utf-8') as f:
                f.write(text[:text.rindex(')')] + arc(1, 10) + arc(2, 10.27) + ')\n')
            board = parse_kicad_pcb(path)
        p, n = ([s for s in board.segments if s.net_id == net] for net in (1, 2))
        self.assertEqual((len(p), len(n)), (25, 26))
        straight = self.read([seg(0, 0, 20, 0)], [seg(0, .27, 20, .27)])[0]
        rows = []
        z, length = self.read(p, n, rows=rows)
        self.assertAlmostEqual(length, span(p))     # 15.705 mm
        self.assertAlmostEqual(z, straight, delta=.05)
        self.assertFalse(NetImpedance(net_name='P', net_id=1, declared_ohms=90,
                                      shipped_ohms=z, ohms_length_mm=length).ohms_off_target)
        # One row per pair of facing chords, none of them read in pieces.
        self.assertEqual(len(rows), 49)
        # The outer arc's two end chords reach past the inner arc.
        z, length = self.read(n, p)
        self.assertAlmostEqual(length, span(n), delta=.02)
        self.assertAlmostEqual(z, straight, delta=.05)

    def test_tilted_mate(self):
        p = seg(0, 0, 20, 0)
        leg = lambda deg: seg(0, .27, 20 * math.cos(math.radians(deg)),
                              .27 + 20 * math.sin(math.radians(deg)))
        # Gap 0.12 at the start, read up to the 0.24 cutoff.
        self.assertAlmostEqual(self.read([p], [leg(3.9)])[1], .12 / math.tan(math.radians(3.9)))
        for deg in (4.1, -4.1):
            self.assertEqual(self.read([p], [leg(deg)]), (0., 0.))

    def test_tilted_mate_sides(self):
        t = math.tan(math.radians(3))
        p = seg(0, 0, 20, 0)
        # Below the leg, converging to gap 0.12 at x = 15.
        self.assertAlmostEqual(self.read([p], [seg(0, -.27 - 15 * t, 15, -.27)])[1], .12 / t)
        # Crossing the leg at x = 10: overlapping in the middle, read on
        # either side from there to the cutoff.
        rows = []
        length = self.read([p], [seg(0, -10 * t, 20, 10 * t)], rows=rows)[1]
        self.assertAlmostEqual(length, 2 * .24 / t)
        self.assertAlmostEqual(sum(r['length_mm'] for r in rows if r['status'] == 'overlap'), .3 / t)
        # A vertical leg, its mate to the right leaning away from it.
        v = seg(0, 0, 0, 20)
        lean = lambda deg: seg(.27, 0, .27 + 20 * math.sin(math.radians(deg)),
                               20 * math.cos(math.radians(deg)))
        self.assertAlmostEqual(self.read([v], [lean(3)])[1], .12 / t)
        self.assertEqual(self.read([v], [lean(4.1)]), (0., 0.))

    def test_tilted_mate_in_pieces(self):
        # A 3 degree mate from gap 0.12 to the cutoff: the model's mean over
        # that ramp of gap is 96.352 ohm, and its 8 pieces read 96.3585.
        t = math.tan(math.radians(3))
        p, at = seg(0, 0, 20, 0), lambda x: (x, .27 + x * t)
        whole = self.read([p], [seg(*at(0), *at(20))])[0]
        self.assertAlmostEqual(whole, 96.3585, delta=.002)
        # The same with either track split, and with the gap narrowing
        # along the leg in place of widening.
        for legs, mates in (([p], [seg(*at(0), *at(1)), seg(*at(1), *at(20))]),
                            ([seg(0, 0, 1, 0), seg(1, 0, 20, 0)], [seg(*at(0), *at(20))]),
                            ([p], [seg(0, .27 + 15 * t, 15, .27)])):
            self.assertAlmostEqual(self.read(legs, mates)[0], whole, delta=.005)

        # And in as many pieces whichever way the pair lies.
        def pieces(deg):
            c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
            turn = lambda x, y: (x * c - y * s, x * s + y * c)
            rows = []
            self.read([seg(*turn(0, 0), *turn(20, 0))], [seg(*turn(*at(0)), *turn(*at(20)))], rows=rows)
            return sum(r['ohms'] is not None for r in rows)
        self.assertEqual([pieces(0), pieces(45)], [8, 8])
        # Gap 0.03 widening at 0.5 degrees over 20 mm: the model goes from 68
        # to 98 ohm along it, mean 89.11, under 81 ohm over the first 3.49 mm.
        rows = []
        z = self.read([p], [seg(0, .18, 20, .18 + 20 * math.tan(math.radians(.5)))], rows=rows)[0]
        self.assertAlmostEqual(z, 89.1376, delta=.01)
        self.assertEqual([r['status'] for r in rows], ['low'] * 2 + ['in range'] * 10)
        self.assertAlmostEqual(sum(r['length_mm'] for r in rows[:2]), 3.49, delta=.6)

    def test_diagonal_and_split(self):
        p = seg(0, 0, 10, 10)
        mates = [seg(4.8, 5.2, -.2, .2), seg(4.8, 5.2, 9.8, 10.2)]
        rows = []
        z, length = self.read([p], mates, rows=rows)
        self.assertEqual(len(rows), 1)
        self.assertAlmostEqual(length, math.sqrt(200))
        self.assertAlmostEqual(z, self.read([p], [seg(-.2, .2, 9.8, 10.2)])[0])

    def test_average_does_not_hide_runs(self):
        p = [seg(0, 0, 10, 0, .12), seg(10, 0, 20, 0, .22)]
        n = [seg(20, .34, 10, .34, .22), seg(10, .34, 0, .34, .12)]
        rows = []
        z, length = self.read(p[::-1], n, rows=rows)
        self.assertAlmostEqual(z, 92.63, places=2)
        self.assertEqual(length, 20)
        self.assertEqual([r['status'] for r in rows], ['high', 'low'])
        self.assertEqual([r['length_mm'] for r in rows], [10, 10])
        self.assertEqual(rows[1]['start_mm'], (10., 0.))
        report = BoardImpedanceReport(board='sample')
        report.nets.append(NetImpedance(net_name='P', net_id=1, declared_ohms=90,
                          shipped_ohms=z, ohms_length_mm=length, ohms_runs=rows))
        self.assertIn('109.30 ohm', format_report(report, verbose=True))
        self.assertNotIn('109.30 ohm', format_report(report, verbose=True, min_run_mm=11))
        obj = json.loads(json.dumps(report_to_dict(report)))['nets'][0]
        self.assertEqual(obj['ohms_outside_mm'], 20)
        self.assertEqual(len(obj['ohms_runs']), 2)
        self.assertEqual([obj['ohms_runs'][1][k] for k in ('start_mm', 'end_mm')],
                         [[10., 0.], [20., 0.]])


if __name__ == '__main__':
    unittest.main()
