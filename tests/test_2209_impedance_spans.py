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
        self.assertEqual(rows[1]['start'], (10., 0.))
        report = BoardImpedanceReport(board='sample')
        report.nets.append(NetImpedance(net_name='P', net_id=1, declared_ohms=90,
                          shipped_ohms=z, ohms_length_mm=length, ohms_runs=rows))
        self.assertIn('109.30 ohm', format_report(report, verbose=True))
        self.assertNotIn('109.30 ohm', format_report(report, verbose=True, min_run_mm=11))
        obj = json.loads(json.dumps(report_to_dict(report)))['nets'][0]
        self.assertEqual(obj['ohms_outside_mm'], 20)
        self.assertEqual(len(obj['ohms_runs']), 2)


if __name__ == '__main__':
    unittest.main()
