"""A complete voltage solve may contain current in unrated pour copper."""
from tempfile import TemporaryDirectory
import unittest

from test_1847_power_drop import load, _pad_b, _zone, _seg, _via, power_drop


class SheetCoverage(unittest.TestCase):
    def test_terminals(self):
        pads = _pad_b('P1', 5.25, 9) + _pad_b('P2', 24.75, 9)
        strip = _zone(5, 8.75, 25, 9.25)
        dual = _zone(5, 8, 25, 8.50) + _zone(5, 9.5, 25, 10)
        island = _zone(13, 10.25, 15, 11.50)
        track = _seg(5.25, 9, 24.75, 9, 'B.Cu', .5)
        split = strip + _via(5.25, 9) + _via(24.75, 9) + _zone(5, 8.75, 25, 9.25, 'F.Cu')
        with TemporaryDirectory() as d:
            for name, copper, count in [('bare', track, 0), ('strip', strip, 1),
                                       ('parallel', dual, 2), ('via', split, 2),
                                       ('island', strip + island, 1)]:
                pcb, net, _ = load(d, name, pads + copper)
                for mesh in (.125, .25):
                    r = power_drop.solve_net(pcb, net, ['P1.1'], {'P2.1': 3.}, pour_mesh_mm=mesh)
                    self.assertTrue(r['complete'])
                    self.assertEqual(len(r['unrated_pour_sheets']), count)
                    self.assertEqual(r['over'], int(not count))
                    if count:
                        self.assertEqual(r['rating_coverage'], 'unrated sheet current')
                        sheets = [r['pours'][i] for i in r['unrated_pour_sheets']]
                        self.assertTrue(all(p['rating_a'] is None for p in sheets))
                        self.assertAlmostEqual(sum(p['terminal_inflow_a'] for p in sheets), 3.)


if __name__ == '__main__':
    unittest.main()
