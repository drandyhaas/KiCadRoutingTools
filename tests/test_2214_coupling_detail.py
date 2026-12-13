"""Parity is unchanged. The optional obstruction report clips the gap."""
import unittest
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from test_1630_pair_class_one_gap import build
from kicad_parser import parse_kicad_pcb, Pad
from net_queries import diff_pair_coupling


def seg(net, x, y, u, v, w=.16):
    return SimpleNamespace(net_id=net, layer='F.Cu', width=w,
                           start_x=x+115, start_y=y+105, end_x=u+115, end_y=v+105)


class Coverage(unittest.TestCase):
    def setUp(self):
        with TemporaryDirectory() as d:
            build(d, True)
            self.board = parse_kicad_pcb(d + '/x.kicad_pcb')
        self.p = seg(1, 0, 0, 20, 0)
        self.n = seg(2, 0, .4, 20, .4)

    def check(self, tracks):
        self.board.segments = tracks
        plain = diff_pair_coupling(self.board, 1, 2, .09, .30)
        annotated = diff_pair_coupling(self.board, 1, 2, .09, .30, diagnostics=True)
        detail = annotated.pop('obstruction_detail')
        self.assertEqual(plain, annotated)
        self.assertAlmostEqual(detail['projected_p_mm'], 20)
        return plain['coupled_mm'], detail

    def test_jog_and_split(self):
        extra = [seg(2, -.06, .34, 0, .4), seg(2, -2, .34, -.06, .34)]
        a, whole = self.check([self.p, self.n] + extra)
        b, split = self.check([self.p, seg(2, 0, .4, 1, .4), seg(2, 1, .4, 20, .4)] + extra)
        self.assertEqual((a, b), (0, 19))
        self.assertTrue(whole['spans'][0]['kicad_hits'][0]['same_pair'])
        self.assertAlmostEqual(whole['clear_p_mm'], split['clear_p_mm'])
        self.assertTrue(19.95 < whole['clear_p_mm'] < 20.)

    def test_obstacle_away_from_probe(self):
        _, row = self.check([self.p, self.n, seg(3, 10, -1, 10, 1, .1)])
        self.assertAlmostEqual(row['blocked_p_mm'], .1)
        _, row = self.check([self.p, self.n, seg(3, 0, .2, 20, .2, .1)])
        self.assertAlmostEqual(row['clear_p_mm'], 0.)

    def test_slot(self):
        hole = Pad('J', '1', 125, 105.2, 0, 0, .4, 2, 'oval', ['*.Cu'], 3, 'Hole',
                   pad_type='np_thru_hole', drill=2, drill_w=.4, drill_h=2)
        self.board.pads_by_net = {3: [hole]}
        _, row = self.check([self.p, self.n])
        self.assertAlmostEqual(row['blocked_p_mm'], .4)

    def test_nearly_parallel(self):
        others = [seg(2, 0, .4, 20, .403), seg(3, 10, .371, 20, .371, .1)]
        _, a = self.check([self.p] + others)
        _, b = self.check([seg(1, 20, 0, 0, 0)] + others)
        self.assertAlmostEqual(a['clear_p_mm'], b['clear_p_mm'], places=5)


if __name__ == '__main__':
    unittest.main()
