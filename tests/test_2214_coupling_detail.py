"""Parity is unchanged. The optional obstruction report clips the gap.
check_drc --coupling-detail puts it on the uncoupled row and changes no row;
under the row it says what KiCad's test counts and rejects, in figures that
add up to the row's own coupled length."""
import json
import os
import re
import shutil
import sys
import unittest
import uuid
import warnings
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import mock
from test_1630_pair_class_one_gap import build, ROOT
import check_drc
import net_queries
import test_1303_pair_copper_grade as t1303
from kicad_parser import parse_kicad_pcb, Pad
from net_queries import diff_pair_coupling
from run_utils import check as run_check, tool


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


UNC = ('(version 1)\n(rule "unc"{} (condition "A.inDiffPair(\'*\')")\n'
       ' (constraint diff_pair_uncoupled (max {})))\n')
# test_jog_and_split's pair, each member led to its pad on J1 and J2 so that
# check_drc grades it: P, and N with its approach, its jog and its split.
P = [(-5, 9.75), (-7, -1), (0, 0), (20, 0), (27, -1), (25, 9.75)]
N = [(-5, 10.25), (-3, 11.5), (-2, .34), (-.06, .34), (0, .4), (1, .4), (20, .4),
     (21, 11.5), (25, 10.25)]
APPROACH = '00000000-0000-0000-0000-200000000002'            # N's (-2, .34)-(-.06, .34)
RULE = "    .kicad_dru rule 'unc', gap window [0.09, None] (KiCad: " \
       "diff_pair_uncoupled_length_too_long)"
TOTALS = re.compile(
    r"    Coupling detail: ([\d.]+)mm of .+ faces .+ at a gap KiCad's test admits; it counts "
    r"([\d.]+)mm of that as coupled(?:, and ([\d.]+)mm again through a second .+ track,)? and "
    r"rejects ([\d.]+)mm that no counted stretch covers, ([\d.]+)mm of it across a gap clear "
    r"of other copper")
STRETCH = re.compile(r"      (?:\S+ \(.+\), gap [\d.]+mm: ([\d.]+)mm rejected, .+ on the tested "
                     r"cross-section .+|\.\.\. and \d+ more rejected stretch\(es\), ([\d.]+)mm "
                     r"\(--json lists every one\))")


def pair_board(d, p, n, rule=UNC.format('', '1mm')):
    """build()'s board with the pair's tracks, under an uncoupled rule."""
    path = build(d, False)
    tracks = ''.join(
        f'  (segment (start {x+115:.2f} {y+105:.2f}) (end {u+115:.2f} {v+105:.2f})'
        f' (width 0.16) (layer "F.Cu") (net {net})'
        f' (uuid "00000000-0000-0000-0000-{net}{i:011d}"))\n'
        for net, pts in ((1, p), (2, n)) for i, ((x, y), (u, v)) in enumerate(zip(pts, pts[1:])))
    with open(path, encoding='utf-8') as f:
        text = f.read()
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text[:text.rindex(')')] + tracks + ')\n')
    with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
        f.write(rule)
    return path


def serpentine(legs, run, pitch):
    """A length-tuned pair: `legs` runs of `run` mm, `pitch` apart, N beside P."""
    p, n = [(-5, 9.75), (-7, -1)], [(-5, 10.25), (-3, 11.5), (-3, 1.4), (-1, .4)]
    for i in range(legs):
        y, far = i * pitch, i * pitch + pitch / 2 + .2
        if i % 2 == 0:
            p += [(0, y), (run, y)] + [(run + 1.2, far)] * (i < legs - 1)
            n += [(0, y + .4), (run, y + .4)] + [(run + .6, far)] * (i < legs - 1)
        else:
            p += [(run, y + .4), (0, y + .4)] + [(-.6, far)] * (i < legs - 1)
            n += [(run, y), (0, y)] + [(-1.2, far)] * (i < legs - 1)
    return (p + [(27, y), (27, 9), (25, 9.75)],
            n + [(26.3, y + .4), (26.3, 11), (25, 10.25)])


def ruled(d, board):
    """A tracked board and its project in `d`, under an uncoupled rule."""
    path = os.path.join(d, os.path.basename(board))
    for ext in ('pcb', 'pro'):
        shutil.copy(os.path.join(ROOT, board)[:-3] + ext, path[:-3] + ext)
    with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
        f.write(UNC.format('', '0.01mm'))
    return path


def rows(path, **flags):
    """check_drc's diff-pair-uncoupled rows of a board, in process, by P net."""
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', ResourceWarning)         # run_drc's own reads
        return {v['net1']: v for v in check_drc.run_drc(
            path, .15, quiet=True, print_summary=False, **flags)
            if v['type'] == 'diff-pair-uncoupled'}


class Report(unittest.TestCase):
    """The detail on check_drc's own listing and --json."""

    def drc(self, path, *flags, **verdict):
        r = run_check([sys.executable, '-X', 'utf8', tool('check_drc.py'), path,
                       '--json', path + '.json', *flags],
                      **(verdict or dict(refuse='DIFF-PAIR-UNCOUPLED violations (1)', code=1)))
        with open(path + '.json', encoding='utf-8') as f:
            return [l for l in r.stdout.splitlines() if not l.startswith('CMD:')], json.load(f)

    def test_row_detail(self):
        for split, coupled in ((False, 0), (True, 19)):
            with TemporaryDirectory() as d:
                path = pair_board(d, P, N if split else N[:5] + N[6:])
                said, plain = self.drc(path)
                shown, doc = self.drc(path, '--coupling-detail')
                window = plain['items'][0]['gap_window']
                api = diff_pair_coupling(parse_kicad_pcb(path), 1, 2, *window,
                                         diagnostics=True)['obstruction_detail']
            row, = doc['items']
            self.assertIn('obstruction_detail', row)
            detail = row.pop('obstruction_detail')
            # the same document without it: rows, counts, accepted, and no key
            self.assertEqual(doc, plain)
            self.assertEqual(detail['spans'][0]['kicad_hits'], [dict(
                kind='seg', net='/X_N', net_id=2, uuid=APPROACH, ref=None, same_pair=True,
                shares_endpoint=False)])
            named = {o.pop('net') for s in detail['spans']
                     for o in s['kicad_hits'] + s['blocked_intervals']}
            self.assertEqual(named, {'/X_N'})
            # what the API returns for the pair
            self.assertEqual(detail, json.loads(json.dumps(api)))
            # the listing is the plain one with the detail under the row
            at = said.index(RULE) + 1
            self.assertEqual(shown, said[:at] + [
                "    Coupling detail: 20.0000mm of /X_P faces /X_N at a gap KiCad's test "
                f"admits; it counts {coupled:.4f}mm of that as coupled and rejects "
                f"{20 - coupled:.4f}mm that no counted stretch covers, "
                f"{19.9669 - coupled:.4f}mm of it across a gap clear of other copper",
                f"      F.Cu (115.00,105.00)-({135 - coupled:.2f},105.00), gap 0.2400mm: "
                f"{20 - coupled:.4f}mm rejected, Seg:/X_N on the tested cross-section "
                "(115.00,105.40)-(115.00,105.00)"] + said[at:])

    def test_warning_row(self):
        with TemporaryDirectory() as d:
            path = pair_board(d, P, N, UNC.format(' (severity warning)', '1mm'))
            shown, doc = self.drc(path, '--coupling-detail', accept=True)
        row, = doc['items']
        self.assertEqual((row['accepted'], 'obstruction_detail' in row),
                         ('severity-warning', True))
        self.assertEqual([l for l in shown if 'diff-pair-uncoupled' in l or 'Coupling' in l], [
            "  SEVERITY WARNING: 1 finding(s) the board's own severities make warnings in "
            "KiCad -- reported, not counted: diff-pair-uncoupled x1 (rule 'unc')",
            "    diff-pair-uncoupled /X_P <-> /X_N [rule 'unc']"])


class Rows(unittest.TestCase):
    """test_1303's fixture and rules (ten pairs: nine graded, five rows), and
    eight pairs more, graded in process."""
    nth = 10 ** 6

    @classmethod
    def uid(cls):
        cls.nth += 1
        return str(uuid.UUID(int=cls.nth))

    @classmethod
    def track(cls, net, *pts, w=.1):
        return ''.join(
            f'\t(segment (start {x} {y}) (end {u} {v}) (width {w}) (layer "F.Cu")'
            f' (net "{net}") (uuid "{cls.uid()}"))\n' for (x, y), (u, v) in zip(pts, pts[1:]))

    @classmethod
    def pad(cls, ref, x, y, net=''):
        return (f'\t(footprint "TP" (layer "F.Cu") (uuid "{cls.uid()}") (at {x} {y})\n'
                f'\t\t(property "Reference" "{ref}" (at 0 -1 0) (layer "F.Fab")'
                f' (uuid "{cls.uid()}") (effects (font (size 0.5 0.5) (thickness 0.1))))\n'
                f'\t\t(pad "1" smd rect (at 0 0) (size 0.1 0.1) (layers "F.Cu" "F.Mask")'
                + f' (net "{net}")' * bool(net) + f' (uuid "{cls.uid()}"))\n\t)\n')

    @classmethod
    def pair(cls, name, p, n, *more):
        """A pair's tracks, a pad at each end of each member, and more copper."""
        return (cls.track(f'{name}_P', *p) + cls.track(f'{name}_N', *n) + ''.join(more)
                + ''.join(cls.pad(f'{name}{i}', *pts[k], f'{name}_{m}')
                          for i, (m, pts, k) in enumerate((('P', p, 0), ('P', p, -1),
                                                           ('N', n, 0), ('N', n, -1)))))

    @classmethod
    def setUpClass(cls):
        gndx = lambda *pts, w=.1: cls.track('GNDX', *pts, w=w)
        more = (
            # G: two GNDX tracks, a GNDX pad and a pad with no net on the line KiCad tests
            cls.pair('G', [(30, 20), (40, 20)], [(30, 21), (40, 21)],
                     gndx((29.8, 20.3), (30.2, 20.3)), gndx((29.8, 20.45), (30.2, 20.45)),
                     cls.pad('X1', 30, 20.6, 'GNDX'), cls.pad('X2', 30, 20.8))
            # C: N in seven tracks and a GNDX track along the gap: seven rejected stretches
            + cls.pair('C', [(30, 25), (37, 25)],
                       [(x, 26) for x in (30, 30.7, 31.7, 32.3, 33.8, 34.4, 36.4, 37)],
                       gndx((29.9, 25.5), (37.1, 25.5)))
            # A: N's run laid twice, and 3 mm of N alone
            + cls.pair('A', [(30, 28), (40, 28)], [(30, 28.2), (40, 28.2), (43, 28.2)],
                       cls.track('A_N', (30, 28.2), (40, 28.2)))
            # F: P in two tracks, each facing a far N run (written first) and a near
            # one, and a GNDX track on the line KiCad tests for the second and the near
            + cls.pair('F', [(10, 15), (15, 15), (20, 15)],
                       [(10, 16.5), (20, 16.5), (20.6, 15.9), (20, 15.3), (10, 15.3)],
                       gndx((14.9, 15.15), (15.1, 15.15), w=.04))
            # E: one P track facing N for 4 mm, alone for 2 mm, then facing N for 4 mm
            # with a GNDX track on the line KiCad tests there
            + cls.pair('E', [(30, 31), (40, 31)],
                       [(30, 31.2), (34, 31.2), (35, 32), (36, 31.2), (40, 31.2)],
                       gndx((35.9, 31.1), (36.1, 31.1), w=.04))
            # H: the near N run starts 1 mm into P and is counted; a far N track faces
            # all of P and is rejected for N's own approach on the line KiCad tests
            + cls.pair('H', [(30, 16), (40, 16)], [(29.6, 16.9), (31, 16.2), (40, 16.2)],
                       cls.track('H_N', (30, 17.5), (40, 17.5)))
            # J: six tracks of five nets on the line KiCad tests
            + cls.pair('J', [(22, 22), (28, 22)], [(22, 23), (28, 23)], *(
                cls.track(net, (21.9, y), (22.1, y), w=.04) for net, y in (
                    ('Q1', 22.2), ('Q2', 22.3), ('Q3', 22.4), ('Q4', 22.5), ('Q5', 22.6),
                    ('Q5', 22.7))))
            # Y: GNDX along the whole gap to the near N run; a second N track on P's other
            # side across a clear gap, with a GNDX track on the line KiCad tests for it
            + cls.pair('Y', [(22, 26), (28, 26)], [(22, 26.3), (28, 26.3)],
                       gndx((21.9, 26.15), (28.1, 26.15), w=.04),
                       cls.track('Y_N', (22, 24.6), (28, 24.6)),
                       gndx((21.9, 25.3), (22.1, 25.3), w=.04)))
        text = t1303.fixture_text()
        asked, measure = [], net_queries.diff_pair_coupling

        def spy(*a, **k):
            asked.append(k.get('diagnostics', False))
            return measure(*a, **k)
        with TemporaryDirectory() as d, \
                mock.patch.object(net_queries, 'diff_pair_coupling', spy):
            path = os.path.join(d, 'x.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(text[:text.rindex(')')] + more + ')\n')
            with open(path[:-3] + 'dru', 'w', encoding='utf-8') as f:
                f.write(t1303.DRU)
            rows(path)
            cls.asked_plain = asked[:]
            cls.rows = rows(path, coupling_detail=True)
            cls.asked = asked[len(cls.asked_plain):]

    def lines(self, pair):
        return check_drc.coupling_detail_lines(self.rows[f'{pair}_P'])

    def test_measured_for_the_rows_only(self):
        self.assertEqual(self.asked_plain, [False] * 17)
        # each of the 17 pairs graded as before; the 13 rows measured again, with the detail
        self.assertEqual((''.join(sorted(r[0] for r in self.rows)), self.asked.count(False),
                          self.asked.count(True)), ('ABCEFGHJKOVWY', 17, 13))

    def test_own_window(self):
        # W's gap of 0.4 is outside its own window, [0.05, 0.15]: nothing faces
        detail = self.rows['W_P']['obstruction_detail']
        self.assertEqual((self.rows['W_P']['gap_window'], detail['projected_p_mm'],
                          detail['spans']), ([.05, .15], 0, []))

    def test_obstacles_named(self):
        self.assertEqual(self.lines('V')[1:], [
            "      F.Cu (10.00,40.00)-(20.00,40.00), gap 0.9000mm: 10.0000mm rejected, "
            "Via:GNDX on the tested cross-section (10.00,41.00)-(10.00,40.00)"])
        self.assertEqual(self.lines('G')[1:], [
            "      F.Cu (30.00,20.00)-(40.00,20.00), gap 0.9000mm: 10.0000mm rejected, "
            "Seg:GNDX x2, Pad:GNDX (X1.1), Pad:net_0 (X2.1) on the tested cross-section "
            "(30.00,21.00)-(30.00,20.00)"])

    def test_cap(self):
        self.assertEqual(self.lines('C')[1:], [
            f"      F.Cu ({a:.2f},25.00)-({b:.2f},25.00), gap 0.9000mm: {b - a:.4f}mm rejected, "
            f"Seg:GNDX on the tested cross-section ({a:.2f},26.00)-({a:.2f},25.00)"
            for a, b in ((34.4, 36.4), (32.3, 33.8), (30.7, 31.7), (30, 30.7), (31.7, 32.3))] + [
            "      ... and 2 more rejected stretch(es), 1.2000mm (--json lists every one)"])

    def test_counted_again(self):
        # the row's coupled 20 mm is 10 mm of P copper, counted through each of the two
        self.assertEqual((self.rows['A_P']['coupled_mm'], self.lines('A')), (20, [
            "    Coupling detail: 10.0000mm of A_P faces A_N at a gap KiCad's test admits; "
            "it counts 10.0000mm of that as coupled, and 10.0000mm again through a second "
            "A_N track, and rejects 0.0000mm that no counted stretch covers, 0.0000mm of it "
            "across a gap clear of other copper"]))

    def test_nearest_n(self):
        # the first P track is counted through the near run: its far stretch costs
        # nothing. The second is rejected through both: the near run's is listed.
        spans = self.rows['F_P']['obstruction_detail']['spans']
        self.assertEqual(([bool(s['kicad_hits']) for s in spans], self.lines('F')[1:]), (
            [True, False, True, True],
            ["      F.Cu (15.00,15.00)-(20.00,15.00), gap 0.2000mm: 5.0000mm rejected, "
             "Seg:GNDX on the tested cross-section (15.00,15.30)-(15.00,15.00)"]))

    def test_piece_of_a_stretch(self):
        # the far candidate is 10 mm; the 9 mm the near run counts are no part of the line
        self.assertEqual(self.lines('H')[1:], [
            "      F.Cu (30.00,16.00)-(31.00,16.00), gap 1.4000mm: 1.0000mm rejected, "
            "Seg:H_N on the tested cross-section (30.00,17.50)-(30.00,16.00)"])

    def test_obstacles_bounded(self):
        self.assertEqual(self.lines('J')[1:], [
            "      F.Cu (22.00,22.00)-(28.00,22.00), gap 0.9000mm: 6.0000mm rejected, "
            "Seg:Q1, Seg:Q2, Seg:Q3, Seg:Q4 and 2 more (--json) on the tested cross-section "
            "(22.00,23.00)-(22.00,22.00)"])

    def test_clear_in_its_own_gap(self):
        # the stretch is charged to the near run, whose gap GNDX fills: none of it is
        # clear, whatever the gap to the track on the other side
        self.assertEqual(self.lines('Y'), [
            "    Coupling detail: 6.0000mm of Y_P faces Y_N at a gap KiCad's test admits; it "
            "counts 0.0000mm of that as coupled and rejects 6.0000mm that no counted stretch "
            "covers, 0.0000mm of it across a gap clear of other copper",
            "      F.Cu (22.00,26.00)-(28.00,26.00), gap 0.2000mm: 6.0000mm rejected, "
            "Seg:GNDX on the tested cross-section (22.00,26.30)-(22.00,26.00)"])

    def test_counted_before(self):
        # the counted 4 mm and the 2 mm that face nothing are no part of the rejected stretch
        self.assertEqual(self.lines('E')[1:], [
            "      F.Cu (36.00,31.00)-(40.00,31.00), gap 0.1000mm: 4.0000mm rejected, "
            "Seg:GNDX on the tested cross-section (36.00,31.20)-(36.00,31.00)"])


class Sums(unittest.TestCase):
    """Every length under a row is P copper, so the figures add up:
    facing = counted + rejected, and the row's coupled = counted + counted again."""
    CASES = (       # board, P net, coupled, facing, counted, rejected, stretches, candidates,
        #             KiCad's own sum of the rejected candidates
        (lambda d: pair_board(d, P, N[:5] + N[6:]), '/X_P', 0, 20, 0, 20, 1, 1, 20),
        (lambda d: pair_board(d, P, N), '/X_P', 19, 20, 19, 1, 1, 2, 1),
        (lambda d: pair_board(d, *serpentine(5, 20, 1.2)), '/X_P',
         115.8689, 116.2689, 115.8689, .4, 1, 36, 404.2),
        (lambda d: pair_board(d, *serpentine(9, 8, 1)), '/X_P',
         90.9, 92.8652, 90.9, 1.9652, 4, 87, 578.5652),
        (lambda d: ruled(d, 'awx/fb_t2q_human.kicad_pcb'), '/DDR3 16x1/SDQS1P',
         15.4756, 17.0015, 15.4756, 1.5259, 10, 38, 6.3853),
        (lambda d: ruled(d, 'tests/fixtures/1798/csi_d0_clk_routed.kicad_pcb'), 'CSI_CLK_P',
         19.9096, 20.3159, 19.9096, .4063, 4, 22, 6.1323))

    def test_sums(self):
        for (board, net, coupled, facing, counted, rejected, stretches, candidates,
             kicad_rejected) in self.CASES:
            with self.subTest(net=net, coupled=coupled), TemporaryDirectory() as d:
                row = rows(board(d), coupling_detail=True)[net]
                detail = row['obstruction_detail']
                lost = [i['from_p_start_mm'] for s in detail['spans']
                        for i in s['uncounted_intervals']]
                # KiCad's own sums of the candidates it rejects and of those it counts
                self.assertEqual(round(detail['rejected_kicad_mm'], 4), kicad_rejected)
                self.assertEqual(round(detail['counted_kicad_mm'], 4), row['coupled_mm'])
                # the same copper as a union along P
                self.assertAlmostEqual(detail['counted_p_mm'] + detail['uncounted_p_mm'],
                                       detail['projected_p_mm'], places=9)
                self.assertAlmostEqual(sum(b - a for a, b in lost), detail['uncounted_p_mm'],
                                       places=9)
                # the same on the console, in its own figures to their four decimals
                lines = check_drc.coupling_detail_lines(row)
                said = [float(x or 0) for x in TOTALS.fullmatch(lines[0]).groups()]
                listed = [float(a or b) for a, b in (STRETCH.fullmatch(l).groups()
                                                     for l in lines[1:])]
                self.assertAlmostEqual(said[1] + said[3], said[0], delta=.00015)
                self.assertAlmostEqual(said[1] + said[2], row['coupled_mm'], delta=.00015)
                self.assertLessEqual(said[4], said[3])
                self.assertAlmostEqual(sum(listed), said[3], delta=.00035)
                # and the figures themselves
                self.assertEqual([row['coupled_mm']] + said[:4],
                                 [coupled, facing, counted, 0, rejected])
                self.assertEqual((len(lost), len(detail['spans']), len(listed)), (
                    stretches, candidates,
                    min(stretches, check_drc.COUPLING_DETAIL_MAX_STRETCHES + 1)))


if __name__ == '__main__':
    unittest.main()
