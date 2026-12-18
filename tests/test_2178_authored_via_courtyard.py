"""#2178. Use the authored via rules at the measured footprint positions."""
from pathlib import Path
import tempfile

from test_1627_authored_rule_floors import build, fab_floor_integrity, kept, ring
from fix_kicad_drc_settings import size_values_below_authored

RULE = """(rule "local" (condition "A.Type == 'Via' && A.insideCourtyard('A1')")
    (constraint annular_width (min 0.07mm))
    (constraint via_diameter (min 0.32mm))
    (constraint hole_size (min 0.18mm)))"""


def _board(d, name, x, vias, rule=None):
    board = Path(build(str(Path(d) / (name + '.kicad_pcb')), vias, rule))
    text = board.read_text(encoding='utf-8')
    court = ('(fp_rect (start -1 -1) (end 11 1) (stroke (width 0.05) (type solid)) '
             '(fill none) (layer "F.CrtYd"))')
    assert text.count('(at 110 106)') == 1
    text = text.replace('(at 110 106)', f'(at {x} 106)')
    board.write_text(text.replace('(attr smd)', '(attr smd) ' + court, 1), encoding='utf-8')
    return str(board)


def test_moved_courtyard():
    # A1's right edge moves between x=119 and x=121. The ring at x=120
    # measures 0.075 mm against 0.13 globally and 0.07 in A1's courtyard.
    with tempfile.TemporaryDirectory() as d:
        for x, covered in ((108, False), (110, True)):
            authored = _board(d, 'original', 218 - x, [], RULE)
            routed = _board(d, 'routed', x, [1])
            r = fab_floor_integrity(routed, authored, hole_grader=lambda *_: {'count': 0})
            if covered:
                assert ring(r) is None and kept(r)['held_by_rule'] == 1, r
                assert kept(r)['rules'] == ['local']
            else:
                assert ring(r)['violations'] == 1 and kept(r) is None, r


def test_via_sizes_share_membership():
    with tempfile.TemporaryDirectory() as d:
        authored = _board(d, 'original', 110, [], RULE)
        routed = _board(d, 'routed', 110, [1, 2])  # only /SIG is inside
        floors = {'min_via_annular_width': 0.13, 'min_via_diameter': 0.4,
                  'min_via_drill': 0.25, 'min_through_hole_diameter': 0.25}
        values = size_values_below_authored(routed, floors, authored)
        for key in floors:
            row = values[key]
            assert len(row['below']) == 1 and row['held_by_rule'] == 1, (key, row)
            assert row['rules'] == ['local'], (key, row)


TRACK_RULE = """(rule "local_tw" (condition "A.Type == 'Track' && A.insideCourtyard('A1')")
    (constraint track_width (min 0.08mm)))"""


def test_track_width_by_courtyard():
    # A 0.1 mm track: below the 0.15 Board Setup minimum, above the 0.08 a
    # courtyard rule allows. Inside A1's courtyard it is held by the rule (as
    # check_drc and KiCad grade it); outside it is below.
    with tempfile.TemporaryDirectory() as d:
        authored = _board(d, 'original', 110, [], TRACK_RULE)
        for x0, covered in ((112, True), (124, False)):
            routed = _board(d, 'routed', 110, [])
            text = Path(routed).read_text(encoding='utf-8').rstrip()
            assert text.endswith(')')
            seg = (f'  (segment (start {x0} 106) (end {x0 + 4} 106) (width 0.1) '
                   '(layer "F.Cu") (net 1) '
                   '(uuid "00000000-0000-0000-0000-0000000000aa"))\n')
            Path(routed).write_text(text[:-1] + seg + ')\n', encoding='utf-8')
            row = size_values_below_authored(
                routed, {'min_track_width': 0.15}, authored)['min_track_width']
            if covered:
                assert row['below'] == [] and row['held_by_rule'] == 1, row
                assert row['rules'] == ['local_tw'], row
            else:
                assert row['below'] == [0.1] and row['held_by_rule'] == 0, row


if __name__ == '__main__':
    test_moved_courtyard()
    test_via_sizes_share_membership()
    test_track_width_by_courtyard()
    print('ALL PASS')
