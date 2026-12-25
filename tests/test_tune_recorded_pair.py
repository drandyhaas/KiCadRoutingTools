"""Small final-copper skew changes must preserve independent member limits."""
from collections import Counter
import json
from pathlib import Path
import sys
import tempfile
from unittest.mock import patch

from test_1799_ac_chain_graded import ROOT, graded, tool

sys.path.insert(0, str(Path(ROOT) / 'py_tools'))
from kicad_oracle import find_kicad_cli
from kicad_parser import parse_kicad_pcb
from tool_records import effective_namespace
import tune_recorded_pair
from tune_recorded_pair import INTRA_KEY, kicad_rows, measure, native, paths, run, tune

KEY = 'ac-chain:DPA+DPB'


def fixture(d, y=15, pad=.6, bump=18):
    """Fixed copper so the test is independent of route_diff's matching.
    The N legs run along `y`, and DPB_N leaves it at x = `bump`."""
    from kicad_writer import generate_segment_sexpr
    board = Path(d) / 'control.kicad_pcb'
    names = ['DPA_P', 'DPA_N', 'DPB_P', 'DPB_N']
    blocks = ['(kicad_pcb (version 20241229) (generator "pcbnew")',
              '(general (thickness 1.6)) (paper "A4")',
              '(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))',
              '(setup (pad_to_mask_clearance 0))',
              '(gr_rect (start 0 0) (end 30 24) (stroke (width 0.05) (type solid)) '
              '(fill none) (layer "Edge.Cuts"))']
    blocks += [f'(net {i} "{name}")' for i, name in enumerate(names, 1)]
    for ref, pins in [('J1', [(5, 10, 1), (5, y, 2)]), ('J2', [(24, 10, 3), (24, y, 4)]),
                      ('C1', [(13, 10, 1), (15, 10, 3)]), ('C2', [(13, y, 2), (15, y, 4)])]:
        blocks.append(f'(footprint "Test:{ref}" (layer "F.Cu") (at 0 0) '
                      f'(property "Reference" "{ref}" (at 0 0) (layer "F.SilkS") (hide yes) '
                      '(effects (font (size 1 1) (thickness 0.15)))) (attr smd)')
        for k, (x, at, nid) in enumerate(pins, 1):
            blocks.append(f'(pad "{k}" smd rect (at {x} {at}) (size {pad} {pad}) '
                          f'(layers "F.Cu") (net {nid} "{names[nid-1]}"))')
        blocks.append(')')
    for nid, points in enumerate([[(5, 10), (13, 10)], [(5, y), (13, y)],
                                  [(15, 10), (24, 10)],
                                  [(15, y), (bump, y), (bump + .6, y + .6),
                                   (bump + 2.6, y + .6), (bump + 3.2, y), (24, y)]], 1):
        for a, b in zip(points, points[1:]):
            blocks.append(generate_segment_sexpr(a, b, .2, 'F.Cu', nid))
    board.write_text('\n'.join(blocks) + '\n)\n')
    records = {KEY: dict(p_nets=names[::2], n_nets=names[1::2],
                         bridges=['C1', 'C2'], tolerance_mm=.05)}
    board.with_suffix('.kicad_pro').write_text(json.dumps({
        'board': {'design_settings': {'rules': {'min_clearance': .2}}},
        'kicad_routing_tools': {INTRA_KEY: records}}))
    return board, records


def crowded(d, extra, dru=None):
    """The fixture with more copper of nets outside the chain."""
    path, records = fixture(d)
    text = path.read_text().replace('(net 4 "DPB_N")', '(net 4 "DPB_N")\n(net 5 "OTHER")\n'
                                    '(net 6 "NEAR")\n(net 7 "OPEN")', 1)
    path.write_text(text[:text.rindex(')')] + '\n'.join(extra) + '\n)')
    if dru:
        path.with_suffix('.kicad_dru').write_text(dru)
    return path, records


def coupled(d, clearance, **where):
    """The fixture with each pair coupled at 0.15 mm, its class's pair gap."""
    path, records = fixture(d, y=10.35, pad=.2, **where)
    path.with_suffix('.kicad_pro').write_text(json.dumps({
        'net_settings': {'classes': [dict(name='Default', clearance=clearance,
                                          diff_pair_gap=.15)]},
        'kicad_routing_tools': {INTRA_KEY: records}}))
    return path, records


def graded_runs(fn):
    """fn's result, and how many boards it had check_drc grade."""
    seen = []
    real = tune_recorded_pair.findings
    with patch('tune_recorded_pair.findings', side_effect=lambda p: seen.append(p) or real(p)):
        return fn(), len(seen)


def jog_side(path, net):
    pcb = parse_kicad_pcb(str(path))
    nid = next(i for i, n in pcb.nets.items() if n.name == net)
    ys = [y for s in pcb.segments if s.net_id == nid for y in (s.start_y, s.end_y)]
    return round(min(ys), 3), round(max(ys), 3)


def refused(fn, message):
    try:
        fn()
    except ValueError as exc:
        assert message in str(exc), exc
    else:
        raise AssertionError(f'expected refusal: {message}')


def test_recover():
    with tempfile.TemporaryDirectory() as d:
        path, records = fixture(d)
        pcb = parse_kicad_pcb(str(path))
        assert abs(measure(pcb, KEY, records[KEY])) > .4
        path.with_suffix('.kicad_dru').write_text('(version 1)\n')
        keep = {f.suffix: f.read_bytes() for f in Path(d).glob('control.kicad_*')}
        dst = Path(d) / 'corrected'
        if find_kicad_cli():
            run(path, dst, [KEY])
            result = dst / path.name
            assert effective_namespace(str(result))[INTRA_KEY] == records
            assert abs(measure(parse_kicad_pcb(str(result)), KEY, records[KEY])) <= .05
            assert result.with_suffix('.kicad_dru').read_bytes() == keep['.kicad_dru']
            assert 'NO DRC VIOLATIONS' in graded(tool('check_drc.py'), str(result))
            assert 'ALL NETS FULLY CONNECTED' in graded(tool('check_connected.py'), str(result))
            refused(lambda: run(result, dst, [KEY]), 'new output directory')
            refused(lambda: run(result, Path(d) / 'again', [KEY]), 'already passes')
        else:
            print('SKIP native integration test (KiCad CLI unavailable)')
        # Failed verification never publishes even a partially tuned board.
        # The search's own KiCad report is stubbed: this row needs no KiCad.
        with patch('tune_recorded_pair.verify', side_effect=ValueError('bad fill')), \
                patch('tune_recorded_pair.native', return_value=Counter()):
            bad = Path(d) / 'bad'
            refused(lambda: run(path, bad, [KEY]), 'bad fill')
            assert not bad.exists()
        assert keep == {ext: path.with_suffix(ext).read_bytes() for ext in keep}


def test_protection():
    with tempfile.TemporaryDirectory() as d:
        path, records = fixture(d)
        pcb = parse_kicad_pcb(str(path))
        dst = Path(d) / 'attempt.kicad_pcb'
        changed = tune(path, dst, KEY, records)
        assert changed in records[KEY]['p_nets']
        # Protect the leg that would otherwise receive the jog. Set the
        # limit between its current skew and the proposed one.
        mate = changed[:-1] + 'N'
        member = dict(n=mate)
        old = abs(measure(pcb, changed, member))
        new = abs(measure(parse_kicad_pcb(str(dst)), changed, member))
        assert new > old, (old, new)
        member['tolerance_mm'] = (old + new) / 2
        different = tune(path, dst, KEY, {**records, changed: member})
        assert different != changed
        assert abs(measure(parse_kicad_pcb(str(dst)), changed, member)) == old
        with patch('tune_recorded_pair.is_immutable_copper', return_value=True):
            refused(lambda: tune(path, dst, KEY, records), 'no eligible correction')
        refused(lambda: paths(KEY, dict(records[KEY], pads={})), 'incomplete')


def test_named_and_protected_tracks():
    from kicad_writer import generate_segment_sexpr
    from tune_recorded_pair import plain_tracks
    with tempfile.TemporaryDirectory() as d:
        path, records = fixture(d)
        dst = Path(d) / 'attempt.kicad_pcb'
        text = path.read_text()
        offsets = plain_tracks(text)
        assert len(offsets) == 8
        uid, (lo, hi) = next(iter(offsets.items()))
        # Neither an exposed trace nor a segment referenced by a group
        # can safely be replaced by plain copper with fresh IDs.
        block = text[lo:hi]
        exposed = block.replace('(layer "F.Cu")', '(layers "F.Cu" "F.Mask")')
        assert uid not in plain_tracks(text + f'(group "hold" (members "{uid}"))')
        path.write_text(text[:lo] + exposed + text[hi:])
        assert tune(path, dst, KEY, records) == 'DPB_P'
        assert exposed in dst.read_text()

        # A longer connected branch on each leg changes total copper
        # equally. The actual pin-to-pin paths must gain the target delta.
        stubs = [generate_segment_sexpr((5, y), (5, end), .2, 'F.Cu', i)
                 for i, y, end in [(1, 10, 1.5), (2, 15, 23.5)]]
        path.write_text(text[:text.rindex(')')] + '\n'.join(stubs) + '\n)')
        tune(path, dst, KEY, records)
        assert all(stub in dst.read_text() for stub in stubs)
        pads = {'DPA_P': ['J1.1', 'C1.1'], 'DPA_N': ['J1.2', 'C2.1'],
                'DPB_P': ['C1.2', 'J2.1'], 'DPB_N': ['C2.2', 'J2.2']}
        named = {KEY: dict(records[KEY], pads=pads)}
        assert abs(measure(parse_kicad_pcb(str(dst)), KEY, named[KEY])) < .001
        path.write_text(text[:text.rindex(')')] + stubs[0] + '\n)')
        project = path.with_suffix('.kicad_pro')
        doc = json.loads(project.read_text())
        doc['kicad_routing_tools'][INTRA_KEY] = named
        project.write_text(json.dumps(doc))
        tune(path, dst, KEY, named)
        assert abs(measure(parse_kicad_pcb(str(dst)), KEY, named[KEY])) < .001
        refused(lambda: paths(KEY, dict(named[KEY], pads={**pads, 'DPA_P': None})), 'incomplete')
        refused(lambda: paths('DPA_P', dict(n='DPA_N', lane={})), 'incomplete')


def test_each_position_is_graded():
    from kicad_writer import generate_segment_sexpr
    with tempfile.TemporaryDirectory() as d:
        dst = Path(d) / 'attempt.kicad_pcb'
        # DPA_P runs along y = 10 and the first jog tried turns to y = 9.4.
        # Another net's track leaves that jog 0.15 mm, under the board's
        # 0.2 mm clearance, and the jog to the other side is clear. The
        # positions that keep the clearance go first, so the first one
        # graded is the clear one.
        near = [generate_segment_sexpr((7, 9.05), (11, 9.05), .2, 'F.Cu', 5)]
        path, records = crowded(d, near)
        net, runs = graded_runs(lambda: tune(path, dst, KEY, records))
        assert (net, runs) == ('DPA_P', 2), (net, runs)
        assert jog_side(dst, net) == (10, 10.6), jog_side(dst, net)

        # With a project that cannot be read, or none, check_drc grades at
        # 0.2 mm, and so does the order.
        project = path.with_suffix('.kicad_pro')
        for text in ('{"board": ', None):
            project.write_text(text) if text else project.unlink()
            net, runs = graded_runs(lambda: tune(path, dst, KEY, records))
            assert (net, runs) == ('DPA_P', 2), (text, net, runs)

        # The order follows the project's clearance: at 0.3 mm a track
        # 0.25 mm from the first jog puts the other side first.
        path, records = crowded(d, [
            generate_segment_sexpr((7, 8.95), (11, 8.95), .2, 'F.Cu', 5)])
        doc = json.loads(project.read_text())
        doc['board']['design_settings']['rules']['min_clearance'] = .3
        project.write_text(json.dumps(doc))
        net, runs = graded_runs(lambda: tune(path, dst, KEY, records))
        assert (net, runs) == ('DPA_P', 2), (net, runs)
        assert jog_side(dst, net) == (10, 10.6), jog_side(dst, net)

        # A track 0.15 mm from the jog on each side of DPA_P: none of its 72
        # positions keeps the 0.2 mm clearance, and check_drc would refuse
        # each. The positions that keep it go first over every track, so
        # DPB_P takes the correction before any of those is graded.
        both = near + [generate_segment_sexpr((7, 10.95), (11, 10.95), .2, 'F.Cu', 5)]
        path, records = crowded(d, both)
        net, runs = graded_runs(lambda: tune(path, dst, KEY, records))
        assert (net, runs) == ('DPB_P', 2), (net, runs)

        # A slot 0.1 mm from the first jog: the order reads copper only,
        # so check_drc refuses the position and the next one is taken.
        slot = ('(gr_rect (start 7 8.9) (end 11 9.2) (stroke (width 0.05) (type solid)) '
                '(fill none) (layer "Edge.Cuts"))')
        path, records = crowded(d, [slot])
        net, runs = graded_runs(lambda: tune(path, dst, KEY, records))
        assert (net, runs) == ('DPA_P', 3), (net, runs)
        assert jog_side(dst, net) == (10, 10.6), jog_side(dst, net)

        # A slot 0.05 mm from DPA_P's own track is a finding of the input on
        # that track. Its row would read as new at every position, so the
        # track is passed over and the other member takes the correction.
        path, records = crowded(d, [slot.replace('8.9', '9.5').replace('9.2', '9.85')])
        net, runs = graded_runs(lambda: tune(path, dst, KEY, records))
        assert (net, runs) == ('DPB_P', 2), (net, runs)

        # Pairs coupled at 0.15 mm, their class's pair gap, on a board whose
        # clearance is 1 mm: no position on either member keeps that to its
        # mate. check_drc grades a pair at its gap, so DPA_P takes the jog.
        path, records = coupled(d, 1)
        net, runs = graded_runs(lambda: tune(path, dst, KEY, records))
        assert (net, runs) == ('DPA_P', 2), (net, runs)
        assert jog_side(dst, net) == (9.4, 10), jog_side(dst, net)


def test_rows_that_leave_a_track():
    from kicad_writer import generate_segment_sexpr
    from tune_recorded_pair import plain_tracks, replace
    with tempfile.TemporaryDirectory() as d:
        dst = Path(d) / 'attempt.kicad_pcb'
        # A jog adds the same length wherever it sits on its track, so when
        # a row that reads length alone is all a position adds, the track's
        # other positions are not graded. A pair inside the chain, its P
        # 0.2485 mm short: the jog leaves the chain 0.4971 mm out where it
        # was 0.7456 mm, which is a changed row of the chain. Another net's
        # track 0.15 mm from the jog on one side leaves positions for the
        # second pass, and a track the first pass left is not tried again.
        path, records = crowded(d, [
            generate_segment_sexpr((7, 9.35), (11, 9.35), .2, 'F.Cu', 5)])
        text, pcb = path.read_text(), parse_kicad_pcb(str(path))
        leg = next(s for s in pcb.segments if s.net_id == 2)
        path.write_text(replace(text, pcb, leg, [(5, 15), (8, 15), (8.3, 15.3), (10, 15.3),
                                                 (10.3, 15), (13, 15)], plain_tracks(text)))
        records['DPA_P'] = dict(n='DPA_N', tolerance_mm=.05)
        path.with_suffix('.kicad_pro').write_text(json.dumps(
            {'kicad_routing_tools': {INTRA_KEY: records}}))
        _, runs = graded_runs(lambda: refused(lambda: tune(path, dst, 'DPA_P', records),
                                              'no eligible correction'))
        assert runs == 2, runs

        # A skew or a length rule of the board's own on one half, which only
        # check_drc reads: no position on that half can pass it, and the
        # other member takes the correction.
        for rule in ('skew (max 0.01mm) (within_diff_pairs)', 'length (max 8.2mm)'):
            path, records = crowded(d, [], dru=(
                '(version 1)\n(rule "half" (condition "A.inDiffPair(\'DPA\')")\n'
                f'  (constraint {rule}))\n'))
            net, runs = graded_runs(lambda: tune(path, dst, KEY, records))
            assert (net, runs) == ('DPB_P', 3), (rule, net, runs)

        # An uncoupled-length rule the pair meets is not such a row. The
        # first jog leaves the mate over a new stretch and takes the pair
        # past the rule; the next position lies further along the stretch
        # where the mate has already left, and stays inside it.
        path, _ = coupled(d, .15, bump=16.2)
        path.with_suffix('.kicad_dru').write_text(
            '(version 1)\n(rule "dp" (condition "A.inDiffPair(\'DPB\')")\n'
            '  (constraint diff_pair_gap (min 0.1mm) (opt 0.15mm) (max 0.2mm))\n'
            '  (constraint diff_pair_uncoupled (max 4.56mm)))\n')
        pair = {'DPB_P': dict(n='DPB_N', tolerance_mm=.05)}
        net, runs = graded_runs(lambda: tune(path, dst, 'DPB_P', pair))
        assert (net, runs) == ('DPB_P', 3), (net, runs)


def test_every_check_grades_each_position():
    with tempfile.TemporaryDirectory() as d:
        path, records = fixture(d)
        # KiCad's report, had a pour its only neck under the first jog, and
        # then check_connected's: the position is left for the next one.
        for check in ('native', 'connectivity'):
            seen = []

            def first_refused(board):
                seen.append(jog_side(board, 'DPA_P'))
                return Counter(['{"type": "open"}'] * (seen[-1] == (9.4, 10)))
            with patch('tune_recorded_pair.native', return_value=Counter()), \
                    patch(f'tune_recorded_pair.{check}', side_effect=first_refused):
                run(path, Path(d) / check, [KEY])
            # the input, two positions, then the board to publish and the input
            assert seen == [(10, 10), (9.4, 10), (10, 10.6), (10, 10.6), (10, 10)], (check, seen)


def test_open_connections_are_counted_per_net():
    def report(*opens, errors=()):
        return dict(violations=list(errors), unconnected_items=[dict(
            type='unconnected_items', description='Missing connection between items',
            severity='error', items=[dict(description=text, pos=dict(x=i, y=k), uuid=f'{i}{k}')
                                     for k, text in enumerate(row)])
            for i, row in enumerate(opens)])

    def error(x, uuid, severity='error'):
        return dict(type='clearance', description='Clearance violation', severity=severity,
                    items=[dict(description='Track [/A] on F.Cu, length 1.0000 mm',
                                pos=dict(x=x, y=0), uuid=uuid)])
    one = ['Track [/A] on F.Cu, length 0.1414 mm', 'Via [/A] on F.Cu - B.Cu']
    same = ['Pad 1 [/A] of U1 on F.Cu', 'Track [/A] on B.Cu, length 0.4596 mm']
    other = ['Pad 1 [/B] of U1 on F.Cu', 'Pad 2 [/B] of U2 on F.Cu']
    # KiCad names one open connection through different items from run to
    # run. One more on that net is new, and so is one on another net.
    assert kicad_rows(report(one, other)) == kicad_rows(report(other, same))
    assert sum((kicad_rows(report(one, same)) - kicad_rows(report(one))).values()) == 1
    assert list(kicad_rows(report(one, other)) - kicad_rows(report(one, same))) == [
        '{"nets": ["/B"], "type": "unconnected_items"}']
    # An error is its items and their places, whatever uuid they were given.
    here = kicad_rows(report(errors=[error(1, 'a')]))
    assert here == kicad_rows(report(errors=[error(1, 'b')]))
    assert kicad_rows(report(errors=[error(2, 'a')])) - here
    assert not kicad_rows(report(errors=[error(1, 'a', 'warning')]))


def test_input_findings_are_not_the_candidates():
    from kicad_writer import generate_segment_sexpr
    with tempfile.TemporaryDirectory() as d:
        # Two tracks of other nets 0.1 mm apart and a net with no copper:
        # KiCad reports an error and an open connection on the input itself.
        pads = ('(footprint "Test:TP" (layer "F.Cu") (at 0 0) (property "Reference" "TP1" '
                '(at 0 0) (layer "F.SilkS") (hide yes) (effects (font (size 1 1) '
                '(thickness 0.15)))) (attr smd)'
                + ''.join(f'(pad "{k}" smd rect (at {x} 3) (size 0.6 0.6) (layers "F.Cu") '
                          f'(net 7 "OPEN"))' for k, x in ((1, 10), (2, 20))) + ')')
        path, records = crowded(d, [
            pads, generate_segment_sexpr((8, 20), (14, 20), .2, 'F.Cu', 5),
            generate_segment_sexpr((8, 20.3), (14, 20.3), .2, 'F.Cu', 6)])
        if find_kicad_cli():
            assert sum(native(path).values()) == 2, native(path)
            run(path, Path(d) / 'kept', [KEY])
            result = parse_kicad_pcb(str(Path(d) / 'kept' / path.name))
            assert abs(measure(result, KEY, records[KEY])) <= .05
        else:
            print('SKIP native integration test (KiCad CLI unavailable)')

        # What the board to publish adds to either report still refuses it.
        def published(row):
            return lambda board: Counter([row] * (board.parent.name == 'output'))
        with patch('tune_recorded_pair.native', side_effect=published('{"type": "clearance"}')):
            refused(lambda: run(path, Path(d) / 'error', [KEY]), 'new KiCad errors or open')
        with patch('tune_recorded_pair.native', return_value=Counter()), \
                patch('tune_recorded_pair.connectivity',
                      side_effect=published('{"type": "connectivity"}')):
            refused(lambda: run(path, Path(d) / 'open', [KEY]), 'connectivity changed')
        assert not (Path(d) / 'error').exists() and not (Path(d) / 'open').exists()


if __name__ == '__main__':
    test_each_position_is_graded()
    test_rows_that_leave_a_track()
    test_every_check_grades_each_position()
    test_open_connections_are_counted_per_net()
    test_input_findings_are_not_the_candidates()
    test_named_and_protected_tracks()
    test_recover()
    test_protection()
    print('ALL PASS')
