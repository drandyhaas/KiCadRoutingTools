"""Small final-copper skew changes must preserve independent member limits."""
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
from tune_recorded_pair import INTRA_KEY, measure, paths, run, tune

KEY = 'ac-chain:DPA+DPB'


def fixture(d):
    """Fixed copper so the test is independent of route_diff's matching."""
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
    for ref, pins in [('J1', [(5, 10, 1), (5, 15, 2)]), ('J2', [(24, 10, 3), (24, 15, 4)]),
                      ('C1', [(13, 10, 1), (15, 10, 3)]), ('C2', [(13, 15, 2), (15, 15, 4)])]:
        blocks.append(f'(footprint "Test:{ref}" (layer "F.Cu") (at 0 0) '
                      f'(property "Reference" "{ref}" (at 0 0) (layer "F.SilkS") (hide yes) '
                      '(effects (font (size 1 1) (thickness 0.15)))) (attr smd)')
        for k, (x, y, nid) in enumerate(pins, 1):
            blocks.append(f'(pad "{k}" smd rect (at {x} {y}) (size 0.6 0.6) '
                          f'(layers "F.Cu") (net {nid} "{names[nid-1]}"))')
        blocks.append(')')
    for nid, points in enumerate([[(5, 10), (13, 10)], [(5, 15), (13, 15)],
                                  [(15, 10), (24, 10)],
                                  [(15, 15), (18, 15), (18.6, 15.6),
                                   (20.6, 15.6), (21.2, 15), (24, 15)]], 1):
        for a, b in zip(points, points[1:]):
            blocks.append(generate_segment_sexpr(a, b, .2, 'F.Cu', nid))
    board.write_text('\n'.join(blocks) + '\n)\n')
    records = {KEY: dict(p_nets=names[::2], n_nets=names[1::2],
                         bridges=['C1', 'C2'], tolerance_mm=.05)}
    board.with_suffix('.kicad_pro').write_text(json.dumps({
        'board': {'design_settings': {'rules': {'min_clearance': .2}}},
        'kicad_routing_tools': {INTRA_KEY: records}}))
    return board, records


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
        with patch('tune_recorded_pair.verify', side_effect=ValueError('bad fill')):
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
        tune(path, dst, KEY, named)
        assert abs(measure(parse_kicad_pcb(str(dst)), KEY, named[KEY])) < .001
        refused(lambda: paths(KEY, dict(named[KEY], pads={**pads, 'DPA_P': None})), 'incomplete')
        refused(lambda: paths('DPA_P', dict(n='DPA_N', lane={})), 'incomplete')


if __name__ == '__main__':
    test_named_and_protected_tracks()
    test_recover()
    test_protection()
    print('ALL PASS')
