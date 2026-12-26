"""#2199. Enforce a declared share independently of recorded chain skew."""
import json
from pathlib import Path
import sys
import tempfile

from test_1799_ac_chain_graded import ROOT, arm, run_check, tool
sys.path.insert(0, str(Path(ROOT) / 'py_tools'))
from board_score import score_diff_pairs
from kicad_parser import parse_kicad_pcb

SPEC = [dict(p_net=n + '_P', n_net=n + '_N', min_share=0.5,
             gap_window_mm=[None, 0.375]) for n in ('DPA', 'DPB')]


def _route(d):
    src = Path(d) / 'pose.kicad_pcb'
    run_check([sys.executable, tool('place_pose.py'), Path(ROOT) / 'kicad_files/cap_chain.kicad_pcb',
               src, 'set', 'C1', '22', '18', 'set', 'C2', '22', '21'], accept=True)
    return arm(d, str(src), 'out', '--track-width', '0.2', '--ac-couple-match',
               '--length-match-tolerance', '0.2', '--meander-amplitude', '1.5',
               '--grid-step', '0.1')[0]


def _blocks(text, head):
    """(start, end) of every top-level `(head ...)` block of a board file."""
    found, at = [], 0
    while (at := text.find('\n\t(' + head, at)) >= 0:
        end, depth = at + 2, 0
        while True:
            depth += (text[end] == '(') - (text[end] == ')')
            end += 1
            if not depth:
                break
        found.append((at + 1, end))
        at = end
    return found


def _without(text, net, keep=()):
    """The board without `net`'s tracks, except those numbered in `keep`."""
    own = [(a, b) for a, b in _blocks(text, 'segment') if f'(net "{net}")' in text[a:b]]
    assert len(own) == 8, len(own)                   # DPB_N, pad to pad
    for k, (a, b) in reversed(list(enumerate(own))):
        if k not in keep:
            text = text[:a] + text[b:].lstrip('\n')
    return text


def test_open_and_poured_members_on_the_command_line():
    from kicad_writer import generate_zone_sexpr
    from test_1799_ac_chain_graded import graded
    with tempfile.TemporaryDirectory() as d:
        routed = Path(_route(d))
        text = routed.read_text(encoding='utf-8')
        req, dst = Path(d) / 'pairs.json', Path(d) / 'report.json'
        req.write_text(json.dumps(SPEC), encoding='utf-8')

        def score(name, body, *extra):
            board = Path(d) / name / 'out.kicad_pcb'
            board.parent.mkdir()
            board.write_text(body, encoding='utf-8')
            for ext in ('.kicad_pro', '.kicad_dru'):
                if routed.with_suffix(ext).is_file():
                    board.with_suffix(ext).write_bytes(routed.with_suffix(ext).read_bytes())
            run_check([sys.executable, tool('board_score.py'), board, '--quiet',
                       '--json', dst, *extra], code=4)
            doc = json.loads(dst.read_text(encoding='utf-8'))
            return board, doc, doc['components']['diff_pairs'].get('share_checks')

        # A broken member, then one left as its two end stubs: `broken`
        # counts the net, so the row adds nothing and nothing is unknown.
        for name, keep in (('broken', (0, 1, 2, 5, 6, 7)), ('stubs', (0, 7))):
            _, plain, _ = score(name + '-plain', _without(text, 'DPB_N', keep))
            _, doc, rows = score(name, _without(text, 'DPB_N', keep), '--pair-min-shares', req)
            assert [row['status'] for row in rows] == ['pass', 'unmeasured'], rows
            assert plain['blocking_by']['broken'] == 1 and doc['unknown'] == [], doc['unknown']
            assert doc['blocking'] == plain['blocking'] == 1, (doc['blocking'], plain['blocking'])

        # The same member joined by a pour and no track: connectivity passes
        # it, so nothing counts it and the share stays unknown (#1629).
        zone = generate_zone_sexpr(
            0, 'DPB_N', 'F.Cu', [(22.1, 20.4), (25.6, 20.4), (25.6, 16.6), (27.2, 16.6),
                                 (27.2, 21.6), (22.1, 21.6)],
            clearance=0.25, min_thickness=0.2, direct_connect=True, use_net_name=True)
        bare = _without(text, 'DPB_N').rstrip()
        board, doc, rows = score('pour', bare[:bare.rfind(')')] + zone.rstrip() + '\n)\n',
                                 '--pair-min-shares', req)
        assert 'ALL NETS FULLY CONNECTED' in graded(tool('check_connected.py'), str(board))
        assert [row['status'] for row in rows] == ['pass', 'incomplete'], rows
        assert doc['blocking'] is None and doc['unknown'] == ['diff_pairs'], doc['unknown']


def test_budgets():
    with tempfile.TemporaryDirectory() as d:
        path = _route(d)
        req, dst = Path(d) / 'pairs.json', Path(d) / 'report.json'

        def score(spec, code):
            args = [sys.executable, tool('board_score.py'), path, '--quiet', '--json', dst]
            if spec is not None:
                req.write_text(json.dumps(spec), encoding='utf-8')
                args.extend(['--pair-min-shares', req])
            result = run_check(args, accept=True) if code == 0 else run_check(args, code=code)
            return json.loads(dst.read_text(encoding='utf-8')), result.stdout

        control, _ = score(None, 0)
        assert 'share_checks' not in control['components']['diff_pairs']
        doc, log = score(SPEC, 4)
        assert doc['blocking'] == doc['blocking_by']['diff_pairs'] == 1
        a, b = doc['components']['diff_pairs']['share_checks']
        assert a['status'] == 'pass' and b['status'] == 'fail' and 'DPB_P' in log
        assert abs(b['share'] - 0.172) < 0.0001 and abs(b['shortfall'] - 0.328) < 0.0001
        assert round(b['length_mm'], 4) == 6.7749 and b['gap_window_mm'] == [None, 0.375]
        ok, _ = score([dict(r, min_share=0.15) for r in SPEC], 0)
        assert ok['blocking'] == 0
        missing, _ = score([dict(SPEC[0], n_net='gone')], 4)
        assert missing['blocking'] is None and 'diff_pairs' in missing['unknown']


def test_boundaries_and_loss():
    with tempfile.TemporaryDirectory() as d:
        board = _route(d)
        pcb = parse_kicad_pcb(board)
        drc = {'count': 1, 'pair_rules': {'skew-out-of-range': 1}}

        def grade(req):
            return score_diff_pairs(board, drc, pcb=pcb, shares=req)

        value = grade(SPEC)['share_checks'][1]['share']
        assert grade([dict(SPEC[1], min_share=value)])['count'] == 1
        assert grade([dict(SPEC[1], min_share=value + 1e-8)])['count'] == 2
        for bad in ([], [SPEC[0], SPEC[0]], [dict(SPEC[0], min_share=True)],
                    [dict(SPEC[0], min_share=float('nan'))], [dict(SPEC[0], min_share=1.1)],
                    [dict(SPEC[0], gap_window_mm=[1, 0])], [dict(SPEC[0], extra=5)]):
            assert grade(bad)['count'] is None, bad
        nid = next(nid for nid, net in pcb.nets.items() if net.name == 'DPB_N')
        pcb.segments = [s for s in pcb.segments if s.net_id != nid]

        def loss(spec, open_nets):
            got = score_diff_pairs(board, drc, pcb=pcb, shares=spec, open_nets=open_nets)
            return got, [row['status'] for row in got['share_checks']]

        # Connectivity lists the member as open, so `unrouted` or `broken`
        # already counts it: the row is unmeasured, the other pair is graded.
        got, status = loss(SPEC, {'DPB_N'})
        assert got['count'] == 1 and status == ['pass', 'unmeasured'], got
        assert got['unmeasured_shares'] == 1 and got['share_checks'][1]['open_nets'] == ['DPB_N']
        got, status = loss([dict(SPEC[0], min_share=0.9), SPEC[1]], {'DPB_N'})
        assert got['count'] == 2 and status == ['fail', 'unmeasured'], got
        # Connectivity passes the member (its pads meet some other way, #1629),
        # or did not run: nothing charges it, so the score is unknown.
        for open_nets in (set(), None):
            got, status = loss(SPEC, open_nets)
            assert got['count'] is None and status == ['pass', 'incomplete'], got
        # A name that is no net of the board is unknown even beside an open net.
        got, status = loss([dict(SPEC[1], p_net='gone')], {'DPB_N'})
        assert got['count'] is None and status == ['incomplete'], got
        got, status = loss([dict(SPEC[0], p_net='gone'), SPEC[1]], {'DPB_N'})
        assert got['count'] is None and status == ['incomplete', 'unmeasured'], got
        assert got['unmeasured_shares'] == 1, got


def test_unrouted_board_scores_as_without_the_file():
    board = Path(ROOT) / 'kicad_files/cap_chain.kicad_pcb'
    with tempfile.TemporaryDirectory() as d:
        req, dst = Path(d) / 'pairs.json', Path(d) / 'report.json'
        req.write_text(json.dumps(SPEC), encoding='utf-8')

        def score(*extra):
            run_check([sys.executable, tool('board_score.py'), board, '--quiet',
                       '--json', dst, *extra], code=4)
            return json.loads(dst.read_text(encoding='utf-8'))

        plain, asked = score(), score('--pair-min-shares', req)
        assert plain['blocking_by']['unrouted'] == 4, plain['blocking_by']
        assert asked['blocking'] == plain['blocking'] == 4, asked['blocking']
        assert asked['unknown'] == plain['unknown'] == [], asked['unknown']
        assert asked['ungraded'] == plain['ungraded'] and 'diff_pairs' in asked['ungraded']
        pairs = asked['components']['diff_pairs']
        assert [row['status'] for row in pairs['share_checks']] == ['unmeasured'] * 2, pairs
        assert pairs['unmeasured_shares'] == 2 and 'not routed yet' in pairs['reason']


def test_malformed_file_is_refused_before_the_board_is_read():
    board = Path(ROOT) / 'kicad_files/cap_chain.kicad_pcb'
    with tempfile.TemporaryDirectory() as d:
        req, dst = Path(d) / 'pairs.json', Path(d) / 'report.json'
        for text, why in (
                ('[]', 'expected a nonempty array'),
                ('{"p_net": "DPA_P"', '--pair-min-shares'),
                ('[' * 100000 + ']' * 100000, 'recursion'),
                (json.dumps([dict(SPEC[0], min_share=1.1)]), 'finite min_share from 0 to 1'),
                (json.dumps([dict(SPEC[0], min_share=float('nan'))]), 'finite min_share'),
                (json.dumps([dict(SPEC[0], min_share=True)]), 'finite min_share'),
                (json.dumps([dict(SPEC[0], min_share=10 ** 400)]), 'finite min_share'),
                (json.dumps([dict(SPEC[0], gap_window_mm=[1, 0])]), 'gap_window_mm [min or null, max]'),
                (json.dumps([dict(SPEC[0], extra=5)]), 'needs p_net, n_net, min_share'),
                (json.dumps([dict(SPEC[0], n_net='')]), 'missing or repeated net name'),
                (json.dumps([SPEC[0], SPEC[0]]), 'missing or repeated net name'),
                ('[{"p_net":"A","p_net":"B","n_net":"C","min_share":0.5,'
                 '"gap_window_mm":[null,0.3]}]', 'repeated field')):
            req.write_text(text, encoding='utf-8')
            run_check([sys.executable, tool('board_score.py'), board, '--quiet',
                       '--json', dst, '--pair-min-shares', req],
                      code=2, refuse=why, allow=('error: argument',))
            assert not dst.exists(), text
        # check_complete hands the file on, so it refuses it the same way.
        run_check([sys.executable, Path(ROOT) / 'check_complete.py', board,
                   '--pair-min-shares', req],
                  code=2, refuse='repeated field', allow=('error: argument',))
        # A file it accepts reaches board_score from any working directory.
        req.write_text(json.dumps(SPEC), encoding='utf-8')
        run_check([sys.executable, Path(ROOT) / 'check_complete.py', board, '--skip-slow',
                   '--pair-min-shares', req.name, '--json', dst], code=4, cwd=d)
        rows = json.loads(dst.read_text(encoding='utf-8'))['score']['components']['diff_pairs']
        assert [row['status'] for row in rows['share_checks']] == ['unmeasured'] * 2, rows


def test_exact_fraction():
    from test_1303_pair_copper_grade import fixture_text
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / 'fraction.kicad_pcb'
        text = fixture_text().replace('20.000000 10.000000', '11.500000 10.000000')
        text = text.replace('10.000000 10.200000', '11.200000 10.200000')
        text = text.replace('20.000000 10.200000', '12.700000 10.200000')
        path.write_text(text, encoding='utf-8')
        req = dict(p_net='S_P', n_net='S_N', min_share=0.2, gap_window_mm=[None, 0.3])
        grade = score_diff_pairs(str(path), {'count': 0}, shares=[req])
        row, = grade['share_checks']
        assert row['length_mm'] == 1.5 and row['coupled_mm'] == 0.3, row
        assert row['share'] == 0.2 and grade['count'] == 0, grade
        req['min_share'] = 0.5
        assert score_diff_pairs(str(path), {'count': 0}, shares=[req])['count'] == 1
        # The same 1.2 mm uncoupled on a 3 mm route is a 60% coupled share.
        text = text.replace('11.500000 10.000000', '13.000000 10.000000')
        text = text.replace('12.700000 10.200000', '14.200000 10.200000')
        path.write_text(text, encoding='utf-8')
        longer = score_diff_pairs(str(path), {'count': 0}, shares=[req])
        assert longer['share_checks'][0]['share'] == 0.6 and longer['count'] == 0, longer


if __name__ == '__main__':
    test_exact_fraction()
    test_malformed_file_is_refused_before_the_board_is_read()
    test_unrouted_board_scores_as_without_the_file()
    test_open_and_poured_members_on_the_command_line()
    test_budgets()
    test_boundaries_and_loss()
    print('ALL PASS')
