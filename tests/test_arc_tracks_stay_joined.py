#!/usr/bin/env python3
"""A curved track stays joined as it was drawn, or goes whole with its net.

KiCad writes a curve as ONE track, `(arc (start ..) (mid ..) (end ..))`. The
parser hands it over as its chords (Segment.arc), so every pass of a route step
saw a chain of short straight tracks: it straightened them, broke loops at them
and swept them, while no writer could take one out of the file. Routing a net
with a curve took the track that leads to it out as a dead end and left the
curve a stub; a net ripped to make room left its curve on the board, across
which the other net was then laid.

An arc is one item of the board (kicad_parser.stands_as_drawn): no pass takes,
moves or bends a chord of it, nor the way from its end to the rest of the net;
and where the whole net is ripped, the whole arc leaves the file, and the
plugin's board.

The rig: net N runs from R1 along a track, a curve and a track to R2.

1. The curve stays, with both tracks that lead to it, where the step routes the
   net to a third pad, where the net is finished and the step routes another,
   where a second way of the net lies beside it in many short pieces (that one
   goes), and where the curve is locked. Two curves in one, the same.
2. It goes whole, and nothing is laid across it, with --force-reroute, where the
   net is ripped for another, where it lies on another net's pad, and where what
   was ripped finds no other way.
   Both fronts: the plugin's call lists every chord or none.
3. The strip of a file: an arc one chord of which is not listed stays, a locked
   one is not taken for an unlocked listing, numeric and named nets, and the
   plane step's removal of a whole net takes its arcs.
4. A restore in part puts an arc back whole or not at all, and a stub with one
   changes no layer.

Run:
    python3 tests/test_arc_tracks_stay_joined.py
"""
import contextlib
import io
import json
import math
import os
import re
import sys
import tempfile
from collections import Counter

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from run_utils import check as run_check, evidence                 # noqa: E402
from test_659_art_terminals import HEAD, _edge, _fp                # noqa: E402
from kicad_parser import extract_segments, parse_kicad_pcb         # noqa: E402

FAILS = []
LOCK = '(locked yes) '


def check(name, cond, detail=''):
    print(f"  {'PASS' if cond else 'FAIL'}: {name}" + (f"   [{str(detail)[:400]}]" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def seg(x1, y1, x2, y2, net, layer='F.Cu', lock=''):
    return (f'\t(segment (start {x1:g} {y1:g}) (end {x2:g} {y2:g}) (width 0.25) {lock}(layer "{layer}") '
            f'(net "{net}") (uuid "s{x1:g}_{y1:g}_{x2:g}_{y2:g}_{layer}"))\n')


def arc(cx, cy, r, a0, a1, net, lock=''):
    p = [(cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))) for a in (a0, (a0 + a1) / 2, a1)]
    return ('\t(arc (start %.6f %.6f) (mid %.6f %.6f) (end %.6f %.6f)' % (*p[0], *p[1], *p[2])
            + f' (width 0.25) {lock}(layer "F.Cu") (net "{net}") (uuid "a{cx:g}_{cy:g}_{a0:g}"))\n')


#: N: R1 (5,10), a track, the curve about (10,15), a track, R2 (15,20)
LEADS = {((5, 10), (10, 10)), ((15, 15), (15, 20))}


def curve(lock=''):
    return seg(5, 10, 10, 10, 'N') + arc(10, 15, 5, -90, 0, 'N', lock) + seg(15, 15, 15, 20, 'N')


ENDS = _fp('R1', 5, 10, 'N') + _fp('R2', 15, 20, 'N')
OTHER = _fp('R3', 25, 10, 'M') + _fp('R4', 25, 20, 'M')
#: N round the corner of the board, M from inside the curve to the outside
ROUND = (_fp('R1', 1, 12, 'N') + _fp('R2', 12, 1, 'N') + seg(1, 12, 7, 12, 'N') + arc(7, 7, 5, 90, 0, 'N')
         + seg(12, 7, 12, 1, 'N') + _fp('R4', 20, 20, 'M'))


def board(work, name, body):
    c = [(0, 0), (30, 0), (30, 25), (0, 25)]
    p = os.path.join(work, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write(HEAD + body + ''.join(_edge(*c[i], *c[(i + 1) % 4]) for i in range(4)) + ')\n')
    with open(p[:-3] + 'pro', 'w', encoding='utf-8') as fh:
        json.dump({'board': {'design_settings': {'rules': {}}}}, fh)
    return p


def straight(pcb, net='N'):
    """the net's straight tracks, as {(end, end)} on whole numbers where they are"""
    n = {i for i, q in pcb.nets.items() if q.name == net}
    r = lambda v: round(v, 2)                                       # noqa: E731
    return {tuple(sorted(((r(s.start_x), r(s.start_y)), (r(s.end_x), r(s.end_y)))))
            for s in pcb.segments if s.net_id in n and not s.arc}


def step(work, name, body, nets, *flags, **engine):
    """The board routed by the command line, and the change-set of the plugin's call: (board as written, its text, the log,
    {arc: (chords listed for removal, chords it has)}, the straight tracks listed)"""
    from route import batch_route
    p = board(work, name, body)
    out = p[:-10] + '_out.kicad_pcb'
    r = run_check([sys.executable, '-X', 'utf8', os.path.join('py_router', 'route.py'), p, out, '--nets', *nets,
                   '--clearance', '0.2', '--track-width', '0.25', *flags], accept=True, cwd=ROOT)
    with open(evidence(out), encoding='utf-8') as fh:
        text = fh.read()
    pcb = parse_kicad_pcb(p)
    has = Counter(s.arc for s in pcb.segments if s.arc)
    with contextlib.redirect_stdout(io.StringIO()):
        rd = batch_route(p, '', nets, clearance=0.2, track_width=0.25, pcb_data=pcb, return_results=True,
                         **{'layers': ['F.Cu', 'B.Cu'], **engine})[3]
    listed = Counter(s.arc for s in rd['segments_to_remove'] if s.arc)
    return (parse_kicad_pcb(out), text, r.stdout, {a: (listed[a], n) for a, n in has.items()},
            [s for s in rd['segments_to_remove'] if not s.arc])


def shorts(pcb):
    """what lies across what, of two nets, on one layer"""
    from geometry_utils import segment_to_segment_distance_seg as dist
    return [(a.net_id, b.net_id) for i, a in enumerate(pcb.segments) for b in pcb.segments[:i]
            if a.net_id != b.net_id and a.layer == b.layer and dist(a, b) < (a.width + b.width) / 2]


def pads_apart(pcb, net='N'):
    from check_connected import check_net_connectivity
    i = next(i for i, q in pcb.nets.items() if q.name == net)
    return len(check_net_connectivity(i, [s for s in pcb.segments if s.net_id == i], [v for v in pcb.vias if v.net_id == i],
                                      pcb.pads_by_net[i], [], pcb_data=pcb).get('disconnected_pads') or [])


def test_stays(work):
    print('The curve stays joined as it was drawn:')
    beside = ''.join(seg(5 + i / 2, 10 + i / 2, 5.5 + i / 2, 10.5 + i / 2, 'N') for i in range(20))
    for name, body, nets, arcs in (
            ('a third pad', ENDS + curve() + _fp('R3', 25, 10, 'N'), ['N'], 1),
            ('a third pad, the curve locked', ENDS + curve(LOCK) + _fp('R3', 25, 10, 'N'), ['N'], 1),
            ('a finished net', ENDS + curve() + OTHER, ['N', 'M'], 1),
            ('a second way beside it', ENDS + curve() + beside + OTHER, ['N', 'M'], 1),
            ('two curves, no track between', ENDS + arc(5, 15, 5, -90, 0, 'N') + arc(15, 15, 5, 180, 90, 'N') + OTHER,
             ['N', 'M'], 2)):
        pcb, text, log, listed, gone = step(work, name.replace(' ', '_').replace(',', ''), body, nets)
        check(f'{name}: the arc is in the file', len(re.findall(r'\n\s*\(arc\s', text)) == arcs)
        check(f'{name}: with the tracks that lead to it', arcs == 2 or LEADS <= straight(pcb), straight(pcb))
        check(f'{name}: the net is whole, nothing across it', not pads_apart(pcb) and not shorts(pcb))
        check(f'{name}: no pass chose a chord to take out', 'found 0' not in log, re.findall(r'.*found 0.*', log))
        check(f'{name}: the plugin takes no chord out', all(n == 0 for n, _of in listed.values()), listed)
        if 'second' in name:
            check(f'{name}: ...the second way goes', straight(pcb) == LEADS and len(gone) >= 20, straight(pcb))
        else:
            check(f'{name}: ...nor a track of the net', not gone, gone)


def test_goes_whole(work):
    print('The curve goes whole with its net:')
    wall = seg(20, 20.85, 20, 24.75, 'J', lock=LOCK)
    for name, body, nets, flags, kw, apart in (
            ('--force-reroute', ENDS + curve(), ['N'], ['--force-reroute'], {'force_reroute': True}, 0),
            ('ripped for another net', ROUND + _fp('R3', 7, 7, 'M'), ['M'], ['--layers', 'F.Cu'], {'layers': ['F.Cu']}, 0),
            ('on another net\'s pad', ENDS + curve() + _fp('R3', 13.5355, 11.4645, 'M') + _fp('R4', 25, 20, 'M'), ['N', 'M'],
             [], {}, 0),
            ('ripped, and no way back', ROUND + _fp('R3', 0.9, 0.9, 'M') + wall, ['M'],
             ['--layers', 'F.Cu', '--fab-tier', 'standard'], {'layers': ['F.Cu']}, 1)):
        pcb, text, log, listed, _gone = step(work, re.sub(r'\W+', '_', name), body, nets, *flags, **kw)
        check(f'{name}: no arc is left in the file', not re.search(r'\n\s*\(arc\s', text))
        check(f'{name}: nothing lies across anything', not shorts(pcb), shorts(pcb))
        check(f'{name}: N is ' + ('whole' if not apart else 'open, and the run says so'),
              pads_apart(pcb) == apart and (not apart or re.search(r'^JSON_SUMMARY_MIN: .*"failed": 1', log, re.M)),
              pads_apart(pcb))
        check(f'{name}: the plugin lists every chord', listed and all(n == of for n, of in listed.values()), listed)


def test_strip():
    print('The strip of a file:')
    from kicad_writer import remove_segments_from_content
    from plane_io import filter_nets_from_content
    for dialect, body, ids, names in (
            ('named', curve(), {'N': 7}, {7: 'N'}),
            ('numeric', curve().replace('(net "N")', '(net 7)'), {'N': 7}, None)):
        segs = extract_segments(body, ids if names else None)
        chords = [s for s in segs if s.arc]
        left = []
        text, n = remove_segments_from_content(body, segs, names, unmatched_out=left)
        check(f'{dialect}: every track and the whole arc go, each chord counted',
              '(arc' not in text and '(segment' not in text and n == len(segs) and not left, (n, len(segs), text))
        text, n = remove_segments_from_content(body, chords[1:], names, unmatched_out=left)
        check(f'{dialect}: one chord not listed: the arc stays, and the strip says so',
              text == body and n == 0 and len(left) == len(chords) - 1, (n, len(left)))
        text = filter_nets_from_content('(kicad_pcb\n' + body + curve(LOCK).replace('"N"', '"K"') + ')\n', [7], ['N'])
        check(f'{dialect}: a whole net taken out takes its arc, no other net\'s',
              text.count('(arc') == 1 and text.count('(segment') == 2 and '"N"' not in text and '(net 7)' not in text, text)
    held = curve(LOCK)
    free = [s for s in extract_segments(curve(), {'N': 7}) if s.arc]
    check('an unlocked listing does not take a locked arc',
          remove_segments_from_content(held, free, {7: 'N'}) == (held, 0))


def test_in_part(work):
    print('In part:')
    from pcb_modification import _put_back_joints, drop_orphan_restore_pieces
    from rip_restore import _stub_subset
    from stub_layer_switching import get_stub_info
    pcb = parse_kicad_pcb(board(work, 'part', ENDS + curve()))
    n = next(i for i, q in pcb.nets.items() if q.name == 'N')
    whole, pcb.segments = list(pcb.segments), []
    chords = [s for s in whole if s.arc]
    keep = [s for s in whole if s is not chords[9]]
    drop_orphan_restore_pieces(keep, [], n, pcb, whole=whole)
    check('a restore without one chord puts none back', len(keep) == 2 and not any(s.arc for s in keep), len(keep))
    keep = list(whole)
    drop_orphan_restore_pieces(keep, [], n, pcb, whole=whole)
    check('...and with all of them all', len(keep) == len(whole))
    kept, gone = _put_back_joints(chords, [s for s in whole if not s.arc], [], pcb.pads_by_net[n])
    check('a pass does not part an arc from its pads', not gone and len(kept) == len(whole), gone)
    loose = parse_kicad_pcb(board(work, 'loose', _fp('R1', 5, 10, 'N') + _fp('R2', 25, 20, 'N') + curve()))
    lead = [s for s in loose.segments if not s.arc]
    kept, gone = _put_back_joints([s for s in loose.segments if s.arc], list(lead), [], loose.pads_by_net[n])
    check('...but a track from it to nowhere is a dead end', [s.start_x for s in gone] == [15.0], gone)
    first = parse_kicad_pcb(board(work, 'first', ENDS + arc(5, 15, 5, -90, 0, 'N') + seg(10, 15, 15, 20, 'N')))
    check('no first chord for a stub of the pad', _stub_subset(first, n, first.segments, [])[0] == [])
    first.segments = [s for s in first.segments if s.arc]
    check('a stub with an arc changes no layer', get_stub_info(first, n, 10.0, 15.0, 'F.Cu') is None
          and get_stub_info(first, n, 10.0, 15.0, 'F.Cu', include_locked=True).locked)


def main():
    with tempfile.TemporaryDirectory() as work:
        test_stays(work)
        test_goes_whole(work)
        test_strip()
        test_in_part(work)
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'OK')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
