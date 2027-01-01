#!/usr/bin/env python3
"""match_lengths.py: the nets of a length rule, or of a DDR memory, drawn equally long on the finished board.

  python3 tests/test_match_lengths.py

THE BOARD WITH RULES, 80 x 90 mm, two layers, tracks of 0.2 mm at 0.2 mm: a skew rule of 1 mm over S1 to S4, whose straight tracks
are 24, 27, 28.5 and 30 mm long, a pair S_P / S_N of 20 mm and S5, 26 mm between two walls; a length window of 24 to 25 mm on W1 (20 mm
long) and W2 (30 mm); F, whom no rule names.

1. each net of the skew rule is within 1 mm of the longest, and W1 in its window, as check_drc and through it KiCad grade them; the
   longest is no longer than it was, W2, too long, stays as it is and is named;
2. the two tracks of the pair get longer by the same, and run beside each other at the distance they had, corners included;
3. S5 has no room: it is named with what it lacks, how much it could be given were the walls away, and the walls by name;
4. no net falls apart, no via comes or goes, no other net's track changes, every track runs at 0, 45 or 90 degrees, and no
   violation is there but the two that stay;
5. a track of the board that was --given stays, locked or not, and without --given a locked one does;
6. asked again, the step changes nothing;
7. the nets it matched are recorded as such; a lane of the bus step stays one and keeps its lock, which autoroute.unlock_lanes takes
   off at the end;
8. a meander keeps out of an area without tracks;
9. where KiCad's own fill leaves a net open that was whole, the meanders on the layers of its pours go again, and the rest stays.

A BOARD THAT DECLARES NO RULE, a controller and a memory with a byte lane, its strobe pair, and addresses with the clock:
10. each bit arrives within 5 ps of the strobe, each address within 25 of the clock and is brought no nearer, read anew from the file (signal_time); the strobe,
    which is the shortest, is made longer with its partner; the arms of a meander stand three widths apart; a --tolerance holds for both, with 30 less is laid;
    addresses that are read twice a clock are held as near as the bits;
11. the same nets without a strobe (a synchronous DRAM), and with a strobe but no command of a DRAM's (a HyperRAM), are left alone;
    where the board has a length rule for two of its bits, they stay inside it and all others are matched as without it;
12. a bit more than three times as late as the others: they are not drawn out to it, and it is named; a strobe that long, and bits without the
    ground to follow it: a fault of the routing, said with its numbers, and the bits with one another;
13. (_levels) when the lead of a group is to arrive and when the others are; 17. (good_for) what AMD's tables allow;
19. two memories on the same lines: a byte whose lines pass under the nearer one, go to the other and come back from there is matched for the other first, and
    then for the nearer; the addresses, which come to the nearer first, the other way round; before any track is laid the nearer comes first;
20. a turn that gives a meander back where another net's track lies again by its end does not count: such a one is found (_Tuner.unclear);
21. the bumps keep off another net's via what the project's hole rule says from its hole, where that is more than the clearance from its small
    ring (the step writes no rule of its own, as a routing step does);
22. a meander whose arms stand one width apart is drawn anew three widths apart once all is drawn, where there is room by then: the same delay on less track. Between
    two walls it stays as it was. In a byte whose bits are close beside each other the one at the edge is, and nothing gets worse for it. Where another net's track came since into
    the mouth of one of its bumps, nearer to where it lay straight before than the clearance, it does not lie straight again;
23. the last step (route.py --rails-only) draws the nets that were matched as wide as they are asked to be, where each stays within its limits: a wide track is slower on
    an outer layer. A bit at the very edge of its limit stays narrow and is named; so does one that is recorded as matched and that no group here holds; the two
    lines of the strobe stay as they are.

24. a link of pairs that a clock pair of its own reads (a camera's CSI0_D0, CSI0_D1, CSI0_CLK) is matched to that clock, told by the nets' names: each lane from one meander, its two lines
    beside each other, and an HDMI port's to within 50 ps only. Not a bus whose clock is one line, nor where the lanes are on record: then as that says. Where the pairs are laid, what one takes too much counts for all others.

THE CHAIN: 14. autoroute.match_lengths ships the board with the meanders where no net more is open and no kind of violation has one
more, else the board before it; the step stands in the plan after the straightening and before the power tracks, there and where another
chain is finished, on a board with rules and on one with a DDR; --no-match-lengths leaves it out, and a board with neither has no word of it.

THE POURS: 15. a check that follows (pour_guard) refuses the second of two changes that each cut the ground on one of its two layers;
16. the step asks a second time for a little more than a pour's least width (pull_straight._Exchange, narrow), for KiCad's fill drops
a neck that is a hair under it; for a way pulled straight the pour's check does so itself (by_layer).
"""
import contextlib
import io
import json
import math
import os
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import evidence, tool                                     # noqa: E402

N, BAD = [0], []
RULES = '''(version 1)
(rule "together" (condition "A.NetName == 'S*'") (constraint skew (max 1mm)))
(rule "window" (condition "A.NetName == 'W*'") (constraint length (min 24mm) (max 25mm)))
'''


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


def write(path, parts, tracks, vias=(), zones=(), areas=(), rules='', w=80, h=90, clearance=0.2, records=None, hole=None):
    """PARTS {ref: (x, y, [(net, dx, dy)])}, each pad 0.3 x 0.3 mm on F.Cu; TRACKS (net, layer, x1, y1, x2, y2[, locked]); VIAS (net, x, y[, size]);
    HOLE: the project's hole clearance"""
    nets = [''] + sorted({n for _x, _y, its in parts.values() for n, *_q in its} | {t[0] for t in tracks} | {z[0] for z in zones} | {v[0] for v in vias})
    out, k = ['(kicad_pcb (version 20241229) (generator "t") (generator_version "9.0")\n  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
              '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (37 "F.SilkS" user) (39 "F.Mask" user) (38 "B.Mask" user) (44 "Edge.Cuts" user))\n'
              '  (setup (pad_to_mask_clearance 0))'], 0
    out += [f'  (net {i} "{n}")' for i, n in enumerate(nets)]
    for ref, (x, y, its) in parts.items():
        pads = '\n'.join(f'    (pad "{i}" smd rect (at {dx} {dy}) (size 0.3 0.3) (layers "F.Cu" "F.Mask") (net {nets.index(n)} "{n}") (uuid "p{ref}{i}"))'
                         for i, (n, dx, dy) in enumerate(its, 1))
        out.append(f'  (footprint "t:P" (layer "F.Cu") (uuid "f{ref}") (at {x} {y})\n    (property "Reference" "{ref}" (at 0 -2 0) (layer "F.SilkS") (uuid "r{ref}")\n'
                   f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n{pads}\n  )')
    for n, layer, x1, y1, x2, y2, *lock in tracks:
        k += 1
        out.append(f'  (segment (start {x1} {y1}) (end {x2} {y2}) (width 0.2){" (locked yes)" if lock and lock[0] else ""} (layer "{layer}") (net {nets.index(n)}) (uuid "s{k}"))')
    for n, x, y, *size in vias:
        k += 1
        out.append(f'  (via (at {x} {y}) (size {size[0] if size else 0.6}) (drill 0.3) (layers "F.Cu" "B.Cu") (net {nets.index(n)}) (uuid "v{k}"))')
    ring = lambda pts: ' '.join(f'(xy {x} {y})' for x, y in pts)                                             # noqa: E731
    for n, layer, pts in zones:
        k += 1
        out.append(f'  (zone (net {nets.index(n)}) (net_name "{n}") (layer "{layer}") (uuid "z{k}") (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.2)\n'
                   f'    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))\n    (polygon (pts {ring(pts)})))')
    for pts in areas:
        k += 1
        out.append(f'  (zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (uuid "z{k}") (hatch edge 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
                   f'    (keepout (tracks not_allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints allowed))\n    (fill (thermal_gap 0.5) '
                   f'(thermal_bridge_width 0.5))\n    (polygon (pts {ring(pts)})))')
    out.append(f'  (gr_rect (start 0 0) (end {w} {h}) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) (uuid "edge"))\n)\n')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(out))
    stem = path[:-len('kicad_pcb')]
    with open(stem + 'kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': clearance, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3}]},
                   'board': {'design_settings': {'rules': {'min_clearance': clearance, 'min_copper_edge_clearance': 0.3,
                                                           **({'min_hole_clearance': hole} if hole else {})}}}}, f)
    if rules:
        with open(stem + 'kicad_dru', 'w', encoding='utf-8') as f:
            f.write(rules)
    if records:
        from protected_nets import persist_protected_nets
        persist_protected_nets(stem + 'kicad_pro', records, verbose=False)
    return path


def straight(ways, x=5.0):
    """(parts, tracks) of nets that run straight to the right on F.Cu, WAYS {net: (y, mm)}, a one-pad part at either end"""
    parts, tracks = {}, []
    for n, (y, mm) in ways.items():
        parts[f'A{n}'], parts[f'B{n}'] = (x, y, [(n, 0, 0)]), (x + mm, y, [(n, 0, 0)])
        tracks.append((n, 'F.Cu', x, y, x + mm, y))
    return parts, tracks


def read(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def copper(pcb):
    """{net: {its tracks, ends sorted}}"""
    out = {}
    for s in pcb.segments:
        out.setdefault(pcb.nets[s.net_id].name, set()).add((s.layer, *sorted(((round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4)))), s.width))
    return out


def lengths(pcb):
    from net_queries import net_match_length
    return {n.name: net_match_length(pcb, i) for i, n in pcb.nets.items() if n.name}


def step(src, dst, *more):
    """(the board, what the step says of itself, all it prints)"""
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('match_lengths.py'), src, dst, *more], capture_output=True, text=True, encoding='utf-8', errors='replace')
    if r.returncode or 'JSON_SUMMARY: ' not in r.stdout:
        raise AssertionError(f'BROKEN TEST: the step failed ({r.returncode})\n{(r.stdout + r.stderr)[-1500:]}')
    return read(evidence(dst, 'the board')), json.loads(r.stdout.split('JSON_SUMMARY: ')[1].splitlines()[0]), r.stdout


def grade(path):
    """({kind: how many violations}, the nets check_connected finds broken)"""
    from check_connected import run_connectivity_check
    subprocess.run([sys.executable, '-X', 'utf8', tool('check_drc.py'), path, '--quiet', '--json', path + '.json'], capture_output=True)
    with contextlib.redirect_stdout(io.StringIO()):
        broken = [i['net_name'] for i in run_connectivity_check(path, quiet=True)]
    with open(evidence(path + '.json', 'the grade'), encoding='utf-8') as f:
        return json.load(f)['by_type'], broken


def slanted(pcb):
    return [s for s in pcb.segments for a in [math.degrees(math.atan2(s.end_y - s.start_y, s.end_x - s.start_x)) % 45] if min(a, 45 - a) > 0.01]


WAYS = {'S1': (5, 24), 'S2': (11, 27), 'S3': (17, 28.5), 'S4': (23, 30), 'S_P': (30, 20), 'S_N': (30.5, 20), 'S5': (42, 26), 'W1': (50, 20), 'W2': (56, 30),
        'F': (62, 22)}


def ruled(td, name='ruled', lock=(), **kw):
    parts, tracks = straight(WAYS)
    for k, y in enumerate((41.55, 42.45)):                                  # (S5's walls, a clearance off its pads to either side)
        for x in (3.0, 34.0):
            parts[f'Q{k}{x:g}'] = (x, y, [(f'FENCE{k}', 0, 0)])
        tracks.append((f'FENCE{k}', 'F.Cu', 3.0, y, 34.0, y))
    return write(os.path.join(td, name + '.kicad_pcb'), parts, [(*t, t[0] in lock) for t in tracks], rules=RULES, **kw)


def a_hole_rule(td):
    """21."""
    from geometry_utils import point_to_segment_distance
    parts, tracks = straight({'W1': (30, 20)})
    vias = [('V', 5.5 + 0.9 * k, 30 + s, 0.34) for k in range(23) for s in (-0.9, 0.9)]
    near = {}
    for hole in (None, 0.4):
        src = write(os.path.join(td, f'hole{hole or 0}.kicad_pcb'), parts, tracks, vias=vias, rules=RULES, hole=hole)
        pcb, _said, _log = step(src, src.replace('.kicad_pcb', '_out.kicad_pcb'))
        w1 = next(i for i, n in pcb.nets.items() if n.name == 'W1')
        near[hole] = min(point_to_segment_distance(v.x, v.y, s.start_x, s.start_y, s.end_x, s.end_y) - s.width / 2 - v.drill / 2
                         for v in pcb.vias for s in pcb.segments if s.net_id == w1)
        check(f"W1 is in its window{' under a hole rule' if hole else ''}", 24 - 1e-3 <= lengths(pcb)['W1'] <= 25 + 1e-3, lengths(pcb)['W1'])
    check('the bumps keep the hole rule off the vias', near[0.4] >= 0.4 - 1e-4, near)
    check('...which the clearance from their rings does not (control)', near[None] < 0.4 - 0.01, near)


def beside(pcb, one, two):
    """(how many of the longer pieces of ONE run beside no piece of TWO, {the distances of the others})"""
    ids = {n.name: i for i, n in pcb.nets.items()}
    a, b = ([s for s in pcb.segments if s.net_id == ids[n]] for n in (one, two))
    alone, off = 0, set()
    for s in a:
        mm = math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
        if mm < 0.3:
            continue
        ux, uy, near = (s.end_x - s.start_x) / mm, (s.end_y - s.start_y) / mm, []
        for t in b:
            (p, h), (q, k) = (((x - s.start_x) * ux + (y - s.start_y) * uy, abs((y - s.start_y) * ux - (x - s.start_x) * uy))
                              for x, y in ((t.start_x, t.start_y), (t.end_x, t.end_y)))
            if abs(h - k) < 1e-3 and min(max(p, q), mm) - max(min(p, q), 0) > 0.05:
                near.append(h)
        alone += not near
        off |= {round(min(near), 2)} if near else set()
    return alone, off


def with_rules(td):
    src = ruled(td)
    before = read(src)
    out = os.path.join(td, 'matched.kicad_pcb')
    pcb, said, text = step(src, out)
    was, now, (kinds0, _b0), (kinds, broken) = lengths(before), lengths(pcb), grade(src), grade(out)
    top = max(was[n] for n in was if n.startswith('S'))
    check('1. each net of the skew rule within 1 mm of the longest', all(top - 1 <= now[n] <= top + 1e-6 for n in ('S1', 'S2', 'S3', 'S4', 'S_P', 'S_N')), str(now))
    check('1. W1 in its window, W2 as it was', 24 <= now['W1'] <= 25 and copper(pcb)['W2'] == copper(before)['W2'], str(now))
    left = {n: d for g in said['groups'] for n, d in g['left'].items()}
    check('1. W2 is named, 5 mm too long', abs(left.get('W2', {}).get('mm', 0) - 5) < 0.02 and 'W2 5.00 too long' in text, str(left))
    check('2. the pair longer by the same', abs(now['S_P'] - was['S_P'] - now['S_N'] + was['S_N']) < 1e-3 and now['S_P'] > was['S_P'] + 5, str(now))
    alone, off = beside(pcb, 'S_P', 'S_N')
    check('2. ...side by side as far as it goes', not alone and off == {0.5} and len([s for s in pcb.segments if pcb.nets[s.net_id].name == 'S_P']) > 10, f'{alone} {off}')
    d = left.get('S5', {})
    check('3. S5 is as it was, and named', copper(pcb)['S5'] == copper(before)['S5'] and abs(d.get('mm', 0) + 3) < 0.02, str(d))
    check('3. ...what it could be given', d and d['gives_mm']['as_it_stands'] == 0 and d['gives_mm']['without_tracks'] > 20 and d['straight_mm'] > 25, str(d))
    check('3. ...and the walls', [(x['net'], x['what']) for x in d.get('in_the_way', [])[:2]] == [('FENCE0', 'track'), ('FENCE1', 'track')], str(d))
    check('4. no violation but the two that stay', kinds == {'skew-out-of-range': 1, 'length-out-of-range': 1}
          and kinds0 == {'skew-out-of-range': 6, 'length-out-of-range': 2}, f'{kinds0} {kinds}')
    rest = lambda p: {n: c for n, c in copper(p).items() if n in ('F', 'S4', 'FENCE0', 'FENCE1')}               # noqa: E731
    check('4. nothing open, no other net changed, no via, no slant', not broken and rest(pcb) == rest(before) and not pcb.vias and not slanted(pcb),
          f'{broken} {len(slanted(pcb))}')
    check('4. the summary says so', [g['apart'] for g in said['groups']] in ([[6, 1], [2, 1]], [[2, 1], [6, 1]]) and said['tuned'] == 6 and said['added_mm'] > 20, str(said)[:300])
    again, twice, _t = step(out, os.path.join(td, 'again.kicad_pcb'))
    check('6. asked again, nothing changes', copper(again) == copper(pcb) and twice['tuned'] == 0, str(twice)[:200])
    from protected_nets import read_protected_nets
    held = read_protected_nets(out[:-len('kicad_pcb')] + 'kicad_pro')
    check('7. what is matched is recorded', set(held) == {'S1', 'S2', 'S3', 'S4', 'S_P', 'S_N', 'W1'} and set(held.values()) == {'length-matched'}, str(held))
    # the board as given: S1 as it is, S2 locked on it
    parts, tracks = straight({n: WAYS[n] for n in ('S1', 'S2')})
    given = write(os.path.join(td, 'given.kicad_pcb'), parts, tracks)
    lanes = ruled(td, 'lanes', lock=('S2', 'S3'), records={'S3': 'bus'})
    kept, _s, _t = step(lanes, os.path.join(td, 'kept.kicad_pcb'), '--given', given)
    check('5. a track of the given board stays', all(copper(kept)[n] == copper(before)[n] for n in ('S1', 'S2')) and lengths(kept)['S3'] >= top - 1, str(lengths(kept)))
    own, said, text = step(src, os.path.join(td, 'own.kicad_pcb'), '--given', src)
    check('5. where every track is the given board\'s nothing changes, and it says why', copper(own) == copper(before) and said['held'] and said['tuned'] == 0
          and "every track of theirs is the given board's" in text, text[-300:])
    kept, _s, _t = step(lanes, os.path.join(td, 'kept2.kicad_pcb'))
    check('5. without one a locked track does', copper(kept)['S3'] == copper(before)['S3'] and lengths(kept)['S1'] >= top - 1, str(lengths(kept)))
    import autoroute as AP
    path = os.path.join(td, 'kept.kicad_pcb')
    locked = lambda p: {p.nets[s.net_id].name for s in p.segments if s.locked}                                 # noqa: E731
    held, tight = read_protected_nets(path[:-len('kicad_pcb')] + 'kicad_pro'), locked(read(path))
    AP.unlock_lanes(path, given)
    check('7. a lane stays one, locked till the end', held.get('S3') == 'length-matched bus lane' and tight == {'S2', 'S3'} and locked(read(path)) == {'S2'},
          f'{held} {tight} {locked(read(path))}')


def an_area_and_kicads_word(td):
    import match_lengths as ML
    parts, tracks = straight({'S1': (20, 24), 'S4': (40, 30)})
    src = write(os.path.join(td, 'area.kicad_pcb'), parts, tracks, areas=[[(4, 14), (30, 14), (30, 19), (4, 19)]], rules=RULES)
    pcb, _s, _t = step(src, os.path.join(td, 'area_out.kicad_pcb'))
    ys = [y for s in pcb.segments if pcb.nets[s.net_id].name == 'S1' for y in (s.start_y, s.end_y)]
    check('8. a meander keeps out of an area without tracks', lengths(pcb)['S1'] >= 29 and min(ys) >= 19 + 0.1 + 0.2 - 1e-6, f'{lengths(pcb)} {min(ys)}')
    # (walls beside S1 but for 2 mm of its way)
    parts, tracks = straight({'S1': (20, 20), 'S4': (40, 30)})
    for k, (y, x0, x1) in enumerate(((19.55, 3, 11.5), (20.45, 3, 11.5), (19.55, 13.5, 27), (20.45, 13.5, 27))):
        parts[f'Q{k}'], parts[f'R{k}'] = (x0, y, [(f'FENCE{k}', 0, 0)]), (x1, y, [(f'FENCE{k}', 0, 0)])
        tracks.append((f'FENCE{k}', 'F.Cu', x0, y, x1, y))
    out = os.path.join(td, 'part_out.kicad_pcb')
    pcb, said, _t = step(write(os.path.join(td, 'part.kicad_pcb'), parts, tracks, rules=RULES), out)
    d = said['groups'][0]['left'].get('S1', {})
    from protected_nets import read_protected_nets
    check('3. a net with room for a part of what it lacks takes that part, is named, and is recorded as well', 22 < lengths(pcb)['S1'] < 28.5
          and abs(d.get('given_mm', 0) - (lengths(pcb)['S1'] - 20)) < 2e-3 and abs(d['mm'] - (lengths(pcb)['S1'] - 29)) < 2e-3
          and 'S1' in read_protected_nets(out[:-len('kicad_pcb')] + 'kicad_pro'), f"{lengths(pcb)['S1']} {d}")
    gives = d.get('gives_mm', {})
    check('3. ...it says the straight stretch it had, what meanders there give, its own among them, and what stands beside all of it',
          abs(d.get('straight_mm', 0) - 20) < 0.01 and d['given_mm'] - 0.1 < gives.get('as_it_stands', 0) < 8.5 and gives['without_tracks'] > 20
          and {x['net'] for x in d['in_the_way']} == {f'FENCE{k}' for k in range(4)}, str(d))
    # (a pair with 10 mm side by side between walls, then each by itself, with walls but for 1.5 mm of its way)
    parts, tracks = straight({'S4': (40, 70)})
    for n, y, d in (('S_P', 20, -1), ('S_N', 20.5, 1)):
        parts[f'A{n}'], parts[f'B{n}'] = (5, y, [(n, 0, 0)]), (28, y + 3 * d, [(n, 0, 0)])
        tracks += [(n, 'F.Cu', 5, y, 15, y), (n, 'F.Cu', 15, y, 18, y + 3 * d), (n, 'F.Cu', 18, y + 3 * d, 28, y + 3 * d)]
    for k, (x0, y, x1) in enumerate(((3, 19.55, 14), (3, 20.95, 14), *((x0, y, x1) for y in (16.55, 17.45, 23.05, 23.95) for x0, x1 in ((19.5, 22), (23.5, 30))))):
        parts[f'Q{k}'], parts[f'R{k}'] = (x0, y, [(f'FENCE{k}', 0, 0)]), (x1, y, [(f'FENCE{k}', 0, 0)])
        tracks.append((f'FENCE{k}', 'F.Cu', x0, y, x1, y))
    _p, said, _t = step(write(os.path.join(td, 'parted.kicad_pcb'), parts, tracks, rules=RULES), os.path.join(td, 'parted_out.kicad_pcb'))
    d = said['groups'][0]['left'].get('S_P', {})
    check('3. ...of a pair the stretch its two tracks share, and what the one runs by itself', abs(d.get('straight_mm', 0) - 20 - 18 ** 0.5) < 0.1
          and 1 < d['given_mm'] < d['gives_mm']['as_it_stands'] + 0.1, str(d))
    # (S1 on the front, S2 on the back)
    parts, tracks = straight({'S1': (10, 24), 'S2': (20, 24), 'S4': (30, 30)})
    tracks = [t for t in tracks if t[0] != 'S2'] + [('S2', 'F.Cu', 5, 20, 7, 20), ('S2', 'B.Cu', 7, 20, 27, 20), ('S2', 'F.Cu', 27, 20, 29, 20)]
    src = write(os.path.join(td, 'both.kicad_pcb'), parts, tracks, vias=[('S2', 7, 20), ('S2', 27, 20)], rules=RULES,
                zones=[('G', 'B.Cu', [(1, 60), (30, 60), (30, 70), (1, 70)])])
    asked = []

    def spoilt(gone, new):
        asked.append({s.layer for s in new})
        return {'B.Cu'} if len(asked) == 1 else set()
    pcb = read(src)
    with contextlib.redirect_stdout(io.StringIO()):
        gone, new, said = ML.match(pcb, src, None, spoilt=spoilt)
    now, start = lengths(pcb), lengths(read(src))
    check('9. the meanders on one layer go, the rest stays', asked == [{'F.Cu', 'B.Cu'}, {'F.Cu'}] and now['S1'] >= 29 and abs(now['S2'] - start['S2']) < 1e-6
          and {s.layer for s in [*gone, *new]} == {'F.Cu'} and said['groups'][0]['apart'] == [2, 1], f'{asked} {now} {said}')
    import kicad_oracle
    real, answers = kicad_oracle.links_on_the_board, {'after': {'G': 1, 'V': 2}, 'before': {'V': 2}}
    kicad_oracle.links_on_the_board = answers.get
    try:
        check('9. what KiCad finds open now and not before', ML.opened_by_kicad('before', 'after') == {'G'} and ML.opened_by_kicad('before', 'none here') == set())
    finally:
        kicad_oracle.links_on_the_board = real


#: a controller at x = 10 and a memory at x = 40, every net 30 mm straight: {net: (row, mm that its way is longer)}
LANE = {**{f'DDR_DQ{k}': (k, mm) for k, mm in enumerate((0, 2, 4, 1, 6, 3, 0, 5))}, 'DDR_DM0': (8, 2), 'DDR_DQS0_P': (9, 0), 'DDR_DQS0_N': (9.125, 0)}
ORDERS = {'DDR_A0': (12, 0), 'DDR_A1': (13, 4), 'DDR_BA0': (14, 2), 'DDR_RAS': (15, 1), 'DDR_CKE': (16, 5), 'DDR_CK_P': (17, 0), 'DDR_CK_N': (17.125, 0)}


def memory(td, name, nets, walls=(), on=(), back=None, **kw):
    """the rows 4 mm apart; a net that is longer makes one detour downwards, that of a P within that of its N. WALLS: tracks of others, a pad at either end;
    ON: the nets that go on to a second memory, 30 mm further; BACK {net: mm that its way back is longer}: those that pass under the first one, go to
    the second and come back from there"""
    chip, chips, tracks, vias, back = [], [], [], [], back or {}
    for n, (row, more) in nets.items():
        y, left, right, d = 4 + 4 * row, *((15.5, 17.5) if n.endswith('_P') else (15, 18)), more / 2
        chip.append((n, 0, y))
        chips.append((n, 0, y))
        its = [(10, y), (left, y), (left, y + d), (right, y + d), (right, y), (40, y)] if d else [(10, y), (40, y)]
        if n in back:
            e, a, b, under = back[n] / 2, right + 42, left + 42, [(11.5, y), *(its[1:-1] if d else []), (71.5, y)]
            its = [(71.5, y), (70, y), *([(a, y), (a, y + e), (b, y + e), (b, y)] if e else []), (40, y)]
            tracks += [(n, 'F.Cu', 10, y, 11.5, y), *((n, 'B.Cu', *a, *b) for a, b in zip(under, under[1:]))]
            vias += [(n, 11.5, y), (n, 71.5, y)]
        tracks += [(n, 'F.Cu', *a, *b) for a, b in zip(its, its[1:])]
    chip += [(f'NC{k}', -3, 5 + 0.8 * k) for k in range(20)]                # (the controller has more pads)
    ends = {f'{e}{k}': (*t[2 + 2 * (e == 'R'):4 + 2 * (e == 'R')], [(t[0], 0, 0)]) for k, t in enumerate(walls) for e in 'QR'}
    if on or back:
        ends['U3'], kw['w'] = (70, 0, [c for c in chips if c[0] in on or c[0] in back]), 90
        tracks += [(n, 'F.Cu', 40, 4 + 4 * nets[n][0], 70, 4 + 4 * nets[n][0]) for n in on]
    return write(os.path.join(td, name + '.kicad_pcb'), {'U1': (10, 0, chip), 'U2': (40, 0, chips), **ends}, [*tracks, *walls], vias=vias, h=135, **kw)


def arrivals(path):
    """{net: ps between the controller and the memory}, read anew from the file"""
    import match_lengths as ML
    pcb, out = read(path), {}
    for wave in ML.dram_groups(pcb, path):
        for g in wave:
            g.read(pcb)
            out.update({pcb.nets[n].name: ps for n, ps in g.lengths.items()})
    return out


def from_lead(ps, nets, lead):
    """how far from the middle of its LEAD's two tracks the farthest of NETS arrives"""
    at = (ps[lead + '_P'] + ps[lead + '_N']) / 2
    return max(abs(ps[n] - at) for n in nets if n in ps)


def arms_apart(pcb, net):
    """the least distance, middle to middle, of two tracks of the net that run beside each other for more than 0.3 mm"""
    its, out = [s for s in pcb.segments if pcb.nets[s.net_id].name == net], math.inf
    for k, s in enumerate(its):
        for t in its[k + 1:]:
            if s.layer == t.layer and abs(s.start_x - s.end_x) < 1e-6 and abs(t.start_x - t.end_x) < 1e-6:
                on = min(max(s.start_y, s.end_y), max(t.start_y, t.end_y)) - max(min(s.start_y, s.end_y), min(t.start_y, t.end_y))
                out = min(out, abs(s.start_x - t.start_x)) if on > 0.3 else out
    return out


def without_rules(td):
    import match_lengths as ML
    src = memory(td, 'ddr', {**LANE, **ORDERS})
    out = os.path.join(td, 'ddr_out.kicad_pcb')
    pcb, said, text = step(src, out)
    was, now, mm = arrivals(src), arrivals(out), lengths(pcb)
    check('10. each bit within 5 ps of the strobe, each address within 25 of the clock and brought no nearer', from_lead(was, LANE, 'DDR_DQS0') > 35 and from_lead(now, LANE, 'DDR_DQS0') <= 5
          and from_lead(was, ORDERS, 'DDR_CK') > 25 >= from_lead(now, ORDERS, 'DDR_CK') > 20 and [g['apart'][1] for g in said['groups']] == [0, 0] and not any(g['declared'] for g in said['groups']),
          f'{now} {str(said)[:300]}')
    check('10. the strobe, the shortest of them, is made longer', now['DDR_DQS0_P'] > was['DDR_DQS0_P'] + 25, f"{was['DDR_DQS0_P']} {now['DDR_DQS0_P']}")
    kinds, broken = grade(out)
    check('10. no violation, nothing open', not kinds and not broken and not slanted(pcb), f'{kinds} {broken}')
    check('10. the strobe with its partner', abs(mm['DDR_DQS0_P'] - mm['DDR_DQS0_N']) < 1e-3 and beside(pcb, 'DDR_DQS0_P', 'DDR_DQS0_N') == (0, {0.5}), str(beside(pcb, 'DDR_DQS0_P', 'DDR_DQS0_N')))
    check('10. arms three widths apart where there is ground', abs(arms_apart(pcb, 'DDR_DQ0') - 0.8) < 1e-3, str(arms_apart(pcb, 'DDR_DQ0')))
    lane = next(g for g in said['groups'] if g['name'].startswith('byte'))
    check('10. what is said of it', lane['lead']['nets'] == ['DDR_DQS0_N', 'DDR_DQS0_P'] and lane['lead']['is'] == 'strobe' and lane['unit'] == 'ps' and lane['worst'][0] > 35
          and abs(lane['worst'][1] - from_lead(now, LANE, 'DDR_DQS0')) < 0.1 and 'were it a DDR3, good at its top speed (AMD UG933)' in text, f'{lane} {text[-900:]}')
    again, twice, _t = step(out, os.path.join(td, 'ddr_again.kicad_pcb'))
    check('6. a memory matched already stays as it is', copper(again) == copper(pcb) and twice['tuned'] == 0, str(twice)[:200])
    _w, less, _t = step(src, os.path.join(td, 'ddr30.kicad_pcb'), '--tolerance', '30')
    check('10. with 30 ps less is laid', 0 < less['added_mm'] < said['added_mm'] / 2, f"{less['added_mm']} {said['added_mm']}")
    step(src, os.path.join(td, 'ddr10.kicad_pcb'), '--tolerance', '10')
    ten = arrivals(os.path.join(td, 'ddr10.kicad_pcb'))
    check('10. ...with 10 ps the addresses are as near to the clock as the bits to the strobe', from_lead(ten, ORDERS, 'DDR_CK') <= 5 and from_lead(ten, LANE, 'DDR_DQS0') <= 5, str(ten))
    ca = lambda last: {'DDR_CK_P': (17, 0), 'DDR_CK_N': (17.125, 0), 'DDR_CKE': (16, 0), **{f'DDR_CA{k}': (18 + k, 0) for k in range(last + 1)}}       # noqa: E731
    held = {what: {g.by: (g.high, g.aim, g.stay, g.lines) for w in ML.dram_groups(read(f), f, given) for g in w} for what, given, f in (
        ('with a bank', None, src), ('over CA0 to CA5', None, memory(td, 'ca5', {**LANE, **ca(5)})), ('over CA0 to CA9', None, memory(td, 'ca9', {**LANE, **ca(9)})), ('told', 30, src))}
    check('10. addresses read once a clock are held to 25 ps, those read twice to 10 as the bits are; the two lines of the clock to 10; and all to what --tolerance says', held == {
        'with a bank': {'strobe': (10, 5, 10, 10), 'clock': (25, 24, 50, 10)}, 'over CA0 to CA5': {'strobe': (10, 5, 10, 10), 'clock': (25, 24, 50, 10)},
        'over CA0 to CA9': {'strobe': (10, 5, 10, 10), 'clock': (10, 5, 10, 10)}, 'told': {'strobe': (30, 15, 30, 30), 'clock': (30, 15, 30, 30)}}, str(held))
    # (nothing laid of the lane but its strobe, and of the addresses all but one)
    src_ = memory(td, 'bare', {n: v for n, v in {**LANE, **ORDERS}.items() if 'DQ' not in n or 'DQS' in n and n != 'DDR_DM0'})
    pcb = read(src_)
    pcb.segments = [s for s in pcb.segments if pcb.nets[s.net_id].name != 'DDR_A1']
    with contextlib.redirect_stdout(io.StringIO()):
        said = ML.match(pcb, src_)[2]
    line = next((ML.line_of(g) for g in said['groups'] if 'command' in g['name']), '')
    check('10. an address that no track joins: said, and no word of what the rest is good for', '1 of its nets not joined by tracks' in line and 'good for' not in line, line or str(said)[:300])
    # (the two tracks of the clock 4 mm apart, one 1 mm longer than the other: each has a meander of its own)
    far_ck = {**{n: v for n, v in ORDERS.items() if 'CK_' not in n}, 'DDR_CK_P': (17, 0), 'DDR_CK_N': (18, 1), 'DDR_A2': (19, 8)}
    apart = os.path.join(td, 'apart_out.kicad_pcb')
    step(memory(td, 'apart', {**LANE, **far_ck}), apart)
    now = arrivals(apart)
    check('10. a clock whose two tracks run apart: each is made longer, and they arrive together', from_lead(now, far_ck, 'DDR_CK') <= 25
          and abs(now['DDR_CK_P'] - now['DDR_CK_N']) <= 5 and now['DDR_CK_P'] > 188, str({n: now[n] for n in far_ck}))
    # (the same clock, its one track between walls but for 1.5 mm of its way)
    walls = [(f'G{x0}{dy}', 'F.Cu', x0, 76 + dy, x1, 76 + dy) for x0, x1 in ((11, 24), (25.5, 39)) for dy in (-0.45, 0.45)]
    _p, said, text = step(memory(td, 'held_ck', {**LANE, **far_ck, 'DDR_CK_N': (18, 0), 'DDR_A2': (19, 16)}, walls), os.path.join(td, 'held_ck_out.kicad_pcb'))
    lead = next(g['lead'] for g in said['groups'] if 'command' in g['name'])
    check('10. ...of a clock that can go no further what the track with the least ground has, and what stands beside that', lead.get('straight_mm') == 30
          and 0 < lead['given_mm'] - 0.1 < lead['gives_mm']['as_it_stands'] < 5 and lead['in_the_way'][0]['net'].startswith('G') and 'no more ground for the clock: G' in text, f'{lead} {text[-900:]}')
    all_ = {**LANE, **ORDERS}
    of = lambda name, nets, **kw: [g.name for w in ML.groups_on(read(f), f) for g in w] if (f := memory(td, name, nets, **kw)) else None   # noqa: E731
    check('11. a DDR has two groups', len(of('d0', all_)) == 2, str(of('d0', all_)))
    check('11. without a strobe: none', of('d1', {n: v for n, v in all_.items() if 'DQS' not in n}) == [])
    check('11. with a strobe and no command of a DRAM: none', of('d2', {**LANE, 'DDR_CK_P': (17, 0), 'DDR_CK_N': (17.125, 0)}) == [])
    # a rule that holds two of the bits: they stay inside it, and all others go with the strobe as on a board without rules
    rule = '(version 1)\n(rule "own" (condition "A.NetName == \'DDR_DQ0\' || A.NetName == \'DDR_DQ3\'") (constraint length (min 30.5mm) (max 32mm)))\n'
    check('11. a rule of the board for two of its nets: that, and the memory\'s groups as well', sorted(of('d3', all_, rules=rule)) == ['byte_lane_0, U1 to U2', 'command_address, U1 to U2', 'own'])
    held = os.path.join(td, 'held_out.kicad_pcb')
    pcb, said, text = step(memory(td, 'held', all_, rules=rule), held)
    now, mm, left = arrivals(held), lengths(pcb), {n: d for g in said['groups'] for n, d in g['left'].items()}
    free = [n for n in LANE if n not in ('DDR_DQ0', 'DDR_DQ3')]
    check('11. ...the two inside their rule, as near to the strobe as that lets them, and named', all(30.5 <= mm[n] <= 32 + 1e-6 for n in ('DDR_DQ0', 'DDR_DQ3'))
          and mm['DDR_DQ0'] > 31.8 and set(left) == {'DDR_DQ0', 'DDR_DQ3'} and left['DDR_DQ0']['ps'] < 0 and 'DDR_DQ0' in text, f'{mm} {left}')
    # (KiCad rounds each piece of a net to a whole nanometre and adds them up: one drawn to the last digit of its limit is over it as often as not)
    check('11. ...and as far from its limit as the rounding of all its pieces may carry it', 0.0005 <= 32 - mm['DDR_DQ0'] < 0.01, f"{mm['DDR_DQ0']}")
    said_ = {'name': 'r', 'unit': 'mm', 'nets': 2, 'apart': [1, 1], 'window': [1.0, 2.0]}
    check('11. a net a few nanometres out: said with its digits, and the right way', '0.000004 too long' in ML.line_of({**said_, 'left': {'N': {'mm': 4e-6}}})
          and '0.000004 too short' in ML.line_of({**said_, 'left': {'N': {'mm': -4e-6}}}) and '1.50 too long' in ML.line_of({**said_, 'left': {'N': {'mm': 1.5}}}),
          ML.line_of({**said_, 'left': {'N': {'mm': 4e-6}}}))
    check('11. ...the others within the limit of the strobe', from_lead(now, free, 'DDR_DQS0') <= 10 and from_lead(now, ORDERS, 'DDR_CK') <= 25, str(now))
    # (a rule leaves DQ0 0.05 mm, less than the smallest bump there is)
    rule = '(version 1)\n(rule "own" (condition "A.NetName == \'DDR_DQ0\'") (constraint length (max 30.05mm)))\n'
    pcb, said, _t = step(memory(td, 'hair', all_, rules=rule), os.path.join(td, 'hair_out.kicad_pcb'))
    check('11. a net whose rule leaves it less than the smallest bump gets none', lengths(pcb)['DDR_DQ0'] <= 30.05 and next(g for g in said['groups'] if g['declared'])['apart'] == [0, 0],
          str(lengths(pcb)['DDR_DQ0']))
    long_ = {**LANE, 'DDR_DQ7': (22, 70)}
    pcb, said, text = step(memory(td, 'far', {**long_, **ORDERS}), os.path.join(td, 'far_out.kicad_pcb'))
    lane = next(g for g in said['groups'] if g['name'].startswith('byte'))
    now = arrivals(os.path.join(td, 'far_out.kicad_pcb'))
    check('12. one bit far too long: the others not drawn out to it', lane['apart'][1] == 1 and list(lane['left']) == ['DDR_DQ7'] and lane['left']['DDR_DQ7']['ps'] > 300
          and lane['left']['DDR_DQ7']['mm'] > 50 and from_lead(now, [n for n in LANE if n != 'DDR_DQ7'], 'DDR_DQS0') <= 5 and 'fault' not in lane, f'{lane} {now}')
    # (the rows 1.2 mm apart, so that no bit has the ground to follow it)
    stray = {**LANE, 'DDR_DQS0_P': (22, 90), 'DDR_DQS0_N': (22.125, 90)}
    walls = [(f'G{k}', 'F.Cu', 12, 4 + 4 * k + dy, 38, 4 + 4 * k + dy) for k in range(9) for dy in (-0.75, 0.75)]
    pcb, said, text = step(memory(td, 'stray', {**stray, **ORDERS}, walls), os.path.join(td, 'stray_out.kicad_pcb'))
    lane, now = next(g for g in said['groups'] if g['name'].startswith('byte')), arrivals(os.path.join(td, 'stray_out.kicad_pcb'))
    bits = [now[n] for n in LANE if 'DQS' not in n]
    check('12. a strobe far too long: a fault of the routing, with its numbers, and the bits are with one another', lane.get('fault', {}).get('ps', 0) > 100 and lane['fault']['mm'] > 15
          and lane['fault']['together'] == 9 and max(bits) - min(bits) <= 20 and 'FAULT OF THE ROUTING: the strobe DDR_DQS0_N / DDR_DQS0_P arrives' in text, f'{lane} {now} {text[-900:]}')
    # (DQ0 between walls but for 1.4 mm of its way, and on to a resistor 20 mm further; A0 between walls all the way to the memory nearer by, and but
    # for 1.5 mm from there to the one behind it; three others so late that the clock goes farther from A0 than it may be)
    walls = [(f'G{x0}{dy}', 'F.Cu', x0, y + dy, x1, y + dy) for y, x0, x1 in ((4, 11, 24), (4, 25.4, 39), (52, 11, 39), (52, 41, 54), (52, 55.5, 69)) for dy in (-0.45, 0.45)]
    src = memory(td, 'two', {**LANE, **ORDERS, 'DDR_A1': (13, 12), 'DDR_BA0': (14, 12), 'DDR_CKE': (16, 12)}, [*walls, ('DDR_DQ0', 'F.Cu', 40, 4, 60, 4)], on=[*ORDERS])
    said = step(src, os.path.join(td, 'two_out.kicad_pcb'))[1]
    left = {g['name'].split('_')[0] + g['name'][-3:]: g['left'] for g in said['groups']}
    d, near, far = left['byte U2'].get('DDR_DQ0', {}), *(left['command ' + u].get('DDR_A0', {}) for u in ('U2', 'U3'))
    check('18. a bit left short: only what lies on its way is ground for it, not the stub to a resistor', d.get('straight_mm') == 30
          and 0 < d['given_mm'] - 0.1 < d['gives_mm']['as_it_stands'] < 5, str(d))
    check('18. an address on two memories: for the nearer the way there, for the other what comes after it', near.get('straight_mm') == 30 == far.get('straight_mm')
          and near['given_mm'] == near['gives_mm']['as_it_stands'] == 0 < far['given_mm'] - 0.1 < far['gives_mm']['as_it_stands'] < 5, f'{near} {far}')
    # (to the nearer memory, by way of the other, all bits have equally far: matched for that first, nothing could be done for the other. The strobe's two rows
    # leave room for their vias)
    lane, back = {**LANE, 'DDR_DQS0_N': (9.25, 0)}, {n: 6 - mm for n, (_row, mm) in LANE.items()}
    src, out = memory(td, 'back', {**lane, **ORDERS}, on=[*ORDERS], back=back), os.path.join(td, 'back_out.kicad_pcb')
    pcb = read(src)
    order = [[g.name.split('_')[0] + g.name[-3:] for g in wave] for wave in ML.dram_groups(pcb, src)]
    pcb.segments, pcb.vias = [], []
    bare = [[g.name.split('_')[0] + g.name[-3:] for g in wave] for wave in ML.dram_groups(pcb, src)]
    check('19. the memory that a group\'s lines come to first is the first, whichever stands nearer; without a track the nearer',
          [set(w) for w in order] == [{'byte U3', 'command U2'}, {'byte U2', 'command U3'}] and [set(w) for w in bare] == [{'byte U2', 'command U2'}, {'byte U3', 'command U3'}],
          f'{order} {bare}')
    said = step(src, out)[1]
    left = {g['name'].split('_')[0] + g['name'][-3:]: (g['apart'], g['worst']) for g in said['groups']}
    check('19. ...and both are matched, for both groups', set(left) == {'byte U2', 'byte U3', 'command U2', 'command U3'} and left['byte U3'][0][0] > 3
          and all(a[1] == 0 for a, _w in left.values()), str(left))
    levels, some = ML._levels, lambda **kw: {**dict.fromkeys('abcdePN', 999.0), **kw}                          # noqa: E731
    lead = lambda at, **kw: {'P': at + 1.0, 'N': at - 1.0, **kw}                                              # noqa: E731
    check('13. all are late: the lead goes to where the latest is half the limit behind it', levels(lead(100, a=120, b=110, c=90), some(), 'PN', 10) == (115, 115))
    check('13. the lead has no ground: it stays, and so do they', levels(lead(100, a=120, b=110, c=90), some(P=0.0), 'PN', 10) == (100, 100))
    check('13. two tracks of the lead 12 ps apart are first brought together', levels({'P': 100, 'N': 88, 'a': 95}, some(), 'PN', 10) == (100, 100))
    check('13. one that cannot follow: not so far that it is left the farthest', 105 <= levels(lead(100, a=130, b=100, c=100), some(b=0.0), 'PN', 10)[0] <= 125,
          str(levels(lead(100, a=130, b=100, c=100), some(b=0.0), 'PN', 10)))
    check('13. one three times as late as is usual: nobody follows it', levels(lead(100, a=100, b=101, c=340), some(), 'PN', 10) == (100, 100))
    top, level = levels(lead(200, a=100, b=105, c=110, d=95), some(a=20.0, b=20.0, c=20.0, d=20.0), 'PN', 10)
    check('13. a lead that none can follow: they go as near to it as they can come together', top == 200 and 115 <= level <= 135, f'{top} {level}')
    check('13. without a lead: with one another', levels({'a': 100, 'b': 90, 'c': 125}, some(), '', 10)[1] in (125, 120), str(levels({'a': 100, 'b': 90, 'c': 125}, some(), '', 10)))
    late, held = {'P': 100, 'N': 100, 'a': 140, 'b': 95, 'c': 90}, {'P': 50.0, 'N': 50.0}
    check('13. one 40 ps late, that the others cannot all follow: the lead goes out to it where that is more than it may stay off, and stays where it is not',
          [ML._levels(late, held, 'PN', most, aim=24) for most in (25, 50)] == [(116, 116), (100, 100)], str([ML._levels(late, held, 'PN', most, aim=24) for most in (25, 50)]))
    check("17. AMD's limits: 10 ps at every speed, 50 with a memory rated a speed or two faster, 151 nowhere",
          ML.good_for(10, 'strobe') == [(1333, 1333), (1066, 1066), (800, 800)] and ML.good_for(50, 'strobe') == [(1333, 1866), (1066, 1600), (800, 1066)]
          and ML.good_for(103, 'clock') == [(1066, 1600), (800, 1333)] and ML.good_for(151, 'clock') == [], f"{ML.good_for(50, 'strobe')} {ML.good_for(103, 'clock')}")


def given_back(td):
    """a meander that went and comes back where another net's track lies by then"""
    import match_lengths as ML
    from kicad_parser import Segment
    from pull_straight import rules_of, runs_own
    from signal_time import SignalTime
    src = write(os.path.join(td, 'back.kicad_pcb'), *straight({'A': (20, 30), 'B': (40, 30)}))
    pcb = read(src)
    with contextlib.redirect_stdout(io.StringIO()):
        config = rules_of(pcb, src)
    tuner = ML._Tuner(pcb, src, config, {id(s): s for s in runs_own(pcb, None)}, {}, SignalTime(pcb))
    a, b = (next(i for i, n in pcb.nets.items() if n.name == name) for name in 'AB')
    tuner.mm.update({a: 30.0, b: 30.0})
    mark, piece = tuner.mark(), tuner.singles(a)[0]
    laid = tuner.lay(piece, tuner_bumps(piece))
    gone = tuner.back_to(mark)
    tuner.again(gone)
    alone, other = tuner.unclear(gone), Segment(18, 20.7, 22, 20.7, 0.2, 'F.Cu', b)
    pcb.segments, pcb._foreign_seg_arr_cache = [*pcb.segments, other], None
    beside = tuner.unclear(gone)
    tuner.back_to(mark)
    check('20. a meander given back is named where another net lies by then, and only while it is there', laid and not alone and beside == gone and not tuner.unclear(gone),
          f'{laid} {len(alone)} {len(beside)} {len(gone)}')


def drawn_apart(td):
    """close arms, once every net is drawn"""
    import match_lengths as ML
    from pull_straight import rules_of, runs_own
    from signal_time import SignalTime
    parts, tracks = straight({'A': (20, 30), 'B': (40, 30), 'W1': (39, 30), 'W2': (41, 30)})
    src = write(os.path.join(td, 'apart_later.kicad_pcb'), parts, tracks)
    pcb = read(src)
    with contextlib.redirect_stdout(io.StringIO()):
        config = rules_of(pcb, src)
    times = SignalTime(pcb)
    tuner = ML._Tuner(pcb, src, config, {id(s): s for s in runs_own(pcb, None)}, {}, times)
    a, b = (next(i for i, n in pcb.nets.items() if n.name == name) for name in 'AB')
    for n in (a, b):
        tuner.ends[n], tuner.ways[n] = pcb.nets[n].pads, times.way(n, *pcb.nets[n].pads)
        tuner.bring((n,), {n: ML._Goal('ps')}, lambda wide, n=n: tuner.singles(n, wide=wide), 0.9 * tuner.gives(tuner.singles(n), ML.SHORT_REACH, 'ps'), ML.SHORT_REACH, (1,))
    was, before = {n: (tuner.has(n, 'ps'), tuner.added[n]) for n in (a, b)}, copper(pcb)
    close = [round(arms_apart(pcb, n), 3) for n in 'AB']
    out, after = ML._spread(tuner, {n: (was[n][0], 5.0) for n in (a, b)}, lambda *_a: None), copper(pcb)
    now = {n: (tuner.has(n, 'ps'), tuner.added[n]) for n in (a, b)}
    check('22. arms one width apart are drawn three widths apart, the net as late as before on less track',
          close == [0.4, 0.4] and round(arms_apart(pcb, 'A'), 3) == 0.8 and abs(now[a][0] - was[a][0]) < 1 and now[a][1] < was[a][1] - 5
          and [n for n in out] == [a] and [round(v, 3) for v in out[a]] == [round(was[a][1] - now[a][1], 3), 0.2, 0.6], f'{close} {arms_apart(pcb, "A")} {was} {now} {out}')
    check('22. ...and stay as they were where two walls leave no room', after['B'] == before['B'] and now[b] == was[b] and copper(pcb)['A'] != before['A'], f'{was} {now}')
    # (single bumps of A's, and a track of B's that ends in the mouth of each: clear of the bump, but not of the straight piece in whose place it stands)
    from kicad_parser import Segment
    src = write(os.path.join(td, 'mouth.kicad_pcb'), *straight({'A': (20, 30), 'B': (40, 30)}))
    real, near = ML._Tuner.clear_since, {}
    for name, others, asks in (('alone', (), real), ('beside', range(3, 28, 5), real), ('beside, not asked', range(3, 28, 5), lambda *_a: True)):
        pcb = read(src)
        times = SignalTime(pcb)
        tuner = ML._Tuner(pcb, src, config, {id(s): s for s in runs_own(pcb, None)}, {}, times)
        a, b = (next(i for i, n in pcb.nets.items() if n.name == name) for name in 'AB')
        tuner.ends[a], tuner.ways[a] = pcb.nets[a].pads, times.way(a, *pcb.nets[a].pads)
        laid = tuner.lay(tuner.singles(a)[0], [(x, 1, 1.0) for x in range(3, 28, 5)])
        came = [Segment(5.2 + x, 17, 5.2 + x, 19.63, 0.2, 'F.Cu', b) for x in others]
        pcb.segments, pcb._foreign_seg_arr_cache = [*pcb.segments, *came], None
        tuner.room.moved(came or pcb.segments[:1])
        clear = lambda: all(tuner.clears(s.start_x, s.start_y, s.end_x, s.end_y, 'F.Cu', a, 0.2) for s in pcb.segments if s.net_id == a)                           # noqa: B023,E731
        before, ML._Tuner.clear_since = clear(), asks
        try:
            out = ML._spread(tuner, {a: (tuner.has(a, 'ps'), 5.0)}, lambda *_a: None)
        finally:
            ML._Tuner.clear_since = real
        near[name] = laid and before, a in out, clear()
    check('22. one does not lie straight again where another net has a track by now, too near for that', near == {'alone': (True, True, True), 'beside': (True, False, True), 'beside, not asked': (True, True, False)}, near)
    # (four bits 1.4 mm apart, their strobe 30 mm longer)
    lane = {**{f'DDR_DQ{k}': (0.35 * k, 0) for k in range(4)}, 'DDR_DQS0_P': (1.47, 30), 'DDR_DQS0_N': (1.595, 30)}
    src, out = memory(td, 'crowd', {**lane, **ORDERS}), os.path.join(td, 'crowd_out.kicad_pcb')
    pcb, said, _text = step(src, out)
    kinds, broken = grade(out)
    with contextlib.redirect_stdout(io.StringIO()):
        real, ML._spread = ML._spread, lambda *_a: {}
        try:
            _gone, _new, without = ML.match(read(src), src)
        finally:
            ML._spread = real
    ends = lambda its: [(g['apart'][1], round(g['worst'][1], 1)) for g in its['groups']]                     # noqa: E731
    check('22. the bit at the edge of a crowded byte is, for the same delay, and no net is farther from its strobe for it', list(said['spread']) == ['DDR_DQ0'] and said['spread']['DDR_DQ0'][1:] == [0.2, 0.6]
          and round(arms_apart(pcb, 'DDR_DQ0'), 3) == 0.8 and ends(said) == ends(without) and abs(without['added_mm'] - said['added_mm'] - said['spread']['DDR_DQ0'][0]) < 0.05
          and not kinds and not broken, f"{said['spread']} {ends(said)} {ends(without)} {without['added_mm']} {said['added_mm']} {kinds} {broken}")


def drawn_wide(td):
    """the widths, once all is matched"""
    def last(src, dst, nets, mm):
        r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), src, dst, '--rails-only', '--power-nets', *nets, '--power-nets-widths', *[str(mm)] * len(nets)],
                           capture_output=True, text=True, encoding='utf-8', errors='replace')
        if r.returncode or 'JSON_SUMMARY: ' not in r.stdout or 'skipped' in r.stdout:
            raise AssertionError(f'BROKEN TEST: the last step failed ({r.returncode})\n{(r.stdout + r.stderr)[-1500:]}')
        return r.stdout

    def wide(path, mm):
        """{net: the share of its length that is MM wide}"""
        its = {}
        for s in read(path).segments:
            on = its.setdefault(s.net_id, [0.0, 0.0])
            on[s.width >= mm - 1e-6] += math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
        return {n.name: round(its[i][1] / sum(its[i]), 2) for i, n in read(path).nets.items() if i in its}
    bits, strobe = [n for n in LANE if 'DQS' not in n], ['DDR_DQS0_P', 'DDR_DQS0_N']
    off = lambda path, n: from_lead(arrivals(path), [n], 'DDR_DQS0')                                          # noqa: E731
    # (how much longer DQ3 may be to arrive a third of a picosecond inside the 10 that it may be late)
    lane = {**dict.fromkeys(bits, 0), 'DDR_DQ3': 0.5}
    one, two = (memory(td, f'edge{k}', {**{n: (row, k * lane.get(n, 0)) for n, (row, _mm) in LANE.items()}, **ORDERS}) for k in (0, 1))
    lane['DDR_DQ3'] = round(0.5 * (9.7 - off(one, 'DDR_DQ3')) / (off(two, 'DDR_DQ3') - off(one, 'DDR_DQ3')), 3)
    src, out = memory(td, 'edge', {**{n: (row, lane.get(n, 0)) for n, (row, _mm) in LANE.items()}, **ORDERS}, records={**dict.fromkeys([*bits, *strobe, 'ALONE'], 'length-matched')},
                      walls=[('ALONE', 'F.Cu', 10, 100, 40, 100)]), os.path.join(td, 'edge_wide.kicad_pcb')
    was = off(src, 'DDR_DQ3')
    text = last(src, out, [*bits, *strobe, 'ALONE'], 0.3)
    got, late = wide(out, 0.3), {n: off(out, n) for n in bits}
    check('23. the bits that were matched are as wide as asked, each within its 10 ps', 9.5 < was < 10 and max(late.values()) <= 10 and all(got[n] > 0.9 for n in bits if n != 'DDR_DQ3'), f'{was} {got} {late}')
    check('23. ...the one that would be too late by it is as it was, and named', got['DDR_DQ3'] == 0 and abs(late['DDR_DQ3'] - was) < 0.01
          and 'would leave the limits they were matched to: DDR_DQ3\n' in text, f'{got} {text[-600:]}')
    check('23. ...and so are the two lines of the strobe, and a net matched by nobody knows what', got['DDR_DQS0_P'] == got['DDR_DQS0_N'] == got['ALONE'] == 0, str(got))
    kinds, broken = grade(out)
    check('23. no violation, nothing open', not kinds and not broken, f'{kinds} {broken}')


def a_link(td):
    import match_lengths as ML
    from fast_nets import save_length_groups
    pairs = lambda its: {f'{n}_{s}': (row + k / 8, more) for n, (row, more) in its.items() for k, s in enumerate('PN')}          # noqa: E731
    link = pairs({'CSI0_CLK': (0, 0), 'CSI0_D0': (4, 4), 'CSI0_D1': (8, 10)})
    src, out = memory(td, 'link', link), os.path.join(td, 'link_out.kicad_pcb')
    whose = lambda f: [(g.name, len(g.nets), g.by) for w in ML.groups_on(read(f), f) for g in w]                                  # noqa: E731

    def far(path):
        pcb = read(path)
        g = next(g for w in ML.groups_on(pcb, path) for g in w)
        g.read(pcb)
        return {pcb.nets[n].name: ps for n, ps in g.lengths.items()}
    pcb, said, text = step(src, out)
    was, now, mm = far(src), far(out), lengths(pcb)
    check('24. the lanes of a link and the clock pair they are read by are one group, by their names', whose(src) == [('CSI0 (MIPI)', 6, 'clock')], str(whose(src)))
    check('24. ...each lane arrives within 5 ps of the clock, which was the first by 50', from_lead(was, link, 'CSI0_CLK') > 50 and from_lead(now, link, 'CSI0_CLK') <= 5
          and said['groups'][0]['apart'] == [4, 0] and 'Group CSI0 (MIPI)' in text, f'{was} {now}')
    check('24. ...the two lines of each beside each other, as long as each other', all(beside(pcb, f'{n}_P', f'{n}_N')[0] == 0 and 0.5 in beside(pcb, f'{n}_P', f'{n}_N')[1] and abs(mm[f'{n}_P'] - mm[f'{n}_N']) <= 0.1 for n in ('CSI0_CLK', 'CSI0_D0', 'CSI0_D1')),
          f"{[beside(pcb, f'{n}_P', f'{n}_N') for n in ('CSI0_CLK', 'CSI0_D0', 'CSI0_D1')]} {mm}")
    kinds, broken = grade(out)
    check('24. ...no violation, nothing open', not kinds and not broken and not slanted(pcb), f'{kinds} {broken}')
    timed = ML.timed_pairs(read(src), src)
    check('24. what a lane takes too much counts for the four other lines of the link, where the pairs are laid', set(timed.values()) == {(4, 30.0)} and len(timed) == 6 and ML.timed_pairs(read(src), src, links=False) == {}, str(timed))
    hdmi = pairs({'HDMI_CK': (0, 0), 'HDMI_D0': (4, 4), 'HDMI_D1': (8, 10)})
    port, drawn = memory(td, 'hdmi', hdmi), os.path.join(td, 'hdmi_out.kicad_pcb')
    step(port, drawn)
    was, now = far(port), far(drawn)
    lane = lambda its, n: from_lead(its, [f'{n}_P', f'{n}_N'], 'HDMI_CK')                                     # noqa: E731
    check('24. an HDMI lane may be 50 ps from its clock: the one that is farther off is brought nearer, the other stays as it is',
          lane(was, 'HDMI_D1') > 50 >= lane(now, 'HDMI_D1') and 10 < lane(was, 'HDMI_D0') < 50 and all(abs(was[n] - now[n]) < 1 for n in hdmi if 'D1' not in n and 'CK' not in n),
          f'{was} {now}')
    check('24. ...and a --tolerance that is given counts for it as well', [g.high for w in ML.groups_on(read(port), port, 7.0) for g in w] == [7.0])
    alone = {n: v for n, v in link.items() if 'CLK' not in n}
    check('24. none without a clock pair; none on a bus whose clock is one line', whose(memory(td, 'link1', alone)) == whose(memory(td, 'link2', {'SD_CLK': (0, 0), 'SD_CMD': (1, 0), **{f'SD_D{k}': (2 + k, k) for k in range(4)}})) == [])
    told = memory(td, 'link3', link)
    with contextlib.redirect_stdout(io.StringIO()):
        save_length_groups(told, {'camera': {'nets': sorted(link), 'tolerance_ps': 20, 'by': ['CSI0_CLK_P', 'CSI0_CLK_N'], 'why': 'its datasheet'}})
    check('24. where the lanes are on record, the record alone counts', [n for n, *_rest in whose(told)] == ['camera, U1 to U2'], str(whose(told)))
    from fast_nets import clocked_links
    names = {'HDMI_RX_0_TMDS_CLOCK': 0, 'HDMI_RX_0_TMDS_DATA_2': 4, 'HTXC': 8, 'HTX0': 12, 'DSI_C': 16, 'DSI_D3': 20, 'LVDS7': 24}
    got = [(n, len(nets)) for n, nets, *_rest in clocked_links(read(memory(td, 'link4', pairs({n: (row, 0) for n, row in names.items()}))))]
    check('24. lanes and clocks as designers call them', got == [('HDMI RX0 TMDS (HDMI, DVI or DisplayPort)', 4), ('DSI (MIPI)', 4)], str(got))


def tuner_bumps(piece):
    """one bump of 1 mm to either side in the middle of a piece"""
    x = math.dist(piece.a, piece.b) / 2
    return [(x, 1, 1.0), (x + 2 * piece.step, -1, 1.0)]


def the_chain(td):
    import autoroute as AP
    old = {'open': 1, 'drc': 3, 'drc_by_type': {'skew-out-of-range': 3}}
    groups = [{'name': 'byte', 'nets': 11, 'open': 0, 'apart': [3, 1], 'worst': [63.0, 13.0], 'lead': {'is': 'strobe', 'nets': ['S']}, 'good_for': [[1333, 1600]], 'left': {'A': {'mm': -2.0, 'ps': -13.0, 'given_mm': 1.0}}}]
    for why, made, tuned, grade_, want in (
            ('as good', 'new', 3, {'open': 1, 'drc': 1, 'drc_by_type': {'skew-out-of-range': 1}}, 'new'),
            ('a net more open', 'new', 3, {'open': 2, 'drc': 1, 'drc_by_type': {'skew-out-of-range': 1}}, 'old'),
            ('fewer violations, but one of another kind', 'new', 3, {'open': 1, 'drc': 2, 'drc_by_type': {'skew-out-of-range': 1, 'segment-segment': 1}}, 'old'),
            ('nothing to change', 'new', 0, None, 'old'), ('not graded', 'new', 3, None, 'old'), ('the step failed', None, 0, None, 'old')):
        ended, asked = [], []
        ch = SimpleNamespace(cur=None, given='the given', frame=None, grade=lambda board, before=None, g=grade_: g, end_step=lambda **kw: ended.append(kw),
                             run=lambda kind, args, tag, hold=False, m=made, t=tuned: (asked.append((kind, args, tag)),
                                                                                       (m, {'groups': groups, 'tuned': t, 'added_mm': 9.0} if m else None, None))[1])
        got = AP.match_lengths(ch, {}, 'old', old)
        said = why in ('as good', 'nothing to change')
        check(f'14. {why}: {want} ships', got == (want, grade_ if want == 'new' else old) and len(ended) == 1 and ch.lengths == ({'A': {'mm': -2.0, 'ps': -13.0}} if said else None)
              and [(t['from'], t['farthest_ps']) for t in ch.timing or ()] == ([('strobe', [63.0, 13.0])] if said else [])
              and asked == [('match_lengths', ['{IN}', '{OUT}', '--given', 'the given'], 'lengths')], f'{got} {asked} {ended}')
    check('14. a net of two groups is named with the more of the two',
          AP.lengths_left({'groups': [{'left': {'A': {'mm': 3.0}, 'B': {'mm': 1.0}}}, {'left': {'A': {'mm': -8.0}, 'B': {'mm': -0.5}}}]}) == {'A': {'mm': -8.0}, 'B': {'mm': 1.0}})
    for name, src in (('rules', ruled(td, 'chain')), ('a DDR', memory(td, 'chain_ddr', {**LANE, **ORDERS}))):
        for finish in (False, True):
            tags = [r['tag'] for r in AP.plan_steps(AP.analyze(src, finish=finish), finish=finish)['steps']]
            after = [t for t in tags if t in ('switch_nodes', 'rails', 'ground', 'kicad_links')]
            check(f"14. in the plan of a board with {name}{', another chain finished' if finish else ''}", 'lengths' in tags and tags.index('lengths') == tags.index('straight') + 1
                  and all(tags.index(t) > tags.index('lengths') for t in after), str(tags))
        a = AP.analyze(src, lengths=False)
        check(f'14. left out on request ({name})', 'lengths' not in a and 'lengths' not in [r['tag'] for r in AP.plan_steps(a)['steps']])
    parts, tracks = straight({'F': (10, 20), 'G': (20, 25)})
    a = AP.analyze(write(os.path.join(td, 'plain.kicad_pcb'), parts, tracks))
    check('14. a board with neither has no word of it', 'lengths' not in a and 'match_lengths' not in json.dumps(AP.plan_steps(a)))
    src, given = ruled(td, 'whole'), write(os.path.join(td, 'bare.kicad_pcb'), straight(WAYS)[0], [])
    ends = {}
    for name, more in (('with', []), ('without', ['--no-match-lengths'])):
        out = os.path.join(td, name + '.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', tool('autoroute.py'), src, out, '--finish', '--given', given, *more], capture_output=True, text=True,
                           encoding='utf-8', errors='replace')
        if r.returncode or 'AUTOROUTE_SUMMARY: ' not in r.stdout:
            raise AssertionError(f'BROKEN TEST: the chain failed ({r.returncode})\n{(r.stdout + r.stderr)[-1500:]}')
        ends[name] = lengths(read(evidence(out, name))), json.loads(r.stdout.split('AUTOROUTE_SUMMARY: ')[1].splitlines()[0]), r.stdout
    now, end, text = ends['with']
    check('14. --finish, whole: the lengths hold to the end', all(29 <= now[n] <= 30 for n in ('S1', 'S2', 'S3', 'S4', 'S_P', 'S_N')) and 24 <= now['W1'] <= 25
          and end['open'] == 0, f"{now} {end['open']}")
    check('14. ...the nets left out are in its summary and its last lines', end.get('lengths_left') == {'S5': {'mm': -3.0}, 'W2': {'mm': 5.0}} and end.get('memory_timing') == []
          and "out of their group's length limits: S5 3.00 mm too short, W2 5.00 mm too long" in text, str(end.get('lengths_left')))
    # (its detours are taken out before: all are 30 mm long, and a pair is faster than a track alone)
    src, out = memory(td, 'whole_ddr', {**LANE, **ORDERS}), os.path.join(td, 'whole_ddr_out.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('autoroute.py'), src, out, '--finish', '--given', write(os.path.join(td, 'bare_ddr.kicad_pcb'), {}, [])],
                       capture_output=True, text=True, encoding='utf-8', errors='replace')
    end = json.loads(r.stdout.split('AUTOROUTE_SUMMARY: ')[1].splitlines()[0]) if 'AUTOROUTE_SUMMARY: ' in r.stdout else {}
    check('14. of a memory: how far from its strobe and its clock the farthest net arrives, and what that is good for', [t['from'] for t in end.get('memory_timing') or ()] == ['clock', 'strobe']
          and all(5 < t['farthest_ps'][0] < 10 and t['farthest_ps'][1] <= (5 if t['from'] == 'strobe' else 10) for t in end['memory_timing']) and end['lengths_left'] == {}
          and 'AUTOROUTE: DDR memory: SUCCESS, ' in r.stdout and 'good for a DDR3 at 1333 Mb/s with a memory rated 1600, AMD UG933)' in r.stdout, r.stdout[-1200:])
    was, end, text = ends['without']
    check('14. --no-match-lengths: as it came, and no word of it', all(abs(was[n] - mm) < 1e-6 for n, (_y, mm) in WAYS.items()) and 'lengths_left' not in end
          and '"tag": "lengths"' not in text, str(was))


def a_check_that_follows(td):
    from kicad_parser import Segment
    from pour_guard import PourSplitCheck
    ground = [(5, 5), (75, 5), (75, 15), (5, 15)]
    parts = {'P': (7, 10, [('G', 0, 0)]), 'Q': (73, 10, [('G', 0, 0)])}
    src = write(os.path.join(td, 'two.kicad_pcb'), parts, [('X', 'F.Cu', 30, 2, 32, 2), ('Y', 'B.Cu', 50, 2, 52, 2)], vias=[('G', 8, 10), ('G', 72, 10)],
                zones=[('G', 'F.Cu', ground), ('G', 'B.Cu', ground)])
    for follow in (False, True):
        pcb = read(src)
        ids = {n.name: i for i, n in pcb.nets.items()}
        pours, said = PourSplitCheck(pcb, lambda _n, _l: 0.2, follow=follow), []
        for net, layer, x in (('X', 'F.Cu', 30), ('Y', 'B.Cu', 50)):
            was, new = [s for s in pcb.segments if s.net_id == ids[net]], [Segment(x, 2, x, 18, 0.2, layer, ids[net])]
            said.append(pours.cut(ids[net], layer, 0.2, was, new))
            if not said[-1]:
                pours.commit(ids[net], was, new)
        check(f"15. the second of two cuts {'refused' if follow else 'not seen without following'}", said[0] is None and bool(said[1]) == follow, str(said))
    # (one ground on one layer, least width 0.2; a track down into it and along its edge leaves it a neck 5 mm long, which KiCad's fill has from 0.1986 mm on)
    from pull_straight import _Exchange, rules_of
    src = write(os.path.join(td, 'neck.kicad_pcb'), parts, [('X', 'F.Cu', 30, 2, 32, 2)], zones=[('G', 'F.Cu', ground)])
    for neck, narrow, want in ((0.195, False, False), (0.195, True, False), (0.25, False, True), (0.25, True, True)):
        pcb = read(src)
        x = next(i for i, n in pcb.nets.items() if n.name == 'X')
        with contextlib.redirect_stdout(io.StringIO()):
            asks = _Exchange(pcb, rules_of(pcb, src), {id(s): s for s in pcb.segments}, narrow=narrow)
        got = asks.lay([x], (), [(x, 'F.Cu', 0.2, list(pcb.segments), [Segment(*a, *b, 0.2, 'F.Cu', x) for y in (15 - neck - 0.2 - 0.1,) for a, b in (((31, 2), (31, y)), ((31, y), (36, y)))])])
        check(f"16. a neck of {neck} mm where 0.2 is the least{' for a bump' if narrow else ''}: {'laid' if want else 'refused'}", got == want, str(got))


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='match_lengths_') as td_:
        for part in (with_rules, an_area_and_kicads_word, a_hole_rule, without_rules, given_back, drawn_apart, drawn_wide, a_link, the_chain, a_check_that_follows):
            part(td_)
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
    sys.exit(1 if BAD else 0)
