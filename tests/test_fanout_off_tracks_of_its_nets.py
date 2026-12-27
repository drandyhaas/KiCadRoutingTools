#!/usr/bin/env python3
"""A fan-out keeps off the tracks a board already has, those of the nets it
escapes included.

The under-pad engine -- the under-pad, dog-bone and joint escapes, and `auto`,
which picks it -- left the existing tracks of every net it was asked to escape
out of what it keeps off, as copper of those nets' future. A net's own escape
may meet its own track. The other balls' escapes crossed it, and their vias
stood in it on every layer: a short.

On the 64-ball array of fixture_rule_area_bga, four copper layers, with tracks
of some of the array's own nets through its ball field:

  1. every way out: nothing it lays stands nearer a track of another net than
     the clearance, measured on each layer, with the tracks on the balls' own
     layer, on the back and on an inner layer the fan-out does not route; and
     each ball is out or named as failed;
  2. the same at the wider clearance of a net class, on either side of the pair;
  3. a ball ringed on all layers by a track of its own net crosses it; ringed by
     another net of the call it fails, as it does where that net has no ball,
     and the command line names it;
  4. with KiCad at hand: none of its shorts, crossings and clearance violations
     has one of those tracks in it. Each of them ends at a pad of its net here:
     KiCad reads a track with no pad of its own under the net of what it
     touches, and has no short to report;
  5. the block that is open to one net alone holds the hundreds of nets of a
     large array.

    python3 tests/test_fanout_off_tracks_of_its_nets.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import fixture_rule_area_bga as fx  # noqa: E402
import run_utils  # noqa: E402
from geometry_utils import point_to_segment_distance, segment_to_segment_distance  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

SIZES = dict(track_width=0.1, clearance=0.1, via_size=0.3, via_drill=0.15)
WIDTH = 0.1
FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


# ------------------------------------------------------------------ the boards
def uid(n):
    return f'00000000-0000-4000-8000-{0x510000 + n:012x}'


def ball(r, c):
    """The net of the ball in row `r`, column `c`, as the fixture names it."""
    return f"{'A' if (c // 2) % 2 == 0 else 'B'}{r}{c}"


def at(k):
    """The row or column `k` of balls, in mm."""
    return 12.2 + 0.8 * k


def track(net, start, end, layer, n):
    return (f'\t(segment (start {start[0]:g} {start[1]:g}) (end {end[0]:g} {end[1]:g}) (width {WIDTH}) '
            f'(layer "{layer}") (net "{net}") (uuid "{uid(n)}"))\n')


def rows(layer, between, base=0, to=19.0):
    """Tracks through the whole ball field, each of a net with a ball in another
    row: on three rows of balls, or `between` three pairs of rows."""
    ys = {k: at(k) + 0.4 * between for k in (1, 3, 5)}
    return ''.join(track(ball((k + 4) % 8, k), (11.0, y), (to, y), layer, base + k) for k, y in ys.items())


def ends(between, base, x):
    """A plated pad of its net at the end of each track `rows` lays to `x`."""
    return ''.join(
        f'\t(footprint "test:END" (layer "F.Cu") (uuid "{uid(n)}") (at {x:g} {at(k) + 0.4 * between:g})\n'
        f'\t\t(property "Reference" "T{n}" (at 0 -1 0) (layer "F.SilkS") (uuid "{uid(n + 1)}") '
        f'(effects (font (size 0.5 0.5))))\n\t\t(attr through_hole)\n'
        f'\t\t(pad "1" thru_hole circle (at 0 0) (size 0.5 0.5) (drill 0.3) (layers "*.Cu") '
        f'(net "{ball((k + 4) % 8, k)}") (uuid "{uid(n + 2)}"))\n\t)\n' for k in (1, 3, 5) for n in (base + 3 * k,))


def ring(net, r, c):
    """A closed square of tracks round one ball, on every copper layer."""
    x, y, h = at(c), at(r), 0.4
    q = [(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h)]
    return ''.join(track(net, q[i], q[(i + 1) % 4], layer, 10 * j + i)
                   for j, layer in enumerate(('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')) for i in range(4))


def board(td, name, tracks, group_a=0.1):
    """The array with `tracks`; its net class of the nets A.. at `group_a`."""
    path = fx.write(td, name, '')
    with open(path, encoding='utf-8') as fh:
        text = fh.read()
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text.replace('\t(zone\n', tracks + '\t(zone\n', 1))
    pro = path[:-len('.kicad_pcb')] + '.kicad_pro'
    with open(pro, encoding='utf-8') as fh:
        doc = json.load(fh)
    doc['net_settings']['classes'][1]['clearance'] = group_a
    with open(pro, 'w', encoding='utf-8') as fh:
        json.dump(doc, fh)
    return run_utils.evidence(path, 'the array board')


# ----------------------------------------------------------------- the measure
def fan(path, method, **more):
    """(the board as it came, the tracks and vias laid, the failed nets)."""
    from bga_fanout import generate_bga_fanout
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
        given = list(pcb.segments)
        tracks, vias, _gone, failed = generate_bga_fanout(
            pcb.footprints['U1'], pcb, escape_method=method, plane_drop='off', **SIZES, **more)
    pcb.segments[:] = given
    return pcb, tracks, vias, failed


def too_near(pcb, tracks, vias, asks):
    """What was laid nearer a track of another net than `asks` (net, net) says:
    [(kind, layer, gap)]. A via meets the tracks of every layer."""
    out = []
    for s in pcb.segments:
        a, b, h = (s.start_x, s.start_y), (s.end_x, s.end_y), s.width / 2
        pieces = [('track', t['net_id'], t['width'] / 2, segment_to_segment_distance(*t['start'], *t['end'], *a, *b))
                  for t in tracks if t['layer'] == s.layer]
        pieces += [('via', v['net_id'], v['size'] / 2, point_to_segment_distance(v['x'], v['y'], *a, *b)) for v in vias]
        for kind, net, half, dist in pieces:
            if net != s.net_id and dist - half - h < asks(pcb.nets[net].name, pcb.nets[s.net_id].name) - 1e-3:
                out.append((kind, s.layer, round(dist - half - h, 3)))
    return out


def unaccounted(pcb, tracks, vias, failed):
    """Balls that are neither out nor named as failed."""
    laid = {d['net_id'] for d in tracks + vias}
    return [p.net_name for p in pcb.footprints['U1'].pads if p.net_id not in laid and p.net_name not in failed]


# ------------------------------------------------------------------ the checks
WAYS = ('underpad', 'dogbone', 'jointescape', 'channel', 'auto')
WHERE = {"on the balls' layer, between rows": rows('F.Cu', True), 'on the back, between rows': rows('B.Cu', True),
         'on the back, under rows of balls': rows('B.Cu', False),
         'on an inner layer, under balls and between rows': rows('In1.Cu', False) + rows('In2.Cu', True, 20)}


def every_way(td):
    print('1. every way out keeps off the tracks of the nets of the call')
    for i, (where, tracks) in enumerate(WHERE.items()):
        path = board(td, f'rows{i}', tracks)
        for way in WAYS if i == 0 else WAYS[:-1]:       # (`auto` lays the under-pad escape here)
            pcb, t, v, failed = fan(path, way)
            bad = too_near(pcb, t, v, lambda _a, _b: SIZES['clearance'])
            lost = unaccounted(pcb, t, v, failed)
            ok(f'{way}, tracks {where}', t and not bad and not lost,
               f'{len(bad)} of {len(t)} tracks and {len(v)} vias too near, {bad[:3]}; not accounted for: {lost}')


def classes(td):
    print("2. at the pair's clearance")

    def asks(a, b):
        return 0.2 if 'A' in (a[0], b[0]) else 0.1
    nets = {n: 0.2 for r in range(8) for n in (ball(r, c) for c in range(8)) if n[0] == 'A'}
    for i, (layer, between) in enumerate((('B.Cu', True), ('In1.Cu', False), ('In1.Cu', True))):
        path = board(td, f'class{i}', rows(layer, between), group_a=0.2)
        for way in ('underpad', 'dogbone'):
            with contextlib.redirect_stdout(io.StringIO()):
                ids = {n.net_id: nets[n.name] for n in parse_kicad_pcb(path).nets.values() if n.name in nets}
            pcb, t, v, _failed = fan(path, way, net_clearances=ids)
            bad = too_near(pcb, t, v, asks)
            ok(f"{way}, tracks on {layer} {'between' if between else 'under'} the rows, one class at 0.2 mm",
               t and not bad, f'{len(bad)} too near, {bad[:3]}')


def ringed(td):
    print('3. a ball inside a ring of tracks on every layer')
    me = ball(3, 3)
    for way in WAYS[:-1]:
        for whose, net, out in (('its own net', me, True), ('another net of the call', ball(6, 6), False),
                                ('a net without a ball', 'ELSEWHERE', False)):
            pcb, t, v, failed = fan(board(td, f'ring_{way}_{net}', ring(net, 3, 3)), way)
            bad = too_near(pcb, t, v, lambda _a, _b: SIZES['clearance'])
            mine = [d for d in t if pcb.nets[d['net_id']].name == me]
            ok(f"{way}: ringed by {whose} it {'gets out' if out else 'fails and is named'}",
               not bad and bool(mine) == out and (me in failed) == (not out),
               f'{len(bad)} too near, {len(mine)} tracks of its own, failed {failed}')
    path = board(td, 'ring_cli', ring(ball(6, 6), 3, 3))
    r = run_utils.check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'bga_fanout.py'), path, '-o',
                         path[:-len('.kicad_pcb')] + '_out.kicad_pcb', '-c', 'U1', '--escape-method', 'underpad',
                         '--track-width', '0.1', '--clearance', '0.1', '--via-size', '0.3', '--via-drill', '0.15',
                         '--plane-drop', 'off'], accept=True)
    ok('the command line names it', any(me in ln and 'drop' in ln.lower() for ln in r.stdout.splitlines()),
       r.stdout[-300:])


def beside_kicad(td):
    print("4. KiCad's own check")
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        print('  (no kicad-cli: not asked)')
        return
    kinds = {'shorting_items', 'tracks_crossing', 'clearance', 'hole_clearance'}
    tracks = (rows('F.Cu', True, 0, 20.5) + rows('B.Cu', True, 20, 20.5) + rows('In1.Cu', False, 40, 20.5)
              + rows('In2.Cu', True, 60, 20.5) + ends(True, 100, 20.5) + ends(False, 200, 20.5))
    given = {uid(b + k) for b in (0, 20, 40, 60) for k in (1, 3, 5)}
    for way in ('underpad', 'dogbone', 'auto', 'channel'):
        path = board(td, f'kicad_{way}', tracks)
        out, rep = (path[:-len('.kicad_pcb')] + end for end in ('_out.kicad_pcb', '.json'))
        run_utils.check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'bga_fanout.py'), path, '-o',
                         out, '-c', 'U1', '--escape-method', way, '--track-width', '0.1', '--clearance', '0.1',
                         '--via-size', '0.3', '--via-drill', '0.15', '--plane-drop', 'off'], accept=True)
        subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '-o', rep, out], capture_output=True)
        with open(run_utils.evidence(rep, "KiCad's report"), encoding='utf-8') as fh:
            hits = [v['type'] for v in json.load(fh)['violations']
                    if v['type'] in kinds and given & {i['uuid'] for i in v['items']}]
        ok(f'{way}: no violation with one of the tracks that were there', not hits,
           ', '.join(f'{hits.count(k)} {k}' for k in sorted(set(hits))))


def many_nets():
    print('5. three hundred nets with a track each')
    from bga_fanout.underpad import _Occ
    occ = _Occ((0.0, 0.0, 10.0, 61.0), 0.05, ['F.Cu'])
    at_y = {net: 0.2 * net for net in range(1, 301)}
    for net, y in at_y.items():
        occ.stamp_owned(0, occ._capsule_spans((1.0, y), (9.0, y), 0.05), frozenset({net}))
    cells = {net: occ.cell(5.0, y) for net, y in at_y.items()}
    shut = [net for net, c in cells.items() if occ.owned_foreign(0, *c, net)]
    passed = [net for net, c in cells.items() if not occ.owned_foreign(0, *c, 1000)]
    ok('each is open to its own net and shut to another', not shut and not passed,
       f'shut to their own: {shut[:5]} .. ({len(shut)}); open to another: {passed[:5]} .. ({len(passed)})')


def main():
    with tempfile.TemporaryDirectory() as td:
        every_way(td)
        classes(td)
        ringed(td)
        beside_kicad(td)
    many_nets()
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}):')
        for f in FAILS:
            print(f'  - {f}')
        return 1
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
