#!/usr/bin/env python3
"""#2287: no escape of the BGA fan-out's channel engine passes a ball of its own
part nearer than the clearance, and none that would is counted as escaped.

#1518 keeps the inner balls' escapes off the balls' own layer where the gap
between two balls cannot hold a track. A differential pair with one ball on the
outer ring was left out: both its legs were put on that layer, and the leg of
the ball behind the ring ran between two balls of it, 0.05 mm from each where
0.15 was asked. The pair counted as escaped, so `auto` never asked the under-pad
engine. On a run with one layer the rule was not asked at all.

On a 6x6 array written here, pairs along its rows (each of 1. to 9. and 11.
fails on the code before). The pairs are the methods' own but in 1. and 11.,
where they are laid ahead of the method as well, as every run does:

1. Four layers and two, `channel` and `auto`: no copper too near a ball, every
   pair whole and on one layer, each net either escaped or failed. On four
   layers all 36 escape: another layer takes the pairs the ball layer cannot.
2. One layer: the outer ring escapes, the balls behind it fail, and take no room
   from the ring's on the way.
3. One layer whose gap holds one track but not a pair's two: the legs take a
   channel each.
4. A ball's own clearance, and a mask opening that reaches further than the
   clearance, hold an escape off as the clearance does: another layer takes it.
5. A via wider than its ball, too near the next one, is no escape either.
6. The last check alone (the two mends before it switched off): the pairs come
   off whole, count as failed, and `auto` asks the under-pad engine.
7. A pair the collision resolver finds no other layer for, which ran into
   another pair or the board's own track and counted as escaped, comes off too.
8. The under-pad engine too: the leg of the pair's farther ball, turning in
   behind its partner, was read off the nearest points of the search lattice and
   passed the partner's ball up to 0.02 mm inside the clearance.
9. Evening out the layers does not bring a pair back to the ball layer.
10. Controls: where the gap holds the track exactly, such pairs stay on the ball
   layer with no via; a wider net class moves the pairs that run by its balls.
11. The distance from a hole: where it takes one leg of a pair off, the other
   goes with it, off and back on.
12. The command line: the written board, graded by check_drc.

    python3 tests/test_2287_escape_off_own_balls.py
"""
import contextlib
import io
import itertools
import json
import os
import re
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

import bga_fanout as BF                                            # noqa: E402
import bga_fanout.layer_assignment as LA                           # noqa: E402
import bga_fanout.layer_balance as LB                              # noqa: E402
from bga_fanout.types import FanoutRoute                           # noqa: E402
from check_drc import point_to_pad_distance, segment_pad_gap       # noqa: E402
from fab_tiers import set_escalation_policy                        # noqa: E402
from geometry_utils import point_to_segment_distance, segment_to_segment_distance  # noqa: E402
from kicad_parser import parse_kicad_pcb                           # noqa: E402
from run_utils import check as run_check, evidence                 # noqa: E402
from synth import make_pad, pairs_left_to_the_method               # noqa: E402

N = 6
FOUR = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
TWO = ['F.Cu', 'B.Cu']
failures = []


def ok(name, cond, detail=''):
    print(f"  {'PASS' if cond else 'FAIL'}: {name}" + (f' -- {str(detail)[:400]}' if not cond else ''))
    if not cond:
        failures.append(name)


def net(r, c):
    """The balls of a row two by two: P and N of one pair."""
    return f"/S{(r * N + c) // 2}_{'PN'[c % 2]}"


def board(work, name, pitch=0.8, ball=0.5, odd=None, mask=0.0, wide=(), wide_clearance=0.0, more='', holes=0.0):
    """The array, each net also on a pad away from it. `odd`: {(row, col): more
    of that ball}. `wide`: nets of a second net class. `more`: copper. `holes`:
    its project's copper-to-hole distance, 0 for no check: these are about the
    balls, and a run at the sizes asked holds that distance too."""
    nets = [net(r, c) for r in range(N) for c in range(N)]
    at = lambda i: round((i - (N - 1) / 2) * pitch, 4)
    balls = ''.join(
        f'    (pad "{chr(65 + r)}{c + 1}" smd circle (at {at(c)} {at(r)}) (size {ball} {ball}) '
        f'(layers "F.Cu" "F.Mask") (net {r * N + c + 1} "{net(r, c)}") {(odd or {}).get((r, c), "")})\n'
        for r in range(N) for c in range(N))
    conn = ''.join(f'    (pad "{i + 1}" smd rect (at {i - 17.5} 0) (size 0.6 1.2) (layers "F.Cu") '
                   f'(net {i + 1} "{n}"))\n' for i, n in enumerate(nets))
    p = os.path.join(work, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "test") (general (thickness 1.6)) (paper "A4")\n'
                 ' (layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) '
                 '(25 "Edge.Cuts" user))\n'
                 f' (setup (pad_to_mask_clearance {mask})) (net 0 "")\n'
                 + ''.join(f' (net {i + 1} "{n}")\n' for i, n in enumerate(nets))
                 + ' (footprint "t:ARRAY" (layer "F.Cu") (at 50 50)\n'
                 '    (property "Reference" "U1" (at 0 0) (layer "F.Fab"))\n' + balls + '  )\n'
                 ' (footprint "t:ROW" (layer "F.Cu") (at 50 65)\n'
                 '    (property "Reference" "J1" (at 0 0) (layer "F.Fab"))\n' + conn + '  )\n'
                 + more + ' (gr_rect (start 25 40) (end 75 70) (stroke (width 0.05) (type default)) (fill none) '
                 '(layer "Edge.Cuts")))\n')
    project = {'board': {'design_settings': {'rules': {'min_hole_clearance': holes}}}}
    if wide:
        project['net_settings'] = {
            'classes': [{'name': 'Default', 'clearance': 0.1, 'track_width': 0.1},
                        {'name': 'Wide', 'clearance': wide_clearance, 'track_width': 0.1}],
            'netclass_patterns': [{'netclass': 'Wide', 'pattern': n} for n in wide]}
    with open(p[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump(project, fh)
    return p


class Fan:
    """One fan-out of the array: its copper, its failed nets, what it printed. At the sizes asked (`--escalation
    off`) unless `escalation` says otherwise. `ahead`: the pairs laid ahead of the method, as in every run."""

    def __init__(self, path, pairs=True, escalation='off', ahead=False, **kw):
        args = dict(layers=FOUR, track_width=0.2, clearance=0.15, diff_pair_gap=0.15, via_size=0.3,
                    via_drill=0.15, escape_method='channel', net_filter=['*'], plane_drop='off')
        args.update(dict(diff_pair_patterns=['/S*'] if pairs else []), **kw)
        self.pcb = parse_kicad_pcb(path)
        self.part = self.pcb.footprints['U1']
        self.cl, self.top = args['clearance'], args['layers'][0]
        out = io.StringIO()
        set_escalation_policy(escalation)
        try:
            with contextlib.redirect_stdout(out), contextlib.nullcontext() if ahead else pairs_left_to_the_method():
                self.tracks, self.vias, _, self.failed = BF.generate_bga_fanout(self.part, self.pcb, **args)
        finally:
            set_escalation_policy(None)
        self.log = out.getvalue()
        self.name = {i: n.name for i, n in self.pcb.nets.items()}
        self.on = {}
        for t in self.tracks:
            self.on.setdefault(self.name[t['net_id']], set()).add(t['layer'])

    def near(self, asks=lambda p: 0.0):
        """Copper too near a ball of another net: (ball, net, gap)."""
        rows = []
        for p in self.part.pads:
            need = max(self.cl, asks(p)) - 0.0005
            for t in self.tracks:
                if t['net_id'] != p.net_id and t['layer'] == self.top:
                    gap = segment_pad_gap(*t['start'], *t['end'], p) - t['width'] / 2
                    if gap < need:
                        rows.append((p.pad_number, self.name[t['net_id']], round(gap, 4)))
            for v in self.vias:
                if v['net_id'] != p.net_id:
                    gap = point_to_pad_distance(v['x'], v['y'], p) - v['size'] / 2
                    if gap < need:
                        rows.append((p.pad_number, self.name[v['net_id']] + ' via', round(gap, 4)))
        return rows

    def meet(self):
        """Two nets nearer to each other than the clearance on one layer, a pair's own two legs left out, the board's
        tracks with the fan-out's."""
        item = [(t['start'], t['end'], t['width'], t['layer'], self.name[t['net_id']]) for t in self.tracks]
        item += [((s.start_x, s.start_y), (s.end_x, s.end_y), s.width, s.layer, 'the board') for s in self.pcb.segments]
        return sorted({(m, n) for i, (a, b, w, L, n) in enumerate(item) for c, d, v, K, m in item[:i]
                       if L == K and m[:-1] != n[:-1]
                       and segment_to_segment_distance(*a, *b, *c, *d) - (w + v) / 2 < self.cl - 0.0005})

    def split(self):
        """The pairs that did not go whole: one leg alone, or on two layers."""
        return [(a, self.on.get(a), self.on.get(a[:-1] + 'N')) for a in map(lambda k: f'/S{k}_P', range(N * N // 2))
                if self.on.get(a) != self.on.get(a[:-1] + 'N')]

    def counted(self):
        """Every net is either escaped or failed, and only one of them."""
        return set(self.on) ^ set(self.failed) == {net(r, c) for r in range(N) for c in range(N)}


def edge_and_behind():
    """The pairs with one ball on the outer ring and one behind it."""
    return [f'/S{(r * N + c) // 2}' for r in range(1, N - 1) for c in (0, N - 2)]


def test_layers(work):
    print("1. pairs with one ball on the outer ring")
    path = board(work, 'array')
    for layers, method, ahead in itertools.product((FOUR, TWO), ('channel', 'auto'), (False, True)):
        f = Fan(path, layers=layers, escape_method=method, ahead=ahead)
        what = f'{len(layers)} layers, {method}{", laid ahead" * ahead}'
        ok(f'{what}: no copper too near a ball', not f.near(), f.near())
        ok(f'{what}: every pair whole', not f.split(), f.split())
        ok(f'{what}: escaped or failed, not both', f.counted(), (sorted(f.on), f.failed))
        if layers is FOUR:
            ok(f'{what}: all of them escape', not f.failed, f.failed)
        via = {(round(v['x'], 3), round(v['y'], 3)) for v in f.vias}
        bare = [p.net_name for p in f.part.pads if f.on.get(p.net_name, {f.top}) != {f.top}
                and (round(p.global_x, 3), round(p.global_y, 3)) not in via]
        ok(f'{what}: a via in each ball whose escape left the ball layer', not bare, bare)


def test_one_layer(work):
    print("2. one layer: the outer ring escapes, the rest fails")
    path = board(work, 'one')
    ring = {net(r, c) for r in range(N) for c in range(N) if r in (0, N - 1) or c in (0, N - 1)}
    f = Fan(path, pairs=False, layers=['F.Cu'])
    ok('single nets: no copper too near a ball', not f.near(), f.near())
    ok('single nets: the whole ring escapes, nothing else', set(f.on) == ring, sorted(ring ^ set(f.on)))
    ok('single nets: the others are failed', f.counted(), f.failed)
    f = Fan(path, layers=['F.Cu'])
    ok('pairs: no copper too near a ball', not f.near(), f.near())
    ok('pairs: every pair whole', not f.split(), f.split())
    ok('pairs: escaped or failed, not both', f.counted(), f.failed)
    n = len(Fan(path, layers=['F.Cu'], escape_method='auto').failed)
    m = len(Fan(path, layers=['F.Cu'], escape_method='underpad').failed)
    ok('pairs: `auto` keeps the engine that fails fewer', n == min(m, len(f.failed)), (n, m, len(f.failed)))


def test_channel_width(work):
    print("3. one layer whose gap holds one track, not two")
    f = Fan(board(work, 'wider', pitch=1.0), layers=['F.Cu'], net_filter=['/S7_*'], diff_pair_patterns=['/S7_*'],
            track_width=0.15, clearance=0.15, diff_pair_gap=0.1, via_size=0.25)
    ok('the inner pair escapes', set(f.on) == {'/S7_P', '/S7_N'}, (f.on, f.failed))
    ok('no copper too near a ball', not f.near(), f.near())


def test_what_a_ball_asks(work):
    print("4. a ball's own clearance, a mask opening")
    size = dict(track_width=0.1, clearance=0.1, diff_pair_gap=0.1)       # the 0.3 gap holds it exactly
    asks = lambda p: max(p.local_clearance, p.mask_reach)
    f = Fan(board(work, 'ball', odd={(4, 0): '(clearance 0.2)', (4, 5): '(clearance 0.2)'}), **size)
    ok('own clearance: no copper too near', not f.near(asks), f.near(asks))
    ok('own clearance: every pair whole, all escape', not f.split() and not f.failed, (f.split(), f.failed))
    f = Fan(board(work, 'mask', mask=0.15), **size)
    ok('mask opening: no copper in one', not f.near(asks), f.near(asks))
    ok('mask opening: every pair whole, all escape', not f.split() and not f.failed, (f.split(), f.failed))
    f = Fan(board(work, 'lower', odd={(r, c): '(clearance 0.05)' for r in range(N) for c in range(N)}),
            pairs=False, layers=['F.Cu'], net_filter=['/S3_N'], track_width=0.1, clearance=0.12)
    ok("a ball that asks for less than the run is asked no more than that", '/S3_N' in f.on, (f.on, f.failed))


def test_via_wider_than_its_ball(work):
    print("5. a via wider than its ball")
    f = Fan(board(work, 'fine', pitch=0.5, ball=0.25), pairs=False, track_width=0.1, clearance=0.2,
            via_size=0.4, via_drill=0.2)
    ok('no copper too near a ball', not f.near(), f.near())
    ok('escaped or failed, not both', f.counted(), (sorted(f.on), f.failed))


@contextlib.contextmanager
def only_the_last_check():
    had = LA.edge_pair_barred, LB.edge_pair_barred, BF.repair_pad_crossings
    LA.edge_pair_barred = LB.edge_pair_barred = lambda *a: False
    BF.repair_pad_crossings = lambda *a, **k: (0, [])
    try:
        yield
    finally:
        LA.edge_pair_barred, LB.edge_pair_barred, BF.repair_pad_crossings = had


def test_last_check(work):
    print("6. the last check alone")
    path = board(work, 'last')
    with only_the_last_check():
        f = Fan(path)
        a = Fan(path, escape_method='auto')
    ok('no copper too near a ball', not f.near(), f.near())
    ok('the pairs come off whole', not f.split(), f.split())
    ok('and are failed', f.failed and f.counted() and
       {n[:-2] for n in f.failed} <= set(edge_and_behind()), f.failed)
    ok('no via is left in a ball without an escape',
       not [v for v in f.vias if f.name[v['net_id']] in f.failed], f.failed)
    ok('`auto` asks the under-pad engine', 'under-pad escape' in a.log and not a.near(), a.near())


def test_pairs_in_the_way(work):
    print("7. a pair no layer takes clear of the others")
    path = board(work, 'way')
    had = BF.resolve_collisions, BF.count_diff_pair_shorts
    try:                            # as where it finds no other layer or direction for them
        BF.resolve_collisions, BF.count_diff_pair_shorts = (lambda *a, **k: (0, [])), (lambda *a: (0, set()))
        f = Fan(path, layers=TWO)
    finally:
        BF.resolve_collisions, BF.count_diff_pair_shorts = had
    ok('no two escapes too near each other', not f.meet(), f.meet())
    ok('what comes off is whole pairs, and failed', f.failed and not f.split() and f.counted(), (f.split(), f.failed))
    wall = ' (segment (start 47.3 45) (end 47.3 55) (width 0.2) (layer "B.Cu") (net 0) (uuid "w1"))\n'
    f = Fan(board(work, 'wall', more=wall), layers=TWO)
    ok("no escape runs into the board's own track", not f.meet(), f.meet())
    ok('the pairs that would come off whole, and failed', not f.split() and f.counted(), (f.split(), f.failed))


def test_underpad_pairs(work):
    print("8. the under-pad engine's pairs, a leg turning in behind its partner")
    for pitch, ball, sizes in ((1.0, 0.5, (0.127, 0.09, 0.15)), (1.27, 0.6, (0.15, 0.15, 0.2))):
        w, c, g = sizes
        f = Fan(board(work, f'under{pitch}', pitch=pitch, ball=ball), layers=TWO, escape_method='underpad',
                track_width=w, clearance=c, diff_pair_gap=g, via_size=0.4)
        ok(f'{pitch} mm pitch: no copper too near a ball', not f.near(), f.near())
        ok(f'{pitch} mm pitch: all escape', not f.failed and f.counted(), f.failed)


def test_rebalance():
    print("9. evening out the layers")

    def pair(k, y, layer):
        a = FanoutRoute(pad=make_pad(2 * k, 0.0, y), pad_pos=(0.0, y), stub_end=(-1.0, y), exit_pos=(-1.0, y),
                        escape_dir='left', is_edge=True, layer=layer, pair_id=f'S{k}')
        b = FanoutRoute(pad=make_pad(2 * k + 1, 0.8, y), pad_pos=(0.8, y), stub_end=(-0.45, y - 0.35),
                        exit_pos=(-1.0, y - 0.35), channel_point=(0.4, y - 0.4), channel_point2=(-0.4, y - 0.4),
                        escape_dir='left', is_edge=False, layer=layer, pair_id=f'S{k}')
        return [a, b]
    for barred in (False, True):
        routes = [r for k in range(1, 7) for r in pair(k, 2.0 * k, 'In1.Cu')]
        LB.rebalance_layers(routes, [], [], ['F.Cu', 'In1.Cu'], 0.2, barred)
        on_top = sum(r.layer == 'F.Cu' for r in routes)
        ok('kept off the ball layer: none goes there' if barred else 'not kept off (control): some do',
           (on_top == 0) == barred, on_top)


def test_controls(work):
    print("10. where the gap holds the track")
    size = dict(track_width=0.1, clearance=0.1, diff_pair_gap=0.1)
    f = Fan(board(work, 'exact'), **size)
    stay = [p for p in edge_and_behind() if f.on.get(p + '_P') == {'F.Cu'}]
    ok('some stay on the ball layer', stay and not f.near() and not f.failed, (stay, f.near(), f.failed))
    ok('with no via', not [v for v in f.vias if f.name[v['net_id']][:-2] in stay], stay)
    f = Fan(board(work, 'asked'), no_inner_top_layer=True, **size)
    ok('--no-inner-top-layer takes them off it all the same',
       not [p for p in edge_and_behind() if 'F.Cu' in f.on.get(p + '_P', ())] and not f.failed, (f.on, f.failed))
    # the first two balls of the second row in a class the gap cannot hold: their pair, and the one below, whose
    # leg runs beside one of them
    asks = lambda p: 0.15 if p.net_name[:-2] == '/S3' else 0.0
    f = Fan(board(work, 'class', wide=['/S3_P', '/S3_N'], wide_clearance=0.15), net_filter=['/S3_*', '/S6_*', '/S12_*'],
            diff_pair_patterns=['/S3_*', '/S6_*', '/S12_*'], **size)
    ok('a wider class: no copper too near a ball', not f.near(asks), f.near(asks))
    ok('a wider class: every pair whole, all escape', not f.split() and not f.failed, (f.split(), f.failed))
    ok('a wider class: the pairs beside its balls leave the ball layer',
       not {'F.Cu'} & (f.on.get('/S3_P', {'F.Cu'}) | f.on.get('/S6_P', {'F.Cu'})), f.on)


def test_holes(work):
    print("11. the distance from a hole: a pair goes whole under it too")

    def inside(f, least=0.25):
        """tracks nearer than that to the hole of another net's via"""
        return sorted({f.name[t['net_id']] for t in f.tracks for v in f.vias if t['net_id'] != v['net_id'] and
                       point_to_segment_distance(v['x'], v['y'], *t['start'], *t['end']) - t['width'] / 2 - v['drill'] / 2 < least - 0.0005})
    path, first = board(work, 'holes', holes=0.25), board(work, 'first')
    ruled = board(work, 'ruled')
    with open(ruled[:-len('.kicad_pcb')] + '.kicad_dru', 'w', encoding='utf-8') as fh:
        fh.write('(version 1)\n(rule "holes"\n  (constraint hole_clearance (min 0.25mm)))\n')
    for layers in (FOUR, TWO):
        n = f'{len(layers)} layers'
        ok(f'{n}: without it tracks run nearer', inside(Fan(first, layers=layers)))
        f = Fan(path, layers=layers)
        ok(f'{n}: a run at the sizes asked lays none inside it', f.on and not inside(f), inside(f))
        ok(f'{n}: every pair whole', not f.split(), f.split())
        ok(f'{n}: escaped or failed, not both', f.counted(), (sorted(f.on), f.failed))
        f = Fan(ruled, layers=layers, escalation='fab')
        ok(f'{n}: a run that puts completion first takes the first escapes back, pairs whole too', inside(f) and not f.split() and f.counted(),
           (inside(f), f.split(), f.failed))


def test_command_line(work):
    print("12. the command line and the written board")
    src, dst = board(work, 'cli'), os.path.join(work, 'fan.kicad_pcb')
    tool = lambda n: [sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', n)]
    r = run_check(tool('bga_fanout.py') + [
        src, '--output', dst, '--component', 'U1', '--layers', *TWO, '--track-width', '0.2', '--clearance', '0.15',
        '--via-size', '0.3', '--via-drill', '0.15', '--diff-pairs', '/S*', '--diff-pair-gap', '0.15',
        '--escalation', 'off'], accept=True)
    evidence(dst, 'fanout output')
    s = json.loads(re.search(r'^JSON_SUMMARY: (\{.*\})\s*$', r.stdout, re.M).group(1))
    ok('the summary counts no graze', s['drc_grazes']['total'] == 0, s['drc_grazes'])
    ok('and every net once', s['escaped'] + s['failed'] == N * N == s['requested'], s)
    js = os.path.join(work, 'drc.json')
    run_check(tool('check_drc.py') + [dst, '--clearance', '0.15', '--clearance-margin-mm', '0.0005', '--json', js],
              accept=True)
    evidence(js, 'check_drc report')
    with open(js, encoding='utf-8') as fh:
        rows = [i for i in json.load(fh)['items'] if i['type'].startswith('pad-') and not i.get('accepted')]
    ok("check_drc, at KiCad's own tolerance, finds none", not rows, rows[:3])


def main():
    work = tempfile.mkdtemp(prefix='krt2287_')
    try:
        for t in (test_layers, test_one_layer, test_channel_width, test_what_a_ball_asks,
                  test_via_wider_than_its_ball, test_last_check, test_pairs_in_the_way, test_underpad_pairs):
            t(work)
        test_rebalance()
        test_controls(work)
        test_holes(work)
        test_command_line(work)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    if failures:
        print(f"\nFAILED: {len(failures)}")
        for f in failures:
            print(f"  - {f}")
        return 1
    print("\nAll checks passed.")
    return 0


if __name__ == '__main__':
    sys.exit(main())
