#!/usr/bin/env python3
"""Every net of the run in its plan from the first round (py_router/plan_together.py, KICAD_PLAN_TOGETHER=1 with
KICAD_PLAN_TAPS=1 and KICAD_PLAN_TAPS_CUT=3, as the chain after a bus step sets them).

  python3 tests/test_plan_every_net.py

Left out of the plan -- a net of a width of its own, a net of many pads until the others stood, a pad with no way at the
run's via -- a net was searched after the planned routes, which had shut its pads in. Each board is drawn here, four
copper layers but where said, and the plan is the route step's own, run in this process.

1. A NET OF A WIDTH OF ITS OWN is planned, drawn at its width where that has room and narrower through a gap that has
   none, each piece clear of the walls by the clearance.
2. A TREE IS PLACED WHEN THE SIGNALS STAND: a net of eight pads, a signal's way across its row: each of its seven legs
   searched once, one of them round the signal, and both whole.
3. ...AND GIVES WAY FIRST, BEING WORTH KEEPING IN PART: one layer, a wall with one door a track wide between a signal's
   two pads and between six pads of a power net and its seventh. The signal has the door; the net keeps its six.
4. A TREE BEGINS WHERE IT HAS A WAY: its first piece ringed by walls, the other pads joined all the same.
5. A PAD WITH NO PLACE FOR THE RUN'S VIA is planned with the fab floor's, at the one place only that fits; a place that
   holds the run's own via has the run's. Where the run may lay none smaller (--escalation off) the net has no way.
6. TWO TAPS OF ONE NET SHARE THEIR WAY: two pins of a poured net side by side, a wall round them with one opening a
   track wide: both have copper to the pour, through one via, where two ways a pitch apart have no room.
7. A SUPPLY PAD WITH NONE OF ITS POUR'S GROUND NEAR IT has a way to it further off.
8. THE PLAN'S ROUTE IS TAKEN AT ITS TURN where it stands nearer another's copper by less than KiCad grades (route.py whole):
   it ends on its net's pad, which the board has 0.1 um nearer another's track than the clearance.
9. A SMALL VIA KEEPS A SMALL VIA'S ROOM: two nets' pads walled in together, ground for two of the fab floor's vias side by
   side and not for two of the run's, nor for two spaced as the run's: both planned.
10. A PAD WITH A VIA KEEPS ITS POUR: its via stands in a pocket of the net's one pour, a signal's straight way across the
   pocket's mouth, no other way out: the signal gives way."""
import contextlib
import io
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
import env_knobs                                                         # noqa: E402
import fab_tiers                                                         # noqa: E402
import plan_together as pt                                               # noqa: E402
from check_connected import check_net_connectivity                       # noqa: E402
from check_drc import point_to_pad_distance                              # noqa: E402
from kicad_parser import parse_kicad_pcb                                 # noqa: E402
from plane_fill_model import CopperView                                  # noqa: E402
from routing_config import GridRouteConfig                               # noqa: E402

BAD, N = [], [0]
TRACK = CLEAR = 0.15
KNOBS = ('KICAD_PLAN_TOGETHER', 'KICAD_PLAN_TAPS', 'KICAD_PLAN_TAPS_CUT', 'KICAD_PLAN_TAPS_PADS', 'KICAD_PLAN_ONLY',
         'KICAD_PLAN_ROUNDS', 'KICAD_PLAN_MAX_PADS')


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def writer():
    """test_plan_taps_cut's board writer (its own checks run only when it is started)"""
    path = os.path.join(ROOT, 'tests', 'test_plan_taps_cut.py')
    src = open(path, encoding='utf-8').read()
    out = {'__name__': 'lib', '__file__': path}
    exec(compile(src[:src.index('\ndef plan(path')], path, 'exec'), out)
    return out['write_board']


def put_via(path, net, x, y, size, drill):
    """a through via of `net` added to the board at `path`"""
    nid = next(i for i, n in parse_kicad_pcb(path).nets.items() if n.name == net)
    text = open(path, encoding='utf-8').read().rstrip()
    with open(path, 'w', encoding='utf-8') as f:
        f.write(f'{text[:-1]}\t(via (at {x} {y}) (size {size}) (drill {drill}) (layers "F.Cu" "B.Cu") (net {nid}))\n)\n')


def as_drawn(pcb, net, results):
    """the pads of `net` not joined to it on the board with the copper of `results` laid"""
    nid = next(i for i, n in pcb.nets.items() if n.name == net)
    view = CopperView(pcb, pcb.segments + [s for r in results for s in r['new_segments']], pcb.vias + [v for r in results for v in r['new_vias']])
    got = check_net_connectivity(nid, [s for s in view.segments if s.net_id == nid], [v for v in view.vias if v.net_id == nid],
                                 list(pcb.nets[nid].pads), [z for z in pcb.zones if z.net_id == nid], tolerance=0.02, pcb_data=view)
    return sorted(q[3] for q in got.get('disconnected_pads') or ())


def plan(path, nets, layers=('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu'), taps=(), via=(0.5, 0.3), wide=None):
    """the plan of `nets` on the board -> (the board, {net: its planned result}, {tap: its copper}, what it searched
    [(net, how many of its pads the search was asked for)])"""
    old = {k: os.environ.pop(k, None) for k in KNOBS}
    os.environ.update(KICAD_PLAN_TOGETHER='1', KICAD_PLAN_TAPS='1', KICAD_PLAN_TAPS_CUT='3')
    env_knobs.refresh()
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
            ids = {n.name: i for i, n in pcb.nets.items()}
            cfg = GridRouteConfig(layers=list(layers), clearance=CLEAR, track_width=TRACK, via_size=via[0], via_drill=via[1],
                                  grid_step=0.1, power_net_widths={ids[n]: w for n, w in (wide or {}).items()})
            pt.plan_run(pcb, cfg, [(n, ids[n]) for n in nets], tap_ids=[ids[n] for n in taps])
        name = {i: n for n, i in ids.items()}
        got = {name[i]: r for src in ('_planned_routes', '_planned_parts') for i, r in (getattr(cfg, src, None) or {}).items()}
        part = {name[i] for i in getattr(cfg, '_planned_parts', None) or {}}
        return pcb, got, part, {t['tap']: t for t in getattr(cfg, '_planned_taps', None) or ()}
    finally:
        for k in KNOBS:
            os.environ.pop(k, None)
        os.environ.update({k: v for k, v in old.items() if v is not None})
        env_knobs.refresh()


def room(pcb, result, nid):
    """the least room between a result's tracks, as drawn, and another net's pad on their layer"""
    out = math.inf
    for s in result['new_segments']:
        for fp in pcb.footprints.values():
            for p in fp.pads:
                if p.net_id != nid and (p.drill or s.layer in p.layers):
                    k = max(2, int(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) / 0.02))
                    out = min(out, min(point_to_pad_distance(s.start_x + (s.end_x - s.start_x) * t / k,
                                                             s.start_y + (s.end_y - s.start_y) * t / k, p)
                                       for t in range(k + 1)) - s.width / 2.0)
    return out


def joined(pcb, result, net):
    """the net's pads by the pieces the result's copper joins them into"""
    pads = [(p.component_ref, p) for p in next(n for n in pcb.nets.values() if n.name == net).pads]
    root = {}

    def find(a):
        while root.setdefault(a, a) != a:
            a = root[a]
        return a
    K = lambda x, y: (round(x, 2), round(y, 2))                          # noqa: E731
    for s in result['new_segments']:
        root[find((K(s.start_x, s.start_y), s.layer))] = find((K(s.end_x, s.end_y), s.layer))
    vias = {K(v.x, v.y) for v in result['new_vias']}
    for at, _layer in [k for k in root if k[0] in vias]:
        for k in [k for k in root if k[0] == at]:
            root[find(k)] = find((at, 'via'))
    for ref, p in pads:
        for k in [k for k in root if isinstance(k, tuple) and isinstance(k[0], tuple)]:
            if (p.drill or k[1] in p.layers or k[1] == 'via') and abs(k[0][0] - p.global_x) <= p.size_x / 2 + 0.011 \
                    and abs(k[0][1] - p.global_y) <= p.size_y / 2 + 0.011:
                root[find(k)] = find(ref)
    out = {}
    for ref, _p in pads:
        out.setdefault(find(ref), []).append(ref)
    return sorted(out.values())


def main():
    write = writer()
    th = lambda ref, net, x, y: (ref, x, y, net, 'th', 0.8, 0.8)                                       # noqa: E731
    smd = lambda ref, net, x, y, sx=0.4, sy=0.4, layer='F.Cu': (ref, x, y, net, layer, sx, sy)          # noqa: E731
    aside = [smd('Y1', 'Y', 3, 18), smd('Y2', 'Y', 6, 18)]                # (a second net: the plan takes two or none)
    with tempfile.TemporaryDirectory(prefix='every_net_') as td:
        b = os.path.join(td, 'b.kicad_pcb')

        # 1. a gap of 0.6 mm between two bars, edge to edge but for it: 0.15 with its clearances fits, 0.5 does not
        bars = [smd('WU', 'W', 10, 4.85, 0.6, 9.3), smd('WD', 'W', 10, 14.95, 0.6, 9.7)]
        write(b, [smd('P1', 'P', 4, 9.8, 0.8, 0.8), smd('P2', 'P', 16, 9.8, 0.8, 0.8), *bars, *aside], [])
        pcb, got, part, _t = plan(b, ['P', 'Y'], layers=('F.Cu',), wide={'P': 0.5})
        r = got.get('P') or {'new_segments': []}
        w = sorted({round(s.width, 3) for s in r['new_segments']})
        mm = lambda f: sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in r['new_segments'] if f(s))  # noqa: E731
        nid = next(i for i, n in pcb.nets.items() if n.name == 'P')
        check('1. a net of a width of its own: planned, at its width but for the gap, clear of the walls',
              'P' in got and not part and w and w[-1] == 0.5 and w[0] < 0.35 and mm(lambda s: s.width > 0.49) > 0.7 * mm(lambda s: True)
              and room(pcb, r, nid) >= CLEAR - 1e-6, f"widths {w}, {mm(lambda s: s.width > 0.49):.1f} of {mm(lambda s: True):.1f} mm wide, "
              f'room {room(pcb, r, nid):.3f}')

        # 2. T: eight pads in a row, found first; Z's pads above and below its middle: Z crosses T's row, or T goes round
        row = [smd(f'T{k}', 'T', 3 + 2 * k, 10) for k in range(8)]
        write(b, [*row, smd('Z1', 'Z', 10, 9), smd('Z2', 'Z', 10, 11), *aside], [])
        asked, real = [], pt.collections.defaultdict
        import grid_router
        search = grid_router.plan_search

        def spy(*a, **k):
            asked.append((a[9], len(a[16])))                              # (the net, the points its estimate is made to)
            return search(*a, **k)
        grid_router.plan_search = spy
        try:
            pcb, got, part, _t = plan(b, ['T', 'Z', 'Y'], layers=('F.Cu', 'B.Cu'))
        finally:
            grid_router.plan_search = search
        tid = next(i for i, n in pcb.nets.items() if n.name == 'T')
        n_t = sum(1 for n, _k in asked if n == tid)
        check('2. a tree placed when the signals stand: each leg searched once, one round the signal across it; both whole',
              not part and {'T', 'Z'} <= set(got) and joined(pcb, got['T'], 'T') == [[f'T{k}' for k in range(8)]] and n_t == 7,
              f'{n_t} searches of its seven legs; in part {sorted(part)}')

        # 3. one layer, a door a track wide at (10, 10): S either side of it, P's six pads on one side and one on the other
        wall = [smd('WU', 'W', 10, 4.875, 0.4, 9.55), smd('WD', 'W', 10, 15.125, 0.4, 9.55)]
        write(b, [*wall, smd('S1', 'S', 1.5, 10), smd('S2', 'S', 18.5, 10), *aside,
                  *[smd(f'P{k}', 'P', 3 + k, 12.5) for k in range(6)], smd('P6', 'P', 11.5, 12.5)], [])
        pcb, got, part, _t = plan(b, ['S', 'P', 'Y'], layers=('F.Cu',), wide={'P': 0.3})
        check('3. ...and first, being worth keeping in part: the signal has the one door, the power net its six pads',
              part == {'P'} and 'S' in got and joined(pcb, got['S'], 'S') == [['S1', 'S2']]
              and joined(pcb, got['P'], 'P') == [[f'P{k}' for k in range(6)], ['P6']],
              f"in part {sorted(part)}; {joined(pcb, got['P'], 'P') if 'P' in got else 'P not planned'}")

        # 4. T's first pad (the largest piece: it has a track) ringed by walls, on one layer
        ring = [smd(f'W{k}', 'W', round(4 + dx, 2), round(10 + dy, 2), 0.6, 0.6)
                for k, (dx, dy) in enumerate((i, j) for i in (-0.9, 0, 0.9) for j in (-0.9, 0, 0.9) if i or j)]
        write(b, [smd('T0', 'T', 4, 10, 0.6, 0.6), smd('T1', 'T', 10, 10), smd('T2', 'T', 13, 10), smd('T3', 'T', 16, 10), *ring,
                  *aside], [], tracks=[('T', 'F.Cu', 4.0, 10.0, 4.1, 10.0, 0.15), ('T', 'F.Cu', 4.1, 10.0, 4.1, 10.1, 0.15)])
        pcb, got, part, _t = plan(b, ['T', 'Y'], layers=('F.Cu',))
        check('4. a tree whose first piece is walled in: its other pads joined',
              part == {'T'} and joined(pcb, got['T'], 'T') == [['T0'], ['T1', 'T2', 'T3']],
              f"{joined(pcb, got['T'], 'T') if 'T' in got else 'T not planned'}")

        # 5. K1 ringed on the front, a place for a 0.25 via in the ring and none for a 0.5 one; K2 clear
        posts = [smd(f'H{k}', 'W', round(6 + 0.62 * dx, 3), round(10 + 0.62 * dy, 3), 0.5, 0.5)
                 for k, (dx, dy) in enumerate((i, j) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j)]
        write(b, [smd('K1', 'K', 6, 10, 0.3, 0.3), smd('K2', 'K', 14, 10), *posts, *aside], [])
        _p, got, part, _t = plan(b, ['K', 'Y'])
        v = {(round(v.x, 2), round(v.y, 2)): v.size for v in (got.get('K') or {'new_vias': ()})['new_vias']}
        small = pt.small_via(_p, GridRouteConfig(via_size=0.5, via_drill=0.3))
        had = fab_tiers.may_narrow
        fab_tiers.may_narrow = lambda: False
        try:
            _q, none, _part, _t = plan(b, ['K', 'Y'])
        finally:
            fab_tiers.may_narrow = had
        check('5. a pad with no place for the run\'s via: planned with the fab floor\'s there, with the run\'s own elsewhere; '
              'where none smaller may be laid, no way',
              small and v.get((6.0, 10.0)) == small[0] and all(s == 0.5 for at, s in v.items() if at != (6.0, 10.0)) and 'K' not in none,
              f'vias {v}, the floor\'s {small}; without it K is {"planned" if "K" in none else "not planned"}')

        # 6. two pins of G side by side, G poured inside; walls with one opening 0.5 mm wide on the front, holes under it all
        cage = [smd('WL', 'W', 8.6, 10.2, 0.4, 2.4), smd('WR', 'W', 11.4, 10.2, 0.4, 2.4), smd('WT', 'W', 10, 9.2, 2.4, 0.4),
                smd('W1', 'W', 9.1, 11.2, 0.7, 0.4), smd('W2', 'W', 10.9, 11.2, 0.7, 0.4)]
        under = [smd('WB', 'W', 10, 10.2, 3.2, 2.4, 'B.Cu')]
        write(b, [smd('G1', 'G', 9.6, 10, 0.3, 0.6), smd('G2', 'G', 10.4, 10, 0.3, 0.6), smd('G3', 'G', 4, 4), smd('G4', 'G', 16, 4),
                  *cage, *under, *aside, smd('Z1', 'Z', 3, 16), smd('Z2', 'Z', 6, 16)],
              [('G', 'In1.Cu', [(0.5, 0.5), (19.5, 0.5), (19.5, 19.5), (0.5, 19.5)])])
        pcb, _g, _part, taps = plan(b, ['Y', 'Z'], taps=['G'])
        mine = {k: t for k, t in taps.items() if k in ('G at G1.1', 'G at G2.1')}
        one = {'new_segments': [s for t in mine.values() for s in t['new_segments']], 'new_vias': [v for t in mine.values() for v in t['new_vias']]}
        g = joined(pcb, one, 'G')
        check('6. two pins of a poured net behind one opening a track wide: both tapped, by one via',
              len(mine) == 2 and ['G1', 'G2'] in g and len(one['new_vias']) == 1, f'{sorted(mine)}, {len(one["new_vias"])} via(s), {g}')

        # 7. G poured inside over the lower third of the board alone, G1 three millimetres off its edge
        write(b, [smd('G1', 'G', 10, 10), smd('G3', 'G', 4, 15), smd('G4', 'G', 16, 15), *aside, smd('Z1', 'Z', 3, 4),
                  smd('Z2', 'Z', 6, 4)], [('G', 'In1.Cu', [(0.5, 13), (19.5, 13), (19.5, 19.5), (0.5, 19.5)])])
        _pcb, _g, _part, taps = plan(b, ['Y', 'Z'], taps=['G'])
        t = taps.get('G at G1.1')
        d = [round(math.hypot(v.x - 10, v.y - 10), 2) for v in t['new_vias']] if t else []
        check('7. a supply pad with no ground of its pour within a millimetre: a way to it further off', len(d) == 1 and d[0] <= 5.0,
              f'its via {d} mm off')
        # 8. K1 a track wide, off the grid; a track of Y's between two of its pads 0.2999 mm from its middle
        write(b, [smd('K1', 'K', 6, 8.04, TRACK, TRACK), smd('K2', 'K', 14, 4), smd('Y1', 'Y', 4, 8.3399), smd('Y2', 'Y', 4, 14),
                  smd('Y3', 'Y', 8, 8.3399, TRACK, TRACK)], [],
              tracks=[('Y', 'F.Cu', 4.0, 8.3399, 8.0, 8.3399, TRACK)])
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), b, b[:-10] + '_o.kicad_pcb',
                            '--nets', 'K', 'Y', '--track-width', str(TRACK), '--clearance', str(CLEAR), '--via-size', '0.5',
                            '--via-drill', '0.3', '--grid-step', '0.1'], capture_output=True, text=True,
                           env=dict(os.environ, KICAD_PLAN_TOGETHER='1', KICAD_PLAN_TAPS='1', KICAD_PLAN_TAPS_CUT='3'))
        took = [ln.strip() for ln in r.stdout.splitlines() if 'Routed by the plan' in ln or 'Plan not taken' in ln or ln.startswith('Plan: ')]
        check('8. a planned route a tenth of a micron nearer its pad\'s neighbour than the clearance: taken', r.returncode == 0
              and sum('Routed by the plan' in ln for ln in took) == 2 and not any('not taken' in ln for ln in took), '; '.join(took)[:300])
        # 9. A1 and B1 0.4 mm apart in a pocket 1.2 mm x 0.56 mm on the front
        write(b, [smd('A1', 'A', 6, 10, 0.2, 0.2), smd('B1', 'B', 6.4, 10, 0.2, 0.2), smd('A2', 'A', 14, 6), smd('B2', 'B', 14, 14),
                  smd('WU', 'W', 6.2, 9.47, 2.2, 0.5), smd('WD', 'W', 6.2, 10.53, 2.2, 0.5), smd('WL', 'W', 5.35, 10, 0.5, 1.5),
                  smd('WR', 'W', 7.05, 10, 0.5, 1.5)], [])
        _p, got, part, _t = plan(b, ['A', 'B'])
        v = sorted((n, round(v.x, 2), round(v.y, 2), v.size) for n, r in got.items() for v in r['new_vias'] if v.x < 8)
        check('9. two nets with room for two small vias and for no larger: both planned', set(got) - part == {'A', 'B'}
              and [t[3] for t in v] == [small[0]] * 2, f'planned {sorted(set(got) - part)}, the vias in the pocket {v}')

        # 10. G poured on one inner layer, G1's via in a pocket of three walls on it, a ring of them on every other layer; Y's two
        # pads and its straight way at the pocket's mouth
        walls = [smd(f'W{k}{L[:-3]}', 'W', x, y, sx, sy, L) for L in ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')
                 for k, (x, y, sx, sy) in enumerate(((9, 10, 0.4, 2.8), (11, 10, 0.4, 2.8), (10, 11.4, 2.4, 0.4), (10, 8.6, 2.4, 0.4)))
                 if (k, L) != (3, 'In1.Cu')]
        write(b, [smd('G1', 'G', 10, 10), th('G3', 'G', 4, 15), th('G4', 'G', 16, 15), *walls, smd('Y1', 'Y', 9, 8.2, 0.5, 0.3, 'In1.Cu'),
                  smd('Y2', 'Y', 11, 8.2, 0.5, 0.3, 'In1.Cu'), smd('Z1', 'Z', 3, 4), smd('Z2', 'Z', 6, 4)],
              [('G', 'In1.Cu', [(0.5, 0.5), (19.5, 0.5), (19.5, 19.5), (0.5, 19.5)])])
        put_via(b, 'G', 10, 10, 0.5, 0.3)
        pcb, got, _part, taps = plan(b, ['Y', 'Z'], taps=['G'])
        loose = as_drawn(pcb, 'G', [*got.values(), *taps.values()])
        check('10. a pad with a via, the one way of its pour to it under a signal\'s straight way: joined, the signal routed',
              loose == [] and 'Y' in got, f'loose with the plan laid {loose}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
