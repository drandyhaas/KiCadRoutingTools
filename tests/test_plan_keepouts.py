#!/usr/bin/env python3
"""A route run's plan asks the keep-outs that bind some nets and not others (py_router/plan_together.py, with
KICAD_PLAN_TOGETHER=1).

  python3 tests/test_plan_keepouts.py

A rule area a rule of the board closes to the nets it names, an edge connector's finger strip, a net's own edge
floor, a layer a rule closes to a net's tracks: none of these is on a base obstacle map. The router stamps them into
its map while a net they bind routes (net_keepouts.stamp) and forbids a banned layer in that net's own layer costs;
a keep-away rule it prices on its own cost map. The plan searched on tables of its own and asked none of them, so its
routes and its supply pads' vias were laid straight through: a board came back with every violation it had of that
kind on the plan's copper. Each board here is small and drawn in this file; the keep-outs are attached to the parsed
board as the run attaches them (net_keepouts.attach), and the plan is the route step's own, run in this process.

1. A region closed to one net's tracks and vias, between that net's two pads: the plan routes the net round it, and a
   net the region does not bind runs through it. With no region attached the first net runs straight (the control).
2. A strip closed to every net's vias (an edge connector's finger strip is one), a supply pad of a poured net inside
   it: the pad's via stands outside the strip, a track of the pad's own layer leading to it.
3. A region closed to a net's tracks with one of the net's own pads inside it: the plan has no way to that pad and
   lays nothing for the net; the router's search is left the net.
4. A net held further from the board's edge than the board's own band, its pads inside its band: the plan lays
   nothing for it.
5. A layer closed to a net's tracks by a rule (a track ban): the net is not planned; the others are.
6. A keep-away rule that prices ground for a net: the net is not planned; the others are.
7. An area the board closes to every net's tracks on a pad's layer, and to no via, a supply pad inside it, its middle a
   hair off the grid: the pad has its via in it, and the piece from the pad's middle to that via, which joins nothing,
   is not drawn.

Checks 1 (its first two lines), 2 (both lines), 3, 4, 5, 6 and 7 (their first lines) fail on a tree whose plan does not
ask the keep-outs: there the copper named is laid through the region, or the net is planned. The other lines are
controls, and hold on both.
"""
import contextlib
import io
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

BAD = []
N = [0]
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
TRACK = CLEAR = 0.15
STEP = 0.1
FULL = [(0.5, 0.5), (19.5, 0.5), (19.5, 19.5), (0.5, 19.5)]
FRONT = (1, 5, 5, 5)             # the layers' prices: the front cheap (a signal stays on it)
KNOBS = ('KICAD_PLAN_TOGETHER', 'KICAD_PLAN_TAPS', 'KICAD_PLAN_TAPS_PADS', 'KICAD_PLAN_ONLY',
         'KICAD_PLAN_ROUNDS', 'KICAD_PLAN_MAX_PADS')


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def write_board(path, pads, zones, w=20, h=20):
    """a board: `pads` [(ref, x, y, net name, layer of the SMD pad, size x, size y)], `zones` [(net name, layer,
    outline)], the outline (0, 0)-(w, h)"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    nid = {n: i + 1 for i, n in enumerate(sorted({p[3] for p in pads} | {z[0] for z in zones}))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user)'
         ' (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, x, y, net, layer, sx, sy in pads:
        L += [f'\t(footprint "synth:P" (layer "{"B.Cu" if layer == "B.Cu" else "F.Cu"}") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") (effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd rect (at 0 0) (size {sx} {sy}) (layers "{layer}") (net {nid[net]} "{net}") (uuid "{U()}"))',
              '\t)']
    for net, layer, pts in zones:
        L += [f'\t(zone (net {nid[net]}) (net_name "{net}") (layer "{layer}") (uuid "{U()}") (hatch edge 0.5)',
              f'\t\t(connect_pads yes (clearance {CLEAR}))', '\t\t(min_thickness 0.2) (filled_areas_thickness no)',
              '\t\t(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))',
              '\t\t(polygon (pts ' + ' '.join(f'(xy {x} {y})' for x, y in pts) + '))', '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (w, 0)), ((w, 0), (w, h)), ((w, h), (0, h)), ((0, h), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def region(name, box, nets, tracks=False, vias=False, layers=None):
    """a keep-out region as the run's derivations make one: a rectangle `box` (x0, y0, x1, y1), on `layers` (all
    copper), closed to the tracks / the vias of the nets named unless `tracks` / `vias`"""
    x0, y0, x1, y1 = box
    return {'name': name, 'rule': name, 'polygon': [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], 'holes': [],
            'layers': set(layers or LAYERS), 'tracks_allowed': tracks, 'vias_allowed': vias, 'nets': frozenset(nets)}


def plan(path, signals, keepouts=(), costs=FRONT, areas=(), **config):
    """The route step's plan of the board at `path` (plan_together.plan_run) with `keepouts` attached to the board as
    the run attaches its own and `areas` its own rule areas, KICAD_PLAN_TOGETHER=1 in the environment -> (the supply pads'
    copper {name: result}, the signals' routes {net: result}, the plan's own lines, the parsed board)."""
    import env_knobs
    import plan_together as pt
    from kicad_parser import parse_kicad_pcb
    from net_keepouts import attach
    from routing_config import GridRouteConfig
    old = {k: os.environ.pop(k, None) for k in KNOBS}
    os.environ.update({'KICAD_PLAN_TOGETHER': '1'})
    env_knobs.refresh()
    try:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            pcb = parse_kicad_pcb(path)
            attach(pcb, list(keepouts))
            pcb.board_info.keepouts = list(pcb.board_info.keepouts or ()) + list(areas)
            cfg = GridRouteConfig(layers=list(LAYERS), clearance=CLEAR, track_width=TRACK, via_size=0.5,
                                  via_drill=0.3, grid_step=STEP, layer_costs=list(costs), **config)
            ids = {n.name: i for i, n in pcb.nets.items()}
            pt.plan_run(pcb, cfg, [(n, ids[n]) for n in signals], tap_ids=[i for n, i in ids.items() if n])
        name = {i: n for n, i in ids.items()}
        return ({r['tap']: r for r in getattr(cfg, '_planned_taps', None) or ()},
                {name[i]: r for i, r in sorted((getattr(cfg, '_planned_routes', None) or {}).items())},
                [ln for ln in buf.getvalue().splitlines() if ln.startswith('Plan:')], pcb)
    finally:
        for k in KNOBS:
            os.environ.pop(k, None)
        os.environ.update({k: v for k, v in old.items() if v is not None})
        env_knobs.refresh()


def inside(pcb, results, keepouts):
    """the plan's copper of `results` a keep-out forbids, by the run's own judge: [(region, kind, net name)]"""
    from net_keepouts import audit_items
    segs = [s for r in results for s in r['new_segments']]
    vias = [v for r in results for v in r['new_vias']]
    return [(ko['name'], kind, pcb.nets[item.net_id].name) for ko, kind, item in
            audit_items(pcb, segs, vias, list(keepouts))]


def crosses(result, box):
    """a track of `result` with a point inside the rectangle `box`"""
    x0, y0, x1, y1 = box
    for s in result['new_segments']:
        for t in range(21):
            x = s.start_x + (s.end_x - s.start_x) * t / 20.0
            y = s.start_y + (s.end_y - s.start_y) * t / 20.0
            if x0 < x < x1 and y0 < y < y1:
                return True
    return False


SIGNALS = [('S1', 4.0, 9.0, 'S', 'F.Cu', 0.4, 0.4), ('S2', 16.0, 9.0, 'S', 'F.Cu', 0.4, 0.4),
           ('U1', 4.0, 11.0, 'U', 'F.Cu', 0.4, 0.4), ('U2', 16.0, 11.0, 'U', 'F.Cu', 0.4, 0.4),
           ('T1', 3.0, 3.0, 'T', 'F.Cu', 0.4, 0.4), ('T2', 6.0, 3.0, 'T', 'F.Cu', 0.4, 0.4)]


def main():
    tmp = tempfile.mkdtemp(prefix='plan_keepouts_')

    # 1. a region closed to one net, between its pads
    path = os.path.join(tmp, 'area.kicad_pcb')
    write_board(path, SIGNALS, [])
    box = (9.0, 6.0, 11.0, 14.0)
    kos = [region('closed to S', box, {'S'})]
    _taps, routes, lines, pcb = plan(path, ['S', 'T', 'U'], kos)
    found = inside(pcb, list(routes.values()), kos)
    check('1. the plan lays no copper of a net inside a region closed to that net', not found,
          f'{found or "none"}; {lines[:1]}')
    check('1. ...and still routes the net, round the region',
          'S' in routes and not crosses(routes['S'], box), f'planned: {sorted(routes)}')
    check('1. a net the region does not bind runs through it', 'U' in routes and crosses(routes['U'], box),
          f'planned: {sorted(routes)}')
    _taps, routes0, _lines, _pcb = plan(path, ['S', 'T', 'U'])
    check('1. with no region attached the first net runs straight through the same ground (the control)',
          'S' in routes0 and crosses(routes0['S'], box), f'planned: {sorted(routes0)}')

    # 2. a strip closed to every net's vias, a supply pad inside it
    path = os.path.join(tmp, 'strip.kicad_pcb')
    pads = [('P', 10.0, 10.0, 'G', 'F.Cu', 0.4, 0.4), ('G1', 4.0, 16.0, 'G', 'F.Cu', 0.6, 0.6),
            ('S1', 4.0, 4.0, 'S', 'F.Cu', 0.4, 0.4), ('S2', 16.0, 4.0, 'S', 'F.Cu', 0.4, 0.4),
            ('T1', 3.0, 3.0, 'T', 'F.Cu', 0.4, 0.4), ('T2', 6.0, 3.0, 'T', 'F.Cu', 0.4, 0.4)]
    write_board(path, pads, [('G', 'In1.Cu', FULL)])
    pads0, strip = pads, (8.0, 9.4, 12.0, 13.0)
    kos = [region('no via', strip, {'G', 'S', 'T'}, tracks=True)]
    taps, routes, lines, pcb = plan(path, ['S', 'T'], kos)
    found = inside(pcb, list(taps.values()) + list(routes.values()), kos)
    check("2. a supply pad's via stands outside a strip closed to its net's vias", not found,
          f'{found or "none"}; {lines[1:2]}')
    mine = taps.get('G at P.1')
    check("2. ...and the pad has its via from the plan, a track of its own layer leading to it",
          mine is not None and len(mine['new_vias']) == 1 and any(s.layer == 'F.Cu' for s in mine['new_segments']),
          f'{sorted(taps)}')

    # 3. a region closed to a net's tracks with the net's own pad inside it
    path = os.path.join(tmp, 'own.kicad_pcb')
    write_board(path, SIGNALS, [])
    box = (15.0, 8.0, 17.0, 10.0)
    kos = [region('closed to S', box, {'S'}, vias=True, layers=['F.Cu'])]
    _taps, routes, lines, pcb = plan(path, ['S', 'T', 'U'], kos)
    check('3. a net with a pad inside a region closed to its own tracks is left to the search', 'S' not in routes,
          f'planned: {sorted(routes)}; {lines[:1]}')
    check('3. ...and the other nets are planned', {'T', 'U'} <= set(routes), f'planned: {sorted(routes)}')

    # 4. a net held further from the edge than the board's band, its pads inside its own band
    path = os.path.join(tmp, 'edge.kicad_pcb')
    pads = [('S1', 4.0, 0.8, 'S', 'F.Cu', 0.4, 0.4), ('S2', 16.0, 0.8, 'S', 'F.Cu', 0.4, 0.4)] + SIGNALS[2:]
    write_board(path, pads, [])
    band = [{'name': 'edge clearance', 'edge_band': True, 'nets': frozenset({'S'}),
             'track': {layer: 1.5 for layer in LAYERS}, 'via': 1.5, 'layers': ['*.Cu']}]
    _taps, routes, lines, pcb = plan(path, ['S', 'T', 'U'], band)
    check('4. a net is not laid inside the band that holds it off the edge', 'S' not in routes,
          f'planned: {sorted(routes)}; {lines[:1]}')
    _taps, routes0, _lines, _pcb = plan(path, ['S', 'T', 'U'])
    check('4. with no band attached the net is planned there (the control)', 'S' in routes0,
          f'planned: {sorted(routes0)}')

    # 5. a layer closed to a net's tracks
    path = os.path.join(tmp, 'ban.kicad_pcb')
    write_board(path, SIGNALS, [])
    ban = [{'name': 'front (forbidden layers)', 'rule': 'front', 'polygon': None, 'holes': [], 'layers': {'F.Cu'},
            'tracks_allowed': False, 'vias_allowed': True, 'nets': frozenset({'S'}), 'layer_ban': True}]
    _taps, routes, lines, pcb = plan(path, ['S', 'T', 'U'], ban)
    check('5. a net a rule keeps off a layer is not planned', 'S' not in routes, f'planned: {sorted(routes)}')
    check('5. ...and the other nets are', {'T', 'U'} <= set(routes), f'planned: {sorted(routes)}')

    # 6. a keep-away rule that prices ground for a net
    path = os.path.join(tmp, 'away.kicad_pcb')
    write_board(path, SIGNALS + [('W1', 10.0, 9.6, 'W', 'F.Cu', 0.4, 0.4)], [])
    _taps, routes, lines, pcb = plan(path, ['S', 'T', 'U'], keep_away=('S:W:1.0',))
    check('6. a net a keep-away rule prices is not planned', 'S' not in routes, f'planned: {sorted(routes)}')
    check('6. ...and the other nets are', {'T', 'U'} <= set(routes), f'planned: {sorted(routes)}')

    # 7. an area the board closes to every net's tracks, a supply pad inside it, its middle a hair off the grid
    path = os.path.join(tmp, 'middle.kicad_pcb')
    write_board(path, [('P', 10.0, 10.015, 'G', 'F.Cu', 0.8, 0.8)] + pads0[1:], [('G', 'In1.Cu', FULL)])
    area = {k: v for k, v in region('no tracks', strip, (), vias=True, layers=['F.Cu']).items() if k != 'nets'}
    taps, routes, lines, pcb = plan(path, ['S', 'T'], areas=[area])
    mine = taps.get('G at P.1') or {'new_segments': [], 'new_vias': []}
    from check_drc import copper_keepout_gate
    why = copper_keepout_gate(pcb)(mine['new_segments'], mine['new_vias'])
    check("7. a supply pad in an area closed to every net's tracks: none enters it", not why, why)
    check('7. ...and the pad has its via', len(mine['new_vias']) == 1, f'{sorted(taps)}; {lines[1:2]}')

    print(f'\n{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
