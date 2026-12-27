#!/usr/bin/env python3
"""A pour of any size has a fill model, and it is the one the plain rasters of cells give (#2290).

The model never paints its rasters: it keeps their runs (py_router/run_raster.py) and makes them from the run each
knock-out takes of each line of cells. The claim is that this changes nothing but the time and the memory:

  A. the reported board: a ground pad inside a ring of another net's track is
     off the pour on 280 x 275 mm and on 600 x 500 mm, the two pads outside it
     are on (a pour that large had no model once, and its outline was taken for
     the fill); and the clean-up that takes away tracks a pour makes needless
     leaves the one track that joins it; the 120 million cells of the 600 x 500
     mm pour take under 20 MB while it is made
  B. the same program on plain arrays, each cell measured by itself
     (tests/plain_raster.py), makes the same model: labels, free cells, grown
     core and clip -- the plain model, the conservative one with
     the pads joined by spokes, and one of wider net classes; what a pour below
     gives way to, too -- on boards with inner planes, with a pour under others,
     with a keep-out, a cut-out and a pad of its own outline
  C. KiCad's own fill, read into a model, is the same
  D. the readers say the same of both: the voltage drop, the
     regions of a plane, which pieces of two pours share copper, how far one
     piece lies from another, what a pour's own copper stands on
  E. scipy has no part in it: KiCad's bundled Python has none
  F. what lies above a pour costs what it says to it: five hundred teardrops are laid onto each grid at once, and a pour
     whose outline does not come near is not asked for its fill
  G. a foreign rectangular pad is no fill at a zone clearance of 0 either

    python3 tests/test_fill_model_by_runs.py
"""
import contextlib
import copy
import io
import os
import subprocess
import sys
import tempfile
import tracemalloc

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools'), TESTS_DIR]
RUN_ALL_TIMEOUT = 600

from plain_raster import PlainRuns, plainly             # noqa: E402
from run_utils import evidence                          # noqa: E402
from synth import RoutingBoard                          # noqa: E402
import plane_fill_model as pfm                          # noqa: E402
from check_connected import check_net_connectivity      # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb       # noqa: E402
from pcb_modification import bump_copper_epoch, prune_pour_redundant_tracks  # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    print(('  PASS ' if cond else '  FAIL ') + name + ('' if cond or not detail else f'  {detail}'))
    if not cond:
        FAILS.append(name)


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def zone(b, net, layer, pts, mth=0.1, prio=0, more=''):
    b.items.append('  (zone (net %d) (net_name "%s") (layer "%s") (uuid "%s") (hatch edge 0.5) %s (connect_pads %s(clearance 0.2)) '
                   '(min_thickness %g) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts %s)))'
                   % (b.net(net), net, layer, b._uid(), f'(priority {prio})' if prio else '', more, mth,
                      ' '.join('(xy %.4f %.4f)' % p for p in pts)))


def parsed(b, tmp, name):
    path = os.path.join(tmp, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        f.write('{"board": {"design_settings": {"rules": {"min_clearance": 0.1}}}}')
    return parse_kicad_pcb(evidence(path))


def ringed(w, h, tmp, name):
    """The reported board: a ground pour over all of it, a pad at two corners,
    and a pad in a ring of another net's track with a 0.32 mm gap in it, which
    leaves no room for the pour and its clearance."""
    b = RoutingBoard(w=w, h=h)
    b.pad('J1', 10, 10, 'GND', tht=True, sx=1.8, sy=1.8)
    b.pad('J2', w - 10, h - 10, 'GND', tht=True, sx=1.8, sy=1.8)
    b.pad('R1', 30, 30, 'GND', sx=1.5, sy=1.5)
    ring = [(34, 30.285), (34, 34), (26, 34), (26, 26), (34, 26), (34, 29.715)]
    for p, q in zip(ring, ring[1:]):
        b.seg(*p, *q, 'SIG', w=0.25)
    zone(b, 'GND', 'F.Cu', rect(0.5, 0.5, w - 0.5, h - 0.5), more='yes ')
    return parsed(b, tmp, name)


def off_the_ground(pcb):
    net = next(i for i, n in pcb.nets.items() if n.name == 'GND')
    r = check_net_connectivity(net, [], [], pcb.pads_by_net[net], [z for z in pcb.zones if z.net_id == net], pcb_data=pcb)
    return r['connected'], sorted(p[3] for p in r['disconnected_pads'])


def part_a(tmp):
    for w, h in ((280, 275), (600, 500)):
        pcb = ringed(w, h, tmp, f'ring_{w}')
        got = off_the_ground(pcb)
        check(f'A. {w} x {h} mm: the pad in the ring is off the pour', got == (False, ['R1']), got)
        gnd = next(i for i, n in pcb.nets.items() if n.name == 'GND')
        pcb.segments.append(Segment(30, 30, 37, 30, width=0.1, layer='F.Cu', net_id=gnd))
        bump_copper_epoch(pcb)
        gone, _nets = prune_pour_redundant_tracks(pcb, {gnd}, channel_margin=0.2)
        check(f'A. {w} x {h} mm: the track through the gap, which alone joins it, stays', not gone, len(gone))
    pcb = parse_kicad_pcb(os.path.join(tmp, 'ring_600.kicad_pcb'))
    pfm._LEFT_BEHIND.clear()
    tracemalloc.start()
    m = pfm.get_zone_model(pcb, next(z for z in pcb.zones if z.net_id))
    peak = tracemalloc.get_traced_memory()[1] / 1e6
    tracemalloc.stop()
    check('A. 600 x 500 mm: 120 million cells in under 20 MB', m.nx * m.ny > 115e6 and peak < 20, f'{m.nx * m.ny / 1e6:.0f} M, {peak:.0f} MB')


def differences(a, b):
    """What two models of one pour do not have in common, `b` the one on plain arrays."""
    if not (a.ok and b.ok):
        return [f'ok {a.ok} {b.ok}']
    out = [] if isinstance(b.labels, PlainRuns) and not isinstance(a.labels, PlainRuns) else ['not on plain arrays']
    if a._n != b._n:
        out.append(f'n {a._n} {b._n}')
    pairs = [('labels', a.labels, b.labels)]
    if (a._made is None) != (b._made is None):
        out.append('what it was made of')
    elif a._made is not None:
        pairs += [(k, getattr(a._made, k), getattr(b._made, k)) for k in ('links', 'free', 'clip')]
    out += [k for k, x, y in pairs if x.shape != y.shape or x.dtype != y.dtype or not np.array_equal(x.all(), y.all())]
    if getattr(a, '_spokes', None) != getattr(b, '_spokes', None):
        out.append('spokes')
    if a.largest_component() != b.largest_component() or a.label_boxes() != b.label_boxes():
        out.append('largest or boxes')
    return out


def crowded(tmp):
    """Two pours of one net over and under others, a keep-out, a cut-out, a pad
    of its own outline and a field of vias of another net."""
    b = RoutingBoard(w=70, h=50)
    b.pad('J1', 3, 3, 'GND', tht=True, sx=1.6, sy=1.6)
    b.pad('J2', 66, 46, 'GND', tht=True, sx=1.6, sy=1.6)
    b.pad('C1', 20, 20, 'VCC', sx=1.2, sy=0.8)
    b.pad('C2', 40, 30, 'GND', sx=1.2, sy=0.8)
    for i in range(9):
        for j in range(9):
            b.via(24 + 0.8 * i, 10 + 0.8 * j, 'GND' if (i, j) == (4, 4) else 'SIG', size=0.45, drill=0.2)
    b.seg(5, 40, 45, 12, 'SIG', w=0.2)
    b.seg(8, 6, 8, 44, 'SIG', w=0.25)
    b.ring([(50, 30), (56, 30), (56, 36), (50, 36)], 'SIG')
    b.items.append('  (footprint "synth:POLY" (layer "F.Cu") (uuid "%s") (at 34 40) (property "Reference" "U1" (at 0 -2 0) (layer "F.SilkS") '
                   '(uuid "%s") (effects (font (size 0.5 0.5) (thickness 0.1)))) (pad "1" smd custom (at 0 0) (size 0.4 0.4) '
                   '(layers "F.Cu" "F.Mask") (net %d "SIG") (options (clearance outline) (anchor rect)) (primitives (gr_poly (pts '
                   '(xy -2 -1) (xy 2 -1) (xy 2 1) (xy 0 0.2) (xy -2 1)) (width 0) (fill yes))) (uuid "%s")))' % (b._uid(), b._uid(), b.net('SIG'), b._uid()))
    b.items.append('  (gr_rect (start 58 8) (end 62 14) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) (uuid "synth-slot"))')
    b.items.append('  (zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (uuid "synth-ko") (hatch edge 0.5) (connect_pads (clearance 0)) '
                   '(min_thickness 0.25) (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour not_allowed) (footprints allowed)) '
                   '(fill (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon (pts (xy 12 26) (xy 22 26) (xy 18 34))))')
    zone(b, 'GND', 'F.Cu', rect(0.5, 0.5, 69.5, 49.5))
    zone(b, 'VCC', 'F.Cu', [(14, 14), (30, 16), (28, 24), (15, 22)], prio=2)
    zone(b, 'SIG', 'F.Cu', rect(38, 26, 47, 34), mth=0.25, prio=1)
    zone(b, 'GND', 'B.Cu', rect(0.5, 0.5, 69.5, 49.5), mth=0.25)
    return parsed(b, tmp, 'crowded')


def part_b(tmp):
    boards = [('a board with everything on it', crowded(tmp))]
    for name in ('kit-dev-coldfire-xilinx_5213.kicad_pcb', 'flat_hierarchy.kicad_pcb', 'sonde_u.kicad_pcb'):
        boards.append((name, parse_kicad_pcb(evidence(os.path.join(ROOT, 'kicad_files', name)))))
    for what, pcb in boards:
        bad, n = [], 0
        classes = {i: 0.31 for i in sorted(pcb.nets)[::3]}
        for z in pcb.zones:
            if not z.net_id or not z.polygon:
                continue
            for kind, kw in (('plain', {}), ('conservative', dict(conservative=True, thermals=True, hole_clearance=0.25)),
                             ('wider classes', dict(net_clearances=classes))):
                got = []
                for how in (contextlib.nullcontext, plainly):
                    with how():
                        pcb.__dict__.pop(pfm._CACHE_ATTR, None)
                        m = pfm.ZoneFillModel(pcb, z, **kw)
                        got.append((m, *(pfm.kept_fill(pcb, z, m, widest=w) for w in ((False, True) if not kw else ()))))
                n += 1
                d = differences(got[0][0], got[1][0])
                for x, y in zip(got[0][1:], got[1][1:]):
                    if (x is None) != (y is None) or x is not None and not np.array_equal(x.all(), y.all()):
                        d.append('what a pour below gives way to')
                if d:
                    bad.append((z.net_name, z.layer, kind, d))
        pcb.__dict__.pop(pfm._CACHE_ATTR, None)
        check(f'B. {what}: {n} models are those of the plain arrays', n > 0 and not bad, bad[:3])


def part_c(tmp):
    pcb = crowded(tmp)
    z = next(z for z in pcb.zones if z.net_name == 'GND' and z.layer == 'F.Cu')
    # (two that overlap, and one of a few cells)
    islands = [rect(0.7, 0.7, 40, 40), [(45, 1), (68, 1), (68, 48), (42, 48), (42, 44), (60, 44), (60, 5), (45, 5)],
               rect(39, 39, 41, 41), rect(41, 41, 41.6, 41.6)]
    a = pfm.IslandFillModel(pcb, z, islands)
    with plainly():
        b = pfm.IslandFillModel(pcb, z, islands)
    kept = pfm.kept_fill(pcb, z, a)
    check("C. KiCad's own fill is read the same", not differences(a, b) and np.array_equal(kept.all(), b.labels > 0) and a._n == 4,
          differences(a, b))


def part_d(tmp):
    import check_impedance
    import power_drop
    from plan_together import tap_nets
    from plane_region_connector import find_disconnected_zone_regions
    from routing_config import GridRouteConfig
    pcb = crowded(tmp)
    ids = {n.name: i for i, n in pcb.nets.items() if n.name}
    gnd = ids['GND']
    on_f = [z for z in pcb.zones if z.net_id == gnd and z.layer == 'F.Cu'][0]
    # a track across the pour: two large pieces and the small ones
    pcb.segments.append(Segment(0.3, 25, 69.7, 25, width=0.2, layer='F.Cu', net_id=ids['SIG']))
    said = []
    for how in (contextlib.nullcontext, plainly):
        with how():
            pcb.__dict__.pop(pfm._CACHE_ATTR, None)
            said.append({})
            said_ = said[-1]
            drop = power_drop.solve_net(pcb, gnd, ['J1.1'], {'J2.1': 1.0, 'C2.1': 0.5})
            said_['the voltage drop'] = [(k, drop[k]) for k in sorted(drop) if k not in ('pcb', 'seconds')]
            regions = find_disconnected_zone_regions(gnd, 'F.Cu', (0.5, 0.5, 69.5, 49.5), pcb, GridRouteConfig(), zone_layers={'F.Cu', 'B.Cu'})
            said_['the regions of a plane'] = [sorted(map(sorted, regions[0])), sorted(map(sorted, regions[1]))]
            m = pfm.get_zone_model(pcb, on_f)
            back = pfm.get_zone_model(pcb, next(z for z in pcb.zones if z.net_id == gnd and z.layer == 'B.Cu'))
            said_['the pieces two pours share copper in'] = sorted(check_impedance._overlapping_components(m, back))
            said_['what the net stands on'] = sorted(pfm.own_copper_components(pcb, gnd, 'F.Cu', m))
            (_layer, where), = tap_nets(pcb, [gnd], model_of=lambda p, z: pfm.get_zone_model(p, z) if z is on_f else None)[gnd][:1]
            main = m.largest_component()
            said_['how far each piece lies from the largest'] = [round(where.gap(c), 9) for c in sorted(m.label_set()) if c != main]
            pts = np.random.default_rng(4).uniform((0, 0), (70, 50), (400, 2))
            said_['where the ground lies'] = where.contains_xy(pts[:, 0], pts[:, 1]).tolist()
            said_['the piece at a point'] = [m.query_component(x, y, 0.4) for x, y in pts]
            said_['the nearest point of the largest piece'] = [m.nearest_component_point(x, y, main, 2.0) for x, y in pts[:60]]
            said_['the piece under a pad'] = [m.query_pad(p) for p in pcb.pads_by_net[gnd]]
    for k, v in said[0].items():
        check(f'D. {k}: the same', v == said[1][k] and bool(v), str((v, said[1][k]))[:300])


def part_e(tmp):
    crowded(tmp)
    code = ("import sys; sys.modules['scipy'] = None; sys.path[:0] = [%r]; import plane_fill_model as p; from kicad_parser import parse_kicad_pcb; "
            "b = parse_kicad_pcb(%r); print(*[(m._n, m.labels.a.size, len(p.own_copper_components(b, z.net_id, z.layer, m))) for z in b.zones if z.net_id "
            "for m in [p.get_zone_model(b, z)]])" % (os.path.join(ROOT, 'py_router'), os.path.join(tmp, 'crowded.kicad_pcb')))
    r = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True)
    pcb = parse_kicad_pcb(os.path.join(tmp, 'crowded.kicad_pcb'))
    want = [(m._n, m.labels.a.size, len(pfm.own_copper_components(pcb, z.net_id, z.layer, m))) for z in pcb.zones if z.net_id for m in [pfm.get_zone_model(pcb, z)]]
    check('E. the same models without scipy', r.stdout.strip().endswith(' '.join(map(str, want))) and len(want) == 4, (r.stdout + r.stderr)[-300:])


def part_f(tmp):
    b = RoutingBoard(w=90, h=60)
    b.pad('J1', 5, 5, 'GND', tht=True, sx=1.6, sy=1.6)
    zone(b, 'GND', 'F.Cu', rect(0.5, 0.5, 60, 59))
    zone(b, 'VCC', 'F.Cu', rect(40, 40, 58, 55), prio=1)
    zone(b, 'SIG', 'F.Cu', rect(70, 5, 88, 55), prio=2)
    pcb = parsed(b, tmp, 'above')
    low, near, far = (next(z for z in pcb.zones if z.net_name == n) for n in ('GND', 'VCC', 'SIG'))
    for k in range(500):
        d = copy.copy(near)
        x, y = 3 + 1.8 * (k % 20), 8 + 1.9 * (k // 20)
        d.teardrop, d.priority, d.polygon = True, 9, [(x, y), (x + 0.8, y + 0.2), (x, y + 0.5)]
        pcb.zones.append(d)
    asked = [0]
    orig = pfm.Grid.near

    def counted(self, *a, **kw):
        asked[0] += 1
        return orig(self, *a, **kw)
    pfm.Grid.near = counted
    try:
        m = pfm.get_zone_model(pcb, low)
    finally:
        pfm.Grid.near = orig
    check('F. 500 teardrops and two pours above: a dozen shapes laid onto the grids', m is not None and asked[0] < 20, asked[0])
    bare = [m.query_component(z.polygon[0][0] + 0.2, z.polygon[0][1] + 0.25) for z in pcb.zones if getattr(z, 'teardrop', False)]
    check('F. under each teardrop there is no fill', bare == [0] * 500, sum(map(bool, bare)))
    made = {k[2] for k in getattr(pcb, pfm._CACHE_ATTR)}
    check('F. the pour far off was not asked for its fill, the near one was', id(near) in made and id(far) not in made)


def part_g(tmp):
    b = RoutingBoard(w=30, h=20)
    b.pad('J1', 5, 5, 'GND', tht=True, sx=1.6, sy=1.6)
    b.pad('R1', 15, 10, 'SIG', sx=2.0, sy=1.2)
    zone(b, 'GND', 'F.Cu', rect(0.5, 0.5, 29, 19))
    pcb = parsed(b, tmp, 'zero')
    z = next(z for z in pcb.zones if z.net_id)
    z.clearance = 0.0
    m = pfm.ZoneFillModel(pcb, z)
    on = [m.query_component(15 + dx, 10 + dy) for dx in (-0.9, 0, 0.9) for dy in (-0.5, 0, 0.5)]
    check('G. at a clearance of 0 the pour stops at the pad', on == [0] * 9 and all(m.query_component(15 + dx, 10) for dx in (-1.1, 1.1)), on)


def main():
    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stderr(io.StringIO()):
        for part in (part_a, part_b, part_c, part_d, part_e, part_f, part_g):
            part(tmp)
    print('ALL PASS' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
