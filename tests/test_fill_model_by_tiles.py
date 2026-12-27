#!/usr/bin/env python3
"""A pour of any size has a fill model, the one a small pour has (#2290).

A pour of more than plane_fill_model._MAX_CELLS cells of half its minimum
width -- at the 0.1 mm of our own pours, 274 x 274 mm -- had no model, and the
connectivity check then took every pad inside its outline for joined: the
autorouter read "0 open" and skipped the pass that would have joined a pad cut
off from the ground. Such a pour is now kept by tiles (tiled_raster), made
from what lies on each. The claim is that this changes nothing but the memory:

  A. the reported board: a ground pad inside a ring of another net's track is
     off the pour on 280 x 275 mm and on 600 x 500 mm, the two pads outside it
     are on; so is it on a small board once the limit is under its size; and
     the clean-up that takes away tracks a pour makes needless leaves the one
     track that joins it (it took it, on the outline's word); the arrays of
     the 600 x 500 mm model take under 60 MB, 120 million cells
  B. the same pour held whole and by tiles: every array a reader or an update
     reads is equal, cell for cell -- the plain model, the conservative one with
     the pads joined by spokes, and one of wider net classes; what a pour below
     gives way to, too -- on boards with inner planes, with a pour under others,
     with a keep-out, a cut-out and a pad of its own outline; with scipy and
     on our own labeller, the one KiCad's bundled Python has
  C. a model by tiles brought up to later copper is the model a fresh build
     makes, where the labels follow from the changed windows and where they
     are found anew
  D. KiCad's own fill, read into a model, is the same by tiles
  E. the readers of the whole raster say the same: the voltage drop, the
     regions of a plane, which pieces of two pours share copper, how far one
     piece lies from another, what a pour's own copper stands on

    python3 tests/test_fill_model_by_tiles.py
"""
import contextlib
import io
import os
import random
import sys
import tempfile
import tracemalloc

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'py_tools'), TESTS_DIR]
RUN_ALL_TIMEOUT = 600

from run_utils import evidence                          # noqa: E402
from synth import RoutingBoard                          # noqa: E402
import plane_fill_model as pfm                          # noqa: E402
from check_connected import check_net_connectivity      # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb  # noqa: E402
from pcb_modification import bump_copper_epoch, prune_pour_redundant_tracks  # noqa: E402

FAILS = []
WHOLE = pfm._MAX_CELLS
FEW = 100           # (a limit every pour here is over)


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


def forget(pcb):
    pcb.__dict__.pop(pfm._CACHE_ATTR, None)
    pfm._LEFT_BEHIND.clear()
    pfm._MODELS_BY_ZONE_ID.clear()


@contextlib.contextmanager
def limit(cells):
    was, pfm._MAX_CELLS = pfm._MAX_CELLS, cells
    pfm._LEFT_BEHIND.clear()
    pfm._MODELS_BY_ZONE_ID.clear()
    try:
        yield
    finally:
        pfm._MAX_CELLS = was
        pfm._LEFT_BEHIND.clear()
        pfm._MODELS_BY_ZONE_ID.clear()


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
    for w, h, cells in ((280, 275, None), (600, 500, None), (48, 44, FEW)):
        pcb = ringed(w, h, tmp, f'ring_{w}')
        size = f'{w} x {h} mm' + ('' if cells is None else ', over a limit set under its size')
        with limit(cells or WHOLE):
            got = off_the_ground(pcb)
        check(f'A. {size}: the pad in the ring is off the pour', got == (False, ['R1']), got)
        gnd = next(i for i, n in pcb.nets.items() if n.name == 'GND')
        pcb.segments.append(Segment(30, 30, 37, 30, width=0.1, layer='F.Cu', net_id=gnd))
        bump_copper_epoch(pcb)
        with limit(cells or WHOLE):
            gone, _nets = prune_pour_redundant_tracks(pcb, {gnd}, channel_margin=0.2)
        check(f'A. {size}: the track through the gap, which alone joins it, stays', not gone, len(gone))
    pcb = parse_kicad_pcb(os.path.join(tmp, 'ring_600.kicad_pcb'))
    tracemalloc.start()
    m = pfm.get_zone_model(pcb, next(z for z in pcb.zones if z.net_id))
    peak = tracemalloc.get_traced_memory()[1] / 1e6
    tracemalloc.stop()
    check('A. 600 x 500 mm: 120 million cells in under 60 MB', m.nx * m.ny > 115e6 and peak < 60, f'{m.nx * m.ny / 1e6:.0f} M, {peak:.0f} MB')


def plain(a):
    return a if isinstance(a, np.ndarray) else a.all()


def differences(whole, tiled):
    """What two models of one pour do not have in common."""
    if not (whole.ok and tiled.ok):
        return [f'ok {whole.ok} {tiled.ok}']
    out = [] if not isinstance(tiled.labels, np.ndarray) else ['held whole']
    if whole._n != tiled._n:
        out.append(f'n {whole._n} {tiled._n}')
    pairs = [('labels', whole.labels, tiled.labels)]
    a, b = getattr(whole, '_inc', None), getattr(tiled, '_inc', None)
    if (a is None) != (b is None):
        out.append('update state')
    elif a is not None:
        pairs += [(k, getattr(a, k), getattr(b, k)) for k in ('links', 'free', 'clip', 'c', 'first')]
    if getattr(whole, '_free', None) is not None:
        pairs.append(('_free', whole._free, tiled._free))
    for k, x, y in pairs:
        x, y = plain(x), plain(y)
        if x.shape != y.shape or not np.array_equal(x, y):
            out.append(k)
    if getattr(whole, '_spokes', None) != getattr(tiled, '_spokes', None):
        out.append('spokes')
    if whole.largest_component() != tiled.largest_component() or whole.label_set() != tiled.label_set():
        out.append('largest or set')
    if whole.label_boxes() is not None and whole.label_boxes() != tiled.label_boxes():
        out.append('boxes')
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
    scipy = pfm._HAS_SCIPY
    for what, pcb in boards:
        bad, n = [], 0
        classes = {i: 0.31 for i in sorted(pcb.nets)[::3]}
        for z in pcb.zones:
            if not z.net_id or not z.polygon:
                continue
            for kind, kw in (('plain', {}), ('conservative', dict(conservative=True, thermals=True, hole_clearance=0.25)),
                             ('wider classes', dict(net_clearances=classes))):
                for has in sorted({scipy, False}):
                    pfm._HAS_SCIPY = has
                    got = []
                    for cells in (WHOLE, FEW):
                        with limit(cells):
                            forget(pcb)
                            m = pfm.ZoneFillModel(pcb, z, **kw)
                            got.append((m, *(pfm.kept_fill(pcb, z, m, widest=w) for w in ((False, True) if not kw else ()))))
                    n += 1
                    d = differences(got[0][0], got[1][0])
                    for x, y in zip(got[0][1:], got[1][1:]):
                        if (x is None) != (y is None) or x is not None and not np.array_equal(x, plain(y)):
                            d.append('what a pour below gives way to')
                    if d:
                        bad.append((z.net_name, z.layer, kind, has, d))
        pfm._HAS_SCIPY = scipy
        check(f'B. {what}: {n} models are the same whole and by tiles', n > 0 and not bad, bad[:3])


def part_c(tmp):
    pcb = crowded(tmp)
    z = next(z for z in pcb.zones if z.net_name == 'GND' and z.layer == 'F.Cu')
    sig = next(i for i, n in pcb.nets.items() if n.name == 'SIG')
    rng = random.Random(5)
    anew = [0]
    orig = pfm.ZoneFillModel._label_by_tiles

    def counted(self, *a, **kw):
        anew[0] += 1
        return orig(self, *a, **kw)
    bad, updated, relabelled = [], 0, 0
    pfm.ZoneFillModel._label_by_tiles = counted
    try:
        with limit(FEW):
            m = pfm.ZoneFillModel(pcb, z)
        laid = []
        for k in range(26):
            x, y = rng.uniform(6, 60), rng.uniform(6, 44)
            if k % 5 == 4:
                it = laid.pop(rng.randrange(len(laid)))
                (pcb.segments if isinstance(it, Segment) else pcb.vias).remove(it)
            elif k % 5 == 1:
                laid.append(Via(x=x, y=y, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=sig))
                pcb.vias.append(laid[-1])
            else:
                # (every third one runs from edge to edge: it cuts the pour in two)
                ends = (x, y, x + rng.uniform(-5, 5), y + rng.uniform(-5, 5)) if k % 5 else (x, 0.3, x, 49.7)
                laid.append(Segment(*ends, width=0.2, layer='F.Cu', net_id=sig))
                pcb.segments.append(laid[-1])
            bump_copper_epoch(pcb)
            anew[0] = 0
            with limit(FEW):
                new = m.updated(pcb, z)
            relabelled += anew[0]
            with limit(WHOLE):
                fresh = pfm.ZoneFillModel(pcb, z)
            if new is None:
                with limit(FEW):
                    new = pfm.ZoneFillModel(pcb, z)
            else:
                updated += 1
            d = differences(fresh, new)
            if d:
                bad.append((k, d))
            m = new
    finally:
        pfm.ZoneFillModel._label_by_tiles = orig
    check(f'C. {updated} updates by tiles, {relabelled} of them labelled anew: each the model a fresh build makes',
          not bad and updated > 15 and 0 < relabelled < updated, (bad[:3], updated, relabelled))


def part_d(tmp):
    pcb = crowded(tmp)
    z = next(z for z in pcb.zones if z.net_name == 'GND' and z.layer == 'F.Cu')
    islands = [rect(0.7, 0.7, 40, 40), [(45, 1), (68, 1), (68, 48), (42, 48), (42, 44), (60, 44), (60, 5), (45, 5)],
               rect(41, 41, 41.6, 41.6)]
    with limit(WHOLE):
        a = pfm.IslandFillModel(pcb, z, islands)
    with limit(FEW):
        b = pfm.IslandFillModel(pcb, z, islands)
        forget(pcb)
        kept = pfm.kept_fill(pcb, z, b)
    check("D. KiCad's own fill is read the same by tiles", not differences(a, b) and np.array_equal(plain(kept), a.labels > 0),
          differences(a, b))


def part_e(tmp):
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
    said = {}
    for cells in (WHOLE, FEW):
        with limit(cells):
            forget(pcb)
            said_ = said[cells] = {}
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
    for k, v in said[WHOLE].items():
        check(f'E. {k}: the same whole and by tiles', v == said[FEW][k] and bool(v), str((v, said[FEW][k]))[:300])


def main():
    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stderr(io.StringIO()):
        for part in (part_a, part_b, part_c, part_d, part_e):
            part(tmp)
    print('ALL PASS' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
