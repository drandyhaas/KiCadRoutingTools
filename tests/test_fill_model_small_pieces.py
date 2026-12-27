#!/usr/bin/env python3
"""The fill model at the minimum width the pour itself has: what KiCad's fill
reaches, and what of it is too small to be poured at all (issue 2272).

On a board whose ground pour had a minimum width of 2 mm the route step called
every net whole, and KiCad listed eight ground vias joined to nothing. Our own
pours are 0.1 mm wide at the least, where each of the faults is a few hundredths
of a millimetre; they grew with the width:

* KiCad pours nothing of a piece whose deflated fill is under one minimum width
  across along x and along y both ("at least 2X min-thickness on one axis"): a
  pocket of 1.96 minimum widths stays empty, one of 2.04 is poured;
* a piece's fill was carried half a minimum width past the grown core, which is
  KiCad's fill already: 1 mm too far at 2 mm;
* a via was looked for in a square of cells, whose corner lies 0.28 mm past the
  rim of a 0.8 mm via, over bare board;
* a pad was looked for within 0.2 mm of its centre only, though KiCad joins it
  wherever its copper meets the pour, and a long pad may meet it at its end.

What is pinned here:

  A. pockets walled in by another net's track, a via of the pour's net in each,
     from 1.7 to 2.8 minimum widths across, at 0.2, 0.25, 0.5 and 2 mm: fill in
     those KiCad pours and in no other. KiCad's answers are its own (10.0.6,
     refilled); with its Python at hand it is asked again
  B. the via of an empty pocket hangs on nothing, and the sweep that clears a
     finished board of such copper takes it. It takes the one alone in a pocket
     that is poured too: a piece no pad stands on joins nothing
  C. the fill at the tip of a wedge between two tracks ends where KiCad's does,
     within the raster, at 0.25, 1 and 2 mm
  D. a via 0.1 mm off a side of the fill that runs at 45 degrees is not on it;
     one whose rim is on the fill is
  E. a long pad the pour meets at its end alone is on it; the same pad out of
     the pour's reach is not
  F. a model made for a REMOVAL (conservative) holds no small piece either
  G. a model brought up to later copper equals a fresh one, array for array,
     while pockets shrink under the size and grow over it again, at 0.25, 0.5
     and 2 mm, with and without a pour of another net on top
  H. A, D and G on the scipy-free labeller, the one KiCad's Python has

    python3 tests/test_fill_model_small_pieces.py
"""
import json
import os
import random
import sys
import tempfile

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

import plane_fill_model as pfm                          # noqa: E402
from check_connected import check_net_connectivity      # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb   # noqa: E402
from pcb_modification import (                          # noqa: E402
    bump_copper_epoch, remove_orphan_islands)
from synth import RoutingBoard                          # noqa: E402
from test_fill_model_update_exact import differences    # noqa: E402

FAILS = []
CLR = 0.2


def check(name, cond, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + name
          + ('' if cond or not detail else '  -- ' + detail))
    if not cond:
        FAILS.append(name)


def board(b, pours, path, keep_islands=False):
    """`b` with its pours [(net, layer, min width, priority, corners)], on disk
    with a project beside it, parsed. `keep_islands`: KiCad is to leave the
    pieces no pad stands on."""
    for net, layer, mth, prio, pts in pours:
        b.items.append(
            '  (zone (net %d) (net_name "%s") (layer "%s") (uuid "%s") '
            '(hatch edge 0.5) %s (connect_pads yes (clearance %g)) '
            '(min_thickness %g) (fill yes (thermal_gap 0.2) '
            '(thermal_bridge_width 0.5)%s) (polygon (pts %s)))'
            % (b.net(net), net, layer, b._uid(),
               '(priority %d)' % prio if prio else '', CLR, mth,
               ' (island_removal_mode 1)' if keep_islands else '',
               ' '.join('(xy %.4f %.4f)' % p for p in pts)))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w',
              encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {
            'min_clearance': 0.1, 'min_hole_clearance': 0.2}}},
            'net_settings': {'classes': [{
                'name': 'Default', 'clearance': CLR, 'track_width': 0.2,
                'via_diameter': 0.5, 'via_drill': 0.3}]}}, f)
    return parse_kicad_pcb(path)


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


#: Pocket sizes in minimum widths, and whether KiCad 10.0.6 pours them.
SIZES = [(1.7, False), (1.92, False), (2.45, True), (2.8, True)]


def pockets(mth, tmp, keep_islands=False):
    """(board, zone, [(x, y, size, poured)]): a row of pockets in a ground
    pour, each inside a ring of another net's track and with a ground via in
    its middle; a ground pad out on the pour."""
    pitch = max(3.0, 2.8 * mth + 2.5)
    w, h = 6 + pitch * (len(SIZES) + 1), pitch + 4
    b = RoutingBoard(w=w, h=h)
    b.pad('J1', 2.5, 2.5, 'GND', tht=True, sx=1.6, sy=1.6)
    at = []
    for k, (m, poured) in enumerate(SIZES):
        x, y = round(4 + pitch * (k + 1), 3), round(h / 2, 3)
        half = m * mth / 2 + CLR + 0.1      # (to the middle of the track)
        b.ring([(x - half, y - half), (x + half, y - half),
                (x + half, y + half), (x - half, y + half)], 'WALL', w=0.2)
        b.via(x, y, 'GND', size=0.3, drill=0.15)
        at.append((x, y, m, poured))
    pcb = board(b, [('GND', 'F.Cu', mth, 0, rect(0.5, 0.5, w - 0.5, h - 0.5))],
                os.path.join(tmp, 'pockets_%g.kicad_pcb' % mth), keep_islands)
    return pcb, next(z for z in pcb.zones if z.net_id), at


def fresh(pcb):
    """`pcb` with no fill model kept anywhere."""
    pcb.__dict__.pop(pfm._CACHE_ATTR, None)
    pcb.__dict__.pop('_fill_copper', None)
    pfm._LEFT_BEHIND.clear()
    pfm._MODELS_BY_ZONE_ID.clear()
    return pcb


def part_a_b_f(tmp, tag=''):
    from kicad_exact_fill import find_kicad_python, point_in_poly, \
        refill_islands_ex
    for mth in (0.2, 0.25, 0.5, 2.0):
        pcb, zone, at = pockets(mth, tmp)
        m = pfm.get_zone_model(fresh(pcb), zone)
        got = [bool(m.query_component(x, y, 0.3)) for x, y, _m, _p in at]
        check(f'A. {tag}{mth} mm: fill in the pockets KiCad pours',
              got == [p for *_q, p in at],
              str([(q[2], g) for q, g in zip(at, got)]))
        cons = pfm.ZoneFillModel(pcb, zone, conservative=True)
        in_cons = [bool(cons.query_component(x, y)) for x, y, _m, _p in at]
        check(f'F. {tag}{mth} mm: a conservative model pours no small one',
              not any(c for c, q in zip(in_cons, at) if not q[3])
              and bool(cons.query_component(2.5, 2.5)), str(in_cons))
        if tag:
            continue
        if find_kicad_python():
            pockets(mth, tmp, keep_islands=True)
            isl, st = refill_islands_ex(os.path.join(
                tmp, 'pockets_%g.kicad_pcb' % mth))
            if isl is not None:
                kicad = [any(point_in_poly(x + 0.02, y + 0.03, q)
                             for q in isl.get(('GND', 'F.Cu'), []))
                         for x, y, _m, _p in at]
                check(f'A. {mth} mm: and KiCad here pours the same ones',
                      kicad == [p for *_q, p in at], str((st.reason, kicad)))
        gnd = zone.net_id
        r = check_net_connectivity(
            gnd, [], [v for v in pcb.vias if v.net_id == gnd],
            pcb.pads_by_net[gnd], [zone], return_graph=True, pcb_data=pcb)
        check(f'B. {mth} mm: the net is whole by its pads', r['connected'])
        n, _s, _o, vias, nv = remove_orphan_islands([], pcb, {gnd})
        check(f'B. {mth} mm: the sweep takes the vias that join nothing',
              nv == len(at) and not [v for v in pcb.vias if v.net_id == gnd],
              f'{nv} of {len(at)}')


#: Where KiCad 10.0.6's fill ends at the tip of the wedge below, by minimum
#: width: the smallest x of its filled polygon.
WEDGE = {0.25: 4.985, 1.0: 5.591, 2.0: 6.397}


def wedge(mth, tmp):
    """(board, zone): a ground pour that narrows between two tracks 45 degrees
    apart, which meet at (4, 10); its pad stands at the open end."""
    b = RoutingBoard(w=30, h=20)
    b.pad('J1', 26, 10, 'GND', tht=True, sx=1.6, sy=1.6)
    b.seg(4, 10, 20, 10 - 6.6274, 'WALL', w=0.2)
    b.seg(4, 10, 20, 10 + 6.6274, 'WALL', w=0.2)
    b.seg(20, 3.3726, 20, 0.2, 'WALL', w=0.2)
    b.seg(20, 16.6274, 20, 19.8, 'WALL', w=0.2)
    pcb = board(b, [('GND', 'F.Cu', mth, 0, rect(0.5, 0.5, 29.5, 19.5))],
                os.path.join(tmp, 'wedge_%g.kicad_pcb' % mth))
    return pcb, next(z for z in pcb.zones if z.net_id)


def part_c(tmp):
    for mth, kicad in WEDGE.items():
        pcb, zone = wedge(mth, tmp)
        m = pfm.get_zone_model(fresh(pcb), zone)
        ii, jj = np.nonzero(m.labels == m.query_component(26, 10, 1.6))
        y = m.y0 + (jj + 0.5) * m.cell
        x = m.x0 + float(ii[np.abs(y - 10) < 3].min()) * m.cell
        check(f'C. {mth} mm: the fill ends in the wedge where KiCad ends it',
              abs(x - kicad) <= 1.5 * m.cell, f'{x:.3f}, KiCad {kicad}')


def part_d(tmp, tag=''):
    """A pour whose sides run at 45 degrees (x + y = 14 is one), and a via out
    past that side: the fill lies toward the corner of the window of cells the
    via is looked up in."""
    b = RoutingBoard(w=24, h=24)
    b.pad('J1', 12, 12, 'GND', tht=True, sx=1.6, sy=1.6)
    pcb = board(b, [('GND', 'F.Cu', 0.25, 0,
                     [(12, 2), (22, 12), (12, 22), (2, 12)])],
                os.path.join(tmp, 'slant.kicad_pcb'))
    m = pfm.get_zone_model(fresh(pcb), next(z for z in pcb.zones if z.net_id))
    main = m.query_component(12, 12, 1.6)
    for size, gap, on in ((0.8, 0.1, 0), (0.8, 0.25, 0), (0.8, -0.05, main),
                          (0.3, 0.1, 0), (0.3, -0.05, main)):
        at = 7 - (size / 2 + gap) * 0.5 ** 0.5
        got = m.query_component(at, at, size)
        check(f'D. {tag}a {size} mm via {gap:+.2f} mm off the fill is '
              + ('on it' if on else 'not on it'), got == on, str(got))


def part_e(tmp):
    """A pin 0.3 x 1.55 mm between the arms of another net's track, too near for
    the pour; the pour comes up to the arms' ends at y = 10.5."""
    for y, on in ((10.0, True), (9.2, False)):
        b = RoutingBoard(w=20, h=20)
        b.pad('J1', 16, 16, 'GND', tht=True, sx=1.6, sy=1.6)
        b.pad('P1', 10, y, 'GND', sx=0.3, sy=1.55)
        b.seg(9.55, 8.0, 9.55, 10.5, 'WALL', w=0.2)
        b.seg(10.45, 8.0, 10.45, 10.5, 'WALL', w=0.2)
        b.seg(9.55, 8.0, 10.45, 8.0, 'WALL', w=0.2)
        name = os.path.join(tmp, 'pin_%d.kicad_pcb' % on)
        pcb = board(b, [('GND', 'F.Cu', 0.5, 0, rect(0.5, 0.5, 19.5, 19.5))],
                    name)
        zone = next(z for z in pcb.zones if z.net_id)
        m = pfm.get_zone_model(fresh(pcb), zone)
        pin = next(p for p in pcb.pads_by_net[zone.net_id]
                   if p.component_ref == 'P1')
        main = m.query_component(16, 16, 1.6)
        r = check_net_connectivity(zone.net_id, [], [],
                                   pcb.pads_by_net[zone.net_id], [zone],
                                   pcb_data=pcb)
        check('E. a pin the pour meets at its end is '
              + ('on it' if on else 'not on it once it is drawn back'),
              m.query_component(10, y) == 0
              and m.query_pad(pin) == (main if on else 0)
              and r['connected'] == on, f"{m.query_pad(pin)} {r['connected']}")


def part_g(mth, above, tmp, steps, tag=''):
    """Random tracks and vias of another net, dense enough to cut small pieces
    off the pour, laid, ripped and moved: the updated model beside a fresh one."""
    b = RoutingBoard(w=70, h=46)
    b.pad('J1', 3, 3, 'GND', tht=True, sx=1.6, sy=1.6)
    pours = [('GND', 'F.Cu', mth, 0, rect(0.5, 0.5, 69.5, 45.5))]
    if above:
        b.pad('J2', 60, 38, 'VCC', tht=True, sx=1.6, sy=1.6)
        pours.append(('VCC', 'F.Cu', 0.25, 1, rect(48, 28, 66, 43)))
    b.net('WALL')
    pcb = board(b, pours, os.path.join(tmp, 'g.kicad_pcb'))
    wall = next(i for i, n in pcb.nets.items() if n.name == 'WALL')
    zone = next(z for z in pcb.zones if pcb.nets[z.net_id].name == 'GND')
    rng = random.Random(int(mth * 100) + above)
    span = 2.0 * mth + 2 * CLR + 0.2

    def ring():
        """a square of track round a pocket near the size that decides"""
        x, y = rng.uniform(6, 64), rng.uniform(6, 40)
        h = (span + rng.uniform(-0.3, 0.6) * mth) / 2
        c = [(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h)]
        return [Segment(start_x=round(p[0], 3), start_y=round(p[1], 3),
                        end_x=round(q[0], 3), end_y=round(q[1], 3), width=0.2,
                        layer='F.Cu', net_id=wall)
                for p, q in zip(c, c[1:] + c[:1])]

    def via():
        return Via(x=round(rng.uniform(4, 66), 3), y=round(rng.uniform(4, 42), 3),
                   size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=wall)
    rings = [ring() for _ in range(14)]
    vias = [via() for _ in range(40)]
    pcb.segments.extend(s for r in rings for s in r)
    pcb.vias.extend(vias)
    bump_copper_epoch(pcb)
    seen = []
    orig = pfm._small_pieces

    def spy(*a, **kw):
        got = orig(*a, **kw)
        seen.append(int(got.sum()))
        return got
    pfm._small_pieces = spy
    try:
        model = pfm.ZoneFillModel(fresh(pcb), zone)
        first, bad, rebuilt, changed = seen[-1], [], 0, set()
        for k in range(steps):
            what = rng.choice(('ring', 'one side', 'side back', 'via', 'rip',
                               'move'))
            if what == 'ring':
                rings.append(ring())
                pcb.segments.extend(rings[-1])
            elif what == 'one side' and any(len(r) == 4 for r in rings):
                r = rng.choice([r for r in rings if len(r) == 4])
                pcb.segments.remove(r.pop())
            elif what == 'side back' and any(len(r) == 3 for r in rings):
                r = rng.choice([r for r in rings if len(r) == 3])
                p, q = r[2], r[0]
                r.append(Segment(start_x=p.end_x, start_y=p.end_y,
                                 end_x=q.start_x, end_y=q.start_y, width=0.2,
                                 layer='F.Cu', net_id=wall))
                pcb.segments.append(r[3])
            elif what == 'via':
                vias.append(via())
                pcb.vias.append(vias[-1])
            elif what == 'rip' and len(rings) > 4:
                for s in rings.pop(rng.randrange(len(rings))):
                    pcb.segments.remove(s)
            elif what == 'move':
                r = rng.choice(rings)
                d = round(rng.uniform(-0.2, 0.2) * mth, 3)
                for s in r[:1]:
                    s.start_y += d
                    s.end_y += d
            bump_copper_epoch(pcb)
            new = model.updated(pcb, zone)
            new_fresh = pfm.ZoneFillModel(pcb, zone)
            changed.add(seen[-1])
            if new is None:
                rebuilt += 1
                model = new_fresh
                continue
            d = differences(new, new_fresh)
            if d:
                bad.append(f'step {k} ({what}): ' + '; '.join(d))
            model = new
    finally:
        pfm._small_pieces = orig
    what = f"G. {tag}{mth} mm{' under another pour' if above else ''}"
    check(f'{what}: {steps} steps, each as a fresh build has it', not bad,
          ' | '.join(bad[:3]))
    check(f'{what}: small pieces came and went, and few steps built anew',
          first > 0 and len(changed) > 1 and rebuilt <= steps // 4,
          f'{first} at first, {sorted(changed)}, {rebuilt} rebuilt')


def main():
    with tempfile.TemporaryDirectory(prefix='small_pieces_') as tmp:
        part_a_b_f(tmp)
        part_c(tmp)
        part_d(tmp)
        part_e(tmp)
        for mth in (0.25, 0.5, 2.0):
            for above in (0, 1):
                part_g(mth, above, tmp, 24)
        had = pfm._HAS_SCIPY
        pfm._HAS_SCIPY = False
        try:
            tag = 'without scipy, '
            part_a_b_f(tmp, tag)
            part_d(tmp, tag)
            part_g(0.5, 1, tmp, 10, tag)
        finally:
            pfm._HAS_SCIPY = had
    print(f'{len(FAILS)} failed' if FAILS else 'all passed')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
