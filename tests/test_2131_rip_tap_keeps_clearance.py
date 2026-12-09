#!/usr/bin/env python3
"""A rip-assisted plane tap keeps clearance to the copper it may not move (#2131).

  python3 tests/test_2131_rip_tap_keeps_clearance.py

The plane repair's pad loop shares whole-board via maps across its pads (plane_pad_tap.SharedViaMaps). A tap that
needs room rips the net in its way (repair_planes._tap_pad_with_ripup): the net's stamps come off the maps, its copper
leaves the board, and the tap searches the map. The maps are reference counted, so a rip may take off only stamps the
maps hold. They took off the stamps of the copper the ripped net had on the board AT THE RIP, and trusted a count of
the board's tracks and vias for anything else -- which every notice re-took. So:

1. A net ripped a SECOND time, after its reconnect had laid its new copper without a notice to the maps (as the tap's
   transaction did until its kept path came to drop the maps) and the tap's own notice had re-taken the counts: the
   cells of the new copper came off a map that never held them. Where the ripped net ran beside a locked track of
   another net, the locked track's cells went to zero, and the tap the rip made room for put its via in the supply
   pad, on the locked track -- the issue's via, its centre 0.12 mm from a locked 0.12 mm track. Now the maps take in
   what the board gained or lost since they were last told, and a rip takes off the stamps of the very copper they
   stamped: the map is a fresh build of the board after the rip, and the tap keeps clearance.
2. A ripped net's GRAPHIC copper stays on the board (the rip never takes copper art, #337), but its stamps came off
   with the net's tracks: a via site opened on it. Now it keeps them, and the tap keeps clearance to it.
3. #517 arm 2's hard mode keeps a ripped net's stamps while it is off the board, as it did, and the net's copper put
   back adds none: the map is a fresh build of the board once it is back.

The board is drawn here; the taps, the rips and the maps are the engine's own (repair_planes._tap_pad_with_ripup,
plane_pad_tap.tap_pad_with_escalation, SharedViaMaps).
"""
import contextlib
import io
import math
import os
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'py_tools'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))

from run_utils import evidence  # noqa: E402

BAD = []
N = [0]
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
FULL = [(0.5, 0.5), (19.5, 0.5), (19.5, 19.5), (0.5, 19.5)]
CLEARANCE = 0.15
VIA, DRILL = 0.5, 0.3


class Broken(Exception):
    """the check could not set up the state it is about: a BROKEN TEST, not a verdict"""


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def write_board(path, pads, tracks, graphics=()):
    """`pads` [(ref, x, y, net)] (0.35 mm round F.Cu pads, a BGA's balls), `tracks` [(x1, y1, x2, y2, net, layer,
    width, locked)], `graphics` [(x1, y1, x2, y2, net, layer, width)] (net-tied copper art); the net G poured on
    In1.Cu over the board"""
    U = lambda: str(uuid.uuid4())  # noqa: E731
    names = {p[3] for p in pads} | {t[4] for t in tracks} | {g[4] for g in graphics} | {'G'}
    nid = {n: i + 1 for i, n in enumerate(sorted(names))}
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user)'
         ' (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user) (35 "F.Fab" user))',
         '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    L += [f'\t(net {i} "{n}")' for n, i in nid.items()]
    for ref, x, y, net in pads:
        L += [f'\t(footprint "synth:Ball" (layer "F.Cu") (uuid "{U()}") (at {x} {y})',
              f'\t\t(property "Reference" "{ref}" (at 0 -1.2 0) (layer "F.SilkS") (uuid "{U()}") '
              '(effects (font (size 0.5 0.5) (thickness 0.08))))',
              f'\t\t(pad "1" smd circle (at 0 0) (size 0.35 0.35) (layers "F.Cu" "F.Mask") '
              f'(net {nid[net]} "{net}") (uuid "{U()}"))', '\t)']
    for x1, y1, x2, y2, net, layer, w, locked in tracks:
        lk = ' (locked yes)' if locked else ''
        L.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width {w}) (layer "{layer}"){lk} '
                 f'(net {nid[net]}) (uuid "{U()}"))')
    for x1, y1, x2, y2, net, layer, w in graphics:
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width {w}) (type solid)) '
                 f'(layer "{layer}") (net {nid[net]}) (uuid "{U()}"))')
    L += [f'\t(zone (net {nid["G"]}) (net_name "G") (layer "In1.Cu") (uuid "{U()}") (hatch edge 0.5)',
          '\t\t(connect_pads yes (clearance 0.15))', '\t\t(min_thickness 0.2) (filled_areas_thickness no)',
          '\t\t(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))',
          '\t\t(polygon (pts ' + ' '.join(f'(xy {x} {y})' for x, y in FULL) + '))', '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 20)), ((20, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "{U()}"))')
    L.append(')')
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')
    return evidence(path, 'the drawn board')


def load(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(path)
    return pcb, {n.name: i for i, n in pcb.nets.items()}


def config():
    from routing_config import GridRouteConfig
    return GridRouteConfig(layers=list(LAYERS), grid_step=0.1, track_width=0.15, clearance=CLEARANCE,
                           via_size=VIA, via_drill=DRILL, hole_to_hole_clearance=0.2)


def shared_maps(pcb, plane, cfg):
    """the pad loop's shared via maps, with the whole-board map for `cfg` built (a key's map is built on its third
    request, as the pad loop's earlier taps request it)"""
    from plane_pad_tap import SharedViaMaps
    sm = SharedViaMaps(pcb, plane)
    for _ in range(3):
        m = sm.get(cfg, -1.0)
    if m is None:
        raise Broken('the shared via map was never built, so the tap would read a fresh window map')
    return sm


def drift(sm, pcb, plane, cfg):
    """cells the shared map leaves open that a fresh build of the board blocks, and the reverse"""
    from plane_obstacle_builder import build_via_obstacle_map
    m = sm.get(cfg, -1.0)
    fresh = build_via_obstacle_map(pcb, cfg, plane, verbose=False, same_net_pad_clearance=-1.0)
    opened = blocked = 0
    for gx in range(10, 191):
        for gy in range(10, 191):
            a, b = m.is_via_blocked(gx, gy), fresh.is_via_blocked(gx, gy)
            opened += (b and not a)
            blocked += (a and not b)
    return opened, blocked


def seg_gap(via, s):
    """edge-to-edge distance from the tap's via to a track"""
    px, py, ax, ay, bx, by = via['x'], via['y'], s.start_x, s.start_y, s.end_x, s.end_y
    dx, dy = bx - ax, by - ay
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - t * dx, py - ay - t * dy) - via['size'] / 2 - s.width / 2


def pad_gap(via, p):
    return math.hypot(via['x'] - p.global_x, via['y'] - p.global_y) - via['size'] / 2 - max(p.size_x, p.size_y) / 2


def tap_by_rip(pad, pcb, ids, sm, cfg, protected, ghosts=None, probe=None):
    """the rip-assisted tap of `pad`, as the pad loop's `_rip_tap` asks for it: the pad's own tap failed for want of
    a via site, and the net in its way is ripped. `probe(pcb)` runs when the rip is done, on the board and maps the
    tap is about to read. -> (TapResult or None, the nets left ripped, what the probe saw)"""
    import repair_planes as rdp
    from plane_pad_tap import TapResult
    ripped, seen = [], {}
    real = rdp.tap_pad_with_escalation

    def spy(*a, **k):
        if 'probe' not in seen:
            seen['probe'] = probe() if probe is not None else None
            seen['rip'] = [n for n in (ids['R'],) if not any(
                s.net_id == n and not s.graphic for s in pcb.segments)]
        return real(*a, **k)
    rdp.tap_pad_with_escalation = spy
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            rr = rdp._tap_pad_with_ripup(
                pad, 'F.Cu', ids['G'], pcb, cfg, cfg, 2.0, VIA, DRILL, 1, set(protected),
                TapResult(success=False, via_blocked=True), ripped, False, shared_via_maps=sm,
                corridor_ghosts=ghosts)
    finally:
        rdp.tap_pad_with_escalation = real
    if seen.get('rip') != [ids['R']]:
        raise Broken(f"the tap did not rip R's tracks before it searched ({seen.get('rip')})")
    return rr, ripped, seen.get('probe')


def ball(pcb, ref):
    return pcb.footprints[ref].pads[0]


def second_rip(tmp):
    """1. A supply ball X whose centre sits over a locked track of L (In2.Cu), with R's track beside it on F.Cu and a
    ball of P beside R. R was ripped for an earlier tap and routed again along its corridor -- new copper, laid
    without a notice to the maps -- and that tap was laid and noticed. X's tap now rips R again."""
    from kicad_parser import Segment, Via
    import repair_planes as rdp
    path = write_board(os.path.join(tmp, 'second_rip.kicad_pcb'),
                       [('X', 10.0, 10.0, 'G'), ('P1', 10.8, 10.0, 'P'), ('R1', 6.0, 10.5, 'R'),
                        ('R2', 14.0, 10.5, 'R')],
                       [(6.0, 10.5, 14.0, 10.5, 'R', 'F.Cu', 0.15, False),
                        (6.0, 10.12, 14.0, 10.12, 'L', 'In2.Cu', 0.12, True)])
    pcb, ids = load(path)
    cfg = config()
    sm = shared_maps(pcb, ids['G'], cfg)
    # the earlier tap's rip of R, as _tap_pad_with_ripup does it
    sm.note_net_ripped(ids['R'])
    rdp._rip_net_from_pcb(pcb, ids['R'])
    sm.resync()
    # its tap is found and stands while R is routed again (the transaction) ...
    tap = Via(x=10.0, y=12.0, size=VIA, drill=DRILL, layers=['F.Cu', 'B.Cu'], net_id=ids['G'])
    pcb.vias.append(tap)
    pcb.segments.append(Segment(start_x=6.0, start_y=10.5, end_x=14.0, end_y=10.5, width=0.15, layer='F.Cu',
                                net_id=ids['R']))
    # ... and is laid and noticed, as the pad loop lays a kept tap
    sm.note_pass_copper([tap], [])
    if not any(s.net_id == ids['R'] for s in pcb.segments):
        raise Broken('R has no copper on the board for the second rip to take')
    rr, _ripped, at_tap = tap_by_rip(ball(pcb, 'X'), pcb, ids, sm, cfg, {ids['G'], ids['L'], ids['P']},
                                     probe=lambda: drift(sm, pcb, ids['G'], cfg))
    check('1. the via map the tap reads after the second rip is a fresh build of the board',
          at_tap == (0, 0), '%d cell(s) open that a fresh build blocks, %d blocked that it leaves open' % at_tap)
    if rr is None or not rr.success or rr.via is None:
        raise Broken(f'the tap the second rip made room for placed no via ({rr})')
    locked = [s for s in pcb.segments if s.net_id == ids['L']]
    gap_l = min(seg_gap(rr.via, s) for s in locked)
    gap_p = pad_gap(rr.via, ball(pcb, 'P1'))
    check('1. after a second rip of a net, the tap keeps clearance to the locked track beside it',
          gap_l >= CLEARANCE - 1e-6,
          f"via at ({rr.via['x']:.2f}, {rr.via['y']:.2f}): {gap_l:.3f} mm to the locked track (rule {CLEARANCE})")
    check("1. ...and to the other net's ball", gap_p >= CLEARANCE - 1e-6, f'{gap_p:.3f} mm')


def graphic_kept(tmp):
    """2. A supply ball X with R's track beside it on F.Cu and R's net-tied copper art under it on B.Cu. X's tap rips
    R: the track goes, the art stays."""
    path = write_board(os.path.join(tmp, 'graphic.kicad_pcb'),
                       [('X', 10.0, 10.0, 'G'), ('R1', 6.0, 10.5, 'R'), ('R2', 14.0, 10.5, 'R')],
                       [(6.0, 10.5, 14.0, 10.5, 'R', 'F.Cu', 0.15, False)],
                       graphics=[(8.0, 10.0, 12.0, 10.0, 'R', 'B.Cu', 0.2)])
    pcb, ids = load(path)
    art = [s for s in pcb.segments if getattr(s, 'graphic', False) and s.net_id == ids['R']]
    if not art:
        raise Broken("the board's net-tied copper art did not parse as graphic copper of R")
    cfg = config()
    sm = shared_maps(pcb, ids['G'], cfg)
    rr, _ripped, at_tap = tap_by_rip(ball(pcb, 'X'), pcb, ids, sm, cfg, {ids['G']},
                                     probe=lambda: drift(sm, pcb, ids['G'], cfg))
    check("2. the via map the tap reads after the rip is a fresh build of the board (the art still on it)",
          at_tap == (0, 0), '%d cell(s) open that a fresh build blocks, %d blocked that it leaves open' % at_tap)
    if rr is None or not rr.success or rr.via is None:
        raise Broken(f'the tap the rip made room for placed no via ({rr})')
    gap = min(seg_gap(rr.via, s) for s in art)
    check("2. the tap keeps clearance to the ripped net's copper art, which the rip leaves",
          gap >= CLEARANCE - 1e-6,
          f"via at ({rr.via['x']:.2f}, {rr.via['y']:.2f}): {gap:.3f} mm to the art (rule {CLEARANCE})")


def hard_mode(tmp):
    """3. #517 arm 2 hard mode: the ripped net's stamps stay while it is off the board; put back, it adds none."""
    from plane_corridor_ghosts import CorridorGhosts
    from routing_config import GridCoord
    path = write_board(os.path.join(tmp, 'hard.kicad_pcb'),
                       [('X', 10.0, 10.0, 'G'), ('R1', 6.0, 10.5, 'R'), ('R2', 14.0, 10.5, 'R')],
                       [(6.0, 10.5, 14.0, 10.5, 'R', 'F.Cu', 0.15, False)])
    pcb, ids = load(path)
    cfg = config()
    sm = shared_maps(pcb, ids['G'], cfg)
    gx, gy = GridCoord(cfg.grid_step).to_grid(12.0, 10.5)
    _rr, _ripped, kept = tap_by_rip(ball(pcb, 'X'), pcb, ids, sm, cfg, {ids['G']}, ghosts=CorridorGhosts('hard'),
                                    probe=lambda: bool(sm.get(cfg, -1.0).is_via_blocked(gx, gy)))
    check("3. hard mode: the ripped net's corridor stays blocked in the via map the tap reads", kept is True,
          'a cell on its track')
    if not any(s.net_id == ids['R'] for s in pcb.segments):
        raise Broken('the rip put none of R back, so nothing came back to be stamped a second time')
    opened, blocked = drift(sm, pcb, ids['G'], cfg)
    check('3. ...and put back, it adds no stamp a second time: the map is a fresh build',
          opened == 0 and blocked == 0,
          f'{opened} cell(s) open that a fresh build blocks, {blocked} blocked that it leaves open')


def main():
    tmp = tempfile.mkdtemp(prefix='rip_tap_clearance_')
    for fn in (second_rip, graphic_kept, hard_mode):
        try:
            fn(tmp)
        except Broken as e:
            print(f'\nBROKEN TEST ({fn.__name__}): {e}')
            return 2
    print(f'\n{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
