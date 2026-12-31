#!/usr/bin/env python3
"""A row part with a STACKED TWIN -- another part on the other outer side, its pads over this part's in projection --
laid by the QFN lattice (awx/qfn_lattice.py; awx/lattice_array.py stacked_twins, lane_dest_pads, twin_area).

  python3 tests/test_qfn_lattice_stacked_twin.py

Two generated boards:
  ALTERNATE: a 0.5 mm 32-pin quad part on the front and the same part on the back at the same place, turned a face
    round, every net on both (pin n of each), each signal net also going to a test point round the board; and away
    from them a small quad part with a two-pad cap under it on the back. Two layers.
  NEIGHBOURS: two 0.8 mm two-row connectors at one place, one on each side, their pins interleaved half a pitch, their
    nets their own (ground aside, poured on an inner layer), each with two diff pairs -- one whose pins stand the other
    way round from its destination -- and its other nets bound for test points past the far face. Four layers.

1. DETECTION: each of the two pairs of stacked parts is the other's twin; the cap under the small part is no twin.
2. DESTINATIONS (R1): no lane of a part -- nor its rail's way -- is headed for its twin's pad.
3. THE SHARED AREA (R2): each of the four parts laid, its twin laid before it and after it: no via of the part within
   its via's half and the clearance of the twin's pads or of its pins' starts (each one's way out of its row to its
   face's fan depth; a supply pin's inward too), and no track of it off its pads' layer within the track's half and
   the clearance; no via in a pad of the twin, of any net.
4. COVERAGE: in both orders, every lane of both parts out.
5. PAIRS (R3): each pair of the connectors leaves on its pads' layer, side by side (lattice_qfn's pair_state: one
   layer, no lane between, near), no via, the swap or change of layer its destination asks reported as left to the
   route -- the pair whose pins stand the other way round among them.
Every case fails on the code before the twin rules (the destinations the twin's pins, vias in its room, a pair crossed
with vias at its pins, lanes left with no way).
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


# ---------------------------------------------------------------- the boards
class Board:
    def __init__(self, layers):
        self.layers, self.nets, self.items, self.n = layers, [''], [], 0

    def uid(self):
        self.n += 1
        return '00000000-0000-4000-8000-%012d' % self.n

    def net(self, name):
        if name not in self.nets:
            self.nets.append(name)
        return self.nets.index(name)

    def fp(self, ref, side, x, y, pads):
        """pads: (number, dx, dy, sx, sy, net) surface pads on `side` (the first or the last copper layer)"""
        cu = self.layers[0][0] if side == 'front' else self.layers[-1][0]
        mask = cu.split('.')[0] + '.Mask'
        out = [f'  (footprint "t:{ref}" (layer "{cu}") (uuid "{self.uid()}") (at {x:.4f} {y:.4f})',
               f'    (property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS") (uuid "{self.uid()}")'
               f' (effects (font (size 0.5 0.5) (thickness 0.1))))']
        for num, dx, dy, sx, sy, net in pads:
            nn = f'(net {self.net(net)} "{net}") ' if net else ''
            out.append(f'    (pad "{num}" smd rect (at {dx:.4f} {dy:.4f}) (size {sx:.4f} {sy:.4f}) (layers "{cu}" "{mask}") '
                       f'{nn}(uuid "{self.uid()}"))')
        out.append('  )')
        self.items.append('\n'.join(out))

    def zone(self, net, layer, w, h):
        self.items.append(f'  (zone (net {self.net(net)}) (net_name "{net}") (layer "{layer}") (uuid "{self.uid()}") (hatch edge 0.5)\n'
                          '    (connect_pads (clearance 0.2)) (min_thickness 0.2) (filled_areas_thickness no)\n'
                          '    (fill (thermal_gap 0.3) (thermal_bridge_width 0.3))\n'
                          f'    (polygon (pts (xy 0.5 0.5) (xy {w - 0.5} 0.5) (xy {w - 0.5} {h - 0.5}) (xy 0.5 {h - 0.5}))))')

    def write(self, path, w, h, sizes):
        lay = ' '.join(f'({i} "{nm}" signal)' for nm, i in self.layers)
        text = ['(kicad_pcb (version 20241229) (generator "test") (generator_version "9.0")\n'
                '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
                f'  (layers {lay} (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))\n'
                '  (setup (pad_to_mask_clearance 0))']
        text += [f'  (net {i} "{n}")' for i, n in enumerate(self.nets)]
        text += self.items
        text.append(f'  (gr_rect (start 0 0) (end {w} {h}) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) '
                    f'(uuid "{self.uid()}"))')
        with open(path, 'w') as fh:
            fh.write('\n'.join(text) + '\n)\n')
        clr, trk, via, drill = sizes
        pro = {"board": {"design_settings": {"rules": {"min_clearance": clr, "min_copper_edge_clearance": 0.3,
                                                       "min_hole_to_hole": 0.25, "min_through_hole_diameter": drill,
                                                       "min_track_width": trk, "min_via_diameter": via}}},
               "net_settings": {"classes": [{"name": "Default", "clearance": clr, "track_width": trk, "via_diameter": via,
                                             "via_drill": drill, "diff_pair_width": trk, "diff_pair_gap": 0.25}],
                                "netclass_patterns": [], "meta": {"version": 3}},
               "meta": {"filename": os.path.basename(path)[:-len('.kicad_pcb')] + '.kicad_pro', "version": 1}}
        with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w') as fh:
            json.dump(pro, fh, indent=1)


def quad(n, pitch, row, plen, pw):
    """a quad part's pins in KiCad's order (down the west face, along the south, up the east, back along the north):
    [(x, y, sx, sy)] off its middle"""
    offs = [(i - (n - 1) / 2) * pitch for i in range(n)]
    out = [(-row, o, plen, pw) for o in offs] + [(o, row, pw, plen) for o in offs]
    out += [(row, o, plen, pw) for o in offs[::-1]] + [(o, -row, pw, plen) for o in offs[::-1]]
    return out


ALT = (0.1, 0.15, 0.6, 0.3)          # clearance, track, via, drill
NBR = (0.127, 0.127, 0.4, 0.2)


def alternate_board(path, row=4.16):
    """the ALTERNATE board (this module's note): U1 front, U2 back turned a face round, U3 front with C1 under it"""
    b = Board([('F.Cu', 0), ('B.Cu', 2)])
    cx = cy = 30.0
    pins = quad(8, 0.5, row, 1.48, 0.3)
    gnd = {4, 12, 20, 28}
    net = {k: ('GND' if k in gnd else f'S{k}') for k in range(1, 33)}
    b.fp('U1', 'front', cx, cy, [(k, *pins[k - 1], net[k]) for k in range(1, 33)])
    b.fp('U2', 'back', cx, cy, [(k, *pins[(k - 1 + 8) % 32], net[k]) for k in range(1, 33)])
    for k in range(1, 33):
        if k in gnd:
            continue
        x, y = pins[k - 1][:2]
        tx, ty = ((11.0 if x > 0 else -11.0), 2.5 * y) if abs(x) > abs(y) else (2.5 * x, (11.0 if y > 0 else -11.0))
        b.fp(f'TP{k}', 'front', cx + tx, cy + ty, [(1, 0, 0, 0.8, 0.8, net[k])])
    b.fp('TPG', 'front', cx, cy + 16, [(1, 0, 0, 1.0, 1.0, 'GND')])
    small = quad(4, 0.5, 1.9, 0.8, 0.25)
    b.fp('U3', 'front', 8.0, 8.0, [(k, *small[k - 1], f'T{k}') for k in range(1, 17)])
    b.fp('C1', 'back', 8.0 - 1.9, 8.0, [(1, 0, -0.45, 0.6, 0.5, 'T2'), (2, 0, 0.45, 0.6, 0.5, 'T3')])
    b.write(path, 60, 60, ALT)


def neighbour_board(path):
    """the NEIGHBOURS board (this module's note): J1 front, J2 back, their pins interleaved half a pitch"""
    b = Board([('F.Cu', 0), ('In1.Cu', 4), ('In2.Cu', 6), ('B.Cu', 2)])
    cx, cy = 20.0, 30.0
    pitch = 0.8

    def conn(ref, side, west0, east0, wnets, enets):
        pads = []
        for k in range(10):
            pads.append((k + 1, -4.1, west0 + k * pitch, 2.0, 0.5, wnets[k]))
        for k in range(10):
            short = enets[k].endswith(('_P', '_N'))
            pads.append((11 + k, 4.1, east0 + k * pitch, 1.5 if short else 2.0, 0.4 if short else 0.5, enets[k]))
        b.fp(ref, side, cx, cy, pads)
    w1 = ['GND'] + [f'A{k}' for k in range(1, 9)] + ['GND']
    e1 = ['GND', 'TXA_N', 'TXA_P', 'GND', 'VA1', 'VA2', 'GND', 'RXA_P', 'RXA_N', 'GND']
    w2 = ['GND'] + [f'B{k}' for k in range(1, 9)] + ['GND']
    e2 = ['GND', 'RXB_N', 'RXB_P', 'GND', 'VB1', 'VB2', 'GND', 'TXB_P', 'TXB_N', 'GND']
    conn('J1', 'front', -3.4, -3.8, w1, e1)
    conn('J2', 'back', -3.81, -3.41, w2, e2)
    # (the west faces' nets go to test points past the east face: round the part, or beneath it)
    for k in range(1, 9):
        b.fp(f'TA{k}', 'front', cx + 16.0, cy - 9.0 + 2.0 * k, [(1, 0, 0, 0.8, 0.8, f'A{k}')])
        b.fp(f'TB{k}', 'front', cx + 19.0, cy - 9.0 + 2.0 * k, [(1, 0, 0, 0.8, 0.8, f'B{k}')])
    for k, nm in enumerate(('VA1', 'VA2', 'VB1', 'VB2')):
        b.fp(f'TV{k}', 'front', cx + 10.0 + 1.5 * k, cy - 12.0, [(1, 0, 0, 0.8, 0.8, nm)])
    # (each pair to two pads side by side on the front, its P above its N)
    for k, (p_, n_, y) in enumerate((('TXA_P', 'TXA_N', -6.0), ('RXA_P', 'RXA_N', -2.0), ('RXB_P', 'RXB_N', 2.0), ('TXB_P', 'TXB_N', 6.0))):
        b.fp(f'D{k}', 'front', cx + 25.0, cy + y, [(1, 0, -0.4, 0.6, 0.5, p_), (2, 0, 0.4, 0.6, 0.5, n_)])
    b.fp('TPG', 'front', cx + 10.0, cy + 12.0, [(1, 0, 0, 1.0, 1.0, 'GND')])
    b.zone('GND', 'In1.Cu', 60, 60)
    b.write(path, 60, 60, NBR)


# ---------------------------------------------------------------- the checks
def lay(board, out, ref, sizes):
    """awx/qfn_lattice.py on part `ref` of `board` (in this process): its JSON"""
    import qfn_lattice
    js = out[:-len('.kicad_pcb')] + '.json'
    clr, trk, via, drill = sizes
    argv = [board, out, '--component', ref, '--clearance', str(clr), '--track-width', str(trk), '--via-size', str(via),
            '--via-drill', str(drill), '--json-out', js]
    with contextlib.redirect_stdout(io.StringIO()) as buf:
        rc = qfn_lattice.main(argv)
    ok(f'qfn_lattice lays {ref} ({os.path.basename(out)})', rc == 0, buf.getvalue()[-400:])
    run_utils.evidence(out, f'{ref}\'s board')
    with open(js) as fh:
        return json.load(fh)['parts'][ref]


def shared_area(pcb, twin, sizes):
    """the twin's room as the rule states it, read here on its own: its pads, and each pin's start -- out of its row,
    away from the twin's middle, its pad's width across, to its face's fan depth -- and a supply pin's (a net on more
    than one of its pins, or poured) inward as far too"""
    import shapely
    import lattice_array as RE
    clr, trk, via, drill = sizes
    rules = dict(clearance=clr, track=trk, fan_track=trk, via_size=via, via_drill=drill, hole_to_hole=0.25)
    fp = pcb.footprints[twin]
    g = RE.qfn_geometry(fp)
    ps = [p for f_ in g['faces'].values() for p in f_]
    many = {n for n in (p.net_id for p in ps) if n and sum(1 for q in ps if q.net_id == n) > 1}
    supply = many | {z.net_id for z in (pcb.zones or []) if z.net_id}
    shapes = []
    for f, ps in g['faces'].items():
        depth = RE.fan_depth(len(ps), g['pitch'][1] if f in 'WE' else g['pitch'][0], rules)[0]
        dx, dy = {'N': (0, -1), 'S': (0, 1), 'W': (-1, 0), 'E': (1, 0)}[f]
        for p in ps:
            hx, hy = p.size_x / 2, p.size_y / 2
            shapes.append(shapely.box(p.global_x - hx, p.global_y - hy, p.global_x + hx, p.global_y + hy))
            for sg in ((1, -1) if p.net_id in supply else (1,)):
                x0, y0 = p.global_x + sg * dx * hx, p.global_y + sg * dy * hy
                x1, y1 = x0 + sg * dx * depth, y0 + sg * dy * depth
                shapes.append(shapely.box(min(x0, x1), p.global_y - hy, max(x0, x1), p.global_y + hy) if dx else
                              shapely.box(p.global_x - hx, min(y0, y1), p.global_x + hx, max(y0, y1)))
    return shapely.union_all(shapes)


def new_copper(before, after):
    """the copper `after` has that `before` has not: (tracks, vias)"""
    a, b = parse(before), parse(after)
    seg = lambda s: (round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4), s.layer, s.net_id)  # noqa: E731
    old_s, old_v = {seg(s) for s in a.segments}, {(round(v.x, 4), round(v.y, 4)) for v in a.vias}
    return [s for s in b.segments if seg(s) not in old_s], [v for v in b.vias if (round(v.x, 4), round(v.y, 4)) not in old_v], b


def in_twin_room(before, after, ref, twin, sizes):
    """what part `ref`'s copper (after less before) puts in its twin's room: ([why], [its vias in a pad of the twin])"""
    import shapely
    clr, trk, via, drill = sizes
    segs, vias, pcb = new_copper(before, after)
    area = shared_area(pcb, twin, sizes)
    pad_layer = next(l_ for p in pcb.footprints[ref].pads for l_ in p.layers if l_ in pcb.board_info.copper_layers)
    out, in_pad = [], []
    for v in vias:
        d = area.distance(shapely.Point(v.x, v.y))
        if d < v.size / 2 + clr - 1e-3:
            out.append(f'via ({v.x:.2f}, {v.y:.2f}) {d:.2f} mm off the room')
        if any(abs(v.x - q.global_x) <= q.size_x / 2 and abs(v.y - q.global_y) <= q.size_y / 2 for q in pcb.footprints[twin].pads):
            in_pad.append(f'via ({v.x:.2f}, {v.y:.2f}) of net {pcb.nets[v.net_id].name if v.net_id in pcb.nets else v.net_id}')
    for s in segs:
        if s.layer == pad_layer:
            continue
        d = area.distance(shapely.LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]))
        if d < s.width / 2 + clr - 1e-3:
            out.append(f'track on {s.layer} ({s.start_x:.2f}, {s.start_y:.2f}) {d:.2f} mm off the room')
    return out, in_pad


def main():
    with tempfile.TemporaryDirectory(prefix='stacked_twin_') as td:
        return run(td)


def run(td):
    alt, nbr = os.path.join(td, 'alt.kicad_pcb'), os.path.join(td, 'nbr.kicad_pcb')
    alternate_board(alt)
    neighbour_board(nbr)
    import lattice_array as RE
    pa, pn = parse(alt), parse(nbr)

    print('1. detection')
    tw = getattr(RE, 'stacked_twins', None)
    ok('lattice_array has stacked_twins', tw is not None, 'no such function')
    if tw is not None:
        ok('U1 and U2 (one part, turned, on the two sides) are each other\'s twin',
           tw(pa, 'U1') == ('U2',) and tw(pa, 'U2') == ('U1',), f'{tw(pa, "U1")} / {tw(pa, "U2")}')
        ok('J1 and J2 (interleaved half a pitch) are each other\'s twin',
           tw(pn, 'J1') == ('J2',) and tw(pn, 'J2') == ('J1',), f'{tw(pn, "J1")} / {tw(pn, "J2")}')
        ok('the cap under U3 is no twin', tw(pa, 'U3') == (), f'{tw(pa, "U3")}')

    print('2. destinations')
    import lattice_qfn as LQ
    for pcb, ref, twin, sizes in ((pa, 'U1', 'U2', ALT), (pa, 'U2', 'U1', ALT)):
        clr, trk, via, drill = sizes
        rules = dict(clearance=clr, track=trk, fan_track=trk, via_size=via, via_drill=drill, grid=0.1, hole_to_hole=0.25, edge=0.3)
        with contextlib.redirect_stdout(io.StringIO()):
            Q = LQ.QfnLanes(pcb, ref, list(pcb.board_info.copper_layers), rules, log=lambda *a, **k: None)
        bad = sorted(k for k in Q.lanes if getattr(Q.dest[k], 'component_ref', None) == twin)
        ok(f'{ref}: {len(Q.lanes)} lanes, none headed for {twin}', Q.lanes and not bad, f'{len(bad)} headed for it: {bad[:4]}')
        rails = [q.component_ref for _n, _p, q in Q.rail_runs.values()]
        ok(f'{ref}: no rail way headed for {twin}', twin not in rails, f'{rails}')

    print('3-4. the shared area, both orders; coverage')
    for board, a, b_, sizes in ((alt, 'U1', 'U2', ALT), (nbr, 'J1', 'J2', NBR)):
        for first, second in ((a, b_), (b_, a)):
            o1 = os.path.join(td, f'{first}.kicad_pcb')
            o2 = os.path.join(td, f'{first}_{second}.kicad_pcb')
            r1 = lay(board, o1, first, sizes)
            r2 = lay(o1, o2, second, sizes)
            for ref, twin, before, after in ((first, second, board, o1), (second, first, o1, o2)):
                why, in_pad = in_twin_room(before, after, ref, twin, sizes)
                when = 'first' if ref == first else 'after ' + first
                ok(f'{ref} laid {when}: nothing in {twin}\'s room', not why, f'{len(why)}: {why[:3]}')
                ok(f'{ref} laid {when}: no via in a pad of {twin}, its own nets\' neither', not in_pad, f'{len(in_pad)}: {in_pad[:3]}')
            ok(f'{first} then {second}: every lane of both out', not r1['no_way'] and not r2['no_way'],
               f'{first} {r1["no_way"]}, {second} {r2["no_way"]}')
            if board == nbr:
                for ref, rep in ((first, r1), (second, r2)):
                    pairs = rep.get('pairs') or {}
                    pad_layer = 'F.Cu' if ref == 'J1' else 'B.Cu'
                    for nm, v in sorted(pairs.items()):
                        good = v.get('ok') and v.get('layer') == pad_layer and v.get('vias') == 'none'
                        ok(f'5. {ref} pair {nm}: out on its pads\' layer, side by side, no via', good,
                           f'ok {v.get("ok")} layer {v.get("layer")} vias {v.get("vias")} why {v.get("why")}')
                    swapped = [nm for nm, v in pairs.items() if 'the polarity swap' in (v.get('left_to_route') or [])]
                    ok(f'5. {ref}: the pair whose pins stand the other way round has its swap left to the route',
                       len(swapped) == 1, f'{swapped}; {[(nm, v.get("left_to_route")) for nm, v in pairs.items()]}')
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
