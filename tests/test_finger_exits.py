#!/usr/bin/env python3
"""A card edge's finger keeps its EXIT free of other nets' vias (KICAD_FINGER_EXITS, net_keepouts.derive_finger_bands).

The fingers of a card's two faces stand in line, so a via dropped at one face's finger tip stands in front of the
finger on the other face, whose only way off is straight inward on its own layer. With the routing opt-in on, each
finger gets an exit band: its column carried on from its inner end net_keepouts.FINGER_EXIT_MM inward, on every
layer, that no OTHER net's via may enter. It is a routing preference, no rule KiCad grades.

The board is written here from s-expressions: a 2-layer 30 x 20 mm board and a three-finger card edge J1 with a
finger on each face at each place (F.Cu A, B.Cu B), the fingers' outer ends 1.4 mm short of the bottom edge.

  1. off (KICAD_FINGER_EXITS=0): no exit band; unset (the default): the same bands as on;
  2. on: one exit per finger, its column, from its inner end FINGER_EXIT_MM inward, vias of every net but its own
     forbidden on every layer, tracks allowed;
  3. a via of another net at a finger's tip lies in that finger's exit, and one of the finger's own net does not;
  4. not graded: check_drc's finger-band areas leave the exits out, and the keep-out audit names no via in one;
  5. on: one VIA PLACE per finger, its column carried on FINGER_VIA_PLACE_MM past its exit, on every layer, vias of
     every net but its own and the facing finger's forbidden -- a neighbour's via refused, the column's own two not;
     not graded either;
  6. on, with GND poured on B.Cu alone: the F.Cu GND finger (its net reached by a via alone) keeps its WAY TO ITS VIA
     -- its column on its own layer from its inner end to the end of its via place, other nets' tracks forbidden --;
     the B.Cu GND finger, on its pour's layer, and the signal fingers, whose nets lead nowhere, do not;
  7. on, with the first column's two signal nets leading to a part's pads: each of those fingers, which another net
     faces and so may drop no via in its exit, keeps its way in too -- a neighbouring finger's track turned across
     it there walled it --; the GND column (one net) and the fingers whose nets lead nowhere do not;
  8. the same fingers at a 0.6 mm pitch, below net_keepouts.FINGER_WAY_MIN_COLUMN_MM: a via of the facing finger's
     net in a finger's via place closes its column, so the finger has to step into a neighbour's column and no
     signal finger keeps a way; with GND poured on B.Cu the F.Cu GND finger still keeps its own.

    python3 tests/test_finger_exits.py
"""
import contextlib
import importlib
import io
import os
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

import run_utils                                                 # noqa: E402
from test_2022_finger_band import HEAD, _ref, _edge                # noqa: E402

failures = []
PLUG_AT = (15.0, 15.6)
FINGER_X = (-2.5, 0.0, 2.5)
FRONT = ('A1', 'A2', 'GND')       # F.Cu fingers' nets
BACK = ('B1', 'B2', 'GND')        # B.Cu fingers' nets: the third pair faces its own net
INNER = 12.6                     # the fingers' inner end (y), the edge below at y = 20
WIDTH = 1.5


def ok(label, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {label}{(': ' + detail) if detail else ''}")
    if not cond:
        failures.append(label)


def lead(nets):
    """a two-pad part far from the edge with one pad on each of NETS: those nets then lead somewhere"""
    out = ['\t(footprint "Test:Part"\n\t\t(layer "F.Cu")\n\t\t(at 15 4)\n', _ref('R1')]
    for n, net in enumerate(nets):
        out.append('\t\t(pad "%d" smd rect\n\t\t\t(at %g 0)\n\t\t\t(size 0.8 0.8)\n'
                   '\t\t\t(layers "F.Cu" "F.Mask")\n\t\t\t(net "%s")\n\t\t)\n' % (n + 1, 2.0 * n, net))
    out.append('\t)\n')
    return ''.join(out)


def write_board(path, extra='', xs=FINGER_X, width=WIDTH):
    out = [HEAD, '\t(footprint "Test:CardEdge"\n\t\t(layer "F.Cu")\n\t\t(at %g %g)\n' % PLUG_AT, _ref('J1'),
           '\t\t(attr exclude_from_pos_files board_only)\n']
    n = 0
    for nets, layer in ((FRONT, 'F.Cu'), (BACK, 'B.Cu')):
        for x, net in zip(xs, nets):
            n += 1
            out.append('\t\t(pad "%d" connect rect\n\t\t\t(at %g 0)\n\t\t\t(size %g 6)\n'
                       '\t\t\t(layers "%s" "%s")\n\t\t\t(net "%s")\n\t\t)\n'
                       % (n, x, width, layer, layer[0] + '.Mask', net))
    out.append('\t)\n')
    out.append(extra)
    corners = [(0, 0), (30, 0), (30, 20), (0, 20)]
    for i in range(4):
        out.append(_edge(*corners[i], *corners[(i + 1) % 4]))
    out.append(')\n')
    with open(path, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write(''.join(out))
    return run_utils.evidence(path, 'card-edge board')


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def bands(pcb, on):
    """derive_finger_bands with KICAD_FINGER_EXITS on, off ('0') or unset (on=None: the default) (env_knobs re-read)"""
    import env_knobs
    if on is None:
        os.environ.pop('KICAD_FINGER_EXITS', None)
    else:
        os.environ['KICAD_FINGER_EXITS'] = '1' if on else '0'
    env_knobs.refresh()
    import net_keepouts
    importlib.reload(net_keepouts)
    return net_keepouts, net_keepouts.derive_finger_bands(pcb)


def bounds(poly):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return min(xs), min(ys), max(xs), max(ys)


def main():
    with tempfile.TemporaryDirectory() as tmp:
        pcb = parse(write_board(os.path.join(tmp, 'card.kicad_pcb')))
        print('1. off (KICAD_FINGER_EXITS=0); unset is on, the default')
        _nk, kos = bands(pcb, False)
        ok('the strip has its bands', any(k['finger_band'] == 'via' for k in kos))
        ok('no exit band', not any(k['finger_band'] == 'exit' for k in kos))
        _nk, kd = bands(pcb, None)
        _nk, kon = bands(pcb, True)
        ok('unset: the exits, as with it on', any(k['finger_band'] == 'exit' for k in kd)
           and sorted(k['name'] for k in kd) == sorted(k['name'] for k in kon), str(len(kd)))

        print('2. on: one exit per finger')
        nk, kos = bands(pcb, True)
        ex = [k for k in kos if k['finger_band'] == 'exit']
        ok('six exits, one per finger', len(ex) == 6, str(len(ex)))
        nets_of = {}
        for nets, layer in ((FRONT, 'F.Cu'), (BACK, 'B.Cu')):
            for x, net in zip(FINGER_X, nets):
                nets_of[(round(PLUG_AT[0] + x, 3), layer)] = net
        cols = {(k['pad'], k['name'].rsplit(' ', 1)[-1]): bounds(k['polygon']) for k in kos
                if k['finger_band'] == 'column'}
        good = True
        for k in ex:
            x0, y0, x1, y1 = bounds(k['polygon'])
            lay = k['name'].rsplit(' ', 1)[-1]
            own = nets_of.get((round((x0 + x1) / 2, 3), lay))
            c_ = cols.get((k['pad'], lay))
            good &= (c_ is not None and abs(x0 - c_[0]) < 1e-6 and abs(x1 - c_[2]) < 1e-6
                     and x1 - x0 > WIDTH and abs(y1 - INNER) < 1e-6
                     and abs(y0 - (INNER - nk.FINGER_EXIT_MM)) < 1e-6
                     and not k['vias_allowed'] and k['tracks_allowed'] and {'F.Cu', 'B.Cu'} <= set(k['layers'])
                     and own is not None and own not in k['nets']
                     and all(n in k['nets'] for n in set(FRONT + BACK) - {own}))
        ok("each: the finger's column, from its inner end FINGER_EXIT_MM inward, every layer, vias of every net "
           "but its own", good)

        print("3. a via at a finger's tip")
        tip = (PLUG_AT[0] + FINGER_X[0], INNER - 0.4)
        inside = [k for k in ex if bounds(k['polygon'])[0] <= tip[0] <= bounds(k['polygon'])[2]
                  and bounds(k['polygon'])[1] <= tip[1] <= bounds(k['polygon'])[3]]
        ok('lies in the exits of both facing fingers', len(inside) == 2, str([k['name'] for k in inside]))
        ok("a via of the front finger's net is refused by the back finger's exit, not by its own",
           any(nk.binds(k, 'A1') for k in inside) and not all(nk.binds(k, 'A1') for k in inside))
        gnd = [k for k in ex if bounds(k['polygon'])[0] <= PLUG_AT[0] + FINGER_X[2] <= bounds(k['polygon'])[2]]
        ok('facing fingers of one net: neither exit refuses that net', gnd and not any(nk.binds(k, 'GND') for k in gnd))

        print('4. not graded')
        import check_drc
        importlib.reload(check_drc)
        ok("check_drc's finger-band areas leave the exits out",
           not any(k.get('finger_band') == 'exit' for k in check_drc.finger_band_areas(pcb)))
        via = ('\t(via\n\t\t(at %g %g)\n\t\t(size 0.45)\n\t\t(drill 0.2)\n\t\t(layers "F.Cu" "B.Cu")\n'
               '\t\t(net "B1")\n\t)\n' % tip)
        pv = parse(write_board(os.path.join(tmp, 'via.kicad_pcb'), extra=via))
        _nk2, kos2 = bands(pv, True)
        got = list(nk.audit_items(pv, pv.segments, pv.vias, kos2))
        ok('the keep-out audit names no via in an exit', not any(k.get('finger_band') == 'exit' for k, _t, _i in got),
           str([(k['name'], t) for k, t, _i in got]))

        print('5. on: one via place per finger, past its exit')
        nk, kos = bands(pcb, True)
        pl = [k for k in kos if k['finger_band'] == 'place']
        ok('six via places, one per finger', len(pl) == 6, str(len(pl)))
        good = True
        for k in pl:
            x0, y0, x1, y1 = bounds(k['polygon'])
            lay = k['name'].rsplit(' ', 1)[-1]
            own = nets_of.get((round((x0 + x1) / 2, 3), lay))
            other = 'B.Cu' if lay == 'F.Cu' else 'F.Cu'
            face = nets_of.get((round((x0 + x1) / 2, 3), other))
            good &= (abs(y1 - (INNER - nk.FINGER_EXIT_MM)) < 1e-6
                     and abs(y0 - (INNER - nk.FINGER_EXIT_MM - nk.FINGER_VIA_PLACE_MM)) < 1e-6
                     and not k['vias_allowed'] and k['tracks_allowed'] and {'F.Cu', 'B.Cu'} <= set(k['layers'])
                     and own not in k['nets'] and face not in k['nets']
                     and all(n in k['nets'] for n in set(FRONT + BACK) - {own, face}))
        ok("each: the finger's column, FINGER_VIA_PLACE_MM past its exit, every layer, vias of every net but its own "
           "and the facing finger's", good)
        at = (PLUG_AT[0] + FINGER_X[0], INNER - nk.FINGER_EXIT_MM - nk.FINGER_VIA_PLACE_MM / 2)
        here = [k for k in pl if bounds(k['polygon'])[0] <= at[0] <= bounds(k['polygon'])[2]
                and bounds(k['polygon'])[1] <= at[1] <= bounds(k['polygon'])[3]]
        ok("a via of the column's two nets is refused by neither place, a neighbour's by both",
           len(here) == 2 and not any(nk.binds(k, n) for k in here for n in ('A1', 'B1'))
           and all(nk.binds(k, 'A2') for k in here), str([k['name'] for k in here]))
        import check_drc
        importlib.reload(check_drc)
        ok("check_drc's finger-band areas leave the via places out",
           not any(k.get('finger_band') == 'place' for k in check_drc.finger_band_areas(pcb)))

        print("6. on, GND poured on B.Cu: the F.Cu GND finger's way to its via")
        zone = ('\t(zone\n\t\t(net "GND")\n\t\t(layer "B.Cu")\n\t\t(uuid "00000000-0000-0000-0000-00000000aa01")\n'
                '\t\t(hatch edge 0.5)\n\t\t(connect_pads\n\t\t\t(clearance 0.2)\n\t\t)\n'
                '\t\t(min_thickness 0.25)\n\t\t(fill yes\n\t\t\t(thermal_gap 0.5)\n\t\t\t(thermal_bridge_width 0.5)\n'
                '\t\t)\n\t\t(polygon\n\t\t\t(pts\n\t\t\t\t(xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19)\n\t\t\t)\n\t\t)\n\t)\n')
        pz = parse(write_board(os.path.join(tmp, 'pour.kicad_pcb'), extra=zone))
        nk, kz = bands(pz, True)
        way = [k for k in kz if k['name'].startswith('finger way to its via')]
        gx = PLUG_AT[0] + FINGER_X[2]
        good = len(way) == 1 and way[0]['layers'] == {'F.Cu'} and not way[0]['tracks_allowed'] \
            and way[0]['vias_allowed'] and 'GND' not in way[0]['nets'] and 'A1' in way[0]['nets']
        if good:
            x0, y0, x1, y1 = bounds(way[0]['polygon'])
            good = (x0 < gx < x1 and abs(y1 - INNER) < 1e-6
                    and abs(y0 - (INNER - nk.FINGER_EXIT_MM - nk.FINGER_VIA_PLACE_MM)) < 1e-6)
        ok("one way, the F.Cu GND finger's: its column on F.Cu from its inner end to the end of its via place, other "
           "nets' tracks forbidden", good, str([k['name'] for k in way]))

        print("7. on, the first column's nets leading to a part: each of those fingers' way in")
        pl_ = parse(write_board(os.path.join(tmp, 'lead.kicad_pcb'), extra=lead(('A1', 'B1'))))
        nk, kl = bands(pl_, True)
        way = {k['name'].rsplit(' ', 1)[-1]: k for k in kl if k['name'].startswith('finger way to its via')}
        ok('two ways, one per finger of the first column, each on its own layer',
           sorted(way) == ['B.Cu', 'F.Cu'] and all(k['layers'] == {lay} for lay, k in way.items()),
           str(sorted(way)))
        good = bool(way)
        for lay, k in way.items():
            own = 'A1' if lay == 'F.Cu' else 'B1'
            x0, y0, x1, y1 = bounds(k['polygon'])
            good &= (x0 < PLUG_AT[0] + FINGER_X[0] < x1 and abs(y1 - INNER) < 1e-6
                     and abs(y0 - (INNER - nk.FINGER_EXIT_MM - nk.FINGER_VIA_PLACE_MM)) < 1e-6
                     and not k['tracks_allowed'] and k['vias_allowed'] and own not in k['nets']
                     and all(n in k['nets'] for n in set(FRONT + BACK) - {own}))
        ok("each: the finger's column on its own layer from its inner end to the end of its via place, other nets' "
           "tracks forbidden -- the facing finger's too", good)

        print("8. the same at a 0.6 mm pitch: no signal finger's way; the ground finger's still")
        narrow = dict(xs=(-0.6, 0.0, 0.6), width=0.38)
        pn = parse(write_board(os.path.join(tmp, 'narrow.kicad_pcb'), extra=lead(('A1', 'B1')), **narrow))
        nk, kn = bands(pn, True)
        cols = [k for k in kn if k['finger_band'] == 'column']
        ok('the columns are narrower than FINGER_WAY_MIN_COLUMN_MM', cols and all(
            bounds(k['polygon'])[2] - bounds(k['polygon'])[0] < nk.FINGER_WAY_MIN_COLUMN_MM for k in cols))
        way = [k['name'] for k in kn if k['name'].startswith('finger way to its via')]
        ok('no way', not way, str(way))
        pg = parse(write_board(os.path.join(tmp, 'narrow_pour.kicad_pcb'), extra=lead(('A1', 'B1')) + zone,
                               **narrow))
        nk, kg = bands(pg, True)
        way = [k['name'] for k in kg if k['name'].startswith('finger way to its via')]
        ok("with GND poured on B.Cu, one way, the F.Cu GND finger's", way == ['finger way to its via J1.3 F.Cu'],
           str(way))
        bands(pcb, None)
    if failures:
        print(f"FAIL: {len(failures)} check(s)")
        sys.exit(1)
    print('PASS')


if __name__ == '__main__':
    main()
