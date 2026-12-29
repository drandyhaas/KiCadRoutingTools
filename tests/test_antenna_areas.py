#!/usr/bin/env python3
"""No copper of another net on the ground of an antenna, on any layer (crystals_and_antennas.antenna_areas).

Ground was poured under chip antennas, loop antennas and the free ends of radio modules on every layer, and signals ran there.

1. where it is: for the pours over the antenna and all the way to the board's edge, 2 mm beside it, half a millimetre before it on the board's side; for tracks the antenna and what lies between it
   and the edge; none of a coaxial socket, a wire's pad or a chip;
2. of a radio module its free end, told by its words or its family's name, for the pours alone; a patch antenna stands on ground, and only its own face is closed, to tracks;
3. the board's own rule area over it says how far the pours keep off; what is on record says all: an area as it is given, or that there is none;
4. the ground of the last step stays out, and so does the area of a supply; CONTROL: they cover it where the part is no antenna;
5. a signal whose straight way leads through goes round; where it has no other way it goes through and is joined.

    python3 tests/test_antenna_areas.py
"""
import contextlib
import io
import os
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, d) for d in ('py_router', 'py_placer')] + [TESTS_DIR]
import run_utils                                                 # noqa: E402
from test_circuit_record import board, pad, parse, part, save    # noqa: E402

FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'), flush=True)
    if not cond:
        FAILS.append(what)


def body(text, x0, y0, x1, y1):
    """the part with its body drawn"""
    return text[:text.rindex('\t)')] + f'\t\t(fp_rect (start {x0} {y0}) (end {x1} {y1}) (stroke (width 0.05) (type default)) (fill no) (layer "F.Fab"))\n\t)\n'


def chip_antenna(ref='AE1', x=15, y=2.5, value='2450AT18A100', lib='RF_Antenna:synth', nets=('FEED', '')):
    """a chip antenna 3.2 by 1.6 mm, its two pads at the ends"""
    return body(part(ref, x, y, [pad(1, -1.5, 0, nets[0], (0.6, 1.6)), pad(2, 1.5, 0, nets[1], (0.6, 1.6))], value, lib), -1.8, -0.8, 1.8, 0.8)


def module(ref='U7', x=8, y=12, lib='RF_Module:synth', value='WiFi module'):
    """a module 10 mm wide: five pins down each side, and 6 mm of body above them"""
    return body(part(ref, x, y, [pad(i + 1, dx, 1.5 * j, f'M{i}', (1, 0.8)) for i, (dx, j) in enumerate((dx, j) for dx in (-5, 5) for j in range(5))], value, lib), -5, -6, 5, 7)


GND = [part('G1', 27, 17, [pad(1, 0, 0, 'GND', (1, 1))]), part('G2', 27, 14, [pad(1, 0, 0, 'GND', (1, 1))]).replace(' smd rect', ' thru_hole circle').replace('(layers "F.Cu" "F.Mask" "F.Paste")', '(drill 0.5) (layers "*.Cu" "*.Mask")')]


def areas(path):
    from crystals_and_antennas import antenna_areas
    with contextlib.redirect_stdout(io.StringIO()):
        return {a['part']: a for a in antenna_areas(parse(path))}


def near(shape, *want):
    return all(abs(a - b) < 0.02 for a, b in zip(shape.bounds, want))


def where(td):
    print('1. where it is')
    got = areas(board(td, 'chip', [chip_antenna(), chip_antenna('AE2', 15, 9.5, nets=('F2', ''))]))
    ok('to the edge, 2 mm beside, half a millimetre before', set(got) == {'AE1', 'AE2'} and near(got['AE1']['area'], 15 - 1.8 - 2, 0, 15 + 1.8 + 2, 2.5 + 0.8 + 0.5), got['AE1']['area'].bounds)
    ok('of one in the middle of the board round it alone', near(got['AE2']['area'], 15 - 1.8 - 2, 9.5 - 0.8 - 2, 15 + 1.8 + 2, 9.5 + 0.8 + 0.5), got['AE2']['area'].bounds)
    ok('on every layer, for tracks the antenna itself and what lies between it and the edge', all(a['pour'] == a['track'] == ['F.Cu', 'B.Cu'] for a in got.values())
       and near(got['AE1']['under'], 13.2, 0, 16.8, 3.3) and near(got['AE2']['under'], 13.2, 8.7, 16.8, 10.3), {k: a['under'].bounds for k, a in got.items()})
    none = [chip_antenna('J1', lib='Connector_Coaxial:U.FL_synth', value='Antenna'), chip_antenna('U5', 15, 8, value='antenna switch', lib='RF:switch'),
            body(part('AE3', 24, 5, [pad(1, 0, 0, 'W', (1, 1))], 'wire antenna', 'TestPoint:synth'), -0.7, -0.7, 0.7, 0.7)]
    ok('none of a coaxial socket, a chip or the pad of a wire', areas(board(td, 'none', none)) == {}, list(areas(board(td, 'none', none))))


def which(td):
    print('2. a module, a patch')
    got = areas(board(td, 'module', [module(), module('U8', 22, 12, value='ESP32-C3-MINI-1', lib='lib:part'), module('U9', 36, 12, value='HDMI receptacle', lib='lib:part')], size=(45, 25)))
    ok('the free end of the two radios, and of nothing else', set(got) == {'U7', 'U8'} and near(got['U7']['area'], 1, 4, 15, 12 - 0.8 + 0.5),
       {k: a['area'].bounds for k, a in got.items()})
    ok('for pours alone', got['U7']['pour'] == ['F.Cu', 'B.Cu'] and got['U7']['track'] == [], got['U7'])
    patch = body(part('AE4', 25, 15, [pad(1, 2, 0, 'P', (2, 2))], 'GPS patch', 'Antenna:synth').replace(' smd rect', ' thru_hole circle').replace('(layers "F.Cu" "F.Mask" "F.Paste")', '(drill 1) (layers "*.Cu" "*.Mask")'), -12, -12, 12, 12)
    got = areas(board(td, 'patch', [patch], size=(50, 30)))
    ok('a patch: its own face, for tracks alone', got['AE4']['pour'] == [] and got['AE4']['track'] == ['F.Cu'] and got['AE4']['vias'], got)
    from crystals_and_antennas import quiet_areas
    regions = {name: [(k['tracks_allowed'], k['vias_allowed']) for k in quiet_areas(parse(board(td, name, [antenna, part('J1', 4, 25, [pad(1, 0, 0, 'S')]), part('J2', 45, 25, [pad(1, 0, 0, 'S')])], size=(50, 30))))
                      if k['quiet'][1] == 'antenna'] for name, antenna in (('patch2', patch), ('chip2', chip_antenna()))}
    ok('...a via may stand there; none under a chip antenna', regions == {'patch2': [(False, True)], 'chip2': [(False, False)]}, regions)
    shut = {name: ['GND' in k['nets'] for k in quiet_areas(parse(board(td, name, [antenna, *GND], size=(50, 30)))) if k['quiet'][1] == 'antenna']
            for name, antenna in (('patch3', patch), ('chip3', chip_antenna()), ('chip4', chip_antenna(nets=('FEED', 'GND'))))}
    ok("the ground's own tracks and vias as little as another net's, but under a patch, and where the antenna has a pad of it", shut == {'patch3': [False], 'chip3': [True], 'chip4': [False]}, shut)


def ruled(td):
    print('3. a rule area, the record')
    from kicad_writer import generate_keepout_zone_sexpr
    path = board(td, 'ruled', [chip_antenna()])
    with open(path, encoding='utf-8') as fh:
        t = fh.read()
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(t[:t.rindex(')')] + generate_keepout_zone_sexpr(['F.Cu'], [(13, 1), (17, 1), (17, 4), (13, 4)], 'antenna') + '\n)\n')
    got = areas(path)
    ok('the pour of the front is left to the rule area', got['AE1']['pour'] == ['B.Cu'] and got['AE1']['track'] == ['F.Cu', 'B.Cu'], got)
    path = board(td, 'said', [chip_antenna(), part('E9', 5, 15, [pad(1, 0, 0, 'S')])])
    save(path, {'antenna': [{'part': 'E9', 'area': [[3, 13], [8, 13], [8, 19], [3, 19]], 'why': 'its data sheet, page 7: 5 by 6 mm'}]})
    got = areas(path)
    ok('on record: that area as it is given, and no name is asked', set(got) == {'E9'} and near(got['E9']['area'], 3, 13, 8, 19), got)
    save(path, {'antenna': {'none': 'the part is a fuse'}})
    ok('on record that there is none: none', areas(path) == {})


def run(tool, *args):
    r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool(tool), *args], capture_output=True, text=True, env=run_utils.tool_env(), timeout=600)
    return r.stdout + r.stderr


def poured(td):
    print('4. the pours')
    from kicad_parser import pour_zones
    from shapely.geometry import Polygon, box
    from shapely.ops import unary_union
    over = box(15 - 1.8 - 1.9, 0, 15 + 1.8 + 1.9, 2.5 + 0.8 + 0.4)
    for name, antenna in (('antenna', chip_antenna()), ('resistor', chip_antenna('R5', value='0R', lib='Resistor_SMD:R_1206'))):
        path, out = board(td, 'p_' + name, [antenna, *GND]), os.path.join(td, name + '_poured.kicad_pcb')
        log = run('pour_last.py', path, out, '--net', 'GND')
        pcb = parse(run_utils.evidence(out, 'the poured board'))
        its = {l: unary_union([Polygon(z.polygon, z.holes) for z in pour_zones(pcb.zones) if z.layer == l]).intersection(over).area / over.area for l in ('F.Cu', 'B.Cu')}
        ok('the last ground stays out of it on both faces' if name == 'antenna' else 'CONTROL: over a resistor in its place it lies on both', all(v == 0 if name == 'antenna' else v > 0.7 for v in its.values()), (its, log[-300:]))
    from supply_blocks import Raster
    for ref, want in (('AE1', False), ('R5', True)):
        pcb = parse(board(td, 's_' + ref, [chip_antenna(ref, value='x', lib='lib:part'), *GND]))
        grid = Raster(pcb, ['B.Cu'], 0.2, 0.3, 0.3)
        i, j = (int((v - o) / (grid.X[1] - grid.X[0])) for v, o in ((15, grid.x0), (2.5, grid.y0)))
        ok("the area of a supply may lie there: no" if not want else 'CONTROL: over a resistor: yes', bool(grid.centre['B.Cu'][i, j]) == want)


def tracks(td):
    print('5. a signal past it')
    ends = [part('J1', 5, 1, [pad(1, 0, 0, 'S', (0.8, 0.8))]), part('J2', 25, 1, [pad(1, 0, 0, 'S', (0.8, 0.8))])]

    def mm(path):
        from shapely.geometry import LineString
        pcb = parse(run_utils.evidence(path, "the route step's output"))
        area = areas(path)['AE1']['under']
        its = [LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]) for s in pcb.segments if pcb.nets[s.net_id].name == 'S']
        return len(its), sum(t.intersection(area).length for t in its)
    for name, size, want in (('wide', (30, 20), 0), ('narrow', (30, 2.1), 3)):
        path = board(td, 't_' + name, [chip_antenna(y=1), *ends], size=size)
        out = path[:-10] + '_out.kicad_pcb'
        log = run('route.py', path, out, '--nets', 'S', '--layers', 'B.Cu', 'F.Cu', '--clearance', '0.2', '--track-width', '0.2', '--via-size', '0.6', '--via-drill', '0.3')
        n, through = mm(out)
        ok('it goes round' if not want else 'where the board ends before it, through, and is joined', n and (through == 0 if not want else through > want) and '"failed_single": []' in log, (n, through, log[-400:]))


def main():
    with tempfile.TemporaryDirectory() as td:
        where(td)
        which(td)
        ruled(td)
        poured(td)
        tracks(td)
    print('PASS' if not FAILS else f'FAIL ({len(FAILS)}): ' + '; '.join(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
