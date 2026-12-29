#!/usr/bin/env python3
"""The line to an antenna is as wide as its ohms ask (crystals_and_antennas.feed_widths), and the ground poured beside it keeps the gap that width is made for.

Every radio line was a signal track of 0.1 mm to the router, some 100 ohm and more where the board needs 50.

1. how wide: 50 ohm by the board's stackup, or the ohms on record; the net class's width first, where it asks for more than the Default class; nothing where a board of four layers tells no stackup, nor for a strip of
   micro coaxes or the two lines of a pair;
2. route.py draws it so and says so, up to a pin narrower than the line, and narrower where there is no room; a net whose width is asked for keeps that one; past the other pad of a part as
   wide as the line's own narrowest pad and no wider; where it changes its layer one via does, for no current heats it;
3. the last pour keeps its gap from it, and its own clearance from any other track;
4. a neck that puts the line 10 % and more off its ohms is said, in mm, outside the pads.

    python3 tests/test_antenna_lines.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
import uuid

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


def parts(pin='RFIO', x=20):
    """a radio, a coil in series, an antenna; a signal of the same way below; a row of pads of ground"""
    return [part('U1', 5, 10, [pad(1, 0, 0, 'RFIO', (0.8, 0.4)), pad(2, 0, 3, 'S', (0.8, 0.4)), pad(3, 0, 6, 'GND', (0.8, 0.4))], lib='Package_SO:chip'),
            part('L1', 12, 10, [pad(1, -0.6, 0, 'RFIO', (0.8, 0.9)), pad(2, 0.6, 0, 'FEED', (0.8, 0.9))], '3n9', 'Inductor_SMD:L_0402'),
            part('AE1', x, 10, [pad(1, 0, 0, 'FEED', (0.8, 0.9))], '868MHz', 'RF_Antenna:synth'),
            part('J1', 12, 13, [pad(1, 0, 0, 'S', (0.8, 0.8)), pad(2, 0, 3, 'GND', (0.8, 0.8))])]


def widths(path):
    from crystals_and_antennas import feed_widths
    pcb = parse(path)
    return {pcb.nets[i].name: w for i, w in feed_widths(pcb, list(pcb.nets)).items()}


def wide_class(path, widths):
    """a net class of its own for each net of WIDTHS {net: mm} in the project of the board PATH"""
    pro = path[:-len('.kicad_pcb')] + '.kicad_pro'
    with open(pro, encoding='utf-8') as fh:
        d = json.load(fh)
    d['net_settings']['classes'] += [{'name': f'w{w}', 'track_width': w, 'clearance': 0.2} for w in sorted(set(widths.values()) - {c['track_width'] for c in d['net_settings']['classes'][1:]})]
    d['net_settings'].setdefault('netclass_patterns', []).extend({'netclass': f'w{w}', 'pattern': n} for n, w in widths.items())
    with open(pro, 'w', encoding='utf-8') as fh:
        json.dump(d, fh)


def how_wide(td):
    print('1. how wide')
    path = board(td, 'two', parts())
    want = widths(path)
    ok('50 ohm on 1.6 mm of board with ground 0.2 mm beside it, the whole line and nothing else', set(want) == {'RFIO', 'FEED'} and all(0.7 < w < 0.85 for w in want.values()), want)
    save(path, {'antenna': [{'part': 'AE1', 'nets': ['RFIO', 'FEED'], 'ohms': 75, 'why': 'a line of 75 ohm, by its data sheet'}]})
    ok('75 ohm on record: narrower', set(widths(path)) == {'RFIO', 'FEED'} and max(widths(path).values()) < 0.7 * min(want.values()), widths(path))
    save(path, {'antenna': {'none': 'a test board'}})
    ok('none on record: none', widths(path) == {}, widths(path))
    ends = [part('U1', 5, 10, [pad(1, 0, 0, 'A', (0.8, 0.4)), pad(2, 0, 3, 'B_P', (0.8, 0.4)), pad(3, 0, 6, 'B_N', (0.8, 0.4)), pad(4, 0, 9, 'GND', (0.8, 0.4))], lib='Package_SO:chip')]
    socket = part('J2', 20, 10, [pad(1, 0, 0, 'A'), pad(2, 0, 2, 'GND')], 'U.FL', 'Connector_Coaxial:U.FL_synth')
    strip = part('J3', 20, 15, [pad(1, 0, 0, 'B_P'), pad(2, 0, 1, 'B_N'), pad(3, 0, 2, 'GND')], 'I-PEX 20525', 'lib:I-PEX_20525-030E')
    aerial = part('AE2', 20, 15, [pad(1, 0, 0, 'B_P'), pad(2, 0, 1, 'B_N')], 'loop', 'RF_Antenna:synth')
    ok('the line of a coaxial socket; none of a strip of micro coaxes', set(widths(board(td, 'strip', [*ends, socket, strip]))) == {'A'}, widths(board(td, 'strip', [*ends, socket, strip])))
    ok('no width of its own for the two lines of a pair', set(widths(board(td, 'pair', [*ends, socket, aerial]))) == {'A'}, widths(board(td, 'pair', [*ends, socket, aerial])))
    path = board(td, 'classed', parts())
    wide_class(path, {'RFIO': 1.1, 'FEED': 0.15})
    ok("the class's width where it asks for more than the Default class, else the ohms'", widths(path) == {'RFIO': 1.1, 'FEED': want['FEED']}, widths(path))
    wide_class(path, {'S': 1.1})
    import autoroute as AP
    with contextlib.redirect_stdout(io.StringIO()):
        a = AP.analyze(path)
    ok('the autorouter leaves it to the route step, which draws it so up to its pads; another net of that class is a power net to it', a['class_nets'] == {'S': 'w1.1'} and 'RFIO' not in a['power_nets'], a['class_nets'])
    path = board(td, 'four', parts())
    with open(path, encoding='utf-8') as fh:
        t = fh.read()
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(t.replace('(2 "B.Cu" signal)', '(4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal)'))
    ok('four layers and no stackup: nobody knows', widths(path) == {}, widths(path))


def run(tool, *args):
    r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool(tool), *args], capture_output=True, text=True, env=run_utils.tool_env(), timeout=600)
    return r.stdout + r.stderr


def laid(path, name):
    pcb = parse(run_utils.evidence(path, 'the board'))
    return [(s.width, ((s.end_x - s.start_x) ** 2 + (s.end_y - s.start_y) ** 2) ** 0.5) for s in pcb.segments if pcb.nets[s.net_id].name == name]


def the_route(td):
    print('2. route.py')
    want = widths(board(td, 'r', parts()))
    path, out = board(td, 'r', parts()), os.path.join(td, 'r_out.kicad_pcb')
    log = run('route.py', path, out, '--nets', 'RFIO', 'FEED', 'S', '--track-width', '0.15', '--clearance', '0.15', '--via-size', '0.5', '--via-drill', '0.3')
    ok('says what it takes for one, and who says so', 'as wide as their ohms ask' in log and 'told by the board alone' in log, log[-600:])
    ok('FEED at its width all the way', laid(out, 'FEED') and all(abs(w - want['FEED']) < 1e-6 for w, _mm in laid(out, 'FEED')), laid(out, 'FEED'))
    its = laid(out, 'RFIO')
    ok('RFIO as well: at the coil no wider than the gap under it allows, as its own pad stands from the other, and its own width a millimetre on', its and all(w > 0.39 for w, _mm in its)
       and sum(mm for w, mm in its if w < want['RFIO'] - 1e-6) < 2.2, its)
    rail = os.path.join(td, 'r_rail.kicad_pcb')
    run('route.py', path, rail, '--nets', 'RFIO', '--track-width', '0.15', '--clearance', '0.15', '--via-size', '0.5', '--via-drill', '0.3', '--power-nets', 'RFIO', '--power-nets-widths', str(want['RFIO']))
    ok("CONTROL: a supply's track of that width is narrow for the first 2.5 mm from a pin so small", sum(mm for w, mm in laid(rail, 'RFIO') if w < want['RFIO'] - 1e-6) > 2.4, laid(rail, 'RFIO'))
    ok('the signal beside it at the run\'s', {w for w, _mm in laid(out, 'S')} == {0.15}, laid(out, 'S'))
    asked = os.path.join(td, 'r_asked.kicad_pcb')
    run('route.py', path, asked, '--nets', 'FEED', '--track-width', '0.15', '--clearance', '0.15', '--via-size', '0.5', '--via-drill', '0.3', '--power-nets', 'FEED', '--power-nets-widths', '0.4')
    ok('a width that is asked for goes first', {w for w, _mm in laid(asked, 'FEED')} == {0.4}, laid(asked, 'FEED'))
    walls = [part('J9', 16, 0, [pad(i, 0, 0.5 + i, f'W{i}', (0.6, 0.4)) for i in range(20)])]          # (gaps of 0.6 mm from edge to edge of the board)
    tight, tight_out = board(td, 'tight', parts() + walls), os.path.join(td, 'tight_out.kicad_pcb')
    run('route.py', tight, tight_out, '--nets', 'FEED', '--track-width', '0.15', '--clearance', '0.15', '--via-size', '0.5', '--via-drill', '0.3', '--layers', 'F.Cu')
    its = laid(tight_out, 'FEED')
    ok('no room: a neck between the two pads, joined all the same', its and min(w for w, _mm in its) < 0.4 and max(w for w, _mm in its) > 0.7, its)
    return out, tight_out, want


def past_a_pad(td):
    """a line from a pin 0.2 mm wide to the far pad of a coil that stands across its way: 0.37 mm from the coil's other pad, where its own pad stands 0.38 off"""
    from kicad_parser import Segment
    from rail_widths import widen_rails
    from routing_config import GridRouteConfig
    pcb = parse(board(td, 'past', [part('U1', 10, 10, [pad(1, 0, 0, 'RFIO', (0.8, 0.2)), pad(2, 0, 0.5, 'GND', (0.8, 0.2))], lib='Package_SO:chip'),
                                   part('L1', 11.876, 9.819, [pad(1, 0, 0.485, 'RFIO', (0.64, 0.59)), pad(2, 0, -0.485, 'B', (0.64, 0.59))], '3n9', 'Inductor_SMD:L_0402')]))
    net = next(i for i, n in pcb.nets.items() if n.name == 'RFIO')
    way = [(10, 10), (11.4, 10), (11.572, 10), (11.876, 10.304)]
    pcb.segments = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=0.1, layer='F.Cu', net_id=net) for a, b in zip(way, way[1:])]
    config = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.1, clearance=0.1, net_track_widths={net: 0.8}, feed_nets=frozenset({net}))
    with contextlib.redirect_stdout(io.StringIO()):
        widen_rails(pcb, config, [net])
    its = sorted((round(min(s.start_x, s.end_x), 2), round(s.width, 3)) for s in pcb.segments)
    ok("past the coil's other pad as wide as its own pin, 0.2 mm, and no wider", min(w for _x, w in its) == 0.2 and all(w < 0.32 for x, w in its if x > 11.3), its)


def one_via(td):
    """a line 2 mm wide by its class with a piece of it below, one via of 0.2 mm at each end of that, and a supply's like it"""
    rows = ((5, 'FEED', 'RF_Antenna:synth'), (14, 'VBUS', 'lib:header'))
    path = board(td, 'one_via', [part(ref, x, y, [pad(1, 0, 0, net, (2, 2))], lib=lib) for y, net, far in rows for ref, x, lib in ((f'U{y}', 4, 'Package_SO:chip'), (f'E{y}', 26, far))])
    copper = ''.join(f'\t(segment (start {x0} {y}) (end {x1} {y}) (width 2) (layer "{layer}") (net "{net}") (uuid "{uuid.uuid4()}"))\n'
                     for y, net, _far in rows for x0, x1, layer in ((4, 11, 'F.Cu'), (11, 19, 'B.Cu'), (19, 26, 'F.Cu')))
    copper += ''.join(f'\t(via (at {x} {y}) (size 0.45) (drill 0.2) (layers "F.Cu" "B.Cu") (net "{net}") (uuid "{uuid.uuid4()}"))\n' for y, net, _far in rows for x in (11, 19))
    with open(path, encoding='utf-8') as fh:
        t = fh.read().rstrip()
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(t[:-1] + copper + ')\n')
    wide_class(path, {'FEED': 2.0})
    out = os.path.join(td, 'one_via_out.kicad_pcb')
    log = run('route.py', path, out, '--nets', 'FEED', 'VBUS', '--rails-only', '--power-nets', 'VBUS', '--power-nets-widths', '2')
    pcb = parse(run_utils.evidence(out, 'the finished board'))
    many = {n: sum(pcb.nets[v.net_id].name == n for v in pcb.vias) for n in ('FEED', 'VBUS')}
    ok('one via where the line of an antenna changes its layer, however wide it is; CONTROL: two each in the way of a supply', many == {'FEED': 2, 'VBUS': 4}, (many, log[-300:]))


def the_pour(td, routed):
    print('3. the ground beside it')
    out = os.path.join(td, 'poured.kicad_pcb')
    log = run('pour_last.py', routed, out, '--net', 'GND')
    from crystals_and_antennas import FEED_GAP
    from kicad_parser import pour_zones
    from shapely.geometry import LineString, Polygon
    pcb = parse(run_utils.evidence(out, 'the poured board'))
    front = [z for z in pour_zones(pcb.zones) if z.layer == 'F.Cu']
    ok('the front is poured', front, log[-300:])
    ground = [Polygon(z.polygon, z.holes).buffer(0) for z in front]
    line = [LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(s.width / 2) for s in pcb.segments if pcb.nets[s.net_id].name == 'RFIO' and s.layer == 'F.Cu']
    other = [LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).buffer(s.width / 2) for s in pcb.segments if pcb.nets[s.net_id].name == 'S' and s.layer == 'F.Cu']
    near = min(g.distance(t) for g in ground for t in line)
    ok("its outline stays the line's gap off", abs(near - FEED_GAP) < 0.01, near)
    ok("CONTROL: over any other track it runs, for KiCad's fill to clear", min(g.distance(t) for g in ground for t in other) == 0)


def what_is_said(routed, tight):
    print('4. what is said')
    from crystals_and_antennas import narrow_feeds
    good, bad = narrow_feeds(parse(routed)), narrow_feeds(parse(tight))
    ok('nothing of a line at its width', 'FEED' not in good, good)
    row = bad.get('FEED') or {}
    for share, want in ((0.9, False), (0.7, True)):
        pcb = parse(routed)
        for s in pcb.segments:
            s.width *= share
        ok(f'a line at {share} of its width: ' + ('said' if want else 'still within the 10 % of its ohms that a fab holds'), ('FEED' in narrow_feeds(pcb)) == want, narrow_feeds(pcb))
    ok('the neck, in mm', 1.0 < row.get('under_mm', 0) < 4 and row.get('narrowest_mm', 9) < 0.4 and row['length_mm'] > row['under_mm'], bad)


def main():
    with tempfile.TemporaryDirectory() as td:
        how_wide(td)
        routed, tight, _want = the_route(td)
        past_a_pad(td)
        one_via(td)
        the_pour(td, routed)
        with contextlib.redirect_stderr(io.StringIO()):
            what_is_said(routed, tight)
    print('PASS' if not FAILS else f'FAIL ({len(FAILS)}): ' + '; '.join(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
