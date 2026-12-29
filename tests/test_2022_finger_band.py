#!/usr/bin/env python3
"""No copper in an edge connector's finger strip but a finger's own entry (#2022).

A card edge's fingers are the mating surface, and the edge past them is
bevelled, so human card-edge boards keep the whole strip -- from the fingers'
inner ends to the board edge -- free of copper: each finger is entered from
its inner end, and a via stands above the finger row. The router used to run
tracks along the strip past the fingers' outer ends, between the fingers, and
drop vias in it. `net_keepouts.derive_finger_bands` now turns the strip into
net keep-outs, installed by `design_rules.install_design_rules` (both
front-ends) and graded by check_drc.

The board is written here from s-expressions (the suite image has no KiCad):
a 2-layer 30 x 20 mm board and a four-finger plug J1 on F.Cu, fingers ending
1.4 mm short of the bottom edge (as the stock PCIe footprints do), the fourth
a shorter presence finger in line with the others.

  1. derive: one via region over the row, a column per finger binding every
     net but its finger's, a tail past each finger's outer end binding only
     its own; the short finger is in the row, its tail from its own end;
  2. controls: strips lying ALONG an edge derive no band, and nor does the
     plug moved inside the board;
  3. route.py: SIG, whose shortest path runs under the fingers' outer ends to
     a pad beside the connector, and N2, which needs a via down to a pad on
     B.Cu under the strip, both route and connect, with no copper in the
     band (check_drc's census of it);
  4. check_drc grades a via in the strip, another net's track in a column and
     a finger's own track past its outer end as `keepout` rows
     (`finger_band` via / column / tail), each accepted `inherited-keepout`
     with the board itself as `--baseline`;
  5. the two nets of a pair whose fingers stand side by side: neither column of
     theirs is closed to the two together, every other net's is, and the via
     strip and both tails bind them as they bind each alone;
  6. a pair is looked for with both its lines out of another net's column. The
     map held off the pair's middle alone, half the pair's pitch too little:
     the search came by the shorter way, beside the strip, with one line in the
     first finger's column, the check behind it refused the pair, and the longer
     way that was free was never asked for;
  7. a pair laid as one keeps off the first 1.6 mm in front of another net's
     finger, but at a finger between its own two; no track runs under the strip
     on a layer without a finger, but a net's to its pad there; check_drc
     reports neither;
  8. a finger is entered at its inner end, not beside it: a net that comes from
     the side ran 2.3 mm down the gap and in at the finger's middle, which is as
     long. The gaps on both sides are closed to its own net alone, not to the two
     of a pair together; the runs that finish what is open do not hold it, and
     check_drc does not grade it. The passes that draw a track anew keep off the
     strip by what the router keeps, nothing past the track's own copper: with the
     run's clearance in place of that 0 the last look led no end that stands at a
     finger's rim to its middle.

    python3 tests/test_2022_finger_band.py
"""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'rust_router'))
sys.path.insert(0, TESTS_DIR)

import run_utils                                                 # noqa: E402
from kicad_parser import parse_kicad_pcb                         # noqa: E402

failures = []
# Fingers 1.5 x 6 mm (the fourth 1.5 x 4.6, its inner end in line), centred
# on the plug, ending at y = 18.6: 1.4 mm short of the bottom edge (y = 20).
PLUG_AT = (10.0, 15.6)
FINGER_X = (-3.75, -1.25, 1.25, 3.75)
FINGER_NETS = ('SIG', 'N2', 'N3', 'N4')
INNER, OUTER = 12.6, 18.6
SHORT_OUTER = 17.2

HEAD = '''(kicad_pcb
\t(version 20260206)
\t(generator "pcbnew")
\t(generator_version "10.0")
\t(general
\t\t(thickness 1.6)
\t\t(legacy_teardrops no)
\t)
\t(paper "A4")
\t(layers
\t\t(0 "F.Cu" signal)
\t\t(2 "B.Cu" signal)
\t\t(13 "F.Paste" user)
\t\t(1 "F.Mask" user)
\t\t(3 "B.Mask" user)
\t\t(5 "F.SilkS" user "F.Silkscreen")
\t\t(25 "Edge.Cuts" user)
\t\t(35 "F.Fab" user)
\t)
\t(setup
\t\t(pad_to_mask_clearance 0)
\t)
'''


def ok(label, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {label}{(': ' + detail) if detail else ''}")
    if not cond:
        failures.append(label)


def _ref(ref):
    return ('\t\t(property "Reference" "%s"\n\t\t\t(at 0 0 0)\n'
            '\t\t\t(layer "F.SilkS")\n\t\t\t(effects\n\t\t\t\t(font\n'
            '\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n\t\t\t)\n\t\t)\n' % ref)


def _plug(at=PLUG_AT, along=False):
    """J1: four strip fingers, `connect` pads, no model. `along` lays the
    strips flat along the bottom edge instead, side by side (the control)."""
    out = ['\t(footprint "Test:Plug"\n\t\t(layer "F.Cu")\n\t\t(at %g %g)\n' % at,
           _ref('J1'), '\t\t(attr exclude_from_pos_files board_only)\n']
    for i, (x, net) in enumerate(zip(FINGER_X, FINGER_NETS), 1):
        if along:
            pos, size = '%g 0' % (x * 2.0), '6 1.5'
        elif i == 4:   # the short presence finger: inner end in line
            pos, size = '%g %g' % (x, -0.7), '1.5 4.6'
        else:
            pos, size = '%g 0' % x, '1.5 6'
        out.append('\t\t(pad "%d" connect rect\n\t\t\t(at %s)\n\t\t\t(size %s)\n'
                   '\t\t\t(layers "F.Cu" "F.Mask")\n\t\t\t(net "%s")\n\t\t)\n'
                   % (i, pos, size, net))
    out.append('\t)\n')
    return ''.join(out)


def _pad(ref, x, y, net, layer='F.Cu'):
    mask = layer[0] + '.Mask'
    return ('\t(footprint ""\n\t\t(layer "%s")\n\t\t(at %g %g)\n' % (layer, x, y) + _ref(ref)
            + '\t\t(pad "1" smd rect\n\t\t\t(at 0 0)\n\t\t\t(size 1 1)\n'
            '\t\t\t(layers "%s" "%s")\n\t\t\t(net "%s")\n\t\t)\n\t)\n' % (layer, mask, net))


def _edge(x1, y1, x2, y2):
    return ('\t(gr_line\n\t\t(start %g %g)\n\t\t(end %g %g)\n'
            '\t\t(stroke\n\t\t\t(width 0.1)\n\t\t\t(type default)\n\t\t)\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n' % (x1, y1, x2, y2))


def _segment(x1, y1, x2, y2, layer, net):
    return ('\t(segment\n\t\t(start %g %g)\n\t\t(end %g %g)\n\t\t(width 0.25)\n'
            '\t\t(layer "%s")\n\t\t(net "%s")\n\t)\n' % (x1, y1, x2, y2, layer, net))


def _via(x, y, net):
    return ('\t(via\n\t\t(at %g %g)\n\t\t(size 0.6)\n\t\t(drill 0.3)\n'
            '\t\t(layers "F.Cu" "B.Cu")\n\t\t(net "%s")\n\t)\n' % (x, y, net))


def write_board(path, plug_at=PLUG_AT, along=False, extra=''):
    parts = [HEAD, _plug(plug_at, along),
             # SIG's partner beside the connector, near the edge: its shortest
             # path from finger 1 runs under the fingers' outer ends
             _pad('U1', 18.5, 19.2, 'SIG'),
             # N2's partner on B.Cu under the strip: it needs a via
             _pad('U2', 8.75, 19.2, 'N2', 'B.Cu'), extra]
    corners = [(0, 0), (30, 0), (30, 20), (0, 20)]
    for i in range(4):
        parts.append(_edge(*corners[i], *corners[(i + 1) % 4]))
    parts.append(')\n')
    with open(path, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write(''.join(parts))
    return run_utils.evidence(path, 'finger-band board')


def parse(path):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def bounds(poly):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return min(xs), min(ys), max(xs), max(ys)


def derive(tmp):
    print('1. derive on the plug')
    from net_keepouts import derive_finger_bands
    kos = derive_finger_bands(parse(write_board(os.path.join(tmp, 'derive.kicad_pcb'))))
    via = [k for k in kos if k['finger_band'] == 'via']
    cols = [k for k in kos if k['finger_band'] == 'column']
    tails = [k for k in kos if k['finger_band'] == 'tail']
    ok('one via region over the row, vias forbidden on every layer, tracks allowed',
       len(via) == 1 and not via[0]['vias_allowed'] and via[0]['tracks_allowed']
       and {'F.Cu', 'B.Cu'} <= set(via[0]['layers']), str([(k['name'], k['layers']) for k in via]))
    if via:
        x0, y0, x1, y1 = bounds(via[0]['polygon'])
        ok('the via region spans the row from the inner ends past the edge',
           abs(y0 - INNER) < 1e-6 and y1 > 20.0 and x0 < 6.25 - 0.75 and x1 > 13.75 + 0.75,
           str((x0, y0, x1, y1)))
    ok('a column per finger, tracks forbidden on F.Cu only',
       len(cols) == 4 and all(not k['tracks_allowed'] and k['layers'] == {'F.Cu'}
                              for k in cols), str(len(cols)))
    ok("each column binds every net but its finger's",
       all(FINGER_NETS[int(k['pad']) - 1] not in k['nets']
           and all(n in k['nets'] for n in FINGER_NETS if n != FINGER_NETS[int(k['pad']) - 1])
           for k in cols))
    by_pad = {k['pad']: k for k in tails}
    ok("a tail per finger, binding only its own net",
       len(tails) == 4 and all(k['nets'] == {FINGER_NETS[int(p) - 1]} for p, k in by_pad.items()))
    if '4' in by_pad and '1' in by_pad:
        ok("the short finger is in the row: its tail starts at its own outer end",
           abs(bounds(by_pad['4']['polygon'])[1] - SHORT_OUTER) < 1e-6
           and abs(bounds(by_pad['1']['polygon'])[1] - OUTER) < 1e-6,
           f"{bounds(by_pad['4']['polygon'])}, {bounds(by_pad['1']['polygon'])}")
    cx = sorted(bounds(k['polygon'])[0] for k in cols)
    ok('the columns tile the row, edge to edge at the midpoints between fingers',
       all(abs(b - a - 2.5) < 1e-6 for a, b in zip(cx, cx[1:])), str(cx))


def controls(tmp):
    print('2. controls')
    from net_keepouts import derive_finger_bands
    along = derive_finger_bands(parse(write_board(
        os.path.join(tmp, 'along.kicad_pcb'), plug_at=(15.0, 19.0), along=True)))
    ok('strips lying along the edge: no band', along == [], str(len(along)))
    inside = derive_finger_bands(parse(write_board(
        os.path.join(tmp, 'inside.kicad_pcb'), plug_at=(15.0, 8.0))))
    ok('the plug inside the board: no band', inside == [], str(len(inside)))


def band_rows(path, baseline=None):
    from check_drc import _finger_band_pass
    pcb = parse(path)
    violations, accepted = [], []
    base = parse(baseline) if baseline else None
    with contextlib.redirect_stdout(io.StringIO()):
        _finger_band_pass(pcb, list(pcb.board_info.copper_layers), None, base,
                          violations, accepted, 1e-6, True)
    return violations, accepted


def route(tmp):
    print('3. route.py keeps the strip clear')
    src = write_board(os.path.join(tmp, 'in.kicad_pcb'))
    out = os.path.join(tmp, 'out.kicad_pcb')
    run_utils.run_step([run_utils.tool('route.py'), src, out, '--nets', 'SIG', 'N2',
                        '--layers', 'F.Cu', 'B.Cu', '--clearance', '0.2',
                        '--track-width', '0.25', '--via-size', '0.6', '--via-drill', '0.3'],
                       outputs=[out])
    r = subprocess.run([sys.executable, '-X', 'utf8', run_utils.tool('check_connected.py'),
                        out, '--nets', 'SIG', 'N2'], capture_output=True, text=True,
                       env=run_utils.tool_env(), timeout=600)
    ok('SIG and N2 connect', r.returncode == 0 and 'ALL NETS FULLY CONNECTED' in r.stdout,
       r.stdout[-300:])
    pcb = parse(out)
    nets = {n.name: nid for nid, n in pcb.nets.items()}
    ok('N2 dropped a via (its pad is on B.Cu)',
       any(v.net_id == nets['N2'] for v in pcb.vias))
    rows, _acc = band_rows(out)
    ok('no copper in the band', rows == [],
       str([(r['area'], r['item'], r['net1']) for r in rows][:6]))


def grade(tmp):
    print('4. check_drc grades copper in the strip')
    bad = (_via(8.0, 17.0, 'N3')                              # a via in the strip
           + _segment(5.0, 11.0, 7.5, 16.0, 'F.Cu', 'N3')       # N3 into SIG's column
           + _segment(6.25, 18.0, 6.25, 19.5, 'F.Cu', 'SIG'))   # SIG past its outer end
    path = write_board(os.path.join(tmp, 'bad.kicad_pcb'), extra=bad)
    rows, _acc = band_rows(path)
    kinds = sorted({r['finger_band'] for r in rows})
    ok('a via, a column track and a tail track: one kind each',
       kinds == ['column', 'tail', 'via'],
       str([(r['area'], r['item'], r['net1']) for r in rows]))
    ok('the via is one row, not one per layer',
       sum(1 for r in rows if r['item'] == 'via') == 1)
    ok('every row is a keepout row', all(r['type'] == 'keepout' for r in rows))
    rows2, acc2 = band_rows(path, baseline=path)
    ok('with the board as --baseline every row is inherited',
       rows2 == [] and acc2 and all(a.get('accepted') == 'inherited-keepout' for a in acc2),
       f"{len(rows2)} violation(s), {len(acc2)} accepted")


def pair(tmp):
    print('5. a pair at its two fingers')
    from net_keepouts import _binding, derive_finger_bands
    pcb = parse(write_board(os.path.join(tmp, 'pair.kicad_pcb')))
    pcb._net_keepouts = derive_finger_bands(pcb)
    ids = {n.name: i for i, n in pcb.nets.items()}

    def bound(*names):
        its = [pcb._net_keepouts[i] for i in _binding(pcb, [ids[n] for n in names])]
        return {(k['finger_band'], k['pad']) for k in its if k['finger_band'] in ('column', 'tail')}
    both = bound('N2', 'N3')
    ok("neither column of the two is closed to them, every other finger's is",
       {p for b, p in both if b == 'column'} == {'1', '4'}, str(sorted(both)))
    ok('both tails bind them', {p for b, p in both if b == 'tail'} == {'2', '3'}, str(sorted(both)))
    ok("one of the two alone keeps off the other's column (control)",
       ('column', '3') in bound('N2') and ('column', '2') in bound('N3'), str((sorted(bound('N2')), sorted(bound('N3')))))


def both_lines(tmp):
    print('6. a pair beside the strip')
    # (the columns begin at x = 5.0; a pair 0.2 mm wide with a 0.2 mm gap reaches 0.3 mm to either side of its middle.
    # A wall across its way ends 0.1 mm too near the strip for it, and leaves it room at the other end, farther off)
    path = write_board(os.path.join(tmp, 'both.kicad_pcb'), extra=''.join(
        [_pad(ref, x, y, net) for ref, x, y, net in (('U3', 2.6, 5, 'A_P'), ('U4', 4.0, 5, 'A_N'),
                                                     ('U5', 2.6, 18.5, 'A_P'), ('U6', 4.0, 18.5, 'A_N'))]
        + [_segment(1.75, 15, 4.175, 15, 'F.Cu', 'N4')]))
    out, said = os.path.join(tmp, 'both_out.kicad_pcb'), os.path.join(tmp, 'both.json')
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_diff.py'), path, out,
                        '--nets', 'A_P', 'A_N', '--layers', 'F.Cu', '--track-width', '0.2', '--clearance', '0.2',
                        '--diff-pair-gap', '0.2', '--grid-step', '0.05', '--via-size', '0.5', '--via-drill', '0.3'],
                       capture_output=True, text=True, timeout=300)
    laid = [json.loads(l[len('JSON_SUMMARY:'):]).get('routed_diff_pairs') for l in r.stdout.splitlines() if l.startswith('JSON_SUMMARY:')]
    ok('the pair is laid as a pair, by the way that is free', laid[-1:] == [['A']], f'exit {r.returncode}, {laid}')
    if os.path.isfile(out):
        rows = [x for x in band_rows(out)[0] if x['net1'] in ('A_P', 'A_N')]
        ok("... with neither line in a finger's column", not rows, str(rows))
def wishes(tmp):
    print('7. a pair beside the fingers, and a track under them')
    import check_drc
    from grid_router import GridObstacleMap
    from net_keepouts import block, centerline_config, derive_finger_bands
    from routing_config import GridCoord, GridRouteConfig
    pcb = parse(write_board(os.path.join(tmp, 'wishes.kicad_pcb'), extra=''.join(
        _pad(ref, x, 5, net) for ref, x, net in (('U3', 3, 'A_P'), ('U4', 5, 'A_N'), ('U5', 20, 'N3')))))
    pcb._net_keepouts = derive_finger_bands(pcb)
    ids = {n.name: i for i, n in pcb.nets.items()}
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=0.2, clearance=0.2, diff_pair_gap=0.2, via_size=0.5,
                          via_drill=0.3, grid_step=0.05)

    def shut(names, x, y, layer=0):
        held = GridObstacleMap(2)
        block(held, pcb, [ids[n] for n in names], centerline_config(cfg) if len(names) > 1 else cfg)
        return held.is_blocked(*GridCoord(cfg.grid_step).to_grid(x, y), layer)
    a = ('A_P', 'A_N')                           # (its lines 0.2 mm either side of the middle, each 0.2 mm wide)
    ok("a pair keeps both its lines out of the strip's first column", (shut(a, 4.75, 14), shut(a, 4.65, 14)) == (True, False))
    ok("... and off the first 1.6 mm of a finger's way out", (shut(a, 6.25, 11.3), shut(a, 6.25, 10.6)) == (True, False))
    ok('... on the layer of the finger alone', not shut(a, 6.25, 12.0, 1))
    ok('one net alone may cross there', not shut(('A_P',), 6.25, 12.0))
    ok('a pair at its own two fingers is free there', not shut(('SIG', 'N2'), 7.5, 12.0))
    ok('... and past a finger that stands between them', not shut(('SIG', 'N3'), 8.75, 12.0))
    ok('no track runs under the strip', shut(('A_P',), 12.5, 15, 1) and shut(a, 12.5, 15, 1))
    ok("... but a net's to its pad there", not shut(('N2',), 12.5, 15, 1))
    ok('check_drc reports neither', {k['finger_band'] for k in check_drc.finger_band_areas(pcb)} == {'via', 'column', 'tail'})


def entry(tmp):
    print('8. a finger is entered at its inner end')
    from net_keepouts import _binding, attach, derive_finger_bands, handed_on
    for at in ((20, 8), (24, 11), (3, 9)):       # (N3's finger stands at x = 11.25, 1.5 mm wide, from y = 12.6)
        src, out = (os.path.join(tmp, f'entry{at[0]}{end}.kicad_pcb') for end in ('', '_out'))
        write_board(src, extra=_pad('U3', *at, 'N3'))
        run_utils.run_step([run_utils.tool('route.py'), src, out, '--nets', 'N3', '--layers', 'F.Cu', 'B.Cu', '--clearance', '0.2',
                            '--track-width', '0.25', '--via-size', '0.6', '--via-drill', '0.3'], outputs=[out])
        pcb = parse(out)
        its = [s for s in pcb.segments if pcb.nets[s.net_id].name == 'N3']
        beside = [(round(s.start_x + (s.end_x - s.start_x) * k / 100, 2), round(s.start_y + (s.end_y - s.start_y) * k / 100, 2)) for s in its for k in range(101)]
        beside = [p for p in beside if p[1] > INNER + 0.05 and abs(p[0] - 11.25) > 0.75]
        ok(f'from {at}: no track beside the finger', its and not beside, str(beside[:3]))
    pcb = parse(src)
    kos = derive_finger_bands(pcb)
    side = [k for k in kos if k['finger_band'] == 'side']
    ok('two gaps a finger, each closed to its own net on its own layer',
       len(side) == 8 and all(k['nets'] == {FINGER_NETS[int(k['pad']) - 1]} and k['layers'] == {'F.Cu'} and not k['tracks_allowed'] for k in side), str(len(side)))
    attach(pcb, kos)
    ids = {n.name: i for i, n in pcb.nets.items()}
    bound = lambda *names: sum(pcb._net_keepouts[i]['finger_band'] == 'side' for i in _binding(pcb, [ids[n] for n in names], pair=len(names) > 1))   # noqa: E731
    ok('they bind the net alone, not the two of a pair', (bound('N2'), bound('N2', 'N3')) == (2, 0), str((bound('N2'), bound('N2', 'N3'))))
    # (N3 comes from the side and goes down the finger at its rim, 0.025 mm of copper short of it)
    rim = [(20, 8, 16.35, 8), (16.35, 8, 11.85, 12.5), (11.85, 12.5, 11.85, 15)]
    src, out = (os.path.join(tmp, f'rim{end}.kicad_pcb') for end in ('', '_out'))
    write_board(src, extra=_pad('U3', 20, 8, 'N3') + ''.join(_segment(*s, 'F.Cu', 'N3') for s in rim))
    run_utils.run_step([run_utils.tool('pull_straight.py'), src, out], outputs=[out])
    pcb2 = parse(out)
    its = [s for s in pcb2.segments if pcb2.nets[s.net_id].name == 'N3']
    ends = [(s.start_x, s.start_y) for s in its] + [(s.end_x, s.end_y) for s in its]
    inside = [s for s in its if min(s.start_y, s.end_y) > INNER]
    ok('the last look ends it in the middle of the finger', any(abs(x - 11.25) < 0.05 and abs(y - 15.6) < 0.05 for x, y in ends)
       and all(abs(s.start_x - 11.25) < 0.05 and abs(s.end_x - 11.25) < 0.05 for s in inside), str([(s.start_x, s.start_y, s.end_x, s.end_y) for s in its]))
    ok('a wish: not handed on, not graded', not any(k['finger_band'] == 'side' for k in handed_on(pcb)) and band_rows(write_board(
        os.path.join(tmp, 'beside.kicad_pcb'), extra=_segment(12.3, 12.0, 12.3, 14.5, 'F.Cu', 'N3')))[0] == [])


def main():
    with tempfile.TemporaryDirectory() as tmp:
        derive(tmp)
        controls(tmp)
        route(tmp)
        grade(tmp)
        pair(tmp)
        both_lines(tmp)
        wishes(tmp)
        entry(tmp)
    if failures:
        print(f"FAIL: {len(failures)} check(s)")
        sys.exit(1)
    print('PASS')


if __name__ == '__main__':
    main()
