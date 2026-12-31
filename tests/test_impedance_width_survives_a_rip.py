#!/usr/bin/env python3
"""A net routed to an impedance keeps its widths in every later step that lays
it again, asked for or not.

`route.py --nets RF --impedance 50` draws RF at the width 50 ohms ask on each
layer and records the ohms in the project (net_impedance). A later step reads
the record and draws RF so again -- but it did that for the nets of its own
--nets alone, and never narrower than its --track-width. So

  * a step that ripped RF only to make room for another net laid it back at
    that width, 0.2 mm where 0.1334 had stood, and said nothing;
  * so did the plane step and the closing repair of a route step, which name
    the ripped net but at the step's --track-width;
  * a closing lap of an --impedance step drew every net it took at the step's
    ohms, one it had ripped as well, and recorded them for that net.

The rule: a stored impedance sizes the net's tracks in every call that lays
them, and --track-width the nets that have none. A run solves the widths once
and hands them to the runs nested in it.

1. The command line and the plugin's call: RF, ripped for S, comes back at its
   width, the step says whose widths it holds, check_impedance reads 50 ohms.
2. What each layer is drawn at: the layer's own width, not one for all; beside
   an --impedance the step itself asks for S; a declare-only record (#1630)
   and a stackup that solves nothing size no net, nor does a record the net's
   tracks were never drawn by: a supply at its --power-nets-widths, copper
   that lies wider than the ohms ask.
3. The plane step, and the closing repair of a route step, rip RF to tap a pad
   it has boxed in.
4. A closing lap of a step with --impedance: a net it takes besides the step's
   own keeps what it has, 40 ohms or none, and gets no record of the step's.

Run:
    python3 tests/test_impedance_width_survives_a_rip.py
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS_DIR)

from run_utils import check as run_check, evidence, tool           # noqa: E402
from test_659_art_terminals import HEAD, _edge, _fp                # noqa: E402
import protected_nets                                              # noqa: E402
import route                                                       # noqa: E402
from kicad_parser import parse_kicad_pcb                           # noqa: E402

FAILS = []
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']
PY = [sys.executable, '-X', 'utf8']


def check(name, cond, detail=''):
    print(f"  {'PASS' if cond else 'FAIL'}: {name}" + (f"   [{str(detail)[:500]}]" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


# ---------------------------------------------------------------- the boards
def _head(core=True):
    """a four-layer board, 0.08 mm from each outer layer to the next"""
    def copper(name):
        return f'(layer "{name}" (type "copper") (thickness 0.035))'

    def sheet(n, mm, kind):
        return (f'(layer "dielectric {n}" (type "{kind}") (thickness {mm}) (material "FR4") '
                f'(epsilon_r 4.3) (loss_tangent 0.02))') if core else ''
    stack = (copper('F.Cu') + sheet(1, 0.08, 'prepreg') + copper('In1.Cu') + sheet(2, 1.2, 'core')
             + copper('In2.Cu') + sheet(3, 0.08, 'prepreg') + copper('B.Cu'))
    return HEAD.replace('\t\t(2 "B.Cu" signal)', '\t\t(4 "In1.Cu" signal)\n\t\t(6 "In2.Cu" signal)\n\t\t(2 "B.Cu" signal)'
                        ).replace('(setup', '(setup\n(stackup ' + stack + ')')


def track(net, points, width, uid, lock=''):
    return ''.join(f'\t(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width {width}) {lock}(layer "F.Cu") '
                   f'(net "{net}") (uuid "{uid}{i}"))\n' for i, (a, b) in enumerate(zip(points, points[1:])))


def square(x, y, r):
    return [(x - r, y - r), (x + r, y - r), (x + r, y + r), (x - r, y + r), (x - r, y - r)]


#: RF from edge to edge, S from one side of it to the other
ACROSS = _fp('R1', 0.8, 5, 'RF') + _fp('R2', 29.2, 5, 'RF') + _fp('R3', 15, 3.2, 'S') + _fp('R4', 15, 12, 'S')


def laid(width):
    return track('RF', [(0.8, 5), (29.2, 5)], width, 'rf')


def board(work, name, parts=ACROSS, records=None, core=True, power=None):
    c = [(0, 0), (30, 0), (30, 20), (0, 20)]
    p = os.path.join(work, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write(_head(core) + parts + ''.join(_edge(*c[i], *c[(i + 1) % 4]) for i in range(4)) + ')\n')
    with open(p[:-3] + 'pro', 'w', encoding='utf-8') as fh:
        json.dump({'board': {'design_settings': {'rules': {}}},
                   'kicad_routing_tools': {'net_impedance': records or {}, 'power_widths': power or {}}}, fh)
    return p


def spec(ohms, **more):
    return {'ohms': float(ohms), 'differential': False, 'coplanar_gap': 0.0, 'applied': True, **more}


# ------------------------------------------------------------ what is laid
def widths(segments, nets, name='RF'):
    ids = {i for i, n in nets.items() if n.name == name}
    return sorted({(s.layer, round(s.width, 4)) for s in segments if s.net_id in ids})


def shipped(p, name='RF'):
    b = parse_kicad_pcb(evidence(p))
    return widths(b.segments, b.nets, name)


def call(p, nets, out='', **kw):
    """batch_route as the plugin calls it, or as the command line does where OUT is given: (its change-set, the board, the log)"""
    pcb, log = None if out else parse_kicad_pcb(p), io.StringIO()
    with contextlib.redirect_stdout(log):
        got = route.batch_route(p, out, nets, **{'layers': LAYERS, 'clearance': 0.15, 'track_width': 0.2,
                                                 **({} if out else {'pcb_data': pcb, 'return_results': True}), **kw})
    return (got[3] if not out else None), pcb, log.getvalue()


def new_widths(rd, pcb, name='RF'):
    return widths([s for r in rd['results'] for s in r['new_segments']], pcb.nets, name)


def asked(p, nets, **kw):
    """{net: {layer: mm}}: what the main pass is told to draw each net at"""
    seen, was = {}, route.route_single_ended_nets

    def spy(state, *a, **k):
        seen.update({n.name: {l: round(state.config.get_net_track_width(i, l), 4) for l in LAYERS}
                     for i, n in state.pcb_data.nets.items() if n.name in ('RF', 'S')})
        return was(state, *a, **k)
    route.route_single_ended_nets = spy
    try:
        call(p, nets, **kw)
    finally:
        route.route_single_ended_nets = was
    return seen


# ---------------------------------------------------------------- the checks
def test_ripped(work):
    print('RF at 50 ohms is ripped for S:')
    mid, out = (os.path.join(work, n + '.kicad_pcb') for n in ('mid', 'out'))
    cli = PY + [tool('route.py')]
    run_check(cli + [board(work, 'given'), mid, '--nets', 'RF', '--impedance', '50', '--clearance', '0.15'], accept=True)
    was = shipped(mid)
    check('the first step draws it at the width of its layer', was and all(w < 0.14 for _l, w in was), was)
    r = run_check(cli + [mid, out, '--nets', 'S', '--layers', 'F.Cu', '--clearance', '0.15', '--track-width', '0.2'], accept=True)
    check('the second step rips it', 'Ripped RF' in r.stdout and 'Re-routing ripped net RF' in r.stdout, r.stdout[-600:])
    check('and lays it back at the same width', shipped(out) == was, shipped(out))
    check('S is at the --track-width', shipped(out, 'S') == [('F.Cu', 0.2)], shipped(out, 'S'))
    check('the step says whose widths it holds',
          re.search(r'Reapplying stored 50 ohm .* to 1 net\(s\) .*1 of them outside --nets', r.stdout), r.stdout[:1500])
    # (its exit code grades the return path, and this board has no plane)
    c = subprocess.run(PY + [tool('check_impedance.py'), out], capture_output=True, text=True, encoding='utf-8')
    row = re.search(r'^\s*RF\s+50\.0\s+([\d.]+)\s.*$', c.stdout, re.M)
    check('check_impedance reads it at 50 ohms', row and abs(float(row[1]) - 50) < 1 and 'OFF TARGET' not in row[0],
          row[0] if row else c.stdout[-600:] + c.stderr[-300:])
    rd, pcb, log = call(mid, ['S'], layers=['F.Cu'])
    check('the plugin\'s call lays it back so too', 'Ripped RF' in log and new_widths(rd, pcb) == was, new_widths(rd, pcb))
    rd, pcb, _log = call(mid, ['RF'], force_reroute=True)
    check('named in --nets, it is not held at the --track-width', new_widths(rd, pcb) == was, new_widths(rd, pcb))


def test_each_layer(work):
    print('What each layer is drawn at:')
    kept = asked(board(work, 'fifty', ACROSS + laid(0.1334), {'RF': spec(50)}), ['S'])
    check('50 ohms: outside 0.1334, inside 0.0893, though the step asks 0.2',
          kept['RF'] == {'F.Cu': 0.1334, 'In1.Cu': 0.0893, 'In2.Cu': 0.0893, 'B.Cu': 0.1334}, kept['RF'])
    check('...S at the step\'s', set(kept['S'].values()) == {0.2}, kept['S'])
    wide = asked(board(work, 'thirty', ACROSS + laid(0.311), {'RF': spec(30)}), ['S'], track_width=0.15)
    check('30 ohms, wider than the step\'s: each layer its own, not the one it lies at on all',
          wide['RF'] == {'F.Cu': 0.311, 'In1.Cu': 0.2168, 'In2.Cu': 0.2168, 'B.Cu': 0.311}, wide['RF'])
    both = asked(board(work, 'both', ACROSS + laid(0.1334), {'RF': spec(50)}), ['S'], impedance=40.0, track_width_from_class=True)
    check('a step with an --impedance for S: RF keeps its own', both['RF'] == kept['RF'] and both['S']['F.Cu'] == 0.1986, both)
    said = asked(board(work, 'said', ACROSS + laid(0.3), {'RF': spec(50, applied=False, declare_only=True)}), ['S'])
    check('a declare-only record sizes nothing: RF keeps the width it lies at', set(said['RF'].values()) == {0.3}, said['RF'])
    supply = asked(board(work, 'supply', ACROSS + laid(0.5), {'RF': spec(50)}, power={'RF': 0.5}), ['RF'], force_reroute=True)
    check('nor one of a net drawn at a power width, named and laid anew', set(supply['RF'].values()) == {0.5}, supply['RF'])
    older = asked(board(work, 'older', ACROSS + laid(0.4), {'RF': spec(50)}), ['S'])
    check('nor one of a net that lies wider than it asks', set(older['RF'].values()) == {0.4}, older['RF'])
    none = asked(board(work, 'none', ACROSS + laid(0.25), {'RF': spec(50, applied=False)}, core=False), ['S'])
    check('nor does one whose stackup solves no width', set(none['RF'].values()) == {0.25}, none['RF'])


def boxed_in(net='RF', width=0.1334):
    """A VCC pad on F.Cu ringed by NET's track, a VCC pour on B.Cu, and a VCC part with a hole"""
    ring = square(20, 12, 0.95)
    zone = ('\t(zone (net "VCC") (layer "B.Cu") (uuid "zv") (hatch edge 0.5) (connect_pads (clearance 0.25)) (min_thickness 0.2) '
            '(fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts (xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19))))\n')
    hole = ('\t(footprint "g:P" (layer "F.Cu") (uuid "tht") (at 4 15)\n\t\t(property "Reference" "J1" (at 0 0) (layer "F.SilkS"))\n'
            '\t\t(pad "1" thru_hole circle (at 0 0) (size 1.6 1.6) (drill 0.8) (layers "*.Cu" "*.Mask") (net "VCC"))\n\t)\n')
    return (_fp('G1', 20, 12, 'VCC') + hole + _fp('P1', 25, 17, net) + _fp('P2', 27, 17, net)
            + track(net, ring, width, 'k') + track(net, [ring[2], (25, 17), (27, 17)], width, 'm') + zone)


def test_plane_step(work):
    print('RF is ripped to tap a pad it has boxed in:')
    p = board(work, 'boxed', boxed_in(), {'RF': spec(50)})
    env = {**os.environ, 'KICAD_RIP_PREEXISTING': '0', 'KICAD_PLAN_TOGETHER': '0'}     # (not by the main pass before it)
    same = ['--nets', 'VCC', '--same-net-pad-clearance', '0.2', '--track-width', '0.2', '--clearance', '0.15']
    for name, more in (('repair_planes.py', ['--plane-layers', 'B.Cu', '--rip-blocker-nets']), ('route.py', [])):
        out = os.path.join(work, 'tapped_' + name[:-3] + '.kicad_pcb')
        r = run_check(PY + [tool(name), p, out, *same, *more], accept=True, env=env)
        check(f'{name} rips it for the tap', 'blocked by RF - ripping' in r.stdout, r.stdout[-600:])
        check('...and lays it back at the width of its record', shipped(out) == [('F.Cu', 0.1334)], shipped(out))


def test_closing_lap(work):
    """T's pad is ringed by locked copper, so the step leaves it open and laps begin. The lap here takes Q too, as it takes
    a net that a lap ripped and could not lay again."""
    print('A closing lap of a step at 50 ohms takes Q as well:')
    parts = (ACROSS + _fp('R5', 5, 15, 'T') + _fp('R6', 25, 15, 'T') + _fp('R7', 10, 18, 'Q') + _fp('R8', 20, 18, 'Q')
             + track('W', square(5, 15, 1), 0.3, 'w', '(locked yes) '))
    real = route.batch_route
    for q, record, want in (('no impedance', {}, 0.2), ('40 ohms', {'Q': spec(40)}, 0.1986)):
        for front in ('the command line', 'the plugin'):
            laps, out = [], '' if front == 'the plugin' else os.path.join(work, f'lap{len(record)}.kicad_pcb')

            def lap(inp, outp, names, **k):
                laps.append(names)
                return real(inp, outp, list(dict.fromkeys([*names, 'Q'])), **k)
            route.batch_route = lap
            protected_nets.consume_impedance_specs()                # (what a check above declared and nobody wrote)
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    p = board(work, f'lap_in{len(record)}', parts, record)
                    pcb = None if out else parse_kicad_pcb(p)
                    got = real(p, out, ['RF', 'T'], layers=LAYERS, layer_costs=[1, -1, -1, -1], clearance=0.15,
                               track_width=0.2, track_width_from_class=True, impedance=50.0,
                               **({} if out else {'pcb_data': pcb, 'return_results': True}))
            finally:
                route.batch_route = real
            noted = protected_nets.consume_impedance_specs()
            q_w, rf_w = ((shipped(out, 'Q'), shipped(out)) if out else
                         (new_widths(got[3], pcb, 'Q'), new_widths(got[3], pcb)))
            check(f'{front}: a lap ran, and RF is at 50 ohms', laps and rf_w == [('F.Cu', 0.1334)], (laps, rf_w))
            check(f'...Q, of {q}, at {want}', q_w == [('F.Cu', want)], q_w)
            check('...and only RF and T are recorded at 50 ohms', sorted(noted) == ['RF', 'T'], sorted(noted))


def main():
    for test in (test_ripped, test_each_layer, test_plane_step, test_closing_lap):
        with tempfile.TemporaryDirectory() as work:
            test(work)
    print('FAILED: ' + ', '.join(FAILS) if FAILS else 'OK')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
