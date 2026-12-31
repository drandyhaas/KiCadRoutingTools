#!/usr/bin/env python3
"""Each row part off a ball array is a bus of its own (awx/route_bus.py bus_plan).

  python3 tests/test_622_bus_a_part.py

An array and three two-row connectors off its east face, 9, 5 and 3 nets to them: the first two are two buses, the larger
first; the third is the router's, with fewer nets than a bus beside another has. With 5 and 3 nets alone there is none.
A connector right beside the balls its pads belong to is none either: no lane fits between the two.
"""
import contextlib
import io
import os
import sys
import tempfile

try:
    import ortools  # noqa: F401  (the group's ends import CP-SAT)
except ImportError as exc:
    print('SKIP: needs ortools (%s)' % exc)
    sys.exit(77)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import route_bus as rb  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]
N, PITCH, ROWS, RP = 8, 0.8, 12, 0.4


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'))


def board(counts, at=None):
    """the array U1 and a connector Jk for each of `counts`, that many nets to it (at that place)"""
    names, ball_net, parts, r = [], {}, [], 0
    for k, n in enumerate(counts):
        its = {}
        for i in range(n):
            nm = f'N{k}_{i}'
            names.append(nm)
            ball_net[(N - 1 - r // N, r % N)] = nm
            its[i + 1] = nm
            r += 1
        parts.append(its)
    for c, q in ((c, q) for c in (3, 4) for q in (3, 4)):          # (a ball array's core: its supplies)
        ball_net[(c, q)] = ('GND', 'VCC')[q % 2]
    names += ['GND', 'VCC']
    num = {nm: i + 1 for i, nm in enumerate(names)}
    net = lambda nm: f'(net {num[nm]} "{nm}")' if nm else ''                 # noqa: E731
    fp = lambda ref, x, y, pads: (f'  (footprint "t:{ref}" (layer "F.Cu") (uuid "{ref}-0") (at {x} {y})\n'        # noqa: E731
                                  f'    (property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS") (uuid "{ref}-1"))\n{pads}\n  )')
    balls = '\n'.join(f'    (pad "{chr(65 + q)}{c + 1}" smd circle (at {(c - (N - 1) / 2) * PITCH:.3f} {(q - (N - 1) / 2) * PITCH:.3f}) (size 0.4 0.4) '
                      f'(layers "F.Cu") {net(ball_net.get((c, q)))})' for q in range(N) for c in range(N))
    out = [fp('U1', 20, 25, balls)]
    for k, its in enumerate(parts):
        pads = '\n'.join(f'    (pad "{i + 1 + ROWS * row}" smd rect (at {(-1, 1)[row] * 1.4:.3f} {(i - (ROWS - 1) / 2) * RP:.3f}) (size 0.8 0.2) (layers "F.Cu") '
                         f'{net(its.get(i + 1) if row == 0 else None)})' for row in (0, 1) for i in range(ROWS))
        out.append(fp(f'J{k + 1}', *(at or (34, 13 + 12 * k)), pads))
    return '\n'.join(['(kicad_pcb (version 20240108) (generator "t")', '  (general (thickness 1.6))',
                      '  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))',
                      '  (net 0 "")', *(f'  (net {i} "{nm}")' for nm, i in num.items()), *out,
                      '  (gr_rect (start 0 0) (end 45 50) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts") (uuid "e-0"))', ')'])


def plan(counts, at=None):
    with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        p = os.path.join(d, 'b.kicad_pcb')
        with open(p, 'w', encoding='utf-8') as f:
            f.write(board(counts, at))
        return rb.bus_plan(parse_kicad_pcb(p), rb.resolve_rules(p, track_width=0.1, clearance_ceiling=0.1, via_size=0.45, via_drill=0.2))


got = plan((9, 5, 3))
check('two row parts off one face are two buses, the larger first', [(b['src'], b['dest'], b['nets']) for b in got['buses']] == [('U1', 'J1', 9), ('U1', 'J2', 5)],
      [(b['src'], b['dest'], b['nets']) for b in got['buses']])
check('...and one with fewer nets than a bus beside another has is the router\'s', [b['dest'] for b in got['left'] if b['src'] == 'U1'] in (['J3'], []), got['left'])
got = plan((5, 3))
check('where none has a bus\'s nets there is none', not got['buses'], got['buses'])
for x, bus in ((34, True), (26, False)):
    got = plan((9,), (x, 25))
    check(f'a row {x - 1.4 - 22.8:.1f} mm beside the array: {"a bus" if bus else "none, and why is said"}', bool(got['buses']) == bus and (bus or 'beside its balls' in got['left'][0]['why']), got)
print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
