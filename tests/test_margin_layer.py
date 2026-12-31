#!/usr/bin/env python3
"""Copper keeps off a line on the Margin layer as KiCad asks it to (margin_layer).

  python3 tests/test_margin_layer.py

KiCad holds copper off what is drawn there by the distance to the board's edge, the line's stroke counted; we read no such line, and tracks ran across it.
The board: 30 by 20 mm, a line of 0.2 mm stroke across the middle but for 4 mm at the top, a circle round nothing; net A has a pad on either side of the line, B
both on one side with the circle between them, IN one pad inside a second circle.

1. route.py: A goes round the end of the line and B round the circle, each as far off as the project's 0.5 mm asks; IN comes into its circle by a track, no via of any
   net stands across a line; nothing is open and check_drc has nothing to say. Without the lines A and B go straight.
2. check_drc names a track and a via that lie too near, by how much, and not one a hair farther off; the project's 0 or its check turned off: none. KiCad's own check
   names the same, where it is installed.
3. of a project that says nothing the distance is that of our own rule beside it (0.2 mm)."""
import contextlib
import io
import json
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
from kicad_oracle import find_kicad_cli  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
import margin_layer  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- got {got}' if not ok and got != '' else ''))


NETS = ['', 'A', 'B', 'IN']
PADS = [('A', 5, 5), ('A', 5, 15), ('B', 15, 15), ('B', 27, 15), ('IN', 22, 5), ('IN', 14, 6)]
LINE = '\t(gr_line (start 4 10) (end 30 10) (stroke (width 0.2) (type default)) (layer "Margin"))\n'
RINGS = ''.join(f'\t(gr_circle (center {x} {y}) (end {x + r} {y}) (stroke (width 0.2) (type default)) (fill none) (layer "Margin"))\n' for x, y, r in ((21, 15, 1.5), (22, 5, 2.5)))


def write(path, drawn=LINE + RINGS, copper='', edge=0.5, severity='error'):
    parts = ''.join(f'''\t(footprint "t:p" (layer "F.Cu") (at {x} {y})
\t\t(property "Reference" "P{k}" (at 0 0 0) (layer "F.SilkS"))
\t\t(attr smd)
\t\t(pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu") (net {NETS.index(n)} "{n}")))\n''' for k, (n, x, y) in enumerate(PADS))
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6))\n\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user) (27 "Margin" user))\n'
                + ''.join(f'\t(net {i} "{n}")\n' for i, n in enumerate(NETS))
                + '\t(gr_rect (start 0 0) (end 30 20) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts"))\n' + drawn + parts + copper + ')\n')
    rules = {'min_clearance': 0.15, 'min_track_width': 0.2, 'min_via_diameter': 0.6, 'min_through_hole_diameter': 0.3, **({} if edge is None else {'min_copper_edge_clearance': edge})}
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': rules, 'rule_severities': {'copper_edge_clearance': severity}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.15, 'track_width': 0.2, 'via_diameter': 0.6, 'via_drill': 0.3}]}}, f)
    return path


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def kicads(path):
    """[(the net, 'Track' or 'Via')] KiCad names against the layer, None without KiCad"""
    cli, out = find_kicad_cli(warn=False), path + '.json'
    if not cli:
        return None
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-all', '-o', out, path], capture_output=True)
    its = [v['items'] for v in json.load(open(out, encoding='utf-8'))['violations'] if v['type'] == 'copper_edge_clearance' and any('Margin' in i['description'] for i in v['items'])]
    return sorted((i['description'].split('[')[1].split(']')[0], i['description'].split()[0]) for its_ in its for i in its_ if 'Margin' not in i['description'])


def ours(path):
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_drc.py'), path, '--clearance', '0.15', '--clearance-margin', '0'], capture_output=True, text=True, encoding='utf-8')
    return r.stdout.count('a line on the Margin layer'), r.stdout + r.stderr


def length(p, net):
    return sum(math.dist((s.start_x, s.start_y), (s.end_x, s.end_y)) for s in p.segments if s.net_id == NETS.index(net))


with tempfile.TemporaryDirectory() as tmp:
    env, got = {k: v for k, v in os.environ.items() if not k.startswith('KICAD_')}, {}
    for tag, drawn in (('lines', LINE + RINGS), ('none', '')):
        src, out = write(os.path.join(tmp, tag + '.kicad_pcb'), drawn), os.path.join(tmp, tag, 'o.kicad_pcb')
        os.makedirs(os.path.dirname(out))
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), src, out, '--nets', *NETS[1:]], capture_output=True, text=True, encoding='utf-8', env=env)
        got[tag] = read(out) if os.path.exists(out) else None
        if got[tag] is None:
            print(r.stdout[-2500:] + r.stderr[-1500:])
        elif tag == 'lines':
            open_ = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'check_connected.py'), out], capture_output=True, text=True, encoding='utf-8').returncode
            left, by = margin_layer.rows(got[tag], got[tag].segments, got[tag].vias), kicads(out)
    p, q = got['lines'], got['none']
    check('1. A round the end of the line, B round its circle, and both straight without them', length(q, 'A') < 10.5 and length(p, 'A') > 11 and length(q, 'B') < 12.5 and length(p, 'B') > 12.6,
          [round(length(b, n), 1) for b in (p, q) for n in 'AB'])
    check('1. each as far off as the project asks: what is left is the track of the net whose pad lies in a circle', {(p.nets[c.net_id].name, kind) for c, kind, _s in left} == {('IN', 'segment')} and open_ == 0, (left, open_))
    check('1. ...as KiCad has it', by is None or set(by) == {('IN', 'Track')}, by)

    # ---- 2
    seg, via = '\t(segment (start {0} {1}) (end {2} {1}) (width 0.2) (layer "F.Cu") (net 2))\n', '\t(via (at {} {}) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))\n'
    # (the line's stroke ends at 9.9; 0.5 mm off it and half a track's width: 9.3; a via's: 9.1)
    copper = seg.format(6, 9.31, 9) + seg.format(10, 9.29, 13) + via.format(20.05, 9.11) + via.format(25, 9.09)
    f = write(os.path.join(tmp, 'near.kicad_pcb'), LINE, copper)
    b = read(f)
    rows = [(kind, round(short, 3)) for _c, kind, short in margin_layer.rows(b, b.segments, b.vias)]
    n, said = ours(f)
    check('2. a track and a via too near by 0.01 mm are named, and not those 0.01 mm farther off', rows == [('segment', 0.01), ('via', 0.01)] and n == 2, (rows, n, said[-700:]))
    k = kicads(f)
    check('2. ...as KiCad has it', k is None or k == [('A', 'Via'), ('B', 'Track')], k)
    for why, how in (("the project's 0", dict(edge=0)), ('the check turned off', dict(severity='ignore'))):
        f = write(os.path.join(tmp, 'off.kicad_pcb'), LINE, copper, **how)
        b = read(f)
        check(f'2. {why}: none, and nothing kept free', margin_layer.rows(b, b.segments, b.vias) == [] == margin_layer.keepouts(b) and ours(f)[0] == 0, margin_layer.rows(b, b.segments, b.vias))

    # ---- 3
    b = read(write(os.path.join(tmp, 'silent.kicad_pcb'), LINE, copper, edge=None))
    check('3. a project that says nothing: 0.2 mm', abs(margin_layer.asked(b) - 0.2) < 1e-9 and not margin_layer.rows(b, b.segments, b.vias), margin_layer.asked(b))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
