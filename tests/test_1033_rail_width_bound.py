#!/usr/bin/env python3
"""What binds a track while its net routes binds the last width pass too (rail_widths.widen_rails, route.py's
_late_rail_widths): one case for each kind, through route.py on a board with nothing left to route.

  python3 tests/test_1033_rail_width_bound.py

The pass asked its keep-out gate about the board it had parsed back from the written file, and that board does not know
the run's net-bound keep-outs: a ground track was widened into the band between an edge connector's contact fingers. The
router and check_drc hold those bands, KiCad does not know them. Other questions the smoothing pass asks before it moves
copper were not asked at all. Both now ask one function, pcb_modification.track_clears_fn.

In every case a thin track of the power net RAIL, asked for 0.3 mm, lies where 0.1 mm keeps the rule and 0.3 mm breaks
it. It must stay narrow there; CONTROL: the same board without the rule, or with the thing out of reach, is drawn wide.

1. an edge connector's finger band (net_keepouts.derive_finger_bands), graded by check_drc;
2. a `disallow track` rule on a named area that binds RAIL (derive_area_keepouts); CONTROL: it binds another net;
3. a clearance rule against one part (derive_part_clearance_keepouts);
4. an edge_clearance rule that binds RAIL (edge_floors);
5. a track-to-track clearance rule;
6. a hole_clearance rule against another net's via;
7. a non-plated hole on a board that declares no copper-to-hole floor;
8. a non-plated slot, which is board edge;
9. a keep-away rule: no more track in the other net's band than before;
10. a guarded pour (config.pour_barriers) and a user-drawn keep-out, asked of the core;
11. the smoothing pass and the width pass ask the same function.
"""
import contextlib
import copy
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import check, evidence  # noqa: E402
from synth import RoutingBoard  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

PY = [sys.executable, '-X', 'utf8']
WANT, THIN = 0.3, 0.1
fails = []
td_ = tempfile.TemporaryDirectory()
td = td_.name


def ok(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


def parsed(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(evidence(path))


def rail(y=10.0, x0=5.0, x1=15.0):
    b = RoutingBoard(w=40, h=30)
    b.pad('J1', x0, y, 'RAIL', sx=0.5, sy=0.5)
    b.pad('U1', x1, y, 'RAIL', sx=0.5, sy=0.5)
    b.seg(x0, y, x1, y, 'RAIL', w=THIN)
    return b


def routed(name, text, dru=None, edge=0.2, more=(), nets=('RAIL',)):
    """(the narrowest and the widest track of RAIL after route.py, check_drc's rows by type)"""
    src, out, js = (os.path.join(td, name + e) for e in ('.kicad_pcb', '_out.kicad_pcb', '_drc.json'))
    with open(src, 'w', encoding='utf-8') as f:
        f.write(text)
    with open(src[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': dict(min_clearance=0.1, min_track_width=0.1,
                                                               min_copper_edge_clearance=edge)}}}, f)
    if dru:
        with open(src[:-10] + '.kicad_dru', 'w', encoding='utf-8') as f:
            f.write('(version 1)\n' + dru)
    check(PY + [os.path.join(ROOT, 'py_router', 'route.py'), src, out, '--nets', *nets, '--track-width', str(THIN),
                '--clearance', '0.1', '--power-nets', 'RAIL', '--power-nets-widths', str(WANT), *more], accept=True)
    w = sorted(round(s.width, 4) for s in parsed(out).segments if parsed(out).nets[s.net_id].name == 'RAIL')
    import subprocess
    subprocess.run(PY + [os.path.join(ROOT, 'py_router', 'check_drc.py'), out, '--clearance', '0.1', '--json', js],
                   capture_output=True, text=True)
    with open(evidence(js), encoding='utf-8') as f:
        return w[0], w[-1], json.load(f).get('by_type') or {}


def case(n, what, bound, free, graded=True):
    """`bound` and `free`: routed's keywords with the rule in reach, and without"""
    lo, hi, rows = routed(f'c{n}', **bound)
    lo0, _hi, _rows = routed(f'c{n}_free', **free)
    ok(lo < WANT and (not graded or not rows), f'{n}. {what}: {lo:g} mm at the narrowest, check_drc {rows}')
    ok(lo0 == WANT, f'{n}. CONTROL: {lo0:g} mm without it')


# ---- 1: the plug of the finger-band test, RAIL the net of its second finger
import test_2022_finger_band as fb  # noqa: E402


def fingers(x):
    """RAIL comes down its own finger's column at x, the column's border at 10; at 8.75 it is in the middle"""
    fb.FINGER_NETS = ('SIG', 'RAIL', 'N3', 'N4')
    path = os.path.join(td, 'plug.kicad_pcb')
    # (a small pad where the track turns: no pass draws the corner shorter)
    fb.write_board(path, extra=fb._pad('J9', x, 4, 'RAIL')
                   + fb._pad('Q9', x, 15, 'RAIL').replace('(size 1 1)', '(size 0.3 0.3)')
                   + ''.join(fb._segment(*s, 'F.Cu', 'RAIL').replace('(width 0.25)', f'(width {THIN})')
                             for s in ((x, 4, x, 15.0), (x, 15.0, 8.75, 15.0))))
    with open(path, encoding='utf-8') as f:
        return f.read()


case(1, 'a contact finger\'s column', dict(text=fingers(9.9)), dict(text=fingers(8.75)))

# (and where a net is still to be routed: the pass runs at the end of the whole step then)
MORE = fb._pad('J8', 20, 4, 'NEW') + fb._pad('U8', 26, 4, 'NEW')
lo, _hi, rows = routed('c1_new', fingers(9.9).rstrip().rstrip(')') + MORE + ')\n', nets=('RAIL', 'NEW'))
q = parsed(os.path.join(td, 'c1_new_out.kicad_pcb'))
ok(lo < WANT and not rows and any(q.nets[s.net_id].name == 'NEW' for s in q.segments),
   f'1. ...and at the end of a step that routes another net: {lo:g} mm, check_drc {rows}')

# ---- 2, 3, 4, 5, 6: the board's own rules
AREA = ('  (zone (net 0) (net_name "") (layer "F.Cu") (uuid "synth-area") (name "CORRIDOR") (hatch edge 0.5)\n'
        '    (connect_pads (clearance 0)) (min_thickness 0.25)\n'
        '    (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints allowed))\n'
        '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
        '    (polygon (pts (xy 8 10.1) (xy 12 10.1) (xy 12 15) (xy 8 15))))')
b = rail()
b.items.append(AREA)
ban = '(rule "corridor" (constraint disallow track) (condition "A.intersectsArea(\'CORRIDOR\') && A.NetName == \'%s\'"))'
case(2, 'an area that is closed to its net', dict(text=b.text(), dru=ban % 'RAIL'), dict(text=b.text(), dru=ban % 'X'))

b = rail()
b.pad('C12', 10, 10.85, 'SIG', sx=0.5, sy=0.5)
part = '(rule "part" (constraint clearance (min 0.5mm)) (condition "A.NetName == \'RAIL\' && B.Reference == \'%s\'"))'
case(3, 'a part with a clearance rule of its own', dict(text=b.text(), dru=part % 'C12'),
     dict(text=b.text(), dru=part % 'C99'))

b = rail(y=0.6)
edge = '(rule "edge" (constraint edge_clearance (min 0.5mm)) (condition "A.NetName == \'%s\'"))'
case(4, 'an edge clearance of its own', dict(text=b.text(), dru=edge % 'RAIL'), dict(text=b.text(), dru=edge % 'X'))

b = rail()
b.seg(5, 10.45, 15, 10.45, 'SIG', w=THIN)
pair = '(rule "tracks" (constraint clearance (min 0.3mm)) (condition "A.Type == \'track\' && B.Type == \'track\'"))'
case(5, 'a clearance between tracks', dict(text=b.text(), dru=pair), dict(text=b.text()))

b = rail()
b.via(10, 10.65, 'SIG', size=0.4, drill=0.3)
case(6, 'a hole clearance rule', dict(text=b.text(), dru='(rule "hole" (constraint hole_clearance (min 0.4mm)))'),
     dict(text=b.text()))


# ---- 7, 8: holes nobody plated
def hole(drill, y):
    b = rail()
    b.items.append('  (footprint "synth:H" (layer "F.Cu") (uuid "synth-hole") (at 10 %s)\n'
                   '    (property "Reference" "H1" (at 0 -2 0) (layer "F.SilkS") (uuid "synth-hr"))\n'
                   '    (pad "" np_thru_hole %s (layers "*.Cu" "*.Mask") (uuid "synth-hp")))' % (y, drill))
    return b.text()


RND, SLOT = 'circle (at 0 0) (size 1 1) (drill 1)', 'oval (at 0 0) (size 3 1) (drill oval 3 1)'
case(7, 'a non-plated hole, no floor declared', dict(text=hole(RND, 10.8)), dict(text=hole(RND, 11.5)))
case(8, 'a milled slot at the edge clearance', dict(text=hole(SLOT, 11.1), edge=0.5),
     dict(text=hole(SLOT, 12.0), edge=0.5))

# ---- 9
b = rail()
b.seg(5, 10.6, 15, 10.6, 'SIG', w=THIN)
case(9, 'a keep-away band', dict(text=b.text(), more=('--keep-away', 'RAIL:SIG:0.5')), dict(text=b.text()))

# ---- 10, 11: the core
import rail_widths as rw  # noqa: E402
from kicad_parser import GuidePath  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

path = os.path.join(td, 'core.kicad_pcb')
with open(path, 'w', encoding='utf-8') as f:
    f.write(rail().text())
BOX = [(8, 10.2), (12, 10.2), (12, 12), (8, 12)]


def core(**cfg):
    p = parsed(path)
    p.keepout_zones = [GuidePath(points=BOX, layer='User.2')] if cfg.get('keepout_enabled') else []
    nid = next(i for i, n in p.nets.items() if n.name == 'RAIL')
    view = copy.copy(p)
    c = GridRouteConfig(layers=['F.Cu', 'B.Cu'], track_width=THIN, clearance=0.1, power_net_widths={nid: WANT}, **cfg)
    rw.widen_rails(view, c, [nid])
    return min(s.width for s in view.segments)


ok(core() == WANT, '10. CONTROL: free ground, the width')
ok(core(pour_barriers=[{'net': 'POUR', 'layer': 'F.Cu', 'polygons': [BOX], 'clearance': 0.2}]) < WANT,
   '10. beside a guarded pour it stays narrow')
ok(core(keepout_enabled=True) < WANT, '10. beside a user-drawn keep-out it stays narrow')
src = {m: open(os.path.join(ROOT, 'py_router', m), encoding='utf-8').read()
       for m in ('rail_widths.py', 'pcb_modification.py')}
ok('track_clears_fn(board' in src['rail_widths.py']
   and src['pcb_modification.py'].split('def smooth_octolinear_chains(')[1].count('track_clears_fn(pcb_data') == 1,
   '11. one function answers both passes')

td_.cleanup()
print(f'FAILED: {len(fails)}' if fails else 'PASSED')
sys.exit(1 if fails else 0)
