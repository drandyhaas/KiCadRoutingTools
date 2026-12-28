#!/usr/bin/env python3
"""An unplated hole with no copper round it is held by the hole clearance alone: no net class and no clearance rule reaches it (#2304).

  python3 tests/test_2304_bare_hole_no_clearance_rule.py

A connector's locating peg is written as a pad on "*.Cu" and "*.Mask" whose land is as wide as its drill. The router took it for copper of
the net-less pad it is, held it off at the 3 mm of a rule `B.NetClass != 'Iso'` (and of a net class with a clearance of 3 mm), and called
the pad next to it boxed in. KiCad reports nothing there.

1. pad_is_bare_hole answers nine forms of an unplated hole as kicad-cli 10.0.6 does (asked with a track 0.8 to 1.2 mm away and a net class
   of 3 mm: a clearance error, or none);
2. a net under the rule, and one of a wide class, is routed past the peg, straight and with no finding of our check;
3. a land wider than the drill is copper to KiCad: the same net keeps the 3 mm from it, and from a plated pad, so it finds no way;
4. the hole clearance still holds: the track beside a peg that stands in its way keeps it;
5. the passes that move copper later ask the same of the peg: the run's clearance, not the 3 mm.
"""
import json
import os
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from kicad_parser import pad_is_bare_hole, parse_kicad_pcb               # noqa: E402
from run_utils import evidence, tool                                     # noqa: E402

BAD, N = [], [0]


def check(what, good, detail=''):
    N[0] += 1
    if not good:
        BAD.append(what)
    print(f"{'ok  ' if good else 'FAIL'} {what}" + (f' -- {detail}' if detail and not good else ''))


BOARD = '''(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")
(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user)) (setup (pad_to_mask_clearance 0)) (net 0 "") (net 1 "ISO") (net 2 "S1")
(footprint "t:J1" (layer "F.Cu") (at 5 10) (property "Reference" "J1" (at 0 0) (layer "F.SilkS"))
 (pad "1" smd rect (at 0 0) (size 1 0.3) (layers "F.Cu" "F.Mask") (net 1 "ISO"))%s)
(footprint "t:J2" (layer "F.Cu") (at 15 10) (property "Reference" "J2" (at 0 0) (layer "F.SilkS"))
 (pad "1" smd rect (at 0 0) (size 1 0.3) (layers "F.Cu" "F.Mask") (net 1 "ISO")))
(gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts") (stroke (width 0.05) (type default))))'''
RULE = '(version 1)\n(rule "iso" (condition "A.NetClass == \'Iso\' && B.NetClass != \'Iso\'") (constraint clearance (min 3mm)))\n'


def hole(shape='circle', size='0.6 0.6', drill='0.6', at='0 -1.5', layers='"*.Cu" "*.Mask"', more='', kind='np_thru_hole'):
    return f'(pad "" {kind} {shape} (at {at}) (size {size}) (drill {drill}) (layers {layers}){more})'


def write(td, name, pad, rule='', iso=0.15):
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(BOARD % pad)
    classes = [dict(name=n, clearance=c, track_width=0.2, via_diameter=0.6, via_drill=0.3, priority=p) for n, c, p in (('Default', 0.15, 2147483647), ('Iso', iso, 0))]
    with open(os.path.join(td, name + '.kicad_pro'), 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_hole_clearance': 0.25}}},
                   'net_settings': {'classes': classes, 'netclass_patterns': [{'netclass': 'Iso', 'pattern': 'ISO'}]}, 'meta': {'version': 3}}, f)
    if rule:
        with open(os.path.join(td, name + '.kicad_dru'), 'w', encoding='utf-8') as f:
            f.write(rule)
    return path


def route(td, name, pad, **how):
    """(the tracks route.py lays, check_drc's count on them or None) with that PAD beside the net's first"""
    src = write(td, name, pad, **how)
    dst = os.path.join(td, name + '_out.kicad_pcb')
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), src, dst, '--nets', 'ISO'], capture_output=True, text=True, encoding='utf-8', errors='replace')
    if r.returncode or 'Traceback' in r.stderr:
        raise AssertionError(f'BROKEN TEST: route.py ({r.returncode})\n{r.stdout[-800:]}{r.stderr[-1500:]}')
    laid = [s for s in parse_kicad_pcb(evidence(dst, name)).segments if s.net_id == 1]
    out = os.path.join(td, name + '.json')
    subprocess.run([sys.executable, '-X', 'utf8', tool('check_drc.py'), dst, '--quiet', '--json', out], capture_output=True)
    with open(out, encoding='utf-8') as f:
        return laid, json.load(f)['violations']


with tempfile.TemporaryDirectory(prefix='bare_') as td_:
    FORMS = (('land as wide as the drill', hole(), True), ('smaller', hole(size='0.5 0.5'), True), ('wider: a ring', hole(size='1.2 1.2'), False),
             ('on the mask alone', hole(size='1.2 1.2', layers='"*.Mask"'), True), ('on one face', hole(layers='"F.Cu" "*.Mask"'), True),
             ('a slot in an oval land of its size', hole('oval', '2 1', 'oval 2 1'), True), ('a slot in a wider one', hole('oval', '2.2 1.2', 'oval 2 1'), False),
             ('a square land', hole('rect'), False), ('a hole beside its land', hole(drill='0.6 (offset 0.1 0)'), False))
    for what, pad_, want in FORMS:
        pcb_ = parse_kicad_pcb(write(td_, 'form', pad_))
        got = [pad_is_bare_hole(p) for p in pcb_.footprints['J1'].pads if p.pad_type == 'np_thru_hole']
        check(f"1. {what}: {'a hole' if want else 'copper'}", got == [want], str(got))
    check('1. a plated pad is never a bare hole', not pad_is_bare_hole(SimpleNamespace(pad_type='thru_hole', layers=['*.Cu'], drill=0.6, size_x=0.6, size_y=0.6, shape='circle')))

    for how, word in ((dict(rule=RULE), 'a rule of 3 mm'), (dict(iso=3), 'a net class of 3 mm')):
        name_ = 'rule' if 'rule' in how else 'class'
        laid_, bad_ = route(td_, name_ + '_peg', hole(), **how)
        check(f'2. {word}: routed past the peg, straight', len(laid_) == 1 and abs(laid_[0].start_y - laid_[0].end_y) < 1e-6 and not bad_, f'{len(laid_)} {bad_}')
        for n_, pad_ in (('ring', hole(size='1.2 1.2')), ('pad of another net', hole(kind='thru_hole', size='1.2 1.2', more='(net 2 "S1")'))):
            laid_, bad_ = route(td_, f'{name_}_{n_[:3]}', pad_, **how)
            check(f'3. {word}: no way past the {n_}', not laid_, f'{len(laid_)}')
    laid_, bad_ = route(td_, 'in_the_way', hole(at='5 0.2'), rule=RULE)
    reach = min((abs(s.start_y - 10.2) for s in laid_ if min(s.start_x, s.end_x) - 1e-6 <= 10 <= max(s.start_x, s.end_x) + 1e-6), default=0.0)
    check('4. a peg in the way: gone round, the hole clearance kept', len(laid_) > 1 and reach >= 0.3 + 0.25 + 0.1 - 1e-6 and not bad_, f'{len(laid_)} {reach:.3f} {bad_}')

    from routing_config import GridRouteConfig                           # noqa: E402
    from single_ended_routing import _pt_foreign_pad_dist, _seg_foreign_pad_dist  # noqa: E402
    for what, pad_, want in (('the peg', hole(), 1.2 + 2.85), ('a ring', hole(size='1.2 1.2'), 0.9)):
        pcb_ = parse_kicad_pcb(write(td_, 'later', pad_, iso=3))
        cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.15)
        ask = dict(base_clearance=3.0, net_clearances={1: 3.0, 2: 0.15}, config=cfg)
        seg, pt = _seg_foreign_pad_dist(pcb_, 1, 4.9, 10, 5.1, 10, 'F.Cu', **ask), _pt_foreign_pad_dist(pcb_, 1, 5, 10, 'F.Cu', **ask)
        check(f'5. a later pass, a net of the wide class beside {what}: {want:g}', abs(seg - want) < 1e-6 and abs(pt - want) < 1e-6, f'{seg} {pt}')

print(f'{N[0] - len(BAD)}/{N[0]} checks passed' + (f'; FAILED: {BAD}' if BAD else ''))
sys.exit(1 if BAD else 0)
