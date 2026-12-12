#!/usr/bin/env python3
"""THE QFN LATTICE LAYS NO SUPPLY COPPER ACROSS OTHER COPPER: a supply pin's stub -- the track from its pad to the point
its via stands beside (awx/lattice_array.py QfnArray._choose_balls) -- clears every other net's copper: the stubs of the
pins chosen before it, the board's tracks and the copper a footprint draws -- and keeps out of a keep-out area
that keeps tracks off (QfnArray._read_copper). And what the
lattice lays that still does not clear is not shipped: qfn_fanout's lattice method grades a crossing too
(lattice_method.clearance_refusals) and does not lay the supply copper that crosses, or reaches into a keep-out
(drop_ties), its pin left to the route after.

  python3 tests/test_qfn_lattice_ties.py

A built fixture: a 0.5 mm QFN-32 (5 x 5, a 2 mm exposed pad of GND) whose two pins at its north-west corner are supply
pins of two nets -- GND, and a rail of two pins, VDD --, every other pin a signal to a test pad straight out of it.

1. THE CORNER: the lattice (awx/qfn_lattice.py lay_part) with its own copper tests answering clear -- the lattice
   before them -- lays the two corner pins' stubs inward across each other, and check_drc finds the crossing: the
   witness that the fixture asks the question. With them, no piece of the part's copper across or too near another
   net's (the guard, which now sees a crossing), check_drc clean, and both pins served.
2. THE FRAME: the part draws a frame of copper round its exposed pad on the pads' layer (net-0 strokes, foreign to every
   net). Its tests off, the lattice chooses supply pins' stubs inward across the frame: the witness. With them, no stub
   within the clearance of it, no piece of the part's copper too near or across it, check_drc clean.
3. THE KEEP-OUT: the part carries a rule area under its body, inside its pins, that keeps tracks off. Its tests off,
   the lattice lays supply stubs into it, and check_drc finds them: the witness. With them, none in it, check_drc
   clean, the corner pins served.
4. THE GUARD: qfn_fanout's lattice method on the corner and the keep-out fixtures, the lattice's tests off: the guard
   names the crossing (the keep-out), the supply copper that crosses (reaches into it) is not laid (fanout_paths'
   ties_dropped, the reason named), the part stays on the lattice, every lane out, and the copper it ships clears.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS = []
SIZES = dict(clearance=0.15, track_width=0.1, via_diameter=0.5, via_drill=0.25)
N, PITCH, BODY, PAD, EP = 8, 0.5, 5.0, (0.8, 0.25), 2.0       # pins a face; the pad's length and width
FRAME = 1.85                                                    # the frame's half side: between the pins and the pad
KEEPOUT = 1.9                                                   # the rule area's half side: inside the pins


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def _pins():
    """[(number, x, y, size x, size y)] relative to the part's middle, KiCad's order: pin 1 at the top of the west face
    going down, then the south face west to east, the east face south to north, the north face east to west"""
    out, k = [], 0
    c = BODY / 2
    offs = [(i - (N - 1) / 2) * PITCH for i in range(N)]
    for face in 'WSEN':
        for o in (offs[::-1] if face in 'EN' else offs):
            k += 1
            if face in 'WE':
                out.append((k, -c if face == 'W' else c, o, PAD[0], PAD[1]))
            else:
                out.append((k, o, c if face == 'S' else -c, PAD[1], PAD[0]))
    return out


def build(path, frame=False, keepout=False):
    """the fixture board at `path` (and its .kicad_pro): the QFN U1 at (20, 20) on a 40 mm two-layer board; `frame`: U1
    draws copper strokes round its exposed pad; `keepout`: U1 carries a rule area under its body, inside its pins
    (tracks and vias not allowed)"""
    cx, cy = 20.0, 20.0
    uid = iter(range(1, 10 ** 6))
    u = lambda: '00000000-0000-4000-8000-%012d' % next(uid)        # noqa: E731
    pins = _pins()
    last = len(pins)
    # (pin 1 -- the west face's top -- and the north face's last, west of it: the NW corner's two pins)
    nets = {1: 'GND', last: 'VDD', N + 4: 'VDD'}
    nets.update({p[0]: f'S{p[0]}' for p in pins if p[0] not in nets})
    names = [''] + sorted(set(nets.values()))
    nid = {n: i for i, n in enumerate(names)}
    net = lambda n: f'(net {nid[n]} "{n}")'                         # noqa: E731
    fp = [f'  (footprint "fixture:QFN32" (layer "F.Cu") (uuid "{u()}") (at {cx} {cy})',
          f'    (property "Reference" "U1" (at 0 -4 0) (layer "F.SilkS") (uuid "{u()}") (effects (font (size 0.5 0.5) (thickness 0.1))))']
    for k, x, y, sx, sy in pins:
        fp.append(f'    (pad "{k}" smd rect (at {x:g} {y:g}) (size {sx:g} {sy:g}) (layers "F.Cu" "F.Mask" "F.Paste") {net(nets[k])} (uuid "{u()}"))')
    fp.append(f'    (pad "{last + 1}" smd rect (at 0 0) (size {EP:g} {EP:g}) (layers "F.Cu" "F.Mask" "F.Paste") {net("GND")} (uuid "{u()}"))')
    if frame:
        h = FRAME
        for (x0, y0), (x1, y1) in (((-h, -h), (h, -h)), ((h, -h), (h, h)), ((h, h), (-h, h)), ((-h, h), (-h, -h))):
            fp.append(f'    (fp_line (start {x0:g} {y0:g}) (end {x1:g} {y1:g}) (stroke (width 0.1) (type solid)) (layer "F.Cu") (uuid "{u()}"))')
    if keepout:
        h = KEEPOUT
        pts = ' '.join(f'(xy {cx + x:g} {cy + y:g})' for x, y in ((-h, -h), (h, -h), (h, h), (-h, h)))
        fp.append(f'    (zone (layer "F.Cu") (uuid "{u()}") (hatch full 0.5) (connect_pads (clearance 0)) (min_thickness 0.25)\n'
                  f'      (keepout (tracks not_allowed) (vias allowed) (pads allowed) (copperpour not_allowed) (footprints allowed))\n'
                  f'      (fill (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon (pts {pts})))')
    fp.append('  )')
    items = ['\n'.join(fp)]
    # (each signal's test pad straight out of its pin, 3 mm past the pads; the rail's and ground's at a cap beside the part)
    for k, x, y, _sx, _sy in pins:
        if not nets[k].startswith('S'):
            continue
        d = BODY / 2 + 3.0
        tx = cx + (d if x > BODY / 2 - 1e-6 else -d if x < -BODY / 2 + 1e-6 else x)
        ty = cy + (d if y > BODY / 2 - 1e-6 else -d if y < -BODY / 2 + 1e-6 else y)
        items.append(f'  (footprint "fixture:TP" (layer "F.Cu") (uuid "{u()}") (at {tx:g} {ty:g})\n'
                     f'    (property "Reference" "TP{k}" (at 0 -1 0) (layer "F.SilkS") (uuid "{u()}") (effects (font (size 0.5 0.5) (thickness 0.1))))\n'
                     f'    (pad "1" smd rect (at 0 0) (size 0.3 0.3) (layers "F.Cu" "F.Mask") {net(nets[k])} (uuid "{u()}"))\n  )')
    items.append(f'  (footprint "fixture:C0402" (layer "F.Cu") (uuid "{u()}") (at {cx - 6:g} {cy - 6:g})\n'
                 f'    (property "Reference" "C1" (at 0 -1 0) (layer "F.SilkS") (uuid "{u()}") (effects (font (size 0.5 0.5) (thickness 0.1))))\n'
                 f'    (pad "1" smd rect (at -0.5 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") {net("VDD")} (uuid "{u()}"))\n'
                 f'    (pad "2" smd rect (at 0.5 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask") {net("GND")} (uuid "{u()}"))\n  )')
    text = ('(kicad_pcb (version 20241229) (generator "fixture") (generator_version "9.0")\n'
            '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
            '  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) '
            '(13 "F.Paste" user) (25 "Edge.Cuts" user))\n  (setup (pad_to_mask_clearance 0))\n'
            + '\n'.join(f'  (net {i} "{n}")' for i, n in enumerate(names)) + '\n' + '\n'.join(items) + '\n'
            f'  (gr_rect (start 0 0) (end 40 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) (uuid "{u()}"))\n)\n')
    with open(path, 'w') as fh:
        fh.write(text)
    import json
    pro = {'board': {'design_settings': {'rules': {'min_clearance': SIZES['clearance'], 'min_track_width': SIZES['track_width'],
                                                     'min_via_diameter': SIZES['via_diameter'], 'min_through_hole_diameter': SIZES['via_drill'],
                                                     'min_hole_to_hole': 0.25, 'min_copper_edge_clearance': 0.3}}},
           'net_settings': {'classes': [{'name': 'Default', 'clearance': SIZES['clearance'], 'track_width': SIZES['track_width'],
                                         'via_diameter': SIZES['via_diameter'], 'via_drill': SIZES['via_drill']}], 'meta': {'version': 3}}}
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w') as fh:
        json.dump(pro, fh, indent=1)
    return run_utils.evidence(path, f'the {"frame" if frame else "corner"} fixture')


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


@contextlib.contextmanager
def tests_off(off=True):
    """the lattice's own copper tests answering clear (the lattice before them), while `off`"""
    import lattice_array as RE
    names = ('_stub_clear_of', '_site_clear_of', '_track_clear')
    was = {n: getattr(RE.QfnArray, n) for n in names}
    if off:
        for n in names:
            setattr(RE.QfnArray, n, lambda *a, **k: True)
    try:
        yield
    finally:
        for n, f in was.items():
            setattr(RE.QfnArray, n, f)


def refusals(pcb, cop):
    """the lattice method's guard on copper `cop` laid on `pcb`: every reason, named"""
    from qfn_fanout.lattice_method import clearance_refusals
    return clearance_refusals(pcb, cop['tracks'], cop['vias'], lambda a, b: SIZES['clearance'], 0.25, 0.3, limit=None, named=True)


def lay(path, off=False):
    """lay_part on the fixture at the step's sizes: (its report, its copper, the guard's reasons)"""
    import qfn_lattice
    pcb = parse(path)
    rules = qfn_lattice.lattice_rules(SIZES, qfn_lattice.grid_for(pcb, 'U1'), {'min_hole_to_hole': 0.25, 'min_copper_edge_clearance': 0.3})
    with tests_off(off), contextlib.redirect_stdout(io.StringIO()):
        rep, cop = qfn_lattice.lay_part(pcb, 'U1', rules, plan=True, log=lambda *a, **k: None)
    return rep, cop, refusals(pcb, cop)


def chosen_stubs(pcb, off):
    """{pin: its stub (pad to ball)} of every supply pin QfnArray serves inward or outward on board `pcb`"""
    import lattice_array as RE
    import qfn_lattice
    rules = qfn_lattice.lattice_rules(SIZES, qfn_lattice.grid_for(pcb, 'U1'), {'min_hole_to_hole': 0.25, 'min_copper_edge_clearance': 0.3})
    with tests_off(off), contextlib.redirect_stdout(io.StringIO()):
        R = RE.QfnArray(pcb, 'U1', list(pcb.board_info.copper_layers), rules, (0.0, 0.0))
    return {p.pad_number: R.pad_stub(p) for p in R.pads if R.way.get(p.pad_number) in ('in', 'out') and R.pad_stub(p)}


def drc_rows(pcb_path, cop, td, tag):
    """check_drc's rows (none accepted) on the board with copper `cop` laid on it"""
    import qfn_lattice
    from check_drc import run_drc
    pcb = parse(pcb_path)
    out = os.path.join(td, f'{tag}.kicad_pcb')
    qfn_lattice.compose(pcb_path, out, [cop], {i: n.name for i, n in pcb.nets.items()})
    run_utils.evidence(out, f'the {tag} board')
    with contextlib.redirect_stdout(io.StringIO()):
        rows = run_drc(out, clearance=SIZES['clearance'], quiet=True, max_print=0, print_summary=False, check_sizes=False)
    return [r for r in rows if not r.get('accepted') and r.get('type') != 'via-in-paste']


def crossing_nets(bad, pcb):
    """{(net, net)} the guard's reasons name across each other"""
    nm = {i: n.name for i, n in pcb.nets.items()}
    return {tuple(sorted((nm.get(b['a'], str(b['a'])), nm.get(b['b'], str(b['b']))))) for b in bad if b.get('cross')}


def corner(td):
    print('1. two supply pins of two nets at one corner')
    path = build(os.path.join(td, 'corner.kicad_pcb'))
    pcb = parse(path)
    st = chosen_stubs(pcb, off=True)
    ok('witness: the fixture\'s two corner pins are supply pins the lattice serves', {'1', '32'} <= set(st), sorted(st))
    rep0, cop0, bad0 = lay(path, off=True)
    ok('witness: its tests off, the lattice lays the corner pins\' GND and VDD copper across each other',
       ('GND', 'VDD') in crossing_nets(bad0, pcb), [b['why'] for b in bad0])
    rows0 = drc_rows(path, cop0, td, 'corner_off')
    ok('witness: ...and check_drc finds the crossing', any(r.get('type') == 'segment-crossing' for r in rows0),
       [r.get('type') for r in rows0])
    rep, cop, bad = lay(path)
    ok('with them, no piece of the part\'s copper across or too near another net\'s', not bad, [b['why'] for b in bad])
    ok('...check_drc clean', not drc_rows(path, cop, td, 'corner_on'))
    ok('...both corner pins served, every lane out', not ({'1', '32'} & set(rep['supply']['left'])) and not rep['no_way'],
       (rep['supply'], rep['no_way']))
    return path


def frame(td):
    print('2. the part\'s own copper drawn round its exposed pad')
    path = build(os.path.join(td, 'frame.kicad_pcb'), frame=True)
    pcb = parse(path)
    from lattice_ends import seg_gap
    strokes = [((s.start_x, s.start_y), (s.end_x, s.end_y), s.width) for s in pcb.segments
               if getattr(s, 'graphic', False) and getattr(s, 'owner_ref', '') == 'U1']
    ok('witness: the frame parses as the part\'s own copper strokes', len(strokes) == 4, len(strokes))

    def near_frame(st):
        need = SIZES['track_width'] / 2 + SIZES['clearance']
        return sorted(pn for pn, (a, b) in st.items() if any(seg_gap(a, b, p, q) < need + w / 2 - 1e-6 for p, q, w in strokes))
    off = near_frame(chosen_stubs(pcb, off=True))
    ok('witness: its tests off, the lattice chooses supply stubs inward across the frame', off, off)
    on = chosen_stubs(pcb, off=False)
    ok('with them, no supply stub within the clearance of the frame', on and not near_frame(on), (sorted(on), near_frame(on)))
    rep, cop, bad = lay(path)
    ok('...no piece of the part\'s copper across or too near another net\'s, the frame\'s none', not bad, [b['why'] for b in bad])
    ok('...check_drc clean', not drc_rows(path, cop, td, 'frame_on'))
    ok('...every lane out', not rep['no_way'], rep['no_way'])


def keepout(td):
    print('3. a rule area under the part\'s body that keeps tracks off')
    path = build(os.path.join(td, 'keepout.kicad_pcb'), keepout=True)
    pcb = parse(path)
    ok('witness: the rule area parses as a keep-out forbidding tracks', any(not k.get('tracks_allowed', True)
                                                                            for k in pcb.board_info.keepouts), pcb.board_info.keepouts)
    rep0, cop0, bad0 = lay(path, off=True)
    ok('witness: its tests off, the lattice lays supply copper into the area', any('keep-out' in b['why'] for b in bad0),
       [b['why'] for b in bad0])
    ok('witness: ...and check_drc finds it', any(r.get('type') == 'keepout' for r in drc_rows(path, cop0, td, 'keepout_off')))
    rep, cop, bad = lay(path)
    ok('with them, no piece of the part\'s copper in the area or too near another net\'s', not bad, [b['why'] for b in bad])
    ok('...check_drc clean', not drc_rows(path, cop, td, 'keepout_on'))
    ok('...the corner pins served, every lane out', not ({'1', '32'} & set(rep['supply']['left'])) and not rep['no_way'],
       (rep['supply'], rep['no_way']))
    return path


def guard(td, path, reason, what):
    """qfn_fanout's lattice method on the fixture at `path`, with the lattice's tests off and on: the supply copper the
    guard names not laid, for `reason` (a word of the guard's), the copper `what`"""
    import qfn_fanout
    from qfn_fanout import lattice_method as LM
    from qfn_fanout.lattice_method import clearance_refusals
    got = {}
    for off in (True, False):
        pcb = parse(path)
        with tests_off(off), contextlib.redirect_stdout(io.StringIO()):
            tr, vi, failed = qfn_fanout.generate_qfn_fanout(pcb.footprints['U1'], pcb, method='lattice', clearance=SIZES['clearance'],
                                                            track_width=SIZES['track_width'], via_size=SIZES['via_diameter'],
                                                            via_drill=SIZES['via_drill'], grid_step=0.1)
        got[off] = (dict(LM.LAST_PARTS.get('U1') or {}), tr, vi, failed, pcb)
    tag = os.path.basename(path)
    r, tr, vi, failed, pcb = got[True]
    drop = r.get('ties_dropped') or []
    ok(f'{tag}: its tests off, the part stays on the lattice, every lane out', r.get('path') == 'lattice'
       and r.get('out') == r.get('lanes') and not failed, (r.get('path'), r.get('fallback'), r.get('why'), r.get('out'), r.get('lanes')))
    ok(f'...the supply copper {what} not laid, the reason named', drop and all(reason in g['why'] for g in drop), drop)
    ok('...and named on the run\'s record', bool(drop) and all(g['net'] in ('GND', 'VDD') for g in drop), drop)
    bad = clearance_refusals(pcb, tr, vi, lambda a, b: SIZES['clearance'], 0.25, 0.3, limit=None)
    ok('...the copper it ships clears', not bad, bad)
    r, tr, vi, failed, pcb = got[False]
    ok(f'{tag}: with its tests, nothing not laid', r.get('path') == 'lattice' and not r.get('ties_dropped'), r.get('ties_dropped'))
    ok('...the copper it ships clears', not clearance_refusals(pcb, tr, vi, lambda a, b: SIZES['clearance'], 0.25, 0.3, limit=None))


def main():
    with tempfile.TemporaryDirectory(prefix='qfn_ties_') as td:
        path = corner(td)
        frame(td)
        path_ko = keepout(td)
        print('4. what the lattice still lays across, or into a keep-out, is not shipped: qfn_fanout\'s lattice method')
        guard(td, path, 'across', 'that crosses')
        guard(td, path_ko, 'keep-out', 'in the area')
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
