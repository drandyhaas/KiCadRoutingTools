#!/usr/bin/env python3
"""A FACING PIN'S EXIT (awx/lattice_array.py facing_exits, kept by QfnArray._keep_out and by the lattice method's stub
backup, py_router/qfn_fanout/lattice_method.py): a row part laid by the QFN lattice keeps the room in front of each
pin of another row part close by that faces it and is fanned later.

  python3 tests/test_qfn_lattice_facing_exits.py

A generated two-layer board: a 0.5 mm 48-pin quad part U1 whose south pins go to test points far south, and below it a
0.5 mm 24-pin quad part U2 whose north face stands 1.1 mm from U1's south face, three of its north pins on nets that
go to U1's east face, to a pull-up and to a cap beside it. U1 is fanned first, then U2, each by the lattice method
(qfn_fanout's engine, in this process).

1. THE EXITS: U1's lattice keeps one exit for each of U2's three facing pins with a net -- no exit for a pin whose
   net has no other pad, none for one its net's copper reaches already, and none for the pins of a coarse row (a
   1.27 mm two-row part facing U1's north face, a track between two of its pins) --, each its half of the room in front,
   less half a clearance; with U2 moved up to a gap whose half holds no turn, none.
2. BEFORE THE RULE (FACING_EXITS 0): U1's lattice lays copper in the exit of a facing pin of U2 (the reason, named by
   exit_refusals), and U2's lattice, laid after it, leaves that pin's lane with no way.
3. WITH THE RULE: U1's copper stands in no exit, every lane of U1 is still out, and every lane of U2 is out on its
   lattice; the two parts' copper is DRC-clean at the step's clearance.
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS = []
SIZES = (0.1, 0.1, 0.5, 0.3)        # clearance, track, via, drill


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


# ---------------------------------------------------------------- the board
def quad(n, pitch, row, plen, pw):
    """a quad part's pins in KiCad's order (down the west face, along the south, up the east, back along the north):
    [(x, y, sx, sy)] off its middle"""
    offs = [(i - (n - 1) / 2) * pitch for i in range(n)]
    out = [(-row, o, plen, pw) for o in offs] + [(o, row, pw, plen) for o in offs]
    out += [(row, o, plen, pw) for o in offs[::-1]] + [(o, -row, pw, plen) for o in offs[::-1]]
    return out


def write_board(path, dy, fanned=False, coarse=False):
    """U1 at (20, 20); U2 `dy` below it, 0.06 mm to the side (the gap between their facing pads' ends: dy - 7.275).
    `fanned`: a short track of its net on U2's pin 23 already. `coarse`: and a two-row part U3 at a 1.27 mm pitch above
    U1, its south row 1 mm from U1's north pads, each of its pins on a net to a test point past its north row"""
    nets, items, n = [''], [], [0]

    def uid():
        n[0] += 1
        return '00000000-0000-4000-8000-%012d' % n[0]

    def net(name):
        if name not in nets:
            nets.append(name)
        return nets.index(name)

    def fp(ref, x, y, pads):
        out = [f'  (footprint "t:{ref}" (layer "F.Cu") (uuid "{uid()}") (at {x:.4f} {y:.4f})',
               f'    (property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS") (uuid "{uid()}")'
               ' (effects (font (size 0.5 0.5) (thickness 0.1))))']
        for num, dx, dy_, sx, sy, nm in pads:
            nn = f'(net {net(nm)} "{nm}") ' if nm else ''
            out.append(f'    (pad "{num}" smd rect (at {dx:.4f} {dy_:.4f}) (size {sx:.4f} {sy:.4f}) (layers "F.Cu" "F.Mask") '
                       f'{nn}(uuid "{uid()}"))')
        out.append('  )')
        items.append('\n'.join(out))
    ax, ay = 20.0, 20.0
    bx, by = ax + 0.06, ay + dy
    south = {k: f'AS{k - 12}' for k in (13, 14, 15, 16, 19, 20, 21, 23, 24)}
    anet = dict(south)
    anet.update({29: 'SDA', 32: 'SCL'})
    fp('U1', ax, ay, [(k, *xy, anet.get(k, '')) for k, xy in enumerate(quad(12, 0.5, 4.1625, 1.475, 0.3), 1)])
    # (U2's north face: pin 24 SDA, 23 SCL, 20 CPOUT, the rest of the face no net; pin 21 a net of its own alone)
    bnet = {24: 'SDA', 23: 'SCL', 20: 'CPOUT', 21: 'LONE'}
    fp('U2', bx, by, [(k, *xy, bnet.get(k, '')) for k, xy in enumerate(quad(6, 0.5, 1.95, 0.85, 0.3), 1)])
    for i, (k, nm) in enumerate(sorted(south.items())):
        fp(f'TA{k}', ax - 9 + 2.0 * i, ay + 16, [(1, 0, 0, 0.8, 0.8, nm)])
    fp('R1', ax + 9, ay + 1, [(1, 0, -0.5, 0.6, 0.6, 'SDA'), (2, 0, 0.5, 0.6, 0.6, 'SCL')])
    fp('C1', bx + 4, by - 3.5, [(1, 0, 0, 0.6, 0.6, 'CPOUT'), (2, 1.0, 0, 0.6, 0.6, '')])
    if coarse:
        # (two rows of 1.27 mm pitch, 0.6 mm pads 1.5 mm long: a track and two clearances between two pins)
        cy = ay - 4.9 - 1.0 - 0.75 - 1.95
        pads = [(k + 1, (k - 1.5) * 1.27, 1.95, 0.6, 1.5, f'C{k + 1}') for k in range(4)]
        pads += [(k + 5, (1.5 - k) * 1.27, -1.95, 0.6, 1.5, f'C{k + 5}') for k in range(4)]
        fp('U3', ax, cy, pads)
        for k in range(8):
            fp(f'TC{k + 1}', ax - 6 + 1.7 * k, cy - 6, [(1, 0, 0, 0.8, 0.8, f'C{k + 1}')])
    if fanned:
        # (U2's pin 23 has its net's copper on it already: a track out of its pad and back across it)
        x23 = bx - 0.75
        items.append(f'  (segment (start {x23:.4f} {by - 1.95:.4f}) (end {x23:.4f} {by - 1.5:.4f}) (width 0.1) (layer "F.Cu") '
                     f'(net {net("SCL")}) (uuid "{uid()}"))')
    w, h = 40, 45
    text = ['(kicad_pcb (version 20241229) (generator "test") (generator_version "9.0")\n'
            '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
            '  (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) '
            '(25 "Edge.Cuts" user))\n  (setup (pad_to_mask_clearance 0))']
    text += [f'  (net {i} "{nm}")' for i, nm in enumerate(nets)]
    text += items
    text.append(f'  (gr_rect (start 0 0) (end {w} {h}) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) '
                f'(uuid "{uid()}"))')
    with open(path, 'w') as fh:
        fh.write('\n'.join(text) + '\n)\n')
    clr, trk, via, drill = SIZES
    pro = {"board": {"design_settings": {"rules": {"min_clearance": clr, "min_copper_edge_clearance": 0.3,
                                                   "min_hole_to_hole": 0.25, "min_through_hole_diameter": drill,
                                                   "min_track_width": trk, "min_via_diameter": via}}},
           "net_settings": {"classes": [{"name": "Default", "clearance": clr, "track_width": trk, "via_diameter": via,
                                         "via_drill": drill, "diff_pair_width": trk, "diff_pair_gap": 0.25}],
                            "netclass_patterns": [], "meta": {"version": 3}},
           "meta": {"filename": os.path.basename(path)[:-len('.kicad_pcb')] + '.kicad_pro', "version": 1}}
    with open(path[:-len('.kicad_pcb')] + '.kicad_pro', 'w') as fh:
        json.dump(pro, fh, indent=1)
    run_utils.evidence(path, 'the generated board')
    return path


# ---------------------------------------------------------------- the steps
def fan(board, out, ref):
    """part `ref` of `board` fanned by the lattice method (qfn_fanout's engine, in this process), the copper written to
    `out`: (its LAST_PARTS record, its tracks, its vias)"""
    import qfn_fanout
    from qfn_fanout import lattice_method as LM
    from copy_board import copy_siblings
    from kicad_writer import add_tracks_and_vias_to_pcb
    pcb = parse(board)
    clr, trk, via, drill = SIZES
    with contextlib.redirect_stdout(io.StringIO()):
        tr, vi, _failed = qfn_fanout.generate_qfn_fanout(pcb.footprints[ref], pcb, method='lattice', clearance=clr,
                                                        track_width=trk, via_size=via, via_drill=drill, grid_step=0.1)
        add_tracks_and_vias_to_pcb(board, out, tr, vi, [], net_id_to_name={i: n.name for i, n in pcb.nets.items()})
    copy_siblings(board, out)
    run_utils.evidence(out, f'{ref}\'s fanned board')
    return dict(LM.LAST_PARTS.get(ref) or {}), tr, vi


def exits_of(board, ref):
    """the exits part `ref`'s lattice keeps on `board`, read off a QfnArray of it (the lattice method's sizes)"""
    import lattice_array as RE
    import qfn_lattice as QL
    pcb = parse(board)
    rules = QL.lattice_rules(dict(zip(('clearance', 'track_width', 'via_diameter', 'via_drill'), SIZES)), QL.grid_for(pcb, ref),
                             {'min_hole_to_hole': 0.25, 'min_copper_edge_clearance': 0.3})
    R = RE.QfnArray(pcb, ref, list(pcb.board_info.copper_layers), rules, (0.0, 0.0), geo=RE.qfn_geometry(pcb.footprints[ref]))
    return R.exits


def drc_rows(board):
    from check_drc import run_drc
    with contextlib.redirect_stdout(io.StringIO()):
        rows = run_drc(board, clearance=SIZES[0], quiet=True, max_print=0, print_summary=False)
    return [r for r in rows if not r.get('accepted')]


def run(td):
    import lattice_array as RE
    raw = write_board(os.path.join(td, 'facing.kicad_pcb'), 8.39)
    gap = 8.39 - 7.275

    print('1. the exits')
    ex = exits_of(raw, 'U1')
    got = sorted(f'{e_[2]}.{e_[3]}' for e_ in ex)
    ok('U1 keeps an exit for each of U2\'s facing pins with a net (24 SDA, 23 SCL, 20 CPOUT) -- and none for pin 21, '
       'its net on no other pad', got == ['U2.20', 'U2.23', 'U2.24'], f'{got}')
    want = min(SIZES[0] + SIZES[2], (gap - SIZES[0]) / 2)
    ok(f'each exit\'s depth is its half of the {gap:.3f} mm room, less half a clearance ({want:.4f})',
       ex and all(abs(e_[4] - want) < 1e-3 for e_ in ex), f'{[(e_[3], e_[4]) for e_ in ex]}')
    ok('each exit is a band a track wide on its pin\'s axis, starting at its pad\'s outer end',
       ex and all(abs((e_[1].bounds[2] - e_[1].bounds[0]) - SIZES[1]) < 1e-6 for e_ in ex), f'{[e_[1].bounds for e_ in ex]}')
    fanned = write_board(os.path.join(td, 'fanned.kicad_pcb'), 8.39, fanned=True)
    got = sorted(f'{e_[2]}.{e_[3]}' for e_ in exits_of(fanned, 'U1'))
    ok('a pin its net\'s copper reaches already (U2.23) keeps no exit', got == ['U2.20', 'U2.24'], f'{got}')
    coarse = write_board(os.path.join(td, 'coarse.kicad_pcb'), 8.39, coarse=True)
    got = sorted(f'{e_[2]}.{e_[3]}' for e_ in exits_of(coarse, 'U1'))
    ok('the pins of a row at 1.27 mm (U3, a track between two of them) keep no exit -- they are reached from the side',
       got == ['U2.20', 'U2.23', 'U2.24'], f'{got}')
    tight = write_board(os.path.join(td, 'tight.kicad_pcb'), 7.275 + 0.45)
    got = sorted(f'{e_[2]}.{e_[3]}' for e_ in exits_of(tight, 'U1'))
    ok('a 0.45 mm gap -- its half holds no turn -- keeps no exit', got == [], f'{got}')

    was = RE.FACING_EXITS
    res = {}
    try:
        for arm in (0, 1):
            RE.FACING_EXITS = arm
            a, b = os.path.join(td, f'u1_{arm}.kicad_pcb'), os.path.join(td, f'u1u2_{arm}.kicad_pcb')
            r1, tr, vi = fan(raw, a, 'U1')
            r2 = fan(a, b, 'U2')[0]
            res[arm] = (r1, r2, RE.exit_refusals(ex, tr, vi, SIZES[0]), b)
    finally:
        RE.FACING_EXITS = was

    print('2. before the rule')
    r1, r2, why, _b = res[0]
    ok('U1 laid by its lattice, every lane out', r1.get('path') == 'lattice' and not r1.get('no_way'), f'{r1}')
    ok('U1\'s copper stands in an exit of U2 (the reason)', bool(why), 'none')
    pin_of = {'SDA': '24', 'SCL': '23', 'CPOUT': '20'}
    blocked = {w.rsplit('U2.', 1)[-1] for w in why}
    stuck = [k for k in r2.get('no_way') or [] if pin_of.get(k) in blocked]
    ok('U2\'s lattice leaves the lane of a pin whose exit U1 took with no way', bool(stuck),
       f'no way {r2.get("no_way")}, exits taken {sorted(blocked)}')

    print('3. with the rule')
    r1, r2, why, b = res[1]
    ok('U1\'s copper stands in no exit', not why, f'{why}')
    ok('U1 laid by its lattice, every lane out', r1.get('path') == 'lattice' and not r1.get('no_way'), f'{r1}')
    ok('U1 names the facing pins whose exits it kept', r1.get('facing') == ['U2.20', 'U2.23', 'U2.24'], f'{r1.get("facing")}')
    ok('U2 laid by its lattice, every lane out', r2.get('path') == 'lattice' and r2.get('lanes') == 3 and not r2.get('no_way'),
       f'{r2.get("path")} lanes {r2.get("lanes")} no way {r2.get("no_way")}')
    bad = drc_rows(b)
    ok('the two parts\' copper is DRC-clean at the step\'s clearance', not bad, f'{len(bad)}: {bad[:2]}')
    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


def main():
    with tempfile.TemporaryDirectory(prefix='facing_exits_') as td:
        return run(td)


if __name__ == '__main__':
    sys.exit(main())
