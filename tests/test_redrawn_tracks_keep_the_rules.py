#!/usr/bin/env python3
"""A track that a pass draws anew after the router (the route step's smoothing, the last look: pcb_modification.track_clears_fn) keeps off
what the router keeps its net off.

  python3 tests/test_redrawn_tracks_keep_the_rules.py

1. HOLES: a .kicad_dru hole_clearance rule holds it off a pad's hole, plated or not (the boards of #1853, which the router obeys); without
   the rule the clearance of the copper round the hole is enough. END TO END: the straightening step on the routed board, which brought
   the track to 0.48 mm of the middle of a hole that the rule holds it 0.55 off;
2. THE NET'S OWN UNPLATED HOLE is no copper of it: no track over it or beside it at less than a hole asks;
3. A PROTECTED SENSE BRANCH of the net (#1279) is kept off as another net's copper is, though it is the net's own.
(The clearance rule for one part: test_2071_dru_part_scoped_clearance.)
"""
import contextlib
import io
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool, tool_env                           # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def board(path):
    """(the board, its question may_lie(x1, y1, x2, y2, net's name, width))"""
    from kicad_parser import parse_kicad_pcb
    from pcb_modification import track_clears_fn
    from pull_straight import rules_of
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(evidence(path, 'the board'))
        config = rules_of(pcb, path)

    def may_lie(*line, net, width):
        with contextlib.redirect_stdout(io.StringIO()):
            clears, _base = track_clears_fn(pcb, config, config.clearance, config.net_clearances)
        return bool(clears(*line, 'F.Cu', next(i for i, n in pcb.nets.items() if n.name == net), width))
    return pcb, may_lie


def staged(td, src, rules=True):
    """a copy of the board SRC with its project and its rules, or none"""
    out = os.path.join(td, ('' if rules else 'no_rules_') + os.path.basename(src))
    for ext in ('pcb', 'pro', 'dru'):
        if ext != 'dru' or rules:
            shutil.copy(evidence(src[:-len('pcb')] + ext, 'the fixture'), out[:-len('pcb')] + ext)
    return out


def holes(td):
    fix = os.path.join(ROOT, 'tests', 'fixtures', '1853')
    for name, kind, least in (('npth', 'np_thru_hole', 0.35), ('pth_fits', 'thru_hole', 0.254)):
        for rules in (True, False):
            pcb, may_lie = board(staged(td, os.path.join(fix, name + '.kicad_pcb'), rules))
            hole = next(p for f in pcb.footprints.values() for p in f.pads if p.pad_type == kind and p.drill)
            x, y, far = hole.global_x, hole.global_y, hole.drill / 2 + least + 0.05
            pcb.segments, pcb.vias = [], []
            got = [may_lie(x - 0.1, y + far + d, x + 0.1, y + far + d, net='SIG', width=0.1) for d in (-0.008, 0.008)]
            check(f"1. {'an unplated' if name == 'npth' else 'a plated'} hole, {'the rule' if rules else 'no rule'}: 8 um nearer than it asks, 8 um farther", got == [not rules, True], f'{got}')
    src, routed, out = staged(td, os.path.join(fix, 'npth.kicad_pcb')), os.path.join(td, 'routed.kicad_pcb'), os.path.join(td, 'straight.kicad_pcb')
    for argv in ((tool('route.py'), src, routed, '--nets', 'SIG', '--grid-step', '0.01', '--escalation', 'off', '--layers', 'F.Cu'), (tool('pull_straight.py'), routed, out, '--given', src)):
        r = subprocess.run([sys.executable, '-X', 'utf8', *argv], capture_output=True, text=True, encoding='utf-8', errors='replace', env={**tool_env(), 'KICAD_CHAIN_STEP': '1'})
        if r.returncode:
            raise AssertionError('BROKEN TEST: ' + (r.stdout + r.stderr)[-1500:])
    from geometry_utils import point_to_segment_distance
    pcb, _may = board(out)
    hole = next(p for f in pcb.footprints.values() for p in f.pads if p.pad_type == 'np_thru_hole')
    near = [min(point_to_segment_distance(hole.global_x, hole.global_y, s.start_x, s.start_y, s.end_x, s.end_y) for s in b.segments if b.nets[s.net_id].name == 'SIG')
            for b in (board(routed)[0], pcb)]
    check('1. the straightening step stays as far off the hole as the route did', near[0] >= 0.55 - 1e-3 and near[1] >= 0.55 - 1e-3, f'{near}')


def own(td):
    pcb, may_lie = board(staged(td, os.path.join(ROOT, 'tests', 'fixtures', '1853', 'npth.kicad_pcb'), rules=False))
    hole = next(p for f in pcb.footprints.values() for p in f.pads if p.pad_type == 'np_thru_hole')
    sig = next(i for i, n in pcb.nets.items() if n.name == 'SIG')
    pcb.pads_by_net[hole.net_id] = [p for p in pcb.pads_by_net[hole.net_id] if p is not hole]
    pcb.pads_by_net.setdefault(sig, []).append(hole)
    hole.net_id, hole.net_name, pcb.segments, pcb.vias = sig, 'SIG', [], []
    x, y = hole.global_x, hole.global_y
    got = [may_lie(x - 0.4, y + d, x + 0.4, y + d, net='SIG', width=0.1) for d in (0.0, hole.drill / 2 + 0.2, hole.drill / 2 + 0.31)]
    check("2. the net's own unplated hole: over it, 0.15 mm beside it, 0.26 mm", got == [False, False, True], f'{got}')


def sense():
    pcb, may_lie = board(os.path.join(ROOT, 'tests', 'fixtures', 'sense_branch', 'sense_star.kicad_pcb'))
    assert [b.protected for b in pcb.sense_branches] == [True], 'BROKEN TEST: the fixture has no protected branch'
    got = [may_lie(12, y, 18, y, net='VDD', width=0.2) for y in (5.0, 5.3, 6.5)]
    check("3. a protected sense branch of the net: on it, 0.1 mm beside it, 1.3 mm", got == [False, False, True], f'{got}')


if __name__ == '__main__':
    with tempfile.TemporaryDirectory(prefix='redrawn_') as td:
        holes(td)
        own(td)
        sense()
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    sys.exit(1 if BAD else 0)
