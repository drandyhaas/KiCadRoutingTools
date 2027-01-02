#!/usr/bin/env python3
"""A pair of several terminals keeps off the pads of nets the step has yet to route.

The legs of such a pair are searched on a map that holds the pads and stubs of
the other nets still to be routed in the step as for ONE track: half the pair's
pitch too near its centreline. The gate after the search forgave a few
micrometres, and one board shipped a pair 4.5 um inside the clearance of the
neighbour pair's pad. Now the gate forgives nothing KiCad reports, and what it
refuses is asked for on a map that holds those nets as the pair needs.

A synthetic board: the pair CHAIN runs straight from U1 through D1 to J1; next
to its way stands a pad of the pair OTHER, which the step routes after it, where
the straight way would pass 4.5 um too near.

  1. The pair is laid, clear of that pad; and straight where it may be.
  2. When the second map is asked (the search's answers given here): where a way
     of a leg was refused at a net still to come, the shorter of the two maps'
     ways laid; not where the step does not route that net, which both maps
     hold alike; and where no order of the chain is laid, all of them once more
     on the second map. No leg is laid that asks for more than two single lines
     and a change of layer do.

    python3 -X utf8 tests/test_chain_keeps_off_unrouted_pads.py
"""
import contextlib
import io
import json
import os
import re
import runpy
import subprocess
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path[:0] = [os.path.join(REPO, 'py_router'), os.path.join(REPO, 'rust_router')]
from kicad_parser import parse_kicad_pcb  # noqa: E402

NETS = ['', 'CHAIN_P', 'CHAIN_N', 'OTHER_P', 'OTHER_N']
TRACK, GAP, CLEARANCE = 0.1, 0.127, 0.127
FAILS = []


def check(name, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def board(path, beside):
    """BESIDE: from the middle of CHAIN's straight way to the edge of OTHER's pad"""
    out = ['(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")',
           ' (general (thickness 1.6)) (paper "A4")',
           ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user))',
           ' (setup (pad_to_mask_clearance 0))'] + [f' (net {i} "{n}")' for i, n in enumerate(NETS)]
    # (each part two square pads, P above N)
    for ref, x, y, pair, size, apart in (('U1', 4, 10, 'CHAIN', 0.4, 0.8), ('D1', 14, 10, 'CHAIN', 0.4, 0.8), ('J1', 30, 10, 'CHAIN', 0.4, 0.8),
                                         ('U2', 22, 10 + beside + 1.3, 'OTHER', 1.0, 1.6), ('J2', 22, 18, 'OTHER', 1.0, 1.6)):
        pads = ''.join(f'  (pad "{i}" smd rect (at 0 {q}) (size {size} {size}) (layers "F.Cu" "F.Mask") (net {NETS.index(n)} "{n}"))\n'
                       for i, q, n in ((1, -apart / 2, pair + '_P'), (2, apart / 2, pair + '_N')))
        out.append(f' (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y})\n'
                   f'  (property "Reference" "{ref}" (at 0 -2) (layer "F.Mask"))\n{pads})')
    out.append(' (gr_rect (start 0 0) (end 34 22) (stroke (width 0.1) (type solid)) (fill no) (layer "Edge.Cuts") (uuid "e")))')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('\n'.join(out) + '\n')
    return path


def asked(td, tag, beside, nets):
    """(the step's arguments, the board it writes)"""
    out = os.path.join(td, f'{tag}_o.kicad_pcb')
    return [os.path.join(REPO, 'py_router', 'route_diff.py'), board(os.path.join(td, f'{tag}_i.kicad_pcb'), beside), out, '--nets', *nets,
            '--ordering', 'original', '--layers', 'F.Cu', '--grid-step', '0.1', '--track-width', str(TRACK), '--diff-pair-gap', str(GAP),
            '--clearance', str(CLEARANCE), '--via-size', '0.5', '--via-drill', '0.3', '--via-cost', '75', '--no-gnd-vias'], out


def nearest(td, beside):
    """(mm between CHAIN's tracks and OTHER's pads, CHAIN's outcome) once the step has laid both"""
    from check_drc import segment_to_rect_distance
    argv, out = asked(td, f'{beside:.4f}', beside, NETS[1:])
    r = subprocess.run([sys.executable, '-X', 'utf8', *argv], capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=REPO)
    said = re.findall(r'^JSON_SUMMARY: (\{.*\})', r.stdout, re.M)
    if r.returncode or not said or not os.path.exists(out):
        raise SystemExit(f'route_diff failed ({r.returncode}):\n{(r.stdout + r.stderr)[-1500:]}')
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(out)
    ids = {n.name: i for i, n in pcb.nets.items()}
    chain = [s for s in pcb.segments if s.net_id in (ids['CHAIN_P'], ids['CHAIN_N'])]
    mm = min(segment_to_rect_distance(s.start_x, s.start_y, s.end_x, s.end_y, p.global_x, p.global_y, p.size_x / 2, p.size_y / 2)[0]
             - s.width / 2 for s in chain for p in pcb.footprints['U2'].pads)
    return mm, next(q for q in json.loads(said[-1])['pair_reports'] if q['pair'] == 'CHAIN')['outcome']


def told(td, tag, answer, nets=NETS[1:], singly=None):
    """The step in this process, each search of a leg of CHAIN answered by ANSWER(the leg, whether the nets to come are held as the pair
    needs, the way the search found), two single lines of a leg asking for SINGLY mm where given
    -> ([(leg, such a map)] in the order asked, CHAIN's outcome, mm of CHAIN's track)"""
    import diff_pair_multipoint as M
    real, asks, held = {n: getattr(M, n) for n in ('build_diff_pair_obstacles', 'route_diff_pair_with_obstacles', '_route_direct_coupled_middle',
                                                   '_two_lines_mm')}, [], []

    def build(*a, **k):
        held.append(k.get('net_obstacles_cache') is None)
        return real['build_diff_pair_obstacles'](*a, **k)

    def search(pcb, pair, config, obstacles, base, stubs, endpoints=None, **k):
        leg = sorted(round(e[5]) for e in endpoints)
        asks.append((tuple(leg), held[-1]))
        way = real['route_diff_pair_with_obstacles'](pcb, pair, config, obstacles, base, stubs, endpoints=endpoints, **k)
        return answer(tuple(leg), held[-1], way, {n.name: i for i, n in pcb.nets.items()})
    M.build_diff_pair_obstacles, M.route_diff_pair_with_obstacles, M._route_direct_coupled_middle = build, search, lambda *a, **k: None
    lines = []

    def two(term_a, term_b):
        if not term_a[0].net_name.startswith('CHAIN'):
            return real['_two_lines_mm'](term_a, term_b)
        lines.append(real['_two_lines_mm'](term_a, term_b))
        return lines[-1] if singly is None else singly
    M._two_lines_mm = two
    argv, out = asked(td, tag, 3.0, nets)
    was, sys.argv = sys.argv, argv
    said = io.StringIO()
    try:
        with contextlib.redirect_stdout(said), contextlib.suppress(SystemExit):
            runpy.run_path(argv[0], run_name='__main__')
    finally:
        sys.argv = was
        for n, f in real.items():
            setattr(M, n, f)
    q = next(q for q in json.loads(re.findall(r'^JSON_SUMMARY: (\{.*\})', said.getvalue(), re.M)[-1])['pair_reports'] if q['pair'] == 'CHAIN')
    return asks, q['outcome'], (q.get('copper') or {}).get('length_p_mm') or 0.0, lines


def longer(way):
    """the way with a piece of its track laid twice over"""
    its = (way or {}).get('new_segments') or []
    return dict(way or {'failed': True}, new_segments=its + its[:1])


def main():
    need = CLEARANCE + TRACK / 2 + (TRACK + GAP) / 2
    with tempfile.TemporaryDirectory() as td:
        print('1. the pair and the pad of one still to come')
        mm, outcome = nearest(td, need - 0.0045)
        check('the pair is laid', outcome == 'coupled', outcome)
        # Mutation: the pads of the nets to come as for one track -- 0.1225 mm.
        check('...and keeps the clearance to the pad of the pair laid after it', mm >= CLEARANCE - 0.0005, f'{mm:.4f} mm')
        # (a pad's corners are held 3/4 of a grid step further off)
        mm, outcome = nearest(td, need + 0.08)
        check('where the straight way clears that pad it is taken', outcome == 'coupled' and abs(mm - CLEARANCE - 0.08) < 0.001,
              f'{outcome}, {mm:.4f} mm')
        print('2. when the second map is asked')
        first, second = (4, 14), (14, 30)
        plain = told(td, 'plain', lambda leg, own, way, ids: way)
        check('a leg of which nothing was refused is asked once, on the first map', plain[0] == [(first, False), (second, False)], plain[0])
        got = told(td, 'inner', lambda leg, own, way, ids: way if own or leg != first else dict(longer(way), refused_at=[ids['OTHER_P']]))
        # Mutation: only a leg with no way at all asked again -- the longer way of the first map.
        check('one of whose ways one was refused at a net still to come is asked on the second too',
              got[0] == [(first, False), (first, True), (second, False)], got[0])
        check('...and the shorter of the two ways is laid', got[1] == 'coupled' and abs(got[2] - plain[2]) < 0.01, f'{got[1:]}, {plain[1:]}')
        got = told(td, 'lame', lambda leg, own, way, ids: dict(way, target_base_dir=None) if own else
                   dict(longer(way), refused_at=[ids['OTHER_P']]) if leg == first else way)
        # Mutation: the shorter chosen before it is asked whether it may be laid -- 'deferred'.
        check('...of those that may be laid', got[1] == 'coupled' and got[0] == [(first, False), (first, True), (second, False)], got[:2])
        got = told(td, 'none', lambda leg, own, way, ids: dict(way, refused_at=[ids['OTHER_P']]), NETS[1:3])
        check('not where that net is none of the step\'s: both maps hold it alike', got[0] == plain[0], got[0])
        on_the_second = lambda leg, own, way, ids: (                                                          # noqa: E731
            way if own else dict(failed=True, connector_graze=True, graze_net_id=ids['OTHER_P']) if leg == first else None)
        got = told(td, 'whole', on_the_second)
        # Mutation: no second round of the orders -- the second leg asked on the first map alone, the pair deferred.
        check('where no order of the chain is laid, all once more on the second map', got[1] == 'coupled' and got[0][-2:] == [(first, True), (second, True)],
              f'{got[1]}, {got[0]}')
        got = told(td, 'dear', on_the_second, singly=0.0)
        # Mutation: a pair at any price -- 'coupled', its second leg's 16 mm where two single lines ask for none and a change of layer is 15.
        check('...but not where a leg asks for more than two single lines and a change of layer', got[1] == 'deferred', got[1])
        check('...which ask for the straight way from part to part', {round(mm, 6) for mm in got[3]} == {20.0, 32.0, 52.0}, got[3])
    print('FAILED ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
