#!/usr/bin/env python3
"""THE LATTICE KEEPS THE SAME-NET PAD VIA CLEARANCE: with the step's --same-net-pad-clearance above 0 no via of the QFN
lattice stands in or nearer than that to an SMD pad of its own net, whatever the net: signal, rail or ground.

The bench: a 0.4 mm QFN-40 and a 0.65 mm QFN-20 (tests/stress/qfn_synth) at the vias their board rules give. With no value
the lattice puts vias in the pins of some lanes, in a +3V3 pin of the first and in the grounded exposed pad of each.

1. THE WITNESS: no value, and 0: those vias in pads of their own nets, the two boards the same.
2. THE VALUE ON: none in or near one. The lattice does not offer such a site. The QFN-40's +3V3 pin 8 then gets no via at
   all: a track on F.Cu from its pad to the boundary, where the route takes it on (the bench pours no +3V3). The exposed
   pad, with no site outside itself, is alone in supply_left. Every lane out by the lattice itself, none by a stub, the
   board DRC-clean at the step's clearance.
3. A FOREIGN PAD: a via nearer than the value to a pad of another net is not this rule's.
4. A STACKED TWIN (test_qfn_lattice_stacked_twin's, a pad row of 2.98 mm, a board of wide hole and edge rules): with no
   value 8 nets joined, two of the joins' vias nearer than 0.23 to a pad of their net; at 0.23 those two left out alone.
5. A DIVE (test_qfn_lattice_dives' pin 4, a pad of its net under it): its via 0.24 from both pads; with that pad 0.1 mm
   further out the via would be too near it, and the pin gets a lane instead.
6. NO VALUE IS 0: no setting anywhere is read as -1, and at a 2.2 mm via -1 still reached round a pad: a ground via was
   lost. No value and 0 give the same board there too.

    python3 tests/test_qfn_lattice_same_net_pad_clearance.py
"""
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS = []
OWN = 0.1


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def fanout(raw, spec, name, *extra, grid='0.1'):
    out = raw.replace('.kicad_pcb', f'_{name}.kicad_pcb')
    r = run_utils.check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'qfn_fanout.py'), raw, '--output', out,
                         '--component', spec['ref'], '--method', 'lattice', '--clearance', str(spec['clearance']),
                         '--width', str(spec['track']), '--via-size', str(spec['via']), '--via-drill', str(spec['drill']),
                         '--grid-step', grid, '--escalation', 'board', *extra], accept=True)
    run_utils.evidence(out, 'the fanout\'s board')
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')), 'JSON_SUMMARY: {}')
    return out, (json.loads(line[len('JSON_SUMMARY: '):]).get('fanout_paths') or {}).get(spec['ref']) or {}


def near_own_pads(board, own=OWN):
    """[(pad, gap)] of the vias nearer than `own` to an SMD pad of their net (the bench's pads stand square to the board)"""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    out = []
    for v in pcb.vias:
        for p in (p for f in pcb.footprints.values() for p in f.pads if p.net_id == v.net_id and not p.drill):
            dx, dy = (max(abs(a) - s / 2, 0.0) for a, s in ((v.x - p.global_x, p.size_x), (v.y - p.global_y, p.size_y)))
            gap = (dx * dx + dy * dy) ** 0.5 - v.size / 2
            if gap < own - 1e-3:
                out.append((f'{p.component_ref}.{p.pad_number}', round(gap, 3)))
    return out


def text(board):
    with open(board, encoding='utf-8') as fh:
        return re.sub(r'\((uuid|tstamp) "?[0-9a-f-]+"?\)', '', fh.read())


def foreign_pad():
    """a 1 mm pad of net 1, a 0.6 mm via 0.2 mm from it, the value 0.23: refused to net 1, no matter of net 2's"""
    from types import SimpleNamespace as NS
    from kicad_parser import Pad
    from qfn_fanout import lattice_method
    near = getattr(lattice_method, '_near_own_pad', None)
    pad = Pad(component_ref='R1', pad_number='1', global_x=0.0, global_y=0.0, local_x=0.0, local_y=0.0, size_x=1.0,
              size_y=1.0, shape='rect', layers=['F.Cu'], net_id=1, net_name='A')
    board = NS(footprints={'R1': NS(pads=[pad])}, board_info=NS(copper_layers=['F.Cu', 'B.Cu']))
    vias = [dict(x=1.0, y=0.0, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=n) for n in (1, 2)]
    got = near(board, vias, 0.23) if near else None
    ok('a pad refuses the via of its own net alone', got == [0], got)


def reach(board, net, pad):
    """(the ends of the tracks of `net` joined to `pad` end to end from inside it, the vias of `net`)"""
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    p = next(p for f in pcb.footprints.values() for p in f.pads if f'{p.component_ref}.{p.pad_number}' == pad)
    assert p.net_name == net, (pad, p.net_name)
    segs = [{(round(s.start_x, 3), round(s.start_y, 3), s.layer), (round(s.end_x, 3), round(s.end_y, 3), s.layer)}
            for s in pcb.segments if s.net_id == p.net_id]
    got = {e for s in segs for e in s if e[2] in p.layers and abs(e[0] - p.global_x) <= p.size_x / 2
           and abs(e[1] - p.global_y) <= p.size_y / 2}
    while more := {e for s in segs if s & got for e in s} - got:
        got |= more
    return got, [v for v in pcb.vias if v.net_id == p.net_id]


def large_via(td, pool):
    """a QFN-20 over a test point whose two pads lie on its exposed pad's and a rail's net, fanned out at a 2.2 mm via"""
    sys.path.insert(0, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth'))
    import synth_qfn as SQ
    b, spec = SQ.build('q20p65L4', 'reverse', 11, 0, 0.25)
    pad = '(pad "%s" smd rect (at %s) (size %s 0.3) (layers "%s") (net %d "%s") (uuid "%s"))'
    b.items.append('\n'.join((
        f'(footprint "TP" (layer "B.Cu") (uuid "{b.uid()}") (at 30 30)',
        f'(property "Reference" "TP1" (at 0 0 0) (layer "B.SilkS") (uuid "{b.uid()}") (effects (font (size 0.5 0.5) (thickness 0.1))))',
        pad % (1, '0 0 45', 0.9, 'In1.Cu', b.net('GND'), 'GND', b.uid()),
        pad % (2, '1.25 0', 0.55, 'B.Cu', b.net('+3V3'), '+3V3', b.uid()), ')')))
    raw = os.path.join(td, 'large.kicad_pcb')
    with open(raw, 'w') as fh:
        fh.write(b.text())
    with open(raw.replace('.kicad_pcb', '.kicad_pro'), 'w') as fh:
        json.dump(SQ.project(spec), fh)
    return [pool.submit(fanout, raw, dict(spec, via=2.2, drill=0.3), *a)
            for a in (('none',), ('zero', '--same-net-pad-clearance', '0'))]


def family(fam, td, pool):
    """its bench, and its fanouts with no value, 0 and OWN, under way"""
    raw = os.path.join(td, fam + '.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                    '--family', fam, '--order', 'shuffle', '--seed', '0', '--fill', '0.5'], check=True, capture_output=True)
    run_utils.evidence(raw, 'the generated bench')
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        spec = json.load(fh)
    flag = '--same-net-pad-clearance'
    return spec, [pool.submit(fanout, raw, spec, *a) for a in (('none',), ('zero', flag, '0'), ('on', flag, str(OWN)))]


def rules(board, **kw):
    pro = board.replace('.kicad_pcb', '.kicad_pro')
    with open(pro) as fh:
        j = json.load(fh)
    j['board']['design_settings']['rules'].update(kw)
    for c in j['net_settings']['classes']:
        c.update({k: kw['min_' + k] for k in ('clearance', 'via_diameter') if 'min_' + k in kw})
    with open(pro, 'w') as fh:
        json.dump(j, fh)


def twin(td, pool):
    import test_qfn_lattice_stacked_twin as ST
    raw = os.path.join(td, 'twin.kicad_pcb')
    ST.alternate_board(raw, row=2.98)
    rules(raw, min_copper_edge_clearance=0.47, min_hole_to_hole=0.31, min_hole_clearance=0.19, min_via_annular_width=0.145)
    spec = dict(ref='U1', clearance=0.1, track=0.15, via=0.6, drill=0.3)
    return [pool.submit(fanout, raw, spec, *a, grid='0.05') for a in (('none',), ('on', '--same-net-pad-clearance', '0.23'))]


def dive(td, pool):
    """pin 4's pad below it right under it, and 0.1 mm further out"""
    import test_qfn_lattice_dives as DV
    raw, spec = DV.bench(td)
    raw, _ = DV.under(raw, td, spec)
    rules(raw, min_clearance=0.11, min_via_diameter=0.42)
    out = raw.replace('.kicad_pcb', '_out.kicad_pcb')
    with open(raw) as fh:
        t = re.sub(r'(\(layer "B\.Cu"\).*?\(at )([-\d.]+)', lambda m: f'{m[1]}{float(m[2]) - 0.1:g}', fh.read(), count=1, flags=re.S)
    with open(out, 'w') as fh:
        fh.write(t)
    shutil.copy(raw.replace('.kicad_pcb', '.kicad_pro'), out.replace('.kicad_pcb', '.kicad_pro'))
    return [pool.submit(fanout, b, dict(spec, clearance=0.11, track=0.13, via=0.42, drill=0.2), 'on',
                        '--same-net-pad-clearance', '0.24') for b in (raw, out)]


def joins(rec):
    return set((rec.get('twin_joins') or {}).get('U2') or ())


def main():
    from check_drc import run_drc
    foreign_pad()
    with tempfile.TemporaryDirectory() as td, ThreadPoolExecutor(4) as pool:
        fams = [(fam, rails, lanes, family(fam, td, pool)) for fam, rails, lanes in
                (('q40p4L8', ['41', '8'], 33), ('q20p65L4', ['21'], 17))]
        twins, dived, large = twin(td, pool), dive(td, pool), large_via(td, pool)
        for fam, rails, lanes, (spec, runs) in fams:
            print(fam)
            (b0, r0), (bz, _), (b1, r1) = (f.result() for f in runs)
            with contextlib.redirect_stdout(io.StringIO()):
                bad = [r for r in run_drc(b1, clearance=spec['clearance'], quiet=True, max_print=0, print_summary=False)
                       if not r.get('accepted')]
            in_pads = {p.split('.')[1] for p, g in near_own_pads(b0) if g < 0}
            ok('no value: vias in the rails\' pads and in a lane\'s', in_pads > set(rails), in_pads)
            ok('0: the same board', text(b0) == text(bz))
            ok('on: the lattice laid the part', r1.get('path', '').startswith('lattice'), r1.get('path'))
            ok('...no via in or near a pad of its net', not near_own_pads(b1), near_own_pads(b1))
            ok('...the exposed pad alone in supply_left', r1.get('supply_left') == rails[:1], r1.get('supply_left'))
            if '8' in rails:
                ends, vias = reach(b1, '+3V3', 'U1.8')
                ok('...pin 8 out to the boundary by a track on F.Cu, no via', (27.5, 31.0, 'F.Cu') in ends and any(x <= 25.6 and l == 'F.Cu' for x, _y, l in ends)
                   and not vias, (sorted(ends), len(vias)))
            ok(f'...all {lanes} lanes out by the lattice, none by a stub', r0.get('out') == r1.get('out') == lanes
               and not r1.get('open') and not r1.get('stubbed'), (r0.get('out'), r1))
            ok('...DRC-clean', not bad, bad[:3])
        print('a stacked twin')
        (b0, r0), (b1, r1) = (f.result() for f in twins)
        near = {p.split('.')[1] for p, _g in near_own_pads(b0, 0.23)}
        ok('no value: 8 joins, two with a via near a pad of their net', len(joins(r0)) == 8 and near == {'10', '15'},
           (joins(r0), near))
        ok('on: those two not joined, the other six as before', joins(r1) == joins(r0) - {'S10', 'S15'}, joins(r1))
        ok('...no via near a pad of its net', not near_own_pads(b1, 0.23), near_own_pads(b1, 0.23))
        print('a dive')
        for f, what, dives in zip(dived, ('the pin dives', 'the pad below too near: a lane'), ({'4': 'beside'}, {})):
            b, r = f.result()
            ok(what + ', no via near a pad of its net', (r.get('dives') or {}) == dives and not r.get('open')
               and not near_own_pads(b, 0.24), (r.get('dives'), r.get('open'), near_own_pads(b, 0.24)))
        print('a 2.2 mm via')
        (b0, r0), (bz, _) = (f.result() for f in large)
        ok('no value and 0: the same board, laid by the lattice', text(b0) == text(bz)
           and r0.get('path', '').startswith('lattice'), r0.get('path'))
    if FAILS:
        print(f'FAILED: {len(FAILS)} check(s)')
        return 1
    print('PASS: the lattice keeps the same-net pad via clearance')
    return 0


if __name__ == '__main__':
    sys.exit(main())
