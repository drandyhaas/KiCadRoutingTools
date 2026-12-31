#!/usr/bin/env python3
"""THE LATTICE KEEPS THE SAME-NET PAD VIA CLEARANCE: with the step's --same-net-pad-clearance above 0 no via of the QFN
lattice stands in or nearer than that to an SMD pad of its own net, whatever the net: signal, rail or ground.

The bench: a 0.4 mm QFN-40 and a 0.65 mm QFN-20 (tests/stress/qfn_synth) at the vias their board rules give. With no value
the lattice puts vias in the pins of some lanes, in a +3V3 pin of the first and in the grounded exposed pad of each.

1. THE WITNESS: no value, and 0: those vias in pads of their own nets, the two boards the same.
2. THE VALUE ON: none in or near one, the pins that lost their supply via in supply_left, every lane out (by the stub fanout
   where the lattice's own way had such a via), the board DRC-clean at the step's clearance.
3. A FOREIGN PAD: a via nearer than the value to a pad of another net is not this rule's.
4. A STACKED TWIN (test_qfn_lattice_stacked_twin's, a pad row of 2.98 mm, a board of wide hole and edge rules): with no
   value 8 nets joined, two of the joins' vias nearer than 0.23 to a pad of their net; at 0.23 those two left out alone.
5. A DIVE (test_qfn_lattice_dives' pin 4, a pad of its net under it): its via 0.24 from both pads; with that pad 0.1 mm
   further out the via would be too near it, and the pin gets a lane instead.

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


def family(fam, td, pool):
    from check_drc import run_drc
    raw = os.path.join(td, fam + '.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                    '--family', fam, '--order', 'shuffle', '--seed', '0', '--fill', '0.5'], check=True, capture_output=True)
    run_utils.evidence(raw, 'the generated bench')
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        spec = json.load(fh)
    flag = '--same-net-pad-clearance'
    (b0, r0), (bz, _), (b1, r1) = pool.map(lambda a: fanout(raw, spec, *a), (
        ('none',), ('zero', flag, '0'), ('on', flag, str(OWN))))
    return spec, b0, r0, bz, b1, r1, [r for r in run_drc(b1, clearance=spec['clearance'], quiet=True, max_print=0,
                                                       print_summary=False) if not r.get('accepted')]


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
    foreign_pad()
    with tempfile.TemporaryDirectory() as td, ThreadPoolExecutor(4) as pool:
        twins, dived = twin(td, pool), dive(td, pool)
        for fam, rails in (('q40p4L8', ['41', '8']), ('q20p65L4', ['21'])):
            print(fam)
            with contextlib.redirect_stdout(io.StringIO()):
                spec, b0, r0, bz, b1, r1, bad = family(fam, td, pool)
            in_pads = {p.split('.')[1] for p, g in near_own_pads(b0) if g < 0}
            ok('no value: vias in the rails\' pads and in a lane\'s', in_pads > set(rails), in_pads)
            ok('0: the same board', text(b0) == text(bz))
            ok('on: the lattice laid the part', r1.get('path', '').startswith('lattice'), r1.get('path'))
            ok('...no via in or near a pad of its net', not near_own_pads(b1), near_own_pads(b1))
            ok('...the rails\' pins in supply_left', r1.get('supply_left') == rails, r1.get('supply_left'))
            ok('...every lane out', r1.get('out') and not r1.get('open')
               and r1['out'] + len(r1.get('stubbed') or ()) == r0.get('out'), (r0.get('out'), r1))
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
    if FAILS:
        print(f'FAILED: {len(FAILS)} check(s)')
        return 1
    print('PASS: the lattice keeps the same-net pad via clearance')
    return 0


if __name__ == '__main__':
    sys.exit(main())
