#!/usr/bin/env python3
"""THE QFN LATTICE METHOD'S PARTNERS (qfn_fanout/lattice_method.py: partner_census, partner_group, _group_fanout), on
a generated bench (tests/stress/qfn_synth/synth_qfn.py, order conn:1): a 0.5 mm QFN-32 on two layers whose 28 signals
go to one fine-pitch two-row connector beside it, every one of them to the connector alone -- the connector is the
QFN's SATELLITE.

1. THE RULE: the two are partners, the QFN planned first (of two with as many lanes, the one with more pads). Not
   partners: the connector on the other side; its pins drilled (a through-hole part); 6 mm further off (past
   PARTNER_GAP); the room between them covered by another part's pads; 20 of its nets on a third part as well (a bus:
   those lanes are not the two parts' own).
2. THE GROUP IS LAID IN THE PART'S STEP: `qfn_fanout.py --method lattice` on the QFN lays the connector too -- both
   path lattice, every lane out, each naming the other its partner, the QFN planned first; the output project records
   both laid (qfn_lattice_parts, with their partners); DRC-clean at the step's clearance. The step on the connector after
   it lays nothing (already-laid), the board passed through. Before, the QFN's step laid the QFN alone: the connector
   in the step's fanout_paths is checked first.
3. THE GROUP IS LAID IN THE FIRST STEP OF ANY OF ITS PARTS: the step on the connector lays both, the QFN planned first.
4. A PARTNER FANNED BEFORE (a track of its net on one of its signal pads) is left out: the QFN laid alone.
5. THE GROUP CANNOT BE LAID (the connector's lattice raises): the QFN laid alone by the lattice, and the step says why.
6. The witness: with the rule's lane floor past every part's lanes, no group -- the QFN laid alone.
"""
import contextlib
import copy
import io
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
import run_utils  # noqa: E402

FAILS = []
QFN = os.path.join(ROOT, 'py_router', 'qfn_fanout.py')
PART, SAT = 'U1', 'J1'


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def bench(td):
    raw = os.path.join(td, 'q32p5_conn1.kicad_pcb')
    subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py'), raw,
                    '--family', 'q32p5', '--order', 'conn:1', '--seed', '0', '--fill', '0.5'], check=True, capture_output=True)
    run_utils.evidence(raw, 'the generated bench')
    with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
        spec = json.load(fh)
    pcb = parse(raw)
    ok('the bench: a QFN and a connector, each a row part', spec['ref'] == PART and SAT in pcb.footprints,
       sorted(pcb.footprints)[:6])
    return raw, spec


def fanout(board, out, spec, ref, *extra):
    """qfn_fanout.py --method lattice on part `ref` of `board` -> `out`: its JSON_SUMMARY"""
    argv = [sys.executable, '-X', 'utf8', QFN, board, '--output', out, '--component', ref, '--method', 'lattice',
            '--clearance', str(spec['clearance']), '--width', str(spec['track']), '--via-size', str(spec['via']),
            '--via-drill', str(spec['drill'])] + list(extra)
    r = run_utils.check(argv, accept=True)
    run_utils.evidence(out, 'the fanout\'s board')
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith('JSON_SUMMARY: ')), None)
    ok(f'{os.path.basename(out)}: a JSON_SUMMARY', line is not None, r.stdout[-300:])
    return (json.loads(line[len('JSON_SUMMARY: '):]) if line else {}), r.stdout


def drc(board, clearance):
    from check_drc import run_drc
    with contextlib.redirect_stdout(io.StringIO()):
        rows = run_drc(board, clearance=clearance, quiet=True, max_print=0, print_summary=False)
    return [r for r in rows if not r.get('accepted')]


def copper(path):
    p = parse(path)
    return (sorted((round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4), round(s.end_y, 4), s.layer) for s in p.segments),
            sorted((round(v.x, 4), round(v.y, 4)) for v in p.vias))


def in_process(raw, spec, patch=None, edit=None, knobs=None):
    """qfn_fanout's engine in this process on the QFN, --method lattice: the board parsed and given to `edit`, the
    lattice's lay_part patched by `patch`, the module's `knobs` set for the call. (LAST_PARTS, the step's output)"""
    import qfn_fanout
    from qfn_fanout import lattice_method as LM
    QL, _RE = LM._lattice_modules()
    pcb = parse(raw)
    if edit:
        edit(pcb)
    was, saved = QL.lay_part, {k: getattr(LM, k) for k in (knobs or {})}
    if patch:
        QL.lay_part = patch(was)
    for k, v in (knobs or {}).items():
        setattr(LM, k, v)
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            qfn_fanout.generate_qfn_fanout(pcb.footprints[PART], pcb, method='lattice', clearance=spec['clearance'],
                                           track_width=spec['track'], via_size=spec['via'], via_drill=spec['drill'])
    finally:
        QL.lay_part = was
        for k, v in saved.items():
            setattr(LM, k, v)
    return {k: dict(v) for k, v in LM.LAST_PARTS.items()}, buf.getvalue()


def the_rule(raw):
    print('1. the rule')
    from qfn_fanout import lattice_method as LM
    if not hasattr(LM, 'partner_census'):
        ok('the method finds partners on the board (lattice_method.partner_census)', False, 'no partner rule in the method')
        return

    def partners(edit=None):
        pcb = parse(raw)
        if edit:
            edit(pcb)
        return pcb, [(r['a'], r['b']) for r in LM.partner_census(pcb)]
    pcb, got = partners()
    ok('the connector is the QFN\'s partner', got == [(SAT, PART)], got)
    ok('...the QFN planned first', LM.partner_group(pcb, SAT) == [PART, SAT], LM.partner_group(pcb, SAT))

    def other_side(p):
        p.footprints[SAT].layer = p.board_info.copper_layers[-1]

    def drilled(p):
        for q in p.footprints[SAT].pads:
            q.drill = 0.3

    def further(p):
        for q in p.footprints[SAT].pads:
            q.global_x -= 6.0

    def covered(p):
        a, b = LM._pads_box(p.footprints[SAT].pads), LM._pads_box(p.footprints[PART].pads)
        cx, cy = (a[2] + b[0]) / 2, (max(a[1], b[1]) + min(a[3], b[3])) / 2
        other = next(f for r_, f in sorted(p.footprints.items()) if r_ not in (PART, SAT) and f.pads)
        for q in other.pads[:1]:
            q.global_x, q.global_y, q.size_x, q.size_y = cx, cy, (b[0] - a[2]) * 0.6, (min(a[3], b[3]) - max(a[1], b[1])) * 0.4

    def bus(p):
        other = next(f for r_, f in sorted(p.footprints.items()) if r_ not in (PART, SAT) and f.pads)
        for n in sorted({q.net_id for q in p.footprints[SAT].pads if q.net_id})[:20]:
            q = copy.copy(other.pads[0])
            q.net_id = n
            p.nets[n].pads.append(q)
    for what, edit in (('on the other side', other_side), ('its pins drilled', drilled), ('6 mm further off', further),
                       ('the room between covered', covered), ('20 of its nets on a third part', bus)):
        _p, got = partners(edit)
        ok(f'not partners: the connector {what}', not got, got)


def group_in_the_step(td, raw, spec):
    print('2. the group is laid in the part\'s step')
    out = os.path.join(td, 'grp.kicad_pcb')
    js, txt = fanout(raw, out, spec, PART)
    fp = js.get('fanout_paths') or {}
    # (the reason first: the connector laid in the QFN's step)
    ok(f'the partner {SAT} is laid in {PART}\'s step', SAT in fp, f'fanout_paths names {sorted(fp)} only')
    for r, o in ((PART, SAT), (SAT, PART)):
        p = fp.get(r) or {}
        ok(f'{r}: path lattice, every lane out, its partner {o}',
           p.get('path') == 'lattice' and p.get('lanes') and p.get('out') == p.get('lanes') and p.get('partners') == [o], p)
    ok(f'{PART} planned first', 'planned first' in (fp.get(PART) or {}).get('why', '')
       and 'planned first' not in (fp.get(SAT) or {}).get('why', ''), {r: (fp.get(r) or {}).get('why') for r in fp})
    with open(out[:-len('.kicad_pcb')] + '.kicad_pro') as fh:
        rec = (json.load(fh).get('kicad_routing_tools') or {}).get('qfn_lattice_parts') or {}
    ok('the project records both laid, each with its partner', (rec.get(PART) or {}).get('partners') == [SAT]
       and (rec.get(SAT) or {}).get('partners') == [PART], rec)
    p = parse(out)
    on = {q.net_id for q in p.footprints[SAT].pads if q.net_id}
    ok('the connector carries its lanes\' copper', any(s.net_id in on for s in p.segments), len(p.segments))
    bad = drc(out, spec['clearance'])
    ok('DRC-clean at the step\'s clearance', not bad, [(b.get('type'), b.get('message', '')[:80]) for b in bad[:4]])
    again = os.path.join(td, 'again.kicad_pcb')
    js2, _ = fanout(out, again, spec, SAT)
    ok(f'the step on {SAT} after it: already-laid', ((js2.get('fanout_paths') or {}).get(SAT) or {}).get('path') == 'already-laid',
       js2.get('fanout_paths'))
    ok('...the board passed through', copper(again) == copper(out))


def group_in_the_partners_step(td, raw, spec):
    print('3. the group is laid in the first step of any of its parts')
    js, _ = fanout(raw, os.path.join(td, 'sat_first.kicad_pcb'), spec, SAT)
    fp = js.get('fanout_paths') or {}
    ok(f'{SAT}\'s step lays both', all((fp.get(r) or {}).get('path') == 'lattice' for r in (PART, SAT)), fp)
    ok(f'...{PART} planned first', 'planned first' in (fp.get(PART) or {}).get('why', ''), (fp.get(PART) or {}).get('why'))


def fanned_before(raw, spec):
    print('4. a partner fanned before is left out')
    from kicad_parser import Segment

    def edit(p):
        q = next(q for q in p.footprints[SAT].pads if q.net_id)
        p.segments.append(Segment(start_x=q.global_x, start_y=q.global_y, end_x=q.global_x - 0.5, end_y=q.global_y,
                                  width=spec['track'], layer=p.board_info.copper_layers[0], net_id=q.net_id))
    parts, txt = in_process(raw, spec, edit=edit)
    ok(f'{PART} laid alone by the lattice', (parts.get(PART) or {}).get('path') == 'lattice' and SAT not in parts, parts)
    ok('...and the step says why', 'laid or fanned in an earlier step' in txt, txt[-300:])


def group_fails(raw, spec):
    print('5. the group cannot be laid: the part alone')

    def patch(lay):
        def boom(board, ref, rules, **kw):
            if ref == SAT:
                raise RuntimeError('the partner\'s lattice could not be laid')
            return lay(board, ref, rules, **kw)
        return boom
    parts, txt = in_process(raw, spec, patch=patch)
    ok(f'{PART} laid alone by the lattice', (parts.get(PART) or {}).get('path') == 'lattice' and SAT not in parts, parts)
    ok('...and the step says why', 'the partner group cannot be laid' in txt and 'could not be laid' in txt, txt[-300:])


def witness(raw, spec):
    print('6. witness: the rule decides the group')
    from qfn_fanout import lattice_method as LM
    if not hasattr(LM, 'PARTNER_LANES'):
        ok('the method has a partner rule (lattice_method.PARTNER_LANES)', False, 'no partner rule in the method')
        return
    parts, _ = in_process(raw, spec, knobs={'PARTNER_LANES': 10 ** 6})
    ok(f'with no part a partner, {PART} is laid alone', (parts.get(PART) or {}).get('path') == 'lattice' and SAT not in parts,
       parts)


def main():
    with tempfile.TemporaryDirectory() as td:
        raw, spec = bench(td)
        group_in_the_step(td, raw, spec)
        the_rule(raw)
        group_in_the_partners_step(td, raw, spec)
        fanned_before(raw, spec)
        group_fails(raw, spec)
        witness(raw, spec)
    print(f'\n{len(FAILS)} failure(s)' + (': ' + '; '.join(FAILS) if FAILS else ''))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
