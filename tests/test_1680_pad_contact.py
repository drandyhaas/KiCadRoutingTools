#!/usr/bin/env python3
"""#1680: a via or track lying on another net's pad is gone after a route step
that was asked to route its net, and the run says so when it is not.

A clearance step names a part it could not move off fanout copper on its
SHORTED line, and said the later route steps repair it. They had no way to: the
copper is the input's and a net that reads connected never routes, so the short
shipped under a clean exit.

The rig: a two-layer board where net /B runs U1.1 -> via -> U1.2, the via on the
back-side pad of C1, which is net /A.

1. The measure: `pad_contacts` names exactly what check_drc marks `short`, a
   track on a pad as well as a via, and exempts a net tie's partner pad.
2. The rip takes the via and the stubs that led to it, stops at the first node,
   and leaves alone copper of a net out of scope, locked copper and a protected
   net.
3. `route.py --nets /B`: the via is gone, /B connects, check_drc has no short,
   exit 0, and the run names what it took (`pad_contact_rips`). Both fronts: the
   engine's return_results path lists the via and its tracks for removal.
4. `route.py --nets /A`: /B is out of scope, the short stays, and the end of the
   run names it on the console, in JSON_SUMMARY_MIN and in --json-out.
5. check_complete names it among its reasons.
6. #1681's half: copper inside a pad's clearance but not on it stays where it
   is and is named `pad_grazes` at the end of the run, not `pad_contacts`.
7. What the run says it took out is off the board it ships also where it lays
   nothing: the net's other copper joins it ("nothing to route"), its pour joins
   it (the run goes on to the plane finalize), or it finds no other way: open,
   named as failed, and no reason for the improvement gate to bring the short
   back. Both fronts, the same copper.

Run:
    python3 tests/test_1680_pad_contact.py
"""
import contextlib
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
for _p in ('', 'py_router', 'py_placer', 'py_tools'):
    sys.path.insert(0, os.path.join(ROOT, _p))
sys.path.insert(0, TESTS_DIR)

from run_utils import check as run_check, evidence  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from pad_contact import pad_contacts, rip_pad_contacts  # noqa: E402

FAILS = []
VIA_AT = (20, 15)


def check(name, cond, detail=''):
    print(f"  {'PASS' if cond else 'FAIL'}: {name}"
          + (f"   [{detail}]" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def _pad(num, x, net, layer, name):
    return ('\t\t(pad "%s" smd rect (at %s 0) (size 1 1) (layers "%s") '
            '(net %d "%s") (uuid "p%s-%s"))\n'
            % (num, x, layer, net, name, name.strip('/'), num))


def _fp(ref, x, y, layer, pads, extra=''):
    return ('\t(footprint "t:%s" (layer "%s") (uuid "u%s") (at %s %s)\n'
            '\t\t(property "Reference" "%s" (at 0 0) (layer "F.SilkS"))\n%s%s\t)\n'
            % (ref, layer, ref, x, y, ref, extra, ''.join(pads)))


def _seg(x1, y1, x2, y2, layer, net, tag, width=0.25, locked=False):
    return ('\t(segment (start %s %s) (end %s %s) (width %s) (layer "%s") '
            '%s(net "%s") (uuid "%s"))\n'
            % (x1, y1, x2, y2, width, layer, '(locked yes) ' if locked else '',
               net, tag))


def _board(work, name, via_locked=False, copper=None, extra_fp='',
           project=None):
    """/B: U1.1 (F.Cu) -> via on C1.1 (B.Cu, net /A) -> U2.1 (F.Cu)."""
    vx, vy = VIA_AT
    nets = '\t(net 0 "")\n\t(net 1 "/A")\n\t(net 2 "/B")\n'
    fps = (_fp('U1', 10, 15, 'F.Cu', [_pad('1', 0, 2, 'F.Cu', '/B')])
           + _fp('U2', 30, 15, 'F.Cu', [_pad('1', 0, 2, 'F.Cu', '/B')])
           + _fp('C1', vx, vy, 'B.Cu', [_pad('1', 0, 1, 'B.Cu', '/A')])
           + _fp('J1', 20, 28, 'B.Cu', [_pad('1', 0, 1, 'B.Cu', '/A')])
           + extra_fp)
    if copper is None:
        copper = (_seg(10, 15, vx, vy, 'F.Cu', '/B', 's1')
                  + _seg(vx, vy, 30, 15, 'F.Cu', '/B', 's2')
                  + '\t(via (at %s %s) (size 0.6) (drill 0.3) '
                    '(layers "F.Cu" "B.Cu") %s(net "/B") (uuid "v1"))\n'
                  % (vx, vy, '(locked yes) ' if via_locked else ''))
    text = ('(kicad_pcb (version 20260206) (generator "pcbnew")\n'
            ' (general (thickness 1.6)) (paper "A4")\n'
            ' (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n'
            ' (setup)\n' + nets
            + ' (gr_rect (start 0 0) (end 40 40) (stroke (width 0.1) (type solid)) '
              '(fill none) (layer "Edge.Cuts"))\n'
            + fps + copper + ')\n')
    p = os.path.join(work, name + '.kicad_pcb')
    with open(p, 'w', encoding='utf-8') as fh:
        fh.write(text)
    with open(p[:-len('.kicad_pcb')] + '.kicad_pro', 'w', encoding='utf-8') as fh:
        json.dump(project or {'board': {'design_settings': {'rules': {}}}}, fh)
    return p


def _py(*argv):
    return [sys.executable, '-X', 'utf8', *argv]


def _drc(path, work, tag):
    """check_drc's items. Its exit is the verdict either way, so it is the JSON
    that is asserted, through `evidence`."""
    j = os.path.join(work, tag + '.json')
    subprocess.run(_py(os.path.join('py_router', 'check_drc.py'), path,
                       '--clearance', '0.1', '--json', j, '--quiet'),
                   cwd=ROOT, capture_output=True)
    with open(evidence(j), encoding='utf-8') as fh:
        return json.load(fh)['items']


def test_measure(work):
    print('The measure agrees with check_drc:')
    p = _board(work, 'via')
    rows = pad_contacts(parse_kicad_pcb(p))
    check('one row, the via on C1.1',
          [(r['pad'], r['net'], r['kind']) for r in rows] == [('C1.1', '/B', 'via')],
          str(rows))
    shorts = [i for i in _drc(p, work, 'via') if i.get('short')]
    check('check_drc marks that one pad-via `short`',
          [(i['type'], i.get('pad_ref')) for i in shorts] == [('pad-via', 'C1.1')],
          str(shorts))
    t = _board(work, 'track', copper=(
        _seg(10, 15, 19, 15, 'B.Cu', '/B', 'a') + _seg(19, 15, 30, 15, 'B.Cu', '/B', 'b')))
    rows = pad_contacts(parse_kicad_pcb(t))
    check('a track across the pad is a row too',
          [(r['pad'], r['kind']) for r in rows] == [('C1.1', 'track')], str(rows))
    clear = _board(work, 'clear', copper=_seg(10, 15, 30, 15, 'F.Cu', '/B', 'a'))
    check('copper on another layer is no contact',
          pad_contacts(parse_kicad_pcb(clear)) == [])
    tie = _fp('NT1', 20, 15, 'F.Cu', [_pad('1', 0, 1, 'F.Cu', '/A'),
                                      _pad('2', 0.6, 2, 'F.Cu', '/B')],
              extra='\t\t(net_tie_pad_groups "1, 2")\n')
    n = _board(work, 'tie', extra_fp=tie, copper=_seg(10, 15, 20.6, 15, 'F.Cu', '/B', 'a'))
    pcb = parse_kicad_pcb(n)
    check('a net tie partner pad is exempt',
          not [r for r in pad_contacts(pcb) if r['pad'].startswith('NT1')],
          str(pad_contacts(pcb)))
    tab = _fp('SH1', 20, 15, 'B.Cu', ['\t\t(pad "1" smd rect (at 8 0) (size 1 1) '
                                      '(layers "B.Cu") (uuid "tab"))\n'])
    n = _board(work, 'tab', extra_fp=tab, copper=_seg(28, 15, 28, 10, 'B.Cu', '/B', 'a'))
    check('a pad with no net shorts no two nets',
          pad_contacts(parse_kicad_pcb(n)) == [], str(pad_contacts(parse_kicad_pcb(n))))
    g = _board(work, 'graze', copper=_seg(10, 15.7, 30, 15.7, 'B.Cu', '/B', 'a'))
    pcb = parse_kicad_pcb(g)
    rows = pad_contacts(pcb, clearance=0.2)
    check('with a clearance a near miss is a row, not a short',
          [(r['pad'], r['short']) for r in rows] == [('C1.1', False)]
          and pad_contacts(pcb) == [], str(rows))


def test_rip(work):
    print('The rip:')
    pcb = parse_kicad_pcb(_board(work, 'rip'))
    got = rip_pad_contacts(pcb, {2}, None)
    check('takes the via and both stubs',
          len(got) == 1 and got[0]['removed_vias'] == 1 and got[0]['removed_tracks'] == 2
          and not pcb.vias and not pcb.segments, str(got))
    pcb = parse_kicad_pcb(_board(work, 'rip2'))
    check('a net out of scope is left alone',
          rip_pad_contacts(pcb, {1}, None) == [] and len(pcb.vias) == 1)
    pcb = parse_kicad_pcb(_board(work, 'rip3', via_locked=True))
    check('a locked via is left alone',
          rip_pad_contacts(pcb, {2}, None) == [] and len(pcb.vias) == 1)
    prot = _board(work, 'rip4', project={'board': {'design_settings': {'rules': {}}},
                                         'kicad_routing_tools': {
                                             'protected_nets': {'/B': 'matched'}}})
    pcb = parse_kicad_pcb(prot)
    check('a protected net is left alone',
          rip_pad_contacts(pcb, {2}, prot) == [] and len(pcb.vias) == 1)
    pcb = parse_kicad_pcb(prot)
    check('...unless the step names it exactly (#521)',
          len(rip_pad_contacts(pcb, {2}, prot, overrides=['/B'])) == 1)
    # A branch: the run stops at the junction, the far arm and trunk survive.
    vx, vy = VIA_AT
    branch = _board(work, 'rip5', copper=(
        _seg(vx, vy, 20, 10, 'F.Cu', '/B', 'stub1')
        + _seg(20, 10, 15, 10, 'F.Cu', '/B', 'stub2')       # junction at (15,10)
        + _seg(15, 10, 10, 10, 'F.Cu', '/B', 'arm1')
        + _seg(15, 10, 15, 5, 'F.Cu', '/B', 'arm2')
        + '\t(via (at %s %s) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") '
          '(net "/B") (uuid "v1"))\n' % (vx, vy)))
    pcb = parse_kicad_pcb(branch)
    got = rip_pad_contacts(pcb, {2}, None)
    check('the stub ends at the first junction',
          len(got) == 1 and got[0]['removed_tracks'] == 2 and len(pcb.segments) == 2,
          f"{got} left {len(pcb.segments)}")


def _route(work, inp, out, nets):
    j = out[:-len('.kicad_pcb')] + '.summary.json'
    return run_check(_py(os.path.join('py_router', 'route.py'), inp, out, '--nets',
                         *nets, '--clearance', '0.1', '--track-width', '0.25',
                         '--via-cost', '75',      # (what the boards here are made for: /A gets out from under /B's via by two)
                         '--json-out', j), accept=True, cwd=ROOT), j


def test_route_in_scope(work):
    print('route.py --nets /B repairs it:')
    p = _board(work, 'in')
    out = os.path.join(work, 'in_out.kicad_pcb')
    r, j = _route(work, p, out, ['/B'])
    pcb = parse_kicad_pcb(evidence(out))
    check('the via is off the pad', pad_contacts(pcb) == [] and not any(
        abs(v.x - VIA_AT[0]) < 0.3 and abs(v.y - VIA_AT[1]) < 0.3 for v in pcb.vias),
        str(pcb.vias))
    check('check_drc: no short', not [i for i in _drc(out, work, 'in_out') if i.get('short')])
    conn = run_check(_py(os.path.join('py_router', 'check_connected.py'), out,
                         '--nets', '/B'), accept=True, cwd=ROOT)
    check('/B connects', 'ALL NETS FULLY CONNECTED' in conn.stdout, conn.stdout[-300:])
    with open(evidence(j), encoding='utf-8') as fh:
        doc = json.load(fh)
    check('the run names what it took',
          [x['pad'] for x in doc.get('pad_contact_rips', [])] == ['C1.1'], str(doc.get('pad_contact_rips')))
    check('nothing is left to report', 'pad_contacts' not in doc)
    check('the console says so', 'Pad contacts: 1 via(s)/track(s)' in r.stdout)


def test_route_gui_front(work):
    print('The engine path the GUI takes lists the copper for removal:')
    from route import batch_route
    p = _board(work, 'gui')
    pcb = parse_kicad_pcb(p)
    with contextlib.redirect_stdout(io.StringIO()):
        res = batch_route(p, '', ['/B'], clearance=0.1, track_width=0.25,
                          pcb_data=pcb, return_results=True)
    rd = res[3]
    check('the via is on the removal list',
          [(round(v.x, 2), round(v.y, 2)) for v in rd.get('vias_to_remove', [])] == [VIA_AT],
          str(rd.get('vias_to_remove')))
    check('its tracks are too', len(rd.get('segments_to_remove', [])) == 2,
          str(rd.get('segments_to_remove')))
    check('nothing is left on the write model', rd.get('pad_contacts') == [],
          str(rd.get('pad_contacts')))


def test_route_out_of_scope(work):
    print('route.py --nets /A leaves it and says so:')
    p = _board(work, 'out')
    out = os.path.join(work, 'out_out.kicad_pcb')
    r, j = _route(work, p, out, ['/A'])
    check('the short is still on the board',
          [x['pad'] for x in pad_contacts(parse_kicad_pcb(evidence(out)))] == ['C1.1'])
    check('the console names it',
          'SHORTED on the board this run ships' in r.stdout and 'C1.1 (/A) on a /B via' in r.stdout,
          r.stdout[-600:])
    mins = [json.loads(l[len('JSON_SUMMARY_MIN: '):]) for l in r.stdout.splitlines()
            if l.startswith('JSON_SUMMARY_MIN: ')]
    check('JSON_SUMMARY_MIN names the pad',
          len(mins) == 1 and mins[0].get('pad_contacts') == ['C1.1'], str(mins))
    with open(evidence(j), encoding='utf-8') as fh:
        doc = json.load(fh)
    check('--json-out carries the row',
          [x['pad'] for x in doc.get('pad_contacts', [])] == ['C1.1'], str(doc.get('pad_contacts')))
    # Only the verdict's reason text is under test: --skip-slow keeps it quick.
    jc = os.path.join(work, 'cc.json')
    run_check(_py('check_complete.py', out, '--skip-slow', '--json', jc),
              code=4, refuse="on another net's pad", cwd=ROOT)
    with open(evidence(jc), encoding='utf-8') as fh:
        cc = json.load(fh)
    check('check_complete names it among its reasons',
          'C1.1' in cc.get('reason', '') and 'on another net' in cc.get('reason', ''),
          cc.get('reason', ''))


def test_route_graze(work):
    print('A graze stays and is named apart from a short:')
    # The /B track runs 0.05 mm off C1.1 on B.Cu: inside 0.1, not touching.
    p = _board(work, 'grz', copper=(
        _seg(10, 15.675, 30, 15.675, 'B.Cu', '/B', 'a')
        + '\t(via (at 10 15.675) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") '
          '(net "/B") (uuid "v1"))\n'
        + '\t(via (at 30 15.675) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") '
          '(net "/B") (uuid "v2"))\n'
        + _seg(10, 15, 10, 15.675, 'F.Cu', '/B', 'b')
        + _seg(30, 15, 30, 15.675, 'F.Cu', '/B', 'c')))
    out = os.path.join(work, 'grz_out.kicad_pcb')
    r, j = _route(work, p, out, ['/B'])
    mins = [json.loads(l[len('JSON_SUMMARY_MIN: '):]) for l in r.stdout.splitlines()
            if l.startswith('JSON_SUMMARY_MIN: ')]
    check('JSON_SUMMARY_MIN names the graze',
          len(mins) == 1 and mins[0].get('pad_grazes') == ['C1.1']
          and 'pad_contacts' not in mins[0], str(mins))
    check('the console says NOT CLEAR', 'NOT CLEAR on the board this run ships' in r.stdout,
          r.stdout[-500:])
    with open(evidence(j), encoding='utf-8') as fh:
        doc = json.load(fh)
    check('--json-out carries it',
          [x['pad'] for x in doc.get('pad_grazes', [])] == ['C1.1'], str(doc.get('pad_grazes')))


def _via(x, y, net, tag):
    return ('\t(via (at %s %s) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net "%s") (uuid "%s"))\n'
            % (x, y, net, tag))


def _pour(net, layer, x0, y0, x1, y1):
    pts = ' '.join('(xy %s %s)' % q for q in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)))
    return ('\t(zone (net "%s") (net_name "%s") (layer "%s") (uuid "z") (hatch edge 0.5) '
            '(connect_pads yes (clearance 0.2)) (min_thickness 0.2)\n\t\t(fill yes (thermal_gap 0.2) '
            '(thermal_bridge_width 0.3)) (polygon (pts %s))\n\t\t(filled_polygon (layer "%s") (pts %s)))\n'
            % (net, net, layer, pts, layer, pts))


#: a track of /B across C1.1, from one via to another: what lies on the pad
OVER = (_via(15, 15, '/B', 'v1') + _seg(15, 15, 25, 15, 'B.Cu', '/B', 'over')
        + _via(25, 15, '/B', 'v2'))
#: a wall from edge to edge on both layers, shut on C1.1 (locked: it stays)
WALL = ''.join(_seg(20, a, 20, b, layer, '/W', f'w{k}', 0.4, locked=True) for k, (layer, a, b) in
               enumerate((('F.Cu', 0.25, 39.75), ('B.Cu', 0.25, 14.2), ('B.Cu', 15.8, 39.75))))


def test_nothing_laid(work):
    print('A run that lays nothing ships the board it says it ships:')
    from route import batch_route
    cases = {
        # joined by its own straight track, the via beside it all the same
        'joined': (_seg(10, 15, 30, 15, 'F.Cu', '/B', 'a') + _via(20, 15, '/B', 'v')
                   + _seg(20, 15, 20, 20, 'B.Cu', '/B', 'tail'), 'nothing to route', []),
        'poured': (_pour('/B', 'F.Cu', 5, 10, 35, 20) + OVER, 'continuing to the plane finalize', []),
        'no way': (_seg(10, 15, 15, 15, 'F.Cu', '/B', 'a') + OVER + _seg(25, 15, 30, 15, 'F.Cu', '/B', 'b')
                   + WALL, 'Single-ended:  0/1 routed', ['/B'])}
    for name, (copper, takes, open_) in cases.items():
        tag = 'lays_' + name.replace(' ', '_')
        p = _board(work, tag, copper=copper)
        check(f'{name}: the board as given has the short',
              {r['pad'] for r in pad_contacts(parse_kicad_pcb(p))} == {'C1.1'})
        out = os.path.join(work, tag + '_out.kicad_pcb')
        r, j = _route(work, p, out, ['/B'])
        check(f'{name}: the run takes the way that is meant', takes in r.stdout, r.stdout[-400:])
        check(f'{name}: it says it took the short out', "lie on another net's pad; taken out" in r.stdout)
        shipped = parse_kicad_pcb(evidence(out))
        check(f'{name}: and the file it wrote has none', pad_contacts(shipped) == [],
              str(pad_contacts(shipped)))
        with open(evidence(j), encoding='utf-8') as fh:
            doc = json.load(fh)
        check(f'{name}: --json-out names it, and what is open',
              {x['pad'] for x in doc.get('pad_contact_rips') or []} == {'C1.1'}
              and (doc.get('failed_single') or []) == open_, str(doc)[:300])
        check(f'{name}: the gate does not bring it back',
              (doc.get('improvement_gate') or {}).get('verdict') != 'reject', str(doc.get('improvement_gate')))
        # the plugin's front: what is left of the live board, with what the run adds
        pcb = parse_kicad_pcb(p)
        given = list(pcb.segments), list(pcb.vias)
        with contextlib.redirect_stdout(io.StringIO()):
            rd = batch_route(p, '', ['/B'], layers=['F.Cu', 'B.Cu'], clearance=0.1,
                             track_width=0.25, pcb_data=pcb, return_results=True)[3]
        gone = {id(x) for x in rd['segments_to_remove'] + rd['vias_to_remove']}
        segs = [s for s in given[0] if id(s) not in gone] + [s for q in rd['results'] for s in q['new_segments']]
        vias = [v for v in given[1] if id(v) not in gone] + [v for q in rd['results'] for v in q['new_vias']]
        check(f'{name}: the plugin\'s board has none either', pad_contacts(parse_kicad_pcb(p), segs, vias) == [],
              str(rd['segments_to_remove']))
        from improvement_gate import copper_signature
        two = [copper_signature(a, b, lambda n, q=q: q.nets[n].name) for a, b, q in
               ((segs, vias, pcb), (shipped.segments, shipped.vias, shipped))]
        check(f'{name}: the same copper on both fronts', two[0] == two[1], str(two))


def main():
    work = tempfile.mkdtemp(prefix='t1680_')
    try:
        test_measure(work)
        test_rip(work)
        test_route_in_scope(work)
        test_route_gui_front(work)
        test_route_out_of_scope(work)
        test_route_graze(work)
        test_nothing_laid(work)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print(f"{'FAILED: ' + ', '.join(FAILS) if FAILS else 'OK'}")
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
