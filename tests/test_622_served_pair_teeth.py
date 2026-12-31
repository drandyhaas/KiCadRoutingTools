#!/usr/bin/env python3
"""The TEETH the bus step lays for a served array's differential pairs (awx/served_pairs.py), and the chain's hand-off
of them (py_router/autoroute.py).

  python3 tests/test_622_served_pair_teeth.py

A synthetic board: an 8 x 8 ball array at 0.8 mm, every ball of a net served as a bus step serves it -- a dog-bone via
half a pitch off on each axis, a track from the ball to it -- and three pairs no bus routes:
  * A, stacked in the array's two last rows (its way out the face next to it);
  * B, stacked two rows further in, under a column whose own vias leave no pair's room, so its only way out is the
    column A's escape stands in (the ball between them has no via, as a field leaves some);
  * C, in a corner, with another net's track across both its faces' ways out on every layer;
  * D, on the array's other edge, ending on a part with pads on both outer faces (card-edge fingers);
  * E, in the last rows like A, its length matched by a skew rule to another net's.
Each far end is a pair of pads off the array.

T1 THE TEETH: A gets a tooth from its balls (its escape taken up), B a tooth from the field's vias (kept), its back
   leg passing the front via, its legs at the pair step's spacing past the array with the setback clear -- B's tooth
   needs A's escape gone, and the choice holds that; C gets none, and the record names the track; D gets none, for
   its fingers; E gets none, for its skew rule; the board grades as clean as before.
T2 THE HAND-OFF: bus_handoff reads the record (`teeth`), served_pair_legs leaves A and B out of the re-fan and keeps C,
   and A and B are not handed on, so the pair step still routes them.
T3 THE PAIR STEP GOES ON: route_diff on the teeth board routes B coupled from its tooth; on the field as the bus step
   left it (B's dog-bones stacked a pitch apart) it does not.
T4 ONLY A SERVED ARRAY: on the board as the step was given it (a group that laid nothing), no tooth is laid, the record
   names the array unserved, and the hand-off reads it as not served, so the chain fans it out.
T5 NOBODY SHUT IN: a ball let out flat between two legs, its track ending past the array's last row with no via: a tooth
   whose legs come together over that end leaves it no place for a via and is refused; one whose legs run on, or come
   together a via's room farther out, is not; nor is one where the end had no way on before.
T6 ONE WAY OUT A LEG: the field runs a served ball's net on from its via to the array's edge. B's tooth from the vias is
   the same with such ways on standing in its lines, and they are gone: each leg has one end, the tooth's; what the
   ball and its via have stays, and so does the way on of a pair with no tooth.
T8 WHAT IT LIES ON: a small part's pad beneath the array has a way out of its own, and the tooth of its net comes to lie along that way, a fraction of
   a track beside it. Where the tooth joins the pad without that way it goes; else its end is joined to the tooth's: two ends side by side count as a
   violation, and the chain gave up nine buses laid clean for one.
T9 JOINED ALREADY: a pair whose two lines are both joined to their far pads stays as it lies; with one of them open it goes on as before. (The step joined a strobe's two lines
   last, took them for a pair no bus has and took their way up for a tooth: they shipped open, after a grade without a net open.)
T7 THE SAME TEETH IN EVERY RUN: what a tooth needs taken up first is asked of the solver in one order, whichever way
   round it is read: read as its set came, which of two teeth of one price was taken changed from run to run.
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

BAD = []
PITCH, X0, Y0, N = 0.8, 60.0, 60.0, 8
VIA, DRILL, TRACK, CLEAR = 0.45, 0.2, 0.1, 0.1
NETS = {1: 'SA_P', 2: 'SA_N', 3: 'SB_P', 4: 'SB_N', 5: 'SC_P', 6: 'SC_N', 7: 'GND', 8: 'LANE', 9: 'SD_P', 10: 'SD_N',
        11: 'SE_P', 12: 'SE_N', 13: 'SX'}
PAIRS = {(3, 6): 1, (3, 7): 2, (4, 4): 3, (4, 5): 4, (0, 0): 5, (0, 1): 6, (7, 3): 9, (7, 4): 10,
         (6, 6): 11, (6, 7): 12, (7, 0): 13}
# (E's length matched to another net's by a skew rule of the board's, beside the board as KiCad keeps it)
DRU = ('(version 1)\n(rule MATCHED\n  (condition "A.NetName == \'SE_P\' || A.NetName == \'SE_N\' || '
       'A.NetName == \'SX\'")\n  (constraint skew (max 1mm)))\n')
NO_NET = {(3, 5)}
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu']


def check(ok, what):
    print(('ok    ' if ok else 'FAIL  ') + what)
    if not ok:
        BAD.append(what)


def ball(i, j):
    return X0 + i * PITCH, Y0 + j * PITCH


def net_of(i, j):
    if (i, j) in NO_NET:
        return 0
    return PAIRS.get((i, j), 7)


def board_text(copper=True, bare=()):
    """The synthetic board; COPPER False: its parts alone (the board the bus step was given); BARE: the balls with no copper"""
    out = ['(kicad_pcb\n\t(version 20241229)\n\t(generator "synth")\n\t(general\n\t\t(thickness 1.6)\n\t)\n',
           '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(4 "In1.Cu" signal)\n\t\t(6 "In2.Cu" signal)\n'
           '\t\t(2 "B.Cu" signal)\n\t\t(25 "Edge.Cuts" user)\n\t)\n', '\t(net 0 "")\n']
    out += ['\t(net %d "%s")\n' % (k, v) for k, v in NETS.items()]
    out.append('\t(gr_rect\n\t\t(start 40 40)\n\t\t(end 90 90)\n\t\t(layer "Edge.Cuts")\n\t\t(uuid "edge")\n\t)\n')
    pads = []
    for i in range(N):
        for j in range(N):
            n = net_of(i, j)
            pads.append('\t\t(pad "%s%d" smd circle\n\t\t\t(at %.3f %.3f)\n\t\t\t(size 0.4 0.4)\n\t\t\t(layers "F.Cu")\n'
                        '\t\t\t(net %d "%s")\n\t\t\t(uuid "u1-%d-%d")\n\t\t)\n'
                        % (chr(65 + j), i + 1, i * PITCH, j * PITCH, n, NETS.get(n, ''), i, j))
    out.append('\t(footprint "test:BGA64"\n\t\t(layer "F.Cu")\n\t\t(uuid "u1")\n\t\t(at %s %s)\n'
               '\t\t(property "Reference" "U1"\n\t\t\t(at 0 0)\n\t\t)\n%s\t)\n' % (X0, Y0, ''.join(pads)))
    # the far ends: A's and B's south of the array, C's west of it, each P then N
    xa = ball(3, 0)[0] - 0.4
    for ref, (x, y), (p, n), dx, dy in (('J1', (xa, 76.0), (1, 2), 0.5, 0.0), ('J2', (xa + 3.0, 76.0), (3, 4), 0.5, 0.0),
                                       ('J3', (47.0, 60.2), (5, 6), 0.0, 0.5), ('J4', (80.0, 62.4), (9, 10), 0.0, 0.5),
                                       ('J5', (68.0, 76.0), (11, 12), 0.5, 0.0)):
        # (J4 is plated on both faces, as card-edge fingers are: a third pad on the other face)
        back = ('\t\t(pad "3" smd rect\n\t\t\t(at 0 2)\n\t\t\t(size 0.3 0.6)\n\t\t\t(layers "B.Cu")\n'
                '\t\t\t(net 0 "")\n\t\t\t(uuid "j4-b")\n\t\t)\n') if ref == 'J4' else ''
        if ref == 'J5':
            # (the net E is matched to ends here too)
            back = ('\t\t(pad "3" smd rect\n\t\t\t(at 1 0)\n\t\t\t(size 0.3 0.6)\n\t\t\t(layers "F.Cu")\n'
                    '\t\t\t(net 13 "SX")\n\t\t\t(uuid "j5-3")\n\t\t)\n')
        out.append('\t(footprint "test:PAIR"\n\t\t(layer "F.Cu")\n\t\t(uuid "%s")\n\t\t(at %s %s)\n'
                   '\t\t(property "Reference" "%s"\n\t\t\t(at 0 0)\n\t\t)\n' % (ref.lower(), x, y, ref)
                   + ''.join('\t\t(pad "%d" smd rect\n\t\t\t(at %s %s)\n\t\t\t(size 0.3 0.6)\n\t\t\t(layers "F.Cu")\n'
                             '\t\t\t(net %d "%s")\n\t\t\t(uuid "%s-%d")\n\t\t)\n'
                             % (k + 1, k * dx, k * dy, nid, NETS[nid], ref.lower(), k) for k, nid in enumerate((p, n)))
                   + back + '\t)\n')
    if copper:
        for i in range(N):
            for j in range(N):
                n = net_of(i, j)
                if not n or (i, j) in bare:
                    continue
                x, y = ball(i, j)
                out.append('\t(via\n\t\t(at %.3f %.3f)\n\t\t(size %s)\n\t\t(drill %s)\n\t\t(layers "F.Cu" "B.Cu")\n'
                           '\t\t(net %d)\n\t\t(uuid "v-%d-%d")\n\t)\n' % (x - 0.4, y + 0.4, VIA, DRILL, n, i, j))
                out.append('\t(segment\n\t\t(start %.3f %.3f)\n\t\t(end %.3f %.3f)\n\t\t(width %s)\n\t\t(layer "F.Cu")\n'
                           '\t\t(net %d)\n\t\t(uuid "s-%d-%d")\n\t)\n' % (x, y, x - 0.4, y + 0.4, TRACK, n, i, j))
        # another net's track across both of C's ways out (west and north of the array's corner), on every layer
        for k, L in enumerate(LAYERS):
            for (a, b) in (((59.0, 58.6), (59.0, 63.5)), ((58.6, 59.0), (63.5, 59.0))):
                out.append('\t(segment\n\t\t(start %s %s)\n\t\t(end %s %s)\n\t\t(width %s)\n\t\t(layer "%s")\n'
                           '\t\t(net 8)\n\t\t(uuid "lane-%d-%s")\n\t)\n' % (a[0], a[1], b[0], b[1], TRACK, L, k, a[0]))
    out.append(')\n')
    return ''.join(out)


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def drc_count(path):
    r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'check_drc.py'), path, '--clearance', str(CLEAR),
                        '--clearance-margin', '0.1'], capture_output=True, text=True, timeout=600)
    m = re.search(r'FOUND (\d+) DRC', r.stdout + r.stderr)
    return int(m.group(1)) if m else (0 if 'EXIT=0' in r.stdout + r.stderr else None)


def main():
    work = tempfile.mkdtemp(prefix='teeth622_')
    field = os.path.join(work, 'field.kicad_pcb')
    pre = os.path.join(work, 'pre.kicad_pcb')
    teeth_b = os.path.join(work, 'teeth.kicad_pcb')
    with open(field, 'w') as f:
        f.write(board_text())
    with open(field[:-len('.kicad_pcb')] + '.kicad_dru', 'w') as f:
        f.write(DRU)
    with open(pre, 'w') as f:
        f.write(board_text(copper=False))
    pf = parse(field)
    check(len(pf.vias) == N * N - len(NO_NET) and 'U1' in pf.footprints,
          f'LIVENESS: the synthetic field parses with its {N * N - len(NO_NET)} dog-bones')

    # ---- T1
    try:
        import served_pairs as sp
    except ImportError as e:
        check(False, f'T1: the bus step lays no teeth (awx/served_pairs.py: {e})')
        sp = None
    rec = None
    if sp is not None:
        import autoroute as ar
        width, gap = ar.pair_step_sizes(field)
        with contextlib.redirect_stdout(io.StringIO()):
            rec = sp.lay_teeth(field, teeth_b, before=pre, arrays=['U1'],
                               sizes=dict(clearance=CLEAR, track_width=TRACK, via_size=VIA, via_drill=DRILL),
                               log=lambda *a, **k: None)
        by = {tuple(t['legs']): t for t in rec['teeth']}
        a_, b_ = by.get(('SA_P', 'SA_N')), by.get(('SB_P', 'SB_N'))
        check(a_ is not None and a_['kind'] == 'pad' and a_['layer'] == 'F.Cu',
              f"T1: the pair in the last rows leaves from its balls on their own layer (got {a_})")
        check(b_ is not None and b_['kind'] == 'via' and b_['layer'] != 'F.Cu',
              f"T1: the pair further in leaves from the field's vias on a layer below (got {b_})")
        left = {tuple(x['legs']): x['why'] for x in rec['left']}
        check(('SC_P', 'SC_N') in left and 'LANE' in left[('SC_P', 'SC_N')],
              f"T1: the walled pair has no tooth, and the record names what refused it (got {left})")
        check(('SE_P', 'SE_N') in left and 'skew rule' in left[('SE_P', 'SE_N')],
              f"T1: the pair a skew rule matches to another net has no tooth, and the record says why "
              f"(got {left.get(('SE_P', 'SE_N'))})")
        check(('SD_P', 'SD_N') in left and 'both outer faces' in left[('SD_P', 'SD_N')],
              f"T1: the pair ending on pads plated on both faces has no tooth, and the record says why "
              f"(got {left.get(('SD_P', 'SD_N'))})")
        if rec.get('board'):
            pt = parse(teeth_b)
            names = {i: n.name for i, n in pt.nets.items()}
            vias = {names.get(v.net_id) for v in pt.vias}
            check(not vias & {'SA_P', 'SA_N'} and {'SB_P', 'SB_N'} <= vias,
                  "T1: a tooth from the balls takes its pair's escape up; one from the vias keeps them")
            if b_:
                (x1, y1), (x2, y2) = b_['tips']
                sep = ((x1 - x2) ** 2 + (y1 - y2) ** 2) ** 0.5
                check(abs(sep - (width + max(gap, CLEAR))) < 2e-3,
                      f"T1: B's legs stand at the pair step's spacing at its tips ({sep:.4f} mm, want "
                      f"{width + max(gap, CLEAR):.4f})")
                last_row = Y0 + (N - 1) * PITCH
                check(min(y1, y2) >= last_row + PITCH - 1e-6 and b_['dir'] == [0, 1],
                      f"T1: B's tips stand past the array's last row, pointing out ({b_['tips']}, {b_['dir']})")
                # the back leg passes the front leg's via at the clearance
                from geometry_utils import point_to_segment_distance
                nid = {v: k for k, v in names.items()}
                fv = next(v for v in pt.vias if names.get(v.net_id) == 'SB_N')
                back = [s for s in pt.segments if names.get(s.net_id) == 'SB_P' and s.layer == b_['layer']]
                d = min(point_to_segment_distance(fv.x, fv.y, s.start_x, s.start_y, s.end_x, s.end_y)
                        for s in back) if back else 0.0
                check(back and d >= fv.size / 2 + width / 2 + CLEAR - 1e-6,
                      f"T1: B's back leg steps round the front via ({d:.3f} mm from its centre)")
                check(nid.get('SB_P') is not None, 'T1: (net names read)')
            n0, n1 = drc_count(field), drc_count(teeth_b)
            check(n0 is not None and n1 is not None and n1 <= n0,
                  f'T1: the board with the teeth grades as clean as the field ({n1} vs {n0} violations)')
        else:
            check(False, 'T1: no tooth was laid at all')

    # ---- T6
    if rec and rec.get('board') and b_:
        edge, laid_ = Y0 + N * PITCH, []
        for n, (i, j), L in ((3, (4, 4), b_['layer']), (4, (4, 5), b_['layer']), (11, (6, 6), 'In1.Cu')):
            x, y = ball(i, j)[0] - 0.4, ball(i, j)[1] + 0.4
            while y < edge - 1e-6:          # (a step of the lattice at a time, as the search draws it)
                y2 = min(y + 0.4, edge)
                laid_.append('\t(segment\n\t\t(start %.3f %.3f)\n\t\t(end %.3f %.3f)\n\t\t(width %s)\n\t\t(layer "%s")\n\t\t(net %d)\n\t\t(uuid "on-%d-%.1f")\n\t)\n'
                             % (x, y, x, y2, TRACK, L, n, n, y))
                y = y2
        field2, teeth2 = os.path.join(work, 'field2.kicad_pcb'), os.path.join(work, 'teeth2.kicad_pcb')
        text = board_text()
        with open(field2, 'w') as f:
            f.write(text[:text.rstrip().rfind(')')] + ''.join(laid_) + ')\n')
        with open(field2[:-len('.kicad_pcb')] + '.kicad_dru', 'w') as f:
            f.write(DRU)
        with contextlib.redirect_stdout(io.StringIO()):
            rec2 = sp.lay_teeth(field2, teeth2, before=pre, arrays=['U1'], sizes=dict(clearance=CLEAR, track_width=TRACK, via_size=VIA, via_drill=DRILL), log=lambda *a, **k: None)
        b2 = {tuple(t['legs']): t for t in rec2['teeth']}.get(('SB_P', 'SB_N'))
        check(b2 is not None and (b2['kind'], b2['layer'], b2['tips']) == (b_['kind'], b_['layer'], b_['tips']),
              f'T6: ways on in its lines: the tooth is the one it was (got {b2})')
        p2 = parse(teeth2)
        ids = {n.name: i for i, n in p2.nets.items()}
        for k, nm in enumerate(('SB_P', 'SB_N')):
            segs = [s for s in p2.segments if s.net_id == ids[nm]]
            at = [(round(x, 3), round(y, 3)) for s in segs for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
            v = next(v for v in p2.vias if v.net_id == ids[nm])
            x, y = ball(4, 4 + k)
            free = {q for q in at if at.count(q) == 1 and q not in ((round(v.x, 3), round(v.y, 3)), (round(x, 3), round(y, 3)))}
            check(b2 and free == {tuple(round(c, 3) for c in b2['tips'][k])} and any(s.uuid.startswith('s-') for s in segs) and not any(s.uuid.startswith('on-') for s in segs),
                  f'T6: {nm} has one end, the tooth\'s, and its ball\'s own track ({sorted(free)})')
        check(sum(s.uuid.startswith('on-11') for s in p2.segments) == sum('"on-11' in t for t in laid_) > 0, 'T6: the way on of a pair with no tooth stays')

        # T9: a pair whose two lines are joined already, to their far pads, stays as it lies
        far = {nm: next(q for q in pf.pads_by_net[ids[nm]] if q.component_ref != 'U1') for nm in ('SB_P', 'SB_N')}
        way = ''.join('\t(segment\n\t\t(start %.3f %.3f)\n\t\t(end %.3f %.3f)\n\t\t(width %s)\n\t\t(layer "F.Cu")\n\t\t(net %d)\n\t\t(uuid "way-%d")\n\t)\n'
                      % (ball(4, 4 + k)[0] - 0.4, ball(4, 4 + k)[1] + 0.4, far[nm].global_x, far[nm].global_y, TRACK, ids[nm], k) for k, nm in enumerate(('SB_P', 'SB_N')))
        for both in (True, False):
            field5, its = os.path.join(work, f'field5{both}.kicad_pcb'), way if both else way[:way.index(')\n\t(segment') + 2]
            with open(field5, 'w') as f:
                f.write(text[:text.rstrip().rfind(')')] + its + ')\n')
            units, why = sp.tooth_pairs(parse(field5), ['U1'], set(), TRACK, CLEAR)
            got = ('U1', 'SB_P', 'SB_N') in units, why.get(('U1', 'SB_P', 'SB_N'))
            check(got == ((False, 'both its lines are joined already') if both else (True, None)), f'T9: a pair {"joined already is left as it lies" if both else "with one line joined goes on"} (got {got})')

    # ---- T8  (A's leg runs down x = 62.0 to its tip at the array's edge; R9's way out 0.025 beside it, from a via the leg passes at 0.225, or from one 0.6 off it)
    if rec and rec.get('board') and a_:
        x, tip = a_['tips'][0][0] - 0.025, a_['tips'][0][1]
        for y, stays in ((65.2, False), (64.4, True)):
            small = ('\t(footprint "test:R"\n\t\t(layer "B.Cu")\n\t\t(uuid "r9")\n\t\t(at %.3f 64.2)\n\t\t(property "Reference" "R9"\n\t\t\t(at 0 0)\n\t\t)\n\t\t(pad "1" smd rect\n\t\t\t(at 0 0)\n'
                     '\t\t\t(size 0.3 0.3)\n\t\t\t(layers "B.Cu")\n\t\t\t(net 1 "SA_P")\n\t\t\t(uuid "r9-1")\n\t\t)\n\t)\n' % x)
            small += '\t(via\n\t\t(at %.3f %.3f)\n\t\t(size %s)\n\t\t(drill %s)\n\t\t(layers "F.Cu" "B.Cu")\n\t\t(net 1)\n\t\t(uuid "r9-v")\n\t)\n' % (x, y, VIA, DRILL)
            for a, b, L, name in ((64.2, y, 'B.Cu', 'r9-b'), (y, tip, 'F.Cu', 'r9-f')):
                small += '\t(segment\n\t\t(start %.3f %.3f)\n\t\t(end %.3f %.3f)\n\t\t(width %s)\n\t\t(layer "%s")\n\t\t(net 1)\n\t\t(uuid "%s")\n\t)\n' % (x, a, x, b, TRACK, L, name)
            field3, teeth3, text = os.path.join(work, 'field3.kicad_pcb'), os.path.join(work, 'teeth3.kicad_pcb'), board_text(bare=((3, 6), (3, 7)))
            with open(field3, 'w') as f:
                f.write(text[:text.rstrip().rfind(')')] + small + ')\n')
            with open(field3[:-len('.kicad_pcb')] + '.kicad_dru', 'w') as f:
                f.write(DRU)
            with contextlib.redirect_stdout(io.StringIO()):
                rec3 = sp.lay_teeth(field3, teeth3, before=pre, arrays=['U1'], sizes=dict(clearance=CLEAR, track_width=TRACK, via_size=VIA, via_drill=DRILL), log=lambda *a, **k: None)
            a3, p3 = {tuple(t['legs']): t for t in rec3['teeth']}.get(('SA_P', 'SA_N')), parse(teeth3)
            mine = {s.uuid for s in p3.segments if s.net_id == 1} | {v.uuid for v in p3.vias if v.net_id == 1}
            from check_connected import check_net_connectivity
            whole = check_net_connectivity(1, [s for s in p3.segments if s.net_id == 1], [v for v in p3.vias if v.net_id == 1], [p for p in p3.nets[1].pads if p.component_ref != 'J1'], pcb_data=p3)
            what = 'from a via off the leg: it is joined to the tip' if stays else 'from a via on the leg: it goes, the via stays'
            check(a3 is not None and a3['tips'] == a_['tips'] and ('r9-f' in mine) == stays and {'r9-b', 'r9-v'} <= mine and whole['connected'], f"T8: a small part's way out beside the tooth, {what} ({a3}, {sorted(mine)})")
            check(drc_count(teeth3) == drc_count(field3), f'T8: ...and no end stands beside the tip ({drc_count(teeth3)} violations, {drc_count(field3)} before)')

    # ---- T2
    import autoroute as ar
    summary = {'pair_teeth': (rec or {}).get('teeth') or []}
    after = teeth_b if rec and rec.get('board') else field
    try:
        h = ar.bus_handoff(pre, after, ['U1'], summary=summary)
    except TypeError as e:
        check(False, f'T2: the hand-off reads no record of the teeth ({e})')
        h = ar.bus_handoff(pre, after, ['U1'])
    t = set((h.get('teeth') or {}).get('U1') or ())
    check({'SA_P', 'SA_N', 'SB_P', 'SB_N'} <= t and 'U1' in h['served'],
          f"T2: the hand-off reads the teeth off the bus step's record (got {sorted(t)})")
    a = {'pair_nets': ['SA_P', 'SA_N', 'SB_P', 'SB_N', 'SC_P', 'SC_N']}
    legs = ar.served_pair_legs(a, dict(h, teeth={'U1': ['SA_P', 'SA_N', 'SB_P', 'SB_N']}), 'U1')
    check(legs == ['SC_P', 'SC_N'],
          f'T2: the re-fan takes up only the pair with no tooth (got {legs})')
    check(not set(h['nets']) & {'SA_P', 'SA_N', 'SB_P', 'SB_N'},
          'T2: the pairs with teeth are not handed on, so the pair step still routes them')

    # ---- T4
    if sp is not None:
        none_b = os.path.join(work, 'teeth_none.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            rec4 = sp.lay_teeth(pre, none_b, before=pre, arrays=['U1'],
                                sizes=dict(clearance=CLEAR, track_width=TRACK, via_size=VIA, via_drill=DRILL),
                                log=lambda *a, **k: None)
        check(not rec4['teeth'] and rec4.get('board') is None and rec4.get('unserved') == ['U1'],
              f"T4: a step that laid nothing on the array lays no tooth there, and the record names it unserved "
              f"(teeth {[t['legs'] for t in rec4['teeth']]}, unserved {rec4.get('unserved')})")
        h4 = ar.bus_handoff(pre, none_b if rec4.get('board') else pre, ['U1'],
                            summary={'pair_teeth': rec4['teeth']})
        check(not h4['served'],
              f"T4: the hand-off then reads the array as not served, so the chain fans it out (served {h4['served']})")

    # ---- T3
    def route(board, tag):
        out = os.path.join(work, f'{tag}_out.kicad_pcb')
        # (the pair step's sizes the teeth were laid at, which the record carries; the test's own without one)
        w_, g_ = ((rec or {}).get('width') or TRACK), ((rec or {}).get('gap') or CLEAR)
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route_diff.py'), board, out,
                            '--nets', 'SB_*', '--track-width', str(w_), '--diff-pair-gap', str(g_),
                            '--clearance', str(CLEAR), '--via-size', str(VIA), '--via-drill', str(DRILL),
                            '--layers', *LAYERS], capture_output=True, text=True, timeout=900, cwd=work)
        text = r.stdout + r.stderr
        m = re.search(r'^JSON_SUMMARY: (\{.*\})$', text, re.M)
        rep = None
        if m:
            s = json.loads(m.group(1))
            rep = next((x for x in s.get('pair_reports') or [] if x.get('p_net') == 'SB_P'), None)
        return rep, text
    if rec and rec.get('board'):
        rep, text = route(teeth_b, 'teeth')
        cp = (rep or {}).get('copper') or {}
        share = cp.get('coupled_mm', 0.0) / max(min(cp.get('length_p_mm', 0) or 1e-9, cp.get('length_n_mm', 0) or 1e-9),
                                                1e-9)
        check(rep is not None and rep.get('outcome') == 'coupled' and share >= 0.5,
              f"T3: from its tooth the pair step routes B coupled (outcome {(rep or {}).get('outcome')}, "
              f"{share * 100:.0f}% coupled)")
    else:
        check(False, 'T3: no tooth to route from')
    rep0, text0 = route(field, 'field')
    cp0 = (rep0 or {}).get('copper') or {}
    share0 = cp0.get('coupled_mm', 0.0) / max(min(cp0.get('length_p_mm', 0) or 1e-9,
                                                  cp0.get('length_n_mm', 0) or 1e-9), 1e-9)
    check(rep0 is None or rep0.get('outcome') != 'coupled' or share0 < 0.5,
          f"T3: on the field's stacked dog-bones it does not (outcome {(rep0 or {}).get('outcome')}, "
          f"{share0 * 100:.0f}% coupled"
          + ('; "no valid position"' if 'no valid position' in text0 else '') + ')')

    t5()
    t7()
    print()
    if BAD:
        print(f'FAILED: {len(BAD)} check(s)')
        return 1
    print('PASSED')
    return 0


def t5():
    import served_pairs as sp
    from kicad_parser import Segment, parse_kicad_pcb
    from routing_config import GridRouteConfig
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, 'b.kicad_pcb')
        with open(f, 'w', encoding='utf-8') as fh:
            fh.write(board_text(copper=False))
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(f)
    cfg = GridRouteConfig(track_width=TRACK, clearance=CLEAR, via_size=VIA, via_drill=DRILL, layers=LAYERS)
    seg = lambda net, *q: [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=TRACK, layer='F.Cu', net_id=net) for a, b in zip(q, q[1:])]   # noqa: E731
    x, y = ball(4, 0)
    pcb.segments += seg(7, (x, y), (x, y - PITCH))
    # (another net's track on the far face right under its end: no via there, one a little farther out)
    pcb.segments.append(Segment(start_x=x - 1, start_y=y - PITCH, end_x=x + 1, end_y=y - PITCH, width=TRACK, layer='B.Cu', net_id=8))
    left, right = [(x - 0.4, y), (x - 0.4, y - PITCH)], [(x + 0.4, y), (x + 0.4, y - PITCH)]
    over = lambda up: seg(3, *left, (x - 0.4, y - PITCH - up - 0.6)) + seg(4, *right, (x + 0.4, y - PITCH - up), (x - 0.2, y - PITCH - up - 0.6))        # noqa: E731
    ways = sp.WaysOut(pcb, 'U1', {3, 4}, cfg, 0.0)
    check([e[0] for e in ways.ends] == [7], f'T5: the one flat end is a way out ({ways.ends})')
    check(ways.shut(over(0.1)) == 7, 'T5: legs that come together over it shut it in')
    check(ways.shut(over(0.9)) is None, 'T5: ...a via\'s room farther out they do not')
    check(ways.shut(seg(3, *left, (x - 0.4, y - 3)) + seg(4, *right, (x + 0.4, y - 3))) is None, 'T5: ...nor where they run on side by side')
    pcb.segments += seg(8, (x - 0.25, y - 0.1), (x - 0.25, y - 1.05), (x + 0.25, y - 1.05), (x + 0.25, y - 0.1))
    check(sp.WaysOut(pcb, 'U1', {3, 4}, cfg, 0.0).shut(over(0.1)) is None, 'T5: an end that had no way on is not its doing')


def t7():
    """T7: choose's model for a tooth that needs five others' escapes, told of them in two orders"""
    import served_pairs as sp
    from ortools.sat.python import cp_model
    units = [('U1', u + '_P', u + '_N') for u in 'ABCDE']
    was, made, models = cp_model.CpModel, [], []
    for needs in ([(u, 'on') for u in units], [(u, 'on') for u in units[::-1]]):
        its = [sp.Option(unit=u, kind='pad', layer=L, cost=5, owners=()) for u in units for L in ('F.Cu', 'B.Cu')]
        its += [sp.Option(unit=('U1', 'T_P', 'T_N'), kind='via', layer=L, cost=7, owners=needs) for L in ('F.Cu', 'B.Cu')]
        for i, o in enumerate(its):
            o.idx = i
        cp_model.CpModel = lambda: made.append(was()) or made[-1]
        try:
            got = sp.choose(its, units, [])
        finally:
            cp_model.CpModel = was
        models.append((str(made[-1].Proto()), len(got)))
    check(models[0] == models[1] and 'constraints' in models[0][0] and models[0][1] == 6,
          f'T7: the solver is asked the same, whichever way round a tooth\'s needs are read ({[(len(m), n) for m, n in models]})')


if __name__ == '__main__':
    sys.exit(main())
