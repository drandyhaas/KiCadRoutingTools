#!/usr/bin/env python3
"""A via the board leaves open has a mask opening as a pad has, and other nets' copper keeps out of it (mask_openings.OpenVias).

  python3 tests/test_vias_left_open.py

A board's setup may leave its vias uncovered, `(tenting (front no) (back no))`, and open the mask past them by its margin.
Copper of another net in that ring lies bare beside the via: KiCad's solder_mask_bridge. No step knew of it: tracks, pads and
the pours kept their clearance from such a via and no more, 66 findings on one keyboard.

1. what the board says: the setup's two spellings, one side alone, the web; None where the vias are covered, and where nothing
   is asked past the clearance copper keeps anyway;
2. the distances, against what kicad-cli 10.0.6 answered on small boards (recorded): from a track the margin and the
   project's distance; from a pad both margins, a covered pad's as well, a hole's; from a via both; between two open items the
   web on top; a pad of mask alone asks nothing;
3. what a step's config answers: a via and a track, two vias, on the layers the vias lie open on; never less than the classes
   ask; nothing of it on a board that covers its vias, nor while the openings are lifted for a gap's last question;
4. a net routed past others keeps its vias off their tracks and pads, theirs from its own; covered, they go nearer; and one
   with no other way goes through and is named;
5. the pour keeps the opening's reach;
6. check_drc counts a track beside an open via and a via beside a pad, as no violation, and the grade pairs them with KiCad's;
7. a QFN's fan-out holds them, every net out;
8. KiCad finds none on 4's board, and finds them on the same board routed without (where kicad-cli is installed).
"""
import contextlib
import io
import json
import os
import re
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
for _p in ('py_router', 'py_tools', 'tests', os.path.join('tests', 'stress')):
    sys.path.insert(0, os.path.join(ROOT, _p))

import mask_openings  # noqa: E402
from kicad_dru import install_track_clearances  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from net_keepouts import derive_mask_openings  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from synth import RoutingBoard  # noqa: E402
from test_tracks_keep_off_mask_openings import joined, put, routed  # noqa: E402

FAILS = []
OPEN, COVERED = '(tenting (front no) (back no))', '(tenting (front yes) (back yes))'


def check(what, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + what + (f'   [{detail}]' if detail and not ok else ''))
    if not ok:
        FAILS.append(what)


def board(work, name, b, tenting=OPEN, margin=0.2, web=None, to_copper=None):
    """B as a file, its setup with TENTING, the mask's MARGIN and its WEB"""
    more = tenting + (f' (solder_mask_min_width {web})' if web else '')
    return put(work, name, b, margin, to_copper, lambda t: t.replace('(setup', '(setup ' + more, 1) if '(setup' in t else t.replace(
        '(net 0 "")', f'(setup {more} (pad_to_mask_clearance {margin})) (net 0 "")', 1))


def pair(other):
    """a via of A at (20, 10), 0.6 wide, and OTHER(b) beside it"""
    b = RoutingBoard(w=40, h=20)
    b.pad('R1', 3, 10, 'A')
    b.via(20, 10, 'A', size=0.6)
    other(b)
    return b


def pad_at(gap, layers='"F.Cu" "F.Mask"', net='B', kind='smd', drill='', more=''):
    def put_it(b):
        b.items.append(f'  (footprint "synth:P" (layer "F.Cu") (uuid "P1") (at {20.3 + gap + 0.5} 10) (property "Reference" "P1" (at 0 0 0) '
                       f'(layer "F.SilkS") (uuid "P1r"))\n    (pad "{"" if kind == "np_thru_hole" else 1}" {kind} {"circle" if drill else "rect"} (at 0 0) (size 1 1) '
                       f'{drill} (layers {layers}) ' + (f'(net {b.net(net)} "{net}") ' if net else '') + f'{more} (uuid "P1p")))')
    return put_it


def rows(pcb):
    return mask_openings.rows_of(pcb, pcb.segments, pcb.vias)


def crossing():
    """A from the left to the right; in its way a wall of B on the front, and pads of C on either side of it"""
    b = RoutingBoard(w=40, h=20)
    b.pad('R1', 3, 10, 'A')
    b.pad('R2', 37, 10, 'A')
    b.seg(20.05, 0.4, 20.05, 19.6, 'B', w=0.3, locked=True)       # (a via of 0.5 on the grid stands 0.15 or 0.25 from it)
    b.pad('R3', 18.4, 10, 'C')
    b.pad('R4', 21.6, 10, 'C')
    return b


def main():
    work = tempfile.mkdtemp(prefix='krt_open_vias_')
    try:
        # 1
        def asked(name, **kw):
            pcb = parse_kicad_pcb(board(work, name, pair(lambda b: None), **kw))
            got = mask_openings.open_vias(pcb)
            return got and (got.layers, got.margin, got.more, got.web)
        both = ('F.Cu', 'B.Cu')
        check('1. a setup that leaves the vias open, in either spelling', [asked('a', tenting=t) for t in (OPEN, '(tenting none)')] == [(both, 0.2, 0.0, 0.0)] * 2,
              [asked('a', tenting=t) for t in (OPEN, '(tenting none)')])
        check('1. ...on one side alone, with a web and the project\'s distance', asked('b', tenting='(tenting (front yes) (back no))', web=0.25, to_copper=0.05)
              == (('B.Cu',), 0.2, 0.05, 0.25))
        check('1. ...none where they are covered, or the setup does not say', [asked('c', tenting=t) for t in (COVERED, '')] == [None, None])
        check('1. ...none where nothing is asked past the clearance', asked('d', margin=0.0) is None and asked('d', margin=0.04) is None)
        check('1. ...but the web alone does', asked('e', margin=0.0, web=0.25) == (both, 0.0, 0.0, 0.25))

        # 2 (the gaps at which kicad-cli 10.0.6 named the pair, and the next it did not)
        def track(gap):
            return lambda b: b.seg(20.3 + gap + 0.1, 5, 20.3 + gap + 0.1, 15, 'B', w=0.2)
        THT = dict(layers='"*.Cu" "*.Mask"', kind='thru_hole', drill='(drill 0.5)')
        HOLE = dict(layers='"*.Cu" "*.Mask"', net='', kind='np_thru_hole', drill='(drill 1)')
        for what, make, named, free, kw in (
                ('a track', track, 0.199, 0.201, {}), ('a track, 0.1 from mask to copper', track, 0.25, 0.35, dict(to_copper=0.1)),
                ('a via', lambda g: lambda b: b.via(20.6 + g, 10, 'B', size=0.6), 0.39, 0.42, {}), ('an open pad', pad_at, 0.39, 0.42, {}),
                ('a covered pad', lambda g: pad_at(g, layers='"F.Cu"'), 0.39, 0.42, {}), ('a pad without net', lambda g: pad_at(g, net='', **THT), 0.39, 0.42, {}),
                ('a bare hole', lambda g: pad_at(g, **HOLE), 0.39, 0.42, {}), ('a hole with a margin of its own of 0', lambda g: pad_at(
                    g, more='(solder_mask_margin 0)', **HOLE), 0.19, 0.22, {}),
                ('an open pad, a web of 0.254', pad_at, 0.35, 0.36, dict(margin=0.05, web=0.254)),
                ('a covered pad, a web of 0.254', lambda g: pad_at(g, layers='"F.Cu"'), 0.05, 0.12, dict(margin=0.05, web=0.254)),
                ('a via, a web of 0.254', lambda g: lambda b: b.via(20.6 + g, 10, 'B', size=0.6), 0.35, 0.36, dict(margin=0.05, web=0.254)),
                ('a pad of mask alone', lambda g: pad_at(g, layers='"F.Mask"', net=''), None, 0.05, {}),
                ('a pad of its own net', lambda g: pad_at(g, net='A'), None, 0.05, {})):
            got = [len(rows(parse_kicad_pcb(board(work, 'pair', pair(make(g)), **kw)))) if g is not None else None for g in (named, free)]
            check(f'2. {what}: named at {named}, free at {free}', got[1] == 0 and (named is None or got[0] >= 1), got)

        # 3
        def config(path):
            pcb, c = parse_kicad_pcb(path), GridRouteConfig(clearance=0.1, layers=['F.Cu', 'In1.Cu', 'B.Cu'])
            with contextlib.redirect_stdout(io.StringIO()):
                install_track_clearances(c, None, path, pcb)
            return pcb, c
        T, V = ('track',), ('via',)

        def answers(c, a=1, b=2):
            return [round(c.pair_clearance(a, b, layer, types=(x, y)), 4) for x, y, layer in
                    ((T, T, 'F.Cu'), (T, V, 'F.Cu'), (V, T, 'B.Cu'), (T, V, 'In1.Cu'))] + [round(c.pair_clearance(a, b, kind='stack'), 4)]
        two = pair(track(1))
        pcb, c = config(board(work, 'cfg', two))
        check('3. a via and a track, two vias, on the outer layers alone', answers(c) == [0.1, 0.2, 0.2, 0.1, 0.4], answers(c))
        check('3. ...and a pair on a layer whose kinds are not said is one with a track in it', round(c.pair_clearance(1, 2, 'F.Cu'), 4) == 0.2)
        check('3. ...and what a second via adds to a map\'s stamp', round(c.via_hole_extra(0.2, other_via=pcb.vias[0]), 4) == 0.2 and c.via_hole_extra(0.2) == 0)
        c.net_clearances = {2: 0.5}
        check('3. ...never less than the classes ask', answers(c) == [0.5] * 5, answers(c))
        c.net_clearances = {}
        n = [len(derive_mask_openings(pcb))]
        with mask_openings.lifted(pcb):
            check('3. ...lifted: the clearance alone', answers(c) == [0.1] * 5 and c.via_hole_extra(0.2, other_via=pcb.vias[0]) == 0, answers(c))
            n.append(len(derive_mask_openings(pcb)))
        check('3. ...and the regions round the pads with it', n[0] > 0 and n[1] == 0 and answers(c)[1] == 0.2, n)
        pcb, c = config(board(work, 'cfg2', two, tenting=COVERED))
        check('3. ...a board that covers its vias: nothing of it', c.scoped_clearance is None and derive_mask_openings(pcb) == [])

        # 4
        def nearest(pcb):
            """how near a via of A comes to B's and C's copper on its layer, and what the count names"""
            from check_drc import point_to_pad_distance
            from geometry_utils import point_to_segment_distance
            at = [v for v in pcb.vias if pcb.nets[v.net_id].name == 'A']
            return len(at), round(min([point_to_segment_distance(v.x, v.y, s.start_x, s.start_y, s.end_x, s.end_y) - s.width / 2 - v.size / 2
                                       for v in at for s in pcb.segments if s.net_id != v.net_id] + [9]), 3), round(min(
                                           [point_to_pad_distance(v.x, v.y, p) - v.size / 2 for v in at for f in pcb.footprints.values() for p in f.pads
                                            if p.net_id != v.net_id] + [9]), 3), len(rows(pcb))
        out = {}
        for name, tenting in (('open', OPEN), ('covered', COVERED)):
            f = board(work, name, crossing(), tenting=tenting)
            out[name] = f[:-10] + '_out.kicad_pcb'
            a, _said = routed(f, out[name])
            check(f'4. {name}: the net dives under the wall and is joined', joined(a) and nearest(a)[0] >= 2, nearest(a))
            if name == 'open':
                check('4. ...its vias 0.2 from the track, 0.4 from the pads', nearest(a)[1] >= 0.2 - 1e-6 and nearest(a)[2] >= 0.4 - 1e-6 and nearest(a)[3] == 0, nearest(a))
            else:
                check('4. ...nearer', nearest(a)[1] < 0.2, nearest(a))
        tight = RoutingBoard(w=40, h=20)
        tight.pad('R1', 3, 10, 'A')
        tight.pad('R2', 37, 10, 'A')
        for x in (19.35, 20.65):                # (a via of 0.5 fits between these on the front, 0.25 from each; behind it the back is free)
            tight.seg(x, 0.4, x, 19.6, 'B', w=0.3, locked=True)
        tight.seg(19.35, 0.4, 20.65, 0.4, 'B', w=0.3, locked=True)
        tight.seg(10, 0.4, 10, 19.6, 'B', w=0.3, layer='B.Cu', locked=True)
        tight.seg(30, 0.4, 30, 19.6, 'B', w=0.3, layer='B.Cu', locked=True)
        f = board(work, 'tight', tight, margin=0.35)
        a, said = routed(f, f[:-10] + '_out.kicad_pcb')
        check('4. with margins too wide for any way it goes through all the same', joined(a), said[-300:])

        # 5
        from pour_last import mask_needs
        got = [round(mask_needs(parse_kicad_pcb(board(work, 'pour', pair(track(1)), tenting=t, margin=0.3)), 'F.Cu', 2, 0.15)[0], 3) for t in (OPEN, COVERED)]
        check('5. the pour keeps the opening\'s reach', got == [0.3, 0.15], got)

        # 6
        from check_drc import run_drc

        def beside(b):
            track(0.17)(b)
            b.via(10, 5, 'A', size=0.6)
            b.pad('R7', 11.0, 5, 'B', sx=0.8, sy=0.8)
        f = board(work, 'count', pair(beside))

        def rows_in(path, **kw):
            with contextlib.redirect_stdout(io.StringIO()):
                return sorted((r['type'], r.get('accepted'), r.get('net1'), r.get('net2'), r.get('pad_ref'), r.get('item')) for r in run_drc(
                    path, clearance=0.1, quiet=True, print_summary=False, **kw) if r['type'] == 'mask-opening' or not r.get('accepted'))
        want = [('mask-opening', 'mask-opening', 'A', 'B', 'R7.1', 'via'), ('mask-opening', 'mask-opening', 'B', 'A', 'the open via at 20.00, 10.00', 'track')]
        check('6. check_drc names both, and as no violation', rows_in(f) == want, rows_in(f))
        check('6. ...what the given board had is the given board\'s', {r[1] for r in rows_in(f, baseline=f)} == {'inherited-mask-opening'})
        import kicad_drc_compare as kdc
        real = kdc.run_kicad_drc
        found = [{'type': 'solder_mask_bridge', 'severity': 'error', 'description': 'x', 'items': its} for its in (
            [{'description': 'Track [B] on F.Cu, length 10.0 mm', 'pos': {'x': 20.57, 'y': 5}}, {'description': 'Via [A] on F.Cu - B.Cu', 'pos': {'x': 20, 'y': 10}}],
            [{'description': 'Via [A] on F.Cu - B.Cu', 'pos': {'x': 10, 'y': 5}}, {'description': 'Pad 1 [B] of R7 on F.Cu', 'pos': {'x': 11.0, 'y': 5}}])]
        kdc.run_kicad_drc = lambda p: (kdc.take_kicad_report({'kicad_version': '10.0.6', 'violations': found if 'count' in os.path.basename(p) else []}), None)
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                d = kdc.compare_board_data(f, clearance=0.1, baseline=board(work, 'bare', pair(lambda b: None)))
        finally:
            kdc.run_kicad_drc = real
        got = [d['mask_openings'][k] for k in ('both', 'kicad_only', 'check_drc_only')] + [d['check_drc']]
        check('6. ...and the grade pairs them with KiCad\'s', got == [2, 0, 0, 0], got)

        # 7
        import subprocess
        got = {}
        for name, tenting in (('open', OPEN), ('covered', COVERED)):
            with open(os.path.join(ROOT, 'kicad_files', 'qfn_csi_underpad_diff.kicad_pcb'), encoding='utf-8') as fh:
                text = re.sub(r'\(tenting[^()]*(\([^()]*\)\s*)*\)|\(pad_to_mask_clearance [^()]*\)', '', fh.read())
            f = os.path.join(work, f'qfn_{name}.kicad_pcb')
            setup = f'(setup {tenting} (pad_to_mask_clearance 0.15) '
            with open(f, 'w', encoding='utf-8') as fh:
                fh.write(text.replace('(setup', setup, 1) if '(setup' in text else text.replace('(net 0 "")', setup + ') (net 0 "")', 1))
            r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'qfn_fanout.py'), f, '--output', f[:-10] + '_out.kicad_pcb',
                                '--component', 'U1', '--width', '0.1', '--clearance', '0.1'], capture_output=True, text=True, encoding='utf-8')
            done = re.search(r'"requested": (\d+), "escaped": (\d+)', r.stdout)
            if not done:
                raise SystemExit(f'BROKEN TEST: qfn_fanout.py said nothing (exit {r.returncode}): {(r.stdout + r.stderr)[-600:]}')
            pcb = parse_kicad_pcb(f[:-10] + '_out.kicad_pcb')
            pcb.board_info.via_protection_setup['tenting'] = '(front no) (back no)'
            got[name] = done.groups(), len([r_ for r_ in rows(pcb) if 'beside' in r_ or r_['kind'] == 'via'])
        check('7. a QFN is led out, with nothing in the openings of its vias', got['open'] == (('4', '4'), 0) and got['covered'][1] > 0, got)

        # 8
        from kicad_oracle import find_kicad_cli
        cli = find_kicad_cli(warn=False)
        if cli:
            def kicad(path):
                doc = path[:-10] + '_drc.json'
                subprocess.run([cli, 'pcb', 'drc', '--severity-error', '--format', 'json', '-o', doc, path], capture_output=True)
                with open(doc, encoding='utf-8') as fh:
                    return sum(v['type'] == 'solder_mask_bridge' for v in json.load(fh)['violations'])
            with open(out['covered'], encoding='utf-8') as fh:
                bared = re.sub(r'\(tenting\s+\(front yes\)\s+\(back yes\)\s*\)', OPEN, fh.read())
            nearer = os.path.join(work, 'bared.kicad_pcb')
            with open(nearer, 'w', encoding='utf-8') as fh:
                fh.write(bared)
            shutil.copy(out['covered'][:-3] + 'pro', nearer[:-3] + 'pro')
            got = kicad(out['open']), kicad(nearer)
            check('8. KiCad finds none where the openings were held, and some where they were not', got[0] == 0 and got[1] > 0, got)
        else:
            print('SKIP 8. no kicad-cli here')
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print('\n' + ('ALL PASS' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
