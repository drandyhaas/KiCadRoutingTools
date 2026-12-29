#!/usr/bin/env python3
"""Another net's copper keeps out of a pad's solder-mask opening, and no net stays open for it (py_router/mask_openings.py).

  python3 tests/test_tracks_keep_off_mask_openings.py

The mask leaves a ring round a pad bare, as wide as the pad's mask expansion. Where that is wider than the clearance a board
is routed at, a track that kept its clearance lay bare in the ring beside the pad: KiCad's solder_mask_bridge, by the hundred
on boards that open every pad 0.2 mm.

1. how far a pad's opening reaches: its own margin, else its footprint's, else the board's, and the project's mask-to-copper
   distance on top; nothing for an unplated hole, a pad no opening lies on, or a footprint that allows such bridges; and beside
   one whose opening is smaller than its copper as far as KiCad names what lies there, by KiCad's own answer;
2. what it asks for: on the outer layer it is on and of a via, not on an inner layer, not of another pad, never instead of a
   clearance; the pad's own clearance is left alone;
3. a net with room goes round the ring on both fronts; told not to keep out of the mask it goes straight on, and so it does
   where the opening reaches no further than the clearance;
4. a net whose only way lies through a ring is joined, and named with how deep it lies there;
5. the fan-outs read it: a via beside a pad is refused in the ring and taken outside it; and so does the step that widens
   power tracks; and the passes that draw a track anew, wherever along the track they measure: 0.2 um inside is inside to KiCad;
6. check_drc names each such track, apart from its violations and less those the given board had; the grade sets it beside
   KiCad's row.
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
for _p in ('py_router', 'py_tools', 'tests', os.path.join('tests', 'stress')):
    sys.path.insert(0, os.path.join(ROOT, _p))

import mask_openings  # noqa: E402
from check_drc import run_drc, segment_to_pad_copper_distance  # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from synth import RoutingBoard  # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + what + (f'   [{detail}]' if detail and not ok else ''))
    if not ok:
        FAILS.append(what)


def put(work, name, b, opening=0.0, to_copper=None, edit=lambda t: t):
    """the board as a file, every pad's mask opened by OPENING, with its project"""
    p = os.path.join(work, name + '.kicad_pcb')
    text = b.text().replace('(pad_to_mask_clearance 0)', f'(pad_to_mask_clearance {opening})')
    with open(p, 'w', encoding='utf-8') as f:
        f.write(edit(text))
    rules = {'min_clearance': 0.0, 'min_track_width': 0.1, 'min_hole_to_hole': 0.25}
    if to_copper is not None:
        rules['solder_mask_to_copper_clearance'] = to_copper
    with open(p[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': rules}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.15, 'track_width': 0.3,
                                                 'via_diameter': 0.5, 'via_drill': 0.3}]}}, f)
    return p


def beside():
    """A from the left to the right, a pad of B a clearance off its straight way"""
    b = RoutingBoard(w=40, h=20)
    b.pad('R1', 3, 10, 'A')
    b.pad('R2', 37, 10, 'A')
    b.pad('R3', 20, 10.75, 'B')
    b.pad('R4', 20, 17, 'B')
    return b


def narrow():
    """A's only way: 0.55 mm between two pads of W, whose locked tracks wall both layers from edge to edge otherwise"""
    b = RoutingBoard(w=40, h=20)
    b.pad('R1', 3, 10, 'A')
    b.pad('R2', 37, 10, 'A')
    b.pad('R3', 20, 9.325, 'W')
    b.pad('R4', 20, 10.675, 'W')
    b.seg(20, 0.4, 20, 9.2, 'W', w=0.4, locked=True)
    b.seg(20, 10.8, 20, 19.6, 'W', w=0.4, locked=True)
    b.seg(20, 0.4, 20, 19.6, 'W', w=0.4, layer='B.Cu', locked=True)
    b.via(20, 2, 'W', locked=True)
    b.via(20, 18, 'W', locked=True)
    return b


def routed(board, out, plugin=None, **kw):
    """route.py's engine on net A: the finished copper of A, and what the run says"""
    from route import batch_route
    said = io.StringIO()
    args = dict(track_width=0.3, clearance=0.15, via_size=0.5, via_drill=0.3, layers=['F.Cu', 'B.Cu'], **kw)
    with contextlib.redirect_stdout(said), contextlib.redirect_stderr(said):
        if plugin:
            r = batch_route(board, '', ['A'], pcb_data=plugin, return_results=True, **args)
            return r, said.getvalue()
        batch_route(board, out, ['A'], **args)
        pcb = parse_kicad_pcb(out)
    return pcb, said.getvalue()


def deepest(pcb):
    return max((r['deep_mm'] for r in mask_openings.entered(pcb) if r['net'] == 'A'), default=0.0)


def joined(pcb):
    from check_connected import check_net_connectivity
    a = next(i for i, n in pcb.nets.items() if n.name == 'A')
    return check_net_connectivity(a, [s for s in pcb.segments if s.net_id == a], [v for v in pcb.vias if v.net_id == a],
                                  pcb.pads_by_net[a], [], pcb_data=pcb)['connected']


def main():
    work = tempfile.mkdtemp(prefix='krt_mask_')
    try:
        # 1
        def own(t):
            t = t.replace('(net 1 "A") (uuid', '(net 1 "A") (solder_mask_margin 0.05) (uuid', 1)
            t = t.replace('(property "Reference" "R2"', '(solder_mask_margin 0.3)\n    (property "Reference" "R2"')
            i = t.index('"R3"')
            t = t[:i] + t[i:].replace('(layers "F.Cu" "F.Mask")', '(layers "F.Cu")', 1)
            return t.replace('(property "Reference" "R4"', '(attr smd allow_soldermask_bridges)\n    (property "Reference" "R4"')
        b = beside()
        b.pad('R5', 30, 5, 'C', tht=True)
        b.items.append('  (footprint "synth:H" (layer "F.Cu") (uuid "h") (at 30 15) (property "Reference" "H1" (at 0 0 0) '
                       '(layer "F.SilkS"))\n    (pad "" np_thru_hole circle (at 0 0) (size 2 2) (drill 2) (layers "*.Cu" "*.Mask") '
                       '(uuid "h1")))')
        pcb = parse_kicad_pcb(put(work, 'reach', b, 0.2, to_copper=0.005, edit=own))
        got = {r: round(f.pads[0].mask_reach, 6) for r, f in pcb.footprints.items()}
        check('1. the pad\'s own margin, the footprint\'s, the board\'s, each with the project\'s distance on top',
              (got['R1'], got['R2'], got['R5']) == (0.055, 0.305, 0.205), got)
        check('1. ...nothing for a pad without an opening, a footprint that allows bridges, an unplated hole',
              (got['R3'], got['R4'], got['H1']) == (0, 0, 0), got)
        def small(margin, largest, gaps=(0.15, 0.25), widths=(0.1, 0.1)):
            """R3's opening smaller than its pad, the board's largest margin on R4; a track of A on either side of R3, so far off it and so wide"""
            b = beside()
            for x, gap, w in zip((18, 22), gaps, widths):
                b.seg(20 + (x - 20) / 2 * (0.4 + gap + w / 2), 10.6, 20 + (x - 20) / 2 * (0.4 + gap + w / 2), 10.9, 'A', w=w)
            return put(work, f'small{margin}{largest}', b, edit=lambda t: t.replace('(property "Reference" "R3"', f'(solder_mask_margin {margin})\n    (property "Reference" "R3"')
                       .replace('(property "Reference" "R4"', f'(solder_mask_margin {largest})\n    (property "Reference" "R4"'))
        from mask_openings import keep
        got = [round(keep(parse_kicad_pcb(small(*m)).footprints['R3'].pads[0], 'F.Cu', w), 4) for m, w in (((-1.0, 0.1), 0.1), ((-1.0, 0.0), 0.1), ((-0.1, 0.1), 0.03), ((-0.4, 0.5), 0.1),
                                                                                                            ((-0.4, 0.5), 0.3), ((-0.4, 0.5), 0.6))]
        check('1. beside an opening smaller than its pad its margin less the width of what lies there, no more than twice the largest margin of the board',
              got == [0.2, 0.0, 0.07, 0.3, 0.1, 0.0], got)
        cli = __import__('kicad_oracle').find_kicad_cli(warn=False)
        if cli:
            import subprocess
            for said, board in (('0.15 mm off it, not the one at 0.25', small(-1.0, 0.1)), ('0.1 mm wide 0.2 off it, not the one 0.3 wide', small(-0.4, 0.5, (0.2, 0.2), (0.1, 0.3)))):
                out = os.path.join(work, 'small.json')
                subprocess.run([cli, 'pcb', 'drc', '--severity-error', '--format', 'json', '-o', out, board], capture_output=True)
                with open(out, encoding='utf-8') as f:
                    got = [i['pos']['x'] for v in json.load(f)['violations'] if v['type'] == 'solder_mask_bridge' for i in v['items'] if 'Track' in i['description']]
                pcb_ = parse_kicad_pcb(board)
                ours = [r['item'].start_x for r in mask_openings.rows_of(pcb_, pcb_.segments, pcb_.vias) if r['pad'].component_ref == 'R3']
                check(f'1. ...KiCad names the track {said}, and so do we', len(got) == len(ours) == 1 and got[0] < 20 and ours[0] < 20, (got, ours))
        check('1. ...and the pad\'s own clearance is left alone', all(f.pads[0].local_clearance == 0 for f in pcb.footprints.values()))

        # 2
        cfg = GridRouteConfig(clearance=0.1, layers=['F.Cu', 'In1.Cu', 'B.Cu'])
        smd, tht = pcb.footprints['R2'].pads[0], pcb.footprints['R5'].pads[0]
        asks = [round(cfg.pad_override_clearance(0.1, p, layer=l), 6) for p, l in
                ((smd, 'F.Cu'), (smd, 'In1.Cu'), (tht, 'F.Cu'), (tht, 'B.Cu'), (tht, 'In1.Cu'), (tht, None))]
        check('2. on the outer layer the opening is on and of a via, not on an inner layer', asks == [0.305, 0.1, 0.205, 0.205, 0.1, 0.205], asks)
        check('2. ...not of another pad, and never less than the clearance',
              (cfg.pad_override_clearance(0.1, smd, tht), cfg.pad_override_clearance(0.4, smd, layer='F.Cu')) == (0.1, 0.4))
        pair = round(cfg.pad_pair_clearance(tht, 1, 'F.Cu'), 6), round(cfg.pad_pair_clearance_before_override(tht, 1, 'In1.Cu'), 6)
        check('2. ...the pair of a pad and a net\'s copper says the same', pair == (0.205, 0.1), pair)

        # 3
        wide = put(work, 'wide', beside(), 0.3)
        a, _said = routed(wide, os.path.join(work, 'wide_out.kicad_pcb'))
        check('3. a net with room beside the ring goes round it', joined(a) and deepest(a) == 0.0, deepest(a))
        given, there = parse_kicad_pcb(wide), []
        for on in (False, True):        # (one board for every run of a session, the choice each run's own)
            live = parse_kicad_pcb(wide) if on is False else live
            (_n, _f, _t, res), _said = routed(wide, '', plugin=live, mask_keepouts=on)
            copper = [s for r in res['results'] for s in r.get('new_segments') or []]
            there.append((bool(copper), bool(mask_openings.rows_of(given, copper, [])), res['mask_openings']))
            live.segments, live.vias = [], []
        check('3. ...in the plugin too, whose runs share one board and each have their own choice',
              there == [(True, True, []), (True, False, [])], there)
        a, _said = routed(wide, os.path.join(work, 'off_out.kicad_pcb'), mask_keepouts=False)
        mask_openings.set_reach(a.footprints, a.board_info)
        check('3. ...told not to keep out of the mask it goes straight on', joined(a) and deepest(a) > 0.09, deepest(a))
        a, _said = routed(put(work, 'small', beside(), 0.14), os.path.join(work, 'small_out.kicad_pcb'))
        check('3. ...and where the opening reaches no further than the clearance', joined(a) and len([s for s in a.segments if s.net_id == 1]) == 1,
              len([s for s in a.segments if s.net_id == 1]))

        # 4
        slot = put(work, 'slot', narrow(), 0.25)
        doc = os.path.join(work, 'slot.json')
        a, said = routed(slot, os.path.join(work, 'slot_out.kicad_pcb'), json_out=doc)
        with open(doc, encoding='utf-8') as f:
            rows = json.load(f).get('mask_openings') or []
        check('4. a net whose only way lies through a ring is joined', joined(a), said[-600:])
        check('4. ...and named, with how deep it lies there', {r['net'] for r in rows} == {'A'} and {r['pad'] for r in rows} == {'R3.1', 'R4.1'} and min(r['deep_mm'] for r in rows) > 0.03
              and "In the mask opening of another net's pad" in said, rows)

        # 5
        from bga_fanout.geometry import via_clears_pad_rects
        check('5. a fan-out\'s via is refused in the ring and taken outside it',
              [via_clears_pad_rects(20.4 + 0.25 + gap, 10.75, 0.25, 0.15, given.footprints['R3'].pads) for gap in (0.2, 0.31)] == [False, True])
        import rail_widths
        near = parse_kicad_pcb(put(work, 'near', beside(), 0.2, to_copper=0.005))
        line, r3 = Segment(17, 9.9, 23, 9.9, 0.3, 'F.Cu', 1), near.footprints['R3'].pads[0]
        room = rail_widths._mask_room(rail_widths._mask_openings(near), 1, line, 4.0)
        check('5. the step that widens power tracks stops at the same distance from the pad',
              abs(room + r3.mask_reach - segment_to_pad_copper_distance(17, 9.9, 23, 9.9, r3)) < 1e-9, room)
        from math import sqrt
        from pcb_modification import track_clears_fn
        clears, _ = track_clears_fn(near, None, 0.15)

        def past_the_corner(gap, k):
            """a diagonal track of A past R3's upper right corner, GAP from its copper, begun K um farther along"""
            off, on = (gap + 0.05) / sqrt(2), 0.4 + k * 1e-3
            x, y = r3.global_x + r3.size_x / 2 + off, r3.global_y - r3.size_y / 2 - off
            return x - on, y - on, x + 0.4, y + 0.4
        got = [{clears(*past_the_corner(r3.mask_reach + gap, k), 'F.Cu', 1, 0.1) for k in range(20)} for gap in (-2e-4, 1.5e-3)]
        check('5. ...and so do the passes that draw a track anew, wherever they measure', got == [{False}, {True}], got)

        # 6
        def rows_in(board, **kw):
            with contextlib.redirect_stdout(io.StringIO()):
                return [(r.get('type'), r.get('accepted'), r.get('net1'), r.get('pad_ref')) for r in
                        run_drc(board, clearance=0.15, quiet=True, print_summary=False, **kw) if r.get('type') == 'mask-opening' or not r.get('accepted')]
        off = os.path.join(work, 'off_out.kicad_pcb')
        got = rows_in(off)
        check('6. check_drc names the track, and as no violation', got == [('mask-opening', 'mask-opening', 'A', 'R3.1')], got)
        got = rows_in(off, baseline=off)
        check('6. ...one the given board had is the given board\'s', got == [('mask-opening', 'inherited-mask-opening', 'A', 'R3.1')], got)
        import kicad_drc_compare as kdc
        real = kdc.run_kicad_drc
        s = next(s for s in parse_kicad_pcb(off).segments if s.net_id == 1)
        kicad = {'off_out.kicad_pcb': [{'type': 'solder_mask_bridge', 'severity': 'error', 'description': 'x', 'items': [
            {'description': 'Track [A] on F.Cu, length 34.0000 mm', 'pos': {'x': s.start_x, 'y': s.start_y}},
            {'description': 'Pad 1 [B] of R3 on F.Cu', 'pos': {'x': 20, 'y': 10.75}}]}]}
        kdc.run_kicad_drc = lambda b: (kdc.take_kicad_report(
            {'kicad_version': '10.0.6', 'violations': kicad.get(os.path.basename(b), [])}), None)
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                d = kdc.compare_board_data(off, clearance=0.15, baseline=wide)
        finally:
            kdc.run_kicad_drc = real
        check('6. ...and the grade sets it beside KiCad\'s row, in no count of violations',
              (d['mask_openings']['both'], d['mask_openings']['kicad_only'], d['mask_openings']['check_drc_only'], d['check_drc'], d['kicad'])
              == (1, 0, 0, 0, 0), d['mask_openings'])
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print('\n' + (f'FAILED: {len(FAILS)}' if FAILS else 'ALL PASS'))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
