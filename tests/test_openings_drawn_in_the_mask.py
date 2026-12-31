#!/usr/bin/env python3
"""An opening DRAWN in the solder mask round pads is those pads' nets' alone (py_router/mask_artwork.py, mask_openings.py).

  python3 tests/test_openings_drawn_in_the_mask.py

A part may draw a shape on a mask layer: the contact field of a push button, the bare field under a module. The router kept
new copper out of such shapes, but for half a millimetre round each pad in them, which was open to every net: tracks and vias
of other nets lay bare beside the pads there, KiCad's solder_mask_bridge, and under a button a short when it is pressed.
A pad without copper opens the mask too, round an unplated hole wider than the hole's clearance keeps free, and nothing
kept out of that.

1. what is read: each shape by itself with the nets of the pads that stand in it on its side, where its part stands now; text
   is none, nor is a shape of a part that allows such bridges;
2. the regions made of them: closed to the other nets' tracks and vias on that outer layer alone; none where the pads'
   clearance keeps as much, none in a run told not to keep out of the mask; a pair is not shut out of its own two pads' ones;
3. another net goes round on both fronts, by the board's mask margin farther where it has one, which KiCad's check gives a
   drawn shape too, the pad's own net goes in; told not to keep out the other goes straight on;
4. a net whose only way lies through an opening is joined and named, and so is one whose only way lies through a logo;
5. a via beside the pad is refused to another net by the gates the later passes ask, and allowed to a way found with the
   openings lifted; the step that widens power tracks stops at the opening; in an opening that pads of two nets share, a
   solder jumper's, no via of either stands but in its own pad, while their tracks leave through it;
6. check_drc names a net's tracks in one opening once and each via, apart from its violations; the grade pairs them with
   KiCad's rows; what no pad stands in is no finding while one net alone lies there;
7. what a pad without copper opens: the land of mask alone round a connector's peg, the margin of a screw's hole, a land
   wider than its drill, a pad of mask alone; not a ring that the hole's clearance, its own or the land's keeps free; a net
   goes round a hole's, and through where there is no other way; a pad of mask alone is closed to the others where a net's
   pad stands in it (a solder jumper), and is no wall where none does (a probe's spot on a track), but for a via, unless a
   pour lies in it, which closes it to the tracks of every other net;
8. KiCad itself finds nothing on the boards of 3 and 7 where the net went round, a probe's spot in a pour among them, and something on those of 6 and 7 where it went
   on (where kicad-cli is installed);
9. what a library draws round a pad by strokes on the mask layer is that pad's own opening: its reach is as wide as the farthest corner
   drawn, with the board's margin; not a field half a millimetre off or more, nor strokes as far as the next pad of another net, nor what
   two nets' pads stand in. A fan-out keeps out of it: a part with 64 pins and such strokes is led out as well as without, with nothing
   of another net in them.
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
from kicad_parser import Segment, Via, parse_kicad_pcb  # noqa: E402
from mask_artwork import board_drawn_openings  # noqa: E402
from net_keepouts import _binding, attach, derive_mask_openings, via_site_filter  # noqa: E402
from synth import RoutingBoard  # noqa: E402
from test_tracks_keep_off_mask_openings import joined, put, routed  # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(('PASS ' if ok else 'FAIL ') + what + (f'   [{detail}]' if detail and not ok else ''))
    if not ok:
        FAILS.append(what)


def rect(x, y, w, h, layer='F.Mask', kind='fp'):
    return (f'({kind}_rect (start {x - w / 2} {y - h / 2}) (end {x + w / 2} {y + h / 2}) (stroke (width 0) (type solid)) '
            f'(fill solid) (layer "{layer}") (uuid "{kind}{layer}{x}{y}{w}"))')


def part(b, ref, x, y, pads, shapes, rot=0, attr=''):
    """a part with PADS [(number, x, y, net, w, h, layers)] that draws SHAPES, all in its own frame"""
    b.items.append(
        f'  (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y} {rot}) {attr}\n'
        f'    (property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS") (uuid "{ref}r"))\n'
        + ''.join(f'    (pad "{n}" smd rect (at {px} {py} {rot}) (size {w} {h}) (layers {on}) (net {b.net(net)} "{net}") (uuid "{ref}p{n}"))\n'
                  for n, px, py, net, w, h, on in pads)
        + ''.join(f'    {s}\n' for s in shapes) + '  )')


TOP = '"F.Cu" "F.Paste"'


def beside(**kw):
    """C from the left to the right; in its straight way, a clearance off, a pad of B in an opening that reaches 0.45 mm
    past it on every side"""
    b = RoutingBoard(w=40, h=20)
    b.pad('R1', 3, 10, 'A')
    b.pad('R2', 37, 10, 'A')
    b.pad('R4', 20, 17, 'B')
    part(b, 'SW1', 20, 11.35, [('1', 0, 0, 'B', 2, 2, TOP)], [rect(0, 0, 2.9, 2.9)], **kw)
    return b


def walled(*items):
    """A from the left to the right through the one gap, 3 mm wide, in a wall of W on both layers; in the gap ITEMS"""
    b = RoutingBoard(w=40, h=20)
    b.pad('R1', 3, 10, 'A')
    b.pad('R2', 37, 10, 'A')
    for y0, y1 in ((0.4, 8.5), (11.5, 19.6)):
        for layer in ('F.Cu', 'B.Cu'):
            b.seg(20, y0, 20, y1, 'W', w=0.4, layer=layer, locked=True)
    b.seg(20, 8.5, 20, 11.5, 'W', w=0.4, layer='B.Cu', locked=True)
    b.via(20, 2, 'W', locked=True)
    b.via(20, 18, 'W', locked=True)
    for it in items:
        it(b)
    return b


def foreign(pcb, net='A'):
    """the rows of `net`'s copper in openings that are not its own"""
    return [r for r in mask_openings.rows_of(pcb, pcb.segments, pcb.vias) if pcb.nets[r['net_id']].name == net]


def main():
    work = tempfile.mkdtemp(prefix='krt_drawn_')
    try:
        # 1
        b = RoutingBoard(w=40, h=30)
        part(b, 'SW1', 10, 10, [('1', -2, 0, 'A', 1, 1, TOP), ('2', 2, 0, 'B', 1, 1, TOP), ('3', 8, 0, 'C', 1, 1, TOP)],
             [rect(0, 0, 6, 2), rect(2, 0, 1.4, 1.4), rect(0, 0, 6, 2, 'B.Mask'),
              '(fp_text user "ABC" (at 0 0) (layer "F.Mask") (uuid "t") (effects (font (size 1 1) (thickness 0.15))))'], rot=90)
        part(b, 'JP1', 30, 10, [('1', 0, 0, 'A', 1, 1, TOP)], [rect(0, 0, 3, 3)], attr='(attr smd allow_soldermask_bridges)')
        b.pad('J1', 25, 25, 'D', tht=True)
        b.items += ['  ' + rect(25, 25, 3, 3, 'B.Mask', 'gr'), '  (gr_circle (center 5 25) (end 6 25) (stroke (width 0.2) (type solid)) '
                    '(fill no) (layer "F.Mask") (uuid "logo"))']
        file = put(work, 'read', b)

        def read(pcb):
            return [(o.owner, o.layer, sorted(pcb.nets[n].name for n in o.nets), [round(v, 1) for v in o.shape.bounds])
                    for o in board_drawn_openings(pcb)]
        pcb = parse_kicad_pcb(file)
        got = read(pcb)
        check('1. each shape with the nets of the pads in it on its own side, turned with its part; no text, none of a part that '
              'allows bridges', got == [('SW1', 'F.Cu', ['A', 'B'], [9, 7, 11, 13]), ('SW1', 'F.Cu', ['B'], [9.3, 7.3, 10.7, 8.7]),
                                        ('SW1', 'B.Cu', [], [9, 7, 11, 13]), ('', 'B.Cu', ['D'], [23.5, 23.5, 26.5, 26.5]),
                                        ('', 'F.Cu', [], [3.9, 23.9, 6.1, 26.1])], got)
        check('1. ...and its name', [o.label() for o in board_drawn_openings(pcb)][2:4] == [
            'the opening SW1 draws on B.Mask', 'the opening the board draws on B.Mask'])
        from mask_artwork import take_over
        again, moved = parse_kicad_pcb(file), parse_kicad_pcb(file)
        moved.footprints['SW1'].x += 1
        for other in (again, moved):
            take_over(other, pcb)
        check('1. ...read once for a board and the file a run on it wrote, and again where a part was moved', again.board_info.mask_drawn
              is pcb.board_info.mask_drawn and moved.board_info.mask_drawn is None and read(moved)[0][3] != got[0][3])

        # 2
        wide = put(work, 'wide', beside())
        pcb = parse_kicad_pcb(wide)
        kos = derive_mask_openings(pcb)
        check('2. closed to the tracks and vias of the other nets, on its layer alone', len(kos) == 1 and kos[0]['nets'] == {'A'} and (
            kos[0]['layers'], kos[0]['tracks_allowed'], kos[0]['vias_allowed']) == ({'F.Cu'}, False, False), kos)
        near = RoutingBoard(w=40, h=20)
        part(near, 'R3', 20, 10, [('1', 0, 0, 'B', 2, 2, TOP)], [rect(0, 0, 2.1, 2.1)])
        near.pad('R1', 3, 10, 'A')
        check('2. ...none where the pads\' clearance keeps as much', derive_mask_openings(parse_kicad_pcb(put(work, 'small', near))) == [])
        pcb.board_info.mask_keepouts = False
        check('2. ...none in a run told not to keep out of the mask', derive_mask_openings(pcb) == [])
        two = RoutingBoard(w=40, h=20)
        for i, net in enumerate('XPN'):
            two.pad(f'J{i}', 35, 5 + 5 * i, net)
        part(two, 'U1', 20, 10, [(n, x, 0, net, 0.4, 1, TOP) for n, x, net in (('1', -1, 'X'), ('2', 0, 'P'), ('3', 1, 'N'))],
             [rect(x, 0, 0.9, 1.5) for x in (-1, 0, 1)])
        pcb = parse_kicad_pcb(put(work, 'pair', two))
        attach(pcb, derive_mask_openings(pcb))
        ids = {n.name: i for i, n in pcb.nets.items()}

        def shut_to(*nets, **kw):
            return sorted({'P', 'N', 'X'} - set(pcb._net_keepouts[i]['nets']) for i in _binding(pcb, [ids[n] for n in nets], **kw))
        check('2. ...a pair keeps out of the third pad\'s, not out of its own two', shut_to('P', 'N', pair=True) == [{'X'}], str(shut_to('P', 'N', pair=True)))
        check('2. ...each net alone out of both the others\'', len(shut_to('P')) == 2)

        # 3
        a, _said = routed(wide, os.path.join(work, 'wide_out.kicad_pcb'))
        check('3. another net goes round the opening', joined(a) and not foreign(a), len(foreign(a)))
        there = []
        for on in (False, True):
            live = parse_kicad_pcb(wide)
            (_n, _f, _t, res), _said = routed(wide, '', plugin=live, mask_keepouts=on)
            given = parse_kicad_pcb(wide)
            copper = [s for r in res['results'] for s in r.get('new_segments') or []]
            there.append((bool(copper), bool(mask_openings.rows_of(given, copper, [])), res['mask_openings']))
        check('3. ...in the plugin too, and told not to keep out it goes straight on', there == [(True, True, []), (True, False, [])], there)
        from shapely.geometry import LineString

        def how_far(a):
            opening = max(board_drawn_openings(a), key=lambda o: o.shape.area).shape
            return min(opening.distance(LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)])) - s.width / 2 for s in a.segments
                       if a.nets[s.net_id].name == 'A' and s.layer == 'F.Cu')
        far = put(work, 'margin', beside(), 0.25)
        a, _said = routed(far, os.path.join(work, 'margin_out.kicad_pcb'))
        check('3. ...the board\'s margin farther off', joined(a) and not foreign(a) and how_far(a) >= 0.25, round(how_far(a), 3))
        b = RoutingBoard(w=40, h=20)
        b.pad('R1', 3, 10, 'A')
        b.pad('R2', 37, 10, 'A')
        part(b, 'G1', 20, 10, [], [rect(0, 0, 3, 3)])
        a, _said = routed(put(work, 'logo_far', b, 0.25), os.path.join(work, 'logo_far_out.kicad_pcb'))
        check('3. ...and as far off a logo, that no pad stands in', joined(a) and how_far(a) >= 0.25, round(how_far(a), 3))
        own = beside()
        part(own, 'R5', 20, 3, [('1', 0, 0, 'B', 1, 1, TOP)], [])
        from route import batch_route
        with contextlib.redirect_stdout(io.StringIO()):
            batch_route(put(work, 'own', own), os.path.join(work, 'own_out.kicad_pcb'), ['B'], track_width=0.3, clearance=0.15,
                        via_size=0.5, via_drill=0.3, layers=['F.Cu', 'B.Cu'])
        got = parse_kicad_pcb(os.path.join(work, 'own_out.kicad_pcb'))
        from check_connected import check_net_connectivity
        nid = next(i for i, n in got.nets.items() if n.name == 'B')
        check('3. ...and the pad\'s own net goes in', check_net_connectivity(
            nid, [s for s in got.segments if s.net_id == nid], [v for v in got.vias if v.net_id == nid], got.pads_by_net[nid], [],
            pcb_data=got)['connected'])

        # 4
        def button(b):
            part(b, 'SW1', 20, 10, [('1', 0, 0.9, 'B', 0.6, 0.6, TOP)], [rect(0, 0, 1.4, 3.4)])
            b.pad('R3', 30, 17, 'B')

        def logo(b):
            part(b, 'G1', 20, 10, [], [rect(0, 0, 1.4, 3.4)])
        for what, drawn, said_as in (('4. a net whose only way lies through an opening is joined', button, 'the opening SW1 draws on F.Mask'),
                                     ('4. ...and one whose only way lies through a logo', logo, 'the opening G1 draws on F.Mask')):
            doc = os.path.join(work, 'slot.json')
            slot = put(work, 'slot_' + drawn.__name__, walled(drawn))
            a, said = routed(slot, slot[:-10] + '_out.kicad_pcb', json_out=doc)
            with open(doc, encoding='utf-8') as f:
                rows = json.load(f).get('mask_openings') or []
            check(what, joined(a), said[-500:])
            check('4. ...and named, with how deep it lies there', [(r['net'], r['pad']) for r in rows] == [('A', said_as)] and rows[0]['deep_mm'] > 0.2
                  and 'In a mask opening of other nets' in said, rows)

        # 5
        from check_drc import copper_keepout_gate
        pcb = parse_kicad_pcb(wide)
        attach(pcb, derive_mask_openings(pcb))
        ids = {n.name: i for i, n in pcb.nets.items()}
        spot = {n: Via(20, 9.95, 0.5, 0.3, ['F.Cu', 'B.Cu'], ids[n]) for n in 'AB'}       # (0.4 mm off the pad, in its opening)
        gate = copper_keepout_gate(pcb)
        check('5. a via beside the pad is refused to another net, not to the pad\'s', (bool(gate(vias=[spot['A']])), gate(vias=[spot['B']])) == (True, ''))
        ok = {n: via_site_filter(pcb, ids[n], 0.5) for n in 'AB'}
        check('5. ...by the search for via sites too', ok['B'] is None and not ok['A'](20, 9.95) and ok['A'](20, 9.0))
        with mask_openings.lifted(pcb):
            check('5. ...and lifted there is none', copper_keepout_gate(pcb) is None and pcb.board_info.mask_keepouts is False)
        check('5. ...for that question alone', bool(copper_keepout_gate(pcb)(vias=[spot['A']])) and pcb.board_info.mask_keepouts is None)

        b = RoutingBoard(w=40, h=20)
        part(b, 'JP1', 20, 10, [('1', -0.7, 0, 'A', 1, 1, TOP), ('2', 0.7, 0, 'B', 1, 1, TOP)], [rect(0, 0, 4, 2.4)])
        shared = parse_kicad_pcb(put(work, 'shared', b))
        attach(shared, derive_mask_openings(shared))
        a, gate = next(i for i, n in shared.nets.items() if n.name == 'A'), copper_keepout_gate(shared) or (lambda **_kw: '')
        got = [bool(gate(vias=[Via(x, 10, 0.5, 0.3, ['F.Cu', 'B.Cu'], a)])) for x in (18.4, 19.3, 17.7)] + [
            bool(gate(segments=[Segment(16, 10, 19.3, 10, 0.2, 'F.Cu', a)]))]
        check('5. a shared opening: no via beside the pad, one in it or off the opening, and a track', got == [True, False, False, False], got)
        import rail_widths
        line, at = Segment(17, 9.7, 23, 9.7, 0.2, 'F.Cu', ids['A']), rail_widths._mask_openings(pcb)
        room = [round(rail_widths._mask_room(at, ids[n], line, 4.0), 4) for n in 'AB']
        check('5. a power track is widened as far as the opening, the pad\'s own net\'s further', room == [0.2, float('inf')], room)

        # 6
        from check_drc import run_drc

        def with_copper(name, *more):
            """the wide board with A straight on in three pieces, and MORE"""
            b = beside()
            for x0, x1 in ((3, 19), (19, 21), (21, 37)):
                b.seg(x0, 10, x1, 10, 'A')
            for x, y, net in more:
                b.via(x, y, net)
            return put(work, name, b)

        def rows_in(board, **kw):
            with contextlib.redirect_stdout(io.StringIO()):
                return [(r['type'], r.get('accepted'), r.get('net1'), r.get('pad_ref'), r.get('item')) for r in
                        run_drc(board, clearance=0.15, quiet=True, print_summary=False, **kw) if r['type'] == 'mask-opening' or not r.get('accepted')]
        straight = with_copper('straight', (20.2, 9.95, 'A'))
        want = [('mask-opening', 'mask-opening', 'A', 'the opening SW1 draws on F.Mask', kind) for kind in ('track', 'via')]
        got = rows_in(straight)
        check('6. check_drc names a net\'s tracks in one opening once and each via, and as no violation', sorted(got) == want, got)
        check('6. ...what the given board had is the given board\'s', {r[1] for r in rows_in(straight, baseline=straight)} == {'inherited-mask-opening'})
        art = RoutingBoard(w=40, h=20)
        part(art, 'G1', 20, 10, [], [rect(0, 0, 3, 3)])
        art.seg(3, 10, 37, 10, 'A')
        lone = rows_in(put(work, 'lone', art))
        art.seg(3, 9, 37, 9, 'B')
        both = rows_in(put(work, 'both', art))
        check('6. one net alone in what no pad stands in is no finding, two are', (lone, sorted(r[2] for r in both)) == ([], ['A', 'B']), (lone, both))
        import kicad_drc_compare as kdc
        real = kdc.run_kicad_drc
        at = {'description': 'Rectangle of SW1 on F.Mask', 'pos': {'x': 18.55, 'y': 9.9}}
        rows = [{'type': 'solder_mask_bridge', 'severity': 'error', 'description': 'x', 'items': [at, it]} for it in (
            {'description': 'Via [A] on F.Cu - B.Cu', 'pos': {'x': 20.2, 'y': 9.95}}, {'description': 'Track [A] on F.Cu, length 2.0 mm', 'pos': {'x': 19, 'y': 10}})]
        kdc.run_kicad_drc = lambda f: (kdc.take_kicad_report({'kicad_version': '10.0.6', 'violations': rows if 'straight' in os.path.basename(f) else []}), None)
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                d = kdc.compare_board_data(straight, clearance=0.15, baseline=wide)
        finally:
            kdc.run_kicad_drc = real
        got = [d['mask_openings'][k] for k in ('both', 'kicad_only', 'check_drc_only')] + [d['check_drc'], d['kicad']]
        check('6. ...and the grade pairs them with KiCad\'s, in no count of violations', got == [2, 0, 0, 0, 0], got)

        # 7
        def hole(b, ref, x, y, size, drill, layers='"*.Cu" "*.Mask"', more=''):
            b.items.append(f'  (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y}) (property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS") '
                           f'(uuid "{ref}r"))\n    (pad "" np_thru_hole circle (at 0 0) (size {size} {size}) (drill {drill}) (layers {layers}) {more} (uuid "{ref}h")))')
        ALONE = '"*.Mask"'
        b = RoutingBoard(w=60, h=30)
        for ref, *how in (('H1', 5, 5, 2.0, 1.4, ALONE), ('H2', 15, 5, 1.7, 1.4, ALONE), ('H3', 25, 5, 3, 3, '"*.Cu" "*.Mask"', '(solder_mask_margin 1.2)'),
                          ('H4', 35, 5, 3, 3, '"*.Cu" "*.Mask"', '(solder_mask_margin 1.2) (clearance 1.2)'), ('H5', 45, 5, 4, 2, '"*.Cu" "*.Mask"', '(solder_mask_margin 0.4)'),
                          ('H6', 55, 5, 4, 2), ('H7', 5, 20, 2.0, 1.4, '"F.Mask"')):
            hole(b, ref, *how)
        b.items.append('  (footprint "synth:T" (layer "F.Cu") (uuid "TP1") (at 15 20) (property "Reference" "TP1" (at 0 0 0) (layer "F.SilkS") (uuid "TP1r"))\n'
                       '    (pad "" smd circle (at 0 0) (size 2 2) (layers "F.Mask") (uuid "TP1p")))')
        b.pad('R1', 40, 20, 'A')
        pcb = parse_kicad_pcb(put(work, 'holes', b))
        got = sorted((o.owner, o.kind, o.layer, round(o.shape.bounds[2] - o.shape.bounds[0], 3)) for o in board_drawn_openings(pcb))
        check('7. the openings of the pads without copper', got == [
            ('H1', 'hole', 'B.Cu', 2.0), ('H1', 'hole', 'F.Cu', 2.0), ('H3', 'hole', 'B.Cu', 5.4), ('H3', 'hole', 'F.Cu', 5.4), ('H5', 'land', 'B.Cu', 4.8),
            ('H5', 'land', 'F.Cu', 4.8), ('H7', 'hole', 'F.Cu', 2.0), ('TP1', 'pad', 'F.Cu', 2.0)], got)
        check('7. ...and their names', sorted({o.label() for o in board_drawn_openings(pcb) if o.owner in ('H7', 'TP1')}) == [
            'the opening TP1 has on F.Mask', 'the opening round a hole of H7 on F.Mask'])

        def pegs(at, *walls):
            """A straight on past two pegs, each in a land of mask alone 1.2 mm wider than its drill"""
            b = walled() if walls else RoutingBoard(w=40, h=20)
            for i in (1, 2) if not walls else ():
                b.pad(f'R{i}', 3 if i == 1 else 37, 10, 'A')
            for i, y in enumerate(at):
                hole(b, f'H{i}', 20, y, 2.6, 1.4, ALONE)
            return b
        round_it, slot = put(work, 'round', pegs([11.3])), put(work, 'pegs', pegs([8.9, 11.1], True))
        a, _said = routed(round_it, round_it[:-10] + '_out.kicad_pcb')
        check('7. a net goes round a peg\'s opening', joined(a) and not foreign(a), len(foreign(a)))
        a, said = routed(slot, slot[:-10] + '_out.kicad_pcb', json_out=doc)
        with open(doc, encoding='utf-8') as f:
            rows = json.load(f).get('mask_openings') or []
        check('7. ...and through between two of them where there is no other way, named', joined(a) and {r['pad'] for r in rows} <= {
            f'the opening round a hole of H{i} on F.Mask' for i in (0, 1)} and rows, (joined(a), rows))

        def spot(*pads):
            """A straight on through a pad of mask alone, with PADS (x, net) in it"""
            b = RoutingBoard(w=40, h=20)
            b.pad('R1', 3, 10, 'A')
            b.pad('R2', 37, 10, 'A')
            b.items.append('  (footprint "synth:T" (layer "F.Cu") (uuid "JP1") (at 20 10) (property "Reference" "JP1" (at 0 0 0) (layer "F.SilkS") (uuid "JP1r"))\n'
                           '    (pad "" smd rect (at 0 0) (size 3 3) (layers "F.Mask") (uuid "JP1p"))'
                           + ''.join(f'\n    (pad "{n}" smd rect (at {x} 1) (size 0.8 0.8) (layers "F.Cu") (net {b.net(n)} "{n}") (uuid "JP1{n}"))' for x, n in pads) + ')')
            for x, n in pads:
                b.pad('R' + n, 20 + 5 * x, 17, n)
            return b
        for what, pads, pieces in (('7. a pad of mask alone round two pads, a jumper: other nets keep out', ((-0.7, 'B'), (0.7, 'C')), 5),
                                   ('7. ...with none in it, a probe\'s spot: the track goes straight on, and nothing is said', (), 1)):
            f = put(work, 'spot', spot(*pads))
            a, said = routed(f, f[:-10] + '_out.kicad_pcb')
            n = sum(s.net_id == next(i for i, net in a.nets.items() if net.name == 'A') for s in a.segments)
            check(what, joined(a) and not foreign(a) and (n == 1) == (pieces == 1) and 'mask opening' not in said, (n, len(foreign(a))))
        a = parse_kicad_pcb(f)
        attach(a, derive_mask_openings(a))
        gate = copper_keepout_gate(a) or (lambda **_kw: '')
        got = [bool(gate(vias=[Via(x, 10, 0.5, 0.3, ['F.Cu', 'B.Cu'], 1)])) for x in (20.5, 21.7, 21.8)]
        check('7. ...and no via stands in a probe\'s spot, its hole under the probe', got == [True, True, False], got)


        def poured(name, *pours, straight=False):
            """the board with a probe's spot, 3 x 3 mm at (20, 10), and POURS (net, layer, x0, y0, x1, y1); STRAIGHT: A laid straight on"""
            b = spot()
            for i, (net, layer, x0, y0, x1, y1) in enumerate(pours):
                b.items.append(f'  (zone (net {b.net(net)}) (net_name "{net}") (layer "{layer}") (uuid "z{i}") (hatch edge 0.5) (connect_pads yes (clearance 0.2)) '
                               f'(min_thickness 0.2) (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3)) (polygon (pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1}))))')
            b.pad('G1', 10, 16, 'GND')
            if straight:
                b.seg(3, 10, 37, 10, 'A')
            return put(work, name, b)
        full = ('GND', 'F.Cu', 1, 1, 39, 19)

        def track_shut(board):
            """the nets whose tracks the spot is closed to"""
            pcb = parse_kicad_pcb(board)
            return [sorted(k['nets']) for k in derive_mask_openings(pcb) if not k['tracks_allowed']]
        got = [track_shut(poured(f'pour{i}', *its)) for i, its in enumerate((
            [full], [('GND', 'B.Cu', 1, 1, 39, 19)], [('GND', 'F.Cu', 1, 12, 39, 19)], [('A', 'F.Cu', 1, 1, 39, 19)], [full, ('A', 'F.Cu', 19, 9, 21, 11)]))]
        check('7. a probe\'s spot with a pour in it is closed to the other nets\' tracks; not one with a pour on the other side, or beside it',
              got == [[['A']], [], [], [['GND']], []], got)
        in_pour = poured('in_pour', full)
        a, said = routed(in_pour, in_pour[:-10] + '_out.kicad_pcb')
        check('7. ...the net goes round it, the pour\'s own is let in', joined(a) and not foreign(a) and 'mask opening' not in said, len(foreign(a)))
        a, _said = routed(in_pour, in_pour[:-10] + '_told.kicad_pcb', mask_keepouts=False)
        check('7. ...and told not to keep out it goes straight on', joined(a) and sum(a.nets[s.net_id].name == 'A' for s in a.segments) == 1)
        lies_in = poured('lies_in', full, straight=True)

        # 8
        from kicad_oracle import find_kicad_cli
        cli = find_kicad_cli(warn=False)
        if cli:
            import subprocess

            def kicad(board):
                out = board[:-10] + '_drc.json'
                subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--severity-error', '--format', 'json', '-o', out, board], capture_output=True)
                with open(out, encoding='utf-8') as f:
                    return sorted(i['description'].split(' ')[0] for v in json.load(f)['violations'] if v['type'] == 'solder_mask_bridge'
                                  for i in v['items'] if 'Mask' not in i['description'])
            got = [kicad(f) for f in (os.path.join(work, 'wide_out.kicad_pcb'), os.path.join(work, 'margin_out.kicad_pcb'), round_it[:-10] + '_out.kicad_pcb', straight)]
            check('8. ...nothing where it went round a probe\'s spot in a pour, and something where it lies in it', [
                kicad(in_pour[:-10] + '_out.kicad_pcb'), bool(kicad(lies_in))] == [[], True])
            # (which of the copper in an opening it names is KiCad's choice, and not always the same)
            check('8. KiCad finds nothing where the net went round, and something where it went on', got[:3] == [[], [], []] and got[3], got)
            land = RoutingBoard(w=40, h=20)
            hole(land, 'H1', 20, 10, 3, 2, more='(solder_mask_margin 0.4)')
            for y in (8.2, 11.8):
                land.seg(3, y, 37, y, 'A')
            land = put(work, 'land', land)
            got = kicad(land), [r[2:] for r in rows_in(land)]
            check('8. ...one net beside an unplated land is a finding, each track, to both', got == (
                ['NPTH', 'NPTH', 'Track', 'Track'], [('A', 'the opening round a hole of H1 on F.Mask', 'track')] * 2), got)
        else:
            print('SKIP 8. no kicad-cli here')

        # 9
        from math import cos, hypot, radians, sin
        from mask_artwork import reach_as_drawn

        def strokes(x, y, w, h, over, wide=0.16):
            """four lines round a pad of W x H at (X, Y), their outer edge OVER past it"""
            hx, hy = w / 2 + over - wide / 2, h / 2 + over - wide / 2
            c = [(x + i * hx, y + j * hy) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            return [f'(fp_line (start {p[0]:.4f} {p[1]:.4f}) (end {q[0]:.4f} {q[1]:.4f}) (stroke (width {wide}) (type solid)) (layer "F.Mask"))'
                    for p, q in zip(c, c[1:] + c[:1])]
        b = RoutingBoard(w=40, h=20)
        part(b, 'U1', 10, 10, [('1', 0, 0, 'A', 1, 0.3, TOP), ('2', 0, 1, 'B', 1, 0.3, TOP), ('3', 0, 1.5, 'C', 1, 0.3, TOP)],
             strokes(0, 0, 1, 0.3, 0.12) + strokes(0, 1, 1, 0.3, 0.19))
        part(b, 'SW1', 25, 10, [('1', 0, 0, 'A', 1, 1, TOP), ('2', 6, 0, 'B', 1, 1, TOP)], [rect(0, 0, 2.2, 2.2)])
        part(b, 'JP1', 35, 10, [('1', -0.7, 0, 'A', 1, 1, TOP), ('2', 0.7, 0, 'B', 1, 1, TOP)], [rect(0, 0, 2.6, 1.2)])
        got = []
        for margin in (0.0, 0.05):
            pcb = parse_kicad_pcb(put(work, f'strokes{margin}', b, margin))
            n = reach_as_drawn(pcb)
            got.append((n, {f'{r}.{p.pad_number}': round(p.mask_reach, 2) for r in ('U1', 'SW1', 'JP1') for p in pcb.footprints[r].pads if p.mask_reach > 0}))
        far = hypot(0.04, 0.04) + 0.08              # (the strokes' ends are round)
        check('9. strokes round a pad are its own opening, to their corner', got == [(1, {'U1.1': round(far + m, 2)}) for m in (0, 0.05)], got)

        import subprocess
        fixture, ref, led = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'kicad_files', 'tigard'), 'U3', {}
        given = parse_kicad_pcb(fixture + '.kicad_pcb').footprints[ref]
        with open(fixture + '.kicad_pcb', encoding='utf-8') as f:
            text = f.read()
        i = text.rfind('(footprint', 0, text.index(f'"{ref}"'))
        end, depth = i, 0
        while depth or end == i:
            depth += {'(': 1, ')': -1}.get(text[end], 0)
            end += 1
        c, s, drawn = cos(radians(given.rotation)), sin(radians(given.rotation)), []
        for p in given.pads:
            if p.net_id and min(p.size_x, p.size_y) < 1:
                dx, dy, turned = p.global_x - given.x, p.global_y - given.y, round(given.rotation) % 180 == 90
                drawn += strokes(dx * c - dy * s, dx * s + dy * c, *((p.size_y, p.size_x) if turned else (p.size_x, p.size_y)), 0.12)
        for name, more in (('plain', []), ('drawn', drawn)):
            file = os.path.join(work, f'fan_{name}.kicad_pcb')
            with open(file, 'w', encoding='utf-8') as f:
                f.write(text[:end - 1] + '\n'.join(more) + text[end - 1:])
            r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router', 'qfn_fanout.py'),
                                file, '--output', file[:-10] + '_out.kicad_pcb', '--component', ref, '--width', '0.1', '--clearance', '0.1'],
                               capture_output=True, text=True, encoding='utf-8')
            said = [json.loads(line[14:]) for line in r.stdout.split('\n') if line.startswith('JSON_SUMMARY: ')]
            if not said:
                raise SystemExit(f'BROKEN TEST: qfn_fanout.py said nothing (exit {r.returncode}): {(r.stdout + r.stderr)[-600:]}')
            out = parse_kicad_pcb(file[:-10] + '_out.kicad_pcb')
            new = len(out.segments) + len(out.vias) - len(parse_kicad_pcb(file).segments) - len(parse_kicad_pcb(file).vias)
            led[name] = said[-1]['escaped'], new > 50, len([1 for r in mask_openings.rows_of(out, out.segments, out.vias) if (r.get('opening') and r['opening'].owner == ref)])
        check('9. a fan-out leaves nothing in the strokes round other nets\' pads', led['drawn'][0] == led['plain'][0] > 30 and led['drawn'][1:] == (True, 0), led)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print('\n' + ('ALL PASS' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS)))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
