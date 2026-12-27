#!/usr/bin/env python3
"""A pocket is the room, not the part: the pads of every part standing in one pocket are asked together, and a pocket
the lanes leave over-full with no tie inside it has its poured pads tied before the lanes of a lay made again
(awx/pocket_ways.py: full, together; awx/route_bus._pocket_ties' `first`, _lay_taught; awx/field_ties.rails_before
and lay_rails' `first`).

  python3 tests/test_622_pocket_room.py

Three capacitors in a row between two of a bus's lanes on their layer, each a rail's pad and the ground's, the three
rails three nets: over the row and under it a channel one track wide, the strip closed at its far end, and the lanes
of the other layers along the strip at their pitch so that no via of any rung fits in it. Asked part by part, each
capacitor has its two ways -- the two channels, the same two for all three -- and the row was handed on as it stood:
past the first capacitor's rail pad three nets have two channels between them.

On a board of its own -- four layers, the ground poured on the first inner one, the rails not poured:

1. witness: each part asked by itself has a way for both its pads (what the question said of the row before);
2. the pocket asked whole is over-full: one pocket of the three parts, six pads, a way for five, the three ground
   pads its poured pads;
3. controls, each one fact changed -- room for a second track under the row, the three rails one net: not over-full;
4. a second row in a strip of its own is a pocket of its own, and neither over-full with room under each; a part
   over-full by itself (no channel under the row) is a pocket by itself, as it was asked before;
5. the stage (_pocket_ties): no tie inside the pocket at any rung, the pad left named walled in, and the three ground
   pads taught to the next lay (`first`);
6. the rail-tie pass takes them: rails_before names the taught pads (and none without them), and lay_rails gives
   each a track and a via of its net beside it, on the board before the lanes;
7. the group laid again (_lay_taught): the lesson written and given to the second lay (TIES_FIRST), which stands
   where it grades better and not where it does not; a lay that teaches nothing is laid once.
"""
import contextlib
import copy
import json
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
os.environ.pop('AWX_RULES', None)
os.environ.pop('TIES_FIRST', None)
import awx_settings  # noqa: E402
import field_ties as ft  # noqa: E402
import pocket_ways as pw  # noqa: E402
import route_bus as rb  # noqa: E402
import rules  # noqa: E402
from kicad_parser import Segment, Via  # noqa: E402

fails = []


def check(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


CHAIN = (0.1, 0.45, 0.1)                # (track, via, clearance): the sizes the chain routes at
GND, RA, RB, RC, LANE0 = 1, 2, 3, 4, 5
UNDER = [8.9, 9.3, 9.7, 10.1, 10.5, 10.9, 11.3]     # the other layers' lanes along the strip: no via of any rung fits
ROW = 10.0                              # the row: pads 0.3 mm square, a channel 0.35 mm high over it and under it


def write(path, lanes=True, low=10.55, rails=(RA, RB, RC), second=False):
    """the board: the capacitors C1, C2, C3 on F.Cu in a row at y ROW -- each a rail's pad (`rails`) and the ground's,
    0.6 mm apart, the parts 0.8 mm -- and U1 far off with each net's other pad. With `lanes`, the bus: on F.Cu a lane
    over the row at y 9.45 and one under it at `low`, from x 4 to x 13.2 and joined there (the strip's closed end);
    on In2.Cu and B.Cu lanes along the strip at the heights UNDER. `second`: three more capacitors the same, in a
    strip of their own at y 14 with its lanes. The ground is poured on In1.Cu"""
    names = {GND: 'GND', RA: 'RA', RB: 'RB', RC: 'RC'}
    n_l = LANE0
    L = ['(kicad_pcb', '\t(version 20241229)', '\t(generator "pcbnew")', '\t(generator_version "9.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(layers (0 "F.Cu" signal) (4 "In1.Cu" signal) (6 "In2.Cu" signal) (2 "B.Cu" signal)'
         ' (25 "Edge.Cuts" user))', '\t(setup (pad_to_mask_clearance 0))', '\t(net 0 "")']
    body = []

    def part(ref, pads):
        body.append(f'\t(footprint "synth:C" (layer "F.Cu") (uuid "fp-{ref}") (at 0 0)')
        body.append(f'\t\t(property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS") (uuid "ref-{ref}"))')
        for num, x, y, net in pads:
            body.append(f'\t\t(pad "{num}" smd rect (at {x} {y}) (size 0.3 0.3) (layers "F.Cu") '
                        f'(net {net} "{names[net]}") (uuid "pad-{ref}-{num}"))')
        body.append('\t)')

    def seg(x1, y1, x2, y2, layer, net):
        body.append(f'\t(segment (start {x1} {y1}) (end {x2} {y2}) (width 0.1) (layer "{layer}") (net {net}) '
                    f'(uuid "s-{len(body)}"))')
    part('U1', [(str(i + 1), 3.0, 3.0 + i, n) for i, n in enumerate((GND, RA, RB, RC))])
    rows = [(ROW, 'C', 0)] + ([(ROW + 4.0, 'D', 4.0)] if second else [])
    for y, pre, dy in rows:
        for i, rail in enumerate(rails):
            part(f'{pre}{i + 1}', [('1', 9.0 + 1.4 * i, y, rail), ('2', 9.6 + 1.4 * i, y, GND)])
        if lanes:
            seg(4.0, 9.45 + dy, 13.2, 9.45 + dy, 'F.Cu', n_l)
            seg(13.2, 9.45 + dy, 13.2, low + dy, 'F.Cu', n_l)
            seg(4.0, low + dy, 13.2, low + dy, 'F.Cu', n_l + 1)
            n_l += 2
            for u in UNDER:
                for layer in ('In2.Cu', 'B.Cu'):
                    seg(4.0, u + dy, 13.6, u + dy, layer, n_l)
                n_l += 1
    L += [f'\t(net {i} "{n}")' for i, n in names.items()] + [f'\t(net {i} "L{i}")' for i in range(LANE0, n_l)] + body
    L += ['\t(zone (net 1) (net_name "GND") (layer "In1.Cu") (uuid "z-gnd") (hatch edge 0.5)',
          '\t\t(connect_pads (clearance 0.2)) (min_thickness 0.2) (filled_areas_thickness no)',
          '\t\t(fill (thermal_gap 0.3) (thermal_bridge_width 0.3))',
          '\t\t(polygon (pts (xy 1 1) (xy 19 1) (xy 19 19) (xy 1 19)))', '\t)']
    for (x1, y1), (x2, y2) in (((0, 0), (20, 0)), ((20, 0), (20, 20)), ((20, 20), (0, 20)), ((0, 20), (0, 0))):
        L.append(f'\t(gr_line (start {x1} {y1}) (end {x2} {y2}) (stroke (width 0.1) (type default)) '
                 f'(layer "Edge.Cuts") (uuid "e-{x1}-{y1}"))')
    with open(path, 'w') as f:
        f.write('\n'.join(L + [')']) + '\n')
    return path


def bus_of(pcb):
    return sorted(n.name for i, n in pcb.nets.items() if i >= LANE0)


def asked(pcb, path, only=None):
    return pw.full(pcb, path, ['U1'], bus_of(pcb), CHAIN, only=only)


GROUND = ['C1.2', 'C2.2', 'C3.2']
with tempfile.TemporaryDirectory() as td:
    path = write(os.path.join(td, 'row.kicad_pcb'))
    pcb = ft._load(path)

    # ---- 1. witness: each part by itself has its ways
    alone = {r: asked(pcb, path, only=[r]) for r in ('C1', 'C2', 'C3')}
    if any(alone.values()):
        print(f'BROKEN TEST: each capacitor asked by itself should have a way for both its pads -- {alone}')
        sys.exit(2)
    check(True, '1. witness: each of the three parts asked by itself has a way for both its pads')

    # ---- 2. the pocket asked whole
    got = asked(pcb, path)
    pk = got[0] if got else {}
    check(len(got) == 1 and sorted(pk.get('refs') or ()) == ['C1', 'C2', 'C3'] and pk.get('layer') == 'F.Cu',
          '2. the three parts stand in one pocket, asked whole and over-full -- '
          + (f'{[(g.get("refs") or g.get("ref"), g["left"]) for g in got]}' if got else 'no pocket named: the row is '
             'asked part by part, and each part has its two ways, the same two'))
    check(len(pk.get('served') or ()) == 5 and len(pk.get('pads') or ()) == 1,
          f'2. ...six pads, a way for five -- served {sorted(pk.get("served") or ())}, left {pk.get("pads")}')
    check(sorted(k for n in pk.get('poured') or () for k in pk['nets'][n]) == GROUND,
          f'2. ...its poured pads the three ground pads -- {pk.get("poured")}')

    # ---- 3. the controls
    p3 = write(os.path.join(td, 'wide.kicad_pcb'), low=10.75)
    r = asked(ft._load(p3), p3)
    check(r == [], f'3. not over-full with room for a second track under the row -- {[g["pads"] for g in r]}')
    p3 = write(os.path.join(td, 'one.kicad_pcb'), rails=(RA, RA, RA))
    r = asked(ft._load(p3), p3)
    check(r == [], f'3. not over-full with the three rails one net (two nets, two ways) -- {[g["pads"] for g in r]}')

    # ---- 4. two rows, each in a strip of its own: two pockets
    p4 = write(os.path.join(td, 'two.kicad_pcb'), second=True)
    r = asked(ft._load(p4), p4)
    check(sorted(sorted(g.get('refs') or ()) for g in r) == [['C1', 'C2', 'C3'], ['D1', 'D2', 'D3']],
          f'4. a second row in a strip of its own is a pocket of its own -- {[g.get("refs") for g in r]}')
    p4 = write(os.path.join(td, 'two_wide.kicad_pcb'), second=True, low=10.75)
    r = asked(ft._load(p4), p4)
    check(r == [], f'4. ...and neither is over-full with room for two tracks under each -- {[g["pads"] for g in r]}')

    p4 = write(os.path.join(td, 'shut.kicad_pcb'), low=10.35)
    r = asked(ft._load(p4), p4)
    check(sorted(g.get('refs') or [g.get('ref')] for g in r) == [['C2'], ['C3']],
          f'4. with no channel under the row a part past the first is over-full by itself, and a pocket by itself -- '
          f'{[g.get("refs") for g in r]}')

    # ---- 5. the stage, its files and graders stood in for
    bare_path = write(os.path.join(td, 'bare.kicad_pcb'), lanes=False)
    import copy_board as cb
    R = lambda tr, vi, dr: types.SimpleNamespace(track=tr, fan_track=tr, clearance=0.1, via_size=vi,  # noqa: E731
                                                 via_drill=dr, grid=0.025, hole_to_hole=0.2, edge_clearance=None)
    rules0, below = R(0.1, 0.45, 0.25), [R(0.09, 0.3, 0.15), R(0.08, 0.25, 0.15)]
    boards, said = {}, []
    step, came = os.path.join(td, 'g.kicad_pcb'), os.path.join(td, 'in.kicad_pcb')
    boards[step], boards[came] = pcb, ft._load(bare_path)

    @contextlib.contextmanager
    def installed(rr):
        saved_ = rules.active
        rules.active = lambda: rr
        try:
            yield
        finally:
            rules.active = saved_

    def relay(p_, tracks, vs):
        b_ = boards[p_]
        b_.segments = list(b_.segments) + [Segment(t['start'][0], t['start'][1], t['end'][0], t['end'][1], t['width'],
                                                   t['layer'], t['net_id']) for t in tracks]
        b_.vias = list(b_.vias) + [Via(v_['x'], v_['y'], v_['size'], v_['drill'], list(v_['layers']), v_['net_id'])
                                   for v_ in vs]

    def clone(src, dst):
        b_ = copy.copy(boards[src])
        b_.segments, b_.vias = list(boards[src].segments), list(boards[src].vias)
        boards[dst] = b_
    grade = lambda b_: dict(open=[], drc=dict(n=0), walled=dict(walled=[]))       # noqa: E731
    with open(os.path.join(td, 'bus.json'), 'w') as f:
        json.dump(dict(routed=bus_of(pcb)), f)
    sj = dict(grade=grade(pcb), buses=[dict(src='U1', dest='U2', summary=os.path.join(td, 'bus.json'))])
    saved = (rb._standing_sizes, rb._ladder, rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, rb._tie_gate,
             ft._load, ft._pours, ft.relay, ft.floors_to_drawn, cb.copy_board)
    load = ft._load
    rb._standing_sizes = lambda board_, sj_, sizes_: (rules0, dict(sizes_))
    rb._ladder = lambda board_, sizes_: (rules0, 'fab', below)
    rb._installed = installed
    rb.parse_kicad_pcb_quiet = lambda p_: boards[p_]
    rb.board_grade = lambda board_, routed, *a_, **k_: grade(boards[routed])
    rb._tie_gate = lambda board_, base, tied, tracks, vs, g, g0, names_, **k_: (tracks, vs, [])
    ft._load = lambda p_: boards[p_]
    ft._pours = lambda p_: {('GND', 'In1.Cu'): [[(1.0, 1.0), (19.0, 1.0), (19.0, 19.0), (1.0, 19.0)]]}
    ft.relay = relay
    ft.floors_to_drawn = lambda p_, tracks, vs: None
    cb.copy_board = clone
    try:
        out, _js, sj2 = rb._pocket_ties(came, step, os.path.join(td, 'g.json'), sj, [('U1', 'U2')], said.append, {})
    finally:
        (rb._standing_sizes, rb._ladder, rb._installed, rb.parse_kicad_pcb_quiet, rb.board_grade, rb._tie_gate,
         ft._load, ft._pours, ft.relay, ft.floors_to_drawn, cb.copy_board) = saved
    rec = sj2.get('pocket_ties') or {}
    check(out == step and rec.get('tied') == [] and sum('no tie inside its pocket' in s for s in said) >= 3,
          f'5. no tie inside the pocket at any rung: nothing laid -- tied {rec.get("tied")}')
    check(sj2['grade']['walled']['walled'] == pk.get('pads') and len(sj2['grade']['walled'].get('full') or ()) == 1,
          f'5. ...the pad left named walled in -- {sj2["grade"]["walled"]}')
    first = rec.get('first')
    check(first == GROUND, f'5. ...and the three ground pads taught to the next lay -- {first}')

    # ---- 6. the rail-tie pass takes them, on the board before the lanes
    a = load(bare_path)
    lanes = set(bus_of(pcb))
    key = lambda p_: f'{p_.component_ref}.{p_.pad_number}'      # noqa: E731
    try:
        taught = sorted(key(p_) for p_ in ft.rails_before(a, {'U1'}, lanes, GROUND))
        others = ft.rails_before(a, {'U1'}, lanes, ['C1.1', 'C9.9', 'U1.1'])
        laid = ft.lay_rails(bare_path, {'U1'}, lanes, first=GROUND)
    except TypeError as exc:
        check(False, f'6. the rail-tie pass takes the pads a lay taught -- it takes none ({exc})')
    else:
        check(ft.rails_before(a, {'U1'}, lanes) == [] and taught == GROUND,
              f'6. rails_before names the taught pads, and none without them -- {taught}')
        check(others == [], '6. ...not a pad of a net with no pour, a pad the board has not, or a pad of the group\'s '
                            'own parts')
        b = load(bare_path)
        vs = [v_ for v_ in b.vias if v_.net_id == GND]
        check(laid is not None and laid['tied'] == GROUND and laid['left'] == [] and len(vs) == 3,
              f'6. lay_rails gives each a via of its net -- tied {laid and laid["tied"]}, {len(vs)} via(s)')
        check(all(any(abs(v_.y - ROW) < 0.9 and abs(v_.x - (9.6 + 1.4 * i)) < 0.9 for v_ in vs) for i in range(3))
              and ft.rails_before(b, {'U1'}, lanes, GROUND) == [],
              '6. ...beside its pad, and once tied none is a pad of rails_before')

    # ---- 7. the group laid again
    def lays(keys):
        """a group's lay stood in for: the lay of tag T writes its board and returns a summary graded `keys[n]` (nets
        open, violations, walled) for the n-th lay, the first teaching GROUND where its key has anything walled"""
        seen = []

        def lay(tag, first=()):
            n = len(seen)
            lesson = awx_settings.get('TIES_FIRST')
            seen.append((tag, json.load(open(lesson)) if lesson else None))
            o, d, w = keys[n]
            out_ = os.path.join(td, f'{tag}.kicad_pcb')
            open(out_, 'w').close()
            sj_ = dict(grade=dict(open=['N'] * o, drc=dict(n=d), walled=dict(walled=['P'] * w)),
                       pocket_ties=dict(first=GROUND if n == 0 and w else []))
            return out_, os.path.join(td, f'{tag}.summary.json'), 0, sj_, [], []
        return lay, seen
    if not hasattr(rb, '_lay_taught'):
        check(False, '7. route_bus._lay_taught: the group laid again with what its lay teaches -- no such stage')
    else:
        lay, seen = lays([(0, 0, 1), (0, 0, 0)])
        got7 = rb._lay_taught(lay, td, 'g7', {}, lambda *a_: None)
        check(seen == [('g7', None), ('g7.again', GROUND)] and awx_settings.get('TIES_FIRST') is None,
              f'7. the lesson given to the second lay alone -- {seen}')
        check(os.path.basename(got7[0]) == 'g7.again.kicad_pcb' and got7[3]['ties_first']['kept'] is True
              and got7[3]['ties_first']['pads'] == GROUND and json.load(open(got7[1]))['ties_first']['kept'] is True,
              f'7. the lay made again grades better and stands, its summary written -- {os.path.basename(got7[0])}')
        lay, seen = lays([(0, 0, 1), (1, 0, 0)])
        got7 = rb._lay_taught(lay, td, 'g8', {}, lambda *a_: None)
        check(os.path.basename(got7[0]) == 'g8.kicad_pcb' and got7[3]['ties_first']['kept'] is False,
              f'7. a lay made again that grades no better is not kept: the first stands -- {os.path.basename(got7[0])}')
        lay, seen = lays([(0, 0, 0)])
        got7 = rb._lay_taught(lay, td, 'g9', {}, lambda *a_: None)
        check(len(seen) == 1 and 'ties_first' not in got7[3], f'7. a lay that teaches nothing is laid once -- {seen}')

print(f'FAILED: {len(fails)}' if fails else 'PASSED')
sys.exit(1 if fails else 0)
