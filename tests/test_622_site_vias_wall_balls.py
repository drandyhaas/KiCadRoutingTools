"""The bus step's walled grade: a via on an array's sites is a wall of its balls, whatever its net.

Under a ball array each ball's way out is its own via's, through the sites between the balls that the field leaves
empty. The field stands a via there for nearly every ball -- the supply balls' drops, the other balls' escapes -- and
the route step does not move another ball's via: it lays a net on from that net's own escape. So a ball whose own via
the vias round it ring in, eight on the eight sites beside it, has no way out, and its net ships open. Read as copper
a later route takes up (another net's escape is none of the walls), that ball read free; three balls so ringed passed
a field whose route step then found no way for any of them.

On synthetic boards, no routing: a two-layer 7 x 7 array at a 0.5 mm pitch (U1), its middle ball on SIG with its own
via on the site south-east of it, R1's pad on SIG 10 mm east, the vias at the finest a later step draws.

1. eight vias of other nets on the sites round SIG's via: the ball is WALLED (route_bus.walled_grade);
2. the same ring with one via gone: the way out through the empty site is a way out -- not walled;
3. the same ring round a ball of a POURED net: its pour joins it -- not walled;
4. the field's lesson for the ringed ball (group_ends.field_walls): the site of one ring via, whose moving frees it,
   left to no other net's via;
5. the same ring, its farthest via a POURED net's drop: the lesson moves the drop, not the nearer escape of another
   ball -- a drop takes another site, shares a via of its net or is strapped, where a ball whose escape moves loses
   the site it had (one field so freed a ball by ringing in its neighbour's);
6. every lesson of that ball in turn (field_walls' `every`, what the lattice's answer in place asks one after the
   other): the one named first -- the drop's --, then each other via of the ring alone, none twice and no set that
   holds one given before.
"""
import contextlib
import io
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from run_utils import evidence  # noqa: E402

PITCH = 0.5
CX, CY = 10.0, 10.0     # the array's middle ball
OWN = (CX + PITCH / 2, CY + PITCH / 2)      # its own via's site
RING = [(OWN[0] + PITCH * a, OWN[1] + PITCH * b) for a in (-1, 0, 1) for b in (-1, 0, 1) if (a, b) != (0, 0)]
GONE = (OWN[0] + PITCH, OWN[1] + PITCH)     # the ring's via left out in the control: the site off the array's middle


def board(ring=(), poured=False, drop=None):
    """a two-layer 30 x 20 mm board: U1, a 7 x 7 array of 0.25 mm pads (the middle one on SIG -- with `poured`, on GND
    under a GND zone -- the eight round it each on a net of its own, the rest on none), SIG's own via on the site
    south-east of the middle ball and a stub to it, R1's pad on the middle ball's net 10 mm east, and a via on each
    point of `ring`, each on the net of a ball round the middle one -- with `drop`, the one on that point on PWR, poured
    on B.Cu"""
    mid = 'GND' if poured else 'SIG'
    nets = ['', mid, 'BUS1'] + [f'N{k}' for k in range(1, 9)] + ['PWR']
    nid = {nm: i for i, nm in enumerate(nets)}
    pads, k_, around = [], 0, iter(range(1, 9))
    for i in range(7):
        for j in range(7):
            k_ += 1
            x, y = (j - 3) * PITCH, (i - 3) * PITCH
            if (i, j) == (3, 3):
                netf = f' (net {nid[mid]} "{mid}")'
            elif abs(i - 3) <= 1 and abs(j - 3) <= 1:
                nm = f'N{next(around)}'
                netf = f' (net {nid[nm]} "{nm}")'
            else:
                netf = ''
            pads.append(f'    (pad "{k_}" smd rect (at {x:g} {y:g}) (size 0.25 0.25) (layers "F.Cu" "F.Mask"){netf} '
                        f'(uuid "u1-p{k_}"))')
    items = [
        f'  (footprint "synth:ARRAY7" (layer "F.Cu") (uuid "u1") (at {CX} {CY})\n'
        f'    (property "Reference" "U1" (at 0 -3 0) (layer "F.SilkS") (uuid "u1-ref")\n'
        f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + '\n'.join(pads) + '\n  )',
        f'  (footprint "synth:P" (layer "F.Cu") (uuid "r1") (at {CX + 10} {CY})\n'
        f'    (property "Reference" "R1" (at 0 -2 0) (layer "F.SilkS") (uuid "r1-ref")\n'
        f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n'
        f'    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu" "F.Mask") (net {nid[mid]} "{mid}") '
        f'(uuid "r1-p1"))\n  )',
        f'  (segment (start {CX} {CY}) (end {OWN[0]} {OWN[1]}) (width 0.1) (layer "F.Cu") (net {nid[mid]}) '
        f'(uuid "stub"))',
        f'  (via (at {OWN[0]} {OWN[1]}) (size 0.25) (drill 0.15) (layers "F.Cu" "B.Cu") (net {nid[mid]}) '
        f'(uuid "own"))']
    for n, (x, y) in enumerate(ring):
        n_ = nid['PWR'] if drop is not None and (x, y) == drop else 3 + n % 8
        items.append(f'  (via (at {x:g} {y:g}) (size 0.25) (drill 0.15) (layers "F.Cu" "B.Cu") (net {n_}) '
                     f'(uuid "ring-{n}"))')
    if drop is not None:
        items.append(f'  (zone (net {nid["PWR"]}) (net_name "PWR") (layer "B.Cu") (uuid "pwr") (hatch edge 0.5)\n'
                     '    (connect_pads (clearance 0.2)) (min_thickness 0.2) (fill (thermal_gap 0.5) '
                     '(thermal_bridge_width 0.5))\n'
                     '    (polygon (pts (xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19))))')
    if poured:
        items.append(f'  (zone (net {nid[mid]}) (net_name "{mid}") (layer "B.Cu") (uuid "pour") (hatch edge 0.5)\n'
                     '    (connect_pads (clearance 0.2)) (min_thickness 0.2) (fill (thermal_gap 0.5) '
                     '(thermal_bridge_width 0.5))\n'
                     '    (polygon (pts (xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19))))')
    head = ('(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n'
            '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
            '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (37 "F.SilkS" user) (39 "F.Mask" user) '
            '(38 "B.Mask" user) (44 "Edge.Cuts" user))\n  (setup (pad_to_mask_clearance 0))')
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(nets)] + items
    body.append('  (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) '
                '(fill none) (uuid "edge"))')
    return head + '\n' + '\n'.join(body) + '\n)\n'


def written(tmp, **boards):
    """each of `boards` (name -> text) written into `tmp`: {name: its path}"""
    out = {}
    for name, text in boards.items():
        p = os.path.join(tmp, name + '.kicad_pcb')
        with open(p, 'w', encoding='utf-8') as f:
            f.write(text)
        out[name] = evidence(p, f'the {name} board')
    return out


def grade(before, after):
    """walled_grade of `after` against `before` (texts), U1 the array, BUS1 the bus: (result, its log lines)"""
    import route_bus
    with tempfile.TemporaryDirectory() as tmp:
        p = written(tmp, before=before, after=after)
        lines = []
        with contextlib.redirect_stdout(io.StringIO()):
            got = route_bus.walled_grade(p['before'], p['after'], ['U1'], ['BUS1'], log=lines.append)
    return got, lines


def test_ring_of_site_vias_walls_the_ball_in():
    got, lines = grade(board(), board(ring=RING))
    assert got['balls'] >= 1, got
    assert got['walled'] == ['U1.25'], (
        f'U1.25 (SIG): its own via ringed by eight vias on the array\'s sites, of other nets -- read '
        f'{"free" if not got["walled"] else got["walled"]}: another ball\'s via under an array is not moved by the '
        f'route step, and the ball has no way out ({[ln for ln in lines if "WALLED" in ln]})')
    assert any('WALLED IN by the step' in ln and 'U1.25 (SIG)' in ln for ln in lines), lines


def test_one_site_empty_is_a_way_out():
    got, lines = grade(board(), board(ring=[q for q in RING if q != GONE]))
    assert got['walled'] == [], (
        f'one site of the ring empty, a way out of the array through it -- read walled: {got["walled"]} {lines}')


def test_poured_ball_is_its_pours():
    got, lines = grade(board(poured=True), board(ring=RING, poured=True))
    assert got['walled'] == [], (f'a poured net\'s ball ringed so is joined by its pour -- read walled: '
                                 f'{got["walled"]} {lines}')


def field_lessons(bare, field):
    """group_ends.field_walls of the board texts `bare` and `field`, U1 the array, BUS1 the bus"""
    import group_ends as ge
    from kicad_parser import parse_kicad_pcb
    with tempfile.TemporaryDirectory() as tmp:
        p = written(tmp, bare=bare, field=field)
        with contextlib.redirect_stdout(io.StringIO()):
            return ge.field_walls(parse_kicad_pcb(p['bare']), p['bare'], p['field'], ['U1'], ['BUS1'])


def test_field_lesson_frees_the_ball():
    got = field_lessons(board(), board(ring=RING))
    balls = [g for g in got if g[0] == 'U1.25']
    assert balls, f'the field rings U1.25 (SIG) in and field_walls names no lesson for it: {got}'
    key, net, kind, what = balls[0]
    assert net == 'SIG' and kind == 'sites', balls
    ring = {(round(x, 3), round(y, 3)) for x, y in RING}
    assert what and all((round(x, 3), round(y, 3)) in ring for x, y in what), (
        f'the lesson\'s sites are not the ring\'s: {what}')


def test_lesson_moves_a_drop_before_an_escape():
    got = [g for g in field_lessons(board(drop=GONE), board(ring=RING, drop=GONE)) if g[0] == 'U1.25']
    assert got, 'the field rings U1.25 (SIG) in and field_walls names no lesson for it'
    assert got[0][2] == 'sites' and got[0][3] == [(round(GONE[0], 4), round(GONE[1], 4))], (
        f'U1.25\'s ring holds PWR\'s drop at {GONE}, whose moving frees it, and the lesson moves another ball\'s '
        f'escape instead: {got[0]}')


def test_every_lesson_in_turn():
    import group_ends as ge
    from kicad_parser import parse_kicad_pcb
    every = {}
    with tempfile.TemporaryDirectory() as tmp:
        p = written(tmp, bare=board(drop=GONE), field=board(ring=RING, drop=GONE))
        with contextlib.redirect_stdout(io.StringIO()):
            got = ge.field_walls(parse_kicad_pcb(p['bare']), p['bare'], p['field'], ['U1'], ['BUS1'], every=every)
        named = [g for g in got if g[0] == 'U1.25']
        assert named and 'U1.25' in every, (
            f'the field rings U1.25 (SIG) in and field_walls gives its lessons no turn: {got} {sorted(every)}')
        turn = [tuple(w) for w in every['U1.25']]
    ring = {(round(x, 4), round(y, 4)) for x, y in RING}
    assert turn and turn[0] == tuple(named[0][3]) == ((round(GONE[0], 4), round(GONE[1], 4)),), (
        f'the first lesson in turn is not the one named, the drop\'s: {turn[:2]} against {named[0][3]}')
    assert len(turn) == len(RING) and len(set(turn)) == len(turn) and all(len(t) == 1 and t[0] in ring for t in turn), (
        f'each via of the ring alone frees U1.25, and the lessons in turn are not those eight, each once: {turn}')


if __name__ == '__main__':
    test_ring_of_site_vias_walls_the_ball_in()
    print('ring ok')
    test_one_site_empty_is_a_way_out()
    print('one site empty ok')
    test_poured_ball_is_its_pours()
    print('poured ok')
    test_field_lesson_frees_the_ball()
    print('lesson ok')
    test_lesson_moves_a_drop_before_an_escape()
    print('drop first ok')
    test_every_lesson_in_turn()
    print('ok')
