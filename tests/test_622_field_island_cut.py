"""The lattice field's lesson for a supply island its vias cut in two (group_ends.field_walls, island_cuts).

A rail poured as an island on a split power layer reaches its loads beside an array through the island alone. Under
the array the field stands a via of another net on nearly every site; where one stands across a neck of the island's
outline, no fill of its minimum width is left there, the island pours in two, and a load tied to one piece is cut off
the balls on the other -- its net shipped open. The step's grade read it only once the field was braided and tied, and
only when its choice of the balls' piece fell on the other side; the field's own lessons never asked it.

On synthetic boards, no routing: a four-layer board, a 7 x 7 array at a 0.5 mm pitch (U1) and PWR poured on In1.Cu as
an island (over a GND pour of the layer) of two lobes joined by a 0.6 mm neck, two of PWR's balls dropped into each
lobe, a capacitor's PWR pad (C1) in the island beside the array; the field lays the middle ball's own via (SIG) on the
site in the neck.

1. that via cuts the island in two: field_walls names it, its lesson the via's site, left to no other net's via;
2. the same field without that via: the island is whole -- no lesson;
3. that via with one of PWR's balls alone in a lobe: that ball's drop stands on a scrap of its pour, no tap finds it another
   way out, and it is a lesson too;
4. the same of a pour that is its layer's BACKGROUND, a ball of it in a bay another pour's outline leaves: the via across
   the bay's mouth is the lesson;
5. (`loads`) of an island cut in two the loads parted from most of its balls are named: a capacitor with its own via in the lobe of one ball, not one in the lobe of two, nor one
   that has no via yet;
6. route_bus.parted: of the pieces that stand where one island of the net stood before, all but the largest are parted
   from it, whoever stands between; pieces that stood apart before are not.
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
CX, CY = 10.0, 10.0                                 # the array's middle ball
NECK = (CX + PITCH / 2, CY + PITCH / 2)            # the site in the island's neck: the middle ball's own via
PWR_BALLS = [(0, 0), (6, 0), (0, 6), (6, 6)]        # (row, column) of PWR's balls, two in each lobe
LOBE_L, LOBE_R = NECK[0] - 0.3, NECK[0] + 0.3       # the neck's two ends
ISLAND = [(7.5, 7.5), (LOBE_L, 7.5), (LOBE_L, NECK[1] - 0.3), (LOBE_R, NECK[1] - 0.3), (LOBE_R, 7.5), (12.5, 7.5),
          (12.5, 12.5), (LOBE_R, 12.5), (LOBE_R, NECK[1] + 0.3), (LOBE_L, NECK[1] + 0.3), (LOBE_L, 12.5), (7.5, 12.5)]


def ball_xy(i, j):
    return CX + (j - 3) * PITCH, CY + (i - 3) * PITCH


def board(neck_via, balls=PWR_BALLS, background='GND', tied=False):
    """the four-layer board (see the module's docstring), PWR's balls `balls`; with `neck_via`, SIG's via on the
    neck's site; with `tied`, the capacitor's pad on a via of its own; `background` 'PWR': PWR is poured on the whole layer, and GND's pour over it but for the island's outline"""
    nets = ['', 'PWR', 'GND', 'SIG', 'BUS1'] + [f'A{k}' for k in range(1, 9)]
    nid = {nm: i for i, nm in enumerate(nets)}
    pads, k_, around = [], 0, iter(range(1, 9))
    for i in range(7):
        for j in range(7):
            k_ += 1
            x, y = (j - 3) * PITCH, (i - 3) * PITCH
            if (i, j) in balls:
                nm = 'PWR'
            elif (i, j) == (3, 3):
                nm = 'SIG'
            elif abs(i - 3) <= 1 and abs(j - 3) <= 1:
                nm = f'A{next(around)}'
            else:
                nm = None
            netf = f' (net {nid[nm]} "{nm}")' if nm else ''
            pads.append(f'    (pad "{k_}" smd rect (at {x:g} {y:g}) (size 0.25 0.25) (layers "F.Cu" "F.Mask"){netf} '
                        f'(uuid "u1-p{k_}"))')
    via = '  (via (at {x:g} {y:g}) (size 0.4) (drill 0.2) (layers "F.Cu" "B.Cu") (net {n}) (uuid "{u}"))'
    seg = '  (segment (start {a:g} {b:g}) (end {x:g} {y:g}) (width 0.1) (layer "F.Cu") (net {n}) (uuid "{u}"))'
    items = [
        f'  (footprint "synth:ARRAY7" (layer "F.Cu") (uuid "u1") (at {CX} {CY})\n'
        f'    (property "Reference" "U1" (at 0 -3 0) (layer "F.SilkS") (uuid "u1-ref")\n'
        f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n' + '\n'.join(pads) + '\n  )',
        f'  (footprint "synth:C" (layer "F.Cu") (uuid "c1") (at 7.9 {CY})\n'
        f'    (property "Reference" "C1" (at 0 -1 0) (layer "F.SilkS") (uuid "c1-ref")\n'
        f'      (effects (font (size 0.5 0.5) (thickness 0.1))))\n'
        f'    (pad "1" smd rect (at 0 0) (size 0.4 0.4) (layers "F.Cu" "F.Mask") (net {nid["PWR"]} "PWR") '
        f'(uuid "c1-p1"))\n  )']
    for n, (i, j) in enumerate(balls):
        x, y = ball_xy(i, j)
        vx, vy = x + (PITCH / 2 if j < 3 else -PITCH / 2), y + (PITCH / 2 if i < 3 else -PITCH / 2)
        items.append(seg.format(a=x, b=y, x=vx, y=vy, n=nid['PWR'], u=f'pwr-stub-{n}'))
        items.append(via.format(x=vx, y=vy, n=nid['PWR'], u=f'pwr-via-{n}'))
    if tied:
        items.append(via.format(x=7.9, y=CY, n=nid['PWR'], u='c1-via'))
    if neck_via:
        items.append(seg.format(a=CX, b=CY, x=NECK[0], y=NECK[1], n=nid['SIG'], u='sig-stub'))
        items.append(via.format(x=NECK[0], y=NECK[1], n=nid['SIG'], u='sig-via'))
    zone = ('  (zone (net {n}) (net_name "{nm}") (layer "In1.Cu") (uuid "{u}") (hatch edge 0.5) (priority {pr})\n'
            '    (connect_pads (clearance 0.2)) (min_thickness 0.2)\n'
            '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
            '    (polygon (pts {pts})))')
    whole = '(xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19)'
    items.append(zone.format(n=nid[background], nm=background, u='background', pr=0, pts=whole))
    if background == 'GND':
        items.append(zone.format(n=nid['PWR'], nm='PWR', u='pwr-island', pr=1,
                                 pts=' '.join(f'(xy {x:g} {y:g})' for x, y in ISLAND)))
    else:
        # (over it GND, but for a bay: the right lobe, open by the neck alone to the left; its via keeps its fill)
        items.append(via.format(x=13.4, y=13.4, n=nid['GND'], u='gnd-via'))
        bay = [(NECK[0], 6), (14, 6), (14, 14), (NECK[0], 14), (NECK[0], NECK[1] + 0.5), (LOBE_R, NECK[1] + 0.5), (LOBE_R, 12.5), (12.5, 12.5), (12.5, 7.5),
               (LOBE_R, 7.5), (LOBE_R, NECK[1] - 0.5), (NECK[0], NECK[1] - 0.5)]
        items.append(zone.format(n=nid['GND'], nm='GND', u='gnd-over', pr=1, pts=' '.join(f'(xy {x:g} {y:g})' for x, y in bay)))
    head = ('(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n'
            '  (general (thickness 1.6) (legacy_teardrops no))\n  (paper "A4")\n'
            '  (layers (0 "F.Cu" signal) (1 "In1.Cu" signal) (2 "In2.Cu" signal) (31 "B.Cu" signal) '
            '(37 "F.SilkS" user) (39 "F.Mask" user) (38 "B.Mask" user) (44 "Edge.Cuts" user))\n'
            '  (setup (pad_to_mask_clearance 0))')
    body = [f'  (net {i} "{nm}")' for i, nm in enumerate(nets)] + items
    body.append('  (gr_rect (start 0 0) (end 30 20) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) '
                '(fill none) (uuid "edge"))')
    return head + '\n' + '\n'.join(body) + '\n)\n'


def lessons(field_text, balls=PWR_BALLS, background='GND'):
    """group_ends.field_walls of the field `field_text` against the board without SIG's via (PWR's balls `balls`):
    its lessons"""
    import group_ends as ge
    from kicad_parser import parse_kicad_pcb
    with tempfile.TemporaryDirectory() as tmp:
        paths = {}
        for name, text in (('bare', board(neck_via=False, balls=balls, background=background)), ('field', field_text)):
            p = os.path.join(tmp, name + '.kicad_pcb')
            with open(p, 'w', encoding='utf-8') as f:
                f.write(text)
            paths[name] = evidence(p, f'the {name} board')
        with contextlib.redirect_stdout(io.StringIO()):
            bare = parse_kicad_pcb(paths['bare'])
            return ge.field_walls(bare, paths['bare'], paths['field'], ['U1'], ['BUS1'])


def test_neck_via_cuts_the_island():
    got = lessons(board(neck_via=True))
    isl = [g for g in got if g[1] == 'PWR']
    assert isl, (f'SIG\'s via on the site in the PWR island\'s neck cuts the island in two, two of its balls on each '
                 f'piece, and field_walls names no lesson for it: {got}')
    key, net, kind, what = isl[0]
    assert kind == 'sites' and what == [(round(NECK[0], 4), round(NECK[1], 4))], (
        f'the island\'s lesson is not the neck via\'s site {NECK}: {isl[0]}')


def test_whole_island_no_lesson():
    got = lessons(board(neck_via=False))
    assert not [g for g in got if g[1] == 'PWR'], f'the PWR island is whole and field_walls names it: {got}'


def test_one_ball_cut_off_is_a_lesson():
    balls = PWR_BALLS[:3]
    got = [g for g in lessons(board(neck_via=True, balls=balls), balls=balls) if g[1] == 'PWR']
    assert got and got[0][2:] == ('sites', [(round(NECK[0], 4), round(NECK[1], 4))]), (
        f'one PWR ball alone in a lobe stands on a scrap of its pour, and the neck via is not its lesson: {got}')


def test_ball_in_a_bay_of_the_background():
    for neck, want in ((True, [('PWR@In1.Cu', 'PWR', 'sites', [(round(NECK[0], 4), round(NECK[1], 4))])]), (False, [])):
        got = [g for g in lessons(board(neck_via=neck, background='PWR'), background='PWR') if g[1] == 'PWR']
        assert got == want, f'a ball in a bay of its layer\'s background, neck via {neck}: {got}'


def test_loads_parted_from_the_balls():
    import group_ends as ge
    from kicad_parser import parse_kicad_pcb
    left, right = [(0, 0), (6, 0)], [(0, 6), (6, 6)]
    for balls, tied, want in ((right + left[:1], True, {'PWR@In1.Cu': ['C1.1']}), (left + right[:1], True, {}), (right + left[:1], False, {})):
        with tempfile.TemporaryDirectory() as tmp:
            got = []
            for neck in (False, True):
                p = os.path.join(tmp, f'{neck}.kicad_pcb')
                with open(p, 'w', encoding='utf-8') as f:
                    f.write(board(neck_via=neck, balls=balls, tied=tied))
                with contextlib.redirect_stdout(io.StringIO()):
                    got.append(parse_kicad_pcb(evidence(p, 'the board')))
            apart, loads = {}, {}
            ge.island_cuts(got[0], got[1], {'BUS1'}, apart, loads)
        assert apart == {'PWR@In1.Cu': 1} and loads == want, f'balls {balls}, the capacitor {"on its own via" if tied else "on none"}: {apart} {loads}'


def test_parted():
    from route_bus import parted
    sq = lambda x, y, a, L='In1.Cu': (L, [(x, y), (x + a, y), (x + a, y + a), (x, y + a)])       # noqa: E731
    big, scrap, far, other = sq(0, 0, 10), sq(11, 0, 1), sq(30, 0, 5), sq(11, 0, 2, 'In2.Cu')
    was = [('In1.Cu', [(-1, -1), (13, -1), (13, 11), (-1, 11)]), ('In1.Cu', [(29, -1), (36, -1), (36, 6), (29, 6)]), sq(10, -1, 4, 'In2.Cu')]
    assert parted([[scrap], [big], [far], [other]], [1, 100, 25, 4], was) == {0}
    assert parted([[scrap, other], [big]], [5, 100], was) == {0}, 'a piece on two layers, parted from a larger one on one of them'
    assert parted([[far], [big]], [25, 100], was) == set(), 'two islands before are two after'


if __name__ == '__main__':
    for t in (test_neck_via_cuts_the_island, test_whole_island_no_lesson, test_one_ball_cut_off_is_a_lesson, test_ball_in_a_bay_of_the_background, test_loads_parted_from_the_balls, test_parted):
        t()
        print('ok  ', t.__name__)
    print('all passed')
