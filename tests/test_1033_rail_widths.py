#!/usr/bin/env python3
"""The finishing step (route.py --rails-only, rail_widths.widen_rails): every track of a net asked for a power width, as
wide as it fits where it lies -- and nothing else changed.

  python3 tests/test_1033_rail_widths.py

A power net's width was asked for by the search and by no other step: a plan's tap, a bus step's tie, an escape laid
before it was drawn at the run's track, with room for the whole width beside it, and shipped so.

1. a thin track with room is drawn at the net's width, whole; a net not asked stays as it is;
2. ONE tight spot is a neck and no more: wide, narrow, wide, no piece shorter than the width asked for, and the widened
   copper clean under check_drc. CONTROL: the whole track at the width breaks the clearance there;
3. what a wide track keeps its distance from: another net's track, pad, via, class clearance, a via's hole (at the rule the
   board ships with, `via_hole`; inside a routing step its ring and the clearance are that rule), the board's edge.
   CONTROL: moved away, the same track is wide. AND A NEIGHBOUR AT EXACTLY THE CLEARANCE leaves the whole width: asked for a
   hair more, a track beside one on its own grid was drawn a rung narrower;
4. another net's pour is not parted: a rail on the pour's own layer beside the last channel to a via of that pour is
   drawn as wide as the channel allows. CONTROL: beside a wider one, the width. Nor is the channel left a thread that
   KiCad just pours: it keeps a spare over the pour's least width. CONTROL: with no spare asked, the width. Nor, where
   the pour goes round, is it left a web under the board's least connection width. CONTROL: on a board that asks for none;
   and what gets past that guard goes back at the end, asked of the fill model a board is graded on: the rail that parts
   the pour, and no other. CONTROL: without that question the net is open;
5. of two rails side by side the second takes the room the first has left. CONTROL: both at the width break it;
6. a wide island no longer than twice the search's taper is not drawn; a longer one is, and so is a short track that is
   wide from its pad to its via;
7. left as they are: locked and held copper, what the caller skips, a track in a rule region with a width of its own;
   a layer rule's maximum is the width there;
8. no wider than its pad's short side within the neck-down length of it. CONTROL: a wider pad;
9. route.py --rails-only, end to end: the width from the board's own records, the rail wide, a routed pair left, the
   project carried through as it was; an ordinary route step draws nothing wide and says how many mm have room;
10. on the GUI's side (no file written) the same width, for the live track by its uuid (what a dialog makes of it:
   tests/gui_parity/test_rails_only_gui.py; arcs, exposed copper and groups: tests/test_rail_width_items.py);
11. pour_cost.narrowest_strap: of two pieces of a pour, the loads on the smaller and the track it hangs by;
12. two free ends of the net a hair apart are not made to touch by width. CONTROL: farther apart, both are wide;
13. nor is a track made to graze copper of its own net beside it. CONTROLS: a hair clear of it, and well into it;
14. a pad whose solder-mask opening reaches farther than the clearance: no track is widened into it. CONTROLS: a pad with
    no margin, a pad of the net's own, a pad without an opening on that side;
15. the bit of a track that lies in its pad from end to end and leads nowhere goes where the wide track ends well inside the
    pad without it. One that leads the track on to the pad's middle stays, as the last look laid it, and so does one without
    which the track would end on the pad's rim: the board that ships has nothing loose any way, on both fronts. CONTROL: a
    way round of the net's own, which is no bit in a pad, stays;
16. a board finished again stays as it is: how even a line is drawn goes by what each track can be of use, and that reads
    otherwise once the tracks beside it are wide. So a net whose tracks changed is asked again, till none does.
"""
import contextlib
import copy
import io
import json
import math
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
from run_utils import check, evidence  # noqa: E402
from synth import RoutingBoard, make_net, make_pad, make_pcb, make_seg, make_via  # noqa: E402

try:
    import rail_widths as rw
except ImportError:
    print('FAIL: rail_widths: no last width pass')
    sys.exit(1)
import route as rt  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

PY = [sys.executable, '-X', 'utf8']
WANT, THIN, GAP = 0.3, 0.1, 0.1
fails = []


def ok(cond, msg):
    print(('ok   ' if cond else 'FAIL ') + msg)
    if not cond:
        fails.append(msg)


def parsed(b, td, name='b', dru=None):
    """The board in a file, and read; its project asks the clearance that the rails are drawn at: the pours are filled by that (without one they
    would keep KiCad's stock 0.2 mm, and a mouth that lets the pour through here be shut before any rail is drawn wide)"""
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': GAP, 'track_width': THIN, 'via_diameter': 0.5, 'via_drill': 0.3}]}}, f)
    if dru:
        with open(path[:-10] + '.kicad_dru', 'w', encoding='utf-8') as f:
            f.write(dru)
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def widened(b, td, asked=('RAIL',), skip=None, pcb=None, dru=None, stats=None, via_hole=None, **cfg):
    """(the board after the pass, {net name: [(x0, x1, width)]}, the pairs)"""
    p = pcb or parsed(b, td, dru=dru)
    ids = {n.name: i for i, n in p.nets.items()}
    config = GridRouteConfig(layers=list(p.board_info.copper_layers), track_width=THIN, clearance=GAP,
                             power_net_widths={ids[n]: WANT for n in asked}, **cfg)
    config.board_edge_clearance = cfg.get('board_edge_clearance', 0.2)
    if dru:
        from design_rules import DesignRules
        from area_clearance import derive
        config.rules = DesignRules.from_project(p, os.path.join(td, 'b.kicad_pcb'))
        config.area_clearance = derive(config.rules, p, config)
    view = copy.copy(p)
    pairs = rw.widen_rails(view, config, [ids[n] for n in asked], skip=skip, stats=stats, via_hole=via_hole)
    out = {}
    for s in view.segments:
        out.setdefault(p.nets[s.net_id].name, []).append(
            (round(min(s.start_x, s.end_x), 3), round(max(s.start_x, s.end_x), 3), round(s.width, 4)))
    return view, {k: sorted(v) for k, v in out.items()}, pairs


def rail(w=THIN, y=10.0, **k):
    b = RoutingBoard()
    b.seg(5, y, 15, y, 'RAIL', w=w, **k)
    return b


td_ = tempfile.TemporaryDirectory()
td = td_.name

# ---- 1
b = rail()
b.seg(5, 20, 15, 20, 'OTHER', w=THIN)
_v, got, pairs = widened(b, td)
ok(got == {'RAIL': [(5.0, 15.0, WANT)], 'OTHER': [(5.0, 15.0, THIN)]} and len(pairs) == 1,
   f'1. the rail at its width in one piece, the net not asked as it was -- {got}')

# ---- 2
b = rail()
b.seg(10, 10.27, 10, 12, 'OTHER', w=THIN)           # its round end 0.17 mm off the rail's centre line
_v, got, pairs = widened(b, td)
r = got['RAIL']
ok(len(r) == 3 and [w for *_x, w in r][::2] == [WANT, WANT] and THIN <= r[1][2] < WANT
   and r[1][0] < 10 < r[1][1] and r[1][1] - r[1][0] < 1.0, f'2. one neck, where the other net\'s track ends -- {r}')
ok(all(b_ - a >= WANT - 1e-6 for a, b_, _w in r), '2. ...and no piece shorter than the width asked for')


DRC = [os.path.join(ROOT, 'py_router', 'check_drc.py'), '--clearance', str(GAP), '--clearance-margin-mm', '0.0005']


def redrawn(b, tracks, name):
    """the board `b` with the rail drawn as `tracks`"""
    c = copy.copy(b)
    c.items = [i for i in b.items if not ('(segment' in i and f'(net {b.net("RAIL")})' in i)]
    for x0, x1, w in tracks:
        c.seg(x0, 10, x1, 10, 'RAIL', w=w)
    path = os.path.join(td, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(c.text())
    return evidence(path)


d = check(PY + DRC[:1] + [redrawn(b, r, 'neck')] + DRC[1:], accept=True)
ok('NO DRC VIOLATIONS FOUND' in d.stdout, '2. ...clean under check_drc')
check(PY + DRC[:1] + [redrawn(b, [(5.0, 15.0, WANT)], 'whole')] + DRC[1:], refuse='SEGMENT-SEGMENT violations (1)', code=1)
ok(True, '2. CONTROL: the whole track at its width is not')

# ---- 3
for what, lay, cfg in (
        ('a pad', lambda b, d: b.pad('R1', 10, 10 + 0.15 + d, 'OTHER', sx=0.3, sy=0.3), {}),
        ('a via', lambda b, d: b.via(10, 10 + 0.25 + d, 'OTHER', size=0.5, drill=0.3), {}),
        ('a class clearance', lambda b, d: b.seg(10, 10.05 + d + 0.12, 10, 12, 'OTHER', w=THIN), {'cls': 0.22}),
        ("a via's hole", lambda b, d: b.via(10, 10.15 + d + 0.07, 'OTHER', size=0.32, drill=0.3), {'hole_clearance': 0.2, 'via_hole': 0.2}),
        ('the board edge', None, {})):
    res = []
    for d in (0.2, 0.6):                            # the room of a track 0.2 wide; far off
        if lay is None:
            b = rail(y=0.2 + (0.1 if d < 0.5 else 0.5))
        else:
            b = rail()
            lay(b, d)
        p = parsed(b, td)
        kw = dict(cfg)
        if 'cls' in kw:
            kw = {'net_clearances': {next(i for i, n in p.nets.items() if n.name == 'OTHER'): kw['cls']}}
        res.append(widened(b, td, pcb=p, **kw)[1]['RAIL'])
    tight = min(w for *_x, w in res[0])
    ok(tight < WANT and res[1] == [(5.0, 15.0, WANT)], f'3. {what}: {tight:g} beside it; wide once it is away')

b = rail()
b.via(10, 10.15 + 0.2 + 0.07, 'OTHER', size=0.32, drill=0.3)
got = widened(b, td, hole_clearance=0.2)[1]['RAIL']
ok(got == [(5.0, 15.0, WANT)], f"3. ...a via's hole in a routing step, which ships its ring's rule: {got}")
b = rail()
b.seg(5, 10 + WANT / 2 + GAP + THIN / 2, 15, 10 + WANT / 2 + GAP + THIN / 2, 'OTHER', w=THIN)
got = widened(b, td)[1]['RAIL']
ok(got == [(5.0, 15.0, WANT)], f'3. ...a neighbour at exactly the clearance: {got}')

# ---- 4
def beside_a_pour(mouth, back=8):
    """GND's pour on In1.Cu, its via at x 10 in a bay whose mouth lies between the end of a foreign track, at y `mouth`,
    and the rail. The pour's least width is 0.2, its clearance 0.1. The bay's back wall begins at x `back`: from 10.5 on
    it is open there too"""
    b = RoutingBoard(layers=('F.Cu', 'In1.Cu', 'B.Cu'))
    b.seg(5, 10, 15, 10, 'RAIL', w=THIN, layer='In1.Cu')
    b.pad('U1', 10, 11.5, 'GND')
    b.pad('U2', 25, 11.5, 'GND')
    for x in (10, 25):
        b.via(x, 11.5, 'GND')
        b.seg(x, 11.5, x, 11.6, 'GND')
    b.seg(back, 13, 13, 13, 'WALL', w=THIN, layer='In1.Cu')
    b.seg(13, 13, 13, mouth, 'WALL', w=THIN, layer='In1.Cu')
    b.items.append('  (zone (net %d) (net_name "GND") (layer "In1.Cu") (uuid "synth-gnd") (hatch edge 0.5)\n'
                   '    (connect_pads (clearance 0.1)) (min_thickness 0.2)\n'
                   '    (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3))\n'
                   '    (polygon (pts (xy 9.4 9.9) (xy 30 9.9) (xy 30 20) (xy 9.4 20))))' % b.net('GND'))
    return b


stats = {}
r = widened(beside_a_pour(10.55), td, stats=stats)[1]['RAIL']
wide = widened(beside_a_pour(11.9), td)[1]['RAIL']
at = lambda r, x: next(w for a, b_, w in r if a <= x <= b_)     # noqa: E731
ok(THIN <= at(r, 13) < WANT and stats.get('pour_held') and at(wide, 13) == WANT and at(r, 6) == WANT,
   f'4. beside the last channel to a ground via {at(r, 13):g}, beside a wider one {at(wide, 13):g} -- {stats}')

import plane_fill_model  # noqa: E402
r = widened(beside_a_pour(10.62), td)[1]['RAIL']            # (0.22 mm of pour in the mouth beside a rail 0.3 wide)
keep_, plane_fill_model._PINCH_BAND = plane_fill_model._PINCH_BAND, 0.0      # (the spare is the fill model's own)
bare = widened(beside_a_pour(10.62), td)[1]['RAIL']
plane_fill_model._PINCH_BAND = keep_
ok(at(r, 13) < WANT and at(r, 6) == WANT and at(bare, 13) == WANT,
   f'4. beside a mouth it would leave 0.02 mm over the least width {at(r, 13):g}; with no spare asked {at(bare, 13):g}')

web = []
for least in (0.55, 0.0):                                   # (the mouth: 0.6 mm beside the thin rail, 0.5 beside a wide one)
    p = parsed(beside_a_pour(10.9, back=10.5), td)
    p.live_rules_provider = lambda w=least: {'min_connection': w}
    web.append(at(widened(None, td, pcb=p)[1]['RAIL'], 13))
ok(web[0] < WANT and web[1] == WANT,
   f'4. a web of a pour that goes round: {web[0]:g} where the board asks for 0.55 mm of it, {web[1]:g} where it asks for none')

import pour_guard  # noqa: E402
from plane_fill_model import CopperView  # noqa: E402
b = beside_a_pour(10.55)                                    # (0.25 mm of pour in the mouth, 0.15 beside a wide rail)
b.seg(5, 5, 15, 5, 'RAIL2', w=THIN, layer='In1.Cu')
b.seg(16, 6, 26, 6, 'RAIL2', w=THIN, layer='In1.Cu')
seen, stats = [], {}
squeezed_, pour_guard.PourSplitCheck.squeezed = pour_guard.PourSplitCheck.squeezed, lambda *_a, **_k: None
back_ = rw._back_for_the_pours
for ask in (back_, lambda _board, _before, pairs: pairs):
    rw._back_for_the_pours = ask
    v, got, pairs = widened(b, td, asked=('RAIL', 'RAIL2'), stats=stats)
    gnd = next(i for i, n in v.nets.items() if n.name == 'GND')
    seen.append((at(got['RAIL'], 13), {w for *_x, w in got['RAIL2']}, len(pairs),
                 pour_guard._open_pads(CopperView(v, v.segments, v.vias), gnd), stats['pour_held']))
rw._back_for_the_pours, pour_guard.PourSplitCheck.squeezed = back_, squeezed_
ok(seen == [(THIN, {WANT}, 2, 0, 1), (WANT, {WANT}, 3, 1, 0)],
   f'4. past the guard: (the rail, the other, tracks drawn, ground pads off, held) {seen[0]}; not asked at the end {seen[1]}')

# ---- 5
b = rail()
b.seg(5, 10.35, 15, 10.35, 'RAIL2', w=THIN)
_v, got, _p = widened(b, td, asked=('RAIL', 'RAIL2'))
w1, w2 = got['RAIL'][0][2], got['RAIL2'][0][2]
ok(0.35 - (w1 + w2) / 2 >= GAP - 1e-6 and w1 + w2 > 2 * THIN + 0.05 and 0.35 - WANT < GAP,
   f'5. two rails 0.35 apart: {w1:g} and {w2:g}, {0.35 - (w1 + w2) / 2:.3g} between them '
   f'(at the width both: {0.35 - WANT:.3g})')

b = RoutingBoard()
b.seg(15, 10.35, 5, 10.35, 'RAIL2', w=THIN)     # (the same board with its nets numbered the other way round)
b.seg(15, 10, 5, 10, 'RAIL', w=THIN)
_v, again, _p = widened(b, td, asked=('RAIL', 'RAIL2'))
ok(again == got, f'5. ...and the same whatever numbers the nets have -- {again}')


# ---- 6
def spots(apart):
    b = rail()
    for x in (10 - apart / 2, 10 + apart / 2):
        b.seg(x, 10.16, x, 12, 'OTHER', w=THIN)
    return widened(b, td)[1]['RAIL']


near, far = spots(1.5), spots(3.0)
mid = lambda r: max(w for a, b_, w in r if a <= 10 <= b_)       # noqa: E731
ok(mid(near) < WANT and mid(far) == WANT,
   f'6. between two necks: {mid(near):g} on an island of less than 1 mm, {mid(far):g} on a longer one')
b = RoutingBoard()
b.pad('C1', 5, 10, 'RAIL')
b.seg(5, 10, 5.7, 10, 'RAIL', w=THIN)
b.via(5.7, 10, 'RAIL')
ok(widened(b, td)[1]['RAIL'] == [(5.0, 5.7, WANT)], '6. a short track from its pad to its via is no island')

# ---- 7
b = rail(locked=True)
ok(widened(b, td)[1]['RAIL'] == [(5.0, 15.0, THIN)], '7. locked copper stays')
p = parsed(rail(), td)
p.segments[0].held_by = 'sense:R1.1'
ok(widened(None, td, pcb=p)[1]['RAIL'] == [(5.0, 15.0, THIN)], '7. held copper stays')
ok(widened(rail(), td, skip=lambda s: True)[1]['RAIL'] == [(5.0, 15.0, THIN)], '7. what the caller skips stays')
RULE = '(version 1)\n(rule "r" (layer "F.Cu") (constraint track_width (min 0.1mm) (max 0.2mm)))\n'
ok(widened(rail(), td, dru=RULE)[1]['RAIL'] == [(5.0, 15.0, 0.2)], '7. a layer rule\'s maximum is the width there')
os.remove(os.path.join(td, 'b.kicad_dru'))
b = rail()
b.items.append('  (zone (net 0) (net_name "") (layer "F.Cu") (uuid "synth-room") (name "ROOM") (hatch edge 0.5)\n'
               '    (connect_pads (clearance 0)) (min_thickness 0.25)\n'
               '    (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints allowed))\n'
               '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
               '    (polygon (pts (xy 8 5) (xy 12 5) (xy 12 15) (xy 8 15))))')
ROOM = """(version 1)\n(rule "room" (constraint track_width (min 0.1mm) (opt 0.1mm))
  (condition "A.insideArea('ROOM')"))\n"""
r = widened(b, td, dru=ROOM)[1]['RAIL']
os.remove(os.path.join(td, 'b.kicad_dru'))
ok(len(r) == 3 and r[1][2] == THIN and 8 - 2 * WANT <= r[1][0] <= 8 and 12 <= r[1][1] <= 12 + 2 * WANT
   and r[0][2] == r[2][2] == WANT, f'7. in a region with a width rule the track stays, outside it is wide -- {r}')


# ---- 8
def at_pad(side):
    b = rail()
    b.pad('U1', 5, 10, 'RAIL', sx=1.0, sy=side)
    return widened(b, td)[1]['RAIL']


r, wide = at_pad(0.2), at_pad(0.5)
ok(r[0][2] == 0.2 and r[-1][2] == WANT and 2.5 - WANT <= r[0][1] - 5 <= 2.5 + WANT and wide == [(5.0, 15.0, WANT)],
   f'8. 0.2 on the way into a pad 0.2 across, the width beyond; into one of 0.5 the width -- {r}')

# ---- 9
b = RoutingBoard()
for net, y in (('RAIL', 10), ('PAIR_P', 20)):
    b.pad(f'J{y}', 5, y, net)
    b.pad(f'U{y}', 15, y, net)
    b.seg(5, y, 15, y, net, w=THIN)
b.pad('J30', 5, 25, 'NEW')
b.pad('U30', 15, 25, 'NEW')
src = os.path.join(td, 'in.kicad_pcb')
with open(src, 'w', encoding='utf-8') as f:
    f.write(b.text())
PRO = {'board': {'design_settings': {'rules': {'min_clearance': 0.1}}}, 'kicad_routing_tools': {
    'protected_nets': {'PAIR_P': 'diff-pair', 'RAIL': 'bus'}, 'power_widths': {'RAIL': WANT, 'PAIR_P': WANT}}}
with open(src[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
    json.dump(PRO, f)
ROUTE = os.path.join(ROOT, 'py_router', 'route.py')


def run(name, *args):
    out, js = (os.path.join(td, name + e) for e in ('.kicad_pcb', '.json'))
    r = check(PY + [ROUTE, src, out, '--json-out', js, *args], accept=True)
    with contextlib.redirect_stdout(io.StringIO()):
        q = parse_kicad_pcb(evidence(out))
    with open(evidence(js), encoding='utf-8') as f:
        rec = json.load(f).get('rail_widths')
    return {q.nets[s.net_id].name: s.width for s in q.segments}, rec, r.stdout, out


w, rec, _o, out = run('finished', '--rails-only')
ok(w == {'RAIL': WANT, 'PAIR_P': THIN} and rec['nets'] == ['RAIL'] and rec['under_mm_before'] == 10.0
   and rec['under_mm'] == 0.0, f'9. --rails-only, the width from the records: {w}, {rec}')
with open(out[:-10] + '.kicad_pro', encoding='utf-8') as f:
    got = json.load(f)
ok(got['board'] == PRO['board'] and got['kicad_routing_tools']['protected_nets']['RAIL'] == 'bus',
   '9. ...its project as it was')
ASK = ('--nets', 'RAIL', 'NEW', '--track-width', str(THIN), '--clearance', str(GAP), '--power-nets', 'RAIL',
       '--power-nets-widths', str(WANT))
w, rec, said, _out = run('ordinary', *ASK)
ok(w == {'RAIL': THIN, 'PAIR_P': THIN, 'NEW': THIN} and rec == {'under_mm': 10.0, 'room_mm': 10.0}
   and '10.0 mm of what is under width has room' in said and '--rails-only' in said,
   f'9. an ordinary step draws nothing wide and says so: {w}, {rec}')

# ---- 10
with contextlib.redirect_stdout(io.StringIO()):
    p = parse_kicad_pcb(src)
ids = {n.name: i for i, n in p.nets.items()}
with contextlib.redirect_stdout(io.StringIO()):
    _a, _b, _t, rd = rt.batch_route(src, '', ['RAIL', 'PAIR_P', 'NEW'], pcb_data=p, return_results=True, clearance=GAP,
                                    track_width=THIN, rails_only=True)
new = [s for r in rd['results'] for s in r['new_segments']]
own = [s for s in p.segments if s.net_id == ids['RAIL']]
ok(rd['track_widths'] == {own[0].uuid: WANT} and [s.width for s in own] == [WANT] and not new
   and not rd['segments_to_remove'] and rd['rail_widths']['nets'] == ['RAIL'],
   f"10. with no file written: the track's new width, by its uuid, and nothing out or in -- {rd['track_widths']}")

# ---- 11
from kicad_parser import BoardInfo  # noqa: E402
import pour_cost  # noqa: E402
box = lambda x0, y0, x1, y1: [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]       # noqa: E731


def poured(strap, loads):
    vias = [make_via(10, 10), make_via(26, 10), make_via(27, 11)]
    pads = [make_pad(1, 26 + i, 14, ref=f'C{i}', net_name='RAIL') for i in range(loads)]
    segs = [make_seg(27, 11, q.global_x, q.global_y, width=0.1) for q in pads]
    segs += [make_seg(26, 10, 18, 10, layer='B.Cu', width=strap), make_seg(18, 10, 10, 10, layer='B.Cu', width=0.3)]
    return make_pcb(nets={1: make_net(1, 'RAIL', pads=pads)}, segments=segs, vias=vias, pads_by_net={1: pads},
                    board_info=BoardInfo(layers={0: 'F.Cu', 1: 'In1.Cu', 31: 'B.Cu'},
                                         copper_layers=['F.Cu', 'In1.Cu', 'B.Cu'], board_bounds=(0, 0, 40, 20)))


FILL = {('RAIL', 'In1.Cu'): [box(0, 0, 20, 20), box(24, 8, 28, 12)]}
row = pour_cost.narrowest_strap(poured(0.12, 3), FILL, ['RAIL'])
ok(row == dict(net='RAIL', width_mm=0.12, loads=3, area_mm2=16.0, pieces=1, unjoined=0),
   f'11. three loads on the smaller piece, held by the narrowest of the tracks between -- {row}')
ok(pour_cost.narrowest_strap(poured(0.12, 2), FILL, ['RAIL']) is None, '11. two loads: a tap\'s piece, not named')
ok(pour_cost.narrowest_strap(poured(0.12, 3), {('RAIL', 'In1.Cu'): [box(0, 0, 40, 20)]}, ['RAIL']) is None,
   '11. a whole pour: none')


# ---- 12
def free_ends(gap):
    """the rail in two halves joined on B.Cu, their free ends `gap` apart on F.Cu"""
    b = RoutingBoard()
    x0, x1 = 10 - gap / 2, 10 + gap / 2
    b.seg(5, 10, x0, 10, 'RAIL', w=THIN)
    b.seg(x1, 10, 15, 10, 'RAIL', w=THIN)
    for x in (5, 15):
        b.via(x, 10, 'RAIL')
    b.seg(5, 10, 15, 10, 'RAIL', w=WANT, layer='B.Cu')
    return [w for _a, _b, w in widened(b, td)[1]['RAIL']]


near, far = free_ends(0.28), free_ends(0.6)
ok(min(near) == THIN and far == [WANT] * 3, f'12. free ends 0.28 mm apart: {near}; 0.6 mm: {far}')

# ---- 13
got = []
for y in (10.397, 10.41, 10.37):                            # (its edge 3 um into a rail 0.3 wide, 10 um clear, 30 um into it)
    b = rail()
    b.via(10, y, 'RAIL')
    got.append(widened(b, td)[1]['RAIL'])
ok(got[0] == [(5.0, 15.0, THIN)] and got[1] == got[2] == [(5.0, 15.0, WANT)],
   f'13. beside a via of its own net it would graze {got[0]}, one it clears {got[1]}, one it joins {got[2]}')

# ---- 14
got = []
for net, margin, side in (('OTHER', 0.15, True), ('OTHER', 0.0, True), ('RAIL', 0.15, True), ('OTHER', 0.15, False)):
    b = rail()
    b.pad('R1', 10, 10.53, net, sx=0.5, sy=0.5)             # (its edge 0.28 mm off the rail's centre line)
    p = parsed(b, td)
    pad = p.footprints['R1'].pads[0]
    pad.mask_margin = margin
    if not side:
        pad.layers = ['F.Cu', 'B.Mask']
    got.append(min(w for *_x, w in widened(None, td, pcb=p)[1]['RAIL']))
ok(2 * 0.10 <= got[0] <= 2 * 0.13 and got[1:] == [WANT] * 3,
   f'14. beside a mask opening 0.13 mm off the centre line {got[0]:g}; without one {got[1:]}')

# ---- 15
def to_the_middle(name, at, way_round=False, to=0.0):
    """a rail that enters its pads, 1 mm across, `at` mm off their middle both ways, a bit of it going on to `to` mm off the
    middle of each: its tracks as the command line and as the dialog ship them, and the board of the first"""
    b = RoutingBoard()
    for ref, x in (('J1', 5), ('U1', 15)):
        b.pad(ref, x, 10, 'RAIL', sx=1.0, sy=1.0)
    for x0, y0, x1, y1 in ((5 + to, 10 - to, 5 + at, 10 - at), (5 + at, 10 - at, 15 - at, 10 - at), (15 - at, 10 - at, 15 - to, 10 - to)):
        b.seg(x0, y0, x1, y1, 'RAIL', w=THIN)
    if way_round:
        for a, c in zip([(5, 10), (5, 13), (15, 13)], [(5, 13), (15, 13), (15, 10)]):
            b.seg(*a, *c, 'RAIL', w=THIN)
    path, out = (os.path.join(td, name + e) for e in ('.kicad_pcb', '_out.kicad_pcb'))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(path[:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_connection': 0.1}}},
                   'kicad_routing_tools': {'power_widths': {'RAIL': WANT}}}, f)
    check(PY + [ROUTE, path, out, '--rails-only', '--clearance', str(GAP), '--track-width', str(THIN)], accept=True)
    with contextlib.redirect_stdout(io.StringIO()):
        q, live = parse_kicad_pcb(evidence(out)), parse_kicad_pcb(path)
        _a, _b, _t, rd = rt.batch_route(path, '', ['RAIL'], pcb_data=live, return_results=True, clearance=GAP, track_width=THIN,
                                        rails_only=True)

    def rail_of(segs, net):
        return sorted((*sorted(((round(s.start_x, 3), round(s.start_y, 3)), (round(s.end_x, 3), round(s.end_y, 3)))), s.width)
                      for s in segs if s.net_id == net)
    net = next(i for i, n in q.nets.items() if n.name == 'RAIL')
    # (what a dialog makes of the results: the listed tracks off the board as it was, the new ones on it, the widths by uuid)
    with contextlib.redirect_stdout(io.StringIO()):
        was = parse_kicad_pcb(path).segments
    off = {s.uuid for s in rd['segments_to_remove']}
    left = [s for s in was if s.uuid not in off]
    for s in left:
        s.width = rd.get('track_widths', {}).get(s.uuid, s.width)
    gui = left + [s for r in rd['results'] for s in r['new_segments']]
    return rail_of(q.segments, net), rail_of(gui, net), out


WEIRD = os.path.join(ROOT, 'py_router', 'check_weird.py')
cli, gui, out = to_the_middle('ends_in', 0.4, to=0.2)
ok(cli == gui == [((5.4, 9.6), (14.6, 9.6), WANT)], f'15. it ends 0.1 mm inside its pads: the bits that lead nowhere go: {cli} {gui}')
check(PY + [WEIRD, out], accept=True)
cli, gui, out = to_the_middle('ends_middle', 0.4)
ok(cli == gui == [((5.0, 10.0), (5.4, 9.6), WANT), ((5.4, 9.6), (14.6, 9.6), WANT), ((14.6, 9.6), (15.0, 10.0), WANT)],
   f'15. ...those that lead to the middle stay: {cli} {gui}')
check(PY + [WEIRD, out], accept=True)
cli, gui, out = to_the_middle('ends_rim', 0.5)
ok(cli == gui == [((5.0, 10.0), (5.5, 9.5), WANT), ((5.5, 9.5), (14.5, 9.5), WANT), ((14.5, 9.5), (15.0, 10.0), WANT)],
   f'15. ...it would end at their corners: they stay: {cli} {gui}')
check(PY + [WEIRD, out], accept=True)
cli, gui, _out = to_the_middle('ends_round', 0.4, way_round=True)
ok(cli == gui and ((5.0, 13.0), (15.0, 13.0), WANT) in cli and ((5.4, 9.6), (14.6, 9.6), WANT) in cli,
   f'15. ...and a way round of its own stays: {cli} {gui}')

# ---- 16
b = RoutingBoard()
for ref, x, y, sx, sy in (('J1', 4, 10, 2.0, 2.0), ('U1', 16, 10, 2.0, 2.0), ('C1', 8.6, 4.6, 1.2, 1.4)):
    b.pad(ref, x, y, '+3V3', sx=sx, sy=sy)
for x0, y0, x1, y1, w in ((4, 10, 5.7, 10, 0.3), (5.7, 10, 7.7, 12, 0.127), (7.7, 12, 9.7, 10, 0.127), (9.7, 10, 16, 10, 0.2), (7.7, 12, 7.8, 11.9, 0.3), (7.8, 11.9, 8.6, 11.1, 0.3),
                          (8.6, 11.1, 8.6, 4.6, 0.3)):
    b.seg(x0, y0, x1, y1, '+3V3', w=w)
b.seg(7.9, 12.3, 10.4, 12.3, 'OTHER', w=0.2)
at = [os.path.join(td, f'rest{k}.kicad_pcb') for k in range(3)]
with open(at[0], 'w', encoding='utf-8') as f:
    f.write(b.text())
with open(at[0][:-10] + '.kicad_pro', 'w', encoding='utf-8') as f:
    json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.127, 'min_connection': 0.1}}},
               'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.127}]}, 'kicad_routing_tools': {'power_widths': {'+3V3': 0.3}}}, f)
for src, out in zip(at, at[1:]):
    check(PY + [ROUTE, src, out, '--rails-only'], accept=True)
with open(evidence(at[1]), encoding='utf-8') as f, open(evidence(at[2]), encoding='utf-8') as g:
    once, twice = f.read(), g.read()
with contextlib.redirect_stdout(io.StringIO()):
    wide = [(s.start_x, s.start_y, s.end_x, s.end_y, round(s.width, 3)) for s in parse_kicad_pcb(at[1]).segments]
ok((8.6, 11.1, 8.6, 4.6, 1.2) in wide, f"16. the branch to the capacitor is as wide as its pad when the first look ends: {wide}")
ok(once == twice, '16. ...and the second look leaves the board as it is, to the letter')

td_.cleanup()
print(f'FAILED: {len(fails)}' if fails else 'PASSED')
sys.exit(1 if fails else 0)
