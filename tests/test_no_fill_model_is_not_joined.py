#!/usr/bin/env python3
"""A pour whose fill nobody could model is not taken for one that joins all it covers (#2290).

The connectivity check reads a pour off a model of its fill. Where the model could not be made -- once every pour of
more than 30 million cells, today only where the making of it fails -- the check fell back to the pour's outline:
every pad inside counted as joined, and nothing said so. The autorouter graded a board "0 open" on that and skipped the
passes that would have joined a pad cut off. The models here fail for want of memory, by a patch.

  1. check_net_connectivity: the pads that hang on that pour alone are open and named (`unjudged_pads`, `unread_pours`);
     a pad a track joins stays joined, and one off the pour is open and not among them; said once a pour
  2. the check of a board: NOT JUDGED, with the pads and the reason, where KiCad is not asked; KiCad's own answer in
     place of ours where it is, whole or open
  3. the autorouter's grade asks KiCad about such a net though its grades ask KiCad nothing else; with no KiCad the net
     counts as open and the grade names it (`unjudged`)
  4. the readers that lay or take away copper: no track is taken for one the pour makes needless, no supply via planned
     into a pour whose fill is not known; a step that asks for the net's models gets none, and the reason

    python3 tests/test_no_fill_model_is_not_joined.py
"""
import contextlib
import io
import os
import re
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [os.path.join(ROOT, 'py_router'), TESTS_DIR]

import autoroute                                                # noqa: E402
import check_connected                                          # noqa: E402
import kicad_exact_fill                                         # noqa: E402
import kicad_oracle                                             # noqa: E402
import pcb_modification                                         # noqa: E402
import plane_fill_model as pfm                                  # noqa: E402
from check_connected import check_net_connectivity              # noqa: E402
from kicad_parser import parse_kicad_pcb                        # noqa: E402
from plan_together import tap_nets                              # noqa: E402
from synth import RoutingBoard                                  # noqa: E402

FAILS = []
WHY = 'MemoryError: no room for it'


def check(name, cond, detail=''):
    print(('  PASS ' if cond else '  FAIL ') + name + ('' if cond else f'  {detail}'))
    if not cond:
        FAILS.append(name)


def no_room(self, *a, **k):
    raise MemoryError('no room for it')


@contextlib.contextmanager
def without_models():
    was = pfm.ZoneFillModel.__init__
    pfm.ZoneFillModel.__init__ = no_room
    pfm._MODELS_BY_ZONE_ID.clear()
    pfm._LEFT_BEHIND.clear()
    try:
        yield
    finally:
        pfm.ZoneFillModel.__init__ = was
        pfm._MODELS_BY_ZONE_ID.clear()


def board(path):
    """A ground pour on F.Cu with three pads on it, two of them joined by a track too, and a fourth off it."""
    b = RoutingBoard(w=60, h=40)
    b.pad('J1', 8, 8, 'GND', tht=True, sx=1.6, sy=1.6)
    b.pad('J2', 40, 8, 'GND', tht=True, sx=1.6, sy=1.6)
    b.pad('C1', 30, 25, 'GND')
    b.pad('C2', 57, 35, 'GND')
    b.pad('R1', 20, 30, 'SIG')
    b.pad('R2', 30, 35, 'SIG')
    b.seg(20, 30, 30, 35, 'SIG', w=0.2)
    b.seg(8, 8, 40, 8, 'GND', w=0.2, uid='synth-tie')
    b.items.append('  (zone (net %d) (net_name "GND") (layer "F.Cu") (uuid "synth-pour") (hatch edge 0.5) (connect_pads yes (clearance 0.2)) '
                   '(min_thickness 0.1) (fill yes (thermal_gap 0.2) (thermal_bridge_width 0.2)) (polygon (pts (xy 1 1) (xy 50 1) (xy 50 39) (xy 1 39))))' % b.net('GND'))
    with open(path, 'w', encoding='utf-8') as f:
        f.write(b.text())
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        f.write('{"board": {"design_settings": {"rules": {"min_clearance": 0.1}}}}')
    return parse_kicad_pcb(path)


def graded(pcb):
    gnd = next(i for i, n in pcb.nets.items() if n.name == 'GND')
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        r = check_net_connectivity(gnd, [s for s in pcb.segments if s.net_id == gnd], [], pcb.pads_by_net[gnd], pcb.zones, pcb_data=pcb)
        check_net_connectivity(gnd, [], [], pcb.pads_by_net[gnd], pcb.zones, pcb_data=pcb)
    refs = lambda k: sorted(p[3] for p in r.get(k) or ())       # noqa: E731
    return r['connected'], refs('disconnected_pads'), refs('unjudged_pads'), r.get('unread_pours'), said.getvalue().count('WARNING')


def part_1(path):
    with_model = graded(parse_kicad_pcb(path))
    check('1. with a model: C2, off the pour, is open and nothing is left unjudged', with_model[:3] == (False, ['C2'], []), with_model)
    with without_models():
        got = graded(parse_kicad_pcb(path))
    check('1. without one: C1, which hangs on the pour alone, is open and named, C2 open, J1 and J2 joined by their track; said once',
          got == (False, ['C1', 'C2'], ['C1'], [('F.Cu', WHY)], 1), got)


def checked(path, asked, links=None):
    was = kicad_oracle.find_kicad_cli, kicad_oracle.kicad_unconnected, kicad_exact_fill.refill_islands
    env = os.environ.pop('KICAD_NO_GRADE_RECONCILE', None)
    kicad_oracle.find_kicad_cli = lambda *a, **k: 'kicad-cli'
    kicad_oracle.kicad_unconnected = lambda *a, **k: links
    kicad_exact_fill.refill_islands = lambda *a, **k: None
    if not asked:
        os.environ['KICAD_NO_GRADE_RECONCILE'] = '1'
    said = io.StringIO()
    try:
        with contextlib.redirect_stdout(said), without_models():
            issues = check_connected.run_connectivity_check(path)
    finally:
        kicad_oracle.find_kicad_cli, kicad_oracle.kicad_unconnected, kicad_exact_fill.refill_islands = was
        os.environ.pop('KICAD_NO_GRADE_RECONCILE', None)
        if env is not None:
            os.environ['KICAD_NO_GRADE_RECONCILE'] = env
    return [(i['net_name'], i['num_components']) for i in issues], said.getvalue()


OPEN = [('GND', (57.0, 35.0, 'F.Cu', 'pad'), (50.0, 35.0, 'F.Cu', 'zone'))]


def part_2(path):
    issues, said = checked(path, False)
    line = next((l for l in said.split('\n') if 'NOT JUDGED' in l), '')
    check('2. KiCad not asked: GND is listed, and C1 said to be not judged, with the reason',
          issues == [('GND', 3)] and WHY in line and 'C1 (30.00, 25.00)' in line and 'C2' not in line, (issues, line))
    issues, said = checked(path, True, OPEN)
    check("2. KiCad asked, one link open: its row, not ours", issues == [('GND', 2)] and 'NOT JUDGED' not in said and '1 link(s) open' in said, (issues, said))
    issues, said = checked(path, True, [])
    check('2. KiCad asked, nothing open: the net is joined, on its word', issues == [] and "KiCad's refill finds it joined" in said, (issues, said))


#: Before the autorouter's own probe, in the same child: no model can be made, and this is what KiCad says
PATCH = ("import sys\nsys.path.insert(0, sys.argv[1])\nimport kicad_exact_fill, kicad_oracle, plane_fill_model\n"
         "def no(*a, **k): raise MemoryError('no room for it')\n"
         "plane_fill_model.ZoneFillModel.__init__ = no\n"
         "kicad_oracle.find_kicad_cli = lambda *a, **k: {cli!r}\n"
         "kicad_oracle.kicad_unconnected = lambda *a, **k: {links!r}\n"
         "kicad_exact_fill.refill_islands = lambda *a, **k: None\n")


def part_3(path, tmp):
    probe = autoroute._CONN_PROBE
    try:
        for what, cli, links, nets, unjudged in (
                ('KiCad finds one link open', 'kicad-cli', OPEN, ['GND'], {}),
                ('KiCad finds it joined', 'kicad-cli', [], [], {}),
                ('no KiCad', None, None, ['GND'], {'GND': f'F.Cu ({WHY})'})):
            autoroute._CONN_PROBE = PATCH.format(cli=cli, links=links) + probe
            ch = autoroute.Chain(path, tmp)
            said = io.StringIO()
            with contextlib.redirect_stdout(said):
                g = ch.grade(path)
            check(f'3. {what}: open {nets}' + (', and named as not judged' if unjudged else ''),
                  g is not None and (g['open_nets'], g.get('unjudged')) == (nets, unjudged)
                  and bool(re.search(r'no fill model of a pour GND hangs on: F\.Cu .*asking KiCad', said.getvalue())), (g, said.getvalue()))
    finally:
        autoroute._CONN_PROBE = probe


def tracks_taken(pcb):
    gnd = next(i for i, n in pcb.nets.items() if n.name == 'GND')
    with contextlib.redirect_stdout(io.StringIO()):
        return len(pcb_modification.prune_pour_redundant_tracks(pcb, {gnd})[0])


def part_4(path):
    n = tracks_taken(parse_kicad_pcb(path))
    with without_models():
        none = tracks_taken(parse_kicad_pcb(path))
    check("4. the track from J1 to J2 goes where the pour's fill joins them, and stays where that is not known", (n, none) == (1, 0), (n, none))
    ground = {}
    for has in (True, False):
        pcb = parse_kicad_pcb(path)
        gnd = next(i for i, m in pcb.nets.items() if m.name == 'GND')
        with (contextlib.nullcontext() if has else without_models()), contextlib.redirect_stdout(io.StringIO()):
            try:
                got = tap_nets(pcb, [gnd])[gnd]
                ground[has] = [w.contains_xy([15.0, 45.0], [20.0, 30.0]).tolist() for _l, w in got]
                if not has:
                    models = pfm.get_fill_models(pcb, gnd), pfm.get_zone_model(pcb, pcb.zones[0]), pfm.why_no_model(pcb, pcb.zones[0])
            except MemoryError as e:
                ground[has] = models = f'raised {e!r}'
    check("4. a planned via stands on the pour's ground where its fill is known, and on nobody knows what where not",
          ground == {True: [[True, True]], False: [[False, False]]}, ground)
    check('4. the models of the net: none, and why', models == ({}, None, WHY), models)


def main():
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, 'poured.kicad_pcb')
        board(path)
        part_1(path)
        part_2(path)
        part_3(path, tmp)
        part_4(path)
    print('ALL PASS' if not FAILS else f'{len(FAILS)} FAILED: ' + '; '.join(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
