#!/usr/bin/env python3
"""A lane whose whole-route name holds a '/' is read as that one lane, by the whole route's name for it, where the
crowded ends' repair reads a finding's lanes and where the lead-in vias look up a lane's net (awx/whole_route.py:
lanes_of, repair_ends, leadin_vias; awx/ends_padvia.py reads its lane's net the same way).

  python3 tests/test_622_lane_names_slash.py

coherent_nets.net_keys names a net by its last path part where no other net's name ends in that part, else whole:
with SEL on the board, GRP/SEL is the lane 'GRP/SEL'. whole_feedback joins a finding's lanes with '/', and
the repair split that token at every '/': a finding on GRP/SEL named the lanes GRP and SEL, the repair found
no row of either, moved nothing, and the lane shipped open. The lead-in vias keyed the board's nets by their last part
alone, so GRP/SEL and SEL were one key, and the lane was looked up as the other net.

1. lanes_of: a whole name with a '/' is one lane; a pair's token two lanes, a whole name among them too (leading '/'
   included); a token of no names reads as its parts;
2. repair_ends reads a finding on GRP/SEL as that lane alone (the old reading: GRP and SEL), and a pair's
   finding as its two lanes;
3. leadin_vias looks up the lane GRP/SEL as its own net, not SEL's.
"""
import json
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

try:
    import whole_route as wr  # noqa: E402
    import kicad_parser  # noqa: E402
    import relayer  # noqa: E402
    import whole_frame  # noqa: E402
except ImportError as exc:
    print('SKIP: %s' % exc)
    sys.exit(77)

BAD = []
N = [0]


def check(what, got, want):
    N[0] += 1
    if got != want:
        BAD.append(what)
    print(('ok   ' if got == want else 'FAIL ') + what + ('' if got == want else f': {got!r}, wanted {want!r}'))


NAMES = {'GRP/SEL', 'SEL', 'A', 'B', '/PART1/RST', '/PART2/RST'}

# 1. lanes_of
lof = getattr(wr, 'lanes_of', None)
check('1. whole_route.lanes_of exists', callable(lof), True)
if callable(lof):
    check('1. a whole name with a \'/\' is one lane', lof('GRP/SEL', NAMES), ['GRP/SEL'])
    check('1. a pair\'s token is its two lanes', lof('A/B', NAMES), ['A', 'B'])
    check('1. ...a whole name among them', lof('/'.join(sorted(['SEL', 'GRP/SEL'])), NAMES),
          sorted(['SEL', 'GRP/SEL']))
    check('1. ...whole names with a leading \'/\'', lof('/PART1/RST//PART2/RST', NAMES), ['/PART1/RST', '/PART2/RST'])
    check('1. a token of no names reads as its parts', lof('P/Q', NAMES), ['P', 'Q'])


# 2. repair_ends: the lanes it hands the audit's reader (crowded_rows) for a finding on GRP/SEL, and on a pair
class Named(Exception):
    pass


def named_by_repair(line):
    d = tempfile.mkdtemp()
    loopd = os.path.join(d, 'loop')
    os.makedirs(loopd)
    open(os.path.join(d, 'loop.log'), 'w').write(f'=== round 2: ENDS CROWDED\n{line}\n')
    open(os.path.join(loopd, 'hp1.json'), 'w').write('{}')
    open(os.path.join(loopd, 'p1.audit'), 'w').write('')

    def rows(loopd_, named, aud, i_stop):
        raise Named(named)
    keep = wr.crowded_rows
    wr.crowded_rows = rows
    try:
        wr.repair_ends(d, loopd, {}, sorted(NAMES), lambda s_: None)
    except Named as e_:
        return e_.args[0]
    finally:
        wr.crowded_rows = keep
    return None


check('2. a finding on GRP/SEL names that lane alone',
      named_by_repair('  STATIC GRP/SEL at the berths, both rounds'), [('GRP/SEL', 'berths')])
check('2. a pair\'s finding names its two lanes', named_by_repair('  STATIC A/B at the teeth, both rounds'),
      [('A', 'teeth'), ('B', 'teeth')])

# 3. leadin_vias: the net it reads the lane GRP/SEL's tooth on (its via, its run back to one)
d = tempfile.mkdtemp()
bench = os.path.join(d, 'fo.kicad_pcb')
open(bench, 'w').write('')
json.dump({'ends': {'GRP/SEL': [[1.0, 1.0], [5.0, 1.0]]}, 'tooth_layer': {'GRP/SEL': 'F.Cu'},
           'tooth_dir': {'GRP/SEL': 'right'}, 'dest_layer': {'GRP/SEL': 'F.Cu'}, 'berth_sig': {}},
          open(os.path.join(d, 'fo.plan.json'), 'w'))
pad = lambda: types.SimpleNamespace(component_ref='U1', pad_number='1')  # noqa: E731
pcb = types.SimpleNamespace(nets={1: types.SimpleNamespace(name='GRP/SEL', pads=[pad()]),
                                  2: types.SimpleNamespace(name='SEL', pads=[pad()])},
                            vias=[], footprints={})
asked = []
saved = (kicad_parser.parse_kicad_pcb, relayer.run_to_via, whole_frame.box_of, whole_frame.grown, wr.run, wr.grep)
kicad_parser.parse_kicad_pcb = lambda *a, **k: pcb
relayer.run_to_via = lambda pcb_, nid, pt, L: asked.append(nid) or []
whole_frame.box_of = lambda pcb_, ref: (0.0, 0.0, 2.0, 2.0)
whole_frame.grown = lambda box, pts: box
wr.run = lambda *a, **k: (1,)
wr.grep = lambda *a, **k: []
try:
    wr.leadin_vias(d, bench, {'DEST': 'J9'}, ['GRP/SEL'], lambda s_: None, backup=True)
finally:
    (kicad_parser.parse_kicad_pcb, relayer.run_to_via, whole_frame.box_of, whole_frame.grown, wr.run,
     wr.grep) = saved
check('3. leadin_vias reads the lane GRP/SEL on its own net (1), not SEL\'s (2)', asked, [1])

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
