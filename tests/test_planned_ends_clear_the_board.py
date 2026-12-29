#!/usr/bin/env python3
"""NO PLANNED ROUTE IS THROWN OUT FOR THE BIT THAT JOINS IT TO ITS NET'S OWN COPPER (plan_together.neck_ends).

  python3 tests/test_planned_ends_clear_the_board.py

A route of the plan of all nets is taken at its turn only while it clears the board. Its way begins on a cell of the grid, and a bit of a tenth of a
millimetre leads there from the net's own copper, which is often narrower than the run's track and stands where no wider one may: a line of
a pair beside its partner, an escape between two vias. Drawn as wide as the track that bit stood a few micrometres too near, the whole route
was refused, and the search for it took the ground of the next. The search necks such an end of its own routes; the plan's get the same now.

A's own track of 0.1 mm, locked, with another net's beside it at exactly the clearance; its other pad is to be joined at the run's track of 0.15 or 0.2:

1. `beside`: 0.04 off the grid. The route is laid by the plan, the bit as wide as there is room, all the rest at the run's track.
2. `room`: the other net 0.06 further off. The bit has the run's track.
3. `closed`: the own track comes out between two of the other net's, on a cell in the reach of one of them.
4. nothing is drawn narrower than a rule of the board has it (.kicad_dru), nor at all under --escalation off: the route is refused, as it was.
5. what is drawn narrower than asked is in the run's list of such pieces.
"""
import json
import os
import re
import subprocess
import sys
import tempfile
import uuid

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]
#: {scene: (the run's track, the clearance, A's own track, the other net's tracks)}, a track (its width, its points)
SCENES = {
    'beside': (0.15, 0.15, (0.1, [(3, 10.04), (8.04, 10.04)]), [(0.1, [(4, 10.29), (8.04, 10.29)])]),
    'room': (0.15, 0.15, (0.1, [(3, 10.04), (8.04, 10.04)]), [(0.1, [(4, 10.35), (8.04, 10.35)])]),
    'closed': (0.2, 0.14, (0.1, [(3, 12.35), (8.25, 12.35), (8.3, 12.3)]),
               [(0.2, [(2.6, 11.95), (8.25, 11.95), (8.3, 12)]), (0.2, [(2.6, 11.95), (2.6, 12.75), (8.25, 12.75)])])}


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {detail}'))


def build(path, scene, rule=''):
    """the board of 20 x 20 mm, two copper layers: A from its own track to a pad on the right, B a net by itself; its project, and its `rule`"""
    track, clear, own, other = SCENES[scene]
    u = lambda: str(uuid.uuid4())                                                                                            # noqa: E731
    pad = lambda r, n, x, y: (                                                                                               # noqa: E731
        f'\t(footprint "t:P" (layer "F.Cu") (uuid "{u()}") (at {x} {y})\n\t\t(property "Reference" "{r}" (at 0 -1 0) (layer "F.SilkS") (hide yes) (uuid "{u()}")'
        f' (effects (font (size 1 1) (thickness 0.15))))\n\t\t(pad "1" smd rect (at 0 0) (size 0.2 0.2) (layers "F.Cu" "F.Mask") (net "{n}") (uuid "{u()}")))\n')
    seg = lambda n, w, a, b: (f'\t(segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width {w}) (locked yes) (layer "F.Cu") (net "{n}") (uuid "{u()}"))\n')  # noqa: E731
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20260206) (generator "pcbnew") (generator_version "10.0")\n\t(general (thickness 1.6))\n\t(paper "A4")\n'
                '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (7 "B.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) (25 "Edge.Cuts" user)'
                ' (35 "F.Fab" user) (33 "B.Fab" user))\n\t(setup (pad_to_mask_clearance 0))\n'
                f'\t(gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts") (uuid "{u()}"))\n'
                + pad('A1', 'A', *own[1][0]) + pad('A2', 'A', 17, 6) + pad('B1', 'B', 3, 16) + pad('B2', 'B', 17, 16)
                + ''.join(seg(n, w, a, b) for n, (w, pts) in [('A', own), *(('W', o) for o in other)] for a, b in zip(pts, pts[1:])) + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_copper_edge_clearance': 0.2, 'min_hole_to_hole': 0.2}}}, 'net_settings': {'classes': [
            {'name': 'Default', 'clearance': clear, 'track_width': track, 'via_diameter': 0.5, 'via_drill': 0.3, 'priority': 2147483647, 'tuning_profile': ''}]}}, f)
    if rule:
        with open(path[:-9] + 'kicad_dru', 'w', encoding='utf-8') as f:
            f.write(rule)
    return path


def sizes(scene):
    return {'track_width': SCENES[scene][0], 'clearance': SCENES[scene][1], 'via_size': 0.5, 'via_drill': 0.3, 'grid_step': 0.1}


def flags(scene):
    return ['--nets', 'A', 'B', *(w for k, v in sizes(scene).items() for w in ('--' + k.replace('_', '-'), str(v)))]


def routed(scene, more=(), rule=''):
    """route.py on that board -> (what it says, A's tracks laid by it [(the ends of it off the grid, its width)], the least gap from them to W's)"""
    from geometry_utils import segment_to_segment_distance as apart
    with tempfile.TemporaryDirectory() as tmp:
        src, out = os.path.join(tmp, 'b.kicad_pcb'), os.path.join(tmp, 'o.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route.py'), build(src, scene, rule), out, *flags(scene), *more],
                           capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=600)
        if r.returncode:
            raise AssertionError(r.stdout[-3000:] + r.stderr[-3000:])
        pcb = parse_kicad_pcb(out)
    net = {n.name: [s for s in pcb.segments if s.net_id == i] for i, n in pcb.nets.items()}
    off = lambda *p: any(abs(c * 10 - round(c * 10)) > 1e-3 for c in p)                                                      # noqa: E731
    new = [s for s in net['A'] if not s.locked]
    return r.stdout, [(off(s.start_x, s.start_y) + off(s.end_x, s.end_y), round(s.width, 4)) for s in new], min(
        apart(a.start_x, a.start_y, a.end_x, a.end_y, w.start_x, w.start_y, w.end_x, w.end_y) - (a.width + w.width) / 2 for a in new for w in net['W'])


def main():
    refused = 'Plan not taken: its copper no longer clears the board'
    for k, scene in enumerate(SCENES, 1):
        track, clear = SCENES[scene][:2]
        said, new, gap = routed(scene)
        check(f'{k}. {scene}: both routes are laid by the plan', said.count('Routed by the plan') == 2 and refused not in said, said[-1500:])
        check(f'{k}. {scene}: at the clearance or further', gap >= clear - 5e-4, (gap, new))
        long_ = [w for n, w in new if not n]
        check(f"{k}. {scene}: the run's track where nothing stands beside it", max(long_) == track and sum(w == track for w in long_) > len(long_) / 2, new)
        if scene == 'beside':
            check('1. beside: the bit narrower than the track', min(w for _n, w in new) < track - 0.01, new)
            told = json.loads(re.findall(r'^JSON_SUMMARY: (\{.*\})$', said, re.M)[-1])['design_rules']
            check('5. it is in the list of pieces drawn narrower than asked', 'track_width' in json.dumps(told.get('narrowed', told)), told)
        if scene == 'room':
            check('2. room: the bit at the track', {w for n, w in new if n == 1} == {track}, new)
    said, new, _gap = routed('beside', rule='(version 1)\n(rule "wide enough" (constraint track_width (min 0.13mm)))\n')
    check('4. a rule of the board: no track of the run below it', refused in said and min(w for _n, w in new) >= 0.13 - 1e-6, (new, said[-1500:]))
    said, new, _gap = routed('beside', ['--escalation', 'off'])
    check('4. --escalation off: nothing is made narrower for it', refused in said, (new, said[-1500:]))


if __name__ == '__main__':
    env = {k: os.environ.pop(k) for k in list(os.environ) if k.startswith('KICAD_')}
    try:
        main()
    finally:
        os.environ.update(env)
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
