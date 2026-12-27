#!/usr/bin/env python3
"""A supply of a net class with a larger clearance, routed in the same run, does not cost the signals their plan.

  python3 tests/test_plan_kept_beside_a_wider_class.py      (about 5 s)

A planned route is judged once more when its turn comes to be laid (single_ended_loop: rip_restore._copper_conflicts).
That judge priced every pair of nets at the clearance the run's obstacle map is stamped with, which is never less than
the widest class the run routes. So where a supply of a class with 0.4 mm was routed too, two signals planned 0.2 mm
apart, their own clearance, "no longer cleared the board", and each was searched anew: 56 of one board's 60 routes.

1. The judge, on two tracks and the nets of one run: two signals of the Default class (0.2 mm) 0.25 mm apart clear one
   another; 0.15 mm apart they do not; the supply (0.4 mm) 0.25 mm from a signal does not, and 0.45 mm from it does. A
   via beside a track, and two vias, the same.
2. route.py whole: eight signals side by side at their own clearance and a supply of the wider class beyond them: every
   planned route is laid as planned, and every net is joined."""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool                                     # noqa: E402

BAD = []


def check(what, ok, detail=''):
    print(('  ok   ' if ok else '  FAIL ') + what + (f' -- {detail}' if detail and not ok else ''))
    if not ok:
        BAD.append(what)


def judge():
    from kicad_parser import Segment, Via
    from rip_restore import _copper_conflicts
    from routing_config import GridRouteConfig
    A, B, PWR = 1, 2, 3
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], clearance=0.2, track_width=0.2, grid_step=0.1)
    cfg.set_net_clearances({A: 0.2, B: 0.2, PWR: 0.4}, [A, B, PWR])     # (the run routes all three)

    def conflict(net, gap, via=False, on_via=False):
        """does NET's copper conflict, GAP mm beside the copper of B (its edge)?"""
        seg = lambda n, y: Segment(0.0, y, 5.0, y, 0.2, 'F.Cu', n)                                    # noqa: E731
        dot = lambda n, y: Via(2.5, y, 0.6, 0.3, ['F.Cu', 'B.Cu'], n)                                 # noqa: E731
        y = gap + (0.3 if via else 0.1) + (0.3 if on_via else 0.1)
        board = SimpleNamespace(segments=[] if on_via else [seg(B, 0.0)], vias=[dot(B, 0.0)] if on_via else [],
                                pads_by_net={}, footprints={}, nets={})
        return _copper_conflicts(board, cfg, {net}, [] if via else [seg(net, y)], [dot(net, y)] if via else [])
    for what, kw in (('a track beside a track', {}), ('a via beside a track', dict(via=True)),
                     ('a track beside a via', dict(on_via=True)), ('two vias', dict(via=True, on_via=True))):
        check(f'1. {what}: two signals 0.25 mm apart clear one another at their own 0.2', not conflict(A, 0.25, **kw))
        check(f'1. {what}: 0.15 mm apart they do not', conflict(A, 0.15, **kw))
        check(f'1. {what}: the supply of the 0.4 mm class 0.25 mm from a signal does not', conflict(PWR, 0.25, **kw))
        check(f'1. {what}: 0.45 mm from it the supply does', not conflict(PWR, 0.45, **kw))


def board(path, n=8):
    """N signals, pad to pad in rows 0.4 mm apart (tracks of 0.2 at 0.2 clearance), a wall above and below them, and a supply
    of a class of 0.4 mm clearance under the wall"""
    def part(ref, x, y, net, sx=0.4, sy=0.2):
        return (f' (footprint "t:P" (layer "F.Cu") (at {x} {y})\n  (property "Reference" "{ref}" (at 0 -1) (layer "F.SilkS"))\n'
                f'  (pad "1" smd rect (at 0 0) (size {sx} {sy}) (layers "F.Cu") (net {net[0]} "{net[1]}")))\n')
    nets = [(i + 1, f'S{i + 1}') for i in range(n)] + [(n + 1, '+5V')]
    out = ''
    for i in range(n):
        out += part(f'A{i + 1}', 3, 3 + 0.4 * i, nets[i]) + part(f'B{i + 1}', 17, 3 + 0.4 * i, nets[i])
    out += part('J1', 3, 9, nets[n], 1.0, 1.0) + part('J2', 17, 9, nets[n], 1.0, 1.0)
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb\n (version 20221018)\n (generator "t")\n (general (thickness 1.6))\n'
                ' (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n (net 0 "")\n'
                + ''.join(f' (net {i} "{m}")\n' for i, m in nets)
                + ' (gr_rect (start 0 0) (end 20 12) (layer "Edge.Cuts") (width 0.1))\n' + out + ')\n')
    cls = dict(track_width=0.2, via_diameter=0.6, via_drill=0.3)
    with open(path[:-4] + '_pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_track_width': 0.1}}},
                   'net_settings': {'classes': [dict(cls, name='Default', clearance=0.2),
                                                dict(cls, name='Power', clearance=0.4, track_width=0.8)],
                                    'netclass_patterns': [{'netclass': 'Power', 'pattern': '+5V'}], 'meta': {'version': 3}},
                   'meta': {'version': 3}}, f)


def main():
    judge()
    with tempfile.TemporaryDirectory() as tmp:
        src, out, js = (os.path.join(tmp, n) for n in ('b.kicad_pcb', 'o.kicad_pcb', 'o.json'))
        board(src)
        r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), src, out, '--nets', '*', '--json-out', js],
                           capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=600)
        log = r.stdout + r.stderr
        evidence(out, 'the routed board')
        laid, refused = len(re.findall(r'Routed by the plan', log)), re.findall(r'Plan not taken: .*', log)
        planned = re.search(r'^Plan: (\d+) of (\d+) net', log, re.M)
        check('2. the control: the signals are planned together', bool(planned) and int(planned[1]) >= 8, log[-600:])
        check('2. ...and each is laid as planned', laid >= 8 and not refused, f'{laid} laid, refused: {refused}')
        with contextlib.redirect_stdout(io.StringIO()):
            from check_connected import check_net_connectivity
            from kicad_parser import parse_kicad_pcb
            pcb = parse_kicad_pcb(out)
            open_ = [n.name for i, n in pcb.nets.items() if len(n.pads) > 1 and not check_net_connectivity(
                i, [s for s in pcb.segments if s.net_id == i], [v for v in pcb.vias if v.net_id == i], n.pads,
                pcb_data=pcb)['connected']]
        check('2. ...and every net is joined', not open_, open_)
        near = min((abs(a.start_y - b.start_y) - (a.width + b.width) / 2 for a in pcb.segments for b in pcb.segments
                    if a.net_id != b.net_id and '+5V' in (pcb.nets[a.net_id].name, pcb.nets[b.net_id].name)
                    and a.layer == b.layer and a.start_y == a.end_y and b.start_y == b.end_y), default=9)
        check("2. ...the supply at its class's 0.4 mm from them", near >= 0.4 - 1e-6, near)
    print(f"FAILED: {len(BAD)}: {BAD}" if BAD else 'PASS')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
