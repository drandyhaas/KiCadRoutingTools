#!/usr/bin/env python3
"""A route leaving a fine-pitch fan changes layer on a smaller via there.

  python3 tests/test_fan_vias.py [-v]

Stub ends 0.6 mm apart take a 0.6 mm via beside a neighbour's 0.2 mm track at
0.15 mm clearance with nothing to spare. A via of the run's size at one of
them takes the next pin's way out, so the nets with such an end are routed at
the first smaller via of the board's own minimums that clears the end -- and
only at the fan: a via beyond the fan's reach of every such end is drawn at
the run's via.

Fixture: three pads 0.6 mm apart with stubs, their far pads past a locked
track that crosses the whole board on F.Cu, so every route changes layer once
between the stub ends and that track (within a via pitch of the ends) and once
beyond it. Checks:

  1. `fan_via_plan` names the three nets at the board's 0.5/0.2 minimum. It
     names none with the stubs 1.6 mm apart (CONTROL: the run's via fits), and
     none with them 0.4 mm apart (no via of the ladder clears such an end, so
     a smaller one gains it nothing).
  2. `emit_size`: the smaller via within the radius of a tight end, the run's
     via beyond it, None for a net the plan does not cover.
  3. Routed: the run says so, every via within a via pitch of a stub end is
     0.5 mm, every via further off is 0.6 mm, both kinds exist, and the
     smaller vias are in the design-rules ledger.
"""
import json
import math
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
from run_utils import tool  # noqa: E402
from synth import RoutingBoard  # noqa: E402

TRACK, CLEAR, VIA, DRILL, GRID = 0.2, 0.15, 0.6, 0.3, 0.1
SMALL = (0.5, 0.2)
PITCH_R = VIA + 2 * CLEAR + TRACK          # one via pitch
PRO = {"board": {"design_settings": {"rules": {
    "min_clearance": 0.15, "min_copper_edge_clearance": 0.3, "min_hole_clearance": 0.2,
    "min_hole_to_hole": 0.25, "min_through_hole_diameter": 0.2, "min_track_width": 0.15,
    "min_via_annular_width": 0.1, "min_via_diameter": 0.5}}},
    "net_settings": {"classes": [{"name": "Default", "clearance": 0.15, "track_width": 0.2,
                                  "via_diameter": 0.6, "via_drill": 0.3}],
                     "netclass_patterns": []},
    "meta": {"filename": "fan.kicad_pro", "version": 3}}


def board(path, pitch):
    b = RoutingBoard(w=40, h=30)
    tips = []
    for k in range(3):
        x = round(20.0 + (k - 1) * pitch, 4)
        b.pad('P%d' % k, x, 10.0, 'N%d' % k, sx=0.2, sy=0.8)
        b.seg(x, 10.0, x, 11.0, 'N%d' % k, w=TRACK)
        b.pad('Q%d' % k, 14.0 + 6.0 * k, 25.0, 'N%d' % k)
        tips.append((x, 11.0))
    b.seg(0.5, 12.7, 39.5, 12.7, 'WALL', w=TRACK, locked=True)
    b.pad('W1', 0.5, 12.7, 'WALL', sx=0.2, sy=0.2)
    b.pad('W2', 39.5, 12.7, 'WALL', sx=0.2, sy=0.2)
    open(path, 'w').write(b.text())
    json.dump(PRO, open(path[:-10] + '.kicad_pro', 'w'))
    return tips


def main():
    verbose = '-v' in sys.argv
    import fan_vias
    with tempfile.TemporaryDirectory() as wd:
        src = os.path.join(wd, 'fan.kicad_pcb')
        tips = board(src, 0.6)
        wide = os.path.join(wd, 'wide.kicad_pcb')
        board(wide, 1.6)
        tight = os.path.join(wd, 'tight.kicad_pcb')
        board(tight, 0.4)

        # 1. the plan, read off the board (the route step's own policy: the
        # board's declared minimums bound the descent)
        probe = (
            "import sys, json; sys.path.insert(0, %r)\n"
            "from kicad_parser import parse_kicad_pcb\n"
            "from routing_config import GridRouteConfig\n"
            "import fab_tiers, fan_vias\n"
            "fab_tiers.set_escalation_policy('board', {'via_diameter': 0.5, 'via_drill': 0.2})\n"
            "out = {}\n"
            "for p in sys.argv[1:]:\n"
            "    pcb = parse_kicad_pcb(p)\n"
            "    cfg = GridRouteConfig(track_width=%r, clearance=%r, via_size=%r, via_drill=%r,\n"
            "                          grid_step=%r, layers=['F.Cu', 'B.Cu'])\n"
            "    sizes, pts = fan_vias.fan_via_plan(pcb, cfg)\n"
            "    out[p] = [sorted((pcb.nets[n].name, list(v)) for n, v in sizes.items()), sorted(pts)]\n"
            "print('PLAN ' + json.dumps(out))\n"
        ) % (os.path.join(ROOT, 'py_router'), TRACK, CLEAR, VIA, DRILL, GRID)
        r = subprocess.run([sys.executable, '-c', probe, src, wide, tight], capture_output=True, text=True)
        line = next((l for l in r.stdout.splitlines() if l.startswith('PLAN ')), None)
        assert line, (r.stdout + r.stderr)[-1500:]
        plan = json.loads(line[5:])
        nets, pts = plan[src]
        assert [n for n, _ in nets] == ['N0', 'N1', 'N2'], nets
        assert all(tuple(v) == SMALL for _, v in nets), nets
        assert len(pts) == 3, pts
        # three ends 1.2 mm across are one fan: its reach is the one via pitch floor
        assert [round(r, 4) for _, _, r in fan_vias._with_reach([tuple(q) for q in pts], PITCH_R)] == [round(PITCH_R, 4)] * 3
        # a fan 6.6 mm wide reaches half its width
        wide_fan = [(k * 0.6, 0.0) for k in range(12)]
        assert all(abs(r - 3.3) < 1e-6 for _, _, r in fan_vias._with_reach(wide_fan, PITCH_R))
        assert plan[wide] == [[], []], f"CONTROL: stubs 1.6 mm apart take the run's via: {plan[wide]}"
        assert plan[tight] == [[], []], f"no via clears an end 0.4 mm from its neighbours: {plan[tight]}"
        print(f"PASS plan: the three 0.6 mm ends route at {SMALL[0]}/{SMALL[1]}; ends 1.6 mm apart at the "
              f"run's via; ends 0.4 mm apart are left alone")

        # 2. the size a via is tried at
        from routing_config import GridRouteConfig
        cfg = GridRouteConfig(track_width=TRACK, clearance=CLEAR, via_size=VIA, via_drill=DRILL,
                              grid_step=GRID, layers=['F.Cu', 'B.Cu'])
        cfg.net_via_sizes = {7: SMALL}
        cfg.fan_via_nets = frozenset({7})
        cfg.fan_via_points = ((20.0, 11.0, PITCH_R),)
        cfg.fan_via_radius = PITCH_R
        assert fan_vias.emit_size(cfg, 7, 20.3, 11.8) == SMALL
        assert fan_vias.emit_size(cfg, 7, 20.0, 11.0 + PITCH_R + 0.1) == (VIA, DRILL)
        assert fan_vias.emit_size(cfg, 8, 20.0, 11.0) is None
        print("PASS emit_size: the smaller via at the fan, the run's via beyond it, nothing for other nets")

        # 3. routed
        out = os.path.join(wd, 'out.kicad_pcb')
        js = os.path.join(wd, 'out.json')
        r = subprocess.run([sys.executable, tool('route.py'), src, out, '--nets', 'N0', 'N1', 'N2',
                            '--track-width', str(TRACK), '--clearance', str(CLEAR),
                            '--via-size', str(VIA), '--via-drill', str(DRILL),
                            '--grid-step', str(GRID), '--escalation', 'board',
                            '--no-fix-drc-settings', '--layers', 'F.Cu', 'B.Cu',
                            '--quick', '2', '--json-out', js],
                           capture_output=True, text=True, cwd=ROOT)
        text = r.stdout + r.stderr
        if verbose:
            print(text)
        assert os.path.isfile(out), text[-2000:]
        assert 'Fan vias: 3 net(s)' in text, text[-2000:]
        from kicad_parser import parse_kicad_pcb
        pcb = parse_kicad_pcb(out)
        near, far = [], []
        for v in pcb.vias:
            d = min(math.hypot(v.x - x, v.y - y) for x, y in tips)
            (near if d <= PITCH_R + 1e-6 else far).append(v)
        assert near and far, f"the fixture must put vias at the fan and away from it: {len(near)} / {len(far)}"
        assert all(abs(v.size - SMALL[0]) < 1e-6 and abs(v.drill - SMALL[1]) < 1e-6 for v in near), \
            [(v.x, v.y, v.size) for v in near]
        assert all(abs(v.size - VIA) < 1e-6 and abs(v.drill - DRILL) < 1e-6 for v in far), \
            [(v.x, v.y, v.size) for v in far]
        d = json.load(open(js))
        rows = [n for n in (d.get('design_rules') or {}).get('narrowed') or []
                if n.get('kind') == 'via_diameter']
        assert rows and all(n['delivered'] == SMALL[0] and n['requested'] == VIA for n in rows), \
            (d.get('design_rules') or {}).get('narrowed')
        assert sum(n['count'] for n in rows) == len(near), (rows, len(near))
        print(f"PASS routed: {len(near)} via(s) at the fan are {SMALL[0]} mm, {len(far)} beyond it "
              f"{VIA} mm, and the ledger names the smaller ones")
    print("ALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
