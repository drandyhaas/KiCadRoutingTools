#!/usr/bin/env python3
"""The end-of-run pour prune trusts no neck, and waits for a run with nothing left open.

route.py's _late_pour_redundant_prune drops a run of a poured net's track
when the pour joins its ends anyway. Two rules keep a later route step from
opening what it leaves to the pour:

  (A) necks don't count: a removal holds only where the pour joins the
      track's ends with one more routing channel carved beside every foreign
      item (route's clearance + half its track width,
      plane_fill_model.channel_fill_model). In a via field the pour joins
      through necks between the vias, and the next step's route through the
      corridor a pruned tie left severs them -- measured on a bus chain's
      route_p2: a VCC-DRAM route took the corridor of 16 pruned GND tracks
      and 20 GND pads came off the pour;
  (B) no prune at all while the run leaves a net it was asked to route open
      (a single net not joined, a multipoint pad short): a later step routes
      it, across the pour.

The board: GND pours on F.Cu; G1's GND pad sits inside a ring of eight
foreign vias whose gaps (0.9 mm) carry fill but not fill AND a route beside
it; a tie runs from G1 out through a gap to G2 in the open flood. G2 -> G3 is
a track between two pads the open flood joins: the control.

On 3211e8957 the prune takes the tie, and takes the control while another
net of the run is open.

    python3 -X utf8 tests/test_pour_prune_necks_and_open_runs.py
"""
import contextlib
import io
import json
import math
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

FAILURES = []
CHANNEL = 0.2 + 0.2 / 2      # the route's clearance + half its track width


def check(cond, what, detail=''):
    print(('  ok    ' if cond else '  FAIL  ') + what
          + ('' if cond or not detail else '  -- ' + detail))
    if not cond:
        FAILURES.append(what)


TIE = ('  (segment (start 110 110) (end 118 110) (width 0.2) (layer "F.Cu") (net 1))\n'
       '  (segment (start 118 110) (end 126 110) (width 0.2) (layer "F.Cu") (net 1))\n')
FLOOD = '  (segment (start 126 110) (end 126 120) (width 0.2) (layer "F.Cu") (net 1))\n'


def board_text(tracks, open_net=False, open_gnd=False):
    def fp(ref, x, y, nid, nm, layer='F.Cu'):
        return (f'  (footprint "T:{ref}" (layer "{layer}") (at {x} {y})\n'
                f'    (property "Reference" "{ref}" (at 0 -2 0) (layer "F.SilkS") '
                f'(hide yes) (effects (font (size 1 1) (thickness 0.15))))\n'
                f'    (attr smd)\n'
                f'    (pad "1" smd rect (at 0 0) (size 1 1) (layers "{layer}") '
                f'(net {nid} "{nm}"))\n  )\n')
    b = ('(kicad_pcb (version 20241229) (generator "pcbnew") (generator_version "9.0")\n'
         ' (general (thickness 1.6))\n (paper "A4")\n'
         ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n'
         ' (setup (pad_to_mask_clearance 0))\n (net 0 "")\n (net 1 "GND")\n'
         ' (net 2 "/FENCE")\n (net 3 "/SIG")\n')
    b += fp('G1', 110, 110, 1, 'GND') + fp('G2', 126, 110, 1, 'GND') + fp('G3', 126, 120, 1, 'GND')
    if open_net:
        b += fp('S1', 104, 124, 3, '/SIG') + fp('S2', 134, 124, 3, '/SIG')
    if open_gnd:    # a GND pad on the layer without a pour, nothing to it
        b += fp('G4', 134, 104, 1, 'GND', layer='B.Cu')
    # eight foreign vias round G1, a 0.9 mm gap between neighbours, one gap
    # where the tie leaves (angle 0)
    r = 1.5 / (2 * math.sin(math.pi / 8))
    for k in range(8):
        a = math.pi / 8 + k * math.pi / 4
        b += (f'  (via (at {110 + r * math.cos(a):.4f} {110 + r * math.sin(a):.4f}) '
              f'(size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 2))\n')
    b += tracks
    b += ('  (zone (net 1) (net_name "GND") (layer "F.Cu") (hatch edge 0.5) '
          '(connect_pads yes (clearance 0.2))\n'
          '    (min_thickness 0.2) (filled_areas_thickness no) '
          '(fill yes (thermal_gap 0.2) (thermal_bridge_width 0.3))\n'
          '    (polygon (pts (xy 100.5 100.5) (xy 139.5 100.5) (xy 139.5 129.5) '
          '(xy 100.5 129.5))))\n')
    for x1, y1, x2, y2 in ((100, 100, 140, 100), (140, 100, 140, 130),
                           (140, 130, 100, 130), (100, 130, 100, 100)):
        b += (f'  (gr_line (start {x1} {y1}) (end {x2} {y2}) (layer "Edge.Cuts") '
              f'(stroke (width 0.05) (type solid)))\n')
    return b + ')\n'


def write(d, name, tracks, open_net=False, open_gnd=False):
    path = os.path.join(d, name + '.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(board_text(tracks, open_net, open_gnd))
    with open(path[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
        json.dump({"board": {"design_settings": {"rules": {
            "min_clearance": 0.2, "min_hole_clearance": 0.2}}},
            "net_settings": {"classes": [
                {"name": "Default", "clearance": 0.2, "track_width": 0.2,
                 "via_diameter": 0.6, "via_drill": 0.3}]}}, f)
    return path


def parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def gnd_open(pcb, model_for=None):
    from check_connected import check_net_connectivity
    from plane_fill_model import CopperView
    view = CopperView(pcb, [s for s in pcb.segments if s.layer != 'F.Cu'
                            or s.net_id != 1 or s.start_y != 110 or s.end_y != 110],
                      pcb.vias)
    kw = {'fill_model_for': (lambda z: model_for(view, z))} if model_for else {}
    r = check_net_connectivity(
        1, [s for s in view.segments if s.net_id == 1], [], pcb.pads_by_net.get(1, []),
        [z for z in pcb.zones if z.net_id == 1], pcb_data=view, **kw)
    return [d[3] for d in r.get('disconnected_pads') or []]


def late(path, scope, **kw):
    import route
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        try:
            n = route._late_pour_redundant_prune(
                None, path, False, None, None, {}, scope, False, **kw)
        except TypeError as e:
            n = f'refused: {e}'
    left = sorted((s.start_x, s.start_y, s.end_x, s.end_y)
                  for s in parse(path).segments if s.net_id == 1)
    return n, left, out.getvalue()


def main():
    d = tempfile.mkdtemp(prefix='pour_prune_rules_')
    try:
        # (A) the pocket round G1 joins the flood only through necks a route
        # beside a fence via would sever
        try:
            from plane_fill_model import channel_fill_model
        except ImportError:
            channel_fill_model = None
        pcb = parse(write(d, 'pocket', TIE + FLOOD))
        check(gnd_open(pcb) == [],
              'without the tie the default fill joins G1 through the necks')
        if channel_fill_model is None:
            check(False, 'plane_fill_model.channel_fill_model exists')
        else:
            off = gnd_open(pcb, lambda b, z: channel_fill_model(b, z, CHANNEL))
            check(off == ['G1'],
                  '...the fill with a route beside every foreign item does not',
                  str(off))
        n, left, _log = late(write(d, 'a', TIE + FLOOD), {'GND'},
                             channel_margin=CHANNEL)
        check(n == 1 and left == [(110.0, 110.0, 118.0, 110.0),
                                  (118.0, 110.0, 126.0, 110.0)],
              '(A) the prune keeps the tie through the necks and removes the '
              'flood control', f'{n} removed, left {left}')

        # (B) a net the run was asked to route is still open: nothing goes
        # (rule A left out here, so the flood track and the tie both qualify)
        n, left, log = late(write(d, 'b_open', TIE + FLOOD, open_net=True),
                            {'GND', '/SIG'})
        check(n == 0 and len(left) == 3 and '/SIG' in log,
              '(B) a run that leaves /SIG open prunes nothing, and says why',
              f'{n} removed, {len(left)} left')
        n, left, _log = late(write(d, 'b_scope', TIE + FLOOD, open_net=True),
                             {'GND'})
        check(isinstance(n, int) and n >= 1,
              '...a run whose own nets are all joined prunes (an open net '
              'outside its --nets does not stop it)', f'{n} removed')
        n, left, log = late(write(d, 'b_gnd', TIE + FLOOD, open_gnd=True), {'GND'})
        check(n == 0 and len(left) == 3 and 'GND' in log,
              '...nor does a run whose own poured net is open', f'{n} removed')
    finally:
        shutil.rmtree(d, ignore_errors=True)
    if FAILURES:
        print(f'\n{len(FAILURES)} FAILED: {FAILURES}')
        sys.exit(1)
    print('\nall checks passed')


if __name__ == '__main__':
    main()
