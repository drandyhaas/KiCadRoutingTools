#!/usr/bin/env python3
"""No step draws a track below the track_width minimum that binds it.

The neck-down held such a minimum already; steps after it each chose a
narrower width by a question of their own. A pass that necked a wide track
beside a pad went to the layer's width and read no rule. Others asked for the
net and no layer, and a rule with a `(layer ...)` clause binds on no layer that
is not named. The rescue read the first layer's rule for every layer. Two asked
for the custom rules alone, where `--escalation board` promises the Board Setup
minimum too. The fan-out's rescues and the connectors of the clean-up asked
nothing.

All of them ask `GridRouteConfig.rule_width_bounds` now (a neck
`neck_floor`, which knows the rule area a track lies in as well), and
`get_net_track_width` draws every width inside the same window.

The field: rows of three 1.0 x 0.28 mm pads, 0.5 mm apart, the net SIG in the
middle; the edge of the pad beside it is 0.36 mm off SIG's centre line. The
minimum is 0.3 mm, set in four ways: for the net, for a layer, for a rule area
over the whole board, and in Board Setup under `--escalation board`.

  1. the places, each called on that field where it wants to go narrower;
  2. where a track at the minimum does not clear its neighbour, it stays there
     and is named or refused, never drawn narrower;
  3. the steps from the command line, measured on the boards they write; what
     is laid below a rule all the same is named by the step;
  4. a Board Setup minimum the run's own request is below holds nothing, and
     neither does one under the default policy;
  5. of a net's rule and a rule area's the last in the file holds, as KiCad
     reads them;
  6. a board without such a rule: every width as asked for;
  7. a rule area that asks for just what the run draws binds the narrower rungs
     of a rescue as well, and what lies below it all the same is counted.

    python3 tests/test_2288_no_step_below_the_width_rule.py
"""
import collections
import contextlib
import io
import json
import os
import re
import sys
import tempfile
from types import SimpleNamespace as NS

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, TESTS)

import fab_tiers  # noqa: E402
from kicad_parser import Segment, Via, parse_kicad_pcb  # noqa: E402
from routing_config import GridCoord, GridRouteConfig  # noqa: E402
from run_utils import check, evidence  # noqa: E402

LOW = 0.3
MIN = f'(constraint track_width (min {LOW}mm))'
F, B = 'F.Cu', 'B.Cu'
NET, LAYER, BACK, AREA, SETUP = 'the net', 'the layer', 'the back', 'a rule area', 'Board Setup'
RULE = {NET: f'(rule w {MIN} (condition "A.NetName == \'SIG\'"))',
        LAYER: f'(rule w (layer "{F}") {MIN})',
        BACK: f'(rule w (layer "{B}") {MIN})',
        AREA: f'(rule w {MIN} (condition "A.insideArea(\'ROOM\')"))'}
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def board(td, name, kind=None, side=F, low=LOW, high=0.28, clearance=None, shut=False):
    """The field as a file with its rules: two rows 10 mm apart on `side`,
    their pads `high` mm high, and a pad of another net at (10, 5).
    `clearance`: what the board's Default class asks, where it has one.
    `shut`: the front is a keep-out."""
    at = os.path.join(td, name)
    os.makedirs(at)
    path = os.path.join(at, 'b.kicad_pcb')

    def row(ref, x):
        pads = ''.join(f'    (pad "{i + 1}" smd rect (at 0 {(i - 1) * 0.5}) (size 1 {high}) (layers "{side}") '
                       f'(net {n} "{m}"))\n' for i, (n, m) in enumerate(((2, 'N1'), (1, 'SIG'), (3, 'N3'))))
        return (f'  (footprint "t:R" (layer "{side}") (at {x} 10)\n'
                f'    (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))\n{pads}  )\n')
    room = ('  (zone (layers "F.Cu" "B.Cu") (name "ROOM") (hatch edge 0.5) (connect_pads (clearance 0))\n'
            '    (min_thickness 0.25)\n'
            '    (keepout (tracks allowed) (vias allowed) (pads allowed) (copperpour allowed) (footprints allowed))\n'
            '    (fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
            '    (polygon (pts (xy 1 1) (xy 19 1) (xy 19 19) (xy 1 19))))\n') if kind == AREA or shut else ''
    if shut:        # (no track and no via on the front, so that nothing goes round by it)
        room = room.replace('"F.Cu" "B.Cu"', '"F.Cu"').replace('(tracks allowed) (vias allowed)', '(tracks not_allowed) (vias not_allowed)')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "t") (general (thickness 1.6)) (paper "A4")\n'
                 '  (layers\n    (0 "F.Cu" signal)\n    (2 "B.Cu" signal)\n    (25 "Edge.Cuts" user)\n  )\n'
                 '  (setup (pad_to_mask_clearance 0))\n  (net 0 "")\n  (net 1 "SIG")\n  (net 2 "N1")\n  (net 3 "N3")\n  (net 4 "TP")\n'
                 + row('J1', 5) + row('J2', 15)
                 + '  (footprint "t:P" (layer "F.Cu") (at 10 5)\n'
                   '    (property "Reference" "TP1" (at 0 0) (layer "F.SilkS"))\n'
                   '    (pad "1" smd rect (at 0 0) (size 0.8 0.8) (layers "F.Cu") (net 4 "TP")))\n'
                 + room
                 + '  (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts") (stroke (width 0.05) (type default)))\n)\n')
    if kind in RULE:
        with open(path[:-10] + '.kicad_dru', 'w', encoding='utf-8') as fh:
            fh.write('(version 1)\n' + RULE[kind].replace(f'{LOW}mm', f'{low}mm') + '\n')
    if kind == SETUP or clearance:
        with open(path[:-10] + '.kicad_pro', 'w', encoding='utf-8') as fh:
            json.dump({'board': {'design_settings': {'rules': {'min_track_width': low} if kind == SETUP else {}}},
                       **({'net_settings': {'classes': [{'name': 'Default', 'clearance': clearance}]}} if clearance else {})}, fh)
    return path


def config(path, pcb, **sizes):
    """a step's config on the board, its rules installed as every engine does it"""
    from kicad_dru import install_layer_clearances
    kw = dict(layers=[F, B], track_width=0.2, clearance=0.2, via_size=0.5, via_drill=0.3, grid_step=0.1)
    cfg = GridRouteConfig(**dict(kw, **sizes))
    quiet(install_layer_clearances, cfg, None, path, pcb)
    return cfg


def seg(x0, y0, x1, y1, w, net=1, layer=F):
    return Segment(x0, y0, x1, y1, w, layer, net)


def least(segs, net=1, layer=None):
    return min((s.width for s in segs if s.net_id == net and layer in (None, s.layer)), default=None)


# ---- the places: each -> [(what it drew, the narrowest of it)]

def width_neck(path, pcb):
    from pcb_modification import neck_wide_segments_grazing_pads
    s = seg(5, 10, 9, 10, 0.5)
    n = quiet(neck_wide_segments_grazing_pads, [{'new_segments': [s]}], pcb, config(path, pcb))
    return [('a wide track beside a pad', s.width, n == 1)]


def terminal_neck(path, pcb):
    from single_ended_routing import _neck_terminal_grazes
    out = []
    # (at a clearance of 0.25 mm the neck would like 0.22, and on copper of 0.15 that ends there no less)
    for what, stub, run in (('a terminal', None, 0.2), ('a terminal on a thinner track of its net', seg(5, 10, 4, 10, 0.15), 0.2),
                            ('a terminal of a run at 0.4 mm', None, 0.4)):
        view = NS(**vars(pcb))
        view.segments = [stub] if stub is not None else []
        s = [seg(5, 10, 9, 10, 0.5)]
        _neck_terminal_grazes(s, [(5.0, 10.0)], view, 1, config(path, pcb, clearance=0.25, track_width=run))
        out.append((what, least(s), True))
    return out


def launch_test(path, pcb):
    """(the width it answers for: a cell the neck at the minimum does not clear is not offered)"""
    from single_ended_routing import _launch_weld_test
    test = _launch_weld_test(pcb, 1, config(path, pcb, clearance=0.25), GridCoord(0.1), [F, B], frozenset())
    return [('a launch cell between two pads', 0.0 if test(5.3, 10.0, 0) else LOW, True)]


def partner_neck(path, pcb):
    from diff_pair_routing import _neck_pair_partner_grazes
    p, n = [seg(5, 16, 9, 16, 0.4)], [seg(5, 16.5, 9, 16.5, 0.4, net=2)]
    _neck_pair_partner_grazes(p, n, config(path, pcb), pcb)
    return [('a pair\'s member beside its partner', least(p), True)]


def member_neck(path, pcb):
    from diff_pair_routing import _match_member_necks
    p, n = [seg(5, 16, 9, 16, 0.4)], [seg(5, 16.8, 9, 16.8, 0.2, net=2)]
    more = (config(path, pcb),) if _match_member_necks.__code__.co_argcount == 5 else ()
    _match_member_necks(p, n, {0: p[0]}, {0: n[0]}, *more)
    return [('a pair\'s member beside its necked partner', p[0].width, True)]


def prune_neck(path, pcb):
    from pcb_modification import prune_grazing_segments
    # (the middle piece stands 0.35 mm off a pad; the net has another way round, and without the piece the two
    # beside it would only touch: a neck clears it at 0.2)
    mid = seg(9.8, 14.0, 10.0, 14.0, 0.5)
    laid = [seg(6, 14, 9.8, 14, 0.5), mid, seg(10.0, 14.0, 14, 14, 0.5),
            seg(6, 14, 6, 17, 0.5), seg(6, 17, 14, 17, 0.5), seg(14, 17, 14, 14, 0.5)]
    view = NS(**vars(pcb))
    pad = NS(**vars(pcb.pads_by_net[4][0]))
    pad.global_x, pad.global_y, pad.size_x, pad.size_y = 9.9, 14.45, 0.2, 0.2
    ends = [NS(**vars(pcb.pads_by_net[4][0])) for _ in range(2)]
    for q, x in zip(ends, (6.0, 14.0)):
        q.global_x, q.global_y, q.net_id, q.net_name = x, 14.0, 1, 'SIG'
    view.pads_by_net, view.segments, view.vias = {1: ends, 4: [pad]}, list(laid), []
    quiet(prune_grazing_segments, [{'new_segments': laid}], view, {1}, 0.25, config=config(path, pcb, clearance=0.25))
    return [('a grazing piece kept for its joints', mid.width, any(s is mid for s in view.segments))]


def pair_rungs(path, pcb):
    from diff_pair_loop import narrow_pair_rungs, narrowed_pair_config
    cfg = config(path, pcb, layer_widths={F: 0.5, B: 0.5}, reserve_layer_widths=True, diff_pair_gap=0.2)
    pair = NS(p_net_id=1, n_net_id=2)
    rungs = narrow_pair_rungs(cfg, pcb, pair)
    try:
        from diff_pair_loop import pair_width_floors
        floors = {'floors': pair_width_floors(cfg, pcb, pair)}
    except ImportError:
        floors = {}
    drawn = [narrowed_pair_config(cfg, w, **floors).get_track_width(F) for w in rungs]
    return [('a pair narrowed to fit', min(drawn, default=0.0), len(drawn) >= 2)]


def pair_ends(path, pcb):
    """(the legs a pair is joined to its pads by, and a crossover's: at the call's track width)"""
    from diff_pair_routing import _float_path_to_geometry
    cfg = config(path, pcb, layer_widths={F: 0.5, B: 0.5}, reserve_layer_widths=True, diff_pair_gap=0.2)
    segs = quiet(_float_path_to_geometry, [(6.0, 14.0, 0), (9.0, 14.0, 0)], 1, [(5.0, 14.0), (6.0, 14.0)],
                 [(10.0, 14.0), (9.0, 14.0)], cfg, [F, B])[0]
    return [('the ends of a pair', least(segs), len(segs) == 3)]


def tap(path, pcb):
    from plane_pad_tap import tap_pad_with_escalation
    fab_tiers.reset_ledger()
    pad = next(p for p in pcb.pads_by_net[1] if p.component_ref == 'J1')
    got = quiet(tap_pad_with_escalation, pad, F, 1, pcb, config(path, pcb, track_width=0.4), 1.5, 0.5, 0.3)
    said = [r['delivered'] for r in fab_tiers.escalation_summary()['narrowed']
            if r['kind'] == 'track_width' and r['site'] == 'fine-pitch tap']
    return [('a fine-pitch tap, as the run says it', min(said, default=0.0), got is not None)]


def _rungs(path, pcb, fn, layer):
    import net_rescue
    cfg = config(path, pcb, track_width=0.4)
    got = quiet(getattr(net_rescue, fn), cfg, *((0.05, pcb, 1) if fn == '_rescue_rungs' else (pcb, 1)))
    return min(r.get_net_track_width(1, layer) for r in got), bool(got)


def rescue_front(path, pcb):
    return [('the rescue\'s rungs', *_rungs(path, pcb, '_rescue_rungs', F)),
            ('the last rungs of all', *_rungs(path, pcb, '_size_escalation_ladder', F))]


def rescue_back(path, pcb):
    return [('the rescue\'s rungs, on the back', *_rungs(path, pcb, '_rescue_rungs', B)),
            ('the last rungs of all, on the back', *_rungs(path, pcb, '_size_escalation_ladder', B))]


def _joints(pcb):
    """SIG's via 0.02 mm short of a pad of it, and two thin ends of it 0.1 mm apart"""
    view = NS(**vars(pcb))
    pad = NS(**vars(pcb.pads_by_net[4][0]))
    pad.net_id, pad.net_name, pad.global_x, pad.global_y = 1, 'SIG', 10.0, 5.0
    view.pads_by_net = {1: [pad]}
    view.vias = [Via(x=10.67, y=5.0, size=0.5, drill=0.3, layers=[F, B], net_id=1)]
    view.segments = [seg(3, 16, 6, 16, 0.15), seg(6.1, 16, 9, 16, 0.15)]
    return view


def joints(path, pcb):
    from pcb_modification import close_soft_joints
    got = []
    quiet(close_soft_joints, got, _joints(pcb), {1}, config(path, pcb))
    at = {r['cleanup']: least(r['new_segments']) for r in got}
    return [('a via joined to its pad', at.get('via_pad_bridge') or 0.0, True),
            ('two ends joined', at.get('soft_joint_bridge') or 0.0, True)]


def plane_cleanup(path, pcb):
    from pcb_modification import compute_plane_copper_cleanup
    view = _joints(pcb)
    far = NS(**vars(view.pads_by_net[1][0]))
    far.global_x, far.layers = 14.0, [B]
    view.pads_by_net[1].append(far)
    view.segments = [seg(10.67, 5, 14, 5, 0.5, layer=B)]
    delta = quiet(compute_plane_copper_cleanup, view, ['SIG'], 0.2, 0.1, 0.2)
    return [('the plane clean-up\'s joint', least(delta.connectors) or 0.0, True)]


def reused_via(path, pcb):
    from stub_layer_switching import StubInfo, _reuse_nearby_same_net_via
    view = NS(**vars(pcb))
    view.vias = [Via(x=10.3, y=16.0, size=0.5, drill=0.3, layers=[F, B], net_id=1)]
    view.segments = [seg(10, 16, 13, 16, 0.2, layer=B)]
    stub = StubInfo(net_id=1, x=13.0, y=16.0, layer=B, segments=list(view.segments), pad_x=10.0, pad_y=16.0, has_pad_via=False)
    new = []
    done = _reuse_nearby_same_net_via(view, stub, F, config(path, pcb), [], new)
    return [('the connectors to a via used again', least(new, layer=F) or 0.0, done)]


def fanout_rescues(path, pcb):
    """(the width the rescues ask the escape engine for)"""
    import bga_fanout
    from bga_fanout import underpad
    asked = []

    def engine(footprint, pcb_data, grid, layers, **kw):
        asked.append(kw['track_width'])
        return [], [], ['SIG']
    real, underpad.generate_underpad_escape = underpad.generate_underpad_escape, engine
    try:
        kw = dict(track_width=0.4, via_size=0.6, via_drill=0.3, clearance=0.25)
        fp = pcb.footprints['J1']
        near = [dict(x=5.0, y=9.5, size=0.5, drill=0.3, layers=[F, B], net_id=2)]
        quiet(bga_fanout._underpad_shrink_rescue, fp, pcb, None, [F, B], kw, [], list(near), ['SIG'])
        quiet(bga_fanout._underpad_rip_rescue, fp, pcb, None, [F, B], kw, [], list(near), ['SIG'])
    finally:
        underpad.generate_underpad_escape = real
    return [('the fan-out\'s two rescues', min(asked, default=0.0), len(asked) >= 2)]


def ball_drops(path, pcb):
    """(a supply's balls, each dropped to a via beside it by a track on the part's layer: at the call's width)"""
    from bga_fanout import generate_bga_fanout
    at = os.path.join(os.path.dirname(path), f'balls{len(os.listdir(os.path.dirname(path)))}.kicad_pcb')
    text = open(path, encoding='utf-8').read()
    a, b = text.index('  (footprint "t:R"'), text.index('  (footprint "t:P"')
    pads = ''.join(f'    (pad "{"ABCDEF"[r]}{c + 1}" smd circle (at {(c - 2.5) * 0.8:.2f} {(r - 2.5) * 0.8:.2f}) (size 0.4 0.4) '
                   f'(layers "F.Cu") (net {1 if 1 < r < 4 and 0 < c < 5 else 4} "{"SIG" if 1 < r < 4 and 0 < c < 5 else "TP"}"))\n'
                   for r in range(6) for c in range(6))
    with open(at, 'w', encoding='utf-8') as fh:
        fh.write(text[:a] + '  (footprint "t:BGA36" (layer "F.Cu") (at 10 13)\n    (property "Reference" "U1" (at 0 0) (layer "F.SilkS"))\n'
                 + pads + '  )\n' + text[b:])
    if os.path.exists(path[:-10] + '.kicad_dru'):
        with open(path[:-10] + '.kicad_dru', encoding='utf-8') as src, open(at[:-10] + '.kicad_dru', 'w', encoding='utf-8') as dst:
            dst.write(src.read())
    balls = quiet(parse_kicad_pcb, at)
    got = quiet(generate_bga_fanout, balls.footprints['U1'], balls, net_filter=['*', '!SIG', '!TP'], layers=[F, B], track_width=0.15,
                clearance=0.1, via_size=0.35, via_drill=0.2, escape_method='underpad')
    mine = [t['width'] for t in got[0] if t['net_id'] == 1 and t['layer'] == F]
    return [('a supply ball\'s drop', min(mine, default=0.0), len(mine) == 8)]


def rails(path, pcb):
    from rail_widths import widen_rails
    view = NS(**vars(pcb))
    pad = NS(**vars(pcb.pads_by_net[4][0]))
    pad.net_id, pad.net_name, pad.global_x, pad.global_y, pad.size_x, pad.size_y = 1, 'SIG', 10.0, 16.0, 0.8, 0.25
    view.pads_by_net, view.segments, view.vias = {1: [pad]}, [seg(10, 16, 11, 16, 0.15)], []
    cfg = config(path, pcb, track_width=0.15, power_net_widths={1: 0.5})
    got = [p for _s, ps in quiet(widen_rails, view, cfg, {1}, pours=False) for p in ps]
    return [('a rail widened at a small pad', least(got) or 0.0, bool(got))]


ALL = (NET, LAYER, AREA, SETUP)
SIZES = (NET, LAYER, SETUP)          # (a scalar, or a connector, has no place: an area draws them at its minimum at the end)
PLACES = ((width_neck, ALL), (terminal_neck, ALL), (launch_test, ALL), (partner_neck, ALL), (member_neck, ALL), (prune_neck, ALL),
          (pair_rungs, SIZES), (pair_ends, (NET, LAYER)), (tap, SIZES), (rescue_front, SIZES), (rescue_back, (NET, BACK)),
          (joints, ALL), (plane_cleanup, ALL), (reused_via, SIZES), (fanout_rescues, (NET, LAYER, AREA)),
          (ball_drops, (NET, LAYER, AREA)), (rails, SIZES))


def places(td):
    print(f'1. the places, a minimum of {LOW:g} mm set for')
    for kind in (NET, LAYER, BACK, AREA, SETUP):
        path = board(td, 'p' + kind.replace(' ', ''), kind)
        with open(evidence(path), encoding='utf-8'):
            pcb = parse_kicad_pcb(path)
        for policy in (('board',) if kind == SETUP else ('fab', 'board')):
            quiet(fab_tiers.set_escalation_policy, policy, {'track_width': LOW} if kind == SETUP else {})
            for place, kinds in PLACES:
                if kind not in kinds:
                    continue
                try:
                    got = place(path, pcb)
                except Exception as e:                       # noqa: BLE001
                    ok(False, f'{kind}, {policy}: {place.__name__} raised {type(e).__name__}: {e}')
                    continue
                for what, w, ran in got:
                    ok(w >= LOW - 1e-6 and ran, f"{kind}, {policy}: {what} at {w:g}" + ('' if ran else ' (it did nothing)'))


def stays(td):
    print('2. where the minimum does not clear')
    from single_ended_routing import terminal_graze, _neck_terminal_grazes
    from diff_pair_routing import _neck_pair_partner_grazes
    path = board(td, 'stays', LAYER)
    pcb = parse_kicad_pcb(path)
    quiet(fab_tiers.set_escalation_policy, 'board', {})
    cfg = config(path, pcb, clearance=0.25)
    s = [seg(5, 10, 9, 10, 0.5)]
    _neck_terminal_grazes(s, [(5.0, 10.0)], pcb, 1, cfg)
    left = terminal_graze(s, [(5.0, 10.0)], pcb, 1, cfg)
    ok(s[0].width == LOW and left is not None and abs(left[0] - 0.04) < 1e-6,
       f"a terminal stays at {s[0].width:g}, and the graze is there to report: {left and round(left[0], 4)} mm")
    p, n = [seg(5, 16, 9, 16, 0.4)], [seg(5, 16.4, 9, 16.4, 0.4, net=2)]
    _n, hard = _neck_pair_partner_grazes(p, n, cfg, pcb)
    ok(least(p) == LOW and least(n, 2) == LOW and hard, f"a pair's members stay at {least(p):g} / {least(n, 2):g}, and the pair is refused")


# ---- 3. the steps

def step(path, *args, script='route.py'):
    out = os.path.join(os.path.dirname(path), 'out.kicad_pcb')
    r = check([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', script), path, out, *args], accept=True, timeout=600)
    had = {(s.net_id, s.layer, s.start_x, s.start_y, s.end_x, s.end_y) for s in parse_kicad_pcb(path).segments}
    pcb = parse_kicad_pcb(evidence(out, 'the routed board'))
    laid = [s for s in pcb.segments if (s.net_id, s.layer, s.start_x, s.start_y, s.end_x, s.end_y) not in had]
    return laid, pcb, (r.stdout or '') + (r.stderr or '')


def connected(pcb, net=1):
    from check_connected import check_net_connectivity
    return bool(check_net_connectivity(net, [s for s in pcb.segments if s.net_id == net], [v for v in pcb.vias if v.net_id == net],
                                       pcb.pads_by_net[net], [])['connected'])


def widths(segs):
    return dict(sorted(collections.Counter((s.layer, round(s.width, 4)) for s in segs).items()))


def steps(td):
    print('3. the steps, on the boards they write')
    low = 0.35
    for what, kind, side, args in (
            ('a power net\'s wide track beside a pad', NET, F, ('--track-width', '0.2', '--power-nets', 'SIG', '--power-nets-widths', '0.4')),
            ('a terminal, and the lap that asks an open net again', LAYER, F, ('--track-width', '0.4', '--escalation', 'board')),
            ('...with a power net', LAYER, F, ('--track-width', '0.2', '--power-nets', 'SIG', '--power-nets-widths', '0.4', '--escalation', 'board')),
            ('the rescue on the back', BACK, B, ('--track-width', '0.4')),
            ('a rule area', AREA, F, ('--track-width', '0.2', '--power-nets', 'SIG', '--power-nets-widths', '0.4')),
            ('Board Setup, a promise under --escalation board', SETUP, F, ('--track-width', '0.4', '--escalation', 'board'))):
        # (0.35 mm of copper there leaves 0.175 mm: the run's 0.2 is to be narrowed, which the board's own class allows)
        path = board(td, re.sub('[^a-z]', '', what.lower()), kind, side, low, high=0.3, clearance=0.1 if 'board' in args else None, shut=kind == BACK)
        laid, pcb, log = step(path, '--nets', 'SIG', '--clearance', '0.2', *args)
        at = [s for s in laid if s.net_id == 1 and (kind not in (LAYER, BACK) or s.layer == (F if kind == LAYER else B))]
        ok(at and least(at) >= low - 1e-6 and connected(pcb), f"{what}: {widths(at)}")
    # a pair: its layer widths solved for an impedance, a rule of the layer above them and above the call's own track
    import test_1742_pair_narrowed_to_fit as t1742
    t1742._board(td)
    path = os.path.join(td, 'cc.kicad_pcb')
    with open(path, encoding='utf-8') as fh:      # (a ground, for whose vias beside a pair's own room is kept: without one the pair fits at the rule's width)
        text = fh.read().rstrip()
    x0, y0, x1, y1 = parse_kicad_pcb(path).board_info.board_bounds
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text[:-1] + f'(footprint "t:G1" (layer "B.Cu") (at {x1 - 1} {y1 - 1}) (property "Reference" "G1" (at 0 -2) (layer "B.SilkS"))\n'
                 f' (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "B.Cu" "B.Mask") (net "GND")))\n)\n')
    nets = {i for i, n in parse_kicad_pcb(path).nets.items() if n.name.startswith('DPA')}
    for what, rule, low_, on, more in (('a pair narrowed to fit, on the front alone', LAYER, 0.3, (F,), ('--escalation', 'board')),
                                       ('a pair narrowed to fit', LAYER, 0.3, (F, B), ('--escalation', 'board')),
                                       ('a pair whose impedance asks for less than the rule', LAYER, 0.45, (F, B), ())):
        with open(os.path.join(td, 'cc.kicad_dru'), 'w', encoding='utf-8') as fh:
            fh.write('(version 1)\n' + RULE[rule].replace(f'{LOW}mm', f'{low_}mm') + '\n')
        laid, pcb, log = step(path, '--nets', 'DPA_*', '--impedance', '80', '--track-width', '0.25', '--diff-pair-gap', '0.25',
                              '--clearance', '0.25', '--via-size', '0.6', '--via-drill', '0.3', '--layers', *on, *more, script='route_diff.py')
        at = [s for s in laid if s.net_id in nets and s.layer == F]
        ok(at and min(s.width for s in at) >= low_ - 1e-6, f"{what}: {widths(at)}")
        said = json.loads(re.findall(r'^JSON_SUMMARY: (.*)$', log, re.M)[-1])['pair_reports'][0]
        if more and B in on:
            ok(said.get('outcome') == 'coupled' and 'as two lines side by side' in log and log.index('No coupled route at any width') < log.index('TWO LINES SIDE BY SIDE'),
               f"...its two lines side by side, once every narrower pair was tried: {said.get('outcome')}")
        elif more:     # (it fits only below the rule: laid singly, and the run says which rule it is)
            said = said.get('width_held')
            ok(said == [{'layers': [F], 'min': low_, 'rule': 'w'}]
               and re.search(r"DPA_P  \(.*F.Cu no narrower than 0.3 mm by .kicad_dru rule 'w'.*connected\)", log),
               f'...and why it is not coupled: {said}')
    # what a step lays below a rule all the same is named: a track of the input, moved or joined to, keeps its width
    from design_rules import DesignRules
    path = board(td, 'named', LAYER)
    pcb = parse_kicad_pcb(path)
    rows = getattr(DesignRules.from_project(pcb, path), 'track_width_grade', lambda *_a: [])(
        [seg(2, 2, 5, 2, 0.2), seg(5, 2, 7, 2, 0.25), seg(2, 3, 5, 3, 0.4), seg(2, 4, 5, 4, 0.2, layer=B)], pcb)
    ok([(r['rule'], r['net'], r['layer'], r['narrowest'], r['tracks'], r['length_mm']) for r in rows] == [('w', 'SIG', F, 0.2, 2, 5.0)],
       f'a track below the rule is named by the step: {rows}')


def soft_minimum(td):
    print('4. a Board Setup minimum that holds nothing')
    path = board(td, 'soft', SETUP)
    pcb = parse_kicad_pcb(path)
    asked = fab_tiers.drop_stale_board_floors
    for what, policy, floors in (('the default policy', 'fab', {'track_width': LOW}),
                                 ('one the run\'s own track is below', 'board', quiet(asked, {'track_width': LOW}, {'track_width': 0.2}))):
        quiet(fab_tiers.set_escalation_policy, policy, floors)
        (_n, w, _r), = width_neck(path, pcb)
        ok(abs(w - 0.2) < 1e-9, f"{what}: a wide track is necked to the run's {w:g}")


def last_rule(td):
    print('5. a net\'s rule and an area\'s: the last one in the file')
    small = RULE[AREA].replace('(rule w', '(rule area').replace(f'{LOW}mm', '0.15mm')
    for what, rules, w in (('the area\'s, for less', (RULE[NET], small), 0.2), ('the net\'s, for more', (small, RULE[NET]), LOW)):
        path = board(td, 'last' + str(w)[2:], AREA)
        with open(path[:-10] + '.kicad_dru', 'w', encoding='utf-8') as fh:
            fh.write('(version 1)\n' + '\n'.join(rules) + '\n')
        quiet(fab_tiers.set_escalation_policy, 'fab', {})
        (_n, got, _r), = width_neck(path, parse_kicad_pcb(path))
        ok(abs(got - w) < 1e-9, f"{what}: a wide track is necked to {got:g}")


def no_rule(td):
    print('6. no rule')
    path = board(td, 'plain')
    pcb = parse_kicad_pcb(path)
    quiet(fab_tiers.set_escalation_policy, 'fab', {})
    (_a, w, _r), = width_neck(path, pcb)
    s = terminal_neck(path, pcb)
    ok(abs(w - 0.2) < 1e-9 and all(abs(x - 0.2198) < 1e-9 for _n, x, _r2 in s), f'necked as before: {w:g}, {[x for _n, x, _r2 in s]}')
    cfg = config(path, pcb, net_track_widths={1: 0.17}, power_net_widths={2: 0.4}, net_layer_widths={3: {F: 0.12}})
    ok([cfg.get_net_track_width(n, l) for n in (1, 2, 3, 4) for l in (F, B)] == [0.17, 0.17, 0.4, 0.4, 0.12, 0.2, 0.2, 0.2],
       'every width as asked for')
    # (widths that differ by layer are the run's own, an impedance's: they are no rule for the rescue)
    import net_rescue
    from diff_pair_loop import narrow_pair_rungs, narrowed_pair_config
    cfg = config(path, pcb, track_width=0.4, layer_widths={F: 0.5, B: 0.3}, reserve_layer_widths=True, diff_pair_gap=0.2)
    rungs = quiet(net_rescue._rescue_rungs, cfg, 0.05, pcb, 1)[1:]
    ok(rungs and {(r.track_width, str(r.layer_widths)) for r in rungs} == {(0.127, '{}')},
       f"the rescue goes to the fab floor on every layer: {sorted({r.track_width for r in rungs})}")
    last = [[round(r.get_net_track_width(1, l), 4) for l in (F, B)] for r in quiet(net_rescue._size_escalation_ladder, cfg, pcb, 1)]
    ok(last and all(a == b for a, b in last), f'and so do the last rungs of all: {last}')
    rungs = narrow_pair_rungs(cfg, pcb, NS(p_net_id=1, n_net_id=2))
    drawn = [narrowed_pair_config(cfg, w).layer_widths for w in rungs]
    ok(rungs[-1] == 0.127 and drawn == [{F: w, B: min(w, 0.3)} for w in rungs], f'a pair narrows to it a grid step at a time: {rungs}')


def of_the_runs_width(td):
    print('7. an area that asks for just what the run draws')
    import net_rescue
    from area_clearance import raise_tracks, width_shortfall_census
    from plane_pad_tap import fine_tap_configs
    path = board(td, 'same', AREA, low=0.4)
    pcb = parse_kicad_pcb(path)
    quiet(fab_tiers.set_escalation_policy, 'fab', {})
    cfg = config(path, pcb, track_width=0.4)
    for what, rungs in (('the rescue', quiet(net_rescue._rescue_rungs, cfg, 0.05, pcb, 1)),
                        ('the last rungs of all', quiet(net_rescue._size_escalation_ladder, cfg, pcb, 1)),
                        ('a fine-pitch tap', quiet(lambda: list(fine_tap_configs(cfg, pcb.pads_by_net[1][0], pcb, F))))):
        narrow, drawn = [r for r in rungs if r.track_width < 0.4 - 1e-9], []
        for r in narrow:
            s = [seg(5, 16, 9, 16, r.track_width)]
            raise_tracks(s, r, 1)
            drawn.append(least(s))
        ok(narrow and all(abs(w - 0.4) < 1e-9 for w in drawn), f"{what}: asked for {[round(r.track_width, 4) for r in narrow]}, drawn at {drawn}")
    path = board(td, 'same back', AREA, B, low=0.4, high=0.3)
    with open(path, encoding='utf-8') as fh:       # (the front shut beside it: nothing goes round by it)
        text = fh.read()
    zone = text[text.index('  (zone '):text.index('  (gr_rect ')]
    front = zone.replace('"F.Cu" "B.Cu"', '"F.Cu"').replace('"ROOM"', '"SHUT"').replace('(tracks allowed) (vias allowed)', '(tracks not_allowed) (vias not_allowed)')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text.replace(zone, zone + front))
    laid, routed, log = step(path, '--nets', 'SIG', '--clearance', '0.2', '--track-width', '0.4')
    ok(laid and least(laid) >= 0.4 - 1e-6 and connected(routed) and 'rescued a gap' in log, f'a gap the step rescues: {widths(laid)}')
    rows = width_shortfall_census([seg(2, 2, 5, 2, 0.2), seg(2, 3, 5, 3, 0.4)], cfg.area_clearance, lambda n: pcb.nets[n].name)
    ok([(r['rule'], r['net'], r['width_mm'], r['min_mm'], r['count']) for r in rows] == [('w', 'SIG', 0.2, 0.4, 1)], f'a track below it is counted: {rows}')


def main():
    prev = fab_tiers.get_escalation_policy()
    try:
        with tempfile.TemporaryDirectory() as td:
            for part in (places, stays, steps, soft_minimum, last_rule, no_rule, of_the_runs_width):
                part(td)
    finally:
        quiet(fab_tiers.set_escalation_policy, *prev)
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
