#!/usr/bin/env python3
"""Blocking-obstacle attribution must distinguish rippable track from static pad.

The defect this guards (test-board run 5, journal [9]/[10] and the audit's item
2): the stuck-probe diagnostic merged segment, via and pad blocking into one
count per net, so a net whose only remaining blocking copper was its unrippable
PAD kept being cited after its tracks were ripped (GPIO7's residue), and the
decisive 1-3 cell track wall ranked under large-perimeter bystanders. Now
_identify_blocking_obstacles reports (name, total, track_count, pad_count), the
print says which kind blocks, and the TRACK owners are stashed on
pcb_data._stuck_wall_blame for the net's own phase-3 rip cascade, where
validator-named blockers sort ahead of every frontier-inferred tier.
"""
import io
import os
import sys
from contextlib import redirect_stdout

_TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(_TESTS)
# #522 moved the engine modules out of the repo root into py_router/ (and the
# placement family into py_placer/, the leaf tools into py_tools/).
for p in (ROOT, _TESTS, os.path.join(ROOT, 'py_router'),
          os.path.join(ROOT, 'py_placer'), os.path.join(ROOT, 'py_tools')):
    if p not in sys.path:
        sys.path.insert(0, p)

from synth import make_pad, make_seg, make_net, make_pcb  # noqa: E402
from kicad_parser import Footprint  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
import single_ended_routing as ser  # noqa: E402
from routing_config import GridCoord  # noqa: E402


def _pcb():
    # Net 1 is being routed; net 2 owns a track through the wall zone; net 3
    # owns only a PAD there.
    track = make_seg(4.8, 4.0, 4.8, 6.0, net_id=2)
    pad3 = make_pad(net_id=3, x=5.2, y=5.0, ref='U9', num='1', net_name='PADNET')
    fp = Footprint(reference='U9', footprint_name='t:t', x=5.2, y=5.0,
                   rotation=0.0, layer='F.Cu', pads=[pad3])
    return make_pcb(nets={1: make_net(1, 'ME'), 2: make_net(2, 'TRACKNET'),
                          3: make_net(3, 'PADNET')},
                    segments=[track],
                    footprints={'U9': fp},
                    pads_by_net={3: [pad3]})


def test_kind_split_and_blame_stash():
    pcb = _pcb()
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.1,
                          track_width=0.2, clearance=0.2)
    coord = GridCoord(cfg.grid_step)
    gx, gy = coord.to_grid(5.0, 5.0)
    blocked = [(gx, gy, 0)]
    out = ser._identify_blocking_obstacles(blocked, pcb, cfg, current_net_id=1)
    assert 2 in out and 3 in out, f"expected both blockers, got {out}"
    n2, tot2, tc2, pc2 = out[2]
    n3, tot3, tc3, pc3 = out[3]
    assert (n2, pc2) == ('TRACKNET', 0) and tc2 > 0, out[2]
    assert (n3, tc3) == ('PADNET', 0) and pc3 > 0, out[3]
    print(f"  PASS: kinds split (TRACKNET {tc2} track / PADNET {pc3} pad)")


def test_own_pad_footprint_copper_not_named_for_its_own_net():
    # #908: a net tie's net-0 copper touching its own pad is lifted from the
    # obstacle map for that pad's net, so the diagnostic must not name it as
    # that net's blocker (moteus_c1 NT5: "net_0(4 track)" on a start cell the
    # bridge did not block). For any other net it still blocks and is named.
    pad = make_pad(net_id=1, x=5.0, y=5.0, ref='NT9', num='1', net_name='ME',
                   size_x=0.25, size_y=0.25, shape='circle')
    bridge = make_seg(5.0, 5.0, 5.0, 5.4, net_id=0, graphic=True,
                      owner_ref='NT9')
    fp = Footprint(reference='NT9', footprint_name='t:t', x=5.0, y=5.0,
                   rotation=0.0, layer='F.Cu', pads=[pad],
                   net_tie_groups=[['1', '2']])
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.1,
                          track_width=0.2, clearance=0.2)
    gx, gy = GridCoord(cfg.grid_step).to_grid(5.1, 5.2)
    from blocking_analysis import analyze_static_blockers
    for net, named in ((1, False), (4, True)):
        pcb = make_pcb(nets={1: make_net(1, 'ME'), 4: make_net(4, 'OTHER')},
                       segments=[bridge], footprints={'NT9': fp},
                       pads_by_net={1: [pad]})
        # The octolinear post-passes leave the foreign-segment cache None;
        # the diagnostic must not depend on it.
        pcb._foreign_seg_arr_cache = None
        out = ser._identify_blocking_obstacles([(gx, gy, 0)], pcb, cfg,
                                               current_net_id=net)
        assert (0 in out) is named, (net, out)
        # The `Static blockers: ... pre-existing tracks:` line, same rule.
        static = analyze_static_blockers([(gx, gy, 0)], pcb, cfg,
                                         nets_to_route={net},
                                         stalled_net_id=net)
        assert bool(static['tracks']) is named, (net, static)
    print("  PASS: own-pad footprint copper named for foreign nets only")


class _FakeObstacles:
    def is_blocked(self, x, y, layer):
        return True  # everything walled: the printer must attribute all 8


def test_printer_stashes_track_blame_only():
    pcb = _pcb()
    cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.1,
                          track_width=0.2, clearance=0.2)
    buf = io.StringIO()
    with redirect_stdout(buf):
        from routing_config import GridCoord as _GC
        _gx, _gy = _GC(cfg.grid_step).to_grid(5.0, 5.0)
        ser._diagnose_blocked_start(
            _FakeObstacles(), [(_gx, _gy, 0)], 'probe',
            pcb_data=pcb, config=cfg, current_net_id=1)
    text = buf.getvalue()
    assert 'track' in text and 'pad' in text, f"kinds absent from print:\n{text}"
    # The diagnostic must NOT feed the rip cascade. 1a903195 stashed the track
    # owners on pcb_data._stuck_wall_blame, which phase-3 consumed as
    # validator-named blockers -- and those "sort ahead of every
    # frontier-inferred tier", so a DIAGNOSTIC pass silently became an input to
    # rip VICTIM SELECTION. Measured cost on neo6502: 8 disconnected nets
    # against main's 0, with the final --rip-existing-nets '*' repairing none
    # of them; across sets 1-5 removing it went DRC 27 -> 21 and incomplete
    # nets 125 -> 114. The kind split above is kept (a pad is not a rip
    # candidate and the merged count hid that); only the feed is gone.
    blame = getattr(pcb, '_stuck_wall_blame', None)
    assert not blame, \
        f"the stuck-probe diagnostic must not feed the rip cascade, got {blame}"
    print("  PASS: print names kinds; diagnostic does NOT feed the rip cascade")


if __name__ == '__main__':
    test_kind_split_and_blame_stash()
    test_printer_stashes_track_blame_only()
    test_own_pad_footprint_copper_not_named_for_its_own_net()
