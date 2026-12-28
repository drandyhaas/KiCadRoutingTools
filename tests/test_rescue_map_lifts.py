#!/usr/bin/env python3
"""What does not bind a net is open to it in the rescue's map (net_rescue._pristine_rescue_map).

  python3 tests/test_rescue_map_lifts.py

The rescue makes a map of a window for one net and takes off it, afterwards, the copper that does not bind that net: the pad its own is
tied to, what its part draws round its pad, the pad of another part that its own lies on. Only what a map counts can be taken off. Held as
bits once, it shut every tied net in at its own pad, and a net whose own via is smaller than the run's was held to the run's.

1. A sense pad on the edge of a shunt's pad, tied to it: the rescue joins its net at the run's own sizes; its map is open on the sense pad
   and past the shunt's edge within that pad's span, shut beside the shunt and on it; to another net it is shut all over.
2. A pad under the tab its part draws: open to its net, shut to another.
3. A pad on another part's pad: open to its net on that pad, shut on that part's other pad; to another net shut on both.
4. A net whose own via is smaller than the run's, both its pads in a channel that takes the small via alone: the map has room for its via
   in the channel and none for the run's, and the rescue joins it with its own via, no size given up.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'tests'), os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]

import net_rescue as NR                                                                         # noqa: E402
from kicad_parser import parse_kicad_pcb                                                        # noqa: E402
from obstacle_cache import rung_for_net                                                         # noqa: E402
from plane_pad_tap import make_local_window                                                     # noqa: E402
from routing_config import GridCoord, GridRouteConfig                                           # noqa: E402
from test_1728_net_tie_corridor_waiver import write_board as tie_board                          # noqa: E402
from test_pad_on_a_foreign_pad import write as pads_board                                       # noqa: E402

BAD, N = [], [0]
CHANNEL = """(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))
(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))
(net 0 "") (net 1 "N") (net 2 "W")
(footprint "t:A" (layer "F.Cu") (at 10 10) (property "Reference" "A" (at 0 -3 0) (layer "F.SilkS"))
  (pad "1" smd rect (at 0 0) (size 0.3 0.3) (layers "F.Cu") (net 1 "N")))
(footprint "t:B" (layer "B.Cu") (at 14 10) (property "Reference" "B" (at 0 -3 0) (layer "B.SilkS"))
  (pad "1" smd rect (at 0 0) (size 0.3 0.3) (layers "B.Cu") (net 1 "N")))
%s
(gr_rect (start 0 0) (end 24 20) (layer "Edge.Cuts") (stroke (width 0.1) (type solid))))
""" % '\n'.join(f'(segment (start 0.5 {y}) (end 23.5 {y}) (width 0.2) (layer "{layer}") (net 2) (uuid "0000{i:08d}"))'
                for i, (y, layer) in enumerate((y, layer) for y in (9.55, 10.45) for layer in ('F.Cu', 'B.Cu')))


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail else ''))


def quiet(f, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return f(*a, **k)


def net_of(pcb, name):
    return next(i for i, n in pcb.nets.items() if n.name == name)


def shut(pcb, net, cfg, points):
    """which of `points` the rescue's map of a window round the first shuts to the net on the front"""
    window = make_local_window(pcb, *points[0], 4.0)
    m = quiet(NR._pristine_rescue_map, window, pcb, cfg, net, {}, ('win', *points[0], 4.0))
    at = GridCoord(cfg.grid_step).to_grid
    return m, [m.is_blocked(*at(x, y), 0) for x, y in points]


def rescued(pcb, net, cfg):
    a, b = pcb.pads_by_net[net]
    gap = (((a.global_x - b.global_x) ** 2 + (a.global_y - b.global_y) ** 2) ** 0.5, a.global_x, a.global_y, b.global_x, b.global_y)
    return quiet(NR._attempt_edge, pcb, net, gap, cfg, {})


def as_asked(used, cfg):
    return used is not None and (used.track_width, used.clearance) == (cfg.track_width, cfg.clearance)


def main():
    cfg = GridRouteConfig(grid_step=0.05, clearance=0.1, track_width=0.1, via_size=0.45, via_drill=0.2, layers=['F.Cu', 'B.Cu'])
    with tempfile.TemporaryDirectory() as tmp:
        tie, pads = parse_kicad_pcb(quiet(tie_board, tmp)), quiet(parse_kicad_pcb, pads_board(tmp, 'pads'))
        with open(os.path.join(tmp, 'channel.kicad_pcb'), 'w', encoding='utf-8', newline='\n') as f:
            f.write(CHANNEL)
        channel = parse_kicad_pcb(f.name)
    tab = quiet(parse_kicad_pcb, os.path.join(ROOT, 'kicad_files', 'esp_prog.kicad_pcb'))

    way, used = rescued(tie, net_of(tie, 'SENSE'), cfg)
    check('1. the net of a pad tied to a shunt\'s is joined, at the run\'s sizes', way is not None and as_asked(used, cfg))
    places = [(10.0, 10.0), (10.0, 9.85), (9.45, 10.4), (10.0, 10.4)]       # (the sense pad; past the edge; beside the shunt; on it)
    got = shut(tie, net_of(tie, 'SENSE'), cfg, places)[1]
    check('1. its map is open at the tie and there alone', got == [False, False, True, True], got)
    check('1. and shut all over to another net', all(shut(tie, 0, cfg, places)[1]))

    pad = next(p for p in tab.footprints['U2'].pads if p.pad_number == '2')
    other = next(n for n in tab.pads_by_net if n and n != pad.net_id)
    spot = [(pad.global_x, pad.global_y)]
    got = shut(tab, pad.net_id, cfg, spot)[1], shut(tab, other, cfg, spot)[1]
    check('2. a pad under its part\'s tab is open to its own net alone', got == ([False], [True]), got)

    places = [(10.0, 10.0), (14.0, 10.0)]                                   # (the pad ours lies on; that part's other)
    got = shut(pads, net_of(pads, 'LINE'), cfg, places)[1], shut(pads, net_of(pads, 'SIG'), cfg, places)[1]
    check('3. a pad on another part\'s pad is open to its net there alone', got == ([False, True], [True, True]), got)

    net = net_of(channel, 'N')
    small = GridRouteConfig(grid_step=0.05, clearance=0.1, track_width=0.1, via_size=0.6, via_drill=0.3, layers=['F.Cu', 'B.Cu'],
                            net_via_sizes={net: (0.4, 0.2)})
    m = shut(channel, net, small, [(12.0, 10.0)])[0]
    x, y = GridCoord(small.grid_step).to_grid(12.0, 10.0)
    rung = rung_for_net(small, channel, net)
    got = m.is_via_blocked_rung(x, y, 0), rung > 0, m.is_via_blocked_rung(x, y, rung)
    check('4. where a net\'s own via fits and the run\'s does not there is room for it', got == (True, True, False), got)
    way, used = rescued(channel, net, small)
    vias = [(v.size, v.drill) for v in way['new_vias']] if way else None
    check('4. and it is joined by it, no size given up', vias == [(0.4, 0.2)] and as_asked(used, small), vias)
    print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
