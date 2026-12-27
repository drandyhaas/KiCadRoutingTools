#!/usr/bin/env python3
"""
Regression test for issue #165 (relocation fallback): the dense-pad guard
`_fans_fit` and the fan-copper attachment `_attach_fans`.

When a diff pair can't launch on its pads' congested layer, the multipoint
router relocates the terminals to an open inner layer by dropping a through-via
on each pad and growing an inner-layer stub (the "fan"). Two bugs this guards:

  1. `_attach_fans` must put the fan VIAS on a real leg result, because the
     output is written from the per-leg `results` and vias reach the file ONLY
     through a result's new_vias (segment sync doesn't carry vias). A fan via
     left only on the bookkeeping `merged` dict is dropped -> the relocated route
     floats on the inner layer with no via to its surface pad (the tigard
     /USB_D failure: DRC-clean but fully disconnected).

  2. `_fans_fit` rejects a relocation whose per-pad through-vias can't physically
     fit - on a fine-pitch connector (USB-C 0.5mm pad pitch, 0.5mm via) the vias
     collide, so relocating there just trades the blockage for via-via
     violations. The pair should fall through to single-ended instead.

Run:
    python3 tests/test_diff_relocation_fans.py
"""

import contextlib
import io
import os
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(TESTS_DIR)
sys.path.insert(0, ROOT_DIR)
sys.path.insert(0, os.path.join(ROOT_DIR, 'py_router'))  # #522
sys.path.insert(0, os.path.join(ROOT_DIR, 'py_tools'))  # #522

from types import SimpleNamespace

from kicad_parser import Net, Pad, Via, PCBData
from net_keepouts import attach
from routing_config import DiffPairNet, GridRouteConfig
from diff_pair_multipoint import _attach_fans, _fans_fit, _relocate_blocked_terminals

NET = 10


def _via(x, y, size=0.5):
    return Via(x=x, y=y, size=size, drill=0.25, layers=['F.Cu', 'B.Cu'], net_id=NET)


def _pad(x, y):
    return Pad('U1', '1', x, y, 0, 0, 0.3, 0.3, 'rect', ['F.Cu'],
               99, '/OTHER', 0, None, 0.0, None, 0.25, 0.0, None)


def _cfg():
    c = GridRouteConfig()
    c.clearance = 0.1
    c.via_size = 0.5
    c.via_drill = 0.25
    c.layers = ['F.Cu', 'In1.Cu', 'B.Cu']
    return c


def _pcb(pads_by_net):
    return PCBData(footprints={}, nets={}, segments=[], vias=[],
                   board_info=None, pads_by_net=pads_by_net)


def main():
    cfg = _cfg()
    results = []

    def check(name, ok, detail=""):
        results.append((name, ok))
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}{('  ' + detail) if detail else ''}")

    # --- _fans_fit ---
    # 1. USB-C-style 0.5mm pitch: two 0.5mm vias 0.5mm apart -> collide -> NOT fit.
    fans_tight = [(_via(0.0, 0.0), None), (_via(0.0, 0.5), None)]
    pcb = _pcb({})
    check("tight 0.5mm-pitch fan vias rejected",
          not _fans_fit(pcb, fans_tight, [], cfg))

    # 2. Roomy pitch: same vias 2mm apart -> fit.
    fans_roomy = [(_via(0.0, 0.0), None), (_via(0.0, 2.0), None)]
    check("roomy fan vias accepted", _fans_fit(pcb, fans_roomy, [], cfg))

    # 3. A fan via colliding with a FOREIGN pad is rejected...
    near_pad = _pad(0.15, 0.0)  # pad edge ~0 from a via at origin
    pcb_pad = _pcb({99: [near_pad]})
    check("fan via over a foreign pad rejected",
          not _fans_fit(pcb_pad, [(_via(0.0, 0.0), None)], [], cfg))

    # 4. ...but the via legitimately sits on its OWN relocated pad (excluded).
    own_pad = _pad(0.0, 0.0)
    pcb_own = _pcb({99: [own_pad]})
    check("fan via on its own relocated pad allowed",
          _fans_fit(pcb_own, [(_via(0.0, 0.0), None)], [own_pad], cfg))

    # 5. #311: apply_bare_pad_target_via REUSES an existing same-net via (#282)
    #    instead of drilling a new one, recording (None, stub) as the fan entry.
    #    _fans_fit must skip the None via (it once dereferenced .size -> crash)
    #    and still validate the real partner fan via.
    reused_none = [(None, None), (_via(0.0, 2.0), None)]
    try:
        ok = _fans_fit(pcb, reused_none, [], cfg)
    except AttributeError:
        ok = "CRASH"
    check("reused (None) fan via does not crash _fans_fit", ok is True)
    # ...and a colliding partner is still caught even when one entry is reused.
    reused_collide = [(None, None), (_via(0.0, 0.0), None), (_via(0.0, 0.4), None)]
    try:
        bad = _fans_fit(pcb, reused_collide, [], cfg)
    except AttributeError:
        bad = "CRASH"
    check("colliding partner still rejected past a None entry", bad is False)

    # 6. No via where the board allows none: in a rule area that forbids vias, and
    #    on a net a .kicad_dru rule allows none (#865). Neither was asked: a pair
    #    relocated at a jack kept a via in each of its pads, and KiCad flagged both.
    ring = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
    area = {'polygon': ring, 'holes': [], 'layers': {'F.Cu', 'B.Cu'}, 'name': 'ROOM',
            'tracks_allowed': True, 'vias_allowed': False}
    layers = ['F.Cu', 'B.Cu']
    pcb_area = PCBData(footprints={}, nets={NET: Net(NET, 'SIG')}, segments=[], vias=[], pads_by_net={},
                       board_info=SimpleNamespace(keepouts=[area], copper_layers=layers, board_bounds=None))
    check("fan via in a rule area that forbids vias rejected",
          not _fans_fit(pcb_area, [(_via(0.0, 0.0), None)], [], cfg))
    check("...and one beside it accepted", _fans_fit(pcb_area, [(_via(3.0, 0.0), None)], [], cfg))
    pcb_ban = PCBData(footprints={}, nets={NET: Net(NET, 'SIG')}, segments=[], vias=[], pads_by_net={},
                      board_info=SimpleNamespace(keepouts=[], copper_layers=layers, board_bounds=None))
    check("fan via of a net no rule binds accepted", _fans_fit(pcb_ban, [(_via(0.0, 0.0), None)], [], cfg))
    attach(pcb_ban, [dict(area, rule='flat', nets=frozenset({'SIG'}), via_ban=True)])
    check("fan via of a net a rule allows no via rejected",
          not _fans_fit(pcb_ban, [(_via(0.0, 0.0), None)], [], cfg))

    # 7. ...so the terminals of such a pair stay where they are: no layer is
    #    tried, where a free pair boxed in on F.Cu gets a via in each pad.
    def relocated(bound):
        mate = NET + 1
        nets = {NET: Net(NET, 'SIG_P'), mate: Net(mate, 'SIG_N')}
        ends = [tuple(Pad(ref, str(k), x, y, 0, 0, 0.6, 0.6, 'rect', ['F.Cu'], net, nets[net].name, 0, None, 0.0,
                          None, 0.0, 0.0, None) for k, (net, y) in enumerate(((NET, 0.0), (mate, 1.0)), 1))
                for ref, x in (('J1', 0.0), ('J2', 20.0))]
        pcb = PCBData(footprints={}, nets=nets, segments=[], vias=[],
                      pads_by_net={n: [e[k] for e in ends] for k, n in enumerate((NET, mate))},
                      board_info=SimpleNamespace(keepouts=[], copper_layers=cfg.layers, board_bounds=None))
        attach(pcb, [dict(area, rule='flat', nets=frozenset({'SIG_N'}), via_ban=True)] if bound else None)
        boxed = SimpleNamespace(is_blocked=lambda _x, _y, layer: layer == 0)
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            got, fans = _relocate_blocked_terminals(SimpleNamespace(config=cfg, pcb_data=pcb),
                                                    DiffPairNet('SIG', NET, mate), ends, boxed, 'In1.Cu')
        return got == ends, len(fans), len(pcb.vias), said.getvalue().count('Relocat')
    check("a boxed-in pair is relocated, a via in each pad", relocated(False) == (False, 4, 4, 2), str(relocated(False)))
    check("...one with a leg a rule allows no via is not, nor said to be", relocated(True) == (True, 0, 0, 0),
          str(relocated(True)))

    # --- _attach_fans ---
    # Fan copper must land on a real leg result (legs[0]) so the writer emits it.
    via, seg = _via(1.0, 1.0), ('seg-stub',)
    fans = [(via, seg)]
    legs = [{'new_segments': [], 'new_vias': []}]
    merged = {'new_segments': [], 'new_vias': []}
    _attach_fans(merged, fans, legs)
    check("fan via attached to leg result (reaches output)", via in legs[0]['new_vias'])
    check("fan stub attached to leg result", seg in legs[0]['new_segments'])
    check("merged kept consistent for obstacle sync", via in merged['new_vias'])

    # #311: a reused (None) via must NOT be emitted as a new via (it is already
    # committed elsewhere; re-emitting duplicates the hole in the output).
    reused_seg = ('reused-stub',)
    legs2 = [{'new_segments': [], 'new_vias': []}]
    merged2 = {'new_segments': [], 'new_vias': []}
    _attach_fans(merged2, [(None, reused_seg)], legs2)
    check("reused (None) via not emitted to new_vias",
          None not in legs2[0]['new_vias'] and None not in merged2['new_vias'])
    check("reused via's stub still emitted", reused_seg in legs2[0]['new_segments'])

    passed = sum(1 for _, ok in results if ok)
    total = len(results)
    print("\n" + "=" * 60)
    print(f"  {passed}/{total} checks passed")
    print("=" * 60)
    return 0 if passed == total else 1


if __name__ == "__main__":
    sys.exit(main())
