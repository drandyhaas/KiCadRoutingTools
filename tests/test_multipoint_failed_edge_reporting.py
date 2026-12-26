#!/usr/bin/env python3
"""Regression test for issue #189: route.py must NOT report a multipoint
single-ended net as routed (`routed_single`) when one of its MST edges failed
to route, silently leaving pads disconnected.

`routed_single` was built from `net_id in routed_results` -- which a partially
routed multipoint net is, even after a failed MST edge leaves a pad floating --
*before* the authoritative `check_net_connectivity` sweep. So a disconnected net
showed up in BOTH `routed_single` and `failed_multipoint` (a contradiction). It
must appear only in `failed_multipoint` (and the headline `failed` count), never
in `routed_single`.

Repro: a net of three pads, one of them really SHUT IN -- a closed frame of
other copper round it on its own face, a plate of other copper beneath it on
the other. No track and no via can reach it, so the net fails for a reason that
is no fault of the router and stays an example however good the router gets. (A
congested block of a real board stood here twice, until every net of it routed.)

    python3 tests/test_multipoint_failed_edge_reporting.py
"""
import json
import os
import re
import subprocess
import sys
import tempfile

os.environ['KICAD_PLAN_TOGETHER'] = '0'     # (an edge the search leaves open)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _pad(num, x, y, w, h, net, layer="F.Cu"):
    return (f'  (pad "{num}" smd rect (at {x} {y}) (size {w} {h}) '
            f'(layers "{layer}") (net "{net}") (uuid "{net}{num}{x}{y}"))\n')


def _part(ref, x, y, pads):
    return (f' (footprint "t:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y})\n'
            f'  (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))\n'
            + "".join(pads) + " )\n")


#: SHUT joins P1, P2 and the pad in P3's middle. The frame's inner edges stand
#: 0.3 mm off that pad, the plate reaches 0.9 mm past it all round.
BOARD = ("""(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))
 (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (1 "F.Mask" user) (3 "B.Mask" user) (5 "F.SilkS" user) (25 "Edge.Cuts" user))
 (setup (pad_to_mask_clearance 0))
 (gr_rect (start 0 0) (end 30 16) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
"""
         + _part("P1", 4, 8, [_pad(1, 0, 0, 0.6, 0.6, "SHUT"), _pad(2, 0, 2, 0.6, 0.6, "FREE_A"),
                              _pad(3, 0, -2, 0.6, 0.6, "FREE_B")])
         + _part("P2", 12, 8, [_pad(1, 0, 0, 0.6, 0.6, "SHUT"), _pad(2, 0, 2, 0.6, 0.6, "FREE_A"),
                               _pad(3, 0, -2, 0.6, 0.6, "FREE_B")])
         + _part("P3", 22, 8, [_pad(1, 0, 0, 0.6, 0.6, "SHUT"),
                               _pad(2, 0, -0.9, 2.4, 0.6, "FRAME"), _pad(3, 0, 0.9, 2.4, 0.6, "FRAME"),
                               _pad(4, -0.9, 0, 0.6, 2.4, "FRAME"), _pad(5, 0.9, 0, 0.6, 2.4, "FRAME"),
                               _pad(6, 0, 0, 2.4, 2.4, "PLATE", "B.Cu")])
         + ")\n")


def run_route():
    with tempfile.TemporaryDirectory() as td:
        board = os.path.join(td, "shut_in.kicad_pcb")
        with open(board, "w", encoding="utf-8") as fh:
            fh.write(BOARD)
        cmd = [sys.executable, "py_router/route.py", board,
               "--output", os.path.join(td, "out.kicad_pcb"),
               "--nets", "SHUT", "FREE_*",
               "--layers", "F.Cu", "B.Cu",
               "--clearance", "0.1", "--via-size", "0.3",
               "--via-drill", "0.2", "--track-width", "0.1"]
        r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    return r.stdout + r.stderr


def main():
    print("=" * 60)
    print("Issue #189 multipoint failed-edge reporting regression test")
    print("=" * 60)
    txt = run_route()
    checks = []

    m = re.search(r"JSON_SUMMARY:\s*(\{.*\})", txt)
    checks.append(("JSON_SUMMARY line present", m is not None))
    if m:
        s = json.loads(m.group(1))
        routed = set(s.get("routed_single", []))
        failed_mp = {x["net_name"] for x in s.get("failed_multipoint", [])}

        # The whole point: this run must actually exercise a failed MST edge,
        # otherwise the test proves nothing.
        shut = [(x["net_name"], p["component_ref"], p["pad_number"])
                for x in s.get("failed_multipoint", []) for p in x["failed_pads"]]
        checks.append((f"the shut-in pad is what fails, and it alone: {shut}",
                       shut == [("SHUT", "P3", "1")]))
        # ...and some nets must actually ROUTE, or the disjointness check
        # below is vacuous (an empty routed_single is trivially disjoint from
        # anything). Guards against "fixing" this test by making the recipe
        # so hard that nothing routes.
        checks.append(("run also routed some nets (disjointness is not vacuous)",
                       len(routed) > 0))

        # Issue #189: a net with disconnected pads must never be claimed routed.
        overlap = routed & failed_mp
        checks.append(("routed_single is disjoint from failed_multipoint",
                       not overlap))
        if overlap:
            print(f"    contradiction: {sorted(overlap)} reported BOTH routed and failed")

        # Headline accounting must agree: failed >= number of disconnected nets,
        # and routed_single nets are all in the success set.
        checks.append(("failed count >= disconnected multipoint nets",
                       s.get("failed", 0) >= len(failed_mp)))
        checks.append(("successful == len(routed_single)",
                       s.get("successful") == len(routed)))

        # The final grade names each open pad by its number, as the
        # per-net "NOT CONNECTED (so far)" lines do, never `pad ?`.
        unnamed = [(x["net_name"], p["component_ref"])
                   for x in s.get("failed_multipoint", [])
                   for p in x["failed_pads"]
                   if p["component_ref"] != "?" and p["pad_number"] == "?"]
        checks.append(("every failed pad of a part is named by its number",
                       not unnamed
                       and not re.search(r"[^?\s] pad \? at \(", txt)))
        if unnamed:
            print(f"    unnamed: {unnamed[:5]}")

    for name, ok in checks:
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}")
    n_pass = sum(1 for _, ok in checks if ok)
    print(f"\n{n_pass}/{len(checks)} checks passed")
    print("=" * 60)
    return 0 if n_pass == len(checks) and checks else 1


if __name__ == "__main__":
    sys.exit(main())
