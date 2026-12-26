#!/usr/bin/env python3
"""IPC DRC-settings write-back edits the sibling .kicad_pro (issue #160).

kipy has no setter for design settings / net classes / severities, so the IPC
plugin loosens the open project's DRC floors by editing the .kicad_pro on disk
(the CLI's file path) rather than the live in-memory project. This exercises the
adapter helper end-to-end with the IPC board-path lookup stubbed, so no running
KiCad is needed.

    python3 tests/test_ipc_drc_writeback.py
"""
import os
import sys
import json
import shutil
import tempfile

_REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, _REPO)
# #522: the engine modules the adapter imports (fix_kicad_drc_settings,
# kicad_parser, ...) live under py_router/ now.
sys.path.insert(0, os.path.join(_REPO, 'py_router'))

import kicad_ipc_adapter as adapter

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BOARD = os.path.join(REPO, "kicad_files", "routed_output.kicad_pcb")


def test_writeback_loosens_project():
    tmp = tempfile.mkdtemp()
    try:
        pcb = os.path.join(tmp, "b.kicad_pcb")
        shutil.copyfile(BOARD, pcb)
        # Stub the IPC path lookup so the helper runs without KiCad.
        adapter.get_board_full_path = lambda *a, **k: pcb

        out = adapter.write_drc_settings_to_project(
            board=None, clearance=0.1, hole_to_hole=0.2, edge_clearance=0.2,
            track_width=0.1, via_diameter=0.4, via_drill=0.2,
            keep_thermal=False, diff_pair_gap=0.1, diff_pair_width=0.1)
        assert out and os.path.isfile(out), out
        proj = json.load(open(out))
        rules = proj["board"]["design_settings"]["rules"]
        assert rules["min_clearance"] == 0.1, rules
        assert rules["min_track_width"] == 0.1, rules
        dflt = next(c for c in proj["net_settings"]["classes"]
                    if c.get("name") == "Default")
        # #842 (came in with the main sync): a routing step writes ONLY
        # `clearance` onto the class. track_width / via_* / diff_pair_* are
        # DRAW DEFAULTS, and lowering them was the ratchet that walked a
        # board's stock geometry down one terminal segment at a time. The
        # gap/width kwargs above are still accepted for signature
        # compatibility and deliberately ignored, so the stock 0.25 must
        # survive -- asserted rather than dropped, so this stays a change
        # detector for the ratchet in BOTH directions.
        assert dflt["clearance"] == 0.1, dflt
        assert dflt["diff_pair_gap"] == 0.25, (
            "the #842 ratchet is back: a routing step lowered the Default "
            "class's diff_pair_gap, which is a draw default, not a floor: "
            f"{dflt}")
        print("PASS writeback_loosens_project")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def test_writeback_covers_copper_not_yet_saved():
    """The open board has a via and a track finer than the step asked for (a
    net rescued with them); its file, saved before the step, has not. The
    minimums must cover the board KiCad holds, or it reports both."""
    from kicad_writer import add_tracks_and_vias_to_pcb
    tmp = tempfile.mkdtemp()
    real = adapter.save_board_snapshot
    try:
        pcb = os.path.join(tmp, "b.kicad_pcb")
        shutil.copyfile(BOARD, pcb)
        adapter.get_board_full_path = lambda *a, **k: pcb
        adapter.save_board_snapshot = lambda path, *a, **k: add_tracks_and_vias_to_pcb(
            pcb, path, [{'start': (1, 1), 'end': (2, 1), 'width': 0.07, 'layer': 'F.Cu', 'net_id': 1}],
            [{'x': 1, 'y': 1, 'size': 0.25, 'drill': 0.15, 'layers': ['F.Cu', 'B.Cu'], 'net_id': 1}])
        tempfile.tempdir = tmp
        out = adapter.write_drc_settings_to_project(
            board=None, clearance=0.1, track_width=0.1, via_diameter=0.45, via_drill=0.2)
        rules = json.load(open(out))["board"]["design_settings"]["rules"]
        got = [rules.get(k) for k in ("min_track_width", "min_via_diameter", "min_through_hole_diameter")]
        assert got == [0.07, 0.25, 0.15], f"the floors do not cover the open board's copper: {got}"
        left = [n for n in os.listdir(tmp) if n.startswith('krt_minima_')]
        assert not left, f"the copy it read is still there: {left}"
        print("PASS writeback_covers_copper_not_yet_saved")
    finally:
        adapter.save_board_snapshot = real
        tempfile.tempdir = None
        shutil.rmtree(tmp, ignore_errors=True)


def test_writeback_no_project_path():
    adapter.get_board_full_path = lambda *a, **k: None
    out = adapter.write_drc_settings_to_project(board=None, clearance=0.1)
    assert out is None  # unsaved board -> nothing to edit, no crash
    print("PASS writeback_no_project_path")


if __name__ == "__main__":
    test_writeback_loosens_project()
    test_writeback_covers_copper_not_yet_saved()
    test_writeback_no_project_path()
    print("\nAll IPC DRC write-back tests passed.")
