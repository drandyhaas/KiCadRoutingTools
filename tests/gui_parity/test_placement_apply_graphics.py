#!/usr/bin/env python3
"""Placement tab Apply (Place + Route) lays TRACKS, never the result board's
copper GRAPHICS.

The parser puts copper graphics into `pcb.segments` as `graphic=True`
(#337 board `gr_*`, #908 footprint `fp_*` -- pad outlines, tabs, antennas).
`PlacementTab._apply_copper` replaces the live board's tracks with the
result's segments, and it used to add every one of them as a PCB_TRACK: each
graphic became a net-0 track over its own footprint's pads (KiCad DRC flags
it) on top of the graphic the live board still draws.

Through the REAL method on a real pcbnew board (ulx3s, whose RP1/RP3 draw
B.Cu polygons): the tracks added are exactly the non-graphic segments, the
fixture carries graphics (asserted, so the gate cannot go vacuous), and no
added track sits on a graphic's endpoints.

Needs pcbnew; re-execs into KiCad's python automatically. Does not
self-skip: a gate that exits 0 without running reports what it guards as
checked.

    python3 tests/gui_parity/test_placement_apply_graphics.py
"""
import os
import sys

from under_kicad import under_kicad

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, REPO)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, os.path.join(REPO, 'py_tools'))

BOARD = os.path.join(REPO, 'kicad_files', 'ulx3s.kicad_pcb')


def run():
    import pcbnew
    import wx
    from kicad_parser import parse_kicad_pcb
    from kicad_routing_plugin.placement_gui import PlacementTab

    app = wx.App(False)  # noqa: F841  (before any wx object)
    wx.Log.SetActiveTarget(wx.LogStderr())
    failures = []

    def check(label, ok, detail=""):
        print(f"  [{'ok' if ok else 'FAIL'}] {label}" + (f" ({detail})" if detail else ""))
        if not ok:
            failures.append(label)

    result = parse_kicad_pcb(BOARD)
    # ulx3s ships unrouted, so add two real tracks: the method must still lay
    # those (no in-repo board carries both tracks and copper graphics).
    from kicad_parser import Segment
    net_id = next(nid for nid, n in result.nets.items() if nid and n.name)
    x0, y0 = result.board_info.board_bounds[:2]
    result.segments += [
        Segment(start_x=x0 + 5, start_y=y0 + 5, end_x=x0 + 8, end_y=y0 + 5,
                width=0.2, layer='F.Cu', net_id=net_id),
        Segment(start_x=x0 + 8, start_y=y0 + 5, end_x=x0 + 8, end_y=y0 + 9,
                width=0.2, layer='B.Cu', net_id=net_id)]
    graphics = [s for s in result.segments if getattr(s, 'graphic', False)]
    tracks = [s for s in result.segments if not getattr(s, 'graphic', False)]
    check("fixture carries copper graphics and tracks", graphics and tracks,
          f"{len(graphics)} graphic, {len(tracks)} track segments")

    board = pcbnew.LoadBoard(BOARD)      # in memory only; never saved
    added, _vias = PlacementTab._apply_copper(None, board, result, pcbnew)
    check("tracks added == non-graphic segments", added == len(tracks),
          f"added {added}, tracks {len(tracks)}, all {len(result.segments)}")

    live = [t for t in board.GetTracks() if t.GetClass() == 'PCB_TRACK']
    check("live board tracks == non-graphic segments", len(live) == len(tracks),
          f"{len(live)} vs {len(tracks)}")

    def key(x0, y0, x1, y1):
        a = (round(x0, 4), round(y0, 4))
        b = (round(x1, 4), round(y1, 4))
        return (a, b) if a <= b else (b, a)
    graphic_keys = {key(s.start_x, s.start_y, s.end_x, s.end_y) for s in graphics}
    track_keys = {key(s.start_x, s.start_y, s.end_x, s.end_y) for s in tracks}
    on_graphic = [t for t in live
                  if key(pcbnew.ToMM(t.GetStart().x), pcbnew.ToMM(t.GetStart().y),
                         pcbnew.ToMM(t.GetEnd().x), pcbnew.ToMM(t.GetEnd().y))
                  in graphic_keys - track_keys]
    check("no track laid on a graphic's endpoints", not on_graphic,
          f"{len(on_graphic)} found")

    if failures:
        print(f"\nVERDICT: FAIL ({len(failures)}): " + "; ".join(failures))
        return 1
    print("\nVERDICT: placement Apply lays tracks only")
    return 0


def main():
    under_kicad(__file__, missing=2)
    sys.exit(run())


if __name__ == '__main__':
    main()
