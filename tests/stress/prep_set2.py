#!/usr/bin/env python3
"""Normalize + strip routing for ONE board, in a single pcbnew process: the board
as its designer left it, less its tracks, vias and pours.

pcbnew segfaults if you process several boards in one process, so this script
takes exactly one board as argv and is invoked once per board by every
prep_setN.sh. It LoadBoard()s the raw file (normalizing format on save), writes
the routed reference, takes the routing off and writes the unrouted board.

WHAT STAYS is all a router has to know: the outline as drawn (arcs, circles,
rounded corners, beziers, several outlines, the ones inside footprints) wherever
KiCad reads it as closed, the drawings on Margin (KiCad holds copper off them as off
the edge), rule areas, copper graphics, the openings drawn in mask and paste, as
shapes or as zones, what stands on User.1 and User.2 (the guide lines and keep-out
areas our tools read), and the copper layers' types.

AND WHAT IS DRAWN AS ROUTING AND IS NONE, locked: a via of 1 mm drill and more that is
a screw's or a wire's place and no way of its net from layer to layer (`is_screw_hole`),
and a net that is a winding
(`wound_nets`), the coil that steers a satellite.

Only what a person reads goes: silk, fabrication, notes, dimensions, pictures on the
board itself.

A BOARD WITH NO PROJECT BESIDE IT gets the one KiCad makes of it: KiCad 5 and older keep
the net classes and the least sizes in the board file, where no later KiCad writes them.
Up to round 75 such a board (most of set33) was run with no rules at all.

Up to round 71 the sets before set35 were prepared otherwise: the outline redrawn as
straight chains to 0.2 mm, a ring that filled 98% of its rectangle as that rectangle
(a rounded corner square, a notch or a slot filled in), nothing kept of what was drawn
on the board itself but copper, no hole drawn as a via, every copper layer typed
'signal'. A run on a board of that time is not compared with one on a board of now.

Run with KiCad's bundled Python:
  /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 prep_set2.py <src.kicad_pcb> <routed_dst.kicad_pcb> <stripped_dst.kicad_pcb>
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile
import pcbnew
from pathlib import Path

# #795: KiCad's own __iter__ for GetTracks()/GetDrawings() calls the py2
# `SwigPyIterator.next()`, which a current SWIG no longer supplies.
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'py_router'))
from swig_compat import patch_swig_iterators  # noqa: E402
patch_swig_iterators()


def strip_zero_length_edge_cuts(path):
    """Delete null-length Edge.Cuts primitives from a WRITTEN board file.

    KiCad flags each one as `invalid_outline` ("segment has null or very small
    length: 0 nm") AND grinds on the malformed outline: on pinci, 335 of them
    (12 board-level, 323 inside footprints) made `kicad-cli pcb drc` take
    **656 seconds**; with them removed the same DRC takes **2.7 seconds**, a
    ~280x speedup, and the real findings are unchanged (199 phantom
    invalid_outline vanish; shorting_items 8->8, solder_mask_bridge 16->16,
    unconnected 101->101, all other violations byte-identical).

    Deleting them cannot change the board shape -- a segment from a point to
    itself draws nothing and mills nothing. This is deliberately ONLY the
    zero-length class: tests/stress/fix_outline_gaps.py also culls open
    fragments and bridges gaps, which on pcie_test_edge and kbic65 made DRC
    WORSE (invalid_outline 4->6 and 3->48), and `--max-bridge 0` deletes the
    fragments instead of bridging them, which wiped kbic65's outline entirely.
    Those repairs stay opt-in and hand-verified; this one is safe to run on
    every board.

    Done as a TEXT pass on the saved file, deliberately: most of pinci's
    degenerate primitives live INSIDE footprints, and removing those through
    the SWIG object API (`FOOTPRINT.Remove`) kills the interpreter with no
    traceback -- prep_set2 then writes nothing at all. Editing the s-expression
    is both safer and exactly the transformation verified on the corpus.
    """
    with open(path, 'r', encoding='utf-8') as f:
        text = f.read()

    spans = []
    for tag in ('gr_line', 'fp_line'):
        for m in re.finditer(r'\(' + tag + r'\b', text):
            i = m.start()
            depth = 0
            for j in range(i, min(i + 4000, len(text))):
                if text[j] == '(':
                    depth += 1
                elif text[j] == ')':
                    depth -= 1
                    if depth == 0:
                        blk = text[i:j + 1]
                        if '"Edge.Cuts"' in blk:
                            s = re.search(r'\(start ([-\d.]+) ([-\d.]+)\)', blk)
                            e = re.search(r'\(end ([-\d.]+) ([-\d.]+)\)', blk)
                            if s and e and (float(s.group(1)) == float(e.group(1))
                                            and float(s.group(2)) == float(e.group(2))):
                                spans.append((i, j + 1))
                        break
    if not spans:
        return 0
    out, prev = [], 0
    for a, b in sorted(spans):
        out.append(text[prev:a])
        prev = b
    out.append(text[prev:])
    with open(path, 'w', encoding='utf-8') as f:
        f.write(''.join(out))
    return len(spans)


#: From this drill on a via may be a hole of the board (nm), a screw's or a wire's place, and from the second on it is one. Between the two a designer also
#: leads a current from layer to layer through it: of 176 such vias on 25 boards 44 had tracks of their net ending at them on two layers, all but two of these under 2 mm
SCREW_DRILL, SURELY = 1_000_000, 2_000_000

#: A net whose tracks are this many times as long as half the way round the box they fill, and that has no more pads
#: than a winding has ends, is wound, not led. Of 659 boards one has such a net, at 80 times and with 4 pads; a ground
#: hatched with tracks comes to 62, with 96 pads, and of the nets with few pads the next lies at 12.
WOUND, ENDS = 20, 8


def is_screw_hole(track, tracks, zones):
    """whether the via TRACK is a hole of the board and no part of its routing: wide enough, and, under SURELY, no place where the copper of its net, of TRACKS or a pour of
    ZONES, comes to it on two layers. Left behind without its tracks such a way through the board was an open end of the net, which nobody but its designer had led there"""
    if track.Type() != pcbnew.PCB_VIA_T:
        return False
    via = track.Cast() if hasattr(track, 'Cast') else track
    if via.GetDrillValue() < SCREW_DRILL:
        return False
    if via.GetDrillValue() >= SURELY or not via.GetNetCode():
        return True
    at, reach = via.GetPosition(), via.GetWidth(pcbnew.F_Cu) / 2
    on = {t.GetLayer() for t in tracks if t.Type() != pcbnew.PCB_VIA_T and t.GetNetCode() == via.GetNetCode()
          and min((t.GetStart() - at).EuclideanNorm(), (t.GetEnd() - at).EuclideanNorm()) <= reach}
    on |= {lid for z in zones if not z.GetIsRuleArea() and z.GetNetCode() == via.GetNetCode() and z.Outline().Contains(at) for lid in z.GetLayerSet().CuStack()}
    return len(on) < 2


def wound_nets(board, tracks):
    """The codes of the nets whose tracks are a winding: a coil, a heater. A part of the board, though drawn as tracks."""
    mm, box, pads = {}, {}, {}
    for p in board.GetPads():
        pads[p.GetNetCode()] = pads.get(p.GetNetCode(), 0) + 1
    for t in tracks:
        n = t.GetNetCode()
        if not n or t.Type() == pcbnew.PCB_VIA_T:
            continue
        a, b = t.GetStart(), t.GetEnd()
        x0, y0, x1, y1 = box.get(n, (a.x, a.y, a.x, a.y))
        box[n] = min(x0, a.x, b.x), min(y0, a.y, b.y), max(x1, a.x, b.x), max(y1, a.y, b.y)
        mm[n] = mm.get(n, 0) + t.GetLength()
    return {n for n, long in mm.items()
            if long >= WOUND * max(1, box[n][2] - box[n][0] + box[n][3] - box[n][1]) and pads.get(n, 0) <= ENDS}


def outline_read_back(path):
    """How KiCad reads the outline of a SAVED board: (closed, area in mm2, rings).
    In a process of its own: this one must not load a second board (SWIG)."""
    code = ("import pcbnew, sys, os; b = pcbnew.LoadBoard(sys.argv[1]); o = pcbnew.SHAPE_POLY_SET(); "
            "c = b.GetBoardPolygonOutlines(o, True); "
            "print('OUTLINE', int(c), o.Area() / 1e12, sum(1 + o.HoleCount(i) for i in range(o.OutlineCount()))); "
            "sys.stdout.flush(); os._exit(0)")
    r = subprocess.run([sys.executable, '-c', code, path], capture_output=True, text=True)
    m = re.search(r'^OUTLINE (\d) (\S+) (\d+)', r.stdout, re.M)
    return (m.group(1) == '1', float(m.group(2)), int(m.group(3))) if m else (False, 0.0, 0)


def copy_siblings(src, dst):
    """The board's project and custom rules, beside the copy: the DRC floor (#441) and the per-layer rules (#498)."""
    for ext in ('.kicad_pro', '.kicad_dru'):
        sib = os.path.splitext(src)[0] + ext
        if os.path.exists(sib):
            shutil.copy(sib, os.path.splitext(dst)[0] + ext)


def strip(board, dst):
    """BOARD (loaded) without its routing, saved to DST: what stays and what goes, the module's text says."""
    copper_ids = [lid for lid in board.GetEnabledLayers().CuStack()]
    openings = {pcbnew.F_Mask, pcbnew.B_Mask, pcbnew.F_Paste, pcbnew.B_Paste}
    kept_layers = {pcbnew.Edge_Cuts, pcbnew.Margin, pcbnew.User_1, pcbnew.User_2, *copper_ids, *openings}   # (of the drawings on the board itself)

    rings = []            # the outline point for point, as KiCad reads it
    outlines = pcbnew.SHAPE_POLY_SET()
    if board.GetBoardPolygonOutlines(outlines, True):
        for i in range(outlines.OutlineCount()):
            for path in [outlines.Outline(i)] + [outlines.Hole(i, h) for h in range(outlines.HoleCount(i))]:
                rings.append([(path.CPoint(k).x, path.CPoint(k).y) for k in range(path.PointCount())])

    tracks = list(board.GetTracks())
    zones = list(board.Zones())
    board_edge_drawings = [d for d in board.GetDrawings()
                           if d.GetLayer() == pcbnew.Edge_Cuts]
    fp_edge_items = []
    for fp in board.GetFootprints():
        for d in fp.GraphicalItems():
            if d.GetLayer() == pcbnew.Edge_Cuts:
                fp_edge_items.append((fp, d))

    # RemoveNative, never Remove: outside a running KiCad action plugin
    # pcbnew's Remove() sets item.thisown=1 on PCB_TRACK/PCB_VIA, which have no
    # SWIG destructor, and freeing one corrupts the pcbnew type registry
    # PROCESS-WIDE: whatever is asked of the board after that fails
    # ("'swig_runtime_data5.SwigPyObject' object has no attribute 'GetTracks'").
    wound, holes, winding = wound_nets(board, tracks), 0, 0
    screws = [is_screw_hole(t, tracks, zones) for t in tracks]      # (before any of them goes)
    for t, hole in zip(tracks, screws):
        if hole or t.GetNetCode() in wound:
            t.SetLocked(True)
            holes += hole
            winding += not hole
        else:
            board.RemoveNative(t)

    removed_zones = kept_zones = kept_openings = 0
    for z in zones:
        if z.GetIsRuleArea():
            kept_zones += 1
            continue
        # a zone on a mask or paste layer is an opening, no pour
        if any(z.IsOnLayer(lid) for lid in openings) and not any(z.IsOnLayer(lid) for lid in copper_ids):
            kept_openings += 1
            continue
        board.RemoveNative(z)
        removed_zones += 1

    removed_gfx = 0
    for d in list(board.GetDrawings()):
        lid = d.GetLayer()
        if lid in kept_layers:
            kept_openings += lid in openings
            continue
        board.RemoveNative(d)
        removed_gfx += 1

    # aSkipSettings: the implicit settings save SIGABRTs on KiCad-9-saved
    # projects (PR #613); the DRC floor travels as explicit sibling copies.
    pcbnew.SaveBoard(dst, board, aSkipSettings=True)
    if not rings:
        print('  WARN: KiCad does not read the outline as closed; it stays as drawn')
    else:
        # What is shipped must read as it did before the strip; where it does
        # not, the rings are redrawn point for point (KiCad's own 5 um), never
        # simplified.
        area = outlines.Area() / 1e12
        closed, got, n = outline_read_back(dst)
        if closed and n == len(rings) and abs(got - area) <= 1e-5 * area:
            print(f"  outline {len(board_edge_drawings)} shape(s) on the board, {len(fp_edge_items)} in footprints, {n} ring(s); "
                  f"{kept_openings} opening(s) in mask or paste; {holes} hole(s) drawn as vias; "
                  f"{winding} track(s) and via(s) of a winding")
        else:
            for d in board_edge_drawings:
                board.RemoveNative(d)
            for fp, d in fp_edge_items:
                fp.RemoveNative(d)
            for pts in rings:
                for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]):
                    seg = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT)
                    seg.SetStart(pcbnew.VECTOR2I(ax, ay))
                    seg.SetEnd(pcbnew.VECTOR2I(bx, by))
                    seg.SetLayer(pcbnew.Edge_Cuts)
                    seg.SetWidth(int(0.05 * 1e6))
                    board.Add(seg)
            pcbnew.SaveBoard(dst, board, aSkipSettings=True)
            back = outline_read_back(dst)
            print(f"  WARN: the outline as drawn reads closed={closed}, {n} ring(s), {got:.3f} mm2 "
                  f"once saved (before: {len(rings)}, {area:.3f}); redrawn point for point, now "
                  f"closed={back[0]}, {back[2]} ring(s), {back[1]:.3f} mm2")
    print(f"  OK removed {len(tracks) - holes - winding} tracks, {removed_zones} zones "
          f"(kept {kept_zones} rule areas, {removed_gfx} gfx), {len(copper_ids)} cu layers")


def main():
    # argv: <src> <routed_dst> <stripped_dst>
    # Loads once, writes a NORMALIZED-but-routed reference (routed_dst, mirrors
    # set-1 boards/ for compare_to_original + measure_routing), then strips and
    # writes the unrouted board (stripped_dst).
    if len(sys.argv) != 4:
        sys.exit('usage: prep_set2.py <src.kicad_pcb> <routed_dst.kicad_pcb> <stripped_dst.kicad_pcb>')
    src, routed_dst, dst = sys.argv[1:]
    # Strip null-length Edge.Cuts primitives from a COPY of the source, then load
    # that -- so both outputs are clean AND KiCad reads the outline as closed. On
    # pinci the degenerate segments make GetBoardPolygonOutlines() fail outright.
    clean_src = os.path.join(tempfile.mkdtemp(prefix='prep_clean_'), os.path.basename(src))
    shutil.copy(src, clean_src)
    if os.path.exists(os.path.splitext(src)[0] + '.kicad_pro'):   # keep the DRC floor beside it (#441)
        shutil.copy(os.path.splitext(src)[0] + '.kicad_pro', os.path.splitext(clean_src)[0] + '.kicad_pro')
    zero = strip_zero_length_edge_cuts(clean_src)
    if zero:
        print(f"  outline: removed {zero} zero-length Edge.Cuts primitive(s)")

    board = pcbnew.LoadBoard(clean_src)
    pcbnew.SaveBoard(routed_dst, board, aSkipSettings=True)  # normalized, routing intact
    copy_siblings(src, routed_dst)
    strip(board, dst)
    copy_siblings(src, dst)
    if not os.path.exists(os.path.splitext(src)[0] + '.kicad_pro'):
        own = os.path.join(os.path.dirname(clean_src), 'own')
        pcbnew.SaveBoard(own + '.kicad_pcb', board)     # (with its settings: KiCad writes the project beside it)
        for out in (routed_dst, dst):
            shutil.copy(own + '.kicad_pro', os.path.splitext(out)[0] + '.kicad_pro')


if __name__ == "__main__":
    try:
        main()
    except Exception:
        import traceback
        # write a clean traceback sidecar (swig noise floods stderr otherwise)
        with open(sys.argv[3] + ".preperr", "w") as f:
            traceback.print_exc(file=f)
        raise
    # pcbnew's GC segfaults during Python interpreter teardown (harmless, the
    # board files are already saved) and pops a macOS crash report. Skip the
    # buggy finalization entirely by exiting hard once our work is done.
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)
