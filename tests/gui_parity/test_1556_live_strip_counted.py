#!/usr/bin/env python3
"""#1556 on every GUI strip site: the live strip is counted and width-preferring.

    python3 tests/gui_parity/test_1556_live_strip_counted.py

(re-execs into KiCad's bundled python automatically, like its siblings, and
does NOT self-skip without it: exit 2)

The CLI writer strips a listed segment through kicad_writer.match_stack_members:
by span, layer and net, COUNTED, the listed width first. #1556 moved the route
and differential tabs onto it; three live strip sites still matched a SET of
(endpoints, net) keys -- the Planes tab's cleanup strips and cleanup delta,
and the oracle's stranded-fragment delete in gui_utils -- so a strip listing
ONE member of a same-span stack removed every member, the keeper too, and
matched across layers. All five now call gui_utils.remove_listed_segments.

Checks, on a real pcbnew board:
  1. A same-span stack of a 0.0762 and a 0.1 track, the 0.1 listed: only the
     0.1 goes (on the old set match both did).
  2. The same span on B.Cu, listed on F.Cu: the B.Cu track stays.
  3. Two listings of a two-member stack: both go; a listing with no member:
     nothing goes.
  4. Every strip site calls the helper (AST over the plugin): no live strip
     matches tracks by a set of endpoint keys any more.
  5. A locked track (#1261) with an unlocked same-width twin on its span, the
     twin listed: only the twin goes (the strip key carries the lock, as
     kicad_writer.remove_segments_from_content's does).
  6. Vias go through gui_utils.remove_listed_vias, counted and
     lock-keyed as remove_vias_from_content: a listed unlocked via leaves the
     locked one at its position, and one listing removes one of two vias.
  7. An arc track goes when every chord the parser made of it is listed, as
     the file's strip takes it (kicad_writer.whole_arcs): with one chord
     missing it stays, and so does a locked arc under an unlocked listing.
"""
import ast
import glob
import os
import sys

from under_kicad import under_kicad

REPO = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))


def main():
    under_kicad(__file__, 'pcbnew', missing=2)
    import pcbnew
    sys.path.insert(0, REPO)
    for sub in ('py_router', 'py_placer', 'py_tools'):
        sys.path.insert(0, os.path.join(REPO, sub))
    sys.path.insert(0, os.path.dirname(REPO))
    from kicad_parser import Segment, Via
    from kicad_routing_plugin.gui_utils import remove_listed_segments, remove_listed_vias

    failures = []

    def check(name, cond, info=""):
        if not cond:
            failures.append(name)
        print(("  PASS " if cond else "  FAIL ") + name + (f"  {info}" if info else ""))

    def board_with(tracks):
        b = pcbnew.BOARD()
        net = pcbnew.NETINFO_ITEM(b, "N")
        b.Add(net)
        code = net.GetNetCode()
        for (x0, y0, x1, y1, w, layer, *lk) in tracks:
            t = pcbnew.PCB_TRACK(b)
            t.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(x0), pcbnew.FromMM(y0)))
            t.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(x1), pcbnew.FromMM(y1)))
            t.SetWidth(pcbnew.FromMM(w))
            t.SetLayer(layer)
            t.SetNetCode(code)
            t.SetLocked(bool(lk and lk[0]))
            b.Add(t)
        return b, code

    def board_with_vias(locks):
        b = pcbnew.BOARD()
        net = pcbnew.NETINFO_ITEM(b, "N")
        b.Add(net)
        code = net.GetNetCode()
        for lk in locks:
            v = pcbnew.PCB_VIA(b)
            v.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(10.0), pcbnew.FromMM(10.0)))
            v.SetWidth(pcbnew.FromMM(0.6))
            v.SetDrill(pcbnew.FromMM(0.3))
            v.SetNetCode(code)
            v.SetLocked(lk)
            b.Add(v)
        return b, code

    def via_locks(b):
        return sorted(bool(t.IsLocked()) for t in b.GetTracks()
                      if t.Type() == pcbnew.PCB_VIA_T)

    def widths(b):
        return sorted((round(pcbnew.ToMM(t.GetWidth()), 4), t.GetLayer())
                      for t in b.GetTracks())

    def seg(code, w, layer='F.Cu', x1=12.0):
        return Segment(start_x=10.0, start_y=10.0, end_x=x1, end_y=10.0,
                       width=w, layer=layer, net_id=code)

    F, B = pcbnew.F_Cu, pcbnew.B_Cu
    print("1. a same-span stack, the 0.1 member listed")
    b, n = board_with([(10, 10, 12, 10, 0.0762, F), (12, 10, 10, 10, 0.1, F)])
    gone = remove_listed_segments(b, pcbnew, [seg(n, 0.1)])
    check("one removed", gone == 1, f"removed {gone}")
    check("the 0.0762 keeper stays", widths(b) == [(0.0762, F)], f"{widths(b)}")

    print("2. the same span on B.Cu, listed on F.Cu")
    b, n = board_with([(10, 10, 12, 10, 0.1, B)])
    gone = remove_listed_segments(b, pcbnew, [seg(n, 0.1, 'F.Cu')])
    check("nothing removed", gone == 0 and widths(b) == [(0.1, B)], f"{widths(b)}")

    print("3. counted")
    b, n = board_with([(10, 10, 12, 10, 0.1, F), (10, 10, 12, 10, 0.1, F)])
    gone = remove_listed_segments(b, pcbnew, [seg(n, 0.1), seg(n, 0.1)])
    check("two listings of a two-member stack remove both", gone == 2 and not widths(b))
    b, n = board_with([(10, 10, 12, 10, 0.1, F)])
    gone = remove_listed_segments(b, pcbnew, [seg(n, 0.1, x1=13.0)])
    check("a listing with no member removes nothing", gone == 0 and len(widths(b)) == 1)

    print("5. a locked track and its unlocked twin, the twin listed")
    # Both board orders: without the lock in the key the first member in
    # GetTracks() order goes, which is the locked one in one of the two.
    for order in ((True, False), (False, True)):
        b, n = board_with([(10, 10, 12, 10, 0.1, F, lk) for lk in order])
        gone = remove_listed_segments(b, pcbnew, [seg(n, 0.1)])
        left = [bool(t.IsLocked()) for t in b.GetTracks()]
        check(f"added locked={order}: one removed, the locked original stays",
              gone == 1 and left == [True], f"removed {gone}, left locked={left}")

    print("6. vias: counted and lock-keyed")
    def via(code, locked=False):
        return Via(x=10.0, y=10.0, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'],
                   net_id=code, locked=locked)
    b, n = board_with_vias([True, False])
    gone = remove_listed_vias(b, pcbnew, [via(n)])
    check("an unlocked listing leaves the locked via", gone == 1 and via_locks(b) == [True],
          f"removed {gone}, left {via_locks(b)}")
    b, n = board_with_vias([False, False])
    gone = remove_listed_vias(b, pcbnew, [via(n)])
    check("one listing removes one of two vias", gone == 1 and via_locks(b) == [False],
          f"removed {gone}, left {via_locks(b)}")

    print("7. an arc track: whole or not at all")
    from kicad_parser import _arc_to_segments
    from dataclasses import replace
    for locked, short, want in ((False, 0, 2), (False, 1, 1), (True, 0, 1)):
        b, n = board_with([(10, 10, 12, 10, 0.1, F)])
        a = pcbnew.PCB_ARC(b)
        ends = [(12.0, 10.0), (13.4142136, 10.5857864), (14.0, 12.0)]
        for put, (x, y) in zip((a.SetStart, a.SetMid, a.SetEnd), ends):
            put(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
        a.SetWidth(pcbnew.FromMM(0.1))
        a.SetLayer(F)
        a.SetNetCode(n)
        a.SetLocked(locked)
        b.Add(a)
        on = [tuple(map(pcbnew.ToMM, p)) for p in (a.GetStart(), a.GetMid(), a.GetEnd())]
        chords = [replace(seg(n, 0.1), start_x=p[0], start_y=p[1], end_x=q[0], end_y=q[1], arc=1)
                  for p, q in _arc_to_segments(*on)]
        gone = remove_listed_segments(b, pcbnew, [seg(n, 0.1)] + chords[short:])
        left = [t.GetClass() for t in b.GetTracks()]
        check(f"{len(chords) - short} of its {len(chords)} chords listed{', the arc locked' if locked else ''}: "
              + ("it goes" if want == 2 else "it stays"),
              gone == want and left == ([] if want == 2 else ['PCB_ARC']), f"removed {gone}, left {left}")

    print("4. every live strip site calls the helper")
    plug = os.path.join(REPO, 'kicad_routing_plugin')
    calls = {}
    via_calls = {}
    setkey = []
    for f in sorted(glob.glob(os.path.join(plug, '*.py'))):
        src = open(f, encoding='utf-8').read()
        tree = ast.parse(src)
        name = os.path.basename(f)
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == \
                    'remove_listed_segments':
                calls[name] = calls.get(name, 0) + 1
            if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == \
                    'remove_listed_vias':
                via_calls[name] = via_calls.get(name, 0) + 1
        # The old shape: a track's (start, end, net) key looked up in a set,
        # with the reversed-ends retry.
        if 'k[2], k[3], k[0], k[1], k[4]' in src or 'a[2], a[3], a[0], a[1], a[4]' in src:
            setkey.append(name)
    want = {'swig_gui.py': 1, 'differential_gui.py': 1, 'planes_gui.py': 2,
            'gui_utils.py': 1}
    check("swig_gui, differential_gui, planes_gui (x2) and gui_utils' oracle "
          "strip call it", all(calls.get(k, 0) >= v for k, v in want.items()),
          f"{calls}")
    check("no endpoint-set strip is left", not setkey, f"{setkey}")
    check("swig_gui and differential_gui strip vias through remove_listed_vias",
          all(via_calls.get(k, 0) >= 1 for k in ('swig_gui.py', 'differential_gui.py')),
          f"{via_calls}")

    print()
    if failures:
        print(f"FAILED ({len(failures)}): " + ", ".join(failures))
        return 1
    print("PASS: every live strip is counted, layer- and lock-keyed and width-preferring")
    return 0


if __name__ == '__main__':
    sys.exit(main())
