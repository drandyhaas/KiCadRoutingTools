#!/usr/bin/env python3
"""#829 CLI/GUI parity: both parse paths must agree on who owns the outline.

`build_pcb_data_from_board` is an independent implementation of the text
parser, so a field only the text path fills is INERT under the GUI -- and this
particular field gates whether a footprint may be moved, so an inert one means
the guard silently is not there.

It could not be written the way `test_ref_label_pcbnew_parity.py` was. That gate
sweeps real corpus boards; **0 of the 27 tracked boards carry footprint-embedded
Edge.Cuts at all**, so there is nothing in the repo for it to compare. It uses
the synthetic `tests/fixture_829.py` board instead, which is also the only way
to cover the case that must NOT be locked.

Needs KiCad's pcbnew; self-skips if absent.

    python3 tests/gui_parity/test_829_edge_cuts_owner_parity.py
"""
import os
import sys

from under_kicad import under_kicad

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def main():
    under_kicad(__file__, 'pcbnew')
    import pcbnew

    sys.path.insert(0, os.path.join(REPO, 'py_router'))
    sys.path.insert(0, os.path.join(REPO, 'tests'))
    import fixture_829 as FIX
    from kicad_parser import parse_kicad_pcb, build_pcb_data_from_board

    fails = []

    def check(label, cond, detail=''):
        print(f"  {'ok ' if cond else 'FAIL'}  {label}"
              + (f"   {detail}" if detail and not cond else ''))
        if not cond:
            fails.append(label)

    for rot in (None, 90, 37.5):
        path = FIX.write(struct_rot=rot)
        text = parse_kicad_pcb(path)
        board = pcbnew.LoadBoard(path)
        live = build_pcb_data_from_board(board)
        tag = f"rot={rot}"
        for ref, (want_owns, want_struct) in FIX.EXPECTED.items():
            t = text.footprints.get(ref)
            g = live.footprints.get(ref)
            if t is None or g is None:
                check(f"{tag} {ref}: present on both paths", False,
                      f"text={t is not None} pcbnew={g is not None}")
                continue
            check(f"{tag} {ref}: owns_edge_cuts agrees",
                  t.owns_edge_cuts == g.owns_edge_cuts,
                  f"text={t.owns_edge_cuts} pcbnew={g.owns_edge_cuts}")
            check(f"{tag} {ref}: owns_board_outline agrees",
                  t.owns_board_outline == g.owns_board_outline,
                  f"text={t.owns_board_outline} pcbnew={g.owns_board_outline}")
            # Agreeing on the WRONG answer is not parity. Pin the value too.
            check(f"{tag} {ref}: owns_board_outline == {want_struct}",
                  t.owns_board_outline == want_struct,
                  f"got {t.owns_board_outline}")

    # The review boards (#829's three containment traps) and #1409's window
    # beside its pads, on and off the board: the pcbnew path gathers the
    # owner's pads itself, so the pad rule must agree here too.
    import tempfile
    for label, build in FIX.REVIEW_BOARDS.items():
        text_src, want = build()
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, 'review.kicad_pcb')
            with open(path, 'w', encoding='utf-8') as fh:
                fh.write(text_src)
            text = parse_kicad_pcb(path)
            live = build_pcb_data_from_board(pcbnew.LoadBoard(path))
        for ref, want_struct in want.items():
            t = text.footprints.get(ref)
            g = live.footprints.get(ref)
            if t is None or g is None:
                check(f"{label} {ref}: present on both paths", False,
                      f"text={t is not None} pcbnew={g is not None}")
                continue
            check(f"{label} {ref}: owns_board_outline agrees",
                  t.owns_board_outline == g.owns_board_outline,
                  f"text={t.owns_board_outline} pcbnew={g.owns_board_outline}")
            check(f"{label} {ref}: owns_board_outline == {want_struct}",
                  t.owns_board_outline == want_struct,
                  f"got {t.owns_board_outline}")

    print()
    if fails:
        print(f"{len(fails)} FAILED")
        return 1
    print("ALL PASS -- both parse paths agree on Edge.Cuts ownership")
    return 0


if __name__ == '__main__':
    sys.exit(main())
