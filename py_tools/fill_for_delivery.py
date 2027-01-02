#!/usr/bin/env python3
"""Write a FILLED copy of a routed board, for delivery (#910).

The routed deliverable carries zone OUTLINES with no `(filled_polygon ...)`:
`kicad_writer` writes the `(fill yes ...)` properties, and nothing in the plane
path ever writes a fill. Opened in KiCad before a refill -- or graded by
`kicad-cli pcb drc` WITHOUT `--refill-zones` -- such a board reports plane-net
opens that are not real. Measured on run 25's `routed.kicad_pcb`: 5 unconnected
(all GND) without the flag, 0 with it.

This is the opt-in delivery step. The pours are filled as KiCad fills them
(`kicad_exact_fill.filled`), by the project and the rules beside the board, and
the fills are all that changes in its text: the file keeps its format, its net
classes and everything else. Its siblings are copied with it.

Usage:
    python3 py_tools/fill_for_delivery.py routed.kicad_pcb -o delivered.kicad_pcb

Exit codes:
    0  filled
    1  the pours could not be filled: the destination holds the board and its
       siblings COPIED but not filled, and the run says so (grade it with
       `kicad-cli pcb drc --refill-zones`, or press B in KiCad)
"""
from __future__ import annotations

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

import _path  # noqa: F401  (#522: puts ../py_router on sys.path)

import argparse
import os
import sys


def _unconnected(pcb_path):
    """How many links the board lacks as KiCad's check has them WITHOUT
    `--refill-zones`, or None.

    Deliberately without the flag: that is the number a reviewer sees when
    they open or grade the deliverable as shipped, and the whole point of
    this step is to make it agree with the refilled one.
    """
    try:
        from board_check import links
        return len(links(pcb_path, refill=False))
    except Exception:
        return None


def main() -> int:
    from redo_record import record_invocation
    record_invocation()

    ap = argparse.ArgumentParser(
        description=__doc__.split('\n')[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    ap.add_argument('input_file', help='routed .kicad_pcb')
    ap.add_argument('-o', '--output', required=True,
                    help='destination .kicad_pcb (siblings are copied too)')
    ap.add_argument('--exit-zero', action='store_true',
                    help='report problems but exit 0')
    args = ap.parse_args()

    if not os.path.isfile(args.input_file):
        print(f"error: no such board: {args.input_file}")
        return 0 if args.exit_zero else 1
    if os.path.abspath(args.input_file) == os.path.abspath(args.output):
        # A natural thing to try, and copy_board would raise SameFileError at
        # the user. `route.py --write-fill` is the in-place form.
        print("error: -o names the input file. Use `route.py --write-fill` to "
              "fill a board in place, or give a different -o.")
        return 0 if args.exit_zero else 1

    from copy_board import copy_board
    from kicad_exact_fill import write_filled_board

    before = _unconnected(args.input_file)

    # Siblings FIRST (.kicad_pro / .kicad_prl / .kicad_dru / design brief):
    # the copy is graded against the project's real netclasses, and #441 is
    # what happens when a board travels without them.
    copy_board(args.input_file, args.output)

    st = write_filled_board(args.input_file, args.output, verbose=True)
    if not st.ok:
        print(f"FILL NOT WRITTEN: {st.reason}"
              + (f" ({st.detail})" if st.detail else ''))
        print("  The copied board is unfilled; grade it with "
              "`kicad-cli pcb drc --refill-zones` or press B in KiCad.")
        return 0 if args.exit_zero else 1

    after = _unconnected(args.output)
    with open(args.output, encoding='utf-8', errors='replace') as fh:
        n_fill = fh.read().count('(filled_polygon')
    print(f"Filled: {args.output}")
    print(f"  filled_polygon blocks: {n_fill}")
    if before is not None and after is not None:
        # The record that the fill did not CHANGE connectivity, only revealed
        # it -- the number a reviewer would otherwise have to take on trust.
        print(f"  unconnected (no --refill-zones): {before} -> {after}")
    return 0


if __name__ == '__main__':
    import cli_banner
    cli_banner.install()
    sys.exit(main())
