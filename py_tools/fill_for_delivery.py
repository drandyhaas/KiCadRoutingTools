#!/usr/bin/env python3
"""Write a FILLED copy of a routed board, for delivery (#910).

The routed deliverable carries zone OUTLINES with no `(filled_polygon ...)`:
`kicad_writer` writes the `(fill yes ...)` properties, and nothing in the plane
path ever writes a fill. Opened in KiCad before a refill -- or graded by
`kicad-cli pcb drc` WITHOUT `--refill-zones` -- such a board reports plane-net
opens that are not real. Measured on run 25's `routed.kicad_pcb`: 5 unconnected
(all GND) without the flag, 0 with it.

This is the opt-in delivery step. It runs KiCad's own ZONE_FILLER through the
bundled interpreter, on a STAGED copy in a temp dir, and saves with
`aSkipSettings=True` (a plain `SaveBoard` rewrites the project from KiCad's
in-memory view, deleting every non-Default net class, and aborts outright on a
pre-KiCad-10 project). The destination's `.kicad_pro` is written here by
`copy_board` and is never in the fill's reach -- and this tool AUDITS that
afterwards rather than asserting it, refusing if a class went missing.

Usage:
    python3 py_tools/fill_for_delivery.py routed.kicad_pcb -o delivered.kicad_pcb

A pre-KiCad-10 board comes back in KiCad 10's file format (pcbnew saves what it
runs), which can declare per-via protection. The re-save writes explicit
`(capping no)` / `(filling no)` tokens on every via; they are removed again (they
say nothing the board did not), and the vias in a pad or paste opening are
declared Type VII, as the route step does on a KiCad 10 file. `--baseline` names
the board BEFORE the routing that made the input: vias it already had under
solder keep what it gave them. The format change is printed, and a filled copy
with more unprotected vias-in-paste than its input is refused.

Exit codes:
    0  filled, net classes intact
    1  the fill did not run, a net class went missing, or the filled copy is
       worse than its input

On exit 1 the destination holds the board and its siblings COPIED but not
filled -- that copy is useful (grade it with `kicad-cli pcb drc
--refill-zones`, or press B in KiCad) and the run says so -- except on the
net-class refusal and the via-in-paste refusal, where the destination is
removed entirely: a board graded against rules it no longer carries, or one
with more unprotected vias in paste than its input, is worse than no board.
"""
from __future__ import annotations

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

import _path  # noqa: F401  (#522: puts ../py_router on sys.path)

import argparse
import json
import os
import re
import sys


def _netclass_names(pcb_path):
    """The net-class names in the sibling .kicad_pro, or None if there is none."""
    pro = os.path.splitext(pcb_path)[0] + '.kicad_pro'
    if not os.path.isfile(pro):
        return None
    try:
        with open(pro, encoding='utf-8') as fh:
            doc = json.load(fh)
    except Exception:
        return None
    nc = (doc.get('net_settings') or {}).get('classes') or []
    return {c.get('name') for c in nc if isinstance(c, dict)}


def _unconnected(pcb_path):
    """kicad-cli's unconnected count WITHOUT `--refill-zones`, or None.

    Deliberately without the flag: that is the number a reviewer sees when
    they open or grade the deliverable as shipped, and the whole point of
    this step is to make it agree with the refilled one.
    """
    import subprocess
    import tempfile
    try:
        from kicad_unconnected import find_kicad_cli
    except Exception:
        return None
    cli = find_kicad_cli()
    if cli is None:
        return None
    out = None
    try:
        with tempfile.NamedTemporaryFile(suffix='.json', delete=False) as fh:
            out = fh.name
        subprocess.run([cli, 'pcb', 'drc', '--format', 'json',
                        '--severity-error', '-o', out, pcb_path],
                       capture_output=True, text=True, timeout=600)
        with open(out, encoding='utf-8') as fh:
            return len(json.load(fh).get('unconnected_items') or [])
    except Exception:
        return None
    finally:
        if out:
            try:
                os.unlink(out)
            except OSError:
                pass


def _file_format(path):
    """The board file's format version (20260206 is KiCad 10.0's)."""
    with open(path, encoding='utf-8', errors='replace') as fh:
        m = re.search(r'\(version\s+(\d+)\)', fh.read(4096))
    return int(m.group(1)) if m else None


def _remove_output(output):
    """Delete a refused output with its siblings: a `.kicad_pro` / `.kicad_dru`
    left behind with no board is debris a later step can pick up as a DRC
    floor."""
    from copy_board import SIBLING_EXTS
    stem = os.path.splitext(output)[0]
    for ext in ('.kicad_pcb',) + tuple(SIBLING_EXTS):
        try:
            os.unlink(stem + ext)
        except OSError:
            pass


def _via_in_paste_violations(path, baseline_pd):
    """How many vias in a solder-paste opening `check_drc` would report as
    violations on this board (None when it cannot be measured)."""
    try:
        from kicad_parser import parse_kicad_pcb
        from check_drc import _via_in_paste_pass
        violations, accepted = [], []
        _via_in_paste_pass(parse_kicad_pcb(path), None, baseline_pd,
                           violations, accepted, True)
        return len(violations)
    except Exception as exc:  # noqa: BLE001 -- a measurement that cannot run says so
        print(f"WARNING: vias in solder paste not measured on {path} "
              f"({type(exc).__name__}: {exc}); the filled copy is not "
              f"compared against its input for them")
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
    ap.add_argument('--timeout', type=int, default=None,
                    help='seconds to allow the KiCad fill (default: the '
                         'exact-fill budget)')
    ap.add_argument('--baseline', default=None,
                    help='the board BEFORE the routing that made the input: '
                         'vias it already had under solder keep what it gave '
                         'them when the re-save lets Type VII be declared')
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
    from kicad_exact_fill import write_filled_board, EXACT_FILL_TIMEOUT

    want = _netclass_names(args.input_file)
    before = _unconnected(args.input_file)

    # Siblings FIRST (.kicad_pro / .kicad_prl / .kicad_dru / design brief):
    # the fill is graded against the project's real netclasses, and #441 is
    # what happens when a board travels without them.
    copy_board(args.input_file, args.output)

    st = write_filled_board(args.input_file, args.output, verbose=True,
                            timeout=args.timeout or EXACT_FILL_TIMEOUT,
                            project_from=args.input_file,
                            baseline_file=args.baseline)
    if not st.ok:
        print(f"FILL NOT WRITTEN: {st.reason}"
              + (f" ({st.detail})" if st.detail else ''))
        print("  The copied board is unfilled; grade it with "
              "`kicad-cli pcb drc --refill-zones` or press B in KiCad.")
        return 0 if args.exit_zero else 1

    # The trap this step exists to avoid, checked rather than assumed: a save
    # that rewrites the project deletes every non-Default class.
    got = _netclass_names(args.output)
    if want is not None and got is not None and not want.issubset(got):
        lost = sorted(want - got)
        print(f"REFUSING: net class(es) lost in the filled output: "
              f"{', '.join(lost)}")
        # The SIBLINGS go too (see _remove_output).
        _remove_output(args.output)
        return 0 if args.exit_zero else 1

    baseline_pd = None
    if args.baseline:
        from kicad_parser import parse_kicad_pcb
        baseline_pd = parse_kicad_pcb(args.baseline)
    in_viol = _via_in_paste_violations(args.input_file, baseline_pd)

    was, now = _file_format(args.input_file), _file_format(args.output)
    if was != now:
        print(f"  file format: {was} -> {now} (the installed KiCad's; an "
              f"older one may not open this copy)")
    rec = st.via_protection
    if rec:
        print(f"  via protection: {rec['stripped']} via(s) given back the "
              f"board's own policy (the re-save's explicit 'no' tokens "
              f"removed)")
    out_viol = _via_in_paste_violations(args.output, baseline_pd)
    if in_viol is not None and out_viol is not None and out_viol > in_viol:
        print(f"REFUSING: the filled copy has {out_viol} unprotected via(s) in "
              f"a solder-paste opening, its input {in_viol}")
        _remove_output(args.output)
        return 0 if args.exit_zero else 1

    after = _unconnected(args.output)
    n_fill = 0
    try:
        with open(args.output, encoding='utf-8', errors='replace') as fh:
            n_fill = fh.read().count('(filled_polygon')
    except OSError:
        pass
    print(f"Filled: {args.output}")
    print(f"  filled_polygon blocks: {n_fill}")
    if want is not None:
        print(f"  net classes preserved: {len(want)}")
    if before is not None and after is not None:
        # The record that the fill did not CHANGE connectivity, only revealed
        # it -- the number a reviewer would otherwise have to take on trust.
        print(f"  unconnected (no --refill-zones): {before} -> {after}")
    return 0


if __name__ == '__main__':
    import cli_banner
    cli_banner.install()
    sys.exit(main())
