#!/usr/bin/env python3
"""Suggest design-brief cans[] for RF shield cans and optionally seat parts.

    python3 py_router/suggest_rf_cans.py board.kicad_pcb \\
        --interior-height 2.5 --source "datasheet: 2.5 mm under the lid"

    python3 py_router/suggest_rf_cans.py board.kicad_pcb out.kicad_pcb \\
        --interior-height 2.5 --source "datasheet" --place

RF-pad parts are listed ``in`` each shield can; non-RF parts already inside
the zone may be ``either``; everyone else stays out. Writes / merges
``.design-brief.json`` so ``place_simple`` and ``check_floorplan --emit-intent``
enforce the same membership. ``--place`` also moves RF parts onto a grid
inside each can (RF-net members outside the zone only). Placement is off by
default: it runs only with ``--place``, or when ``rf_rules.toml`` beside the
board sets ``auto_place_cans = true`` and an output board is given. Locked
footprints are never moved. ``--sheet-cans`` / ``sheet_can_membership`` in
``rf_rules.toml`` optionally assign members from schematic sheetpaths in the
sibling ``.net`` (off by default; see ``docs/api-rf.md``).
"""
from __future__ import annotations

KRT_TOOL = {'scope': ['placement', 'routing'], 'kind': 'actor'}

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from rf_cans import (  # noqa: E402
    auto_place_enabled, design_brief_path, seat_rf_cans, suggest_cans,
    write_brief_cans,
)
from rf_nets import DEFAULT_NET_PATTERN  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402


def main(argv=None):
    p = argparse.ArgumentParser(
        description="Suggest RF shield-can membership (design-brief cans[]) "
                    "and optionally autoplace RF-net members into each can.")
    p.add_argument('input', help='Input .kicad_pcb')
    p.add_argument('output', nargs='?', help='Output board when --place')
    p.add_argument('--interior-height', type=float, required=True,
                   help='Room under the lid in mm (required; never guessed)')
    p.add_argument('--source', required=True,
                   help='Where interior-height came from (datasheet, ...)')
    p.add_argument('--net-pattern', default=DEFAULT_NET_PATTERN,
                   help=f'RF net pattern (default {DEFAULT_NET_PATTERN})')
    p.add_argument('--brief', default=None,
                   help='Design-brief path (default: sibling .design-brief.json)')
    p.add_argument('--no-brief', action='store_true',
                   help='Do not write the design brief')
    p.add_argument('--place', action='store_true',
                   help='Seat RF-net members that stand outside each can zone '
                        '(placement is off unless this flag is given or '
                        'rf_rules.toml sets auto_place_cans = true)')
    p.add_argument('--sheet-cans', action='store_true', default=None,
                   help='Assign can members from schematic sheetpaths in the '
                        'sibling .net (rf_rules.toml sheet_can_membership)')
    p.add_argument('--no-sheet-cans', action='store_true',
                   help='Disable schematic sheetpath can membership')
    p.add_argument('--pitch', type=float, default=2.0,
                   help='Grid pitch mm for --place (default 2.0)')
    p.add_argument('--dry-run', action='store_true',
                   help='Print the suggestion; write nothing')
    p.add_argument('--json-out', default=None, help='Write summary JSON')
    p.add_argument('--rf-surrogate', action='store_true',
                   help='choose among legal RF seats with the published model; '
                        'refuse to run if the model cannot load')
    args = p.parse_args(argv)

    if args.place and not args.output and not args.dry_run:
        p.error('--place needs an output .kicad_pcb (or --dry-run)')
    if args.sheet_cans and args.no_sheet_cans:
        p.error('use only one of --sheet-cans / --no-sheet-cans')

    # --place is the explicit one-shot ON. Without it, a sidecar
    # auto_place_cans = true seats too, but only when an output board is given.
    place = args.place or bool(
        args.output and auto_place_enabled(args.input))
    if args.no_sheet_cans:
        sheet_mode = False
    elif args.sheet_cans:
        sheet_mode = True
    else:
        sheet_mode = None  # rf_rules.toml / default off

    pcb = parse_kicad_pcb(args.input)
    def _seat_progress(message, percent=None):
        line = f"PROGRESS: {message}"
        if percent is not None:
            line += f" ({percent}%)"
        print(line, flush=True)

    if place:
        summary = seat_rf_cans(
            args.input, args.output or '',
            interior_height_mm=args.interior_height,
            source=args.source,
            net_pattern=args.net_pattern,
            write_brief=not args.no_brief,
            brief_path=args.brief,
            pitch_mm=args.pitch,
            dry_run=args.dry_run or not args.output,
            progress=_seat_progress,
            sheet_can_membership=sheet_mode,
            rf_surrogate=bool(args.rf_surrogate),
        )
    else:
        sug = suggest_cans(
            pcb, interior_height_mm=args.interior_height, source=args.source,
            net_pattern=args.net_pattern, pcb_path=args.input,
            sheet_can_membership=sheet_mode)
        summary = {
            'cans': sug.cans,
            'rf_refs': sug.rf_refs,
            'outside_refs': sug.outside_refs,
            'notes': sug.notes,
            'brief': None,
            'placements': [],
            'output': None,
        }
        if sug.cans and not args.dry_run and not args.no_brief:
            summary['brief'] = write_brief_cans(
                args.input, sug.cans, brief_path=args.brief)

    for note in summary.get('notes') or []:
        print(note)
    print(f"cans: {len(summary.get('cans') or [])}")
    print(f"RF parts: {summary.get('rf_refs')}")
    if summary.get('brief'):
        print(f"brief: {summary['brief']}")
    elif args.dry_run:
        print(f"brief would be: {args.brief or design_brief_path(args.input)}")
    if summary.get('output'):
        print(f"wrote: {summary['output']} "
              f"({len(summary.get('placements') or [])} pose(s))")
    if args.json_out:
        from route_summary import publish_text_file
        publish_text_file(args.json_out, json.dumps(summary, indent=2) + '\n')
        print(f"JSON_SUMMARY written to {args.json_out}")
    print('JSON_SUMMARY: ' + json.dumps({
        'cans': len(summary.get('cans') or []),
        'rf_refs': len(summary.get('rf_refs') or []),
        'placements': len(summary.get('placements') or []),
        'brief': summary.get('brief'),
        'output': summary.get('output'),
    }))
    if not summary.get('cans'):
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
