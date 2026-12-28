#!/usr/bin/env python3
"""Whether the DDR memory of a board is routed as it should be: each byte on one layer with its strobe, and every net in time.

    python3 -X utf8 py_tools/check_memory.py board.kicad_pcb

A line for each byte and for the addresses, then the verdict: SUCCESS in one line, or a WARNING with each byte and each net it is
about. The board is only read. What counts as a layer of a net and what as in time: docs/matched-lengths.md. A DDR is told by the names of its nets.
"""

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing', 'combined'], 'kind': 'instrument'}

import _path  # noqa: F401  (#522: makes ../py_router importable)

import argparse
import json

from kicad_parser import parse_kicad_pcb
from match_lengths import ADDRESSES, TOLERANCE
from memory_report import layers_in_words, read, verdict


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('board')
    p.add_argument('--tolerance', type=float, metavar='PS',
                   help=f'how many ps from its strobe a net of a byte may arrive, and an address from its clock (default: {TOLERANCE:g} from the strobe, '
                        f'{ADDRESSES:g} from the clock)')
    args = p.parse_args()
    if args.tolerance is not None and not args.tolerance > 0:
        p.error('--tolerance must be more than 0')
    groups = read(parse_kicad_pcb(args.board), args.board, args.tolerance)
    for g in groups:
        print(f"  {g['name']}: {g['nets']} nets, " + (f"{g['open']} of them not joined by tracks, " if g['open'] else '') + layers_in_words(g) + (
            f"; the farthest {g['worst'][1]:.0f} ps from the {g['lead']['is']}" if g['lead']['nets'] and g['nets'] - g['open'] > len(g['lead']['nets'])
            else f"; no {g['lead']['is']} among them"))
    good, said = verdict(groups)
    for line in said or ['No DDR memory on this board: no strobe (DQS) beside a command that only a DRAM has']:
        print(line)
    print('JSON_SUMMARY: ' + json.dumps({'good': good, 'groups': groups}), flush=True)
    return 0 if good else 1


if __name__ == '__main__':
    raise SystemExit(main())
