#!/usr/bin/env python3
"""How many links KiCad's check finds missing on a board, its pours filled by KiCad.

The cross-check for `check_connected.py`: our fill validator credits
plane connections through pour islands that KiCad's fill (min-width pinch +
isolated-island pruning) never actually joins -- ottercast k_seam graded 1
unconnected by check_connected and 8 by KiCad, the 7 extras being dogbone
vias the pour physically cannot reach (barrel-to-barrel 0.06mm vs the ~0.3mm
two-clearances + min-fill-width the pour needs). Wave/replay grading should
report BOTH numbers; a gap between them is a grader-parity bug or a real
plane gap, never noise. The links are those of our own check
(`board_check.py`, which has them as `kicad-cli pcb drc` does).

Usage:
    python3 kicad_unconnected.py board.kicad_pcb [--items]
                                                 [--pairs-json pairs.json]

Prints ``KICAD_UNCONNECTED: <n>`` (or ``KICAD_UNCONNECTED: ERR <why>`` when
no KiCad fills the pours -- graders treat that as "no oracle", never 0).
Exit codes follow the repo's gate convention: 0 clean, 4 when links remain,
3 when nobody filled the pours (NOT clean).

``--pairs-json`` writes each remaining link (net + both ends with
x/y/layer/kind) -- a machine-readable work list, so an endgame step can target
exact pad<->copper pairs instead of re-deriving them from the human-readable
--items text. On exit 3 NO pairs file is written, so a caller reading the path
unconditionally will see a stale or missing file. Check the exit first.
"""

from __future__ import annotations

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing', 'combined'], 'kind': 'instrument'}

import _path  # noqa: F401  (#522: makes ../py_router importable)

import argparse
import json
import sys


def missing_links(board_path: str):
    """([(net, end, end)], None): the links the board lacks (board_check.links),
    an end being (x, y, its layer or None, what it is); (None, why) where
    nobody fills its pours."""
    from board_check import links
    why = []
    its = links(board_path, why=why)
    return its, ' '.join(why) or None


def parse_pairs(links: list) -> list:
    """The links as join specs [{net, a, b}], each end {x, y, layer, kind}."""
    def end(e):
        return dict(zip(('x', 'y', 'layer', 'kind'), e))
    return [{'net': net, 'a': end(a), 'b': end(b)} for net, a, b in links]


def write_pairs_json(board_path: str, links: list, out_path: str) -> int:
    """Write the join work list to out_path; returns the pair count."""
    pairs = parse_pairs(links)
    with open(out_path, 'w', encoding='utf-8') as f:
        json.dump({'board': board_path, 'count': len(pairs), 'pairs': pairs},
                  f, indent=2)
    return len(pairs)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('board')
    ap.add_argument('--items', action='store_true',
                    help='print each missing link')
    ap.add_argument('--pairs-json', default=None, metavar='PATH',
                    help='write the links (net + both ends with '
                         'x/y/layer/kind) as a machine-readable work list')
    args = ap.parse_args()
    links, err = missing_links(args.board)
    if links is None:
        print(f'KICAD_UNCONNECTED: ERR {err}')
        return 3
    print(f'KICAD_UNCONNECTED: {len(links)}')
    if args.items:
        for net, *ends in links:
            print(f'  {net}: ' + ' <-> '.join(f"{what}{f' on {layer}' if layer else ''} @({x:.2f},{y:.2f})" for x, y, layer, what in ends))
    if args.pairs_json:
        np = write_pairs_json(args.board, links, args.pairs_json)
        print(f'KICAD_UNCONNECTED_PAIRS: {np} -> {args.pairs_json}')
    return 4 if links else 0


if __name__ == '__main__':
    import cli_banner; cli_banner.install()  # CMD/EXIT self-echo (run-5 c1)
    sys.exit(main())
