#!/usr/bin/env python3
"""The outline of a card edge that its connector draws, open towards the board, is an edge where it is drawn and nowhere else.

A connector's footprint draws the milled outline of its fingers on Edge.Cuts: round their outer ends, with the key notch, and open
where the fingers meet the board. KiCad's own reading of an outline closes such a path with a straight line, and so does ours
(kicad_parser._chain_segments_into_contours). The ring encloses the fingers' pads, so it is no hole but a milled edge
(drop_pad_containing_cutouts) -- and the line that closed it, which nobody drew, stood as a wall between the fingers and the slot
behind them: of 34 pairs one had a way. KiCad measures the edge clearance to what is drawn.

A synthetic board, the fingers' outline open to the right at x = 26, a slot's pads at x = 38:

  1. the milled edge runs along drawn lines only; it is no hole, and the pads stay on the board;
  2. check_drc takes a track across the open side, and reports one across the notch and one across the fingers' outer edge;
  3. the obstacle map has a way through the open side, and none across the notch;
  4. a pair is laid from the fingers to the slot, side by side, as straight as it goes;
  5. a ring drawn closed is read as before, and an outline of the board with a gap is still closed.

tests/test_open_edge_of_a_card_pcbnew.py asks the same of the board as the plugin reads it.

    python3 tests/test_open_edge_of_a_card.py
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
from check_drc import board_edge_geometry, make_off_board_test, run_drc  # noqa: E402
from kicad_parser import parse_kicad_pcb                                 # noqa: E402

NETS = ['', 'D_P', 'D_N', 'S']
OPEN_X = 26.0                                                            # (where the drawn path ends, above and below)
PATH = [(OPEN_X, 5), (12, 5), (12, 13), (25, 13), (25, 16), (12, 16), (12, 35), (OPEN_X, 35)]
FAILS = []


def check(what, ok, detail=''):
    print(('ok   ' if ok else 'FAIL ') + what + (f' -- {detail}' if detail != '' and not ok else ''))
    if not ok:
        FAILS.append(what)


def line(a, b, kind='gr'):
    return f'({kind}_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (stroke (width 0.1) (type solid)) (layer "Edge.Cuts"))'


def write(path, copper=(), closed=False, gap=False):
    """`closed`: the fingers' outline with its fourth side drawn too; `gap`: the board's own with its right side missing"""
    pad = lambda n, x, y, net, w, layer='F.Cu': (                        # noqa: E731
        f'  (pad "{n}" smd rect (at {x} {y}) (size {w} 0.7) (layers "{layer}") (net {NETS.index(net)} "{net}"))')
    part = lambda ref, its: f' (footprint "t:{ref}" (layer "F.Cu") (at 0 0)\n  (property "Reference" "{ref}" (at 0 -2) (layer "F.SilkS"))\n' \
        + '\n'.join(its) + ')'                                           # noqa: E731
    draw = [line(a, b, 'fp') for a, b in zip(PATH, PATH[1:] + (PATH[:1] if closed else []))]
    board = [(0, 0), (60, 0), (60, 40), (0, 40)]
    sides = [line(a, b) for a, b in zip(board, board[1:] + board[:1])]
    fingers = [pad(1, 18, 9, 'S', 6), pad(2, 18, 24, 'D_P', 6), pad(3, 18, 25, 'D_N', 6), pad(4, 18, 30, 'S', 6)]
    slot = [pad(1, 38, 24, 'D_P', 4), pad(2, 38, 25, 'D_N', 4), pad(3, 38, 30, 'S', 4)]
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0") (general (thickness 1.6)) (paper "A4")\n'
                ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (25 "Edge.Cuts" user))\n (setup (pad_to_mask_clearance 0))\n'
                + '\n'.join([f' (net {i} "{n}")' for i, n in enumerate(NETS)] + sides[:1] + sides[1 + gap:]
                            + [part('J2', draw + fingers), part('J3', slot), *copper]) + ')\n')
    return path


def track(a, b):
    return f' (segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width 0.2) (layer "F.Cu") (net 3) (uuid "{abs(hash((a, b))) % 10 ** 9}"))'


def read(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


def drawn(ring, lines):
    """whether every side of the ring is one of the `lines` drawn"""
    have = {frozenset(((float(ax), float(ay)), (float(bx), float(by)))) for (ax, ay), (bx, by) in lines}
    return all(frozenset((tuple(map(float, a)), tuple(map(float, b)))) in have for a, b in zip(ring, ring[1:] + ring[:1]))


def main():
    with tempfile.TemporaryDirectory() as td:
        at = lambda name, **k: write(os.path.join(td, name + '.kicad_pcb'), **k)                                # noqa: E731
        pcb = read(at('open'))
        bi, lines = pcb.board_info, list(zip(PATH, PATH[1:]))
        milled = bi.board_edge_contours or []
        # Mutation: the ring as it was closed -- a side from (26, 35) to (26, 5).
        check('1. one milled edge, each of its sides a line that is drawn', len(milled) == 1 and drawn(list(milled[0]), lines), milled)
        rings, _outer, cutouts = board_edge_geometry(bi)
        off = make_off_board_test(bi)
        check('1. ...no hole, and every pad on the board', not cutouts and not bi.board_cutouts and len(rings) == 2 and not [
            p for f in pcb.footprints.values() for p in f.pads if off and off(p.global_x, p.global_y)])

        def edges(name, *ends):
            with contextlib.redirect_stdout(io.StringIO()):
                rows = run_drc(at(name, copper=[track(*ends)]), clearance=0.2, quiet=True, print_summary=False, board_edge_clearance=0.5)
            return [v for v in rows if 'board-edge' in v['type']]
        check('2. a track across the open side is taken', not edges('across', (20, 30), (38, 30)))
        check('2. one across the notch is reported', edges('notch', (18, 9), (18, 30)))
        check('2. one across the fingers\' outer edge is reported', edges('outer', (18, 30), (6, 30)))

        from obstacle_map import GridObstacleMap, add_board_edge_obstacles
        from routing_config import GridCoord, GridRouteConfig
        cfg = GridRouteConfig(layers=['F.Cu', 'B.Cu'], grid_step=0.1, clearance=0.2, track_width=0.2, board_edge_clearance=0.5)
        obs, grid = GridObstacleMap(2), GridCoord(0.1)
        add_board_edge_obstacles(obs, pcb, cfg)
        shut = lambda x, y: [obs.is_blocked(*grid.to_grid(x, y), li) for li in (0, 1)]                           # noqa: E731
        check('3. a way through the open side, on both faces', not any(any(shut(x / 10, 24.5)) for x in range(210, 360)))
        check('3. ...and none across the notch or the outer edge', all(shut(18, 13) + shut(18, 16) + shut(12, 25) + shut(25, 14.5)))

        out = os.path.join(td, 'laid.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_router', 'route_diff.py'), at('pair'), out, '--nets', 'D_P', 'D_N',
                            '--layers', 'F.Cu', 'B.Cu', '--grid-step', '0.1', '--track-width', '0.2', '--diff-pair-gap', '0.2', '--clearance', '0.2',
                            '--via-size', '0.5', '--via-drill', '0.3', '--board-edge-clearance', '0.5', '--no-gnd-vias'],
                           capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=ROOT)
        said = re.findall(r'^JSON_SUMMARY: (\{.*\})', r.stdout, re.M)
        q = next(iter(json.loads(said[-1])['pair_reports']), {}) if said else {}
        mm, share = ((q.get('copper') or {}).get(k) or 0 for k in ('length_p_mm', 'coupled_share'))
        # Mutation: the wall -- no way at all within the board, or one round the end of it.
        check('4. a pair is laid from the fingers to the slot, side by side and straight', q.get('outcome') == 'coupled' and share > 0.7 and mm < 21,
              f'{q.get("outcome")}, {share}, {mm} mm; {(r.stdout + r.stderr)[-300:] if not said else ""}')

        ring = (read(at('shut', closed=True)).board_info.board_edge_contours or [[]])[0]
        check('5. a ring drawn closed keeps its four sides', len(ring) == len(PATH) and drawn(list(ring), lines + [(PATH[-1], PATH[0])]), ring)
        gap = read(at('gap', gap=True)).board_info
        check('5. the board\'s own outline with a side missing is still closed', [len(o) for o in gap.board_outlines] == [4], gap.board_outlines)
    print('FAILED ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
