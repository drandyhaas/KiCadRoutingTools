"""A pad's copper is sampled against the outline only where its box comes near an edge.

check_assembly sampled every pad's perimeter against every edge of an outline that is no
rectangle, and every body's box edge by edge: most of its time on a large board.
`EdgeCopperContext._inside` answers from the pad's box where that is clear of every edge, and the
answers stay those of the sampled check.
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_placer'))
import _path  # noqa: E402,F401
from check_drc import _seg_seg_dist_coords, check_pad_board_edge  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from placement.legality import BoardOutlineGate, EdgeCopperContext  # noqa: E402



def board(path):
    """40 x 40 mm with corners of 6 mm radius, and two-pad parts all over it, the
    outer ones at the edge."""
    k = 6 * (1 - 0.5 ** 0.5)
    lines = [((6, 0), (34, 0)), ((40, 6), (40, 34)), ((34, 40), (6, 40)), ((0, 34), (0, 6))]
    arcs = [((34, 0), (40 - k, k), (40, 6)), ((40, 34), (40 - k, 40 - k), (34, 40)),
            ((6, 40), (k, 40 - k), (0, 34)), ((0, 6), (k, k), (6, 0))]
    stroke = '(stroke (width 0.05) (type default)) (layer "Edge.Cuts"))\n'
    s = ('(kicad_pcb (version 20240108) (generator pcbnew)\n  (layers (0 "F.Cu" signal)'
         ' (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n  (net 0 "")\n')
    s += ''.join(f'  (gr_line (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) {stroke}' for a, b in lines)
    s += ''.join(f'  (gr_arc (start {a[0]} {a[1]}) (mid {m[0]} {m[1]}) (end {b[0]} {b[1]}) {stroke}' for a, m, b in arcs)
    for i in range(12):
        for j in range(12):
            s += (f'  (footprint "R" (layer "F.Cu") (at {1.4 + 3.4 * i} {0.7 + 3.5 * j} {30 * (i % 3)})\n'
                  f'    (property "Reference" "R{12 * i + j}" (at 0 0) (layer "F.SilkS"))\n'
                  + ''.join(f'    (pad "{n}" smd roundrect (at {x} 0) (size 0.8 0.9) (roundrect_rratio 0.25)'
                            f' (layers "F.Cu"))\n' for n, x in ((1, -0.8), (2, 0.8))) + '  )\n')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(s + ')\n')


def main():
    with tempfile.TemporaryDirectory() as td, contextlib.redirect_stdout(io.StringIO()):
        path = os.path.join(td, 'b.kicad_pcb')
        board(path)
        pcb = parse_kicad_pcb(path)
        ctxs = {q: EdgeCopperContext(pcb, q, path) for q in (0.3, 1.0)}
    wrong, pads, near = [], 0, 0
    for required, ctx in ctxs.items():
        asked, sampled = [], ctx._check_pad_board_edge
        ctx._check_pad_board_edge = lambda *a: asked.append(a[0]) or sampled(*a)
        for fp in pcb.footprints.values():
            for got in ctx.pad_copper(fp):
                if got.basis != 'sampled':
                    continue
                pads += 1
                hit, amount, edge = check_pad_board_edge(got.pad, ctx.rings, ctx.outer, ctx.cutouts,
                                                         required, ctx.bounds_measured, 0.0)
                near += hit
                if (got.amount_mm, got.edge) != (amount if hit else 0.0, edge):
                    wrong.append((got.pad.component_ref, got.pad.pad_number, got.amount_mm, amount))
        measured = len(asked)
    gate = BoardOutlineGate(pcb.board_info, 0.5)
    for fp in list(pcb.footprints.values())[:40]:
        r = (fp.x - 1.5, fp.y - 1.0, fp.x + 1.5, fp.y + 1.0)
        sides = ((r[0], r[1], r[2], r[1]), (r[2], r[1], r[2], r[3]),
                 (r[2], r[3], r[0], r[3]), (r[0], r[3], r[0], r[1]))
        if gate.edge_clearance(r) != min(_seg_seg_dist_coords(*s, *e) for s in sides for e in gate.edges()):
            wrong.append((fp.reference, r))
    ok = not wrong and pads > 200 and near > 0 and measured < pads / 2 / 2
    print(f"{'PASS' if ok else 'FAIL'}: {pads} readings, {near} short of the edge's clearance, {len(wrong)} "
          f"differ {wrong[:2]}; {measured} of {pads // 2} pads sampled at 1 mm")
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
