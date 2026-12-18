#!/usr/bin/env python3
"""The frame a chain routes in: a rigid shift of the whole board, exact to the nanometre.

    python3 py_router/board_frame.py IN.kicad_pcb OUT.kicad_pcb --shift DX DY

WHY. The route steps route on a grid whose lines are the multiples of its step from the board's origin. A ball
array's escape vias stand beside its balls, a half pitch off them on each axis, so the channel between two
neighbouring vias runs along the ball row or column between them; between two vias of an array at its pitch it is
little wider than a track at the clearance, a few hundredths of a millimetre to spare. A grid passes such a channel
only where one of its lines lies inside that spare -- and every channel of one array lies the same distance off the
grid as its balls do. An array placed a few hundredths of a millimetre off the grid closes every channel of its field
to the coarse grid at once, which the fine grid, with a line twice as often, still finds.

The chain after the bus step therefore routes in the frame its arrays stand in (`array_frame`): the board shifted
so the arrays' ball rows and columns -- the field's channels -- fall on the coarse grid, every step of the chain run
on the shifted board, and the board it ships shifted back. Nothing on the board moves against anything else; only
the grid's lines move against the board.

A point is board-global inside a top-level item that is not a footprint (at any depth: a zone's outlines, a polygon's
points, an arc's three points), inside a zone a footprint owns (KiCad keeps those in board coordinates), and a
footprint's own placement; every other point inside a footprint is local to it and keeps its value. Each number keeps
its decimals (at least the shift's), so a board shifted and shifted back is the board it was, to the digit."""
from __future__ import annotations

import math
import os
import sys
from collections import defaultdict
from decimal import Decimal

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

_POINTS = ('start', 'end', 'center', 'mid', 'xy', 'at')
_NM = 1_000_000                 # nanometres in a millimetre: the board file's resolution


def _decimals(text):
    return len(text.split('.', 1)[1]) if '.' in text else 0


def _add(text, d, places):
    v = Decimal(text) + d
    out = f'{v:.{max(_decimals(text), places)}f}'
    return '0' if out.lstrip('-').strip('0.') == '' else out


def shift_text(txt, dx, dy):
    """TXT, a .kicad_pcb's text, with every board-global point shifted by (DX, DY) mm (decimal strings or numbers
    of at most six decimals: the file's nanometres)."""
    DX, DY = Decimal(str(dx)), Decimal(str(dy))
    places = max(_decimals(str(dx)), _decimals(str(dy)))
    out, i, n, stack, in_str = [], 0, len(txt), [], False
    while i < n:
        ch = txt[i]
        if in_str:
            if ch == '\\':
                out.append(txt[i:i + 2])
                i += 2
                continue
            if ch == '"':
                in_str = False
            out.append(ch)
            i += 1
            continue
        if ch == '"':
            in_str = True
        elif ch == ')':
            if stack:
                stack.pop()
        elif ch == '(':
            j = i + 1
            while j < n and txt[j] not in ' \t\r\n)(':
                j += 1
            name = txt[i + 1:j]
            depth = len(stack)          # 0: (kicad_pcb; 1: a top-level item; 2 and on: its fields
            top = stack[1] if depth >= 2 else None
            if (name in _POINTS and depth >= 2
                    and (top not in ('footprint', 'setup', 'general', 'layers') or 'zone' in stack)) \
                    or (name == 'at' and depth == 2 and top == 'footprint') \
                    or (name in ('aux_axis_origin', 'grid_origin') and top == 'setup'):
                k = txt.index(')', j)
                parts = txt[j:k].split()
                try:
                    Decimal(parts[0]), Decimal(parts[1])
                    num = True
                except Exception:       # noqa: BLE001 -- not a point after all
                    num = False
                if num:
                    rest = (' ' + ' '.join(parts[2:])) if len(parts) > 2 else ''
                    out.append(f'({name} {_add(parts[0], DX, places)} {_add(parts[1], DY, places)}{rest})')
                    i = k + 1
                    continue
            stack.append(name)
        out.append(ch)
        i += 1
    return ''.join(out)


def _mismatches(a, b, dx, dy, tol=1e-6):
    """What of board A does not stand on board B shifted by (dx, dy): pads, tracks, vias, zone outlines"""
    bad = []

    def near(p, q):
        return abs(p[0] + dx - q[0]) <= tol and abs(p[1] + dy - q[1]) <= tol
    for ref, f in a.footprints.items():
        g = b.footprints.get(ref)
        if g is None or len(g.pads) != len(f.pads):
            bad.append(f'footprint {ref}')
            continue
        bad += [f'pad {ref}.{p.pad_number}' for p, q in zip(f.pads, g.pads)
                if not near((p.global_x, p.global_y), (q.global_x, q.global_y))
                or abs(p.size_x - q.size_x) > tol or abs(p.size_y - q.size_y) > tol]
    if (len(a.segments), len(a.vias), len(a.zones)) != (len(b.segments), len(b.vias), len(b.zones)):
        bad.append('item counts')
    bad += ['track' for s, t in zip(a.segments, b.segments)
            if not near((s.start_x, s.start_y), (t.start_x, t.start_y))
            or not near((s.end_x, s.end_y), (t.end_x, t.end_y))]
    bad += ['via' for v, w in zip(a.vias, b.vias) if not near((v.x, v.y), (w.x, w.y))]
    bad += [f'zone {z.net_name} on {z.layer}' for z, w in zip(a.zones, b.zones)
            if len(z.polygon) != len(w.polygon) or not all(near(p, q) for p, q in zip(z.polygon, w.polygon))]
    return bad


def shift_board(src, dst, dx, dy, verify=True):
    """Write DST: board SRC shifted by (DX, DY) mm, its siblings beside it. VERIFY: every pad, track, via and zone
    outline of DST is SRC's shifted, or DST is removed and ValueError raised."""
    from copy_board import copy_siblings
    with open(src, encoding='utf-8', newline='') as fh:
        txt = fh.read()
    with open(dst, 'w', encoding='utf-8', newline='') as fh:
        fh.write(shift_text(txt, dx, dy))
    copy_siblings(src, dst)
    if verify:
        import contextlib
        from kicad_parser import parse_kicad_pcb
        with contextlib.redirect_stdout(sys.stderr):
            bad = _mismatches(parse_kicad_pcb(src), parse_kicad_pcb(dst), float(dx), float(dy))
        if bad:
            os.remove(dst)
            raise ValueError(f'{dst} is not {src} shifted by ({dx}, {dy}) mm: {len(bad)} item(s), '
                             + ', '.join(bad[:6]))
    return dst


def array_frame(pcb, slack, grid):
    """The shift (dx, dy) mm -- each at most half of GRID, to the nanometre -- the chain routes the arrays in SLACK
    ({ref: mm}) in, per axis: the one that puts the most balls on a row or column within its array's slack of a GRID
    line; of those, the one that puts those rows and columns furthest inside their slack (the least margin the
    greatest: a via of the field stands a micrometre or so off its place); then the smaller shift, then the negative.
    None (0) on an axis where the board's own frame puts every row or column inside its slack already. SLACK: per
    array, how far the track through the channel between two of its neighbouring escape vias may stand off the
    channel's middle (an array with none has no channel and no say). Returns (dx, dy, {'x': (columns on, columns),
    'y': (rows on, rows), 'arrays': [the arrays with a channel]})."""
    import numpy as np
    from bga_fanout.grid import analyze_bga_grid
    g_nm = int(round(grid * _NM))
    lines = {'x': defaultdict(int), 'y': defaultdict(int)}   # (array, line position in nm) -> its balls
    tol = {}
    for ref, s in slack.items():
        fp = pcb.footprints.get(ref)
        g = analyze_bga_grid(fp) if fp is not None else None
        if g is None or s * _NM < 1:         # (no spare: no channel a track passes, and no say)
            continue
        tol[ref] = int(math.floor(s * _NM + 1e-6))
        for p in fp.pads:
            if p.pad_type == 'np_thru_hole':
                continue
            lines['x'][(ref, int(round(p.global_x * _NM)))] += 1
            lines['y'][(ref, int(round(p.global_y * _NM)))] += 1
    shift, said = [], {}
    for ax in ('x', 'y'):
        keys = sorted(lines[ax])
        if not keys:
            shift.append(0)
            said[ax] = (0, 0)
            continue
        v = np.array([k[1] for k in keys], dtype=np.int64)
        w = np.array([lines[ax][k] for k in keys], dtype=np.int64)
        t_ = np.array([tol[k[0]] for k in keys], dtype=np.int64)
        # every shift a line's middle stands on the grid at, and every 10 nm between
        exact = np.unique(np.concatenate([[0], (-v) % g_nm]))
        cand = np.unique(np.concatenate([exact, np.arange(0, g_nm, 10)]))
        cand = np.where(cand > g_nm // 2, cand - g_nm, cand)
        r = (v[:, None] + cand[None, :]) % g_nm
        off = np.minimum(r, g_nm - r)
        ok = off <= t_[:, None]
        balls = (ok * w[:, None]).sum(axis=0)
        least = np.where(ok, t_[:, None] - off, np.iinfo(np.int64).max).min(axis=0)
        least = np.where(balls > 0, least, -1)
        # (no shift on an axis the board's own frame already puts every row or column of them inside its spare)
        zero = int(np.flatnonzero(cand == 0)[0])
        best = 0 if ok[:, zero].all() else int(cand[np.lexsort((cand, np.abs(cand), -least, -balls))[0]])
        shift.append(best)
        said[ax] = (int(ok[:, list(cand).index(best)].sum()), len(keys))
    said['arrays'] = sorted(tol)
    return shift[0] / _NM, shift[1] / _NM, said


def nm_text(mm):
    """MM as the file writes it: a decimal string of at most six places, no exponent"""
    return f'{Decimal(int(round(mm * _NM))) / _NM:f}'


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--shift', nargs=2, required=True, metavar=('DX', 'DY'),
                   help='the shift in mm (at most six decimals)')
    args = p.parse_args()
    try:
        shift_board(os.path.abspath(args.input), os.path.abspath(args.output), *args.shift)
    except ValueError as e:
        print(f'board_frame: REFUSED: {e}', flush=True)
        return 2
    print(f'board_frame: {os.path.basename(args.output)} = {os.path.basename(args.input)} shifted by '
          f'({args.shift[0]}, {args.shift[1]}) mm, every pad, track, via and zone outline checked', flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
