"""For tests: a whole board shifted rigidly, to the nanometre (shift_board).

A point is board-global inside a top-level item that is not a footprint (at any depth: a zone's outlines, a polygon's
points, an arc's three points), inside a zone a footprint owns (KiCad keeps those in board coordinates), and a
footprint's own placement; every other point inside a footprint is local to it and keeps its value. Each number keeps
its decimals (at least the shift's), so a board shifted and shifted back is the board it was, to the digit."""
from __future__ import annotations

import os
import sys
from decimal import Decimal

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router'))

_POINTS = ('start', 'end', 'center', 'mid', 'xy', 'at')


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


def shift_board(src, dst, dx, dy):
    """Write DST: board SRC shifted by (DX, DY) mm, its siblings beside it"""
    from copy_board import copy_siblings
    with open(src, encoding='utf-8', newline='') as fh:
        txt = fh.read()
    with open(dst, 'w', encoding='utf-8', newline='') as fh:
        fh.write(shift_text(txt, dx, dy))
    copy_siblings(src, dst)
    return dst
