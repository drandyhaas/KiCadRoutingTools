#!/usr/bin/env python3
"""The parser's and the writer's fast paths over footprint drawings give what the plain walks give.

find_matching_paren matches a flat fp_* shape whole (one regex) instead of walking its parens, and the points of an
outline or a fill by the hundreds; _iter_zone_spans finds
the zone headers from each '(zone' instead of trying its pattern at every line break; the footprint copper pass skips
a shape with no quoted name ending .Cu; strip_zero_length_edge_cuts leaves unwalked a line with no "Edge.Cuts" within
its reach. Each is held here to the walk it replaces, on text made to trip it."""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
import kicad_parser as kp  # noqa: E402
import kicad_writer as kw  # noqa: E402

FAILS = []


def check(name, ok, detail=''):
    print(('PASS  ' if ok else 'FAIL  ') + name + (f' -- {detail}' if detail and not ok else ''))
    if not ok:
        FAILS.append(name)


def walk(content, open_idx):
    """find_matching_paren's contract, character by character: the index past the paren matching the one at
    open_idx, parens inside quoted strings skipped, backslash escapes honoured; len(content) with none"""
    depth, i, n, instr = 0, open_idx, len(content), False
    while i < n:
        c = content[i]
        if instr:
            if c == '\\':
                i += 2
                continue
            if c == '"':
                instr = False
        elif c == '"':
            instr = True
        elif c == '(':
            depth += 1
        elif c == ')':
            depth -= 1
            if depth == 0:
                return i + 1
        i += 1
    return n


LINE = '(fp_line\n\t\t\t(start 1.5 -2)\n\t\t\t(end 3 4.25)\n\t\t\t(stroke\n\t\t\t\t(width 0.1)\n\t\t\t\t(type solid)\n\t\t\t)\n\t\t\t(layer "User.9")\n\t\t\t(uuid "aa-bb")\n\t\t)'
CASES = {
    'a flat line': LINE,
    'a flat circle with a fill': '(fp_circle (center 0 0) (end 1 0) (stroke (width 0.05) (type default)) (fill no) (layer "F.Fab") (uuid "u"))',
    'a poly, its points nested two deep': '(fp_poly (pts (xy 0 0) (xy 1 0) (xy 1 1)) (stroke (width 0) (type solid)) (fill yes) (layer "F.Cu") (uuid "p"))',
    'a paren inside a quoted layer name': '(fp_line (start 0 0) (end 1 1) (stroke (width 0.1) (type solid)) (layer "odd)name(") (uuid "x"))',
    'an escaped quote inside a string': '(fp_line (start 0 0) (end 1 1) (stroke (width 0.1) (type solid)) (layer "a\\"b)") (uuid "x"))',
    'a text, atoms before its children': '(fp_text user "REF(1" (at 0 0) (layer "F.SilkS") (uuid "t"))',
    'an unclosed shape': '(fp_line (start 0 0) (end 1 1) (layer "F.Cu")',
    'a fill of 1300 points': '(zone (net_name "A(1)") (filled_polygon (layer "F.Cu") (pts\n' + '\t(xy 1.5 -2) (xy 0 3)\n' * 650 + ')) (uuid "z"))',
    'points of another kind among them': '(polygon (pts (xy 1 2) (xy 3 4) (arc (start 0 0) (mid 1 1) (end 2 0)) (xy 5 6) (xy "7)" 8) (xy 9 9)))',
    'a shape with a bare child atom': '(fp_rect (start 0 0) (end 1 1) locked (layer "F.Cu") (uuid "r"))',
}
for name, blk in CASES.items():
    # ...alone, and inside a footprint block with shapes before and after it
    fp = '(footprint "x" (layer "F.Cu") ' + LINE + ' ' + blk + ' ' + LINE + ' (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu")))  tail'
    check(f'find_matching_paren: {name}, asked of the shape', kp.find_matching_paren(blk, 0) == walk(blk, 0),
          f'{kp.find_matching_paren(blk, 0)} != {walk(blk, 0)}')
    check(f'find_matching_paren: {name}, inside a footprint', kp.find_matching_paren(fp, 0) == walk(fp, 0),
          f'{kp.find_matching_paren(fp, 0)} != {walk(fp, 0)}')
    for m in re.finditer(r'\(fp_', fp):
        if kp.find_matching_paren(fp, m.start()) != walk(fp, m.start()):
            check(f'find_matching_paren: {name}, from the shape at {m.start()}', False)
FLAT = getattr(kp, '_FLAT_FP_SHAPE', None)
check('the parser has the flat pattern', FLAT is not None)
if FLAT is not None:
    check('the flat pattern takes the drawings a board is full of', FLAT.match(LINE) is not None
          and FLAT.match(LINE).end() == len(LINE))
    DEEP = '(fp_poly (pts (arc (start 0 0) (mid 1 1) (end 2 0)) (xy 3 3)) (stroke (width 0) (type solid)) (layer "F.Cu") (uuid "d"))'
    check('...and leaves a shape nested deeper to the walk, which ends it where it ends',
          FLAT.match(DEEP) is None and kp.find_matching_paren(DEEP, 0) == walk(DEEP, 0) == len(DEEP))

ZONES = ('(kicad_pcb\n\t(zone (net 0) (layer F.Cu))\r\n\t(zone\n\t\t(net 1)\n\t)\n  (zone(net 2))\n\t\t(zone (keepout))\nx (zone no)\n'
         '\t(zones 3)\n\t(zone_connect 1)\n(zone\t(net 4))\n\t(property "a" "\n\t(zone (in a string))")\n)')
want = [(m.start(), m.end(), m.group(1)) for m in re.finditer(r'\r?\n([\t ]*)\(zone(?=[\s(])', ZONES)]
ZS = getattr(kp, '_zone_starts', None)
check('the parser finds the zone headers from each "(zone"', ZS is not None)
if ZS is not None:
    got = [(m.start(), m.end(), m.group(1)) for m in ZS(ZONES)]
    check(f'the zone headers found from each "(zone" are the scan\'s ({len(want)})', got == want and len(want) >= 5, f'{got} != {want}')
    check('a text with no zone gives none', list(ZS('(kicad_pcb (zones))')) == [])

EDGE = ('(kicad_pcb\n' + ''.join(f'\t(fp_line (start {i} 0) (end {i} 0) (layer "User.9"))\n' for i in range(50))
        + '\t(gr_line (start 1 1) (end 1 1) (layer "Edge.Cuts"))\n\t(gr_line (start 1 1) (end 2 1) (layer "Edge.Cuts"))\n'
        + '\t(fp_line (start 5 5) (end 5 5) (stroke (width 0.1)) (layer "Edge.Cuts"))\n'
        + '\t(fp_line (start 7 7) (end 7 7) ' + '(x 1) ' * 900 + '(layer "Edge.Cuts"))\n)')
import contextlib  # noqa: E402
import io  # noqa: E402
with contextlib.redirect_stdout(io.StringIO()):
    out = kw.strip_zero_length_edge_cuts(EDGE)
check('zero-length outline lines go, the rest stay', out.count('"Edge.Cuts"') == 2 and out.count('"User.9"') == 50
      and '(start 1 1) (end 2 1)' in out and '(start 5 5)' not in out and '(start 7 7)' in out)
check('a text with no outline layer comes back as it is', kw.strip_zero_length_edge_cuts(EDGE.replace('Edge.Cuts', 'Dwgs')) ==
      EDGE.replace('Edge.Cuts', 'Dwgs'))

print(f'\n{"FAILED: " + ", ".join(FAILS) if FAILS else "ALL PASS"}')
sys.exit(1 if FAILS else 0)
