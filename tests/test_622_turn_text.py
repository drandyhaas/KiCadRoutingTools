#!/usr/bin/env python3
"""A board's text turned by quarter turns is the text the reader that went through it character by character wrote
(awx/flow_frame.py: turn_text, which steps over the lists that hold nothing to turn).

  python3 tests/test_622_turn_text.py

Every bus's board is turned into the bus's frame, and back, and once more for its capture: three times a bus. Read one
character at a time a 39 MB board took 2.7 s a turn, nearly all of it a part's drawing, of which nothing turns.

1. the old reader, kept here, writes the same text: on the repository's own boards, in all four turns;
2. ...of the points a board has at every depth: a zone's outline, a zone within a part, a part's own place with and
   without an angle, a pad's angle, a text's;
3. ...on scrambled lists from a fixed seed: brackets and quotes within strings, a backslash before a quote, two before
   one, names with a quote in them, points with one number or none, text that ends within a string or a list, more
   ends of lists than beginnings;
4. a turn and the turn back give the board back, where its numbers are written as KiCad writes them;
5. a part's place spelled as KiCad 11 spells it, `(transform (translate x y) (rotate r) (scale 1 1))`: the same turned
   board, on the repository's own in all four turns, and turn_file, which reads what it wrote, finds nothing amiss.
"""
import contextlib
import io
import os
import random
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
try:
    import flow_frame as ff
except ImportError as e:
    print(f'SKIP: {e}')
    sys.exit(77)

BAD = []
N = [0]


def check(what, got, want=True):
    N[0] += 1
    if got != want:
        BAD.append(what)
    print(('ok   ' if got == want else 'FAIL ') + what + ('' if got == want else f': {got!r}, wanted {want!r}'))


def by_character(txt, k, cx, cy):
    """turn_text as it stood, one character at a time"""
    deg = (90.0 * k) % 360.0
    ABS_ANGLE_PARENTS = ('pad', 'fp_text', 'property')

    def rot(x, y):
        dx, dy = ff._q(x - cx, y - cy, k)
        return cx + dx, cy + dy

    def nums_of(j):
        kk = txt.index(')', j)
        parts = txt[j:kk].split()
        try:
            return kk, parts, [float(v) for v in parts]
        except ValueError:
            return kk, parts, None

    out = []
    i, n = 0, len(txt)
    stack = []
    in_string = False
    while i < n:
        ch = txt[i]
        if in_string:
            out.append(ch)
            if ch == '"' and txt[i - 1] != '\\':
                in_string = False
            i += 1
            continue
        if ch == '"':
            in_string = True
            out.append(ch)
            i += 1
            continue
        if ch == ')':
            if stack:
                stack.pop()
            out.append(ch)
            i += 1
            continue
        if ch != '(':
            out.append(ch)
            i += 1
            continue
        j = i + 1
        while j < n and txt[j] not in ' \t\n)(':
            j += 1
        name = txt[i + 1:j]
        parent = stack[-1] if stack else None
        in_fp = 'footprint' in stack
        if name in ff.POINT_TOKENS:
            if in_fp and name == 'at' and parent in ABS_ANGLE_PARENTS \
                    and stack[-2] == 'footprint':
                kk, parts, nums = nums_of(j)
                if nums and len(nums) >= 2:
                    a0 = nums[2] if len(nums) > 2 else 0.0
                    out.append(f'({name} {parts[0]} {parts[1]} {(a0 - deg) % 360:g})')
                    i = kk + 1
                    continue
            is_global = (not in_fp) \
                or (name == 'at' and parent == 'footprint' and len(stack) == 2) \
                or ('zone' in stack)
            if is_global:
                kk, parts, nums = nums_of(j)
                if nums and len(nums) >= 2:
                    x, y = rot(nums[0], nums[1])
                    rest = ''
                    if name == 'at' and parent == 'footprint' and len(nums) == 2:
                        rest = f' {(-deg) % 360:g}'
                    elif len(nums) > 2:
                        if name == 'at':
                            rest = f' {(nums[2] - deg) % 360:g}'
                        else:
                            rest = ' ' + ' '.join(f'{v:g}' for v in nums[2:])
                    out.append(f'({name} {ff._fmt(x)} {ff._fmt(y)}{rest})')
                    i = kk + 1
                    continue
        out.append('(')
        stack.append(name)
        i += 1
    return ''.join(out)


TURNS = ((0, 0.0, 0.0), (1, 101.3, 87.6), (2, 150.0, 100.0), (3, 33.4, 210.7))

# 1. whole boards
for name in ('esp_prog', 'splitflap_driver', 'tigard', 'watchy', 'glasgow_revC'):
    path = os.path.join(ROOT, 'kicad_files', name + '.kicad_pcb')
    if not os.path.isfile(path):
        continue
    with open(path, encoding='utf-8') as f:
        txt = f.read()
    got = [ff.turn_text(txt, *t) == by_character(txt, *t) for t in TURNS]
    check(f'1. {name}: the old reader\'s text in all four turns', got, [True] * 4)
check('1. ...boards read', N[0], 5)

# 2. a point at every depth
SMALL = '''(kicad_pcb (version 20240108) (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (footprint "lib:part (one)" (layer "F.Cu") (uuid "a") (at 10 20)
    (property "Reference" "U1" (at 0 -1.5 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
    (fp_text user "a \\"quoted\\" (word" (at 1 2 90) (layer "F.Fab"))
    (fp_line (start -1 -1) (end 1 1) (stroke (width 0.1) (type solid)) (layer "F.SilkS") (uuid "b"))
    (fp_poly (pts (xy 0 0) (xy 1 0) (xy 1 1)) (stroke (width 0) (type solid)) (fill solid) (layer "F.Cu"))
    (pad "1" smd rect (at 0.5 0.25) (size 1 0.5) (layers "F.Cu"))
    (pad "2" smd rect (at 0.5 -0.25 45) (size 1 0.5) (drill (offset 0.1 0)) (layers "F.Cu"))
    (zone (net 0) (layer "F.Cu") (keepout (tracks not_allowed)) (polygon (pts (xy 9 19) (xy 11 19) (xy 11 21))))
    (model "x.step" (offset (xyz 0 0 0)) (rotate (xyz 0 0 90))))
  (footprint "lib:two" (layer "B.Cu") (at 30 20 270) (pad "1" thru_hole circle (at 0 0) (size 1 1)))
  (gr_poly (pts (xy 1 2) (xy 3 4)) (layer "F.Cu"))
  (gr_arc (start 1 1) (mid 2 2) (end 3 1) (stroke (width 0.1) (type solid)) (layer "Edge.Cuts"))
  (gr_circle (center 5 5) (end 6 5) (layer "Edge.Cuts"))
  (gr_text "at (at 1 2)" (at 7 8 180) (layer "F.SilkS"))
  (segment (start 1.5 2.25) (end 3 4) (width 0.2) (layer "F.Cu") (net 1) (uuid "c"))
  (via (at 3 4) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))
  (zone (net 1) (layer "F.Cu") (polygon (pts (xy 0 0) (xy 9 0) (xy 9 9)))
    (filled_polygon (layer "F.Cu") (pts (xy 0.5 0.5) (xy 8.5 0.5) (xy 8.5 8.5)))))
'''
got = [ff.turn_text(SMALL, *t) for t in TURNS]
check('2. a small board with a point at every depth: the old reader\'s text', got == [by_character(SMALL, *t) for t in TURNS])
q = got[1]
check('2. ...a part\'s place turned and given its angle, its line left as drawn',
      '(at 168.9 -3.7 270)' in q and '(start -1 -1) (end 1 1)' in q, True)
check('2. ...a pad\'s angle, a text\'s, a zone\'s outline within a part, a track',
      all(s in q for s in ('(at 0.5 0.25 270)', '(at 0.5 -0.25 315)', '(at 1 2 0)', '(xy 169.9 -4.7)', '(start 186.65 -12.2)')), True)
check('2. ...a point named in a string is none', '"at (at 1 2)"' in q, True)

# 3. scrambled lists
rnd = random.Random(622)
NAMES = ('footprint', 'zone', 'pad', 'property', 'fp_text', 'fp_line', 'at', 'at', 'start', 'end', 'xy', 'pts', 'stroke', 'width', 'atx', 'a"t',
         'kicad_pcb', 'segment', 'center', 'mid', '')
WORDS = ('1', '-2.5', '90', '0.000001', '1e2', 'solid', '"F.Cu"', '"a (b"', '"c) d"', '"e \\" f"', '"\\\\"', '""', '"at 1 2"', '|xx|', '"g\\\\" h"')


def scrambled(depth):
    name = rnd.choice(NAMES)
    s = '(' + name + rnd.choice((' ', '\n  ', '\t', '')) + ' '.join(
        rnd.choice(('1.5', '2', '-3.25', '270')) if name in ff.POINT_TOKENS and rnd.random() < 0.9 else rnd.choice(WORDS) for _ in range(rnd.randint(0, 4)))
    if depth and not (name in ff.POINT_TOKENS and rnd.random() < 0.9):
        s += ''.join(rnd.choice(('', ' ', '\n')) + scrambled(depth - 1) for _ in range(rnd.randint(0, 4)))
    return s + ')'


wrong = errors = turned = 0
for _ in range(4000):
    txt = scrambled(rnd.randint(1, 6))
    if rnd.random() < 0.3:
        txt = txt[:rnd.randint(1, len(txt))]        # (ends within a string, a list, a name)
    if rnd.random() < 0.2:
        i = rnd.randint(0, len(txt))
        txt = txt[:i] + rnd.choice((')', '(', '"', '\\', '))')) + txt[i:]
    t = rnd.choice(TURNS)
    try:
        want = by_character(txt, *t)
    except ValueError:                              # (a point whose list never ends: no text to write)
        want = None
    try:
        got = ff.turn_text(txt, *t)
    except ValueError:
        got = None
    errors += want is None
    turned += want is not None and want != txt
    wrong += got != want
    if got != want and wrong <= 2:
        print(f'   {txt!r}\n   {t}: {got!r}\n   wanted {want!r}')
check('3. scrambled text: the old reader\'s, or its error', wrong, 0)
check('3. ...some of it turned, some of it no text at all', turned > 1000 and errors > 200)

# 4. there and back
there = ff.turn_text(SMALL, 1, 40.0, 30.0)
back = ff.turn_text(there, -1, 40.0, 30.0)
check('4. a turn and the turn back: the board, each angle written out',
      back.replace(' 0)', ')') == ff.turn_text(SMALL, 0, 40.0, 30.0).replace(' 0)', ')') and there != SMALL)

# 5. KiCad 11's word for a part's place
from kicad_parser import footprint_at_match, iter_footprint_blocks  # noqa: E402


def places(txt, spell):
    """TXT with each part's own place spelled by SPELL(x, y, r)"""
    out, pos = [], 0
    for start, _end, block, _raw, _key in iter_footprint_blocks(txt):
        m = footprint_at_match(block)
        out += (txt[pos:start + m.start()], spell(m[1], m[2], m[3] or '0'))
        pos = start + m.end()
    return ''.join(out) + txt[pos:]


def as_11(x, y, r):
    return f'(transform\n\t\t\t(translate {x} {y})\n\t\t\t(rotate {r})\n\t\t\t(scale 1 1)\n\t\t)'


def plain(x, y, r):
    return f'<{float(x):.6f} {float(y):.6f} {float(r) % 360:.6f}>'


with tempfile.TemporaryDirectory() as d:
    for name in ('esp_prog', 'splitflap_driver', 'watchy'):
        path = os.path.join(ROOT, 'kicad_files', name + '.kicad_pcb')
        with open(path, encoding='utf-8') as f:
            txt = f.read()
        new = places(txt, as_11)
        got = [places(ff.turn_text(new, *t), plain) == places(ff.turn_text(txt, *t), plain) for t in TURNS]
        check(f'5. {name} as KiCad 11 writes it: the same board in all four turns', got, [True] * 4)
        src = os.path.join(d, name + '.kicad_pcb')
        with open(src, 'w', encoding='utf-8') as f:
            f.write(new)
        with contextlib.redirect_stdout(io.StringIO()):
            bad = ff.turn_file(src, os.path.join(d, name + '_turned.kicad_pcb'), 1, 100.0, 100.0)
        check(f'5. ...{name}: turned as a file, read again, nothing amiss', bad, [])

print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
sys.exit(1 if BAD else 0)
