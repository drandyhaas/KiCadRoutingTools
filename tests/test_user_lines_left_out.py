#!/usr/bin/env python3
"""THE LINES A FOOTPRINT DRAWS ON THE USER'S OWN LAYERS ARE LEFT OUT BEFORE A BOARD'S TEXT IS READ (kicad_parser.without_user_lines), and what is
read is the same.

  python3 tests/test_user_lines_left_out.py

A library may draw each part's body line by line on User.9: 389,000 lines, 70 of the 75 MB of one board. No reader asks for them.

1. Of a footprint's lines those on User.1 to User.45 go, and nothing else: its lines on copper, courtyard, fab and board edge stay, and so do a line
   drawn beside the parts (a guide corridor on User.1), a text on User.9 and a line of the same words inside a string.
2. The board read with those lines is the board read without them, in every field; a board of the repo with a part's body drawn so as well.
3. A board in KiCad's older layout, an element a line, is read as it was.
4. The copy KiCad is asked about goes without them too (kicad_exact_fill.stage_bare): the fill it makes and the links it misses are the same.
   A board that is handed on, filled or not, has every line it came with. (Needs KiCad; left out without it, and said.)
"""
import contextlib
import io
import os
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'rust_router')]
import kicad_parser as K  # noqa: E402

BAD, N = [], [0]


def check(what, ok, detail=''):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {detail}'))


def line(layer, k, tabs=2, word='fp_line'):
    t = '\t' * tabs
    return (f'{t}({word}\n{t}\t(start {k} 0)\n{t}\t(end {k} 1.5)\n{t}\t(stroke\n{t}\t\t(width 0.1)\n{t}\t\t(type solid)\n{t}\t)\n'
            f'{t}\t(layer "{layer}")\n{t}\t(uuid "00000000-0000-0000-{tabs:04d}-{abs(hash((layer, k))) % 10 ** 12:012d}")\n{t})\n')


def board(user):
    """a board of two parts and a guide line, with USER lines on the parts' user layers"""
    def part(ref, x):
        idle = ''.join(line(f'User.{1 + k % 45}', k / 100) for k in range(user))
        return (f'\t(footprint "t:R"\n\t\t(layer "F.Cu")\n\t\t(uuid "00000000-0000-0000-0000-0000000000{x:02d}")\n\t\t(at {x} 10)\n'
                f'\t\t(property "Reference" "{ref}"\n\t\t\t(at 0 -2 0)\n\t\t\t(layer "F.SilkS")\n\t\t)\n'
                '\t\t(property "Note" "(fp_line on (layer \\"User.9\\")"\n\t\t\t(at 0 2 0)\n\t\t\t(layer "User.9")\n\t\t)\n\t\t(attr smd)\n'
                + idle + line('F.CrtYd', -2) + line('F.Cu', 0.2) + line('F.Fab', 3) + line('Edge.Cuts', 4) + idle
                + '\t\t(fp_text user "body"\n\t\t\t(at 0 0 0)\n\t\t\t(layer "User.9")\n\t\t)\n'
                f'\t\t(pad "1" smd rect\n\t\t\t(at 0 0)\n\t\t\t(size 1 1)\n\t\t\t(layers "F.Cu" "F.Mask")\n\t\t\t(net "A")\n\t\t)\n\t)\n')
    return ('(kicad_pcb\n\t(version 20260206)\n\t(generator "pcbnew")\n\t(general\n\t\t(thickness 1.6)\n\t)\n\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(2 "B.Cu" signal)\n'
            '\t\t(25 "Edge.Cuts" user)\n\t\t(39 "User.1" user)\n\t\t(55 "User.9" user)\n\t)\n' + part('R1', 10) + part('R2', 20)
            + line('User.1', 5, tabs=1, word='gr_line') + ''.join(
                f'\t(gr_line\n\t\t(start {a} {b})\n\t\t(end {c} {d})\n\t\t(stroke\n\t\t\t(width 0.1)\n\t\t\t(type default)\n\t\t)\n\t\t(layer "Edge.Cuts")\n\t)\n'
                for a, b, c, d in ((0, 0, 30, 0), (30, 0, 30, 20), (30, 20, 0, 20), (0, 20, 0, 0))) + ')\n')


def read(text, tmp):
    path = os.path.join(tmp, 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        pcb = K._parse_kicad_pcb(path, 'User.1', 'User.2')
    return {f: repr(v) for f, v in vars(pcb).items()}


def main():
    full, bare = board(40), board(0)
    check('1. the lines on the user layers go, and nothing else', K.without_user_lines(full) == bare != full and K.without_user_lines(bare) == bare
          and bare.count('(fp_line\n') == 8 and '(gr_line\n\t\t(start 5 0)' in bare, len(K.without_user_lines(full)) - len(bare))
    with tempfile.TemporaryDirectory() as tmp:
        a, was = read(full, tmp), K.without_user_lines
        K.without_user_lines = lambda t: t
        try:
            b = read(full, tmp)
        finally:
            K.without_user_lines = was
        check('2. read with them and without: the same in every field', a == b and 'User.1' in a['guide_paths'], [k for k in a if a[k] != b[k]])
        src = open(os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb'), encoding='utf-8').read()
        drawn, n = re.subn(r'\n\t\t\(pad ', '\n' + ''.join(line('User.9', k / 50) for k in range(30)).rstrip('\n') + r'\n\t\t(pad ', src)
        c, d = read(src, tmp), read(drawn, tmp)
        check('2. ...a routed board of the repo with bodies drawn on User.9 as well', n > 20 and c == d and K.without_user_lines(drawn) == src, (n, [k for k in c if c[k] != d[k]]))
        old = '(kicad_pcb (version 20211014) (generator pcbnew)\n  (footprint "t:R" (layer "F.Cu")\n    (fp_line (start 0 0) (end 1 0) (layer "User.9") (width 0.1))\n  )\n)\n'
        check('3. the older layout is left as it is', K.without_user_lines(old) == old)


def kicad():
    import kicad_exact_fill as F
    from kicad_oracle import find_kicad_cli, kicad_unconnected
    cli = find_kicad_cli(warn=False)
    if cli is None:
        print('     4. left out: no KiCad here')
        return
    src = os.path.join(ROOT, 'kicad_files', 'sonde_u.kicad_pcb')
    text = open(src, encoding='utf-8').read()
    drawn, n = re.subn(r'\n\t\t\(pad ', '\n' + ''.join(line('User.9', k / 50) for k in range(30)).rstrip('\n') + r'\n\t\t(pad ', text)
    lines = lambda t: t.count('\n\t\t(fp_line\n')                                                                        # noqa: E731
    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
        a, b, bare, whole = (os.path.join(tmp, f'{k}.kicad_pcb') for k in ('a', 'b', 'bare', 'whole'))
        for path, t in ((a, text), (b, drawn)):
            with open(path, 'w', encoding='utf-8') as f:
                f.write(t)
        F.stage_bare(b, bare)
        fills, links = [F.refill_islands_ex(p, project_from=src)[0] for p in (a, b)], [kicad_unconnected(p, cli, project_from=src) for p in (a, b)]
        done = F.write_filled_board(b, whole, project_from=src)
        had, has = lines(open(b, encoding='utf-8').read()), lines(open(whole, encoding='utf-8').read())
        short = open(bare, encoding='utf-8').read()
    check('4. the copy KiCad is asked about has none of the lines', n > 20 and short == text)
    check('4. ...its fill and its missing links are the same', fills[0] and fills[0] == fills[1] and links[0] == links[1] is not None, (fills[0] and len(fills[0]), links))
    check('4. ...and a board that is handed on filled has them all', done.ok and had == has > 600, (done, had, has))


if __name__ == '__main__':
    main()
    kicad()
    print(f'{N[0] - len(BAD)} of {N[0]} checks hold' + (': FAIL ' + '; '.join(BAD) if BAD else ''))
    sys.exit(1 if BAD else 0)
