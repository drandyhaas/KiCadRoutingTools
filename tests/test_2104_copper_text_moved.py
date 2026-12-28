#!/usr/bin/env python3
"""#2104: board text left on ANY copper layer is moved off copper by the writer.

Board text (`gr_text`, `gr_text_box`) is not modelled as copper, so a text left
on a copper layer is a short the router never saw: routed tracks cross it and
KiCad reports `shorting_items`. The writer used to move only plain
`(layer "F.Cu")` / `(layer "B.Cu")` text, so three kinds stayed on copper:
text on an inner layer, a `gr_text_box` on an inner layer, and KNOCKOUT text
(`(layer "F.Cu" knockout)`) on an outer layer.

The fix moves every one of them: F.Cu -> F.SilkS, B.Cu -> B.SilkS, inner
copper -> Cmts.User, keeping a knockout token, through the one mapping
`kicad_parser.copper_text_destination` that the GUI mover also asks.

Run:
    python3 tests/test_2104_copper_text_moved.py
"""

import os
import re
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(TESTS_DIR)
sys.path.insert(0, ROOT_DIR)
sys.path.insert(0, os.path.join(ROOT_DIR, 'py_router'))

from kicad_writer import move_copper_text_to_silkscreen  # noqa: E402

TAIL = '(effects (font (size 1.5 1.5) (thickness 0.3)))'

BOARD = f'''(kicad_pcb
\t(gr_text "LAYER" (at 16 23.5 0) (layer "In1.Cu") (uuid "a") {TAIL})
\t(gr_text_box "LAYER" (start 11 22.5) (end 21 24.5) (layer "In2.Cu") (uuid "b") {TAIL} (border no))
\t(gr_text "KO" (at 16 23.5 0) (layer "F.Cu" knockout) (uuid "c") {TAIL})
\t(gr_text "PLAIN" (at 16 23.5 0) (layer "F.Cu") (uuid "d") {TAIL})
\t(gr_text_box "BACK" (start 11 22.5) (end 21 24.5) (layer "B.Cu") (uuid "e") {TAIL} (border no))
\t(gr_text "KOB" (at 16 23.5 0) (layer "B.Cu" knockout) (uuid "f") {TAIL})
\t(gr_text "SILK" (at 16 23.5 0) (layer "F.SilkS") (uuid "g") {TAIL})
\t(gr_text "says (layer \\"F.Cu\\")" (at 1 1 0) (layer "F.SilkS") (uuid "h") {TAIL})
\t(gr_line (start 0 0) (end 1 1) (stroke (width 0.2) (type solid)) (layer "In1.Cu") (uuid "i"))
\t(segment (start 0 0) (end 1 1) (width 0.2) (layer "In1.Cu") (net 1) (uuid "j"))
\t(gr_text "OLD" (at 1 1 0) (layer In1.Cu) (uuid "k") {TAIL})
\t(footprint "x" (layer "F.Cu") (uuid "l") (at 5 5)
\t\t(property "Reference" "C7" (at 5 0 0) (layer "F.Cu") (uuid "m") {TAIL})
\t\t(property "Value" "a \\"(layer" (at 5 0 0) (unlocked yes) (layer "F.Cu") (hide yes) (uuid "n") {TAIL})
\t\t(fp_text user "+" (at 1 4.5 180) (unlocked yes) (layer "B.Cu" knockout) (uuid "o") {TAIL})
\t\t(fp_text user "says (hide yes)" (at 1 1) (layer "In1.Cu") (uuid "p") {TAIL})
\t\t(fp_text user plain (at 1 1) (layer F.Cu) (uuid "q") {TAIL})
\t\t(pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu" "F.Mask") (uuid "r")))
)
'''

# uuid -> the (layer ...) token the written board must carry
EXPECTED = {
    'a': '(layer "Cmts.User")',           # inner gr_text
    'b': '(layer "Cmts.User")',           # inner gr_text_box
    'c': '(layer "F.SilkS" knockout)',    # knockout on F.Cu
    'd': '(layer "F.SilkS")',             # control: plain F.Cu (moved before)
    'e': '(layer "B.SilkS")',             # gr_text_box on B.Cu
    'f': '(layer "B.SilkS" knockout)',    # knockout on B.Cu
    'g': '(layer "F.SilkS")',             # not on copper: untouched
    'h': '(layer "F.SilkS")',             # string spells a copper layer
    'i': '(layer "In1.Cu")',              # a graphic is not text
    'j': '(layer "In1.Cu")',              # routed copper is not text
    'k': '(layer Cmts.User)',             # unquoted layer token
    'l': '(footprint "x" (layer "F.Cu")',  # the part itself stands where it stood
    'm': '(layer "F.SilkS")',             # a field of a part
    'n': '(layer "F.Cu") (hide yes)',     # a hidden one is not drawn
    'o': '(layer "B.SilkS" knockout)',    # a part's text
    'p': '(layer "Cmts.User")',           # ...whose words spell "hidden"
    'q': '(layer F.SilkS)',               # ...unquoted
    'r': '(layers "F.Cu" "F.Mask")',      # a pad is no text
}


def main():
    fails = []

    def check(name, ok, detail=''):
        print(("  PASS " if ok else "  FAIL ") + name
              + (f"   [{detail}]" if detail and not ok else ''))
        if not ok:
            fails.append(name)

    out = move_copper_text_to_silkscreen(BOARD)
    lines = {m.group(1): m.group(0) for m in
             re.finditer(r'.*\(uuid "(\w)"\).*', out)}
    for uid, want in EXPECTED.items():
        line = lines.get(uid, '')
        check(f'uuid {uid}: {want}', want in line, line.strip())
    check('text content spelling a layer is left as written',
          '"says (layer \\"F.Cu\\")"' in lines.get('h', ''))
    check('no board text is left on a copper layer',
          not re.search(r'\(gr_text[^\n]*\(layer "?(F|B|In\d+)\.Cu', out))

    # The two fronts share one mapping; pin it.
    from kicad_parser import copper_text_destination as dest
    table = {'F.Cu': 'F.SilkS', 'B.Cu': 'B.SilkS', 'In1.Cu': 'Cmts.User',
             'In30.Cu': 'Cmts.User', 'F.SilkS': None, 'Cmts.User': None,
             'Edge.Cuts': None, 'User.1': None}
    for layer, want in table.items():
        check(f'copper_text_destination({layer!r}) == {want!r}',
              dest(layer) == want, repr(dest(layer)))

    if fails:
        print(f"\nFAIL ({len(fails)}): " + "; ".join(fails))
        return 1
    print("\nAll checks passed")
    return 0


if __name__ == '__main__':
    sys.exit(main())
