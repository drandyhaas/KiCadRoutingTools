"""make_bench.py -- a bus's nets between two parts of a board (pair_nets), and the copper blocks of a board
file by their text (walk_blocks, block_geom, strip_pair_copper)."""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))
import braid as te  # noqa: E402


def pair_nets(pcb, src, dst):
    # the nets the bench fans out are the nets the ladder admits
    # (coherent_nets.admissible: two ends on the two arrays, plus a pad
    # served under a ball or a pair's termination part the pair passes
    # through -- the zynq's R20 on CK, 2026-09-20)
    # (the two parts first: admissible is the costly test, and a board's other nets never need it)
    from coherent_nets import admissible
    return sorted(n.name for n in pcb.nets.values()
                  if {src, dst} <= {p.component_ref for p in n.pads}
                  and admissible(pcb, n)
                  and {p.component_ref for p in n.pads if len(pcb.footprints.get(p.component_ref).pads) > 2
                       if pcb.footprints.get(p.component_ref)} <= {src, dst})


def strip_pair_copper(txt, pcb, names):
    """A bus's own segments and vias off the board's text `txt`: the step lays both ends of every lane"""
    ids = {i for i, n in pcb.nets.items() if n.name in names}
    n0 = len(txt)
    txt = te.strip_net_items(txt, 'segment', ids, names)
    txt = te.strip_net_items(txt, 'via', ids, names)
    return txt, n0 - len(txt)


def strip_unlocked(txt, pcb, names):
    """the text `txt` of the board `pcb` without the tracks and vias of the nets `names` (full names) but those the
    board LOCKS, and how many it lost"""
    from coherent_nets import block_net_name
    names, gone = set(names), [0]
    ids = {str(i) for i, n in pcb.nets.items() if n.name in names}
    locked = re.compile(r'\(locked yes\)|^\((?:segment|arc|via)(?:\s+(?:blind|micro))?\s+locked\b')

    def off(block):
        m = re.search(r'\(net (\d+)\)', block)
        if not (m and m.group(1) in ids or block_net_name(block) in names) or locked.search(block):
            return False
        gone[0] += 1
        return True
    for token in ('segment', 'arc', 'via'):
        txt = walk_blocks(txt, token, off)
    return txt, gone[0]


_NUM = r'(-?[\d.]+)'


def walk_blocks(txt, token, remove):
    """Every top-level `(token ...)` block: `remove(block)` True drops it.
    Paren-balanced, either net dialect (te.strip_net_items's walk)."""
    out, i = [], 0
    while True:
        j = txt.find('(' + token, i)
        while j >= 0 and txt[j + 1 + len(token)] not in ' \n\t':
            j = txt.find('(' + token, j + 1)
        if j < 0:
            out.append(txt[i:])
            break
        k, depth = j, 0
        while True:
            c = txt[k]
            if c == '(':
                depth += 1
            elif c == ')':
                depth -= 1
                if depth == 0:
                    break
            k += 1
        block = txt[j:k + 1]
        if remove(block):
            out.append(txt[i:j].rstrip(' \t'))
            e = k + 1
            if e < len(txt) and txt[e] == '\n':
                e += 1
            i = e
        else:
            out.append(txt[i:k + 1])
            i = k + 1
    return ''.join(out)


def block_geom(block, token):
    if token == 'segment':
        s = re.search(r'\(start ' + _NUM + ' ' + _NUM + r'\)', block)
        e = re.search(r'\(end ' + _NUM + ' ' + _NUM + r'\)', block)
        L = re.search(r'\(layer "?([^")\s]+)"?\)', block)
        return ((float(s.group(1)), float(s.group(2))), (float(e.group(1)), float(e.group(2))), L.group(1))
    a = re.search(r'\(at ' + _NUM + ' ' + _NUM + r'\)', block)
    return ((float(a.group(1)), float(a.group(2))), None, None)
