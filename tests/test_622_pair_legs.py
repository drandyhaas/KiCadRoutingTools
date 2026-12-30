#!/usr/bin/env python3
"""The legs of a differential pair as its net class asks them, once all is laid (awx/pair_legs.py).

  python3 tests/test_622_pair_legs.py

1. two legs that walk side by side on a lattice farther apart than their class asks are drawn that far apart, round the corners too: from where they come together
   to the edge, their middle where it was, the rest of each as it was;
2. legs no farther apart than that, on two layers, or that never walk together: left alone;
3. a track of a leg narrower than its class draws it is drawn that wide where it keeps the clearance, and stays where it does not; what the board came with locked stays; a net of no
   such pair stays; the board beside it is the same; a track that stands twice at one place, there and back, is widened both times; where the pair's class asks more clearance than the
   run's, or that of the net beside it does, that is what it keeps, and the two legs their gap;
4. which pairs a class gives a spacing: one by its nets' names in a class with other nets too, where that class has values of its own -- not KiCad's 0.2 / 0.25, not
   the Default class's.
"""
import contextlib
import io
import json
import math
import os
import re
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import awx_settings  # noqa: E402
import net_queries as NQ  # noqa: E402
import pair_legs as PL  # noqa: E402
import pairs as PR  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


# ---- 1, 2
def steps(layer, *corners):
    """the lattice's points along those corners, 0.4 apart"""
    out = [corners[0]]
    for q in corners[1:]:
        p = out[-1]
        n = max(1, round(math.dist(p, q) / 0.4))
        out += [(p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n) for k in range(1, n + 1)]
    return [(layer, q) for q in out]


# (P round the outside: from its via at (0, 0) right, then down; N from its own at (0, 0.4), inside)
P = steps('F.Cu', (-0.4, -0.4), (0.0, 0.0)) + steps('B.Cu', (0.0, 0.0), (2.0, 0.0), (2.0, 2.0))
N = steps('F.Cu', (-0.4, 0.8), (0.0, 0.4)) + steps('B.Cu', (0.0, 0.4), (1.6, 0.4), (1.6, 2.0))
for pitch in (0.354, 0.3):
    p, n = PL.closed(P, N, pitch)
    lp, ln = [[q for L, q in x if L == 'B.Cu'] for x in (p, n)]
    gap = [round(PL._dist(__import__('numpy').array(q), ln), 4) for q in lp[1:]]
    d = (0.4 - pitch) / 2
    check(f'1. {pitch}: so far apart all the way, round the corner', all(pitch - 1e-3 < v < pitch * 1.4143 + 1e-3 for v in gap) and abs(math.dist(lp[-1], ln[-1]) - pitch) < 1e-9, gap)
    check(f'1. {pitch}: ...each half of it nearer, at the corner on both lines', any(math.dist(q, (2.0 - d, d)) < 1e-9 for q in lp) and any(math.dist(q, (1.6 + d, 0.4 - d)) < 1e-9 for q in ln), (lp, ln))
    check(f'1. {pitch}: ...its via where it was, and what comes before', p[:3] == P[:3] and n[:3] == N[:3], (p[:3], n[:3]))
p, n = PL.closed(P, N, 0.3, 2)
check('1. from two points later on: until there as it was, from there on as near', p[:4] == P[:4] and n[:4] == N[:4] and abs(math.dist(p[-1][1], n[-1][1]) - 0.3) < 1e-9
      and PL.closed(P, N, 0.3, 20) is None, (p, n))
check('2. no farther apart than asked: left', PL.closed(P, N, 0.4) is None)
check('2. out on two layers: left', PL.closed(P, N[:-1] + [('In1.Cu', N[-1][1])], 0.3) is None)
far = steps('B.Cu', (9.0, 9.0), (9.0, 2.0), (2.4, 2.0))
check('2. never side by side but at their ends: left', PL.closed(P, far, 0.3) is None, PL.closed(P, far, 0.3))

# ---- 3
NETS = ['A_P_1', 'A_N_1', 'X']
SEGS = [((1, 1), (5, 1), 'A_P_1', ' (locked yes)'), ((5, 1), (9, 1), 'A_P_1', ''), ((1, 1.35), (9, 1.35), 'A_N_1', ''), ((5.5, 0.75), (9, 0.75), 'X', ''), ((1, 3), (3, 3), 'A_P_1', ' (locked yes)')]


def board(SEGS=SEGS):
    segs = '\n'.join(f'  (segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) (width 0.1){lock} (layer "F.Cu") (net {NETS.index(n) + 1}) (uuid "00000000-0000-0000-0000-00000000000{i}"))'
                     for i, (a, b, n, lock) in enumerate(SEGS))
    pads = '\n'.join(f'    (pad "{i + 1}" smd rect (at {i} 5) (size 0.3 0.3) (layers "F.Cu") (net {i % 3 + 1} "{NETS[i % 3]}"))' for i in range(6))
    nets = '\n'.join(f'  (net {i + 1} "{n}")' for i, n in enumerate(NETS))
    return f"""(kicad_pcb (version 20240108) (generator "test")
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (net 0 "")
{nets}
  (footprint "t:R" (layer "F.Cu") (at 1 1)
    (property "Reference" "U1" (at 0 -4) (layer "F.SilkS"))
{pads}
  )
{segs}
  (gr_rect (start -5 -5) (end 20 20) (stroke (width 0.1) (type solid)) (fill none) (layer "Edge.Cuts"))
)
"""


with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
    src, out = os.path.join(d, 'b.kicad_pcb'), os.path.join(d, 'o.kicad_pcb')
    with open(src, 'w') as fh:
        fh.write(board())
    # (the board as it came: the last track alone, locked; the step has locked its own first too)
    came = os.path.join(d, 'c.kicad_pcb')
    with open(came, 'w') as fh:
        fh.write(board(SEGS[-1:]))
    said = []
    with awx_settings.given({PR.DECLARED: json.dumps([['A', 'A_P_1', 'A_N_1', 0.35, 0.2]])}):
        told = PL.widened(src, out, 0.1, 0.1, came, said.append)
        none = PL.widened(src, os.path.join(d, 'x.kicad_pcb'), 0.2, 0.2, came)
        # (N's one track there and back again, as a leg that folds on itself is drawn)
        with open(src, 'w') as fh:
            fh.write(board([*SEGS[:3], (*SEGS[2][:2][::-1], *SEGS[2][2:]), *SEGS[3:]]))
        try:
            twice = PL.widened(src, os.path.join(d, 't.kicad_pcb'), 0.1, 0.1, came)
            ws2 = [s.width for s in parse_kicad_pcb(os.path.join(d, 't.kicad_pcb')).segments]
        except RuntimeError as e:
            twice, ws2 = e, []
        # (a class that asks 0.18 round it: a leg's, 0.15 from its mate when both are wide; the other net's; one that asks a tenth more counts for nothing)
        with open(src, 'w') as fh:
            fh.write(board())
        asked = {}
        for name, mm, nets in (('pair', 0.18, NETS[:1]), ('other', 0.18, NETS[2:]), ('a tenth', 0.11, NETS[:1])):
            with open(src[:-10] + '.kicad_pro', 'w') as fh:
                json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.1}, {'name': 'C', 'clearance': mm}],
                                            'netclass_patterns': [{'netclass': 'C', 'pattern': q} for q in nets]}}, fh)
            PL.widened(src, os.path.join(d, 'c_.kicad_pcb'), 0.1, 0.1, came)
            asked[name] = [s.width for s in parse_kicad_pcb(os.path.join(d, 'c_.kicad_pcb')).segments]
    text = open(out).read()
    ws = [s.width for s in parse_kicad_pcb(out).segments]
    same = re.sub(r'\(width [\d.]+\)', '', text) == re.sub(r'\(width [\d.]+\)', '', board())
# (0.2 wide the legs are 0.15 apart and the first piece has room; beside X, 0.25 off, its second would leave 0.1 - 0.05 + ...: 0.25 - 0.1 - 0.05 = 0.1, just enough at 0.2)
check('3. each track as wide as its class where it fits', ws[0] == 0.2 and ws[2] == 0.2, ws)
check('3. ...exactly at the clearance too; the other net\'s and the locked one as they were', ws[1] == 0.2 and ws[3] == 0.1 and ws[4] == 0.1, ws)
check('3. ...and said', told == {('A_P_1', 'A_N_1'): (16.0, 18.0)} and said and '89%' in said[0], (told, said))
check('3. nothing else on the board moved', same)
check('3. beside another net it keeps what its class or that net\'s asks: there as it was, elsewhere as wide, the two their gap', asked['pair'] == asked['other'] == [0.2, 0.1, 0.2, 0.1, 0.1]
      and asked['a tenth'] == ws, asked)
check('3. two legs that would stand too near each other, both so wide: as they were', none is None, none)
check('3. a track that stands twice at one place is widened both times', twice == {('A_P_1', 'A_N_1'): (24.0, 26.0)} and ws2 == [0.2, 0.2, 0.2, 0.2, 0.1, 0.1], (twice, ws2))

# ---- 4
with tempfile.TemporaryDirectory() as d:
    pcb = os.path.join(d, 'b.kicad_pcb')
    open(pcb, 'w').write('(kicad_pcb)')
    cls = lambda name, w, g: {'name': name, 'clearance': 0.1, 'track_width': 0.12, 'diff_pair_width': w, 'diff_pair_gap': g}       # noqa: E731
    pat = {'BYTE': ['DQ0', 'DQ1', 'DQS_P', 'DQS_N'], 'STOCK': ['S0', 'CK_P', 'CK_N'], 'SAME': ['T0', 'E_P', 'E_N']}
    with open(os.path.join(d, 'b.kicad_pro'), 'w') as fh:
        json.dump({'net_settings': {'classes': [cls('Default', 0.15, 0.18), cls('BYTE', 0.1, 0.2), cls('STOCK', 0.2, 0.25), cls('SAME', 0.15, 0.18)],
                                    'netclass_patterns': [{'netclass': c, 'pattern': n} for c, ns in pat.items() for n in ns]}}, fh)
    got = NQ.board_class_pairs(pcb, [n for ns in pat.values() for n in ns] + ['Z_P', 'Z_N'])
check('4. a strobe among its byte, by its names, with its class\'s own width and gap; not the stock values, not the Default\'s, not a pair in the Default class',
      got == [{'p': 'DQS_P', 'n': 'DQS_N', 'class': 'BYTE', 'width': 0.1, 'gap': 0.2, 'named': True}], got)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
