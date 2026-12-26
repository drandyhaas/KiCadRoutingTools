#!/usr/bin/env python3
"""The differential pairs a project declares by a net class (py_router net_queries.class_pairs, board_class_pairs), and how the bus step takes them
(awx pairs.pair_names, route_bus.class_pairs_setting, rules.pair_space).

  python3 tests/test_622_class_pairs.py

1. a class whose nets are all legs of couples declares them, the P and the N wherever in the names they stand: two names alike but for it, or with one
   word more in one of them;
2. a class with one net that has no mate, or a P and an N of two pins, declares none; and names alone declare none;
3. each has its class's width and gap; the Default class says nothing;
4. the bus step finds them beside the pairs their names give, by one name each, and not where the setting is not given;
5. a bus's pairs stand as far apart as their class says, never nearer than the run's own gap;
6. two nets spelled as a name and its complement (under a bar, or with a hash) are a pair where both run between the same two parts, class or none; not where they share
   one part alone, nor where the plain name is no net: an active-low signal is one lane.
"""
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import awx_settings  # noqa: E402
import net_queries as NQ  # noqa: E402
import pairs as PR  # noqa: E402
import rules as RU  # noqa: E402

BAD, NCHK = [], [0]


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


BANK = ['B_L1_P_35', 'B_L1_N_35', 'B_L1_P_34', 'B_L1_N_34', 'B_L2_CC_P_35', 'B_L2_CC_N_35', 'B_L9_P_35', 'B_L9_N_REF_35', 'B_L5P_35', 'B_L5N_35']
want = [('B_L1_P_34', 'B_L1_N_34'), ('B_L1_P_35', 'B_L1_N_35'), ('B_L2_CC_P_35', 'B_L2_CC_N_35'), ('B_L5P_35', 'B_L5N_35'), ('B_L9_P_35', 'B_L9_N_REF_35')]
got = NQ.class_pairs({'DP': BANK, 'USB': ['D+', 'D-'], 'TX': ['TX0_P', 'TX0_N']})
check('1. the couples of a class of legs, the polarity inside the name, at its end, or a sign', got == {'DP': want, 'USB': [('D+', 'D-')], 'TX': [('TX0_P', 'TX0_N')]}, got)
got = NQ.class_pairs({'one more': BANK + ['B_L3_P_35'], 'a clock': BANK + ['CLK', 'RST'], 'two pins': ['A_P_1', 'A_N_2'], 'no word': ['PIN', 'NIP'], 'odd': ['X_P'],
                      'three': ['A_P_35', 'A_N_35', 'A_N_X_35', 'A_P_X_35', 'A_N_Y_35', 'B_P_35']})
check('2. one net without a mate, a net that is no leg, two pins of two numbers: none', got == {}, got)

names = BANK + ['CK_P', 'CK_N', 'S_L1_P_35', 'S_L1_N_35', 'S_L2_P_35', '/Sheet/B_L7_P_1', '/Sheet/B_L7_N_1']
with tempfile.TemporaryDirectory() as d:
    pcb = os.path.join(d, 'b.kicad_pcb')
    nets = '\n'.join(f'  (net {i + 1} "{n}")' for i, n in enumerate(names))
    pads = '\n'.join(f'    (pad "{i + 1}" smd rect (at {i} 0) (size 0.5 0.5) (layers "F.Cu") (net {i + 1} "{n}"))' for i, n in enumerate(names))
    open(pcb, 'w').write(f'''(kicad_pcb (version 20240108) (generator "test")
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (net 0 "")
{nets}
  (footprint "t:R" (layer "F.Cu") (at 5 5)
    (property "Reference" "U1" (at 0 -4) (layer "F.SilkS"))
{pads}
  )
)
''')
    cls = lambda name, w, g: {'name': name, 'track_width': 0.12, 'clearance': 0.09, 'diff_pair_width': w, 'diff_pair_gap': g}       # noqa: E731
    json.dump({'net_settings': {'classes': [cls('Default', 0.2, 0.25), cls('DP', 0.104, 0.25), cls('Single', 0.12, 0.2)],
                                'netclass_patterns': [{'netclass': 'DP', 'pattern': n} for n in BANK + names[-2:]] + [{'netclass': 'Single', 'pattern': 'S_L*'}]}},
              open(os.path.join(d, 'b.kicad_pro'), 'w'))
    got = NQ.board_class_pairs(pcb, names)
    import route_bus as RB
    setting = RB.class_pairs_setting(pcb)
    os.remove(os.path.join(d, 'b.kicad_pro'))
    none = RB.class_pairs_setting(pcb)
check('3. each with its class\'s width and gap; not the class with a single, nor the Default class\'s', {(g['p'], g['n']) for g in got} == {*want, (names[-2], names[-1])} and {(g['class'], g['width'], g['gap']) for g in got} == {('DP', 0.104, 0.25)}, got)

plain = {'CK': ('CK_P', 'CK_N')}
check('4. by the names alone: the clock\'s, and no other', PR.pair_names(names) == plain and none == '', (PR.pair_names(names), none))
short = [n.split('/')[-1] for n in names]
with awx_settings.given({PR.DECLARED: setting}):
    got = PR.pair_names(short)
    m, prs = PR.members(short)
    some = PR.pair_names([n for n in short if n != 'B_L1_N_35'])
    full = PR.pair_names(names)
    space = PR.space_of(short), PR.space_of(['CK_P', 'CK_N'])
check('4. with the project\'s: those too, each once, one lane for two nets, by a name no net has', set(got.values()) == {*want, ('CK_P', 'CK_N'), ('B_L7_P_1', 'B_L7_N_1')} and got['CK'] == ('CK_P', 'CK_N')
      and len(m) == len(names) - 7 and len(prs) == 7 and not set(got) & set(names), (got, m))
check('4. ...the same by the nets\' full names; one whose mate is no net of the run is none', set(full.values()) == {*want, ('CK_P', 'CK_N'), (names[-2], names[-1])}
      and len(some) == 6 and not any('B_L1_P_35' in v for v in some.values()), (full, some))

run = RU.Rules(clearance=0.09, track=0.1)
at = lambda s: RU.Rules(clearance=0.09, track=0.1, pair_space=s)          # noqa: E731
check('5. the legs as far apart as the class says, and no nearer than the run\'s own gap', space == (0.354, None) and abs(at(0.354).pair_gap - 0.254) < 1e-9 and at(0.2).pair_gap == run.pair_gap == at(0.0).pair_gap, (space, at(0.354).pair_gap, run.pair_gap))
with awx_settings.given({RU.SETTING: RU.as_setting(at(0.354))}):
    back = RU.supplied()
check('5. ...and every stage is told', back.pair_space == 0.354 and back.pair_gap == at(0.354).pair_gap, back)

PARTS = {'U1': ['/M/CK', '/M/~{CK}', 'CK0', 'CK#0', 'IN', '~{IN}', '~{CS}', 'WR#'], 'U2': ['/M/CK', '/M/~{CK}', 'CK0', 'CK#0', '~{CS}', 'WR#'], 'C1': ['IN'], 'C2': ['~{IN}']}
with tempfile.TemporaryDirectory() as d:
    pcb = os.path.join(d, 'm.kicad_pcb')
    num = {n: i + 1 for i, n in enumerate(PARTS['U1'])}
    part = lambda r, k: f'  (footprint "t:R" (layer "F.Cu") (at {5 + 20 * k} 5) (property "Reference" "{r}" (at 0 -4) (layer "F.SilkS"))\n' + '\n'.join(          # noqa: E731
        f'    (pad "{i}" smd rect (at {i} 0) (size 0.5 0.5) (layers "F.Cu") (net {num[n]} "{n}"))' for i, n in enumerate(PARTS[r])) + ')\n'
    open(pcb, 'w').write('(kicad_pcb (version 20240108) (generator "test") (layers (0 "F.Cu" signal) (31 "B.Cu" signal)) (net 0 "")\n'
                         + ''.join(f'  (net {i} "{n}")\n' for n, i in num.items()) + ''.join(part(r, k) for k, r in enumerate(PARTS)) + ')')
    said = []
    setting = RB.class_pairs_setting(pcb, said.append)
with awx_settings.given({PR.DECLARED: setting}):
    full, short, none = PR.pair_names(list(num)), PR.pair_names([n.split('/')[-1] for n in num]), PR.space_of(list(num))
check('6. a name and its complement between the same two parts are a pair, by the full names and the short; an input and its complement to two capacitors, and an active-low signal, are none',
      set(full.values()) == {('/M/CK', '/M/~{CK}'), ('CK0', 'CK#0')} and set(short.values()) == {('CK', '~{CK}'), ('CK0', 'CK#0')} and not (set(full) | set(short)) & set(num) and none is None
      and len(said) == 1, (full, short, said))

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
