#!/usr/bin/env python3
"""The rounds of the lattice group's ends are ranked so that a round giving every bus net its ends is worth more than
any round that leaves one without (awx/lattice_group.py: solve, bad_of, key_of).

The step's exit is decided on whether every bus net has its ends (handed_on: a net with none and a rung below sends the
whole group a rung down). The rounds were ranked on what must not be as one count -- a lane with no end counted the
same as a short lane with no room for its change of layer, which still has both ends -- then on the items walled in.
So a round that left a net with no end but walled in one item fewer was laid over a round that gave every net its
ends, and the group went a rung down from a field that did not need to.

solve() is driven here through a scripted run: each round's lay (_solve), its walls (group_ends.field_walls) and the
searches from every start (_measure_starts) stand in, so only the round loop's own decisions are tested.

  1. a round that gives every net its ends is laid over a later one that leaves a net without, though that one walls
     in fewer items and is worth less; the exit is 0, not NO_ROOM;
  2. a round laid again that gives every net its ends is taken from a field that left one without, though it leaves
     more else that must not be -- no search from every start is asked for;
  3. a round laid again that leaves a net with no end, where the field before gave every net its ends, is not taken,
     though it leaves no more else that must not be;
  4. rounds that all give every net its ends, or all leave one without, rank as before: what must not be, then the
     items walled in, then their worth;
  5. an island the field cuts counts as a join left to the later steps, two vias a piece, with a lesson or without, where rounds are ranked, and the field gets one brief try
     for it (in as many placings as it has lanes; not settled in so many, it stands as it was, and what else there was to lay it again for is laid on it); one that leaves LOADS
     off its balls (group_ends.island_cuts) counts as a pad walled in, and the field is laid again for it to the end;
  6. the starts beyond the first four are searched only where none of the four laid everything (_measure_starts, its processes standing in); the best one once more where two lanes
     of two buses cross on its field and neither has room for a dive, told of it, then the next that is the best now and has such a crossing; nobody else, and nobody twice;
  7. searched from every start once more, with a place more kept, the starts worth the most the time before are the first four, and the fifth is left where one of them leaves no more that
     must not be than the best did then: it took as long again as they, for a field that had been the dearest.

    python3 tests/test_622_lattice_round_choice.py
"""
import contextlib
import io
import json
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import group_ends as ge  # noqa: E402
import lattice_group as LG  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def pad(key):
    """a pad the field walls in, a place kept for its own via its lesson"""
    return (key, 'N', 'pad', 'a place kept for its own via')


def ring(key):
    """a ball or an island the field rings in or cuts, with sites to rule out as its lesson"""
    return (key, 'N', 'sites', [(1.0 + len(key), 2.0)])


def cut(key, sites=((1.0, 2.0),)):
    """a pour's island the field cuts, `sites` ruled out its lesson, or none"""
    return (key, 'N', 'sites', list(sites)) if sites else (key, 'N', 'island', 'none joins it')


BEFORE = []         # (what each search from every start was told of the one before it)
ASKED = []          # (each round of the last run: the pads that have a via of their own, the state it goes on from, the places ruled out)


def run(script, own=()):
    """solve() over SCRIPT -- [{'rc': 0 or 1, 'w': its worth, 'walls': [items], 'full': laid from a search from every
    start}] in the order the loop lays them. Returns (the exit, the
    round laid at the end -- its index in SCRIPT --, the searches from every start asked for, the console). A round's 'apart' {island: how many pieces more}, 'settled': a brief try,
    and whether it was"""
    fin = lambda i: ('round', i)            # noqa: E731
    state = {'i': -1, 'searches': 0, 'laid': None}
    ASKED.clear()
    BEFORE.clear()
    out = tempfile.mkdtemp()
    bp = types.SimpleNamespace(nets={})

    def write_group(rc):
        with open(os.path.join(out, 'group.json'), 'w') as f:
            json.dump({'buses': {'B': dict({'plan': {}}, **({'without': ['n1']} if rc else {}))}}, f)

    def solve_stub(cap_dir, board, out_, ban, starts=None, laid=None, far=(), prev=None, brief=False, **kw):
        if isinstance(laid, tuple) and laid[0] != 'kept':
            # (the round worth the most, laid again as it stood)
            state['laid'] = laid[1]
            r_ = script[state['laid']]
        else:
            state['i'] += 1
            r_ = script[state['i']]
            if brief != ('settled' in r_):
                raise AssertionError(f'round {state["i"]}: {"a brief try" if brief else "to the end"}, scripted otherwise')
            if not r_.get('settled', True):
                ASKED.append((set(far), prev, dict(ban)))
                return None
            if r_['full'] != (laid is not None):
                raise AssertionError(f'round {state["i"]}: laid {"from a search" if laid else "again"}, scripted otherwise')
            state['laid'] = state['i']
            ASKED.append((set(far), prev, dict(ban)))
        write_group(r_['rc'])
        return r_['rc'], bp, ['A'], ['n1'], 0, list(r_['w']), fin(state['laid']), []

    def measure_stub(cap_dir, board, out_, ban, far=(), was=None):
        state['searches'] += 1
        BEFORE.append(was)
        if state['i'] + 1 >= len(script) or not script[state['i'] + 1]['full']:
            raise AssertionError(f'a search from every start after round {state["i"]}, not scripted')
        r_ = script[state['i'] + 1]
        return {0: list(r_['w'])}, {0: ('kept',)}

    def walls_stub(bp_, board, fld, refs, bus, every=None, apart=None, loads=None):
        apart.update(script[state['i']].get('apart', {}))
        loads.update(script[state['i']].get('loads', {}))
        got = list(script[state['i']]['walls'])
        for key_, _n, kind_, what_ in got:
            if kind_ == 'sites':
                every[key_] = [list(what_)]
        return got

    saved = (LG._solve, LG._measure_starts, ge.field_walls)
    LG._solve, LG._measure_starts, ge.field_walls = solve_stub, measure_stub, walls_stub
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            rc = LG.solve('caps', 'board.kicad_pcb', out, below=True, **({'own': own} if own else {}))
    except AssertionError as e:
        # (the loop asked for a lay the script has not: its decisions are not the ones tested for)
        rc = f'off the script: {e}'
    finally:
        LG._solve, LG._measure_starts, ge.field_walls = saved
    return rc, state['laid'], state['searches'], buf.getvalue()


# 1. every net with its ends first: the field that gives them is laid, the group stays at its sizes
script1 = [
    {'full': True, 'rc': 0, 'w': (1, 450.0, 60, 0.0), 'walls': [pad('P1.1'), pad('P2.1')]},
    {'full': False, 'rc': 0, 'w': (1, 400.0, 50, 0.0), 'walls': [ring('B.1'), ring('B.2')]},
    {'full': False, 'rc': 1, 'w': (16, 350.0, 44, 0.0), 'walls': []},
    {'full': True, 'rc': 1, 'w': (1, 390.0, 46, 0.0), 'walls': [pad('P3.2')]},
    {'full': False, 'rc': 1, 'w': (2, 370.0, 59, 0.0), 'walls': []},
]
rc, laid, searches, text = run(script1)
check('LIVENESS 1: the run laid every round scripted, two of them from a search from every start', searches == 2, searches)
check('1. the round that gives every net its ends is laid, over a later one walling in fewer and worth less',
      laid == 1, laid)
check('1. ...the exit is 0: the group stays at its sizes, not NO_ROOM', rc == 0, rc)
check('1. ...the console says it gives every net its ends', 'every bus net with its ends' in text, text[-400:])

# 2. a round laid again that gives every net its ends is taken, though it leaves more else that must not be
script2 = [
    {'full': True, 'rc': 1, 'w': (1, 300.0, 40, 0.0), 'walls': [pad('P1.1')]},
    {'full': False, 'rc': 0, 'w': (3, 320.0, 42, 0.0), 'walls': []},
]
rc, laid, searches, text = run(script2)
check('2. a round giving every net its ends is taken from a field that left one without: no second search',
      searches == 1 and 'not taken' not in text, (searches, text[-300:]))
check('2. ...it is laid, and the exit is 0', laid == 1 and rc == 0, (laid, rc))

# 3. a round laid again that leaves a net with no end is not taken from a field that gave every net its ends
script3 = [
    {'full': True, 'rc': 0, 'w': (2, 300.0, 40, 0.0), 'walls': [pad('P1.1')]},
    {'full': False, 'rc': 1, 'w': (1, 280.0, 30, 0.0), 'walls': []},
    {'full': True, 'rc': 0, 'w': (2, 310.0, 41, 0.0), 'walls': []},
]
rc, laid, searches, text = run(script3)
check('3. a round leaving a net with no end is not taken, though it leaves less else that must not be',
      'not taken' in text and 'a bus net with no end' in text, text[-300:])
check('3. ...the field is searched again from every start, and a round with every end is laid', searches == 2 and laid in (0, 2)
      and rc == 0, (searches, laid, rc))

# 4. rounds alike in their ends rank as before
script4 = [
    {'full': True, 'rc': 0, 'w': (2, 300.0, 40, 0.0), 'walls': [pad('P1.1')]},
    {'full': False, 'rc': 0, 'w': (1, 500.0, 70, 0.0), 'walls': []},
]
rc, laid, searches, _t = run(script4)
check('4. every round with every end: the fewest that must not be is laid', laid == 1 and rc == 0, (laid, rc))
script5 = [
    {'full': True, 'rc': 1, 'w': (1, 300.0, 40, 0.0), 'walls': [pad('P1.1'), pad('P2.1')]},
    {'full': False, 'rc': 1, 'w': (1, 500.0, 70, 0.0), 'walls': [pad('P3.1')]},
    {'full': False, 'rc': 1, 'w': (1, 450.0, 60, 0.0), 'walls': []},
]
rc, laid, searches, _t = run(script5)
check('4. every round leaving a net without: the fewest items walled in, then the worth -- as before',
      laid == 2 and rc == ge.NO_ROOM, (laid, rc))

# 5. an island the field cuts is a join left to the later steps, two vias a piece where rounds are ranked, and worth a brief try; one with loads off its balls counts as a pad walled in
def field(w, apart=(), walls=(), full=False, loads=(), **more):
    return {'full': full, 'rc': 0, 'w': w, 'walls': list(walls), 'apart': dict(apart), 'loads': dict(loads), **more}


W0 = (0, 108.0, 0, 0.0)
rc, laid, searches, text = run([field(W0, {'P@1': 1}, [cut('P@1')], True), field(W0, settled=True)])
check('5. an island cut that holds balls alone: a brief try on from that field, and where it is settled so it is laid', laid == 1 and rc == 0 and 'or not at all (round 2)' in text and ASKED[1][1] == ('round', 0),
      (laid, rc, ASKED, text[-300:]))
rc, laid, searches, text = run([field(W0, {'P@1': 1}, [cut('P@1')], True), field(W0, settled=False)])
check('5. ...not settled in so many placings, the field stands as it was and the piece is left to the later steps', laid == 0 and rc == 0 and searches == 1 and 'left to the later steps to join' in text and 'round 3' not in text
      and 'laid as it stood' not in text, (laid, rc, searches, text[-300:]))
rc, laid, searches, text = run([field(W0, {'P@1': 1}, [cut('P@1')], True), field(W0, settled=False), field((0, 112.0, 0, 0.0))], own=['A.7'])
check('5. ...the balls a lay before shut in have their round all the same, on the field as it was, none of the try\'s places ruled out', laid == 2 and rc == 0 and ASKED[2] == ({'A.7'}, ('round', 0), {}) and len(ASKED[1][2]) == 1, (laid, rc, ASKED))
rc, laid, searches, text = run([field(W0, {'P@1': 1, 'P@2': 1}, [cut('P@1'), cut('P@2', ((3.0, 4.0),))], True, {'P@2': ['C1.1']}), field((0, 120.0, 8, 0.0), {'P@1': 1}, [cut('P@1')])])
check('5. ...one that takes a load off is laid again for, the other\'s lesson with it, and its loads on its balls are worth more than twelve vias and eight crossings',
      laid == 1 and rc == 0 and '2 more site(s) left' in text and 'P@2 (1: C1.1)' in text, (laid, rc, text[-500:]))
rc, laid, searches, text = run([field(W0, {'P@1': 1}, [cut('P@1')], True, {'P@1': ['C1.1']}), field((0, 100.0, 0, 0.0), {'P@1': 1, 'P@2': 1}, [cut('P@1', ((3.0, 4.0),)), cut('P@2', ())], False, {'P@1': ['C1.1'], 'P@2': ['C2.1']})])
check('5. ...a round that leaves more islands so is not taken, and is the last', laid == 0 and rc == 0 and 'round 3' not in text, (laid, rc, text[-300:]))
again = [field(W0, {}, [pad('P1.1')], True)]
rc, laid, searches, text = run([*again, field((0, 120.0, 0, 0.0), {'P@1': 1}, [cut('P@1', ())])])
check('5. ...a pad walled in outweighs a cut piece, as before', laid == 1 and rc == 0, (laid, rc, text[-300:]))
for w_, apart_, takes in (((0, 107.0, 0, 0.0), {'P@1': 1}, 0), ((0, 105.0, 0, 0.0), {'P@1': 1}, 1), ((0, 105.0, 0, 0.0), {'P@1': 1, 'P@2': 1}, 0)):
    rc, laid, searches, text = run([field(W0, {}, [pad('P1.1')], True), field(w_, apart_, [pad('P1.1')] + [cut(k, ()) for k in apart_])])
    check(f'5. ...and each piece is worth two vias between two rounds alike in all else: {w_[1]:g} vias and {len(apart_)} cut for 108 and none', laid == takes, (laid, text[-300:]))

# 6. the starts searched, four at once
import pickle  # noqa: E402
import subprocess  # noqa: E402


def starts(worth, dead=(), cross=(), told=None, before=None):
    """(who was asked, as asked, whose worth is known, their states, what the best is worth) of starts worth `worth` [start], those of `cross` with such a crossing on their field; `told`
    {start: what it is worth told of it}; `before` {start: its worth the time before}"""
    asked = []

    class Popen:
        def __init__(self, argv, **_kw):
            res, _ban, start, *known = argv[argv.index('--measure') + 3:]
            start = int(start)
            asked.append((start, *known) if known else start)
            self.rc = int(start in dead)
            with open(res, 'w') as f:
                json.dump({str(start): told[start] if known else worth[start]}, f)
            with open(res[:-4] + 'pkl', 'wb') as f:
                pickle.dump({'start': start, 'state': ' '.join([f'state {start}', *known]), 'no_room': start in cross and not known}, f)

        def wait(self):
            return self.rc
    was, subprocess.Popen = subprocess.Popen, Popen
    try:
        with tempfile.TemporaryDirectory() as out:
            seen, kept = LG._measure_starts('caps', 'board', out, {}, was=before)
    finally:
        subprocess.Popen = was
    return asked, sorted(seen), kept, seen


whole, not_ = (0, 50.0, 0, 1.0), (1, 40.0, 0, 1.0)
got = starts([not_, whole, not_, not_, whole])
check('6. one of the first four whole: the fifth is not searched', got[:2] == ([0, 1, 2, 3], [0, 1, 2, 3]) and got[2][1] == 'state 1', got)
got = starts([not_, not_, not_, not_, whole])
check('6. none of them whole: it is', got[:2] == ([0, 1, 2, 3, 4], [0, 1, 2, 3, 4]) and got[2][4] == 'state 4', got)
with contextlib.redirect_stdout(io.StringIO()) as told:
    got = starts([not_, whole, not_, not_, whole], dead=(2,))
check('6. one ended by an error: said, and the others go on', got[1] == [0, 1, 3] and sorted(got[2]) == [0, 1, 3] and 'group ends: START 2 ' in told.getvalue(), (got, told.getvalue()))
try:
    said = starts([not_] * 5, dead=range(5))
except SystemExit as err:
    said = str(err)
check('6. ...every one of them: no ends, and it says so', 'every start ended by an error' in str(said), said)
four = [(0, w_, 0, 1.0) for w_ in (50.0, 40.0, 60.0, 45.0)]
for what, cross, told_, more, last in (
        ('the best one has such a crossing: searched once more, told of it, and that is its field', (1, 2), {1: (0, 42.0, 0, 1.0)}, [(1, 'told')], (1, 42.0, 'state 1 told')),
        ('...dearer then than the next, which has none: that one', (1,), {1: (0, 47.0, 0, 1.0)}, [(1, 'told')], (3, 45.0, 'state 3')),
        ('...which has one too: searched once more as well', (1, 3), {1: (0, 47.0, 0, 1.0), 3: (0, 46.0, 0, 1.0)}, [(1, 'told'), (3, 'told')], (3, 46.0, 'state 3 told')),
        ('...not all find a way then: it stays as it was, and is not asked again', (1,), {1: (1, 30.0, 0, 1.0)}, [(1, 'told')], (1, 40.0, 'state 1')),
        ('another has one, not the best: nobody is asked', (0, 2), {}, [], (1, 40.0, 'state 1'))):
    asked, _who, kept, seen = starts(four, cross=cross, told=told_)
    best = LG.best_of(seen)
    check(f'6. {what}', (asked, (best, seen[best][1], kept[best])) == ([0, 1, 2, 3, *more], last), (asked, seen, kept))

# 7. searched from every start once more
first = dict(enumerate([(6, 355.0, 1, 1.0), (6, 327.0, 7, 1.0), (6, 329.0, 3, 1.0), (6, 380.0, 6, 1.0), (6, 328.0, 4, 1.0)]))
now = [(6, 355.0, 1, 1.0), (7, 294.0, 8, 1.0), (6, 334.0, 3, 1.0), (6, 405.0, 6, 1.0), (6, 316.0, 0, 1.0)]
got = starts(now, before=first)
check('7. the best of the time before first, and the dearest left: one of the four leaves no more that must not be', got[0] == [1, 4, 2, 0] and LG.best_of(got[3]) == 4, got)
got = starts([(7, *w_[1:]) for w_ in now], before=first)
check('7. ...asked too where all of them leave more', got[0] == [1, 4, 2, 0, 3], got)
got = starts(now, before={i: first[i] for i in (0, 2, 3, 4)})
check('7. ...one that ended by an error then is the last', got[0] == [4, 2, 0, 3], got)
rc, laid, searches, text = run([field((6, 100.0, 0, 0.0), walls=[pad('P1.1')], full=True), field((7, 90.0, 0, 0.0)), field((6, 95.0, 0, 0.0), full=True)])
check('7. ...and the second search is told what the first found', (searches, BEFORE) == (2, [None, {0: [6, 100.0, 0, 0.0]}]) and laid == 2, (searches, BEFORE, laid, text[-300:]))

# 6. the balls a lay's lanes shut in have a via of their own on the field that lay had: the search goes on from its best round once no other lesson is left, and a field without them is laid no more
rc, laid, searches, text = run([field((0, 100.0, 0, 0.0), walls=[pad('P1.1')], full=True), field((0, 90.0, 0, 0.0)), field((0, 95.0, 0, 0.0))], own=['A.7'])
check('6. a round of their own after the others, on from the last', [a[:2] for a in ASKED] == [(set(), None), ({'P1.1'}, ('round', 0)), ({'P1.1', 'A.7'}, ('round', 1))], ASKED)
check('6. ...it is laid, dearer than the one without them or not', laid == 2 and rc == 0 and searches == 1, (laid, rc, searches))
rc, laid, searches, text = run([field(W0, {}, [pad('P1.1')], True), field((0, 120.0, 8, 0.0), {}, [pad('P1.1')]), field((0, 110.0, 0, 0.0))], own=['A.7'])
check('6. ...on from the round worth the most, the one that lay had, not the last', ASKED[-1][:2] == ({'A.7'}, ('round', 0)) and laid == 2, (ASKED, laid))

print(f'\n{N[0] - len(BAD)}/{N[0]} checks passed')
if BAD:
    print('FAILED:\n  ' + '\n  '.join(BAD))
    sys.exit(1)
