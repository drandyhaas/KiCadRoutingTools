#!/usr/bin/env python3
"""A lay of a group that leaves something is laid once more from the next best start of its ends, before any finer size (awx/route_bus.py: _lay_group, _next_start).

  python3 tests/test_622_next_best_start.py

The ends of a group are searched from several orders of its lanes and one of those fields is laid; what the lanes' route then cannot lay the search does not see. The real second lay, on a field with its
starts, is test_622_group_one_queue.py 13. Here the lays are stand-ins that leave what they are told, each with the starts that its search would have kept:

1. a first lay that is clean, or that a cheap repair leaves clean, is laid once and no finer size is tried;
2. one that leaves a net open is laid again from the next best start, at the same sizes, told of the first lay's board; that one clean, it stands and no finer size is tried;
3. the second no better, the first stands, and the finer sizes go on from it; the second better but not clean, they go on from the second;
4. of two alike the one that leaves fewer buses to route again;
5. no second lay where the search kept no other start, where the first lay found no room at its sizes, or has no grade; the finer sizes answer as before;
6. a pad shut in that a second lay of its own answers (shut_in_alone) comes first: no next start there;
7. the summary of the board that stands says what both lays left, and the console which one stands;
8. a group whose lanes leave a net or a pad no way, with every bus whole and nothing walled in (route_bus._other_starts): laid again, whole, from the best start that none was laid from, no finer size tried
   for it, three times at the most; the lay that leaves the least stands, a lay that leaves a net open or a pad walled in never for one that does not. Where nothing is left, or no start, it is not, nor on a board of many nets.
9. a lay that leaves more than any of these ever mended (route_bus.HOPELESS): the finer sizes at once, and where they leave as much no board is handed on, and the summary says what was left;
10. ...but where they leave no more than LAST_ASKED it is asked for together with the lanes in its way once more first, and the group stands where that leaves as little as any remedy mends.
"""
import contextlib
import json
import math
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
import bus_events  # noqa: E402
import route_bus as rb  # noqa: E402

BAD, NCHK, EXISTS = [], [0], []           # (EXISTS: whether the last group handed a board on)
GRP = [('U1', 'U2'), ('U1', 'J1')]
SIZES = dict(clearance=0.1, track_width=0.1, via_size=0.45, via_drill=0.2)


def check(what, ok, got=None):
    NCHK[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def summary(left, by=1):
    """a lay's summary that leaves `left` (nets open, violations, pads walled in), the open ones of `by` buses; None: no grade"""
    if left is None:
        return {}
    nets = [f'N{i}' for i in range(left[0])]
    return {'left': left, 'by': by, 'buses': [], 'grade': {'open': nets, 'drc': {'n': left[1]}, 'walled': {'walled': [f'U1.{i}' for i in range(left[2])]}}}


def lay(lays, starts=(0, 2), alone=False, room=True, after=None, aside=None):
    """the group laid with LAYS [(what it leaves, by how many buses, does a cheap repair leave it clean)] one after another, where the first one's search kept the STARTS besides the one laid:
    (what was done in turn, the board that stands, its summary, what was said). `aside`: what asking for all of it together with the lanes in its way leaves"""
    done, said, lays = [], [], list(lays)
    keep = {n: getattr(rb, n) for n in ('_lay_once', '_escalated', '_buses_left', 'shut_in_alone', '_router_step', '_supply_ties', '_pocket_ties', 'router_first', 'bus_leftovers', '_standing_sizes',
                                        'parse_kicad_pcb_quiet', '_lanes_aside')}
    emit = bus_events.emit
    import lattice_group
    left_ = lattice_group.starts_left
    with tempfile.TemporaryDirectory(prefix='next_start_') as td:
        def once(cur, out, js, s, grp, sizes, router, k, inproc, log, after=None):
            what, by, mended = lays.pop(0)
            done.append(('lay', os.path.basename(out), after and os.path.basename(after), sizes))
            sj = summary((0, 0, 0) if mended else what, by)
            if not room:
                sj = {'ends': {'exit': 7}}
            open(out, 'w').close()
            with open(js, 'w') as f:
                json.dump(sj, f)
            return out, js, 0, sj, mended, ({'router': 1} if mended else None)

        def escalated(cur, out, js, code, sj, grp, *_a):
            if rb._group_key(sj) != (0, 0, 0):
                done.append(('finer sizes from', os.path.basename(out)))
            return out, js, code, sj
        def asked(cur, out, js, sj, log, sizes, most=rb.HOPELESS):
            done.append(('asked once more', rb._group_key(sj), most))
            return dict(sj, **summary(aside)), aside == (0, 0, 0)
        if aside is not None:
            rb._lanes_aside = asked
        try:
            rb._lay_once, rb._escalated, rb._buses_left, bus_events.emit = once, escalated, (lambda sj, _grp: sj.get('by', 9)), lambda *_a, **_k: None
            rb.shut_in_alone, rb.router_first, rb.bus_leftovers, rb.parse_kicad_pcb_quiet = (lambda *_a: alone), (lambda *_a: None), (lambda *_a: []), lambda p: p
            rb._standing_sizes = lambda *_a: (types.SimpleNamespace(), None)
            rb._supply_ties, rb._pocket_ties = (lambda cur, out, js, sj, *_a, **_k: (out, js, sj)), lambda cur, out, js, sj, *_a, **_k: (out, js, sj)
            lattice_group.starts_left = lambda group: {i: [0, 50.0 + i, 0] for i in starts} if group == os.path.join(td, 'g.bus', 'group') else {}
            was, rb._installed = rb._installed, lambda *_a: contextlib.nullcontext()
            try:
                out, js, _code, sj, _got, recs = rb._lay_group(td, 'g', 'U1', GRP, 'cur', SIZES, [], 'board', {'U1': GRP}, None, False, lambda *a: said.append(' '.join(map(str, a))), ('U1',) if alone else (), after=after)
            finally:
                rb._installed = was
            kept, EXISTS[:] = json.load(open(js)).get('next_start'), [os.path.isfile(out)]
        finally:
            for n, v in keep.items():
                setattr(rb, n, v)
            bus_events.emit, lattice_group.starts_left = emit, left_
    return [d[:3] if d[0] == 'lay' else d for d in done], os.path.basename(out), sj, kept, '\n'.join(said), [d[3] for d in done if d[0] == 'lay'], recs


ONE, TWO = ('lay', 'g.kicad_pcb', None), ('lay', 'g.next.kicad_pcb', 'g.kicad_pcb')
done, out, *_r = lay([((0, 0, 0), 0, False)])
check('1. a clean lay: once, no finer size', (done, out) == ([ONE], 'g.kicad_pcb'), done)
done, out, sj, kept, said, sizes, recs = lay([((1, 0, 0), 1, True)])
check('1. ...one that a cheap repair leaves clean: the same, the router\'s record kept', (done, out, len(recs)) == ([ONE], 'g.kicad_pcb', 1) and kept is None, (done, recs))

done, out, sj, kept, said, sizes, recs = lay([((1, 0, 0), 1, False), ((0, 0, 0), 0, False)])
check('2. a net open: laid again from the next best start at the same sizes, clean, no finer size', (done, out) == ([ONE, TWO], 'g.next.kicad_pcb') and sizes == [SIZES, SIZES], (done, out))
check('7. ...said on the console and in the summary of the board that stands', 'the next best start of the group\'s ends: 1 open, 0 violation(s), 0 walled' in said and 'the next best start: 0 open' in said
      and 'it stands' in said and kept == {'first': [1, 0, 0], 'next': [0, 0, 0], 'stands': True}, (said, kept))
done, out, *_r, recs = lay([((0, 0, 1), 1, False), ((1, 0, 0), 1, True)])
check('2. ...and where a cheap repair leaves the second one clean', (done, out, len(recs)) == ([ONE, TWO], 'g.next.kicad_pcb', 1), (done, out))

done, out, sj, kept, said, *_r = lay([((1, 0, 0), 1, False), ((2, 0, 0), 1, False)])
check('3. the second no better: the finer sizes from the first', (done, out) == ([ONE, TWO, ('finer sizes from', 'g.kicad_pcb')], 'g.kicad_pcb') and 'no better, the first stands' in said
      and kept == {'first': [1, 0, 0], 'next': [2, 0, 0], 'stands': False}, (done, kept))
done, out, *_r = lay([((3, 0, 0), 2, False), ((1, 0, 0), 1, False)])
check('3. ...better, not clean: from the second', (done, out) == ([ONE, TWO, ('finer sizes from', 'g.next.kicad_pcb')], 'g.next.kicad_pcb'), (done, out))

done, out, *_r = lay([((2, 0, 0), 2, False), ((2, 0, 0), 1, False)])
check('4. two alike: the one that leaves fewer buses to route again', out == 'g.next.kicad_pcb', out)
done, out, *_r = lay([((2, 0, 0), 1, False), ((2, 0, 0), 1, False)])
check('4. ...as many: the first', out == 'g.kicad_pcb', out)

done, out, *_r = lay([((1, 0, 0), 1, False)], starts=())
check('5. no other start kept: the finer sizes as before', (done, out) == ([ONE, ('finer sizes from', 'g.kicad_pcb')], 'g.kicad_pcb'), done)
done, out, *_r = lay([((1, 0, 0), 1, False)], room=False)
check('5. ...no room at the sizes asked for: the same', done == [ONE, ('finer sizes from', 'g.kicad_pcb')], done)
done, out, *_r = lay([(None, 0, False)])
check('5. ...and no grade', done == [ONE, ('finer sizes from', 'g.kicad_pcb')] and rb._group_key({})[0] == math.inf, done)

done, out, sj, kept, said, *_r = lay([((0, 0, 1), 1, False)], alone=True)
check('6. a pad shut in that a second lay of its own answers: neither', done == [ONE] and 'a via of its own in a second lay' in said, (done, said))

done, out, sj, kept, said, *_r = lay([((3, 1, 5), 2, False)])
check('9. nine things left: no start after it and no remedy, the finer sizes at once; and where they leave as much the group is given up, its board put aside', done == [ONE, ('finer sizes from', 'g.kicad_pcb')]
      and sj.get('given_up') == [3, 1, 5] and 'GIVEN UP' in said and EXISTS == [False], (done, sj.get('given_up'), said, EXISTS))
done, out, sj, kept, said, *_r = lay([((3, 1, 4), 2, False), ((3, 1, 4), 2, False)])
check('9. ...eight: as ever, and handed on', done == [ONE, TWO, ('finer sizes from', 'g.kicad_pcb')] and 'given_up' not in sj and EXISTS == [True], (done, sj.get('given_up'), EXISTS))

asked = lambda left: ('asked once more', left, rb.LAST_ASKED)                  # noqa: E731
done, out, sj, kept, said, *_r = lay([((0, 0, 9), 0, False)], aside=(0, 0, 2))
check('10. nine pads walled in, asked for together once more, two left: the group stands', done == [ONE, ('finer sizes from', 'g.kicad_pcb'), asked((0, 0, 9))] and 'given_up' not in sj and EXISTS == [True],
      (done, sj.get('given_up'), EXISTS))
done, out, sj, kept, said, *_r = lay([((6, 0, rb.LAST_ASKED - 6), 0, False)], aside=(0, 0, 9))
check('10. ...nine left: given up with what is left now', done[2:] == [asked((6, 0, rb.LAST_ASKED - 6))] and sj.get('given_up') == [0, 0, 9] and EXISTS == [False], (done, sj.get('given_up')))
done, out, sj, kept, said, *_r = lay([((6, 0, rb.LAST_ASKED - 5), 0, False)], aside=(0, 0, 2))
check('10. ...one more than that: not asked', done[2:] == [] and sj.get('given_up') == [6, 0, rb.LAST_ASKED - 5], (done, sj.get('given_up')))
done, out, sj, kept, said, *_r = lay([((0, 0, rb.HOPELESS), 0, False), ((0, 0, rb.HOPELESS), 0, False)], aside=(0, 0, 2))
check('10. ...and a lay whose remedies had their turn is not asked again', all(d[0] != 'asked once more' for d in done), done)

done, out, sj, kept, said, *_r = lay([((1, 0, 0), 1, False)], after='before.kicad_pcb')
check('8. a lay from another start: no start after it and no finer size', done == [('lay', 'g.kicad_pcb', 'before.kicad_pcb')], done)


def others(*lays, starts=3, **more):
    """_other_starts on a group whose first lay left LAYS[0], each {'left': (nets open, violations, walled), 'pads': what has no way}, the later ones those after it, with so many STARTS not laid:
    (the lay that stands, by its number, its `other_starts`, how each was laid, what was said)"""
    import lattice_group
    real, said, laid, todo = lattice_group.starts_left, [], [], list(lays)
    with tempfile.TemporaryDirectory(prefix='other_starts_') as td:
        def made(n):
            q, out = todo.pop(0), os.path.join(td, f'{n}.kicad_pcb')
            open(out, 'w').close()
            return out, out[:-len('.kicad_pcb')] + '.json', 0, dict(summary(q['left']), **({'given_up': [9, 0, 0]} if q.get('given_up') else {}), cut_off={'left': {p: 'no way' for p in q['pads'] if '.' in p}}, shut_out={'left': {p: 'no way' for p in q['pads'] if '.' not in p}}), [], []

        def again(tag, after=None):
            laid.append((tag, os.path.basename(after)))
            return made(len(laid))
        lattice_group.starts_left = lambda group: {i: [0, 9.0, 0] for i in range(starts - len(laid))} if group == os.path.join(td, 'g.bus', 'group') else {}
        try:
            out, js, _code, sj, *_more = rb._other_starts(made(0), again, lambda its: its, td, 'g', said.append, **more)
        finally:
            lattice_group.starts_left = real
        kept = json.load(open(js)).get('other_starts') if os.path.isfile(js) else None
    return int(os.path.basename(out)[0]), kept, laid, '\n'.join(said)


whole, (B1, B2, B3) = (0, 0, 0), [(f'g.other{i}', 'g.kicad_pcb') for i in (1, 2, 3)]
got = others(dict(left=whole, pads=()))
check('8. nothing left: laid once, nothing said', got == (0, None, [], ''), got)
got = others(dict(left=whole, pads=('GND at U1.J2', 'V')), dict(left=whole, pads=()))
check('8. a pad and a net left no way: laid from another start, which leaves none, and that stands', got[:3] == (1, [['GND at U1.J2', 'V']], [B1]) and 'GND at U1.J2, V: left no way by the lanes' in got[3] and 'it stands' in got[3], got)
got = others(dict(left=whole, pads=('V', 'U1.2')), dict(left=whole, pads=('W',)), dict(left=whole, pads=()))
check('8. ...one fewer: that one, and one more from there', got[:3] == (2, [['U1.2', 'V'], ['W']], [B1, B2]), got)
got = others(dict(left=whole, pads=('V',)), dict(left=(1, 0, 0), pads=()), dict(left=(0, 0, 1), pads=()), dict(left=whole, pads=('W',)), dict(left=whole, pads=()), starts=9)
check('8. ...one that leaves a net of a bus open, or a pad walled in, or as much, is none for it: the first stands, and there is no fourth', got[:3] == (0, [['V']] * 4, [B1, B2, B3]) and got[3].count('not kept') == 3, got)
got = others(dict(left=whole, pads=('V',)), starts=0)
check('8. ...no start left: the first as it is', got[:3] == (0, [['V']], []), got)
got = others(dict(left=whole, pads=('V',)), dict(left=(9, 0, 0), pads=(), given_up=True), dict(left=whole, pads=()))
check('8. ...none after one that is given up', got[:3] == (0, [['V']], [B1]), got)
got = others(dict(left=whole, pads=('V',)), dict(left=whole, pads=()), most=0)
check('8. ...none on a board of many nets: what is left is on record', got[:3] == (0, [['V']], []), got)
got = others(dict(left=whole, pads=('U1.1', 'U1.2')), dict(left=whole, pads=()))
check('8. ...nor for supply pads alone, which a later step joins to their planes', got == (0, None, [], ''), got)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
