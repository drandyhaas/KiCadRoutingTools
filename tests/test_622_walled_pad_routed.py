#!/usr/bin/env python3
"""A pad a group's lay walled in is answered where it stands, before the group is laid again a rung down the fab ladder
(awx/route_bus.py: walled_nets, router_first, cheap_first, _lay_group, _router_step).

  python3 tests/test_622_walled_pad_routed.py

A pin the lanes walled in, beside a few nets the router takes, sent the whole group -- its ends, its fanout, every
lane -- a rung down the ladder. Its net is one route.py joins on the group's board, the lanes held: the router's, as a
net the lay left open is.

1. walled_nets: the nets of the pads walled in, a net once with every pad of it, its parts every part it has a pad on;
   a load cut off its supply island is not asked (the ties'); None where a pad is a ground's or a poured net's (its
   pour's to join) -- a supply's with no pour is the router's, however it is known for one --, a pair's leg (the pair step's), but where a bus of the group has laid that leg and only
   the pad hangs, or one the field walled in before any lane (the field's own question), and nothing where nothing is walled in;
2. router_first: a lay with a pad walled in and no net open is the router's; with a leftover open too, both nets; with
   a violation, a net open that is not the router's, or a pad walled in on a supply net, none of it is;
3. cheap_first: a load cut and a pad walled in: the loads tied first, then the pad's net; cuts_first names the loads
   with that pad allowed, not without; _clean_grade likewise;
4. the group's lay with a pad walled in alone: the router asked of its net, the group not laid again, no rung;
   ...left walled in, a ball with no via of its own: one more lay with a via for it, and that one the escalation's; still walled in after the rungs: the router's as a net left open is, the
   group laid again round its way;
5. _router_step for such a net: route.py's board holds the legs of the board's pairs (none is taken up and laid by
   itself), and the board it leaves holds them no more, a net protected before still as it was; so for a leftover;
6. ...the group not laid again: a net open after a round and not joined by itself on the lay ends the rounds, no lay
   asked for; with a pair among its nets, both legs, a round that leaves one of them open is the last (a rung lays the
   two coupled), with one leg alone they go on;
7. ...A PAIR'S ROUND THAT JOINED BOTH LEGS, BROKE NO RULE AND SHUT A PAD IN is not the last (rounds_go_on): the pad's
   way is kept on the board the next round is routed on, that round leaves the board clean and stands -- and where it
   took a pad's last place for a via, one round more holds that place, as for any net. Beside a violation, or a net its
   routes left no way, the first round is the only one; a second that leaves a leg open is the last, and the first
   stands; a round clean at once is the only one;
8. ...A PAIR WITH BOTH LEGS AMONG ITS NETS is asked of the pair router first, the pads' and the leftovers' nets of route.py after it: laid
   coupled it is none of route.py's; the pair router with no way for it (as in 6 and 7), at either of its sizes, its legs are, as before; one leg
   alone is never asked of it.
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile
import traceback
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
os.environ.pop('AWX_RULES', None)

import negotiated_buses as nb  # noqa: E402
import route_bus as rb  # noqa: E402
import whole_route as wr  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from protected_nets import persist_protected_nets, pro_path_for_board, read_protected_nets  # noqa: E402

BAD, N = [], [0]
quiet = lambda *a_, **k_: None       # noqa: E731
SIZES = dict(clearance_ceiling=0.1, track_width=0.15, fanout_track_width=0.12, via_size=0.45, via_drill=0.3)


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


NETS = ['', 'B0', 'B1', 'SIG', 'TWO', 'GND', 'DP_P', 'DP_N', 'HELD']
#: the parts: {ref: (x, y, [the net of each pad, 1.5 mm apart])}
PARTS = {'U1': (10, 10, ['B0', 'B1', 'SIG', 'TWO', 'TWO', 'GND', 'DP_P', 'DP_N', 'HELD']),
         'U2': (10, 25, ['B0', 'B1']),
         'J1': (30, 10, ['SIG', 'TWO', 'GND', 'DP_P', 'DP_N', 'HELD']),
         'R1': (30, 25, ['SIG'])}


def board_text():
    out = ['(kicad_pcb (version 20241229) (generator "synth") (generator_version "9.0")\n  (general (thickness 1.6))\n'
           '  (paper "A4")\n  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))\n  (setup)']
    out += [f'  (net {i} "{n}")' for i, n in enumerate(NETS)]
    for ref, (x, y, nets) in PARTS.items():
        out.append(f'  (footprint "synth:{ref}" (layer "F.Cu") (uuid "{ref}") (at {x} {y})\n'
                   f'    (property "Reference" "{ref}" (at 0 -3 0) (layer "F.SilkS") (uuid "{ref}-r"))')
        out += [f'    (pad "{k + 1}" smd rect (at {1.5 * k} 0) (size 0.6 0.6) (layers "F.Cu") '
                f'(net {NETS.index(n)} "{n}") (uuid "{ref}-{k + 1}"))' for k, n in enumerate(nets)]
        out.append('  )')
    out.append('  (gr_rect (start 0 0) (end 50 40) (layer "Edge.Cuts") (stroke (width 0.1) (type solid)) (fill none) '
               '(uuid "edge"))\n)')
    return '\n'.join(out) + '\n'


def seg(net, y):
    return (f'  (segment (start 0.5 {y}) (end 1.5 {y}) (width 0.15) (layer "F.Cu") (net {NETS.index(net)}) '
            f'(uuid "s-{net}"))\n')


tmp = tempfile.mkdtemp()
BOARD = os.path.join(tmp, 'b.kicad_pcb')
with open(BOARD, 'w', encoding='utf-8') as f_:
    f_.write(board_text())
with open(BOARD[:-len('.kicad_pcb')] + '.kicad_pro', 'w') as f_:
    f_.write('{}')
with contextlib.redirect_stdout(io.StringIO()):
    PCB = parse_kicad_pcb(BOARD)
if len(PCB.footprints) != len(PARTS) or not all(PCB.nets[i].pads for i in range(1, len(NETS))):
    raise SystemExit('BROKEN TEST: the board does not parse as it was written')


def group_sj(open_=(), walled=(), cut=(), drc=0, field=(), more=()):
    """a group's summary: the bus U1 -> U2 of B0 and B1 (and `more`), the nets `open_` open, the pads `walled` walled in (`field`:
    those the field walled in already) and the loads `cut` ('REF.PAD (net)') cut off their island"""
    p_ = os.path.join(tmp, 'bus.summary.json')
    bus = ('B0', 'B1', *more)
    json.dump({'routed': [n for n in bus if n not in open_], 'refused': {n: 'open' for n in bus if n in open_}},
              open(p_, 'w'))
    w = {'walled': list(walled) + [c.split(' ', 1)[0] for c in cut], 'by_field': list(field)}
    if cut:
        w['supply_cut'] = list(cut)
    return {'board': BOARD, 'buses': [{'src': 'U1', 'dest': 'U2', 'exit': 0, 'grade': None, 'summary': p_}],
            'grade': {'open': sorted(open_), 'drc': {'n': drc}, 'walled': w, 'plane_balls': {'off': []}}}


named = lambda rows: None if rows is None else sorted((r['names'][0], r['src'], r['dest']) for r in rows)  # noqa: E731
real_arr = rb.is_array
rb.is_array = lambda fp: False
try:
    if not hasattr(rb, 'walled_nets'):
        for k in (1, 2, 3, 4, 5, 6):
            check(f'{k}. route_bus.walled_nets: the nets of the pads a lay walled in are the router\'s -- no such rule', False)
        raise SystemExit

    # ---- 1. walled_nets
    got = rb.walled_nets(PCB, group_sj(walled=['U1.3']), 'U1')
    check('1. a signal\'s ball: its net, from the ball\'s part to every other part of it',
          named(got) == [('SIG', 'U1', 'J1+R1')] and got[0]['walled'] == ['U1.3'], got)
    got = rb.walled_nets(PCB, group_sj(walled=['U1.4', 'U1.5']), 'U1')
    check('1. two pads of one net: the net once, both pads named',
          named(got) == [('TWO', 'U1', 'J1')] and got[0]['walled'] == ['U1.4', 'U1.5'], got)
    got = rb.walled_nets(PCB, group_sj(walled=['U1.3'], cut=['J1.3 (GND)']), 'U1')
    check('1. a load cut off its island beside it: not asked', named(got) == [('SIG', 'U1', 'J1+R1')], got)
    check('1. a pad of a ground: None', rb.walled_nets(PCB, group_sj(walled=['U1.3', 'U1.6']), 'U1') is None)
    import list_nets
    was_ = list_nets.power_net_evidence
    list_nets.power_net_evidence = lambda pcb_, zones=None: {n_.net_id: 'capacitors to ground' for n_ in pcb_.nets.values() if n_.name in ('TWO', 'GND')}
    try:
        check('1. a pad of a supply no pour serves: the router\'s, whatever tells that it is one', named(rb.walled_nets(PCB, group_sj(walled=['U1.4']), 'U1')) == [('TWO', 'U1', 'J1')])
        zones_ = PCB.zones
        PCB.zones = [types.SimpleNamespace(net_id=NETS.index('TWO'), net_name='TWO', layer='B.Cu', polygon=[(0, 0), (9, 0), (9, 9)], in_footprint=False, is_teardrop=False)]
        check('1. ...poured: None', rb.walled_nets(PCB, group_sj(walled=['U1.4']), 'U1') is None)
        PCB.zones = zones_
    finally:
        list_nets.power_net_evidence = was_
    leg = next(p_.net_name for p_ in PCB.footprints['U1'].pads if p_.pad_number == '7')
    check('1. a pair\'s leg of no bus of the group: None', rb.walled_nets(PCB, group_sj(walled=['U1.7']), 'U1') is None)
    check('1. ...one a bus of the group has laid: the router\'s, the pad alone is left', [r['names'] for r in rb.walled_nets(PCB, group_sj(walled=['U1.7'], more=[leg]), 'U1') or ()] == [[leg]], leg)
    check('1. ...left open by it: None', rb.walled_nets(PCB, group_sj(walled=['U1.7'], more=[leg], open_=[leg]), 'U1') is None)
    check('1. a pad the field walled in before any lane: None',
          rb.walled_nets(PCB, group_sj(walled=['U1.3'], field=['U1.3']), 'U1') is None)
    check('1. nothing walled in: nothing', rb.walled_nets(PCB, group_sj(), 'U1') == [])

    # ---- 2. router_first
    first = lambda sj: named(rb.router_first(PCB, sj, 'U1'))        # noqa: E731
    check('2. a pad walled in, no net open: the router\'s', first(group_sj(walled=['U1.3'])) == [('SIG', 'U1', 'J1+R1')],
          first(group_sj(walled=['U1.3'])))
    got = first(group_sj(open_=['B1'], walled=['U1.3']))
    check('2. ...and a leftover open too: both', got == [('B1', 'U1', 'U2'), ('SIG', 'U1', 'J1+R1')], got)
    check('2. ...with a violation: none', first(group_sj(walled=['U1.3'], drc=1)) is None)
    check('2. ...with a net open that is not the router\'s: none', first(group_sj(open_=['HELD'], walled=['U1.3'])) is None)
    check('2. ...with a pad of a supply net walled in: none', first(group_sj(open_=['B1'], walled=['U1.6'])) is None)

    # ---- 3. cheap_first, cuts_first, _clean_grade
    sj = group_sj(walled=['U1.3'], cut=['J1.3 (GND)'])
    got = rb.cheap_first(PCB, sj, 'U1')
    check('3. a load cut and a pad walled in: the loads, then the pad\'s net',
          got is not None and got[0] == ['J1.3 (GND)'] and named(got[1]) == [('SIG', 'U1', 'J1+R1')], got)
    check('3. ...cuts_first with that pad allowed: the loads; without: none',
          rb.cuts_first(sj, (), ['U1.3']) == ['J1.3 (GND)'] and rb.cuts_first(sj) is None)
    check('3. ...a grade with that pad alone walled in is clean where it is allowed, and not else',
          rb._clean_grade(group_sj(walled=['U1.3'])['grade'], (), ['U1.3'])
          and not rb._clean_grade(group_sj(walled=['U1.3'])['grade']))
    check('3. a pad walled in alone: no load, the router', named((rb.cheap_first(PCB, group_sj(walled=['U1.3']), 'U1')
                                                                  or (0, None))[1]) == [('SIG', 'U1', 'J1+R1')])

    # ---- 4. the group's lay
    calls = []

    def run_lay(sj0, clean):
        """route_buses on BOARD, its group laid as `sj0` says, the router leaving it clean where `clean`: the calls"""
        calls[:] = []

        def lay(board, out_, buses, *a, **kw):
            shutil.copy(board, out_)
            json.dump(sj0, open(kw.get('json_out') or a[3], 'w'))
            return 0, []

        def router_step(cur_, out_, js_, code_, sj_, grp_, router_, k_, inproc_, log_, sizes_, **kw):
            calls.append(('router', kw.get('lay_again', True), sorted(n for r_ in router_ for n in r_['names'])))
            g_ = group_sj()['grade'] if clean else sj_['grade']
            return out_, js_, 0, dict(sj_, grade=g_), {'group': 'U1', 'nets': 1}

        def escalated(cur_, out_, js_, code_, sj_, *a, **kw):
            calls.append(('escalation',))
            return out_, js_, code_, sj_
        saved = (nb.route_grouped, rb._router_step, rb._escalated, rb._supply_ties, rb._pocket_ties)
        nb.route_grouped, rb._router_step, rb._escalated = lay, router_step, escalated
        rb._supply_ties = rb._pocket_ties = lambda cur_, o_, j_, s_, *a, **k: (o_, j_, s_)
        try:
            rb.route_buses(BOARD, os.path.join(tmp, f'o{len(os.listdir(tmp))}.kicad_pcb'), [('U1', 'U2')], log=quiet, **SIZES)
        finally:
            nb.route_grouped, rb._router_step, rb._escalated, rb._supply_ties, rb._pocket_ties = saved
        return list(calls)
    got = run_lay(group_sj(walled=['U1.3']), True)
    check('4. a pad walled in alone: the router asked of its net, the group not laid again, no rung',
          got == [('router', False, ['SIG'])], got)
    got = run_lay(group_sj(walled=['U1.3']), False)
    check('4. ...left walled in, a ball with no via: the group laid again with one for it first, and only that lay, no better, escalated; walled in after that too, its net is asked of the router '
          'once more, the group to be laid again round it', got == [('router', False, ['SIG']), ('router', False, ['SIG']), ('escalation',), ('router', True, ['SIG'])], got)

    # ---- 5., 6. _router_step: the pairs' legs held, and the rounds' end
    pair_runs = []

    def step(router, joins, protect=None, shuts=None, drc=0, boxed=(), then=None, takes=(), coupled=False):
        """_router_step on a copy of BOARD, route.py stood in: a run lays a track of each net it is asked that `joins`
        names (`then`: on a board with a way kept on it). `shuts`: the pad those tracks shut in, but where a way of its
        net is kept on the board the run was given; `drc` violations and the nets `boxed` with no way on its board;
        `takes`: the pads whose last place for a via each round's tracks took, round by round; `coupled`: the pair router lays
        the pair it is asked for, else it has no way for it (what it is asked: `pair_runs`).
        -> (its record, [(the nets a run was asked, those its board held)], the nets the last board holds)"""
        d = tempfile.mkdtemp(dir=tmp)
        lay_b = os.path.join(d, 'g.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            from copy_board import copy_board
            copy_board(BOARD, lay_b)
        if protect:
            persist_protected_nets(pro_path_for_board(lay_b), protect, verbose=False)
        runs = []
        pair_runs.clear()

        def run(argv, env, log_path=None, **_k):
            if os.path.basename(argv[0]) == 'route_diff.py':
                nets_ = argv[argv.index('--nets') + 1:argv.index('--track-width')]
                pair_runs.append((sorted(nets_), argv[argv.index('--track-width') + 1], argv[argv.index('--diff-pair-gap') + 1]))
                if coupled:
                    with contextlib.redirect_stdout(io.StringIO()):
                        copy_board(argv[1], argv[2])
                    txt = open(argv[2], encoding='utf-8').read().rstrip()
                    open(argv[2], 'w', encoding='utf-8').write(txt[:-1] + ''.join(seg(n, 30 + NETS.index(n)) for n in nets_) + ')\n')
                    json.dump({'routed_diff_pairs': ['DP'], 'failed_diff_pairs': []}, open(argv[argv.index('--json-out') + 1], 'w'))
                return 0, None
            nets_ = argv[argv.index('--nets') + 1:argv.index('--no-bga-zones')]
            runs.append((sorted(nets_), dict(read_protected_nets(pro_path_for_board(argv[1])))))
            with contextlib.redirect_stdout(io.StringIO()):
                copy_board(argv[1], argv[2])
            txt = open(argv[2], encoding='utf-8').read().rstrip()
            lays = then if then is not None and kept_way(runs[-1]) else joins
            txt = txt[:-1] + ''.join(seg(n, 30 + NETS.index(n)) for n in nets_ if n in lays) + ')\n'
            open(argv[2], 'w', encoding='utf-8').write(txt)
            return 0, None

        def laid_open(pcb, buses):
            have = {pcb.nets[s.net_id].name for s in pcb.segments}
            return sorted({n for _s, _d, ns in buses for n in ns} - have)

        def graded(board_, routed_, buses_, work_, log=None, tag='', field=None, router=()):
            # (the round's own run of route.py, not the pad's net asked by itself after it)
            last = next((r_ for r_ in reversed(runs) if r_[0] != ['SIG']), runs[-1] if runs else ([], {}))
            return dict(open=[], drc={'n': drc}, walled={'walled': [shuts] if shuts and not kept_way(last) else []},
                        plane_balls={'off': []},
                        router=dict(open=laid_open(rb.parse_kicad_pcb_quiet(routed_), router), walled=[], drc=0))
        saved = (wr.run, rb.open_on, rb.board_grade, rb.plan_boxed_start, rb.pockets_full, rb._caged_on, rb.ball_channel,
                 rb.places_taken)
        left_ = list(takes)
        rb.places_taken = lambda *a, **k: left_.pop(0) if left_ else []
        wr.run, rb.open_on, rb.board_grade = run, laid_open, graded
        rb.plan_boxed_start = lambda path_, **k: (lambda: None) if not boxed else \
            (lambda: set() if os.path.basename(path_) == 'g.kicad_pcb' else set(boxed))
        rb.pockets_full = lambda *a, **k: []
        # (the pad's way as the cage test finds one: along its layer, across a leg it asks to move)
        rb._caged_on = lambda *a, **k: True
        rb.ball_channel = lambda pcb_, pad_, *a, **k: dict(
            lines=[((pad_.global_x, pad_.global_y), (pad_.global_x, pad_.global_y + 2.0), 'F.Cu')], vias=[],
            lanes=['DP_P'], short=0.05, end='net')
        said = []
        try:
            got = rb._router_step(lay_b, lay_b, lay_b[:-len('.kicad_pcb')] + '.summary.json', 0,
                                  dict(group_sj(), field=lay_b), [('U1', 'U2')], router, None, True, said.append, {},
                                  lay_again=False)
        finally:
            (wr.run, rb.open_on, rb.board_grade, rb.plan_boxed_start, rb.pockets_full, rb._caged_on,
             rb.ball_channel, rb.places_taken) = saved
        return got[4], runs, dict(read_protected_nets(pro_path_for_board(got[0]))), said
    kept_way = lambda run_: run_[1].get('SIG') == rb.WAY_HOLD       # noqa: E731
    pad = rb.walled_nets(PCB, group_sj(walled=['U1.3']), 'U1')
    rec, runs, held, _said = step(pad, {'SIG'}, protect={'HELD': 'bus', 'DP_N': 'bus'})
    check('5. the net of a pad walled in: route.py\'s board holds both legs of the board\'s pair',
          len(runs) == 1 and runs[0][0] == ['SIG'] and {'DP_P', 'DP_N', 'HELD'} <= set(runs[0][1]), runs)
    check('5. ...the board it leaves holds the pair no more, a net protected before as it was',
          held.get('HELD') == 'bus' and held.get('DP_N') == 'bus' and 'DP_P' not in held and held.get('SIG'), held)
    left = [dict(src='U1', dest='U2', group='U1', nets=1, names=['B1'], legs=[])]
    rec, runs, held, _said = step(left, {'B1'})
    check('5. ...a leftover alone: both legs held as well, and no more after',
          len(runs) == 1 and {'DP_P', 'DP_N'} <= set(runs[0][1]) and not {'DP_P', 'DP_N'} & set(held), (runs, held))
    row = [dict(src='U1', dest='J1', group='U1', nets=2, names=['DP_P', 'DP_N'], legs=[])]
    rec, runs, held, said = step(row, {'DP_P'})
    check('6. a pair among the nets, one leg left open: the first round alone',
          [r[0] for r in runs] == [['DP_N', 'DP_P']] and len(rec['rounds']) == 1 and rec['open'] == ['DP_N'],
          ([r[0] for r in runs], rec['open']))
    rec, runs, held, said = step([dict(row[0], nets=1, names=['DP_N'])], set())
    check('6. ...one leg of it alone among them: asked by itself as any net',
          [r[0] for r in runs] == [['DP_N'], ['DP_N']] and rec['open'] == ['DP_N'], ([r[0] for r in runs], rec['open']))
    rec, runs, held, said = step(left + pad, {'B1'})
    check('6. a net open after the round, and by itself on the lay: the rounds end there, the group not laid again',
          [r[0] for r in runs] == [['B1', 'SIG'], ['SIG']] and len(rec['rounds']) == 1 and rec['open'] == ['SIG']
          and not rec['relaid'], ([r[0] for r in runs], rec['open'], said[-4:]))

    # ---- 7. a pair joined whole, a pad shut in by it
    both, asked = {'DP_P', 'DP_N'}, lambda runs_: [r[0] for r in runs_ if r[0] != ['SIG']]
    rec, runs, held, said = step(row, both, shuts='R1.1')
    check('7. a pair\'s round that shuts a pad in, both legs joined, no violation: a round more, the pad\'s way kept',
          asked(runs) == [['DP_N', 'DP_P']] * 2 and not kept_way(runs[0]) and kept_way(runs[-1]),
          (runs, said[-6:]))
    check('7. ...it leaves the board clean and stands, both legs joined, the pad\'s way taken up',
          rec['kept'] == 2 and rec['open'] == [] and rec['rounds'][-1]['walled'] == 0 and held.get('SIG') != rb.WAY_HOLD,
          (rec['kept'], rec['open'], rec['rounds'][-1], held))
    rec, runs, held, said = step(row, both, shuts='R1.1', takes=[[], ['J1.2'], []])
    check('7. ...it took a pad\'s last place for a via: a third round, both ways held, stands',
          len(rec['rounds']) == 3 and rec['kept'] == 3 and kept_way(runs[-1]) and runs[-1][1].get('TWO') == rb.WAY_HOLD,
          (rec['kept'], [r_['places'] for r_ in rec['rounds']], runs[-1], said[-4:]))
    rec, runs, held, said = step(row, both)
    check('7. ...a pair\'s round clean at once: the only one', len(rec['rounds']) == 1 and rec['kept'] == 1, asked(runs))
    rec, runs, held, said = step(row, both, shuts='R1.1', drc=1)
    check('7. ...beside a violation: the first round alone', len(rec['rounds']) == 1, asked(runs))
    rec, runs, held, said = step(row, both, shuts='R1.1', boxed=['TWO'])
    check('7. ...beside a net its routes left no way: the first round alone', len(rec['rounds']) == 1, asked(runs))
    rec, runs, held, said = step(row, both, shuts='R1.1', then={'DP_P'})
    check('7. ...a second round that leaves a leg open: the last, and the first stands',
          len(rec['rounds']) == 2 and rec['kept'] == 1 and rec['rounds'][1]['open'] == ['DP_N'],
          (rec['kept'], [r_['open'] for r_ in rec['rounds']]))

    # ---- 8. a pair asked of the pair router first
    asked_pair = [p_[0] for p_ in pair_runs]
    check('8. the pair router asked for the pair first, at two sizes, and its legs of route.py where it has no way', asked_pair[:2] == [['DP_N', 'DP_P']] * 2
          and len({p_[1:] for p_ in pair_runs}) == 2 and ['DP_N', 'DP_P'] in asked(runs), (pair_runs, asked(runs)))
    rec, runs, held, said = step(row, set(), coupled=True)
    check('8. ...laid coupled: once, and route.py asked for nothing', len(pair_runs) == 1 and runs == [] and rec['open'] == [] and len(rec['rounds']) == 1,
          (pair_runs, runs, rec['open']))
    check('8. ...both legs protected, and said', {'DP_P', 'DP_N'} <= set(held) and any('laid coupled by the pair router' in s_ for s_ in said), (held, said))
    rec, runs, held, said = step(row + left, {'B1'}, coupled=True)
    check('8. ...with a leftover beside it: route.py asked for that alone, the pair on its board', asked(runs) == [['B1']] and rec['open'] == [], (runs, rec['open']))
    rec, runs, held, said = step([dict(row[0], nets=1, names=['DP_N'])], {'DP_N'}, coupled=True)
    check('8. ...one leg alone: never asked of the pair router', pair_runs == [] and asked(runs) == [['DP_N']], (pair_runs, runs))
except Exception:       # (the exit below would hide it, and the checks made so far read as all of them)
    traceback.print_exc()
    check('BROKEN TEST: it ended before its last check', False)
finally:
    rb.is_array = real_arr
    shutil.rmtree(tmp, ignore_errors=True)
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    sys.exit(1 if BAD or not N[0] else 0)
