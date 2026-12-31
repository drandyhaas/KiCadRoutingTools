#!/usr/bin/env python3
"""The final reconciliation hands on its best board, not its last lap's.

A lap retries the open nets with the right to pull out whole ones, and leaves
some of those open for the next lap. Nothing compared the board after a lap
with the board before it, so what the last lap left shipped, up to 24 nets
worse than the board the laps began with.

Checks:
  1. batch_route on a small board, CLI and GUI: the main pass routes two nets
     and leaves two boxed-in ones open. The laps are scripted stand-ins: lap 1
     connects one of the two, lap 2 takes both routed nets out. The board of
     lap 1 ships, with the run's records as they stood after lap 1: the
     clearance floor, the project beside the board, the notes for it, and
     summaries that agree between the log and --json-out. Where the last lap
     is the best its board ships, and where every lap is worse the board from
     before them does.
  2. LapBoard.restore puts back what a lap changed in place on the shared
     model: a via moved, a part moved with its queued move, a result's lists.
  3. hand_on_best: the order of the boards, the latest of equals, a board
     KiCad refuses gives way to the next best, and only the boards that could
     still win are graded.

    python3 tests/test_reconcile_best_lap.py
"""
import contextlib
import io
import json
import os
import sys
import tempfile
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import clearance_ledger                                          # noqa: E402
import protected_nets                                            # noqa: E402
import reconcile_laps as rl                                      # noqa: E402
import route                                                     # noqa: E402
import route_summary                                             # noqa: E402
from kicad_parser import Segment, parse_kicad_pcb                # noqa: E402
from kicad_writer import generate_segment_sexpr                  # noqa: E402

failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}"
          + (f": {detail}" if detail and not ok else ''))
    if not ok:
        failures.append(label)


# ------------------------------------------------------------ 1. batch_route
NETS = {1: 'T1', 2: 'T2', 3: 'A', 4: 'B', 5: 'W'}


def board_text():
    """T1 and T2 each have a pad ringed by locked copper on the one routing
    layer; A and B are open and route straight."""
    def part(ref, x, y, *pads):
        return (f' (footprint "test:{ref}" (layer "F.Cu") (at {x} {y})\n'
                f'  (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS"))\n'
                + ''.join(f'  (pad "{i}" smd rect (at {dx} 0) (size 0.6 0.6) '
                          f'(layers "F.Cu") (net {n} "{NETS[n]}"))\n'
                          for i, (dx, n) in enumerate(pads, 1)) + ' )\n')
    ring, k = '', 0
    for cy in (10, 20):
        c = [(9, cy - 1), (11, cy - 1), (11, cy + 1), (9, cy + 1)]
        for a, b in zip(c, c[1:] + c[:1]):
            k += 1
            ring += (f' (segment (start {a[0]} {a[1]}) (end {b[0]} {b[1]}) '
                     f'(width 0.3) (locked yes) (layer "F.Cu") (net 5) '
                     f'(uuid "00000000-0000-0000-0000-0000000001{k:02d}"))\n')
    return ('(kicad_pcb (version 20240108) (generator test)\n'
            ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) '
            '(44 "Edge.Cuts" user))\n (net 0 "")\n'
            + ''.join(f' (net {i} "{n}")\n' for i, n in NETS.items())
            + ' (gr_rect (start 0 0) (end 40 45) (layer "Edge.Cuts") '
              '(width 0.1))\n'
            + part('U1', 10, 10, (0, 1)) + part('U2', 30, 10, (0, 1))
            + part('U3', 10, 20, (0, 2)) + part('U4', 30, 20, (0, 2))
            + part('U5', 10, 30, (0, 3), (20, 3))
            + part('U6', 10, 35, (0, 4), (20, 4))
            + part('U7', 10, 40, (0, 5), (4, 5)) + ring + ')\n')


def pads(pcb, name):
    return next(pcb.pads_by_net[i] for i, n in pcb.nets.items()
                if n.name == name)


def open_nets(pcb):
    from improvement_gate import net_connectivity_map
    return sorted(pcb.nets[i].name for i, g in net_connectivity_map(pcb).items()
                  if not g[0] and pcb.nets[i].name != 'W')


def run(gui, script):
    """The real outer batch_route over scripted laps: `script` holds, per lap,
    (net it connects or None, nets it takes out); 'dies' for the net: the lap
    raises once it has changed the board. Returns what shipped."""
    real, ask, laps = route.batch_route, route._ask_open_nets, []

    def lap(input_file, output_file, net_names, **kw):
        add, out = script[len(laps)]
        laps.append(list(net_names))
        pcb = kw['pcb_data'] if gui else parse_kicad_pcb(input_file)
        gone = {i for i, n in pcb.nets.items() if n.name in out}
        cut = [s for s in pcb.segments if s.net_id in gone]
        new = []
        if add and add != 'dies':
            a, b = pads(pcb, add)
            new = [Segment(start_x=a.global_x, start_y=a.global_y,
                           end_x=b.global_x, end_y=b.global_y, width=0.15,
                           layer='F.Cu', net_id=a.net_id)]
        if gui:
            pcb.segments = [s for s in pcb.segments if s not in cut] + new
        else:
            if cut:
                route._strip_written_copper(output_file, cut, [], NETS)
            with open(output_file, encoding='utf-8') as f:
                t = f.read()
            t = t[:t.rindex(')')] + ''.join(
                generate_segment_sexpr((s.start_x, s.start_y),
                                       (s.end_x, s.end_y), s.width, s.layer,
                                       s.net_id, NETS[s.net_id]) + '\n'
                for s in new) + ')\n'
            with open(output_file, 'w', encoding='utf-8') as f:
                f.write(t)
            with open(output_file[:-9] + 'kicad_pro', 'w') as f:
                json.dump({'lap': len(laps)}, f)
        if add == 'dies':
            raise RuntimeError('the lap died')
        # the books a lap writes
        clearance_ledger.record(0.15 - 0.02 * len(laps))
        protected_nets.note_protection_candidates({f'lap{len(laps)}': 'x'})
        s = {'routed_single': [add] if add else [], 'failed_single': [],
             'open_single': sorted(out), 'failed_multipoint': [],
             'terminal_restores': {n: 'stub' for n in out},
             'total_iterations': 1000, 'total_vias': 0, 'total_time': 0.0,
             'successful': 1, 'failed': len(out), 'scope': 'reconciliation-subset'}
        print('JSON_SUMMARY: ' + json.dumps(s))
        route_summary.sink_summary(s)
        n = (1 if add else 0, 1, 0.0)
        lap._targets_left_open = {}
        return n + ({'results': [{'net_name': add, 'new_segments': new,
                                  'new_vias': []}],
                     'segments_to_remove': cut},) if gui else n

    clearance_ledger.reset()
    protected_nets._notes.clear()
    route.batch_route = lap
    route._ask_open_nets = lambda *_a: None     # (what is asked of the board the laps hand on is test_open_nets_asked's)
    try:
        with tempfile.TemporaryDirectory() as td:
            src, dst, js = (os.path.join(td, n) for n in (
                'in.kicad_pcb', 'out.kicad_pcb', 'sum.json'))
            with open(src, 'w', encoding='utf-8') as f:
                f.write(board_text())
            with open(src[:-9] + 'kicad_pro', 'w', encoding='utf-8') as f:
                f.write('{}')
            pcb = parse_kicad_pcb(src)
            base = list(pcb.segments)
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                r = real(src, '' if gui else dst, ['T1', 'T2', 'A', 'B'],
                         layers=['F.Cu'], track_width=0.15, clearance=0.15,
                         grid_step=0.1, return_results=gui, json_out=js,
                         **({'pcb_data': pcb} if gui else {}))
            if gui:
                gone = {id(s) for s in r[3]['segments_to_remove']}
                pcb.segments = [s for s in base if id(s) not in gone] + [
                    s for x in r[3]['results'] for s in x['new_segments']]
                project = None
            else:
                pcb = parse_kicad_pcb(dst)
                with open(dst[:-9] + 'kicad_pro', encoding='utf-8') as f:
                    project = json.load(f).get('lap', 0)
            with open(js, encoding='utf-8') as f:
                doc = json.load(f)
    finally:
        route.batch_route, route._ask_open_nets = real, ask
    return types.SimpleNamespace(
        laps=len(laps), log=buf.getvalue(), open=open_nets(pcb), doc=doc,
        failed=r[1], project=project, floor=clearance_ledger.get_min(),
        notes=sorted(protected_nets.consume_protection_candidates()))


def t_run():
    for front, gui in (('CLI', False), ('GUI', True)):
        print(f'1. {front}: the best lap ships')
        r = run(gui, [('T1', ()), (None, ('A', 'B'))])
        # (vacuity: both laps ran)
        check('the two scripted laps ran', r.laps == 2
              and 'pass failed' not in r.log, r.log[-1500:])
        check('the board of lap 1 ships: T2 alone is open', r.open == ['T2'],
              str(r.open))
        check('... and the run says so', r.failed == 1
              and 'hands on the board of lap 1' in r.log, str(r.failed))
        check('the clearance floor and the notes are lap 1\'s',
              abs(r.floor - 0.13) < 1e-9 and r.notes == ['lap1'],
              f'{r.floor} {r.notes}')
        if not gui:
            check('... and so is the project beside the board', r.project == 1,
                  str(r.project))
        d = r.doc
        check('the summary names T2 and no net of the lap put back',
              d['failed_single'] + d['open_single'] == ['T2']
              and not d.get('terminal_restores') and 'put_back' not in d,
              str({k: d.get(k) for k in ('failed_single', 'open_single',
                                         'terminal_restores')}))
        check('... its work still counted', d['total_iterations'] >= 2000,
              str(d['total_iterations']))
        m = route_summary.merge_route_summaries(r.log)
        keys = ('failed_single', 'open_single', 'failed_multipoint', 'failed',
                'successful', 'terminal_restores', 'total_iterations', 'scope')
        check('the log reads as --json-out does',
              all(m.get(k) == d.get(k) for k in keys),
              str([(k, m.get(k), d.get(k)) for k in keys
                   if m.get(k) != d.get(k)]))

        r = run(gui, [(None, ('A',))])
        check('every lap worse: the board from before them ships',
              r.laps == 1 and r.open == ['T1', 'T2']
              and 'from before its laps' in r.log and r.notes == []
              and (r.floor or 0.15) > 0.131, f'{r.open} {r.notes} {r.floor}')

        r = run(gui, [('T1', ()), ('dies', ('A',))])
        check('a lap that dies leaves the best board before it',
              'pass failed' in r.log and r.open == ['T2'], str(r.open))

        r = run(gui, [('T1', ('A', 'B')), ('A', ())])
        check('a worse lap does not end the laps, and the last board ships '
              'when it is the best', r.laps == 2 and r.open == ['B', 'T2']
              and '(the last)' in r.log and 'JSON_LAPS_PUT_BACK' not in r.log
              and r.notes == ['lap1', 'lap2'], f'{r.laps} {r.open}')


# --------------------------------------------------------- 2. what is put back
def t_restore():
    print('2. LapBoard.restore undoes what a lap changed in place')
    from kicad_parser import Via
    from net_rescue import mirror_cap_moves
    with tempfile.TemporaryDirectory() as td:
        src = os.path.join(td, 'in.kicad_pcb')
        with open(src, 'w', encoding='utf-8') as f:
            f.write(board_text())
        pcb = parse_kicad_pcb(src)
    base = list(pcb.segments)
    a = pads(pcb, 'A')[0]
    via = Via(x=20.0, y=30.0, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'],
              net_id=a.net_id)
    pcb.vias.append(via)
    res = {'net_name': 'A', 'new_segments': [], 'new_vias': [via]}
    rd = {'results': [res], 'segments_to_remove': []}

    def model(d):
        gone = {id(s) for s in d['segments_to_remove']}
        segs = [s for s in base if id(s) not in gone] + [
            s for r in d['results'] for s in r['new_segments']]
        return {0: segs}, {0: [v for r in d['results'] for v in r['new_vias']]}

    before = rl.LapBoard(pcb, '', rd, model)
    pads_were = [(p.global_x, p.global_y) for p in pcb.footprints['U5'].pads]
    # the lap: a via nudged in place, a part moved, a result emptied, a track
    # of the input taken out
    via.x = 21.0
    move = {'reference': 'U5', 'new_x': 11.0, 'new_y': 30.0}
    pcb._pending_cap_moves = [move]
    mirror_cap_moves(pcb, [move])
    res['new_vias'] = []
    rd['segments_to_remove'].append(base[0])
    rd['results'].append({'net_name': 'B', 'new_segments': [], 'new_vias': []})
    pcb.segments, pcb.vias = base[1:], []
    after = rl.LapBoard(pcb, '', rd, model, before=before)
    check('(the two boards are told apart)',
          before.poses != after.poses and before.vias == 1 and after.vias == 0)
    before.restore()
    check('the via stands where it stood', (via.x, pcb.vias) == (20.0, [via]))
    check('the part and its pads are back, and its move is not queued',
          [(p.global_x, p.global_y) for p in pcb.footprints['U5'].pads]
          == pads_were and not pcb._pending_cap_moves)
    check('the change-set is the one before the lap',
          rd['results'] == [res] and res['new_vias'] == [via]
          and rd['segments_to_remove'] == []
          and [id(s) for s in pcb.segments] == [id(s) for s in base])


# ------------------------------------------------------------- 3. the order
class Stub:
    """A lap board of given grades: `bad` {net: joins missing}."""

    def __init__(self, bad=(), vias=0, track=0.0, pad_nets=(), copper=None):
        self.grades = {n: (n not in dict(bad), 1, dict(bad).get(n, 0))
                       for n in ('S1', 'S2', 'S3', 'P1', 'P2')}
        self.pours, self.pad_nets = {'P1', 'P2'}, list(pad_nets)
        self.vias, self.track, self.poses = vias, track, {}
        self.signature = copper or id(self)

    key, graded = rl.LapBoard.key, rl.LapBoard.graded


def pick(boards, verified=(), asked=(), refuse=(), cut=None, exact=None,
         takes=lambda grades: True):
    """(index handed on, indexes audited, indexes put on the table)"""
    boards, audited, was = list(boards), [], list(boards)
    cut = cut or {}

    def audit(b):
        i = boards.index(b)
        audited.append(i)
        return ({'verdict': 'refused' if i in refuse else
                 'kept' if i in cut else 'whole'}, b,
                {n: (False, 1, 1) for n in cut.get(i, ('P1',) if i in refuse
                                                   else ())})
    on = [len(boards) - 1]
    for i, b in enumerate(boards):
        b.restore = lambda i=i: on.append(i)
    got, rec, keys = rl.hand_on_best(
        boards, set(verified), set(asked), audit,
        lambda names: {n: e for n, e in (exact or {}).get(on[-1], {}).items()
                       if n in names}, takes)
    assert on[-1] == was.index(got), 'the board handed on is on the table'
    pick.keys = keys
    return was.index(got), audited, on[1:]


def t_order():
    print('3. the order of the boards')
    one, two = {'S1': 1}, {'S1': 1, 'S2': 1}
    check('fewest open nets, whatever the vias',
          pick([Stub(two), Stub(one, vias=9), Stub(two)])[0] == 1)
    check('then fewest joins missing',
          pick([Stub({'S1': 1}, vias=9), Stub({'S1': 4})])[0] == 0)
    check('then the board whose pours are whole',
          pick([Stub(one, vias=9), Stub({'P1': 1})])[0] == 0)
    check('then vias, then track',
          pick([Stub(one, 5, 9.0), Stub(one, 4, 9.0), Stub(one, 4, 8.0),
                Stub(one, 5, 1.0)])[0] == 2)
    check('the latest of equals, untouched',
          pick([Stub(one), Stub(one), Stub(one)]) == (2, [], []))
    v = ('P1',)
    check('a last board with nothing open is audited alone',
          pick([Stub(one), Stub(), Stub(vias=9)], v) == (2, [2], []))
    check('a refused board gives way to the next best, not to the first',
          pick([Stub({'S1': 1, 'S2': 1, 'S3': 1}), Stub(one), Stub()], v,
               refuse=(2,))[:2] == (1, [2, 1]))
    check('... and to the one before the laps when all are refused',
          pick([Stub(two), Stub(one), Stub()], v, refuse=(1, 2))[0] == 0)
    check('a board the improvement gate would turn away gives way to one it '
          'would take, and goes before a refused one',
          pick([Stub(two), Stub({'S1': 4}), Stub(two)],
               takes=lambda g: g['S1'][2] < 4)[0] == 2
          and pick([Stub({'S1': 4}), Stub(one)], v, refuse=(1,),
                   takes=lambda g: g['S1'][2] < 4)[0] == 0)
    check('a lap that changed no copper is not audited again',
          pick([Stub(two), Stub(one, copper='c'), Stub(one, copper='c')], v,
               refuse=(1, 2))[:2] == (0, [2]))
    check('a pour left cut counts as an open net',
          pick([Stub(two), Stub(one, vias=3), Stub(one)], v,
               cut={2: v})[:2] == (1, [2, 1]))
    check('a pour KiCad left open is asked of KiCad on every board weighed',
          pick([Stub(vias=1), Stub({'S1': 1}, vias=2)], asked=('P2',),
               exact={0: {'P2': (False, 3, 2)}, 1: {'P2': (True, 0, 0)}})[0]
          == 1)
    pick([Stub(one), Stub({'P2': 1}, vias=2), Stub()], asked=('P2',))
    check('a lap that was not weighed and has a pour open has no number of '
          'open nets told of it: all pours asked are taken as whole till then',
          [k and k[0] for k in pick.keys] == [1, None, 0], str(pick.keys))
    check('no board from before a pad swap goes on',
          pick([Stub(pad_nets='ab'), Stub(two, pad_nets='ba'),
                Stub({'S1': 1, 'S2': 1, 'S3': 1}, pad_nets='ba')])[0] == 1)


def main():
    t_run()
    t_restore()
    t_order()
    if failures:
        print(f"\nFAILED: {failures}")
        return 1
    print("\nALL PASSED")
    return 0


if __name__ == '__main__':
    sys.exit(main())
