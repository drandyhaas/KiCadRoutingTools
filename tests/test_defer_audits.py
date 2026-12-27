#!/usr/bin/env python3
"""route.py --defer-audits: an intermediate route step leaves its
disclosure-only end-of-run passes to the chain's last route step.

A route step ends with passes that only report (the final re-grade of the
written board, the pour-cut audit, the pad-contact and keep-out audits). A
chain of route steps ran each once per step, on a board the next step was
about to change. With the flag a step skips them and records what it owes in
its output's project; the next route step without the flag runs them over the
whole board and clears the record.

Checks, on a small in-repo board with a pour, routed in three steps:
  1. the copper is the same with and without the flag, step by step, but
     for the last look at the tracks (pull_straight), which the flag leaves
     to a later step as well: only the last step takes it. The chain without
     the flag says so of its first two steps as the autorouter does of its
     own (KICAD_CHAIN_STEP): the two mean the same there
  2. a deferring step says so (console, JSON_SUMMARY_MIN, --json-out), ships
     no re-grade, and leaves the record: its nets, the pour's open pads on
     the first step's input, the step count
  3. the last step runs what was owed: it grades the earlier steps' nets,
     reports them apart from its own tally, and clears the record
  4. a net of a deferring step that is broken on the board the last step
     ships is named there, and not counted in the last step's own `failed`
  5. a deferring step that owns a pour net (it changed the net's copper)
     keeps its re-grade, which the improvement gate reads
  6. a board with no project beside it cannot carry the record: the flag is
     ignored, said so, and the step runs its own audits
  7. the record's helpers: one more deferring step adds to it, the first
     pour reading stands, {} clears it, None leaves it
  8. the pour-cut audit against a recorded reading: the row counts from it
     and is marked
  9. a step without the flag that routes nothing runs none of what is owed:
     it says STILL OWED (console, JSON_SUMMARY_MIN) and leaves the record

`run_all` runs it as two units (`RUN_ALL_PARTS`): rows 1-4 and 9, which read
the chain, and rows 5-8, which do not.

    python3 tests/test_defer_audits.py [--part I/2]
"""
import argparse
import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
sys.path[:0] = [TESTS_DIR, os.path.join(ROOT, 'py_router')]

from run_utils import evidence, tool, tool_env          # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'flat_hierarchy.kicad_pcb')
STEP_NETS = (['Net-(D*'], ['Net-(R*', 'Net-(Q*'], ['*'])
# a four-layer board whose plane nets a route step taps, so it changes them
POUR_BOARD = os.path.join(ROOT, 'kicad_files', 'kit-dev-coldfire-xilinx_5213.kicad_pcb')
POUR_NETS = ['GND', '+3.3V']
FAILS = []
#: the two halves of PARTS below
RUN_ALL_PARTS = 2


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(f"  {'PASS' if cond else 'FAIL'} {name}" + (f'  [{detail}]' if detail and not cond else ''))


def route(src, dst, nets, *flags, chain_step=False):
    """(log text, --json-out document, JSON_SUMMARY_MIN) of one route step.
    CHAIN_STEP: marked as the autorouter marks its steps."""
    js = os.path.splitext(dst)[0] + '.json'
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), src, dst,
                        '--nets', *nets, '--json-out', js, *flags],
                       capture_output=True, text=True, encoding='utf-8',
                       errors='replace', timeout=900,
                       env={**tool_env(), 'KICAD_CHAIN_STEP': '1' if chain_step else ''})
    out = r.stdout + r.stderr
    assert r.returncode == 0 and 'Traceback' not in out, out[-3000:]
    evidence(dst, 'routed board')
    with open(evidence(js, 'route summary'), encoding='utf-8') as fh:
        doc = json.load(fh)
    m = re.search(r'^JSON_SUMMARY_MIN: (\{.*\})$', out, re.M)
    return out, doc, json.loads(m.group(1)) if m else None


def copper(path):
    """The board's text with its uuids blanked."""
    with open(path, encoding='utf-8') as fh:
        return re.sub(r'\((uuid|tstamp) "?[0-9a-fA-F-]+"?\)', '(uuid X)', fh.read())


def record(board):
    with open(os.path.splitext(board)[0] + '.kicad_pro', encoding='utf-8') as fh:
        return (json.load(fh).get('kicad_routing_tools') or {}).get('deferred_audits')


def stage(d, name='s0'):
    dst = os.path.join(d, name + '.kicad_pcb')
    shutil.copy(BOARD, dst)
    shutil.copy(os.path.splitext(BOARD)[0] + '.kicad_pro',
                os.path.splitext(dst)[0] + '.kicad_pro')
    return dst


def chain(d, defer):
    """Three route steps; the first two defer when `defer`. Returns each
    step's (board, log, json, min)."""
    os.makedirs(d)
    cur, out = stage(d), []
    for k, nets in enumerate(STEP_NETS, 1):
        dst = os.path.join(d, f's{k}.kicad_pcb')
        more = k < len(STEP_NETS)
        out.append((dst,) + route(cur, dst, nets, *(['--defer-audits'] if defer and more else []),
                                  chain_step=more and not defer))
        cur = dst
    return out


def chained(td):
    """Rows 1-4 and 9: the three-step chain routed with and without the flag."""
    evidence(BOARD, 'fixture board')
    full = chain(os.path.join(td, 'full'), False)
    dfr = chain(os.path.join(td, 'defer'), True)

    print('1. the copper')
    for k in range(3):
        check(f'1. step {k + 1} writes the same board with and without the flag',
              copper(full[k][0]) == copper(dfr[k][0]))
        for what, its in (('with the flag', dfr), ('marked as the autorouter marks its steps', full)):
            check(f'1. {what}, step {k + 1} takes the last look at the tracks only where it is the last',
                  ('Last look (end of run)' in its[k][1], 'left to a later step of the chain' in its[k][1]) == (k == 2, k < 2))

    print('2. a deferring step')
    for k in (0, 1):
        board, log, doc, mn = dfr[k]
        owed = (doc.get('deferred_audits') or {}).get('deferred') or []
        check(f'2. step {k + 1} names what it deferred on the console',
              'DEFERRED (--defer-audits), NOT run on this step\'s board: final re-grade' in log)
        check(f'2. step {k + 1}: --json-out and JSON_SUMMARY_MIN carry deferred_audits',
              {'final_regrade', 'pour_cuts', 'pad_contacts'} <= set(owed)
              and mn and mn.get('deferred_audits') == owed, f'{owed} {mn}')
        check(f'2. step {k + 1} ships no re-grade and no whole-run headline',
              'regrade' not in doc and 'JSON_REGRADE' not in log
              and 'Run complete -- whole run' not in log)
        check(f'2. step {k + 1} still runs the improvement gate when it has input copper',
              ('JSON_IMPROVEMENT_GATE' in log) == (k > 0))
        check(f'2. the undeferred step {k + 1} re-grades', 'regrade' in full[k][2]
              and 'deferred_audits' not in full[k][2])
    r1, r2 = record(dfr[0][0]), record(dfr[1][0])
    n1 = set(full[0][2]['routed_single']) | {d['net_name'] for d in full[0][2].get('failed_multipoint') or []}
    check('2. step 1 leaves the record: one step, its nets, the pour read on its input',
          r1 and r1['steps'] == 1 and n1 and n1 <= set(r1['nets'])
          and r1['pour_before'] == {'GND': 0}, f'{r1}')
    check('2. step 2 adds to it: two steps, both steps\' nets, the first pour reading',
          r2 and r2['steps'] == 2 and set(r1['nets']) < set(r2['nets'])
          and r2['pour_before'] == r1['pour_before'], f'{r2}')
    check('2. no record without the flag', all(record(s[0]) is None for s in full))

    print('3. the last step')
    board, log, doc, mn = dfr[2]
    run = doc.get('deferred_audits_run') or {}
    d = (doc.get('regrade') or {}).get('deferred') or {}
    check('3. it says it ran the audits of two earlier steps',
          'Deferred audits of 2 earlier route step(s) run here, over the whole board' in log
          and run.get('steps') == 2 and run.get('still_owed') == []
          and {'final_regrade', 'pour_cuts', 'pad_contacts'} <= set(run.get('audits') or ()),
          f'{run}')
    check('3. every net of the earlier steps is graded on its board, here or in its own tally',
          d and d['graded_nets'] + d['owned_by_this_step'] == len(r2['nets'])
          and d['graded_nets'] > 0 and d['broken'] == [], f'{d}')
    check('3. JSON_SUMMARY_MIN carries the deferred re-grade',
          mn and mn.get('deferred_regrade') == {'graded_nets': d.get('graded_nets'), 'broken': []},
          f'{mn}')
    check('3. its own tally is the undeferred chain\'s',
          all(doc.get(key) == full[2][2].get(key) for key in
              ('failed', 'successful', 'failed_single', 'open_single', 'failed_multipoint',
               'pour_cuts', 'pad_contacts', 'pad_grazes')))
    check('3. the record is cleared', record(board) is None
          and 'Deferred audits: record cleared' in log)

    print('4. a deferred net broken on the last step\'s board')
    import route as route_mod
    from kicad_parser import parse_kicad_pcb
    d4 = os.path.join(td, 'cut')
    os.makedirs(d4)
    cut = os.path.join(d4, 'cut.kicad_pcb')
    shutil.copy(dfr[1][0], cut)
    shutil.copy(os.path.splitext(dfr[1][0])[0] + '.kicad_pro', os.path.splitext(cut)[0] + '.kicad_pro')
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(cut)
    name_of = {i: n.name for i, n in pcb.nets.items()}
    victim = next(n for n in sorted(r1['nets'])
                  if any(name_of.get(s.net_id) == n for s in pcb.segments))
    gone = [s for s in pcb.segments if name_of.get(s.net_id) == victim]
    n_s, _ = route_mod._strip_written_copper(cut, gone, [], name_of)
    check('4. the fixture: one deferred net\'s tracks removed from the board',
          n_s == len(gone) > 0, f'{n_s} of {len(gone)}')
    out4 = os.path.join(d4, 'last.kicad_pcb')
    log, doc, mn = route(cut, out4, ['VCC'])
    broken = [b['net_name'] for b in ((doc.get('regrade') or {}).get('deferred') or {}).get('broken') or []]
    check('4. the last step names it among the earlier steps\' nets',
          broken == [victim] and f'BROKEN on this board (not in `failed`): {victim}' in log
          and mn['deferred_regrade']['broken'] == [victim], f'{broken}')
    check('4. ...and does not count it in its own failed', doc.get('failed') == 0
          and victim not in (doc.get('failed_single') or []) + (doc.get('open_single') or []))

    print('9. a step without the flag that routes nothing')
    d9 = os.path.join(td, 'idle')
    os.makedirs(d9)
    src9 = os.path.join(d9, 's2.kicad_pcb')
    shutil.copy(dfr[1][0], src9)
    shutil.copy(os.path.splitext(dfr[1][0])[0] + '.kicad_pro', os.path.splitext(src9)[0] + '.kicad_pro')
    done = sorted(full[0][2]['routed_single'])[:3]      # step 1's, routed
    out9 = os.path.join(d9, 'idle.kicad_pcb')
    log, doc, mn = route(src9, out9, done)
    check('9. the fixture: the step finds its nets already connected',
          done and mn and mn.get('status') == 'already_connected', f'{done} {mn}')
    check('9. it says the deferred audits are still owed, and which',
          'STILL OWED: 2 earlier route step(s) deferred their end-of-run audits' in log
          and mn.get('deferred_audits_owed') == r2['audits'], f'{mn}')
    check('9. ...and leaves the record as it was', record(out9) == r2, f'{record(out9)}')


def apart(td):
    """Rows 5-8: a pour net's step, a bare board, the record and the audit."""
    print('5. a deferring step that owns a pour net')
    d5 = os.path.join(td, 'pour')
    os.makedirs(d5)
    src5 = os.path.join(d5, 's0.kicad_pcb')
    shutil.copy(evidence(POUR_BOARD, 'fixture board'), src5)
    with open(os.path.join(d5, 's0.kicad_pro'), 'w', encoding='utf-8') as fh:
        fh.write('{}')
    log, doc, mn = route(src5, os.path.join(d5, 's1.kicad_pcb'), POUR_NETS, '--defer-audits')
    owed = (doc.get('deferred_audits') or {}).get('deferred') or []
    check('5. it keeps its re-grade, and says why',
          'regrade' in doc and 'final_regrade' not in owed
          and 'Final re-grade NOT deferred: this step owns pour net(s)' in log
          and 'Run complete -- whole run' in log, f'{owed}')
    check('5. ...and defers the rest', 'pad_contacts' in owed, f'{owed}')
    check('5. ...so its record owes no net a re-grade',
          (record(os.path.join(d5, 's1.kicad_pcb')) or {}).get('nets') == [])

    print('6. no project beside the input')
    d6 = os.path.join(td, 'bare')
    os.makedirs(d6)
    bare = os.path.join(d6, 's0.kicad_pcb')
    shutil.copy(BOARD, bare)
    log, doc, mn = route(bare, os.path.join(d6, 's1.kicad_pcb'), STEP_NETS[0], '--defer-audits')
    check('6. the flag is ignored, and the step says so',
          '--defer-audits ignored: no .kicad_pro beside the input board' in log)
    check('6. ...and runs its own audits', 'regrade' in doc and 'deferred_audits' not in doc
          and 'deferred_audits' not in mn)

    print('7. the record')
    import deferred_audits as da
    from protected_nets import persist_deferred_audits
    a = da.merged(None, ['final_regrade', 'pour_cuts'], ['B', 'A'], {'P': 3}, ['T'])
    b = da.merged(a, ['pad_contacts'], ['C', 'A'], {'P': 9, 'Q': 1})
    check('7. one more deferring step adds its audits, nets and pours; the first reading stands',
          a == {'steps': 1, 'audits': ['final_regrade', 'pour_cuts'], 'nets': ['A', 'B'],
                'pour_before': {'P': 3}, 'tap_nets': ['T']}
          and b == {'steps': 2, 'audits': ['final_regrade', 'pour_cuts', 'pad_contacts'],
                    'nets': ['A', 'B', 'C'], 'pour_before': {'P': 3, 'Q': 1}, 'tap_nets': ['T']},
          f'{a} {b}')
    check('7. pending: a record round-trips, nothing owed reads None',
          da.pending({da.KEY: b}) == b and da.pending({}) is None
          and da.pending({da.KEY: {'steps': 0}}) is None and da.pending({da.KEY: 'x'}) is None)
    pro = os.path.join(d6, 'rec.kicad_pro')
    with open(pro, 'w', encoding='utf-8') as fh:
        json.dump({'kicad_routing_tools': {'other': 1}}, fh)

    def ns():
        with open(pro, encoding='utf-8') as fh:
            return json.load(fh)['kicad_routing_tools']
    said = io.StringIO()
    with contextlib.redirect_stdout(said):
        w_none = (persist_deferred_audits(pro, None), da.KEY in ns())
        w_rec = (persist_deferred_audits(pro, b), ns().get(da.KEY), ns().get('other'))
        w_clear = (persist_deferred_audits(pro, {}), da.KEY in ns(), ns().get('other'))
        w_bare = persist_deferred_audits(os.path.join(d6, 'none.kicad_pro'), b)
    check('7. None writes nothing', w_none == (False, False), f'{w_none}')
    check('7. a record is written beside the other records', w_rec == (True, b, 1), f'{w_rec}')
    check('7. {} clears it and keeps the others', w_clear == (True, False, 1), f'{w_clear}')
    check('7. a record with no project to hold it is refused loudly',
          w_bare is False and 'could not be recorded' in said.getvalue())

    from route_summary import apply_unregraded_tally
    lap = [{'routed_single': ['A', 'B', 'C'], 'failed_single': ['D'],
            'multipoint_pads_total': 10, 'multipoint_pads_connected': 8},
           {'routed_single': ['D'], 'failed_single': [], 'open_single': ['B'],
            'failed_multipoint': [{'net_name': 'B', 'failed_pads': [1, 2]}],
            'multipoint_pads_total': 0, 'multipoint_pads_connected': 0}]
    m = apply_unregraded_tally(dict(lap[-1]), lap)
    check('7. a deferred re-grade leaves the summaries\' tally between them, not the last '
          'lap\'s alone', m['routed_single'] == ['A', 'C', 'D'] and m['successful'] == 3
          and (m['multipoint_pads_total'], m['multipoint_pads_connected']) == (10, 8)
          and m['open_single'] == ['B'], f'{m}')
    one = {'routed_single': ['A'], 'successful': 1}
    check('7. ...and a single summary is left as it is',
          apply_unregraded_tally(dict(one), [one]) == one)

    print('8. the pour-cut audit against a recorded reading')
    import pour_guard
    from test_pour_grade_one_build import cut_copper
    from test_fill_model_left_behind import read, zone_of
    pcb = read(os.path.join(ROOT, 'kicad_files', 'flat_hierarchy.kicad_pcb'), 'B.Cu')
    net = pcb.nets[zone_of(pcb, 'B.Cu').net_id].name
    before = (list(pcb.segments), list(pcb.vias))
    after = (list(pcb.segments) + cut_copper(pcb, 'B.Cu'), list(pcb.vias))
    own = pour_guard.audit_pour_cuts(pcb, before, pcb, after, [net])
    ob, oa = own[0]['open_pads_before'], own[0]['open_pads_after']
    check('8. the fixture: the cut strands pads of the pour', len(own) == 1 and oa > ob >= 0)
    check('8. open_pads_by_net is the audit\'s "before" reading',
          pour_guard.open_pads_by_net(pcb, before, [net, 'no such net']) == {net: ob})
    rows = pour_guard.audit_pour_cuts(pcb, after, pcb, after, [net], baseline={net: ob})
    check('8. a recorded reading is the row\'s "before", whatever this step\'s input was',
          rows == [{'net': net, 'open_pads_before': ob, 'open_pads_after': oa,
                    'since_deferred': True}], f'{rows}')
    check('8. ...and the console line says the count is since the deferring step',
          'since the first route step that deferred' in pour_guard.format_pour_cuts(rows)
          and 'since the first' not in pour_guard.format_pour_cuts(own))
    check('8. no row when the board is no worse than the recorded reading',
          pour_guard.audit_pour_cuts(pcb, after, pcb, after, [net], baseline={net: oa}) == [])


#: rows 1-4 and 9 | rows 5-8; each half routes its own boards
PARTS = [chained, apart]


def _part(text):
    i, _, n = text.partition('/')
    try:
        i, n = int(i), int(n)
    except ValueError:
        raise argparse.ArgumentTypeError(f'--part wants I/N, got {text!r}')
    if not 0 <= i < n:
        raise argparse.ArgumentTypeError(f'--part {text}: need 0 <= I < N')
    return i, n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--part', type=_part, default=None, metavar='I/N',
                    help='run every N-th of PARTS from the I-th (0-based)')
    i, n = ap.parse_args().part or (0, 1)
    parts = PARTS[i::n]
    if not parts:
        print('part is EMPTY -- nothing to run, asserting nothing')
        return 0
    td = tempfile.mkdtemp(prefix='defer_audits_')
    for part in parts:
        part(td)
    shutil.rmtree(td, ignore_errors=True)
    print()
    if FAILS:
        print(f'FAILED ({len(FAILS)}): ' + '; '.join(FAILS))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
