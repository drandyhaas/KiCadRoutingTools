#!/usr/bin/env python3
"""A bus of a group that WROTE NO BOARD -- its process ended before its summary: a crash, a signal -- is graded with
its nets OPEN, never left out of the grade, and fails the group's status (awx/negotiated_buses.py: route_on_field,
dead_bus_nets, group_status; awx/route_bus.py: _bus_rung).

  python3 tests/test_622_dead_bus_grade.py

The merged board used to be graded on the nets of the buses that wrote a board alone, so a clean bus beside one that
died read "0 open" on a board that left every net of the dead one open; and a bus a signal ended has a NEGATIVE return
code, the least of the buses' exits, so the group's status read 0.

1. group_status: the worst bus's status -- a bus with no board, no status, or a signal's (negative) one failed (1); a
   cross-bus conflict, or a merge with no verdict, fails the group;
2. dead_bus_nets: a bus's nets as the group's model gave them (group.json, a bus to several parts by its model name),
   None where the model holds no plan for it;
3. route_on_field, one bus of two dead (its process ended by a signal): its nets, as the model gave them, graded on
   its own parts of the merged board -- open there, by the connectivity test the grade uses (open_on); the grade
   names it dead and not ok; the group's status and its summary's exit 1. The other bus, laid, stays connected;
4. ...the model read where the field lies when the settings do not name it;
5. ...a dead bus the model holds no plan for: the group not clean all the same, its status 1;
6. _bus_rung, a failed bus that wrote no board on its rung: graded with its nets (the rung's model's, else the run
   before it's) on the parts it routes, and the rung's status 1.
"""
import contextlib
import gzip
import io
import json
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
FIX = os.path.join(ROOT, 'tests', 'fixtures', 'bus_boards', 'h3.kicad_pcb.gz')
if not os.path.isfile(FIX):
    raise SystemExit(f'BROKEN TEST: no fixture {FIX}')

import group_ends as ge  # noqa: E402
import negotiated_buses as nb  # noqa: E402
import route_bus as rb  # noqa: E402
from coherent_nets import net_keys  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402

BAD, N = [], [0]


def check(what, ok, got=None):
    N[0] += 1
    if not ok:
        BAD.append(what)
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok or got is None else f' -- got {got}'))


def quiet(*_a, **_k):
    pass


def parse(path):
    with contextlib.redirect_stdout(io.StringIO()):
        return parse_kicad_pcb(path)


# 1. the group's status
def run(ex, summary='s.json'):
    return {'exit': ex, 'summary': summary}


check('1. a bus a signal ended (its return code negative) beside a clean one: the group failed',
      nb.group_status([run(0), run(-6, None)]) == 1, nb.group_status([run(0), run(-6, None)]))
check('1. ...a bus with no status, or one that exited 0 with no board: failed',
      nb.group_status([run(0), run(None)]) == 1 and nb.group_status([run(0), run(0, None)]) == 1)
check('1. every bus clean, no conflict: 0; a bus\'s own status stands', nb.group_status([run(0), run(0)]) == 0
      and nb.group_status([run(2), run(0)]) == 2)
check('1. a conflict, or a merge with no verdict: failed', nb.group_status([run(0)], 2) == 1
      and nb.group_status([run(0)], None) == 1)

# the fixture: its largest part the buses' source, the part sharing the most nets with it the bus that dies, and a
# small bus whose pads lie on one layer, laid pad to pad, the bus that lives
work = tempfile.mkdtemp()
BOARD = os.path.join(work, 'board.kicad_pcb')
with gzip.open(FIX, 'rb') as fi, open(BOARD, 'wb') as fo:
    shutil.copyfileobj(fi, fo)
PCB = parse(BOARD)
KEYS = net_keys(PCB)
SRC = max(PCB.footprints.values(), key=lambda f: len(f.pads)).reference


def shared(dest):
    """the nets with pads on both SRC and DEST: [(net, its pads on the two)]"""
    return [(n, [p for p in n.pads if p.component_ref in (SRC, dest)]) for n in PCB.nets.values()
            if n.name and {SRC, dest} <= {p.component_ref for p in n.pads}]


def one_layer(pads):
    got = None
    for p in pads:
        cu = {x for x in p.layers if x.endswith('.Cu') and not x.startswith('*')}
        got = cu if got is None else got & cu
    return sorted(got or ())


cands = sorted({p.component_ref for n in PCB.nets.values() for p in n.pads if any(q.component_ref == SRC
                                                                                  for q in n.pads)} - {SRC},
               key=lambda r: (-len(shared(r)), r))
DEAD = cands[0]
LIVE = next(r for r in cands[1:] if shared(r) and all(one_layer(ps) for _n, ps in shared(r)))
# (two buses' nets are apart: a net the two parts share is the live bus's)
LIVE_SH = shared(LIVE)
DEAD_SH = [(n, ps) for n, ps in shared(DEAD) if n.name not in {m.name for m, _p in LIVE_SH}]
DEAD_NETS = [KEYS.get(n.name, n.name) for n, _ps in DEAD_SH]
LIVE_NETS = [KEYS.get(n.name, n.name) for n, _ps in LIVE_SH]


def laid(path):
    """BOARD with the live bus laid: each of its nets' pads on its two parts chained by segments on their layer"""
    txt = open(BOARD, encoding='utf-8').read()
    segs, k = [], 0
    for n, ps in LIVE_SH:
        ly = one_layer(ps)[0]
        for a, b in zip(ps, ps[1:]):
            k += 1
            segs.append(f'\t(segment\n\t\t(start {a.global_x} {a.global_y})\n\t\t(end {b.global_x} {b.global_y})\n'
                        f'\t\t(width 0.1)\n\t\t(layer "{ly}")\n\t\t(net "{n.name}")\n'
                        f'\t\t(uuid "00000000-0000-0000-0000-{k:012d}")\n\t)\n')
    end = txt.rstrip().rfind(')')
    open(path, 'w', encoding='utf-8').write(txt[:end] + ''.join(segs) + txt[end:])
    return path


def group_dir(path, buses):
    """a group's model directory: group.json with each bus's plan, its nets in the model's names"""
    os.makedirs(path, exist_ok=True)
    json.dump({'buses': {ge.bus_key(d): {'plan': {'nets': ns}} for d, ns in buses.items()}},
              open(os.path.join(path, 'group.json'), 'w'))
    open(os.path.join(path, 'shared_field.kicad_pcb'), 'w').close()
    return path


# 2. a dead bus's nets by the model
g2 = group_dir(os.path.join(work, 'g2'), {'P+Q': ['A', 'B'], 'R': ['C']})
check('2. a bus\'s nets as the model gave them (a bus to several parts by its model name)',
      nb.dead_bus_nets(g2, 'P+Q') == ['A', 'B'] and nb.dead_bus_nets(g2, 'R') == ['C'])
check('2. ...none where the model holds no plan for it, or there is no model',
      nb.dead_bus_nets(g2, 'S') is None and nb.dead_bus_nets(os.path.join(work, 'none'), 'R') is None)

# (the evidence the grade below reads: every net of the bus that dies is a net of the board, with pads on its two
# parts, open as the board came; the live bus's nets one piece once laid)
LIVE_BOARD = laid(os.path.join(work, 'live.kicad_pcb'))
check('(the dying bus: nets of the board, each with pads on its two parts, every one open as the board came)',
      len(DEAD_NETS) >= 10 and len(rb.open_on(PCB, [(SRC, [DEAD], [n.name for n, _p in DEAD_SH])]))
      == len(DEAD_NETS), (DEAD, len(DEAD_NETS)))
check('(the live bus laid: its nets one piece on its parts)',
      LIVE_NETS and not rb.open_on(parse(LIVE_BOARD), [(SRC, [LIVE], [n.name for n, _p in LIVE_SH])]),
      (LIVE, LIVE_NETS))

GRADED = []


def grade_(board, routed, buses, work_, log=print, tag='board', field=None, router=()):
    """board_grade's open, as it reads it (the whole route's names to the board's, open_on); no DRC, nothing walled"""
    pcb = parse(routed)
    by_key = {KEYS.get(n.name, n.name): n.name for n in pcb.nets.values() if n.name}
    full = [(s, list(ds), [by_key.get(n, n) for n in ns]) for s, ds, ns in buses]
    GRADED.append(full)
    return {'open': rb.open_on(pcb, full), 'nets': sum(len(ns) for _s, _d, ns in full), 'drc': {'n': 0},
            'walled': {'walled': []}, 'ok': True}


def on_field(tag, plans, settings=True):
    """route_on_field, the source's two buses, the live one writing its board and summary, the other ended by a
    signal (-6) with neither -- every process and the merge stood in for. (code, summary, log)"""
    d = os.path.join(work, tag)
    group = group_dir(os.path.join(d, 'group'), plans)
    field = os.path.join(group, 'shared_field.kicad_pcb')
    out = os.path.join(d, 'out.kicad_pcb')
    js = os.path.join(d, 'out.summary.json')
    lsum = os.path.join(d, 'live.summary.json')
    json.dump({'routed': LIVE_NETS, 'refused': {}, 'exit': 0}, open(lsum, 'w'))
    said = []
    saved = {k: getattr(nb, k) for k in ('standing_order', '_bus_job', '_run_all', '_bus_out', 'merge', 'conflicts',
                                         'protect_laid', '_grade_line')}
    real = rb.board_grade
    nb.standing_order = lambda field_, dests, src: list(dests)
    nb._bus_job = lambda work_, phase, b, *a, **k: b
    nb._run_all = lambda jobs, log, ended=None, src=None: {LIVE: 0, DEAD: -6}
    nb._bus_out = lambda work_, phase, b: (LIVE_BOARD, lsum) if b[1] == LIVE else None
    nb.merge = lambda out_, have, log=print, field=None: (shutil.copyfile(have[0][0], out_), {})[1]
    nb.conflicts = lambda *a, **k: 0
    nb.protect_laid = lambda *a, **k: None
    nb._grade_line = lambda p: None
    rb.board_grade = grade_
    try:
        code, _g = nb.route_on_field(BOARD, field, out, [(SRC, LIVE), (SRC, DEAD)], None, 1, True,
                                     lambda *a, **k: said.append(' '.join(map(str, a))), js, 0,
                                     settings={'GROUP_ENDS': group} if settings else None)
    finally:
        for k, v in saved.items():
            setattr(nb, k, v)
        rb.board_grade = real
    return code, json.load(open(js)), said


# 3. one bus dead on the field
code, sj, said = on_field('f3', {LIVE: LIVE_NETS, DEAD: DEAD_NETS})
g = sj['grade']
full_dead = sorted(n.name for n, _p in DEAD_SH)
check('3. the dead bus\'s nets graded, on its own parts', any((SRC, [DEAD], DEAD_NETS) == (s, ds, [KEYS.get(n, n) for n in ns])
                                                          for s, ds, ns in GRADED[-1]), GRADED[-1])
check('3. ...every one open on the board handed on', set(full_dead) <= set(g['open']),
      sorted(set(full_dead) - set(g['open']))[:5])
live_open = sorted({n.name for n, _p in LIVE_SH} & set(g['open']))
check('3. ...the live bus\'s nets not', not live_open, live_open)
check('3. the grade names the dead bus, not clean', g.get('dead') == [DEAD] and g.get('ok') is False,
      (g.get('dead'), g.get('ok')))
check('3. the group\'s status 1, its summary\'s exit 1 (a signal\'s -6 the least of the exits)',
      code == 1 and sj['exit'] == 1, (code, sj['exit']))
check('3. ...the dead bus\'s own run as it ended', [r['exit'] for r in sj['buses'] if r['dest'] == DEAD] == [-6])
check('3. the log says so', any('wrote no board' in s and f'{len(g["open"])} open' in s for s in said), said)

# 4. the model where the field lies
code, sj, said = on_field('f4', {LIVE: LIVE_NETS, DEAD: DEAD_NETS}, settings=False)
check('4. no GROUP_ENDS in the settings: the model beside the field, the same grade',
      set(full_dead) <= set(sj['grade']['open']) and code == 1)

# 5. no plan for the dead bus
code, sj, said = on_field('f5', {LIVE: LIVE_NETS})
check('5. a dead bus the model holds no plan for: not clean, status 1, its nets said unnamed',
      sj['grade'].get('dead') == [DEAD] and sj['grade'].get('ok') is False and code == 1
      and any('unnamed' in s for s in said), (sj['grade'].get('dead'), code, said))


# 6. a rung's failed bus that wrote no board
class Rung:
    """route_grouped for the failed bus alone: its board as it came, its summary the dead bus's (exit -6, none),
    the group's status as it read before (0)"""

    def __init__(self, group):
        self.group = group

    def route_grouped(self, board, out, buses, k=None, rounds=4, inproc=False, log=print, json_out=None,
                      feedback_rounds=0, t0=None, start=None, rungs_below=None, capture_board=None, **sizes):
        shutil.copyfile(board, out)
        json.dump({'out': out, 'field': os.path.join(self.group, 'shared_field.kicad_pcb'),
                   'buses': [{'src': s, 'dest': d, 'exit': -6, 'routed': 0, 'grade': None, 'summary': None}
                             for s, d in buses],
                   'grade': {'open': [], 'drc': {'n': 0}, 'walled': {'walled': []}, 'dead': [d for _s, d in buses],
                             'ok': False}, 'exit': 0}, open(json_out, 'w'))
        return 0, []


def rung(tag, plans):
    d = os.path.join(work, tag)
    os.makedirs(d, exist_ok=True)
    group = group_dir(os.path.join(d, 'group'), plans)
    lsum = os.path.join(d, 'live.summary.json')
    json.dump({'routed': LIVE_NETS, 'refused': {}}, open(lsum, 'w'))
    dsum = os.path.join(d, 'dead0.summary.json')
    json.dump({'routed': DEAD_NETS[:3], 'refused': {}}, open(dsum, 'w'))
    prev_sj = {'buses': [{'src': SRC, 'dest': LIVE, 'exit': 0, 'summary': lsum},
                         {'src': SRC, 'dest': DEAD, 'exit': 0, 'summary': dsum}]}
    saved = rb._kept, rb._bare_arrays, rb.board_grade
    rb._kept = lambda board, out, sj_, failed, path: shutil.copyfile(out, path)
    rb._bare_arrays = lambda board, kept, failed, bare: shutil.copyfile(kept, bare)
    rb.board_grade = grade_
    try:
        return rb._bus_rung(BOARD, (LIVE_BOARD, prev_sj), [(SRC, DEAD)], [(SRC, LIVE), (SRC, DEAD)],
                            os.path.join(d, 'g.rung1.kicad_pcb'), os.path.join(d, 'g.rung1.summary.json'), None, 1,
                            True, quiet, 0, Rung(group), None, [], {})
    finally:
        rb._kept, rb._bare_arrays, rb.board_grade = saved


code, sj = rung('r6', {LIVE: LIVE_NETS, DEAD: DEAD_NETS})
graded = {ds[0]: [KEYS.get(n, n) for n in ns] for _s, ds, ns in GRADED[-1]}
check('6. a rung\'s failed bus with no board: graded with its nets as the rung\'s model gave them',
      graded.get(DEAD) == sorted(DEAD_NETS) and set(full_dead) <= set(sj['grade']['open']),
      (len(graded.get(DEAD) or ()), len(sj['grade']['open'])))
check('6. ...not clean, and the rung\'s status 1', sj['grade'].get('dead') == [DEAD] and code == 1 and sj['exit'] == 1,
      (sj['grade'].get('dead'), code, sj['exit']))
code, sj = rung('r6b', {LIVE: LIVE_NETS})
graded = {ds[0]: [KEYS.get(n, n) for n in ns] for _s, ds, ns in GRADED[-1]}
check('6. ...no plan in the rung\'s model: its nets as the run before it had them',
      graded.get(DEAD) == sorted(DEAD_NETS[:3]) and code == 1, graded.get(DEAD))

shutil.rmtree(work, ignore_errors=True)
print(f'\n{N[0] - len(BAD)} of {N[0]} checks passed')
if BAD:
    print('FAILED: ' + str(len(BAD)))
    sys.exit(1)
