#!/usr/bin/env python3
"""#1807: a route step records the nets it lost and gained, and the next
step's gate recognises a RIP CYCLE.

Each route.py step is its own process. A retry that broke what the step
before it connected could not tell: the gate's lists were printed and
forgotten, so a rejected trade was run again step after step with the same
report. The gate now appends each step's trade to the board's records
(`kicad_routing_tools.route_laps`, a rejected step's too), compares the next
step's trade with the newest ACCEPTED one (and with any identical trade
rejected since), prints `RIP CYCLE:` naming the contested set, and adds
`rip_cycle` to `JSON_IMPROVEMENT_GATE`. The summary's `rip_attackers` is the
structured twin of `preexisting_rips`' "[was blocking ...]" text.

A. the comparison on hand-built records, and which records a step keeps:
   the newest accepted one always, however many rejected retries follow it.
B. the record's file round trip (replaced, not merged).
C. a chain of F.Cu-only laps on an in-repo board, each retry naming the nets
   still open, where the third step -- given --rip-existing-nets '*' by the
   operator -- breaks a connected net, graded against a record that says the
   step before it connected that net.
"""
import json
import os
import re
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, HERE)

from improvement_gate import (rip_cycle, lap_entry, lap_history,  # noqa: E402
                              format_rip_cycle, LAP_KEY, LAP_HISTORY,
                              trim_lap_history)
from run_utils import check as run_check, evidence  # noqa: E402

failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


def cmp(lost, gained):
    return {'lost': sorted(lost), 'gained': sorted(gained)}


print("A. the comparison")
lap2 = lap_entry(cmp([], ['/DTR', '/EN', 'C4']), 'accept')
lap3 = cmp(['/DCOM', '/DTR', '/EN'], ['C1'])
cyc = rip_cycle([lap2], lap3, {'/DTR': ['/+3.3V']})
check("a step that breaks nets the step before it connected is a cycle",
      cyc is not None and cyc['undone'] == ['/DTR', '/EN'], str(cyc))
check("...its contested set is this step's whole trade",
      cyc and cyc['contested'] == ['/DCOM', '/DTR', '/EN', 'C1'], str(cyc))
check("...with who ripped whom", cyc and cyc['attackers'] == {'/DTR': ['/+3.3V']})
line = format_rip_cycle(cyc) if cyc else ''
check("...on one RIP CYCLE line naming them",
      line.startswith('RIP CYCLE: ') and 'C1' in line and '/DTR' in line, line)
rej3 = lap_entry(lap3, 'reject')
cyc = rip_cycle([lap2, rej3], lap3)
check("the same trade after its rejection: still against the ACCEPTED step, "
      "and named a repeat", cyc and cyc['undone'] == ['/DTR', '/EN']
      and cyc['repeats_rejected'], str(cyc))
check("control: no record, no cycle", rip_cycle([], lap3) is None)
check("control: a trade that meets nothing the last step did is no cycle",
      rip_cycle([lap2], cmp(['/X'], ['/Y'])) is None)
check("control: re-connecting what the last step broke, breaking nothing, "
      "is a repair", rip_cycle([lap_entry(cmp(['/A'], ['/B']), 'accept')],
                               cmp([], ['/A'])) is None)
check("...but doing it by breaking another is a cycle",
      (rip_cycle([lap_entry(cmp(['/A'], ['/B']), 'accept')],
                 cmp(['/C'], ['/A'])) or {}).get('redone') == ['/A'])
check("a step that traded nothing records nothing",
      lap_entry(cmp([], []), 'accept') is None)
check("malformed records are ignored",
      lap_history({LAP_KEY: [{'lost': 'x'}, 3, lap2]}) == [lap2])
# rejected retries never push the step that made the board out of the record
made = lap_entry(cmp([], ['A', 'B']), 'accept')
hist, named = [made], []
for k in range(1, 8):
    trade = cmp(['A'], [f'X{k}'])            # each retry a different trade
    named.append((rip_cycle(hist, trade) or {}).get('undone'))
    hist = trim_lap_history(hist + [lap_entry(trade, 'reject')])
check("seven rejected retries, each a different trade breaking the same net: "
      "every one is named a cycle", named == [['A']] * 7, str(named))
check("...and the record is the accepted step and the last three rejected ones",
      len(hist) == LAP_HISTORY and hist[0] == made
      and [e['gained'] for e in hist[1:]] == [['X5'], ['X6'], ['X7']], str(hist))
five = [lap_entry(cmp([f'L{k}'], [f'G{k}']), v)
        for k, v in enumerate(['accept', 'reject', 'accept', 'reject', 'reject'])]
check("control: an accepted step among the last four, the last four are kept",
      trim_lap_history(five) == five[-LAP_HISTORY:])
rejs = [lap_entry(cmp([f'L{k}'], [f'G{k}']), 'reject') for k in range(6)]
check("control: no accepted step at all, the last four are kept",
      trim_lap_history(rejs) == rejs[-LAP_HISTORY:])

print("B. the record's file round trip")
from protected_nets import persist_lap_history  # noqa: E402
import tool_records  # noqa: E402
tmp = tempfile.mkdtemp(prefix='lap1807_')
try:
    pro = os.path.join(tmp, 'b.kicad_pro')
    with open(pro, 'w', encoding='utf-8') as f:
        json.dump({'meta': {'version': 1}}, f)
    persist_lap_history(pro, [lap2], verbose=False)
    persist_lap_history(pro, [lap2, rej3], verbose=False)
    got = lap_history(tool_records.effective_namespace(pro))
    check("the second write replaces the list (no merge)", got == [lap2, rej3],
          str(got))
    check("no project, no record (and no error)",
          persist_lap_history(os.path.join(tmp, 'none.kicad_pro'), [lap2],
                              verbose=False) is False)
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print("C. a chain of F.Cu-only retry laps")
SRC = os.path.join(ROOT, 'kicad_files', 'esp_prog.kicad_pcb')
evidence(SRC, 'the in-repo board the chain routes')
PY = [sys.executable, '-X', 'utf8']


def gate(out):
    m = re.findall(r'JSON_IMPROVEMENT_GATE: (\{.*\})', out)
    return json.loads(m[-1]) if m else None


def open_nets(board):
    """The nets check_connected reports unrouted or broken (it exits 1 when
    there are any, so the reason is asserted, not the code)."""
    r = run_check(PY + [os.path.join(ROOT, 'py_router', 'check_connected.py'),
                        board], refuse='Disconnected components', code=1)
    names = []
    for ln in r.stdout.splitlines():
        m = (re.match(r'^  ([^ ].*) \(net \d+\):', ln)
             or re.match(r'^    ([^ ].*) \(\d+ pads\)$', ln))
        if m:
            names.append(m.group(1))
    return names


tmp = tempfile.mkdtemp(prefix='lap1807_')
try:
    b = [os.path.join(tmp, f'lap{i}.kicad_pcb') for i in range(4)]
    run_check(PY + [os.path.join(ROOT, 'py_router', 'copy_board.py'), SRC, b[0]],
              accept=True)
    route = PY + [os.path.join(ROOT, 'py_router', 'route.py')]
    run_check(route + [b[0], b[1], '--nets', '*', '--layers', 'F.Cu'],
              accept=True, timeout=1200)
    logs, gates = {}, {}
    nets2 = open_nets(b[1])
    check("lap 2 has open nets to retry", bool(nets2))
    r = run_check(route + [b[1], b[2], '--nets'] + nets2 + ['--layers', 'F.Cu'],
                  accept=True, timeout=1200)
    logs[2], gates[2] = r.stdout, gate(r.stdout)
    check("lap 2 printed its gate", gates[2] is not None)
    rec2 = lap_history(tool_records.effective_namespace(b[2]))
    check("after lap 2 the board records its trade",
          bool(rec2) and rec2[-1]['gained'] == gates[2]['gained']
          and rec2[-1]['lost'] == gates[2]['lost'], str(rec2[-1:]))
    check("control: lap 2's gate names no cycle (it broke nothing lap 1 "
          "connected)", not set(gates[2]['lost'])
          and 'rip_cycle' not in gates[2] and 'RIP CYCLE' not in logs[2])
    # A retry on the run's own rip authority no longer breaks a net an
    # earlier step connected (earlier_nets), so the lap that breaks one is
    # the lap the OPERATOR gave that authority: --rip-existing-nets '*'.
    # Run once to learn what it breaks, then again from the same board with
    # a record saying the step that made the board connected those nets.
    nets3 = open_nets(b[2])
    check("lap 3 has open nets to retry", bool(nets3))
    lap3 = route + [b[2], None, '--nets'] + nets3 + [
        '--layers', 'F.Cu', '--rip-existing-nets', '*']

    def run_lap3(tag, history):
        src = os.path.join(tmp, f'in{tag}.kicad_pcb')
        run_check(PY + [os.path.join(ROOT, 'py_router', 'copy_board.py'),
                        b[2], src], accept=True)
        if history is not None:
            persist_lap_history(os.path.splitext(src)[0] + '.kicad_pro',
                                history, verbose=False)
        out = os.path.join(tmp, f'out{tag}.kicad_pcb')
        cmd = list(lap3)
        cmd[cmd.index(b[2])] = src
        cmd[cmd.index(None)] = out
        r = run_check(cmd, accept=True, timeout=1200)
        return out, r.stdout, gate(r.stdout) or {}

    _o, _l, probe = run_lap3('p', None)
    undone = sorted(probe.get('lost') or [])
    check("the fixture still reproduces: the operator-authorised lap breaks "
          "a connected net", bool(undone), str(probe))
    made = lap_entry(cmp([], undone), 'accept')
    b[3], logs[3], gates[3] = run_lap3('3', [made])
    check("the same lap from the same board makes the same trade",
          sorted(gates[3].get('lost') or []) == undone, str(gates[3]))
    cyc = gates[3].get('rip_cycle') or {}
    check("lap 3's gate JSON carries the cycle, naming exactly those nets",
          cyc.get('undone') == undone, str(cyc))
    check("...and the console says RIP CYCLE", 'RIP CYCLE: ' in logs[3])
    rec3 = lap_history(tool_records.effective_namespace(b[3]))
    check("lap 3 records its trade and verdict beside the board it leaves",
          bool(rec3) and rec3[-1]['verdict'] == gates[3]['verdict']
          and rec3[-1]['lost'] == gates[3]['lost'], str(rec3[-1:]))
    # The same lap with three more rejected trades on record: the record it
    # reads must still hold the accepted step, which made the board.
    others = [lap_entry(cmp(undone, [f'/other{k}']), 'reject')
              for k in range(3)]
    b4, _l4, g4 = run_lap3('4', [made] + others)
    check("lap 4, with three rejected steps on record after the accepted "
          "one, is named a cycle against it",
          (g4.get('rip_cycle') or {}).get('undone') == undone, str(g4))
    rec4 = lap_history(tool_records.effective_namespace(b4))
    check("after it the record is full and ends with lap 4's own trade",
          len(rec4) == LAP_HISTORY and rec4[-1]['lost'] == g4.get('lost'),
          str([(e['verdict'], e['gained']) for e in rec4]))
    # rip_attackers agrees with the text of preexisting_rips (its last entry)
    ok, seen = True, 0
    for out in logs.values():
        for s in re.findall(r'JSON_SUMMARY: (\{.*\})', out):
            d = json.loads(s)
            for victim, text in (d.get('preexisting_rips') or {}).items():
                m = re.search(r"\[was blocking '(.*)'\]$", text)
                if m:
                    seen += 1
                    ok &= (d.get('rip_attackers') or {}).get(victim, [None])[-1] \
                        == m.group(1)
    check("rip_attackers ends with the net preexisting_rips names", ok and seen > 0,
          f"{seen} victim(s) seen")
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print()
if failures:
    print(f"{len(failures)} FAILURE(S): " + "; ".join(failures))
    sys.exit(1)
print("All #1807 rip-cycle record checks passed")
