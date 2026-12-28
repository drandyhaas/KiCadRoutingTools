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
C. a chain of F.Cu-only laps on a board of three rooms, whose two walls have
   one gap each and a gap room for one track: the second step connects a net
   through each gap, the third one net that has to pass both.
"""
import json
import os
import re
import shutil
import sys
import tempfile
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, HERE)

from improvement_gate import (rip_cycle, lap_entry, lap_history,  # noqa: E402
                              format_rip_cycle, LAP_KEY, LAP_HISTORY,
                              trim_lap_history)
from run_utils import check as run_check  # noqa: E402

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
PY = [sys.executable, '-X', 'utf8']


def gate(out):
    m = re.findall(r'JSON_IMPROVEMENT_GATE: (\{.*\})', out)
    return json.loads(m[-1]) if m else None


def open_nets(board):
    """The nets check_connected reports unrouted or broken (it exits 1 when
    there are any, so the reason is asserted, not the code)."""
    r = run_check(PY + [os.path.join(ROOT, 'py_router', 'check_connected.py'),
                        board], refuse='Unrouted nets', code=1)
    names = []
    for ln in r.stdout.splitlines():
        m = (re.match(r'^  ([^ ].*) \(net \d+\):', ln)
             or re.match(r'^    ([^ ].*) \(\d+ pads\)$', ln))
        if m:
            names.append(m.group(1))
    return names


def three_rooms(path):
    """18 x 12 mm, a locked wall at x = 6 and 12 with a gap of 0.7 mm in its middle (a 0.2 mm track at 0.2 mm clearance needs
    0.6, two need 1.0). B1 goes through the first gap, B2 through the second, C through both; A stays in its room."""
    pad = lambda ref, x, y, net: (                                                                      # noqa: E731
        f'\t(footprint "t:P" (layer "F.Cu") (uuid "{uuid.uuid4()}") (at {x} {y})\n'
        f'\t\t(property "Reference" "{ref}" (at 0 -1 0) (layer "F.SilkS") (uuid "{uuid.uuid4()}") (effects (font (size 1 1) (thickness 0.15))))\n'
        f'\t\t(pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu") (net "{net}") (uuid "{uuid.uuid4()}")))\n')
    s = pad('A1', 1, 1, 'A') + pad('A2', 4, 1, 'A') + pad('C1', 1, 2, 'C') + pad('C2', 17, 10, 'C')
    for k in (1, 2):
        s += pad(f'L{k}', 6 * k - 1.6, 6, f'B{k}') + pad(f'R{k}', 6 * k + 1.6, 6, f'B{k}')
        for y0, y1 in ((0.6, 5.55), (6.45, 11.4)):
            s += (f'\t(segment (start {6 * k} {y0}) (end {6 * k} {y1}) (width 0.2) (locked yes) (layer "F.Cu") (net "WALL") '
                  f'(uuid "{uuid.uuid4()}"))\n')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('(kicad_pcb (version 20260206) (generator "pcbnew") (generator_version "10.0")\n\t(general (thickness 1.6))\n\t(paper "A4")\n'
                '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (5 "F.SilkS" user) (7 "B.SilkS" user) (1 "F.Mask" user) (3 "B.Mask" user) '
                '(25 "Edge.Cuts" user))\n\t(setup (pad_to_mask_clearance 0))\n'
                f'\t(gr_rect (start 0 0) (end 18 12) (stroke (width 0.1) (type default)) (fill no) (layer "Edge.Cuts") (uuid "{uuid.uuid4()}"))\n'
                + s + ')\n')
    with open(path[:-3] + 'pro', 'w', encoding='utf-8') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.1, 'min_track_width': 0.1, 'min_copper_edge_clearance': 0.2}}},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.2, 'via_diameter': 0.6,
                                                 'via_drill': 0.3, 'priority': 2147483647}]}}, f)


tmp = tempfile.mkdtemp(prefix='lap1807_')
try:
    b = [os.path.join(tmp, f'lap{i}.kicad_pcb') for i in range(4)]
    three_rooms(b[0])
    route = PY + [os.path.join(ROOT, 'py_router', 'route.py')]
    # (no narrower track: at the floor's sizes two pass a gap)
    rules = ['--layers', 'F.Cu', '--track-width', '0.2', '--clearance', '0.2', '--escalation', 'off']
    run_check(route + [b[0], b[1], '--nets', 'A'] + rules,
              accept=True, timeout=1200)
    logs, gates = {}, {}
    for i, nets in ((2, ['B1', 'B2']), (3, ['C'])):
        check(f"lap {i} has open nets to retry", set(nets) <= set(open_nets(b[i - 1])))
        r = run_check(route + [b[i - 1], b[i], '--nets'] + nets
                      + rules, accept=True, timeout=1200)
        logs[i], gates[i] = r.stdout, gate(r.stdout)
        check(f"lap {i} printed its gate", gates[i] is not None)
    rec2 = lap_history(tool_records.effective_namespace(b[2]))
    check("after lap 2 the board records its trade",
          bool(rec2) and rec2[-1]['gained'] == gates[2]['gained']
          and rec2[-1]['lost'] == gates[2]['lost'], str(rec2[-1:]))
    undone = sorted(set(gates[3]['lost']) & set(gates[2]['gained']))
    check("the fixture still reproduces: lap 3 breaks nets lap 2 connected",
          bool(undone), f"lap 2 gained {gates[2]['gained']}, lap 3 lost "
          f"{gates[3]['lost']}")
    cyc = gates[3].get('rip_cycle') or {}
    check("lap 3's gate JSON carries the cycle, naming exactly those nets",
          cyc.get('undone') == undone, str(cyc))
    check("...and the console says RIP CYCLE", 'RIP CYCLE: ' in logs[3])
    check("control: lap 2's gate names no cycle (it broke nothing lap 1 "
          "connected)", not set(gates[2]['lost'])
          and 'rip_cycle' not in gates[2] and 'RIP CYCLE' not in logs[2])
    check("control: the verdicts are the gate's own (lap 2 accept, lap 3 "
          "reject)", (gates[2]['verdict'], gates[3]['verdict'])
          == ('accept', 'reject'), f"{gates[2]['verdict']}, {gates[3]['verdict']}")
    rec3 = lap_history(tool_records.effective_namespace(b[3]))
    check("the rejected lap 3 records its trade beside the reverted board",
          bool(rec3) and rec3[-1]['verdict'] == 'reject'
          and rec3[-1]['lost'] == gates[3]['lost'], str(rec3[-1:]))
    # Lap 4 retries the reverted board with three more rejected trades on
    # record: the step it leaves must still hold lap 2, which made the board.
    others = [lap_entry(cmp(gates[3]['lost'], [f'/other{k}']), 'reject')
              for k in range(3)]
    persist_lap_history(os.path.splitext(b[3])[0] + '.kicad_pro',
                        [rec2[-1]] + others, verbose=False)
    b4 = os.path.join(tmp, 'lap4.kicad_pcb')
    r = run_check(route + [b[3], b4, '--nets', 'C']
                  + rules, accept=True, timeout=1200)
    g4 = gate(r.stdout) or {}
    check("lap 4, the fourth rejected step on record, is rejected and named a "
          "cycle", g4.get('verdict') == 'reject'
          and (g4.get('rip_cycle') or {}).get('undone') == undone, str(g4))
    rec4 = lap_history(tool_records.effective_namespace(b4))
    check("after it the record still holds lap 2, the step that made the board",
          len(rec4) == LAP_HISTORY and rec4[0] == rec2[-1]
          and [e['verdict'] for e in rec4[1:]] == ['reject'] * 3,
          str([(e['verdict'], e['gained']) for e in rec4]))
    nxt = rip_cycle(rec4, cmp(gates[3]['lost'], ['/another']))
    check("...so a fifth, different, trade that breaks the same nets is still "
          "a cycle", (nxt or {}).get('undone') == undone, str(nxt))
    # rip_attackers agrees with the text of preexisting_rips, which names the
    # last net the victim was ripped for (the list names each net once, so it
    # does not end with one that ripped the victim before another did)
    ok, seen = True, 0
    for out in logs.values():
        for s in re.findall(r'JSON_SUMMARY: (\{.*\})', out):
            d = json.loads(s)
            for victim, text in (d.get('preexisting_rips') or {}).items():
                m = re.search(r"\[was blocking '(.*)'\]$", text)
                if m:
                    seen += 1
                    ok &= m.group(1) in (d.get('rip_attackers')
                                         or {}).get(victim, [])
    check("rip_attackers holds the net preexisting_rips names", ok and seen > 0,
          f"{seen} victim(s) seen")
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print()
if failures:
    print(f"{len(failures)} FAILURE(S): " + "; ".join(failures))
    sys.exit(1)
print("All #1807 rip-cycle record checks passed")
