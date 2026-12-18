"""The bus step and a board's rules that space two KINDS of nets apart (awx/pair_rules.py).

A rules file may keep one net class's tracks a larger distance off the other classes' tracks, and lift that again for
tracks the board puts in a named KiCad group. The step lays its copper at one clearance; it now reads, by py_router's
own resolver:
  1. the PAIR TABLE (pair_rules.table): the clearance between two kinds of nets' tracks and vias, None where no pair
     is asked more than the step's clearance -- so a board whose rules bind no pair differently runs as before,
     its rules setting the same string (rules.as_setting);
  2. the group's one clearance from ONE kind's pairs (route_bus.region_sizes): a rule that asks two kinds apart is the
     table's, carried to every stage (rules.Rules.pairs, pair_rules.pair_view), and not the whole group's clearance;
  3. the ESCAPE GROUP (pair_rules.escape_plan): the group a rule names whose membership lifts a clearance and raises
     none, the name read off the rules file, each ball array's escape box -- its balls' box grown by a pitch and by
     the run two neighbouring lanes need to step apart to the lifted clearance;
  4. the stamp (pair_rules.stamp_text): every track of an array's net in its escape box a member of that group (a
     track with one end inside split at the box's edge), in the file's own dialect, one block, idempotent, an item
     already in another group left there;
  5. where the lanes hold a pair: outside the fields' boxes (pair_rules.field_boxes: the escape boxes where a group
     lifts the rule, else each array's lattice), the table read by a lane's net name or its last path part;
  6. a row part's ends (lattice_group.kinds_priced): a clash the pair's extra alone makes is priced on the end that
     causes it -- the ordinary lane's run yields to its other way, the other kind's ends keep theirs;
  7. the strip lines (fanout_from_plan.row_pair_lines): a lane passing the other row's stubs of another kind gets lines
     placed from the rule values -- off the stub ends by a track, the pair's clearance and the chooser's hair, each
     next a track, the run's clearance and the hair on, none past its own row's edge less a clearance and half a
     track -- and none without a table, or where no pin of the other row asks more.
Synthetic boards and parts only.

    python3 tests/test_622_bus_pair_clearance.py
"""
import json
import os
import shutil
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'awx'))
sys.path.insert(0, os.path.join(REPO, 'py_router'))

RUN_ALL_TIMEOUT = 300
failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


ISOLATE = ("(rule \"apart\" (constraint clearance (min 0.6mm)) (condition \"A.Type == 'Track' && "
           "B.Type == 'Track' && A.hasNetclass('fast') && !B.hasNetclass('fast')\"))")
LIFT = ("(rule \"lift\" (constraint clearance (min 0.127mm)) (condition \"(A.Type == 'Track' && "
        "A.memberOfGroup('{g}')) || (B.Type == 'Track' && B.memberOfGroup('{g}'))\"))")
UID = lambda i: '%08x-0000-4000-8000-%012x' % (i, i)  # noqa: E731


def board(path, *, dru=None, segments=(), groups=(), old=False):
    """a 6 x 6 ball array (0.8 mm pitch, at 10..14 mm) whose balls are on fast nets F1..F18 and slow nets S1..S18, its
    project two classes, `segments` (x0, y0, x1, y1, net) on F.Cu"""
    nets = [f'F{i}' for i in range(1, 19)] + [f'S{i}' for i in range(1, 19)]
    q = (lambda u: u) if old else (lambda u: f'"{u}"')
    tag = 'tstamp' if old else 'uuid'
    pads = ''
    for k in range(36):
        i, j = divmod(k, 6)
        pads += (f'\n    (pad "{chr(65 + i)}{j + 1}" smd circle (at {i * 0.8} {j * 0.8}) (size 0.4 0.4) '
                 f'(layers "F.Cu" "F.Mask") (net {k + 1} "{nets[k]}") ({tag} {q(UID(500 + k))}))')
    segs = ''.join(f'\n  (segment (start {a} {b}) (end {c} {d}) (width 0.127) (layer "F.Cu") (net {n}) '
                   f'({tag} {q(UID(i + 1))}))' for i, (a, b, c, d, n) in enumerate(segments))
    grp = ''.join(f'\n  (group "{nm}" ({"id" if old else "uuid"} {q(own)}) (members {" ".join(q(m) for m in mem)}))'
                  for nm, own, mem in groups)
    head = '(version 20221018) (generator "pcbnew")' if old else \
        '(version 20240108) (generator "pcbnew") (generator_version "8.0")'
    netl = ''.join(f' (net {k + 1} "{n}")' for k, n in enumerate(nets))
    open(path, 'w').write(f'''(kicad_pcb {head}
  (general (thickness 1.6))
  (paper "A4")
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 ""){netl}
  (gr_rect (start 0 0) (end 30 30) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") ({tag} {q(UID(900))}))
  (footprint "test:BGA36" (layer "F.Cu") ({tag} {q(UID(800))}) (at 10 10)
    (property "Reference" "U1" (at 0 0) (layer "F.SilkS") ({tag} {q(UID(801))})){pads}
  ){segs}{grp}
)
''')
    base = os.path.splitext(path)[0]
    cls = lambda n: {"name": n, "clearance": 0.1, "track_width": 0.127, "via_diameter": 0.45,  # noqa: E731
                     "via_drill": 0.2, "priority": 2147483647 if n == 'Default' else 0}
    json.dump({"board": {"design_settings": {"rules": {"min_clearance": 0.0}}},
               "net_settings": {"classes": [cls('Default'), cls('fast')], "meta": {"version": 4},
                                "netclass_patterns": [{"netclass": "fast", "pattern": "F*"}]},
               "meta": {"filename": os.path.basename(base) + '.kicad_pro', "version": 3}},
              open(base + '.kicad_pro', 'w'))
    if dru is not None:
        open(base + '.kicad_dru', 'w').write('(version 1)\n' + dru + '\n')
    return path


def parse(p):
    import route_bus as rb
    return rb.parse_kicad_pcb_quiet(p)


def table_and_sizes(td):
    print('1-2. the pair table, and the group\'s one clearance from one kind\'s pairs')
    import pair_rules as pr
    import route_bus as rb
    import rules
    p = board(os.path.join(td, 'two.kicad_pcb'), dru=ISOLATE)
    pcb = parse(p)
    t = pr.table(p, pcb, 0.127)
    check('two kinds, fast against slow tracks at the rule, every other pair at the step\'s clearance',
          t is not None and t.between('F1', 'S1') == 0.6 and t.between('F1', 'F2') == 0.127
          and t.between('S1', 'S2') == 0.127 and t.between('F1', 'S1', 'track', 'via') == 0.127,
          f'{t and t.to_json()}')
    check('no rules file: no table', pr.table(board(os.path.join(td, 'none.kicad_pcb')), pcb, 0.127) is None)
    p2 = board(os.path.join(td, 'flat.kicad_pcb'), dru="(rule \"all\" (constraint clearance (min 0.15mm)))")
    check('a rule asking every pair alike: no table', pr.table(p2, parse(p2), 0.15) is None)
    sizes = dict(clearance=0.127, track_width=0.127, fanout_track_width=0.127, via_size=0.45, via_drill=0.2)
    out = rb.region_sizes(p, pcb, ['U1'], sizes, log=lambda *a: None)
    reg = out.get(rb.REGION) or {}
    check('region_sizes: the group\'s clearance not raised to the two kinds\' rule, the table carried',
          out.get('clearance', 0.127) == 0.127 and bool(reg.get('pairs'))
          and all('ball field' in x['why'] for x in reg.get('not_obeyed') or () if x['rule'] == 'apart'), f'{out}')
    held = rb.held_rules(rb.resolve_rules(p, log=lambda *a: None, **rb.step_sizes(out)), out)
    import pair_rules as pr_
    pv = pr_.pair_view(held)
    check('the run\'s rules carry it to every stage (pair_rules.pair_view)',
          pv is not None and pv.delta('F1', 'S1') == 0.6 - 0.127 and pv.delta('F1', 'F2') == 0.0)
    d = rules.Rules()
    check('no table: the rules setting is the string it was', 'pairs=' not in rules.as_setting(d))
    os.environ[rules.SETTING] = rules.as_setting(held)
    try:
        check('the table read back from the setting', rules.supplied().pairs == held.pairs)
    finally:
        del os.environ[rules.SETTING]
    note = pr.field_unheld(p, pcb, ['U1'], t, held)
    check('no group lifts it: the rule named for the ball field, where two balls\' escapes cannot hold it',
          [x['rule'] for x in note] == ['apart'], f'{note}')


def escape(td):
    print('3-4. the escape group: its plan, and the stamp')
    import pair_rules as pr
    p = board(os.path.join(td, 'esc.kicad_pcb'), dru=ISOLATE + '\n' + LIFT.format(g='ESCAPES'),
              segments=[(10.0, 10.0, 10.0, 10.8, 1),       # inside, a fast net's
                        (10.4, 10.4, 6.0, 10.4, 19),       # one end inside, a slow net's: split
                        (2.0, 2.0, 3.0, 2.0, 2),           # outside
                        (10.8, 10.8, 11.6, 10.8, 3)],      # inside, but in another group
              groups=[('OTHER', UID(700), [UID(4)])])
    pcb = parse(p)
    plan = pr.escape_plan(p, pcb, base=0.127)
    check('the group read off the rules file, tracks lifted, 0.6 to 0.127',
          plan is not None and plan.group == 'ESCAPES' and plan.types == ('track',)
          and (plan.lifted, plan.to) == (0.6, 0.127), f'{plan and vars(plan)}')
    box = plan.arrays[0][1] if plan and plan.arrays else None
    check('the array\'s escape box: its balls\' box grown by a pitch and the step-apart run (0.473)',
          box is not None and abs(box[0] - (10 - 0.8 - 0.473)) < 1e-6 and abs(box[2] - (14 + 0.8 + 0.473)) < 1e-6,
          f'{box}')
    text = open(p).read()
    new, c = pr.stamp_text(text, pcb, plan)
    check('members: the inside track and the split one\'s inner piece; one left in its own group',
          (c['tracks'], c['split'], c['in_other_group']) == (2, 1, 1), f'{c}')
    check('one block of the group, the file\'s own dialect, every member listed',
          new.count('(group "ESCAPES"') == 1 and f'"{UID(1)}"' in new.split('(group "ESCAPES"')[1]
          and f'"{UID(2)}"' in new.split('(group "ESCAPES"')[1])
    again, c2 = pr.stamp_text(new, parse_text(td, new), plan)
    check('a stamp of a stamped board is the same board', again == new and c2['tracks'] == 2, f'{c2}')
    old = board(os.path.join(td, 'old.kicad_pcb'), dru=ISOLATE + '\n' + LIFT.format(g='ESCAPES'),
                segments=[(10.0, 10.0, 10.0, 10.8, 1)], old=True)
    new_o, _c = pr.stamp_text(open(old).read(), parse(old), pr.escape_plan(old, parse(old), base=0.127))
    check('KiCad 6/7 dialect: (id ..) and bare members', f'(id {pr._group_uuid("ESCAPES")})' in new_o
          and UID(1) in new_o.split('(group "ESCAPES"')[1] and f'"{UID(1)}"' not in new_o.split('(group "ESCAPES"')[1])
    w = board(os.path.join(td, 'wild.kicad_pcb'), dru=ISOLATE + '\n' + LIFT.format(g='ESC*'))
    pw = pr.escape_plan(w, parse(w), base=0.127)
    check('a pattern in the rule is not a name the step writes: named, nothing stamped',
          pw is not None and pw.group is None and any('pattern' in s_ for s_ in pw.skipped), f'{pw and pw.skipped}')
    check('no group named: no plan', pr.escape_plan(board(os.path.join(td, 'ng.kicad_pcb'), dru=ISOLATE),
                                                    pcb, base=0.127) is None)


def parse_text(td, text):
    p = os.path.join(td, 'again.kicad_pcb')
    open(p, 'w').write(text)
    for e in ('.kicad_pro', '.kicad_dru'):
        shutil.copy(os.path.join(td, 'esc' + e), os.path.join(td, 'again' + e))
    return parse(p)


def lanes_hold(td):
    print('5. where the lanes hold a pair: outside the fields\' boxes')
    import pair_rules as pr
    import rules
    import dataclasses
    p = board(os.path.join(td, 'box.kicad_pcb'), dru=ISOLATE + '\n' + LIFT.format(g='ESCAPES'))
    pcb = parse(p)
    prev = rules.active()
    rules.install(dataclasses.replace(rules.Rules(), clearance=0.127))     # (the run's clearance, as a stage has it)
    try:
        with_group = pr.field_boxes(p, pcb)
        q = board(os.path.join(td, 'nobox.kicad_pcb'), dru=ISOLATE)
        without = pr.field_boxes(q, parse(q))
    finally:
        rules.install(prev)
    check('a group lifts the rule: the escape box (a pitch and the step-apart run out); else the lattice (a pitch)',
          len(with_group) == 1 and len(without) == 1 and abs(with_group[0][0] - (10 - 0.8 - 0.473)) < 1e-6
          and abs(without[0][0] - (10 - 0.8)) < 1e-6, f'{with_group} {without}')
    t = pr.table(p, pcb, 0.127)
    pv = pr.PairView(t.to_json())
    check('the table read by name and by last path part, nothing for a pair a rule asks no more of',
          abs(pv.delta('F1', 'S1') - 0.473) < 1e-9 and pv.delta('F1', 'F2') == 0.0 and pv.delta('nope', 'F1') == 0.0)
    check('no table in the run\'s rules: no view', pr.pair_view(rules.Rules()) is None)


def ends_priced():
    print('6. a row part\'s ends: the clash priced on the end that causes it')
    from lattice_group import kinds_priced
    # (one ordinary end: a long run past three ends of the other kind (cheap, but it keeps each of them off its cheap
    # end) or its short way out (dearer); the three: a cheap end the run clashes with, a dear one it does not)
    run, short = (1.0, 'run'), (2.0, 'short')
    rivals = [(j, [(1.0, ('cheap', j)), (5.0, ('dear', j))]) for j in range(3)]
    clash = lambda cu, j, cu_j: cu == 'run' and cu_j[0] == 'cheap'           # noqa: E731
    got = kinds_priced([run, short], lambda o: o[1], rivals, clash, 50.0)
    check('the run pays for the three ends it would turn: the short way first',
          [o[1] for o in got] == ['short', 'run'] and got[1][0] == 1.0 + 3 * 4.0, f'{got}')
    got = kinds_priced([run, short], lambda o: o[1], [], clash, 50.0)
    check('no end of the other kind: the prices as they were', got == [run, short], f'{got}')
    many = [(j, [(1.0, ('cheap', j)), (40.0, ('dear', j))]) for j in range(5)]
    got = kinds_priced([run], lambda o: o[1], many, clash, 50.0)
    check('never past an end at all: priced below no end', got[0][0] < 50.0, f'{got}')


def strip_lines():
    print('7. the strip lines, placed from the rule values')
    from types import SimpleNamespace as NS
    import fanout_from_plan as ff
    import escape_moves as em
    import braid as te
    import source_realize as sr
    import rules
    import pair_rules as pr
    pad = lambda x, y, n: NS(global_x=x, global_y=y, size_x=0.5, size_y=2.4, pad_type='smd',   # noqa: E731
                             net_id=1 if n else 0, net_name=n)
    near = [pad(i * 0.8, 6.75, n) for i, n in enumerate(['S1', 'S2', 'F1', 'F2'])]
    far = [pad(i * 0.8, 2.75, n) for i, n in enumerate(['F3', 'F4', 'F5', 'F6'])]
    fp = NS(pads=near + far)
    pv = pr.PairView({'base': 0.127, 'kinds': {'S1': 0, 'S2': 0, 'F1': 1, 'F2': 1, 'F3': 1, 'F4': 1, 'F5': 1, 'F6': 1},
                      'values': {'track/track': [[0.127, 0.6], [0.6, 0.127]], 'track/via': [[0.127] * 2] * 2,
                                 'via/via': [[0.127] * 2] * 2}, 'rules': {}})
    lines = ff.row_pair_lines(fp, near[0], 'S1', pv)
    hair = rules.HUG_OVER + rules.active().grid / 2
    stub = 2.75 + 1.2 + te.VIA_SIZE / 2 + sr.FAN_CLEAR
    first = stub + sr.FAN_TRACK + sr.FAN_CLEAR + (0.6 - 0.127) + hair
    bound = 6.75 - 1.2 - sr.FAN_TRACK / 2 - sr.FAN_CLEAR
    want = []
    y = first
    while y <= bound + 1e-9:
        want.append(round(y, 6))
        y += sr.FAN_TRACK + sr.FAN_CLEAR + hair
    check('the ordinary pin\'s lines: off the stub ends by a track, the pair and the hair; each next a track, the '
          'clearance and the hair; none past its own row\'s edge', bool(want) and lines == tuple(want),
          f'{lines} v {want}')
    check('a pin the other row asks no more of: no line', ff.row_pair_lines(fp, near[2], 'F1', pv) == ())
    check('no table: the menus\' strip as it was (no line offered)',
          em.Inward('down', 0.4, 0.127, 0.127).pair_lines == ())


def main():
    td = tempfile.mkdtemp(prefix='bus_pairs_')
    try:
        table_and_sizes(td)
        escape(td)
        lanes_hold(td)
        ends_priced()
        strip_lines()
    finally:
        shutil.rmtree(td, ignore_errors=True)
    print(f"\n{'FAIL' if failures else 'PASS'}: {len(failures)} failure(s)")
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
