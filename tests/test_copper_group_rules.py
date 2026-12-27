"""A KiCad group of tracks and vias, read as KiCad's rules read it.

A `.kicad_dru` clearance rule may name a group: a board lifts a larger
clearance for the tracks it puts in one, e.g.
`(A.Type == 'Track' && A.memberOfGroup('X')) || (B.Type == 'Track' &&
B.memberOfGroup('X'))` after a rule that keeps two classes' tracks apart.
KiCad binds such a rule to a track that is a member of group X or of a group
nested in X, the name read as a wildcard pattern (measured on kicad-cli
10.0.6; the oracle leg below asks it again where kicad-cli is installed).

Before, no track or via carried a group: the parser kept a group's part
members only, the rule went NOT GRADED, and check_drc graded every grouped
track at the value the rule lifts -- a violation KiCad does not report.
Now:
  1. `kicad_parser.extract_copper_groups` reads which groups every member
     uuid belongs to (its own and every enclosing group's names, both file
     dialects), `PCBData.copper_groups` on both parse paths;
  2. `DesignRules.track_item` / `via_item` carry them;
  3. the scoped channel takes a rule whose memberOfGroup() terms are tested
     on a track or a via (`kicad_dru._group_terms_on_copper`) -- a term a pad
     could satisfy stays out, as before, since a pad's group is its part's;
  4. check_drc prices a grouped item with its groups.
A board with no grouped copper prices every pair as before.

    python3 tests/test_copper_group_rules.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, TESTS)
import run_utils  # noqa: E402

RUN_ALL_TIMEOUT = 600
failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + detail) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


U = ['%08x-0000-4000-8000-%012x' % (i, i) for i in range(1, 12)]
# two classes' tracks kept apart, and the lift for a grouped track
ISOLATE = ("(rule \"apart\" (constraint clearance (min 0.6mm)) (condition \"A.Type == 'Track' && "
           "B.Type == 'Track' && A.hasNetclass('fast') && !B.hasNetclass('fast')\"))")


def lift(pattern):
    return (f"(rule \"lift\" (constraint clearance (min 0.127mm)) (condition \"(A.Type == 'Track' && "
            f"A.memberOfGroup('{pattern}')) || (B.Type == 'Track' && B.memberOfGroup('{pattern}'))\"))")


def board(path, groups=(), *, old=False, dru=None):
    """Two pairs of parallel tracks 0.3 mm apart, a fast track against a slow one in each (pair one: U[0] and U[1],
    pair two: U[2] and U[3]); `groups`: (name, own uuid, member uuids) blocks. `old`: the KiCad 6/7 dialect, (id ..)
    and bare uuids"""
    q = (lambda u: u) if old else (lambda u: f'"{u}"')
    tag = 'tstamp' if old else 'uuid'
    segs = ''.join(f'\n  (segment (start 5 {y}) (end 15 {y}) (width 0.127) (layer "F.Cu") (net {n}) ({tag} {q(u)}))'
                   for y, n, u in ((5, 1, U[0]), (5.427, 2, U[1]), (10, 3, U[2]), (10.427, 2, U[3])))
    grp = ''.join(f'\n  (group "{name}" ({"id" if old else "uuid"} {q(own)}) (members {" ".join(q(m) for m in mem)}))'
                  for name, own, mem in groups)
    head = '(version 20221018) (generator "pcbnew")' if old else \
        '(version 20240108) (generator "pcbnew") (generator_version "8.0")'
    open(path, 'w', encoding='utf-8').write(f'''(kicad_pcb {head}
  (general (thickness 1.6))
  (paper "A4")
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "") (net 1 "FAST_A") (net 2 "SLOW") (net 3 "FAST_B")
  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts") ({tag} {q(U[10])})){segs}{grp}
)
''')
    cls = lambda n: {"name": n, "clearance": 0.1, "track_width": 0.127, "via_diameter": 0.45, "via_drill": 0.2,  # noqa
                     "microvia_diameter": 0.3, "microvia_drill": 0.1, "diff_pair_width": 0.127,
                     "diff_pair_gap": 0.2, "diff_pair_via_gap": 0.25, "wire_width": 6, "bus_width": 12,
                     "line_style": 0, "schematic_color": "rgba(0, 0, 0, 0.000)",
                     "pcb_color": "rgba(0, 0, 0, 0.000)", "priority": 2147483647 if n == 'Default' else 0}
    base = os.path.splitext(path)[0]
    json.dump({"board": {"design_settings": {"rules": {"min_clearance": 0.0, "min_track_width": 0.0},
                                              "rule_severities": {"track_dangling": "ignore"}}},
               "net_settings": {"classes": [cls('Default'), cls('fast')], "meta": {"version": 4},
                                "netclass_patterns": [{"netclass": "fast", "pattern": "FAST_*"}]},
               "meta": {"filename": os.path.basename(base) + '.kicad_pro', "version": 3}},
              open(base + '.kicad_pro', 'w'), indent=1)
    open(base + '.kicad_dru', 'w').write('(version 1)\n' + (dru if dru is not None else ISOLATE + '\n' + lift('ESC'))
                                         + '\n')
    return path


def reader():
    print('1. which groups each track and via is a member of')
    from kicad_parser import extract_copper_groups
    new = '\n'.join([f'(group "OUTER" (uuid "{U[4]}") (members "{U[5]}" "{U[0]}"))',
                     f'(group "INNER" (uuid "{U[5]}") (members "{U[1]}" "{U[9]}"))'])
    got = extract_copper_groups(new)
    check('a member of a nested group carries both names, the outer group\'s own member its one',
          got.get(U[1]) == frozenset({'INNER', 'OUTER'}) and got.get(U[0]) == frozenset({'OUTER'}), f'{got}')
    check('a uuid no item carries (a member KiCad drops on load) is read and harms nothing',
          got.get(U[9]) == frozenset({'INNER', 'OUTER'}), f'{got}')
    old = f'(group "OLD" (id {U[6]}) (members {U[2]} {U[3]}))'
    got = extract_copper_groups(old)
    check('KiCad 6/7: (id ..) and bare members', got == {U[2]: frozenset({'OLD'}), U[3]: frozenset({'OLD'})},
          f'{got}')
    check('no group: nothing', extract_copper_groups('(kicad_pcb (version 20240108))') == {})


def admission():
    print('2. which group rules the scoped channel takes')
    from design_rules import parse_dru
    from kicad_dru import is_scoped_clearance_rule
    rules = {
        'guarded': lift('ESC'),
        'unguarded': "(rule \"unguarded\" (constraint clearance (min 0.1mm)) (condition \"A.memberOfGroup('ESC')\"))",
        'negated': ("(rule \"negated\" (constraint clearance (min 0.1mm)) "
                    "(condition \"A.Type == 'Track' && !A.memberOfGroup('ESC')\"))"),
        'pad or track': ("(rule \"pad or track\" (constraint clearance (min 0.1mm)) "
                         "(condition \"(A.Type == 'Track' || A.Type == 'Pad') && A.memberOfGroup('ESC')\"))"),
        'other item': ("(rule \"other item\" (constraint clearance (min 0.1mm)) "
                       "(condition \"A.Type == 'Track' && B.memberOfGroup('ESC')\"))"),
        'via': ("(rule \"via\" (constraint clearance (min 0.1mm)) "
                "(condition \"A.Type == 'Via' && A.memberOfGroup('ESC')\"))"),
    }
    got = {r.name: is_scoped_clearance_rule(r) for r in parse_dru('\n'.join(rules.values()))[0]}
    check("a group term tested on a track or a via is the scoped channel's",
          got.get('lift') is True and got.get('via') is True, f'{got}')
    check('a group term a pad could satisfy, or one under a negation, is not (a pad\'s group is its part\'s)',
          not any(got.get(k) for k in ('unguarded', 'negated', 'pad or track', 'other item')), f'{got}')


def drc(path):
    out = path + '.drc.json'
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'check_drc.py'), path,
                        '--clearance-margin-mm', '0.0005', '--max-print', '0', '--json', out],
                       capture_output=True, text=True, timeout=300)
    run_utils.evidence(out, 'check_drc json')
    d = json.load(open(out))
    pairs = sorted(tuple(sorted((it['net1'], it['net2']))) for it in d['items'] if it['type'] == 'segment-segment')
    return pairs, r.stdout


def kicad(path):
    from oracle.constraint_agreement import find_kicad_cli
    cli = find_kicad_cli()
    if not cli:
        return None
    out = path + '.kicad.json'
    subprocess.run([cli, 'pcb', 'drc', '--severity-error', '--format', 'json', '-o', out, path],
                   capture_output=True, timeout=300)
    run_utils.evidence(out, 'kicad-cli drc json')
    return sorted(tuple(sorted(i['description'].split('[')[1].split(']')[0] for i in v['items']))
                  for v in json.load(open(out)).get('violations', []) if v['type'] == 'clearance')


def grading(td):
    print('3. check_drc prices a grouped track with its groups, as KiCad does')
    both = [('FAST_A', 'SLOW'), ('FAST_B', 'SLOW')]
    cases = [
        ('no group', [], {}, both),
        ('the fast track of pair one grouped', [('ESC', U[4], [U[0]])], {}, [both[1]]),
        ('the slow track of pair two grouped (the rule reads either item)', [('ESC', U[4], [U[3]])], {}, [both[0]]),
        ('two groups of one name', [('ESC', U[4], [U[0]]), ('ESC', U[5], [U[2]])], {}, []),
        ('the rule names a wildcard', [('ESCAPE', U[4], [U[0]])], {'dru': ISOLATE + '\n' + lift('ES*')}, [both[1]]),
        ('a group nested in the one named', [('INNER', U[5], [U[0]]), ('ESC', U[4], [U[5]])], {}, [both[1]]),
        ('a group of another name', [('OTHER', U[4], [U[0]])], {}, both),
        ('KiCad 6/7 dialect', [('ESC', U[4], [U[0]])], {'old': True}, [both[1]]),
    ]
    oracle = None
    for label, groups, kw, want in cases:
        p = board(os.path.join(td, label.replace(' ', '_').replace('/', '') + '.kicad_pcb'), groups, **kw)
        got, out = drc(p)
        check(f'check_drc, {label}: {len(want)} violation(s)', got == want, f'{got}')
        k = kicad(p)
        if k is not None:
            oracle = True
            check(f'kicad-cli agrees, {label}', k == want, f'{k}')
    if oracle is None:
        print('  (kicad-cli not installed: the oracle leg did not run)')
    _got, out = drc(board(os.path.join(td, 'listed.kicad_pcb'), [('ESC', U[4], [U[0]])]))
    check('the group rule is graded, no longer listed NOT GRADED',
          'NOT GRADED (clearance)' not in out and "a track's or a via's group" in out, out[-1500:])


def items(td):
    print('4. a track\'s and a via\'s rule items carry their groups')
    from kicad_parser import parse_kicad_pcb
    from design_rules import DesignRules
    p = board(os.path.join(td, 'items.kicad_pcb'), [('ESC', U[4], [U[0]])])
    pcb = parse_kicad_pcb(p)
    dr = DesignRules.from_project(pcb, p)
    seg = {s.uuid: s for s in pcb.segments}
    check('the grouped track\'s item is in the group, the other\'s in none',
          dr.track_item(seg[U[0]]).groups == frozenset({'ESC'}) and not dr.track_item(seg[U[1]]).groups)
    c = dr.resolve('clearance', dr.track_item(seg[U[0]]), dr.track_item(seg[U[1]]), 'F.Cu')
    c2 = dr.resolve('clearance', dr.track_item(seg[U[2]]), dr.track_item(seg[U[3]]), 'F.Cu')
    check('the resolver: the grouped pair at the lift, the other at the rule it lifts',
          (c.min, c.min_rule, c2.min, c2.min_rule) == (0.127, 'lift', 0.6, 'apart'),
          f'{c.min} {c.min_rule} {c2.min} {c2.min_rule}')


def main():
    td = tempfile.mkdtemp(prefix='copper_groups_')
    try:
        reader()
        admission()
        grading(td)
        items(td)
    finally:
        shutil.rmtree(td, ignore_errors=True)
    print(f"\n{'FAIL' if failures else 'PASS'}: {len(failures)} failure(s)")
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
