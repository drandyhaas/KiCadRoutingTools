#!/usr/bin/env python3
"""A .kicad_dru clearance rule that keeps two groups of nets apart is routed one group per route.py step.

A routing call stamps each obstacle once, at the widest clearance ANY net it routes needs against it (#1491's
ScopedClearanceInstall, "maxed over the routed set"). A rule keeping fast lines 1 mm from comparator inputs then
reaches every net one `--nets '*'` call routes: each fast pad is stamped at 1 mm because the inputs are routed too, and
that walls in the fast nets beside it, which need only the class clearance from each other. Measured on a board whose
shift registers alternate fast inputs and outputs on 0.65 mm: one all-nets step left most of them open; the fast group
routed alone left 7 of 114.

Checks, on an in-repo board given a rule keeping its clock nets 1 mm from its data nets:
 1. kicad_dru.scoped_route_groups: the clock nets, the data nets, and the rest, the bound groups first;
    every net in exactly one group; a board with no rule (or a rule binding no pair) has none;
 2. route_groups_spanned: a '*' selection spans all three, one group's names span one;
 3. list_nets.py --route-groups prints each group's step with its --nets, and those three steps route every net once;
 4. route_plan_check.py --board refuses a chain whose one route step mixes the groups (R19), and passes the split one
    in the printed order -- the bound groups first, '*' less them last -- and the net-coverage rule (R14) accepts
    that order, since nothing pours the nets the last step excludes;
 5. route.py's warning (_warn_mixed_route_groups) fires for a mixed call and stays quiet for one group,
    and batch_route calls it at its top-level call;
 6. a net an earlier step routed in another group is not a rip candidate of the next group's step: rip
    candidates join the routed set, so one would bring the mixed pricing back (the comparator inputs routed
    first walled in every shift-register pin of the fast step that way). kicad_dru.scoped_widening_nets
    names the data nets against a clock call and no net no rule binds; route.py routing the clocks after
    the data says it left the routed data nets out.
 7. the switch node of a converter goes in a step of its own before the groups' and in none of theirs: a step holds the
    short way of such a net before any other route, but only of the nets it routes itself.

    python3 tests/test_scoped_route_groups.py
"""
import contextlib
import io
import os
import shlex
import subprocess
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, TESTS)
import run_utils  # noqa: E402

BOARD = os.path.join(REPO, 'kicad_files', 'lvds_converter_dualclk.kicad_pcb')
RULE = ('(version 1)\n(rule "clocks keep 1 mm from data" (constraint clearance (min 1mm))\n'
        '  (condition "(A.NetName == \'/CLK*\' && B.NetName == \'/DATA*\') || '
        '(B.NetName == \'/CLK*\' && A.NetName == \'/DATA*\')"))\n')
failures = []


def run(*argv):
    return subprocess.run([sys.executable, '-X', 'utf8', *argv], capture_output=True, text=True,
                          timeout=600, cwd=REPO, env=run_utils.tool_env())


def _parse(path):
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return parse_kicad_pcb(path)


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + str(detail)) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


def main():
    from copy_board import copy_board
    from kicad_parser import parse_kicad_pcb
    from kicad_dru import scoped_route_groups, route_groups_spanned
    import list_nets
    with tempfile.TemporaryDirectory() as td:
        board = os.path.join(td, 'b.kicad_pcb')
        with contextlib.redirect_stdout(io.StringIO()):
            copy_board(BOARD, board)
        dru = os.path.splitext(board)[0] + '.kicad_dru'
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            pcb = parse_kicad_pcb(board)
        none = scoped_route_groups(pcb, board)
        check("1. no .kicad_dru: no groups", none == [], none)
        open(dru, 'w').write(RULE)
        groups = scoped_route_groups(pcb, board)
        names = [set(g['names']) for g in groups]
        clk = {n.name for n in pcb.nets.values() if (n.name or '').startswith('/CLK')}
        data = {n.name for n in pcb.nets.values() if (n.name or '').startswith('/DATA')}
        check("1. three groups: the clocks, the data, the rest", len(groups) == 3 and clk and data
              and sorted(map(frozenset, names[:2]), key=len) == sorted([frozenset(clk), frozenset(data)], key=len),
              [len(g['nets']) for g in groups])
        check("1. ...the bound groups first, the rest last", [g['bound'] for g in groups] == [True, True, False])
        every = sorted(nid for g in groups for nid in g['nets'])
        check("1. ...every named net in exactly one group", every == sorted(set(every))
              and len(every) == sum(1 for nid, n in pcb.nets.items() if nid and n.name))
        check("1. ...the bound groups name the rule",
              all(g['rules'] == ['clocks keep 1 mm from data'] for g in groups[:2]))
        open(dru, 'w').write('(version 1)\n(rule "nothing" (constraint clearance (min 1mm))\n'
                             '  (condition "A.NetName == \'/NO_SUCH*\' && B.NetName == \'/NOR_THIS*\'"))\n')
        check("1. a rule binding no pair of this board's nets: no groups", scoped_route_groups(pcb, board) == [])
        open(dru, 'w').write(RULE)

        all_ids = [nid for nid, n in pcb.nets.items() if nid and n.name]
        check("2. a '*' selection spans the three groups", route_groups_spanned(groups, all_ids) == [0, 1, 2])
        check("2. one group's nets span that group alone", route_groups_spanned(groups, groups[1]['nets']) == [1])

        r = run(run_utils.tool('list_nets.py'), board, '--route-groups')
        lines = [l.strip() for l in r.stdout.splitlines() if l.strip().startswith('--nets ')]
        check("3. list_nets --route-groups prints a --nets line per group", r.returncode == 0 and len(lines) == 3,
              r.stdout[-600:])
        from net_queries import matches_net_filter, board_net_names
        bn = board_net_names(pcb)
        took = []
        for line in lines:
            pats = shlex.split(line)[1:]
            took.append({nm for nm in bn if matches_net_filter(nm, pats, bn)})
        check("3. ...the three steps route every net once",
              len(lines) == 3 and not (took[0] & took[1]) and not ((took[0] | took[1]) & took[2])
              and took[0] | took[1] | took[2] >= {n.name for nid, n in pcb.nets.items() if nid and n.name})

        chk = os.path.join(REPO, '.claude', 'skills', 'plan-pcb-routing', 'scripts', 'route_plan_check.py')
        one = os.path.join(td, 'one_chain.txt')
        open(one, 'w').write("python3 -X utf8 py_router/route.py {in} {out} --nets '*'\n")
        r1 = run(chk, one, '--board', board)
        check("4. one route step mixing the groups: refused (R19)", r1.returncode != 0 and 'R19' in r1.stdout
              and 'keep apart' in r1.stdout, r1.stdout[-800:])
        split = os.path.join(td, 'split_chain.txt')
        steps, prev = [], '{in}'
        for i, line in enumerate(lines):
            out = '{out}' if i == len(lines) - 1 else '{dir}/g%d.kicad_pcb' % i
            steps.append(f"python3 -X utf8 py_router/route.py {prev} {out} {line}")
            prev = out
        open(split, 'w').write('\n'.join(steps) + '\n')
        r2 = run(chk, split, '--board', board)
        r19 = [l for l in r2.stdout.splitlines() if ' R19 ' in l]
        check("4. one route step per group: R19 passes", r19 and r19[0].split()[0] == 'ok', r19)
        r14 = [l for l in r2.stdout.splitlines() if ' R14 ' in l]
        check("4. ...and so does R14 in the printed order, the bound groups first: the "
              "closing step's '!' names nets an earlier step routed and nothing pours",
              r14 and r14[0].split()[0] == 'ok', r2.stdout[-1200:])
        check("3. ...printed in run order: the bound groups first, the rest last",
              len(lines) == 3 and lines[-1].split()[1] == "'*'"
              and all(not l.split()[1].startswith("'*'") for l in lines[:-1]), lines)

        import route
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            got = route._warn_mixed_route_groups(pcb, board, all_ids)
        check("5. a mixed call warns, naming the rule and --route-groups",
              got == [0, 1, 2] and 'clocks keep 1 mm from data' in buf.getvalue()
              and '--route-groups' in buf.getvalue(), buf.getvalue()[-400:])
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            got = route._warn_mixed_route_groups(pcb, board, groups[0]['nets'])
        check("5. one group's call is quiet", got == [0] and 'WARNING' not in buf.getvalue(), buf.getvalue())

        from routing_config import GridRouteConfig
        from kicad_dru import install_track_clearances, scoped_widening_nets
        clk_ids = [nid for nid, n in pcb.nets.items() if (n.name or '') in clk]
        data_ids = [nid for nid, n in pcb.nets.items() if (n.name or '') in data]
        rest_ids = [nid for nid in all_ids if nid not in clk_ids and nid not in data_ids]
        cfg = GridRouteConfig()
        with contextlib.redirect_stdout(io.StringIO()):
            install_track_clearances(cfg, None, board, pcb, routed_net_ids=clk_ids)
        wide = scoped_widening_nets(cfg, pcb, clk_ids, data_ids + rest_ids)
        check("6. against a clock call the data nets would widen the stamps, the rest would not",
              sorted(wide) == sorted(data_ids), sorted(wide))
        check("6. ...and against a rest call both bound groups would",
              sorted(scoped_widening_nets(cfg, pcb, rest_ids, clk_ids + data_ids)) == sorted(clk_ids + data_ids))
        mid = os.path.join(td, 'data.kicad_pcb')
        r = run(run_utils.tool('route.py'), board, mid, '--nets', '/DATA*')
        routed_data = sorted({s.net_id for s in _parse(mid).segments} & set(data_ids))
        out = os.path.join(td, 'clk.kicad_pcb')
        r = run(run_utils.tool('route.py'), mid, out, '--nets', '/CLK*')
        said = [l for l in r.stdout.splitlines() if 'left out of rip candidacy' in l]
        named = {pcb.nets[n].name for n in routed_data}
        check("6. route.py routing the clocks after the data leaves the routed data nets out of rip candidacy",
              routed_data and r.returncode == 0 and len(said) == 1
              and all(nm in said[0] for nm in named) and f'{len(named)} pre-existing' in said[0],
              (routed_data, said, r.stdout[-600:]))
        from test_switch_patches import buck
        conv = os.path.join(td, 'conv.kicad_pcb')
        open(conv, 'w', encoding='utf-8').write(buck())
        open(conv[:-9] + 'kicad_dru', 'w').write('(version 1)\n(rule "the supply keeps off its enable" (constraint clearance (min 1mm))\n'
                                                 '  (condition "(A.NetName == \'VIN\' && B.NetName == \'EN\') || (A.NetName == \'EN\' && B.NetName == \'VIN\')"))\n')
        steps = list_nets.route_group_steps(_parse(conv), conv)
        check("7. the switch node goes in a step of its own, the first", steps[0] == ['LX'] and len(steps) > 2, steps)
        check("7. ...and in none of the groups' steps", all('LX' not in q for q in steps[1:]) and '!LX' in steps[-1], steps)
        r = run(run_utils.tool('list_nets.py'), conv, '--route-groups')
        said = [shlex.split(l.strip())[1:] for l in r.stdout.splitlines() if l.strip().startswith('--nets ')]
        check("7. ...as list_nets --route-groups prints them", said == steps, (said, steps))
    src = open(os.path.join(REPO, 'py_router', 'route.py'), encoding='utf-8').read()
    check("5. batch_route calls the warning at its top-level call",
          'if final_reconcile and getattr(config, \'scoped_clearance\', None) is not None:\n'
          '        # A pairwise scoped rule' in src and '_warn_mixed_route_groups(pcb_data, input_file' in src)
    if failures:
        print(f"FAIL: {len(failures)} check(s)")
        return 1
    print("PASS: a pairwise clearance rule's groups are found, printed, enforced in the plan and warned about")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
