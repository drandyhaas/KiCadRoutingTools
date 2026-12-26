#!/usr/bin/env python3
"""A corpus arm's COST, recorded per step and compared per board.

    python3 tests/test_arm_cost_fields.py

1. ab_replay_grade.timing_fields keeps each step's CPU seconds (where the
   timings carry them), sums them per tool (`cpu_by_tool`) and for the board,
   takes the peak RSS per tool as a max, not a sum; a timings file with no CPU
   figure (Windows) gives no `cpu_by_tool` and 0.0 CPU seconds.
2. ab_replay_grade.host_info names the CPU model (or None) and the CPUs this
   process may use, and both are carried through a regrade (RUN_FIELDS).
3. pair_arms.py compares the cost of the comparable boards: wall, CPU and peak
   RSS totals over the boards with the figure in both arms, the hosts each arm
   ran on, CPU seconds per tool over the boards with it in both, and the boards
   whose CPU seconds and peak RSS moved most, a board whose two rows ran on
   different CPU models marked `*`. A row from before these fields (no host, no
   CPU per tool) is left out of what it cannot answer, not counted as zero.
4. Both reports, pair_arms.py and ab_wave_report.py, name the boards on which
   KiCad has violations our check has not (`kicad_only`), worst first, and mark
   those above a handful -- also where both arms agree and nothing else of the
   board differs, which is how one stood at 877 in every arm unread.
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests', 'stress'))
import ab_replay_grade as A                                    # noqa: E402

FAILS = []


def check(what, ok, detail=''):
    print(('  ok   ' if ok else '  FAIL ') + what + (f' -- {detail}' if detail and not ok else ''))
    if not ok:
        FAILS.append(what)


def test_timing_fields():
    print('1. timing_fields')
    tf = getattr(A, 'timing_fields', None)
    check('ab_replay_grade.timing_fields exists', tf is not None)
    if tf is None:
        return
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, 't.json')
        cmds = [{'argv': ['python3', 'py_router/route_planes.py', 'a', 'b'], 'seconds': 10.0, 'cpu_seconds': 9.0,
                 'peak_rss_mb': 300.0, 'returncode': 0},
                {'argv': ['python3', 'py_router/route.py', 'b', 'c'], 'seconds': 100.0, 'cpu_seconds': 95.5,
                 'peak_rss_mb': 2000.0, 'returncode': 0},
                {'argv': ['python3', 'py_router/route.py', 'c', 'd'], 'seconds': 50.0, 'cpu_seconds': 40.0,
                 'peak_rss_mb': 2500.0, 'returncode': 0}]
        json.dump({'commands': cmds}, open(p, 'w'))
        f = tf(p)
        check('every step keeps its CPU seconds',
              [s.get('cpu_seconds') for s in f['steps']] == [9.0, 95.5, 40.0], f['steps'])
        check('CPU seconds per tool are summed', f.get('cpu_by_tool') == {'route_planes.py': 9.0, 'route.py': 135.5},
              f.get('cpu_by_tool'))
        check("the board's CPU and wall seconds are the sums", (f['cpu_seconds'], f['total_seconds']) == (144.5, 160.0),
              (f['cpu_seconds'], f['total_seconds']))
        check('peak RSS per tool is the max, and the board peak the largest step',
              f['peak_by_tool'] == {'route_planes.py': 300.0, 'route.py': 2500.0} and f['peak_rss_mb'] == 2500.0,
              (f['peak_by_tool'], f['peak_rss_mb']))
        for c in cmds:
            c.pop('cpu_seconds')
        json.dump({'commands': cmds}, open(p, 'w'))
        f = tf(p)
        check('no CPU figure in the timings: no cpu_by_tool, 0.0 CPU seconds, no step claims one',
              'cpu_by_tool' not in f and f['cpu_seconds'] == 0.0 and all('cpu_seconds' not in s for s in f['steps']),
              f)
        g = tf(os.path.join(d, 'missing.json'))
        check('no timings file: empty steps, zero totals', g['steps'] == [] and g['total_seconds'] == 0.0, g)


def test_host():
    print('2. host_info')
    hi = getattr(A, 'host_info', None)
    check('ab_replay_grade.host_info exists', hi is not None)
    if hi is None:
        return
    h = hi()
    check('it names the CPU model (or None) and the CPUs this process may use',
          set(h) == {'cpu_model', 'cpus'} and (h['cpu_model'] is None or isinstance(h['cpu_model'], str))
          and isinstance(h['cpus'], int) and h['cpus'] >= 1, h)
    check('a regrade keeps the host and CPU per tool (RUN_FIELDS)',
          'host' in A.RUN_FIELDS and 'cpu_by_tool' in A.RUN_FIELDS, A.RUN_FIELDS)


def row(board, cpu, wall, rss, host=None, by_tool=None, complete=True):
    r = {'set': 'set1', 'board': board, 'chain_complete': complete, 'final': 'out.kicad_pcb', 'drc_real': 0,
         'nets_incomplete': 0, 'kicad_drc': 0, 'cpu_seconds': cpu, 'total_seconds': wall, 'peak_rss_mb': rss,
         'peak_by_tool': {'route.py': rss}}
    if host:
        r['host'] = {'cpu_model': host, 'cpus': 4}
    if by_tool:
        r['cpu_by_tool'] = by_tool
    return r


def arm(d, rows):
    os.makedirs(os.path.join(d, '_raw', 'set1'))
    for r in rows:
        json.dump(r, open(os.path.join(d, '_raw', 'set1', f"set1__{r['board']}.json"), 'w'))


def test_pair_arms():
    print('3. pair_arms.py cost')
    with tempfile.TemporaryDirectory() as d:
        b, n = os.path.join(d, 'base'), os.path.join(d, 'new')
        arm(b, [row('alpha', 100.0, 110.0, 1000.0, 'CPU-X', {'route.py': 90.0, 'route_planes.py': 10.0}),
                row('beta', 200.0, 210.0, 3000.0, 'CPU-X', {'route.py': 200.0}),
                row('gamma', 50.0, 60.0, 500.0),                       # an old row: no host, no CPU per tool
                row('delta', 10.0, 10.0, 100.0, 'CPU-X', complete=False)])
        arm(n, [row('alpha', 160.0, 170.0, 1600.0, 'CPU-X', {'route.py': 150.0, 'route_planes.py': 10.0}),
                row('beta', 100.0, 300.0, 2900.0, 'CPU-Y', {'route.py': 100.0}),
                row('gamma', 55.0, 65.0, 450.0),
                row('delta', 10.0, 10.0, 100.0, 'CPU-X')])
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', 'pair_arms.py'), b, n, '--top', '2'],
                           capture_output=True, text=True, timeout=120)
        out = r.stdout
        check('pair_arms exits 0', r.returncode == 0, r.stderr[-800:])
        lines = out.splitlines()

        def line(prefix):
            return next((ln for ln in lines if ln.startswith(prefix)), '')
        check('CPU totals over the three comparable boards (the incomplete one left out)',
              line('CPU seconds').split()[2:5] == ['3', '350', '315'], line('CPU seconds'))
        check('wall totals the same way', line('wall seconds').split()[2:5] == ['3', '380', '535'], line('wall seconds'))
        check('peak RSS summed the same way', line('peak RSS MB, summed').split()[4:7] == ['3', '4500', '4950'],
              line('peak RSS MB, summed'))
        check("each arm's hosts, the old row as not recorded",
              line('hosts, base:') == 'hosts, base: CPU-X x2, not recorded x1'
              and 'CPU-Y x1' in line('hosts, new:'), (line('hosts, base:'), line('hosts, new:')))
        check('the board that ran on two CPU models is counted and marked *',
              any('1 board(s) ran on a different CPU model' in ln for ln in lines)
              and any(ln.startswith('  *') and 'set1/beta' in ln for ln in lines)
              and not any(ln.startswith('  *') and 'set1/alpha' in ln for ln in lines), out[-1500:])
        tool_rows = [ln for ln in lines if ln.strip().startswith('route.py') and 'boards' in ln]
        check('CPU per tool only over the boards that carry it in both arms (alpha, beta)',
              tool_rows and tool_rows[0].split()[1] == '2' and tool_rows[0].split()[3:6] == ['290', '->', '250'],
              tool_rows)
        def after(head, k=3):
            i = next((j for j, ln in enumerate(lines) if head in ln), None)
            return [] if i is None else lines[i + 1:i + 1 + k]
        cpu_movers = after('CPU seconds moved most')
        check('the CPU movers, largest change first, --top 2 of them',
              len(cpu_movers) >= 2 and 'beta' in cpu_movers[0] and 'alpha' in cpu_movers[1]
              and (len(cpu_movers) < 3 or 'gamma' not in cpu_movers[2]), cpu_movers)
        rss_movers = after('peak RSS moved most', 2)
        check('the peak RSS movers the same way, naming the step that peaked',
              rss_movers and 'alpha' in rss_movers[0] and '+600' in rss_movers[0] and 'route.py' in rss_movers[0],
              rss_movers)


def test_kicad_only():
    print('4. the boards KiCad alone faults')
    with tempfile.TemporaryDirectory() as d:
        b, n = os.path.join(d, 'base'), os.path.join(d, 'new')

        def rows(**only):
            out = [row(name, 10.0, 10.0, 100.0) for name in ('clean', 'few', 'many')]
            for r in out:
                r.update(drc_real=0, nets_incomplete=0, kicad_only=only.get(r['board'], 0))
            return out
        for wave, r in ((b, rows(few=2, many=877)), (n, rows(few=3, many=877))):
            arm(wave, r)
            os.makedirs(os.path.join(wave, 'set1'))
            json.dump(r, open(os.path.join(wave, 'set1', 'summary.json'), 'w'))
        for tool, argv in (('pair_arms.py', [b, n]), ('ab_wave_report.py', ['--new', n, '--base', b, '--sets', '1'])):
            r = subprocess.run([sys.executable, os.path.join(ROOT, 'tests', 'stress', tool), *argv],
                               capture_output=True, text=True, timeout=120)
            named = [ln for ln in r.stdout.splitlines() if 'set1/' in ln and '->' in ln and 'CPU' not in ln and 'MB' not in ln]
            check(f'{tool}: the two boards by name, the worst first and marked',
                  r.returncode == 0 and len(named) == 2 and named[0].startswith(' !! set1/many') and '877 -> 877' in named[0]
                  and 'LOOK AT THIS BOARD' in named[0] and named[1].startswith('    set1/few') and '2 -> 3' in named[1],
                  (r.stderr[-400:], named))
    check('no board faulted, and no KiCad at all, are told apart',
          A.kicad_objections([('x', {'kicad_only': 0}, {'kicad_only': 0})]) != A.kicad_objections([('x', {}, {})]))


def main():
    test_timing_fields()
    test_host()
    test_pair_arms()
    test_kicad_only()
    if FAILS:
        print(f'FAIL: {len(FAILS)} check(s)')
        return 1
    print('PASS: arm cost fields')
    return 0


if __name__ == '__main__':
    sys.exit(main())
