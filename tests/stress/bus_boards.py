#!/usr/bin/env python3
"""bus_boards.py -- the BUS BOARDS check: each board of tests/fixtures/bus_boards routed by the bus step from its pre-bus
input (route_bus.py at the board's sizes, the manifest's: the step finds the buses itself -- route_bus.bus_plan -- and
routes them in one call, each source's buses one group), and graded on the board the step hands on,
against its input (route_bus.board_grade, read off that board -- not the step's own count): every bus net CONNECTED,
no DRC violation the step made, and no ball of the buses' arrays WALLED in.

  python3 tests/stress/bus_boards.py [--cases A,B] [--out DIR] [-j N] [--set K=V ...]

Not collected by tests/run_all.py: a run is an hour or more of routing (the boards run -j at a time, each a full
route_bus call). Exit 0 when every board is clean -- no bus net open, no DRC, no ball walled -- 1 otherwise or when a
run failed; the table names each board's open nets, DRC and walled balls, its buses (vias, copper) and its time,
and OUT/report.json holds it.

  --set K=V   a setting for every run: an A/B arm of a change behind a setting
"""
import argparse
import concurrent.futures
import contextlib
import gzip
import io
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
FIX = os.path.join(ROOT, 'tests', 'fixtures', 'bus_boards')


def stage(case, spec, out):
    """the case's input on disk in its own directory: the board unpacked, its project and rules files beside it"""
    d = os.path.join(out, case)
    os.makedirs(d, exist_ok=True)
    src = os.path.join(FIX, spec['board'])
    dst = os.path.join(d, 'input.kicad_pcb')
    with gzip.open(src, 'rb') as fi, open(dst, 'wb') as fo:
        shutil.copyfileobj(fi, fo)
    stem = spec['board'][:-len('.kicad_pcb.gz')]
    for ext in ('.kicad_pro', '.kicad_dru'):
        if os.path.isfile(os.path.join(FIX, stem + ext)):
            shutil.copy2(os.path.join(FIX, stem + ext), os.path.join(d, 'input' + ext))
    return d, dst


def route(case, spec, out, sets, timeout):
    """route_bus on the case: (its directory, exit code, seconds)"""
    d, board = stage(case, spec, out)
    cmd = [sys.executable, '-u', '-X', 'utf8', os.path.join(ROOT, 'awx', 'route_bus.py'), board,
           os.path.join(d, 'bus.kicad_pcb'), '--inproc'] + list(spec['args'])
    env = dict(os.environ, **sets)
    t0 = time.time()
    with open(os.path.join(d, 'run.log'), 'w', encoding='utf-8') as log:
        log.write(' '.join(cmd) + '\n' + ''.join(f'{k}={v}\n' for k, v in sorted(sets.items())))
        log.flush()
        # (in a process group of its own, so a timeout stops it whole: a multi-bus call runs a route_bus per bus,
        # and those outlive their parent when it alone is killed)
        kw = ({'creationflags': subprocess.CREATE_NEW_PROCESS_GROUP} if os.name == 'nt'
              else {'start_new_session': True})
        p = subprocess.Popen(cmd, cwd=d, env=env, stdout=log, stderr=subprocess.STDOUT, **kw)
        try:
            rc = p.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            stop_tree(p)
            rc = 'timeout'
    return d, rc, round(time.time() - t0)


def stop_tree(p):
    """the run's process and everything it started"""
    if os.name == 'nt':
        subprocess.run(['taskkill', '/T', '/F', '/PID', str(p.pid)], capture_output=True)
    else:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    p.wait()


def bus_summaries(d):
    """[(the bus's summary path, its entry)] of the run in `d`: the buses a multi-bus call names in its summary, else
    the one bus's own"""
    top = os.path.join(d, 'bus.bus', 'summary.json')
    if os.path.isfile(top):
        return [(b.get('summary'), b) for b in json.load(open(top, encoding='utf-8')).get('buses', [])]
    one = [f for f in sorted(os.listdir(os.path.join(d, 'bus.bus'))) if f.endswith('.summary.json')
           and '.alone.' not in f] if os.path.isdir(os.path.join(d, 'bus.bus')) else []
    return [(os.path.join(d, 'bus.bus', f), {}) for f in one]


def grade(d, args=()):
    """{buses: [...], nets, open: [names], drc, walled: [balls], ok, why}: the run in `d`, called with the sizes `args`,
    graded on its output board against its input (route_bus.board_grade): every bus net's pads on the bus's own parts (the
    source, the destination's every part) one piece of copper -- a net's pads elsewhere (a termination's, a test point's)
    are the chain's later steps' --, no DRC violation the step made, and no ball of the buses' arrays walled in"""
    return grade_board(os.path.join(d, 'bus.kicad_pcb'), bus_summaries(d), os.path.join(d, 'input.kicad_pcb'),
                       os.path.join(d, 'grade'), args)


def standing_rules(rb, input_, summaries, args):
    """the sizes the run stands at, those of `args` or of the rung a group's escalation kept, the finest of several groups: a ball is walled in where a net of THESE sizes has no way
    from it, as the step itself asks. (Asked at the step's defaults, a wider track, a board laid at 0.076 mm had a ball called walled in that the route step joins in a second.)"""
    sizes = {k[2:].replace('-', '_'): float(v) for k, v in zip(args[::2], args[1::2])}
    groups = {e['group'] for _p, e in summaries if e.get('group') and os.path.isfile(e['group'])}
    quiet = dict(sizes, log=lambda *a_, **k_: None)
    rules = [rb._standing_sizes(input_, json.load(open(p, encoding='utf-8')), sizes)[0] for p in sorted(groups)] or [rb.resolve_rules(input_, **quiet)]
    return min(rules, key=lambda r: (r.via_size, r.track, r.clearance))


def grade_board(out_, summaries, input_, work, args=()):
    """grade's test on the board `out_`, routed from `input_`, for the buses `summaries` [(a bus's summary path, its
    entry)]; the checkers' files in `work`"""
    sys.path.insert(0, os.path.join(ROOT, 'py_router'))
    sys.path.insert(0, os.path.join(ROOT, 'awx'))
    import route_bus as rb
    if not os.path.isfile(out_):
        return dict(buses=[], nets=0, open=[], drc=None, walled=[], ok=False, why='no output board')
    buses, nets_ = [], []
    for path, entry in summaries:
        if not path or not os.path.isfile(path):
            buses.append(dict(bus=f"{entry.get('src')}->{entry.get('dest')}", why='no summary'))
            continue
        s = json.load(open(path, encoding='utf-8'))
        nets = list(s.get('routed') or []) + list(s.get('refused') or {})
        nets_.append((s.get('src'), str(s.get('dest') or '').split('+'), nets))
        g = s.get('grade') or entry.get('grade') or ''
        buses.append(dict(bus=f"{s.get('src')}->{s.get('dest')}", mode=entry.get('mode'), nets=len(nets),
                          exit=s.get('exit'), grade=g.split(' | ')[0]))
    if not nets_:
        return dict(buses=buses, nets=0, open=[], drc=None, walled=[], ok=False, why='no bus nets in the summaries')
    with contextlib.redirect_stdout(io.StringIO()), rb._installed(standing_rules(rb, input_, summaries, args)):
        g = rb.board_grade(input_, out_, nets_, work, log=lambda *a_: None, tag='grade')
    # (A BUS WITH NO SUMMARY has no net in that grade -- its step ended before it wrote one: the board is not clean
    # for the buses that did write, and the verdict names it. Read without it, a board with one bus dead and the
    # others clean was "every board clean")
    dead = [b['bus'] for b in buses if b.get('why') == 'no summary']
    why = 'the DRC gave nothing to read' if g['drc']['n'] is None else \
        f'no summary of {", ".join(dead)}: its nets are in no grade' if dead else ''
    # (a supply ball on no pour of its net is no fault of the step's: the chain's route step joins it. Named, and not counted)
    return dict(buses=buses, nets=g['nets'], open=g['open'], drc=g['drc']['n'], walled=g['walled']['walled'], off=g['plane_balls'].get('off') or [],
                ok=not g['open'] and g['drc']['n'] == 0 and not g['walled']['walled'] and not dead, why=why)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--cases', default=None, help='the cases to run, comma separated (default: all)')
    ap.add_argument('--out', default=None, help='the runs\' directory (default: a new temporary one, kept)')
    ap.add_argument('-j', type=int, default=3, help='boards routed at once (default 3)')
    sys.path.insert(0, os.path.join(ROOT, 'py_router'))
    ap.add_argument('--set', action='append', default=[], metavar='K=V', help='a setting for every run')
    ap.add_argument('--timeout', type=float, default=4 * 3600, help='seconds a board may take (default 4 h)')
    a = ap.parse_args()
    man = json.load(open(os.path.join(FIX, 'manifest.json'), encoding='utf-8'))['cases']
    cases = [c for c in (a.cases.split(',') if a.cases else man) if c]
    unknown = [c for c in cases if c not in man]
    if unknown:
        sys.exit(f'bus_boards: no such case(s): {", ".join(unknown)} (the manifest has {", ".join(man)})')
    sets = dict(kv.partition('=')[::2] for kv in a.set)
    out = os.path.abspath(a.out) if a.out else tempfile.mkdtemp(prefix='bus_boards_')
    os.makedirs(out, exist_ok=True)
    print(f'bus_boards: {len(cases)} board(s) into {out}, {a.j} at once'
          + (f', {" ".join(f"{k}={v}" for k, v in sorted(sets.items()))}' if sets else ''), flush=True)
    rows = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, a.j)) as ex:
        futs = {ex.submit(route, c, man[c], out, sets, a.timeout): c for c in cases}
        for f in concurrent.futures.as_completed(futs):
            c = futs[f]
            d, rc, secs = f.result()
            g = grade(d, man[c]['args'])
            rows[c] = dict(exit=rc, secs=secs, **g)
            print(f'  {c}: route_bus exit {rc}, {secs} s -- {g["nets"]} bus net(s), {len(g["open"])} open'
                  + (f' ({", ".join(g["open"][:8])}{" ..." if len(g["open"]) > 8 else ""})' if g['open'] else '')
                  + f', drc {g["drc"]}, {len(g["walled"])} walled' + (f' ({", ".join(g["walled"][:8])})'
                                                                      if g['walled'] else '')
                  + (f'; {len(g["off"])} supply ball(s) on no pour of their net, for the chain\'s route step ({", ".join(g["off"][:8])})' if g.get('off') else '')
                  + (f' [{g["why"]}]' if g['why'] else ''), flush=True)
    print('\nboard      bus nets  open  drc  walled  secs  buses')
    ok = True
    for c in cases:
        r = rows[c]
        fail = not r['ok'] or bool(r['why']) or r['exit'] not in (0, 1)
        ok &= not fail
        print(f'{c:10s} {r["nets"]:8d} {len(r["open"]):5d} {str(r["drc"]):>4s} {len(r["walled"]):7d} {r["secs"]:5d}  '
              + '; '.join(f'{b["bus"]} {b.get("mode") or ""} {b.get("grade", b.get("why", ""))[4:] if b.get("grade") else b.get("why", "")}'
                          for b in r['buses'])
              + ('  FAIL' if fail else ''))
    with open(os.path.join(out, 'report.json'), 'w', encoding='utf-8') as f:
        json.dump(dict(sets=sets, cases=rows), f, indent=1)
    print(f'\nbus_boards: {"every board clean: no bus net open, no DRC, no ball walled" if ok else "OPEN bus nets, DRC, walled balls or failed runs"} '
          f'-- {os.path.join(out, "report.json")}')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
