#!/usr/bin/env python3
"""QFN ESCAPE BENCHES: synth_qfn.py's boards, each fanned out by one ARM and routed by route.py, graded by the route's
own JSON.

    python3 tests/stress/qfn_synth/qfn_bench.py ARM [--benches FILE] [--only NAME,..] [--jobs N]
        [--escalation board|fab] [--shift DX,DY] [--out DIR]

ARM, the escape before the route:
  nofan    none: route.py straight from the pads
  vfan     py_router/qfn_fanout.py's stubs for the QFN's nets that are not poured
  lattice  awx/qfn_lattice.py: the QFN's lattice (U1), with every other row part on the board (a connector the
           destinations stand on) as its partner, each a lattice of its own

A bench is FAMILY/ORDER/SEED (benches.txt: one a line; synth_qfn.py says what the families and orders are). Its
board is built once into OUT/boards (synth_qfn.py, then its pours by route_planes.py), and every arm starts from that
board. --shift moves the arm's board by DX,DY mm before the route -- a draw: the route's grid then meets the parts
elsewhere (the benches were judged over three: 0,0  0.3,0  0,0.7). route.py runs with the bench's own sizes, every
copper layer (the outer two at cost 1.0, the inner at 1.5), the supply nets as power nets, --escalation as given
(fab, the toolchain's default, unless told), and writes OUT/<arm>[_shift]/<bench>.json.

One line a bench (open nets, vias, the route's narrowings below the board's rules, seconds) and the totals.
"""
import argparse
import concurrent.futures as cf
import json
import os
import re
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
PY = [sys.executable, '-X', 'utf8']
FILL = 0.5


def bench_name(b):
    fam, order, seed = b.split('/')
    return f'{fam}_{order.replace(":", "")}' + (f'_s{seed}' if seed != '0' else '')


def run(cmd, log, env=None):
    with open(log, 'w') as fh:
        fh.write('CMD: ' + ' '.join(cmd) + '\n')
        fh.flush()
        return subprocess.run(cmd, stdout=fh, stderr=subprocess.STDOUT, cwd=ROOT, env=env).returncode


def build(b, out):
    """bench b's board (pours laid) and its spec, built once"""
    fam, order, seed = b.split('/')
    d = os.path.join(out, 'boards')
    os.makedirs(d, exist_ok=True)
    base = os.path.join(d, bench_name(b))
    raw = base + '_raw.kicad_pcb'
    if not os.path.exists(raw):
        pre = base + '_nopour.kicad_pcb'
        subprocess.run(PY + [os.path.join(HERE, 'synth_qfn.py'), pre, '--family', fam, '--order', order, '--seed', seed, '--fill', str(FILL)],
                       check=True, capture_output=True, text=True)
        spec = json.load(open(pre[:-len('.kicad_pcb')] + '.json'))
        if spec['pours']:
            rc = run(PY + ['py_router/route_planes.py', pre, raw, '--nets', *[n for n, _ in spec['pours']], '--plane-layers',
                           *[l_ for _, l_ in spec['pours']], '--skip-existing-zones', '--clearance', str(spec['clearance']),
                           '--escalation', 'board', '--no-fix-drc-settings'], base + '_planes.log')
            if rc:
                raise RuntimeError(f'{b}: the pours failed (see {base}_planes.log)')
        else:
            subprocess.run(PY + ['py_router/copy_board.py', pre, raw], check=True, capture_output=True, cwd=ROOT)
        shutil.copy(pre[:-len('.kicad_pcb')] + '.json', base + '.json')
    return raw, json.load(open(base + '.json'))


def shift_board(src, dst, dx, dy):
    """the whole board moved by (dx, dy): every absolute place (a footprint's own `at`, and outside footprints every
    at / start / end / mid / center / xy), nothing inside a footprint; the siblings copied"""
    t = open(src).read()
    tok = re.compile(r'"(?:\\.|[^"\\])*"|\(|\)|[^\s()"]+')
    heads = {'at', 'start', 'end', 'mid', 'center', 'xy'}
    out, last, stack, pend, expect_head = [], 0, [], 0, False
    for m in tok.finditer(t):
        s = m.group(0)
        if s == '(':
            expect_head, pend = True, 0
            continue
        if s == ')':
            stack.pop()
            pend, expect_head = 0, False
            continue
        if expect_head:
            stack.append(s)
            expect_head = False
            infp = 'footprint' in stack[:-1]
            ok = s in heads and (not infp or (s == 'at' and stack[-2] == 'footprint'))
            if 'setup' in stack or 'general' in stack or 'title_block' in stack or ('layers' in stack[:2] and len(stack) < 3):
                ok = False
            pend = 2 if ok else 0
            continue
        if pend:
            try:
                v = float(s)
            except ValueError:
                pend = 0
                continue
            out.append(t[last:m.start()])
            out.append(('%.6f' % (v + (dx if pend == 2 else dy))).rstrip('0').rstrip('.'))
            last = m.end()
            pend -= 1
    out.append(t[last:])
    open(dst, 'w').write(''.join(out))
    sys.path.insert(0, os.path.join(ROOT, 'py_router'))
    from copy_board import copy_siblings
    copy_siblings(src, dst)


def one(b, a, od):
    name = bench_name(b)
    t0 = time.time()
    raw, spec = build(b, a.out)
    grid = '0.1' if abs(spec['pitch'] * 10 - round(spec['pitch'] * 10)) < 1e-6 else '0.05'
    sizes = ['--clearance', str(spec['clearance'])]
    src = os.path.join(od, name + '_in.kicad_pcb')
    if a.arm == 'nofan':
        subprocess.run(PY + ['py_router/copy_board.py', raw, src], check=True, capture_output=True, cwd=ROOT)
    elif a.arm == 'vfan':
        poured = sorted({n for n, _ in spec['pours']})
        if run(PY + ['py_router/qfn_fanout.py', raw, '--output', src, '--component', spec['ref'], '--nets', '*', *['!' + n for n in poured],
                     '--width', str(spec['track'])] + sizes + ['--escalation', a.escalation, '--no-fix-drc-settings', '--grid-step', grid],
               os.path.join(od, name + '_fan.log')):
            return f'{name:<24} the fanout failed'
    else:
        sys.path[:0] = [os.path.join(ROOT, 'awx'), os.path.join(ROOT, 'py_router')]
        import contextlib
        import io
        import lattice_array as RE
        from kicad_parser import parse_kicad_pcb
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(raw)
        rows = sorted(r for r, fp in pcb.footprints.items() if r != spec['ref'] and len(fp.pads) > 4 and RE.qfn_geometry(fp) is not None)
        cmd = PY + ['awx/qfn_lattice.py', raw, src] + [x for r in [spec['ref']] + rows for x in ('--component', r)] + [
            '--clearance', str(spec['clearance']), '--track-width', str(spec['track']), '--via-size', str(spec['via']),
            '--via-drill', str(spec['drill']), '--json-out', os.path.join(od, name + '_lattice.json')]
        if run(cmd, os.path.join(od, name + '_lattice.log'), env=dict(os.environ, PYTHONHASHSEED='0')):
            return f'{name:<24} the lattice failed'
    if a.shift:
        dx, dy = (float(v) for v in a.shift.split(','))
        moved = src[:-len('.kicad_pcb')] + '_shift.kicad_pcb'
        shift_board(src, moved, dx, dy)
        src = moved
    out = os.path.join(od, name + '.kicad_pcb')
    js = os.path.join(od, name + '.json')
    for e in ('.kicad_pro', '.kicad_pcb'):
        if os.path.exists(out[:-len('.kicad_pcb')] + e):
            os.remove(out[:-len('.kicad_pcb')] + e)
    sup = spec['supply_nets']
    lay = spec['layers']
    cmd = PY + ['py_router/route.py', src, out, '--nets', '*', '--no-bga-zones', '--max-ripup', '5'] + sizes + [
        '--escalation', a.escalation, '--no-fix-drc-settings', '--grid-step', grid] + (
        ['--power-nets', *sup, '--power-nets-widths', *[str(max(spec['track'], 0.3)) for _ in sup]] if sup else []) + [
        '--track-width', str(spec['track']), '--via-size', str(spec['via']), '--via-drill', str(spec['drill']),
        '--layers', *lay, '--layer-costs', *['1.0' if i in (0, len(lay) - 1) else '1.5' for i in range(len(lay))], '--json-out', js]
    rc = run(cmd, os.path.join(od, name + '.log'), env=dict(os.environ, PYTHONHASHSEED='0'))
    try:
        d = json.load(open(js))
    except (OSError, ValueError):
        return f'{name:<24} rc={rc} no route JSON'
    opn = sorted(set(d.get('failed_single') or []) | set(d.get('open_single') or []) | {m['net_name'] for m in d.get('failed_multipoint') or []}
                 | set(d.get('ripped_open') or []))
    narrow = (d.get('design_rules') or {}).get('count', 0)
    return (f'{name:<24} open {len(opn):>2} (signal {sum(1 for n in opn if n not in sup):>2}) vias {d.get("total_vias")!s:>4} '
            f'narrowed {narrow:>3} {time.time() - t0:6.0f}s {opn if opn else ""}')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('arm', choices=['nofan', 'vfan', 'lattice'])
    ap.add_argument('--benches', default=os.path.join(HERE, 'benches.txt'))
    ap.add_argument('--only', help='bench names (or parts of them), comma separated')
    ap.add_argument('--jobs', type=int, default=2)
    ap.add_argument('--escalation', default='fab', choices=['board', 'fab'])
    ap.add_argument('--shift', help='DX,DY: the arm\'s board moved before the route (a draw)')
    ap.add_argument('--out', default=os.path.join(HERE, 'runs'))
    a = ap.parse_args(argv)
    a.out = os.path.abspath(a.out)
    bs = [ln.strip() for ln in open(a.benches) if ln.strip() and not ln.startswith('#')]
    if a.only:
        bs = [b for b in bs if any(o in bench_name(b) for o in a.only.split(','))]
    od = os.path.join(a.out, a.arm + ('' if not a.shift else '_' + a.shift.replace(',', '_')) + ('' if a.escalation == 'fab' else '_e' + a.escalation))
    os.makedirs(od, exist_ok=True)
    for b in bs:            # (built one at a time: the pours step of two benches never races for one file)
        build(b, a.out)
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(lambda b: one(b, a, od), bs))
    tot = [0, 0, 0]
    for r in rows:
        print(r, flush=True)
        m = re.search(r'open\s+(\d+) .*vias\s+(\d+) narrowed\s+(\d+)', r)
        if m:
            tot = [t + int(v) for t, v in zip(tot, m.groups())]
    print(f'{a.arm}: {len(rows)} benches, open {tot[0]}, vias {tot[1]}, narrowings {tot[2]} -> {od}', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
