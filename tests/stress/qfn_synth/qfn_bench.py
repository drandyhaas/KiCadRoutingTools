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

A bench whose board carries differential pairs (spec 'pairs', benches_pairs.txt) has them routed as pairs first:
route_diff.py for the pair nets (each pair at its net class's width and gap), then route.py for every net. Each pair
is graded twice: AT THE LATTICE (the lattice arm: pair_exits -- at each part laid, its two lanes out on one layer, no
other lane's exit on that layer between them, in the order its destination asks), and AFTER THE ROUTE (route_diff's
own report: coupled, or a coupled trunk with a short single-ended leg).

One line a bench (open nets, vias, the route's narrowings below the board's rules, seconds; and the pairs) and the
totals.
"""
import argparse
import concurrent.futures as cf
import json
import math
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


def pair_exits(lat, pcb, spec):
    """THE PAIRS AT THE LATTICE, read off the lattice's own report (`lat`, qfn_lattice's JSON: each part's exits
    {net: [layer, x, y, via]}) and the board's pads: {pair: {part: verdict}} -- 'ok', or what is wrong: a leg not out,
    the two on two layers, another lane's exit between them on their layer, or their order round the part the other
    than their destination's (the partner's exits for the net where a partner laid it, else the net's nearest pad on
    another part), each read by its angle round the part's middle"""
    out = {}
    parts = lat.get('parts') or {}

    def ang(c, q):
        return math.atan2(q[1] - c[1], q[0] - c[0])

    def turn(a1, a2):
        return (a2 - a1 + math.pi) % (2 * math.pi) - math.pi
    for pn, nn in spec.get('pairs') or ():
        name = pn[:-2] if pn.endswith('_P') else pn
        for ref, r_ in sorted(parts.items()):
            ex = r_.get('exits') or {}
            mine = [n_ for n_ in (pn, nn) if n_ in ex or n_ in (r_.get('no_way') or ())]
            if not mine:
                continue
            if len(mine) < 2 or pn not in ex or nn not in ex:
                out.setdefault(name, {})[ref] = 'a leg not out'
                continue
            bx = r_['box']
            c = ((bx[0] + bx[2]) / 2, (bx[1] + bx[3]) / 2)
            ep, en = ex[pn], ex[nn]
            if ep[0] != en[0]:
                out.setdefault(name, {})[ref] = f'two layers ({ep[0]}, {en[0]})'
                continue
            ap, an = ang(c, ep[1:3]), ang(c, en[1:3])
            d = turn(ap, an)
            lo, w = (ap, d) if d > 0 else (an, -d)
            between = [k for k, e in ex.items() if k not in (pn, nn) and e[0] == ep[0] and 1e-9 < turn(lo, ang(c, e[1:3])) < w - 1e-9]
            if between:
                out.setdefault(name, {})[ref] = f'{len(between)} lane(s) between them'
                continue
            dst = []
            for n_ in (pn, nn):
                q = next((parts[o]['exits'][n_][1:3] for o in sorted(parts) if o != ref and n_ in (parts[o].get('exits') or {})), None)
                if q is None:
                    net = next(v for v in pcb.nets.values() if v.name == n_)
                    me = [x for x in net.pads if x.component_ref == ref]
                    oth = [x for x in net.pads if x.component_ref != ref]
                    x0 = me[0] if me else oth[0]
                    o_ = min(oth, key=lambda q_: (math.hypot(q_.global_x - x0.global_x, q_.global_y - x0.global_y), q_.component_ref))
                    q = (o_.global_x, o_.global_y)
                dst.append(q)
            dd = turn(ang(c, dst[0]), ang(c, dst[1]))
            out.setdefault(name, {})[ref] = 'ok' if d * dd > 0 else 'the other order than its destination'
    return out


def route_pairs(src, mid, spec, grid, a, od, name):
    """route_diff.py over the bench's pairs, a call for each width and gap their net classes give: the board it
    leaves (`mid`), {pair: (outcome, coupled share)} from its own report, and the vias it laid"""
    from list_nets import class_diff_pair_geometry, read_design_rules, resolve_net_class
    rules = read_design_rules(src)
    groups = {}
    for pn, nn in spec['pairs']:
        g = class_diff_pair_geometry(rules['classes'].get(resolve_net_class(pn, rules), {}), rules['classes'].get('Default'))
        groups.setdefault(g, []).extend([pn, nn])
    lay = spec['layers']
    cur, got, nv = src, {}, 0
    for gi, ((w, gap), nets) in enumerate(sorted(groups.items())):
        out = mid if gi == len(groups) - 1 else mid[:-len('.kicad_pcb')] + f'_{gi}.kicad_pcb'
        js = os.path.join(od, name + f'_diff{gi}.json')
        rc = run(PY + ['py_router/route_diff.py', cur, out, '--nets', *nets, '--clearance', str(spec['clearance']),
                       '--track-width', str(w), '--diff-pair-gap', str(gap), '--via-size', str(spec['via']), '--via-drill', str(spec['drill']),
                       '--escalation', a.escalation, '--no-fix-drc-settings', '--grid-step', grid, '--layers', *lay,
                       '--layer-costs', *['1.0' if i in (0, len(lay) - 1) else '1.5' for i in range(len(lay))], '--json-out', js],
                 os.path.join(od, name + f'_diff{gi}.log'), env=dict(os.environ, PYTHONHASHSEED='0'))
        try:
            d = json.load(open(js))
        except (OSError, ValueError):
            raise RuntimeError(f'{name}: route_diff rc={rc}, no JSON')
        for r_ in d.get('pair_reports') or ():
            cop = r_.get('copper') or {}
            got[r_['pair']] = (r_['outcome'], cop.get('coupled_share'))
        nv += d.get('total_vias') or 0
        cur = out
    return cur, got, nv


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
    tail = ''
    if spec.get('pairs'):
        # (the pairs first, as pairs: then every net)
        sys.path[:0] = [os.path.join(ROOT, 'py_router')]
        if a.arm == 'lattice':
            import contextlib
            import io
            from kicad_parser import parse_kicad_pcb
            with contextlib.redirect_stdout(io.StringIO()):
                pcb_ = parse_kicad_pcb(raw)
            ex = pair_exits(json.load(open(os.path.join(od, name + '_lattice.json'))), pcb_, spec)
            bad = {k: v for k, v in ex.items() if any(x != 'ok' for x in v.values())}
            tail += f' exits {sum(1 for v in ex.values() for x in v.values() if x == "ok")}/{sum(len(v) for v in ex.values())}' + (f' {bad}' if bad else '')
        mid = os.path.join(od, name + '_pairs.kicad_pcb')
        for e in ('.kicad_pro', '.kicad_pcb'):
            if os.path.exists(mid[:-len('.kicad_pcb')] + e):
                os.remove(mid[:-len('.kicad_pcb')] + e)
        try:
            src, prs, nv = route_pairs(src, mid, spec, grid, a, od, name)
        except RuntimeError as e_:
            return f'{name:<24} {e_}'
        cpl = sum(1 for o_, _sh in prs.values() if o_ in ('coupled', 'partial'))
        tail += f' pair_vias {nv} coupled {cpl}/{len(spec["pairs"])}' + (f' {dict((k, v[0]) for k, v in prs.items() if v[0] not in ("coupled", "partial"))}' if cpl < len(spec['pairs']) else '')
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
            f'narrowed {narrow:>3} {time.time() - t0:6.0f}s {opn if opn else ""}' + tail)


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
