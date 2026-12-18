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
  stubs    py_router/qfn_fanout.py --method stubs, a step for each fanned part (spec fan_refs) in turn as a recorded
           chain runs it: every net but the supply nets, the class via unless the spec gives the step one (fan_via)
  mlattice the same steps with --method lattice
  witness  (planned benches) no fan-out: the FLAT nets alone routed on the pads' layer alone -- does the crossing-free
           way the construction claims exist (a sequential router's evidence, not a proof)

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

A bench line may carry a fourth field, the real-board dials of a planned order: FAMILY/planned:X/SEED/near+row2+...
(benches_real.txt). A PLANNED bench's line adds: lanev (vias on its lane nets), min (its min_vias), above (lanev less
min), flat (flat nets routed with no via and not open / flat nets: the FLAT SHARE), drc (check_drc.py at the route's
escalation; in brackets its clearance violations, the rest being sizes below the board's own minimums -- the route's
disclosed descents) and, for a fanned arm, dive (lanes the fan-out took off the pads' layer: a via on the net / lanes).

One line a bench (open nets, vias, the route's narrowings below the board's rules, seconds; and the pairs) and the
totals (and the planned benches' totals).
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


DIALS = {'near': 'n', 'row2': 'r', 'multipad': 'm', 'class-via': 'v', 'kinds': 'k'}


def split_bench(b):
    """FAMILY/ORDER/SEED[/DIAL+DIAL..]: the real-board dials (synth_qfn.py's --near, --row2, ...) in a fourth field"""
    fam, order, seed, *rest = b.split('/')
    dials = [d for d in (rest[0].split('+') if rest and rest[0] else []) if d]
    bad = [d for d in dials if d not in DIALS]
    if bad:
        raise SystemExit(f'{b}: unknown dial(s) {bad}')
    return fam, order, seed, dials


def bench_name(b):
    fam, order, seed, dials = split_bench(b)
    return f'{fam}_{order.replace(":", "")}' + (f'_s{seed}' if seed != '0' else '') + (
        '_' + ''.join(DIALS[d] for d in dials) if dials else '')


def run(cmd, log, env=None):
    with open(log, 'w') as fh:
        fh.write('CMD: ' + ' '.join(cmd) + '\n')
        fh.flush()
        return subprocess.run(cmd, stdout=fh, stderr=subprocess.STDOUT, cwd=ROOT, env=env).returncode


def build(b, out):
    """bench b's board (pours laid) and its spec, built once"""
    fam, order, seed, dials = split_bench(b)
    d = os.path.join(out, 'boards')
    os.makedirs(d, exist_ok=True)
    base = os.path.join(d, bench_name(b))
    raw = base + '_raw.kicad_pcb'
    if not os.path.exists(raw):
        pre = base + '_nopour.kicad_pcb'
        subprocess.run(PY + [os.path.join(HERE, 'synth_qfn.py'), pre, '--family', fam, '--order', order, '--seed', seed, '--fill', str(FILL)]
                       + ['--' + d_ for d_ in dials], check=True, capture_output=True, text=True)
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


NRM = {'N': (0, -1), 'S': (0, 1), 'W': (-1, 0), 'E': (1, 0)}


def hand(d, p, n):
    """the side of the way d a pair's P stands on beside its N: +1 / -1, 0 where neither -- two tracks laid side by side
    keep it from end to end, so a pair's legs leave the lattice with the hand they arrive with, or cross"""
    c = d[0] * (p[1] - n[1]) - d[1] * (p[0] - n[0])
    return 0 if abs(c) < 1e-6 else (1 if c > 0 else -1)


def row_face(pcb, a, b):
    """the face (N, E, S, W) of the row part on which pads a and b stand side by side in one row, read off the pads
    themselves: two pads of one part, both longer across their row than along it, on one line along the row, the part's
    middle on the side the face is not; None where they are not so"""
    if a.component_ref != b.component_ref or a.component_ref not in pcb.footprints:
        return None
    fp = pcb.footprints[a.component_ref]
    if len(fp.pads) < 6:
        return None
    cx = sum(p.global_x for p in fp.pads) / len(fp.pads)
    cy = sum(p.global_y for p in fp.pads) / len(fp.pads)
    if abs(a.global_y - b.global_y) < 1e-3 and a.size_y > 1.2 * a.size_x and b.size_y > 1.2 * b.size_x:
        return 'N' if a.global_y < cy else 'S'
    if abs(a.global_x - b.global_x) < 1e-3 and a.size_x > 1.2 * a.size_y and b.size_x > 1.2 * b.size_y:
        return 'W' if a.global_x < cx else 'E'
    return None


def pair_exits(lat, pcb, spec):
    """THE PAIRS AT THE LATTICE, read off the lattice's own report (`lat`, qfn_lattice's JSON: each part's exits
    {net: [layer, x, y, via, face]}, its box) and the board's pads: {pair: {part: verdict}} -- 'ok', or what is wrong: a
    leg not out, the two on two layers, another lane's exit between them on their layer (read round the part's middle),
    or the hand they leave with (out of the face they stand on) other than the hand they arrive with at their
    destination: into the partner's face where a partner laid the net, into a row part's row where the two pads stand
    in one (row_face), else across the line between the two pads from the part's side ('undecided' where that is not
    one way)"""
    out = {}
    parts = lat.get('parts') or {}

    def ang(c, q):
        return math.atan2(q[1] - c[1], q[0] - c[0])

    def turn(a1, a2):
        return (a2 - a1 + math.pi) % (2 * math.pi) - math.pi

    def face(bx, q):
        d = {'W': abs(q[0] - bx[0]), 'E': abs(q[0] - bx[2]), 'N': abs(q[1] - bx[1]), 'S': abs(q[1] - bx[3])}
        return min(d, key=d.get)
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
            h_out = hand(NRM[face(bx, ep[1:3])], ep[1:3], en[1:3])
            # (where they arrive: the partner's exits for the nets, into its face; else the nets' pads elsewhere)
            o_ = next((o for o in sorted(parts) if o != ref and pn in (parts[o].get('exits') or {}) and nn in parts[o]['exits']), None)
            if o_ is not None:
                qp, qn = parts[o_]['exits'][pn], parts[o_]['exits'][nn]
                f_ = qp[4] if len(qp) > 4 and qp[4] == (qn[4] if len(qn) > 4 else None) else face(parts[o_]['box'], qp[1:3])
                h_in = hand((-NRM[f_][0], -NRM[f_][1]), qp[1:3], qn[1:3])
            else:
                dp_ = []
                for n_ in (pn, nn):
                    net = next(v for v in pcb.nets.values() if v.name == n_)
                    me = [x for x in net.pads if x.component_ref == ref]
                    oth = [x for x in net.pads if x.component_ref != ref]
                    dp_.append(min(oth, key=lambda q_: (math.hypot(q_.global_x - me[0].global_x, q_.global_y - me[0].global_y), q_.component_ref)))
                dst = [(q_.global_x, q_.global_y) for q_ in dp_]
                # (two pads of a row part side by side on one row: into that row -- its face's outward way, reversed)
                rf = row_face(pcb, dp_[0], dp_[1])
                if rf is not None:
                    h_in = hand((-NRM[rf][0], -NRM[rf][1]), dst[0], dst[1])
                else:
                    v = (dst[1][0] - dst[0][0], dst[1][1] - dst[0][1])
                    nd = (-v[1], v[0])
                    m = ((dst[0][0] + dst[1][0]) / 2 - c[0], (dst[0][1] + dst[1][1]) / 2 - c[1])
                    dm = nd[0] * m[0] + nd[1] * m[1]
                    h_in = 0 if abs(dm) < 0.2 * math.hypot(*nd) * math.hypot(*m) else hand(nd if dm > 0 else (-nd[0], -nd[1]), dst[0], dst[1])
            out.setdefault(name, {})[ref] = 'undecided' if not h_in else 'ok' if h_out == h_in else 'the other order than its destination'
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
    elif a.arm in ('stubs', 'mlattice'):
        # (qfn_fanout.py's own --method, a step for each fanned part in turn, as a recorded chain runs it: every net
        # but the supply ones, the class via unless the bench gives the step one)
        cur = raw
        refs = spec.get('fan_refs') or [spec['ref']]
        for i, ref in enumerate(refs):
            nxt = src if i == len(refs) - 1 else os.path.join(od, f'{name}_fan{i}.kicad_pcb')
            cmd = PY + ['py_router/qfn_fanout.py', cur, '--output', nxt, '--component', ref, '--method',
                        'stubs' if a.arm == 'stubs' else 'lattice', '--nets', '*', *['!' + n for n in spec['supply_nets']],
                        '--width', str(spec['track'])] + sizes + ['--escalation', a.escalation, '--no-fix-drc-settings', '--grid-step', grid] + (
                ['--via-size', str(spec['via']), '--via-drill', str(spec['drill'])] if spec.get('fan_via', True) else [])
            if run(cmd, os.path.join(od, f'{name}_fan{i}.log'), env=dict(os.environ, PYTHONHASHSEED='0')):
                return f'{name:<24} the fanout failed ({ref})'
            cur = nxt
    elif a.arm == 'witness':
        if not spec.get('flat_nets'):
            return f'{name:<24} no flat nets (not a planned bench)'
        subprocess.run(PY + ['py_router/copy_board.py', raw, src], check=True, capture_output=True, cwd=ROOT)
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
            bad = {k: v for k, v in ex.items() if any(x not in ('ok', 'undecided') for x in v.values())}
            tail += f' exits {sum(1 for v in ex.values() for x in v.values() if x in ("ok", "undecided"))}/{sum(len(v) for v in ex.values())}' + (f' {bad}' if bad else '')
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
    if a.arm == 'witness':
        # (the FLAT nets alone, on the pads' layer alone: does the way the construction claims exist?)
        sup, lay = [], spec['layers'][:1]
    cmd = PY + ['py_router/route.py', src, out, '--nets', *(spec['flat_nets'] if a.arm == 'witness' else ['*']), '--no-bga-zones', '--max-ripup', '5'] + sizes + [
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
    if spec.get('flat_nets') is not None:
        tail += planned_grade(spec, raw, src, out, opn, od, name, fanned=a.arm in ('stubs', 'mlattice', 'vfan', 'lattice'), escalation=a.escalation)
    return (f'{name:<24} open {len(opn):>2} (signal {sum(1 for n in opn if n not in sup):>2}) vias {d.get("total_vias")!s:>4} '
            f'narrowed {narrow:>3} {time.time() - t0:6.0f}s {opn if opn else ""}' + tail)


SIZE_DRC = ('track-width', 'via-size', 'via-drill-size', 'via-annular')


def planned_grade(spec, raw, fan, out, opn, od, name, fanned, escalation):
    """a PLANNED bench's grade (synth_qfn.py's spec: lane_nets, flat_nets, min_vias): the vias on the lane nets and those
    above min_vias, the FLAT SHARE (flat nets routed with no via and not open / flat nets), the board's DRC
    (check_drc.py, at the route's own escalation), and -- for a fanned arm -- the lanes the fan-out took off the pads' layer (a via on the net)"""
    import contextlib
    import io
    sys.path[:0] = [os.path.join(ROOT, 'py_router')]
    from kicad_parser import parse_kicad_pcb

    def vias_by_net(path):
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(path)
        c = {}
        for v in pcb.vias:
            n = pcb.nets[v.net_id].name if v.net_id in pcb.nets else ''
            c[n] = c.get(n, 0) + 1
        return c
    vb = vias_by_net(out)
    lane, flat, op = spec['lane_nets'], spec['flat_nets'], set(opn)
    lv = sum(vb.get(n, 0) for n in lane)
    fr = sum(1 for n in flat if not vb.get(n) and n not in op)
    js = os.path.join(od, name + '_drc.json')
    run(PY + ['py_router/check_drc.py', out, '--quiet', '--escalation', escalation, '--json', js], os.path.join(od, name + '_drc.log'))
    try:
        dj = json.load(open(js))
        drc = int(dj['violations'])
        # (of them, the clearances: the rest are sizes -- the route's own disclosed descents below the board's minimums)
        dclr = sum(v for k, v in (dj.get('by_type') or {}).items() if k not in SIZE_DRC)
    except (OSError, ValueError, KeyError, TypeError):
        drc = dclr = '?'
    s = f' lanev {lv:>3} min {spec["min_vias"]:>2} above {lv - spec["min_vias"]:>3} flat {fr:>2}/{len(flat):<2} drc {drc} (clr {dclr})'
    if fanned:
        vf, vr = vias_by_net(fan), vias_by_net(raw)
        s += f' dive {sum(1 for n in lane if vf.get(n, 0) > vr.get(n, 0)):>2}/{len(lane)}'
    return s


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('arm', choices=['nofan', 'vfan', 'lattice', 'stubs', 'mlattice', 'witness'])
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
    ptot = [0] * 8          # (planned benches: lane vias, min_vias, flat routed, flat, drc, its clearances, dived, lanes)
    npl = 0
    for r in rows:
        print(r, flush=True)
        m = re.search(r'open\s+(\d+) .*vias\s+(\d+) narrowed\s+(\d+)', r)
        if m:
            tot = [t + int(v) for t, v in zip(tot, m.groups())]
        m = re.search(r'lanev\s+(\d+) min\s+(\d+) above\s+-?\d+ flat\s+(\d+)/(\d+)\s+drc (\d+) \(clr (\d+)\)(?: dive\s+(\d+)/(\d+))?', r)
        if m:
            npl += 1
            ptot = [t + int(v or 0) for t, v in zip(ptot, m.groups())]
    print(f'{a.arm}: {len(rows)} benches, open {tot[0]}, vias {tot[1]}, narrowings {tot[2]} -> {od}', flush=True)
    if npl:
        print(f'{a.arm}: {npl} planned benches, lane vias {ptot[0]}, min_vias {ptot[1]}, above {ptot[0] - ptot[1]}, '
              f'flat share {ptot[2]}/{ptot[3]} = {100 * ptot[2] / max(1, ptot[3]):.0f}%, drc {ptot[4]} (clearances {ptot[5]})'
              + (f', lanes dived at the fan-out {ptot[6]}/{ptot[7]} = {100 * ptot[6] / max(1, ptot[7]):.0f}%' if ptot[7] else ''), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
