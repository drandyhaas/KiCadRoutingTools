#!/usr/bin/env python3
"""After a bus step, the chain fans the balls of an array's differential pairs out again as pairs, so the pair step
couples them (autoroute.refan_served_pairs).

  python3 tests/test_622_served_array_pairs.py

The bus step serves every ball of an array it fans out; a ball of a net it does not route gets a via beside it, from
which the route step goes on. The pair step cannot go on from two such vias: inside the ball field the other balls'
vias leave no room to start a coupled pair, so every pair with its balls inside the field went to the route step
single-ended. On a 4-layer board's 0.8 mm ball array (an 11 x 11 BGA whose outer rows carry 13 LVDS pairs), every
ball given what the bus step gives it -- a stub to a via on the first diagonal site beside it that clears everything
-- and the chain run from there, as awx/chain_after_bus.py runs it (autoroute's run_plan, the bus step's handoff read
off the two boards), up to the pair step:

1. the witness: the pair step, given the array as the bus step left it, couples only some of the pairs and sends
   the others single-ended for want of an escape (no-escape-path, needs-fanout) -- the fixture shows the failure;
2. served_pair_legs names the legs of those pairs, and none of a pair the bus step routes (a leg it handed on);
3. the chain fans the pairs' balls out again (its decision on the array's fanout row, the bus step's vias of
   them taken up), every part held where it stands, and leaves every other ball's copper as it was;
4. the pair step couples the pairs -- all but one, whose leg's ball a neighbouring ground ball's via crowds
   -- and leaves none the chain fanned out again single-ended for want of an escape;
5. a pair the fanout cannot escape whole (a ball dropped, its copper in a violation) keeps the bus step's escapes,
   and the fanout is run again for the rest; copper of a pair away from the array (at another array) stays;
6. a pair both of whose legs the bus step joined from end to end is left out of the re-fan with all its copper, one of
   which it joined a single leg is not.
"""
import contextlib
import glob
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from kicad_parser import parse_kicad_pcb                      # noqa: E402
from kicad_writer import add_tracks_and_vias_to_pcb           # noqa: E402
from check_drc import point_to_pad_distance                  # noqa: E402
from copy_board import copy_board                            # noqa: E402
from run_utils import evidence                               # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'glasgow_revC.kicad_pcb')
VIA, DRILL, PITCH = 0.3, 0.15, 0.8
fails = []


def check(ok, what):
    print(('PASS: ' if ok else 'FAIL: ') + what)
    if not ok:
        fails.append(what)


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return fn(*a, **k)


def segd(px, py, s):
    ax, ay, bx, by = s.start_x, s.start_y, s.end_x, s.end_y
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    t = 0 if l2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy) - s.width / 2


def field(src, out, ref):
    """SRC with every ball of the array REF on a net given the bus step's escape of a ball it does not route: an F.Cu stub to
    a via on the first diagonal site beside it that clears every other ball by the board's 0.1 mm, every other
    part's pad by 0.25 mm (above every class of the board), and every via and track -> {ball net: via site}"""
    pcb = quiet(parse_kicad_pcb, src)
    layers = list(pcb.board_info.copper_layers)
    pads = [q for f in pcb.footprints.values() for q in f.pads if q.pad_type != 'np_thru_hole']
    placed = [(v.x, v.y, v.size / 2, v.net_id) for v in pcb.vias]
    r = VIA / 2

    def clear(x, y, nid, own):
        for q in pads:
            if q is own or abs(q.global_x - x) > 2 or abs(q.global_y - y) > 2:
                continue
            if point_to_pad_distance(x, y, q) - r < (0.1 if q.component_ref == ref else 0.25) - 1e-6:
                return False
        if any(math.hypot(vx - x, vy - y) - vr - r < 0.15 - 1e-6 for vx, vy, vr, _n in placed):
            return False
        return all(s.net_id == nid or segd(x, y, s) - r >= 0.1 - 1e-6 for s in pcb.segments)
    tracks, vias, sites = [], [], {}
    for p in sorted(pcb.footprints[ref].pads, key=lambda p: (p.global_y, p.global_x)):
        if not p.net_id:
            continue
        for dx, dy in ((-1, 1), (1, 1), (-1, -1), (1, -1)):
            x, y = round(p.global_x + dx * PITCH / 2, 4), round(p.global_y + dy * PITCH / 2, 4)
            if clear(x, y, p.net_id, p):
                tracks.append(dict(start=(p.global_x, p.global_y), end=(x, y), width=0.1, layer='F.Cu',
                                   net_id=p.net_id))
                vias.append(dict(x=x, y=y, size=VIA, drill=DRILL, layers=[layers[0], layers[-1]], net_id=p.net_id))
                placed.append((x, y, r, p.net_id))
                sites[p.net_name] = (x, y)
                break
    quiet(add_tracks_and_vias_to_pcb, src, out, tracks, vias)
    return sites


def pair_summary(log_path):
    with open(log_path, encoding='utf-8') as f:
        m = re.findall(r'JSON_SUMMARY: (\{.*\})', f.read())
    return json.loads(m[-1]) if m else None


def base(leg):
    """a pair's name as the pair step reports it: its P leg's, less the suffix"""
    return leg[:-2] if leg[-2:] in ('_P', '_N') else leg[:-1]


def array_pairs(summary, bases):
    """the summary's buckets, each of the pairs of BASES alone"""
    return {k: [b for b in summary.get(k) or () if b in bases]
            for k in ('routed_diff_pairs', 'single_ended_diff_pairs', 'failed_diff_pairs',
                      'uncoupled_diff_pairs', 'partial_diff_pairs')}


def main():
    evidence(BOARD, 'fixture board')
    work = tempfile.mkdtemp(prefix='served_pairs_')
    try:
        pre = os.path.join(work, 'pre.kicad_pcb')
        bus = os.path.join(work, 'bus.kicad_pcb')
        quiet(copy_board, BOARD, pre)
        sys.path.insert(0, os.path.join(ROOT, 'awx'))
        import autoroute as ar
        # (the board's one ball array, and the differential pairs the chain names -- both legs a ball of it)
        a0 = quiet(ar.analyze, pre, True)
        arrays = [r_ for r_, t_, _p in a0['parts'] if t_ == 'bga']
        if len(arrays) != 1:
            raise SystemExit(f'BROKEN TEST: the fixture has {len(arrays)} ball arrays, not the one this test is about')
        ref = arrays[0]
        p0 = quiet(parse_kicad_pcb, pre)
        on_ref = {p.net_name for p in p0.footprints[ref].pads if p.net_name}
        pn = a0['pair_nets']
        pairs = [(pn[i], pn[i + 1]) for i in range(0, len(pn) - 1, 2) if {pn[i], pn[i + 1]} <= on_ref]
        z = sorted(n for pr in pairs for n in pr)
        bases = sorted(base(pr[0]) for pr in pairs)
        if len(p0.footprints[ref].pads) != 121 or len(pairs) != 13:
            raise SystemExit(f'BROKEN TEST: the array is not the 121-ball array with 13 pairs this test is about '
                             f'({len(p0.footprints[ref].pads)} balls, {len(pairs)} pairs)')
        sites = field(pre, bus, ref)
        if not os.path.isfile(bus.replace('.kicad_pcb', '.kicad_pro')):
            shutil.copy(pre.replace('.kicad_pcb', '.kicad_pro'), bus.replace('.kicad_pcb', '.kicad_pro'))
        evidence(bus, 'the served-array fixture')
        pcb = quiet(parse_kicad_pcb, bus)

        def violations(board):
            r_ = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'check_drc.py'), board,
                                 '--clearance', '0.1', '--clearance-margin', '0.1', '--no-size-checks'],
                                capture_output=True, text=True)
            m_ = re.search(r'FOUND (\d+) DRC VIOLATION', r_.stdout)
            if m_ is None and 'NO DRC VIOLATIONS' not in r_.stdout:
                raise SystemExit(f'BROKEN TEST: check_drc said nothing countable on {board}')
            return int(m_.group(1)) if m_ else 0
        n_pre, n_bus = violations(pre), violations(bus)
        if n_bus != n_pre:
            raise SystemExit(f'BROKEN TEST: the fixture adds DRC violations ({n_pre} -> {n_bus}); '
                             f'it is not the clean field the bus step leaves')
        laid = [n for n in z if n in sites]
        print(f'  fixture: {len(sites)} balls of the array given a via beside them, {len(laid)} of the {len(z)} '
              f'pair legs')
        h = quiet(ar.bus_handoff, pre, bus, [ref])
        if h['served'] != [ref]:
            raise SystemExit(f'BROKEN TEST: bus_handoff does not read the array as served: {h["served"]}')

        # 1. the witness: the pair step on the array as the bus step left it
        wit = os.path.join(work, 'witness.kicad_pcb')
        r = subprocess.run([sys.executable, os.path.join(ROOT, 'py_router', 'route_diff.py'), bus, wit,
                            '--nets', *z, '--track-width', '0.1', '--diff-pair-gap', '0.1',
                            '--clearance-ceiling', '0.1', '--via-size', str(VIA), '--via-drill', str(DRILL)],
                           capture_output=True, text=True)
        with open(os.path.join(work, 'witness.log'), 'w') as f:
            f.write(r.stdout + r.stderr)
        ws = pair_summary(os.path.join(work, 'witness.log'))
        if ws is None:
            raise SystemExit('BROKEN TEST: route_diff wrote no JSON_SUMMARY on the fixture')
        wb = array_pairs(ws, bases)
        why = sorted(set((ws.get('single_ended_followup_reasons') or {}).values()))
        check(len(wb['routed_diff_pairs']) < 13 and wb['single_ended_diff_pairs']
              and set(why) & {'no-escape-path', 'needs-fanout'},
              f"witness: from the bus step's vias the pair step couples {len(wb['routed_diff_pairs'])} of {len(pairs)}, "
              f"single-ended {len(wb['single_ended_diff_pairs'])} ({', '.join(why)})")

        # 3-4. the chain from the bus step's board (as chain_after_bus reads it: the pours read off the board, no
        # planes step, no pin alignment), to the pair step
        a = quiet(ar.analyze, bus, True)
        a['planes'], a['moves'] = [], {}
        seen = {}

        def stop(ch, a_, L, costs, effort_factor=2.0, finish=False, rip=(), reroute=(), pairs=None):
            seen['board'], seen['ch'] = ch.cur, ch
            return ch, ch.cur, None
        ar.bus_step = lambda ch, a_: h
        ar.route_passes = stop
        out = os.path.join(work, 'out.kicad_pcb')
        chain = os.path.join(work, 'out.kicad_pcb.autoroute')
        os.makedirs(chain, exist_ok=True)
        quiet(ar.run_plan, bus, out, a, chain)
        ch = seen.get('ch')
        if ch is None:
            raise SystemExit('BROKEN TEST: run_plan never reached the route step')
        row = [d for d in ch.decisions if d.get('tag') == f'fanout_{ref}']
        dec = [d for d in row if 'fanned out again as pairs' in d.get('why', '')]
        took = [d for d in row if "took up the bus step's escapes" in d.get('why', '')]
        check(len(dec) == 1 and dec[0].get('kept') and len(took) == 1 and f'fanout_{ref}' not in ch.skipped,
              f"the chain fans the pairs' balls of the array out again: "
              + (dec[0].get('why', '')[:160] if dec else 'no such decision on its row: '
                 + '; '.join(d.get('why', '')[:80] for d in row) + f" (skipped: {ch.skipped.get(f'fanout_{ref}')})"))
        logs = sorted(glob.glob(os.path.join(chain, f'step*_fanout_{ref}*.log')))
        held = [re.search(r'Holding (\d+) part\(s\) immovable', open(p, encoding='utf-8').read()) for p in logs]
        check(logs and all(m and int(m.group(1)) > 100 for m in held),
              f"every rung of the re-fan holds the parts where they stand "
              f"({', '.join(m.group(1) if m else 'none' for m in held)} part(s) held)")
        fan = next((d.get('board') for d in dec if d.get('board')), None)
        kept_pairs = set()
        if fan:
            pf = quiet(parse_kicad_pcb, fan)
            vias_at = {(round(v.x, 3), round(v.y, 3), pf.nets[v.net_id].name) for v in pf.vias if v.net_id in pf.nets}

            def has(n):
                return n in sites and (round(sites[n][0], 3), round(sites[n][1], 3), n) in vias_at
            other = [n for n in sites if n not in z]
            kept_o = sum(1 for n in other if has(n))
            # (a pair the fanout could not escape whole keeps the bus step's vias, both legs, and is named)
            kept_pairs = {base(p_) for p_, n_ in pairs if has(p_) or has(n_)}
            whole = all(has(p_) == (p_ in sites) and has(n_) == (n_ in sites)
                        for p_, n_ in pairs if base(p_) in kept_pairs)
            named = all(b.split('/')[-1] in dec[0].get('why', '') for b in kept_pairs)
            check(kept_o == len(other) and len(kept_pairs) <= 1 and whole and named,
                  f"every other ball keeps the bus step's via ({kept_o} of {len(other)}); the pairs' are taken up "
                  f"but those the fanout could not escape whole, which keep both and are named "
                  f"({sorted(kept_pairs) or 'none'})")
        pl = sorted(glob.glob(os.path.join(chain, 'step*_diffpairs.log')))
        ps = pair_summary(pl[0]) if pl else None
        if ps is None:
            raise SystemExit('BROKEN TEST: the chain ran no pair step')
        pb = array_pairs(ps, bases)
        rs = ps.get('single_ended_followup_reasons') or {}
        legs_of = {base(p_): (p_, n_) for p_, n_ in pairs}
        no_way = {b for b in pb['single_ended_diff_pairs']
                  if {rs.get(x) for x in legs_of[b]} & {'no-escape-path', 'needs-fanout'}}
        coupled = set(pb['routed_diff_pairs'])
        split = {b: sorted({rs.get(x) for x in legs_of[b]} - {None}) for b in pb['single_ended_diff_pairs']}
        # (all but one: the field's via of a neighbouring ground ball crowds one leg's ball, and the fanout escapes
        # that pair leg by leg, on two layers -- or cannot escape it whole, and it keeps the bus step's vias)
        check(len(coupled) >= 12 and no_way <= kept_pairs,
              f"the pair step couples {len(coupled)} of the 13 pairs, and leaves none the chain fanned out again for "
              f"want of an escape (single-ended: {split or 'none'}; on the bus step's vias: "
              f"{sorted(kept_pairs) or 'none'})")

        missing = [f for f in ('served_pair_legs', 'refan_served_pairs') if not hasattr(ar, f)]
        if missing:
            check(False, f"autoroute has no {', '.join(missing)}: no rule fans a served array's pairs out again")
            raise SystemExit(f'\n{len(fails)} FAILED')

        # 2. served_pair_legs
        legs = ar.served_pair_legs(a, h, ref)
        check(sorted(legs) == z and all((legs[i], legs[i + 1]) in pairs for i in range(0, len(legs), 2)),
              f'served_pair_legs: the {len(z)} legs of the {len(pairs)} pairs on the array, in pairs ({len(legs)})')
        h_bus = dict(h, nets=list(h['nets']) + [pairs[0][1]])
        legs_b = ar.served_pair_legs(a, h_bus, ref)
        check(not set(pairs[0]) & set(legs_b) and len(legs_b) == len(z) - 2,
              'served_pair_legs: a pair one of whose legs the bus step hands on is the bus step\'s')

        # 5. a pair the fanout cannot escape whole keeps the bus step's escapes
        given = []

        # (the first run drops a leg of one pair and lays the copper of another in a violation; the second is clean)
        def ladder(ch_, fan_):
            nets_ = fan_['ladder'][0]
            i = nets_.index('--nets')
            n_ = nets_[i + 1:nets_.index('--layers')]
            given.append(n_)
            lost = [pairs[0][1]] if len(given) == 1 else []      # (bga_fanout's unescaped_nets: names)
            return {'escaped': len(n_) - len(lost), 'failed': len(lost), 'grazes': 1 if len(given) == 1 else 0,
                    'out': fan_['input'], 'rung': 0, 'unescaped': lost, 'off_grid': None}
        ar.fan_ladder = ladder
        # (and copper the bus step laid one of the pairs away from the array -- as at a second array it served, or an
        # earlier array's fanout of it -- is no escape of this array's: it stays)
        far = os.path.join(work, 'bus_far.kicad_pcb')
        z2 = next(i for i, n_ in pcb.nets.items() if n_.name == pairs[2][0])
        quiet(add_tracks_and_vias_to_pcb, bus, far,
              [dict(start=(60.0, 80.0), end=(61.0, 80.0), width=0.1, layer='F.Cu', net_id=z2)],
              [dict(x=61.0, y=80.0, size=VIA, drill=DRILL, layers=[pcb.board_info.copper_layers[0],
                                                                     pcb.board_info.copper_layers[-1]], net_id=z2)])
        shutil.copy(bus.replace('.kicad_pcb', '.kicad_pro'), far.replace('.kicad_pcb', '.kicad_pro'))
        ch2 = quiet(ar.Chain, far, os.path.join(work, 'shrink'), clearance=a['clearance'])
        os.makedirs(ch2.work, exist_ok=True)
        ch2.drc_nets = lambda board: [pairs[1][0], next(n_ for n_ in sorted(on_ref) if n_ not in z)]
        rungs = a.get('size_rungs') or [dict(name='floor', clearance=a['clearance'], track=a['track'])]
        best = quiet(ar.refan_served_pairs, ch2, a, h, ref, 0.8, a['layers'],
                     [str(c) for c in a['layer_costs']], rungs)
        second = list(given[1]) if len(given) > 1 else []
        out_ = {a['globs'].get(n_, n_) for n_ in pairs[0] + pairs[1]}
        check(best is not None and len(given) == 2 and len(second) == len(z) - 4 and not out_ & set(second),
              f'a pair the fanout drops a leg of, or lays in a violation, is left out of the next run '
              f'({len(given)} run(s), {len(second)} legs the second)')
        pz = quiet(parse_kicad_pcb, ch2.cur)
        fp_ = pcb.footprints[ref]
        x0, x1 = min(p.global_x for p in fp_.pads) - 1, max(p.global_x for p in fp_.pads) + 1
        y0, y1 = min(p.global_y for p in fp_.pads) - 1, max(p.global_y for p in fp_.pads) + 1
        zv = {pz.nets[v.net_id].name for v in pz.vias if v.net_id in pz.nets and x0 <= v.x <= x1 and y0 <= v.y <= y1
              and pz.nets[v.net_id].name in z}
        keep = {n_ for n_ in pairs[0] + pairs[1] if n_ in sites}
        check(keep <= zv and not (zv - keep),
              f"those pairs keep the bus step's vias, the others' are taken up ({sorted(zv)})")
        far_kept = (any(v.net_id == z2 and abs(v.x - 61.0) < 1e-3 and abs(v.y - 80.0) < 1e-3 for v in pz.vias)
                    and any(s.net_id == z2 and abs(s.start_x - 60.0) < 1e-3 and abs(s.start_y - 80.0) < 1e-3
                            for s in pz.segments))
        check(far_kept, "a re-fanned pair's copper away from the array stays (its track and via at (61, 80))")

        # 6. a pair joined whole (its pads strung together on F.Cu: only who is joined counts here)
        ids_ = {n_.name: i for i, n_ in pcb.nets.items()}

        def strung(n_):
            ps_ = sorted(pcb.pads_by_net[ids_[n_]], key=lambda p: (p.global_x, p.global_y))
            assert all(p.drill or 'F.Cu' in p.layers for p in ps_), n_
            return [dict(start=(p.global_x, p.global_y), end=(q.global_x, q.global_y), width=0.1, layer='F.Cu', net_id=ids_[n_])
                    for p, q in zip(ps_, ps_[1:])]
        whole_ = os.path.join(work, 'bus_joined.kicad_pcb')
        quiet(add_tracks_and_vias_to_pcb, bus, whole_, strung(pairs[0][0]) + strung(pairs[0][1]) + strung(pairs[1][0]), [])
        shutil.copy(bus.replace('.kicad_pcb', '.kicad_pro'), whole_.replace('.kicad_pcb', '.kicad_pro'))
        given[:] = [None]                       # (the ladder's first run drops a leg: not here)
        ch3 = quiet(ar.Chain, whole_, os.path.join(work, 'joined'), clearance=a['clearance'])
        os.makedirs(ch3.work, exist_ok=True)
        ch3.drc_nets = lambda board: []
        quiet(ar.refan_served_pairs, ch3, a, h, ref, 0.8, a['layers'], [str(c) for c in a['layer_costs']], rungs)
        asked = set(given[1]) if len(given) > 1 else set()
        glob_ = [{a['globs'].get(n_, n_) for n_ in pairs[k]} for k in (0, 1)]
        check(asked and not glob_[0] & asked and glob_[1] <= asked,
              f'a pair joined whole is left out of the re-fan, one with a single leg joined is not ({len(asked)} legs)')
        pw = quiet(parse_kicad_pcb, ch3.cur)
        check(all(sum(s.net_id == ids_[n_] for s in pw.segments) >= len(strung(n_)) for n_ in pairs[0]),
              'and it keeps its copper')
    finally:
        shutil.rmtree(work, ignore_errors=True)
    if fails:
        print(f'\n{len(fails)} FAILED')
        sys.exit(1)
    print('\nALL PASS')


if __name__ == '__main__':
    main()
