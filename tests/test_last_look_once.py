#!/usr/bin/env python3
"""The last look at the tracks (pull_straight.py: no stairs, each end in the middle of its pad or via) is taken once, when nothing is laid after it.

  python3 tests/test_last_look_once.py

On kicad_files/esp_prog, a couple of seconds a route step:

1. route.py BY HAND ends with it: said on the console and in --json-out, no end farther than 0.1 mm off the middle of its pad, none off a via's
   middle, fewer corners outside the pads than the same step leaves without it; KiCad's own check finds no end beside its via, and no net is open
   and no violation there that was not without it, where there is a KiCad here;
2. a CHAIN BY HAND, every step but the last with --defer-audits, as the plan-pcb-routing skill has it: the first step leaves it to a later one,
   the last takes it; the first step's tracks are copper it was given and stay;
3. the AUTOROUTER'S CHAIN: its route steps leave it, its last step (autoroute.pull_straight) takes it. They are marked where the redo manifest
   is taken out of their environment (_child_env), and the mark says to route.py what --defer-audits says;
4. the PLUGIN'S way, the run's results in memory: the same tracks as in the written file; and the nets the run closed nearer than it was asked to
   are told to it (fab_tiers.closed_nearer), without a word of it in the run's own config;
5. where a pad still waits for its copper -- a net the run was not asked for -- the tracks near it keep what room they left it, and the look is
   taken all the same;
6. not with --no-smoothing, nor with KICAD_SMOOTH_ROUTE=0, which says the same;
7. a RECORDED CHAIN replayed (tests/stress/redo_stress_test.py): its last route step takes it, the one before it leaves it, though no --defer-audits
   was recorded;
8. a FINISHED BOARD routed once more stays as it is (but for bits under 0.1 mm within a pad), and a second step by hand for the nets that were left leaves the ends of the first one's
   tracks where they were: the clean-up of such a run does not call the piece to a pad's middle superfluous.
"""
import contextlib
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace as NS

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import evidence, tool, tool_env                           # noqa: E402
from test_pour_last import BAD, N, check, read                           # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'esp_prog.kicad_pcb')
TAKEN, LEFT = 'Last look (end of run)', 'left to a later step of the chain'


def route(src, dst, *flags, env=None):
    js = dst[:-len('kicad_pcb')] + 'json'
    r = subprocess.run([sys.executable, '-X', 'utf8', tool('route.py'), src, dst, '--json-out', js, *flags], capture_output=True, text=True, encoding='utf-8',
                       errors='replace', timeout=900, env=env or {**tool_env(), 'KICAD_CHAIN_STEP': ''})
    if r.returncode or 'Traceback' in r.stdout + r.stderr:
        raise AssertionError('BROKEN TEST: route.py\n' + (r.stdout + r.stderr)[-2000:])
    evidence(dst, 'the routed board')
    return r.stdout + r.stderr, json.load(open(evidence(js, 'its summary'), encoding='utf-8'))


def look(path):
    """(ends of a track that stop in a pad farther than 0.1 mm off its middle, ends beside a via's middle, corners outside of the pads)"""
    from check_drc import point_depth_in_pad
    from connectivity import off_centre_via_ends
    from pull_straight import corners
    pcb = read(path)
    at, pads = {}, []
    segs = [s for s in pcb.segments if s.net_id and not s.graphic]
    for s in segs:
        for q in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
            at.setdefault((s.net_id, s.layer, round(q[0], 3), round(q[1], 3)), []).append(s)
    inside = lambda n, l, x, y: [p for p in pcb.pads_by_net.get(n, ()) if (l in p.layers or '*.Cu' in p.layers) and point_depth_in_pad(x, y, p) > 0]     # noqa: E731
    for (n, l, x, y), its in at.items():
        on = inside(n, l, x, y)
        # (an end on another track of its net is that one's branch, and one in a via's middle is where it belongs)
        from geometry_utils import point_to_segment_distance
        if any(v.net_id == n and math.dist((x, y), (v.x, v.y)) < 2e-3 for v in pcb.vias):
            continue
        # (a track that touches the pad with its other end too, from a via at the pad's edge, is taken nowhere)
        far = max(((its[0].start_x, its[0].start_y), (its[0].end_x, its[0].end_y)), key=lambda q: math.dist(q, (x, y)))
        on = [p for p in on if point_depth_in_pad(*far, p) <= -its[0].width / 2]
        if len(its) == 1 and on and min(math.dist((x, y), (p.global_x, p.global_y)) for p in on) > 0.1 and not any(
                o is not its[0] and o.net_id == n and o.layer == l and point_to_segment_distance(x, y, o.start_x, o.start_y, o.end_x, o.end_y) <= o.width / 2 for o in segs):
            pads.append((pcb.nets[n].name, l, x, y))
    return pads, len(off_centre_via_ends(segs, pcb.vias, pcb.board_info.copper_layers)), corners(
        [s for s in segs if not any(inside(s.net_id, s.layer, *q) for q in ((s.start_x, s.start_y), (s.end_x, s.end_y)))])


def kicad(path):
    """(kinds of violation, nets open) by KiCad, ends beside their via's middle among them, or None"""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli(warn=False)
    if not cli:
        return None
    pro = path[:-len('kicad_pcb')] + 'kicad_pro'
    doc = json.load(open(pro, encoding='utf-8')) if os.path.isfile(pro) else {}
    doc.setdefault('board', {}).setdefault('design_settings', {}).setdefault('rule_severities', {})['track_not_centered_on_via'] = 'error'
    with open(pro, 'w', encoding='utf-8') as f:
        json.dump(doc, f)
    out = path + '.drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--refill-zones', '--severity-error', '--format', 'json', '-o', out, path], capture_output=True)
    if not os.path.isfile(out):
        return None
    d, kinds = json.load(open(out, encoding='utf-8')), {}
    for v in d['violations']:
        # (KiCad calls one overlap of a part's own copper a short in one run and too near in the next)
        t = 'clearance' if v['type'] == 'shorting_items' else v['type']
        kinds[t] = kinds.get(t, 0) + 1
    return kinds, len(d['unconnected_items'])


def tracks(pcb):
    return sorted((pcb.nets[s.net_id].name, s.layer, round(s.width, 4), *sorted(((round(s.start_x, 4), round(s.start_y, 4)), (round(s.end_x, 4), round(s.end_y, 4)))))
                  for s in pcb.segments if s.net_id and not s.graphic)


def main():
    with tempfile.TemporaryDirectory(prefix='last_look_') as td:
        p = lambda n: os.path.join(td, n + '.kicad_pcb')                                                    # noqa: E731
        src = p('board')
        shutil.copy(evidence(BOARD, 'the board'), src)
        with open(src[:-len('kicad_pcb')] + 'kicad_pro', 'w', encoding='utf-8') as f:
            json.dump({'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.25, 'track_width': 0.3, 'via_diameter': 0.5, 'via_drill': 0.3}]},
                       'board': {'design_settings': {'rules': {'min_clearance': 0.1}}}}, f)
        marked = {**tool_env(), 'KICAD_CHAIN_STEP': '1'}
        # ---- 1 (and the same step as one of a chain, for comparison)
        said, doc = route(src, p('hand'))
        plain, _doc = route(src, p('plain'), env=marked)
        check('1. route.py by hand ends with the last look', said.count(TAKEN) == 1 and LEFT not in said and doc.get('last_look', {}).get('ends', 0) > 20, f"{doc.get('last_look')}")
        was, now = look(p('plain')), look(p('hand'))
        check('1. every track ends in the middle of its pad or via', len(was[0]) > 10 and was[1] > 0 and now[:2] == ([], 0), f'{len(was[0])} {was[1]} -> {now[0]} {now[1]}')
        check('1. fewer corners outside the pads', now[2] < was[2], f'{was[2]} -> {now[2]}')
        a, b = kicad(p('plain')), kicad(p('hand'))
        if a is None or b is None:
            print('     (no kicad-cli here: KiCad is not asked)')
        else:
            off = a[0].pop('track_not_centered_on_via', 0), b[0].pop('track_not_centered_on_via', 0)
            check("1. by KiCad: no end beside its via's middle, nothing open, no violation more", off[0] > 0 and off[1] == 0 and a == b, f'{off} {a} {b}')
        # ---- 2
        one, _doc = route(src, p('first'), '--nets', '*', '!GND', '!/EN', '--defer-audits')
        two, doc = route(p('first'), p('second'), '--nets', 'GND', '/EN')
        check('2. the first step of a chain by hand leaves it, the last takes it', LEFT in one and TAKEN not in one and two.count(TAKEN) == 1 and LEFT not in two)
        first = tracks(read(p('first')))
        last = tracks(read(p('second')))
        check("2. the first step's tracks stay as they are", [t for t in first if t[0] not in ('GND', '/EN')] == [t for t in last if t[0] not in ('GND', '/EN')])
        # ---- 3
        import autoroute as AP
        check('3. the autorouter marks its steps where it takes the manifest from them',
              AP._child_env().get('KICAD_CHAIN_STEP') == '1' and 'REDO_MANIFEST' not in AP._child_env())
        work = os.path.join(td, 'work')
        os.makedirs(work)
        ch = AP.Chain(src, work)
        ch.given = src
        with contextlib.redirect_stdout(io.StringIO()):
            out, _s, _m = ch.run('route', ['{IN}', '{OUT}', '--nets', '*'], 'route')
            done, grade = AP.pull_straight(ch, {}, out, ch.grade(out))
        logs = {f: open(os.path.join(work, f), encoding='utf-8', errors='replace').read() for f in os.listdir(work) if f.endswith('.log')}
        steps = {f: (TAKEN in t, LEFT in t, 'Pulled straight:' in t) for f, t in sorted(logs.items())}
        check('3. its route step leaves it, its last step takes it', [v for v in steps.values()] == [(False, True, False), (False, False, True)] and done != out, f'{steps}')
        check('3. the board it ships looks as the one by hand', look(done)[:2] == ([], 0), f'{look(done)}')
        # ---- 4
        from improvement_gate import copper_signature
        from route import _late_last_look
        from routing_config import GridRouteConfig
        config = GridRouteConfig(track_width=0.3, clearance=0.25, via_size=0.5, via_drill=0.3, via_hole_clearance=0.2)
        given = read(src)
        was = copper_signature(given.segments, given.vias, {i: n.name for i, n in given.nets.items()}.get)
        names = {n.name for n in given.nets.values() if n.name}
        written = p('written')
        for e in ('pcb', 'pro'):
            shutil.copy(p('plain')[:-3] + e, written[:-3] + e)
        run = read(written)
        old = {n: dict(c) for n, c in was.items()}
        theirs, mine = {}, []
        from improvement_gate import copper_item_key
        for s in run.segments:
            c, k = old.get(run.nets[s.net_id].name, {}) if s.net_id else {}, copper_item_key(s)
            if s.graphic:
                theirs.setdefault(s.net_id, []).append(s)
            elif c.get(k):
                c[k] -= 1
                theirs.setdefault(s.net_id, []).append(s)
            else:
                mine.append(s)
        vias = {}
        for v in run.vias:
            vias.setdefault(v.net_id, []).append(v)
        rd = {'results': [{'net_id': 0, 'new_segments': mine, 'new_vias': []}]}

        def model(rd):
            by = {n: list(ss) for n, ss in theirs.items()}
            for s in [s for r in rd['results'] for s in r['new_segments']]:
                by.setdefault(s.net_id, []).append(s)
            return by, vias
        import fab_tiers
        import pull_straight as PS
        real, told = PS.pull, []

        def spy(*a, **k):
            told.append((dict(k['config'].closed_nearer), k['config'].plated_hole_clearance))
            return real(*a, **k)
        fab_tiers.reset_ledger()
        some = min(i for i, n in given.nets.items() if n.name == 'GND')
        fab_tiers.note_narrowing(some, 'clearance', 0.25, 0.1, 'a rung')
        PS.pull = spy
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                got = [_late_last_look(read(written), written, False, None, None, was, names, config, src),
                       _late_last_look(run, '', True, rd, model, was, names, config, src)]
        finally:
            PS.pull = real
            fab_tiers.reset_ledger()
        check('4. the nets the run closed nearer are told to it, and the hole clearance of a run that is graded at the declared one',
              told == [({some: 0.1}, 0.2)] * 2 and not config.closed_nearer and not config.plated_hole_clearance, f'{told}')
        ours = [t for ss in model(rd)[0].values() for t in ss]
        check("4. the plugin's way: the same tracks, in the run's results and on its board", got[0] == got[1] and got[0]['ends'] > 20
              and tracks(NS(nets=run.nets, segments=ours)) == tracks(read(written)) == tracks(run), f'{got} {len(ours)} {len(run.segments)}')
        # ---- 5
        said, doc = route(src, p('part'), '--nets', '*', '!/DTR')
        from check_connected import bare_pad_nets
        from pcb_modification import waiting_pad_rooms
        part = read(p('part'))
        rooms = waiting_pad_rooms(part, GridRouteConfig(track_width=0.3, via_size=0.5), 0.25)
        check('5. a net the run was not asked for waits, each pad of it with its room, and the look is taken', said.count(TAKEN) == 1
              and [part.nets[n].name for n in bare_pad_nets(part)] == ['/DTR'] and len(rooms) == len(part.pads_by_net[next(iter(bare_pad_nets(part)))]) and not waiting_pad_rooms(
                  read(p('hand')), GridRouteConfig(), 0.25), f'{[part.nets[n].name for n in bare_pad_nets(part)]} {len(rooms)}')
        # ---- 6
        said, doc = route(src, p('rough'), '--no-smoothing')
        off, _doc = route(src, p('off'), env={**tool_env(), 'KICAD_CHAIN_STEP': '', 'KICAD_SMOOTH_ROUTE': '0'})
        check('6. not with --no-smoothing, nor with KICAD_SMOOTH_ROUTE=0', all(TAKEN not in q and LEFT not in q for q in (said, off)) and 'last_look' not in doc
              and tracks(read(p('off'))) == tracks(read(p('rough'))))
        # ---- 8
        route(p('hand'), p('again'))
        said, _doc = route(p('part'), p('rest'))
        from connectivity import off_centre_via_ends
        long = lambda n: [t for t in tracks(read(p(n))) if math.dist(*t[3:]) >= 0.1]                          # noqa: E731
        check('8. a finished board routed once more stays as it is', long('again') == long('hand') and look(p('again'))[:2] == ([], 0))
        ends = {(n, l, x, y) for n, l, x, y in look(p('rest'))[0]}
        # (a net this second step took up and laid again is its own: where a track is wider than its via, another net can keep its end off the middle)
        rest, anew = read(p('rest')), {'/DTR', *re.findall(r"'([^']+)' \(was blocking", said)}
        beside = [rest.nets[s.net_id].name for s, *_ in off_centre_via_ends([s for s in rest.segments if s.net_id and not s.graphic], rest.vias, rest.board_info.copper_layers)]
        check('8. the ends of an earlier step by hand stay in their middles', look(p('part'))[:2] == ([], 0) and not ends and not set(beside) - anew, f'{ends} {beside} {anew}')
        # ---- 7
        run, again = os.path.join(td, 'run'), os.path.join(td, 'again')
        os.makedirs(run), os.makedirs(again)
        for e in ('pcb', 'pro'):
            shutil.copy(src[:-3] + e, os.path.join(run, 'in.kicad_' + e))
        with open(os.path.join(run, 'redo_commands.sh'), 'w', encoding='utf-8') as f:
            f.write(f'#!/bin/bash\n# cwd={run}\n' + ''.join(f"python3 -u -X utf8 {tool('route.py')} {a}.kicad_pcb {b}.kicad_pcb --nets {n}\n" for a, b, n in (
                ('in', 'one', "'*' '!GND' '!/EN'"), ('one', 'two', 'GND /EN'))))
        r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'tests', 'stress', 'redo_stress_test.py'), os.path.join(run, 'redo_commands.sh'), '--workdir', again],
                           capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=900, env={**tool_env(), 'KICAD_CHAIN_STEP': ''})
        said = r.stdout + r.stderr
        check('7. a recorded chain replayed: once, in its last route step', r.returncode == 0 and said.count(LEFT) == said.count(TAKEN) == 1 and said.index(LEFT) < said.index(TAKEN)
              and os.path.isfile(os.path.join(again, 'two.kicad_pcb')), f'{r.returncode} {said.count(LEFT)} {said.count(TAKEN)} {said[-300:] if r.returncode else ""}')
    print(f'{N[0] - len(BAD)}/{N[0]} checks passed')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
