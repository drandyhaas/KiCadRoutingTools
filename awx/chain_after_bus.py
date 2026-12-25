#!/usr/bin/env python3
"""The rest of the chain after the bus step, as the bus development runs it: autoroute's chain from its bus step on,
on a board the bus step has already routed, with the bus chain's settings.

    python3 awx/chain_after_bus.py PRE_BUS.kicad_pcb BUS.kicad_pcb OUT.kicad_pcb \\
        [--sizes CLR,TRK,VIA,DRILL] [--grade GRADE.json] [--dry-run] [autoroute options ...]

PRE_BUS is the board the bus step was given, BUS its output (route_bus.py's, with its BUS.bus/summary.json beside it,
or tests/stress/bus_boards.py's bus.kicad_pcb with its bus.bus/summary.json). OUT is written as autoroute writes it
(with OUT.autoroute/ holding every step).

THE SETTINGS (CHAIN_ENV), set before autoroute is read so its route steps run with them too; each is an opt-in of
the shared router, off in a plain autoroute run:
  - KICAD_PLAN_TOGETHER=1, KICAD_PLAN_TAPS=1, KICAD_PLAN_TAPS_CUT=3: the route step plans a run's signal nets
    together, with the vias of the supply pads its routes would strand (docs/configuration.md) -- what reaches a
    supply ball the bus step's locked lanes box in;
  - KICAD_AUTOROUTE_LATER_RIP=1, KICAD_AUTOROUTE_LATER_ITERATIONS=3000000: the route passes after a rung's first may
    rip any copper the earlier passes laid, from a search budget of 3,000,000 iterations (docs/utilities.md);
  - KICAD_RESCUE_TRIES_BY_PARTS=1: the rescue gives a net in k parts 2(k-1) gap tries (docs/rip-up-reroute.md).
One already set in the environment is kept as it is.

What runs is autoroute's own run_plan -- in the frame of the arrays the bus step served (autoroute.field_frame), as
autoroute --bus-step runs it -- with two of its steps read off the boards instead of run:
  - the planes step: the pours are read off BUS, as autoroute's --finish reads them (their nets power nets, an inner
    layer with one a plane the first passes keep off);
  - the bus step: what it handed on is read off PRE_BUS and BUS by autoroute.bus_handoff (the arrays it served, not
    fanned out again; the nets it protected, left out of the fanouts and the pairs). The arrays are the buses' parts
    named in the bus summary.
Everything after it (the fanout of every array the bus step did not serve, the caps, the diff pairs it did not hand
on, the route passes) is autoroute's, unchanged.

--sizes: the chain's sizes (the clearance every step is given as its ceiling, the track, the working via and drill)
in place of autoroute's own, as one size rung; route.py's own escalation narrows a net below them only where it cannot
complete. Without it the sizes are autoroute's, read off PRE_BUS (SIZES), as autoroute --bus-step reads them off its
input: BUS's project has its minimums lowered to the smallest via the bus step drew, for its copper's grade, and stays so.

--grade GRADE.json: OUT graded board-wide when the chain ends -- open nets by check_connected (zone-aware, the KiCad
cross-check off), copper DRC by check_drc at the board's recorded floors (--clearance-margin 0.1), and KiCad's own DRC
after refilling the zones (its unconnected items and the nets they name, its copper violations; skipped, and said,
without kicad-cli) -- with the vias, segments and copper length. KiCad's violations PRE_BUS already carries (a pad
the placement put inside the board's edge rule) are counted apart, kc_preexisting / kc_copper_preexisting, and left
out of kc_copper, as the corpus grader subtracts its input board's. The grade's files go beside GRADE.json.

Any other argument goes to autoroute as given (e.g. --plane-layer-cost 3).
"""
KRT_TOOL = {'scope': [], 'kind': 'actor'}   # a research tool (awx), catalogued, shown at no door
import argparse
import collections
import contextlib
import io
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PY = os.path.join(HERE, '..', 'py_router')
sys.path.insert(0, PY)
import awx_settings  # noqa: E402  (beside this file; it reads nothing as it is imported)

#: The bus chain's settings (the module's text), each an opt-in of the shared router: awx_settings.CHAIN_ENV, the one
#: definition autoroute's own bus-step chain reads too.
CHAIN_ENV = awx_settings.CHAIN_ENV

#: The chain's sizes in autoroute's analysis of a board (autoroute.analyze), each read off the board's own minimums.
SIZES = ('clearance', 'track', 'via', 'drill', 'fine_via', 'fine_drill', 'pair_gap', 'pair_width', 'size_rungs')

#: KiCad DRC types counted as copper violations in the grade.
COPPER = {'clearance', 'shorting_items', 'tracks_crossing', 'track_width', 'via_diameter', 'hole_clearance',
          'hole_to_hole', 'annular_width', 'drill_out_of_range', 'copper_edge_clearance', 'items_not_allowed'}


def bus_summary(bus):
    """the bus step's summary.json beside BUS, or None"""
    return next((p for p in (bus[:-len('.kicad_pcb')] + '.bus/summary.json',
                             os.path.join(os.path.dirname(bus), 'bus.bus', 'summary.json')) if os.path.isfile(p)),
                None)


def _kc_key(v):
    """a KiCad violation's identity across two boards: its type and its items, each by its description and place --
    so one the board's input already carried (an edge connector's pad inside the board's own edge rule) is known
    again on the board routed from it, and one on an item a step moved is not"""
    def at(it):
        q = it.get('pos') or {}
        return (it.get('description', ''), round(float(q.get('x', 0.0)), 3), round(float(q.get('y', 0.0)), 3))
    return v.get('type'), tuple(sorted(at(it) for it in v.get('items') or ()))


def split_preexisting(violations, baseline):
    """(new, pre-existing): a routed board's KiCad violations split by whether its input (`baseline`, the input's
    own) already had each -- counted occurrence by occurrence, as the corpus grader subtracts its baseline"""
    left = collections.Counter(_kc_key(v) for v in baseline)
    new, old = [], []
    for v in violations:
        k = _kc_key(v)
        if left[k] > 0:
            left[k] -= 1
            old.append(v)
        else:
            new.append(v)
    return new, old


def grade(board, out_json, baseline=None):
    """BOARD graded board-wide into OUT_JSON (the module's text) -> the grade. With BASELINE (the board the chain's
    bus step was given), KiCad's violations the baseline already carries are counted apart (kc_preexisting,
    kc_copper_preexisting) and left out of kc_copper -- the corpus grader's baseline subtraction: a pad placed
    inside the board's edge rule is no routing step's"""
    from check_connected import run_connectivity_check
    from kicad_oracle import find_kicad_cli
    from kicad_parser import parse_kicad_pcb
    d = os.path.dirname(os.path.abspath(out_json))
    g = {'board': board}
    with contextlib.redirect_stdout(io.StringIO()):
        issues = run_connectivity_check(board, quiet=True)
    g['open_nets'] = sorted({i['net_name'] for i in issues if i.get('net_name')})
    g['open'] = len(g['open_nets'])
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(PY, 'check_drc.py'), board,
                        '--clearance-margin', '0.1', '--max-print', '40', '--json', os.path.join(d, 'g_drc.json')],
                       capture_output=True, text=True)
    with open(os.path.join(d, 'g_drc.log'), 'w') as f:
        f.write(r.stdout + r.stderr)
    try:
        with open(os.path.join(d, 'g_drc.json')) as f:
            dj = json.load(f)
        g['drc'], g['drc_types'] = dj.get('violations'), dj.get('by_type')
    except (OSError, ValueError) as e:
        g['drc'] = f'? {e}'
    kc = find_kicad_cli(warn=False)
    if kc:
        kj_p = os.path.join(d, 'g_kc.json')
        subprocess.run([kc, 'pcb', 'drc', '--refill-zones', '--severity-error', '--format', 'json',
                        '--output', kj_p, board], capture_output=True)
        try:
            with open(kj_p) as f:
                kj = json.load(f)
            nets = set()
            for u in kj.get('unconnected_items', []):
                for it in u['items']:
                    m = re.search(r'\[([^\]]+)\]', it['description'])
                    if m:
                        nets.add(m.group(1))
                        break
            viol = kj.get('violations', [])
            old = []
            if baseline and os.path.isfile(baseline):
                kb_p = os.path.join(d, 'g_kc_input.json')
                subprocess.run([kc, 'pcb', 'drc', '--refill-zones', '--severity-error', '--format', 'json',
                                '--output', kb_p, baseline], capture_output=True)
                with open(kb_p) as f:
                    viol, old = split_preexisting(viol, json.load(f).get('violations', []))
                g['kc_preexisting'] = len(old)
                g['kc_copper_preexisting'] = dict(collections.Counter(
                    x['type'] for x in old if x['type'] in COPPER))
            v = collections.Counter(x['type'] for x in viol)
            g['kc_unconnected_items'] = len(kj.get('unconnected_items', []))
            g['kc_open_nets'] = sorted(nets)
            g['kc_copper'] = {k: n for k, n in v.items() if k in COPPER}
            g['kc_other'] = {k: n for k, n in v.items() if k not in COPPER}
        except (OSError, ValueError, KeyError) as e:
            g['kc'] = f'? {e}'
    else:
        g['kc'] = 'not run: no kicad-cli found'
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = parse_kicad_pcb(board)
    g['vias'], g['segments'] = len(pcb.vias), len(pcb.segments)
    g['copper_mm'] = round(sum(((s.end_x - s.start_x) ** 2 + (s.end_y - s.start_y) ** 2) ** 0.5
                               for s in pcb.segments), 1)
    with open(out_json, 'w') as f:
        json.dump(g, f, indent=1)
    print(f"CHAIN_AFTER_BUS_GRADE: open {g['open']} {g['open_nets'][:12]} | check_drc {g.get('drc')} | KiCad "
          f"unconnected {g.get('kc_unconnected_items', g.get('kc'))} {g.get('kc_open_nets', [])[:12]} copper "
          f"{g.get('kc_copper')} | vias {g['vias']} copper {g['copper_mm']} mm", flush=True)
    return g


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('pre_bus', help='the board the bus step was given')
    p.add_argument('bus', help="the bus step's output")
    p.add_argument('output', help='the routed board to write')
    p.add_argument('--sizes', help='CLR,TRK,VIA,DRILL: the chain\'s sizes in place of autoroute\'s own')
    p.add_argument('--grade', metavar='GRADE.json', help='grade OUT board-wide into this file')
    p.add_argument('--dry-run', action='store_true', help="autoroute's --dry-run: the plan, nothing run")
    args, rest = p.parse_known_args(argv)
    pre, bus, out = (os.path.abspath(a) for a in (args.pre_bus, args.bus, args.output))
    sizes = [float(x) for x in args.sizes.split(',')] if args.sizes else None
    if sizes is not None and len(sizes) != 4:
        p.error('--sizes takes four numbers: CLR,TRK,VIA,DRILL')
    summ = bus_summary(bus)
    if summ is None:
        p.error(f'no bus summary beside {bus} (BUS.bus/summary.json or bus.bus/summary.json)')

    for k, v in CHAIN_ENV.items():
        os.environ.setdefault(k, v)
    print('CHAIN_AFTER_BUS_ENV: ' + ' '.join(f'{k}={os.environ[k]}' for k in CHAIN_ENV), flush=True)
    import autoroute as ar          # (after the settings: env_knobs reads them as it is imported)

    with open(summ) as f:
        summ_ = json.load(f)
    arrays = sorted({r for b in summ_.get('buses') or [] for r in [b['src']] + str(b['dest']).split('+')})
    h = ar.bus_handoff(pre, bus, arrays, summ_)
    print('CHAIN_AFTER_BUS: ' + json.dumps({'pre_bus': pre, 'bus': bus, 'arrays': arrays, 'served': h['served'],
                                            'protected': len(h['nets']), 'teeth': h['teeth']}), flush=True)
    _analyze = ar.analyze

    def analyze(board, finish=False, plane_cost=ar.PLANE_LAYER_COST, **kw):
        # the board's own pours (finish's reading), and no planes step: they are poured already
        a = _analyze(board, True, plane_cost, **kw)
        print('CHAIN_AFTER_BUS: pours read off the board: ' + ', '.join(f'{n} on {l}' for n, l in a['planes']),
              flush=True)
        a['planes'] = []
        if sizes:
            a['clearance'], a['track'], a['via'], a['drill'] = sizes
            a['size_rungs'] = [dict(name='given', clearance=sizes[0], track=sizes[1])]
            print(f"CHAIN_AFTER_BUS: sizes given: clearance {sizes[0]:g}, track {sizes[1]:g}, via {sizes[2]:g}/"
                  f"{sizes[3]:g} (autoroute's own fine via {a['fine_via']:g}/{a['fine_drill']:g} for fine-pitch "
                  f"escapes)", flush=True)
        else:
            # (...at THE SIZES OF THE BOARD BEFORE THE BUS STEP. Read off the bus step's own, whose minimums are the
            # smallest via it drew, a few vias in pads on a finer rung set the size of every via after them: on five
            # boards 1387 were drilled finer than asked for, and finer than the boards' own minimum)
            with contextlib.redirect_stdout(sys.stderr):
                was = _analyze(pre, True, plane_cost, **kw)
            on_bus = {k: a[k] for k in SIZES if a[k] != was[k]}
            a.update({k: was[k] for k in SIZES})
            print(f"CHAIN_AFTER_BUS: sizes of the board before the bus step: clearance {a['clearance']:g}, track "
                  f"{a['track']:g}, via {a['via']:g}/{a['drill']:g}"
                  + (f" -- not the bus step's own, its minimums lowered to what it drew: "
                     f"{', '.join(f'{k} {v}' for k, v in on_bus.items())}" if on_bus else ''), flush=True)
        # (the frame of the arrays the bus step served, which the chain after it routes in: autoroute.field_frame,
        # at the chain's sizes and the field's own via)
        from kicad_parser import parse_kicad_pcb
        with contextlib.redirect_stdout(sys.stderr):
            fr = ar.field_frame(parse_kicad_pcb(board),
                                ar.field_vias(h['served'], a['via'], a['parts'], a['via'], a['fine_via']),
                                a['track'], a['clearance'])
        if fr:
            a['frame'] = fr
        return a

    def bus_step(ch, a):
        ch.given = pre          # (the lanes on the chain's input are the bus step's, not the user's)
        ch.decide('bus', True, f"the bus step's own board, read off it: it served {', '.join(h['served']) or 'none'}, "
                               f"whose fanouts are skipped; {len(h['nets'])} net(s) handed on protected"
                               + ar.teeth_said(h),
                  served=h['served'], protected=h['nets'], board=bus)
        return h

    ar.analyze, ar.bus_step = analyze, bus_step
    sys.argv = ['autoroute.py', bus, out] + (['--dry-run'] if args.dry_run else []) + rest
    rc = ar.main()
    if args.grade and not args.dry_run and os.path.isfile(out):
        grade(out, os.path.abspath(args.grade), baseline=pre)
    return rc


if __name__ == '__main__':
    sys.exit(main())
