"""route.py --net-priority GLOB:N: a per-net priority that biases the one
routing flow -- a higher N routes earlier and is ripped later -- without
turning rip-up off or freezing any copper.

  1. parse_net_priorities reads GLOB:N specs (several per string, a colon
     in the net name kept) and refuses a spec without an integer level;
     resolve_net_priorities gives a net the highest level its globs name.
  2. order_by_priority puts higher levels first and keeps the strategy's
     order within a level; with no priorities the order is untouched.
  3. rank_blockers rips a lower-priority blocker first, whatever the
     selection algorithm ranked, keeps the algorithm's order within a
     level and a validator-named blocker first; with no priorities its
     order is the algorithm's.
  4. route.py on a one-layer board where A (left-right) and B (top-bottom)
     cross: whichever net has the higher priority runs straight, the other
     goes round.
  5. A prioritised net is still ripped when it is the only way through: B
     is blocked by A's input copper (A at priority 10), the run rips A,
     routes B and A again, and the board is complete and DRC clean.
  6. autoroute --net-priority hands the specs to every route pass, and
     without it none carries the flag.

    python3 tests/test_net_priority.py
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from blocking_analysis import BlockingInfo, rank_blockers          # noqa: E402
from kicad_parser import parse_kicad_pcb                           # noqa: E402
from net_ordering import (order_by_priority, parse_net_priorities,  # noqa: E402
                          resolve_net_priorities)
from routing_config import GridRouteConfig                         # noqa: E402

FAILS = []
NETS = ['A', 'B']
ID = {n: i + 1 for i, n in enumerate(NETS)}


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  ({detail})" if detail and not ok else ''))
    if not ok:
        FAILS.append(name)


def _units():
    got = parse_net_priorities(['CLK*:10 /USB_*:5', 'a:b:-2'])
    check('1. GLOB:N specs parse, several per string, a colon in the name kept',
          got == [('CLK*', 10), ('/USB_*', 5), ('a:b', -2)], str(got))
    for bad in ('CLK', 'CLK:x', ':3', 'CLK:1.5'):
        try:
            parse_net_priorities([bad])
            ok = False
        except ValueError as e:
            ok = 'NET_GLOB:N' in str(e)
        check(f'...and {bad!r} is refused', ok)

    class _N:
        def __init__(self, name):
            self.name = name

    class _P:
        nets = {0: _N(''), 1: _N('CLK0'), 2: _N('CLK_FAST'), 3: _N('D0')}
    pr = resolve_net_priorities(_P(), ['CLK*:2', 'CLK_F*:7'])
    check('...a net takes the highest level its globs name; unnamed nets none',
          pr == {1: 2, 2: 7}, str(pr))

    nets = [('a', 1), ('b', 2), ('c', 3), ('d', 4), ('e', 5)]
    got = order_by_priority(nets, {4: 3, 2: 3, 5: -1})
    check('2. higher priority first, the strategy order kept within a level',
          [n for n, _ in got] == ['b', 'd', 'a', 'c', 'e'], str(got))
    check('...and untouched without priorities',
          order_by_priority(nets, {}) == nets and order_by_priority(nets, None) == nets)

    def bi(nid, cells, named=False):
        return BlockingInfo(net_id=nid, net_name=str(nid), blocked_count=cells,
                            track_cells=cells, via_cells=0, unique_cells=cells,
                            near_target_cells=0, near_source_cells=0, details='',
                            validator_named=named)
    cfg = GridRouteConfig()
    base = [bi(1, 50), bi(2, 30), bi(3, 10)]
    rank_blockers(base, 'count', config=cfg)
    check('3. no priorities: the algorithm\'s order',
          [x.net_id for x in base] == [1, 2, 3], str([x.net_id for x in base]))
    cfg.net_priorities = {1: 5}
    r = [bi(1, 50), bi(2, 30), bi(3, 10)]
    rank_blockers(r, 'count', config=cfg)
    check('...the prioritised blocker is ripped last, the rest in the '
          'algorithm\'s order', [x.net_id for x in r] == [2, 3, 1],
          str([x.net_id for x in r]))
    r = [bi(1, 50), bi(2, 30), bi(3, 10, named=True)]
    cfg.net_priorities = {3: 9}
    rank_blockers(r, 'count', config=cfg)
    check('...a validator-named blocker still leads',
          [x.net_id for x in r][0] == 3, str([x.net_id for x in r]))


def _fp(ref, x, y, net):
    return (f'  (footprint "TP:TP" (layer "F.Cu") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS") (hide yes))\n'
            f'    (pad "1" smd rect (at 0 0) (size 1 1) '
            f'(layers "F.Cu" "F.Mask") (net {ID[net]} "{net}"))\n  )\n')


def _board(tmp, name, ax, a_copper=False):
    pcb = os.path.join(tmp, name + '.kicad_pcb')
    body = (_fp('TP1', ax[0], 20, 'A') + _fp('TP2', ax[1], 20, 'A')
            + _fp('TP3', 30, 10, 'B') + _fp('TP4', 30, 30, 'B'))
    if a_copper:
        body += (f'  (segment (start {ax[0]} 20) (end {ax[1]} 20) (width 0.2) '
                 f'(layer "F.Cu") (net {ID["A"]}))\n')
    with open(pcb, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "tnp")\n'
                 '  (general (thickness 1.6))\n'
                 '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) '
                 '(44 "Edge.Cuts" user))\n  (net 0 "")\n'
                 + ''.join(f'  (net {ID[n]} "{n}")\n' for n in NETS)
                 + '  (gr_rect (start 0 0) (end 60 40) (stroke (width 0.1) '
                 '(type default)) (layer "Edge.Cuts"))\n' + body + ')\n')
    with open(os.path.join(tmp, name + '.kicad_pro'), 'w', encoding='utf-8') as fh:
        json.dump({'net_settings': {'classes': [
            {'name': 'Default', 'clearance': 0.2, 'track_width': 0.2,
             'via_diameter': 0.6, 'via_drill': 0.3}]},
            'meta': {'filename': name + '.kicad_pro', 'version': 1}}, fh)
    return pcb


def _route(src, out, *flags):
    r = subprocess.run([sys.executable, '-X', 'utf8',
                        os.path.join(ROOT, 'py_router', 'route.py'), src, out,
                        '--nets', '*', '--layers', 'F.Cu', '--track-width', '0.2',
                        '--grid-step', '0.1', '--escalation', 'off',
                        '--board-edge-clearance', '0.5', *flags],
                       capture_output=True, text=True, cwd=ROOT, timeout=600)
    if r.returncode != 0 or not os.path.isfile(out):
        raise AssertionError(f"route.py failed ({r.returncode}):\n"
                             f"{(r.stdout + r.stderr)[-2000:]}")
    return r.stdout + r.stderr


def _segs(path):
    p = parse_kicad_pcb(path)
    out = {}
    for s in p.segments:
        out[p.nets[s.net_id].name] = out.get(p.nets[s.net_id].name, 0) + 1
    return out


def _clean(path):
    rcs = []
    for tool in ('check_drc.py', 'check_connected.py'):
        r = subprocess.run([sys.executable, '-X', 'utf8',
                            os.path.join(ROOT, 'py_router', tool), path],
                           capture_output=True, text=True, cwd=ROOT, timeout=600)
        rcs.append(r.returncode)
    return rcs


def _autoroute():
    sys.path.insert(0, os.path.join(ROOT, 'tests'))
    import autoroute as AP
    from test_1522_autoroute_fab_floor import RecordingChain

    def passes(prio):
        a = dict(layers=['F.Cu', 'B.Cu'], clearance=0.2, track=0.2, via=0.6,
                 drill=0.3, grid=0.1, congested=False, power_nets=[], globs={},
                 size_rungs=[dict(name='floor', clearance=0.2, track=0.2)])
        if prio:
            a['net_priority'] = prio
        ch = RecordingChain()
        ch.grade = lambda board: {'open': 1, 'drc': 0, 'open_nets': ['X']}
        AP.route_passes(ch, a, a['layers'], ['1.0', '1.0'])
        return [args for kind, _t, args in ch.runs if kind == 'route']

    runs = passes(['CLK*:10', 'USB_*:5'])
    check('6. autoroute hands --net-priority to every route pass',
          runs and all(r[r.index('--net-priority') + 1:r.index('--net-priority') + 3]
                       == ['CLK*:10', 'USB_*:5'] for r in runs if '--net-priority' in r)
          and all('--net-priority' in r for r in runs), str(runs))
    check('...and none carries it without the flag',
          all('--net-priority' not in r for r in passes(None)))


def main():
    _units()
    _autoroute()
    tmp = tempfile.mkdtemp(prefix='tnp_')
    try:
        src = _board(tmp, 'cross', (10, 50))
        seen = {}
        for hi in ('A', 'B'):
            out = os.path.join(tmp, f'cross_{hi}.kicad_pcb')
            _route(src, out, '--net-priority', f'{hi}:5')
            seen[hi] = _segs(out)
            lo = 'B' if hi == 'A' else 'A'
            check(f'4. {hi} at priority 5 runs straight, {lo} goes round',
                  seen[hi].get(hi) == 1 and seen[hi].get(lo, 0) > 1, str(seen[hi]))
            check(f'...and the board is complete and DRC clean', _clean(out) == [0, 0])

        src = _board(tmp, 'rip', (1, 59), a_copper=True)
        out = os.path.join(tmp, 'rip_out.kicad_pcb')
        log = _route(src, out, '--net-priority', 'A:10')
        s = _segs(out)
        check('5. A at priority 10 is still ripped when it is the only way through',
              "'A' (was blocking 'B'): rerouted" in log and s.get('B') == 1
              and s.get('A', 0) > 1, str(s))
        check('...and the board is complete and DRC clean', _clean(out) == [0, 0])
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s)")
        return 1
    print("all checks passed")
    return 0


if __name__ == '__main__':
    sys.exit(main())
