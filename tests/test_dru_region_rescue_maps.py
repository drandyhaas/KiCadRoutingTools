#!/usr/bin/env python3
"""Board-wide rescue maps derive from a shared base on a board with a
position-scoped .kicad_dru rule too (a rule area's or a part's courtyard's
clearance / track_width rule), where the derived map is the built one.

`incremental_net_eligible` refused every board whose config carries such a
rule (`config.area_clearance`): the delta builds returned before the rule
regions' stamps were composed, so a derived map would have held the class
values inside a region. On such a board the rescue, the own-requirement
retry and the terminal escalation therefore built the whole board once per
failed net and rung -- every keep-out stamped once outside the regions and
once per region.

A composed stamp is a row filter with fixed masks, so it is additive per
piece of copper like any other: the delta builds now run the regions'
passes over the same copper, and

    map(N) = base - stamps(N's own copper)

holds region by region.

Checks (a synthetic two-layer board, a row of nets with pads, tracks and
vias; a rule area across half of them):
  0. the rule's region is installed and the board is eligible;
  1. a tightening region (0.4 over a run clearance of 0.2) with a
     track_width minimum above the run's width, drawn on one layer:
     every derived map equals a fresh full build for its net, cell for cell,
     at two copper epochs, with KICAD_NET_MAP_VERIFY=1;
  2. one whole-board build serves every failed net at the first epoch and
     none at the second;
  3. the same with a relaxing region (0.15 under 0.2) on every layer.

    python3 tests/test_dru_region_rescue_maps.py
"""
import contextlib
import io
import os
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS)
sys.path.insert(0, TESTS)
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import env_knobs  # noqa: E402
import net_rescue  # noqa: E402
import obstacle_map  # noqa: E402
from kicad_dru import install_layer_clearances  # noqa: E402
from kicad_parser import BoardInfo, Net  # noqa: E402
from pcb_modification import bump_copper_epoch  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from synth import make_pad, make_pcb, make_seg, make_via  # noqa: E402

LAYERS = ['F.Cu', 'B.Cu']
N = 8
fails = []

TIGHT = ('(rule "room" (constraint clearance (min 0.4mm)) '
         '(constraint track_width (min 0.3mm)) '
         "(condition \"A.insideArea('ROOM')\"))")
RELAX = ('(rule "room" (constraint clearance (min 0.15mm)) '
         "(condition \"A.insideArea('ROOM')\"))")


def ok(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


def board(td, dru, area_layers):
    """Nets /N1../N8 in a row, x 1.5 apart; the rule area ROOM covers the
    middle of the board from net 3 to net 6, so copper stands inside it,
    across its edge and clear of it."""
    nets = {i: Net(i, f'/N{i}') for i in range(1, N + 1)}
    pads_by_net, segs, vias = {}, [], []
    for i in range(1, N + 1):
        x = 1.5 * i
        pads_by_net[i] = [make_pad(i, x, 2.0, ref=f'U{i}', num='1'),
                          make_pad(i, x, 12.0, ref=f'U{i}', num='2'),
                          make_pad(i, x + 0.6, 7.0, ref=f'R{i}', num='1',
                                   layers=('B.Cu',))]
        if i % 2:
            segs += [make_seg(x, 2.0, x, 6.0, net_id=i),
                     make_seg(x, 6.0, x, 12.0, net_id=i, layer='B.Cu')]
            vias.append(make_via(x, 6.0, net_id=i))
    bi = BoardInfo(layers={}, board_bounds=(0, 0, 1.5 * N + 3, 14),
                   copper_layers=list(LAYERS))
    bi.keepouts = [{'name': 'ROOM', 'polygon': [(3.8, 4.0), (9.7, 4.0), (9.7, 10.0), (3.8, 10.0)],
                    'holes': [], 'layers': set(area_layers), 'tracks_allowed': True,
                    'vias_allowed': True, 'pads_allowed': True, 'copperpour_allowed': True,
                    'footprints_allowed': True}]
    pcb = make_pcb(board_info=bi, nets=nets, pads_by_net=pads_by_net,
                   segments=segs, vias=vias)
    path = os.path.join(td, 'b.kicad_pcb')
    open(path, 'w').write('(kicad_pcb)\n')
    open(os.path.join(td, 'b.kicad_dru'), 'w').write('(version 1)\n' + dru + '\n')
    pcb.source_path = path
    return pcb


def config(pcb, clearance):
    cfg = GridRouteConfig(layers=list(LAYERS), clearance=clearance, track_width=0.2)
    with contextlib.redirect_stdout(io.StringIO()):
        install_layer_clearances(cfg, None, pcb.source_path, pcb, net_keepouts=True)
    return cfg


def counting():
    real = obstacle_map.build_base_obstacle_map
    calls = []

    def counted(*a, **kw):
        if (kw.get('_only_nets') is None and kw.get('_only_copper') is None
                and kw.get('_area_pass') is None):
            calls.append(tuple(a[2]) if len(a) > 2 else ())
        return real(*a, **kw)
    return real, counted, calls


def digest(m):
    return m.content_digest() if hasattr(m, 'content_digest') else None


def derived(td, tag, dru, area_layers, want, clearance=0.2):
    """Checks 0-2 for one rule at the run clearance ``clearance``:
    ``want(region)`` says the region is the one the case is about."""
    pcb = board(td, dru, area_layers)
    cfg = config(pcb, clearance)
    area = getattr(cfg, 'area_clearance', None)
    regs = area.regions if area is not None else []
    ok(f'{tag} 0: the rule area is a region of the config', len(regs) == 1 and want(regs[0]),
       f'{[(r.area, r.value, getattr(r, "min_width", None), sorted(r.layers)) for r in regs]}')
    ok(f'{tag} 0: and the board is eligible for derived maps',
       obstacle_map.incremental_net_eligible(pcb, cfg))
    failed = [2, 4, 6, 8, 1, 5, 3]
    real, counted, calls = counting()
    equal, per_epoch = True, []
    for verify in (False, True):
        pcb = board(td, dru, area_layers)
        cfg = config(pcb, clearance)
        env_knobs.NET_MAP_VERIFY = verify
        obstacle_map.build_base_obstacle_map = counted
        try:
            for epoch_i in range(2):
                if epoch_i:
                    # copper added inside the area, across its edge and
                    # outside it, and copper taken away
                    pcb.segments.append(make_seg(6.75, 5.0, 6.75, 9.0, net_id=4))
                    pcb.segments.append(make_seg(3.0, 2.0, 3.0, 12.0, net_id=2))
                    pcb.vias.append(make_via(4.5, 9.0, net_id=3))
                    pcb.vias.append(make_via(13.0, 9.0, net_id=8))
                    pcb.segments.pop(0)
                    bump_copper_epoch(pcb)
                before = len(calls)
                for n in failed:
                    got = net_rescue._pristine_rescue_map(pcb, pcb, cfg, n, {}, ('full',))
                    n_calls = len(calls)
                    fresh = real(pcb, cfg, [n], net_clearances={})
                    del calls[n_calls:]
                    if digest(got) is None or digest(got) != digest(fresh):
                        equal = False
                if not verify:
                    per_epoch.append(len(calls) - before)
        except AssertionError as exc:
            equal = False
            print(f'  verify raised: {exc}')
        finally:
            obstacle_map.build_base_obstacle_map = real
            env_knobs.NET_MAP_VERIFY = False
    ok(f'{tag} 1: every derived map equals a fresh build for its net (and under '
       'KICAD_NET_MAP_VERIFY)', equal)
    ok(f'{tag} 2a: one whole-board build serves {len(failed)} nets',
       bool(per_epoch) and per_epoch[0] == 1, f'{per_epoch[:1]} builds')
    ok(f'{tag} 2b: the next epoch carries the base over',
       len(per_epoch) > 1 and per_epoch[1] == 0, f'{per_epoch[1:]} builds')


with tempfile.TemporaryDirectory() as td:
    derived(td, 'tight', TIGHT, ['F.Cu'],
            lambda r: r.tight and r.value == 0.4 and getattr(r, 'min_width', None) == 0.3
            and sorted(r.layers) == ['F.Cu'])
with tempfile.TemporaryDirectory() as td:
    derived(td, 'relaxing', RELAX, LAYERS,
            lambda r: not r.tight and r.value == 0.15 and sorted(r.layers) == sorted(LAYERS))

print()
if fails:
    print(f'FAILED: {len(fails)} check(s): {fails}')
    sys.exit(1)
print('ALL PASS')
