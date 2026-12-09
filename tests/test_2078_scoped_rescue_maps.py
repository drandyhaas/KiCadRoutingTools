#!/usr/bin/env python3
"""Board-wide rescue maps derive from a shared base on a board with scoped
.kicad_dru clearance rules too, where the derived map is the built one.

`incremental_net_eligible` refused every board with a class/type/net-name
scoped clearance rule, so on such a board the own-requirement retry and the
terminal escalation built the whole board once per failed net and rung. A
scoped stamp is read off the config's install (the routed groups it was made
for), never off the build's net list, so the no-net base prices foreign
copper exactly as a build for one net does. The one thing a stamp can WRITE
is the install's held-up record of a relaxing rule, per obstacle stamped --
and a base stamps the net's own copper, which a build for that net skips. So
a board is derived only where no stamp can hold
(`ScopedClearanceInstall.stamps_never_hold`).

Checks (a synthetic two-layer board, a row of nets with pads, tracks, vias):
  1. tightening rule: every derived map equals a fresh full build for its
     net, cell for cell, at two copper epochs, with KICAD_NET_MAP_VERIFY=1;
  2. one whole-board build serves every failed net at the first epoch and
     none at the second;
  3. installs made per net (the own-requirement retry's) share a base when
     their routed groups are equal, and do not when they differ;
  4. relaxing rule (a stamp can hold): never derived, and the install's
     held-up record after a rescue map is the one a full build leaves.

    python3 tests/test_2078_scoped_rescue_maps.py
"""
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
from kicad_dru import ScopedClearanceInstall, install_track_clearances  # noqa: E402
from kicad_parser import BoardInfo, Net  # noqa: E402
from pcb_modification import bump_copper_epoch  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402
from synth import make_pad, make_pcb, make_seg, make_via  # noqa: E402

LAYERS = ['F.Cu', 'B.Cu']
N = 8
fails = []

TIGHT = ('(rule "fast from quiet" (constraint clearance (min 0.6mm)) '
         "(condition \"(A.NetName == '/N1' || A.NetName == '/N2') "
         "&& (B.NetName == '/N5' || B.NetName == '/N6')\"))")
# The second rule only gives /N6 a rule signature of its own, so the pads of
# the net check 4 rescues are an obstacle group no other net's pads are in.
RELAX = ('(rule "close pads" (constraint clearance (min 0.05mm)) '
         "(condition \"A.NetName == '/N2' && B.Type == 'Pad'\"))\n"
         '(rule "tag" (constraint clearance (min 0.05mm)) '
         "(condition \"A.NetName == '/N6' && B.NetName == '/N6'\"))")


def ok(name, cond, detail=''):
    print(('PASS: ' if cond else 'FAIL: ') + name + (f'  {detail}' if detail else ''))
    if not cond:
        fails.append(name)


def board(td, dru):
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
    pcb = make_pcb(board_info=bi, nets=nets, pads_by_net=pads_by_net,
                   segments=segs, vias=vias)
    path = os.path.join(td, 'b.kicad_pcb')
    open(path, 'w').write('(kicad_pcb)\n')
    open(os.path.join(td, 'b.kicad_dru'), 'w').write('(version 1)\n' + dru + '\n')
    pcb.source_path = path
    return pcb


def config(pcb, routed, ncl=None):
    cfg = GridRouteConfig(layers=list(LAYERS))
    cfg.set_net_clearances(ncl or {}, routed)
    install_track_clearances(cfg, None, pcb.source_path, pcb, routed_net_ids=routed)
    return cfg


def counting():
    real = obstacle_map.build_base_obstacle_map
    calls = []

    def counted(*a, **kw):
        if kw.get('_only_nets') is None and kw.get('_only_copper') is None:
            calls.append(tuple(a[2]) if len(a) > 2 else ())
        return real(*a, **kw)
    return real, counted, calls


def digest(m):
    return m.content_digest() if hasattr(m, 'content_digest') else None


with tempfile.TemporaryDirectory() as td:
    # 1, 2: the tightening rule, every routed net in the install.
    pcb = board(td, TIGHT)
    cfg = config(pcb, list(range(1, N + 1)))
    ok('0: the scoped channel is installed and binds',
       cfg.scoped_clearance is not None
       and abs(cfg.obstacle_clearance(5) - 0.6) < 1e-9, f'{cfg.scoped_clearance}')
    ok('0: a tightening rule can hold nothing',
       cfg.scoped_clearance.stamps_never_hold(cfg)
       and obstacle_map.incremental_net_eligible(pcb, cfg))
    failed = [2, 4, 6, 8, 1, 5]
    real, counted, calls = counting()
    equal, per_epoch = True, []
    for verify in (False, True):
        pcb = board(td, TIGHT)
        cfg = config(pcb, list(range(1, N + 1)))
        env_knobs.NET_MAP_VERIFY = verify
        obstacle_map.build_base_obstacle_map = counted
        try:
            for epoch_i in range(2):
                if epoch_i:
                    pcb.segments.append(make_seg(3.0, 2.0, 3.0, 12.0, net_id=2))
                    pcb.vias.append(make_via(4.5, 9.0, net_id=3))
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
    ok('1: every derived map equals a fresh build for its net (and under '
       'KICAD_NET_MAP_VERIFY)', equal)
    ok(f'2a: one whole-board build serves {len(failed)} nets', per_epoch[0] == 1,
       f'{per_epoch[0]} builds')
    ok('2b: the next epoch carries the base over', per_epoch[1] == 0,
       f'{per_epoch[1]} builds')

    # 3: one install per net, as the own-requirement retry makes them. Nets
    # 3, 4, 7 and 8 match neither side of the rule: one group, one base. Net
    # 1 is on the rule's A side: a base of its own.
    pcb = board(td, TIGHT)
    run_cfg = config(pcb, list(range(1, N + 1)))
    sc = run_cfg.scoped_clearance
    real, counted, calls = counting()
    obstacle_map.build_base_obstacle_map = counted
    equal = True
    try:
        from dataclasses import replace
        for n in (3, 4, 7, 8, 1):
            c = replace(run_cfg)
            c.set_net_clearances({}, [n])
            c.scoped_clearance = ScopedClearanceInstall(sc.sc, [n], {}, sc.fab_floor)
            got = net_rescue._pristine_rescue_map(pcb, pcb, c, n, {}, ('full',))
            n_calls = len(calls)
            fresh = real(pcb, c, [n], net_clearances={})
            del calls[n_calls:]
            equal = equal and digest(got) is not None and digest(got) == digest(fresh)
    finally:
        obstacle_map.build_base_obstacle_map = real
    ok('3a: per-net installs: every derived map equals a fresh build', equal)
    ok('3b: equal routed groups share a base, a different group has its own',
       len(calls) == 2, f'{len(calls)} whole-board builds for 5 nets')

    # 4: a relaxing rule below a class value can hold, so nothing is derived
    # and the install is left as a full build leaves it.
    ncl = {2: 0.2, 4: 0.5}

    def held_after(use_rescue_map):
        pcb = board(td, RELAX)
        cfg = config(pcb, [2, 4], ncl)
        if use_rescue_map:
            net_rescue._pristine_rescue_map(pcb, pcb, cfg, 6, ncl, ('full',))
        else:
            obstacle_map.build_base_obstacle_map(pcb, cfg, [6], net_clearances=ncl)
        return (cfg.scoped_clearance.stamps_never_hold(cfg),
                obstacle_map.incremental_net_eligible(pcb, cfg),
                set(cfg.scoped_clearance._held))

    pure_r, elig_r, held_r = held_after(True)
    pure_b, elig_b, held_b = held_after(False)
    ok('4a: a relaxing rule can hold, so the board is not derived',
       not pure_r and not elig_r, f'pure={pure_r} eligible={elig_r}')
    ok('4b: the full build did hold a relaxer (the check is not vacuous)',
       bool(held_b), f'{held_b}')
    ok('4c: the held-up record after a rescue map is the full build\'s',
       held_r == held_b, f'{sorted(held_r)} vs {sorted(held_b)}')

print()
if fails:
    print(f'FAILED: {len(fails)} check(s): {fails}')
    sys.exit(1)
print('ALL PASS')
