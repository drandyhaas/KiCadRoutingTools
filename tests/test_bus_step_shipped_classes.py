#!/usr/bin/env python3
"""The bus step's shipped project keeps a net class it routed at (route_bus.shipped_rules).

  python3 tests/test_bus_step_shipped_classes.py

The bus step lays every lane at one clearance, and its shipped project lowers a net class above what it laid to
what it laid (the clamp only ever lowers). So autoroute --board-rules, which promises every class at its own, runs
it at the widest class with a net (autoroute.bus_clearance), and no class is clamped. On a board with a Default
class at 0.2 mm and a Wide class at 0.4 mm with nets in it, OUT's project after shipped_rules:

1. run at --clearance-ceiling 0.2: Wide clamped to 0.2 (route.py's ceiling reading);
2. run at --clearance 0.2: the lanes stand closer than Wide asks, so Wide is clamped to 0.2 too;
3. run at --clearance 0.4 (bus_clearance's, with --board-rules): every class kept -- Wide stays 0.4, and Default
   stays 0.2 (the Default class is lowered only, never raised).

It passes on main too, by design: shipped_rules is not changed here. It pins the behaviour autoroute.bus_clearance
relies on (test_autoroute_bus_step tests that change), so a change to the clamp that broke it fails here.
"""
import contextlib
import inspect
import io
import json
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import field_ties  # noqa: E402
import route_bus as rb                                         # noqa: E402
from run_utils import evidence                               # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'flat_hierarchy.kicad_pcb')
fails = []


def check(ok, what):
    print(('PASS: ' if ok else 'FAIL: ') + what)
    if not ok:
        fails.append(what)


def classes(pcb):
    with open(pcb[:-len('.kicad_pcb')] + '.kicad_pro', encoding='utf-8') as f:
        return {c['name']: c.get('clearance') for c in json.load(f)['net_settings']['classes']}


def shipped(td, sizes):
    out = os.path.join(td, f"out_{len(os.listdir(td))}.kicad_pcb")
    shutil.copy(BOARD, out)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        rr = rb.resolve_rules(BOARD, log=lambda *a, **k: None, **sizes)
        rb.shipped_rules(out, BOARD, [], rr, log=lambda *a, **k: None)
    return classes(out)


def main():
    evidence(BOARD, 'fixture board')
    want_in = {'Default': 0.2, 'Wide': 0.4}
    got_in = classes(BOARD)
    if got_in != want_in:
        raise SystemExit(f'BROKEN TEST: the fixture declares {got_in}, not {want_in}')
    with tempfile.TemporaryDirectory() as td:
        got = shipped(td, dict(clearance_ceiling=0.2))
        check(got == {'Default': 0.2, 'Wide': 0.2}, f'1: a ceiling of 0.2 clamps Wide to it: {got}')
        got = shipped(td, dict(clearance=0.2))
        check(got == {'Default': 0.2, 'Wide': 0.2}, f'2: --clearance 0.2, below Wide: Wide clamped: {got}')
        got = shipped(td, dict(clearance=0.4))
        check(got == {'Default': 0.2, 'Wide': 0.4}, f'3: --clearance 0.4, every class kept: {got}')
        # 4: a pad joined where it stood, by a via below the size asked for (_router_step's asked_alone), is in the
        # design rules' ledger with the join's own copper -- not with the vias the board came with on that net
        out = os.path.join(td, 'joined.kicad_pcb')
        shutil.copy(BOARD, out)
        shutil.copy(BOARD[:-len('.kicad_pcb')] + '.kicad_pro', out[:-len('.kicad_pcb')] + '.kicad_pro')
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            rr = rb.resolve_rules(BOARD, log=lambda *a, **k: None, clearance_ceiling=0.2, via_size=5.0, via_drill=2.0)
            pcb = rb.parse_kicad_pcb_quiet(BOARD)
            nid, net = next((i, n.name) for i, n in sorted(pcb.nets.items()) if n.name == 'GND')
            field_ties.relay(out, [], [dict(x=x, y=100.0, size=1.0, drill=0.5, layers=['F.Cu', 'B.Cu'], net_id=nid)
                                       for x in (100.0, 104.0)])        # (the board's own, below 5.0 too)
            join = dict(pad='X1.1', net=net, length=0.0, tracks=[], vias=[[0.25, 0.15]])
            told = {'joins': [join]} if 'joins' in inspect.signature(rb.shipped_rules).parameters else {}
            said = rb.shipped_rules(out, BOARD, [], rr, lambda *a, **k: None, **told)
        now = rb.parse_kicad_pcb_quiet(out)
        own = [v for v in now.vias if v.net_id in now.nets and now.nets[v.net_id].name == net]
        if len(own) != 2:
            raise SystemExit(f'BROKEN TEST: the net should have two vias of its own, not {len(own)}')
        rows = sorted((r['net_name'], r['kind'], r['delivered'], r['count']) for r in (said or {}).get('narrowed') or ())
        check(rows == [(net, 'hole_size', 0.15, 1), (net, 'via_diameter', 0.25, 1)],
              f'4: a join by a finer via in the ledger, its own one via: {rows}')
    print('bus step shipped classes: ' + ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
