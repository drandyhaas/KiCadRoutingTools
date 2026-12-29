#!/usr/bin/env python3
"""The bus step's shipped project keeps a net class it routed at (route_bus.shipped_rules).

  python3 tests/test_bus_step_shipped_classes.py

The bus step lays every lane at one clearance, and its shipped project lowers a net class above what it laid to
what it laid (the clamp only ever lowers). So autoroute --board-rules, which promises every class at its own, runs
it at the widest class with a net (autoroute.bus_clearance), and no class is clamped. On a board with a Default
class at 0.2 mm, which an earlier step lowered from 0.4, and a Wide class at 0.4 mm with nets in it, OUT's project
after shipped_rules:

1. run at --clearance-ceiling 0.2: Wide clamped to 0.2 (route.py's ceiling reading);
2. run at --clearance 0.2: the lanes stand closer than Wide asks, so Wide is clamped to 0.2 too;
3. run at --clearance 0.4 (bus_clearance's, with --board-rules): every class kept -- Wide stays 0.4, and Default
   stays 0.2 (the Default class is lowered only, never raised).
And 0. where the board's own Default class is at 0.2, Wide asks more than it and is never lowered (fab_tiers.asks_more).

They pin the behaviour autoroute.bus_clearance relies on (test_autoroute_bus_step tests that), so a change to the
clamp that broke it fails here.

And its design rules' ledger, what the step delivered below the sizes asked for:

4. every track and via the step laid, on whatever net -- a supply net's finer via, a pad joined where it stood, a track
   narrower than the escapes' on a net no bus routes, a bus's lane between the escapes' width and the lanes' -- and
   none the board came in with, finer than asked as it may be.
"""
import contextlib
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
from copy_board import copy_board                              # noqa: E402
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


def shipped(td, sizes, lowered=True):
    name = f"{len(os.listdir(td))}.kicad_pcb"
    out, board = os.path.join(td, 'out_' + name), os.path.join(td, 'in_' + name)
    shutil.copy(BOARD, out)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        copy_board(BOARD, board)
        if lowered:
            pro = board[:-len('.kicad_pcb')] + '.kicad_pro'
            with open(pro, encoding='utf-8') as f:
                doc = json.load(f)
            doc.setdefault('kicad_routing_tools', {})['ordinary_clearance'] = 0.4
            with open(pro, 'w', encoding='utf-8') as f:
                json.dump(doc, f)
        rr = rb.resolve_rules(board, log=lambda *a, **k: None, **sizes)
        rb.shipped_rules(out, board, [], rr, log=lambda *a, **k: None)
    return classes(out)


def main():
    evidence(BOARD, 'fixture board')
    want_in = {'Default': 0.2, 'Wide': 0.4}
    got_in = classes(BOARD)
    if got_in != want_in:
        raise SystemExit(f'BROKEN TEST: the fixture declares {got_in}, not {want_in}')
    with tempfile.TemporaryDirectory() as td:
        got = [shipped(td, s, lowered=False) for s in (dict(clearance_ceiling=0.1), dict(clearance=0.1))]
        check(got == [{'Default': 0.1, 'Wide': 0.4}] * 2, f'0: a class that asks more than the board\'s ordinary nets is kept: {got}')
        got = shipped(td, dict(clearance_ceiling=0.2))
        check(got == {'Default': 0.2, 'Wide': 0.2}, f'1: a ceiling of 0.2 clamps Wide to it: {got}')
        got = shipped(td, dict(clearance=0.2))
        check(got == {'Default': 0.2, 'Wide': 0.2}, f'2: --clearance 0.2, below Wide: Wide clamped: {got}')
        got = shipped(td, dict(clearance=0.4))
        check(got == {'Default': 0.2, 'Wide': 0.4}, f'3: --clearance 0.4, every class kept: {got}')
        # 4: the design rules' ledger names every finer piece the step laid, on whatever net, and none it found there
        out, came = os.path.join(td, 'laid.kicad_pcb'), os.path.join(td, 'came.kicad_pcb')
        via = lambda x, nid, size, drill: dict(x=x, y=100.0, size=size, drill=drill, layers=['F.Cu', 'B.Cu'], net_id=nid)
        run = lambda y, nid, width: dict(start=(100.0, y), end=(104.0, y), width=width, layer='F.Cu', net_id=nid)
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            copy_board(BOARD, came)
            pcb = rb.parse_kicad_pcb_quiet(BOARD)
            nid = {n.name: i for i, n in pcb.nets.items() if n.name}
            others = [n for n in sorted(nid) if n != 'GND' and pcb.nets[nid[n]].pads][:2]
            if 'GND' not in nid or len(others) < 2:
                raise SystemExit(f'BROKEN TEST: the fixture has not the nets asked for: {sorted(nid)[:8]}')
            bus, other = others
            # (what the board came in with, finer than asked: two vias and a track)
            field_ties.relay(came, [run(110.0, nid['GND'], 0.12)], [via(x, nid['GND'], 0.4, 0.2) for x in (100.0, 104.0)])
            copy_board(came, out)
            field_ties.relay(out, [run(120.0, nid[other], 0.1), run(121.0, nid[other], 0.2), run(122.0, nid[bus], 0.25),
                                   run(123.0, nid[bus], 0.3)], [via(108.0, nid['GND'], 0.25, 0.15)])
            rr = rb.resolve_rules(BOARD, log=lambda *a, **k: None, clearance_ceiling=0.2, track_width=0.3,
                                  fanout_track_width=0.2, via_size=0.5, via_drill=0.3)
            said = rb.shipped_rules(out, came, [bus], rr, lambda *a, **k: None)
        now = rb.parse_kicad_pcb_quiet(out)
        own = [v for v in now.vias if v.net_id in now.nets and now.nets[v.net_id].name == 'GND']
        if len(own) != 3:
            raise SystemExit(f'BROKEN TEST: GND should have three vias on the board handed on, not {len(own)}')
        rows = sorted((r['net_name'], r['kind'], r['delivered'], r['count']) for r in (said or {}).get('narrowed') or ())
        want = sorted([('GND', 'hole_size', 0.15, 1), ('GND', 'via_diameter', 0.25, 1), (other, 'track_width', 0.1, 1),
                       (bus, 'track_width', 0.25, 1)])
        check(rows == want, f'4: the ledger names what the step laid finer, on whatever net, and nothing it found: {rows}'
              + ('' if rows == want else f' -- not {want}'))
    print('bus step shipped classes: ' + ('FAIL' if fails else 'PASS'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
