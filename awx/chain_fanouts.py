#!/usr/bin/env python3
"""THE FANOUTS THE CHAIN AFTER THE BUS STEP WOULD RUN ON A BOARD, RUN, AND NOTHING AFTER THEM.

    python3 awx/chain_fanouts.py PRE_BUS BUS OUT.json [--sizes CLR,TRK,VIA,DRILL] [--served REF ...] [--no-escapes] [--only REF ... --others OUT.json]

chain_after_bus's own main -- autoroute's analysis and plan of BUS, the bus step's hand-off read off the two boards,
each part's fanout ladder run and the rung of it kept: the chain's code, none of it copied here -- stopped at its
first step that is not a fanout (the decap step, the pairs, the route). BUS has its summary beside it as
chain_after_bus reads one. What the fanouts did is written to OUT.json:

  {"parts": {REF: {"rung": the rung kept (null: none), "escaped": n, "failed": n,
                   "runs": [{"rung": i, "escaped": n, "failed": n, "grazes": n, "unescaped": [net name]}],
                   "escapes": {net name: {"tracks": [[x1, y1, x2, y2, width, layer]], "vias": [[x, y, size, drill]]}}}},
   "secs": seconds}

`runs`: every rung the ladder ran, in order. `escapes`: the copper the rung kept laid, by net -- the board it wrote
less the board it read: THE GROUND A PART'S ESCAPES TAKE (left out with --no-escapes: the asker reads none).

For a step of the bus step that asks what its own copper costs the chain's fanouts (route_bus._supply_ties): a tie
laid 0.15 mm past the ends of two pads of a small four-sided part took their stub escapes; the chain's fanout kept
its next rung, under-pad vias; no fanout of the part then said where its escapes end, the whole board routed on its
fine grid, and a rail shipped open three steps later -- on a board every measure of the bus step had passed.
`--served`: parts read as the bus step's own whatever copper they carry yet -- mid-run a later group's arrays are
bare, and the chain will find them served.
`--only`: these parts alone are fanned out, round the escapes that the parts before them had in the ask OTHERS (its OUT.json): a tie stood on the ground of one
part, and the other twenty of the board were fanned out once more to learn what that one lost.
"""
KRT_TOOL = {'scope': [], 'kind': 'instrument'}   # a research tool (awx), catalogued, shown at no door
import argparse
import json
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import chain_after_bus as cab  # noqa: E402  (puts the router's modules on the path)

#: The chain's steps that are a fanout's, or come before one (a part moved onto the grid).
FAN_KINDS = ('pose', 'bga', 'qfn')


def lay_the_others(board, only, others):
    """the escapes that the parts before the last of ONLY had in the ask OTHERS, but for those themselves, laid on BOARD in place"""
    import field_ties
    from kicad_parser import parse_kicad_pcb
    with open(others, encoding='utf-8') as f:
        parts = json.load(f)['parts']
    order, ids = list(parts), {n.name: i for i, n in parse_kicad_pcb(board).nets.items()}
    last = max((order.index(r) for r in only if r in order), default=0)
    its = [(ids[nm], e) for r in order[:last] if r not in only for nm, e in parts[r]['escapes'].items() if nm in ids]
    field_ties.relay(board, [dict(start=(x1, y1), end=(x2, y2), width=w, layer=layer, net_id=n) for n, e in its for x1, y1, x2, y2, w, layer in e['tracks']],
                     [dict(x=x, y=y, size=size, drill=drill, layers=['F.Cu', 'B.Cu'], net_id=n) for n, e in its for x, y, size, drill in e['vias']])


class _Done(BaseException):
    """the chain reached its first step after the fanouts"""


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('pre_bus')
    p.add_argument('bus')
    p.add_argument('out_json')
    p.add_argument('--sizes')
    p.add_argument('--served', nargs='*', default=[])
    p.add_argument('--no-escapes', action='store_true')
    p.add_argument('--only', nargs='*', default=[])
    p.add_argument('--others')
    args = p.parse_args(argv)
    t0 = time.time()
    for k, v in cab.CHAIN_ENV.items():
        os.environ.setdefault(k, v)
    import autoroute as ar          # (after the settings, as chain_after_bus reads it)
    if args.only and args.others:
        lay_the_others(args.bus, args.only, args.others)
    runs, said = [], []
    run0, decide0, handoff0, refan0, ladder0 = ar.Chain.run, ar.Chain.decide, ar.bus_handoff, ar.refan_served_pairs, ar.fan_ladder

    def run(self, kind, a, tag, *rest, **kw):
        if kind not in FAN_KINDS:
            raise _Done()
        src = self.cur
        got = run0(self, kind, a, tag, *rest, **kw)
        runs.append(dict(kind=kind, tag=tag, input=src, out=got[0], summary=got[1] or {}))
        return got

    def decide(self, tag, kept, why, **extra):
        said.append(dict(tag=tag, kept=kept, board=extra.get('board')))
        return decide0(self, tag, kept, why, **extra)

    def handoff(before, after, arrays, *more):
        # (whatever more the hand-off takes, passed on as the chain passes it: a wrapper that pins the hand-off's
        # arguments crashes the asks the day the hand-off takes one more)
        h = handoff0(before, after, arrays, *more)
        h['served'] = sorted(set(h['served']) | (set(args.served) & set(arrays)))
        return h
    ar.Chain.run, ar.Chain.decide, ar.bus_handoff = run, decide, handoff
    # (the pairs' balls of an array the bus step served, fanned out again by the chain -- autoroute.refan_served_pairs
    # -- are not asked: that fanout runs on the step's finished board, round its ties, every part held, and keeps
    # the step's own escapes for a pair it cannot escape whole, so no tie costs it a ball; and asked, it would run
    # at every array the step serves, twice in each pass of the ties)
    ar.refan_served_pairs = lambda *a_, **k_: None
    if args.only:
        ar.fan_ladder = lambda ch, fan, *a_, **k_: ladder0(ch, fan, *a_, **k_) if fan['ref'] in args.only else None
    work = os.path.dirname(os.path.abspath(args.out_json))
    try:
        cab.main([args.pre_bus, args.bus, os.path.join(work, 'chain.kicad_pcb')]
                 + (['--sizes', args.sizes] if args.sizes else []))
    except _Done:
        pass
    finally:
        ar.Chain.run, ar.Chain.decide, ar.bus_handoff = run0, decide0, handoff0
        ar.refan_served_pairs, ar.fan_ladder = refan0, ladder0

    parts = {}
    for r in runs:
        m = re.fullmatch(r'fanout_(.+?)(?:_r(\d+))?', r['tag'])
        if r['kind'] == 'pose' or not m:
            continue
        s = r['summary']
        parts.setdefault(m.group(1), dict(rung=None, escaped=0, failed=0, runs=[], escapes={}))['runs'].append(
            dict(rung=int(m.group(2) or 0), escaped=int(s.get('escaped') or 0), failed=int(s.get('failed') or 0),
                 grazes=ar.rung_grazes(s), unescaped=sorted(s.get('unescaped_nets') or ()), out=r['out'],
                 input=r['input']))
    boards = {}

    def copper(path):
        if path not in boards:
            from kicad_parser import parse_kicad_pcb
            import contextlib
            import io
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                b = parse_kicad_pcb(path)
            name = {i: n.name for i, n in b.nets.items()}
            boards[path] = (
                {(name.get(s_.net_id, ''), s_.layer, round(s_.start_x, 4), round(s_.start_y, 4), round(s_.end_x, 4),
                  round(s_.end_y, 4), round(s_.width, 4)) for s_ in b.segments if not getattr(s_, 'graphic', False)},
                {(name.get(v.net_id, ''), round(v.x, 4), round(v.y, 4), round(v.size, 4), round(v.drill, 4)) for v in b.vias})
        return boards[path]
    for d in said:
        m = re.fullmatch(r'fanout_(.+)', d['tag'] or '')
        if not m or m.group(1) not in parts or not d['kept']:
            continue
        part = parts[m.group(1)]
        kept = next((r for r in part['runs'] if r['out'] and r['out'] == d['board']), None)
        if kept is None:
            continue
        part.update(rung=kept['rung'], escaped=kept['escaped'], failed=kept['failed'])
        if args.no_escapes:
            continue
        (s0, v0), (s1, v1) = copper(kept['input']), copper(kept['out'])
        for nm, layer, x1, y1, x2, y2, w in sorted(s1 - s0):
            part['escapes'].setdefault(nm, dict(tracks=[], vias=[]))['tracks'].append([x1, y1, x2, y2, w, layer])
        for nm, *via in sorted(v1 - v0):
            part['escapes'].setdefault(nm, dict(tracks=[], vias=[]))['vias'].append(via)
    for part in parts.values():
        for r in part['runs']:
            r.pop('out', None)
            r.pop('input', None)
    with open(args.out_json, 'w', encoding='utf-8') as f:
        json.dump(dict(parts=parts, secs=round(time.time() - t0, 1)), f, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
