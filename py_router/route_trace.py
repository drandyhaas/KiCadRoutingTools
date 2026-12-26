"""Route trace (KICAD_ROUTE_TRACE=1): every track and via as the router lays,
rips and restores it, in order -- what `route_movie.py` animates (#482).

Every commit in the engine goes through `add_route_to_pcb_data` and every rip
through `remove_route_from_pcb_data` (pcb_modification.py); a restore re-enters
through the add, labelled 'restore'. Each call records one event here.
`batch_route` and `batch_route_diff_pairs` attach the recorder after parsing
and write `<output>_routetrace.json` at the end. A call that writes no board
(the GUI, an internal reconnect pass) records nothing.

Off unless the variable is set. Recording never changes copper, and a failure
here never stops a route. Copper that reaches the board some other way (the
plane finalize, the end-of-run clean-ups) is not in the trace: the movie
squares each step with the board that step wrote.

File: {'layers': [...], 'board_bounds': [...], 'events': [{'seq', 'event'
('plan' | 'route' | 'restore' | 'rip'; 'plan': as the run's one plan of its
nets has it, plan_together), 'net', 'net_name', 'pads' (a supply's pads whose
vias the plan gave them: this event), 'add_s' | 'del_s': [[x1, y1, x2, y2,
width, layer index]], 'add_v' | 'del_v': [[x, y, size, drill, first layer
index, last layer index]]}], 'plan': HOW THAT PLAN CAME ABOUT, before the
first event (plan_watch) -- {'who': [[net id, name, 1 a supply pad's via | 0 a
net] of each route the plan looks for], 'moments': [{'what', its counts,
'ways': [[index in 'who', [leg, ...]] of each route that changed since the
moment before], 'on': [index in 'who' of each on another's ground]}]}, a leg
the corners [x, y, layer index] of its way: empty where it was taken up}.
"""
from __future__ import annotations

import json
import os


def enabled() -> bool:
    return os.environ.get('KICAD_ROUTE_TRACE', '') in ('1', 'true', 'on')


def attach(pcb_data, output_file) -> None:
    """Start recording on `pcb_data` when the variable is set and the run
    writes a board."""
    if enabled() and output_file and getattr(pcb_data, '_route_trace', None) is None:
        try:
            pcb_data._route_trace = {'layers': list(pcb_data.board_info.copper_layers),
                                     'events': []}
        except Exception:
            pass


def seg_row(s, li):
    return [round(s.start_x, 4), round(s.start_y, 4), round(s.end_x, 4),
            round(s.end_y, 4), round(s.width, 4), li.get(s.layer, 0)]


def via_row(v, li, last):
    ls = getattr(v, 'layers', None) or []
    return [round(v.x, 4), round(v.y, 4), round(v.size, 4), round(v.drill, 4),
            li.get(ls[0], 0) if ls else 0, li.get(ls[-1], last) if ls else last]


def plan_watch(pcb_data) -> None:
    """Start recording how the run's plan of its nets comes about, when the
    variable is set. plan_together tells `pcb_data._plan_watch` each moment of
    it -- a round, a route placed, what is kept -- until `plan_told`; `dump`
    writes them."""
    if enabled():
        pcb_data._plan_trace = {'who': [], 'moments': []}
        pcb_data._plan_watch = _PlanWatch(pcb_data)


def plan_told(pcb_data) -> None:
    """The plan is made: a plan made again later (for a net left open) is not
    the run's plan, and not recorded."""
    pcb_data._plan_watch = None


class _PlanWatch:
    """What the plan is told to: each moment, the ways that changed since the
    moment before."""

    def __init__(self, pcb_data):
        self.out, self.last = pcb_data._plan_trace, []
        self.li = {n: i for i, n in enumerate(pcb_data.board_info.copper_layers)}

    def __call__(self, what, starts, legs_of, on=(), **said):
        """`starts`: the plan's routes (their 'nid', 'name', 'tap', 'path', and
        'first': a supply's way before its turn). `legs_of` ({index: path}) ->
        {index: legs}, a leg the corners [x, y, layer name] of its way. `on`:
        the routes on another's ground."""
        try:
            changed = {}
            for k, s in enumerate(starts):
                if k == len(self.last):
                    self.out['who'].append([int(s['nid']), s['name'], int(bool(s.get('tap')))])
                    self.last.append(None)
                path = s.get('path') or s.get('first')
                if path is not self.last[k] and path != self.last[k]:
                    changed[k] = self.last[k] = path
            legs = legs_of({k: p for k, p in changed.items() if p})
            its = {id(s) for s in on}
            self.out['moments'].append(dict(
                said, what=what, of=len(starts), on=[k for k, s in enumerate(starts) if id(s) in its],
                ways=[[k, [[[round(x, 3), round(y, 3), self.li.get(la, 0)] for x, y, la in leg] for leg in legs.get(k, ())]]
                      for k in changed]))
        except Exception:
            pass


def record(pcb_data, segments, vias, result, event) -> None:
    """One event: `segments`/`vias` added ('route', 'restore') or removed
    ('rip')."""
    tr = getattr(pcb_data, '_route_trace', None)
    if tr is None or not (segments or vias):
        return
    try:
        li = {n: i for i, n in enumerate(tr['layers'])}
        key = 'del' if event == 'rip' else 'add'
        if event == 'route' and isinstance(result, dict) and result.get('by_plan'):
            event = 'plan'
        ev = {'seq': len(tr['events']) + 1, 'event': event}
        ids = [result.get('net_id')] if isinstance(result, dict) and result.get('net_id') else []
        for s in segments or ():
            if s.net_id not in ids and len(ids) < 2:
                ids.append(s.net_id)
        if ids:
            ev['net'] = int(ids[0])
            ev['net_name'] = ' / '.join(pcb_data.nets[n].name for n in ids if n in pcb_data.nets)
        if isinstance(result, dict) and result.get('pads'):
            ev['pads'] = result['pads']
        if segments:
            ev[key + '_s'] = [seg_row(s, li) for s in segments]
        if vias:
            ev[key + '_v'] = [via_row(v, li, len(li) - 1) for v in vias]
        tr['events'].append(ev)
    except Exception:
        pass


def planned(pcb_data, results) -> None:
    """The copper a run's plan laid by itself before the run's own nets (its
    supply pads' vias, the routes it kept as far as they reach), as one event
    a net."""
    by_net = {}
    for r in results:
        its = lambda n: by_net.setdefault(n, {'net_id': n, 'new_segments': [], 'new_vias': [], 'pads': 0})     # noqa: E731
        for k in ('new_segments', 'new_vias'):
            for o in r.get(k) or ():
                its(o.net_id)[k].append(o)
        if r.get('tap'):
            its(r['net_id'])['pads'] += 1
    for r in by_net.values():
        record(pcb_data, r['new_segments'], r['new_vias'], r, 'plan')


def dump(pcb_data, output_file) -> None:
    """Write `<output>_routetrace.json` when the run recorded an event. A
    nested call writing the same board (the final reconciliation) writes
    first; the outer run's trace replaces it."""
    tr = getattr(pcb_data, '_route_trace', None)
    if tr is None or not output_file or not tr['events']:
        return
    try:
        bounds, plan = pcb_data.board_info.board_bounds, getattr(pcb_data, '_plan_trace', None) or {}
        path = os.path.splitext(output_file)[0] + '_routetrace.json'
        with open(path, 'w') as f:
            json.dump({'layers': tr['layers'], 'board_bounds': list(bounds) if bounds else None,
                       'events': tr['events'], **({'plan': plan} if plan.get('moments') else {})}, f)
        print(f"  Route trace written to {path} ({len(tr['events'])} events)")
    except Exception as e:
        print(f"  route trace not written: {e}")
