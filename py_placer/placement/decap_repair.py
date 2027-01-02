"""The intent's decap limits after the anneal: what is still broken, and a
repair that moves the cap (#1382, #1423).

`Model.set_limits` prices `decaps.max_distance_mm` and `max_pin_distance_mm`
per mm past the limit, a soft term: a miss of a tenth of a mm costs less than
the anneal's own noise, so it stops on it, and check_floorplan then grades the
placement with an ERROR the objective had priced. Nothing named the
residual, and nothing mended it.

* `residual(model)` -- every limit term the committed poses leave past its
  limit, as a row naming the rail, the cap, the pin (or chip) and the
  distance reached against the limit. Read the model's own terms, which are
  the grade's pairings measured as the grade measures them.
* `repair(model, movable, legal_at)` -- each broken term's cap (a pin term: the caps that can
  serve the pin, nearest first; a cap term: the cap) goes to the NEAREST legal
  pose, by displacement, that puts the term inside its limit without making any
  other limit term worse. A term no legal pose clears is left where it is and
  reported with the best distance any legal pose reached.
"""

import math
import time
from typing import Callable, Dict, List, Tuple

from .legality import EPS

#: Candidate poses lie on this grid, mm, round the point the limit is measured
#: from -- the step `simple.nearest_legal` walks.
STEP = 0.25
#: A cap term's candidate centre may lie this far (mm) past the limit from the
#: chip's courtyard centre: the cap's own pad reach (a pin term's is exact).
SLACK = 3.0
#: Poses tried and measured per mover before it is given up (legal ones only).
TRIES = 400
#: Candidate poses looked at per mover, legal or not.
LOOKS = 12000
#: A part with at most this many pads may also be tried at the other quarter
#: turns; a bigger one keeps its angle.
TURN_PADS = 3


def _rows_of(model, ls, limits) -> List[Dict]:
    fps = model.pcb.footprints
    out = []
    for i in ls:
        t, (v, pairs) = model.limit_terms[i], limits[i]
        thr = t['most']
        near = min(pairs, key=pairs.get) if pairs else None
        if t['kind'] == 'pin':
            ic = t['anchor']
            pad = fps[ic].pads[t['pad']]
            row = {'kind': 'pin', 'ic': ic, 'pin': str(pad.pad_number),
                   'rail': pad.net_name, 'cap': near}
        else:
            cap = t['anchor']
            from .grouping import is_ground
            rails = sorted({q.net_name for q in fps[cap].pads
                            if q.net_id and not is_ground(q.net_name)})
            row = {'kind': 'decap', 'ic': near, 'pin': None,
                   'rail': '|'.join(rails), 'cap': cap}
        row.update(value=round(v, 3), limit=round(thr, 3), over=round(v - thr, 3), term=i)
        out.append(row)
    return out


def _broken(model, limits) -> List[int]:
    """The limit terms `limits` (`Model.limits`) has past their limit."""
    return [i for i, (t, (v, _p)) in enumerate(zip(model.limit_terms, limits)) if v > t['most'] + EPS]


def residual(model) -> List[Dict]:
    """`[{'kind': 'pin'|'decap', 'ic', 'pin', 'rail', 'cap', 'value', 'limit',
    'over', 'term'}]` for every limit term still past its limit, worst first.
    A pin row's `cap` is the nearest cap that can serve the pin; a cap row's
    `ic` is the nearest chip on its rail."""
    limits = model.limits()
    rows = _rows_of(model, _broken(model, limits), limits)
    return sorted(rows, key=lambda r: (-r['over'], r['term']))


def residual_text(r: Dict) -> str:
    """'U1 pin P12 (/VDD) is 31.65 mm from C20, the nearest decoupling cap
    (limit 8.46 mm)' -- or the cap-to-chip form."""
    if r['kind'] == 'pin':
        return (f"{r['ic']} pin {r['pin']} ({r['rail']}) is {r['value']:.2f} mm from "
                f"{r['cap']}, the nearest decoupling cap (limit {r['limit']:.2f} mm)")
    return (f"{r['cap']} ({r['rail']}) is {r['value']:.2f} mm from {r['ic']}, the chip it "
            f"decouples (limit {r['limit']:.2f} mm)")


def stuck_text(r: Dict) -> str:
    """What the repair found for a row it could not clear: why, in words."""
    w = r.get('would_break')
    if w is not None:
        who = (f"{w['ic']} pin {w['pin']} ({w['rail']})" if w['kind'] == 'pin'
               else f"{w['cap']} ({w['rail']})")
        return (f"; a legal pose inside the limit exists but would put {who} past its "
                f"own limit")
    if r.get('reach') is None:
        return "; no cap on the rail had a legal pose to try"
    return f"; no legal pose of the cap got closer than {r['reach']:.2f} mm"


def _pad_reach(model, ref, net) -> float:
    """How far a pad of `ref` on `net` reaches from its origin, at any turn;
    SLACK when it has none there."""
    from .legality import pad_copper_box
    f = model.pcb.footprints[ref]
    return max((math.hypot(cx - f.x, cy - f.y) + math.hypot(hx, hy)
                for q in f.pads if q.net_id == net
                for cx, cy, hx, hy in [pad_copper_box(q)]), default=SLACK)


def _target(model, i, ref, limits) -> Tuple[Tuple[float, float], float]:
    """`((x, y), reach)`: the point term `i`'s limit is measured from, and how
    far `ref`'s centre can lie from it and still come inside the limit. A pin
    term's reach is exact (centre distance less the pin's half diagonal and the
    cap's pad reach is below the gap), so a pose outside it is never measured."""
    t = model.limit_terms[i]
    thr = t['most']
    if t['kind'] == 'pin':
        pr = model.pin_rect(t['anchor'], t['pad'])
        hd = math.hypot(pr[2] - pr[0], pr[3] - pr[1]) / 2.0
        return (((pr[0] + pr[2]) / 2.0, (pr[1] + pr[3]) / 2.0),
                thr + hd + _pad_reach(model, ref, t['net']) + 1e-3)
    pairs = limits[i][1]
    chip = min(pairs, key=pairs.get) if pairs else t['members'][0]
    x0, y0, x1, y1 = model.state.parts[chip].rect()
    return (((x0 + x1) / 2.0, (y0 + y1) / 2.0),
            thr + SLACK + math.hypot(x1 - x0, y1 - y0) / 2.0)


def _movers(model, i, movable, limits) -> List[str]:
    """The parts whose move can clear term `i`, nearest to the term first."""
    t = model.limit_terms[i]
    if t['kind'] == 'decap':
        return [t['anchor']] if t['anchor'] in movable else []
    pairs = limits[i][1]
    mem = sorted(t['members'], key=lambda m: (pairs.get(m) is None, pairs.get(m) or 0.0, m))
    return [m for m in mem if m in movable]


def _over(model, limits) -> List[float]:
    return [max(0.0, v - t['most']) for t, (v, _p) in zip(model.limit_terms, limits)]


def _try_mover(model, i, ref, legal_at) -> Dict:
    """Move `ref` to the nearest legal pose that clears term `i` and worsens
    no other limit term. Returns {'moved': (from, to) | None, 'best': the
    nearest any legal pose put term `i`, mm, 'blocks': a term a pose inside
    the limit would have put past its own, else None}."""
    st = model.state
    p = st.parts[ref]
    was = (p.x, p.y, p.rot)
    limits = model.limits()
    (tx, ty), reach = _target(model, i, ref, limits)
    thr = model.limit_terms[i]['most']
    base = _over(model, limits)
    turns = [was[2]]
    if len(model.pcb.footprints[ref].pads) <= TURN_PADS:
        turns += [(was[2] + d) % 360.0 for d in (180.0, 90.0, 270.0)]
    n = int(reach / STEP) + 1
    cand = []
    for a in range(-n, n + 1):
        for b in range(-n, n + 1):
            x, y = tx + a * STEP, ty + b * STEP
            if math.hypot(x - tx, y - ty) <= reach:
                d = math.hypot(x - was[0], y - was[1])
                for k, rot in enumerate(turns):
                    cand.append((d + 0.01 * k, x, y, rot))
    cand.sort()
    best, tried, blocks = None, 0, None
    for _d, x, y, rot in cand[:LOOKS]:
        if (x, y, rot) == was or not legal_at(ref, x, y, rot):
            continue
        st.parts[ref].ensure_rotation(rot)
        st.apply_move(ref, x, y, rot)
        limits = model.limits()
        v = limits[i][0]
        best = v if best is None else min(best, v)
        now = _over(model, limits)
        worse = [j for j in range(len(now)) if j != i and now[j] > base[j] + 1e-9]
        if v <= thr + EPS and not worse:
            return {'moved': (was, (round(x, 4), round(y, 4), rot)), 'best': best,
                    'blocks': None}
        if v <= thr + EPS and blocks is None:
            blocks = worse[0]
        st.parts[ref].ensure_rotation(was[2])
        st.apply_move(ref, *was)
        tried += 1
        if tried >= TRIES:
            break
    return {'moved': None, 'best': best, 'blocks': blocks}


def repair(model, movable, legal_at: Callable[[str, float, float, float], bool],
           seats=frozenset(), rounds: int = 3) -> Dict:
    """Mend the limit terms the committed poses leave broken. `movable` are
    the refs that may move (a part seated on an edge never does);
    `legal_at(ref, x, y, rot)` is the full legality of a candidate pose, asked
    before the part is moved. Returns {'moved': [{'ref', 'from', 'to', 'mm', 'rail'}], 'before':
    N broken, 'after': N broken, 'seconds', 'stuck': [residual rows, each with 'reach':
    the nearest distance any legal pose got (None: none was legal) and
    'would_break': the other limit term a pose inside the limit would have put
    past its own (None: no such pose)]}.
"""
    t0 = time.time()
    movable = set(movable) - set(seats)
    before = _broken(model, model.limits())
    moved, last_best, last_block = [], {}, {}
    for _ in range(rounds):
        limits = model.limits()
        bt = _broken(model, limits)
        if not bt:
            break
        progress = False
        over = _over(model, limits)
        for i in sorted(bt, key=lambda j: -over[j]):
            limits = model.limits()
            if i not in _broken(model, limits):
                continue            # an earlier move cleared it too
            for ref in _movers(model, i, movable, limits)[:3]:
                got = _try_mover(model, i, ref, legal_at)
                if got['best'] is not None:
                    last_best[i] = min(last_best.get(i, got['best']), got['best'])
                if got['blocks'] is not None:
                    last_block.setdefault(i, got['blocks'])
                if got['moved']:
                    a, b = got['moved']
                    moved.append({'ref': ref, 'from': [round(v, 4) for v in a],
                                  'to': list(b), 'mm': round(math.hypot(b[0] - a[0], b[1] - a[1]), 3),
                                  'rail': _rows_of(model, [i], limits)[0]['rail']})
                    progress = True
                    break
        if not progress:
            break
    limits = model.limits()
    after = _broken(model, limits)
    stuck = []
    for r in _rows_of(model, after, limits):
        r['reach'] = None if r['term'] not in last_best else round(last_best[r['term']], 3)
        j = last_block.get(r['term'])
        r['would_break'] = None
        if j is not None:
            o = _rows_of(model, [j], limits)[0]
            r['would_break'] = {k: o[k] for k in ('kind', 'ic', 'pin', 'rail', 'cap')}
        stuck.append(r)
    return {'moved': moved, 'before': len(before), 'after': len(after), 'stuck': stuck,
            'seconds': round(time.time() - t0, 2)}
