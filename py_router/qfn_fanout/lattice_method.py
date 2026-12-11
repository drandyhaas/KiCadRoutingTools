"""qfn_fanout's LATTICE METHOD (``--method lattice``, or the KICAD_QFN_METHOD=lattice knob; off by default).

The part's lanes are laid on its lattice (awx/qfn_lattice.py's ``lay_part``: every signal pin's lane -- a pin whose net
has a pad on another part; a pin whose net no other part has gets none, and its pad keeps every lane off -- out to a
boundary past its pads, in the order and on the layer its destination asks, the supply pins served), every lane of the part
together -- the step's ``--nets`` is not read, because lanes laid apart block each other. The stub fanout
(``qfn_fanout.stub_fanout``) is the BACKUP, part by part:

  * a part the lattice cannot model (``lattice_array.qfn_geometry`` None: pads at a non-orthogonal angle, pads inside
    the rows on more than one net, no rows) -- the stub fanout, with the step's ``--nets``, as ``--method stubs``;
  * the lattice raises, its own audit of its state fails, or the copper it laid does not clear the board and itself
    (``clearance_refusals``, at KiCad's own epsilon and the net classes) -- that copper is dropped and the stub fanout
    runs, as ``--method stubs``;
  * a lane the lattice leaves with no way out -- the stub fanout for those nets alone, on the board with the lattice's
    copper laid, each net's stubs kept only where they clear the board and the lattice's copper;
  * a via span (``--via-span``) -- the stub fanout: the lattice lays through vias only.

THE CLEARANCE LADDER: the part is laid at the step's sizes (its rungs as the step's policy gives them) and kept where its
copper clears the board at the classes the step leaves (KiCad's pairwise max of the two nets' clearances); else at the
largest net class of the nets whose pad copper reaches the lattice -- the part's own and its neighbours' -- over every
lane, its rungs never below it; else the stub fanout (``fanout_paths``' ``clearance``: step or class).

A part the lattice has laid is RECORDED (the ``qfn_lattice_parts`` record, protected_nets), so a later qfn_fanout step
on it -- a chain fans a part more than once, with other nets -- lays nothing. Its sizes are the step's: clearance
(or the part's net class, the ladder below), track width, via size and drill, the hole-to-hole and board-edge
clearances; where lanes are left with no way it is laid again at each smaller rung the step's escalation policy allows
(``fab_tiers.escalation_rungs``: none under ``off``), the first that leaves none kept, else the fewest.
The step's ``--extension`` is a floor on how far past the pads the lattice's boundary stands (QfnArray's ``extension``
rule). The stub fanout's own settings -- its ``--nets``, ``--grid-step``, ``--escape-method``, ``--allow-via-in-pad``,
``--power-nets``, ``--layer`` -- are not read, and the step says which it was given.

Each part's path is said on a ``QFN_FANOUT_PATH`` line and published in ``LAST_PARTS`` (JSON_SUMMARY
``fanout_paths``): ``lattice``, ``lattice+stubs``, ``stubs`` (with its ``fallback``: unmodelled / error / audit /
clearance / via-span), or ``already-laid``. No step of it is timed out: it ends when the lattice and the stubs end.
"""
import collections
import contextlib
import copy
import inspect
import io
import math
import os
import sys
import time

METHODS = ('stubs', 'lattice')
DEFAULT_METHOD = 'stubs'
SIZE_KEYS = ('clearance', 'track_width', 'via_diameter', 'via_drill')

#: The last run's parts: {ref: {'path', 'why', ...}} -- JSON_SUMMARY ``fanout_paths``.
LAST_PARTS = {}
#: The stub fanout's settings the last lattice run was given and did not read, as '--flag value' strings.
LAST_IGNORED = []
#: The rungs the last run kept: {ref: {'sizes': SIZE_KEYS, 'nets': [lane net names], 'net_ids': [...]}} -- the net
#: class each front declares on those nets at its writeback (declare_rung_classes, and the GUI's
#: result_apply.declare_lattice_rungs_live), instead of lowering the board-wide floors.
LAST_RUNGS = {}
#: The prefix of a rung's net class.
RUNG_CLASS = 'lattice_rung'

_AWX = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'awx')


def resolve_method(method=None):
    """'stubs' or 'lattice': ``method`` when given, else the KICAD_QFN_METHOD knob, else 'stubs'."""
    m = method
    if not m:
        import env_knobs
        m = getattr(env_knobs, 'QFN_METHOD', '') or DEFAULT_METHOD
    m = str(m).strip().lower()
    if m == 'stub':
        m = 'stubs'
    if m not in METHODS:
        raise ValueError(f"qfn_fanout method {method!r}: one of {', '.join(METHODS)}")
    return m


def note_path(ref, path, why, **more):
    """Part ``ref``'s path, into LAST_PARTS."""
    LAST_PARTS[ref] = dict(path=path, why=why, **more)


def _say(ref):
    r = LAST_PARTS.get(ref) or {}
    bits = [r.get('why', '')]
    if r.get('lanes') is not None:
        bits.append(f"lanes {r['lanes']}, out {r.get('out')}, vias {r.get('vias')}"
                    + (f", stubbed {len(r['stubbed'])}" if r.get('stubbed') else '')
                    + (f", still open {len(r['open'])}" if r.get('open') else '')
                    + (f", pairs {r['pairs_together']}/{r['pairs']} as pairs" if r.get('pairs') else '')
                    + (f", escalated to {r['escalated']}" if r.get('escalated') else '')
                    + (f", clearance {r['clearance']}" if r.get('clearance') else ''))
    print(f"QFN_FANOUT_PATH {ref}: {r.get('path')}" + (f" ({r['fallback']})" if r.get('fallback') else '')
          + ' -- ' + '; '.join(b for b in bits if b) + f" [{r.get('secs', 0.0):.1f} s]", flush=True)


def _lattice_modules():
    """awx's qfn_lattice and lattice_array, imported on first use."""
    if _AWX not in sys.path:
        sys.path.append(_AWX)
    import qfn_lattice
    import lattice_array
    return qfn_lattice, lattice_array


def why_not_modelled(fp, tol=0.02):
    """Why ``lattice_array.qfn_geometry`` refuses ``fp``, in a few words (the disclosure only; the refusal is
    qfn_geometry's)."""
    pads = [p for p in fp.pads if p.pad_type != 'np_thru_hole']
    if len(pads) < 6:
        return 'fewer than 6 pads'
    if any(abs(p.rect_rotation or 0.0) > 1e-6 for p in pads):
        return 'pads at a non-orthogonal angle'
    xs, ys = [p.global_x for p in pads], [p.global_y for p in pads]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    faces = collections.Counter()
    inside = []
    for p in pads:
        lx, ly = p.size_x > p.size_y * 1.2, p.size_y > p.size_x * 1.2
        if abs(p.global_x - x0) < tol and lx:
            faces['W'] += 1
        elif abs(p.global_x - x1) < tol and lx:
            faces['E'] += 1
        elif abs(p.global_y - y0) < tol and ly:
            faces['N'] += 1
        elif abs(p.global_y - y1) < tol and ly:
            faces['S'] += 1
        else:
            inside.append(p)
    f2 = [f for f, n in faces.items() if n >= 2]
    if len(f2) < 2 or sum(faces[f] for f in f2) < 6:
        return 'no rows of pads along its faces'
    if len({p.net_id for p in inside if p.net_id}) > 1:
        return f'pads inside the rows on {len({p.net_id for p in inside if p.net_id})} nets'
    return 'a pad between the rows and outside them'


def ignored_settings(footprint, a):
    """The stub fanout's settings the run was given that the lattice does not read, as '--flag value' strings
    (``a``: the stub engine's arguments, bound)."""
    import routing_defaults as RD
    out = []
    if a.get('net_filter'):
        out.append('--nets ' + ' '.join(a['net_filter'])[:120])
    if (a.get('grid_step') or 0) and abs(a['grid_step'] - RD.GRID_STEP) > 1e-9:
        out.append(f"--grid-step {a['grid_step']:g}")
    if a.get('escape_method', 'stub') != 'stub':
        out.append(f"--escape-method {a['escape_method']}")
    if a.get('allow_via_in_pad'):
        out.append('--allow-via-in-pad')
    if a.get('power_nets'):
        out.append('--power-nets ' + ' '.join(a['power_nets'])[:80])
    if a.get('layer') and a['layer'] != footprint.layer:
        out.append(f"--layer {a['layer']}")
    return out


def written_sizes(tracks, vias, track_width, via_size, via_drill):
    """The track width, via size and via drill a step's floor writeback records (``fanout_fix_kwargs``): the step's
    own, or -- where the last run took the lattice -- the smallest its copper was laid at (a pair's legs at their
    class width, a rung an escalation kept). Both fronts call it."""
    if not any(r.get('path', '').startswith('lattice') for r in LAST_PARTS.values()):
        return track_width, via_size, via_drill
    # (a kept rung's lanes are no statement about the board's floors: their net class says what they were laid at)
    rung = {n for r in LAST_RUNGS.values() for n in r.get('net_ids') or ()}
    tracks = [t for t in tracks if t.get('net_id') not in rung]
    vias = [v for v in vias if v.get('net_id') not in rung]
    tw = min([track_width] + [t['width'] for t in tracks if t.get('width')]) if track_width is not None else None
    vs = min([via_size] + [v['size'] for v in vias if v.get('size')]) if via_size is not None else None
    vd = min([via_drill] + [v['drill'] for v in vias if v.get('drill')]) if via_drill is not None else None
    return tw, vs, vd


# --------------------------------------------------------------------------- a kept rung's net class
_REGEX_SPECIAL = set('\\^$.|?*+()[]{}')


def exact_net_pattern(name):
    """a netclass pattern that puts the net `name` alone in its class: its regular-expression reading, every special
    character escaped -- KiCad reads a pattern as a wildcard and as an anchored regular expression
    (design_rules.netclass_pattern_matches reads it the same way)"""
    return ''.join('\\' + ch if ch in _REGEX_SPECIAL else ch for ch in name)


def _prio(c):
    v = (c or {}).get('priority')
    return v if isinstance(v, (int, float)) else 2 ** 31


def plan_rung_classes(classes, members, rungs):
    """THE NET CLASS A KEPT RUNG DECLARES, one per part and source class. `classes` {name: the class's settings as a
    .kicad_pro spells them (clearance, track_width, via_diameter, via_drill, priority, diff_pair_width, ...)} with
    Default; `members` {net: its classes but Default}; `rungs` LAST_RUNGS. Each lane net's class is its own (the
    highest-priority one it is in, else Default) copied with the laid track, via and drill where they are smaller,
    under a priority above every class of the board, so KiCad resolves the net to it. The clearance is lowered to the
    rung's only for a net of no class of its own: a net in a class keeps that class (any membership it has) in every
    reader -- this repo's take the largest of a net's classes, KiCad the highest priority -- so its rung class keeps
    the class's clearance, and the two agree. Returns {'classes': [class dicts], 'patterns': [(pattern, class)],
    'floors': {rule: mm}, 'names': {ref: [class names]}}"""
    nxt = int(min([_prio(c) for n, c in classes.items() if n != 'Default'] + [0])) - 1
    made, pats, names = {}, [], {}
    d0 = classes.get('Default') or {}
    for ref in sorted(rungs):
        sz = rungs[ref]['sizes']
        for net in rungs[ref]['nets']:
            mem = sorted((c for c in members.get(net) or () if c in classes and c != 'Default'),
                         key=lambda c: (_prio(classes[c]), c))
            src = mem[0] if mem else 'Default'
            name = f'{RUNG_CLASS}_{ref}' + ('' if src == 'Default' else f'_{src}')
            if name not in made:
                base = dict(classes.get(src) or d0)
                c = dict(base, name=name, priority=nxt)
                nxt -= 1
                for q in ('track_width', 'via_diameter', 'via_drill'):
                    c[q] = round(min(float(base.get(q, sz[q])), sz[q]), 6)
                c['clearance'] = round(min(float(base.get('clearance', sz['clearance'])), sz['clearance']), 6) \
                    if src == 'Default' else float(base.get('clearance', d0.get('clearance', sz['clearance'])))
                made[name] = c
                names.setdefault(ref, []).append(name)
            pats.append((exact_net_pattern(net), name))
    floors = {}
    if made:
        cs = list(made.values())
        # (KiCad grades a class's clearance only between two nets; the minimums below are the board's own -- it has no
        # class of them -- and its minimum clearance and hole clearance are floors under every class: no higher than
        # the rung classes, or KiCad grades their copper at the board's)
        floors = {'min_clearance': min(c['clearance'] for c in cs), 'min_hole_clearance': min(c['clearance'] for c in cs),
                  'min_track_width': min(c['track_width'] for c in cs),
                  'min_via_diameter': min(c['via_diameter'] for c in cs),
                  'min_through_hole_diameter': min(c['via_drill'] for c in cs),
                  'min_via_annular_width': round(min((c['via_diameter'] - c['via_drill']) / 2 for c in cs), 6)}
    return {'classes': list(made.values()), 'patterns': pats, 'floors': floors, 'names': names}


def declare_rung_classes(pro_path, rungs, verbose=True):
    """The CLI's half of a kept rung (qfn_fanout's main, after the floor writeback): plan_rung_classes on the project
    at `pro_path`, its classes added (one of the same name replaced), each lane net put in its class by a pattern of
    its own, and the Board Setup minimums no higher than the classes. Returns the plan ({} when nothing to declare)."""
    if not rungs or not pro_path or not os.path.isfile(pro_path):
        return {}
    import json
    from design_rules import netclass_pattern_matches
    with open(pro_path, encoding='utf-8') as fh:
        proj = json.load(fh)
    ns = proj.setdefault('net_settings', {})
    meta = ns.setdefault('meta', {})
    if not isinstance(meta.get('version'), int) or meta['version'] < 3:
        # (KiCad reads netclass_patterns from the net settings' version 3 on -- before it, a class lists its nets
        # itself, and a pattern is not read at all (measured, KiCad 10): those lists become patterns of their own nets)
        pl = ns.setdefault('netclass_patterns', [])
        for c in ns.get('classes') or []:
            if isinstance(c, dict):
                for net in c.pop('nets', None) or []:
                    pl.append({'netclass': c.get('name'), 'pattern': exact_net_pattern(net)})
        meta['version'] = 3
    cls_list = [c for c in ns.get('classes') or [] if isinstance(c, dict) and c.get('name')]
    classes = {c['name']: c for c in cls_list}
    pats = [(p.get('pattern'), p.get('netclass')) for p in ns.get('netclass_patterns') or []
            if isinstance(p, dict) and p.get('pattern') and p.get('netclass')]
    assigns = ns.get('netclass_assignments') or {}
    members = {}
    for r in rungs.values():
        for net in r['nets']:
            a = assigns.get(net) or []
            m = list(a) if isinstance(a, list) else [a]
            m += [cn for pat, cn in pats if netclass_pattern_matches(pat, net)]
            members[net] = [c for c in m if c]
    plan = plan_rung_classes(classes, members, rungs)
    if not plan['classes']:
        return {}
    new = {c['name'] for c in plan['classes']}
    ns['classes'] = [c for c in cls_list if c['name'] not in new] + plan['classes']
    ns['netclass_patterns'] = [p for p in ns.get('netclass_patterns') or [] if not (isinstance(p, dict) and p.get('netclass') in new)] \
        + [{'netclass': cn, 'pattern': pat} for pat, cn in plan['patterns']]
    rr = proj.setdefault('board', {}).setdefault('design_settings', {}).setdefault('rules', {})
    for key, val in plan['floors'].items():
        if isinstance(rr.get(key), (int, float)) and rr[key] > val + 1e-9:
            rr[key] = val
    with open(pro_path, 'w', encoding='utf-8') as fh:
        json.dump(proj, fh, indent=2)
    if verbose:
        for c in plan['classes']:
            n_ = sum(1 for _p, cn in plan['patterns'] if cn == c['name'])
            print(f"QFN lattice rung: net class {c['name']} on {n_} net(s) -- clearance {c['clearance']:g}, track "
                  f"{c['track_width']:g}, via {c['via_diameter']:g}/{c['via_drill']:g} (priority {c['priority']})", flush=True)
    return plan


# --------------------------------------------------------------------------- the clearance check
def _boxes(items, reach):
    """{cell: [index]} of 1 mm cells each item's box (grown by ``reach``) touches"""
    grid = collections.defaultdict(list)
    for i, (x0, y0, x1, y1) in enumerate(items):
        for cx in range(int(math.floor(x0 - reach)), int(math.floor(x1 + reach)) + 1):
            for cy in range(int(math.floor(y0 - reach)), int(math.floor(y1 + reach)) + 1):
                grid[(cx, cy)].append(i)
    return grid


def _seg_box(s):
    h = (s.width or 0.0) / 2
    return (min(s.start_x, s.end_x) - h, min(s.start_y, s.end_y) - h, max(s.start_x, s.end_x) + h, max(s.start_y, s.end_y) + h)


def _via_box(v):
    h = v.size / 2
    return (v.x - h, v.y - h, v.x + h, v.y + h)


def _pad_box(p):
    h = max(p.size_x, p.size_y, p.drill or 0.0) / 2 * 1.5
    return (p.global_x - h, p.global_y - h, p.global_x + h, p.global_y + h)


def as_items(tracks, vias):
    """track and via dicts (each via its own `layers`, as both engines write it) as the parser's Segment and Via"""
    from kicad_parser import Segment, Via
    segs = [Segment(start_x=t['start'][0], start_y=t['start'][1], end_x=t['end'][0], end_y=t['end'][1],
                    width=t['width'], layer=t['layer'], net_id=t['net_id']) for t in tracks]
    vs = [Via(x=v['x'], y=v['y'], size=v['size'], drill=v['drill'], layers=list(v['layers']), net_id=v['net_id'])
          for v in vias]
    return segs, vs


def clearance_refusals(pcb_data, tracks, vias, clr, hole_to_hole, edge, limit=4):
    """Why the new copper (track and via dicts) may not be laid, [] where it may: each piece against the board's
    copper of other nets -- tracks, vias, pads, drills --, against every other new piece of another net, the board's
    edge and its keep-out areas; a clearance at ``clr(net a, net b)`` (a pad's own clearance where it is larger), a
    drill at ``hole_to_hole``, the edge at
    ``edge``, each with KiCad's own epsilon and no more (check_drc's measures). At most ``limit`` reasons."""
    import check_drc as CD
    from net_queries import KICAD_DRC_EPSILON_MM as EPS
    layers = list(pcb_data.board_info.copper_layers)
    segs, vs = as_items(tracks, vias)
    if not segs and not vs:
        return []
    out = []
    boxes = [_seg_box(s) for s in segs] + [_via_box(v) for v in vs]
    lo_x, lo_y = min(b[0] for b in boxes) - 2.0, min(b[1] for b in boxes) - 2.0
    hi_x, hi_y = max(b[2] for b in boxes) + 2.0, max(b[3] for b in boxes) + 2.0

    def near(b):
        return not (b[2] < lo_x or b[0] > hi_x or b[3] < lo_y or b[1] > hi_y)
    b_segs = [t for t in pcb_data.segments if near(_seg_box(t))]
    b_vias = [w for w in pcb_data.vias if near(_via_box(w))]
    b_pads = [p for fp in pcb_data.footprints.values() for p in fp.pads if near(_pad_box(p))]
    # (the board's items and the new ones, one table: kind, object, box, new?)
    table = [('s', t, _seg_box(t), False) for t in b_segs] + [('v', w, _via_box(w), False) for w in b_vias] \
        + [('p', p, _pad_box(p), False) for p in b_pads] \
        + [('s', s, _seg_box(s), True) for s in segs] + [('v', v, _via_box(v), True) for v in vs]
    reach = max([clr(0, 0), hole_to_hole] + [v.size for v in vs] + [getattr(p, 'local_clearance', 0.0) or 0.0 for p in b_pads]) + 0.5
    grid = _boxes([r[2] for r in table], reach / 2)

    def margin(c):
        return EPS / c if c > 0 else 0.0

    def check(a, b):
        """why a (new) and b may not stand together, '' where they may"""
        ka, oa, _ba, _na = a
        kb, ob, _bb, nb = b
        net_a = oa.net_id
        net_b = ob.net_id
        if kb == 'p':
            if ob.pad_type == 'np_thru_hole':
                if ka == 'v' and ob.drill and hole_to_hole > 0 and CD.check_pad_drill_via_overlap(ob, oa, hole_to_hole, margin(hole_to_hole))[0]:
                    return f'via of net {net_a} within the hole-to-hole of {ob.component_ref}.{ob.pad_number}'
                return ''
            if ka == 'v' and ob.drill and hole_to_hole > 0 and CD.check_pad_drill_via_overlap(ob, oa, hole_to_hole, margin(hole_to_hole))[0]:
                return f'via of net {net_a} within the hole-to-hole of {ob.component_ref}.{ob.pad_number}'
            if net_b and net_b == net_a:
                return ''
            # (a pad's own clearance above the pair's -- its override, KiCad's max of the two items' -- as check_drc)
            c = max(clr(net_a, net_b), getattr(ob, 'local_clearance', 0.0) or 0.0)
            if ka == 's':
                bad = CD.check_pad_segment_overlap(ob, oa, c, layers, margin(c))[0]
            else:
                bad = CD.check_pad_via_overlap(ob, oa, c, layers, margin(c))[0]
            return f'{"track" if ka == "s" else "via"} of net {net_a} {"on " + oa.layer + " " if ka == "s" else ""}' \
                f'within {c:g} mm of pad {ob.component_ref}.{ob.pad_number}' if bad else ''
        if ka == 'v' and kb == 'v' and hole_to_hole > 0 and CD.check_via_drill_overlap(oa, ob, hole_to_hole, margin(hole_to_hole))[0]:
            return f'via of net {net_a} within the hole-to-hole of a via of net {net_b}'
        if net_b == net_a:
            return ''
        c = clr(net_a, net_b)
        if ka == 's' and kb == 's':
            bad = CD.check_segment_overlap(oa, ob, c, margin(c))[0]
        elif ka == 's':
            bad = CD.check_via_segment_overlap(ob, oa, c, margin(c))[0]
        elif kb == 's':
            bad = CD.check_via_segment_overlap(oa, ob, c, margin(c))[0]
        else:
            bad = CD.check_via_via_overlap(oa, ob, c, margin(c))[0]
        if not bad:
            return ''
        what = {'s': 'track', 'v': 'via'}
        return (f'{what[ka]} of net {net_a} within {c:g} mm of '
                f'{"a new" if nb else "the board"} {what[kb]} of net {net_b}' + (f' on {oa.layer}' if ka == 's' else ''))

    n_board = len(b_segs) + len(b_vias) + len(b_pads)
    seen = set()
    for i in range(n_board, len(table)):
        a = table[i]
        x0, y0, x1, y1 = a[2]
        for cx in range(int(math.floor(x0 - reach / 2)), int(math.floor(x1 + reach / 2)) + 1):
            for cy in range(int(math.floor(y0 - reach / 2)), int(math.floor(y1 + reach / 2)) + 1):
                for j in grid.get((cx, cy), ()):
                    if j == i or (j >= n_board and j < i) or (i, j) in seen:
                        continue
                    seen.add((i, j))
                    why = check(a, table[j])
                    if why:
                        out.append(why)
                        if len(out) >= limit:
                            return out
    gate = CD.BoardEdgeGate(pcb_data, edge)
    if gate:
        for s in segs:
            if gate.segment_refused(s.start_x, s.start_y, s.end_x, s.end_y, s.width):
                out.append(f'track of net {s.net_id} on {s.layer} within {edge:g} mm of the board edge')
                break
        for v in vs:
            if gate.via_refused(v.x, v.y, v.size):
                out.append(f'via of net {v.net_id} within {edge:g} mm of the board edge')
                break
    why = CD.keepout_refusal(pcb_data, segs, vs)
    if why:
        out.append(why)
    return out[:limit]


# --------------------------------------------------------------------------- the method
def _with_copper(pcb_data, tracks, vias):
    """a shallow copy of the board with these track and via dicts laid on it"""
    segs, vs = as_items(tracks, vias)
    board = copy.copy(pcb_data)
    board.segments = list(pcb_data.segments) + segs
    board.vias = list(pcb_data.vias) + vs
    return board


def _rungs(n_cu, sizes, clearance_floor=0.0):
    """the step policy's rungs (fab_tiers.escalation_rungs; none under ``off``), each the step's sizes no larger than
    the rung -- its clearance never below `clearance_floor`, the part's nets' net class (no lane escalates below its
    class, as no stub does) --, distinct, the step's own sizes left out"""
    import fab_tiers
    out = []
    for r_ in fab_tiers.escalation_rungs(n_cu):
        sz = {q: min(sizes[q], float(r_[q])) for q in SIZE_KEYS}
        sz['clearance'] = max(sz['clearance'], clearance_floor)
        if all(abs(sz[q] - sizes[q]) < 1e-9 for q in SIZE_KEYS):
            continue
        if all(any(abs(sz[q] - o[q]) > 1e-9 for q in SIZE_KEYS) for o in out):
            out.append(sz)
    return out


@contextlib.contextmanager
def _ledger_kept():
    """the fab_tiers narrowing ledger as it stood before: what the lattice's preparation probes (a via-in-pad size it
    weighs at each pad) is no copper this step lays -- the narrowings it delivers are noted after, by this module"""
    import fab_tiers
    saved = copy.deepcopy(fab_tiers._LEDGER)
    try:
        yield
    finally:
        fab_tiers._LEDGER.clear()
        fab_tiers._LEDGER.update(saved)


def lattice_fanout(footprint, pcb_data, args, kwargs):
    """The part's fan-out by the lattice, the stub fanout its backup (this module's docstring). ``args`` / ``kwargs``:
    the stub engine's arguments past the footprint and board (``via_span`` / ``via_span_type`` among the kwargs).
    Returns (tracks, vias, failed_nets), as the stub fanout does."""
    import qfn_fanout as QF
    t0 = time.time()
    ref = footprint.reference
    kwargs = dict(kwargs)
    via_span, via_span_type = kwargs.pop('via_span', None), kwargs.pop('via_span_type', None)
    bound = inspect.signature(QF._generate_qfn_fanout_all).bind(footprint, pcb_data, *args, **kwargs)
    bound.apply_defaults()
    a = {k: v for k, v in bound.arguments.items() if k not in ('footprint', 'pcb_data')}
    QF.reset_run_records()
    LAST_IGNORED[:] = ignored_settings(footprint, a)
    LAST_RUNGS.pop(ref, None)

    lat_secs = [None]

    def stubs(fallback, why, **over):
        LAST_IGNORED.clear()            # (the stub fanout reads them all)
        note_path(ref, 'stubs', why, fallback=fallback, secs=round(time.time() - t0, 2),
                  **({'lattice_secs': lat_secs[0]} if lat_secs[0] is not None else {}))
        _say(ref)
        out = QF.stub_fanout(footprint, pcb_data, via_span=via_span, via_span_type=via_span_type, **dict(a, **over))
        LAST_PARTS[ref]['secs'] = round(time.time() - t0, 2)
        return out

    # ---- a part the lattice laid in an earlier step: nothing laid again
    from protected_nets import read_qfn_lattice_parts_for_pcb_data
    laid = read_qfn_lattice_parts_for_pcb_data(pcb_data)
    if ref in laid:
        note_path(ref, 'already-laid', 'the lattice laid this part in an earlier step (the qfn_lattice_parts record); '
                  'nothing laid again', secs=0.0)
        _say(ref)
        return [], [], []
    if via_span:
        return stubs('via-span', 'a via span was asked for; the lattice lays through vias only')
    try:
        QL, RE = _lattice_modules()
    except Exception as e:                                          # noqa: BLE001
        return stubs('error', f'the lattice could not load: {type(e).__name__}: {e}'[:300])
    if RE.qfn_geometry(footprint) is None:
        return stubs('unmodelled', f'the lattice cannot model this part: {why_not_modelled(footprint)}')
    if LAST_IGNORED:
        print(f"QFN lattice method: {ref}'s lanes are laid together; the stub fanout's settings are not read: "
              f"{', '.join(LAST_IGNORED)}", flush=True)
    # ---- the sizes: the step's; the net classes, read as the stub fanout reads them
    n_cu = len(pcb_data.board_info.copper_layers)
    step = dict(clearance=float(a['clearance']), track_width=float(a['track_width']),
                via_diameter=float(a['via_size']), via_drill=float(a['via_drill']))
    nc, _lines = QF.resolve_class_clearances(pcb_data, a.get('net_clearances'), a.get('clearance_ceiling'))
    own = {p.net_id for p in footprint.pads if p.net_id}
    cls_own = max([nc[n] for n in own if n in nc] or [0.0])
    from list_nets import resolve_fanout_hole_to_hole
    h2h = resolve_fanout_hole_to_hole(pcb_data, a.get('hole_to_hole_clearance'), n_cu, said=QF.LAST_HOLE_TO_HOLE)[0]
    edge = a.get('board_edge_clearance') or 0.0
    if edge <= 0:
        from check_drc import laid_copper_edge_clearance
        edge = laid_copper_edge_clearance(pcb_data, step['clearance'])
    board_rules = {'min_hole_to_hole': h2h, 'min_copper_edge_clearance': edge}
    grid = QL.grid_for(pcb_data, ref)
    names = {n.name: nid for nid, n in pcb_data.nets.items()}
    quiet = lambda *_a, **_k: None                                  # noqa: E731

    # (the step's --extension: a floor on how far past the pads the lattice's boundary stands -- QfnArray's
    # 'extension' rule)
    ext = float(a.get('extension') or 0.0)

    def rules_at(sz, **kw):
        r_ = QL.lattice_rules(sz, grid, board_rules, **kw)
        r_['extension'] = ext
        return r_

    def lay(sizes, floor):
        """the lattice at `sizes`, and where it leaves lanes with no way at each rung the step's policy gives (the
        clearance never below `floor`), the first that leaves none kept, else the fewest: (report, copper, rung)"""
        with contextlib.redirect_stdout(io.StringIO()), _ledger_kept():
            rep_, cop_ = QL.lay_part(pcb_data, ref, rules_at(sizes), plan=True, log=quiet)
            used_ = None
            if rep_['no_way']:
                for sz in _rungs(n_cu, sizes, floor):
                    g2 = QL.lay_part(pcb_data, ref, rules_at(sz, handoff=sizes['clearance'] + sizes['track_width']),
                                     plan=True, log=quiet)
                    if len(g2[0]['no_way']) < len(rep_['no_way']):
                        (rep_, cop_), used_ = g2, sz
                    if not rep_['no_way']:
                        break
        return rep_, cop_, used_

    def guard(rep_, cop_, used_):
        """what the copper does not clear, graded at the classes the step leaves: KiCad's pairwise max of the two
        nets' clearances, a net at the step's clearance or its own class's above it -- and, where a rung is kept,
        its lanes of no class of their own at the rung's (rung_classes: the class the step declares on them)"""
        lane_ids = {names.get(k) for k in list(rep_['exits']) + list(rep_['no_way'])} if used_ else set()

        def c_after(n):
            if n in lane_ids and n not in nc:
                return used_['clearance']
            return max(step['clearance'], nc.get(n, 0.0))
        return clearance_refusals(pcb_data, cop_['tracks'], cop_['vias'], lambda na, nb: max(c_after(na), c_after(nb)), h2h, edge)

    # ---- THE CLEARANCE LADDER: the step's sizes first (its rungs as the policy gives them), kept where its copper
    # clears the classes; else the largest class of the nets whose pads reach the lattice -- its own and its
    # neighbours' -- over every lane (no rung below it); else the stubs
    ladder = [('step', step, 0.0)]

    def reach_class(box):
        """the largest class clearance of a net with pad copper reaching the lattice's box (x0, y0, x1, y1) -- within
        that class's clearance and a track of it: the part's own nets' and every neighbour's the lattice prices at its
        one clearance"""
        from lattice_array import pad_reach
        x0, x1 = sorted((box[0], box[2]))
        y0, y1 = sorted((box[1], box[3]))
        near = []
        for f_ in pcb_data.footprints.values():
            for p_ in f_.pads:
                if p_.net_id in nc:
                    r_ = pad_reach(p_) + nc[p_.net_id] + step['track_width']
                    if x0 - r_ <= p_.global_x <= x1 + r_ and y0 - r_ <= p_.global_y <= y1 + r_:
                        near.append(nc[p_.net_id])
        return max([cls_own] + near)
    lat_t0 = time.time()
    took = None
    why_refused = []
    for rung_name, sizes, floor in ladder:
        try:
            rep, cop, used = lay(sizes, floor)
        except Exception as e:                                      # noqa: BLE001
            lat_secs[0] = round(time.time() - lat_t0, 2)
            return stubs('error', f'the lattice raised {type(e).__name__}: {e}'[:300])
        if rep.get('audit'):
            lat_secs[0] = round(time.time() - lat_t0, 2)
            return stubs('audit', f"the lattice's own audit found {rep['audit']} fault(s) in its state; its copper dropped")
        bad = guard(rep, cop, used)
        if not bad:
            took = rung_name
            break
        if rung_name == 'step':
            c_ = reach_class(rep['box'])
            if c_ > step['clearance'] + 1e-9:
                ladder.append(('class', dict(step, clearance=c_), c_))
        why_refused.append(f"at the {rung_name}'s clearance {sizes['clearance']:g}: " + '; '.join(bad)[:240])
        print(f"QFN lattice method: {ref} laid at the {rung_name}'s clearance {sizes['clearance']:g} does not clear "
              f"({bad[0]})" + ('; the class of the nets in its reach next' if rung_name == 'step' and len(ladder) > 1 else ''),
              flush=True)
    lat_secs[0] = round(time.time() - lat_t0, 2)
    if took is None:
        return stubs('clearance', "the lattice's copper does not clear " + ' | '.join(why_refused)[:400] + '; its copper dropped')
    if took == 'class':
        print(f"QFN lattice method: {ref} laid at the largest class clearance of the nets in its reach "
              f"{sizes['clearance']:g}", flush=True)
    at = used or sizes
    tracks, vias = list(cop['tracks']), list(cop['vias'])
    # ---- the lanes with no way: the stub fanout for those nets alone, kept where each net's stubs clear
    no_way = list(rep['no_way'])
    stubbed, still = [], list(no_way)
    if no_way:
        h2h_said = list(QF.LAST_HOLE_TO_HOLE)
        board = _with_copper(pcb_data, tracks, vias)
        print(f"QFN lattice method: {len(no_way)} lane(s) of {ref} with no way out -- the stub fanout for those nets: "
              f"{', '.join(no_way)[:200]}", flush=True)
        st, sv, _sf = QF.stub_fanout(footprint, board, via_span=None, **dict(a, net_filter=list(no_way)))
        for e_ in h2h_said:
            if e_ not in QF.LAST_HOLE_TO_HOLE:
                QF.LAST_HOLE_TO_HOLE.append(e_)
        names = {n.name: nid for nid, n in pcb_data.nets.items()}
        still = []
        for k in no_way:
            nid = names.get(k)
            t_ = [t for t in st if t.get('net_id') == nid]
            v_ = [v for v in sv if v.get('net_id') == nid]
            if not (t_ or v_):
                still.append(k)
                continue
            why = clearance_refusals(board, t_, v_, lambda na, nb: max(step['clearance'], nc.get(na, 0.0), nc.get(nb, 0.0)),
                                     h2h, edge, limit=1)
            if why:
                print(f"  {ref} {k}: its stub dropped ({why[0]})", flush=True)
                still.append(k)
                continue
            stubbed.append(k)
            tracks += t_
            vias += v_
            board = _with_copper(board, t_, v_)
    # ---- what the lattice laid, disclosed and recorded
    if used:
        # (A KEPT RUNG: a net class of its own on the part's lanes' nets, declared by each front at its writeback --
        # the board's Default class and floors are not lowered for it; the narrowing disclosed per net)
        from fab_tiers import note_narrowing
        lane_nets = sorted(set(rep['exits']) | set(rep['no_way']))
        LAST_RUNGS[ref] = {'sizes': dict(used), 'nets': lane_nets, 'net_ids': [names[k] for k in lane_nets if k in names]}
        for k in rep['exits']:
            nid = names.get(k)
            for kind, q in (('clearance', 'clearance'), ('track_width', 'track_width'), ('via_diameter', 'via_diameter'),
                            ('hole_size', 'via_drill')):
                note_narrowing(nid, kind, sizes[q], used[q], 'qfn lattice', net_name=k)
    from fab_notes import apply_stamps_in_memory, print_via_protection_record, via_protection_stamps
    stamps, record = via_protection_stamps(vias, [], pcb_data)
    apply_stamps_in_memory(stamps)
    print_via_protection_record(record, 'QFN lattice')
    pairs = rep.get('pairs') or {}
    note_path(ref, 'lattice+stubs' if stubbed else 'lattice',
              'the lattice laid the part' + (', the stub fanout the lanes it left with no way' if stubbed else ''),
              secs=round(time.time() - t0, 2), lattice_secs=lat_secs[0], lanes=rep['lanes'],
              out=rep['lanes'] - len(no_way), no_way=no_way, stubbed=stubbed, open=still, vias=rep['vias'],
              supply_vias=rep['supply']['vias'], cross=rep['cross'],
              pairs=len(pairs), pairs_together=sum(1 for v in pairs.values() if v.get('ok') and v.get('together')),
              escalated=used, grid=grid, sizes=dict(sizes), clearance=took)
    from protected_nets import note_qfn_lattice_parts
    note_qfn_lattice_parts({ref: {'lanes': rep['lanes'], 'out': rep['lanes'] - len(no_way), 'stubbed': stubbed,
                                  'open': still, 'sizes': dict(at)}})
    _say(ref)
    failed = list(still)
    return QF._hole_rule_pass(footprint, pcb_data, (tracks, vias, failed), a.get('via_size'))
