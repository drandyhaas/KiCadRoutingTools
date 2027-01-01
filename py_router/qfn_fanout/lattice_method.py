"""qfn_fanout's LATTICE METHOD (``--method lattice``, or the KICAD_QFN_METHOD=lattice knob; ``--method auto``, the
default, takes it on a board with inner copper layers -- below).

The part's lanes are laid on its lattice (awx/qfn_lattice.py's ``lay_part``: every signal pin's lane -- a pin whose net
has a pad on another part; a pin whose net no other part has gets none, and its pad keeps every lane off -- out to a
boundary past its pads, in the order and on the layer its destination asks, the supply pins served), every lane of the part
together -- the step's ``--nets`` is not read, because lanes laid apart block each other. The stub fanout
(``qfn_fanout.stub_fanout``) is the BACKUP, part by part:

  * a part the lattice cannot model (``lattice_array.qfn_geometry`` None: pads at a non-orthogonal angle, pads inside
    the rows on more than one net, no rows) -- the stub fanout, with the step's ``--nets``, as ``--method stubs``;
  * the lattice raises, its own audit of its state fails, or the copper it laid does not clear the board and itself
    (``clearance_refusals``, at KiCad's own epsilon and the net classes: too near, across, or in a filled shape a
    footprint draws) and the ladder below leaves it so -- that copper is dropped and the stub fanout runs, as
    ``--method stubs``;
  * a lane the lattice leaves with no way out -- the stub fanout for those nets alone, on the board with the lattice's
    copper laid, each net's stubs kept only where they clear the board and the lattice's copper, and stand in no exit
    the lattice kept for a facing pin of another part (lattice_array.facing_exits);
  * a via span (``--via-span``) -- the stub fanout: the lattice lays through vias only;
  * with ``--method auto`` (``auto_stubs_reason``; the DEFAULT, DEFAULT_METHOD: a step that names no method and no
    knob), every part of a board with no copper layer between its outer two -- the stub fanout, as ``--method stubs``
    (``fallback`` layers): the lattice moves the lanes it cannot keep on the pads' layer to another layer, and there
    the one other layer is the far side. On a board with inner layers ``auto`` is ``lattice``. ``--method stubs``
    and ``--method lattice`` force one.
  * a step that asks for vias at or in the pads (``--escape-method underpad``, ``--allow-via-in-pad``) -- the stub
    fanout, as ``--method stubs``: the lattice lays no via at or in a pad (``fallback`` via-in-pad).

THE CLEARANCE LADDER: the part is laid at the step's sizes -- every pad of a net in a wider class kept off at that class
from the first (QfnArray._pad_more, rules 'net_class') -- and kept where its copper clears the board at the classes the
step leaves (KiCad's pairwise max of the two nets' clearances) and the board's .kicad_dru clearance rules, each pair of
items priced as the stub fanout and check_drc price it (PairRules: per layer, scoped by net class, item type or net
name, track, part; a rule breaks a pair at the value it sets, as a class does). SUPPLY COPPER THAT DOES NOT CLEAR IS NOT LAID: a piece
of a net no lane carries -- a supply pin's stub, via or strap, a rail's way -- across another net's copper, in a
keep-out area, or too near either at the clearance it was laid at, where no lane's copper is named with it, is taken
off with the copper of its net joined to it, its pin left to the route
after (``fanout_paths``' ``ties_dropped``; ``supply_left``, every supply pin the lattice leaves unserved -- a poured
pin the lattice gives no via place among them: it gets no lane of its own out to the boundary, which would end there
with no via among the parts in front, and is left to the route). Else the
lanes whose copper breaks a class clearance
are laid again at it, LOCALLY -- those lanes alone, everything else held (the lane whose own net asks the clearance,
else every lane of the two); else, where the copper that breaks it is no lane's (the supply's), the whole part at the
largest net class of the nets whose pad copper reaches the lattice -- the part's own and its neighbours' -- over every
lane (or the widest value a .kicad_dru rule sets between two of those nets: PairRules.floor_among); else at the widest
clearance the check still names (a rule by layer or by kind of item); else the stub
fanout (``fanout_paths``' ``clearance``: step, class or rule, ``class_lanes`` the lanes laid again).

LOCAL ESCALATION: the lanes a lattice leaves with no way -- those alone -- are laid again at each smaller rung the
step's escalation policy allows (``fab_tiers.escalation_rungs``: none under ``off``), in turn, every other lane and the
supply copper held on the board (grown to its net's clearance where the rung's is less), the clearance the lattice's
still (a lane among copper graded at it keeps it from every piece); a lane out at a rung keeps it. A lane left with no
way at every rung is laid again with the lanes round it (AREA_PITCHES), at the smallest rung, then the mildest that
does as well. Only the lanes that took a rung get its net class (``fanout_paths``' ``rungs``), one class a rung -- and
a lane of a net that a .kicad_dru rule reading its class by name binds takes none (PairRules.no_rung): the class would
take the net out of the class the rule names. THE
ROOM BEFORE THE FAN: a face whose fan at the step's via is deeper than the room the board leaves straight out of its
lanes' pins (another part's pad there, on the pads' layer; a pad off the face's corner is in no lane's way) has its
boundary at that room, no nearer than the fan of the finest rung needs (QfnArray's 'fan_rung' rule; none under ``off``)
-- each lane ends at the boundary, and one past the room ends among the parts in front of the face, side by side with
its neighbours, in the very room the route after needs to take them on (``fanout_paths``' ``room_faces``: each such
face, its fan's depth and its boundary's); a lane the nearer boundary leaves no via room goes down the rungs as above.
A PAIR the local lattices left not as a pair -- its legs laid again, and the first lattice had it as a pair or left a
leg of it with no way -- is laid again as one, alone, then with every lane round it (pair_round), kept where it comes
out as a pair; ``fanout_paths``' ``pairs_apart`` names the pairs shipped not as pairs.

PAIRS LEFT TO THE ROUTE: the pairs so laid are the part's plan, and its copper keeps of each pair only its legs' stubs,
out of the pads on the pads' layer, no via, in the pins' order, the two cut flush at one depth -- the shorter leg's
straight start (each cut at its first bend), never inside the pads (qfn_lattice.leave_pairs_to_route); a pair whose
legs must cross keeps each leg cut at its own first bend -- the route after couples the pair from there, the hand and
the layer its destination asks included; a pair dived with its vias side by side, its legs not crossing, is kept as
laid -- unless its destination stands in front of it on the pads' layer, the room there open (lattice_qfn
PAIR_FRONT_FLAT): such a pair is held on the pads' layer and left to the route. ``fanout_paths``' ``pairs_left_to_route``
names them, ``pairs_kept_as_laid`` the dived pairs kept.

PARTNERS: a part and its SATELLITE -- another surface-mount row part the lattice models, on the same side and apart
from it (their pads' boxes do not meet) by no more than PARTNER_GAP, the room between the two no more than PARTNER_ROOM
covered by other parts' pads, PARTNER_LANES of whose lanes at least, and PARTNER_SHARE of them, go to the part and
nowhere else (own_nets, partner_census) -- are laid as one group, in the first qfn_fanout step that lays any of them
(partner_group: a part with all its satellites). PARTNER_ROUNDS rounds, each part in turn on the board with the others'
copper as last laid, each keeping to its half of the room between it and the others (QfnArray's partners), each lane of
two parts' own headed for the other's exit as last laid -- its place and its layer (QfnLanes' ends; a lane whose net
another part has keeps its nearest pad); the part with the most lanes (then pads) planned first and holding where its
pairs' legs cross as the round before made the parts agree; the rounds before the last a lattice each, the last the
whole ladder below (_ladder). The group's copper is graded as one, each part's lanes left with no way get the stub
fanout, and every part is recorded laid with its partners. A partner the lattice laid in an earlier step, or whose
signal pads carry copper of their nets already, is left out; where the group cannot be laid (a part's lattice raises,
fails its audit or its ladder, or the group's copper does not clear) the step's part is laid alone. A through-hole part
is no partner: its pins' copper stands on every layer and the route after reaches them on any. A satellite and its
part are laid together because the satellite's lanes are all the part's: laid alone, the part heads its lanes for the
satellite's pads, and the route after makes the vias between the two; a part whose lanes go elsewhere too, or whose
nets are a bus's, is planned on its own.

STACKED TWINS JOINED IN THE BODY (_twin_joins; lattice_array.plan_twin_joins): a part's stacked twin -- a row part on
the board's other outer side whose pads lie over its own -- neither laid nor fanned yet has the nets the two share
(one signal pin of each on a face, no supply net, no pair's leg) joined first, one via each inside both parts' rows,
each pin's track straight in on its own pads' layer; a net whose join does not clear the board is left unjoined. The
part's lattice is laid on the board with the joins, and lays a joined net's lane only where its pin's face faces the
net's destination (lattice_array.twin_lane_owner); the twin's later lattice reads the joins off the board the same
way; no lane of either part runs through the body. Where the part falls to the stub fanout the joins are not laid
(``fanout_paths``' ``twin_joins``: the nets joined, by twin).

A part the lattice has laid is RECORDED (the ``qfn_lattice_parts`` record, protected_nets), so a later qfn_fanout step
on it -- a chain fans a part more than once, with other nets -- lays nothing. A PIN WHOSE WAY OUT THE BOARD CARRIES
ALREADY, whoever laid it, is left out (_finished: the stub fanout's question, #1834, of the same copper); a part of
which that holds for every pin that joins anything -- a row part of the bus step's buses -- is laid nothing, with no
lattice (``fanout_paths``' ``already-laid``, ``finished``). The part's sizes are the step's: clearance
(or the part's net class, the ladder above), track width, via size and drill, the hole-to-hole and board-edge
clearances, but for the lanes that took a rung (LOCAL ESCALATION) -- the clearance and track raised, tighten-only,
to a .kicad_dru rule region the pads of the part or its partners stand in (a courtyard or a rule area: _region_floors),
whose track_width minimum no rung goes below.
The step's ``--extension`` is a floor on how far past the pads the lattice's boundary stands (QfnArray's ``extension``
rule). The stub fanout's own settings -- its ``--nets``, ``--power-nets``, ``--layer`` -- are not read, and the step
says which it was given (``--escape-method underpad`` and ``--allow-via-in-pad`` send the part to the stub fanout:
above).

A LANE WHOSE DESTINATION STANDS UNDER ITS OWN PINS DIVES THERE (_dives): a signal pin -- no supply net, no diff pair's
leg -- whose lane's destination, the nearest pad of its net on another part, is a surface pad on another copper layer
whose middle stands inside the part's pins (a capacitor under the part, a resistor under the pin) goes down at its pin
before the lattice is laid: a via in its pad where the board lets a via stand in a pad of its net (the step's same-net
pad clearance, else the board's record: none active), else one just past its pad's end on its own axis, the nearer
its destination -- the step's via, the first that clears, taking no neighbour's straight start and standing beside no
supply pin's via sites. The lattice lays no lane for it and keeps its lanes off the dive (rules 'dive_pins';
``fanout_paths``' ``dives``). Laid out to the boundary, such a lane ran away from its destination and the route after,
coming back for it, met the lattice's lanes and its own copper there.

A PIN BESIDE ITS PART'S OWN THERMAL PAD, of that pad's net, a poured one, IS LEFT TO THE PLAN OF ALL NETS (by_thermal_pad,
rules 'finished_pins'): that ties the two by a third of a millimetre of track, and gives the pin a via where it has no way
there. A via of the lattice's own was one more hole beside those the pad has, or, outside the row, in the way of the lanes.

THE LANES' ENDS ON THE ROUTE'S GRID (_grid_tips): the step's ``--grid-step`` is read as the stub fanout reads it -- every
tip of the lattice's copper off that grid moves onto a grid point beside it by one step at 45 degrees (a pair's two flush
stubs as one), the steps of lanes a clearance apart one behind the other, and the tips the step leaves off it, its
stubs' included, are read off the copper laid (_note_grid) and published as the stub fanout's are: JSON_SUMMARY
``off_grid_ends``, ``fanout_paths``' ``grid_ends``.

Each part's path is said on a ``QFN_FANOUT_PATH`` line and published in ``LAST_PARTS`` (JSON_SUMMARY
``fanout_paths``): ``lattice``, ``lattice+stubs``, ``stubs`` (with its ``fallback``: unmodelled / error / audit /
clearance / via-span / via-in-pad / layers), or ``already-laid``; a part laid in a group names its ``partners``. No step of it is timed out: it ends when the lattice and the stubs end.

PROGRESS: the step's ``progress_callback`` hears the whole run as one rising fraction (progress_stages.Stages: each
report ``(current, WHOLE, label)``, the label saying where it is -- 'QFN U3: lattice start 2/5: laying, lanes 31/42',
'QFN U3: rung 1/2 for 4 lane(s) with no way: ...', 'QFN U3: stub fanout for 3 lane(s) with no way'): the first lattice
the most of it (its preparation, each start, each pass, each repair -- QfnLanes' PROGRESS), what the ladder lays after it
a share of what is left each, then the stubs. Reporting changes nothing the run lays.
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
import types

import eight_ways
import rules_said
from mask_openings import pad_asks
from progress_stages import Stages, upto

METHODS = ('stubs', 'lattice', 'auto')
#: The method of a step that names none (no --method, no KICAD_QFN_METHOD knob) -- THE ONE SOURCE: the CLI's --method
#: defaults to None and the GUI passes None (it has no method control), so both reach this through resolve_method.
DEFAULT_METHOD = 'auto'
SIZE_KEYS = ('clearance', 'track_width', 'via_diameter', 'via_drill')

#: The last run's parts: {ref: {'path', 'why', ...}} -- JSON_SUMMARY ``fanout_paths``.
LAST_PARTS = {}
#: The stub fanout's settings the last lattice run was given and did not read, as '--flag value' strings.
LAST_IGNORED = []
#: The tips the lattice's copper (and the stubs its lanes with no way took) leaves off the step's --grid-step, as
#: 'REF.PAD' (_note_grid) -- the CLI's JSON_SUMMARY off_grid_ends; None where the lattice laid nothing.
LAST_OFF_GRID = None
#: The rungs the last run kept: {ref: {'sizes': SIZE_KEYS, 'nets': [lane net names], 'net_ids': [...]}} -- the net
#: class each front declares on those nets at its writeback (declare_rung_classes, and the GUI's
#: result_apply.declare_lattice_rungs_live), instead of lowering the board-wide floors. A part whose lanes took more
#: than one rung has one entry a rung: `ref` the mildest, then `ref`_2, `ref`_3, ...
LAST_RUNGS = {}
#: What the last lattice run laid its copper at, for its report on the board's rules (fanout_rules.account): 'clearance'
#: and 'track_width', raised to the rule regions its parts stand in, and 'edge', its one distance from the board's edge
LAST_STEP = {}
#: (board path, the rules) the lattice's guard has named (rules_said.once)
_RULES_SAID = set()
#: The prefix of a rung's net class.
RUNG_CLASS = 'lattice_rung'
#: A lane left with no way at every rung is laid again with the lanes whose pins stand within this many of the part's
#: pin pitches of its pin, a round each (the area doubling), at the smallest rung (lattice_fanout's descend).
AREA_PITCHES = (3, 6, 12)
#: PROGRESS: the share of a part's ladder its first lattice takes (the rest: what the ladder lays after it)
FIRST_SHARE = 0.7

_AWX = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'awx')


def resolve_method(method=None):
    """'stubs', 'lattice' or 'auto': ``method`` when given, else the KICAD_QFN_METHOD knob, else DEFAULT_METHOD."""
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


def auto_stubs_reason(pcb_data):
    """Why ``--method auto`` gives this board's parts to the stub fanout, or None where the lattice lays them. THE
    BOARD HAS NO COPPER LAYER BETWEEN ITS OUTER TWO: a lane the lattice cannot keep on the pads' layer goes to another
    layer, and here the one other layer is the far side -- the side the route beyond needs for itself. On the corpus
    boards of two copper layers the lattice left no board with fewer open nets than the stub fanout and several with
    more; on the boards with inner layers it left fewer."""
    if len(pcb_data.board_info.copper_layers) < 3:
        return ("the board has no copper layer between its outer two: a lane the lattice moves off the pads' layer "
                "would have only the far side to go to (--method auto)")
    return None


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
                    + (f", {len(r['pairs_left_to_route'])} left to the route as stubs" if r.get('pairs_left_to_route') else '')
                    + (f", {len(r['pairs_kept_as_laid'])} kept as laid, dived by vias side by side" if r.get('pairs_kept_as_laid') else '')
                    + ((', rungs kept ' + '; '.join(f"{g['sizes']} on {g['nets']} lane(s)" for g in r['rungs']))
                       if r.get('rungs') else '')
                    + (f", {len(r['class_lanes'])} lane(s) laid again at a class clearance" if r.get('class_lanes') else '')
                    + (f", {len(r['ties_dropped'])} supply tie(s) not laid" if r.get('ties_dropped') else '')
                    + (f", {len(r['dives'])} lane(s) dived at the pin" if r.get('dives') else '')
                    + (f", {len(r['finished'])} pin(s) with their way on the board already left out" if r.get('finished') else '')
                    + (f", {len(r['facing'])} facing pin(s) of other parts kept their exits" if r.get('facing') else '')
                    + ((', boundary at the room in front on '
                        + ', '.join(f"{f} ({a:g} -> {b:g} mm)" for f, (a, b) in sorted(r['room_faces'].items())))
                       if r.get('room_faces') else '')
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
    out = []
    if a.get('net_filter'):
        out.append('--nets ' + ' '.join(a['net_filter'])[:120])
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
    from design_rules import exact_net_pattern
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
    from design_rules import net_settings_for_patterns, netclass_pattern_matches
    with open(pro_path, encoding='utf-8') as fh:
        proj = json.load(fh)
    ns = net_settings_for_patterns(proj)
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


class PairRules:
    """THE BOARD'S .kicad_dru CLEARANCE RULES, held as the stub fanout holds them (#1565) and check_drc grades them: the
    per-layer rules (#498), the rules scoped by net class, item type or net name (#1491), the track rules (#735) --
    each pair of items priced through the route steps' own resolver (kicad_dru.install_pair_rule_channels' verdicts,
    GridRouteConfig.pad_pair_clearance_before_override for a pad) from the value the net classes give the pair -- and
    the rules bound to one part (#2071) and those that keep the hole of a via off a pad (#2303): the keep-outs round
    the pads the route steps keep out of (net_keepouts.derive_part_clearance_keepouts, derive_hole_spacings), judged by
    check_drc's own gate. ``for_step`` answers None on a board with none of them, and the guard prices every pair at its
    classes alone, as it always has."""

    _TT = (('track',), ('track',))

    def __init__(self, cfg, verdicts, part_kos, pcb_data, class_rules, part_class_nets=()):
        self.cfg, self.v = cfg, verdicts
        self.part_kos = list(part_kos or ())
        self._gate = None
        if self.part_kos:
            from check_drc import copper_keepout_gate
            self._gate = copper_keepout_gate(pcb_data, net_keepouts=self.part_kos)
        # (a rule reads the nets' classes: a rung's net class would take its net out of the class the rule names --
        # a scoped or track rule, or a part-scoped one that keeps these nets (by name) off a part's pads)
        self.class_rules = bool(class_rules)
        self.part_class_nets = frozenset(part_class_nets)
        self._name = {nid: n.name for nid, n in pcb_data.nets.items()}
        self._nets = sorted(pcb_data.nets)
        self._bound, self._reps = {}, None

    @classmethod
    def for_step(cls, pcb_data, step, nc):
        """The rules of the board's sibling .kicad_dru at the step's sizes and net classes, or None where it has none
        that could move a pair off its classes' value (no file; only size, width or hole rules). And what the openings of
        vias ask on a board that leaves them open (mask_openings.OpenVias), a rules file or none"""
        from mask_openings import open_vias
        path = getattr(pcb_data, 'source_path', '') or ''
        opened = open_vias(pcb_data) is not None
        if not opened and (not path or not os.path.isfile(os.path.splitext(path)[0] + '.kicad_dru')):
            return None
        from kicad_dru import install_layer_clearances, install_pair_rule_channels
        from routing_config import GridRouteConfig
        cfg = GridRouteConfig(layers=list(pcb_data.board_info.copper_layers), track_width=step['track_width'],
                              clearance=step['clearance'])
        install_layer_clearances(cfg, None, None, pcb_data)
        cfg.set_net_clearances(dict(nc or {}), ())
        v = install_pair_rule_channels(cfg, pcb_data, None)
        kos = []
        dr = getattr(cfg, 'rules', None)
        if dr is not None:
            try:
                from net_keepouts import derive_hole_spacings, derive_part_clearance_keepouts
                kos = derive_part_clearance_keepouts(dr, pcb_data) + derive_hole_spacings(dr, pcb_data)
            except Exception as e:                                  # noqa: BLE001
                print(f"QFN lattice method: the rules on the pads of a part not read ({e})", flush=True)
        if opened:
            from net_keepouts import derive_mask_openings
            kos += [k_ for k_ in derive_mask_openings(pcb_data) if k_.get('part_clearance')]
        if not (cfg.layer_clearances or v.live or kos):
            return None
        sc = cfg.scoped_clearance
        reads = any(_reads_class(r.condition) for r in (sc.sc.rules if sc is not None else ()))
        by_class = {r.name for r in (dr.rules if dr is not None else ()) if _reads_class(r.condition)}
        part_cls = {n for k_ in kos if k_.get('rule') in by_class for n in (k_.get('nets') or ())}
        return cls(cfg, v, kos, pcb_data, reads or bool(v.track_rules), part_cls)

    @property
    def reach(self):
        """the widest clearance a rule can price a pair at"""
        return max([self.v.max_value(0.0)] + list((self.cfg.layer_clearances or {}).values()))

    def describe(self):
        """one console line naming the rules the lattice holds"""
        out = []
        if self.cfg.layer_clearances:
            out.append('per-layer (#498) ' + ', '.join(f'{l}:{c:g}' for l, c in sorted(self.cfg.layer_clearances.items())))
        if self.v.live:
            out.append(self.v.describe().replace('.kicad_dru: ', '').replace(' held by this escape (#1565)', ''))
        for what, holes in (('part-scoped (#2071)', False), ('of the hole of a via to a pad (#2303)', True)):
            n = len({k_['rule'] for k_ in self.part_kos if ('pad_net' in k_) == holes and not k_.get('mask_opening')})
            if n:
                out.append(f"{n} {what}")
        if any(k_.get('mask_opening') for k_ in self.part_kos):
            out.append('the mask openings of vias the board leaves open')
        return '; '.join(filter(None, out))

    def seg_seg(self, a, b, base):
        """a track `a` against a track (or a drawn stroke) `b` on its layer, from the classes' `base`"""
        if getattr(b, 'graphic', False):
            return self.v(a.net_id, b.net_id, a.layer, base=base, kind='layer', types=(('track',), ('graphic',)))
        return self.v(a.net_id, b.net_id, a.layer, base=base, kind='track')

    def seg_via(self, s, w, base):
        """a track `s` against a via `w`, on the track's layer"""
        t_ = 'graphic' if getattr(s, 'graphic', False) else 'track'
        return self.v(s.net_id, w.net_id, s.layer, base=base, kind='layer', types=((t_,), ('via',)))

    def graphic(self, net_id, kind, layer, base):
        """copper of `kind` ('track' on `layer`, or 'via') against the copper a footprint draws (KiCad's Graphic)"""
        return self.v(net_id, 0, layer, base=base, kind='layer' if layer is not None else 'stack',
                      types=((kind,), ('graphic',)))

    def via_via(self, a, b, base):
        """two barrels: they meet on every layer"""
        return self.v(a.net_id, b.net_id, None, base=base, kind='stack')

    def pad(self, p, other, kind, layer, base):
        """pad `p` against `other`'s copper of `kind` ('track' on `layer`, or 'via': over the pad's own copper), before
        the pad's own clearance -- the caller holds that, the larger of the two"""
        return self.cfg.pad_pair_clearance_before_override(p, other, layer, base=base, other_type=kind)

    def part_refusal(self, segs=(), vias=()):
        """why the copper enters a keep-out a part-scoped rule draws round a pad ('' where it does not), and the
        clearance that keep-out holds"""
        if self._gate is None:
            return '', None
        why = self._gate(segments=segs, vias=vias)
        if not why:
            return '', None
        c_ = max([k_['clearance'] for k_ in self.part_kos if k_.get('name') and k_['name'] in why] or
                 [max(k_['clearance'] for k_ in self.part_kos)])
        return why, float(c_)

    def binds(self, net_id):
        """does a rule bind this net's tracks or vias against another net of the board's (by signature, memoized)"""
        hit = self._bound.get(net_id)
        if hit is None:
            if self._reps is None:
                self._reps = {}
                for m in self._nets:
                    r_ = self._reps.setdefault(self.v.group_key(m), [])
                    if len(r_) < 2:
                        r_.append(m)
            others = [next((m for m in ms if m != net_id), None) for ms in self._reps.values()]
            hit = self._bound[net_id] = any(self.v.binds(net_id, m) or self.v.binds(net_id, m, kind='track')
                                            for m in others if m is not None)
        return hit

    def no_rung(self, net_id):
        """a lane of this net takes no rung of the local escalation: a rule that reads net classes binds it, and the net
        class a rung declares on its net (plan_rung_classes) would take the net out of the class the rule names"""
        return (self.class_rules and self.binds(net_id)) or self._name.get(net_id) in self.part_class_nets

    def floor_among(self, net_ids):
        """the widest value a rule sets between the tracks and vias of two of these nets, or between them and the
        board's unnamed copper, and the widest per-layer rule -- the clearance one lattice laid over them all holds"""
        ids = sorted(set(net_ids) | {0})
        by = {}
        for n in ids:
            by.setdefault(self.v.group_key(n), []).append(n)
        v = max([0.0] + list((self.cfg.layer_clearances or {}).values()))
        keys = list(by)
        for i, ka in enumerate(keys):
            for kb in keys[i:]:
                a = by[ka][0]
                b = by[kb][0] if kb != ka else (by[ka][1] if len(by[ka]) > 1 else None)
                if b is not None:
                    v = max(v, self.v.rule_value(a, b))
        return v


def _reads_class(node):
    """does a parsed rule condition read a net's class BY ITS NAME -- `A.NetClass == 'X'`, `hasExactNetclass('X')`: the
    net's effective class, which a rung's class (the highest priority, plan_rung_classes) becomes. `hasNetclass('X')`
    reads every class the net is in, and the net stays in its own"""
    if not isinstance(node, tuple) or not node:
        return False
    if node[0] == 'prop' and len(node) > 2 and node[2] == 'netclass':
        return True
    if node[0] == 'call' and len(node) > 2 and node[2] == 'hasexactnetclass':
        return True
    return any(_reads_class(c) for c in node[1:])


def clearance_refusals(pcb_data, tracks, vias, clr, hole_to_hole, edge, limit=4, named=False, rules=None):
    """Why the new copper (track and via dicts) may not be laid, [] where it may: each piece against the board's
    copper of other nets -- tracks, vias, pads, drills, the copper a footprint draws --, against every other new piece
    of another net, the board's edge and its keep-out areas; a clearance at ``clr(net a, net b)`` (a pad's own
    clearance where it is larger), a drill at ``hole_to_hole``, the edge at
    ``edge``, each with KiCad's own epsilon and no more (check_drc's measures). Two tracks ACROSS each other are
    refused as check_drc's segment-crossing finds them (a crossing has no end near the other track, and the clearance
    test measures from the ends) -- a footprint's drawn stroke across a track of a net of that footprint's own pads it
    touches excepted, as check_drc excepts it --, and a track or a via in a FILLED shape a footprint draws, foreign to
    its net (check_drc.FilledCopperGate). At most ``limit`` reasons (None: every
    one). ``named``: each reason a dict -- 'why', 'a' (the new piece's net), 'b' (the other's; None for the edge or a
    keep-out), 'b_new' (the other is new copper too), 'c' (the clearance it breaks; None for a hole, the edge or a
    keep-out; a crossing's, the pair's clearance), 'cross' (across the other, or in a filled shape: no clearance
    clears it), 'ia' (the new piece: its index in ``tracks``, a via len(tracks) on), 'ib' (the other's, where it is
    new copper too). ``rules`` (PairRules, the board's .kicad_dru clearance rules): each pair of items priced from
    ``clr``'s value by the rules that bind those two items -- their nets, their types, the layer they meet on -- as
    check_drc grades it, and every piece kept out of the keep-outs a part-scoped rule draws round a pad (its 'c' the
    keep-out's clearance)."""
    import check_drc as CD
    from net_queries import KICAD_DRC_EPSILON_MM as EPS
    layers = list(pcb_data.board_info.copper_layers)
    segs, vs = as_items(tracks, vias)
    if not segs and not vs:
        return []
    out = []
    boxes = [_seg_box(s) for s in segs] + [_via_box(v) for v in vs]
    far = 2.0 if rules is None else max(2.0, rules.reach + 1.0)
    lo_x, lo_y = min(b[0] for b in boxes) - far, min(b[1] for b in boxes) - far
    hi_x, hi_y = max(b[2] for b in boxes) + far, max(b[3] for b in boxes) + far

    def near(b):
        return not (b[2] < lo_x or b[0] > hi_x or b[3] < lo_y or b[1] > hi_y)
    b_segs = [t for t in pcb_data.segments if near(_seg_box(t))]
    b_vias = [w for w in pcb_data.vias if near(_via_box(w))]
    b_pads = [p for fp in pcb_data.footprints.values() for p in fp.pads if near(_pad_box(p))]
    # (a footprint's drawn stroke is lifted, against a crossing, for the nets of that footprint's own pads it touches)
    own_lift = CD.graphic_open_nets(pcb_data) if any(getattr(t, 'graphic', False) for t in b_segs) else {}
    # (the board's items and the new ones, one table: kind, object, box, new?)
    table = [('s', t, _seg_box(t), False) for t in b_segs] + [('v', w, _via_box(w), False) for w in b_vias] \
        + [('p', p, _pad_box(p), False) for p in b_pads] \
        + [('s', s, _seg_box(s), True) for s in segs] + [('v', v, _via_box(v), True) for v in vs]
    reach = max([clr(0, 0), hole_to_hole] + [v.size for v in vs] + [pad_asks(p) for p in b_pads]
                + ([rules.reach] if rules is not None else [])) + 0.5
    # (tracks of one net alone: none of them is asked against another)
    n_board = len(b_segs) + len(b_vias) + len(b_pads)
    alone = not vs and len({s.net_id for s in segs}) == 1
    grid = _boxes([r[2] for r in (table[:n_board] if alone else table)], reach / 2)

    def margin(c):
        return EPS / c if c > 0 else 0.0

    def check(a, b):
        """why a (new) and b may not stand together, '' where they may -- the clearance it breaks (None for a hole),
        and whether the two stand across each other"""
        ka, oa, _ba, _na = a
        kb, ob, _bb, nb = b
        net_a = oa.net_id
        net_b = ob.net_id
        if kb == 'p':
            if ob.pad_type == 'np_thru_hole':
                if ka == 'v' and ob.drill and hole_to_hole > 0 and CD.check_pad_drill_via_overlap(ob, oa, hole_to_hole, margin(hole_to_hole))[0]:
                    return f'via of net {net_a} within the hole-to-hole of {ob.component_ref}.{ob.pad_number}', None, False
                return '', None, False
            if ka == 'v' and ob.drill and hole_to_hole > 0 and CD.check_pad_drill_via_overlap(ob, oa, hole_to_hole, margin(hole_to_hole))[0]:
                return f'via of net {net_a} within the hole-to-hole of {ob.component_ref}.{ob.pad_number}', None, False
            if net_b and net_b == net_a:
                return '', None, False
            # (a pad's own clearance above the pair's -- its override, KiCad's max of the two items' -- as check_drc)
            c = clr(net_a, net_b)
            if rules is not None:
                c = rules.pad(ob, net_a, 'track' if ka == 's' else 'via', oa.layer if ka == 's' else None, c)
            c = max(c, pad_asks(ob, oa.layer if ka == 's' else None, oa.width if ka == 's' else oa.size, from_pin=ka == 's'))
            if ka == 's':
                bad = CD.check_pad_segment_overlap(ob, oa, c, layers, margin(c))[0]
            else:
                bad = CD.check_pad_via_overlap(ob, oa, c, layers, margin(c))[0]
            return (f'{"track" if ka == "s" else "via"} of net {net_a} {"on " + oa.layer + " " if ka == "s" else ""}'
                    f'within {c:g} mm of pad {ob.component_ref}.{ob.pad_number}' if bad else ''), c, False
        if ka == 'v' and kb == 'v' and hole_to_hole > 0 and CD.check_via_drill_overlap(oa, ob, hole_to_hole, margin(hole_to_hole))[0]:
            return f'via of net {net_a} within the hole-to-hole of a via of net {net_b}', None, False
        if net_b == net_a:
            return '', None, False
        c = clr(net_a, net_b)
        if rules is not None:
            c = (rules.seg_seg(oa, ob, c) if ka == 's' and kb == 's' else rules.seg_via(oa, ob, c) if ka == 's'
                 else rules.seg_via(ob, oa, c) if kb == 's' else rules.via_via(oa, ob, c))
        if ka == 's' and kb == 's':
            bad = CD.check_segment_overlap(oa, ob, c, margin(c))[0]
            if not bad and not (getattr(ob, 'graphic', False) and net_a in own_lift.get(id(ob), ())):
                # (ACROSS it: two tracks touch as well as cross -- a drawn stroke is no track; check_drc's measure)
                bad = CD.segments_cross(oa, ob, touching=not getattr(ob, 'graphic', False))[0]
                if bad:
                    return (f'track of net {net_a} on {oa.layer} across {"a new" if nb else "the board"} '
                            f'{"drawn stroke of " + str(ob.owner_ref) if getattr(ob, "graphic", False) else "track"} '
                            f'of net {net_b}'), c, True
        elif ka == 's':
            bad = CD.check_via_segment_overlap(ob, oa, c, margin(c))[0]
        elif kb == 's':
            bad = CD.check_via_segment_overlap(oa, ob, c, margin(c))[0]
        else:
            bad = CD.check_via_via_overlap(oa, ob, c, margin(c))[0]
        if not bad:
            return '', None, False
        what = {'s': 'track', 'v': 'via'}
        return (f'{what[ka]} of net {net_a} within {c:g} mm of '
                f'{"a new" if nb else "the board"} {what[kb]} of net {net_b}' + (f' on {oa.layer}' if ka == 's' else '')), c, False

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
                    why, c_, x_ = check(a, table[j])
                    if why:
                        out.append({'why': why, 'a': a[1].net_id, 'b': table[j][1].net_id, 'b_new': table[j][3], 'c': c_,
                                    'cross': x_, 'ia': i - n_board, 'ib': j - n_board if table[j][3] else None}
                                   if named else why)
                        if limit is not None and len(out) >= limit:
                            return out
    gate = CD.BoardEdgeGate(pcb_data, edge)

    def say(why, net, ia=None):
        out.append({'why': why, 'a': net, 'b': None, 'b_new': False, 'c': None, 'cross': False, 'ia': ia, 'ib': None}
                   if named else why)
    if gate:
        for k_, s in enumerate(segs):
            if gate.segment_refused(s.start_x, s.start_y, s.end_x, s.end_y, s.width):
                say(f'track of net {s.net_id} on {s.layer} within {edge:g} mm of the board edge', s.net_id, k_)
                if limit is not None:
                    break
        for k_, v in enumerate(vs):
            if gate.via_refused(v.x, v.y, v.size):
                say(f'via of net {v.net_id} within {edge:g} mm of the board edge', v.net_id, len(segs) + k_)
                break
    # (...and the FILLED shapes a footprint draws: a track or a via inside one foreign to its net, which no stroke test
    # sees -- check_drc.FilledCopperGate, as the fan-out engines ask it)
    fill = CD.FilledCopperGate(pcb_data)
    if fill:
        def in_fill(why, net, sh, ia):
            c_ = clr(net, sh.net_id)
            out.append({'why': why, 'a': net, 'b': sh.net_id, 'b_new': False, 'c': c_, 'cross': True, 'ia': ia, 'ib': None}
                       if named else why)
        for k_, s in enumerate(segs):
            c_ = clr(s.net_id, 0) if rules is None else rules.graphic(s.net_id, 'track', s.layer, clr(s.net_id, 0))
            sh = fill.segment_hit(s.start_x, s.start_y, s.end_x, s.end_y, s.width, s.layer, s.net_id, c_)
            if sh is not None:
                in_fill(f'track of net {s.net_id} on {s.layer} in a filled shape of {sh.owner_ref or "the board"}', s.net_id, sh, k_)
        for k_, v in enumerate(vs):
            c_ = clr(v.net_id, 0) if rules is None else rules.graphic(v.net_id, 'via', None, clr(v.net_id, 0))
            sh = fill.via_hit(v.x, v.y, v.size, v.net_id, c_)
            if sh is not None:
                in_fill(f'via of net {v.net_id} in a filled shape of {sh.owner_ref or "the board"}', v.net_id, sh, len(segs) + k_)
    if rules is not None and rules.part_kos:
        # (the keep-outs a part-scoped rule draws round a pad (#2071): each piece graded alone, so the piece is named)
        for k_, (ss_, vv_) in enumerate([([s], []) for s in segs] + [([], [v]) for v in vs]):
            why_, c_ = rules.part_refusal(ss_, vv_)
            if why_:
                o_ = (ss_ or vv_)[0]
                out.append({'why': why_, 'a': o_.net_id, 'b': None, 'b_new': False, 'c': c_, 'cross': False,
                            'ia': k_, 'ib': None} if named else why_)
                if not named:
                    break
    shut = CD.copper_keepout_gate(pcb_data)     # (...a rule that allows a net no via among them)
    why = shut(segs, vs) if shut else ''
    if why:
        # (named: each piece in a keep-out area graded alone, so the piece is named)
        each = [(shut([s], []), s.net_id, k_) for k_, s in enumerate(segs)] \
            + [(shut([], [v]), v.net_id, len(segs) + k_) for k_, v in enumerate(vs)] if named else []
        each = [e_ for e_ in each if e_[0]]
        for w_, net_, k_ in each:
            say(w_, net_, k_)
        if not each:
            say(why, None)
    return out if limit is None else out[:limit]


# --------------------------------------------------------------------------- the method
def _with_copper(pcb_data, tracks, vias):
    """a shallow copy of the board with these track and via dicts laid on it"""
    segs, vs = as_items(tracks, vias)
    board = copy.copy(pcb_data)
    board.segments = list(pcb_data.segments) + segs
    board.vias = list(pcb_data.vias) + vs
    return board


def _held_board(pcb_data, tracks, vias, grow):
    """(a shallow copy of the board with these vias (dicts) laid on it, these tracks as Segments beside it), each piece
    of net n grown by grow(n) a side where that is more than nothing: copper a lattice at a clearance below its net's
    keeps that net's off. The tracks go to the held lattice itself (QfnArray's held_tracks), which reads each against
    the points near it alone"""
    segs, vs = as_items(tracks, vias)
    for s in segs:
        s.width += 2 * max(0.0, grow(s.net_id))
    for v in vs:
        v.size += 2 * max(0.0, grow(v.net_id))
    board = copy.copy(pcb_data)
    board.vias = list(pcb_data.vias) + vs
    return board, segs


def _rungs(n_cu, sizes, clearance_floor=0.0, track_floor=0.0):
    """the step policy's rungs (fab_tiers.escalation_rungs; none under ``off``), each the step's sizes no larger than
    the rung -- its clearance never below `clearance_floor`, the part's nets' net class (no lane escalates below its
    class, as no stub does), its track never below `track_floor`, the track_width minimum of a rule region the parts'
    pads stand in (_region_floors) --, distinct, the step's own sizes left out"""
    import fab_tiers
    out = []
    for r_ in fab_tiers.escalation_rungs(n_cu):
        sz = {q: min(sizes[q], float(r_[q])) for q in SIZE_KEYS}
        sz['clearance'] = max(sz['clearance'], clearance_floor)
        sz['track_width'] = max(sz['track_width'], track_floor)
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


# --------------------------------------------------------------------------- partners
#: PARTNERS (this module's docstring): two surface-mount row parts the lattice models, on one side, apart (their pads'
#: boxes do not meet) by no more than PARTNER_GAP mm, the room between them no more than PARTNER_ROOM covered by other
#: parts' pads, are partners where one is the other's SATELLITE: PARTNER_LANES of its lanes at least, and PARTNER_SHARE
#: of them at least, go to the other part and nowhere else (a net of the two parts' pins alone).
PARTNER_LANES = 12
PARTNER_SHARE = 0.9
PARTNER_GAP = 8.0
PARTNER_ROOM = 0.10
#: The times a group's parts are laid in turn, each on the board with the others' copper as last laid.
PARTNER_ROUNDS = 2


def _pads_box(ps):
    return (min(p.global_x - p.size_x / 2 for p in ps), min(p.global_y - p.size_y / 2 for p in ps),
            max(p.global_x + p.size_x / 2 for p in ps), max(p.global_y + p.size_y / 2 for p in ps))


def lane_nets(pcb, ref):
    """the nets of part `ref`'s lanes, as the lattice reads them (lattice_array.QfnArray's lane pins): a pin in a row,
    of a net that is no pour's, not the exposed pad's, on one pin of the rows alone, with a pad on another part (a
    stacked twin's aside, lattice_array.lane_dest_pads). An empty set where the lattice does not model the part"""
    _QL, RE = _lattice_modules()
    geo = RE._row_geometry(pcb, ref)
    if geo is None:
        return set()
    zone_nets = {z.net_id for z in (pcb.zones or []) if z.net_id}
    ep = geo['ep']
    cnt = collections.Counter(p.net_id for ps in geo['faces'].values() for p in ps if p.net_id)
    supply = zone_nets | ({ep.net_id} if ep is not None and ep.net_id else set()) | {n for n, c_ in cnt.items() if c_ > 1}
    return {p.net_id for ps in geo['faces'].values() for p in ps
            if p.net_id and p.net_id not in supply and RE.lane_dest_pads(pcb, ref, p.net_id)}


def _room_covered(pcb, a, b, box_a, box_b):
    """the share of the room between parts `a` and `b` (their pads' boxes) that other parts' pads cover: the room the
    two boxes leave between them along the axis they stand apart on, as wide as the two boxes overlap across it (both
    boxes' width where they do not)"""
    gx = max(box_b[0] - box_a[2], box_a[0] - box_b[2])
    gy = max(box_b[1] - box_a[3], box_a[1] - box_b[3])
    if gx >= gy:
        x0, x1 = sorted((box_a[2], box_b[0]) if box_b[0] > box_a[2] else (box_b[2], box_a[0]))
        y0, y1 = max(box_a[1], box_b[1]), min(box_a[3], box_b[3])
        if y1 <= y0:
            y0, y1 = min(box_a[1], box_b[1]), max(box_a[3], box_b[3])
    else:
        y0, y1 = sorted((box_a[3], box_b[1]) if box_b[1] > box_a[3] else (box_b[3], box_a[1]))
        x0, x1 = max(box_a[0], box_b[0]), min(box_a[2], box_b[2])
        if x1 <= x0:
            x0, x1 = min(box_a[0], box_b[0]), max(box_a[2], box_b[2])
    area = max(x1 - x0, 1e-9) * max(y1 - y0, 1e-9)
    cov = 0.0
    for r_, f in pcb.footprints.items():
        if r_ in (a, b):
            continue
        for q in f.pads:
            ox = min(x1, q.global_x + q.size_x / 2) - max(x0, q.global_x - q.size_x / 2)
            oy = min(y1, q.global_y + q.size_y / 2) - max(y0, q.global_y - q.size_y / 2)
            if ox > 0 and oy > 0:
                cov += ox * oy
    return cov / area


def own_nets(pcb, a, b):
    """the lane nets parts `a` and `b` have in common that no other part has (a stacked twin of either aside: its pin
    is the same end of the net): the lanes that go from the one to the other and nowhere else"""
    _QL, RE = _lattice_modules()
    ours = {a, b} | set(RE.stacked_twins(pcb, a)) | set(RE.stacked_twins(pcb, b))
    return {n for n in lane_nets(pcb, a) & lane_nets(pcb, b) if {q.component_ref for q in pcb.nets[n].pads} <= ours}


def partner_census(pcb, every=False):
    """THE PARTNER PAIRS of the board (this module's docstring): [{'a', 'b', 'lanes' (the lane nets the two have in
    common), 'own' (those no other part has: own_nets), 'lanes_a', 'lanes_b', 'gap' (mm between their pads' boxes),
    'room' (the share of the room between them other parts' pads cover), 'partners' (whether the two are partners)}], a
    and b in reference order. `every`: every pair of row parts with a lane net in common, partners or not (else the
    partners alone). Memoised on the board"""
    memo = pcb.__dict__.setdefault('_partner_census', {})
    if every in memo:
        return memo[every]
    _QL, RE = _lattice_modules()
    cu = list(pcb.board_info.copper_layers)
    rows = {}
    for r_, fp in sorted(pcb.footprints.items()):
        if fp.layer not in (cu[0], cu[-1]) or RE._row_geometry(pcb, r_) is None:
            continue
        geo = RE._row_geometry(pcb, r_)
        ps = [p for p in fp.pads if p.pad_type != 'np_thru_hole' and p.size_x > 0 and p.size_y > 0]
        if not ps:
            continue
        # (a surface-mount part: no pin of its rows drilled -- a plated pin's copper stands on every layer, and its hole
        # joins them: the route after reaches it on any layer, and it asks no lattice)
        smd = not any(p.drill for f_ps in geo['faces'].values() for p in f_ps)
        rows[r_] = dict(fp=fp, smd=smd, box=_pads_box(ps), lanes=lane_nets(pcb, r_))
    out = []
    refs = sorted(rows)
    for i, a in enumerate(refs):
        A = rows[a]
        for b in refs[i + 1:]:
            B = rows[b]
            common = A['lanes'] & B['lanes']
            if not common:
                continue
            ba, bb = A['box'], B['box']
            dx = max(bb[0] - ba[2], ba[0] - bb[2], 0.0)
            dy = max(bb[1] - ba[3], ba[1] - bb[3], 0.0)
            gap = math.hypot(dx, dy)
            own = len(own_nets(pcb, a, b)) if len(common) >= PARTNER_LANES or every else 0
            row = dict(a=a, b=b, lanes=len(common), own=own, lanes_a=len(A['lanes']), lanes_b=len(B['lanes']),
                       gap=round(gap, 3), same_side=A['fp'].layer == B['fp'].layer, smd=A['smd'] and B['smd'], room=None)
            # (a satellite: PARTNER_SHARE of its lanes the two parts' own)
            ok = row['same_side'] and row['smd'] and 1e-6 < gap <= PARTNER_GAP and own >= PARTNER_LANES \
                and own >= PARTNER_SHARE * min(len(A['lanes']), len(B['lanes'])) - 1e-9
            if ok or every:
                row['room'] = round(_room_covered(pcb, a, b, ba, bb), 4) if gap > 1e-6 else None
                ok = ok and row['room'] <= PARTNER_ROOM + 1e-9
            row['partners'] = ok
            if ok or every:
                out.append(row)
    memo[every] = out
    return out


def partner_group(pcb, ref, exclude=()):
    """the parts laid together with part `ref`: its PARTNERS' group (partner_census's pairs, joined where they share a
    part -- a part and its satellites; a part of `exclude` neither in it nor joining two), the part with the most lanes
    first (it is the one planned), then the one with the most pads, then by reference; [] where it has none"""
    pairs = [(r_['a'], r_['b']) for r_ in partner_census(pcb) if r_['a'] not in exclude and r_['b'] not in exclude]
    if not any(ref in p_ for p_ in pairs):
        return []
    group, todo = {ref}, [ref]
    while todo:
        cur = todo.pop()
        for a, b in pairs:
            for x, y in ((a, b), (b, a)):
                if x == cur and y not in group:
                    group.add(y)
                    todo.append(y)
    return sorted(group, key=lambda r_: (-len(lane_nets(pcb, r_)), -len(pcb.footprints[r_].pads), r_))


def _fanned(pcb, fp):
    """whether a track or a via of its net already stands on one of part `fp`'s signal pads (a net no pour's, on one pad
    of the part): the part was fanned before"""
    zone_nets = {z.net_id for z in (pcb.zones or []) if z.net_id}
    cnt = collections.Counter(p.net_id for p in fp.pads if p.net_id)
    by_net = collections.defaultdict(list)
    for p in fp.pads:
        if p.net_id and p.net_id not in zone_nets and cnt[p.net_id] == 1 and p.pad_type != 'np_thru_hole':
            by_net[p.net_id].append(p)

    def on(p, x, y):
        return abs(x - p.global_x) <= p.size_x / 2 + 1e-3 and abs(y - p.global_y) <= p.size_y / 2 + 1e-3
    for s in pcb.segments:
        for p in by_net.get(s.net_id, ()):
            if on(p, s.start_x, s.start_y) or on(p, s.end_x, s.end_y):
                return True
    for v in pcb.vias:
        for p in by_net.get(v.net_id, ()):
            if on(p, v.x, v.y):
                return True
    return False


def _step_context(pcb_data, a, QL, RE, QF, track_floor=0.0, parts=()):
    """what a step reads once for every one of `parts` it lays: its sizes, the net classes (read as the stub fanout
    reads them), the hole-to-hole and board-edge clearances, the nets by name; `track_floor` the track no rung of the ladder goes
    below (_region_floors)"""
    n_cu = len(pcb_data.board_info.copper_layers)
    step = dict(clearance=float(a['clearance']), track_width=float(a['track_width']),
                via_diameter=float(a['via_size']), via_drill=float(a['via_drill']))
    nc, _lines = QF.resolve_class_clearances(pcb_data, a.get('net_clearances'), a.get('clearance_ceiling'))
    from list_nets import resolve_fanout_hole_to_hole
    h2h = resolve_fanout_hole_to_hole(pcb_data, a.get('hole_to_hole_clearance'), n_cu, said=QF.LAST_HOLE_TO_HOLE)[0]
    edge = a.get('board_edge_clearance') or 0.0
    if edge <= 0:
        from check_drc import laid_copper_edge_clearance
        edge = laid_copper_edge_clearance(pcb_data, step['clearance'])
    # (THE BOARD'S .kicad_dru CLEARANCE RULES -- per layer, scoped by class, type or name, track, part: PairRules --
    # every pair the guard grades priced by them; None on a board with none)
    rules = PairRules.for_step(pcb_data, step, nc)
    if rules is not None:
        key = (getattr(pcb_data, 'source_path', '') or '', rules.describe())
        if rules_said.once(_RULES_SAID, key):
            print(f"QFN lattice method: .kicad_dru clearance rules held by the lattice's guard: {rules.describe()}",
                  flush=True)
    LAST_STEP.update(clearance=step['clearance'], track_width=step['track_width'], edge=edge)
    # (THE HOLE OF A VIA OFF OTHER COPPER: what the board's rules file asks between two nets of the parts, a via's hole
    # and a track or a via (#1853), and the Board Setup's own distance in a run that keeps it)
    from check_drc import board_design_rules
    from hole_rule_routing import RoutedHoleRules
    own = board_design_rules(pcb_data)
    theirs = {p.net_id for r in parts for p in pcb_data.footprints[r].pads if p.net_id}
    ask = RoutedHoleRules(own, pcb_data) if own is not None else None
    holes = max([own.kept_board_holes] + [ask.new_via_value(kind, theirs) or 0.0 for kind in ('track', 'via')]) if ask else 0.0
    return types.SimpleNamespace(pcb_data=pcb_data, a=a, QL=QL, RE=RE, QF=QF, n_cu=n_cu, step=step, nc=nc, h2h=h2h, edge=edge,
                                 rules=rules, track_floor=float(track_floor or 0.0),
                                 board_rules={'min_hole_to_hole': h2h, 'min_copper_edge_clearance': edge,
                                              'kept_holes': holes},
                                 names={n.name: nid for nid, n in pcb_data.nets.items()},
                                 # (the step's --extension: a floor on how far past the pads the lattice's boundary
                                 # stands -- QfnArray's 'extension' rule)
                                 ext=float(a.get('extension') or 0.0),
                                 # (the pins whose lane dived at the pin, by part: _dives; and those whose way out the
                                 # board carries already: _finished)
                                 dive_pins={}, finished={})


def _finished(QF, board, ref):
    """THE PINS OF PART `ref` WHOSE WAY OUT THE BOARD CARRIES ALREADY ({pin: its net's name}): the stub fanout's own question
    (qfn_fanout.pads_with_their_way, #1834), read off the copper. The bus step lays a row part of its buses whole -- every
    pin's way past the part's rim, a supply pin's to its via, a bus's lanes all the way --, and a fanout after it has
    nothing to do there. The lattice lays such a pin nothing (rules 'finished_pins'): it closes the points beside every track
    of the board, the pin's own too, so a second lane left the pin sideways, or found no way at any size, and stood round
    the part in the way of every step until the last one took it up"""
    fp = board.footprints[ref]
    cu = list(board.board_info.copper_layers)
    pads = [p for p in fp.pads if p.net_id and p.pad_type != 'np_thru_hole']
    layer = next((l_ for p in pads for l_ in p.layers if l_ in cu), cu[0])
    return {p.pad_number: p.net_name for p in QF.pads_with_their_way(board, fp, pads, layer)}


def _wants_nothing(board, ref, finished):
    """whether every pin of part `ref` that joins something is one of `finished`"""
    return bool(finished) and all(p.pad_number in finished or p.pad_type == 'np_thru_hole' or len(board.nets[p.net_id].pads) < 2
                                  for p in board.footprints[ref].pads if p.net_id)


def _region_floors(pcb_data, ref, a):
    """THE RULE REGIONS THE PART STANDS IN (area_clearance, #1843): a .kicad_dru clearance or track_width rule scoped by
    a rule area or by a part's courtyard, which the route steps hold by position. The lattice lays a part at ONE
    clearance and ONE track, on every copper layer, so it takes a region as the stub fanout does
    (area_clearance.part_region_floors): tighten only, at the regions the pads of part `ref` and of its partners
    (partner_group: the lattice lays them in the same step) stand in on any copper layer, each raise said on the
    console. Returns (`a` with its clearance and track raised -- `a` itself where nothing is --, the track no rung of the
    ladder goes below: the largest track_width minimum such a region, or a custom rule binding the parts' nets wherever
    they stand, sets above the narrowest track a rung would draw (design_rules.fanout_track_minimum), and the raised
    track where the step's was raised; 0.0 without one). A board with no .kicad_dru is not read at all."""
    path = getattr(pcb_data, 'source_path', '') or ''
    if not path or not os.path.isfile(os.path.splitext(path)[0] + '.kicad_dru'):
        return a, 0.0
    import fab_tiers
    from area_clearance import part_region_floors
    from design_rules import fanout_track_minimum
    c0, w0 = float(a['clearance']), float(a['track_width'])
    low = min([w0] + [float(r_['track_width']) for r_ in fab_tiers.escalation_rungs(len(pcb_data.board_info.copper_layers))])
    c, w, floor, said = c0, w0, 0.0, []
    for r in dict.fromkeys([ref] + list(partner_group(pcb_data, ref))):
        fp = pcb_data.footprints.get(r)
        if fp is None:
            continue
        c_, w_, lines = part_region_floors(pcb_data, fp, None, c0, w0)
        c, w = max(c, c_), max(w, w_)
        said += [ln for ln in lines if ln not in said]
        floor = max(floor, fanout_track_minimum(pcb_data, fp, w0, c0, low))
    for ln in said:
        print(f"  {ln}", flush=True)
    if w > w0 + 1e-9:
        floor = max(floor, w)
    if c <= c0 + 1e-9 and w <= w0 + 1e-9:
        return a, floor
    return dict(a, clearance=c, track_width=w), floor


def by_thermal_pad(pcb, ref):
    """THE PINS BESIDE THEIR PART'S OWN THERMAL PAD, of its net, one with a pour (a pad of `ref` inside its rows,
    plan_together.LARGE times a pin's area or more, within that plan's TAP_REACH): their numbers. The plan of all nets ties
    such a pin to that pad, a quarter of a millimetre away, with no via of its own -- and gives it one where it has no way
    there --; so the lattice lays it nothing. Its via stood on that pad's edge, one more hole beside those the pad has."""
    from check_drc import point_to_pad_distance
    from plan_together import LARGE, TAP_REACH
    memo = pcb.__dict__.setdefault('_by_thermal_pad_memo', {})
    if ref not in memo:
        geo = _lattice_modules()[1].qfn_geometry(pcb.footprints[ref])
        ep = geo['ep'] if geo else None
        memo[ref] = frozenset() if ep is None or ep.net_id not in {z.net_id for z in pcb.zones or () if z.net_id} else frozenset(
            p.pad_number for ps in geo['faces'].values() for p in ps
            if p.net_id == ep.net_id and ep.size_x * ep.size_y >= LARGE * p.size_x * p.size_y
            and point_to_pad_distance(p.global_x, p.global_y, ep) <= TAP_REACH + max(p.size_x, p.size_y) / 2.0)
    return memo[ref]


def _own_pad_clearance(ctx, board):
    """the same-net pad via clearance: the step's, else the board's record of it; 0 where neither sets one (read as -1)"""
    snpc = ctx.a.get('same_net_pad_clearance')
    if snpc is None:
        from protected_nets import read_snpc_for_pcb_data
        snpc = read_snpc_for_pcb_data(board)
    return max(snpc or 0.0, 0.0)


def _near_own_pad(board, vias, own_pad):
    """the indices of `vias` (dicts, at the size they are drawn) nearer than `own_pad` to an SMD pad of their own net"""
    import check_drc as CD
    from net_queries import KICAD_DRC_EPSILON_MM as EPS
    pads = [p for f in board.footprints.values() for p in f.pads if p.net_id and not p.drill] if own_pad > 0 and vias else []
    return [k for k, v in enumerate(as_items([], vias)[1]) if any(p.net_id == v.net_id and CD.check_pad_via_overlap(
        p, v, own_pad, board.board_info.copper_layers, EPS / own_pad)[0] for p in pads)]


def _drop_supply_vias(board, footprint, cop, bad):
    """`cop` without its vias `bad` and the tracks they leave joined to no via, and the pins of `footprint` those served"""
    import check_drc as CD
    cu = board.board_info.copper_layers
    segs, vs = as_items(cop['tracks'], cop['vias'])
    items = [('p', p) for p in footprint.pads] + [('s', s) for s in segs] + [('v', v) for v in vs]
    gone = {(at_v := len(items) - len(vs)) + k for k in bad}
    tests = {'pv': lambda p, v: CD.check_pad_via_overlap(p, v, 0.0, cu, 0.0), 'sv': lambda s, v: CD.check_via_segment_overlap(v, s, 0.0, 0.0),
             'ps': lambda p, s: CD.check_pad_segment_overlap(p, s, 0.0, cu, 0.0), 'ss': lambda s, t: CD.check_segment_overlap(s, t, 0.0, 0.0)}

    def touch(i, j):
        (ka, a), (kb, b) = items[min(i, j)], items[max(i, j)]
        return a.net_id == b.net_id and ka + kb in tests and tests[ka + kb](a, b)[0]

    def joined(todo):
        got = set()
        while todo:
            cur = todo.pop()
            todo += (new := [i for i in range(len(items)) if i not in got and i not in gone and touch(cur, i)])
            got.update(new)
        return got
    lost = joined(list(gone)) - joined([i for i in range(at_v, len(items)) if i not in gone])
    return {'tracks': [t for k, t in enumerate(cop['tracks'], len(footprint.pads)) if k not in lost],
            'vias': [v for k, v in enumerate(cop['vias']) if k not in bad]}, {items[i][1].pad_number for i in lost if items[i][0] == 'p'}


def _rules_for(ctx, grid):
    """the lattice's rules at sizes `sz` on `grid`, the step's extension and net classes"""
    def rules_at(sz, **kw):
        r_ = ctx.QL.lattice_rules(sz, grid, ctx.board_rules, **kw)
        r_['extension'] = ctx.ext
        # (THE ROOM BEFORE THE FAN: the finest track and via a lane may take -- the smallest rung the policy gives below
        # `sz` -- the depth a face's boundary may come in to where its fan at `sz` is deeper than the room in front)
        fine = _rungs(ctx.n_cu, sz, sz['clearance'], ctx.track_floor)
        if fine:
            r_['fan_rung'] = dict(track=fine[-1]['track_width'], fan_track=fine[-1]['track_width'],
                                  via_size=fine[-1]['via_diameter'], via_drill=fine[-1]['via_drill'])
        # (the net classes: a pad of a net in a wider class kept off at it from the first lattice on -- QfnArray's
        # _pad_more -- as the guard grades it)
        r_['net_class'] = ctx.nc
        r_['own_pad'] = getattr(ctx, 'own_pad', 0.0)
        # (the pins whose lane dived at the pin -- _dives -- and those whose way the board carries already -- _finished:
        # no lane of the lattice's)
        r_['dive_pins'] = {k_: set(v_) for k_, v_ in getattr(ctx, 'dive_pins', {}).items()}
        r_['finished_pins'] = {k_: set(getattr(ctx, 'finished', {}).get(k_, ())) | by_thermal_pad(ctx.pcb_data, k_)
                               for k_ in {*getattr(ctx, 'finished', {}), *getattr(ctx, 'dive_pins', {})}}
        return r_
    return rules_at


def _first_lay(ctx, board, ref, partners=None, ends=None, cross=None, plan=True, prog=None):
    """a partner group's round before the last: part `ref`'s lattice at the step's sizes, laid once (no ladder) -- its
    exits the ends of its partners' lanes, its copper on their board. {'ok', 'rep', 'cop'}, or {'ok': False,
    'fallback', 'why'}. `prog`: its PROGRESS (a Stages)"""
    rules_at = _rules_for(ctx, ctx.QL.grid_for(board, ref))
    try:
        with contextlib.redirect_stdout(io.StringIO()), _ledger_kept():
            rep, cop = ctx.QL.lay_part(board, ref, rules_at(ctx.step), plan=plan, log=lambda *_a, **_k: None,
                                       partners=partners, ends=ends, cross=cross,
                                       progress=(prog or Stages()).span(0.0, 1.0, 'lattice ').report)
    except (Exception, SystemExit) as e:                                          # noqa: BLE001
        return dict(ok=False, fallback='error', why=f'the lattice raised {type(e).__name__}: {e}'[:300])
    if rep.get('audit'):
        return dict(ok=False, fallback='audit', why=f"the lattice's own audit found {rep['audit']} fault(s) in its state")
    return dict(ok=True, rep=rep, cop=cop, at={})


def _ladder(ctx, board, ref, partners=None, ends=None, cross=None, plan=True, prog=None):
    """Part `ref` laid by the lattice on `board` -- THE CLEARANCE LADDER, LOCAL ESCALATION, the supply copper that does
    not clear, the pairs (this module's docstring); `partners`, `ends`, `cross` and `plan` as lay_part takes them (a
    partner group's: PARTNERS). Returns {'ok': True, 'rep', 'cop', 'at' ({lane: the sizes it was laid at, where not the
    step's}), 'took' (the ladder's rung), 'relaid', 'ties_dropped', 'sizes', 'lat_secs', 'graded', 'rules_at'}, or
    {'ok': False, 'fallback' (error / audit / clearance), 'why', 'lat_secs'}: the stub fanout's. `prog`: its PROGRESS
    (a Stages) -- the first lattice FIRST_SHARE of it, each lattice the ladder lays after it a share of what is left"""
    QL, RE = ctx.QL, ctx.RE
    prog = prog or Stages()
    later = prog.span(FIRST_SHARE, 0.97)
    pcb_data = board
    footprint = board.footprints[ref]
    step, nc, h2h, edge, n_cu, names = ctx.step, ctx.nc, ctx.h2h, ctx.edge, ctx.n_cu, ctx.names
    own = {p.net_id for p in footprint.pads if p.net_id}
    cls_own = max([nc[n] for n in own if n in nc] or [0.0])
    grid = QL.grid_for(pcb_data, ref)
    quiet = lambda *_a, **_k: None                                  # noqa: E731
    pk = dict(partners=partners, ends=ends, cross=cross)
    rules_at = _rules_for(ctx, grid)
    lat_secs = [None]
    first_pairs = [{}]          # (the pairs of the first lattice of the kept rung of the ladder: pair_round reads them)

    def failed(fallback, why):
        return dict(ok=False, fallback=fallback, why=why, lat_secs=lat_secs[0])

    # (the lane a net is: a lane is its net's name; its pin, the first lattice's report's -- and where it stands, against
    # the part's pin pitch)
    lane_of = {nid: k for k, nid in names.items()}
    pads_by = {p.pad_number: p for p in footprint.pads}
    pitch = min(p_ for p_ in RE.qfn_geometry(footprint)['pitch'] if p_)

    def graded(at_):
        """the clearance net n is graded at once the step is done (KiCad's, a pair at the larger of its two nets'): the
        step's, or its own class's above it -- a lane that took a rung, of no class of its own, the rung's (the class
        the step declares on it, plan_rung_classes)"""
        def c_of(n):
            k = lane_of.get(n)
            if k in at_ and n not in nc:
                return min(step['clearance'], at_[k]['clearance'])
            return max(step['clearance'], nc.get(n, 0.0))
        return c_of

    def sub_lay(base, ks, sz, handoff=None, stage='lanes laid again'):
        """LOCAL: lanes `ks` of the laid part (`base`: report, copper, {lane: the sizes it was laid at, where not the
        step's}) laid again at sizes `sz`, every other piece of the part's copper standing on the board -- grown, where
        `sz`'s clearance is below its net's, by the difference (KiCad grades a pair at the larger of the two). Where a
        lane of them is out, every one of them takes its new copper -- a lane out with `sz`, one not out none (its old
        copper was not in the new lattice's way); where none is, `base` as it was"""
        rep_, cop_, at_ = base
        ks = sorted(set(ks))
        ids = {names[k] for k in ks if k in names}
        c_of = graded(at_)
        held_t = [t_ for t_ in cop_['tracks'] if t_['net_id'] not in ids]
        held_v = [v_ for v_ in cop_['vias'] if v_['net_id'] not in ids]
        board_, segs = _held_board(pcb_data, held_t, held_v, lambda n: c_of(n) - sz['clearance'])
        kw = {} if handoff is None else {'handoff': handoff}
        srep, scop = QL.lay_part(board_, ref, rules_at(sz, **kw), plan=plan, log=quiet,
                                 only={rep_['pins'][k] for k in ks}, box=rep_['box'], held_tracks=segs,
                                 progress=later.creep(f'{stage}: ').report, **pk)
        got = [k for k in ks if k in srep['exits']] if not srep.get('audit') else []
        if not got:
            return base
        gid = {names[k] for k in got if k in names}
        tracks_ = [t_ for t_ in cop_['tracks'] if t_['net_id'] not in ids] + [t_ for t_ in scop['tracks'] if t_['net_id'] in gid]
        vias_ = [v_ for v_ in cop_['vias'] if v_['net_id'] not in ids] + [v_ for v_ in scop['vias'] if v_['net_id'] in gid]
        gone = set(ks)
        rep2 = dict(rep_)
        rep2['exits'] = dict({k: v for k, v in rep_['exits'].items() if k not in gone}, **{k: srep['exits'][k] for k in got})
        rep2['no_way'] = sorted((set(rep_['no_way']) | gone) - set(got))
        rep2['vias'] = sum(1 for e_ in rep2['exits'].values() if e_[3])
        rep2['cross'] = rep_['cross'] + (srep['cross'] if got else 0)
        if got and (srep.get('pairs') or rep_.get('pairs')):
            rep2['pairs'] = dict(rep_.get('pairs') or {}, **(srep.get('pairs') or {}))
        at2 = {k: v for k, v in at_.items() if k not in gone}
        at2.update({k: dict(sz) for k in got})
        return rep2, {'tracks': tracks_, 'vias': vias_}, at2

    def drop(base, ks):
        """`base` with lanes `ks`' copper taken off: no way"""
        rep_, cop_, at_ = base
        ids = {names[k] for k in ks if k in names}
        rep2 = dict(rep_)
        rep2['exits'] = {k: v for k, v in rep_['exits'].items() if k not in ks}
        rep2['no_way'] = sorted(set(rep_['no_way']) | set(ks))
        rep2['vias'] = sum(1 for e_ in rep2['exits'].values() if e_[3])
        return rep2, {'tracks': [t_ for t_ in cop_['tracks'] if t_['net_id'] not in ids],
                      'vias': [v_ for v_ in cop_['vias'] if v_['net_id'] not in ids]}, {k: v for k, v in at_.items() if k not in ks}

    def descend(base, sizes, among=None):
        """LOCAL ESCALATION: the lanes `base` leaves with no way (of `among`, where given) laid again at each rung the
        step's policy gives below `sizes` -- its track and via, the clearance `sizes`' still: a lane laid among copper
        graded at that clearance keeps it from every piece of it, as from every pad (KiCad grades a pair at the larger
        of its two nets'), so a smaller one would only break it -- in turn, every other lane and the supply copper held:
        a lane out at a rung keeps it, the rest go on to the next"""
        rungs = _rungs(n_cu, sizes, sizes['clearance'], ctx.track_floor)
        hand = sizes['clearance'] + sizes['track_width']
        for i_, sz in enumerate(rungs):
            ks = [k for k in base[0]['no_way'] if (among is None or k in among) and not no_rung(k)]
            if not ks:
                break
            # (a pair's leg with its mate: the two laid again as one)
            base = sub_lay(base, [k for k in mates(ks, base[0]) if not no_rung(k)], sz, handoff=hand,
                           stage=f'rung {i_ + 1}/{len(rungs)} for {len(ks)} lane(s) with no way')
        # (THE AREA: a lane left with no way at every rung laid again with the lanes round it -- those whose pins stand
        # within AREA_PITCHES pitches of its pin, a round each, the area doubling -- at the smallest rung; where that lets
        # more out than it takes in, at the mildest rung that does as well. A few smaller vias and tracks in a small area,
        # never the whole part's. Where the board's own rules allow none smaller, at the sizes it has)
        rungs = rungs or [sizes]
        for mult in AREA_PITCHES:
            stuck = [k for k in base[0]['no_way'] if (among is None or k in among) and not no_rung(k)]
            if not stuck:
                break
            pins = base[0]['pins']
            at_xy = {k: (pads_by[pins[k]].global_x, pads_by[pins[k]].global_y) for k in pins if pins[k] in pads_by}
            ks = {k for k in mates({k for k, q in at_xy.items() if any(math.hypot(q[0] - at_xy[j][0], q[1] - at_xy[j][1])
                                                                      <= mult * pitch + 1e-9 for j in stuck if j in at_xy)}
                                   | set(stuck), base[0]) if not no_rung(k)}
            n0 = len(base[0]['no_way'])
            area = f'{len(stuck)} lane(s) with no way laid with the lanes round them ({mult} pitches)'
            got = sub_lay(base, ks, rungs[-1], handoff=hand, stage=area)
            if len(got[0]['no_way']) >= n0:
                continue
            for sz in rungs[:-1]:
                g2 = sub_lay(base, ks, sz, handoff=hand, stage=area)
                if len(g2[0]['no_way']) <= len(got[0]['no_way']):
                    got = g2
                    break
            base = got
        # (a lane laid again at `sizes` themselves is on no rung)
        return base[0], base[1], {k: v for k, v in base[2].items() if any(abs(v[q] - sizes[q]) > 1e-9 for q in SIZE_KEYS)}

    def near_lanes(ks, mult, rep_):
        """the lanes whose pins stand within `mult` of the part's pin pitches of a pin of lanes `ks`, and `ks`"""
        pins = rep_['pins']
        at_xy = {k: (pads_by[pins[k]].global_x, pads_by[pins[k]].global_y) for k in pins if pins[k] in pads_by}
        return {k for k, q in at_xy.items() if any(math.hypot(q[0] - at_xy[j][0], q[1] - at_xy[j][1]) <= mult * pitch + 1e-9
                                                    for j in ks if j in at_xy)} | set(ks)

    def pair_ok(rep_, nm_):
        """pair `nm_` out as a pair should be (its record's ok and together) -- and no lane's exit between its two exits
        round the boundary: a lattice laid again among held lanes reads its own lanes' exits alone"""
        v = (rep_.get('pairs') or {}).get(nm_) or {}
        if not (v.get('ok') and v.get('together')):
            return False
        ex = rep_['exits']
        a, b = (ex.get(k) for k in v['nets'])
        if a is None or b is None:
            return False
        x0, y0, x1, y1 = rep_['box']
        W, H = x1 - x0, y1 - y0
        Pr = 2 * (W + H)

        def s_of(e_):
            x, y = e_[1], e_[2]
            d = {'N': abs(y - y0), 'E': abs(x - x1), 'S': abs(y - y1), 'W': abs(x - x0)}
            f = min(d, key=d.get)
            return {'N': x - x0, 'E': W + (y - y0), 'S': W + H + (x1 - x), 'W': 2 * W + H + (y1 - y)}[f]
        sa = s_of(a)
        d0 = ((s_of(b) - sa + Pr / 2) % Pr) - Pr / 2
        for k, e_ in ex.items():
            if k in v['nets'] or e_[0] != a[0]:
                continue
            u = ((s_of(e_) - sa + Pr / 2) % Pr) - Pr / 2
            if u * d0 > 0 and abs(u) < abs(d0) - 0.005:
                return False
        return True

    def pair_round(base, first):
        """A PAIR THE LOCAL LATTICES LEFT NOT AS A PAIR -- its legs laid again (a rung, a class), and as a pair in the
        first lattice or a leg of it left with no way there (`first`: that lattice's pairs) -- laid again as one: alone,
        then with every lane whose pin stands within the widest area's pitches of its pins (AREA_PITCHES), at the
        sizes its legs stand at, every other lane held; kept where it comes out as a pair, no lane left with no way and
        more pairs as pairs than before. A pair the first lattice itself left not as a pair stands as it was laid"""
        for nm_ in sorted(base[0].get('pairs') or {}):
            ns_ = (base[0]['pairs'][nm_].get('nets') or ())
            if len(ns_) != 2 or pair_ok(base[0], nm_) or any(k not in base[0]['pins'] for k in ns_) \
                    or not any(k in base[2] for k in ns_):
                continue
            f_ = (first.get(nm_) or {})
            if not ((f_.get('ok') and f_.get('together')) or f_.get('why', '').startswith('a leg not out')):
                continue
            n0, p0 = len(base[0]['no_way']), sum(pair_ok(base[0], n_) for n_ in base[0].get('pairs') or {})
            sz = dict(base[2].get(ns_[0]) or base[2].get(ns_[1]))
            for mult in (0, AREA_PITCHES[-1]):
                trial = sub_lay(base, mates(near_lanes(ns_, mult, base[0]), base[0]), sz,
                                stage=f'pair {nm_} laid again as a pair')
                if pair_ok(trial[0], nm_) and len(trial[0]['no_way']) <= n0 \
                        and sum(pair_ok(trial[0], n_) for n_ in trial[0].get('pairs') or {}) > p0:
                    base = trial
                    break
        return base

    def lay(sizes, prog_):
        """the lattice at `sizes`, every lane, and the lanes it leaves with no way down the rungs (descend): (report,
        copper, {lane: the sizes it was laid at, where not `sizes`}); `prog_` the first lattice's PROGRESS"""
        with contextlib.redirect_stdout(io.StringIO()), _ledger_kept():
            rep_, cop_ = QL.lay_part(pcb_data, ref, rules_at(sizes), plan=plan, log=quiet, progress=prog_.report, **pk)
            first_pairs[0] = dict(rep_.get('pairs') or {})
            if rep_.get('audit'):
                return rep_, cop_, {}
            return descend((rep_, cop_, {}), sizes)

    def guard(base, named=False):
        """what the copper does not clear, graded at the classes the step leaves: KiCad's pairwise max of the two
        nets' clearances (graded) -- a net at the step's clearance or its own class's above it, a lane that took a rung
        of no class of its own at the rung's"""
        c_of = graded(base[2])
        later.report(None, 'checking that the copper clears the board')
        return clearance_refusals(pcb_data, base[1]['tracks'], base[1]['vias'], lambda na, nb: max(c_of(na), c_of(nb)),
                                  h2h, edge, limit=None if named else 4, named=named, rules=ctx.rules)

    def no_rung(k):
        """lane `k` takes no rung: a .kicad_dru rule that reads net classes binds its net, and the class a rung declares
        on the net would take it out of the class the rule names (PairRules.no_rung)"""
        return ctx.rules is not None and k in names and ctx.rules.no_rung(names[k])

    def mates(ks, rep_):
        """`ks` and each one's pair's other leg (a pair laid again is laid as one)"""
        out = set(ks)
        for v in (rep_.get('pairs') or {}).values():
            ns_ = v.get('nets') or ()
            if len(ns_) == 2 and (ns_[0] in out or ns_[1] in out):
                out |= set(ns_)
        return out

    def drop_ties(base, poured=()):
        """THE SUPPLY COPPER THAT DOES NOT CLEAR, NOT LAID: where the guard names no lane's copper -- a piece of a net no
        lane of the part carries (a supply pin's stub, its via, a strap, a rail's way) across another net's copper that
        is no lane's either (the board's, or the part's supply copper), in a filled shape foreign to it, in a keep-out
        area, too near the board's edge or a hole, or too near another net's copper at the clearance it was laid at (not
        a net class's above that, which the ladder lays the whole part again at)
        -- that piece is taken off with every piece of its net joined to it, its pin left to the route after; of two
        such pieces, the first named. Where a lane's copper is named, class_relay lays the lane again, as before.
        A piece of a net of POURED goes where a lane's copper is named with it, too (past_the_supply).
        Returns (base, [{'net', 'at', 'pieces', 'why'}]): what was taken off, where the piece the guard named stood"""
        rep_, cop_, at_ = base
        lane_ids = {names[k] for k in set(rep_['exits']) | set(rep_['no_way']) if k in names}
        tracks_, vias_ = list(cop_['tracks']), list(cop_['vias'])
        gone = []
        while True:
            hit = None
            for b in guard((rep_, {'tracks': tracks_, 'vias': vias_}, at_), named=True):
                sides = [(b['a'], b.get('ia'))] + ([(b['b'], b.get('ib'))] if b['b_new'] else [])
                if any(net in lane_ids for net, _ix in sides):
                    sides = [q for q in sides if q[0] in poured]
                elif not (b.get('cross') or b['c'] is None or b['c'] <= step['clearance'] + 1e-9):
                    continue
                hit = next(((ix, net, b['why']) for net, ix in sides if ix is not None and net), None)
                if hit is not None:
                    break
            if hit is None:
                break
            ix, net, why = hit
            nt = len(tracks_)
            # (every piece of that net joined to it: two tracks that share an end, a track whose end stands in a via)
            pieces = [(k, t_) for k, t_ in enumerate(tracks_) if t_['net_id'] == net] \
                + [(nt + k, v_) for k, v_ in enumerate(vias_) if v_['net_id'] == net]

            def ends(it):
                k, o = it
                return [tuple(o['start']), tuple(o['end'])] if k < nt else [(o['x'], o['y'])]

            def joined(p1, p2):
                v1, v2 = p1[0] >= nt, p2[0] >= nt
                for e1 in ends(p1):
                    for e2 in ends(p2):
                        r_ = max(p1[1]['size'] / 2 if v1 else 0.0, p2[1]['size'] / 2 if v2 else 0.0, 1e-4)
                        if math.hypot(e1[0] - e2[0], e1[1] - e2[1]) <= r_ + 1e-9:
                            return True
                return False
            comp, todo = {ix}, [p_ for p_ in pieces if p_[0] == ix]
            while todo:
                cur = todo.pop()
                for p_ in pieces:
                    if p_[0] not in comp and joined(cur, p_):
                        comp.add(p_[0])
                        todo.append(p_)
            o_ = tracks_[ix] if ix < nt else vias_[ix - nt]
            at_xy = tuple(o_['start']) if ix < nt else (o_['x'], o_['y'])
            gone.append({'net': (pcb_data.nets.get(net).name if pcb_data.nets.get(net) else str(net)),
                         'at': [round(at_xy[0], 4), round(at_xy[1], 4)], 'pieces': len(comp), 'why': why})
            tracks_ = [t_ for k, t_ in enumerate(tracks_) if k not in comp]
            vias_ = [v_ for k, v_ in enumerate(vias_) if nt + k not in comp]
        if not gone:
            return base, gone
        rep2 = dict(rep_)
        rep2['supply'] = dict(rep_['supply'], vias=max(0, rep_['supply']['vias'] - (len(cop_['vias']) - len(vias_))), dropped=gone)
        return (rep2, {'tracks': tracks_, 'vias': vias_}, at_), gone

    def past_the_supply(base, sizes):
        """THE SUPPLY GIVES WAY: a lane still with no way laid again past the copper of the poured supplies round its pin -- within
        AREA_PITCHES pitches of it, a round each --, every other lane held, and the pieces of that copper that do not clear it then taken
        off, their pins left to the route after (drop_ties): a ground pin finds a via elsewhere, a signal shut in between the vias of two
        of them no way at all. (base, [what was taken off]); BASE as it was where no lane comes out so, or the whole would not clear"""
        gone, poured = [], {z.net_id for z in getattr(pcb_data, 'zones', None) or () if z.net_id}
        for mult in AREA_PITCHES:
            rep_, cop_, at_ = base
            stuck = [k for k in rep_['no_way'] if not no_rung(k)]
            if not stuck:
                break
            give = poured - {names[k] for k in set(rep_['exits']) | set(rep_['no_way']) if k in names}
            pins = [pads_by[rep_['pins'][k]] for k in stuck if rep_['pins'].get(k) in pads_by]

            def near(*ends):
                return any(math.hypot(x - p_.global_x, y - p_.global_y) <= mult * pitch + 1e-9 for p_ in pins for x, y in ends)
            round_ = ([t_ for t_ in cop_['tracks'] if t_['net_id'] in give and near(t_['start'], t_['end'])],
                      [v_ for v_ in cop_['vias'] if v_['net_id'] in give and near((v_['x'], v_['y']))])
            if not any(round_):
                continue
            left = {q: [o for o in cop_[q] if not any(o is s_ for s_ in its)] for q, its in zip(('tracks', 'vias'), round_)}
            got = sub_lay((rep_, left, at_), mates(stuck, rep_), sizes, handoff=sizes['clearance'] + sizes['track_width'],
                          stage=f'{len(stuck)} lane(s) with no way laid past the supply copper round them ({mult} pitches)')
            if len(got[0]['no_way']) >= len(rep_['no_way']):
                continue
            got, off = drop_ties((got[0], {'tracks': got[1]['tracks'] + round_[0], 'vias': got[1]['vias'] + round_[1]}, got[2]), poured=give)
            if off and not guard(got):
                base, gone = (got[0], got[1], {k: v for k, v in got[2].items() if any(abs(v[q] - sizes[q]) > 1e-9 for q in SIZE_KEYS)}), gone + off
        return base, gone

    def class_relay(base):
        """THE CLASS RUNG, LOCAL: where the copper breaks a pairwise class clearance, the lanes it names laid again at
        that clearance -- the lane whose own net asks it, else every lane of the two -- and only they, everything else
        held (sub_lay); those left with no way down the rungs, never below it (descend). Again while it names a lane,
        each time at a wider clearance than the lane was laid at. None where it names copper no lane carries (the
        supply's), a hole, the edge or a keep-out, or a lane at a clearance it was laid at already: the part laid again
        whole. Returns (the base, {lane: the clearance it was laid again at}), or (None, why)."""
        tried = {}
        with contextlib.redirect_stdout(io.StringIO()), _ledger_kept():
            while True:
                bad = guard(base, named=True)
                if not bad:
                    return base, tried
                c_of = graded(base[2])
                lanes = set(base[0]['exits']) | set(base[0]['no_way'])
                need = {}
                for b in bad:
                    if b['c'] is None:
                        return None, b['why']
                    side = [lane_of.get(n) for n in (b['a'], b['b'] if b['b_new'] else None) if lane_of.get(n) in lanes]
                    if not side:
                        return None, b['why'] + ' -- no lane\'s copper'
                    ask = [k for k in side if c_of(names[k]) >= b['c'] - 1e-9]
                    for k in ask or side:
                        need[k] = max(need.get(k, 0.0), b['c'])
                for k in sorted(mates(need, base[0]) - set(need)):
                    need[k] = max(need[j] for j in need if j in mates([k], base[0]))
                again = sorted(k for k, c_ in need.items() if tried.get(k, 0.0) >= c_ - 1e-9)
                if again:
                    return None, f'{again[0]} laid again at {need[again[0]]:g} already does not clear it'
                # (at the step's sizes and the clearance it breaks -- a lane that took a rung at the step's clearance
                # too: a rung is no lane's but where the step's sizes leave it no way -- and down the rungs from there)
                for c_ in sorted(set(need.values())):
                    ks = sorted(k for k, v in need.items() if v == c_)
                    sz = dict(step, clearance=c_)
                    was = base
                    base = sub_lay(base, ks, sz, stage=f'{len(ks)} lane(s) laid again at the class clearance {c_:g}')
                    if base is was:
                        # (none of them out: their copper dropped, no way -- the copper that broke the clearance goes)
                        base = drop(base, ks)
                    base = descend(base, sz, among=set(ks))
                    tried.update({k: c_ for k in ks})

    # ---- THE CLEARANCE LADDER: the step's sizes first (the lanes left with no way down its rungs, LOCALLY: those lanes
    # alone, the rest held), kept where its copper clears the classes; else the lanes it names laid again LOCALLY at the
    # class clearance they break (class_relay); else the whole part at the largest class of the nets whose pads reach
    # the lattice -- its own and its neighbours' -- over every lane (no rung below it); else at the widest clearance the
    # guard still names, where that is wider: a .kicad_dru rule by layer or by kind of item is no net's class; else the stubs
    ladder = [('step', step)]

    def reach_class(box):
        """the largest class clearance of a net with pad copper reaching the lattice's box (x0, y0, x1, y1) -- within
        that class's clearance and a track of it: the part's own nets' and every neighbour's the lattice prices at its
        one clearance"""
        from lattice_array import pad_reach
        x0, x1 = sorted((box[0], box[2]))
        y0, y1 = sorted((box[1], box[3]))
        near, near_nets = [], set()
        rr_ = ctx.rules.reach if ctx.rules is not None else 0.0
        for f_ in pcb_data.footprints.values():
            for p_ in f_.pads:
                if p_.net_id in nc:
                    r_ = pad_reach(p_) + nc[p_.net_id] + step['track_width']
                    if x0 - r_ <= p_.global_x <= x1 + r_ and y0 - r_ <= p_.global_y <= y1 + r_:
                        near.append(nc[p_.net_id])
                if ctx.rules is not None and p_.net_id:
                    r_ = pad_reach(p_) + rr_ + step['track_width']
                    if x0 - r_ <= p_.global_x <= x1 + r_ and y0 - r_ <= p_.global_y <= y1 + r_:
                        near_nets.add(p_.net_id)
        # (...and the widest value a .kicad_dru rule sets between two of those nets: PairRules.floor_among)
        return max([cls_own] + near + ([ctx.rules.floor_among(own | near_nets)] if ctx.rules is not None else []))
    lat_t0 = time.time()
    took = None
    why_refused = []
    relaid = {}
    ties_dropped = []
    for rung_name, sizes in ladder:
        try:
            rep, cop, at = lay(sizes, prog.span(0.0, FIRST_SHARE, 'lattice ') if rung_name == 'step' else
                               later.creep(f"the whole part at the class clearance {sizes['clearance']:g}: ", share=0.6))
        except (Exception, SystemExit) as e:                                      # noqa: BLE001
            lat_secs[0] = round(time.time() - lat_t0, 2)
            return failed('error', f'the lattice raised {type(e).__name__}: {e}'[:300])
        if rep.get('audit'):
            lat_secs[0] = round(time.time() - lat_t0, 2)
            return failed('audit', f"the lattice's own audit found {rep['audit']} fault(s) in its state; its copper dropped")
        bad = guard((rep, cop, at))
        ties_dropped[:] = []
        if bad:
            # (the supply copper that does not clear taken off first, its pins left to the route: drop_ties)
            (rep, cop, at), gone = drop_ties((rep, cop, at))
            if gone:
                ties_dropped[:] = gone
                bad = guard((rep, cop, at))
        if not bad:
            took = rung_name
            break
        why_refused.append(f"at the {rung_name}'s clearance {sizes['clearance']:g}: " + '; '.join(bad)[:240])
        if rung_name == 'step':
            try:
                got = class_relay((rep, cop, at))
            except (Exception, SystemExit) as e:                                  # noqa: BLE001
                lat_secs[0] = round(time.time() - lat_t0, 2)
                return failed('error', f'the lattice raised {type(e).__name__}: {e}'[:300])
            if got[0] is not None:
                (rep, cop, at), relaid = got
                took = 'class'
                print(f"QFN lattice method: {ref} laid at the step's clearance {sizes['clearance']:g} does not clear "
                      f"({bad[0]}); {len(relaid)} lane(s) it names laid again at the class clearance they break, the rest "
                      f"held: " + ', '.join(f'{k} {c_:g}' for k, c_ in sorted(relaid.items()))[:300], flush=True)
                break
            print(f"QFN lattice method: {ref}: the lanes it names cannot be laid again alone ({got[1][:200]})", flush=True)
            c_ = reach_class(rep['box'])
            if c_ > step['clearance'] + 1e-9:
                ladder.append(('class', dict(step, clearance=c_)))
        if rung_name != 'rule' and ladder[-1][0] == rung_name:
            c_ = max([b_['c'] for b_ in guard((rep, cop, at), named=True) if b_['c'] is not None], default=0.0)
            if c_ > sizes['clearance'] + 1e-9:
                ladder.append(('rule', dict(step, clearance=c_)))
        print(f"QFN lattice method: {ref} laid at the {rung_name}'s clearance {sizes['clearance']:g} does not clear "
              f"({bad[0]})" + {'class': '; the whole part at the class of the nets in its reach next',
                               'rule': '; the whole part at the clearance it breaks next'}.get(
                                   ladder[-1][0] if ladder[-1][0] != rung_name else '', ''),
              flush=True)
    lat_secs[0] = round(time.time() - lat_t0, 2)
    if took is None:
        return failed('clearance', "the lattice's copper does not clear " + ' | '.join(why_refused)[:400] + '; its copper dropped')
    if rep['no_way']:
        with contextlib.redirect_stdout(io.StringIO()), _ledger_kept():
            (rep, cop, at), gone = past_the_supply((rep, cop, at), sizes)
        ties_dropped += gone
    if ties_dropped:
        print(f"QFN lattice method: {ref}: {len(ties_dropped)} piece(s) of supply copper did not clear and are not laid, "
              f"their pins left to the route: " + '; '.join(f"{g['net']} at ({g['at'][0]:g}, {g['at'][1]:g}): {g['why']}"
                                                            for g in ties_dropped)[:400], flush=True)
    if took in ('class', 'rule') and not relaid:
        print(f"QFN lattice method: {ref} laid at the " + ('largest class clearance of the nets in its reach ' if took == 'class' else
                                                           'clearance the rules ask of its copper ')
              + f"{sizes['clearance']:g}", flush=True)
    if at:
        # (THE PAIRS the local lattices laid again: each left not as a pair laid again as one, with its area -- kept
        # where the whole still clears the classes)
        with contextlib.redirect_stdout(io.StringIO()), _ledger_kept():
            got_ = pair_round((rep, cop, at), first_pairs[0])
        if got_[0] is not rep and not guard(got_):
            rep, cop, at = got_
        # (a pair laid again among held lanes reads its own lattice's exits alone: one with another lane's exit between
        # its two is no pair as it should be)
        for nm_, v in (rep.get('pairs') or {}).items():
            if v.get('ok') and v.get('together') and v.get('nets') and not pair_ok(rep, nm_):
                rep['pairs'][nm_] = dict(v, ok=False, why='a lane laid apart from it between its two exits')
    # (THE SAME-NET PAD CLEARANCE: a lane with a via nearer to a pad of its net goes to the stubs, a supply via unlaid)
    near = _near_own_pad(board, cop['vias'], own_pad := _own_pad_clearance(ctx, board))
    ks = mates({lane_of.get(cop['vias'][k]['net_id']) for k in near} & set(rep['exits']), rep)
    if ks:
        rep, cop, at = drop((rep, cop, at), ks)
        rep['pairs'] = {n_: dict(v, ok=False, why='a via too near a pad of its net') if ks & set(v.get('nets') or ()) else v
                        for n_, v in (rep.get('pairs') or {}).items()}
    if bad := set(_near_own_pad(board, cop['vias'], own_pad)):
        cop, left = _drop_supply_vias(board, footprint, cop, bad)
        rep = dict(rep, supply=dict(rep['supply'], vias=max(0, rep['supply']['vias'] - len(bad)), left=sorted({*(rep['supply'].get('left') or ()), *left})))
        print(f"QFN lattice method: {ref}: {len(bad)} supply via(s) too near a pad of their net not laid", flush=True)
    return dict(ok=True, rep=rep, cop=cop, at=at, took=took, relaid=relaid, ties_dropped=list(ties_dropped),
                sizes=sizes, lat_secs=lat_secs[0], graded=graded, rules_at=rules_at, grid=grid)


def _stub_no_way(ctx, footprint, board, res, c_of, skip=(), prog=None):
    """the lanes part `footprint`'s lattice (`res`, _ladder's) leaves with no way: the stub fanout for those nets alone,
    on `board` (the lattice's copper laid on it), each net's stubs kept only where they clear the board and that copper
    at the clearances `c_of` grades, and stand in no exit the lattice kept for a facing pin of another part
    (lattice_array.facing_exits) -- the stacked twins' and `skip`'s pins aside. `prog`: its PROGRESS (a Stages).
    Returns (tracks, vias, stubbed, still, the board with the stubs kept laid on it)"""
    QF, RE = ctx.QF, ctx.RE
    ref = footprint.reference
    rep = res['rep']
    no_way = list(rep['no_way'])
    tracks, vias, stubbed, still = [], [], [], list(no_way)
    if not no_way:
        return tracks, vias, stubbed, still, board
    h2h_said = list(QF.LAST_HOLE_TO_HOLE)
    print(f"QFN lattice method: {len(no_way)} lane(s) of {ref} with no way out -- the stub fanout for those nets: "
          f"{', '.join(no_way)[:200]}", flush=True)
    prog = prog or Stages()
    prog.report(0.0, f'stub fanout for {len(no_way)} lane(s) of {ref} with no way')
    st, sv, _sf = QF.stub_fanout(footprint, board, via_span=None, **dict(ctx.a, net_filter=list(no_way),
                                                                       progress_callback=prog.span(0.0, 0.8).callback()))
    prog.report(0.8, f'checking that the stubs of {ref} clear the board')
    for e_ in h2h_said:
        if e_ not in QF.LAST_HOLE_TO_HOLE:
            QF.LAST_HOLE_TO_HOLE.append(e_)
    still = []
    # (...and clear of the exits the lattice kept for the facing pins of other parts: lattice_array.facing_exits)
    ex_ = RE.facing_exits(ctx.pcb_data, ref, res['rules_at'](res['sizes']), tuple(rep['box']),
                          skip=tuple(RE.stacked_twins(ctx.pcb_data, ref)) + tuple(skip)) if RE.FACING_EXITS else []
    for k in no_way:
        nid = ctx.names.get(k)
        t_ = [t for t in st if t.get('net_id') == nid]
        v_ = [v for v in sv if v.get('net_id') == nid]
        if not (t_ or v_):
            still.append(k)
            continue
        why = clearance_refusals(board, t_, v_, lambda na, nb: max(c_of(na), c_of(nb)), ctx.h2h, ctx.edge, limit=1,
                                 rules=ctx.rules) \
            or ['a via too near a pad of its net'] * len(_near_own_pad(board, v_, _own_pad_clearance(ctx, board))) \
            or RE.exit_refusals(ex_, t_, v_, c_of(nid))
        if why:
            print(f"  {ref} {k}: its stub dropped ({why[0]})", flush=True)
            still.append(k)
            continue
        stubbed.append(k)
        tracks += t_
        vias += v_
        board = _with_copper(board, t_, v_)
    return tracks, vias, stubbed, still, board


def _dives(ctx, board, refs):
    """A LANE WHOSE DESTINATION STANDS UNDER ITS OWN PINS DIVES THERE (rather than run out to the boundary): a signal
    pin of a part of `refs` -- no supply net, no diff pair's leg -- whose lane's destination, the nearest pad of its net
    on another part, is a surface pad on another copper layer than the pins' whose middle stands inside the part's
    pins (the box of its pads' copper: a capacitor under the part, a resistor under the pin) goes down at its pin: a
    via IN its pad where the board lets a via stand in a pad of its net (the step's same-net pad clearance, else the
    board's record of it: none active), else one just past its pad's end on its own axis -- out or in, the nearer its
    destination --, a straight track from the pad's middle to it; the step's via and track, the first that clears the
    board and the dives before it at the step's clearances (clearance_refusals, the board's .kicad_dru rules). A dive
    takes no other pin's way: a via on a pin's axis beside its pad leaves each neighbour's straight start a track and a
    clearance clear only where the pitch holds half a via, a clearance and half a track; and a dive beside its pad
    stands where no supply pin beside it (a pitch either way on the face) puts its via, the sites between them.
    Laid out to the boundary, such a lane ran away from its destination, and the route after, coming back for it, met
    the lanes the lattice laid round it and the route's own copper there: a capacitor's pin under the part, its lane's
    via outside the face, shipped open; a resistor under the pin had its lane's end beside the next pad, whose via site
    the route then took for that lane's dive. Returns (tracks, vias, {ref: {pin: 'in pad' | 'beside'}})"""
    RE = ctx.RE
    cu = list(board.board_info.copper_layers)
    st = ctx.step
    via, drill, w = st['via_diameter'], st['via_drill'], st['track_width']
    in_pad_ok = (own_pad := _own_pad_clearance(ctx, board)) <= 0
    zone_nets = {z.net_id for z in (board.zones or []) if z.net_id}
    pair_nets = RE._pair_net_names(board)

    def c_of(na, nb):
        return max(st['clearance'], ctx.nc.get(na, 0.0), ctx.nc.get(nb, 0.0))
    tracks, vias, out = [], [], {}
    cur = board
    for ref in refs:
        fp = board.footprints.get(ref)
        geo = RE.qfn_geometry(fp) if fp is not None else None
        if geo is None:
            continue
        pl = next((l_ for p in fp.pads for l_ in p.layers if l_ in cu), cu[0])
        pads = [p for p in fp.pads if p.pad_type != 'np_thru_hole']
        box = (min(p.global_x - p.size_x / 2 for p in pads), min(p.global_y - p.size_y / 2 for p in pads),
               max(p.global_x + p.size_x / 2 for p in pads), max(p.global_y + p.size_y / 2 for p in pads))
        ep = geo['ep']
        cnt = collections.Counter(p.net_id for ps in geo['faces'].values() for p in ps if p.net_id)
        supply = zone_nets | ({ep.net_id} if ep is not None and ep.net_id else set()) | {n for n, c_ in cnt.items() if c_ > 1}
        for f, ps in geo['faces'].items():
            d = RE._NRM[f]
            pitch = geo['pitch'][0 if f in 'NS' else 1] or geo['pitch'][1 if f in 'NS' else 0]
            for i, p in enumerate(ps):
                nm = p.net_name
                if not p.net_id or p.net_id in supply or nm in pair_nets or p.pad_number in ctx.finished.get(ref, ()):
                    continue
                dests = RE.lane_dest_pads(board, ref, p.net_id)
                if not dests:
                    continue
                q = min(dests, key=lambda q_: (math.hypot(q_.global_x - p.global_x, q_.global_y - p.global_y), q_.component_ref))
                q_cu = [l_ for l_ in q.layers if l_ in cu]
                if (q.drill or 0) > 0 or '*.Cu' in q.layers or not q_cu or pl in q_cu \
                        or not (box[0] <= q.global_x <= box[2] and box[1] <= q.global_y <= box[3]):
                    continue
                # (the neighbours' straight starts: a track and a clearance clear of a via on this pin's axis)
                ways_ok = pitch >= via / 2 + c_of(p.net_id, 0) + w / 2 - 1e-9
                nbr_supply = any(0 <= j < len(ps) and ps[j].net_id in supply for j in (i - 1, i + 1))
                hl = (abs(d[0]) * p.size_x + abs(d[1]) * p.size_y) / 2
                reach = hl + max(c_of(p.net_id, 0), own_pad) + via / 2
                cands = []
                if in_pad_ok and ways_ok:
                    cands.append(('in pad', (p.global_x, p.global_y)))
                if ways_ok and not nbr_supply:
                    side = [(p.global_x + s_ * d[0] * reach, p.global_y + s_ * d[1] * reach) for s_ in (1, -1)]
                    side.sort(key=lambda c_: math.hypot(c_[0] - q.global_x, c_[1] - q.global_y))
                    cands += [('beside', c_) for c_ in side]
                for how, c_ in cands:
                    c_ = (round(c_[0], 6), round(c_[1], 6))
                    # (a through via, as the writer writes every via the tool drills)
                    v_ = [{'x': c_[0], 'y': c_[1], 'size': via, 'drill': drill, 'layers': ['F.Cu', 'B.Cu'], 'net_id': p.net_id}]
                    t_ = [] if how == 'in pad' else [{'start': (p.global_x, p.global_y), 'end': c_, 'width': w, 'layer': pl,
                                                      'net_id': p.net_id}]
                    if clearance_refusals(cur, t_, v_, c_of, ctx.h2h, ctx.edge, limit=1, rules=ctx.rules) \
                            or _near_own_pad(cur, v_, own_pad):
                        continue
                    tracks += t_
                    vias += v_
                    cur = _with_copper(cur, t_, v_)
                    out.setdefault(ref, {})[p.pad_number] = how
                    break
    for ref, ds in out.items():
        print(f"QFN lattice method: {ref}: {len(ds)} lane(s) whose destination stands under its pins dived at the pin: "
              + ', '.join(f"{ref}.{pn} ({how})" for pn, how in sorted(ds.items()))[:300], flush=True)
    return tracks, vias, out


#: A lane's step onto its grid line stands at its end or back from it, in grid steps: how far back at most, and how far
#: one place is from the next. How much shorter (or longer) a lane may end that finds no such place, in grid steps,
#: tried in turn. And how many places a lane of a bundle are tried before the best settling found is taken.
STEP_BACK, STEP_APART = 10.0, 0.5
END_SHORTER = (0, 1, 2, 4, 8, -1, -3)
SETTLE_TRIES = 200


def settle_places(order, places, meet, tries=SETTLE_TRIES):
    """One place for each of ORDER, no two that meet: PLACES[k] = [(cost, whether it is moved at all)], the best first
    and its last the end as it was laid, which every other's last clears; ``meet(k, i, l, j)``: whether k at its place i
    meets l at its place j. Depth first, each at the first place that clears those before it: the first settling that
    moves every one that has a place is taken, else the one that moves the most, the cheapest, of what TRIES places for
    each of them show. Returns {k: its place}"""
    picked, left = {}, tries * len(order)
    best = ((len(order), 0.0), {k: len(places[k]) - 1 for k in order})
    least = sum(len(places[k]) == 1 for k in order)

    def go(n, stay, cost):
        nonlocal best, left
        if (stay, cost) >= best[0]:
            return
        if n == len(order):
            best = ((stay, cost), dict(picked))
            return
        k = order[n]
        for i, (c, moves) in enumerate(places[k]):
            left -= 1
            if left < 0 or best[0][0] <= least:
                break
            if not any(meet(k, i, l, picked[l]) for l in order[:n]):
                picked[k] = i
                go(n + 1, stay + (not moves), cost + c)
        picked.pop(k, None)
    go(0, 0, 0.0)
    return best[1]


def _grid_tips(ctx, board, refs, tracks, vias, c_of, pairs=()):
    """THE LANES' ENDS ON THE ROUTE'S GRID (the step's ``--grid-step``, as the stubs end on it: qfn_fanout.geometry.escape).
    The lattice runs on a lattice of its own part's pitch, and its lanes end -- the tips the route after takes each net
    on from -- off the route's grid; the route reaches such an end only by a connector from the grid point beside it,
    which it cannot know is clear, and a chain that finds one routes the whole board on its finer grid. So every TIP of
    the lattice's copper -- an end of a track of `tracks` that no other copper of its net meets (qfn_fanout.copper_tips)
    -- off the grid is moved onto a grid point beside it: the tip's track runs on in its own line, steps over to the
    point's by one piece at 45 degrees and runs out on that (turned at both ends where it is too short for one step:
    eight_ways.ways), at the track's width.

    WHERE EACH STEPS OVER is settled for all of them together. Lanes laid a clearance apart may not step over side by
    side: two diagonals stand nearer than the lines they join. So a step stands at the lane's end or up to STEP_BACK
    grid steps back from it, one lane's after the other's (settle_places, the ends taken from either side). The point is
    within one grid step of the tip; a lane that finds no such place may take one two grid steps aside and end shorter
    or a little longer (END_SHORTER), and where that does not do, its whole bundle.

    A PAIR LEFT TO THE ROUTE (`pairs`: its two nets' ids) keeps its two stubs flush: its two tips move as one, to points
    at one depth along their way out. What is laid clears the board, the rest of the copper and every other such end at
    the clearances `c_of` grades (clearance_refusals, the board's .kicad_dru rules), and the point lies inside no pad of
    its net. A tip that finds no place keeps its end, and is named.
    Returns (tracks, the tips left off the grid as 'REF.PAD', the tips moved); (tracks, None, 0) with no grid step"""
    from check_connected import _point_in_pad
    from geometry_utils import segment_to_segment_distance
    from net_queries import KICAD_DRC_EPSILON_MM as EPS, pad_on_layer
    from qfn_fanout.geometry import run_through
    QF = ctx.QF
    g = float(ctx.a.get('grid_step') or 0.0)
    if g <= 0 or not tracks:
        return tracks, None, 0
    segs, vs = as_items(tracks, vias)
    full = copy.copy(board)
    full.segments = list(board.segments) + segs
    full.vias = list(board.vias) + vs
    idx = {id(s): i for i, s in enumerate(segs)}
    tips = [(idx[id(s)], pt) for s, pt in QF.copper_tips(full, segs)]
    n_ends = collections.Counter(i for i, _pt in tips)
    tip_of = {i: pt for i, pt in tips if n_ends[i] == 1 and not QF.on_grid(pt, g)}
    if not tip_of:
        return tracks, [], 0
    own = collections.defaultdict(list)
    for fp in board.footprints.values():
        for p in fp.pads:
            if p.net_id:
                own[p.net_id].append(p)

    def clr(na, nb):
        return max(c_of(na), c_of(nb))

    def shape(i):
        """the tip's track: (its far end, the way out (a unit vector), its length)"""
        t, pt = tracks[i], tip_of[i]
        far = tuple(t['start'] if math.dist(t['end'], pt) < 1e-9 else t['end'])
        L = math.dist(far, pt)
        return far, ((pt[0] - far[0]) / L, (pt[1] - far[1]) / L), L

    def points(i, wide, less):
        """[(how far from the tip, the grid point)] the tip may move to, nearest first: within WIDE grid steps of the
        tip, or of where it stands with the lane LESS mm shorter, ahead of its track's far end, in no pad of its net"""
        t, pt = tracks[i], tip_of[i]
        far, u, L = shape(i)
        x, y = pt[0] - u[0] * less, pt[1] - u[1] * less
        out = []
        for gx in range(math.floor(x / g) - wide, math.ceil(x / g) + wide + 1):
            for gy in range(math.floor(y / g) - wide, math.ceil(y / g) + wide + 1):
                q = (round(gx * g, 9), round(gy * g, 9))
                if math.dist(q, (x, y)) > wide * g + 1e-9 or (q[0] - far[0]) * u[0] + (q[1] - far[1]) * u[1] <= 1e-6:
                    continue
                if any(pad_on_layer(p, t['layer']) and _point_in_pad(q[0], q[1], p) for p in own[t['net_id']]):
                    continue
                out.append((math.dist(q, pt), q))
        return sorted(out)

    def ways(i, q):
        """the tip's ways to Q, the step over at its end first and further back each: [its points]"""
        far, u, L = shape(i)
        x, y = q[0] - far[0], q[1] - far[1]
        aside = -x * u[1] + y * u[0]
        on = x * u[0] + y * u[1] - abs(aside)
        if on <= 0:
            return [run_through(w) for w in eight_ways.ways(far, q)]
        if abs(aside) <= eight_ways.HAIR:
            return [run_through([far, (round(far[0] + u[0] * on, 6), round(far[1] + u[1] * on, 6)), q])]
        out, n = [], (-math.copysign(1.0, aside) * u[1], math.copysign(1.0, aside) * u[0])
        for k in range(int(STEP_BACK / STEP_APART) + 1):
            s = on - k * STEP_APART * g
            if s < 0:
                break
            a_ = (far[0] + u[0] * s, far[1] + u[1] * s)
            b_ = (a_[0] + (u[0] + n[0]) * abs(aside), a_[1] + (u[1] + n[1]) * abs(aside))
            out.append(run_through([far] + [(round(v[0], 6), round(v[1], 6)) for v in (a_, b_)] + [q]))
        return out

    def pieces(i, way):
        return [dict(tracks[i], start=a_, end=b_) for a_, b_ in zip(way, way[1:])]
    # ---- what moves as one: a pair left to the route, its two tips' ways out the same; every other tip alone
    by_net = {tracks[i]['net_id']: i for i in tip_of}
    groups, done = [], set()
    for a_, b_ in pairs:
        if a_ in by_net and b_ in by_net:
            ia, ib = by_net[a_], by_net[b_]
            ua, ub = shape(ia)[1], shape(ib)[1]
            pa, pb = tip_of[ia], tip_of[ib]
            # (flush: one way out, the two ends at one depth along it -- a pair whose legs must cross, each cut at its
            # own first bend, moves as two tips)
            if abs(ua[0] * ub[0] + ua[1] * ub[1] - 1.0) < 1e-6 \
                    and abs((pa[0] - pb[0]) * ua[0] + (pa[1] - pb[1]) * ua[1]) < 1e-6:
                groups.append((ia, ib))
                done |= {ia, ib}
    groups += [(i,) for i in tip_of if i not in done]
    fixed = _with_copper(board, [t for j, t in enumerate(tracks) if j not in tip_of], vias)

    def meets(A, B):
        """whether two lots of tracks stand too near each other, or across"""
        for a_ in A:
            for b_ in B:
                if a_.layer != b_.layer or a_.net_id == b_.net_id:
                    continue
                c = clr(a_.net_id, b_.net_id)
                if ctx.rules is not None:
                    c = ctx.rules.seg_seg(a_, b_, c)
                need = c + (a_.width + b_.width) / 2 - EPS
                if min(a_.start_x, a_.end_x) - max(b_.start_x, b_.end_x) >= need or min(b_.start_x, b_.end_x) - max(a_.start_x, a_.end_x) >= need \
                        or min(a_.start_y, a_.end_y) - max(b_.start_y, b_.end_y) >= need or min(b_.start_y, b_.end_y) - max(a_.start_y, a_.end_y) >= need:
                    continue
                if segment_to_segment_distance(a_.start_x, a_.start_y, a_.end_x, a_.end_y, b_.start_x, b_.start_y, b_.end_x, b_.end_y) < need:
                    return True
        return False

    def places(grp, wide=1, less=0.0):
        """[(cost, its tracks, the same as the parser's)] of a group: every way to every point that clears what does not move, nearest first; the ends as they were laid last"""
        out = []
        if len(grp) == 1:
            i = grp[0]
            for d, q in points(i, wide, less):
                out += [(d, pieces(i, w)) for w in ways(i, q)]
        else:
            ia, ib = grp
            u = shape(ia)[1]
            for (da, qa), (db, qb) in sorted(((x, y) for x in points(ia, wide, less) for y in points(ib, wide, less)
                                              if abs((x[1][0] - y[1][0]) * u[0] + (x[1][1] - y[1][1]) * u[1]) < 1e-6),
                                             key=lambda c_: c_[0][0] + c_[1][0]):
                wa, wb = ways(ia, qa), ways(ib, qb)
                for ka in range(len(wa)):
                    out += [(da + db, pieces(ia, wa[ka]) + pieces(ib, wb[kb])) for kb in sorted(range(len(wb)), key=lambda k: abs(k - ka))[:9]]
        items = [as_items(ts, [])[0] for _d, ts in out]
        if len(grp) == 2:
            keep = [k for k, s in enumerate(items) if not meets([x for x in s if x.net_id == tracks[grp[0]]['net_id']],
                                                                [x for x in s if x.net_id == tracks[grp[1]]['net_id']])]
            out, items = [out[k] for k in keep], [items[k] for k in keep]
        # (each piece asked once, and none that runs in the lane as it was laid)
        key = lambda x: (x['net_id'], x['start'], x['end'])
        was = {tracks[i]['net_id']: shape(i) for i in grp}

        def laid(x):
            far, u, L = was[x['net_id']]
            dx, dy = x['end'][0] - far[0], x['end'][1] - far[1]
            return x['start'] == far and abs(dx * u[1] - dy * u[0]) < 2e-6 and 0 <= dx * u[0] + dy * u[1] <= L + 1e-9
        asked = {key(x): x for _d, ts in out for x in ts if not laid(x)}
        shut = set()
        for net in was:
            mine = [x for k, x in asked.items() if k[0] == net]
            shut |= {key(mine[r_['ia']]) for r_ in clearance_refusals(fixed, mine, [], clr, ctx.h2h, ctx.edge, limit=None, named=True,
                                                                     rules=ctx.rules) if r_.get('ia') is not None}
        ok = [k for k, (_d, ts) in enumerate(out) if not any(key(x) in shut for x in ts)]
        return [(out[k][0], out[k][1], items[k]) for k in ok] + [(0.0, None, [segs[i] for i in grp])]

    # (how near two boxes of tracks stand where the tracks may meet)
    reach = max([clr(0, 0)] + [c_of(tracks[i]['net_id']) for i in tip_of]) + max(tracks[i]['width'] for i in tip_of) \
        + (ctx.rules.reach if ctx.rules is not None else 0.0)

    def box(k, P):
        """round every place of a group"""
        b_ = [_seg_box(s) for _c, _ts, ss in P[k] for s in ss]
        return min(q[0] for q in b_), min(q[1] for q in b_), max(q[2] for q in b_), max(q[3] for q in b_)

    def apart(p, q):
        return p[0] > q[2] + reach or p[2] < q[0] - reach or p[1] > q[3] + reach or p[3] < q[1] - reach

    def settled(ks, P):
        """the groups KS settled at the places P[k]: {k: its place}, the better of the two orders along the bundle"""
        def side(k):
            (x, y), u = tip_of[groups[k][0]], shape(groups[k][0])[1]
            return round(u[0], 3), round(u[1], 3), y * u[0] - x * u[1]
        B, known = {k: box(k, P) for k in ks}, {}

        def meet(k, i, l, j):
            if apart(B[k], B[l]):
                return False
            key = (k, i, l, j)
            if key not in known:
                known[key] = meets(P[k][i][2], P[l][j][2])
            return known[key]
        cost = {k: [(c, ts is not None) for c, ts, _s in P[k]] for k in ks}
        order = sorted(ks, key=side)
        found = [settle_places(o, cost, meet) for o in (order, order[::-1])]
        return min(found, key=lambda f: (sum(P[k][i][1] is None for k, i in f.items()), sum(P[k][i][0] for k, i in f.items())))
    P = {k: places(grp) for k, grp in enumerate(groups)}

    def bundles():
        """the groups that any place of whose may meet one of another's, together"""
        B, left, out = {k: box(k, P) for k in P}, set(P), []
        while left:
            one = [min(left)]
            left -= set(one)
            for k in one:
                hit = sorted(l for l in left if not apart(B[k], B[l]))
                left -= set(hit)
                one += hit
            out.append(sorted(one))
        return out
    pick = {}
    for ks in bundles():
        pick.update(settled(ks, P))
        # ---- a lane that finds no place: two grid steps aside, shorter, longer; then its whole bundle so
        for whole in (False, True):
            for n in END_SHORTER:
                short = [k for k in ks if P[k][pick[k]][1] is None]
                if not short:
                    break
                Q = {**P, **{k: places(groups[k], 1 if n else 2, n * g) for k in (ks if whole else short)}}
                new = settled(ks, Q)
                if sum(Q[k][i][1] is None for k, i in new.items()) < len(short):
                    P = Q
                    pick.update(new)
    # ---- as one: whatever the places' own measure did not see
    while True:
        moved = {k: P[k][i][1] for k, i in pick.items() if P[k][i][1] is not None}
        flat = [(k, x) for k, ts in moved.items() for x in ts]
        gone = {i for k in moved for i in groups[k]}
        bad = clearance_refusals(_with_copper(board, [t for j, t in enumerate(tracks) if j not in gone], vias),
                                 [x for _k, x in flat], [], clr, ctx.h2h, ctx.edge, limit=None, named=True, rules=ctx.rules)
        blamed = {flat[ix][0] for r_ in bad for ix in (r_.get('ia'), r_.get('ib') if r_.get('b_new') else None)
                  if ix is not None and ix < len(flat)}
        if not blamed:
            break
        for k in blamed:
            pick[k] = len(P[k]) - 1
    out = [t for j, t in enumerate(tracks) if j not in gone] + [x for _k, x in flat]
    still = [(segs[i], pt) for i, pt in tip_of.items() if i not in gone]
    return out, QF.tip_names(board, still, refs), len(gone)


def _left_pairs(ctx, reps):
    """the pairs the lattice leaves to the route as stubs (qfn_lattice.leave_pairs_to_route) in the parts' reports
    `reps`, each its two nets' ids"""
    out = []
    for rep in reps:
        for v in (rep.get('pairs') or {}).values():
            nets = v.get('nets') or []
            if v.get('drawn') == 'stubs' and len(nets) == 2 and all(n in ctx.names for n in nets):
                out.append(tuple(ctx.names[n] for n in nets))
    return out


def _note_grid(ctx, board, refs, tracks, vias, moved):
    """the step's tips -- the lattice's and the stubs' its lanes with no way took, read off the copper laid
    (qfn_fanout.copper_tips) -- off the step's grid, named (LAST_OFF_GRID: the CLI's JSON_SUMMARY off_grid_ends) and
    said. Returns {'grid_step', 'moved', 'off'} for the parts' records, None with no grid step"""
    QF = ctx.QF
    g = float(ctx.a.get('grid_step') or 0.0)
    if g <= 0:
        return None
    segs, vs = as_items(tracks, vias)
    full = copy.copy(board)
    full.segments = list(board.segments) + segs
    full.vias = list(board.vias) + vs
    off = QF.tip_names(board, [t for t in QF.copper_tips(full, segs) if not QF.on_grid(t[1], g, mm=QF.ON_GRID_MM)], refs)
    global LAST_OFF_GRID
    LAST_OFF_GRID = list(dict.fromkeys((LAST_OFF_GRID or []) + off))
    if moved or off:
        print(f"QFN lattice method: {', '.join(refs)}: {moved} lane end(s) moved onto the {g:g} mm grid"
              + (f"; {len(off)} left off it (no grid point near clears): {', '.join(off[:12])}" if off else ''),
              flush=True)
    return {'grid_step': g, 'moved': moved, 'off': off}


def _rungs_kept(ctx, ref, res):
    """THE RUNGS KEPT, LANE BY LANE: each lane of part `ref` out below the step's sizes, a net class of its own rung's
    on its net, declared by each front at its writeback -- the board's Default class and floors are not lowered for it;
    the narrowing disclosed per net (LAST_RUNGS). A lane laid again at a class clearance above the step's, at the step's
    track and via, narrows nothing; nor does its clearance in a rung it took -- the class declares no more than the
    step's. Returns [{'key', 'sizes', 'nets'}], the mildest first"""
    from fab_tiers import note_narrowing
    step, names = ctx.step, ctx.names
    rep, at = res['rep'], res['at']
    groups = {}
    for k in sorted(rep['exits']):
        sz = at.get(k)
        if sz is not None and any(sz[q] < step[q] - 1e-9 for q in SIZE_KEYS):
            sz = dict(sz, clearance=min(sz['clearance'], step['clearance']))
            groups.setdefault(tuple(sz[q] for q in SIZE_KEYS), []).append(k)
    rungs_kept = []
    for i_, key_ in enumerate(sorted(groups, key=lambda s_: tuple(-x for x in s_))):
        sz = dict(zip(SIZE_KEYS, key_))
        ks = groups[key_]
        rk = ref if i_ == 0 else f'{ref}_{i_ + 1}'
        LAST_RUNGS[rk] = {'sizes': sz, 'nets': ks, 'net_ids': [names[k] for k in ks if k in names]}
        # ('members': its lanes of no net class of their own -- the nets only the rung's class puts in a class)
        rungs_kept.append({'key': rk, 'sizes': sz, 'nets': len(ks), 'members': [k for k in ks if names.get(k) not in ctx.nc]})
        for k in ks:
            for kind, q in (('clearance', 'clearance'), ('track_width', 'track_width'), ('via_diameter', 'via_diameter'),
                            ('hole_size', 'via_drill')):
                note_narrowing(names.get(k), kind, step[q], sz[q], 'qfn lattice', net_name=k)
    return rungs_kept


def _kept_as_laid(v):
    """pair record `v` is kept as the lattice laid it (qfn_lattice.kept_as_laid: dived by vias side by side) --
    reported apart from the pairs as pairs, which it may not be (a pair on another layer than its destination's)"""
    return _lattice_modules()[0].kept_as_laid(v)


def _note_laid(ref, res, stubbed, still, rungs_kept, why, secs, lat_secs, **more):
    """part `ref`'s path, as the lattice laid it (`res`, _ladder's), into LAST_PARTS"""
    rep = res['rep']
    pairs = rep.get('pairs') or {}
    note_path(ref, 'lattice+stubs' if stubbed else 'lattice',
              why + (', the stub fanout the lanes it left with no way' if stubbed else ''),
              secs=secs, lattice_secs=lat_secs, lanes=rep['lanes'],
              out=rep['lanes'] - len(rep['no_way']), no_way=list(rep['no_way']), stubbed=stubbed, open=still, vias=rep['vias'],
              supply_vias=rep['supply']['vias'], cross=rep['cross'],
              pairs=len(pairs), pairs_together=sum(1 for v in pairs.values() if v.get('ok') and v.get('together')),
              pairs_apart=sorted(n_ for n_, v in pairs.items() if not (v.get('ok') and v.get('together'))),
              pairs_left_to_route=sorted(n_ for n_, v in pairs.items() if v.get('drawn') == 'stubs'),
              pairs_kept_as_laid=sorted(n_ for n_, v in pairs.items() if v.get('nets') and v.get('drawn') != 'stubs'
                                        and _kept_as_laid(v)),
              escalated=rungs_kept[0]['sizes'] if rungs_kept else None, rungs=rungs_kept, grid=res['grid'],
              sizes=dict(res['sizes']), clearance=res['took'],
              supply_left=list(rep['supply'].get('left') or ()),
              **({'class_lanes': dict(sorted(res['relaid'].items()))} if res['relaid'] else {}),
              **({'ties_dropped': list(res['ties_dropped'])} if res['ties_dropped'] else {}),
              **({'facing': rep['facing']} if rep.get('facing') else {}),
              **({'room_faces': rep['room_faces']} if rep.get('room_faces') else {}), **more)


def _record(ref, res, stubbed, still, rungs_kept, **more):
    """part `ref` in the qfn_lattice_parts record's entry: a later qfn_fanout step on it lays nothing. Each rung kept
    names its 'members', its lanes of no net class of their own -- route_diff reads them (protected_nets.
    qfn_lattice_rung_nets): a class of the lattice's alone switches per-pair geometry on for those nets' pairs only"""
    rep = res['rep']
    return {ref: {'lanes': rep['lanes'], 'out': rep['lanes'] - len(rep['no_way']), 'stubbed': stubbed, 'open': still,
                  'sizes': dict(res['sizes']),
                  **({'rungs': [dict(r_['sizes'], nets=r_['nets'], members=r_['members']) for r_ in rungs_kept]}
                     if rungs_kept else {}), **more}}


def _group_fanout(ctx, footprint, pcb_data, group, t0, prog=None):
    """PARTNERS (this module's docstring): part `footprint` and its partners laid together, `group` (partner_group's,
    the part planned first) -- PARTNER_ROUNDS rounds, each part in turn on the board with the others' copper as last
    laid, its partners the others, each lane of its and another's own (own_nets) headed for that part's exit, the first
    part planned and holding where its pairs' legs cross as the round before made the parts agree; the rounds before the last a lattice each, the last the
    whole ladder (_ladder). The group's copper is graded as one; each part's lanes of no way given the stub fanout for
    those nets, kept where they clear; every part recorded laid. None where the group cannot be laid (a part's lattice
    raised, failed its audit or its ladder, or the group's copper does not clear): the caller lays the part alone.
    `prog`: its PROGRESS (a Stages), a share each round of each part. Returns (tracks, vias, failed_nets), as the
    method does"""
    QF = ctx.QF
    ref = footprint.reference
    prog = prog or Stages()
    n_lays = PARTNER_ROUNDS * len(group)
    print(f"QFN lattice method: {ref} laid with its partner(s) {', '.join(r for r in group if r != ref)} -- "
          f"{group[0]} planned first, {PARTNER_ROUNDS} round(s)", flush=True)
    lat_t0 = time.time()
    names = ctx.names
    # (a lane's end at a partner's exit: a net of the two parts alone -- a net another part has keeps its nearest pad)
    own = {frozenset((a_, b_)): own_nets(pcb_data, a_, b_) for a_ in group for b_ in group if a_ != b_}
    res, held = {}, {}
    for rnd in range(PARTNER_ROUNDS):
        last = rnd == PARTNER_ROUNDS - 1
        for r in group:
            others = [o for o in group if o != r and o in res]
            board = _with_copper(pcb_data, [t for o in others for t in res[o]['cop']['tracks']],
                                 [v for o in others for v in res[o]['cop']['vias']])
            ends = {k: [o, e[1], e[2], e[0], e[4]] for o in others for k, e in res[o]['rep']['exits'].items()
                    if names.get(k) in own[frozenset((r, o))]} or None
            j_ = rnd * len(group) + group.index(r)
            kw = dict(partners=[o for o in group if o != r], ends=ends, cross=held if r == group[0] else None,
                      plan=r == group[0], prog=prog.span(0.9 * j_ / n_lays, 0.9 * (j_ + 1) / n_lays,
                                                         f'round {rnd + 1}/{PARTNER_ROUNDS}, {r}: '))
            got = _ladder(ctx, board, r, **kw) if last else _first_lay(ctx, board, r, **kw)
            if not got['ok']:
                print(f"QFN lattice method: the partner group cannot be laid -- {r} in round {rnd + 1}: {got['fallback']} "
                      f"({got['why'][:200]}); {ref} laid alone", flush=True)
                return None
            res[r] = got
        # (the first part's pairs the partners laid after it agree with: whether their legs cross there, kept)
        held = {}
        for nm_, v in (res[group[0]]['rep'].get('pairs') or {}).items():
            oth = [res[o]['rep']['pairs'][nm_] for o in group[1:] if nm_ in (res[o]['rep'].get('pairs') or {})]
            if 'legs_cross' in v and oth and all(o_.get('ok') and 'legs_cross' in o_ for o_ in oth):
                held[tuple(v['nets'])] = v['legs_cross']
    lat_secs = round(time.time() - lat_t0, 2)
    # ---- the pairs left to the route: each part's pair copper its legs' stubs (qfn_lattice.leave_pairs_to_route)
    for r in group:
        res[r]['cop'] = ctx.QL.leave_pairs_to_route(res[r]['rep'], res[r]['cop'])[0]
    # ---- the group's copper as one, graded at the classes the step leaves: a lane that took a rung, of no class of
    # its own, at the rung's (a net two parts lay is one net: the class its rung declares is the net's)
    step, nc = ctx.step, ctx.nc
    rung_c = {}
    for r in group:
        for k, sz in res[r]['at'].items():
            nid = names.get(k)
            if nid is not None and nid not in nc:
                rung_c[nid] = min(rung_c.get(nid, step['clearance']), sz['clearance'])

    def c_of(n):
        return rung_c[n] if n in rung_c else max(step['clearance'], nc.get(n, 0.0))
    tracks = [t for r in group for t in res[r]['cop']['tracks']]
    vias = [v for r in group for v in res[r]['cop']['vias']]
    prog.report(0.9, "checking that the group's copper clears the board")
    bad = clearance_refusals(pcb_data, tracks, vias, lambda na, nb: max(c_of(na), c_of(nb)), ctx.h2h, ctx.edge,
                             rules=ctx.rules)
    if bad:
        print(f"QFN lattice method: the partner group's copper does not clear as one ({'; '.join(bad)[:300]}); "
              f"{ref} laid alone", flush=True)
        return None
    # ---- the lanes' ends on the route's grid (_grid_tips)
    tracks, off_grid, moved = _grid_tips(ctx, pcb_data, group, tracks, vias, c_of,
                                         pairs=_left_pairs(ctx, [res[r]['rep'] for r in group]))
    # ---- each part's lanes with no way: the stub fanout for those nets alone, on the board with the group's copper
    board = _with_copper(pcb_data, tracks, vias)
    stub = {}
    for i_, r in enumerate(group):
        st, sv, stubbed, still, board = _stub_no_way(ctx, pcb_data.footprints[r], board, res[r], c_of, skip=group,
                                                     prog=prog.span(0.91 + 0.07 * i_ / len(group),
                                                                    0.91 + 0.07 * (i_ + 1) / len(group)))
        tracks += st
        vias += sv
        stub[r] = (stubbed, still)
    grid_ends = _note_grid(ctx, pcb_data, group, tracks, vias, moved)
    # ---- what the group laid, disclosed and recorded
    rungs = {r: _rungs_kept(ctx, r, res[r]) for r in group}
    from fab_notes import apply_stamps_in_memory, print_via_protection_record, via_protection_stamps
    stamps, record = via_protection_stamps(vias, [], pcb_data)
    apply_stamps_in_memory(stamps)
    print_via_protection_record(record, 'QFN lattice')
    secs = round(time.time() - t0, 2)
    entries = {}
    for r in group:
        mates_ = [o for o in group if o != r]
        _note_laid(r, res[r], *stub[r], rungs[r],
                   ('the lattice laid the part' if r == ref else f"the lattice laid the part in {ref}'s step")
                   + f" with its partner(s) {', '.join(mates_)}" + (', planned first' if r == group[0] else ''),
                   secs, lat_secs, partners=mates_,
                   **({'grid_ends': dict(grid_ends, off=[k for k in grid_ends['off'] if k.split('.')[0] == r])}
                      if grid_ends else {}))
        entries.update(_record(r, res[r], *stub[r], rungs[r], partners=mates_))
    from protected_nets import note_qfn_lattice_parts
    note_qfn_lattice_parts(entries)
    for r in group:
        _say(r)
    failed = [k for r in group for k in stub[r][1]]
    return QF._hole_rule_pass(footprint, pcb_data, (tracks, vias, failed), ctx.a.get('via_size'))


def _twin_joins(ctx, pcb_data, ref, laid):
    """STACKED TWINS JOINED IN THE BODY (lattice_array.plan_twin_joins): part `ref`'s joins with each stacked twin the
    lattice models that is neither laid nor fanned yet, nor joined already, planned at the step's sizes and kept where
    each net's join clears the board and the other joins (clearance_refusals, at the classes the step leaves) and its via
    keeps the same-net pad clearance -- a net
    whose join does not is left as the twins leave it unjoined. Returns (tracks, vias, {twin: [net names joined]})"""
    RE = ctx.RE
    tracks, vias, said = [], [], {}
    if not RE.TWIN_JOINS:
        return tracks, vias, said
    twins = [t for t in RE.stacked_twins(pcb_data, ref) if t not in laid and RE._row_geometry(pcb_data, t) is not None
             and not _fanned(pcb_data, pcb_data.footprints[t])]
    if not twins or _fanned(pcb_data, pcb_data.footprints[ref]):
        return tracks, vias, said
    rules = _rules_for(ctx, ctx.QL.grid_for(pcb_data, ref))(ctx.step)
    nc, step = ctx.nc, ctx.step
    (getattr(ctx, 'prog', None) or Stages()).report(None, f"joining {ref}'s stacked twin(s) {', '.join(twins)} in the body")

    def c_of(na, nb):
        return max(step['clearance'], nc.get(na, 0.0), nc.get(nb, 0.0))
    board = pcb_data
    for t in twins:
        sh = RE.twin_shared(board, ref, t)
        if not sh or any(n in sh for n in RE.twin_joins(board, ref)):
            continue
        tr, vi = RE.plan_twin_joins(board, ref, t, rules)
        while tr or vi:
            bad = {r_['a'] for r_ in clearance_refusals(board, tr, vi, c_of, ctx.h2h, ctx.edge, limit=None, named=True,
                                                        rules=ctx.rules)}
            bad |= {vi[k]['net_id'] for k in _near_own_pad(board, vi, _own_pad_clearance(ctx, board))}
            if not bad:
                break
            tr = [x for x in tr if x['net_id'] not in bad]
            vi = [x for x in vi if x['net_id'] not in bad]
        if not vi:
            continue
        names = {v['net_id']: board.nets[v['net_id']].name for v in vi}
        own = {n: RE.twin_lane_owner(board, ref, t, n, sh[n][1], sh[n][3]) for n in names}
        tracks += tr
        vias += vi
        board = _with_copper(board, tr, vi)
        said[t] = sorted(names.values())
        print(f"QFN lattice method: {ref} and its stacked twin {t}: {len(vi)} of {len(sh)} shared net(s) joined in the "
              f"body, one via each -- laned out by {ref} {sum(1 for o in own.values() if o == ref)}, by {t} "
              f"{sum(1 for o in own.values() if o == t)}, by neither {sum(1 for o in own.values() if o is None)}"
              + (f"; not joined: {', '.join(sorted(board.nets[n].name for n in sh if n not in names))[:200]}"
                 if len(vi) < len(sh) else ''), flush=True)
    return tracks, vias, said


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
    global LAST_OFF_GRID
    LAST_OFF_GRID = None
    # (PROGRESS: the whole run as one rising fraction -- this module's docstring)
    upto(a.get('progress_callback'), 1.0, 1)
    prog = Stages(a.get('progress_callback'), prefix=f'QFN {ref}: ')
    prog.report(0.0, 'the lattice fan-out: reading the part')
    LAST_IGNORED[:] = ignored_settings(footprint, a)
    for k_ in [k_ for k_ in LAST_RUNGS if k_ == ref or k_.startswith(ref + '_')]:
        LAST_RUNGS.pop(k_)

    lat_secs = [None]

    def stubs(fallback, why, **over):
        LAST_IGNORED.clear()            # (the stub fanout reads them all)
        note_path(ref, 'stubs', why, fallback=fallback, secs=round(time.time() - t0, 2),
                  **({'lattice_secs': lat_secs[0]} if lat_secs[0] is not None else {}))
        _say(ref)
        prog.report(None, f'the stub fanout lays the part ({fallback}): {why}'[:160])
        # (the stub fanout's own progress on from where the lattice left the bar)
        cb_ = prog.span(prog.at(), 1.0).callback()
        out = QF.stub_fanout(footprint, pcb_data, via_span=via_span, via_span_type=via_span_type,
                             **dict(a, **over, **({'progress_callback': cb_} if cb_ else {})))
        LAST_PARTS[ref]['secs'] = round(time.time() - t0, 2)
        return out

    # ---- a part the lattice laid in an earlier step: nothing laid again
    from protected_nets import read_qfn_lattice_parts_for_pcb_data
    laid = read_qfn_lattice_parts_for_pcb_data(pcb_data)
    if ref in laid:
        note_path(ref, 'already-laid', 'the lattice laid this part in an earlier step (the qfn_lattice_parts record)'
                  + (f" with its partners {', '.join(laid[ref]['partners'])}" if isinstance(laid[ref], dict)
                     and laid[ref].get('partners') else '') + '; nothing laid again', secs=0.0,
                  finished=_finished(QF, pcb_data, ref))
        _say(ref)
        return [], [], []
    if via_span:
        return stubs('via-span', 'a via span was asked for; the lattice lays through vias only')
    if a.get('escape_method', 'stub') == 'underpad' or a.get('allow_via_in_pad'):
        return stubs('via-in-pad', 'the step asks for vias at or in the pads (' + ', '.join(
            f for f, on in (('--escape-method underpad', a.get('escape_method') == 'underpad'),
                            ('--allow-via-in-pad', a.get('allow_via_in_pad'))) if on) + '); the lattice lays none')
    try:
        QL, RE = _lattice_modules()
    except (Exception, SystemExit) as e:                                          # noqa: BLE001
        return stubs('error', f'the lattice could not load: {type(e).__name__}: {e}'[:300])
    if RE.qfn_geometry(footprint) is None:
        return stubs('unmodelled', f'the lattice cannot model this part: {why_not_modelled(footprint)}')
    if LAST_IGNORED:
        print(f"QFN lattice method: {ref}'s lanes are laid together; the stub fanout's settings are not read: "
              f"{', '.join(LAST_IGNORED)}", flush=True)
    prog.report(0.005, 'the lattice fan-out: the step\'s sizes, classes and rules')
    # (the step's clearance and track raised to the rule regions the part and its partners stand in, as the stub
    # fanout raises its own: _region_floors. The stub fanout, where it lays the part, reads them itself from `a`)
    a_lat, track_floor = _region_floors(pcb_data, ref, a)
    ctx = _step_context(pcb_data, a_lat, QL, RE, QF, track_floor,
                        parts=[r for r in dict.fromkeys([ref] + list(partner_group(pcb_data, ref))) if r in pcb_data.footprints])
    ctx.prog = prog
    ctx.own_pad = _own_pad_clearance(ctx, pcb_data)
    # ---- THE PINS WHOSE WAY OUT THE BOARD CARRIES ALREADY (_finished), read before this step's own joins and dives: no
    # lane for them; a part with no other pin that joins anything is laid nothing
    ctx.finished = {ref: _finished(QF, pcb_data, ref)}
    if _wants_nothing(pcb_data, ref, ctx.finished[ref]):
        note_path(ref, 'already-laid', 'every pin of it that joins anything has its way out on the board already; nothing laid',
                  secs=time.time() - t0, finished=ctx.finished[ref])
        _say(ref)
        return [], [], []
    # ---- STACKED TWINS JOINED IN THE BODY: the joins laid first, the part's lattice on the board with them (the stub
    # fanout, where it lays the part, on the board without them)
    jt, jv, joined = _twin_joins(ctx, pcb_data, ref, laid)
    board0 = pcb_data
    if jv:
        pcb_data = _with_copper(pcb_data, jt, jv)
    # ---- PARTNERS: the part's group laid together, every part of it recorded laid (a partner the lattice laid in an
    # earlier step, or fanned there, left out); the part alone where the group cannot be laid
    group = partner_group(pcb_data, ref)
    if group:
        out_ = sorted(r for r in group if r != ref and (r in laid or _fanned(pcb_data, pcb_data.footprints[r])))
        if out_:
            print(f"QFN lattice method: {', '.join(out_)} of {ref}'s partners laid or fanned in an earlier step; left out",
                  flush=True)
            group = partner_group(pcb_data, ref, exclude=set(out_))
        # (...and each partner's own pins that have their way already; one with no other is none of the group's)
        ctx.finished.update({r: _finished(QF, board0, r) for r in group if r != ref})
        done_ = {r for r in group if r != ref and _wants_nothing(board0, r, ctx.finished[r])}
        if done_:
            group = partner_group(pcb_data, ref, exclude=set(out_) | done_)
    def dive(rs):
        # (A LANE WHOSE DESTINATION STANDS UNDER ITS OWN PINS DIVES THERE: _dives, laid before the lattice, whose lanes
        # keep off it -- the dived pins no lanes of its: rules 'dive_pins')
        dt_, dv_, dd_ = _dives(ctx, pcb_data, rs)
        ctx.dive_pins = {r_: set(v_) for r_, v_ in dd_.items()}
        if dv_:
            from fab_notes import apply_stamps_in_memory, print_via_protection_record, via_protection_stamps
            stamps_, record_ = via_protection_stamps(dv_, [], pcb_data)
            apply_stamps_in_memory(stamps_)
            print_via_protection_record(record_, 'QFN lattice dives')
        return dt_, dv_, dd_
    if len(group) > 1:
        for r in group:
            for k_ in [k_ for k_ in LAST_RUNGS if k_ == r or k_.startswith(r + '_')]:
                LAST_RUNGS.pop(k_)
        dt, dv, dd = dive(group)
        got = _group_fanout(ctx, footprint, _with_copper(pcb_data, dt, dv) if dd else pcb_data, group, t0,
                            prog=prog.span(0.01, 0.97))
        if got is not None:
            for r, ds in dd.items():
                if r in LAST_PARTS:
                    LAST_PARTS[r]['dives'] = dict(ds)
            for r in group:
                if r in LAST_PARTS and ctx.finished.get(r):
                    LAST_PARTS[r]['finished'] = ctx.finished[r]
            return (jt + dt + list(got[0]), jv + dv + list(got[1]), got[2])
        for r in group:
            if r != ref:
                LAST_PARTS.pop(r, None)
            for k_ in [k_ for k_ in LAST_RUNGS if k_ == r or k_.startswith(r + '_')]:
                LAST_RUNGS.pop(k_)
    dt, dv, dd = dive([ref])
    if dd:
        pcb_data = _with_copper(pcb_data, dt, dv)
    # (where a partner group was tried and could not be laid, the part alone from where the bar stands)
    res = _ladder(ctx, pcb_data, ref, prog=prog.span(0.01, 0.9) if len(group) < 2 else prog.creep(share=0.85))
    lat_secs[0] = res['lat_secs']
    if not res['ok']:
        ctx.dive_pins = {}
        pcb_data = board0
        return stubs(res['fallback'], res['why'])
    # ---- the pairs left to the route: their copper the legs' stubs (qfn_lattice.leave_pairs_to_route)
    res['cop'] = QL.leave_pairs_to_route(res['rep'], res['cop'])[0]
    tracks, vias = list(res['cop']['tracks']), list(res['cop']['vias'])
    # ---- the lanes' ends on the route's grid (_grid_tips)
    tracks, off_grid, moved = _grid_tips(ctx, pcb_data, [ref], tracks, vias, res['graded'](res['at']),
                                         pairs=_left_pairs(ctx, [res['rep']]))
    # ---- the lanes with no way: the stub fanout for those nets alone, kept where each net's stubs clear
    st, sv, stubbed, still, _board = _stub_no_way(ctx, footprint, _with_copper(pcb_data, tracks, vias), res,
                                                  res['graded'](res['at']), prog=prog.span(0.9, 0.98))
    tracks += st
    vias += sv
    grid_ends = _note_grid(ctx, pcb_data, [ref], tracks, vias, moved)
    # ---- what the lattice laid, disclosed and recorded
    rungs_kept = _rungs_kept(ctx, ref, res)
    from fab_notes import apply_stamps_in_memory, print_via_protection_record, via_protection_stamps
    stamps, record = via_protection_stamps(vias, [], pcb_data)
    apply_stamps_in_memory(stamps)
    print_via_protection_record(record, 'QFN lattice')
    prog.report(1.0, f"the lattice laid {res['rep']['lanes'] - len(still)} of {res['rep']['lanes']} lane(s)")
    _note_laid(ref, res, stubbed, still, rungs_kept, 'the lattice laid the part', round(time.time() - t0, 2), res['lat_secs'],
               **({'twin_joins': joined} if joined else {}), **({'grid_ends': grid_ends} if grid_ends else {}),
               **({'dives': dict(dd[ref])} if dd.get(ref) else {}),
               **({'finished': ctx.finished[ref]} if ctx.finished[ref] else {}))
    from protected_nets import note_qfn_lattice_parts
    note_qfn_lattice_parts(_record(ref, res, stubbed, still, rungs_kept))
    _say(ref)
    failed = list(still)
    return QF._hole_rule_pass(footprint, board0, (jt + dt + tracks, jv + dv + vias, failed), a.get('via_size'))
