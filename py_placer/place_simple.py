#!/usr/bin/env python3
"""Place a board by function, simply: groups, one objective, annealed.

    python3 -X utf8 py_placer/place_simple.py board.kicad_pcb placed.kicad_pcb \\
        --groups groups.json --intent intent.json [--seed 0] [--json report.json]
    python3 -X utf8 py_placer/place_simple.py board.kicad_pcb 's{seed}.kicad_pcb' \\
        --groups groups.json --intent intent.json [--jobs 4] [--json 's{seed}.json']

An OUT carrying {seed}, with no seed named, places the default seeds: 6
started scattered, then 6 with each group gathered (`--scattered`,
`--clustered`, and the opt-in `--anchored`), one process each, and names the
`--judge` (6) legal seeds for a judging route, printed and written to
judge.json beside the boards: those `check_floorplan --intent` grades
without an error and `check_assembly --baseline` grades buildable first,
then the fewest such defects, each lot by lowest cost.
`--seeds LIST` places the seeds it lists instead, and names the judged ones
the same way.

1. GROUPS: the groups file (`check_groups.py`), each claimed part (a
   crystal and its load caps, an intent `proximity[]` subject, a template
   member) folded into its partner's group -- a whole group when its anchor
   is claimed, and a group so emptied is dropped with its own hints, said
   once per run and in judge.json's `fold`. A group is a set of parts kept together:
   the objective's group term keeps it in one piece, whatever shape the
   free space gives it. A group's `near`,
   `apart` and `edge` hints are soft terms of the objective; its `side`, and
   every face the intent declares, is applied first (the writer's flip).
2. The parts the file locks stay put (connectors on their edges, mounting
   holes: whatever the enclosure or a mating part decides), and so does
   every part the intent seats at a declared pose (`fixed_poses[]`, from
   the design brief or mechanical.json), written there first -- and so does
   a cover's connector whose standoff cannot move, seated where it puts the
   standoff at its length, at the seed's turn among the legal ones (#1507,
   `Intent.cover_connector_poses`); every other
   part starts at a random place on the board, or, for a seed named in
   `--clustered-seeds`, with each group's members gathered round one random
   point. An unlocked edge part (a
   connector, receptacle, switch or test pad, by its declared `class`, else
   its inferred one) the intent declares on an edge
   (`edge_connectors[]` with an `edge`) is held to that edge
   (`placement/edge_seat.py`): its mating face out, flush with the low
   end of its overhang band (and, where an armed setback reads its drawn
   body, that body flush), and the anneal only slides it along the edge
   (and turns it, when it has no mating face). Parts declared on one edge
   that cannot all stand there together keep the most that fit, the
   earlier declared on a tie; the rest are placed as any other part, and
   the edge is reported once (`oversubscribed`): the intent's to fix, not a
   seed's. A part seated on one edge near a corner walls the other edge's
   line where it stands wherever it seats. The intent's keep-outs and
   zones bind every part through the anneal's overlap term.
3. ANNEAL: one cost (`placement/simple.py`) -- signal and rail trees,
   crossings, claims and each claim's `max_mm` limit (a crystal at its
   pins), decaps spread over their own group's supply pins,
   each group's gap tree, the halo in front of fine-pitch parts' pads,
   airwires over foreign pads, routing congestion, and the intent's decap
   limits where it grades them at error -- lowered by simulated
   annealing (`placement/simple_anneal.py`), MOVES_PER_PART moves per
   movable part from `--seed`, so the same board, inputs and seed give the
   same placement. A run that leaves a part with no legal pose (a big part
   wedged between fixed ones on a full board) is run again from a fresh
   start, up to RESTARTS times, the first legal placement kept (a part too
   big for the usable area at either quarter turn does not count against
   it): a run that got stuck is a worse arrangement than a fresh one that
   did not, so the fresh start is worth its time. The last run, if it
   never comes clean, is mended where it stands instead
   (`simple_anneal.Annealer.repair`: its overlaps shoved apart), so no part
   is left illegal that a shove frees; when no run is legal, the one that
   left the fewest parts illegal is kept, the earlier on a tie. On
   ch32v003_usb (22 movable parts) the whole run takes about 2.5 s.
   The intent's decap limits are a soft term, so a seed can end a fraction
   of a mm past one: each limit still broken is WARNED (rail, cap, pin, the
   distance against the limit; none with `--decap-limit-weight 0`, which
   leaves the limits to check_floorplan) and carried in the report as `decap_residual`,
   and `--repair-decaps` first moves each such cap to the nearest legal pose
   inside its limit that worsens no other limit, naming the cap no legal pose
   frees (`placement/decap_repair.py`). A BGA's far-face parts under its ball
   field are counted too (`bga_field`), and a `proximity` claim that names no
   pads but a limit is WARNED, being priced over legs the grade does not read
   (`claim_arity`).

LEGALISE ONLY (`--legalise-only`, #1756): no scatter and no anneal. The
board's own poses are kept, and only the parts that are not legal to KICAD'S
STANDARD where they stand move (`simple_anneal.legalise`). The standard is
the authoritative checkers', each part of it their own function: pad or
drawn copper past the outline (check_assembly's gate, check_drc's census),
pad / hole / graphic-copper clearance at check_drc's clearance model
(`LegalityContext.pair_shortfall`), a body inside another or a frame pin
under a courtyard (check_assembly), the board's rule-area keep-outs and the
intent's keep-outs and zones (the floorplan grade's errors), and courtyard
overlap as `check_assembly --baseline <the input>` grades it
(`legality.CourtyardCensus`, under the project's own courtyards_overlap
severity): a pair the board already had is not fixed, a pair a move would
create is refused. Closer than place_simple's own courtyard spacing is NOT
illegal; that spacing is only preferred for a pose a part moves to, when
one keeping it is within 0.5 mm of the nearest. The illegal parts move one at
a time, the move that makes the most of the others legal first (the part
that overlaps several, not each of those it overlaps), each to its nearest
pose meeting the standard -- an edge-seated part slid along its edge, any
other walked out to 6 mm at its own turn, then at its others -- and a part
no such pose frees mended by the anneal's repair, shoves only, first with
every legal part held as a wall, then letting it shove a legal part only to
another legal pose. Three rules bind every move:
a part that was legal never ends illegal, no intent decap limit or claim
`max_mm` ends further past its limit (a floorplan ERROR no route clears),
and no part ends more than 6 mm (`simple_anneal.LEGALISE_REACH`) from where
the board put it; an edge-seated
part is never shoved, only slid along its edge. A part those rules leave no
legal pose is left where it is and named (exit 4), never flung across the
board or mended by breaking a neighbour. A legal part not shoved is not
written at all, so a legal board comes back with every pose as it was. Locks, declared
poses and faces, and the #1300 courtyard fallback apply as in an anneal; no
part is flipped to a face of our choosing. It places ONE board: `--seeds`,
an OUT carrying {seed} with no `--seed`, the start lists and counts,
`--moves` and `--preview` are refused, and `--seed` is only the repair's
random stream. The log names each part moved and how far, and the report
says `mode` (`legalise-only`, else `anneal`), `start` (`board`) and
`legalised` (moved, count, max_mm, illegal_before, illegal_after, repaired,
broken); its `illegal` and `illegal_why` are by KiCad's standard. For a
mostly-good placement -- a human layout, a seed after hand edits -- that
wants fixing, not re-placing.

Before any seed, the intent's plan is checked once (`floorplan.plan_check`,
what `check_floorplan --plan-only` runs; in the parent of a `--seeds` run):
its WARNs are printed once, and an ERROR -- a plan no arrangement can
satisfy, an unresolved block among them -- refuses the run (#1468).

Exit codes: 0 placed, 2 unreadable input, a part in two groups, a plan ERROR,
or a face the
board cannot take (two declarations disagree, or a KiCad-locked part is
declared on the other face or at another pose), 4 placed with parts left
illegal, or with a declared pose that is not legal (`refused`) or an edge
that cannot seat all its declared parts together (`oversubscribed`) -- each
the same in every seed, so it is not counted against the seed and the judge
still names seeds.
"""
#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['placement', 'combined'], 'kind': 'actor'}

import _path  # noqa: F401  (py_placer -> py_router/py_tools on sys.path)

#: The anneal's default length per movable part, set by the time budget:
#: ch32v003_usb (22 movable parts) anneals in about 2 s. More moves still pay
#: (`--moves`); fewer leave the run cooling too fast.
MOVES_PER_PART = 500
#: Further anneals, each from a fresh start, when one leaves parts illegal.
RESTARTS = 2
#: mm a part's courtyard may come within of a neighbour's when no run gives it
#: a legal pose at the board clearance: the part is then legal at that
#: closeness (reported as `tight`), and only then -- the board clearance is
#: broken only where it is the one thing between the board and buildable.
TIGHT_CLEARANCE_MM = 0.01
#: The default seeds (an OUT carrying {seed}, no seed named): how many are
#: placed with each start, and how many of the legal ones of lowest
#: `final.cost` are named for a judging route. Over 11 boards, 6 scattered + 6
#: clustered with the 6 cheapest judged shipped fewer open nets and vias than
#: 24 scattered with 12 judged, in half the time; judging all 12 shipped worse
#: (the judge errs more with more to choose from).
SCATTERED_SEEDS = 6
CLUSTERED_SEEDS = 6
JUDGED_SEEDS = 6
#: A part whose pad copper reaches further than this (mm) past its drawn
#: courtyard is named before the anneal (#1386), for information only: a
#: courtyard pair is graded courtyard on courtyard, as KiCad grades it
#: (#1588), so such a pad gates nothing by itself. It is held out of
#: keep-outs, and a neighbour may stand over it. KLC's courtyard margin is
#: 0.25 mm, so a reach past this is more than a drawing's rounding.
PAD_REACH_NOTE_MM = 0.3
#: Anchored seeds (`--anchored`) are opt-in, numbered after the clustered ones.
#: Over 10 boards, 6 scattered + 6 anchored routed better than the default
#: seeds on two (covg blocking 3.1 -> 0.1, bitaxe) and worse on three (tigard,
#: argus, librevna), so the default has none.
ANCHORED_SEEDS = 0

import argparse
import json
import os
import shutil
import sys
import tempfile
import time

from kicad_parser import parse_kicad_pcb  # noqa: E402


def face_targets(intent, blocks, doc, pcb):
    """`(sides, conflicts)`: the face each part must be on -- every face the
    intent declares (`floorplan.declared_side_claims`) and each group's
    `side` -- and the parts two declarations put on different faces."""
    from placement import floorplan
    claims = {r: list(rows) for r, rows in
              floorplan.declared_side_claims(intent, blocks).items()
              if r in pcb.footprints}
    for g in doc['groups']:
        if g.get('side') in ('F', 'B'):
            for r in g['refs']:
                if r in pcb.footprints:
                    claims.setdefault(r, []).append((g['side'], f"group {g['name']}"))
    return floorplan.declared_sides(claims)


def hints(doc, state, movable, args, intent=None):
    """The groups file's `near`, `apart` and `edge` hints as cost-model
    terms, each over every member the board has (fixed members included);
    a hint whose members are all fixed is a constant and is left out. And
    the intent's `links[]` / `chains[]` (#1477), each a `within` term on its
    two sets of parts: nothing within its `max_mm`, `LINK_WEIGHT` per mm
    past it, the two groups never merged."""
    from placement.simple import LINK_WEIGHT
    members = {g['name']: [r for r in g['refs'] if r in state.parts] for g in doc['groups']}
    mov = set(movable)
    out, seen = [], set()
    for g in doc['groups']:
        a = members[g['name']]
        if not a:
            continue
        if g.get('edge') and any(r in mov for r in a):
            out.append({'key': f"edge:{g['name']}:{g['edge']}", 'kind': 'edge', 'a': a,
                        'b': None, 'edge': g['edge'], 'weight': args.edge_weight})
        for kind, w in (('near', args.near_weight), ('apart', args.apart_weight)):
            for other in g.get(kind) or ():
                b = members.get(other) or []
                pair = (kind,) + tuple(sorted((g['name'], other)))
                if not b or pair in seen or not any(r in mov for r in a + b):
                    continue
                seen.add(pair)
                out.append({'key': f"{kind}:{pair[1]}:{pair[2]}", 'kind': kind, 'a': a,
                            'b': b, 'edge': None, 'weight': w})
    import fnmatch
    names = sorted(state.parts)
    for ln in (intent.links if intent is not None else ()):
        a, b = ([r for r in names if any(fnmatch.fnmatchcase(r, p) for p in ln[k])]
                for k in ('a', 'b'))
        if a and b and any(r in mov for r in a + b):
            # `pads` (#1819): a named part is measured from those pads
            pads = {r: tuple(v) for r, v in (ln.get('pads') or {}).items() if r in a + b}
            out.append({'key': f"link:{ln['name']}", 'kind': 'within', 'a': a, 'b': b,
                        'edge': None,
                        'weight': LINK_WEIGHT * float(ln.get('weight', 1.0)),
                        'max_mm': float(ln['max_mm']), 'link': ln['name'],
                        **({'pads': pads} if pads else {})})
    return out


def build(pcb, board, doc, base, args, intent=None, blocks=None, fixed=(),
          estimate_skip=()):
    """`(state, model, movable, notes)` for the board, its groups and its
    base intent (the JSON for its claims; the loaded `intent`, with its
    resolved `blocks`, for its keep-outs and zones)."""
    from list_nets import board_floor_knobs
    from placement import floorplan as fp
    from placement.edge_seat import seat_state
    from placement.grouping import (BoardView, claim_rows, decap_conflicts,
                                    fold_groups, fold_text, group_of, is_ground)
    from placement.simple import Model
    notes = []
    clearance, edge, _ = board_floor_knobs(board)
    # a part that draws no courtyard is seated on an estimated one (#1300),
    # except the parts named in estimate_skip (place_simple's fallback)
    state = seat_state(pcb, board, intent, blocks, clearance, edge, fixed,
                       estimate_courtyards=True, estimate_skip=estimate_skip)
    movable = sorted(r for r, p in state.parts.items() if not p.locked)
    # claims: the intent's own, and each crystal at its IC's oscillator pins
    rows, xnotes = claim_rows(pcb, base)
    notes += xnotes
    # datasheet templates (`placement.templates`): each member joins its
    # chip's group, as a claimed part joins its partner's
    from placement.templates import validate as validate_templates
    # ... and each declared cover's standoffs, held at their lengths from
    # its connector the same way (#1443, `Intent.cover_templates`)
    tmpls = (list(intent.templates) + intent.cover_templates() if intent is not None
             else validate_templates(base.get('templates')))
    tmembers = {m['ref'] for t in tmpls for m in t['members']}
    for t in tmpls:
        refs = [m['ref'] for m in t['members'] if m['ref'] in state.parts]
        mv = [r for r in refs if r in movable]
        held = [r for r in refs if r not in movable]
        if mv:
            notes.append(f"template {t['anchor']}: {', '.join(mv)} seated as drawn and "
                         f"carried with it")
        if held:
            # a member that cannot move is neither seated nor carried (#1507)
            notes.append(f"template {t['anchor']}: {', '.join(held)} cannot move: "
                         + ("the anchor is held where they are" if t['anchor'] not in movable
                            else "the anchor is pulled toward them by the template cost "
                                 "alone, never seated there"))
    fold = fold_groups(doc, rows, tmpls)
    doc = fold['doc']
    moved_line, dissolved_lines = fold_text(fold)
    notes += ([moved_line] if moved_line else []) + dissolved_lines
    groups = []
    for g in doc['groups']:
        members = [r for r in g['refs'] if r in state.parts]
        if len(members) >= 2 and any(r in movable for r in members):
            groups.append((g['name'], members))
    claims, limits, padless, weights = [], [], [], []
    for c in rows:
        s, p = str(c['ref']), str(c['near'])
        if s not in pcb.footprints or p not in pcb.footprints:
            continue
        pads = c.get('pads') or {}
        sp = [q for q in pcb.footprints[s].pads
              if q.net_id and (not pads.get(s) or str(q.pad_number) in map(str, pads[s]))]
        legs = []
        for q in sp:
            pp = [str(o.pad_number) for o in pcb.footprints[p].pads if o.net_id == q.net_id
                  and (not pads.get(p) or str(o.pad_number) in map(str, pads[p]))]
            if pp:
                legs.append((str(q.pad_number), pp))
        if legs:
            claims.append((s, p, legs))
            m = c.get('max_mm')
            limits.append(float(m) if isinstance(m, (int, float)) else None)
            weights.append(float(c.get('weight', 1.0)))
            if isinstance(m, (int, float)) and not pads.get(s) and len(legs) > 1:
                padless.append((s, p, float(m), legs))
    # decaps: each cap from a supply rail to ground, matched to that rail's
    # supply pins (`simple.Model._sites`) by the rule check_groups reports by
    # (`BoardView.decaps`) -- not a claimed part, and not a cap whose IC is in
    # another group (an RC cap beside its button, not a decap)
    view = BoardView(pcb)
    exempt = {str(c['ref']) for c in rows} | tmembers | {
        c['cap'] for c in decap_conflicts(doc, view)}
    supply = view.supply_pins()
    # a decap serves its own group's IC when the group has one on its rail:
    # an LDO's output cap belongs at the LDO, not at the MCU's VDD pin
    gof = group_of(doc)
    decaps, decap_pins, foreign = [], {}, set()
    for r, nid in sorted(view.decaps().items()):
        if r in state.parts and r not in exempt:
            decaps.append((r, nid))
            serves = view.decap_pins(r)
            own = [q for q in serves if gof.get(q[0]) == gof.get(r)]
            if own:
                decap_pins[r] = own
            else:
                foreign.add(r)
                if serves != supply[nid]:
                    decap_pins[r] = serves     # a stacked cap: its owners' pins only
    for r, nid in decaps:
        pins = decap_pins.get(r) or supply[nid]
        notes.append(f"decap {r} on "
                     + '|'.join(pcb.nets[n].name for n in view.decap_rails()[r]) + " serves "
                     + ', '.join(sorted({ic for ic, _n in pins}))
                     + (" (no IC of its group is on its rail)" if r in foreign else ""))
    # a claim with a limit and no `pads` is priced over every shared-net pad,
    # while check_floorplan grades the ONE closest pad pair (#1426)
    model_arity = []
    rail_names = {pcb.nets[i].name for i in view.rails}
    for s, p, m, legs in padless:
        nets = sorted({q.net_name for q in pcb.footprints[s].pads
                       if q.net_id and str(q.pad_number) in {l[0] for l in legs}})
        model_arity.append({'ref': s, 'near': p, 'max_mm': m, 'legs': len(legs),
                            'nets': nets,
                            'rails': [n for n in nets if n in rail_names]})
    # congestion counts every net that is routed as tracks: all but ground,
    # which is poured as a plane
    cnets = sorted(n for n in state.net_refs if n and not is_ground(pcb.nets[n].name))
    # the intent's keep_away[] rules (#1476), their sides resolved as the
    # grade resolves them (`floorplan.rule_keep_away`)
    ka_rules = []
    if intent is not None and intent.keep_away:
        from keep_away import parse_keep_away_rules, resolve_rule_sides
        from placement.simple import KEEP_AWAY_WEIGHT
        for entry in intent.keep_away:
            rule = parse_keep_away_rules(entry['rule'])[0]
            (agg, vic, _g), = resolve_rule_sides(pcb, (rule,))[0]
            if agg and vic:
                ka_rules.append((float(rule.gap), set(agg), set(vic)))
    # the intent's declared rails (#1478): supplies priced as rails whatever
    # their fan-out, beside the ones the fan-out rule finds
    declared_rails = set()
    if intent is not None and intent.rails:
        import fnmatch
        named = {nid: n.name for nid, n in pcb.nets.items() if nid and n.name}
        for row in intent.rails:
            for pat in row['nets']:
                hit = {nid for nid, nm in named.items() if fnmatch.fnmatchcase(nm, pat)}
                if not hit:
                    print(f"  WARNING: {row['source']}: {pat!r} matches no net on this "
                          f"board, so it prices nothing")
                declared_rails |= hit
        added = sorted(named[n] for n in declared_rails - set(view.rails))
        if added:
            notes.append(f"rails declared: {', '.join(added)} priced as rails "
                         f"(--rail-weight {args.rail_weight:g}) whatever their fan-out")
    # the intent's arrays[] rows are graded, never seated (#1479)
    from placement.arrays import graded_only_warning
    _rows = graded_only_warning(intent.arrays if intent is not None else None)
    if _rows:
        print(f"  WARNING: {_rows}")
    model = Model(state, pcb, rails=set(view.rails) | declared_rails, claims=claims,
                  decaps=decaps, supply=supply, decap_pins=decap_pins,
                  groups=groups, congestion_weight=args.congestion_weight,
                  track_pitch=args.track_pitch, congestion_nets=cnets,
                  rail_weight=args.rail_weight,
                  ground_nets={n for n in view.rails if is_ground(pcb.nets[n].name)},
                  ground_weight=args.ground_weight, pad_weight=args.pad_weight,
                  crossing_weight=args.crossing_weight, claim_weight=args.claim_weight,
                  decap_weight=args.decap_weight, group_weight=args.group_weight,
                  hints=hints(doc, state, movable, args, intent),
                  halo_coef=args.halo_coef, halo_weight=args.halo_weight,
                  claim_limits=limits, claim_limit_weight=args.claim_limit_weight,
                  claim_weights=weights,
                  templates=tmpls, template_weight=args.template_weight,
                  keep_away=ka_rules)
    if model.ka:
        notes.append(f"keep_away priced: {len(model.ka)} rule(s) over "
                     f"{len(model._ka_parts)} part(s), {KEEP_AWAY_WEIGHT:g} per mm short "
                     f"of each gap")
    model.claim_arity = model_arity
    # the fold, as data: the same in every seed, reported once per run (#1467)
    model.fold = ({'moved': {r: list(ft) for r, ft in sorted(fold['moved'].items())},
                   'dissolved': fold['dissolved']} if fold['moved'] else {})
    model.tmpl_tolerance = {t['anchor']: t.get('tolerance_mm') for t in tmpls}
    # the unlocked parts the intent declares on an edge, seated there; an
    # edge that cannot hold all its declared parts together seats the most
    # that fit and records itself (`edge_oversubscribed`)
    model.edge_seats, model.edge_unseated, model.edge_oversubscribed = {}, {}, []
    if intent is not None:
        from placement import edge_seat
        stood = ({r: (p.x, p.y, p.rot) for r, p in state.parts.items()}
                 if getattr(args, 'legalise_only', False) else None)
        model.edge_seats, snotes, model.edge_unseated = edge_seat.seats(
            state, pcb, board, intent, set(movable), crowded=model.edge_oversubscribed)
        notes += snotes
        # #1756: --legalise-only keeps the board's poses; a seated part is
        # slid onto its edge only when it is not legal where it stands
        for r in sorted(model.edge_seats) if stood else ():
            state.parts[r].ensure_rotation(stood[r][2])
            state.apply_move(r, *stood[r])
    # the intent's decap limits, where it grades them at error: priced as the
    # grade measures them (the tether gate's terms), per mm past each limit
    if intent is not None and args.decap_limit_weight > 0:
        from placement.quench import TetherGateView
        spec = {k: v for k, v in fp.tether_gate_spec(intent).items()
                if k in ('decap_distance', 'decap_pin_distance')}
        if spec:
            model.set_limits(TetherGateView(pcb, board, state.parts, spec), args.decap_limit_weight)
            notes.append(f"decap limits priced: {len(model._lterms)} term(s) ("
                         + ', '.join(f"{k} {v['limit']:g} mm" for k, v in sorted(spec.items())) + ")")
    return state, model, movable, notes


def _line(t):
    groups = ', '.join(f"{n} {v:.1f}" for n, v in t['per_group'].items() if v > 0.05)
    hints = ', '.join(f"{n} {v:.1f}" for n, v in t['per_hint'].items() if v > 0.05)
    return (f"cost {t['cost']:.1f} (wire {t['wire']:.1f} mm, {t['crossings']} crossings, "
            f"claims {t['claims']:.1f}, "
            + (f"{t['claim_broken']} claim limit(s) broken, " if t.get('claim_broken') else "")
            + f"decaps {t['decaps']:.1f}, "
            + (f"template {t['template']:.1f} mm, " if t.get('template') else "")
            + (f"{t['decap_broken']} decap limit(s) broken, " if t.get('decap_broken') else "")
            + f"halo {t['halo']:.2f}, "
            f"pad hits {t['pad_hits']:.0f}, congestion {t['congestion']:.2f}, "
            f"groups {t['groups']:.1f}" + (f": {groups}" if groups else "")
            + f", hints {t['hints']:.1f}" + (f": {hints}" if hints else "") + ")")


def _floorplan(board, intent):
    """The placed board's floorplan as the judge and `board_score --intent`
    grade it (`board_score.score_floorplan`: check_floorplan --intent, its
    ERROR findings): `{'errors': N, 'rules': [...]}`, or `{'errors': None,
    'reason': ...}` when check_floorplan could not grade the board. A route
    cannot clear such an error (a decap past its pin limit), so a seed that
    carries one cannot be DONE as placed (#1296)."""
    from board_score import score_floorplan
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with tempfile.TemporaryDirectory(prefix='place_simple_fp_') as tmp:
        fp = score_floorplan(root, board, intent, tmp)
    if not fp.get('ran'):
        return {'errors': None, 'reason': fp.get('reason')}
    return {'errors': fp['count'], 'rules': sorted({str(r) for r in fp.get('violations') or ()})}


def _assembly(board, baseline, intent):
    """The placed board's assembly verdict as the judge and `board_score
    --baseline` grade it (`board_score.score_assembly`: check_assembly
    against the board this seed was placed from, so a courtyard pair a moved
    part entered gates): `{'blocking': N, 'buildable': bool, 'fired': [...]}`
    -- `blocking` is board_score's assembly count, 0 when buildable -- or
    `{'blocking': None, 'reason': ...}` when check_assembly could not grade
    the board. No route can make a NOT BUILDABLE placement buildable, so a
    seed that is one cannot be DONE as placed."""
    from board_score import score_assembly
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with tempfile.TemporaryDirectory(prefix='place_simple_asm_') as tmp:
        asm = score_assembly(root, board, intent, tmp, baseline=baseline)
    if not asm.get('ran'):
        return {'blocking': None, 'reason': asm.get('reason')}
    fired = sorted(k for k, v in (asm.get('conjuncts') or {}).items()
                   if isinstance(v, int) and not isinstance(v, bool) and v)
    return {'blocking': asm['count'], 'buildable': asm['buildable'], 'fired': fired}


def _asm_text(asm):
    """'NOT BUILDABLE (courtyard_blocking)', '' when buildable or absent."""
    if not asm:
        return ''
    if asm.get('blocking') is None:
        return f"assembly not graded ({asm.get('reason')})"
    if asm.get('buildable'):
        return ''
    return f"NOT BUILDABLE ({', '.join(asm.get('fired') or ()) or 'check_assembly'})"


def arity_text(rec):
    """One WARNING body for a `proximity` claim with a limit and no `pads`
    (`build`'s `claim_arity` rows, #1426)."""
    rails = f" (rail nets: {', '.join(rec['rails'])})" if rec['rails'] else ''
    return (f"proximity {rec['ref']} near {rec['near']} (max {rec['max_mm']:g} mm) names no "
            f"pads: it is priced over {rec['legs']} shared-net pad legs on "
            f"{', '.join(rec['nets'])}{rails}, but check_floorplan grades the ONE closest "
            f"pad pair, so the objective can call it broken while the grade passes it; "
            f"name the facing pads in `pads` so both read the same ones")


def settled(pcb, state, model, movable):
    """The run place_simple keeps, once it is chosen: a no-op the placement
    movie hooks (`placement_story.install`), since the kept run may be one
    built before the last."""


def _face_board(base, pcb, choice, out_dir, tag, board):
    """`base` written to `out_dir` with each part of `choice` ({ref: why}) on
    the other face of the one it has in `pcb` (the writer's flip, at its
    pose), the board's siblings beside it; the new path."""
    from placement.faces import face_of, other
    from placement.portfolio import copy_siblings
    from placement.writer import write_placed_output
    out = os.path.join(out_dir, f"{tag}_{os.path.basename(base)}")
    fps = pcb.footprints
    write_placed_output(base, out, [
        {'reference': r, 'new_x': round(fps[r].x, 6), 'new_y': round(fps[r].y, 6),
         'new_rotation': (fps[r].rotation or 0.0) % 360.0, 'new_side': other(face_of(fps[r]))}
        for r in sorted(choice)])
    copy_siblings(board, out)
    return out


def _bga_field(path):
    """`placement.escape.ball_field_census` of the placed board at `path`:
    the far-face parts under each ball grid's field (#1425); [] when none, or
    when the board cannot be read back."""
    from placement.escape import ball_field_census
    try:
        return ball_field_census(parse_kicad_pcb(path))
    except (OSError, ValueError):
        return []


def _field_text(rec):
    """'U1 (17x17 balls at 0.8 mm): 40 B.Cu part(s) centred under its ball
    field, 26 in its outer 4 rows'."""
    from placement.escape import ESCAPE_RINGS
    return (f"{rec['bga']} ({rec['balls']} balls at {rec['pitch']:g} mm): {rec['parts']} "
            f"{rec['face']} part(s) centred under its ball field, {rec['outer']} in its "
            f"outer {ESCAPE_RINGS} rows (the rows a fan-out escapes through)")


def _fp_text(fp):
    """'3 floorplan error(s) (decap_pin_distance)', '' when clean or absent."""
    e = (fp or {}).get('errors')
    if e is None and fp:
        return f"floorplan not graded ({fp.get('reason')})"
    return f"{e} floorplan error(s) ({', '.join(fp.get('rules') or ())})" if e else ''


def illegal_reason(st, model, r):
    """Why part `r` is illegal where it stands (#1540): the first check that
    fails, in the order `ok` asks them -- its edge seat, the seat predicate
    (`seeder.pose_ok`: the outline, a keep-out, an exclusive zone, then
    `candidate_valid`'s neighbours), then the intent's claims on it, with the
    distance or the area past each claim's own threshold. A part only
    "no legal pose found" for used to be all a log said, while it was, say,
    15 mm outside its block's zone."""
    from placement.legality import BOARD_TOL
    from placement.simple import legal
    p = st.parts[r]
    pose = (p.x, p.y, p.rot)
    rects = p.grade_rects(*pose)
    if r in model.edge_seats:
        from placement.edge_seat import legal_on_edge
        if not legal_on_edge(st, r, pose):
            return 'no legal seat on its declared edge'
    elif not legal(st, r, *pose):
        if st.edge_gate.rect_outside_amount(
                rects[0], skip_rings=st._owned_rings(r)) > BOARD_TOL:
            return 'its courtyard is off the board'
        from placement.seeder import cover_holes_past
        holes = cover_holes_past(st, r, *pose)
        if holes:       # #1823
            return '; '.join(f"its cover's hole {k + 1} is {mm:.3f} mm past the outline"
                             for k, mm in holes)
        ko = st.keepout_blockers(r, rects)
        if ko:
            return 'inside keep-out ' + ', '.join(repr(k) for k in ko)
        ex = st.exclusive_blockers(r, rects)
        if ex:
            return 'inside the exclusive zone of block(s) ' + ', '.join(repr(z) for z in ex)
        veto = st.candidate_veto(r, *pose)
        if veto is not None:
            return '%s%s' % (veto[0], f' vs {veto[1]}' if veto[1] else '')
        return 'its pad or drawn copper reaches past the outline'
    spec = st.intent_spec_for(r)
    out = []
    for v, t in zip(st.intent_terms(r, rects) if spec else (), spec or ()):
        if v <= t.threshold:
            continue
        if t.rule == 'zone_containment':
            out.append(f"outside the zone of block {t.name!r} by {v:.2f} mm "
                       f"(tolerance {t.threshold:g} mm)")
        elif t.rule == 'zone_exclusive':
            out.append(f"{v:.2f} mm2 inside the exclusive zone of block {t.name!r}")
        else:
            out.append(f"inside keep-out {t.name!r}")
    return '; '.join(out) or 'no legal pose'


def plan_refusal(board, intent_path, groups_doc):
    """#1468: `floorplan.plan_check` once per run, before any seed is
    placed -- in the parent of a `--seeds` run, never per seed. Its WARNs
    are printed here, once; its ERRORs refuse the run, since each is a plan
    no arrangement can satisfy (`plan_check`'s contract) and placing seeds
    against one only spends their time to learn it. Returns 2, the code of
    every input this script refuses before writing anything, or None to go
    on.

    A `block_unresolved` block whose `group` names a group of the groups
    file (`blocks[].group` takes the board's own groups only, #1469) is
    answered with that group's refs, ready to paste into the block's
    `refs`."""
    from placement import floorplan
    from placement.groups import parse_sources
    try:
        intent = floorplan.load_intent(intent_path)
        pcb = parse_kicad_pcb(board)
        clearance, edge = floorplan.resolved_floors(board)
        found, _measured = floorplan.plan_check(
            intent, pcb, board, group_sources=parse_sources('auto'),
            clearance=clearance, board_edge_clearance=edge)
    except floorplan.UntrustworthyOutline:
        return None         # the seeds' own state refuses such an outline
    errors = [v for v in found if v.severity == floorplan.ERROR]
    for v in found:
        if v.severity != floorplan.ERROR:
            print(f"  PLAN [warn] {v.rule}: {v.message}")
    if not errors:
        return None
    file_groups = {g['name']: g['refs'] for g in (groups_doc or {}).get('groups', ())}
    for v in errors:
        print(f"  PLAN [ERROR] {v.rule}: {v.message}", file=sys.stderr)
        g = (v.measured or {}).get('group')
        if v.rule == 'block_unresolved' and g in file_groups:
            print(f"    {g!r} is a group of the groups file: write its parts as "
                  f"the refs of block {v.block!r} -- \"refs\": "
                  f"{json.dumps(list(file_groups[g]))}", file=sys.stderr)
    print(f"place_simple: the plan is refused before any seed is placed -- "
          f"{len(errors)} plan error(s), each one no placement can satisfy. "
          f"Fix the intent; "
          f"`check_floorplan.py {board} --intent {intent_path} --plan-only` "
          f"checks it without placing. Nothing was written.", file=sys.stderr)
    return 2


def _seed_list(spec):
    """'0-3' or '0,1,2,3' (or a mix: '0-2,7') -> [0, 1, 2, 3]."""
    out = []
    for part in str(spec).split(','):
        part = part.strip()
        if '-' in part:
            lo, hi = part.split('-', 1)
            out += list(range(int(lo), int(hi) + 1))
        elif part:
            out.append(int(part))
    return out


def start_lists(scattered, clustered, anchored):
    """(--clustered-seeds, --anchored-seeds) of a run of these start counts,
    numbered as the default seeds are: the scattered seeds from 0, then the
    clustered, then the anchored; None for a count of 0."""
    c0 = scattered + clustered
    return (f'{scattered}-{c0 - 1}' if clustered else None,
            f'{c0}-{c0 + anchored - 1}' if anchored else None)


def _many_seeds(ap, a):
    """`--seeds` (or the default seeds): each seed a `--seed` run of this
    script in its own process, `--jobs` at a time, every other option passed
    through as parsed; then the seeds to judge (`_name_judged`). Exit 2 if any
    seed failed outright, else 4 if any left parts illegal, else 0."""
    import subprocess
    try:
        seeds = _seed_list(a.seeds)
    except ValueError:
        print(f"place_simple: --seeds {a.seeds!r} is not a list like 0-3 or 0,1,2,3",
              file=sys.stderr)
        return 2
    if not seeds or len(set(seeds)) != len(seeds):
        print(f"place_simple: --seeds {a.seeds!r} names no seed or one twice", file=sys.stderr)
        return 2
    many = len(seeds) > 1
    if many and ('{seed}' not in a.out or (a.json and '{seed}' not in a.json)):
        print("place_simple: with several --seeds, OUT (and --json) must carry {seed}",
              file=sys.stderr)
        return 2
    skip = {'help', 'board', 'out', 'seed', 'seeds', 'jobs', 'json',
            'scattered', 'clustered', 'anchored', 'judge', 'plan_checked'}
    passed = []
    for act in ap._actions:
        if act.dest in skip or not act.option_strings:
            continue
        val = getattr(a, act.dest)
        if act.nargs == 0:      # a switch: its name alone
            if val:
                passed.append(act.option_strings[0])
        elif val is not None:
            passed += [act.option_strings[0], str(val)]
    jobs = max(1, a.jobs or min(len(seeds), 4))
    runs = []
    for s in seeds:
        out = a.out.format(seed=s)
        js = a.json.format(seed=s) if a.json else None
        for p in (out, js):
            if p and os.path.dirname(p):
                os.makedirs(os.path.dirname(p), exist_ok=True)
        # -u (#1541): the seed's stdout is its s<S>.log, block-buffered
        # otherwise, so the anneal's progress and estimate lines would reach
        # the file only when 8 kB had piled up or the seed exited
        cmd = ([sys.executable, '-u', '-X', 'utf8', os.path.abspath(__file__), a.board, out]
               + passed + ['--seed', str(s), '--plan-checked']
               + (['--json', js] if js else []))
        runs.append((s, out, cmd))
    # #1443: measure the parts' heights once, here, so the seeds read the
    # cached measurement instead of each exporting the board at once
    try:
        import contextlib
        import io
        from kicad_parser import parse_kicad_pcb
        from placement import heights
        with contextlib.redirect_stdout(io.StringIO()):
            heights.for_board(parse_kicad_pcb(a.board), a.board)
    except Exception:                                        # noqa: BLE001
        pass
    print(f"place_simple: seeds {', '.join(map(str, seeds))} ({jobs} at a time)")
    live, done, summaries = [], {}, {}
    pending = list(runs)
    while pending or live:
        while pending and len(live) < jobs:
            s, out, cmd = pending.pop(0)
            log = open(os.path.splitext(out)[0] + '.log', 'w', encoding='utf-8')
            live.append((s, out, log, subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)))
        fin = [x for x in live if x[3].poll() is not None]
        if not fin:
            time.sleep(0.2)
            continue
        s, out, log, proc = fin[0]
        live.remove(fin[0])
        rc = proc.returncode
        log.close()
        done[s] = rc
        summary = None
        with open(os.path.splitext(out)[0] + '.log', encoding='utf-8') as f:
            for line in f:
                if line.startswith('JSON_SUMMARY: '):
                    summary = json.loads(line[len('JSON_SUMMARY: '):])
        if summary:
            summaries[s] = summary
            fin = summary['final']
            ill = summary.get('illegal') or []
            why = summary.get('illegal_why') or {}
            start = summary.get('start')
            fpt = seed_findings(summary)
            print(f"  seed {s}{f' ({start})' if start in ('clustered', 'anchored') else ''}: "
                  f"cost {fin['cost']:.1f}, {summary['moves']} moves in "
                  f"{summary['seconds']['anneal']} s"
                  + (", illegal: " + ', '.join(f"{r} ({why[r]})" if r in why else r
                                                for r in ill) if ill else '')
                  + (f", {fpt}" if fpt else '') + f" -> {out}")
        else:
            print(f"  seed {s}: exit {rc}, no summary (see {os.path.splitext(out)[0]}.log)")
    _name_judged(a, seeds, summaries)
    rcs = set(done.values())
    return 2 if rcs - {0, 4} else (4 if 4 in rcs else 0)


def pad_reach_text(wide, locked=()):
    """The pre-flight line for `wide` ({ref: mm}), the parts whose pad copper
    reaches more than `PAD_REACH_NOTE_MM` past their drawn courtyard (#1386);
    None when there are none. Information, not a prediction: a seed prints
    it, and a run of several seeds prints it once."""
    if not wide:
        return None
    return (f"pad copper reaches more than {PAD_REACH_NOTE_MM:g} mm past the drawn "
            "courtyard: " + ', '.join(
                f"{r} {v:.2f} mm" + (' (locked)' if r in locked else '')
                for r, v in sorted(wide.items()))
            + "; courtyards are graded as drawn, as KiCad grades them, so a "
              "neighbour may stand over such a pad; keep-outs hold the copper "
              "(#1588)")


def judge_order(reports):
    """`{seed: report}` (each seed's summary or `--json` report) -> its legal
    seeds in judging order: the placement's own defects first -- floorplan
    errors plus check_assembly's blocking count, summed as board_score sums
    them -- then `final.cost` (#1296).

    A seed check_floorplan grades with an ERROR cannot be DONE as placed, and
    the limit it breaks often lowers its cost (it stopped paying to hold the
    cap in), so by cost alone it was named first: gp14 board 05 judged
    [8, 7, 3, 4, 9, 5] with s8 three decaps past their pin limit, and the
    judge kept s8. Such a seed is ranked below every seed that grades clean,
    not dropped: when none grades clean, the fewest errors are still judged
    rather than nothing. A seed whose floorplan was not graded ranks after
    every graded one. A seed that left a part illegal is never judged.

    A NOT BUILDABLE seed is the same kind of defect: no route makes it
    buildable, and the anneal reports `illegal []` while check_assembly gates
    a courtyard pair it does not model (the mixer's seeds, every one NOT
    BUILDABLE on its potentiometers' bodies). Its assembly count joins the
    floorplan errors. A report written before the assembly grade existed
    counts 0; one check_assembly could not grade ranks with the ungraded."""
    def rank(s):
        e = (reports[s].get('floorplan') or {}).get('errors')
        asm = reports[s].get('assembly')
        b = 0 if asm is None else asm.get('blocking')
        return (e is None or b is None, (e or 0) + (b or 0),
                reports[s]['final']['cost'], s)
    return sorted((s for s, r in reports.items() if not r.get('illegal')), key=rank)


def links_past(report):
    """The intent links (#1477) `report` (a seed's summary or `--json`
    report) leaves past their `max_mm`: its `links` rows, in order. A row
    written before `past` was recorded is read off its rounded gap."""
    return [ln for ln in report.get('links') or ()
            if ln.get('past', ln['gap_mm'] > ln['max_mm'] + 1e-9)]


def seed_findings(summary):
    """What a run of several seeds prints of one seed's own findings on its
    line: its floorplan errors, its assembly, its far-face parts in a ball
    grid's outer rows and each intent link it leaves past its `max_mm`
    (#1632); '' when there are none."""
    return ', '.join(t for t in (
        _fp_text(summary.get('floorplan')), _asm_text(summary.get('assembly')),
        *(f"{r['outer']} {r['face']} part(s) in {r['bga']}'s outer rows"
          for r in summary.get('bga_field') or () if r['outer']),
        *(f"link {ln['link']} {ln['gap_mm']:.2f} mm, past its {ln['max_mm']:g} mm"
          for ln in links_past(summary))) if t)


def link_warnings(seeds, summaries, judge):
    """One line per intent link a reporting seed leaves past its `max_mm`
    (#1632): the seeds past it with their gaps, the seeds holding it, and
    whether a judged seed breaks a link another seed holds. A link is priced,
    not held, and check_floorplan grades it a WARN unless the intent's
    `severity.link` promotes it, so without these lines the run's output
    never names it and the judge ranks a seed past it no lower."""
    done = [s for s in seeds if s in summaries]
    rows = {}                               # link -> {seed: row}
    for s in done:
        for ln in summaries[s].get('links') or ():
            rows.setdefault(ln['link'], {})[s] = ln
    out = []
    for name, per in rows.items():
        past = [s for s in done if s in per and per[s] in links_past(summaries[s])]
        if not past:
            continue
        held = [s for s in done if s in per and s not in past]
        lim = per[past[0]]['max_mm']
        line = (f"link {name} is past its {lim:g} mm in seed(s) "
                + ', '.join(f"{s} ({per[s]['gap_mm']:.2f} mm)" for s in past)
                + (f"; held in seed(s) {', '.join(map(str, held))}" if held else
                   "; no seed holds it"))
        if judge and judge[0] in past and held:
            line += f"; the first judged seed, {judge[0]}, breaks it while another holds it"
        if per[past[0]].get('severity', 'warn') == 'error':
            out.append(line + "; the intent's `severity.link` makes it a floorplan error, "
                       "which the judge ranks by")
        else:
            out.append(line + "; check_floorplan grades a link a WARN unless the intent's "
                       "`severity.link` promotes it, so the judge ranks a seed no lower "
                       "for it")
    return out


def _illegal_every_seed(seeds, summaries):
    """`{ref: {seed: reason}}`: the parts every seed that reported left
    illegal (#1540), each with its reason per seed. Empty when a seed
    reported none of them, or fewer than two seeds reported."""
    done = [s for s in seeds if s in summaries]
    if len(done) < 2:
        return {}
    common = set(summaries[done[0]].get('illegal') or ())
    for s in done[1:]:
        common &= set(summaries[s].get('illegal') or ())
    return {r: {str(s): (summaries[s].get('illegal_why') or {}).get(r) for s in done}
            for r in sorted(common)}


def placement_grade(summary):
    """'defect' when a seed's summary carries floorplan errors or an
    assembly blocking count above 0 (the seeds judge_seeds skips unless
    --seeds names them, #1645), 'clean' when both are graded 0, else
    'ungraded'. A report written before the assembly grade existed counts
    0 there, as `judge_order` counts it."""
    e = (summary.get('floorplan') or {}).get('errors')
    asm = summary.get('assembly')
    b = 0 if asm is None else asm.get('blocking')
    if e or b:
        return 'defect'
    return 'clean' if e == 0 and b == 0 else 'ungraded'


def judged_counts_text(k, judge, n_legal, grade):
    """The parenthesis of place_simple's `judge seeds` line, built from the
    run's own counts (#1824): how many seeds are named of how many are legal
    (`--judge` k at most) and how many of them graded buildable and
    floorplan-clean. When none did, it says judge_seeds routes none of them
    unless --seeds names them."""
    if not judge:
        return f"no legal seed to judge, --judge {k}"
    n = {g: sum(1 for s in judge if grade[s] == g) for g in ('clean', 'defect', 'ungraded')}
    head = f"{len(judge)} of {n_legal} legal seed(s), --judge {k}"
    if n['clean'] == len(judge):
        return f"{head}; each graded buildable and floorplan-clean, lowest cost first"
    if n['defect'] == len(judge):
        return (f"{head}; NONE graded buildable and floorplan-clean, so judge_seeds "
                f"routes none of them unless --seeds names them; fewest defects first, "
                f"then lowest cost")
    parts = [f"{n['clean']} graded buildable and floorplan-clean"]
    if n['defect']:
        parts.append(f"{n['defect']} with a placement defect, which judge_seeds skips "
                     f"unless --seeds names it")
    if n['ungraded']:
        parts.append(f"{n['ungraded']} not graded")
    return (f"{head}; " + ', '.join(parts)
            + "; graded before not graded, fewest defects first, then lowest cost")


def _name_judged(a, seeds, summaries):
    """A run of several seeds' last step: the `--judge` legal seeds to judge
    (`judge_order`), printed and written to `judge.json` beside the seeds'
    boards (`judge` in judging order; `clean` the judged seeds graded
    buildable and floorplan-clean, which the printed line counts (#1824);
    `scattered`, `clustered`, `anchored` and
    `illegal` list the seeds by start and verdict, `illegal_why` each illegal
    seed's parts with the check each fails and `illegal_every_seed` the parts
    illegal in every seed, WARNED once (#1540), `refused` and
    `oversubscribed` the intent's own faults, the same in every seed and
    each WARNED once, `pad_overhang` the parts whose pad copper reaches past
    their drawn courtyard (#1386), the same in every seed and said once,
    `fold` the parts that follow a claim into their partner's group and the
    groups that emptied, likewise said once,
    `floorplan` each seed's
    floorplan errors, `assembly` its check_assembly blocking count, `links`
    its intent links (each one's gap, `max_mm`, `past` and graded
    `severity`; a link past its limit is WARNED once, naming its seeds,
    #1632), and
    `baseline` the board the seeds were placed from, which judge_seeds hands
    quick_score so the fast route's score grades assembly the same way)."""
    legal = judge_order({s: summaries[s] for s in seeds if s in summaries})
    judge = legal[:a.judge]
    grade = {s: placement_grade(summaries[s]) for s in legal}
    clean_legal = [s for s in legal if grade[s] == 'clean']
    doc = {'judge': judge,
           # the judged seeds graded buildable and floorplan-clean, both
           # counts 0 (#1824); judge_seeds skips a judged seed with either
           # count above 0 unless --seeds names it
           'clean': [s for s in judge if grade[s] == 'clean'],
           'scattered': [s for s in seeds if summaries.get(s, {}).get('start')
                         not in ('clustered', 'anchored')],
           'clustered': [s for s in seeds if summaries.get(s, {}).get('start') == 'clustered'],
           'anchored': [s for s in seeds if summaries.get(s, {}).get('start') == 'anchored'],
           'illegal': [s for s in seeds if summaries.get(s, {}).get('illegal')],
           # #1540: each illegal seed's parts and why, keyed by seed
           'illegal_why': {str(s): summaries[s].get('illegal_why')
                           or {r: None for r in summaries[s]['illegal']}
                           for s in seeds if summaries.get(s, {}).get('illegal')},
           # ...and the parts illegal in EVERY seed that reported, said once:
           # the same part in every seed is a finding about the run, not a seed
           'illegal_every_seed': _illegal_every_seed(seeds, summaries),
           # the declared poses refused, the same in every seed: the
           # intent's to fix, not a seed's
           'refused': next((summaries[s]['refused'] for s in seeds
                            if summaries.get(s, {}).get('refused')), {}),
           # and the edges that cannot seat all their declared parts
           # together, likewise
           'oversubscribed': next((summaries[s]['oversubscribed'] for s in seeds
                                   if summaries.get(s, {}).get('oversubscribed')), []),
           # the parts whose pad copper reaches past their drawn courtyard,
           # likewise ({ref: mm}, #1386)
           'pad_overhang': next((summaries[s]['pad_overhang'] for s in seeds
                                 if summaries.get(s, {}).get('pad_overhang')), {}),
           # the claims priced over legs the grade does not read, likewise (#1426)
           'claim_arity': next((summaries[s]['claim_arity'] for s in seeds
                                if summaries.get(s, {}).get('claim_arity')), []),
           # the parts that follow a claim into their partner's group and the
           # groups that emptied, likewise (#1467)
           'fold': next((summaries[s]['fold'] for s in seeds
                         if summaries.get(s, {}).get('fold')), {}),
           # each placed seed's check_floorplan --intent errors (None: not
           # graded), keyed by seed as JSON keys must be
           'floorplan': {str(s): (summaries[s].get('floorplan') or {}).get('errors')
                         for s in seeds if s in summaries},
           # each placed seed's check_assembly blocking count (0 buildable,
           # None not graded) against the board it was placed from
           'assembly': {str(s): (summaries[s].get('assembly') or {}).get('blocking')
                        for s in seeds if s in summaries},
           # each placed seed's template members past their tolerance (#1387)
           'template_off': {str(s): summaries[s].get('template_off') or []
                            for s in seeds if s in summaries},
           # each placed seed's far-face parts under a ball field (#1425)
           'bga_field': {str(s): summaries[s].get('bga_field') or []
                         for s in seeds if s in summaries},
           # each placed seed's intent links, every row with its gap and
           # whether it is past its max_mm (#1632)
           'links': {str(s): summaries[s].get('links') or []
                     for s in seeds if s in summaries},
           'baseline': (os.path.abspath(a.board) if getattr(a, 'board', None)
                        else None)}
    path = os.path.join(os.path.dirname(a.out.format(seed=seeds[0])), 'judge.json')
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(doc, f, indent=1)
    print(f"place_simple: judge seeds {', '.join(map(str, judge)) or 'none'} "
          f"({judged_counts_text(a.judge, judge, len(legal), grade)}) -> {path}")
    of_legal = f"{len(clean_legal)} of {len(legal)} legal seed(s)"
    for s in judge:
        asm = summaries[s].get('assembly') or {}
        if asm.get('blocking'):
            print(f"  WARNING: seed {s} is judged {_asm_text(asm)}: it cannot be DONE as "
                  f"placed ({of_legal} buildable and floorplan-clean); "
                  f"judge_seeds skips it unless --seeds names it")
        elif asm and asm.get('blocking') is None:
            print(f"  WARNING: seed {s} is judged with its {_asm_text(asm)}: grade it with "
                  f"check_assembly --baseline before keeping it")
        fp = summaries[s].get('floorplan') or {}
        if fp.get('errors'):
            print(f"  WARNING: seed {s} is judged with {_fp_text(fp)}: it cannot be DONE "
                  f"as placed ({of_legal} buildable and floorplan-clean); judge_seeds "
                  f"skips it unless --seeds names it")
        elif fp and fp.get('errors') is None:
            print(f"  WARNING: seed {s} is judged with its {_fp_text(fp)}: grade it with "
                  f"check_floorplan --intent before keeping it")
    for line in link_warnings(seeds, summaries, judge):
        print(f"  WARNING: {line}")
    for rec in doc['claim_arity']:
        print(f"  WARNING: {arity_text(rec)}")
    note = next((summaries[s]['pad_overhang_note'] for s in seeds
                 if summaries.get(s, {}).get('pad_overhang_note')), None)
    if note:
        print(f"  NOTE: (every seed) {note}")
    if doc['fold']:
        from placement.grouping import fold_text
        moved_line, dissolved_lines = fold_text(doc['fold'])
        print(f"  NOTE: (every seed) {moved_line}")
        for line in dissolved_lines:
            print(f"  WARNING: {line}")
    for r, why in sorted(doc['refused'].items()):
        print(f"  WARNING: {r}'s declared pose is not legal, in every seed: "
              f"{'; '.join(why)}")
    for r, per in sorted(doc['illegal_every_seed'].items()):
        print(f"  WARNING: {r} is illegal in every seed: "
              + '; '.join(f"seed {s}: {w or 'no reason recorded'}" for s, w in per.items()))
    from placement.edge_seat import crowding_text
    for rec in doc['oversubscribed']:
        print(f"  WARNING: {crowding_text(rec)}")


def legalise_refusal(a):
    """Why `--legalise-only` (#1756) cannot run with the rest of `a`, or
    None. It places ONE board from the poses it has, so whatever chooses
    among seeds or starts, or sets an anneal's length, has nothing to act
    on."""
    if a.preview:
        return "keeps the board's poses; --preview draws an annealed seed"
    if a.seeds:
        return ("places one board, the same one for every seed but the repair's "
                "stream: name one --seed, not --seeds")
    if a.seed is None and '{seed}' in a.out:
        return "places one board: OUT carries {seed} with no --seed named"
    for flag, v in (('--clustered-seeds', a.clustered_seeds),
                    ('--anchored-seeds', a.anchored_seeds), ('--scattered', a.scattered),
                    ('--clustered', a.clustered), ('--anchored', a.anchored)):
        if v is not None:
            return f"starts from the board's own poses, so {flag} (a start) does not apply"
    if a.moves:
        return "runs no anneal, so --moves does not apply"
    return None


def legalised_summary(rec):
    """The report's `legalised` key (#1756): None outside --legalise-only."""
    if rec is None:
        return None
    mm = [m['mm'] for m in rec['moved'].values()]
    return {'moved': rec['moved'], 'count': len(mm),
            'max_mm': round(max(mm), 4) if mm else 0.0,
            'illegal_before': rec['illegal_before'],
            'illegal_after': rec.get('illegal_after', []), 'repaired': rec['repaired'],
            'broken': rec.get('broken', []),
            'seconds': rec['seconds']}


def legalised_text(rec):
    """'2 of 5 illegal part(s) moved, at most 0.75 mm' and the like."""
    sm = legalised_summary(rec)
    if not sm['count'] and not sm['illegal_before']:
        return "every part already legal, nothing moved"
    return (f"{len(sm['illegal_before'])} part(s) illegal as the board has them, "
            f"{sm['count']} moved, at most {sm['max_mm']:.3f} mm"
            + (f" ({len(sm['repaired'])} by the repair)" if sm['repaired'] else ""))


def build_parser():
    """The command line, also the one place the weights' defaults live."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('board', help='the board; the parts it locks stay put')
    ap.add_argument('out', help='the placed board to write')
    ap.add_argument('--groups', default=None,
                    help='the groups file (check_groups.py). Omitted: no groups, '
                         'the netlist alone, and no groups file is written')
    ap.add_argument('--intent', default=None,
                    help='the emitted intent (check_floorplan --emit-intent): its '
                         'proximity claims, keep-outs, zones, declared faces and decap '
                         'limits. Omitted: an empty intent held in memory, and no '
                         'intent file is written')
    ap.add_argument('--thermal-bottom', action='store_true',
                    help='lowest copper layer of the stack stays free of '
                         'components (default off)')
    ap.add_argument('--rf-surrogate', action='store_true',
                    help='score moves of parts on an RF net with the published '
                         'model; refuse to run if the model cannot load')
    ap.add_argument('--crossing-weight', type=float, default=2.0,
                    help='mm of wire one airwire crossing costs (default 2)')
    ap.add_argument('--claim-weight', type=float, default=1.0,
                    help='per mm of a claimed pad to its partner pad (default 1)')
    ap.add_argument('--claim-limit-weight', type=float, default=10.0,
                    help="per mm a claimed pad is past its claim's max_mm, pad edge to "
                         "its partner pad as the grade measures it (a crystal leg past "
                         "8.1 mm of its IC pin, a load cap past 2.2 mm of its crystal); "
                         "a move of the partner carries the parts holding their limits "
                         "at it (default 10; 0 leaves the limits unpriced)")
    ap.add_argument('--template-weight', type=float, default=100.0,
                    help="per mm a datasheet-template member's pads are, on average, from "
                         "where the intent's `templates[]` puts them for its chip's pose "
                         "(default 100); the members are seated there before the anneal and "
                         "carried with every move of the chip")
    ap.add_argument('--decap-weight', type=float, default=2.0,
                    help='per mm of a decap to the supply-pin site it is matched to '
                         '(default 2)')
    ap.add_argument('--decap-limit-weight', type=float, default=10.0,
                    help='per mm past an intent decap limit it grades at error '
                         '(decaps.max_distance_mm, max_pin_distance_mm), measured as the '
                         'grade measures it (default 10; 0 leaves the limits unpriced)')
    ap.add_argument('--repair-decaps', action='store_true', default=None,
                    help='after the anneal, move each cap still past an intent decap limit to '
                         'the nearest legal pose inside it, when that makes no other limit '
                         'worse (default: off). Either way a limit still broken is WARNED, '
                         'naming the rail, cap, pin and the distance reached')
    ap.add_argument('--group-weight', type=float, default=5.0,
                    help='per mm of gap in a group\'s tree over its members\' '
                         'courtyards (default 5)')
    ap.add_argument('--near-weight', type=float, default=2.0,
                    help='per mm of gap between two groups the groups file puts '
                         '`near` each other (default 2)')
    ap.add_argument('--apart-weight', type=float, default=5.0,
                    help='per mm two groups kept `apart` come within 3 mm of each '
                         'other (default 5)')
    ap.add_argument('--edge-weight', type=float, default=2.0,
                    help="per mm a group with an `edge` is from that board edge "
                         "(default 2)")
    ap.add_argument('--halo-coef', type=float, default=0.25,
                    help='mm of halo per net leaving by a side (default 0.25)')
    ap.add_argument('--halo-weight', type=float, default=10.0,
                    help='cost per mm^2 of a halo shortfall (default 10)')
    ap.add_argument('--rail-weight', type=float, default=0.3,
                    help='per mm of a supply rail\'s tree: less than a signal\'s 1, '
                         'being wide or poured, but not nothing (default 0.3)')
    ap.add_argument('--ground-weight', type=float, default=0.02,
                    help='per mm of ground\'s tree: a plane, each pad only drops a '
                         'via, so almost nothing (default 0.02)')
    ap.add_argument('--pad-weight', type=float, default=2.0,
                    help='per crossing of a tree edge over a foreign pad, a through-hole '
                         'pad counting twice (default 2)')
    ap.add_argument('--congestion-weight', type=float, default=5.0,
                    help='per mm^2 of routing overflow squared, summed over a 0.5 mm '
                         'grid (default 5)')
    ap.add_argument('--track-pitch', type=float, default=0.33,
                    help='mm of board one track takes, width plus clearance, for the '
                         'congestion supply (default 0.33)')
    ap.add_argument('--moves', type=int, default=0,
                    help='annealing moves (default 0: MOVES_PER_PART per movable '
                         'part)')
    ap.add_argument('--seed', type=int,
                    help='the random stream: the start and the moves (default 0); with '
                         'an OUT carrying {seed}, that one seed placed there')
    ap.add_argument('--seeds', metavar='LIST',
                    help='place these seeds, e.g. 0-3 or 0,1,2,3, instead of the default '
                         'ones: OUT and --json carry {seed}, each seed is its own process '
                         '(the same placement a --seed run gives) and its log goes beside '
                         'its board as .log')
    ap.add_argument('--clustered-seeds', metavar='LIST',
                    help='the seeds, listed as --seeds lists them, that start with each '
                         "group's movable members gathered round one random point of the "
                         'board instead of every part scattered on its own (default: none)')
    ap.add_argument('--anchored-seeds', metavar='LIST',
                    help="the seeds, listed as --seeds lists them, that start with each "
                         "group gathered round the point its wiring prefers (a quick "
                         "least-squares solve toward the fixed parts and groups it is "
                         "wired to, re-weighted and jittered per seed)")
    ap.add_argument('--scattered', type=int,
                    help=f'with an OUT carrying {{seed}} and no seed named, the seeds '
                         f'started scattered, numbered from 0 (default {SCATTERED_SEEDS})')
    ap.add_argument('--clustered', type=int,
                    help=f'likewise, the seeds started clustered, after the scattered ones '
                         f'(default {CLUSTERED_SEEDS})')
    ap.add_argument('--anchored', type=int,
                    help=f'likewise, the seeds started anchored, after the clustered ones '
                         f'(default {ANCHORED_SEEDS}: opt-in)')
    ap.add_argument('--judge', type=int, default=JUDGED_SEEDS,
                    help=f'in a run of several seeds, how many legal seeds to name for a '
                         f'judging route, printed and written to judge.json beside the '
                         f'boards: those check_floorplan --intent grades without an error '
                         f'and check_assembly grades buildable first, then by lowest cost '
                         f'(default {JUDGED_SEEDS})')
    ap.add_argument('--jobs', type=int, default=0,
                    help='with several seeds, how many run at once (default: one per '
                         'seed, at most 4)')
    ap.add_argument('--json', help='write the report here')
    ap.add_argument('--preview', action='store_true',
                    help='preview where each group goes (#1481): place ONE seed (--seed, '
                         'default 0, from the anchored start) in a scratch directory, '
                         'print each group\'s box and centre there, and draw OUT, a PNG '
                         'of that board with the boxes as draft zones. Non-binding: no '
                         'board is written and the intent is not changed')
    ap.add_argument('--draft-zones', metavar='JSON', default=None,
                    help='with --preview: also write those boxes as draft blocks[] '
                         'to JSON, for the author to edit, check with check_floorplan '
                         '--plan-only and paste into the intent; never applied')
    ap.add_argument('--legalise-only', action='store_true',
                    help="keep the board's own poses and make legal only the parts that "
                         "are not, by KiCad's standard -- the checkers' (check_assembly, "
                         "check_drc's pad clearance, the intent's keep-outs and zones), "
                         "not place_simple's own spacing (#1756): no scatter and no "
                         "anneal, each illegal part "
                         "moved to its nearest legal pose (an edge-seated part slid along "
                         "its edge), and one no such pose frees mended by the anneal's "
                         "repair; a legal part stays exactly where it is. For a mostly-good "
                         "placement (a human layout, a seed after hand edits) that wants "
                         "fixing, not re-annealing. ONE board: --seeds, {seed} without "
                         "--seed, the start lists and counts, --moves and --preview do "
                         "not apply; --seed is the repair's random stream")
    ap.add_argument('--plan-checked', action='store_true',
                    help='skip the plan check made before any seed: the plan was '
                         'checked already (a --seeds run checks it once and passes '
                         'this to its seeds)')
    return ap


def _preview(a, argv) -> int:
    """`--preview` (#1481): place ONE seed -- `--seed` (default 0) from the
    anchored start, what place_simple itself does -- into a scratch
    directory, and report where each group of the groups file landed: its
    box over its members' courtyards, on the basis a zone measures them
    (`floorplan.zone_parts`), as the seed packed it -- `check_floorplan
    --plan-only` then says which are tighter than a zone should be -- and
    its centre. Printed, drawn (the seed's
    board with the boxes as draft zones) to OUT, and with `--draft-zones`
    written as draft `blocks[]`. Nothing else is written, and nothing reads
    the draft back unless an author pastes it."""
    import subprocess
    import pose_score
    from placement import floorplan
    seed = 0 if a.seed is None else a.seed
    groups = json.load(open(a.groups, encoding='utf-8'))['groups']
    base = json.load(open(a.intent, encoding='utf-8'))
    with tempfile.TemporaryDirectory() as td:
        placed = os.path.join(td, 'preview.kicad_pcb')
        # the same call, OUT the scratch board, one anchored seed
        rest, skip, out_done = [], {'--preview': 0, '--draft-zones': 1, '--seed': 1,
                                    '--json': 1, '--anchored-seeds': 1,
                                    '--clustered-seeds': 1}, False
        it = iter(argv)
        for tok in it:
            if tok in skip:
                for _ in range(skip[tok]):
                    next(it, None)
            elif any(tok.startswith(k + '=') for k in skip):
                continue
            elif tok == a.out and not out_done:
                rest.append(placed)
                out_done = True
            else:
                rest.append(tok)
        code = main(rest + ['--seed', str(seed), '--anchored-seeds', str(seed)])
        if not os.path.exists(placed):
            return code or 1
        pcb = parse_kicad_pcb(placed)
        parts = floorplan.zone_parts(pose_score.make_state(pcb, placed), pcb, placed)
        blocks = []
        print(f"place_simple --preview: where each group landed in seed {seed} "
              f"(anchored start), non-binding")
        for g in groups:
            rs = [parts[r].rect() for r in g['refs'] if r in parts]
            if not rs:
                continue
            x0, y0 = min(q[0] for q in rs), min(q[1] for q in rs)
            x1, y1 = max(q[2] for q in rs), max(q[3] for q in rs)
            zone = [round(v, 2) for v in (x0, y0, x1, y1)]
            print(f"  {g['name']:16s} {len(rs):3d} part(s)  centre "
                  f"({(zone[0] + zone[2]) / 2:.1f}, {(zone[1] + zone[3]) / 2:.1f})  "
                  f"box {zone}")
            blocks.append({'name': f"draft_{g['name']}", 'refs': list(g['refs']),
                           'zone': zone,
                           'why': f"draft from place_simple --preview: where seed {seed} "
                                  f"put the group"})
        if a.draft_zones:
            with open(a.draft_zones, 'w', encoding='utf-8') as fh:
                json.dump({'draft': True, 'source': f'place_simple --preview, seed {seed}',
                           'blocks': blocks}, fh, indent=1)
            print(f"  draft blocks[] -> {a.draft_zones} (not applied; edit, check with "
                  f"check_floorplan.py --plan-only, then paste into the intent)")
        doc = dict(base)
        doc['blocks'] = list(base.get('blocks') or ()) + blocks
        ipath = os.path.join(td, 'preview_intent.json')
        json.dump(doc, open(ipath, 'w', encoding='utf-8'))
        r = subprocess.run(
            [sys.executable, '-X', 'utf8',
             os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'py_tools',
                          'render_placement.py'),
             placed, '--intent', ipath, '--flat', '-o', a.out],
            capture_output=True, text=True)
    if r.returncode != 0 or not os.path.exists(a.out):
        print(f"place_simple: the preview render failed: {(r.stderr or r.stdout)[-400:]}",
              file=sys.stderr)
        return 1
    print(f"  preview -> {a.out}")
    return 0


def _pass_counts(passes):
    """[(pass label, anneals)] in the order the passes ran."""
    out = {}
    for p in passes:
        out[p['pass']] = out.get(p['pass'], 0) + 1
    return list(out.items())


def main(argv=None):
    # each line reaches a pipe or a log when it is printed, not at exit (#1825)
    import cli_banner
    cli_banner.line_buffer_streams()
    ap = build_parser()
    a = ap.parse_args(argv)
    if not a.plan_checked and not a.preview:
        # the placement record (#1486): the run, not its seed children
        from placement import run_record
        run_record.record('place_simple', argv, boards=[a.board])
    if a.draft_zones and not a.preview:
        print("place_simple: --draft-zones is a --preview output", file=sys.stderr)
        return 2
    if a.legalise_only:
        why = legalise_refusal(a)
        if why:
            print(f"place_simple: --legalise-only {why}. Nothing was written.",
                  file=sys.stderr)
            return 2
    if a.preview and (not a.groups or not a.intent):
        print("place_simple: --preview needs --groups and --intent", file=sys.stderr)
        return 2
    if a.preview:
        if (a.seeds or '{seed}' in a.out or a.scattered is not None
                or a.clustered is not None or a.anchored is not None):
            print("place_simple: --preview places ONE seed (--seed, default 0, from the "
                  "anchored start): OUT is the PNG to draw, and --seeds, {seed} and the "
                  "start counts do not apply", file=sys.stderr)
            return 2
        return _preview(a, list(sys.argv[1:] if argv is None else argv))
    starts = [f for f, v in (('--scattered', a.scattered), ('--clustered', a.clustered),
                             ('--anchored', a.anchored)) if v is not None]
    if a.seed is None and not a.seeds and '{seed}' in a.out:
        if a.clustered_seeds or a.anchored_seeds:
            print("place_simple: the default seeds number their own starts; name the seeds "
                  "with --seeds to use --clustered-seeds or --anchored-seeds", file=sys.stderr)
            return 2
        sc = SCATTERED_SEEDS if a.scattered is None else a.scattered
        cl = CLUSTERED_SEEDS if a.clustered is None else a.clustered
        an = ANCHORED_SEEDS if a.anchored is None else a.anchored
        n = sc + cl + an
        if min(sc, cl, an) < 0 or n < 1:
            print("place_simple: --scattered, --clustered and --anchored must be 0 or more, "
                  "with at least one seed", file=sys.stderr)
            return 2
        a.seeds = f'0-{n - 1}'
        a.clustered_seeds, a.anchored_seeds = start_lists(sc, cl, an)
    elif starts:
        print(f"place_simple: {', '.join(starts)} set the default seeds of an OUT carrying "
              "{seed}; with --seed or --seeds, list the starts with --clustered-seeds and "
              "--anchored-seeds", file=sys.stderr)
        return 2
    if a.judge < 0:
        print("place_simple: --judge must be 0 or more", file=sys.stderr)
        return 2
    if not a.seeds:
        if a.seed is None:
            a.seed = 0
        a.out = a.out.replace('{seed}', str(a.seed))
        if a.json:
            a.json = a.json.replace('{seed}', str(a.seed))
    try:
        clustered = a.seed in _seed_list(a.clustered_seeds or '')
        anchored = a.seed in _seed_list(a.anchored_seeds or '')
    except ValueError:
        print(f"place_simple: --clustered-seeds {a.clustered_seeds!r} or --anchored-seeds "
              f"{a.anchored_seeds!r} is not a list like 0-3 or 0,1,2,3", file=sys.stderr)
        return 2
    if not a.plan_checked and a.groups and a.intent:
        try:
            groups_doc = json.load(open(a.groups, encoding='utf-8'))
        except (OSError, ValueError):
            groups_doc = None   # load_groups below names what is wrong
        try:
            code = plan_refusal(a.board, a.intent, groups_doc)
        except (OSError, ValueError) as ex:
            print(f"place_simple: {ex}", file=sys.stderr)
            return 2
        if code:
            return code
    if a.seeds:
        return _many_seeds(ap, a)
    t0 = time.time()
    from placement import floorplan
    from placement.groups import parse_sources
    from placement.grouping import GroupsError, load_groups
    from placement.parser import extract_locked_refs
    from placement.portfolio import copy_siblings
    from placement.writer import SideFlipUnsupported, write_placed_output
    try:
        if a.groups:
            doc = load_groups(a.groups)
        else:
            doc = {'groups': []}
        if a.intent:
            base = json.load(open(a.intent, encoding='utf-8'))
            intent = floorplan.load_intent(a.intent)
        else:
            base = {'schema': 1, 'kind': 'floorplan-intent', 'units': 'mm'}
            intent = floorplan.intent_from_dict(base)
        pcb = parse_kicad_pcb(a.board)
    except (GroupsError, OSError, ValueError) as ex:
        print(f"place_simple: {ex}", file=sys.stderr)
        return 2
    rf_session = None
    if a.rf_surrogate:
        from rf_score import ScoreSession, require_model
        try:
            rf_session = ScoreSession(require_model())
        except Exception as ex:
            print(f"place_simple: RF model could not load: {ex}", file=sys.stderr)
            return 2
    first, twice = {}, {}
    for g in doc['groups']:
        for r in g['refs']:
            if first.setdefault(r, g['name']) != g['name']:
                twice.setdefault(r, [first[r]]).append(g['name'])
    if twice:
        print("place_simple: in two groups: " + '; '.join(
            f"{r} ({', '.join(gs)})" for r, gs in sorted(twice.items()))
            + ". check_groups names every problem in the file. Nothing was written.",
            file=sys.stderr)
        return 2
    sources = parse_sources('auto')
    blocks, _problems = floorplan.resolve_blocks(intent, pcb, sources)
    # FACES first: the parts a declaration puts on the other face are
    # flipped at their pose (the writer's #714 flip) before anything is placed
    sides, conflicts = face_targets(intent, blocks, doc, pcb)
    if conflicts:
        print("place_simple: contradictory face declarations: " + '; '.join(
            f"{r}: " + ', '.join(f"{s} from {src}" for s, src in rows)
            for r, rows in sorted(conflicts.items())) + ". Nothing was written.",
            file=sys.stderr)
        return 2
    # ... and every part the intent seats at a declared pose goes there and
    # stays (`fixed_poses[]`: the mechanical facts the brief compiles)
    fixed, flips = floorplan.declared_moves(intent, sides, pcb)
    if getattr(a, 'thermal_bottom', False):
        import sys as _sys
        _router = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router')
        if _router not in _sys.path:
            _sys.path.insert(0, _router)
        from thermal_bottom import thermal_layer, top_layer
        _therm = thermal_layer(pcb)
        _top = top_layer(pcb)
        if _therm and _top and _therm != _top:
            _have = {f['reference'] for f in flips}
            _moved = []
            for _ref, _fp in pcb.footprints.items():
                if _fp.locked or _ref in _have or _fp.layer != _therm:
                    continue
                flips.append({'reference': _ref, 'new_x': _fp.x, 'new_y': _fp.y,
                              'new_rotation': float(_fp.rotation or 0.0),
                              'new_side': 'F'})
                _moved.append(_ref)
            if _moved:
                print(f"place_simple: thermal bottom {_therm}: moved "
                      f"{', '.join(sorted(_moved))} to the top copper layer")
    locked = sorted({f['reference'] for f in flips} & extract_locked_refs(a.board))
    if locked:
        print(f"place_simple: {', '.join(locked)} locked in the board on a face or at a "
              f"pose its declaration does not name; a lock is a decision. Nothing was "
              f"written.", file=sys.stderr)
        return 2
    src, tmp = a.board, None
    if flips:
        tmp = tempfile.mkdtemp(prefix='place_simple_')
        src = os.path.join(tmp, os.path.basename(a.board))
        try:
            write_placed_output(a.board, src, flips)
        except (ValueError, SideFlipUnsupported) as ex:
            shutil.rmtree(tmp, ignore_errors=True)
            print(f"place_simple: cannot flip: {ex}", file=sys.stderr)
            return 2
        copy_siblings(a.board, src)
        pcb = parse_kicad_pcb(src)
        blocks, _problems = floorplan.resolve_blocks(intent, pcb, sources)
        print("  NOTE: at their declared pose or face: " + ', '.join(
            f"{f['reference']}" + (f" -> {f['new_side']}" if 'new_side' in f else
                                   f" at ({f['new_x']:g}, {f['new_y']:g}) {f['new_rotation']:g}")
            for f in flips))
    # ... and a cover whose standoff cannot move fixes its connector, at one
    # pose per quarter turn (#1507): each seed takes the next legal one and
    # holds it, as a declared pose, so the seeds between them try every turn
    seats = intent.cover_connector_poses(pcb, set(fixed) | extract_locked_refs(src))
    if seats:
        from list_nets import board_floor_knobs
        from placement.edge_seat import seat_state
        from placement.seeder import _fixed_pose_check
        clearance, edge, _ = board_floor_knobs(src)
        st0 = seat_state(pcb, src, intent, blocks, clearance, edge, set(fixed),
                         estimate_courtyards=True)
        waived = frozenset(frozenset(p) for p in intent.courtyard_waiver_pairs())
        stay = {r: (p.x, p.y, p.rot) for r, p in st0.parts.items() if p.locked}
        moves = []
        for s in seats:
            j, why = s['connector'], []
            legal_at = []
            for pose in s['poses']:
                how, reasons, _c = _fixed_pose_check(
                    st0, j, pose, {o: q for o, q in stay.items() if o != j}, waived=waived)
                if how is None:
                    why.append(f"{pose[2]:g} deg: {'; '.join(reasons)}")
                else:
                    legal_at.append(pose)
            if not legal_at:
                print(f"place_simple: the cover on {j} holds it to {', '.join(s['standoffs'])}, "
                      f"which cannot move, and no pose that does so is legal ("
                      + ('; '.join(why) or 'its standoffs disagree at every quarter turn')
                      + "). Nothing was written.", file=sys.stderr)
                if tmp:
                    shutil.rmtree(tmp, ignore_errors=True)
                return 2
            x, y, rot = legal_at[(a.seed or 0) % len(legal_at)]
            stay[j] = (x, y, rot)           # a later cover is judged against it
            fixed[j] = {'ref': j, 'x': x, 'y': y, 'rot': rot, 'source': f'cover on {j}'}
            moves.append({'reference': j, 'new_x': x, 'new_y': y, 'new_rotation': rot})
            print(f"  NOTE: {j} seated where its cover puts {', '.join(s['standoffs'])}, which "
                  f"cannot move: at ({x:g}, {y:g}) {rot:g}, legal pose "
                  f"{(a.seed or 0) % len(legal_at) + 1} of {len(legal_at)}")
        tmp = tmp or tempfile.mkdtemp(prefix='place_simple_')
        os.makedirs(os.path.join(tmp, 'cover'), exist_ok=True)
        seated = os.path.join(tmp, 'cover', os.path.basename(a.board))
        write_placed_output(src, seated, moves)
        copy_siblings(src, seated)
        src, pcb = seated, parse_kicad_pcb(seated)
        blocks, _problems = floorplan.resolve_blocks(intent, pcb, sources)
    from placement import simple_anneal
    from placement.simple import legal
    state, model, movable, notes = build(pcb, src, doc, base, a, intent, blocks, set(fixed))
    if rf_session is not None:
        from rf_score import rf_nets_on_board
        model.attach_rf(rf_session, rf_nets_on_board(pcb, src))

    def _attach_rf(mdl, board_pcb, board_path):
        if rf_session is None:
            return
        from rf_score import rf_nets_on_board
        mdl.attach_rf(rf_session, rf_nets_on_board(board_pcb, board_path))
    # a part the board writer cannot move is said now, not after every seed
    # has annealed and the write refuses it (#1927)
    from placement.writer import move_refusals
    cannot_move = move_refusals(src, movable)
    if cannot_move:
        print("place_simple: the board writer cannot move "
              + '; '.join(f"{r} ({why})" for r, why in sorted(cannot_move.items()))
              + ". Lock it in the board to place around it. Nothing was written.",
              file=sys.stderr)
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)
        return 2
    # FACES the groups file leaves open (`flippable`, placement/faces.py): a
    # part keeps its face unless the front has no room for it (after the
    # anneal, below)
    from placement import faces
    flip_ok, face_notes = faces.flippable_refs(doc, movable, sides, intent.assembly_sides())
    if getattr(a, 'thermal_bottom', False):
        flip_ok = set()
    for r, why in sorted(faces.flip_refusals(src, flip_ok).items() if flip_ok else ()):
        face_notes.append(f"{r} is flippable but stays: {why}")
        flip_ok.discard(r)
    face_src, face_pcb = src, pcb       # the board before any face of our choosing
    for n in face_notes:
        print(f"  NOTE: {n}")
    for n in notes:
        print(f"  NOTE: {n}")
    for r, why in sorted(model.edge_unseated.items()):
        print(f"  WARNING: {r} is declared on an edge but has no seat there ({why}); "
              f"placed as any other part")
    from placement.edge_seat import crowding_text
    for rec in model.edge_oversubscribed:
        print(f"  WARNING: {crowding_text(rec)}")
    for rec in model.claim_arity:
        print(f"  WARNING: {arity_text(rec)}")
    print(f"place_simple: {len(movable)} movable part(s), fixed: "
          f"{', '.join(sorted(r for r in state.parts if r not in movable)) or 'none'}")
    for name, members in model.groups:
        print(f"  group {name}: {', '.join(members)}")
    # a declared pose is a mechanical fact, checked and never nudged (#1054),
    # against every part that stays where it is
    from placement.seeder import _fixed_pose_check
    waived = frozenset(frozenset(p) for p in intent.courtyard_waiver_pairs())
    stay = {r: (p.x, p.y, p.rot) for r, p in state.parts.items() if r not in movable}
    refused = {}
    for r in sorted(set(fixed) & set(state.parts)):
        how, reasons, _c = _fixed_pose_check(
            state, r, stay[r], {o: q for o, q in stay.items() if o != r}, waived=waived)
        if how is None:
            refused[r] = reasons
            print(f"  WARNING: {r}'s declared pose is not legal: {'; '.join(reasons)}")
    # a part too big for the usable box at either quarter turn ends outside
    # it whatever the anneal does, so a fresh start cannot help it
    ux0, uy0, ux1, uy1 = state.usable
    too_big = set()
    for r in movable:
        x0, y0, x1, y1 = state.parts[r].rect()
        w, h = x1 - x0, y1 - y0
        if not ((w <= ux1 - ux0 and h <= uy1 - uy0) or (h <= ux1 - ux0 and w <= uy1 - uy0)):
            too_big.add(r)
            print(f"  WARNING: {r} ({w:.2f} x {h:.2f} mm) does not fit in the usable area "
                  f"({ux1 - ux0:.2f} x {uy1 - uy0:.2f} mm) at either quarter turn")
    # a part whose pad copper reaches past its drawn courtyard (#1386): said,
    # not priced -- courtyards are graded as drawn (#1588). Not a container:
    # check_assembly grades a container on its pins (#1465).
    from placement.seeder import _pad_copper_overhang
    wide = {r: round(_pad_copper_overhang(state, r), 2) for r in sorted(state.parts)
            if r not in state.container_refs
            and _pad_copper_overhang(state, r) > PAD_REACH_NOTE_MM}
    wide_note = pad_reach_text(wide, set(state.parts) - set(movable))
    if wide_note:
        print(f"  NOTE: {wide_note}")
    t1 = time.time()
    moves = a.moves or MOVES_PER_PART * len(movable)

    def ok(r, st=None, mdl=None):
        st, mdl = st or state, mdl or model
        p = st.parts[r]
        if r in mdl.edge_seats:         # a declared pose's check, on its edge
            from placement.edge_seat import legal_on_edge
            fits = legal_on_edge(st, r, (p.x, p.y, p.rot))
        else:
            fits = legal(st, r, p.x, p.y, p.rot)
        return fits and st.intent_clear(r, p.grade_rects(p.x, p.y, p.rot))

    def tight_ok(r, st=None, mdl=None):
        """`ok` with the seat's courtyard clearance down to TIGHT_CLEARANCE_MM."""
        st = st or state
        was = st.clearance
        if was <= TIGHT_CLEARANCE_MM:
            return False
        st.clearance = TIGHT_CLEARANCE_MM
        try:
            return ok(r, st, mdl)
        finally:
            st.clearance = was

    def settle(st, mdl, kp):
        """`kp` with its poses applied and its parts that are legal only
        closer than the board clearance (`tight_ok`) no longer illegal."""
        for r, pose in kp[1].items():
            st.parts[r].ensure_rotation(pose[2])
            st.apply_move(r, *pose)
        mdl.reprice_all()
        close = [r for r in kp[0] if r not in too_big and tight_ok(r, st, mdl)]
        return ([r for r in kp[0] if r not in close],) + tuple(kp[1:])

    # every anneal this seed runs, kept or not (#1483): the log line and the
    # report count them all, not only the kept run's
    passes = []

    def runs(st, mdl, label='front'):
        """The restarts on one state: `(kept, k)`, the run that left the
        fewest parts illegal -- (illegal refs, poses, res), the earlier on a
        tie -- and the last run's index. With --legalise-only, the one
        legalising pass instead (#1756): the board's own poses, only the
        parts that are not legal moved, its record in `res['legalised']`."""
        if a.legalise_only:
            # KiCad's standard (#1756): the checkers' own functions, and the
            # courtyard as check_assembly --baseline <this board> grades it
            # -- against the board the run started from, a part a declared
            # pose or a cover's seat moved counted as moved
            from placement.legality import CourtyardCensus

            def courtyards(board_pcb, board_file):
                return CourtyardCensus(
                    board_pcb, board_file, intent_waivers=intent.waiver_pairs(),
                    courtyard_waivers=intent.fixed_pose_courtyard_waivers(),
                    declared_heights=intent.height_declarations())
            pcb0 = parse_kicad_pcb(a.board)
            f0, f1 = pcb0.footprints, st.pcb_data.footprints
            premoved = {r for r, f in f1.items() if r in f0 and (
                (f0[r].x, f0[r].y, f0[r].rotation % 360.0, f0[r].layer)
                != (f.x, f.y, f.rotation % 360.0, f.layer))}
            rec = simple_anneal.legalise(
                mdl, movable, seed=a.seed, seats=mdl.edge_seats,
                census=courtyards(st.pcb_data, src),
                baseline=courtyards(pcb0, a.board).grade(), premoved=premoved)
            passes.append({'pass': label, 'run': 1, 'moves': 0, 'seconds': rec['seconds']})
            return (list(rec['illegal_after']),
                    {r: (st.parts[r].x, st.parts[r].y, st.parts[r].rot) for r in movable},
                    {'moves': 0, 'reseated': rec['reseated'], 'repaired': bool(rec['repaired']),
                     'stats': {}, 'legalised': rec}), -1
        kept, k = None, -1
        for k in range(RESTARTS + 1):
            # a restart's own stream, distinct from every other seed's first run
            seed = a.seed if k == 0 else (a.seed + 1) * 1000003 + k
            simple_anneal.scatter(mdl, movable, seed=seed, clustered=clustered,
                                  anchored=anchored)
            res = simple_anneal.anneal(mdl, movable, moves=moves, seed=seed,
                                       log=lambda s: print(f"  {s}"),
                                       repair=k == RESTARTS, seats=mdl.edge_seats)
            passes.append({'pass': label, 'run': k + 1, 'moves': res['moves'],
                           'seconds': res['seconds']})
            illegal = [r for r in movable if not ok(r, st, mdl)]
            if kept is None or len(illegal) < len(kept[0]):
                kept = (illegal, {r: (st.parts[r].x, st.parts[r].y, st.parts[r].rot)
                                  for r in movable}, res)
            if set(illegal) <= too_big:
                break
            print(f"  NOTE: run {k + 1} left illegal: "
                  + ', '.join(f"{r} ({illegal_reason(st, mdl, r)})" for r in illegal)
                  + ("; annealing again from a fresh start" if k < RESTARTS else ""))
        return kept, k
    fallback = []           # parts seated on what the board draws instead (#1300)
    if not movable:
        print("place_simple: nothing to place; the board is written as it is")
        k, kept = -1, ([], {}, {'moves': 0, 'reseated': [], 'stats': {}})
        if a.legalise_only:
            kept[2]['legalised'] = {'moved': {}, 'reseated': [], 'repaired': [],
                                    'illegal_before': [], 'illegal_after': [], 'why': {},
                                    'broken': [], 'seconds': 0.0}
    else:
        est = set(state.courtyard_estimates)
        worst = (RESTARTS + 1) * (1 + (2 if est else 0)
                                  + (faces.FACE_ROUNDS if flip_ok else 0))
        if a.legalise_only:
            # #1756: the board's own poses, only the parts that are not legal moved
            print(f"place_simple: legalise only: {len(movable)} movable part(s) kept where "
                  f"they stand unless illegal; no scatter, no anneal")
            if flip_ok:
                print(f"  NOTE: legalise only keeps every part on its face: "
                      f"{', '.join(sorted(flip_ok))} flippable but not flipped")
        else:
            print(f"place_simple: {moves} moves per anneal, {RESTARTS + 1} anneal(s) per "
                  f"pass until one is legal; up to {worst} anneal(s) in all (the #1300 "
                  f"courtyard fallback{' and the face pass' if flip_ok else ''} included)")
        kept, k = runs(state, model)
        # #1300: an ESTIMATED courtyard is ours, not the board's. When the
        # runs leave a part no legal pose on the estimates, the part itself
        # goes back to the basis KiCad judges (what the board draws, its pad
        # box), then every part does -- the model before the estimates --
        # and the run that leaves fewer parts illegal is kept, the estimates'
        # on a tie: an estimate that costs a legal pose is not worth an
        # illegal one (esp_prog U2 beside USB1, 7 of 12 seeds).
        est = set(state.courtyard_estimates)
        for skip in sorted({frozenset((set(kept[0]) - too_big) & est), frozenset(est)},
                           key=len):
            if not skip or not set(kept[0]) - too_big:
                continue
            print(f"  NOTE: {', '.join(sorted(set(kept[0]) - too_big))} left without a "
                  f"legal pose on estimated courtyards; seating "
                  f"{', '.join(sorted(skip)) if skip != est else 'every part'} on what "
                  f"the board draws (#1300)")
            st2, mdl2, _m2, _n2 = build(pcb, src, doc, base, a, intent, blocks,
                                        set(fixed), estimate_skip=skip)
            _attach_rf(mdl2, pcb, src)
            kept2, k2 = runs(st2, mdl2, 'fallback')
            if len(kept2[0]) < len(kept[0]):
                state, model, kept, k, fallback = st2, mdl2, kept2, k2, sorted(skip)
    # a flippable part the front had no room for goes to the back, or makes
    # room by sending the flippable parts of its group nearest where it wants
    # to be there (#1482), and the board is annealed again, up to
    # FACE_ROUNDS times: kept only when it leaves fewer parts without room (no
    # legal pose, then decap limits, then claim limits), never for cost
    # alone -- a part stays on its face unless the other face is needed
    from placement import decap_repair
    face_report = {'flippable': sorted(flip_ok), 'needed': {},
                   'needed_kept': None}

    def outcome(st, mdl, kp):
        """Rank of a run (its poses applied): parts without a legal pose
        (a tight one counts as legal), decap limits, claim limits, cost."""
        for r, pose in kp[1].items():
            st.parts[r].ensure_rotation(pose[2])
            st.apply_move(r, *pose)
        mdl.reprice_all()
        # total() FIRST: it resyncs the breakdowns the limit counts read,
        # which otherwise still hold the last restart's poses, not this
        # run's (#1485)
        cost = mdl.total()['cost']
        return (len(set(kp[0]) - too_big), len(decap_repair.residual(mdl)),
                mdl.claims_broken(), cost)
    if movable:
        kept = settle(state, model, kept)
    if flip_ok and movable and not a.legalise_only:
        before = outcome(state, model, kept)
        flipped = {}        # every flip the kept runs carry
        for _round in range(faces.FACE_ROUNDS):
            want = faces.needed_flips(faces.needs(model, set(kept[0]) - too_big),
                                      flip_ok, doc, set(flipped), model)
            if not want:
                break
            face_report['needed'].update(want)
            print("  NOTE: no room on their face, annealing again with them on the other: "
                  + ', '.join(f"{r} ({why})" for r, why in sorted(want.items())))
            tmp = tmp or tempfile.mkdtemp(prefix='place_simple_')
            src2 = _face_board(face_src, face_pcb, {**flipped, **want}, tmp,
                               f'needed{_round}', a.board)
            pcb2 = parse_kicad_pcb(src2)
            blocks2, _problems = floorplan.resolve_blocks(intent, pcb2, sources)
            st2, mdl2, _m2, _n2 = build(pcb2, src2, doc, base, a, intent, blocks2, set(fixed))
            _attach_rf(mdl2, pcb2, src2)
            kept2, k2 = runs(st2, mdl2, 'face')
            kept2 = settle(st2, mdl2, kept2)
            after = outcome(st2, mdl2, kept2)
            better = after[:3] < before[:3]
            face_report['needed_kept'] = bool(face_report['needed_kept']) or better
            print(f"  NOTE: with them flipped: {after[0]} part(s) without a legal pose, "
                  f"{after[1]} decap limit(s), {after[2]} claim limit(s) broken, cost "
                  f"{after[3]:.1f}, against {before[0]}, {before[1]}, {before[2]}, "
                  f"{before[3]:.1f}; {'kept' if better else 'not kept: no part gained room'}")
            if not better:
                outcome(state, model, kept)
                break
            state, model, kept, k, src, pcb = st2, mdl2, kept2, k2, src2, pcb2
            blocks, fallback = blocks2, []
            flipped.update(want)
            before = after
    settled(pcb, state, model, movable)
    _ill, poses, res = kept
    legalised = res.get('legalised')        # --legalise-only's record (#1756)
    for r, pose in poses.items():
        state.parts[r].ensure_rotation(pose[2])
        state.apply_move(r, *pose)
    model.reprice_all()
    final = model.total()
    # the intent's decap limits are a soft term, so the anneal can stop a
    # fraction of a mm past one; --repair-decaps then moves each cap to the
    # nearest legal pose inside its limit (#1382)
    from placement import decap_repair
    mended = None
    if a.repair_decaps and movable:
        def legal_at(r, x, y, rot):
            if r in model.edge_seats:
                return False
            return (legal(state, r, x, y, rot)
                    and state.intent_clear(r, state.parts[r].grade_rects(x, y, rot)))
        mended = decap_repair.repair(model, movable, legal_at, seats=model.edge_seats)
        final = model.total()
    t2 = time.time()
    # each template member's drift from its template pose, worst pad
    from placement.templates import pad_deviation
    drift = []
    for i, (anc, m) in enumerate(model.tmpl):
        P = state.parts[m['ref']]
        _mean, worst = pad_deviation(P, (P.x, P.y, P.rot), model.template_target(i))
        drift.append({'anchor': anc, 'ref': m['ref'], 'worst_mm': round(worst, 3),
                      'tolerance_mm': model.tmpl_tolerance.get(anc)})
    # a refused declared pose is the intent's, the same in every seed: it is
    # reported apart (`refused`), not counted against the seed (#1297)
    # --legalise-only grades by KiCad's standard (#1756), its own record
    illegal = (list(legalised['illegal_after']) if legalised is not None
               else [r for r in movable if not ok(r)])
    # closer than the board clearance only where no run found it a legal pose
    # (TIGHT_CLEARANCE_MM): legal, and named with the gap it stands at
    from placement.simple import rect_gap
    tight = {}
    for r in [r for r in illegal if r not in too_big and legalised is None and tight_ok(r)]:
        P = state.parts[r]
        gap, near = min(((rect_gap(P.rect(), q.rect()), o) for o, q in state.parts.items()
                         if o != r and P.sides & q.sides), default=(None, None))
        tight[r] = {'gap_mm': None if gap is None else round(gap, 4), 'neighbour': near}
    illegal = [r for r in illegal if r not in tight]
    # #1540: why each is illegal, by the first check it fails
    illegal_why = ({r: legalised['why'][r] for r in illegal} if legalised is not None
                   else {r: illegal_reason(state, model, r) for r in illegal})
    if legalised is not None:
        print(f"place_simple: legalise only, {legalised_text(legalised)} in "
              f"{t2 - t1:.1f} s; {_line(final)}")
        for r, m in sorted(legalised['moved'].items()):
            print(f"  moved {r} {m['mm']:.3f} mm: ({m['from'][0]:g}, {m['from'][1]:g}, "
                  f"{m['from'][2]:g}) -> ({m['to'][0]:g}, {m['to'][1]:g}, {m['to'][2]:g})"
                  + (" (repair)" if r in legalised['repaired'] else ""))
        for r in legalised.get('broken') or ():
            print(f"  WARNING: {r} was legal before legalising and is not now")
    else:
        print(f"place_simple: annealed {res['moves']} moves in {t2 - t1:.1f} s "
              f"({len(passes)} anneal(s), {sum(p['moves'] for p in passes)} moves in all"
              + (f", {', '.join(f'{n} {lab}' for lab, n in _pass_counts(passes))}"
                 if len(passes) > 1 else '') + f"); {_line(final)}")
        if res.get('repaired'):
            print("  NOTE: the last run never came clean; its overlaps were shoved apart "
                  "where it stood")
        if res['reseated']:
            print(f"  NOTE: moved to the nearest legal pose after the anneal: "
                  f"{', '.join(res['reseated'])}")
    for r, t in sorted(tight.items()):
        print(f"  NOTE: {r} has no legal pose at the board clearance "
              f"({state.clearance:g} mm); seated {t['gap_mm']:g} mm from {t['neighbour']}, "
              f"legal down to {TIGHT_CLEARANCE_MM:g} mm because nothing else seats it")
    for r in illegal:
        print(f"  WARNING: {r} is left illegal: {illegal_why[r]}")
    if mended is not None:
        for m in mended['moved']:
            print(f"  NOTE: decap {m['ref']} ({m['rail']}) moved {m['mm']:.2f} mm to "
                  f"({m['to'][0]:g}, {m['to'][1]:g}, {m['to'][2]:g}) to meet its limit")
        print(f"  decap repair: {mended['before']} limit(s) broken -> {mended['after']} "
              f"({mended['seconds']} s)")
    # what is still past an intent decap limit, named: rail, cap, pin, the
    # distance reached against the limit (#1382, #1423)
    resid = mended['stuck'] if mended is not None else decap_repair.residual(model)
    for r in resid:
        print(f"  WARNING: {decap_repair.residual_text(r)}"
              + (decap_repair.stuck_text(r) if mended is not None else ''))
    # each claim still past its limit, named as the decaps are (#1600). A
    # claim is priced, not held, and one the toolchain derives (a crystal at
    # its IC's pins, a load cap at its crystal) is graded WARN, which the
    # judge does not rank: say so here, where the seed is read
    authored = {(str(c.get('ref')), str(c.get('near')))
                for c in base.get('proximity') or () if not floorplan.derived_claim(c)}
    claims_left = model.broken_claims()
    for b in claims_left:
        b['derived'] = (b['ref'], b['near']) not in authored
        print(f"  WARNING: claim {b['ref']} near {b['near']}: {b['ref']} pad {b['pad']} is "
              f"{b['gap_mm']:.2f} mm from {b['near']}, past its "
              + (f"derived {b['max_mm']:g} mm limit; check_floorplan grades a derived "
                 f"claim a WARN whatever `severity.proximity` says, so the judge ranks "
                 f"the seed no lower for it" if b['derived'] else
                 f"{b['max_mm']:g} mm limit"))
    if drift:
        print("  template drift (worst pad, mm): " + ', '.join(
            f"{d['ref']} {d['worst_mm']:.2f}" for d in drift))
    # a member left past its template's tolerance is check_floorplan's
    # `template` WARN, which does not move the judge: say so here (#1387)
    off = [d for d in drift if d['tolerance_mm'] is not None
           and d['worst_mm'] > d['tolerance_mm'] + 1e-6]
    # ...and one past TEMPLATE_BROKEN_FACTOR x is `template_broken`, an
    # ERROR unless the intent demotes it, which the judge does rank (#1821)
    broken = [d for d in off
              if d['worst_mm'] > floorplan.TEMPLATE_BROKEN_FACTOR * d['tolerance_mm'] + 1e-6]
    drifted = [d for d in off if d not in broken]
    if broken:
        demoted = intent.severity_of('template_broken', floorplan.ERROR) != floorplan.ERROR
        print("  WARNING: pulled off its datasheet template, past "
              f"{floorplan.TEMPLATE_BROKEN_FACTOR:g} x the tolerance: " + ', '.join(
                  f"{d['ref']} ({d['anchor']}) {d['worst_mm']:.2f} mm > "
                  f"{floorplan.TEMPLATE_BROKEN_FACTOR * d['tolerance_mm']:g}"
                  for d in broken)
              + ("; the intent demotes `template_broken` to a WARN, so the judge ranks "
                 "the seed no lower for it" if demoted else
                 "; check_floorplan grades this `template_broken`, an ERROR, so the "
                 "judge ranks the seed below every seed that grades clean"))
    if drifted:
        print("  WARNING: off its datasheet template past the tolerance: " + ', '.join(
            f"{d['ref']} ({d['anchor']}) {d['worst_mm']:.2f} mm > {d['tolerance_mm']:g}"
            for d in drifted) + "; check_floorplan grades this a WARN (unless the intent's "
            "`severity` promotes `template`), so the judge ranks the seed no lower for it")
    # a keep-out that binds a template member but not its chip forbids the
    # template pose where the chip stands (#1387), as does a declared cover
    # too low for the member (#1821)
    tk = [f for f in floorplan.template_keepout_findings(
        intent, state.parts, lambda r: (state.parts[r].x, state.parts[r].y, state.parts[r].rot),
        state.heights.height, state.heights)
        if f['forced']]
    for f in tk:
        print(f"  WARNING: {floorplan.template_keepout_text(f)}")
    # an `apart` hint whose groups still touch prices the least gap over all
    # their member pairs, 0 at any pose where they touch: a flat
    # weight x APART_MM that steered nothing (#1330)
    from placement.simple import APART_MM
    saturated = [h['key'] for h in model.hints
                 if h['kind'] == 'apart' and model._hint_full(h)[0] <= 0.0]
    for key in saturated:
        print(f"  WARNING: {key}: the two groups touch, so the hint sits at its "
              f"saturated value (weight x {APART_MM:g} mm wherever they still "
              f"touch) and steered nothing; separate them with a zone or keep-out, "
              f"or drop the hint")
    # the intent's links (#1477): each one's gap, and the ones past their
    # max_mm, which the grade reports at warn
    links = []
    for h in model.hints:
        if h['kind'] == 'within':
            gap = model._hint_full(h)[0]
            past = gap > h['max_mm'] + 1e-9
            # `severity`: what check_floorplan grades the row past its limit,
            # and so whether the judge reads it (#1632)
            links.append({'link': h['link'], 'gap_mm': round(gap, 3), 'max_mm': h['max_mm'],
                          'past': past,
                          # the pads a part is measured from (#1819); else courtyards
                          **({'pads': {r: list(v) for r, v in h['pads'].items()}}
                             if h.get('pads') else {}),
                          'severity': intent.severity_of('link', floorplan.WARN)})
            if past:
                print(f"  link {h['link']}: {gap:.2f} mm, past its {h['max_mm']:g} mm")
    # an edge-seated part's coordinate along its edge is rounded into its
    # seat's stretch, so a part clamped onto a band's end is not written past
    # it (#1633)
    from placement.edge_seat import written_pose
    placements = []
    for r in movable:
        if legalised is not None and r not in legalised['moved'] and not (
                mended and any(m['ref'] == r for m in mended['moved'])):
            continue        # #1756: a part legalise kept is written as the board has it
        p = state.parts[r]
        x, y = (written_pose(model.edge_seats[r], p.x, p.y, p.rot)
                if r in model.edge_seats else (round(p.x, 4), round(p.y, 4)))
        placements.append({'reference': r, 'new_x': x, 'new_y': y,
                           'new_rotation': p.rot % 360.0})
    write_placed_output(src, a.out, placements)
    copy_siblings(a.board, a.out)
    if tmp:
        shutil.rmtree(tmp, ignore_errors=True)
    # the placed board's floorplan, graded as the judge grades it (#1296):
    # report only, the exit code and the placement are untouched
    if a.intent:
        fp = _floorplan(a.out, a.intent)
        print(f"  floorplan: {_fp_text(fp) or 'no error'} (check_floorplan --intent)")
        # and its assembly, against the board it was placed from: report only
        asm = _assembly(a.out, a.board, a.intent)
        print(f"  assembly: {_asm_text(asm) or 'buildable'} (check_assembly --baseline)")
    else:
        fp = {'errors': None, 'reason': 'no intent'}
        asm = {'blocking': None, 'reason': 'no intent'}
    if rf_session is not None:
        rf_session.print_summary()
    # the parts the placement stood on the far face of a ball grid, under its
    # ball field (#1425): the rows a fan-out escapes through are the ones to
    # count. Report only.
    bga_field = _bga_field(a.out)
    for rec in bga_field:
        print(f"  {_field_text(rec)}")
    final.pop('per_group', None)
    final.pop('per_hint', None)
    report = {'final': final, 'moves': res['moves'], 'seed': a.seed,
              'mode': 'legalise-only' if legalised is not None else 'anneal',
              'legalised': legalised_summary(legalised),
              'start': ('board' if legalised is not None else 'anchored' if anchored
                        else 'clustered' if clustered else 'scattered'), 'runs': k + 1,
              'declared': sorted(f['reference'] for f in flips),
              'reseated': res['reseated'], 'repaired': bool(res.get('repaired')),
              'illegal': illegal, 'illegal_why': illegal_why,
              'tight': tight, 'refused': refused, 'estimate_fallback': fallback,
              'oversubscribed': model.edge_oversubscribed, 'claim_arity': model.claim_arity,
              'floorplan': fp, 'assembly': asm, 'bga_field': bga_field,
              'decap_residual': resid, 'decap_repair': mended, 'claims_left': claims_left,
              'unseated': model.edge_unseated, 'notes': notes, 'fold': model.fold,
              'links': links,
              'groups': model.groups, 'stats': res['stats'], 'templates': drift,
              'hints_saturated': saturated, 'template_keepout': tk, 'pad_overhang': wide,
              'pad_overhang_note': wide_note,
              'template_off': off, 'faces': face_report,
              'seconds': {'setup': round(t1 - t0, 1), 'anneal': round(t2 - t1, 1)},
              'anneals': passes, 'moves_total': sum(p['moves'] for p in passes)}
    if a.json:
        json.dump(report, open(a.json, 'w', encoding='utf-8'), indent=1)
    print('JSON_SUMMARY: ' + json.dumps({k: report[k] for k in
                                          ('final', 'moves', 'seed', 'mode', 'legalised', 'start',
                                           'reseated', 'illegal',
                                           'illegal_why', 'tight',
                                           'refused', 'oversubscribed', 'claim_arity', 'floorplan',
                                           'assembly', 'bga_field', 'template_off', 'decap_residual', 'claims_left', 'hints_saturated', 'estimate_fallback',
                                           'pad_overhang', 'pad_overhang_note', 'faces', 'fold', 'links', 'moves_total', 'seconds')}))
    return 4 if illegal or refused or model.edge_oversubscribed else 0


if __name__ == '__main__':
    sys.exit(main())
