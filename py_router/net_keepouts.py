"""Net-filtered copper keep-outs: a region some nets may cross and others may not.

A KiCad rule area has no net dimension, so a design that says "only GND and the
four RF nets may run tracks or vias through this corridor" is drawn as a NAMED
rule area plus a custom rule in the board's .kicad_dru:

    (rule "corridor" (constraint disallow track via)
          (condition "A.intersectsArea('corridor') && !(A.NetName == 'GND' || ...)"))

The resolver (design_rules) cannot evaluate an area predicate, so it reported
such a rule as NOT honoured and the router laid the filtered nets straight
through the region; KiCad's DRC then reported `items_not_allowed`.

`derive_area_keepouts` reads those rules -- the board's own .kicad_dru is the
single source of truth (as for #498's layer clearances: no flag, no GUI
control) -- into regions: one per rule area a `disallow` rule names, carrying
the polygon, the layers, which items it forbids and the set of nets it BINDS.
It is called by design_rules.install_design_rules, which every routing engine
passes through, so both front-ends get it from the shared engine. The bound
nets come from the resolver's own evaluator (NetName, NetClass, Type, layer
predicates ...), separately for tracks and for vias; a rule it cannot model
completely stays reported as NOT honoured rather than half-applied.

A rule that forbids a net its vias (#865, `derive_via_bans`) is a region as
large as the board, shut to those vias alone.

A clearance rule bound to one part (#2071, `derive_part_clearance_keepouts`:
`A.NetName == '/PH' && B.Reference == 'C12'`) is a region per pad of the part,
the pad's copper outline with the rule's value as its `clearance`, which the
rasteriser and `audit_items` both read as an edge-to-edge distance.

A `physical_hole_clearance` rule (#2303, `derive_hole_spacings`) is such a
region per pad it binds a via beside, measured from the via's HOLE
(`from_hole`) and bound to the pad's own net too: `A.Type == 'Via' &&
B.Pad_Type == 'SMD'` is a rule against a via in a pad.

An `edge_clearance` rule that binds some nets harder than others (#1678,
`derive_edge_bands`) takes the same stamp: the board's static edge band is the
lowest floor over the nets, and a net above it gets the rest while it routes.

Five kinds come from the board itself, with no rule to name them: a card edge's
finger strip and the pads a spring pin presses on (#1116, #2022,
`derive_mating_keepouts`), the room round a bare hole on
the layers without the pad it stands in (`derive_hole_rings`), the openings drawn in
the solder mask, each for its own pads' nets (`derive_mask_openings`), and the
straight ways between a converter and its coil (`derive_converter_ways`), which are
a wish and no rule: the runs that finish what a route run left open do not hold
them (`handed_on`), and no report blames copper found in one (`graded`). So is the
ground between the pads of a crystal, a coil or a filter
(crystals_and_antennas.quiet_areas), and the ground near the other sides' copper for
the nets of each side of an isolation barrier (`derive_other_sides`): that one a
search is not closed out of, it pays for it (`priced`).

A region is stamped into the obstacle map only while a net it binds routes:
`stamp()` wraps the single-ended and diff-pair route entries, adds the cells
(the same rasterisation and clearance band `add_rule_area_keepout_obstacles`
uses for a native keep-out) and removes exactly those cells on exit, so refcounts
balance and an exempt net routes through the region as if it were not there.
Existing copper is never touched: copper already inside the region is an ordinary
obstacle, and nothing rips it.

Coverage is the route entries that stamp: route_net_with_obstacles,
route_multipoint_main / _taps (and with them net_rescue, stub-swap and terminal
escalation, which call them -- a rescue window is a shallow copy that carries
the regions), and on the diff-pair side the pair route (its centreline map at
`centerline_config`, its connectors' base map plain), the hybrid coupled middle
and its legs (`stamping`). The plane finalize's region joins and oracle welds
route on a map built for one plane net, which `block()` stamps for good
(plane_region_connector.build_base_obstacles); its pad taps judge their sites
and copper by `audit_items`. The route step's plan (plan_together) searches on
tables of its own: each search runs inside `stamp()` on those tables, and a
route or a supply pad's via is kept only if `audit_items` finds none of its
copper in a region; a net a track ban binds is not planned. Copper laid by
anything else, such as post-route
meanders, does not see a region, so the run ends with `audit()` of the board
it ships: bound-net copper found inside a region is printed and reported as
JSON_SUMMARY / --json-out `net_keepouts`, never shipped silently. KiCad's DRC of
the rule stays the authority.
"""
from __future__ import annotations

import bisect
import contextlib
from collections import OrderedDict
import math
import os
from itertools import combinations
from types import SimpleNamespace
from typing import Dict, FrozenSet, Iterable, List, Optional, Tuple

import numpy as np

import rules_said

#: `disallow` item tokens naming copper the router lays, by the kind it lays.
#: The router's vias are through vias; KiCad's other tokens (blind_via,
#: micro_via, buried_via, pad, zone, text, graphic, hole, footprint) name
#: nothing a routing step places, so they are left to KiCad's DRC.
_ROUTED_TOKENS = {'track': 'track', 'via': 'via', 'through_via': 'via'}

#: ... and those that can name a via this run lays (a micro, blind or buried one
#: where it routes on a via span)
_VIA_TOKENS = frozenset({'via', 'through_via', 'micro_via', 'blind_via', 'buried_via'})

#: A converter and its coil farther apart than this (mm) have no way held free
CONVERTER_WAY_MM = 4.0
#: ... and one is held this wide (mm) where the pads are narrower: a power
#: track's width, the least neck of the patch laid there (switch_patches)
CONVERTER_WAY_WIDTH_MM = 0.3

#: A condition naming more rule areas than this is not modelled: the union
#: check below walks every subset of them.
_MAX_AREAS = 6


class _NotAKeepout(Exception):
    """The rule cannot be honoured as a union of net-filtered regions."""


def _area_names(node, out: set) -> set:
    """Every rule-area name an areas=True condition AST mentions."""
    if isinstance(node, tuple) and node:
        if node[0] == 'area':
            out.add(node[3])
        else:
            for x in node[1:]:
                _area_names(x, out)
    return out


def _area_fns(node, out: set) -> set:
    """The area predicates (lower-cased) an areas=True AST uses."""
    if isinstance(node, tuple) and node:
        if node[0] == 'area':
            out.add(node[2])
        else:
            for x in node[1:]:
                _area_fns(x, out)
    return out


def _layer_dependent(node) -> bool:
    """Does the condition's answer depend on the copper layer?"""
    if not isinstance(node, tuple) or not node:
        return False
    if node[0] == 'L' or (node[0] == 'prop' and node[2] == 'layer'):
        return True
    if node[0] == 'call' and node[2] in ('onlayer', 'existsonlayer'):
        return True
    return any(_layer_dependent(x) for x in node[1:])


def _expand_layers(tokens, copper: List[str]) -> List[str]:
    """A rule area's layer tokens as board copper layers, in board order (no
    token = every layer; the composites the keep-out rasteriser expands)."""
    if not tokens:
        return list(copper)
    toks = set(tokens)
    return [l for l in copper
            if l in toks or '*.Cu' in toks
            or (l in ('F.Cu', 'B.Cu') and bool({'F&B.Cu', 'F&B'} & toks))]


def derive_area_keepouts(rules, pcb_data) -> List[dict]:
    """The net-filtered keep-outs the board's `disallow` rules on named rule
    areas define, as region dicts (the extract_keepouts shape plus `nets`,
    the frozenset of net names the region binds, and `rule`). Sets
    `rule.honoured` on each rule it honours, or a specific `rule.unsupported`
    reason on one it cannot, so the resolver's report says which.

    A rule is honoured when ALL of this holds; otherwise it stays NOT honoured
    (nothing of it is applied):
    - its only constraint is `disallow` and its condition parses with the
      area predicates (design_rules.parse_condition(areas=True));
    - it disallows `track`, `via` or `through_via` (other tokens alone: not
      copper the router lays);
    - for every net and item kind, the condition is false outside every
      named area (else it forbids the item everywhere -- not a keep-out),
      and the areas it names combine as a union (`a || b`, not `a && b`);
    - at least one area it names exists on the board (a name the board does
      not have is disclosed either way).
    `enclosedByArea` (KiCad: the item lies wholly inside) is read as
    `intersectsArea`, which keeps out more than KiCad requires; the report
    says so."""
    from dataclasses import replace
    from design_rules import Unsupported, _eval
    areas: Dict[str, List[dict]] = {}
    for ko in getattr(pcb_data.board_info, 'keepouts', None) or []:
        if ko.get('name'):
            areas.setdefault(ko['name'], []).append(ko)
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None)
                  or rules.copper_layers or [])
    nets = {nid: n.name for nid, n in pcb_data.nets.items() if nid and n.name}
    regions: List[dict] = []
    for rule in rules.rules:
        ast = getattr(rule, 'area_condition', None)
        if ast is None:
            continue
        rule.honoured = None
        if set(rule.constraints) != {'disallow'}:
            continue          # keeps its condition reason: the rest is not modelled
        tokens = set(rule.constraints['disallow'].get('disallow', ()))
        kinds = sorted({_ROUTED_TOKENS[t] for t in tokens if t in _ROUTED_TOKENS})
        if not kinds:
            rule.unsupported = (f"disallow {', '.join(sorted(tokens)) or 'nothing'} on a "
                                f"rule area: nothing the router lays")
            continue
        names = sorted(_area_names(ast, set()))
        missing = [n for n in names if n not in areas]
        if len(names) > _MAX_AREAS:
            rule.unsupported = (f"condition names {len(names)} rule areas "
                                f"(more than {_MAX_AREAS} is not modelled)")
            continue
        if len(missing) == len(names):
            rule.unsupported = (f"names rule area(s) {', '.join(repr(n) for n in missing)}, "
                                f"which the board does not have")
            continue
        rule_layers = rule.layers_for(copper)
        rule_layers = list(copper) if rule_layers is None else rule_layers
        eval_layers = rule_layers if _layer_dependent(ast) else [None]
        subsets = [frozenset(c) for k in range(2, len(names) + 1)
                   for c in combinations(names, k)]
        bound: Dict[Tuple[str, str], Dict[str, set]] = {}   # (area, kind) -> net -> layers
        try:
            for kind in kinds:
                facts = {'via_type': 'through'} if kind == 'via' else {}
                for nid, net in nets.items():
                    for layer in eval_layers:
                        item = rules.item_for_net(nid, kind, layer, **facts)

                        def ev(inside, item=item, layer=layer):
                            return bool(_eval(ast, replace(item, areas=inside), None, layer))

                        if ev(frozenset()):
                            raise _NotAKeepout(f"forbids {kind}s of {net} outside every "
                                               f"named area: not a keep-out")
                        single = {a: ev(frozenset([a])) for a in names}
                        for s in subsets:
                            if ev(s) != any(single[a] for a in s):
                                raise _NotAKeepout(
                                    f"combines rule areas {', '.join(sorted(s))} other "
                                    f"than as a union: not modelled")
                        for a, hit in single.items():
                            if hit and a in areas:
                                bound.setdefault((a, kind), {}).setdefault(net, set()).update(
                                    rule_layers if layer is None else [layer])
        except _NotAKeepout as e:
            rule.unsupported = str(e)
            continue
        except Unsupported as e:
            rule.unsupported = f"condition: {e}"
            continue
        # One region per (area polygon, bound nets, layers), tracks and vias
        # merged where they bind the same nets on the same layers.
        groups: Dict[Tuple[str, FrozenSet[str], FrozenSet[str]], set] = {}
        for (a, kind), by_net in bound.items():
            by_layers: Dict[FrozenSet[str], set] = {}
            for net, lays in by_net.items():
                by_layers.setdefault(frozenset(lays), set()).add(net)
            for lays, nset in by_layers.items():
                groups.setdefault((a, frozenset(nset), lays), set()).add(kind)
        kept_out: set = set()
        for (a, nset, lays), ks in sorted(groups.items(), key=lambda g: (g[0][0], sorted(g[0][1]))):
            for ko in areas[a]:
                layers = [l for l in _expand_layers(ko.get('layers'), copper) if l in lays]
                if not layers:
                    continue
                kept_out |= nset
                regions.append({
                    'name': a, 'rule': rule.name,
                    'polygon': ko['polygon'], 'holes': list(ko.get('holes') or []),
                    'layers': set(layers),
                    'tracks_allowed': 'track' not in ks, 'vias_allowed': 'via' not in ks,
                    'nets': nset})
        present = [n for n in names if n in areas]
        what = (f"honoured as a net-filtered keep-out: {len(kept_out)} of {len(nets)} "
                f"net(s) kept out of {', '.join(repr(n) for n in present)} "
                f"({', '.join(k + 's' for k in kinds)})")
        if missing:
            what += (f"; names rule area(s) {', '.join(repr(n) for n in missing)}, "
                     f"which the board does not have")
        if 'enclosedbyarea' in _area_fns(ast, set()):
            what += "; enclosedByArea read as intersectsArea (keeps out more)"
        rule.honoured = what
    return regions


def _pad_copper_rings(pad) -> List[List[Tuple[float, float]]]:
    """The outline(s) of a pad's copper, as check_drc measures it
    (`_pad_copper_core`: the core grown by its corner radius), with every arc
    vertex pushed out so the ring circumscribes the copper."""
    import math
    from shapely import make_valid
    from shapely.geometry import LineString, Point, Polygon
    from shapely.ops import unary_union
    from check_drc import _pad_copper_core
    polys, r = _pad_copper_core(pad)
    parts = []
    for poly in polys:
        pts = list(dict.fromkeys((float(x), float(y)) for x, y in poly))
        if len(pts) == 1:
            parts.append(Point(pts[0]))
            continue
        shape = Polygon(pts) if len(pts) > 2 else LineString(pts)
        if not shape.is_valid:
            shape = make_valid(shape)           # (an outline that crosses itself: every part of it)
        parts.append(shape if shape.area > 1e-12 else LineString(pts))
    if not parts:
        return []
    geom = unary_union(parts)
    q = 8
    if r > 1e-9:
        geom = geom.buffer(r / math.cos(math.pi / (4 * q)), quad_segs=q)
    out = []
    for g in getattr(geom, 'geoms', [geom]):
        ext = getattr(g, 'exterior', None)
        if ext is not None:
            ring = [(float(x), float(y)) for x, y in ext.coords][:-1]
            if len(ring) >= 3:
                out.append(ring)
    return out


#: The `router_unhonoured` prefix parse_dru gives a clearance rule a part or
#: pad term scopes (design_rules._reads_one_part).
_ONE_PART_PREFIX = 'clearance scoped by '


def named_few(refs, most: int = 8) -> str:
    """'C1, C2', or the first of many with their number: a rule by sheet names
    every part on it."""
    refs = sorted(refs)
    return ', '.join(refs) if len(refs) <= most else f"{', '.join(refs[:most])} ... ({len(refs)} parts)"


def _part_rule_hits(rules, rule, pad, layers, copper, nets, kinds, names_ctx, lay_dep, layered):
    """Which kinds of net ``rule`` keeps off ``pad``, at what: {(track or via,
    value): {layers: [net kind]}}, each kind asked by one net of it that is
    not the pad's."""
    from design_rules import _rule_matches
    pit = rules.item_for_pad(pad)
    out: Dict[Tuple[str, float], Dict[FrozenSet[str], list]] = {}
    for which, ids in kinds.items():
        nid = next((n for n in ids if n != pad.net_id), None)
        if nid is None:
            continue
        for kind in ('track', 'via'):
            facts = {'via_type': 'through'} if kind == 'via' else {}
            probe = layers if lay_dep else layers[:1]
            if not any(_rule_matches(rule, rules.item_for_net(nid, kind, l, **facts),
                                     pit, l, copper, names_ctx) for l in probe):
                continue
            base = max([v for v in (rules.class_value(nid, 'clearance'),
                                    rules.class_value(pad.net_id, 'clearance'))
                        if v is not None] or [0.0])
            on: Dict[float, set] = {}
            for l in (layers if layered else layers[:1]):
                c = rules.resolve('clearance', rules.item_for_net(nid, kind, l, **facts), pit, l)
                if c.min_rule == rule.name and c.min is not None and c.min > base + 1e-9:
                    on.setdefault(round(float(c.min), 6), set()).update([l] if layered else layers)
            for value, lays in on.items():
                out.setdefault((kind, value), {}).setdefault(frozenset(lays), []).append(which)
    return out


def derive_part_clearance_keepouts(rules, pcb_data) -> List[dict]:
    """#2071: the keep-outs a clearance rule bound to one PART defines --
    `(rule "x" (constraint clearance (min 3mm)) (condition "A.NetName ==
    '/PH' && B.Reference == 'C12'"))`, or `B.memberOfFootprint('C12')` -- or to
    the parts of a schematic sheet, `B.memberOfSheet('/Mains/')`. The
    obstacle map prices a net against a pad type, never against one part, so
    such a rule becomes one region per pad of the part, on the pad's copper
    layers: the pad's copper outline with the rule's value as the region's
    `clearance` (the rasteriser keeps a track's EDGE that far from it, as
    KiCad measures a clearance), bound to the nets the rule holds there and
    stamped only while one of them routes, like every net-filtered keep-out.

    Which nets, layers and items a pad's region binds comes from the
    resolver itself (`DesignRules.resolve`: commutative, last match wins,
    the rule REPLACING the class value), per net, copper layer and item kind
    (a track, a through via): a pad gets a region where THIS rule is the one
    the resolver lands on and its value is above the class pair's, which the
    router already keeps. A rule the resolver cannot land on a part's pads
    alone -- a part term under `!`, beside an `||`, `Reference != 'X'` --
    keeps its NOT honoured line. Sets `rule.honoured` on each rule read."""
    from design_rules import (_part_confines, _reads_one_part, binds_no_copper_item,
                              names_part_of, part_terms)
    from net_queries import expand_pad_layers
    from paste_apertures import pad_has_copper
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None)
                  or rules.copper_layers or [])
    nets = {nid: n.name for nid, n in pcb_data.nets.items() if nid and n.name}
    out: List[dict] = []
    names_ctx = None
    kinds: Dict[tuple, List[int]] = {}      # net kind -> its nets
    # whether any clearance rule the resolver reads can answer differently by
    # layer: when none can, a pair is resolved once for all its pad's layers
    layered = any(r.layer_clause is not None or _layer_dependent(r.condition)
                  for r in rules.rules
                  if 'clearance' in r.constraints and not r.unsupported)
    for rule in rules.rules:
        spec = rule.constraints.get('clearance') or {}
        if (rule.unsupported or rule.condition is None or spec.get('min') is None
                or not str(rule.router_unhonoured or '').startswith(_ONE_PART_PREFIX)):
            continue
        term = _reads_one_part(rule.condition) or ''
        if binds_no_copper_item(rule.condition):
            rule.router_unhonoured = None
            rule.honoured = ("read: it binds no copper, for only a footprint has "
                             "fields (KiCad reads getField() as '' on a pad, a "
                             "track or a via)")
            continue
        terms = part_terms(rule.condition)
        if term.endswith('.Pad_Number') and not terms:
            continue                  # one pad number across every part
        if not _part_confines(rule.condition):
            rule.router_unhonoured = (
                f"{_ONE_PART_PREFIX}{term}: routed to only where the condition holds "
                f"on the named parts' pads alone (B.Reference == 'X', "
                f"B.memberOfFootprint('X') or B.memberOfSheet('/S/') ANDed in, not "
                f"negated or OR'ed)")
            continue
        if names_ctx is None:
            names_ctx = ('clearance', frozenset(nets.values()))
            for nid in nets:
                kinds.setdefault(rules.net_kind(nid), []).append(nid)
        lay_dep = rule.layer_clause is not None or _layer_dependent(rule.condition)
        refs: set = set()
        n_pads = 0
        bound_nets: set = set()
        answers: Dict[tuple, dict] = {}
        for key, fp in sorted((getattr(pcb_data, 'footprints', None) or {}).items()):
            ref = rules.footprint_ids.get(key, (key, None))[0]
            if not fp.pads or not names_part_of(terms, rules.item_for_pad(fp.pads[0])):
                continue
            for pad in fp.pads:
                if not pad_has_copper(pad) or pad.size_x <= 0 or pad.size_y <= 0:
                    continue
                layers = [l for l in expand_pad_layers(list(pad.layers or ()), copper)
                          if l in copper]
                if not layers:
                    continue
                # the pad against the nets, a kind of net at a time; pads the
                # rules cannot tell apart get one answer
                alike = (rules.pad_kind(pad), tuple(layers))
                hits = answers.get(alike)
                if hits is None:
                    hits = answers[alike] = _part_rule_hits(
                        rules, rule, pad, layers, copper, nets, kinds, names_ctx, lay_dep, layered)
                groups: Dict[Tuple[float, FrozenSet[str], FrozenSet[str]], set] = {}
                for (kind, value), by_layers in hits.items():
                    for lays, of in by_layers.items():
                        nset = frozenset(nets[n] for k in of for n in kinds[k]
                                         if n != pad.net_id)      # a clearance binds two nets
                        if nset:
                            groups.setdefault((value, nset, lays), set()).add(kind)
                if not groups:
                    continue
                rings = _pad_copper_rings(pad)
                if not rings:
                    continue
                n_pads += 1
                refs.add(ref or key)
                for (value, nset, lays), ks in sorted(
                        groups.items(), key=lambda g: (g[0][0], sorted(g[0][1]), sorted(g[0][2]))):
                    bound_nets |= nset
                    for ring in rings:
                        out.append({
                            'name': f"{rule.name} ({ref or key}.{pad.pad_number})",
                            'rule': rule.name, 'polygon': ring, 'holes': [],
                            'layers': set(lays), 'clearance': value,
                            'part_clearance': True,
                            'tracks_allowed': 'track' not in ks,
                            'vias_allowed': 'via' not in ks, 'nets': nset})
        rule.router_unhonoured = None
        if n_pads:
            rule.honoured = (f"honoured as a part keep-out: {len(bound_nets)} net(s) kept "
                             f"{spec['min']:g} mm (copper edge to pad edge) from {n_pads} "
                             f"pad(s) of {named_few(refs)}")
        else:
            rule.honoured = ("read as a part keep-out: it binds no pad of this board "
                             "above its class clearance, so it keeps nothing out")
    return out


def derive_hole_spacings(rules, pcb_data) -> List[dict]:
    """#2303: the regions a `physical_hole_clearance` rule makes for the vias a
    step lays. KiCad holds a hole that far from the outline of anything on a
    layer it passes, whatever the nets: 0 in a pad of the via's own net. So
    each pad has a region, its outline with the rule's value as `clearance`,
    measured from the via's hole (`from_hole`), for the nets whose vias the
    resolver's last word binds there; and a pad with a hole of its own a
    second, that hole's outline, measured to the via's copper. A pad of paste
    or of a mask opening alone is asked too, as KiCad does.
    What the rule keeps between a via and a track, or two vias, is held by no
    step (`design_rules.unread_spacings`)."""
    from kicad_parser import pad_drill_capsule
    from net_queries import expand_pad_layers
    kind = 'physical_hole_clearance'
    mine = [r for r in rules.rules if (r.constraints.get(kind) or {}).get('min') and not r.unsupported]
    if not mine or rules.severity_of(kind) == 'ignore':
        return []
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or rules.copper_layers or [])
    nets = {nid: n.name for nid, n in pcb_data.nets.items() if nid and n.name}
    every, kinds = frozenset(nets.values()), {}
    for nid in nets:
        kinds.setdefault(rules.net_kind(nid), []).append(nid)
    answers: Dict[tuple, dict] = {}         # (a kind of pad, has it a net?, its layers) -> {a kind of net, or None: the pad's own -> {layer: (mm, rule)}}
    sets: Dict[tuple, FrozenSet[str]] = {}
    held: Dict[str, List[int]] = {r.name: [0, 0] for r in mine}
    out: List[dict] = []

    def asks(nid, pad, layers):
        """{layer: (mm, the rule)} between the hole of a via of the net and the pad"""
        item, got = rules.item_for_pad(pad), {}
        for l in layers:
            c = rules.resolve(kind, rules.item_for_net(nid, 'via', l, via_type='through'), item, l)
            if c.min and c.min_rule is not None:
                got[l] = (round(float(c.min), 6), c.min_rule)
        return got
    for key, fp in sorted((getattr(pcb_data, 'footprints', None) or {}).items()):
        ref = rules.footprint_ids.get(key, (key, None))[0]
        for pad in fp.pads:
            if pad.size_x <= 0 or pad.size_y <= 0:
                continue
            on = [l for l in expand_pad_layers(list(pad.layers or ()), copper) if l in copper]
            # (one of no copper stands on the outer layer of its paste or mask)
            layers = on or sorted({l for l in pad.layers or () if l.split('.')[-1] in ('Paste', 'Mask')})
            alike = rules.pad_kind(pad), pad.net_id in nets, tuple(layers)
            if alike not in answers:
                answers[alike] = {which: asks(nid, pad, layers) for which, ids in kinds.items()
                                  for nid in [next((n for n in ids if n != pad.net_id), None)] if nid is not None}
                answers[alike][None] = asks(pad.net_id, pad, layers) if pad.net_id in nets else {}
            by: Dict[tuple, Tuple[set, set]] = {}      # (mm, rule) -> (the kinds of net, the layers)
            for which, got in answers[alike].items():
                for l, asked in got.items():
                    its = by.setdefault(asked, (set(), set()))
                    its[0].add(which)
                    its[1].add(l)
            rings = _pad_copper_rings(pad) if by else ()
            for (mm, name), (which, lays) in sorted(by.items(), key=lambda t: t[0]):
                who = frozenset(which), pad.net_id
                if who not in sets:
                    of = {nets[n] for k in which if k is not None for n in kinds[k] if n != pad.net_id}
                    of |= {nets[pad.net_id]} if None in which else set()
                    sets[who] = every if len(of) == len(every) else frozenset(of)
                region = {'name': f"{name} ({ref or key}.{pad.pad_number})", 'rule': name, 'holes': [],
                          'layers': {l.split('.')[0] + '.Cu' for l in lays}, 'clearance': mm, 'part_clearance': True,
                          'tracks_allowed': True, 'vias_allowed': False, 'nets': sets[who], 'pad_net': pad.net_id}
                out += [dict(region, polygon=ring, from_hole=True) for ring in rings]
                if pad.drill:
                    a, b, r = pad_drill_capsule(pad)
                    out.append(dict(region, polygon=_capsule_ring(a, b, r)))
                held[name][0] += 1
                held[name][1] += None in which
    for r in mine:
        n, own = held[r.name]
        r.honoured = (f"physical_hole_clearance min {r.constraints[kind]['min']:g} mm: the hole of a via laid keeps it from {n} "
                      f"pad(s)" + (f", {'those' if own == n else str(own) + ' of them those'} of its own net too" if own else '')
                      if n else "physical_hole_clearance: it binds no via beside a pad of this board")
    return out


def own_pad_spacing(pcb_data, footprint, via_size: float, via_drill: float) -> float:
    """What a fan-out of ``footprint`` keeps between the copper of a via and a
    pad of its own net (its `same_net_pad_clearance`) by the board's
    `physical_hole_clearance` rules, the most over the part's pads; -1.0 where
    none binds one, and a via may stand in its pad. Said once a run (#2303)."""
    from check_drc import board_design_rules
    dr, kind = board_design_rules(pcb_data), 'physical_hole_clearance'
    if dr is None or dr.severity_of(kind) == 'ignore' or not any(kind in r.constraints for r in dr.rules):
        return -1.0
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or dr.copper_layers or [])
    seen, most = set(), (0.0, None)
    for pad in footprint.pads:
        alike = dr.pad_kind(pad)
        if not pad.net_id or pad.drill or alike in seen:
            continue
        seen.add(alike)
        for l in (l for l in pad.layers if l in copper):
            c = dr.resolve(kind, dr.item_for_net(pad.net_id, 'via', l, via_type='through'), dr.item_for_pad(pad), l)
            if c.min and c.min_rule is not None:
                most = max(most, (float(c.min), c.min_rule))
    if not most[0]:
        return -1.0
    if rules_said.once(_OWN_PAD_SAID, (footprint.reference, most)):
        print(f"  {footprint.reference}: .kicad_dru rule '{most[1]}' keeps the hole of a via {most[0]:g} mm from the part's pads, "
              f"those of its own net too: no via in a pad")
    return max(most[0] - (via_size - via_drill) / 2, 1e-3)


#: What `own_pad_spacing` has said (rules_said.once)
_OWN_PAD_SAID: set = set()


def _capsule_ring(a, b, r: float) -> List[Tuple[float, float]]:
    """The outline of a round hole or a slot, its arcs circumscribed."""
    from shapely.geometry import LineString, Point
    q = 8
    core = Point(a) if math.dist(a, b) < 1e-9 else LineString([a, b])
    return [(float(x), float(y)) for x, y in core.buffer(r / math.cos(math.pi / (4 * q)), quad_segs=q).exterior.coords][:-1]


def past_rim(ko: dict, via_size: float, via_drill: Optional[float]) -> float:
    """How far the COPPER of a via of that size keeps from the outline of the
    region ``ko``: its `clearance`, less the via's ring where that is measured
    from the hole (#2303). A hole not told is taken as wide as the via."""
    ring = (via_size - via_drill) / 2 if via_drill and ko.get('from_hole') else 0.0
    return float(ko.get('clearance') or 0.0) - ring


def pads_shut_in(pcb_data, net_ids, width: float) -> Dict[Tuple[str, float], Dict[str, List[str]]]:
    """The nets of ``net_ids`` a part's clearance rule shuts in at a pad of
    their own: {(rule, its mm): {net name: ['REF.PAD', ...]}}. No point of such
    a pad is far enough from the pads the rule guards for a track ``width``
    wide, on any layer it has copper on, so none leaves it and keeps the rule."""
    from net_queries import expand_pad_layers
    parts = [ko for ko in getattr(pcb_data, '_net_keepouts', None) or ()
             if ko.get('part_clearance') and not ko.get('tracks_allowed', True)]
    if not parts:
        return {}
    from shapely.geometry import Polygon, box
    from shapely.ops import unary_union
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    out: Dict[Tuple[str, float], Dict[str, List[str]]] = {}
    for nid in sorted(set(net_ids)):
        net = getattr(pcb_data.nets.get(nid), 'name', '')
        mine = [ko for ko in parts if binds(ko, net)] if net else []
        for pad in pcb_data.pads_by_net.get(nid, ()) if mine else ():
            own = unary_union([Polygon(r) for r in _pad_copper_rings(pad)])
            layers = copper if pad.drill else [l for l in expand_pad_layers(pad.layers, copper) if l in copper]
            by: Dict[Tuple[str, float], int] = {}
            for layer in layers:
                off = {}
                for ko in mine:
                    r = ko['clearance'] + width / 2
                    if layer in ko['layers'] and box(*own.bounds).distance(Polygon(ko['polygon'])) < r:
                        off.setdefault((ko['rule'], ko['clearance']), []).append(Polygon(ko['polygon']).buffer(r - 1e-6))
                for key, its in off.items():
                    by[key] = by.get(key, 0) + own.within(unary_union(its))
            for key, shut in by.items():
                if shut == len(layers):
                    out.setdefault(key, {}).setdefault(net, []).append(f'{pad.component_ref}.{pad.pad_number}')
    return out


def derive_layer_bans(rules, pcb_data) -> List[dict]:
    """The track bans the board's scope-evaluable `disallow` rules define
    (#1527): `(rule "hs_layers" (constraint disallow track) (condition
    "A.NetClass == 'HS' && A.Layer != 'F.Cu'"))` keeps the HS class's tracks
    off every layer but F.Cu. Such a rule names no rule area, so it is not a
    keep-out region: what it binds is a set of (net, layer) pairs, and the
    router honours it by routing each bound net with those layers FORBIDDEN
    (`config_for_nets`: the Rust router's negative layer cost -- no track on
    the layer, through vias may still span it), exactly as KiCad grades it
    (items_not_allowed per track, never per via).

    The bound pairs come from the resolver's own evaluator, per net and
    copper layer, for a track item on that layer (`_rule_matches`: the
    rule's layer clause and its condition). Returns one region dict per
    (rule, bound layers, bound nets) in the `derive_area_keepouts` shape --
    `layer_ban` True, no polygon -- so `audit` grades the shipped copper
    against it like any region. Sets each rule's `honoured` to what it
    honours and leaves `router_unhonoured` naming only what it does not (a
    `via` token, which `derive_via_bans` takes)."""
    from design_rules import _rule_matches, disallow_router_reason
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None)
                  or rules.copper_layers or [])
    nets = {nid: n.name for nid, n in pcb_data.nets.items() if nid and n.name}
    names = frozenset(nets.values())
    out: List[dict] = []
    for rule in rules.rules:
        if rule.unsupported or 'disallow' not in rule.constraints:
            continue
        tokens = set(rule.constraints['disallow'].get('disallow', ()))
        if 'track' not in tokens:
            continue
        by_layers: Dict[FrozenSet[str], set] = {}
        ctx = ('disallow', names)
        for nid, net in nets.items():
            banned = frozenset(
                l for l in copper
                if _rule_matches(rule, rules.item_for_net(nid, 'track', l), None,
                                 l, copper, ctx))
            if banned:
                by_layers.setdefault(banned, set()).add(net)
        n_nets = 0
        for lays, nset in sorted(by_layers.items(), key=lambda g: sorted(g[0])):
            n_nets += len(nset)
            # no rule area: the "region" is the rule's layers, board-wide
            out.append({'name': f"{rule.name} (forbidden layers)", 'rule': rule.name,
                        'polygon': None, 'holes': [], 'layers': set(lays),
                        'tracks_allowed': False, 'vias_allowed': True,
                        'nets': frozenset(nset), 'layer_ban': True})
        layers_hit = sorted({l for lays in by_layers for l in lays},
                            key=lambda l: copper.index(l) if l in copper else 0)
        rule.honoured = (f"honoured as forbidden layers: {n_nets} of {len(nets)} "
                         f"net(s) route no track on "
                         f"{', '.join(layers_hit) or 'any layer'}")
        rule.router_unhonoured = disallow_router_reason(tokens, {'track'})
    return out


def derive_via_bans(rules, pcb_data, config=None) -> List[dict]:
    """The nets the board's rules allow no via (#865):
    `(rule "xtal" (constraint disallow via) (condition "A.NetClass == 'XTAL'"))`
    keeps the class's nets on the layer they start on, and so does a
    `via_count` whose maximum is 0. Such a rule names no rule area. What it
    binds is a set of nets, and the region it makes is the board, shut to their
    vias alone (``via_ban``): whatever keeps a net out of a region while it
    routes, and whatever judges a via's site by the regions, so holds the ban
    with no code of its own. A layer change at a drilled pad of the net's own,
    or at a via it has already, lays none and stays open.

    Which nets, and by which rule, is what check_drc grades
    (`DesignRules.via_disallow_rule`) for the vias this run lays: through vias,
    or those of ``config``'s span (#1842). Sets each rule's `honoured`."""
    from design_rules import disallow_router_reason
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None)
                  or rules.copper_layers or [])

    def forbids(r):
        """The tokens of a rule that can forbid a via."""
        return set((r.constraints.get('disallow') or {}).get('disallow') or ()) & _VIA_TOKENS

    def allows_none(r):
        most = (r.constraints.get('via_count') or {}).get('max')
        return most is not None and most <= 0
    mine = [r for r in rules.rules if not r.unsupported and r.area_condition is None
            and (forbids(r) or allows_none(r))]
    if not mine:
        return []
    from via_span import via_kind
    kind = via_kind(config) if config is not None else 'through'
    span = list(getattr(config, 'via_span', None) or copper)
    counted = any(allows_none(r) for r in mine)
    bound: Dict[str, set] = {}
    n_nets = 0
    for nid, net in pcb_data.nets.items():
        if not nid or not net.name:
            continue
        n_nets += 1
        by = getattr(rules.via_disallow_rule(nid, kind, span), 'name', None)
        if by is None and counted:
            c = rules.resolve('via_count', rules.item_for_net(nid, 'via', via_type=kind), None, None)
            by = c.source.replace('rule ', '').strip('"') if c.max is not None and c.max <= 0 else None
        if by is not None:
            bound.setdefault(by, set()).add(net.name)
    x0, y0, x1, y1 = _whole_board(pcb_data)
    out = []
    for rule in mine:
        nets = bound.pop(rule.name, set())
        if nets:
            out.append({'name': f"{rule.name} (no vias)", 'rule': rule.name,
                        'polygon': [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], 'holes': [],
                        'layers': set(copper), 'tracks_allowed': True, 'vias_allowed': False,
                        'nets': frozenset(nets), 'via_ban': True})
        if nets or allows_none(rule) or forbids(rule) & {'via', 'through_via'}:
            rule.honoured = '; '.join(filter(None, (
                rule.honoured, f"honoured: {len(nets)} of {n_nets} net(s) get no via")))
        if forbids(rule):
            tokens = set(rule.constraints['disallow']['disallow'])
            rule.router_unhonoured = disallow_router_reason(tokens, _VIA_TOKENS | ({'track'} & tokens))
    return out


def _whole_board(pcb_data) -> Tuple[float, float, float, float]:
    """A box round everything on the board, and more."""
    b = getattr(pcb_data.board_info, 'board_bounds', None)
    xs, ys = [b[0], b[2]] if b else [], [b[1], b[3]] if b else []
    for fp in pcb_data.footprints.values():
        xs += [p.global_x for p in fp.pads]
        ys += [p.global_y for p in fp.pads]
    m = 10.0
    return (min(xs) - m, min(ys) - m, max(xs) + m, max(ys) + m) if xs else (0.0, 0.0, 0.0, 0.0)


def via_ban_rule(pcb_data, net_id: int) -> Optional[str]:
    """The rule that forbids `net_id` its vias (`derive_via_bans`), or None:
    for a step that has nothing to look for where the net may have none."""
    kos = getattr(pcb_data, '_net_keepouts', None)
    if not kos:
        return None
    name = getattr(pcb_data.nets.get(net_id), 'name', '')
    return next((ko['rule'] for ko in kos if ko.get('via_ban') and name in ko['nets']), None)


@contextlib.contextmanager
def no_vias_held(pcb_data, via_span=None, via_span_type=None):
    """While a fan-out lays its copper: the bans on the vias it lays
    (`derive_via_bans`) as the board's net-bound keep-outs, where its engines
    ask (`via_ban_rule`). A route step that calls one has put its own there,
    which stay; those an earlier run left on the plugin's one board do not."""
    import rules_said
    had = getattr(pcb_data, '_net_keepouts', None)
    if had and not rules_said.speaks():
        yield
        return
    bans, path = None, getattr(pcb_data, 'source_path', '') or ''
    if path and os.path.isfile(os.path.splitext(path)[0] + '.kicad_dru'):
        from design_rules import DesignRules
        try:
            with rules_said.quietly():
                rules = DesignRules.from_project(pcb_data, path)
            bans = derive_via_bans(rules, pcb_data, SimpleNamespace(
                via_span=via_span, via_span_type=via_span_type))
        except Exception as e:                                 # noqa: BLE001
            print(f"  WARNING: the board's rules could not be read for bans on vias ({e}): none is held")
    if bans or had:
        attach(pcb_data, bans)
    try:
        yield
    finally:
        if bans or had:
            attach(pcb_data, had)


def rule_regions(rules, pcb_data, config=None) -> List[dict]:
    """Every region the board's rules make for the nets they bind: the areas a
    `disallow` rule names, the layers and the vias it forbids a net, the pads
    of the parts a clearance rule names, those the hole of a via keeps off.
    What cannot be derived is a note."""
    out: List[dict] = []
    for what, derive in (
            ('net-filtered keep-outs', lambda: derive_area_keepouts(rules, pcb_data)),
            ('track bans', lambda: derive_layer_bans(rules, pcb_data)),
            ('via bans', lambda: derive_via_bans(rules, pcb_data, config)),
            ('part-scoped clearance keep-outs', lambda: derive_part_clearance_keepouts(rules, pcb_data)),
            ('spacings of holes', lambda: derive_hole_spacings(rules, pcb_data))):
        try:
            out += derive()
        except Exception as e:                                 # noqa: BLE001
            rules.notes.append(f"{what} not derived ({e})")
    return out


def planar_nets(pcb_data, board_path: Optional[str] = None) -> Dict[int, dict]:
    """#1818: the nets the board's `.kicad_dru` keeps on ONE copper layer with
    no via, read as the routing steps read them: the track bans
    `derive_layer_bans` derives leave the net one permitted layer, and a
    rule forbids its through via (`disallow via` / `through_via`) or allows
    it none (`via_count (max 0)`). The via ban is the one check_drc grades
    (`DesignRules.via_disallow_rule`): a through via has copper on every
    layer, so a rule a `(layer ...)` clause scopes to one of them forbids it
    (`(layer "F.Cu") ... (constraint disallow track via)` is the whole
    declaration in one rule), and the rule named is the one that bans it. `{net_id: {'name', 'layer', 'rules'}}`,
    {} on a board with no rules file or no such net. Such a net reaches a
    pad only on that layer: a via cannot carry it to a pad's other face."""
    path = board_path or getattr(pcb_data, 'source_path', '') or ''
    if not path or not os.path.isfile(os.path.splitext(path)[0] + '.kicad_dru'):
        return {}
    import rules_said
    from design_rules import DesignRules
    with rules_said.quietly():
        dr = DesignRules.from_project(pcb_data, path)
    if not any('disallow' in r.constraints or 'via_count' in r.constraints
               for r in dr.rules):
        return {}
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None)
                  or dr.copper_layers or [])
    banned: Dict[str, set] = {}
    ban_rules: Dict[str, set] = {}
    for ko in derive_layer_bans(dr, pcb_data):
        for name in ko['nets']:
            banned.setdefault(name, set()).update(ko['layers'])
            ban_rules.setdefault(name, set()).add(ko['rule'])
    out: Dict[int, dict] = {}
    for nid, net in pcb_data.nets.items():
        name = getattr(net, 'name', '')
        if not nid or not name or name not in banned:
            continue
        left = [l for l in copper if l not in banned[name]]
        if len(left) != 1:
            continue
        ban = dr.via_disallow_rule(nid, 'through', copper)
        vc = dr.resolve('via_count', dr.item_for_net(nid, 'via', via_type='through'),
                        None, None)
        if ban is not None:
            why = ban.name
        elif vc.max is not None and vc.max <= 0:
            why = vc.source.replace('rule ', '').strip('"')
        else:
            continue
        rules = sorted(ban_rules[name]) + [why]
        out[nid] = {'name': name, 'layer': left[0], 'rules': sorted(set(rules))}
    return out


def config_for_nets(pcb_data, net_ids: Iterable[int], config):
    """`config` for routing `net_ids` under the board's track bans
    (`derive_layer_bans`): a shallow copy whose `layer_costs` FORBID every
    layer a ban binding any of the nets names, or `config` itself when none
    binds them (every board without such a rule: one getattr). And at the
    clearance their own class asks (`GridRouteConfig.for_nets`)."""
    net_ids = tuple(net_ids)
    if getattr(config, 'classes_net_by_net', False):
        config = config.for_nets(net_ids)
    banned = banned_layers(pcb_data, net_ids)
    if not banned:
        return config
    layers = list(getattr(config, 'layers', None) or ())
    if not any(l in banned for l in layers):
        return config
    import copy
    from routing_constants import FORBIDDEN_LAYER_COST
    costs = list(getattr(config, 'layer_costs', None) or [])
    costs += [1.0] * (len(layers) - len(costs))
    cfg = copy.copy(config)
    cfg.layer_costs = [FORBIDDEN_LAYER_COST if l in banned else c
                       for l, c in zip(layers, costs)]
    return cfg


def banned_layers(pcb_data, net_ids: Iterable[int]) -> FrozenSet[str]:
    """The copper layers the board's track bans forbid any of `net_ids`."""
    kos = getattr(pcb_data, '_net_keepouts', None)
    if not kos:
        return frozenset()
    names = [getattr(pcb_data.nets.get(nid), 'name', '') for nid in set(net_ids) if nid]
    out = set()
    for ko in kos:
        if ko.get('layer_ban') and any(n and binds(ko, n) for n in names):
            out |= ko['layers']
    return frozenset(out)


def derive_edge_bands(floors, pcb_data) -> List[dict]:
    """One entry per distinct set of `design_rules.EdgeFloors` a net holds above
    the board's static band: {'name', 'edge_band': True, 'nets', 'track': {layer:
    floor}, 'via': floor}. [] when every net is at the band."""
    groups: Dict[tuple, set] = {}
    for nid, name in ((nid, getattr(n, 'name', '')) for nid, n in pcb_data.nets.items()):
        if not nid or not name or nid not in floors.track:
            continue
        track = {l: v for l, v in floors.track[nid].items() if v > floors.track_band + 1e-9}
        via = floors.via[nid] if floors.via[nid] > floors.via_band + 1e-9 else None
        if track or via is not None:
            groups.setdefault((tuple(sorted(track.items())), via), set()).add(name)
    return [{'name': 'edge clearance', 'edge_band': True, 'nets': frozenset(names),
             'track': dict(track), 'via': via, 'layers': ['*.Cu']}
            for (track, via), names in sorted(groups.items(), key=lambda kv: repr(kv[0]))]


#: A contact finger is a strip the socket's spring wipes along: over the
#: human corpus every mating edge's pads have a median long/short ratio of at
#: least 3.45 (most 4-7), while every pogo, touch, solder-pad or SMD-header
#: footprint the plug predicates also accept is at most 2.0 (a Tag-Connect
#: pad is round, 1.0).
FINGER_MIN_ASPECT = 3.0


def _elongated_fingers(fp) -> bool:
    """Whether a footprint's netted copper pads are strips: their median
    long/short side ratio is at least FINGER_MIN_ASPECT."""
    from paste_apertures import pad_has_copper
    ar = sorted(max(p.size_x, p.size_y) / min(p.size_x, p.size_y)
                for p in fp.pads if p.net_id and pad_has_copper(p)
                and p.size_x > 0 and p.size_y > 0)
    return bool(ar) and ar[len(ar) // 2] >= FINGER_MIN_ASPECT


def derive_contact_fingers(pcb_data) -> List[dict]:
    """One via-only region per copper pad of a mating-contact footprint
    (#1116): a PCB-edge plug (`floorplan.is_board_copper_plug`, #1098) or
    card-edge fingers (`part_class.is_card_fingers`) whose fingers stand at
    the outline (`floorplan.fingers_at_outline`) and are strips
    (`_elongated_fingers`), and the parts on record as a card's edge or
    called one (`card_edges.known`), whose pads KiCad does not mark. A drilled hole in a
    contact finger damages the plating the socket wipes against, so no net's
    via may touch the pad's copper; tracks stay allowed, since they must
    leave the finger. [] when the board has no such footprint.

    The outline and shape tests are what separate a mating edge from the
    other unassembled pad footprints the two predicates accept: touch pads,
    solder pads, an SMD header, where human boards do drop vias, and the
    target of a cable's spring pins, whose pads `derive_contact_pads` holds.
    Distance alone cannot: over the corpus
    a real edge's fingers stand up to 1.0 mm from the outline (Zorro3) and a
    Tag-Connect at the edge stands 1.0 mm from it too. A finger is a strip
    (`_elongated_fingers`), a pogo target a dot."""
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from card_edges import known
    from placement.floorplan import is_board_copper_plug, fingers_at_outline
    from placement.legality import BoardOutlineGate
    from placement.part_class import is_card_fingers
    from check_pads import pad_outline_polygon
    from paste_apertures import pad_has_copper
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    names = frozenset(n.name for nid, n in pcb_data.nets.items() if nid and n.name)
    out: List[dict] = []
    gate, on_record = None, known(pcb_data)
    for ref, fp in sorted((getattr(pcb_data, 'footprints', None) or {}).items()):
        fingers = fp.pads
        if ref in on_record:       # (a hole of the part, the screw's of a module, is no finger)
            fingers = [p for p in fp.pads if not p.drill]
        elif not (is_board_copper_plug(fp) or is_card_fingers(fp)):
            continue
        else:
            if gate is None:
                gate = BoardOutlineGate(pcb_data.board_info, 0.0)
            if not (fingers_at_outline(fp, gate) and _elongated_fingers(fp)):
                continue
        for p in fingers:
            if not pad_has_copper(p) or p.size_x <= 0 or p.size_y <= 0:
                continue
            out.append({'name': f"contact finger {ref}.{p.pad_number}", 'rule': None,
                        'polygon': pad_outline_polygon(p), 'holes': [],
                        'layers': {l for l in p.layers if l in copper} or set(copper), 'ref': ref,
                        'tracks_allowed': True, 'vias_allowed': False, 'nets': names})
    return out


def contact_pads(fp) -> list:
    """The pads of a footprint that something presses on and nothing is soldered
    to: KiCad has a pad type for them, `connect` -- the targets of a programming
    cable's spring pins, a card's fingers. It draws the land round a screw's hole
    with the same type: a pad with a hole of its own part in it is that."""
    from check_pads import pad_outline_polygon
    from obstacle_map import point_in_polygon
    pads = [p for p in fp.pads if p.pad_type == 'connect' and not p.drill and not any('Paste' in l for l in p.layers)]
    holes = [(p.global_x, p.global_y) if p.hole_x is None else (p.hole_x, p.hole_y) for p in fp.pads if p.drill] if pads else ()
    return [p for p in pads if not any(point_in_polygon(x, y, pad_outline_polygon(p)) for x, y in holes)]


def derive_contact_pads(pcb_data, fingers=None) -> List[dict]:
    """One via-only region per contact pad (`contact_pads`) of a part that is no
    card's edge, which `derive_contact_fingers` holds: a hole in the pad, or a
    via's rim on it, is what the spring pin lands on. The router dropped its vias
    there as in any pad: 32 on 16 of the 46 boards of the corpus with such pads,
    where their designers have 2 on one. FINGERS: what derive_contact_fingers
    gave, where it is at hand."""
    from check_pads import pad_outline_polygon
    held = {ko['ref'] for ko in (derive_contact_fingers(pcb_data) if fingers is None else fingers)}
    names = frozenset(n.name for nid, n in pcb_data.nets.items() if nid and n.name)
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    return [{'name': f"contact pad {ref}.{p.pad_number}", 'rule': None,
             'polygon': pad_outline_polygon(p), 'holes': [],
             'layers': {l for l in p.layers if l in copper} or set(copper), 'ref': ref,
             'tracks_allowed': True, 'vias_allowed': False, 'nets': names}
            for ref, fp in sorted((getattr(pcb_data, 'footprints', None) or {}).items()) if ref not in held
            for p in contact_pads(fp) if p.size_x > 0 and p.size_y > 0]


def _strip_footprints(pcb_data):
    """[(ref, footprint)] of the mating-contact footprints whose pads are
    strips and whose copper stays on the board: a plug or card-edge fingers
    (the parts `derive_contact_fingers` reads, before its at-the-outline
    test), and those on record as a card's edge or called one.
    `derive_finger_bands` judges the edge itself."""
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from card_edges import known
    from placement.floorplan import is_board_copper_plug, _copper_pads
    from placement.legality import BoardOutlineGate, pad_copper_overrun_mm, EPS
    from placement.part_class import is_card_fingers
    out, gate, on_record = [], None, known(pcb_data)
    for ref, fp in sorted((getattr(pcb_data, 'footprints', None) or {}).items()):
        if ref in on_record:
            out.append((ref, fp))
            continue
        if not (is_board_copper_plug(fp) or is_card_fingers(fp)):
            continue
        if gate is None:
            gate = BoardOutlineGate(pcb_data.board_info, 0.0)
        if (_elongated_fingers(fp)
                and pad_copper_overrun_mm(_copper_pads(fp), gate) <= EPS):
            out.append((ref, fp))
    return out


#: How far a finger's outer end may stand from the outline and still face
#: the edge: the stock PCIe edge footprints end their fingers 1.3 mm short of
#: it (1.65 at a presence-detect finger), past MATING_FINGER_EDGE_MM.
FINGER_EDGE_REACH = 2.0

#: A gap between neighbouring fingers this many times the row's median gap
#: (a keying notch, a split connector) ends a run: the band does not bridge it.
FINGER_RUN_BREAK = 2.0

#: How far inward from a finger's inner end its EXIT runs (KICAD_FINGER_EXITS):
#: room for the finger's own track to leave on its own layer and turn before
#: any other net's via stands in its way -- two via pitches of the standard
#: tier's 0.45 mm via at 0.1 mm clearance.
FINGER_EXIT_MM = 1.0

#: ...and how far past its exit a finger's VIA PLACE runs (KICAD_FINGER_EXITS): room for one via of that tier and
#: its clearance at the pitch the fingers stand at -- a place in the finger's own column for the via of the finger,
#: or of the finger facing it, which the two exits keep out of their first millimetre.
FINGER_VIA_PLACE_MM = 0.6

#: ...and the narrowest column in which a finger another net faces keeps its WAY IN (KICAD_FINGER_EXITS): a via of
#: that tier (0.45 mm) of the facing finger's net standing in the finger's via place, and the finger's own track of
#: that tier (0.1 mm) running on past it, with the 0.1 mm clearance between them and on each side. In a narrower
#: column that via closes the column: the finger has to step into a neighbour's column on its way in, so no finger of
#: its run may close its column to it.
FINGER_WAY_MIN_COLUMN_MM = 0.45 + 0.1 + 3 * 0.1

#: What of a finger strip's regions is the router's own wish and no rule KiCad grades: no report blames copper in one.
FINGER_WISHES = ('exit', 'place', 'under', 'pair', 'side')


def derive_finger_bands(pcb_data) -> List[dict]:
    """The strip a mating edge connector's fingers occupy, from each finger's
    inner end to the board edge, kept clear of copper the way human card-edge
    designs keep it (#2022): the socket wipes the fingers and the edge past
    them is bevelled, so copper between the fingers or past their outer ends
    is ground off or shorted, and a via there is drilled through the contact
    area. Per run of fingers on each of their copper layers:

    * one region over the run, from the fingers' inner ends to past the edge,
      that no net's via may enter (`finger_band` 'via');
    * one column per finger, from its inner end to past the edge and across
      to the midpoints with its neighbours, that no track of another net may
      enter (`finger_band` 'column'): a track between two fingers, or along
      the strip beside them, crosses some column not its own;
    * and the finger's own strip past its outer end, which its own net may
      not enter either (`finger_band` 'tail'): a finger is entered from its
      inner end.
    * ...nor by its long sides: the gap on either side of a finger, up to the
      midpoints, is closed to its own net as well (`finger_band` 'side'; to a net
      routed alone, for the two lines of a pair come down between their fingers).
      To the router the way beside the finger and in at its middle is as long as
      the one in at its end, and on 10 of 23 boards it lay 2 to 4 mm deep between
      two fingers, where the socket wipes it; of their designers one does that. A
      wish: the runs that finish what is open do not hold it (`handed_on`).
    * with KICAD_FINGER_EXITS on (the default; env_knobs FINGER_EXITS),
      each finger's EXIT (`finger_band` 'exit'): its column carried on from
      its inner end FINGER_EXIT_MM inward, that no OTHER net's via may enter,
      on every layer -- a via anywhere across the column stands in the way
      of the finger's track down its middle. The fingers of a card's two faces stand in line, and a
      via dropped at one face's finger tip stands in front of the finger on
      the other face, whose only way off is straight inward: a board's pairs
      to the connector dropped their vias at their fingers and left the
      facing fingers of six nets walled in, while the human board runs every
      finger's track straight in on its own layer and drops a via only at a
      finger facing one of its own net. An exit is a routing preference, no
      rule KiCad grades: check_drc and the keep-out audit leave it out.
    * ...and each finger's VIA PLACE (`finger_band` 'place'): its column
      carried on FINGER_VIA_PLACE_MM past its exit, that no via may enter
      but one of the finger's own net or of the finger facing it. Past the
      exits a via of a neighbour's net stood across two columns: on an
      8-layer board one finger's via, placed off its own column, took the
      one place the finger beside it had for its own, and that net shipped
      open, where the human board runs every finger in its own column. A
      preference too, not graded.
    * ...and a finger of a net poured on no layer the finger stands on --
      a ground finger, whose net it joins by a via alone -- keeps its WAY TO
      THAT VIA (`finger_band` 'place' too): its column on its own layer,
      from its inner end to the end of its via place, closed to other nets'
      tracks. A pair from the fingers beside it ran across the ground
      finger's column just past its tip, the other face's exit kept its via
      off the first millimetre, and the finger shipped open; the human board
      drops a blind via at such a finger's tip, which a through via cannot.
      So does a finger another net faces, whose net leads anywhere, where
      its column is at least FINGER_WAY_MIN_COLUMN_MM wide: the facing
      finger's exit keeps its via off the first millimetre too, so its one
      way off is the same, straight in on its own layer, past a via of the
      facing finger's net in its via place. On a 1 mm pitch a ground
      finger's track and a supply finger's turned across the columns beside
      them just past their tips, and three signals and a pair's leg there
      shipped open, where the human board runs every finger straight in its
      own column. In a narrower column that via closes the column and the
      finger has to step into a neighbour's: on a 0.6 mm pitch the fingers
      facing a pair's step aside past the pair's vias, one column over, and
      the fingers beside them with them. A finger alone on its net leads
      nowhere and keeps none.
    * ...and A PAIR KEEPS OFF the exits and the via places of the fingers beside its own (`finger_band` 'pair', on
      the finger's own layer; it binds a pair's two lines routed as one, `_binding`): the pairs are laid before the
      nets beside them, which they cannot ask, and stay. One came down from its memory to within half a millimetre of
      three other fingers' tips before it turned to its own, and none of them had a way off left. The designers of
      the 16 boards of the corpus with such an edge run no pair that near across any of their 838 fingers.
    * No track UNDER the strip (`finger_band` 'under'), but a net's to a pad of its own there: on a layer none of the
      part's fingers stands on there is nothing else to reach, no via may stand there, and the edge is ground off at a slant. A pair whose lines had to
      cross ran in under its fingers on an inner layer and out again to its vias, 5 mm for nothing. The designers
      of those 16 boards have no track there at all.

    Regions carry clearance 0: they forbid copper overlap, the way KiCad
    grades a rule area, and a finger's own net reaches its finger down the
    middle of its column. [] when the board has no mating edge connector.
    Fingers whose strips are not axis-aligned are left out."""
    from check_drc import board_edge_geometry, _point_to_rings_distance
    from paste_apertures import pad_has_copper
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    mating = _strip_footprints(pcb_data)
    if not mating:
        return []
    rings, _o, _c = board_edge_geometry(pcb_data.board_info, rect_ring=True)
    if not rings:
        return []
    names = frozenset(n.name for nid, n in pcb_data.nets.items() if nid and n.name)
    # (the poured nets and the layers they pour on: a finger of a net poured on no layer the finger is on reaches its
    # pour by a via alone)
    pour_layers = {}
    for z in getattr(pcb_data, 'zones', None) or ():
        if getattr(z, 'net_name', None) and not getattr(z, 'in_footprint', False):
            pour_layers.setdefault(z.net_name, set()).add(z.layer)
    # (how many pads each net joins: a finger alone on a net with no pour goes nowhere)
    pad_count = {nid: len(getattr(n, 'pads', None) or ()) for nid, n in pcb_data.nets.items()}
    out: List[dict] = []
    import env_knobs
    exits = bool(env_knobs.FINGER_EXITS)
    for ref, fp in mating:
        fingers = [p for p in fp.pads if pad_has_copper(p) and p.size_x > 0
                   and p.size_y > 0 and abs(getattr(p, 'rect_rotation', 0.0) or 0.0) < 1e-6
                   and max(p.size_x, p.size_y) >= FINGER_MIN_ASPECT * min(p.size_x, p.size_y)]
        if len(fingers) < 2:
            continue
        # the strips' long axis is across the edge: v along it, u along the edge
        vert = sum(1 for p in fingers if p.size_y > p.size_x) * 2 >= len(fingers)

        def uv(p):
            """(u0, u1, v0, v1): the pad's extent along / across the edge."""
            hx, hy = p.size_x / 2.0, p.size_y / 2.0
            if vert:
                return (p.global_x - hx, p.global_x + hx, p.global_y - hy, p.global_y + hy)
            return (p.global_y - hy, p.global_y + hy, p.global_x - hx, p.global_x + hx)

        def xy(u, v):
            return (u, v) if vert else (v, u)
        # which end of the strips faces the edge: the one nearer the outline
        near_hi = 0.0
        for p in fingers:
            u0, u1, v0, v1 = uv(p)
            um = (u0 + u1) / 2.0
            near_hi += (_point_to_rings_distance(*xy(um, v0), rings)
                        - _point_to_rings_distance(*xy(um, v1), rings))
        sign = 1.0 if near_hi >= 0 else -1.0       # +1: the edge is at larger v

        def edge_gap(p):
            """How far the finger's outer end stands from the outline."""
            u0, u1, v0, v1 = uv(p)
            return _point_to_rings_distance(*xy((u0 + u1) / 2.0,
                                                v1 if sign > 0 else v0), rings)
        def faces_edge(p):
            """The finger's outer end stands at the outline, nearer it than
            the finger's long sides do."""
            u0, u1, v0, v1 = uv(p)
            vm = (v0 + v1) / 2.0
            side = min(_point_to_rings_distance(*xy(u0, vm), rings),
                       _point_to_rings_distance(*xy(u1, vm), rings))
            g = edge_gap(p)
            return g <= FINGER_EDGE_REACH and g < side
        # The row is the fingers whose outer ends face the edge, and every
        # finger in line with them (a shorter presence-detect finger stops
        # further from the edge). A footprint the plug test accepts can run
        # its strips ALONG the board with one or two near an edge (an edge
        # modelled on a backplane): none faces it, and it has no band.
        anchors = [p for p in fingers if faces_edge(p)]
        if len(anchors) < 2:
            continue
        a0 = min(uv(p)[2] for p in anchors)
        a1 = max(uv(p)[3] for p in anchors)
        fingers = [p for p in fingers if uv(p)[2] < a1 and uv(p)[3] > a0]
        # past the edge by the farthest finger's distance to it, plus a margin
        reach = max(edge_gap(p) for p in fingers) + 1.0
        layers = sorted({l for p in fingers for l in p.layers if l in copper},
                        key=copper.index)

        def facing(p):
            """the nets of the fingers of the other faces in line with `p` (their extents along the edge overlap)"""
            u0, u1 = uv(p)[0], uv(p)[1]
            return {q.net_name for q in fingers if q is not p and q.net_id and q.net_name
                    and not (set(q.layers) & set(p.layers)) and uv(q)[0] < u1 and uv(q)[1] > u0}
        for layer in layers:
            row = sorted((p for p in fingers if layer in p.layers),
                         key=lambda p: uv(p)[0])
            if not row:
                continue
            gaps = [uv(b)[0] - uv(a)[1] for a, b in zip(row, row[1:])]
            med = sorted(gaps)[len(gaps) // 2] if gaps else 0.0
            runs, cur = [], [row[0]]
            for p, g in zip(row[1:], gaps):
                if med > 0 and g > FINGER_RUN_BREAK * med:
                    runs.append(cur)
                    cur = []
                cur.append(p)
            runs.append(cur)
            for run in runs:
                ext = [uv(p) for p in run]
                lefts = [ext[0][0] - med / 2.0] + [
                    (ext[i - 1][1] + ext[i][0]) / 2.0 for i in range(1, len(run))]
                rights = lefts[1:] + [ext[-1][1] + med / 2.0]
                # (whether the run's columns leave a finger room to pass a via of the facing finger's net)
                wide = min(r - l for l, r in zip(lefts, rights)) >= FINGER_WAY_MIN_COLUMN_MM - 1e-9
                # inner = the end away from the edge; edge = past the edge
                inner = [(e[2] if sign > 0 else e[3]) for e in ext]
                outer = [(e[3] if sign > 0 else e[2]) for e in ext]
                edge = max(outer) + reach if sign > 0 else min(outer) - reach

                def rect(u0, u1, va, vb):
                    return [xy(u0, va), xy(u1, va), xy(u1, vb), xy(u0, vb)]
                stair = []
                for i in range(len(run)):
                    stair += [xy(lefts[i], inner[i]), xy(rights[i], inner[i])]
                stair += [xy(rights[-1], edge), xy(lefts[0], edge)]
                out.append({'name': f"finger band {ref} {layer}", 'rule': None,
                            'polygon': stair, 'holes': [], 'layers': set(copper),
                            'tracks_allowed': True, 'vias_allowed': False,
                            'nets': names, 'clearance': 0.0, 'finger_band': 'via',
                            'ref': ref})
                under = set(copper) - set(layers)
                if under:
                    # (a net with a pad of its own there reaches it)
                    (x0, y0), (x1, y1) = (tuple(f(c) for c in zip(*stair)) for f in (min, max))
                    there = {q.net_name for f_ in pcb_data.footprints.values() for q in f_.pads
                             if ('*.Cu' in q.layers or under.intersection(q.layers))
                             and x0 <= q.global_x <= x1 and y0 <= q.global_y <= y1}
                    out.append({'name': f"under the fingers of {ref} {layer}", 'rule': None,
                                'polygon': stair, 'holes': [], 'layers': under,
                                'tracks_allowed': False, 'vias_allowed': True,
                                'nets': names - there, 'clearance': 0.0, 'finger_band': 'under',
                                'ref': ref})
                for i, p in enumerate(run):
                    own = p.net_name if p.net_id else ''
                    out.append({'name': f"finger band {ref}.{p.pad_number} {layer}",
                                'rule': None,
                                'polygon': rect(lefts[i], rights[i], inner[i], edge),
                                'holes': [], 'layers': {layer},
                                'tracks_allowed': False, 'vias_allowed': True,
                                'nets': names - {own}, 'clearance': 0.0,
                                'finger_band': 'column', 'ref': ref,
                                'pad': p.pad_number})
                    if exits:
                        out.append({'name': f"finger exit {ref}.{p.pad_number} {layer}",
                                    'rule': None,
                                    'polygon': rect(lefts[i], rights[i],
                                                    inner[i] - sign * FINGER_EXIT_MM, inner[i]),
                                    'holes': [], 'layers': set(copper),
                                    'tracks_allowed': True, 'vias_allowed': False,
                                    'nets': names - {own}, 'clearance': 0.0,
                                    'finger_band': 'exit', 'ref': ref,
                                    'pad': p.pad_number})
                        out.append({'name': f"finger via place {ref}.{p.pad_number} {layer}",
                                    'rule': None,
                                    'polygon': rect(lefts[i], rights[i],
                                                    inner[i] - sign * (FINGER_EXIT_MM + FINGER_VIA_PLACE_MM),
                                                    inner[i] - sign * FINGER_EXIT_MM),
                                    'holes': [], 'layers': set(copper),
                                    'tracks_allowed': True, 'vias_allowed': False,
                                    'nets': names - {own} - facing(p), 'clearance': 0.0,
                                    'finger_band': 'place', 'ref': ref,
                                    'pad': p.pad_number})
                        # (a finger another net faces may drop no via in its exit, and a ground finger reaches its
                        # net by a via alone: each has one way off, straight in on its own layer to its via place --
                        # the first where its column leaves it room past the facing finger's via)
                        leaves = bool(own) and (pad_count.get(p.net_id, 0) > 1 or own in pour_layers)
                        if leaves:
                            # (a pair whose two fingers stand on either side of this one has to pass it)
                            out.append({'name': f"finger exit {ref}.{p.pad_number} {layer}, for pairs",
                                        'rule': None,
                                        'polygon': rect(lefts[i], rights[i],
                                                        inner[i] - sign * (FINGER_EXIT_MM + FINGER_VIA_PLACE_MM),
                                                        inner[i]),
                                        'holes': [], 'layers': {layer},
                                        'tracks_allowed': False, 'vias_allowed': True,
                                        'nets': names - {own}, 'clearance': 0.0,
                                        'beside': {q.net_name for q in run[max(i - 1, 0):i + 2]},
                                        'finger_band': 'pair', 'ref': ref,
                                        'pad': p.pad_number})
                        if leaves and ((wide and (facing(p) - {own}))
                                       or (own in pour_layers and not (pour_layers[own] & set(p.layers)))):
                            out.append({'name': f"finger way to its via {ref}.{p.pad_number} {layer}",
                                        'rule': None,
                                        'polygon': rect(lefts[i], rights[i],
                                                        inner[i] - sign * (FINGER_EXIT_MM + FINGER_VIA_PLACE_MM),
                                                        inner[i]),
                                        'holes': [], 'layers': {layer},
                                        'tracks_allowed': False, 'vias_allowed': True,
                                        'nets': names - {own}, 'clearance': 0.0,
                                        'finger_band': 'place', 'ref': ref,
                                        'pad': p.pad_number})
                    for a, b in ((lefts[i], ext[i][0]), (ext[i][1], rights[i])) if own else ():
                        if b - a > 1e-6:
                            out.append({'name': f"beside finger {ref}.{p.pad_number} {layer}",
                                        'rule': None,
                                        'polygon': rect(a, b, inner[i], edge),
                                        'holes': [], 'layers': {layer},
                                        'tracks_allowed': False, 'vias_allowed': True,
                                        'nets': frozenset({own}), 'clearance': 0.0, 'wish': True,
                                        'finger_band': 'side', 'ref': ref,
                                        'pad': p.pad_number})
                    if own:
                        out.append({'name': f"finger tail {ref}.{p.pad_number} {layer}",
                                    'rule': None,
                                    'polygon': rect(lefts[i], rights[i], outer[i], edge),
                                    'holes': [], 'layers': {layer},
                                    'tracks_allowed': False, 'vias_allowed': True,
                                    'nets': frozenset({own}), 'clearance': 0.0,
                                    'finger_band': 'tail', 'ref': ref,
                                    'pad': p.pad_number})
    return out


def derive_mating_keepouts(pcb_data) -> List[dict]:
    """The keep-outs a mating edge connector's geometry makes, with no rule
    to name them: no via in a contact finger (#1116) nor in a pad a spring pin
    presses on (`derive_contact_pads`), and no copper in the
    finger strip but a finger's own entry (#2022). One list for every
    derivation site -- `design_rules.install_design_rules` and the KiCad
    oracle's own re-parse (kicad_oracle), which re-derived only the rules
    file's keep-outs and so welded GND through the strip and dropped a via in
    two fingers at once."""
    fingers = derive_contact_fingers(pcb_data)
    return fingers + derive_contact_pads(pcb_data, fingers) + derive_finger_bands(pcb_data)


def derive_hole_rings(pcb_data) -> List[dict]:
    """One region per bare hole in the middle of a pad of its part whose own
    clearance that pad asks for it (kicad_parser.rings_go_to_their_pads): on
    the layers where no such pad has copper there is nobody to ask it, and
    KiCad holds every net off the hole by it (hole_clearance)."""
    from kicad_parser import hole_ring_on, pad_drill_capsule
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or ('F.Cu', 'B.Cu'))
    names = frozenset(n.name for nid, n in pcb_data.nets.items() if nid and n.name)
    out: List[dict] = []
    for ref, fp in sorted((getattr(pcb_data, 'footprints', None) or {}).items()):
        for h in fp.pads:
            layers = {l for l in copper if getattr(h, 'ring_in_pad', 0.0) and hole_ring_on(h, l) > (h.local_clearance or 0.0)}
            if layers:
                out.append({'name': f"the room round the hole of {ref}", 'rule': None, 'polygon': _capsule_ring(*pad_drill_capsule(h)), 'holes': [],
                            'layers': layers, 'tracks_allowed': False, 'vias_allowed': False, 'clearance': h.ring_in_pad, 'nets': names})
    return out


def derive_mask_openings(pcb_data) -> List[dict]:
    """The openings DRAWN in the solder mask that pads stand in (a push button's
    contact field, the bare field under a module: mask_artwork.DrawnOpening),
    each closed on the outer layer it lays bare to the tracks and vias of every
    net without a pad in it: they would lie bare beside the pads, KiCad's
    solder_mask_bridge. One that pads of several nets share is closed to the
    vias of those nets too, and a probe's spot to every via
    (_openings_without_vias). No rule names them, and no net stays open for one
    (mask_openings.lifted). [] in a run told not to keep out of the mask."""
    from mask_artwork import MASK_REGISTRATION, closed_to_others
    from plane_pad_tap import fab_floor_clearance_track
    import routing_defaults
    info = pcb_data.board_info
    on = getattr(info, 'mask_keepouts', None)
    if not (routing_defaults.MASK_KEEPOUTS if on is None else on):
        return []
    names = {nid: n.name for nid, n in pcb_data.nets.items() if nid and n.name}
    off = max(MASK_REGISTRATION, float(getattr(info, 'mask_to_copper_clearance', 0.0) or 0.0))
    least = fab_floor_clearance_track(pcb_data)[0]
    return [{'name': o.label(), 'rule': None, 'polygon': ring, 'holes': holes, 'layers': {o.layer}, 'tracks_allowed': False,
             'vias_allowed': False, 'clearance': off, 'mask_opening': True, 'nets': others}
            for o, may, rings in closed_to_others(pcb_data, least)
            for others in [frozenset(name for nid, name in names.items() if nid not in may)] for ring, holes in rings
            ] + _openings_without_vias(pcb_data, names) + _round_pads_for_open_vias(pcb_data, names, least)


def _openings_without_vias(pcb_data, names) -> List[dict]:
    """The openings of the mask that a track may lie in and a via may not. One
    that pads of several nets stand in (a solder jumper's, the bare field under
    a module) bares every piece of copper in it beside the other nets': KiCad
    names each. A track has to leave its pad through it; a via has not to stand
    in it, and designers' vias as good as never do. So it is closed to the vias
    of its own nets, but for the copper of each net's own pads. And a pad of
    mask alone with no pad in it, a probe's spot on a track: a via there puts
    its hole under the probe, and may be the second net in the spot."""
    from shapely import union_all
    from mask_artwork import _rings, board_drawn_openings
    rooms: Dict[tuple, tuple] = {}
    for o in board_drawn_openings(pcb_data):
        if o.kind == 'pad' and not o.nets:
            rooms.setdefault((o.layer, -1), (o, []))[1].append(o.shape)
        for net_id in o.nets if len(o.nets) > 1 else ():
            own = union_all([copper for nid, copper in o.near if nid == net_id])
            rooms.setdefault((o.layer, net_id), (o, []))[1].append(o.shape.difference(own))
    kept_out = lambda net_id: frozenset(names.values() if net_id < 0 else [names[net_id]] if net_id in names else ())  # noqa: E731
    return [{'name': o.label(), 'rule': None, 'polygon': ring, 'holes': holes, 'layers': {layer}, 'tracks_allowed': True,
             'vias_allowed': False, 'clearance': 0.0, 'mask_opening': True, 'nets': kept_out(net_id)}
            for (layer, net_id), (o, its) in sorted(rooms.items(), key=lambda r: r[0]) if kept_out(net_id)
            for ring, holes in _rings(union_all(its))]


def _round_pads_for_open_vias(pcb_data, names, least) -> List[dict]:
    """On a board whose setup leaves its vias OPEN (mask_openings.OpenVias): a
    region round each pad that names copper, an unplated hole's too, for the
    vias of the other nets, as far as the two openings and the web between them
    reach. [] on every other board."""
    from mask_openings import open_vias
    from paste_apertures import resolve_mask_margin
    asked, out, others = open_vias(pcb_data), [], {}
    if asked is None:
        return out
    for key, fp in sorted((getattr(pcb_data, 'footprints', None) or {}).items()):
        for pad in fp.pads if 'allow_soldermask_bridges' not in (fp.attrs or ()) else ():
            both = pad.drill or '*.Cu' in pad.layers or 'F&B.Cu' in pad.layers
            for layer in asked.layers if any(l.endswith('.Cu') for l in pad.layers) else ():
                if not (both or layer in pad.layers):
                    continue
                is_open = any(m in pad.layers for m in (layer[0] + '.Mask', '*.Mask', 'F&B.Mask'))
                mm = asked.pad(resolve_mask_margin(pad, fp, pcb_data.board_info), is_open)
                if mm <= least + 1e-9:
                    continue
                if pad.net_id not in others:
                    others[pad.net_id] = frozenset(name for nid, name in names.items() if nid != pad.net_id)
                out += [{'name': f"the opening round {key}.{pad.pad_number or 'a hole'} on {layer[0]}.Mask", 'rule': None, 'polygon': ring,
                         'holes': [], 'layers': {layer}, 'tracks_allowed': True, 'vias_allowed': False, 'clearance': mm,
                         'part_clearance': True, 'mask_opening': True, 'nets': others[pad.net_id]} for ring in _pad_copper_rings(pad)]
    return out


def way_round(one, other, stands, room: float, field):
    """The shortest line in the shape FIELD from the pad shape ONE to the pad
    shape OTHER that keeps ROOM from each of the shapes STANDS; None where there
    is none."""
    import shapely
    from shapely.geometry import LineString
    shut = shapely.union_all([s.buffer(room, join_style=2) for s in stands])

    def spots(shape):
        ring = shape.exterior
        ends = np.asarray(ring.coords)
        sides = [i for i, d in enumerate(np.hypot(*np.diff(ends, axis=0).T)) if d > 0.05]
        return [(ends[i] + ends[i + 1]) / 2 for i in sides] + [
            np.asarray(ring.interpolate(t).coords[0]) for t in np.arange(0.0, ring.length, 0.1)]
    a, b = spots(one), spots(other)
    corners = [c for c in shapely.get_coordinates(shut) if field.intersects(shapely.points(c))]
    at = np.asarray(a + b + corners)
    i, j = np.triu_indices(len(at), 1)
    lines = shapely.linestrings(np.stack([at[i], at[j]], axis=1))
    inner = shut.buffer(-1e-3)
    shapely.prepare(inner)
    shapely.prepare(field)
    free = shapely.covers(field, lines) & ~shapely.intersects(inner, lines)
    step = np.full((len(at), len(at)), math.inf)
    step[i[free], j[free]] = step[j[free], i[free]] = shapely.length(lines[free])
    far = np.where(np.arange(len(at)) < len(a), 0.0, math.inf)
    back, left = np.full(len(at), -1), np.ones(len(at), dtype=bool)
    while True:
        k = int(np.argmin(np.where(left, far, math.inf)))
        if not left[k] or not math.isfinite(far[k]):
            return None
        if len(a) <= k < len(a) + len(b):
            break
        left[k] = False
        better = left & (far[k] + step[k] < far - 1e-9)
        far[better], back[better] = far[k] + step[k][better], k
    line = []
    while k >= 0:
        line.append(tuple(at[k]))
        k = int(back[k])
    return LineString(line)


def derive_converter_ways(pcb_data, clearance: float) -> List[dict]:
    """The short ways a converter's current takes on the face its parts stand
    on: from its switching pads (or a transistor's, and its diode's) to the
    coil; from the capacitor at its input to its pins there (of one that steps up,
    from the capacitor at its output to the pad that feeds it); and from the coil to
    the nearest pad of what it feeds. Each is closed
    to the tracks and vias of every other net and kept CLEARANCE from them. The
    whole current goes there, and a designer draws these before any signal
    (switch_patches lays its patches there last). A signal's track or a neighbour
    pin's via took the millimetre between the pads, and the current went round it
    on a tenth of a millimetre.

    A way is straight and as wide as the pads face each other,
    CONVERTER_WAY_WIDTH_MM at least. Where another net's copper, a hole or an
    earlier way of another net stands in that, it is the shortest way round them,
    of that least width. None on two faces, or longer than CONVERTER_WAY_MM. A
    search and a tap hold it as any region; it is a wish of the router all the
    same, no rule of the board: the runs that finish what a route run has left
    open do not hold it, and copper found in it on the finished board is no fault
    to report (`graded`)."""
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from shapely.geometry import LineString, Point, Polygon
    from geometry_utils import via_on_layer
    from kicad_parser import pad_drill_capsule
    from list_nets import power_name_kind
    from paste_apertures import pad_on_copper_side
    import converters
    from geometry_utils import pad_copper
    from switch_patches import output_pads
    shape = pad_copper
    line = lambda xa, ya, xb, yb, r: LineString([(xa, ya), (xb + 1e-6, yb)]).buffer(r)   # noqa: E731
    names = {nid: n.name for nid, n in pcb_data.nets.items() if nid and n.name}

    def stands_in(way, nid, face):
        x0, y0, x1, y1 = way.bounds

        def near(xa, ya, xb, yb, r):
            return (min(xa, xb) - r <= x1 and max(xa, xb) + r >= x0
                    and min(ya, yb) - r <= y1 and max(ya, yb) + r >= y0)
        for ko in out:
            if ko and face in ko['layers'] and names[nid] in ko['nets']:
                yield Polygon(ko['polygon'])
        for s in pcb_data.segments:
            if s.net_id != nid and s.layer == face and near(s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2):
                yield line(s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2)
        for v in pcb_data.vias:
            if v.net_id != nid and near(v.x, v.y, v.x, v.y, v.size / 2) and via_on_layer(v, face):
                yield Point(v.x, v.y).buffer(v.size / 2)
        for fp in pcb_data.footprints.values():
            for o in fp.pads:
                if not near(o.global_x, o.global_y, o.global_x, o.global_y,
                            math.hypot(o.size_x, o.size_y) + (o.drill or 0)):
                    continue
                if o.pad_type == 'np_thru_hole':
                    (xa, ya), (xb, yb), r = pad_drill_capsule(o)
                    yield line(xa, ya, xb, yb, r)
                elif o.net_id != nid and pad_on_copper_side(o, face):
                    yield shape(o)

    def between(nid, face, ones, others):
        """the way between the nearest two pads of the two sides, or None"""
        from shapely.ops import nearest_points
        near = [(shape(p).distance(shape(q)), k, p, q) for k, (p, q) in
                enumerate((p, q) for p in ones for q in others)]
        far, _k, one, other = min(near, default=(0.0, 0, None, None))
        if not 0.0 < far <= CONVERTER_WAY_MM:
            return None
        a, b = shape(one), shape(other)
        p, q = nearest_points(a, b)
        ux, uy = (q.x - p.x) / far, (q.y - p.y) / far
        # (across the way: where the two pads face each other)
        lo, hi = -math.inf, math.inf
        for g in (a, b):
            t = [(y - p.y) * ux - (x - p.x) * uy for x, y in g.exterior.coords]
            lo, hi = max(lo, min(t)), min(hi, max(t))
        half, mid = max(hi - lo, CONVERTER_WAY_WIDTH_MM) / 2, (lo + hi) / 2
        way = Polygon([(p.x + ux * t - uy * s, p.y + uy * t + ux * s) for t, s in
                       ((0.0, mid - half), (far, mid - half), (far, mid + half), (0.0, mid + half))])
        room = way.buffer(clearance - 1e-3)
        if any(room.intersects(o) for o in stands_in(room, nid, face)):
            half = CONVERTER_WAY_WIDTH_MM / 2
            field = a.union(b).convex_hull.buffer((CONVERTER_WAY_MM - far) / 2)
            bent = way_round(a, b, list(stands_in(field, nid, face)), half + clearance - 1e-3, field)
            if bent is None or bent.length > CONVERTER_WAY_MM:
                return None
            way = bent.buffer(half, cap_style=2, join_style=2)
        return {'name': f"way from {one.component_ref} to {other.component_ref}", 'rule': None,
                'polygon': list(way.exterior.coords)[:-1], 'holes': [], 'layers': {face},
                'tracks_allowed': False, 'vias_allowed': False,
                'nets': frozenset(names.values()) - {names[nid]}, 'clearance': clearance,
                'converter_way': True}

    out: List[Optional[dict]] = []
    ids = {name: nid for nid, name in names.items()}
    nodes = converters.nodes(pcb_data)

    def on(ref, net, face):
        return [p for p in pcb_data.footprints[ref].pads if p.net_id == net and p.pad_type != 'np_thru_hole'
                and pad_on_copper_side(p, face)]
    # (the nodes first: where the input's way runs between a switching pin and its coil it is the input's that goes round, or
    # by its pour, and the node has nothing else to go by)
    for node in nodes:
        nid, coil = ids[node['net']], node['inductor']
        for face in ('F.Cu', 'B.Cu'):
            # (from the coil to the parts that carry its current, the chip, or the transistor and its diode, by the
            # least tree, as the patch joins them)
            has = {ref: on(ref, nid, face) for ref in dict.fromkeys([coil, node['part'], *node['parts']])}
            have, rest = has.pop(coil), {ref: pads for ref, pads in has.items() if pads}
            while have and rest:
                _d, ref = min((shape(p).distance(shape(q)), ref) for ref, pads in rest.items() for p in pads for q in have)
                out.append(between(nid, face, rest[ref], have))
                have = have + rest.pop(ref)
    for net, face, _chip, pins, cap in converters.inputs(pcb_data, nodes):
        out.append(between(net, face, [cap], pins))
    for node in nodes:
        coil = node['inductor']
        fed = {p.net_id for p in pcb_data.footprints[coil].pads if p.net_id in names
               and power_name_kind(names[p.net_id]) != 'gnd'} - {ids[n['net']] for n in nodes}
        for face, net in ((f, n) for f in ('F.Cu', 'B.Cu') for n in sorted(fed)):
            out.append(between(net, face, on(coil, net, face), [
                p for p in output_pads(pcb_data, coil, net, face, shape) if p.component_ref != coil]))
    return [ko for ko in out if ko]


#: What a mm of track costs more in the ground of the other sides of an isolation barrier (None), and nearer to their copper than the whole distance the barrier keeps,
#: than a third and than a ninth of it. (A via is worth 7.5 mm of track)
OTHER_SIDES = ((None, 4.0), (1.0, 12.0), (1 / 3, 48.0), (1 / 9, 192.0))


def derive_other_sides(pcb_data, sides=None, only=None) -> List[dict]:
    """For the nets of each side of the board's isolation barriers the ground that is too near to the copper of the others (domains.beside), so that a mains track does not
    run through the low-voltage side beside a signal, the distance gone that the isolator was bought for. NO SEARCH IS CLOSED OUT OF IT: it pays for each mm there, the
    more the nearer (`dearer`), and a little in all of the other sides' ground, so that each side leaves the others their ways. So a net goes round where that is
    worth it, passes a narrow place where it has to, and is never left open for this. A pass that draws a track anew, or ties a pour, stays out of what is too near:
    `nets` are those with no track in it, so that none comes nearer than it was led. A wish of the router, as the converter's ways are. SIDES: the board's domains,
    where they are at hand. ONLY: the sides asked for, by their numbers there (default: all)"""
    from domains import domains
    from shapely import LineString, box, dwithin, prepare
    sides, out = domains(pcb_data) if sides is None else sides, []

    def whole(g):
        """the polygon G in pieces without a hole in them"""
        if g.geom_type != 'Polygon' or not g.interiors:
            return [q for part in getattr(g, 'geoms', ()) for q in whole(part)] if hasattr(g, 'geoms') else [g] if g.geom_type == 'Polygon' and not g.is_empty else []
        (x0, y0, x1, y1), x = g.bounds, g.interiors[0].centroid.x
        return whole(g.intersection(box(x0, y0, x, y1))) + whole(g.intersection(box(x, y0, x1, y1)))
    for k, side in enumerate(sides if len(sides) > 1 else ()):
        if only is not None and k not in only:
            continue
        names, free = frozenset(pcb_data.nets[n].name for n in side['nets']), set(side['nets'])
        laid = [(s, LineString([(s.start_x, s.start_y), (s.end_x + 1e-6, s.end_y)])) for s in pcb_data.segments if s.net_id in free and not s.graphic]
        for share, price in OTHER_SIDES:
            shapes = sides.beside(k, share, pcb_data)
            for g in shapes.values():
                prepare(g)
            within = {s.net_id for s, line in laid if any(l in shapes and dwithin(shapes[l], line, s.width / 2 - 1e-3) for l in (None, s.layer))} if share else free
            out += [{'name': f'the other sides of the barriers of {sides.name(k)}', 'rule': None, 'polygon': [(round(x, 4), round(y, 4)) for x, y in g.exterior.coords[:-1]],
                     'holes': [], 'layers': set(pcb_data.board_info.copper_layers) if l is None else {l}, 'tracks_allowed': False, 'vias_allowed': False,
                     'nets': frozenset(pcb_data.nets[n].name for n in free - within), 'clearance': 0.0, 'wish': True, 'side': names, 'dearer': price}
                    for l, shape in shapes.items() for g in whole(shape)]
            free &= within
    return out


def priced(pcb_data, net_ids: Iterable[int], config) -> List[Tuple[np.ndarray, np.ndarray, float]]:
    """[(track cells, via cells, how much dearer a mm of track is there)]: the ground that the nets NET_IDS pay for (`derive_other_sides`), the dearer last"""
    names, at = {getattr(pcb_data.nets.get(n), 'name', '') for n in net_ids if n}, {}
    for i, ko in enumerate(getattr(pcb_data, '_net_keepouts', None) or ()):
        if ko.get('dearer') and not names.isdisjoint(ko['side']):
            at.setdefault(ko['dearer'], []).append(i)
    return [(*_cells_for(pcb_data, tuple(its), config), price) for price, its in sorted(at.items())]


def binds(ko: dict, net_name: str) -> bool:
    """True when keep-out `ko` forbids its items to net `net_name` (what only a pair keeps off, to no net alone)."""
    return net_name in ko.get('nets', ()) and ko.get('finger_band') != 'pair'


def attach(pcb_data, keepouts: Optional[List[dict]]) -> None:
    """Record the run's net-filtered keep-outs on `pcb_data`. None or [] CLEARS
    any a previous run attached: the GUI hands every run the same long-lived
    PCBData, so a run on a board whose rule was removed (or a tab whose run
    reads no rule) must not keep stamping the previous run's regions."""
    if not keepouts:
        for kept in ('_net_keepouts', '_net_keepout_cells', '_net_keepout_rows', '_net_keepout_masks'):
            pcb_data.__dict__.pop(kept, None)
        return
    pcb_data._net_keepouts = list(keepouts)
    pcb_data._net_keepout_cells = {}
    pcb_data._net_keepout_rows = {}
    pcb_data._net_keepout_masks = {}


class _EdgeBandSink:
    """What add_board_edge_obstacles stamps as permanent board geometry, handed
    to a map a net's band comes and goes on: track cells on `layers` (indices)
    and via cells, each only when asked for."""

    def __init__(self, sink, layers=None, vias=False):
        self.sink, self.layers, self.vias = sink, layers, vias

    def _cells(self, arr):
        if self.layers is None:
            return
        a = np.asarray(arr, dtype=np.int32).reshape(-1, 3)
        a = a[np.isin(a[:, 2], list(self.layers))]
        if len(a):
            self.sink.add_blocked_cells_batch(a)

    def _vias(self, arr):
        if self.vias:
            a = np.asarray(arr, dtype=np.int32).reshape(-1, 2)
            if len(a):
                self.sink.add_blocked_vias_batch(a)

    add_static_blocked_cells_batch = add_blocked_cells_batch = _cells
    add_static_blocked_vias_batch = add_blocked_vias_batch = _vias


def _stamp_edge_band(sink, pcb_data, cfg, ko: dict) -> None:
    """The native edge pass, at the floors ko holds its nets to."""
    from dataclasses import replace
    from obstacle_map import add_board_edge_obstacles
    extra = getattr(cfg, 'edge_extra_clearance', 0.0) or 0.0
    index = {l: i for i, l in enumerate(cfg.layers)}
    by_value: Dict[float, list] = {}
    for layer, v in ko['track'].items():
        if layer in index:
            by_value.setdefault(v, []).append(index[layer])
    for v, layers in by_value.items():
        add_board_edge_obstacles(_EdgeBandSink(sink, layers=layers), pcb_data,
                                 replace(cfg, board_edge_clearance=v, edge_floors=None), extra)
    if ko['via'] is not None:
        add_board_edge_obstacles(_EdgeBandSink(sink, vias=True), pcb_data,
                                 replace(cfg, board_edge_clearance=ko['via'], edge_floors=None),
                                 extra)


class _Recorder:
    """Captures what add_rule_area_keepout_obstacles would stamp, so the keep-out
    rasterisation stays single-sourced."""

    def __init__(self):
        self.cells: List[np.ndarray] = []
        self.vias: List[np.ndarray] = []

    def add_blocked_cells_batch(self, arr):
        """Record (N, 3) track cells."""
        self.cells.append(np.asarray(arr, dtype=np.int32))

    def add_blocked_vias_batch(self, arr):
        """Record (N, 2) via cells."""
        self.vias.append(np.asarray(arr, dtype=np.int32))


def _binding(pcb_data, net_ids: Iterable[int], pair: bool = False, search: bool = False) -> Tuple[int, ...]:
    """Indices of the keep-out REGIONS that bind any of `net_ids` (a layer
    ban is no region: `config_for_nets` honours it); of a `search` not those
    it pays for (`priced`).

    What a contact finger keeps free it keeps for its own net's way in, and the
    two nets of a pair come to their two fingers side by side: so such a region
    binds nets that go together only if it is none of theirs, and an opening of
    the solder mask (`derive_mask_openings`) likewise. Closed to a pair
    for its other line's sake, the two columns of a pair's fingers left it no
    place to start from within reach of a card edge. `pair`: they are a pair's two
    lines routed as one, which keep off the ways out of the fingers beside theirs too."""
    kos = getattr(pcb_data, '_net_keepouts', None) or []
    names = [n for n in (getattr(pcb_data.nets.get(nid), 'name', '') for nid in set(net_ids) if nid) if n]

    def bound(ko):
        band = ko.get('finger_band')
        if band == 'pair':
            return pair and ko['nets'].issuperset(names) and not ko['beside'].issuperset(names)
        if band == 'side':
            return len(names) == 1 and binds(ko, names[0])
        return (all if band in ('column', 'exit', 'place') or ko.get('mask_opening') else any)(binds(ko, n) for n in names)
    return tuple(i for i, ko in enumerate(kos) if names and not ko.get('layer_ban') and not (search and ko.get('dearer')) and bound(ko))


def _stamper(pcb_data, idx: Tuple[int, ...], whole: bool = False):
    """`stamp(map, config)` that rasterises keep-outs `idx` into `map` with
    the native keep-out pass, so the rasterisation stays single-sourced.
    ``whole``: not cut to the bounds of the map asked for (a window's)."""
    from obstacle_map import add_rule_area_keepout_obstacles
    from routing_config import extra_past_scalar
    kos = [pcb_data._net_keepouts[i] for i in idx]
    # mask_keepouts=False: the board's own map stamps the mask artwork; this
    # pass adds only the net-filtered keep-outs
    areas = [ko for ko in kos if not ko.get('edge_band')]
    shim = SimpleNamespace(board_info=SimpleNamespace(
        keepouts=areas,
        board_bounds=None if whole else getattr(pcb_data.board_info, 'board_bounds', None),
        mask_keepouts=False))
    bands = [ko for ko in kos if ko.get('edge_band')]

    def stamp_into(sink, cfg):
        # a region with a clearance of its own (a part's, #2071; the 0 of a finger
        # strip's; a converter's way) takes that in place of the config's -- and with
        # it the member offset a centreline config folds into its clearance, so that
        # is added back: held off the pair's middle alone, the search came by ways with
        # one line inside the region, and the check behind it refused the pair
        off = float(getattr(cfg, 'edge_extra_clearance', 0.0) or 0.0)
        if off or any(ko.get('from_hole') for ko in areas):
            shim.board_info.keepouts = [ko if ko.get('clearance') is None else dict(
                ko, clearance=past_rim(ko, cfg.via_size, cfg.via_drill) + off) for ko in areas]
        if areas:
            # a centreline config's clearance carries the member half-pitch's
            # scalar; what a layer's own half-pitch adds past it rides here
            add_rule_area_keepout_obstacles(
                sink, shim, cfg, extra_clearance=extra_past_scalar(
                    getattr(cfg, 'edge_extra_clearance', 0.0) or 0.0))
        for ko in bands:
            _stamp_edge_band(sink, pcb_data, cfg, ko)
    return stamp_into


def _unique_rows(parts, width):
    """np.unique(np.concatenate(parts), axis=0), the same rows in the same
    (lexicographic) order, by the rows packed into int64 when their span fits
    (the axis=0 unique sorts structured rows, several times slower on the
    hundred-thousand-cell sets a finger strip stamps): ticked off on a raster of
    their box where they fill a good part of it, as the cells of a region do,
    else sorted."""
    if not parts:
        return np.empty((0, width), dtype=np.int32)
    arr = np.concatenate(parts)
    if len(arr) == 0:
        return np.empty((0, width), dtype=np.int32)
    lo = arr.min(axis=0).astype(np.int64)
    span = arr.max(axis=0).astype(np.int64) - lo + 1
    total = 1
    for v in span:
        total *= int(v)
    if total >= (1 << 62):
        return np.unique(arr, axis=0)
    rel = arr.astype(np.int64) - lo
    packed = rel[:, 0]
    for c in range(1, width):
        packed = packed * int(span[c]) + rel[:, c]
    if total <= 16 * len(packed):
        there = np.zeros(total, dtype=bool)
        there[packed] = True
        packed = np.flatnonzero(there)
    else:
        packed = np.sort(packed)        # (numpy's own unique hashes them first: seven times as long where few are twice)
        packed = packed[np.concatenate(([True], packed[1:] != packed[:-1]))]
    out = np.empty((len(packed), width), dtype=np.int64)
    for c in range(width - 1, 0, -1):
        packed, out[:, c] = np.divmod(packed, int(span[c]))
    out[:, 0] = packed
    return (out + lo).astype(arr.dtype)


def _groups(pcb_data, idx: Tuple[int, ...]) -> List[Tuple[int, ...]]:
    """Keep-outs `idx` parted by the nets they bind: those of one group go on a
    map and off it together, whichever net the map is for."""
    kos = pcb_data._net_keepouts
    held = pcb_data.__dict__.get('_net_keepout_groups')
    if held is None or held[0] is not kos or len(held[1]) != len(kos):
        first: Dict[frozenset, int] = {}
        held = pcb_data._net_keepout_groups = (
            kos, [first.setdefault(frozenset(ko.get('nets', ())), i) for i, ko in enumerate(kos)])
    by: Dict[int, List[int]] = {}
    for i in idx:
        by.setdefault(held[1][i], []).append(i)
    return [tuple(its) for its in by.values()]


#: how many cells of regions' masks a board keeps, a byte each (`_kept_mask`)
_MASKS_HELD = 128_000_000


def _kept_mask(pcb_data, kos: Tuple[dict, ...], key: tuple, make):
    """What ``make()`` answers of the regions `kos`, (it, how many cells it
    holds), kept on the board under ``key``. The board's windows share it, and
    `attach` drops it with the regions."""
    kept: Dict = pcb_data.__dict__.setdefault('_net_keepout_masks', {})
    key = (tuple(map(id, kos)), *key)
    if key not in kept:
        got, cells = make()
        if kept.get('cells', 0) + cells > _MASKS_HELD:
            kept.clear()
        kept['cells'] = kept.get('cells', 0) + cells
        kept[key] = got, kos            # (the regions with it: an id is a region's own as long as it is held)
    return kept[key][0]


def _pad_regions_cells(pcb_data, idx: Tuple[int, ...], config) -> Tuple[np.ndarray, np.ndarray]:
    """The cells of regions round the pads of a part (#2071), all of `idx`.
    They are rasterised once for a track's width and once for a via's size,
    whole, and cut to the map asked for: a net shut in by a hundred such regions
    is asked for in hundreds of small windows, and each of them made every region
    anew."""
    from dataclasses import replace
    from routing_config import GridCoord
    kos = tuple(pcb_data._net_keepouts[i] for i in idx)
    b, coord, out = getattr(pcb_data.board_info, 'board_bounds', None), GridCoord(config.grid_step), []
    for width, size in ((3, config.track_width), (2, config.via_size)):       # (a track's cell with its layer, a via's)
        def make():
            rec = _Recorder()
            _stamper(pcb_data, idx, whole=True)(rec, replace(config, track_width=size, via_size=size))
            rows = rec.cells if width == 3 else rec.vias
            if not rows:
                return ((0, 0, 0), np.zeros((0, 0, 0), dtype=bool)), 0
            at = np.zeros((sum(map(len, rows)), 3), dtype=np.int32)
            at[:, :width] = np.concatenate(rows)
            lo = at.min(axis=0)
            mask = np.zeros((at.max(axis=0) - lo + 1)[::-1], dtype=bool)
            mask[tuple((at - lo)[:, ::-1].T)] = True
            return (tuple(map(int, lo)), mask), mask.size
        if all(ko.get('tracks_allowed' if width == 3 else 'vias_allowed', True) for ko in kos):
            out.append(np.empty((0, width), dtype=np.int32))
            continue
        # (what a region keeps off a via's hole is told by the drill, whatever the via's size)
        holes = [bool(ko.get('from_hole')) for ko in kos] if width == 2 else [False]
        (x0, y0, z0), mask = _kept_mask(pcb_data, kos, (
            width, config.grid_step, None if all(holes) else size, config.via_drill if any(holes) else None,
            getattr(config, 'edge_extra_clearance', 0.0), tuple(config.layers)), make)
        if b is not None:
            # (the window's own columns and rows of it, as the rasteriser cuts a region to its map)
            (i0, j0), (i1, j1) = coord.to_grid(*b[:2]), coord.to_grid(*b[2:])
            mask = mask[:, max(j0 - y0, 0):max(j1 - y0 + 1, 0), max(i0 - x0, 0):max(i1 - x0 + 1, 0)]
            x0, y0 = max(x0, i0), max(y0, j0)
        if mask.size:
            z, y, x = np.nonzero(mask)
            out.append(np.column_stack([x + x0, y + y0, z + z0][:width]).astype(np.int32))
        else:
            out.append(np.empty((0, width), dtype=np.int32))
    return tuple(out)


#: (added to a cell's coordinates so that a cell is one whole number: 400 m off the origin at 0.05 mm)
_FAR = 1 << 23


def _columns(rows: np.ndarray) -> np.ndarray:
    """Cells `rows` [gx, gy] or [gx, gy, layer], each once, as the columns they
    make: [gx, lowest gy, highest gy], and the layer behind."""
    if not len(rows):
        return np.empty((0, rows.shape[1] + 1), dtype=np.int32)
    at = rows.astype(np.int64)
    key = np.sort((at[:, 2] << 48 if rows.shape[1] > 2 else 0) + ((at[:, 0] + _FAR) << 24) + at[:, 1] + _FAR)
    first = np.flatnonzero(np.concatenate(([True], key[1:] != key[:-1] + 1)))
    lo, hi = key[first], key[np.append(first[1:], len(key)) - 1]
    out = [((lo >> 24) & 0xFFFFFF) - _FAR, (lo & 0xFFFFFF) - _FAR, (hi & 0xFFFFFF) - _FAR, lo >> 48]
    return np.column_stack(out[:rows.shape[1] + 1]).astype(np.int32)


def _rows(columns: np.ndarray) -> np.ndarray:
    """The cells of `_columns` a row each, by gx, gy and layer."""
    from obstacle_cache import expand_via_spans
    cells = expand_via_spans(columns[:, :3])
    if columns.shape[1] < 4:
        return cells
    layer = np.repeat(columns[:, 3], columns[:, 2] - columns[:, 1] + 1)
    return np.column_stack((cells, layer))[np.lexsort((layer, cells[:, 1], cells[:, 0]))]


def _geometry(pcb_data, idx: Tuple[int, ...], config) -> tuple:
    return (idx, config.grid_step, config.track_width, config.clearance,
            getattr(config, 'edge_extra_clearance', 0.0),
            config.via_size, config.via_drill, tuple(config.layers),
            getattr(pcb_data.board_info, 'board_bounds', None))


def _cells_for(pcb_data, idx: Tuple[int, ...], config) -> Tuple[np.ndarray, np.ndarray]:
    """`_columns_for` a cell a row, (track cells (N, 3), via cells (M, 2)), for
    who reads them so: the plan's tables, and the ground a net pays for. The
    same tables each time they are asked (both are remembered by them)."""
    cache: Dict = pcb_data.__dict__.setdefault('_net_keepout_rows', {})
    key = _geometry(pcb_data, idx, config)
    if key not in cache:
        cache[key] = tuple(map(_rows, _columns_for(pcb_data, idx, config)))
    return cache[key]


def _columns_for(pcb_data, idx: Tuple[int, ...], config) -> Tuple[np.ndarray, np.ndarray]:
    """What keep-outs `idx` stamp at the run's geometry, each cell once, as
    columns of cells: (track (K, 4) [gx, lowest gy, highest gy, layer], via
    (K, 3)). Kept for good on pcb_data, per (`idx`, geometry, clip): asked
    group by group (`_groups`), a region is rasterised once per geometry and
    held once. (A rescue asks at a dozen geometries; a cell a row, a region of
    830,000 cells was 10 MB at each, and laying such regions on a map and
    lifting them a sixth of a pair step.) (A finger strip gives each
    finger net a binding set of its own -- every column but its own --, each a
    near copy of the whole strip: a hundred and fifty of them, on a board of
    nine hundred keep-outs, were made again and again out of a cache of
    sixteen.)

    The clip (board_bounds) is part of the key because the rasteriser clips
    to it: keyed on geometry alone, a window's clipped cells would be handed
    to a whole-board route at the same geometry, which would then see only
    part of the region. A rescue window (plane_pad_tap.make_local_window)
    keeps its own cache, so its clipped cells go with it."""
    key = _geometry(pcb_data, idx, config)
    cache: Dict = pcb_data.__dict__.setdefault('_net_keepout_cells', {})
    if key not in cache:
        if all(pcb_data._net_keepouts[i].get('part_clearance') for i in idx):
            its = _pad_regions_cells(pcb_data, idx, config)
        else:
            rec = _Recorder()
            _stamper(pcb_data, idx)(rec, config)
            its = _unique_rows(rec.cells, 3), _unique_rows(rec.vias, 2)
        cache[key] = tuple(map(_columns, its))
    return cache[key]


def block(obstacles, pcb_data, net_ids: Iterable[int], config, classes: bool = True, search: bool = False):
    """Block the keep-outs binding any of `net_ids` in `obstacles`; returns
    the call that removes exactly what was added (`stamp`). A map built for
    those nets alone (the plane finalize's base map) keeps them for good.

    Via cells reach every via map the list twins (add/remove_vias_list) do:
    rung 0 at the run's via, the #568 small rung at the run's via (a superset
    for the smaller fab via) when the map populates it, and each #530 per-net rung at its OWN via
    (#1226 `_stamp_rungs_at_own_via`, whose remove twin re-derives the same
    rows), so a search at any rung sees the region."""
    if obstacles is None:
        return lambda: None
    from obstacle_cache import block_class_rest
    # (what these nets' classes ask of other copper beyond the map every net shares)
    back = block_class_rest(obstacles, pcb_data, net_ids, config) if classes else []
    back.append(_block_bound(obstacles, pcb_data, net_ids, config, search))

    def reopen():
        for undo in reversed(back):
            undo()
    return reopen


def may_bind(pcb_data, config) -> bool:
    """Whether `block` may have anything to stamp, for some net of the board."""
    return bool(getattr(pcb_data, '_net_keepouts', None)) or getattr(config, 'classes_net_by_net', False) and max(
        config.net_clearances.values(), default=0.0) > config.shared_config().net_clearance_floor + 1e-9


def _block_bound(obstacles, pcb_data, net_ids: Iterable[int], config, search: bool = False):
    """`block` for the keep-outs of the board that bind some nets."""
    if not getattr(pcb_data, '_net_keepouts', None):
        return lambda: None
    # (a map of centrelines is a pair's: centerline_config)
    idx = _binding(pcb_data, net_ids, pair=bool(getattr(config, 'edge_extra_clearance', 0.0)), search=search)
    if not idx:
        return lambda: None
    if any(pcb_data._net_keepouts[i].get('via_ban') for i in idx):
        # no via anywhere: every cell, at every via's size
        shut = _shut_to_vias(obstacles, pcb_data, config)
        rest = [i for i in idx if not pcb_data._net_keepouts[i].get('via_ban')]
        more = _block_regions(obstacles, pcb_data, tuple(rest), config) if rest else None

        def reopen():
            shut()
            if more is not None:
                more()
        return reopen
    return _block_regions(obstacles, pcb_data, idx, config)


def _shut_to_vias(obstacles, pcb_data, config):
    """Every via cell of the map blocked, on every via map it has; returns the
    call that opens them again."""
    from obstacle_map import _per_net_rung_geometry, _rung_small_armed, populated_via_rungs
    b = getattr(pcb_data.board_info, 'board_bounds', None) or _whole_board(pcb_data)
    key = (config.grid_step, b)
    cache = pcb_data.__dict__.setdefault('_every_via_cell_cache', OrderedDict())
    cells = cache.get(key)
    if cells is None:
        while len(cache) >= 4:              # (a rescue asks for one window after another)
            cache.popitem(last=False)
        xs, ys = (np.arange(math.floor(b[k] / config.grid_step) - 1,
                            math.ceil(b[k + 2] / config.grid_step) + 2, dtype=np.int32) for k in (0, 1))
        cells = cache[key] = np.empty((len(xs) * len(ys), 2), dtype=np.int32)
        cells[:, 0], cells[:, 1] = np.repeat(xs, len(ys)), np.tile(ys, len(xs))
    small = (_rung_small_armed() and hasattr(obstacles, 'add_blocked_vias_small_batch')
             and 1 in populated_via_rungs(obstacles))
    rungs = [r for r, _d, _h in _per_net_rung_geometry(obstacles, config)] \
        if hasattr(obstacles, 'rung_count') else []
    obstacles.add_blocked_vias_batch(cells)
    if small:
        obstacles.add_blocked_vias_small_batch(cells)
    for r in rungs:
        obstacles.add_blocked_vias_rung_batch(r, cells)

    def reopen():
        obstacles.remove_blocked_vias_batch(cells)
        if small:
            obstacles.remove_blocked_vias_small_batch(cells)
        for r in rungs:
            obstacles.remove_blocked_vias_rung_batch(r, cells)
    return reopen


def _block_regions(obstacles, pcb_data, idx: Tuple[int, ...], config):
    """`block` for the regions ``idx``, by the cells each group of them covers."""
    # (the router's map takes and gives back a column at a time; the plan's tables a cell at a time)
    whole = hasattr(obstacles, 'remove_blocked_cell_spans_batch')
    groups = _groups(pcb_data, idx)
    parts = [(_columns_for if whole else _cells_for)(pcb_data, its, config) for its in groups]
    cells, vias = [c for c, _v in parts if len(c)], [v for _c, v in parts if len(v)]
    add_cells, add_vias, off_cells, off_vias = (
        getattr(obstacles, f'{do}_blocked_{what}_batch') for do in ('add', 'remove')
        for what in (('cell_spans', 'via_spans') if whole else ('cells', 'vias')))
    from obstacle_map import (_rung_small_armed, _stamp_rungs_at_own_via,
                              populated_via_rungs)
    # #1070: an unpopulated small rung falls back to rung 0, which sees the
    # region; stamped, it would hold the region ALONE (a rescue clone map)
    small = (_rung_small_armed() and hasattr(obstacles, 'add_blocked_vias_small_batch')
             and 1 in populated_via_rungs(obstacles))
    rungs = vias and hasattr(obstacles, 'rung_count')
    small_vias = [v for its in groups for v in _cells_for(pcb_data, its, config)[1:] if len(v)] if small else ()
    for c in cells:
        add_cells(c)
    for v in vias:
        add_vias(v)
    for v in small_vias:
        obstacles.add_blocked_vias_small_batch(v)
    if rungs:
        _stamp_rungs_at_own_via(obstacles, config, _stamper(pcb_data, idx))

    def remove():
        # (the last first: the plan's tables keep what stood under each, and two groups may close the same cell)
        for c in reversed(cells):
            off_cells(c)
        for v in reversed(vias):
            off_vias(v)
        for v in small_vias:
            obstacles.remove_blocked_vias_small_batch(v)
        if rungs:
            _stamp_rungs_at_own_via(obstacles, config, _stamper(pcb_data, idx),
                                    remove=True)
    return remove


@contextlib.contextmanager
def stamp(obstacles, pcb_data, net_ids: Iterable[int], config, classes: bool = True):
    """The keep-outs binding any of `net_ids`, blocked in `obstacles` for the
    duration of the block (`block`), for a search. ``classes`` False: for tables
    that hold each net's own class already (plan_together)."""
    remove = block(obstacles, pcb_data, net_ids, config, classes, search=True)
    try:
        yield
    finally:
        remove()


def centerline_config(config):
    """The geometry a diff-pair CENTRELINE map is stamped at. The members run
    (layer width + diff_pair_gap) / 2 either side of the centreline, so the
    band a region keeps the centreline out of grows by that offset -- the
    extra clearance route_diff builds every other obstacle of that map with
    (`centreline_extra_clearance`, each layer's own, #1729): the clearance
    takes the call's, and `edge_extra_clearance` carries the per-layer values
    (the region stamp reads what a layer adds past the call's).
    Stamped at the plain run geometry, a member could come up to
    (track_width + diff_pair_gap) / 2 - clearance INTO the region
    (lvds_converter_dualclk /CLK+: its copper over the edge by 0.5 um)."""
    from dataclasses import replace
    from diff_pair_routing import centreline_extra_clearance
    extra = centreline_extra_clearance(config)
    return replace(config, clearance=config.clearance + float(extra),
                   edge_extra_clearance=extra)


def stamping(net_ids_of, maps_of, centerline: bool = False):
    """Decorator for a route function that reaches the A* on its own maps:
    for the duration of each call, stamp the keep-outs binding
    ``net_ids_of(args)`` into every distinct map ``maps_of(args)`` names
    (``args`` = the call's bound arguments by parameter name; the function
    takes ``pcb_data`` and ``config``), at the centreline geometry
    (`centerline_config`) when the function lays a diff pair's centreline.
    Inert, beyond one getattr, on a board with no net-filtered keep-out.

    The body is called through ``__wrapped__`` at call time, so a test can
    swap in a probe and see what the A* would see."""
    def deco(fn):
        import functools
        import inspect
        sig = inspect.signature(fn)

        @functools.wraps(fn)
        def run(*args, **kwargs):
            pcb_data = args[0] if args else kwargs.get('pcb_data')
            bound = sig.bind(*args, **kwargs)
            a = bound.arguments
            if not may_bind(pcb_data, a['config']):
                return run.__wrapped__(*args, **kwargs)
            nets, seen = tuple(net_ids_of(a)), []
            cfg = centerline_config(a['config']) if centerline else a['config']
            # #1527: the nets' track bans, as forbidden layers of the
            # config the body routes with
            routed = config_for_nets(pcb_data, nets, a['config'])
            if routed is not a['config']:
                a['config'] = routed
                args, kwargs = bound.args, bound.kwargs
            with contextlib.ExitStack() as stack:
                for m in maps_of(a):
                    if m is not None and not any(m is s for s in seen):
                        seen.append(m)
                        stack.enter_context(stamp(m, pcb_data, nets, cfg))
                return run.__wrapped__(*args, **kwargs)
        return run
    return deco


def _on_layer(ko_layers, layer: str) -> bool:
    """Does a region on `ko_layers` exist on copper layer `layer`? The
    composite tokens are the ones the keep-out rasteriser expands."""
    return (layer in ko_layers or '*.Cu' in ko_layers
            or (layer in ('F.Cu', 'B.Cu') and bool({'F&B.Cu', 'F&B'} & set(ko_layers))))


def _via_layers(via, copper: List[str]) -> List[str]:
    """The copper layers a via's barrel spans, in board order (a through via:
    all of them)."""
    ends = [l for l in (getattr(via, 'layers', None) or ()) if l in copper]
    if len(ends) < 2:
        return list(copper)
    i, j = sorted((copper.index(ends[0]), copper.index(ends[-1])))
    return copper[i:j + 1]


def audit_items(pcb_data, segments, vias, keepouts):
    """Every item of `segments` / `vias` a net-filtered keep-out forbids and
    that INTERSECTS its region (the polygon minus its holes), or -- a track
    ban (#1527) -- that lies on one of its layers: `(keep-out, 'track' |
    'via', item)`, in keep-out order. `audit` counts them per (region, net);
    check_drc grades each one as KiCad's items_not_allowed."""
    from geometry_utils import segment_to_segment_distance
    from obstacle_map import point_in_polygon, point_to_polygon_edge_distance
    names = {nid: n.name for nid, n in pcb_data.nets.items() if nid and n.name}
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    eps = 1e-6
    # (a board's vias by their place: a region round each pad would ask every one of them)
    vias = list(vias)
    by_x = sorted(range(len(vias)), key=lambda i: vias[i].x) if len(vias) > 16 else None
    xs, widest = [vias[i].x for i in by_x or ()], max((v.size for v in vias), default=0.0) / 2

    def bound(ko, nid):
        name = names.get(nid)
        return bool(name) and binds(ko, name)

    for ko in keepouts:
        if ko.get('edge_band') or ko.get('finger_band') in FINGER_WISHES:
            # (edge_rule_grade's, and KiCad reports it under another name)
            continue
        if ko.get('layer_ban'):
            # a track ban covers the board: every bound-net track on one of
            # its layers is an item KiCad does not allow
            for s in segments:
                if (not getattr(s, 'graphic', False) and s.layer in ko['layers']
                        and bound(ko, s.net_id)):
                    yield ko, 'track', s
            continue
        if ko.get('via_ban'):
            for v in vias:
                if bound(ko, v.net_id):
                    yield ko, 'via', v
            continue
        ring = ko['polygon']
        rings = [ring] + [h for h in (ko.get('holes') or []) if len(h) >= 3]
        edges = [e for rg in rings for e in zip(rg, rg[1:] + rg[:1])]
        x0 = min(p[0] for p in ring)
        y0 = min(p[1] for p in ring)
        x1 = max(p[0] for p in ring)
        y1 = max(p[1] for p in ring)

        def inside(x, y):
            # even-odd over the outline and its holes
            return sum(point_in_polygon(x, y, rg) for rg in rings) % 2 == 1

        def near(x, y, r):
            return any(point_to_polygon_edge_distance(x, y, rg) < r - eps for rg in rings)

        # a part's clearance region (#2071) forbids copper within its
        # `clearance` of the ring (edge to edge), every other region its
        # inside (0.0 or no key)
        gap = float(ko.get('clearance') or 0.0)

        def hit(xa, ya, xb, yb, r):
            if (max(xa, xb) < x0 - r or min(xa, xb) > x1 + r
                    or max(ya, yb) < y0 - r or min(ya, yb) > y1 + r):
                return False
            if inside(xa, ya) or inside(xb, yb):
                return True
            return any(segment_to_segment_distance(xa, ya, xb, yb, a[0], a[1], b[0], b[1])
                       < r - eps for a, b in edges)

        if not ko.get('tracks_allowed', True):
            for s in segments:
                if getattr(s, 'graphic', False) or not _on_layer(ko['layers'], s.layer):
                    continue
                if bound(ko, s.net_id) and hit(s.start_x, s.start_y, s.end_x, s.end_y,
                                               s.width / 2 + gap):
                    yield ko, 'track', s
        if not ko.get('vias_allowed', True):
            far = widest + gap + eps
            for v in vias if by_x is None else [vias[i] for i in sorted(
                    by_x[bisect.bisect_left(xs, x0 - far):bisect.bisect_right(xs, x1 + far)])]:
                if not (x0 - far <= v.x <= x1 + far and y0 - far <= v.y <= y1 + far) or not any(
                        _on_layer(ko['layers'], l) for l in _via_layers(v, copper)):
                    continue
                if bound(ko, v.net_id) and (inside(v.x, v.y) or near(
                        v.x, v.y, v.size / 2 + past_rim(ko, v.size, getattr(v, 'drill', None)))):
                    yield ko, 'via', v


#: grid cells to a side of a square of `via_site_filter`'s index of regions
_SITE_SQUARE = 32


def via_site_filter(pcb_data, net_id: int, via_size: float, layers=None, grid_step: Optional[float] = None,
                    via_drill: Optional[float] = None):
    """An (x, y) -> bool predicate: may a via of `net_id` (diameter
    `via_size`, spanning `layers`; None = a through via) sit at (x, y)
    without entering a region that forbids it the net's vias? None when no
    region does, so a caller adds nothing to its search.

    For a via search that places on maps of its own, which `stamp()` never
    reaches (the pad taps): skipping the sites `audit` would refuse lets the
    search go on to the next site rather than fail. It judges each site by
    `audit_items`, so the two cannot disagree; a bounding-box test keeps the
    far sites cheap. Of the places of a grid of `grid_step` it answers from each
    region's raster, by the same test: such a search asks for all of them, two
    million in a run, which were half its time one by one."""
    net = pcb_data.nets.get(net_id)
    name = getattr(net, 'name', None)
    kos = [ko for ko in getattr(pcb_data, '_net_keepouts', None) or ()
           if not ko.get('edge_band') and not ko.get('layer_ban')
           and not ko.get('vias_allowed', True) and name and binds(ko, name)]
    if not kos:
        return None
    if any(ko.get('via_ban') for ko in kos):
        return lambda x, y: False
    view = SimpleNamespace(nets={net_id: net}, board_info=pcb_data.board_info)
    boxes = []
    for ko in kos:
        r = via_size / 2 + past_rim(ko, via_size, via_drill)
        boxes.append((min(p[0] for p in ko['polygon']) - r, min(p[1] for p in ko['polygon']) - r,
                      max(p[0] for p in ko['polygon']) + r, max(p[1] for p in ko['polygon']) + r))
    vlayers = list(layers or ())
    held = _site_rasters(pcb_data, kos, via_size, via_drill, vlayers, grid_step) if grid_step else None

    def allowed(x, y):
        if held is not None:
            gx, gy = round(x / grid_step), round(y / grid_step)
            if gx * grid_step == x and gy * grid_step == y:
                for x0, y0, nx, ny, shut in held.get((gx // _SITE_SQUARE, gy // _SITE_SQUARE), ()):
                    if 0 <= gx - x0 < nx and 0 <= gy - y0 < ny and shut()[(gy - y0) * nx + gx - x0]:
                        return False
                return True
        near = [ko for ko, (x0, y0, x1, y1) in zip(kos, boxes)
                if x0 <= x <= x1 and y0 <= y <= y1]
        if not near:
            return True
        via = SimpleNamespace(x=x, y=y, size=via_size, drill=via_drill, layers=vlayers, net_id=net_id)
        return next(audit_items(view, (), (via,), near), None) is None

    return allowed


def _site_rasters(pcb_data, kos, via_size: float, via_drill: Optional[float], vlayers, grid_step: float):
    """{(column, row) of squares of the grid: the regions `kos` that reach into one,
    each as (the corner and size of its box, a call: a byte a cell, no via there)},
    by the test `audit_items` puts to one via. A region is rasterised when a place
    in its box is first asked for. None where one has a hole in it."""
    from obstacle_map import _rasterize_polygon_box
    from routing_config import GridCoord
    copper, coord = list(getattr(pcb_data.board_info, 'copper_layers', None) or []), GridCoord(grid_step)
    on = _via_layers(SimpleNamespace(layers=vlayers), copper)
    held: Dict[Tuple[int, int], list] = {}
    for ko in kos:
        if ko.get('finger_band') in FINGER_WISHES or not any(_on_layer(ko['layers'], l) for l in on):
            continue
        if len(ko['polygon']) < 3 or any(len(h) >= 3 for h in ko.get('holes') or ()):
            return None
        reach = via_size / 2 + past_rim(ko, via_size, via_drill)

        def shut(ko=ko, reach=reach):
            def make():
                _x, _y, _nx, _ny, inside, off = _rasterize_polygon_box(ko['polygon'], coord, reach)
                return (inside | (off < reach - 1e-6)).tobytes(), inside.size
            return _kept_mask(pcb_data, (ko,), (grid_step, reach), make)
        xs, ys = zip(*ko['polygon'])
        (x0, y0), (x1, y1) = coord.to_grid(min(xs) - reach, min(ys) - reach), coord.to_grid(max(xs) + reach, max(ys) + reach)
        row = x0, y0, x1 - x0 + 1, y1 - y0 + 1, shut
        for a in range(x0 // _SITE_SQUARE, x1 // _SITE_SQUARE + 1):
            for b in range(y0 // _SITE_SQUARE, y1 // _SITE_SQUARE + 1):
                held.setdefault((a, b), []).append(row)
    return held


def handed_on(pcb_data) -> List[dict]:
    """The regions a run hands to the runs that finish what it left open: all
    but its own wishes, the ways held free to a converter's coil and what is a
    `wish`: the ground between the pads of a crystal, a coil or a filter, and that
    near the other sides of an isolation barrier."""
    return [ko for ko in getattr(pcb_data, '_net_keepouts', None) or () if not ko.get('converter_way') and not ko.get('wish')]


def graded(pcb_data) -> List[dict]:
    """The regions of the run that a rule of the board makes, for the report on
    a routed board: those `handed_on` less the openings drawn in the solder
    mask, whose nets mask_openings names."""
    return [ko for ko in handed_on(pcb_data) if not ko.get('mask_opening')]


def audit(pcb_data, segments, vias,
          keepouts: Optional[List[dict]] = None) -> Optional[List[dict]]:
    """The copper of `segments` / `vias` that a net-filtered keep-out forbids
    and that INTERSECTS its region (the polygon minus its holes) -- what
    KiCad's DRC reports as items_not_allowed for the rule (`audit_items`).
    One row per (region, net): {'region', 'net', 'tracks', 'vias'}, sorted;
    [] when the copper is clean, None when the run has no net-filtered
    keep-out.

    It reads only geometry, so it sees copper from every path, including the
    ones stamp() does not reach (post-route meanders) and copper the input
    already had inside a region.

    `pcb_data` supplies the net names and copper layers of the copper given,
    and the keep-outs unless `keepouts` names them (a re-parsed output board
    carries none of its own)."""
    kos = keepouts if keepouts is not None else getattr(pcb_data, '_net_keepouts', None)
    kos = [ko for ko in kos or () if not ko.get('edge_band')]
    if not kos:
        return None
    rows: Dict[Tuple[str, str], List[int]] = {}
    for ko, kind, item in audit_items(pcb_data, segments, vias, kos):
        r = rows.setdefault((ko['name'], pcb_data.nets[item.net_id].name), [0, 0])
        r[0 if kind == 'track' else 1] += 1
    return [{'region': k[0], 'net': k[1], 'tracks': t, 'vias': n}
            for k, (t, n) in sorted(rows.items()) if t or n]


def format_audit(found: List[dict], where: str) -> str:
    """One line for the console: what `audit` found on `where`."""
    if not found:
        return f"Net-filtered keep-outs: no bound-net copper inside a region on {where}"
    items = sum(r['tracks'] + r['vias'] for r in found)
    parts = '; '.join(f"{r['region']}: {r['net']} "
                      f"({r['tracks']} track(s), {r['vias']} via(s))" for r in found)
    return (f"WARNING: net-filtered keep-outs: {items} bound-net item(s) inside a "
            f"region on {where} (KiCad reports them as items_not_allowed, or as "
            f"clearance for a part's clearance rule): {parts}")
