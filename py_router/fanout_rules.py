"""WHAT A FAN-OUT SAYS OF THE BOARD'S RULES, when its copper is laid.

A route step says as it starts which rules of the board's `.kicad_dru` it does
not hold (`design_rules.install_design_rules`). A fan-out holds other rules than
a route step, and which of them bind it depends on what it laid: the nets, the
layers, with vias or without, by the lattice or by stubs, across whose
courtyards. So it speaks at its end, once, of the copper it laid
(`rules_said`: a fan-out another step calls says nothing, that step has spoken):

- a rule that binds none of that copper is not named: a track ban on a layer it
  laid no track on, a via rule where it laid no via, a rule region it stays out
  of;
- a rule that binds it and that it does not hold is named NOT honoured, with
  how much of it that is, and stands in the rule guard, which refuses the run
  under KICAD_RULES_STRICT=1;
- a rule it holds is named with what it does for it, where the report of a route
  step names the rule too. A clearance between nets is held, and not named.

What is held is read off the engines, rule by rule (`account`): the distance
they keep from the board's edge, the values they raise their one clearance and
one width to, the parts they do that for. Whether a size, a hole's distance or a
region's value was held to the last piece is not a matter of what an engine
means to do -- a ball only the fab floor gets out is laid below them -- so that
is measured on the copper itself.
"""
from __future__ import annotations

from typing import Dict, List, Optional, Sequence

import rules_said

EPS = 1e-6


def say(pcb_data, parts, tracks, vias, **held) -> None:
    """The report on the copper (``tracks`` and ``vias``, an engine's dicts) a
    fan-out laid for ``parts`` (footprints), and the strict check. ``held``:
    `account`'s. Nothing where it laid nothing. Where the account fails, that is
    said and the copper stands, but for the strict check, which nobody could
    then answer."""
    if not tracks and not vias:
        return
    from design_rules import refuse_strictly, say_rules
    try:
        rules = account(pcb_data, parts, tracks, vias, **held)
    except Exception as e:                                      # noqa: BLE001
        why = f"what this fan-out holds of the board's rules could not be told ({type(e).__name__}: {e})"
        print(f"  WARNING: {why}; check_drc grades them")
        refuse_strictly([why])
        return
    if rules is not None:
        say_rules(rules)


class _Book:
    """What is known of each rule: the kinds of it that were ``read`` here, and
    what of them is ``held`` and what is not (``unheld``), in words."""

    def __init__(self):
        self.read: Dict[int, set] = {}
        self.held: Dict[int, List[str]] = {}
        self.unheld: Dict[int, List[str]] = {}

    def note(self, rule, kind, held=None, unheld=None):
        self.read.setdefault(id(rule), set()).add(kind)
        for words, book in ((held, self.held), (unheld, self.unheld)):
            if words:
                book.setdefault(id(rule), []).append(words)

    def write(self, rules):
        """Onto the rules, for `DesignRules.report_lines` and the rule guard. A
        kind read here is off the rule; what is left of it (a kind nobody
        reads, a condition nobody can) is reported as any step reports it."""
        for r in rules.rules:
            read = self.read.get(id(r))
            if read is None:
                continue
            r.constraints = {k: v for k, v in r.constraints.items() if k not in read}
            if r.unsupported and set(r.constraints) - set(r.unconsumed_kinds):
                continue                # the rest of it stands under a condition not read
            r.unsupported = None
            r.honoured = '; '.join(self.held.get(id(r), ())) or None
            r.router_unhonoured = '; '.join(self.unheld.get(id(r), ())) or None


class _Laid:
    """The copper laid: ``segs`` and ``vias`` as the board's own items, and for
    each piece the clearance it was ``spaced`` at -- the run's, or the lower one
    a rescue marked on it or an escalated pin was given."""

    def __init__(self, pcb_data, tracks, vias, clearance, lowered):
        from bga_fanout.class_clearance import LAID
        from kicad_parser import Segment, Via
        names = {i: n.name for i, n in pcb_data.nets.items()}

        def at(d):
            return min(float(d.get(LAID, clearance)),
                       float((lowered or {}).get(names.get(d['net_id']), clearance)))
        self.segs = [Segment(start_x=t['start'][0], start_y=t['start'][1],
                             end_x=t['end'][0], end_y=t['end'][1], width=t['width'],
                             layer=t['layer'], net_id=t['net_id']) for t in tracks]
        self.vias = [Via(x=v['x'], y=v['y'], size=v['size'], drill=v.get('drill') or 0.0,
                         layers=list(v.get('layers') or ['F.Cu', 'B.Cu']), net_id=v['net_id'],
                         via_type=v.get('via_type') or 'through') for v in vias]
        self.spaced = {id(o): at(d) for o, d in zip(self.segs + self.vias, list(tracks) + list(vias))}
        self.nets = {o.net_id for o in self.segs + self.vias}
        self.lowest = min(self.spaced.values(), default=clearance)
        self._shapes = {}

    def shape(self, o):
        """The piece's copper."""
        got = self._shapes.get(id(o))
        if got is None:
            from shapely.geometry import LineString, Point
            got = self._shapes[id(o)] = (
                Point(o.x, o.y).buffer(o.size / 2.0) if hasattr(o, 'drill') else
                LineString([(o.start_x, o.start_y), (o.end_x, o.end_y)]).buffer(o.width / 2.0)
                if (o.start_x, o.start_y) != (o.end_x, o.end_y) else
                Point(o.start_x, o.start_y).buffer(o.width / 2.0))
        return got


class _Place:
    """Which rule KiCad reads for a piece of copper where it stands: the
    resolver's answer (`DesignRules.resolve`: the last rule in the file that
    matches), the piece measured against the rule areas and the courtyards the
    rules name."""

    def __init__(self, rules, pcb_data):
        from design_rules import VIA_SIZE_KINDS
        rules.area_index(pcb_data)
        self.rules = rules
        self.yards = rules.courtyard_index(pcb_data, rules.source or None,
                                           kinds=('clearance', 'track_width') + tuple(VIA_SIZE_KINDS))
        self._items = {}
        self._like: Dict[object, List[int]] = {}
        for i in pcb_data.nets:
            if i:
                self._like.setdefault(rules.class_constituents(i), []).append(i)

    def item(self, o):
        """The rule item of a track, a via or a pad."""
        got = self._items.get(id(o))
        if got is None:
            read = (self.rules.track_item if hasattr(o, 'start_x') else
                    self.rules.pad_item if hasattr(o, 'pad_number') else self.rules.via_item)
            got = self._items[id(o)] = (o, read(o, self.yards))
        return got[1]

    def another(self, net_id, layer):
        """A track of another net of the same classes, in no region."""
        from dataclasses import replace
        alike = self._like.get(self.rules.class_constituents(net_id), ())
        other = next((i for i in alike if i != net_id), 0)
        return replace(self.rules.item_for_net(other, 'track', layer), courtyards=frozenset(),
                       area_layers=frozenset(), area_enclosed=frozenset())

    def binds(self, rule, kind, o, layer, other=None) -> bool:
        """Is `rule` the one that sets the minimum of this kind for `o` on
        `layer` (a clearance: against `other`, or a track of another net)?"""
        b = None
        if kind == 'clearance':
            b = self.item(other) if other is not None else self.another(o.net_id, layer)
        return self.rules.resolve_for_copper(kind, self.item(o), b, layer).min_rule == rule.name

    def widest(self, o):
        """(the rule that sets the largest width of a track, that width), or
        (None, None)."""
        from design_rules import _rule_matches
        hi = self.rules.resolve_for_copper('track_width', self.item(o), None, o.layer).max
        if hi is None:
            return None, None
        ctx = ('track_width', self.rules._net_name_set())
        for r in reversed(self.rules.rules):
            if (r.constraints.get('track_width') or {}).get('max') != hi:
                continue
            cond = (r.courtyard_condition or r.area_scoped_condition) if r.unsupported else None
            if (cond is not None or not r.unsupported) and _rule_matches(
                    r, self.item(o), None, o.layer, self.rules.copper_layers, ctx, cond):
                return r, hi
        return None, None


def account(pcb_data, parts, tracks, vias, *, clearance: float, track_width: float,
            layers: Optional[Sequence[str]] = None, edge: Optional[float] = None,
            edge_rules: bool = False, pairwise: bool = False, hole_rows=(),
            hole_to_hole: Optional[float] = None, lowered: Optional[Dict[str, float]] = None):
    """The board's `design_rules.DesignRules`, each rule marked with what this
    fan-out held of it, for `design_rules.say_rules`. None where the rules
    could not be read.

    ``clearance`` and ``track_width``: what the engine laid its copper at,
    raised to the rules it raises them to; ``lowered``: {net name: the lower
    clearance one of its pins was laid at}. ``layers``: those it escapes on,
    whose layer rules and rule regions it raises its clearance to (None: every
    copper layer).
    ``edge_rules``: it keeps the strictest `edge_clearance` rule's distance from
    the board's edge (the QFN stubs); else it keeps one distance and reads no
    such rule, ``edge``, or where that is None the board's own minimum
    (`check_drc.laid_copper_edge_clearance`). ``pairwise``: it keeps each pair of
    items at what the rules ask of the two, layer by layer, and off a part a
    clearance rule names (the QFN lattice), where the others keep one clearance
    on every layer. ``hole_rows``: `check_drc.hole_rule_step_grade` of its
    copper. ``hole_to_hole``: the distance its holes keep."""
    from kicad_dru import install_layer_clearances
    from routing_config import GridRouteConfig
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or ['F.Cu', 'B.Cu'])
    cfg = GridRouteConfig(layers=copper, clearance=clearance, track_width=track_width)
    with rules_said.spoken_for():       # (it would speak of a route step)
        install_layer_clearances(cfg, None, None, pcb_data)
    rules = getattr(cfg, 'rules', None)
    if rules is None:
        return None
    for r in rules.rules:
        r.honoured = None
    if not rules.rules:
        return rules
    laid = _Laid(pcb_data, tracks, vias, clearance, lowered)
    book = _Book()
    refs = ', '.join(p.reference for p in parts)
    for r in rules.rules:
        if r.severity == 'ignore':
            for kind in r.constraints:
                book.note(r, kind)      # KiCad reports nothing by it
    _bans(book, rules, pcb_data, parts, laid, copper)
    if edge_rules:
        from design_rules import strictest_edge_floor
        edge = strictest_edge_floor(pcb_data, clearance if edge is None else edge)
    elif edge is None:
        from check_drc import laid_copper_edge_clearance
        edge = laid_copper_edge_clearance(pcb_data, laid.lowest)
    _edges(book, rules, pcb_data, laid, edge, refs)
    _holes(book, rules, pcb_data, laid, hole_rows)
    _own_holes(book, rules, pcb_data, laid)
    _via_rules(book, rules, pcb_data, laid, copper, hole_to_hole)
    from design_rules import unread_spacings
    lays = [t for t, its in (('track', laid.segs), ('via', laid.vias)) if its]
    for r, kind, why in unread_spacings(rules, pcb_data, 0.0, laid.nets, lays,
                                        ('physical_clearance', 'physical_hole_clearance')):
        book.note(r, kind, unheld=why)
    place = _Place(rules, pcb_data)
    widths = _widths(rules, laid, place)
    _sizes(book, rules, pcb_data, laid, widths)
    _regions(book, rules, pcb_data, laid, place, widths, parts, layers, clearance, track_width, refs)
    _clearances(book, rules, pcb_data, laid, place, copper, layers, pairwise, clearance)
    book.write(rules)
    return rules


def _own_holes(book, rules, pcb_data, laid):
    """`physical_hole_clearance` rules (#2303): what the hole of each via laid
    keeps from the pads, its own net's too."""
    from net_keepouts import audit_items, derive_hole_spacings
    if not laid.vias:
        return
    regions = derive_hole_spacings(rules, pcb_data)
    names, near = {pcb_data.nets[v.net_id].name for v in laid.vias if v.net_id in pcb_data.nets}, {}
    for ko, _kind, via in audit_items(pcb_data, (), laid.vias, regions):
        near.setdefault(ko['rule'], {}).setdefault(id(via), set()).add(ko['name'].rsplit(' (', 1)[-1].split('.')[0])
    for r in rules.rules:
        least, r.honoured = (r.constraints.get('physical_hole_clearance') or {}).get('min'), None
        if least and any(ko['rule'] == r.name and ko['nets'] & names for ko in regions):
            got = near.get(r.name, {})
            parts = sorted({ref for refs in got.values() for ref in refs})
            what = f"physical_hole_clearance min {least:g} mm: "
            book.note(r, 'physical_hole_clearance', **({'unheld': (
                f"{what}{len(got)} via(s) of this fan-out {'stands' if len(got) == 1 else 'stand'} nearer a pad of "
                f"{', '.join(parts[:6])}{' ...' if len(parts) > 6 else ''}: parts the clearance step moves off them")}
                if got else {'held': f"{what}the hole of no via of this fan-out stands nearer a pad, its own net's included"}))


def _count(items) -> str:
    """'3 tracks and 1 via'."""
    n_v = sum(1 for o in items if hasattr(o, 'drill'))
    said = [f"{n} {what}{'' if n == 1 else 's'}" for n, what in
            ((len(items) - n_v, 'track'), (n_v, 'via')) if n]
    return ' and '.join(said) or 'nothing'


def _spread(values) -> str:
    """'0.1 mm', or '0.1 to 0.15 mm'."""
    lo, hi = min(values), max(values)
    return f"{lo:g} mm" if hi - lo < EPS else f"{lo:g} to {hi:g} mm"


def _bans(book, rules, pcb_data, parts, laid, copper):
    """`disallow` rules. A net one allows no via gets none of a fan-out's
    (`net_keepouts.no_vias_held`). No fan-out keeps off an area or a layer one
    forbids a net: a rule that forbids a piece it laid is named."""
    if not any('disallow' in r.constraints for r in rules.rules):
        return
    from design_rules import DISALLOW_VIA_TYPES, _rule_matches
    from geometry_utils import via_copper_layers
    from net_keepouts import audit_items, derive_area_keepouts, via_ban_rule
    no_via: Dict[str, set] = {}
    for p in {id(p): p for fp in parts for p in fp.pads}.values():
        by = via_ban_rule(pcb_data, p.net_id) if p.net_id else None
        if by:
            no_via.setdefault(by, set()).add(p.net_id)
    inside = {}
    for ko, _kind, item in audit_items(pcb_data, laid.segs, laid.vias,
                                       derive_area_keepouts(rules, pcb_data)):
        inside.setdefault(ko['rule'], {}).setdefault(id(item), (item, set()))[1].add(ko['name'])
    ctx = ('disallow', rules._net_name_set())
    for r in rules.rules:
        if 'disallow' not in r.constraints:
            continue
        tokens = set(r.constraints['disallow'].get('disallow', ()))
        if r.area_condition is not None:
            modelled, r.honoured = r.honoured, None
            if not modelled:
                continue                # its own reason stands
            got = inside.get(r.name) or {}
            items = [it for it, _n in got.values()]
            areas = sorted({a for _it, ns in got.values() for a in ns})
            book.note(r, 'disallow', unheld=items and (
                f"disallow {', '.join(sorted(tokens))}: a fan-out does not keep out of an area for some "
                f"nets, and laid {_count(items)} in {', '.join(repr(a) for a in areas)}"))
            continue
        if r.unsupported:
            continue
        memo = {}

        def forbidden(o):
            if hasattr(o, 'drill'):
                if not any(t in DISALLOW_VIA_TYPES and (
                        DISALLOW_VIA_TYPES[t] is None or o.via_type in DISALLOW_VIA_TYPES[t]) for t in tokens):
                    return False
                on = tuple(via_copper_layers(o, copper))
                key = (o.net_id, o.via_type, on)
            else:
                if 'track' not in tokens:
                    return False
                on, key = (o.layer,), (o.net_id, o.layer)
            if key not in memo:
                item = (rules.item_for_net(o.net_id, 'via', None, layers=frozenset(on), via_type=o.via_type)
                        if hasattr(o, 'drill') else rules.item_for_net(o.net_id, 'track', o.layer))
                memo[key] = any(_rule_matches(r, item, None, l, copper, ctx) for l in on)
            return memo[key]
        items = [o for o in laid.segs + laid.vias if forbidden(o)]
        on = sorted({o.layer for o in items if not hasattr(o, 'drill')},
                    key=lambda l: copper.index(l) if l in copper else 0)
        kept = no_via.get(r.name) if not any(hasattr(o, 'drill') for o in items) else None
        book.note(r, 'disallow', held=kept and (
            f"honoured: {len(kept)} net(s) of {', '.join(p.reference for p in parts)} get no via"), unheld=items and (
            f"disallow {', '.join(sorted(tokens))}: a fan-out keeps no net off a layer a rule forbids it, and laid "
            f"{_count(items)} of {len({o.net_id for o in items})} net(s) it binds"
            + (f" on {', '.join(on)}" if on else '')
            + ('; route.py and route_diff.py keep a net\'s tracks off the layers the rule forbids'
               if 'track' in tokens else '')))


def _edges(book, rules, pcb_data, laid, edge, refs):
    """`edge_clearance` rules: every engine keeps one distance from the board's
    edge, ``edge``. It holds a rule that asks no more than that, whatever the
    rule binds."""
    mine = [r for r in rules.rules if (r.constraints.get('edge_clearance') or {}).get('min') is not None]
    if not mine:
        return
    if rules.severity_of('edge_clearance') == 'ignore':
        for r in mine:
            if not r.unsupported:
                book.note(r, 'edge_clearance')          # KiCad flags nothing for it
        return
    from design_rules import PadEdgeRules, _has_unknown
    reader = PadEdgeRules(pcb_data, rules.source or None)
    unread = {r.name for r, ast, _v in reader.copper_rules if _has_unknown(ast)}
    bound: Dict[str, int] = {}
    for o in laid.segs + laid.vias:
        via = hasattr(o, 'drill')
        name = reader.for_copper(o.net_id, 'via' if via else 'track', 0.0, None if via else o.layer)[2]
        if name:
            bound[name] = bound.get(name, 0) + 1
    for r in mine:
        if r.unsupported and not r.unsupported.startswith('condition'):
            continue
        v, n = float(r.constraints['edge_clearance']['min']), bound.get(r.name, 0)
        if not n and r.name not in unread:
            book.note(r, 'edge_clearance')
        elif v <= edge + EPS:
            book.note(r, 'edge_clearance', held=(
                f"edge_clearance min {v:g} mm: the escapes of {refs} keep {edge:g} mm from Edge.Cuts"))
        elif n:
            book.note(r, 'edge_clearance', unheld=(
                f"edge_clearance min {v:g} mm: the escapes of {refs} keep one distance from the board's "
                f"edge, {edge:g} mm, and this rule asks more of {n} piece(s) of them"))


def _holes(book, rules, pcb_data, laid, hole_rows):
    """`hole_clearance` rules, as the engine graded its copper against them."""
    mine = [r for r in rules.rules if (r.constraints.get('hole_clearance') or {}).get('min') is not None]
    if not mine:
        return
    from design_rules import _has_unknown, parse_condition_maybe
    if any(r.area_scoped_condition is not None for r in mine):
        rules.area_index(pcb_data)      # (a rule on an area the board does not draw is left unread)
    rows = {g['rule']: g for g in hole_rows or ()}
    for r in mine:
        if str(r.unsupported or '').startswith(('constraint', 'severity')) or (
                r.area_scoped_condition is None and _has_unknown(parse_condition_maybe(r.condition_src))):
            continue
        g, v = rows.get(r.name), float(r.constraints['hole_clearance']['min'])
        if g:
            book.note(r, 'hole_clearance', unheld=(
                f"hole_clearance min {v:g} mm: this fan-out's copper stands nearer a hole of another net in "
                f"{g['rows']} place(s), {g['worst_mm']:g} mm at the nearest"))
        else:
            book.note(r, 'hole_clearance', held=(
                f"hole_clearance min {v:g} mm: no copper of this fan-out stands nearer a hole of another net"))


def _via_rules(book, rules, pcb_data, laid, copper, hole_to_hole):
    """`via_count` rules, which no fan-out reads, and `hole_to_hole` ones: one
    number for the board."""
    mine = [r for r in rules.rules if not r.unsupported and {'via_count', 'hole_to_hole'} & set(r.constraints)]
    if not mine:
        return
    from design_rules import _rule_matches
    names = rules._net_name_set()
    keeps = max(hole_to_hole or 0.0, rules.hole_spacings(pcb_data)[0])      # (as `resolve_fanout_hole_to_hole` has it)

    def item(net_id):
        return rules.item_for_net(net_id, 'via', None, layers=frozenset(copper), via_type='through')
    have: Dict[int, int] = {}
    for v in list(pcb_data.vias) + laid.vias:
        have[v.net_id] = have.get(v.net_id, 0) + 1
    vias = {v.net_id for v in laid.vias}
    alike = list({rules.net_kind(i): i for i in sorted(vias)}.values())
    for r in mine:
        most = (r.constraints.get('via_count') or {}).get('max')
        if most is not None:
            bound = [i for i in vias if _rule_matches(r, item(i), None, None, copper, ('via_count', names))]
            over = [i for i in bound if have[i] > most]
            book.note(r, 'via_count', unheld=over and (
                f"via_count max {most:g}: a fan-out does not count a net's vias, and {len(over)} net(s) have "
                f"more with those it laid"), held=bound and not over and (
                f"via_count max {most:g}: no net it binds has more with the vias of this fan-out"))
        least = (r.constraints.get('hole_to_hole') or {}).get('min')
        if least is not None and (hole_to_hole or not vias):
            binds = bool(vias) and any(
                _rule_matches(r, item(a), item(b), None, copper, ('hole_to_hole', names))
                for a in alike for b in alike)
            words = binds and f"hole_to_hole min {least:g} mm: this fan-out keeps its holes {keeps:g} mm from every other"
            book.note(r, 'hole_to_hole', **{'unheld' if least > keeps + EPS else 'held': words})


def _widths(rules, laid, place) -> Dict[int, Dict[int, object]]:
    """{rule: {track: ...}}: the tracks laid narrower or wider than the rule that
    binds them where they stand allows."""
    out: Dict[int, Dict[int, object]] = {}
    if not any('track_width' in r.constraints for r in rules.rules):
        return out
    by_name = {}
    for r in rules.rules:
        by_name.setdefault(r.name, r)
    for s in laid.segs:
        c = rules.resolve_for_copper('track_width', place.item(s), None, s.layer)
        lo = (c.kicad_min if c.fab_bound else c.min) or 0.0
        if c.min_rule in by_name and s.width < lo - EPS:
            out.setdefault(id(by_name[c.min_rule]), {})[id(s)] = s
        top, hi = place.widest(s)
        if top is not None and s.width > hi + EPS:
            out.setdefault(id(top), {})[id(s)] = s
    return out


def _sizes(book, rules, pcb_data, laid, widths):
    """The width of its tracks and the size of its vias against the rules that
    set a net's (`track_width`, `via_diameter`, `hole_size`, `annular_width`),
    measured on the copper."""
    from design_rules import VIA_SIZE_KINDS, grade_courtyards
    for r in rules.rules:
        spec = r.constraints.get('track_width')
        if spec is None or r.unsupported:
            continue                    # (a region's: `_regions`)
        said = []
        for end, word, sign in (('min', 'narrower', 1), ('max', 'wider', -1)):
            items = [s for s in widths.get(id(r), {}).values()
                     if spec.get(end) is not None and sign * (spec[end] - s.width) > EPS]
            if items:
                said.append(f"track_width {end} {spec[end]:g} mm: {_count(items)} of this fan-out "
                            f"{'is' if len(items) == 1 else 'are'} {word}, {_spread([s.width for s in items])}")
        book.note(r, 'track_width', unheld='; '.join(said))
    if not any(set(VIA_SIZE_KINDS) & set(r.constraints) for r in rules.rules):
        return
    cy = grade_courtyards(rules, pcb_data, rules.source or None)
    rows = {(g['rule'], 'annular_width'): g for g in rules.annular_grade(laid.vias, courtyards=cy)}
    rows.update({(g['rule'], g['kind']): g for g in rules.via_size_grade(laid.vias, courtyards=cy)})
    for r in rules.rules:
        for kind in VIA_SIZE_KINDS:
            spec = r.constraints.get(kind) or {}
            if spec.get('min') is None or (r.unsupported and (r.courtyard_condition is None or cy is None)):
                continue
            g = rows.get((r.name, kind))
            least = g and (g.get('smallest_ring') if kind == 'annular_width' else g.get('smallest'))
            if g and g['below']:
                book.note(r, kind, unheld=f"{kind} min {spec['min']:g} mm: {g['below']} of the {g['vias']} via(s) "
                                          f"of this fan-out it binds fall short of it, the least {least:g} mm")
            else:
                book.note(r, kind, held=g and kind == 'annular_width' and (
                    f"{kind} min {spec['min']:g} mm: each of the {g['vias']} via(s) of this fan-out it binds "
                    f"has it"))


def _regions(book, rules, pcb_data, laid, place, widths, parts, layers, clearance, track_width, refs):
    """The clearance and track_width rules of a rule area or a part's courtyard.
    A fan-out raises its one clearance and one width to those of the regions its
    parts stand in (`area_clearance.part_region_floors`), and to no other: a
    region its escapes only cross is not held for them."""
    from area_clearance import (KINDS, _part_regions, _rule_value, _where, courtyard_eligible, eligible)
    if not any(getattr(r, 'area_scoped_condition', None) is not None
               or getattr(r, 'courtyard_condition', None) is not None for r in rules.rules):
        return
    index, picked = eligible(rules, pcb_data)
    entries, cy_picked = courtyard_eligible(rules, pcb_data)
    stood = {name for p in parts for _reg, hit in _part_regions(pcb_data, p, layers, clearance, track_width)
             for name, _rule in hit}
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    for rows, outlines, courtyard in ((picked, list(index.areas) if index is not None else [], False),
                                      (cy_picked, entries, True)):
        for r, kind, names, _why in rows:
            if names is None or not set(r.constraints) <= set(KINDS):
                continue                # its own reason stands
            spec, v = r.constraints[kind], float(_rule_value(r, kind))
            if spec.get('min') is None and spec.get('max') is None:
                book.note(r, kind)      # (a preferred width: KiCad grades none)
                continue
            on = r.layers_for(copper)
            over = {}                   # region name -> the pieces that meet it, each with the layers it does on
            for entry in outlines:
                name, its, poly = entry[0], entry[1], entry[2]
                its = set(its) if on is None else set(its) & set(on)
                if name not in names or not its:
                    continue
                x0, y0, x1, y1 = poly.bounds
                over.setdefault(name, []).extend(
                    (o, sorted(its)) for o in laid.segs + laid.vias
                    if (hasattr(o, 'drill') or o.layer in its) and _near(o, x0, y0, x1, y1)
                    and laid.shape(o).intersects(poly))
            inside = [n for n in over if n in stood]
            across = [n for n in over if n not in stood]

            def short(where):
                """({id: piece} below the rule in those regions, what they are laid at)"""
                got = {}
                for n in where:
                    for o, its in over[n]:
                        if kind == 'track_width':
                            if id(o) in widths.get(id(r), {}):
                                got[id(o)] = (o, o.width)
                        elif laid.spaced[id(o)] < v - EPS and any(
                                place.binds(r, kind, o, l) for l in (its if hasattr(o, 'drill') else [o.layer])):
                            got[id(o)] = (o, laid.spaced[id(o)])
                return got
            what = f"clearance min {v:g} mm" if kind == 'clearance' else 'track_width ' + ', '.join(
                f"{end} {spec[end]:g} mm" for end in ('min', 'opt', 'max') if spec.get(end) is not None)
            verb = 'spaced at' if kind == 'clearance' else 'drawn at'
            below = short(inside)
            if inside and any(over[n] for n in inside) and not below:
                book.note(r, kind, held=(f"in {_where(inside, courtyard)}, {what}: " + (
                    f"the escapes of {refs} hold it there" if kind != 'clearance' else
                    'tracks and vias are routed to it there' if v >= clearance - EPS else
                    f"the escapes of {refs} are spaced wider there, {clearance:g} mm")))
            elif below:
                book.note(r, kind, unheld=(
                    f"in {_where(inside, courtyard)}, {what}: {_count([o for o, _c in below.values()])} of the "
                    f"escapes of {refs} there {'is' if len(below) == 1 else 'are'} {verb} "
                    f"{_spread([c for _o, c in below.values()])}"
                    + (', as what gets out no other way is' if kind == 'clearance' else '')))
            else:
                book.note(r, kind)
            beyond = short(across)
            if beyond:
                crossed = [n for n in across if any(id(o) in beyond for o, _its in over[n])]
                book.note(r, kind, unheld=(
                    f"in {_where(crossed, courtyard)}, where {refs} {'does' if len(parts) == 1 else 'do'} not stand, "
                    f"{what}: a fan-out holds a region its part stands in; {_count([o for o, _c in beyond.values()])} "
                    f"of its escapes cross{'es' if len(beyond) == 1 else ''} this one, {verb} "
                    f"{_spread([c for _o, c in beyond.values()])}"))


def _near(o, x0, y0, x1, y1) -> bool:
    if hasattr(o, 'drill'):
        r = o.size / 2.0
        return x0 - r <= o.x <= x1 + r and y0 - r <= o.y <= y1 + r
    r = o.width / 2.0
    return (max(o.start_x, o.end_x) + r >= x0 and min(o.start_x, o.end_x) - r <= x1
            and max(o.start_y, o.end_y) + r >= y0 and min(o.start_y, o.end_y) - r <= y1)


def _vias_near(pcb_data, laid, place, rule, layers, v) -> List[float]:
    """The gaps, one a via laid, below ``v`` between it and copper of another net
    on ``layers`` that ``rule`` keeps it from: tracks, vias and pads, the
    board's and its own."""
    if not layers or not laid.vias:
        return []
    from check_drc import _pad_has_no_copper, check_pad_via_overlap
    from geometry_utils import point_to_segment_distance, via_copper_layers
    from net_queries import KICAD_DRC_EPSILON_MM as KICAD_EPS, expand_pad_layers
    copper = list(pcb_data.board_info.copper_layers or ())

    def on(o):
        if hasattr(o, 'start_x'):
            return {o.layer} & set(layers)
        got = (expand_pad_layers(list(o.layers or ()), copper) if hasattr(o, 'pad_number')
               else via_copper_layers(o, copper))
        return set(got) & set(layers)
    pads = [p for ps in pcb_data.pads_by_net.values() for p in ps if not _pad_has_no_copper(p)]
    others = [(o, ls) for o in list(pcb_data.vias) + laid.vias + list(pcb_data.segments) + pads
              for ls in [on(o)] if ls]
    # the board's copper on a grid of 2 mm: a via asks what stands round it
    cells: Dict[tuple, list] = {}

    def span(lo, hi):
        return range(int(lo // 2.0), int(hi // 2.0) + 1)
    for o, ls in others:
        if hasattr(o, 'start_x'):
            x0, x1, y0, y1, r = (min(o.start_x, o.end_x), max(o.start_x, o.end_x), min(o.start_y, o.end_y),
                                 max(o.start_y, o.end_y), o.width / 2.0)
        elif hasattr(o, 'pad_number'):
            x0 = x1 = o.global_x
            y0 = y1 = o.global_y
            r = (o.size_x + o.size_y) / 2.0
        else:
            x0, x1, y0, y1, r = o.x, o.x, o.y, o.y, o.size / 2.0
        for cx in span(x0 - r - v, x1 + r + v):
            for cy in span(y0 - r - v, y1 + r + v):
                cells.setdefault((cx, cy), []).append((o, ls))
    out = []
    for w in laid.vias:
        its, gaps, seen = on(w), [], set()
        for cx in span(w.x - w.size / 2.0, w.x + w.size / 2.0):
            for cy in span(w.y - w.size / 2.0, w.y + w.size / 2.0):
                for o, ls in cells.get((cx, cy), ()):
                    if o.net_id == w.net_id or id(o) in seen or not ls & its:
                        continue
                    seen.add(id(o))
                    if hasattr(o, 'start_x'):
                        gap = (point_to_segment_distance(w.x, w.y, o.start_x, o.start_y, o.end_x, o.end_y)
                               - (w.size + o.width) / 2.0)
                    elif hasattr(o, 'pad_number'):
                        bad, short = check_pad_via_overlap(o, w, v, copper, KICAD_EPS / v)[:2]
                        gap = v - short if bad else v
                    else:
                        gap = ((o.x - w.x) ** 2 + (o.y - w.y) ** 2) ** 0.5 - (w.size + o.size) / 2.0
                    if gap < v - KICAD_EPS and any(place.binds(rule, 'clearance', w, l, o) for l in ls & its):
                        gaps.append(gap)
        if gaps:
            out.append(min(gaps))
    return out


def _clearances(book, rules, pcb_data, laid, place, copper, layers, pairwise, clearance):
    """A clearance rule on whole layers, and one that names a part. A clearance
    between nets, by class, type or name, is held by every engine and not named
    (as by a route step). A via beside a small part that the chain's next step
    moves out of its way is that step's.

    An engine with one clearance raises it to the rules of the layers it escapes
    on. Its vias stand on the others too, where it does not ask what a rule
    wants, so there they are measured; and a ball that gets out only at the fab
    floor is laid at that."""
    from area_clearance import _layer_orders
    from net_keepouts import _ONE_PART_PREFIX, audit_items, derive_part_clearance_keepouts, named_few
    orders = _layer_orders(rules, copper)       # {layer: the rule that sets its value, by its place in the file}
    escapes = set(layers or copper)
    for r in rules.rules:
        v = (r.constraints.get('clearance') or {}).get('min')
        on = [l for l in copper if orders.get(l) == r.order]
        if v is None or not on:
            continue
        own, others, said = [l for l in on if l in escapes], [l for l in on if l not in escapes], []
        if not pairwise:
            low = [o for o in laid.segs + laid.vias if laid.spaced[id(o)] < min(v, clearance) - EPS
                   and any(place.binds(r, 'clearance', o, l) for l in own
                           if hasattr(o, 'drill') or l == o.layer)]
            if low:
                said.append(f"{_count(low)} of this fan-out {'is' if len(low) == 1 else 'are'} spaced at "
                            f"{_spread([laid.spaced[id(o)] for o in low])}: a ball that gets out only at the "
                            f"fab floor is laid at it")
            near = _vias_near(pcb_data, laid, place, r, others, v)
            if near:
                said.append(f"{len(near)} via(s) of this fan-out {'stands' if len(near) == 1 else 'stand'} nearer "
                            f"other copper than that, {min(near):.3g} mm at the nearest, on "
                            f"{', '.join(others)}, where it does not escape")
        book.note(r, 'clearance', unheld=said and f"clearance min {v:g} mm: {'; '.join(said)}")
    named = [r for r in rules.rules if str(r.router_unhonoured or '').startswith(_ONE_PART_PREFIX)
             and not r.unsupported]
    if not named:
        return
    regions = derive_part_clearance_keepouts(rules, pcb_data)
    nets = {pcb_data.nets[i].name for i in laid.nets if i in pcb_data.nets}
    near = {}
    for ko, _kind, item in audit_items(pcb_data, laid.segs, laid.vias, regions):
        near.setdefault(ko['rule'], {})[id(item)] = item
    for r in named:
        what, r.honoured = r.honoured, None
        if r.router_unhonoured is not None:
            continue                    # its own reason stands
        binds = [ko for ko in regions if ko['rule'] == r.name and set(ko['nets']) & nets]
        if pairwise or not binds:
            book.note(r, 'clearance', held=binds and what)
            continue
        off = named_few({ko['name'].rsplit(' (', 1)[-1].split('.')[0] for ko in binds})
        got = list((near.get(r.name) or {}).values())
        what = f"clearance min {r.constraints['clearance']['min']:g} mm off the pads of {off}: "
        book.note(r, 'clearance', **({'unheld': (
            f"{what}this fan-out keeps {clearance:g} mm from every part's pads, and {_count(got)} of it "
            f"{'stands' if len(got) == 1 else 'stand'} nearer than the rule allows")} if got else {
                'held': f"{what}no copper of this fan-out stands nearer"}))
