"""Per-layer clearance rules from a board's custom design rules (#498).

KiCad stores layer-scoped clearance requirements in ``<project>.kicad_dru``
(Board Setup -> Custom Rules) -- netclasses cannot express them (a net spans
layers but carries one clearance). This module reads the PARSABLE SUBSET of
those rules into a ``{layer_name: clearance_mm}`` map the router and checkers
consume with REPLACEMENT semantics: on a ruled layer the rule value replaces
the net/class-resolved pair clearance (KiCad's own precedence -- custom rules
outrank netclasses and may tighten OR relax), while unruled layers keep the
existing resolution. The map is the board's own spec, so it outranks
``--clearance`` too; only the fab tier's physical floor pins it up.

Subset honored (anything else is skipped with a note -- mis-modeling KiCad's
expression engine would silently manufacture wrong clearances):
  - ``(constraint clearance (min <val>))`` rules whose scope is pure layers:
      * a ``(layer <name>|outer|inner)`` clause, and/or
      * a ``(condition "A.onLayer('X') || B.onLayer('Y') ...")`` expression
        containing ONLY onLayer terms joined by ``||`` (KiCad 10 no longer
        compiles onLayer and then enforces no rule of the file;
        design_rules.dru_refusals names it. Use existsOnLayer, which takes a
        wildcard, or a layer clause)
  - a rule with NO scope applies to every copper layer (KiCad semantics)
  - later rules override earlier ones per layer (KiCad's engine walks the
    rules forward in file order; the last matching rule wins each field)
  - ``(severity ignore)`` rules are skipped

THE SECOND CHANNEL, and it is not the same shape. TRACK-SCOPED rules
(``A.Type=='track' && B.Type=='track'`` plus one net-class term) cannot be a
layer map at all -- they are a predicate on a PAIR of nets -- so they parse out
of the same single pass as a ``TrackRule`` list and are **raise-only** over an
already-resolved pair value, never a replacement. Two resolvers consume them,
and the difference matters when reading a number back:

  * ``track_pair_clearance`` is PAIR-EXACT and is what a grader or a
    geometry gate that knows both nets must use (check_drc's seg-seg site,
    the fanout-clearance connector gate).
  * ``effective_track_clearances`` OVER-APPROXIMATES per obstacle net,
    because the router's obstacle map is shared across the routed set and
    has no room for a per-pair value. Router output therefore always grades
    clean, never the reverse.

A track rule binds tracks and nothing else: no pad, no via, no zone. That is
KiCad's own ``Type=='track'`` and it is why the pad channels above are
untouched by this half of the module.

HISTORICAL NOTE -- the `#549` label, and why this module no longer carries it.

Commits dated 2026-08-02 label four unrelated topics `#549 A-1`, `#549 A-2`,
`#549 B-1`, `#549 B-2`; comments added `#549 C3` and `#549 D`. That label was a
session work plan, NOT GitHub #549 -- which was CLOSED on 2026-08-01 by PR #555
("Floorplan intent graded") and is about the placement skill. Its sub-letters
collide with each other too: `A-1` marks both this parser and the
strict-fragment view, `A-2` marks both this channel going live and the planner
riding that view, `B-1` marks both the corridor seeds and the oracle summary
check. The map, for `git log`:

  fa685741  #549 A-1  -> .kicad_dru TRACK channel, parse (inert)    -> #735
  8856c0e4  #549 A-2  -> .kicad_dru TRACK channel, live             -> #735
  972131a4  #549      -> TRACK channel, octolinear smoothing        -> #735
  56dea0cf  #549 A-1  -> strict-fragment view (check_connected)
  a29d3f88  #549 A-2  -> planner rides the strict view              -> #578
  b0dfaeb2  #549 B-1  -> corridor seeds (inert)      REMOVED f93bd946 (#575)
  ab650b93  #549 B-2  -> --corridor-nets live        REMOVED f93bd946 (#575)
  b9a527fd  #549 B-1  -> end-of-run oracle summary check

The floorplan-intent, routability and skill families KEEP `#549`: those really
are GitHub #549 (adc17a39, 0095aee9, dfdfe7c8, 7bef8b90, 4af27f51, all in
PR #555). Retagging them would have removed the one accurate pointer.
"""

import copy
import os
import re
from typing import Dict, List, NamedTuple, Optional, Tuple

import rules_said

# value with unit suffix; KiCad writes e.g. 0.3mm / 12mil / 0.012in
_VAL = re.compile(r"^(-?[0-9.]+)\s*(mm|mil|in|um|nm)?$")
_UNIT_MM = {"mm": 1.0, "mil": 0.0254, "in": 25.4, "um": 0.001, "nm": 1e-6, None: 1.0}
_ONLAYER = re.compile(r"[AB]\s*\.\s*onLayer\s*\(\s*['\"]([^'\"]+)['\"]\s*\)")
# The TRACK-scoped clearance subset (#735): A.Type=='track' && B.Type=='track' plus
# exactly one X.NetClass=='C' term (optionally the mirror Y.NetClass!='C').
_TRACK_TYPE = re.compile(r"([AB])\s*\.\s*Type\s*==\s*['\"]track['\"]", re.IGNORECASE)
_NC_TERM = re.compile(r"([AB])\s*\.\s*NetClass\s*([!=]=)\s*['\"]([^'\"]+)['\"]")
# KiCad's "keep pairs apart" term (#1295): the rule binds every pair except a
# diff pair's P against its own N.
_NOT_COUPLED = re.compile(r"!\s*AB\s*\.\s*isCoupledDiffPair\s*\(\s*\)")


class TrackRule(NamedTuple):
    """A track-to-track clearance rule scoped to one net class (#735).

    ``other_only`` is True for the ``A.NetClass=='C' && B.NetClass!='C'``
    shape: the requirement binds only member-vs-NON-member pairs, so a
    member's own siblings (the coupled half of a diff pair) are exempt.

    ``except_coupled`` is True when the condition also ANDs in
    ``!AB.isCoupledDiffPair()`` (#1295): a pair whose two nets KiCad's
    MatchDpSuffix couples (``nets_coupled``) is exempt. ``layer_clause`` is
    the rule's ``(layer ...)`` token (a layer name, ``outer``, ``inner``), or
    None for every layer.
    """
    name: str
    cls: str
    other_only: bool
    clearance_mm: float
    except_coupled: bool = False
    layer_clause: Optional[str] = None


def _parse_track_condition(expr: str) -> Optional[Tuple[str, bool, bool]]:
    """(class, other_only, except_coupled) when ``expr`` is exactly the
    honored track-pair subset; None otherwise (the rule falls back to the
    skip note)."""
    except_coupled = len(_NOT_COUPLED.findall(expr))
    if except_coupled > 1:
        return None
    expr = _NOT_COUPLED.sub("", expr)
    types = {t.upper() for t in _TRACK_TYPE.findall(expr)}
    ncs = _NC_TERM.findall(expr)
    residue = _NC_TERM.sub("", _TRACK_TYPE.sub("", expr))
    residue = residue.replace("&&", "").strip()
    if residue or types != {'A', 'B'} or not ncs:
        return None
    eq = [(s.upper(), c) for s, op, c in ncs if op == '==']
    ne = [(s.upper(), c) for s, op, c in ncs if op == '!=']
    if len(eq) != 1 or len(ne) > 1 or len(ncs) != len(eq) + len(ne):
        return None
    side, cls = eq[0]
    if ne:
        oside, ocls = ne[0]
        if oside == side or ocls != cls:
            return None
        return cls, True, bool(except_coupled)
    return cls, False, bool(except_coupled)


def track_rule_on_layer(rule: TrackRule, layer: Optional[str]) -> bool:
    """Whether ``rule`` binds on ``layer``. A rule with no layer clause binds
    on every layer; ``layer`` None (the caller cannot say) binds too, which
    over-requires rather than under-requires."""
    lc = rule.layer_clause
    if lc is None or layer is None or lc in ('*.Cu', '*'):
        return True
    if lc == 'outer':
        return layer in ('F.Cu', 'B.Cu')
    if lc == 'inner':
        return layer.endswith('.Cu') and layer not in ('F.Cu', 'B.Cu')
    return layer == lc


def nets_coupled(name_a: Optional[str], name_b: Optional[str]) -> bool:
    """KiCad's AB.isCoupledDiffPair() for two tracks: B's net is the
    MatchDpSuffix complement of A's (#1293/#1295). Symmetric, and decided on
    the NAMES: a pair our detector couples under another convention (DP/DM)
    is not coupled to KiCad, so a "keep pairs apart" rule binds it."""
    if not name_a or not name_b:
        return False
    from design_rules import match_dp_suffix
    rv, comp, _base = match_dp_suffix(name_a)
    return bool(rv) and comp == name_b


def coupled_net_pairs(net_names: Dict[int, str]) -> List[Tuple[int, int]]:
    """Every (P, N) pair of net ids KiCad's MatchDpSuffix couples, each once
    (P is the positive side)."""
    by_name = {nm: nid for nid, nm in net_names.items() if nm}
    out = []
    from design_rules import match_dp_suffix
    for nid, nm in net_names.items():
        if not nm:
            continue
        rv, comp, _base = match_dp_suffix(nm)
        if rv > 0 and comp in by_name:
            out.append((nid, by_name[comp]))
    return out


def _to_mm(tok: str) -> Optional[float]:
    m = _VAL.match(tok.strip())
    if not m:
        return None
    try:
        return float(m.group(1)) * _UNIT_MM[m.group(2)]
    except (ValueError, KeyError):
        return None


def _tokenize(text: str):
    """S-expression tokens: '(', ')', atoms, quoted strings (quotes kept off)."""
    out, i, n = [], 0, len(text)
    while i < n:
        c = text[i]
        if c in "()":
            out.append(c)
            i += 1
        elif c in " \t\r\n":
            i += 1
        elif c == '"':
            j = i + 1
            buf = []
            while j < n and text[j] != '"':
                if text[j] == "\\" and j + 1 < n:
                    buf.append(text[j + 1])
                    j += 2
                else:
                    buf.append(text[j])
                    j += 1
            out.append("".join(buf))
            i = j + 1
        elif c == '#':  # comment to end of line
            while i < n and text[i] != "\n":
                i += 1
        else:
            j = i
            while j < n and text[j] not in ' \t\r\n()"':
                j += 1
            out.append(text[i:j])
            i = j
    return out


def _parse_nodes(tokens):
    """Nested lists from the token stream."""
    stack, cur = [], []
    for t in tokens:
        if t == "(":
            stack.append(cur)
            cur = []
        elif t == ")":
            done = cur
            cur = stack.pop() if stack else []
            cur.append(done)
        else:
            cur.append(t)
    return cur


def _rule_layers(rule, copper_layers, notes) -> Optional[List[str]]:
    """Resolve a rule's layer scope to concrete copper layers, or None when the
    scope uses constructs outside the honored subset (rule must be skipped)."""
    outer = [l for l in copper_layers if l in ("F.Cu", "B.Cu")]
    inner = [l for l in copper_layers if l not in ("F.Cu", "B.Cu")]
    clause_set = cond_set = None
    for item in rule:
        if not isinstance(item, list) or not item:
            continue
        if item[0] == "layer" and len(item) >= 2:
            arg = item[1]
            if arg == "outer":
                clause_set = list(outer)
            elif arg == "inner":
                clause_set = list(inner)
            elif arg in copper_layers:
                clause_set = [arg]
            elif isinstance(arg, str) and arg.endswith(".Cu"):
                clause_set = []  # a copper layer this board doesn't have
            else:
                return None  # non-copper / wildcard layer clause: out of subset
        elif item[0] == "condition" and len(item) >= 2:
            expr = item[1]
            if _distinct_nets_only(expr):
                continue  # true for every pair a clearance is asked of: no scope
            # Only onLayer terms joined by ||: strip every onLayer term and the
            # join operators; anything left means the expression carries other
            # predicates (netclass, area, ...) we must not guess at.
            found = _ONLAYER.findall(expr)
            residue = _ONLAYER.sub("", expr).replace("||", "").strip()
            if residue or not found:
                return None
            cond_set = [l for l in found if l in copper_layers]
    if clause_set is not None and cond_set is not None:
        return [l for l in clause_set if l in cond_set]
    if clause_set is not None:
        return clause_set
    if cond_set is not None:
        return cond_set
    return list(copper_layers)  # unscoped rule: applies everywhere


def _distinct_nets_only(expr) -> bool:
    """The condition reads nothing but `A.Net != B.Net` (`&&`-joined). KiCad
    tests clearance only between items on different nets, so it is true for
    every pair a clearance rule is asked about (`strip_distinct_nets`): a rule
    with no other condition binds every pair, on the layers its clause names."""
    try:
        from design_rules import parse_condition
        node = parse_condition(str(expr))
    except Exception:                                            # noqa: BLE001
        return False

    def only(n):
        return n in _DISTINCT_NETS or (isinstance(n, tuple) and n and n[0] == 'and'
                                       and all(only(c) for c in n[1:]))
    return only(node)


def _parse_dru(text: str, copper_layers: List[str]
               ) -> Tuple[Dict[str, float], List[TrackRule], List[str]]:
    """Single-pass parse of .kicad_dru text ->
    ({layer: clearance_mm}, [TrackRule], notes).

    Later rules override earlier ones per layer. A rule whose condition is the
    honored track-pair subset becomes a TrackRule (and never a layer entry); any
    other out-of-subset scope is skipped with a note.
    """
    result, track_rules, notes, _skipped, _orders = _parse_dru_full(text, copper_layers)
    return result, track_rules, notes


def _parse_dru_full(text: str, copper_layers: List[str]):
    """`_parse_dru`, plus the clearance rules neither channel models:
    `[(name, clearance_mm, condition)]` (#1490) -- a NetClass-, Type- or
    area-scoped rule (`A.NetClass == 'HS' && B.Type == 'Pad'`) that KiCad
    enforces and no layer or track entry stands for -- and `{layer: order}`,
    the file position (`design_rules.Rule.order`) of the rule each layer's
    value comes from, which the scoped channel orders itself against
    (#1491)."""
    result: Dict[str, float] = {}
    orders: Dict[str, int] = {}
    track_rules: List[TrackRule] = []
    notes: List[str] = []
    skipped: List[Tuple[str, float, Optional[str]]] = []
    _coupled_memo: List[frozenset] = []

    def _coupled_orders() -> frozenset:
        # parsed once, and only for a file with a rule that reaches the test
        if not _coupled_memo:
            _coupled_memo.append(_coupled_graded_orders(text))
        return _coupled_memo[0]

    _no_copper_memo: List[frozenset] = []

    def _no_copper_orders() -> frozenset:
        if not _no_copper_memo:
            _no_copper_memo.append(_no_copper_rule_orders(text))
        return _no_copper_memo[0]
    for order, node in enumerate(_parse_nodes(_tokenize(text))):
        if not isinstance(node, list) or not node or node[0] != "rule":
            continue
        name = node[1] if len(node) > 1 and not isinstance(node[1], list) else "?"
        clearance_mm = None
        severity_ignore = False
        condition = None
        layer_clause = None
        has_layer_clause = False
        for item in node:
            if not isinstance(item, list) or not item:
                continue
            if item[0] == "severity" and len(item) >= 2 and item[1] == "ignore":
                severity_ignore = True
            if item[0] == "condition" and len(item) >= 2:
                condition = item[1]
            if item[0] == "layer":
                has_layer_clause = True
                layer_clause = item[1] if len(item) >= 2 else None
            if item[0] == "constraint" and len(item) >= 2 and item[1] == "clearance":
                for sub in item[2:]:
                    if isinstance(sub, list) and sub and sub[0] == "min" and len(sub) >= 2:
                        clearance_mm = _to_mm(sub[1])
        if clearance_mm is None:
            continue  # not a clearance rule (or no min): not ours to model
        if severity_ignore:
            notes.append(f"rule '{name}': severity ignore, skipped")
            continue
        # A track rule may carry a copper (layer ...) clause (#1295); any other
        # clause keeps the rule out of the channel.
        copper_clause = (not has_layer_clause or (
            isinstance(layer_clause, str)
            and (layer_clause in ('outer', 'inner', '*.Cu', '*')
                 or layer_clause.endswith('.Cu'))))
        if has_layer_clause and order in _no_copper_orders():
            # KiCad tests a clearance rule's layer clause against the copper
            # layer being checked (measured on kicad-cli 10.0.8), so a rule on
            # a non-copper layer binds no copper item: nothing for either
            # channel to price or grade
            notes.append(f"rule '{name}': clearance {clearance_mm}mm on {layer_clause}, "
                         f"a non-copper layer -- binds no copper item")
            continue
        track = (_parse_track_condition(condition)
                 if condition and copper_clause else None)
        if track is not None:
            cls, other_only, except_coupled = track
            track_rules.append(TrackRule(str(name), cls, other_only, clearance_mm,
                                         except_coupled, layer_clause))
            notes.append(f"rule '{name}': track-to-track clearance "
                         f"{clearance_mm}mm for class '{cls}'"
                         f"{' vs other classes only' if other_only else ''}"
                         f"{', its own coupled partner exempt' if except_coupled else ''}"
                         f"{f' on {layer_clause}' if layer_clause else ''}"
                         f" -- handled by the track channel")
            continue
        if (has_layer_clause and copper_clause and condition
                and _condition_is_scoped(condition)):
            # #1897: a scoped rule on the layers its clause names
            notes.append(f"rule '{name}': clearance {clearance_mm}mm scoped by "
                         f"net class / item type / net name{_group_scope(condition)} "
                         f"on {layer_clause} -- handled by the scoped channel (#1491, #1897)")
            continue
        layers = _rule_layers(node, copper_layers, notes)
        if layers is None:
            if not has_layer_clause and condition and _condition_is_scoped(condition):
                notes.append(f"rule '{name}': clearance {clearance_mm}mm scoped by "
                             f"net class / item type / net name{_group_scope(condition)} "
                             f"-- handled by the scoped channel (#1491)")
                continue
            if 'Area(' in str(condition):
                # #1843: read by position (area_clearance, design_rules.AreaIndex)
                notes.append(f"rule '{name}': clearance {clearance_mm}mm scoped by "
                             f"a rule area -- no layer's value: read by position (#1843)")
            elif 'Courtyard(' in str(condition):
                # read by position (area_clearance.courtyard_eligible,
                # design_rules.CourtyardIndex)
                notes.append(f"rule '{name}': clearance {clearance_mm}mm scoped by "
                             f"a part's courtyard -- no layer's value: read by position")
            elif _names_a_part(condition):
                # #2071: read pair by pair (check_drc, through the resolver);
                # the route steps say what they honour of it
                notes.append(f"rule '{name}': clearance {clearance_mm}mm scoped by "
                             f"a part -- not a channel of this map; check_drc grades "
                             f"it pair by pair (#2071)")
            elif order in _coupled_orders():
                # #1293: read, but not here -- it binds a pair's P against
                # its own N, which the pair step and check_drc resolve
                notes.append(f"rule '{name}': clearance {clearance_mm}mm between a "
                             f"coupled pair's P and N -- handled by the coupled-pair "
                             f"channel (#1293): route_diff.py builds the pair at it "
                             f"and check_drc grades it")
            else:
                notes.append(f"rule '{name}': clearance {clearance_mm}mm has a "
                             f"non-layer scope (netclass/area/... condition) -- "
                             f"skipped, KiCad will still enforce it")
            skipped.append((str(name), clearance_mm, condition))
            continue
        for l in layers:
            result[l] = clearance_mm
            orders[l] = order
    return result, track_rules, notes, skipped, orders


def _group_scope(condition) -> str:
    """' / a track's or a via's group' where a scoped condition reads one
    (`_group_terms_on_copper`), for the channel's note; '' otherwise."""
    try:
        from design_rules import parse_condition
        return " / a track's or a via's group" if _reads_group(parse_condition(str(condition))) else ''
    except Exception:                                            # noqa: BLE001
        return ''


def _names_a_part(condition) -> bool:
    """#2071: the condition parses and reads which part an item belongs to
    (`design_rules.part_scoped_clearance_rule`'s test)."""
    if not condition:
        return False
    try:
        from design_rules import Unsupported, _reads_part, parse_condition
        return _reads_part(parse_condition(str(condition)))
    except Unsupported:
        return False


def read_board_unmodelled_clearance_rules(board_path: str, copper_layers: List[str]
                                          ) -> List[Tuple[str, float, Optional[str]]]:
    """The sibling .kicad_dru's clearance rules the layer and track channels
    do not model (#1490): `[(name, clearance_mm, condition)]`, [] without a
    rules file. A caller grading through a further channel (check_drc's
    coupled-pair rules, #1293) removes the ones that channel grades."""
    dru = os.path.splitext(board_path)[0] + ".kicad_dru" if board_path else ""
    if not dru or not os.path.isfile(dru):
        return []
    try:
        text = open(dru, encoding="utf-8").read()
    except OSError:
        return []
    return _parse_dru_full(text, copper_layers)[3]


#: Constraint kinds KiCad reports violations of and check_drc has no pass
#: for, whatever the rule's condition (each measured on kicad-cli 10.0.7 as
#: one unconditional rule on a routed board: KiCad error rows naming the
#: rule, check_drc silent; `diff_pair_gap` and `track_angle` on 9.0.9 to
#: 10.0.9, tests/test_rule_layer_clause.py). `silk_clearance`, `text_height`,
#: `text_thickness` and `connection_width` report warnings alone. The kinds that change a fill and report nothing
#: (`zone_connection`, `thermal_relief_gap`, `thermal_spoke_width`) are not
#: among them. `hole_clearance` is not either: check_drc grades it
#: (`check_drc.hole_rule_grade`, a rule-area condition by where each item
#: stands) and names a rule whose condition it cannot read, and so is
#: `physical_hole_clearance` (#2303, `check_drc.physical_hole_grade`).
#: `physical_clearance` binds silkscreen and footprint graphics too
#: (kicad-cli 10.0.6), which check_drc does not grade against copper. A
#: `courtyard_clearance` rule of min 0 or
#: below is read as relaxing only (`_relaxes_only`) and left out.
UNGRADED_KINDS = frozenset({
    'assertion', 'courtyard_clearance', 'creepage', 'diff_pair_gap',
    'physical_clearance', 'track_angle', 'track_segment_length',
})


def _relaxes_only(kind: str, constraint: dict) -> bool:
    """True for a `courtyard_clearance` constraint whose `min` is 0 or below
    (absent reads as 0): kicad-cli 10.0.6 then reports the default
    courtyards_overlap rows (min 0) or none of them (min < 0, the pair is not
    tested even where the courtyards overlap by more than |min|), so the rule
    can raise no error KiCad's own courtyard check would not."""
    return (kind == 'courtyard_clearance'
            and (constraint.get('min') or 0.0) <= 0.0)


def read_board_ungraded_kind_rules(board_path: str, kinds=UNGRADED_KINDS
                                   ) -> List[Tuple[str, str]]:
    """The sibling .kicad_dru's rules of a kind check_drc has no pass for
    (`kinds`, `UNGRADED_KINDS` by default): `[(name, kind)]` in file order,
    [] without a rules file. A rule whose own severity is warning or ignore
    is left out: KiCad reports no error for it, and check_drc
    counts none (#1626). So is a `courtyard_clearance` rule of min 0 or
    below (`_relaxes_only`): it can only relax KiCad's courtyard check,
    which nothing here grades with or without the rule."""
    dru = os.path.splitext(board_path)[0] + ".kicad_dru" if board_path else ""
    if not dru or not os.path.isfile(dru):
        return []
    try:
        from design_rules import parse_dru
        with open(dru, encoding="utf-8") as fh:
            rules = parse_dru(fh.read())[0]
    except Exception:                                           # noqa: BLE001
        return []
    return [(r.name, kind) for r in rules
            if r.severity not in ('warning', 'ignore')
            for kind in sorted(r.constraints)
            if kind in kinds and not _relaxes_only(kind, r.constraints[kind])]


def parse_dru_layer_clearances(text: str, copper_layers: List[str]
                               ) -> Tuple[Dict[str, float], List[str]]:
    """Parse .kicad_dru text -> ({layer: clearance_mm}, notes).

    Later rules override earlier ones per layer. Notes describe every skipped
    clearance rule (out-of-subset scope) so the caller can print them.
    """
    result, _track, notes = _parse_dru(text, copper_layers)
    return result, notes


def parse_dru_track_clearances(text: str) -> Tuple[List[TrackRule], List[str]]:
    """Parse .kicad_dru text -> ([TrackRule], notes) for the track
    channel. Copper layers are irrelevant to track rules; a synthetic list
    keeps the shared single-pass parser happy."""
    copper = ["F.Cu", "B.Cu"] + [f"In{i}.Cu" for i in range(1, 31)]
    _layers, track_rules, notes = _parse_dru(text, copper)
    return track_rules, notes


def read_board_layer_clearances(board_path: str, copper_layers: List[str],
                                fab_clearance_floor: Optional[float] = None,
                                ) -> Tuple[Dict[str, float], List[str]]:
    """Auto-read the sibling ``<board>.kicad_dru`` layer-clearance map.

    Returns ({} , []) when there is no dru file -- the feature is a strict
    no-op for boards without custom rules. ``fab_clearance_floor`` pins each
    value UP to the fab tier's physical minimum (the one thing that outranks
    the board's own rules), with a note.
    """
    dru = os.path.splitext(board_path)[0] + ".kicad_dru" if board_path else ""
    if not dru or not os.path.isfile(dru):
        return {}, []
    try:
        text = open(dru, encoding="utf-8").read()
    except OSError as e:
        return {}, [f"could not read {dru}: {e}"]
    result, notes = parse_dru_layer_clearances(text, copper_layers)
    if fab_clearance_floor:
        for l, v in list(result.items()):
            if v < fab_clearance_floor:
                notes.append(f"layer {l}: rule clearance {v}mm below the fab "
                             f"floor {fab_clearance_floor}mm -- pinned up")
                result[l] = fab_clearance_floor
    return result, notes


def read_board_track_clearances(board_path: str) -> Tuple[List[TrackRule], List[str]]:
    """Auto-read the sibling ``<board>.kicad_dru`` track rules (#735).

    Returns ([], []) when there is no dru file. Unlike the layer map there is
    deliberately NO fab pinning: the track channel is raise-only over the
    already-resolved pair clearance, so a rule below the resolved value is
    simply inert -- it can never drag copper under the fab floor."""
    dru = os.path.splitext(board_path)[0] + ".kicad_dru" if board_path else ""
    if not dru or not os.path.isfile(dru):
        return [], []
    try:
        text = open(dru, encoding="utf-8").read()
    except OSError as e:
        return [], [f"could not read {dru}: {e}"]
    return parse_dru_track_clearances(text)


# ---------------------------------------------------------------------------
# THE THIRD CHANNEL: length windows (#1313)
# ---------------------------------------------------------------------------
# `(constraint length (min ..) (opt ..) (max ..))` bounds each matching net's
# routed length; KiCad's DRC reports `length_out_of_range` outside it. No
# router step routes to it (design_rules lists the kind as unconsumed), so this
# channel is for the GRADER: check_drc reads it and measures each net the way
# KiCad's length DRC does (net_queries.net_match_length, mode 'total'). Before
# it, check_drc and board_score read a board clean that KiCad failed 8 times.
#
# Honoured conditions: none (every net), or `&&`-joined factors, each either
# `||`-joined terms, each of which is `A.NetClass == 'X'`, `A.NetName == 'X'`,
# `A.hasNetclass('X')` or `A.inDiffPair('X')`, or one such term negated
# (`!=`, `!A.hasNetclass('X')`, `!A.inDiffPair('X')`) to leave nets out. Each
# term is a fact about the net, so KiCad's `&&` and `!` of them bind a net as
# they read (measured on kicad-cli 10.0.8). KiCad's string `==` matches `*` / `?`
# wildcards case-insensitively (libeval VALUE::EqualTo -> WildCompareString), so
# these do too. NetClass is read as membership, as the track channel reads it.
# inDiffPair is KiCad's inDiffPairFunc (#1303): the net has a MatchDpSuffix
# complement that exists on the board, and its base name -- or the base
# without its trailing '_' -- matches X with wxString::Matches, which is
# case-SENSITIVE. Anything else -- another predicate, an item type, a (layer ..)
# clause, a time-domain bound -- is kept as an UNSUPPORTED rule with its
# reason, never dropped: a grader must say what it did not grade.
#
# The same channel carries the diff-pair constraints (#1303), selected with
# `kinds`: `skew` (KiCad's skew_out_of_range, with its `within_diff_pairs`
# option) and `diff_pair_uncoupled` (diff_pair_uncoupled_length_too_long).
# check_drc grades both; each kind is its own rule list, because KiCad picks
# the binding rule per constraint type.
# KiCad reads a property or function name in any case (`A.netname`,
# `A.hasnetclass`, measured on kicad-cli 10.0.8) and the item `A` in upper case.
_LEN_TERM = re.compile(
    r"^A\s*\.\s*(?:((?i:NetClass|NetName))\s*==\s*['\"]([^'\"]*)['\"]"
    r"|((?i:hasNetclass|inDiffPair))\s*\(\s*['\"]([^'\"]*)['\"]\s*\))$")
_TIME_VAL = re.compile(r"^(-?[0-9.]+)\s*(fs|ps|ns|us|s)$")
_UNIT_PS = {'fs': 1e-3, 'ps': 1.0, 'ns': 1e3, 'us': 1e6, 's': 1e12}


def _to_ps(tok: str) -> Optional[float]:
    """A time-valued bound in ps, or None for a value that is not a time."""
    m = _TIME_VAL.match(str(tok).strip())
    if not m:
        return None
    try:
        return float(m.group(1)) * _UNIT_PS[m.group(2)]
    except ValueError:
        return None
#: The constraint kinds this channel reads.
LENGTH_KINDS = ('length', 'skew', 'diff_pair_uncoupled')


class LengthRule(NamedTuple):
    """One `length` (or, by `kind`, `skew` / `diff_pair_uncoupled`)
    constraint. `terms` is a tuple of ('netclass'|'netname'|'indiffpair',
    pattern) alternatives -- () for an unconditioned rule (every net) -- or
    None when the scope is outside the honoured subset, with the reason in
    `unsupported`. Bounds are mm; a missing bound is None.
    `within_diff_pairs` is the skew option: grade each pair's P against its
    own N instead of every bound net against the longest.
    `unit` is 'mm', or 'ps' for a time-domain rule (#1846): its three bounds
    are then delays in ps, in the same fields, graded against the delay the
    project's tuning profiles give (`tuning_profiles.DelayModel`). Only a
    reader that asks for them (`time_domain=True`) gets a 'ps' rule; every
    other one sees it unsupported, as before."""
    name: str
    min_mm: Optional[float]
    opt_mm: Optional[float]
    max_mm: Optional[float]
    terms: Optional[Tuple[Tuple[str, str], ...]]
    unsupported: str = ''
    severity: str = 'error'
    kind: str = 'length'
    within_diff_pairs: bool = False
    unit: str = 'mm'
    #: net-name patterns the rule leaves out: `&& A.NetName != 'x'` factors
    #: after the ||-list (KiCad's `!=` is the negation of its wildcard,
    #: case-insensitive `==`, measured on kicad-cli 10.0.8)
    exclude: Tuple[str, ...] = ()
    #: terms the rule leaves out the same way: `A.NetClass != 'x'`,
    #: `!A.hasNetclass('x')`, `!A.inDiffPair('x')`, as ('netclass' |
    #: 'hasnetclass' | 'indiffpair', pattern). A net a term holds for is not
    #: bound. 'hasnetclass' matches a class name as wxString::Matches does,
    #: case-sensitive, where 'netclass' is a `==`, case-insensitive.
    exclude_terms: Tuple[Tuple[str, str], ...] = ()
    #: further ||-lists ANDed with `terms` (`A.NetClass == 'DDR' && A.NetName ==
    #: 'DQ*'`): the rule binds a net only when every list has a term that holds
    also: Tuple[Tuple[Tuple[str, str], ...], ...] = ()


_LEN_NOT_NAME = re.compile(
    r"^A\s*\.\s*(?i:NetName)\s*!=\s*['\"]([^'\"]*)['\"]$")
#: A factor that leaves nets out by class: `A.NetClass != 'x'`, or by a
#: predicate, `!A.hasNetclass('x')`, `!A.inDiffPair('x')`
_LEN_NOT_TERM = re.compile(
    r"^(?:A\s*\.\s*(?i:NetClass)\s*!=\s*['\"]([^'\"]*)['\"]"
    r"|!\s*A\s*\.\s*((?i:hasNetclass|inDiffPair))\s*\(\s*['\"]([^'\"]*)['\"]\s*\))$")


def _split_top(expr: str, op: str) -> List[str]:
    """`expr` split on `op` outside parentheses and quotes."""
    out, depth, quote, start, i = [], 0, '', 0, 0
    while i < len(expr):
        ch = expr[i]
        if quote:
            if ch == quote:
                quote = ''
        elif ch in '\'"':
            quote = ch
        elif ch == '(':
            depth += 1
        elif ch == ')':
            depth -= 1
        elif depth == 0 and expr.startswith(op, i):
            out.append(expr[start:i])
            start = i + len(op)
            i += len(op)
            continue
        i += 1
    out.append(expr[start:])
    return out


def _strip_parens(t: str) -> str:
    t = t.strip()
    while t.startswith('(') and t.endswith(')'):
        depth, whole = 0, True
        for k, ch in enumerate(t):
            depth += ch == '('
            depth -= ch == ')'
            if depth == 0 and k < len(t) - 1:
                whole = False
                break
        if not whole:
            break
        t = t[1:-1].strip()
    return t


def _parse_length_condition(expr: Optional[str]):
    """(terms, reason, exclude, exclude_terms, also): the first four as
    LengthRule's fields of those names, reason '' when honoured.

    The honoured shape is an AND of factors, each an ||-list of net terms
    (`A.NetClass`, `A.NetName`, `hasNetclass`, `inDiffPair`) or a net the rule
    leaves out: "these classes or nets, but not those". Every term here is a
    fact about the net, so KiCad evaluates `!`, `!=` and `&&` of them as one
    condition per net (measured on kicad-cli 10.0.8). Exclusions alone bind
    every other net."""
    if expr is None or not expr.strip():
        return (), '', (), (), ()
    exclude, exclude_terms, groups = [], [], []
    factors = [_strip_parens(f) for f in _split_top(expr, '&&')]
    for f in factors:
        m = _LEN_NOT_NAME.match(f)
        n = _LEN_NOT_TERM.match(f)
        if m:
            exclude.append(m.group(1))
        elif n:
            kind = 'netclass' if n.group(1) is not None else n.group(2).lower()
            exclude_terms.append((kind, n.group(1) if n.group(1) is not None else n.group(3)))
        else:
            terms = []
            for raw in _split_top(f, '||'):
                t = raw.strip()
                while t.startswith('(') and t.endswith(')'):
                    t = t[1:-1].strip()
                m = _LEN_TERM.match(t)
                if not m:
                    if len(factors) > 1 or '!' in f or '&&' in f:
                        return (None, f"condition {expr!r} is not an ||-list of net terms",
                                (), (), ())
                    return None, f"condition term {raw.strip()!r} is not modelled", (), (), ()
                if m.group(1) is not None and m.group(1).lower() == 'netname':
                    terms.append(('netname', m.group(2)))
                elif m.group(3) is not None and m.group(3).lower() == 'indiffpair':
                    terms.append(('indiffpair', m.group(4)))
                else:
                    terms.append(('netclass', m.group(2) if m.group(1) else m.group(4)))
            groups.append(tuple(terms))
    return (groups[0] if groups else ()), '', tuple(exclude), tuple(exclude_terms), \
        tuple(groups[1:])


_KIND_NOUN = {'length': 'length window', 'skew': 'skew window',
              'diff_pair_uncoupled': 'max uncoupled length'}


def parse_dru_length_rules(text: str, kinds=('length',), time_domain: bool = False
                           ) -> Tuple[List[LengthRule], List[str]]:
    """Every constraint of `kinds` (default `length` alone, #1313) in
    .kicad_dru text, in FILE order, and notes. A rule carrying several of the
    kinds gives one entry per kind. A `(severity ignore)` rule is dropped with
    a note (KiCad grades nothing there); every other rule is returned,
    honoured or not."""
    rules: List[LengthRule] = []
    notes: List[str] = []
    for node in _parse_nodes(_tokenize(text)):
        if not isinstance(node, list) or not node or node[0] != "rule":
            continue
        name = node[1] if len(node) > 1 and not isinstance(node[1], list) else "?"
        found = []                  # (kind, bounds, within_diff_pairs, time-valued)
        condition = None
        layer_clause = None
        severity = 'error'
        for item in node:
            if not isinstance(item, list) or not item:
                continue
            if item[0] == "severity" and len(item) >= 2:
                severity = 'error' if item[1] == 'exclusion' else str(item[1])     # (as KiCad has it)
            elif item[0] == "condition" and len(item) >= 2:
                condition = item[1]
            elif item[0] == "layer":
                layer_clause = item[1] if len(item) >= 2 else ''
            elif item[0] == "constraint" and len(item) >= 2 and item[1] in kinds:
                bounds, within, timed, times = {}, False, False, {}
                for sub in item[2:]:
                    if isinstance(sub, list) and len(sub) >= 2 \
                            and sub[0] in ('min', 'opt', 'max'):
                        bounds[sub[0]] = _to_mm(sub[1])
                        times[sub[0]] = _to_ps(sub[1])
                        timed = timed or times[sub[0]] is not None
                    elif isinstance(sub, list) and sub and sub[0] == 'within_diff_pairs':
                        within = True
                found.append((item[1], bounds, within, timed, times))
        if not found:
            continue
        if severity == 'ignore':
            for kind, _b, _w, _t, _ts in found:
                notes.append(f"rule '{name}': {_KIND_NOUN.get(kind, kind)}, "
                             f"severity ignore -- skipped")
            continue
        terms, why, exclude, exclude_terms, also = _parse_length_condition(condition)
        if layer_clause is not None and terms is not None:
            terms, why = None, f"a (layer {layer_clause}) clause is not modelled"
        for kind, bounds, within, timed, times in found:
            t, w = terms, why
            unit = 'mm'
            if timed and t is not None:
                if not time_domain:
                    t, w = None, "a time-domain bound (ps/ns) is not modelled"
                elif kind == 'diff_pair_uncoupled':
                    t, w = None, "an uncoupled length in time units is not modelled"
                elif any(v is None for v in times.values()):
                    t, w = None, "its bounds mix time and length units"
                else:
                    bounds, unit = times, 'ps'
            honoured = t is not None
            rules.append(LengthRule(str(name), bounds.get('min'), bounds.get('opt'),
                                    bounds.get('max'), t, w, severity, kind, within,
                                    unit, exclude if honoured else (),
                                    exclude_terms if honoured else (),
                                    also if honoured else ()))
    return rules, notes


def read_board_length_rules(board_path: str, kinds=('length',),
                            time_domain: bool = False
                            ) -> Tuple[List[LengthRule], List[str]]:
    """Auto-read the sibling ``<board>.kicad_dru`` length windows (#1313) --
    or, by `kinds`, its skew / diff_pair_uncoupled rules (#1303).
    ([], []) when there is no dru file."""
    dru = os.path.splitext(board_path)[0] + ".kicad_dru" if board_path else ""
    if not dru or not os.path.isfile(dru):
        return [], []
    try:
        text = open(dru, encoding="utf-8").read()
    except OSError as e:
        return [], [f"could not read {dru}: {e}"]
    return parse_dru_length_rules(text, kinds, time_domain)


#: the name a recorded intra-pair tolerance grades under (#1503)
RECORDED_INTRA_RULE = 'route_diff intra-pair (recorded)'


def recorded_intra_pair_rules(board_path: str) -> List[LengthRule]:
    """The skew rules the board's records imply (#1503): one per pair a
    route_diff step length-matched, P against N (`within_diff_pairs`) at the
    tolerance it matched to, scoped to the pair's two nets by name. A caller
    puts them BEFORE the .kicad_dru's own rules: KiCad's binding is the last
    rule that matches, so a declared skew rule over the same nets wins."""
    if not board_path:
        return []
    try:
        from protected_nets import pro_path_for_board, read_intra_pair_tolerances
        rec = read_intra_pair_tolerances(pro_path_for_board(board_path))
    except Exception:
        return []
    from protected_nets import AC_CHAIN_PREFIX
    out = []
    for p, r in sorted(rec.items()):
        if p.startswith(AC_CHAIN_PREFIX):
            continue                      # a chain: recorded_ac_chains (#1799)
        try:
            tol = float(r['tolerance_mm'])
        except (KeyError, TypeError, ValueError):
            continue
        n = str(r.get('n') or '')
        if not n:
            continue
        out.append(LengthRule(RECORDED_INTRA_RULE, None, None, tol,
                              (('netname', p), ('netname', n)), '', 'error',
                              'skew', True))
    return out


def recorded_intra_pair_lanes(board_path: str) -> Dict[str, List[str]]:
    """{net name: [pad, pad]} for both members of every recorded intra-pair
    tolerance that carries a lane (#1869): the two pads the pair step matched
    the member between, which is the path the recorded tolerance is graded
    on. {} when no record has one."""
    if not board_path:
        return {}
    try:
        from protected_nets import (AC_CHAIN_PREFIX, pro_path_for_board,
                                    read_intra_pair_tolerances)
        rec = read_intra_pair_tolerances(pro_path_for_board(board_path))
    except Exception:
        return {}
    out: Dict[str, List[str]] = {}
    for p, r in rec.items():
        if p.startswith(AC_CHAIN_PREFIX) or not isinstance(r, dict):
            continue
        lane = r.get('lane')
        n = str(r.get('n') or '')
        if not isinstance(lane, dict) or not n:
            continue
        lp, ln = lane.get('p'), lane.get('n')
        if (isinstance(lp, list) and isinstance(ln, list)
                and len(lp) == 2 and len(ln) == 2):
            out[p], out[n] = [str(x) for x in lp], [str(x) for x in ln]
    return out


#: the name a recorded AC-coupled chain grades under (#1799)
RECORDED_AC_CHAIN_RULE = 'route_diff AC-coupled chain (recorded)'


def recorded_ac_chains(board_path: str) -> List[dict]:
    """The AC-coupled chains the board's records hold (#1799): one per chain
    a route_diff step matched end to end with --ac-couple-match, as
    {'name', 'p_nets', 'n_nets', 'bridges', 'tolerance_mm', 'source'} with
    optional 'pads' mapping each net to two lane endpoints (#2177). KiCad
    has no rule that sums a polarity across nets, so check_drc alone grades
    them (`chain_length.pair_chain_skew`)."""
    if not board_path:
        return []
    try:
        from protected_nets import (AC_CHAIN_PREFIX, pro_path_for_board,
                                    read_intra_pair_tolerances)
        rec = read_intra_pair_tolerances(pro_path_for_board(board_path))
    except Exception:
        return []
    out = []
    for key, r in sorted(rec.items()):
        if not key.startswith(AC_CHAIN_PREFIX) or not isinstance(r, dict):
            continue
        try:
            tol = float(r['tolerance_mm'])
        except (KeyError, TypeError, ValueError):
            continue
        p, n = list(r.get('p_nets') or ()), list(r.get('n_nets') or ())
        if len(p) < 2 or len(p) != len(n):
            continue
        out.append({'name': key[len(AC_CHAIN_PREFIX):], 'p_nets': p,
                    'n_nets': n, 'bridges': list(r.get('bridges') or ()),
                    **({'pads': r['pads'] or {}} if 'pads' in r else {}),
                    'tolerance_mm': tol, 'source': r.get('source')})
    return out


def board_skew_rules(board_path: str, kinds=('skew', 'diff_pair_uncoupled'),
                     time_domain: bool = False
                     ) -> Tuple[List[LengthRule], List[str]]:
    """The skew-family rules a grader reads (#1503): the board's recorded
    intra-pair tolerances, then the .kicad_dru's own (which win where both
    bind a net, as KiCad's last-match does)."""
    rules, notes = read_board_length_rules(board_path, kinds=kinds,
                                           time_domain=time_domain)
    if 'skew' in kinds:
        rules = recorded_intra_pair_rules(board_path) + rules
    return rules, notes


def intra_pair_rule_tolerances(board_path: str, pairs, member, net_names=None
                               ) -> Dict[str, Tuple[float, str]]:
    """{P net: (max_mm, rule name)} for each `(p, n)` pair both of whose
    nets the .kicad_dru's binding skew rule is a P/N rule
    (`within_diff_pairs`) with a `max` (#1503): what route_diff matches the
    pair to when no tolerance is given. `member` maps a net name to its
    classes. Recorded tolerances are not read here -- a routing step takes
    the board's declaration or its own flag, never a previous step's."""
    rules, _notes = read_board_length_rules(board_path, kinds=('skew',))
    out = {}
    if not rules:
        return out
    for p, n in pairs:
        rp, _bp = binding_length_rule(rules, p, member.get(p), net_names)
        rn, _bn = binding_length_rule(rules, n, member.get(n), net_names)
        if (rp is not None and rp is rn and rp.within_diff_pairs
                and rp.max_mm is not None):
            out[p] = (float(rp.max_mm), rp.name)
    return out


def length_rule_matches(rule: LengthRule, net_name: str, classes,
                        net_names=None) -> Optional[bool]:
    """Does `rule` bind the net? None when its scope is not modelled (the
    caller cannot know). `classes` is the net's class memberships; a net with
    none is in Default. `net_names` (every net name on the board) lets an
    inDiffPair term require the complement net to exist, as KiCad does;
    without it the complement is taken as present."""
    if rule.terms is None:
        return None
    if rule.exclude and any(_kicad_wild_eq(x, net_name or '') for x in rule.exclude):
        return False
    cls = list(classes or ('Default',))

    def holds(kind, pat):
        if kind == 'netname':
            return _kicad_wild_eq(pat, net_name or '')
        if kind == 'indiffpair':
            return in_diff_pair(net_name or '', pat, net_names)
        if kind == 'hasnetclass':
            return any(_wx_matches(pat, c) for c in cls)
        return any(_kicad_wild_eq(pat, c) for c in cls)
    if any(holds(k, p) for k, p in rule.exclude_terms):
        return False
    return all(any(holds(k, p) for k, p in group)
               for group in ((rule.terms,) if rule.terms else ()) + rule.also)


def in_diff_pair(net_name: str, pattern: str, net_names=None) -> bool:
    """KiCad's `A.inDiffPair('pattern')` (pcbexpr_functions.cpp
    inDiffPairFunc, 10.0.0): the net has a MatchDpSuffix complement that
    exists on the board, and its base name -- or, when the base ends in '_',
    the base without it -- matches `pattern` with wxString::Matches (`*`/`?`,
    case-sensitive)."""
    from design_rules import match_dp_suffix
    rv, comp, base = match_dp_suffix(net_name)
    if not rv or (net_names is not None and comp not in net_names):
        return False
    if _wx_matches(pattern, base):
        return True
    return base.endswith('_') and _wx_matches(pattern, base[:-1])


def _wx_matches(pattern: str, text: str) -> bool:
    """wxString::Matches: `*` and `?` wildcards, case-sensitive."""
    rx = ''.join('.*' if ch == '*' else '.' if ch == '?' else re.escape(ch)
                 for ch in pattern)
    return re.fullmatch(rx, text, re.DOTALL) is not None


def _kicad_wild_eq(pattern: str, text: str) -> bool:
    """KiCad's string `==`: case-insensitive, `*` and `?` wildcards and
    nothing else special (WildCompareString) -- unlike fnmatch, a `[` in a
    net name is literal."""
    rx = ''.join('.*' if ch == '*' else '.' if ch == '?' else re.escape(ch)
                 for ch in pattern)
    return re.fullmatch(rx, text, re.IGNORECASE | re.DOTALL) is not None


def binding_length_rule(rules: List[LengthRule], net_name: str, classes,
                        net_names=None):
    """The rule KiCad applies to the net: rules are evaluated LAST-to-first and
    the first match wins (as the layer channel reads them). Returns (rule,
    None), (None, None) when no rule binds, or (None, rule) when the walk
    reaches an unsupported rule first -- whether IT binds is unknown, so the
    net cannot be graded. Pass the rules of ONE kind: KiCad picks per kind."""
    for r in reversed(rules):
        m = length_rule_matches(r, net_name, classes, net_names)
        if m is None:
            return None, r
        if m:
            return r, None
    return None, None


def unbound_length_rules(rules: List[LengthRule], net_names: Dict[int, str],
                         memberships) -> List[LengthRule]:
    """Rules of ONE kind that bind NO net on the board (#1388).

    A rule is bound when :func:`binding_length_rule` returns it for at least
    one net. One whose condition names a class or net the board does not have
    (or whose every candidate net is taken by a later rule) grades nothing,
    and a report that counts it among "N rule(s)" reads as graded and clean.
    A rule whose scope is not modelled is never listed: whether it binds is
    unknown, and the callers already name it NOT GRADED. ``memberships`` is
    ``list_nets.net_class_memberships`` for ``net_names``."""
    board_names = set(n for n in net_names.values() if n)
    bound = set()
    for nid, name in net_names.items():
        if not name:
            continue
        rule, blocker = binding_length_rule(rules, name, memberships.get(nid),
                                            board_names)
        if rule is not None:
            bound.add(id(rule))
        if blocker is not None:
            bound.add(id(blocker))
    return [r for r in rules if r.terms is not None and id(r) not in bound]


def track_pair_clearance(track_rules: List[TrackRule], a_cls, b_cls,
                         resolved: float, *, coupled: bool = False,
                         layer: Optional[str] = None
                         ) -> Tuple[float, Optional[TrackRule]]:
    """THE pair-exact track-rule resolver: (effective mm, the rule that RAISED
    it or None).

    ``resolved`` is the caller's already-resolved pair value -- class pairwise
    max with the #498 layer replacement applied -- and this is **raise-only**
    over it, so a rule at or below it is inert and the fab floor can never be
    dragged down. ``a_cls`` / ``b_cls`` are the two nets' class-membership sets
    from ``list_nets.net_class_memberships``.

    #1295: ``coupled`` says the two nets are a diff pair's P and N to KiCad
    (``nets_coupled``), which exempts them from an ``except_coupled`` rule;
    ``layer`` is where the two tracks meet, which a rule's layer clause must
    take in (None binds it everywhere, the over-requiring answer). A caller
    that passes neither gets the #735 answer for every rule shape.

    One site, deliberately. ``check_drc`` graded the seg-seg pair through a
    closure of this body and ``fanout_clearance``'s connector gate had no
    equivalent at all (#735), which is how the cap-repair pass could draw
    copper closer than the grader accepts. Both now call this.

    The rule identity comes back because check_drc's violation record uses it
    to tell a structural, rule-governed pair from a physical graze; a caller
    that only needs the number takes ``[0]``.
    """
    eff, rule = resolved, None
    if not track_rules:
        return eff, rule
    for r in track_rules:
        if r.except_coupled and coupled:
            continue
        if r.layer_clause is not None and not track_rule_on_layer(r, layer):
            continue
        a_in, b_in = r.cls in a_cls, r.cls in b_cls
        binds = ((a_in != b_in) or (a_in and b_in and not r.other_only))
        if binds and r.clearance_mm > eff:
            eff = r.clearance_mm
            rule = r
    return eff, rule


def board_track_rules(pcb_data, board_path: str = None):
    """([TrackRule], {net_id: frozenset of class names}) for a PCBData.

    The QUIET, pcb_data-shaped reader -- the track-channel twin of
    ``board_layer_clearance_map``, for engines that resolve pairs outside a
    GridRouteConfig (the placement passes). Path discovery is the #498 rule:
    the caller's ``board_path`` when it has one, else ``PCBData.source_path``.

    ``([], {})`` for no path, no sibling .kicad_dru, no rule, and for a
    membership resolution that comes back EMPTY -- a rule whose class has no
    members can never bind a pair, and returning it would leave a caller
    paying for a live channel that is arithmetically dead. That last case
    covers the ordinary "project declares no netclass_patterns" board, which
    `net_class_memberships` answers with ``{}`` rather than an exception.

    It does not raise for any input `net_class_memberships` can produce; the
    two expressions outside the guards are the ``source_path`` read and the
    final comprehension, and neither is reachable through that resolver. The
    point is that a board declaring nothing must cost its caller nothing, and
    a failed read must not become a crash in a pass that worked before the
    rules file appeared.
    """
    path = board_path or getattr(pcb_data, 'source_path', "") or ""
    if not path:
        return [], {}
    try:
        rules, _notes = read_board_track_clearances(path)
    except Exception:                                       # noqa: BLE001
        return [], {}
    if not rules:
        return [], {}
    try:
        from list_nets import net_class_memberships
        nets = {nid: n.name for nid, n in (pcb_data.nets or {}).items()
                if getattr(n, 'name', None)}
        raw = net_class_memberships(path, nets)
    except Exception:                                       # noqa: BLE001
        # The rules parsed but nobody can be said to be IN a class, so no pair
        # can bind. Drop the rules with them rather than keep a channel that
        # would silently grade every pair as a non-member. This mirrors
        # check_drc, which clears its own rule list on the same failure.
        return [], {}
    if not raw:
        return [], {}
    return rules, {nid: frozenset(cls) for nid, cls in raw.items()}


def effective_track_clearances(track_rules: List[TrackRule],
                               memberships: Dict[int, set],
                               all_net_ids, routed_net_ids
                               ) -> Dict[int, float]:
    """The per-obstacle-net {net_id: mm} map for THIS call's routed set.

    The obstacle map is SHARED across the routed nets, so a per-pair rule must
    be over-approximated per obstacle net: eff[nid] is the max clearance any
    ROUTED net requires against nid under the rules. For a rule on class C:

      * nid in C: applies when the routed set has NON-members (the pair
        member-vs-nonmember binds), or -- unless ``other_only`` -- when it has
        members (C-vs-C pairs bind too).
      * nid not in C: applies when the routed set has members of C.

    An XTAL-only run therefore does NOT inflate XTAL-vs-XTAL sibling stamps
    under an ``other_only`` rule -- the route-the-pair-tight-first workflow
    survives. Monolithic runs mixing classes over-block non-member pairs, the
    same over-approximation shape PR392 accepted; route a ruled class in its
    own invocation for exact pricing.

    #1295: a "keep pairs apart" rule (``except_coupled``) prices like a rule
    without the term -- a member's partner is a member too, so its stamp is
    raised for the partner as well; the P<->N pricing sites read the exact
    value from ``config.track_partner_clearances`` instead. A rule's layer
    clause is not read here either: one value per net prices it on every
    layer. Both over-block, neither under-blocks."""
    if not track_rules:
        return {}
    routed = set(routed_net_ids or ())
    eff: Dict[int, float] = {}
    for rule in track_rules:
        members = {nid for nid, cls in memberships.items() if rule.cls in cls}
        routed_has_member = bool(routed & members)
        routed_has_nonmember = bool(routed - members)
        for nid in all_net_ids:
            in_c = nid in members
            applies = ((in_c and (routed_has_nonmember
                                  or (not rule.other_only and routed_has_member)))
                       or (not in_c and routed_has_member))
            if applies and rule.clearance_mm > eff.get(nid, 0.0):
                eff[nid] = rule.clearance_mm
    return eff


_TRACK_ANNOUNCED = set()  # (board path, rules) already printed (rules_said.once)


def install_track_clearances(config, track_clearances, input_file,
                             pcb_data=None, routed_net_ids=None,
                             scoped_rules=None):
    """Resolve and install the track-to-track clearance map on ``config``,
    engine-side so BOTH fronts inherit it (like install_layer_clearances: no
    flag, no GUI control -- the .kicad_dru is the single source of truth). An
    explicit {net_id: mm} dict (tests) wins and stops the auto-read; None ->
    read the sibling .kicad_dru, resolve class memberships through
    list_nets.net_class_memberships (the SAME resolver the netclass clearance
    map uses), and compute the effective per-obstacle map for this call's
    routed set. Announces what is honored, once per (board, rules).

    #1295: with a "keep pairs apart" rule, ``config.track_partner_clearances``
    ({frozenset({P, N}): mm}) carries the pair-exact track-rule value of each
    diff pair KiCad couples by name, for ``pair_clearance``'s P<->N sites --
    the per-net map above prices the partner too. Empty otherwise, and on the
    explicit-dict path, whose map a parent resolved (a nested sub-run then
    prices P<->N at that map, over-requiring).

    The class/type-scoped channel (#1491) is installed on BOTH paths, over
    the same routed set: ``scoped_rules`` (a parent's resolved
    ScopedClearanceRules) wins, else it is read beside ``input_file``. The
    explicit-dict path used to skip it, so every nested sub-run -- the
    reconciliation laps, the in-run plane finalize -- routed blind to it and
    shipped copper the main pass had refused (#1602)."""
    config.track_partner_clearances = {}
    config.scoped_clearance = None
    if not input_file:
        input_file = getattr(pcb_data, 'source_path', "") or ""
    # #1491: the class/type-scoped rules, over the same routed set (the same
    # install points, so every engine that installs the track channel -- the
    # route, diff-pair, plane and oracle steps, CLI and GUI alike, and every
    # nested sub-run of theirs -- has both)
    install_scoped_clearances(config, input_file, pcb_data, routed_net_ids,
                              given=scoped_rules)
    if track_clearances is not None:
        config.track_clearances = dict(track_clearances)
        return
    if not input_file or pcb_data is None:
        config.track_clearances = {}
        return
    rules, notes = read_board_track_clearances(input_file)
    if not rules:
        config.track_clearances = {}
        return
    from list_nets import net_class_memberships
    nets = {nid: n.name for nid, n in pcb_data.nets.items() if n.name}
    memberships = net_class_memberships(input_file, nets)
    eff = effective_track_clearances(rules, memberships, nets.keys(),
                                     routed_net_ids or nets.keys())
    config.track_clearances = eff
    if any(r.except_coupled for r in rules):
        config.track_partner_clearances = {
            frozenset((p, n)): track_pair_clearance(
                rules, memberships.get(p, ()), memberships.get(n, ()), 0.0,
                coupled=True)[0]
            for p, n in coupled_net_pairs(nets) if p in eff or n in eff}
    _key = (os.path.abspath(input_file),
            tuple(sorted((r.name, r.cls, r.other_only, r.clearance_mm,
                          r.except_coupled, r.layer_clause or '')
                         for r in rules)))
    if rules_said.once(_TRACK_ANNOUNCED, _key):
        for r in rules:
            print(f"Track-to-track clearance rule from the board's .kicad_dru "
                  f"(raise-only on seg-seg pairs): '{r.name}' class "
                  f"'{r.cls}' {r.clearance_mm:g}mm"
                  f"{' (vs other classes only)' if r.other_only else ''}"
                  f"{' (its own coupled partner exempt)' if r.except_coupled else ''}"
                  f"{f' (on {r.layer_clause}; the router prices it on every layer)' if r.layer_clause else ''}"
                  f" -- {len(eff)} net(s) priced")


# ---------------------------------------------------------------------------
# THE SCOPED CHANNEL: clearance rules scoped by net class or item type (#1491)
# ---------------------------------------------------------------------------
# `(rule "hs pad escape" (constraint clearance (min 0.2mm))
#   (condition "A.NetClass == 'HS' && B.Type == 'Pad'"))` and
# `A.NetClass == 'CSI' && B.NetClass == 'CSI'` are neither a layer map nor the
# track channel's one shape. They are evaluated by `design_rules`' own
# condition engine (commutative, last match wins, the rule REPLACING the class
# value -- KiCad's precedence), on the subset that reads only the two items'
# classes, types and net names: NetClass / hasNetclass / hasExactNetclass,
# Type, Pad_Type, Via_Type, isPlated(), the two items' class, type or pad type
# against each other (`B.Type == A.Type`), NetName (#1528: `A.NetName == '/GND' && B.NetClass
# == 'HS'`, compared as KiCad compares it -- case-insensitive, a '*'/'?'
# literal a wildcard), joined by && || !. A rule with a layer clause, a layer,
# area, diff-pair or coupled term stays out (layer and coupled rules have their
# own channels; the rest is #865), and so does a pad-scoped term, memberOfFootprint
# or Pad_Number: this channel prices a net and a pad type, never one pad. A rule
# naming a part (Reference, memberOfFootprint, #2071) is graded pair-exact by
# check_drc through the resolver and kept out of by the route steps
# (`net_keepouts.derive_part_clearance_keepouts`); one naming only a pad number
# is NOT GRADED by check_drc, which tags the violations it may make legal
# `unverified`, reading the pad's own number (`design_rules.rule_may_match`).
#
# The grader reads it PAIR-EXACT (`ScopedClearanceRules.pair_value`). The
# router's obstacle map is shared across a call's routed set, so it prices
# each obstacle net (and, for a pad, each pad type) at the MAX over the routed
# nets of what each one requires against it (`ScopedClearanceInstall`): a
# tightening rule raises the stamp, and a relaxing one lowers it only as far as
# every routed net allows -- the whole routed set in the rule's class, as
# #1491 proposes, or the others needing no more. When another routed net holds
# a relaxing rule's stamp up, the run says so (`report`).

_SCOPED_PROPS = frozenset({'netclass', 'type', 'pad_type', 'via_type', 'netname'})
#: ... and those the two items may be compared in with each other
_LIKE_PROPS = frozenset({'netclass', 'type', 'pad_type'})


def _netname_literals(node, out: set) -> set:
    """Every literal a parsed condition compares a NetName against."""
    if isinstance(node, tuple) and node:
        if node[0] == 'cmp':
            sides = (node[2], node[3])
            if any(s[0] == 'prop' and s[2] == 'netname' for s in sides):
                out.update(s[1] for s in sides if s[0] == 'lit')
        else:
            for c in node[1:]:
                _netname_literals(c, out)
    return out


def _name_terms(node):
    """(the `X.NetName == 'lit'` terms of an `||`, or the `!=` ones of an `&&`,
    however nested, as {item: [literals]}; the other terms, in order)"""
    want, one, rest, stack = '==' if node[0] == 'or' else '!=', {}, [], [node]
    while stack:
        n = stack.pop()
        if n[0] == node[0]:
            stack.extend(reversed(n[1:]))
        elif n[0] == 'cmp' and n[1] == want and n[2][0] == 'prop' and n[2][2] == 'netname' \
                and n[2][1] in ('A', 'B') and n[3][0] == 'lit':
            one.setdefault(n[2][1], []).append(n[3][1])
        else:
            rest.append(n)
    return one, rest


def _netname_sets(node, out: set) -> set:
    """The sets of literals a parsed condition reads a NetName by: those of
    `_name_terms` one set an item, any other comparison a set of its own. The
    condition asks of a name no more than which of the sets hold it, so two nets
    in the same sets are one net to it."""
    if isinstance(node, tuple) and node and node[0] in ('and', 'or'):
        one, rest = _name_terms(node)
        out.update(map(frozenset, one.values()))
        for n in rest:
            _netname_sets(n, out)
    elif isinstance(node, tuple) and node and node[0] == 'not':
        _netname_sets(node[1], out)
    else:
        out.update(frozenset((lit,)) for lit in _netname_literals(node, set()))
    return out


def name_terms_joined(node):
    """A parsed condition with the terms of `_name_terms` read as one an item:
    ('named', item, held or not, the plain literals lower-case, the wildcard
    ones). It answers as the condition does. A generated rule lists a hundred nets
    a side, and the pairs of a board are each asked of every rule."""
    if not isinstance(node, tuple) or not node or node[0] not in ('and', 'or', 'not'):
        return node
    if node[0] == 'not':
        return ('not', name_terms_joined(node[1]))
    one, rest = _name_terms(node)
    out, *more = [('named', which, node[0] == 'or',
                   frozenset(x.lower() for x in lits if not set(x) & {'*', '?'}),
                   tuple(x for x in lits if set(x) & {'*', '?'}))
                  for which, lits in sorted(one.items())] + list(map(name_terms_joined, rest))
    for n in more:
        out = (node[0], out, n)
    return out


_SCOPED_FUNCS = frozenset({'hasnetclass', 'hasexactnetclass', 'isplated', 'memberofgroup'})
#: the item types whose KiCad group a scoped item carries (`ScopedClearanceRules`
#: is asked of a track or a via with its groups, `PCBData.copper_groups`)
_GROUPED_TYPES = ('track', 'via')


def _group_terms_on_copper(node, guarded=frozenset()) -> bool:
    """Is every memberOfGroup() term of a parsed condition ANDed with a test
    that its own item is a track or a via (`X.Type == 'Track'`)? Only then
    does the scoped channel read it: a track's and a via's groups are read per
    item, while a pad's would be its part's, which a channel asked by net
    cannot say. A term under `!` is refused, since it binds every item
    outside the group, pads included."""
    if not isinstance(node, tuple) or not node:
        return True
    op = node[0]
    if op == 'and':
        flat, stack = [], [node]
        while stack:
            n = stack.pop()
            if isinstance(n, tuple) and n and n[0] == 'and':
                stack.extend(n[1:])
            else:
                flat.append(n)
        here = set(guarded)
        for c in flat:
            if (isinstance(c, tuple) and c and c[0] == 'cmp' and c[1] == '=='):
                sides = (c[2], c[3])
                prop = [x for x in sides if x[0] == 'prop' and x[2] == 'type']
                lit = [x for x in sides if x[0] == 'lit']
                if prop and lit and str(lit[0][1]).lower() in _GROUPED_TYPES:
                    here.add(prop[0][1])
        return all(_group_terms_on_copper(c, frozenset(here)) for c in flat)
    if op == 'or':
        return all(_group_terms_on_copper(c, guarded) for c in node[1:])
    if op == 'not':
        return not _reads_group(node[1])
    if op == 'call' and node[2] == 'memberofgroup':
        return node[1] in guarded
    return True


def _reads_group(node) -> bool:
    """Does a parsed condition read an item's KiCad group anywhere?"""
    if not isinstance(node, tuple) or not node:
        return False
    if node[0] == 'call':
        return node[2] == 'memberofgroup'
    return any(_reads_group(c) for c in node[1:])


def _scoped_node_ok(node) -> bool:
    """Does a parsed condition read only the two items' classes and types
    (and a track's or a via's group, `_group_terms_on_copper`)?"""
    return _scoped_terms_ok(node) and _group_terms_on_copper(node)


def _scoped_terms_ok(node) -> bool:
    if not isinstance(node, tuple) or not node:
        return False
    op = node[0]
    if op in ('and', 'or'):
        return all(_scoped_terms_ok(c) for c in node[1:])
    if op == 'not':
        return _scoped_terms_ok(node[1])
    if op == 'cmp':
        sides = (node[2], node[3])
        props = [s for s in sides if s[0] == 'prop']
        lits = [s for s in sides if s[0] == 'lit']
        if len(props) == 2:             # `B.Type == A.Type`, as fab templates spell it
            return {p[1] for p in props} == {'A', 'B'} and props[0][2] == props[1][2] in _LIKE_PROPS
        return (len(props) == 1 and len(lits) == 1 and props[0][1] in ('A', 'B')
                and props[0][2] in _SCOPED_PROPS)
    if op == 'call':
        return node[1] in ('A', 'B') and node[2] in _SCOPED_FUNCS
    return False


def strip_keep_apart(node):
    """A "keep pairs apart" condition without its `!AB.isCoupledDiffPair()`
    term (#1897): what the rule reads of the two items' classes, types and
    names. None when nothing else is left."""
    if node == ('not', ('coupled',)):
        return None
    if isinstance(node, tuple) and node and node[0] == 'and':
        kept = [k for k in (strip_keep_apart(c) for c in node[1:]) if k is not None]
        if not kept:
            return None
        out = kept[0]
        for k in kept[1:]:
            out = ('and', out, k)
        return out
    return node


_DISTINCT_NETS = (('cmp', '!=', ('prop', 'A', 'net'), ('prop', 'B', 'net')),
                  ('cmp', '!=', ('prop', 'B', 'net'), ('prop', 'A', 'net')))


def strip_distinct_nets(node):
    """A clearance condition without its `A.Net != B.Net` conjuncts.

    KiCad tests clearance only between items on different nets, so the term
    is true for every pair a clearance rule is asked about; KiCad's own
    custom-rule examples carry it (`A.NetClass == 'HV' && A.Net != B.Net`).
    Left in, it is a two-item comparison the scoped channel does not admit,
    and the whole rule went NOT GRADED and unrouted. Only `&&` conjuncts are
    dropped; a term under `||` or `!` is kept, and so is the node itself when
    nothing else is left (an unconditioned rule is not this channel's)."""
    if not (isinstance(node, tuple) and node and node[0] == 'and'):
        return node
    kept = [c for c in (strip_distinct_nets(c) for c in node[1:])
            if c not in _DISTINCT_NETS]
    if not kept:
        return node
    out = kept[0]
    for k in kept[1:]:
        out = ('and', out, k)
    return out


def _coupled_graded_orders(text: str) -> frozenset:
    """The file positions of the rules check_drc's coupled-pair channel
    grades (#1293): parsed as `design_rules.parse_dru` parses them, and kept
    by check_drc's own test, `r.coupled and not r.unsupported` -- so a rule
    with a (severity ignore) or a non-copper (layer ...) clause is not
    one, whatever its condition says."""
    try:
        from design_rules import parse_dru
        return frozenset(r.order for r in parse_dru(text)[0]
                         if r.coupled and not r.unsupported)
    except Exception:                                            # noqa: BLE001
        return frozenset()


def _no_copper_rule_orders(text: str) -> frozenset:
    """The file positions of the rules `design_rules.parse_dru` reads as
    binding no copper: a (layer ...) clause naming a non-copper layer on a rule
    of the kinds KiCad tests it for (`design_rules.binds_no_copper`), and a
    condition it reads. Any other rule on a non-copper layer is not one."""
    try:
        from design_rules import parse_dru, NON_COPPER_LAYERS
        return frozenset(r.order for r in parse_dru(text)[0]
                         if r.layer_clause in NON_COPPER_LAYERS and not r.unsupported)
    except Exception:                                            # noqa: BLE001
        return frozenset()


def _condition_is_scoped(src: str) -> bool:
    """Does a condition string parse into the scoped channel's subset, and
    stay out of the track channel's and the coupled rules'? A "keep pairs
    apart" condition (#1897) is read without its coupled term."""
    try:
        from design_rules import parse_condition, _coupled_terms
        node = parse_condition(src)
    except Exception:                                            # noqa: BLE001
        return False
    terms = _coupled_terms(node)
    if terms == (False, True):
        node = strip_keep_apart(node)
    elif terms != (False, False):
        return False
    node = strip_distinct_nets(node)
    return (node is not None and _scoped_node_ok(node)
            and _parse_track_condition(src) is None)


def _copper_layer_clause(clause) -> bool:
    """A `(layer ...)` clause naming copper: one layer, outer, inner or all."""
    return isinstance(clause, str) and (clause in ('outer', 'inner', '*.Cu', '*')
                                        or clause.endswith('.Cu'))


def is_scoped_clearance_rule(rule) -> bool:
    """A `design_rules.Rule` the scoped channel honours (#1491), on every
    layer or, with a copper `(layer ...)` clause, on the layers it names
    (#1897)."""
    spec = rule.constraints.get('clearance') or {}
    # #1897: a "keep pairs apart" rule is read without its coupled term, and
    # binds every pair that reads so except a pair's own partner
    cond = (strip_keep_apart(rule.condition) if rule.keep_apart is True
            else rule.condition)
    cond = strip_distinct_nets(cond)
    return ('min' in spec and not rule.unsupported and rule.coupled is False
            and rule.keep_apart in (False, True)
            and (rule.layer_clause is None or _copper_layer_clause(rule.layer_clause))
            and cond is not None and _scoped_node_ok(cond)
            and _parse_track_condition(rule.condition_src or '') is None)


def board_has_scoped_clearance_rules(board_path: str) -> bool:
    """Does the sibling ``<board>.kicad_dru`` carry a rule the scoped channel
    honours (#1491)? For an engine that installs the channel per parse only
    when the board has something to install (the oracle, #1602)."""
    dru = os.path.splitext(board_path)[0] + ".kicad_dru" if board_path else ""
    if not dru or not os.path.isfile(dru):
        return False
    try:
        from design_rules import parse_dru
        return any(is_scoped_clearance_rule(r)
                   for r in parse_dru(open(dru, encoding="utf-8").read())[0])
    except Exception:                                            # noqa: BLE001
        return False


class ScopedClearanceRules:
    """The board's class/type-scoped clearance rules (#1491), resolved
    pair-exact through `design_rules._rule_matches` (A/B commutative, the last
    matching rule wins) against items built by the board's `DesignRules` (its
    own class memberships). ``pair_value`` answers KiCad's value -- no fab
    floor; the router's install pins it.

    KiCad's last matching rule wins across the two channels too: a layer
    rule (#498) replaces a scoped rule's value on its layer only when it comes
    LATER in the file, and a scoped rule later than a layer's rule replaces
    that rule for the pairs it binds. ``layer_orders`` is the layer channel's
    record of where each layer's value comes from, and ``resolve_pair`` the
    one place the two are ordered, for the grader and the router alike."""

    def __init__(self, dr, rules, layer_orders: Optional[Dict[str, int]] = None):
        self.dr = dr
        self.rules = list(rules)
        self.layer_orders = dict(layer_orders or {})
        self._memo: Dict[tuple, Optional[Tuple[float, str, int]]] = {}
        self._after: Dict[tuple, tuple] = {}
        # #1528: the sets of NetName literals the rules read a name by. A net's
        # signature carries the ones that hold its name, so the nets no rule
        # names, and those every rule lists together, share one memo entry per
        # class.
        sets: set = set()
        for r in self.rules:
            _netname_sets(r.condition, sets)
        self._name_sets = tuple(sorted(tuple(sorted(x)) for x in sets))
        self._name_sig: Dict[int, tuple] = {}
        # #1897: the copper layers a rule with a (layer ...) clause names.
        # Such a rule binds nothing when asked without a layer (`pair_value`),
        # and joins the pair's layer map in `resolve_pair_with_rule`.
        self.layered_layers = frozenset(
            l for r in self.rules if r.layer_clause is not None
            for l in (r.layers_for(dr.copper_layers) or ()))
        self._layer_pair_memo: Dict[tuple, Optional[Tuple[float, str, int]]] = {}
        self._ruled_memo: Dict[tuple, tuple] = {}
        self._asked_memo: Dict[tuple, tuple] = {}
        # #1897: the "keep pairs apart" rules, read without their coupled term
        self._apart = {id(r): name_terms_joined(strip_distinct_nets(strip_keep_apart(r.condition)))
                       for r in self.rules if r.keep_apart}
        # the condition each rule is read by, without `A.Net != B.Net`
        self._cond = {id(r): name_terms_joined(strip_distinct_nets(r.condition))
                      for r in self.rules}
        self._partner_memo: Dict[tuple, bool] = {}
        self._open_vias, self._raised = None, {}

    def hold_open_vias(self, asked, board_info) -> None:
        """No rule of the file: what the openings of vias ask where the board
        leaves them open (`mask_openings.OpenVias`, ``asked``): a via and any
        track or graphic of another net keep it on those layers, whatever the
        classes and the rules let them. Not while the openings are lifted for
        a gap's last question (``board_info``.mask_keepouts)."""
        self._open_vias = (asked, board_info)
        self.layered_layers = self.layered_layers | frozenset(asked.layers)

    @property
    def open_vias(self):
        """What open vias ask now, or None."""
        if self._open_vias is None or getattr(self._open_vias[1], 'mask_keepouts', None) is False:
            return None
        return self._open_vias[0]

    def _raise_for_open_vias(self, value, layer_map, type_a, type_b, stamp):
        """The layer map with what an open via of the pair asks (a pad has a
        region of its own, net_keepouts.derive_mask_openings). A ``stamp``
        stands for a track or a via alike: two vias keep in it what a via and
        a track do, and the rest is `GridRouteConfig.via_hole_extra`'s."""
        asked = self.open_vias
        if asked is None or 'via' not in (type_a, type_b) or 'pad' in (type_a, type_b):
            return layer_map
        mm = asked.via if type_a == type_b and not stamp else asked.track
        hit = self._raised.get((id(layer_map), value, mm))
        if hit is None or hit[0] is not layer_map:
            out = RuledLayers(layer_map)
            for layer in asked.layers:
                if mm > out.get(layer, value):
                    out[layer] = mm
                    out.names[layer] = 'open vias'
            # (the entry holds the map it was built from, so its id cannot be reused)
            hit = self._raised[id(layer_map), value, mm] = (layer_map, out)
        return hit[1]

    @classmethod
    def for_board(cls, pcb_data, board_path: Optional[str] = None,
                  copper_layers=None) -> Optional['ScopedClearanceRules']:
        """None without a .kicad_dru or a rule in the subset."""
        path = board_path or getattr(pcb_data, 'source_path', '') or ''
        dru = os.path.splitext(path)[0] + '.kicad_dru' if path else ''
        if not dru or not os.path.isfile(dru):
            return None
        from design_rules import DesignRules
        dr = DesignRules.from_project(pcb_data, path, copper_layers=copper_layers)
        sel = [r for r in dr.rules if is_scoped_clearance_rule(r)]
        if not sel:
            return None
        board_cu = list(getattr(getattr(pcb_data, 'board_info', None),
                                'copper_layers', None) or copper_layers or [])
        try:
            text = open(dru, encoding='utf-8').read()
            orders = _parse_dru_full(text, board_cu)[4]
        except OSError:
            orders = {}
        return cls(dr, sel, orders)

    def rebind(self, pcb_data, copper_layers=None) -> 'ScopedClearanceRules':
        """These rules for ``pcb_data`` (#1602): a PARENT run's resolved rules
        handed to a nested sub-run. Itself when the board's nets carry the
        same ids (the GUI's sub-runs share the board; a re-parse of the
        written output usually agrees), else rebuilt by NAME from the files
        the parent read (``dr.source``) -- the memberships are keyed by net
        id, and a re-parse may number the nets differently."""
        names = {nid: n.name for nid, n in (getattr(pcb_data, 'nets', None) or {}).items()
                 if getattr(n, 'name', None)}
        if pcb_data is None or names == self.dr.net_names:
            return self
        try:
            again = ScopedClearanceRules.for_board(pcb_data, self.dr.source or None,
                                                   copper_layers=copper_layers)
        except Exception:                                        # noqa: BLE001
            again = None
        return again if again is not None else self

    @property
    def names(self) -> List[str]:
        return [r.name for r in self.rules]

    def net_signature(self, net_id: int):
        """What a net is to these rules: two nets with one signature get the
        same answer from `pair_value` against any item (its memo key). A
        caller pricing many pairs keys its own memo on it (#1575)."""
        return self._sig(net_id)

    def _item(self, net_id: int, type: str, pad_type: Optional[str] = None,
              groups=frozenset()):
        """The rule item of an item of `net_id` and `type`: a pad's `pad_type`,
        a track's or a via's KiCad `groups` (what memberOfGroup() reads)."""
        facts = {'pad_type': pad_type} if pad_type else {}
        if groups and type in _GROUPED_TYPES:
            facts['groups'] = frozenset(groups)
        return self.dr.item_for_net(int(net_id or 0), type, **facts)

    def _sig(self, net_id: int):
        nid = int(net_id or 0)
        names = ()
        if self._name_sets:
            names = self._name_sig.get(nid)
            if names is None:
                from design_rules import netname_matches
                name = self.dr.net_names.get(nid, '')
                hits = ((i, any(netname_matches(name, lit) for lit in lits),
                         any(netname_matches(name, lit, False) for lit in lits))
                        for i, lits in enumerate(self._name_sets))
                names = self._name_sig[nid] = tuple(h for h in hits if h[1] or h[2])
        return (self.dr.memberships.get(nid, frozenset()), self.dr.effective_class(nid),
                names)

    def partners(self, net_a: int, net_b: int) -> bool:
        """Are the two nets one diff pair's P and N (KiCad's MatchDpSuffix)?"""
        if not self._apart:
            return False
        key = (int(net_a or 0), int(net_b or 0))
        got = self._partner_memo.get(key)
        if got is None:
            from design_rules import match_dp_suffix
            na = self.dr.net_names.get(key[0], '')
            nb = self.dr.net_names.get(key[1], '')
            got = self._partner_memo[key] = bool(
                na and nb and na != nb and match_dp_suffix(na)[1] == nb)
        return got

    def _binds(self, r, a, b, layer, exempt: bool) -> bool:
        """Does rule `r` bind the two items on `layer`? A "keep pairs apart"
        rule binds what its condition reads without the coupled term, except
        a pair's own partner (`exempt`)."""
        from design_rules import _rule_matches
        ctx = ('clearance', frozenset())
        if r.keep_apart:
            return (not exempt and _rule_matches(r, a, b, layer, self.dr.copper_layers,
                                                 ctx, condition=self._apart[id(r)]))
        return _rule_matches(r, a, b, layer, self.dr.copper_layers, ctx,
                             condition=self._cond.get(id(r)))

    def pair_value(self, net_a: int, type_a: str, net_b: int, type_b: str,
                   pad_type_a: Optional[str] = None, pad_type_b: Optional[str] = None,
                   stamp: bool = False, *, groups_a=frozenset(), groups_b=frozenset()
                   ) -> Optional[Tuple[float, str, int]]:
        """(the clearance, the rule's name, its file position) the last
        matching scoped rule sets for an item of `net_a` / `type_a` against
        one of `net_b` / `type_b`, or None when no scoped rule binds the
        pair. ``stamp``: the answer for a shared obstacle stamp, where
        `net_a` stands for a group of routed nets -- a "keep pairs apart"
        rule then exempts no partner (the stamp serves the nets that are
        not). ``groups_a`` / ``groups_b``: the KiCad groups of a track or a
        via (`PCBData.copper_groups`), which a rule's memberOfGroup() reads."""
        if BARE_HOLE in (pad_type_a, pad_type_b):
            return None
        exempt = not stamp and self.partners(net_a, net_b)
        key = (self._sig(net_a), type_a, pad_type_a, self._sig(net_b), type_b,
               pad_type_b, exempt, groups_a, groups_b)
        if key in self._memo:
            return self._memo[key]
        a = self._item(net_a, type_a, pad_type_a, groups_a)
        b = self._item(net_b, type_b, pad_type_b, groups_b)
        got = None
        for r in self.rules:
            if self._binds(r, a, b, None, exempt):
                got = (float(r.constraints['clearance']['min']), r.name, r.order)
        self._memo[key] = got
        return got

    def layer_pair_value(self, net_a: int, type_a: str, net_b: int, type_b: str,
                         pad_type_a: Optional[str], pad_type_b: Optional[str],
                         layer: str, stamp: bool = False, *, groups_a=frozenset(),
                         groups_b=frozenset()) -> Optional[Tuple[float, str, int]]:
        """`pair_value` among the rules with a `(layer ...)` clause that
        names `layer` (#1897): the last one binding the pair there, or None."""
        if layer not in self.layered_layers or BARE_HOLE in (pad_type_a, pad_type_b):
            return None
        exempt = not stamp and self.partners(net_a, net_b)
        key = (self._sig(net_a), type_a, pad_type_a, self._sig(net_b), type_b,
               pad_type_b, layer, exempt, groups_a, groups_b)
        if key in self._layer_pair_memo:
            return self._layer_pair_memo[key]
        a = self._item(net_a, type_a, pad_type_a, groups_a)
        b = self._item(net_b, type_b, pad_type_b, groups_b)
        got = None
        for r in self.rules:
            if r.layer_clause is not None and self._binds(r, a, b, layer, exempt):
                got = (float(r.constraints['clearance']['min']), r.name, r.order)
        self._layer_pair_memo[key] = got
        return got

    def layer_rules_after(self, layer_map: Dict[str, float], order: int
                          ) -> Dict[str, float]:
        """The entries of a layer map whose rule comes after file position
        `order`: the layer rules that still replace a scoped rule's value."""
        if not layer_map:
            return layer_map
        key = (id(layer_map), order)
        got = self._after.get(key)
        if got is None or got[0] is not layer_map:
            # the entry holds the map itself, so its id cannot be reused
            got = (layer_map, {l: v for l, v in layer_map.items()
                               if self.layer_orders.get(l, -1) > order})
            self._after[key] = got
        return got[1]

    def resolve_pair(self, net_a: int, type_a: str, net_b: int, type_b: str,
                     pad_type_a: Optional[str], pad_type_b: Optional[str],
                     class_value: float, layer_map: Dict[str, float],
                     floor: float = 0.0, stamp: bool = False, *, groups_a=frozenset(),
                     groups_b=frozenset()) -> Tuple[float, Dict[str, float]]:
        """KiCad's order between this channel and the layer channel for one
        pair of items: `(value before the layer rules, the layer rules that
        still replace it)`. With no scoped rule binding the pair that is the
        class value and the whole map; with one, the rule's value (pinned up
        to `floor`) and only the layer rules later in the file. Finish with
        `apply_layer_rules`."""
        return self.resolve_pair_with_rule(net_a, type_a, net_b, type_b,
                                           pad_type_a, pad_type_b, class_value,
                                           layer_map, floor, stamp, groups_a=groups_a,
                                           groups_b=groups_b)[:2]

    def asked_of(self, own: int, own_type: str, other: int, other_type: str, pad_type: Optional[str], layer: Optional[str], layer_map: Dict[str, float],
                 floor: float) -> Optional[Tuple[float, int]]:
        """(the clearance, no less than FLOOR, the rule's file position) that the last of these rules asks of a track or a via of the net OWN against an item of
        another net, on LAYER; None where none binds the two, or where a rule of LAYER_MAP comes after it there. Kept for each pair of nets: a pass that moves
        tracks asks it for every item near every track it tries"""
        key = own, own_type, other, other_type, pad_type, layer, floor, id(layer_map), self.open_vias
        kept = self._asked_memo.get(key)
        if kept is None or kept[0] is not layer_map:        # (it holds the map, so that no other gets its id)
            kept = self._asked_memo[key] = layer_map, self._asked_of(own, own_type, other, other_type, pad_type, layer, layer_map, floor)
        return kept[1]

    def _asked_of(self, own, own_type, other, other_type, pad_type, layer, layer_map, floor):
        if layer is not None and layer in self.layered_layers:
            # #1897: a scoped rule whose (layer ...) clause names this layer,
            # where it is the pair's last match there
            lv = self.layer_pair_value(own, own_type, other, other_type, None, pad_type, layer)
            if lv is not None and layer in getattr(self.resolve_pair(own, own_type, other, other_type, None, pad_type, 0.0, layer_map, floor)[1], 'names', ()):
                return max(lv[0], floor), lv[2]
        got = self.pair_value(own, own_type, other, other_type, None, pad_type)
        if got is None or layer is not None and layer in self.layer_rules_after(layer_map, got[2]):
            return None
        return max(got[0], floor), got[2]

    def resolve_pair_with_rule(self, net_a: int, type_a: str, net_b: int, type_b: str,
                               pad_type_a: Optional[str], pad_type_b: Optional[str],
                               class_value: float, layer_map: Dict[str, float],
                               floor: float = 0.0, stamp: bool = False, *,
                               groups_a=frozenset(), groups_b=frozenset()
                               ) -> Tuple[float, Dict[str, float], Optional[str]]:
        """`resolve_pair`, plus the name of the scoped rule that set the
        value (None when none binds the pair) -- for a grader that names the
        source of a requirement (check_drc.PairRuleChannels, #1575)."""
        got = self.pair_value(net_a, type_a, net_b, type_b, pad_type_a, pad_type_b,
                              stamp, groups_a=groups_a, groups_b=groups_b)
        if got is None:
            value, lm, name, order = class_value, layer_map, None, -1
        else:
            value, lm, name, order = (max(got[0], floor),
                                      self.layer_rules_after(layer_map, got[2]),
                                      got[1], got[2])
        if not self.layered_layers:
            return value, lm, name
        # #1897: a scoped rule with a (layer ...) clause is one more entry of
        # the pair's layer map, where it is the last match on that layer: after
        # the scoped rule with no clause, and after the layer's own rule.
        key = (self._sig(net_a), type_a, pad_type_a, self._sig(net_b), type_b,
               pad_type_b, id(lm), floor,
               not stamp and self.partners(net_a, net_b), groups_a, groups_b)
        hit = self._ruled_memo.get(key)
        if hit is None or hit[0] is not lm:
            ruled = None
            for layer in self.layered_layers:
                lv = self.layer_pair_value(net_a, type_a, net_b, type_b,
                                           pad_type_a, pad_type_b, layer, stamp,
                                           groups_a=groups_a, groups_b=groups_b)
                if lv is None or lv[2] < order:
                    continue
                if layer in lm and self.layer_orders.get(layer, -1) > lv[2]:
                    continue
                if ruled is None:
                    ruled = RuledLayers(lm)
                ruled[layer] = max(lv[0], floor)
                ruled.names[layer] = lv[1]
            # the entry holds the map it was built from, so its id cannot be reused
            hit = self._ruled_memo[key] = (lm, lm if ruled is None else ruled)
        return value, self._raise_for_open_vias(value, hit[1], type_a, type_b, stamp), name


class RuledLayers(dict):
    """A pair's layer map with the scoped rules that set an entry (#1897):
    `names` maps a layer to the rule whose `(layer ...)` clause put it there."""

    def __init__(self, base=()):
        super().__init__(base)
        self.names: Dict[str, str] = dict(getattr(base, 'names', None) or {})


def apply_layer_rules(value: float, layer_map: Dict[str, float], *,
                      layer: Optional[str] = None, stack: bool = False,
                      pad_layers=None) -> float:
    """The layer channel's REPLACE step (#498) over the rules `resolve_pair`
    left standing: on `layer`; over the whole stack (`stack`, via barrels:
    the max, as `GridRouteConfig.stack_clearance`); over two pads' shared
    copper (`pad_layers` = (layers_a, layers_b or None), as
    `check_drc.pads_shared_layer_clearance`); else `value` unchanged."""
    if not layer_map:
        return value
    if layer is not None:
        v = layer_map.get(layer)
        return value if v is None else v
    if stack:
        return max([value] + list(layer_map.values()))
    if pad_layers is not None:
        from check_drc import pads_shared_layer_clearance
        return pads_shared_layer_clearance(value, layer_map, *pad_layers)
    return value


#: the layer map of a config with no layer rule: ONE object, never mutated,
#: so a memo keyed on a layer map's identity hits on such a board as well
_NO_LAYER_RULES: Dict[str, float] = {}

#: the item types a routed net lays (tracks and vias), and the obstacle types
#: a track / via stamp stands for
_ROUTED_TYPES = ('track', 'via')

#: #1931: the obstacle key of a footprint's (or the board's) copper GRAPHIC,
#: passed where a stamp takes a pad type. KiCad types that copper `Graphic`,
#: never `Track`: measured on kicad-cli 10.0.6, a rule on `B.Type == 'Graphic'`
#: binds a net tie's filled bridge and a stroked fp_line alike, and one on
#: `B.Type == 'Track'` binds neither. No pad type is spelled so.
GRAPHIC_OBSTACLE = 'graphic'

#: #2304: the kind of an unplated hole with no copper round it, passed where a
#: clearance rule asks a pad's type. KiCad grades such a hole by the hole
#: clearance alone, so no clearance rule binds it.
BARE_HOLE = 'bare hole'


def pad_kind(pad) -> str:
    """What ``pad`` is to a clearance rule: its KiCad pad type, or BARE_HOLE"""
    from kicad_parser import pad_is_bare_hole
    return BARE_HOLE if pad_is_bare_hole(pad) else getattr(pad, 'pad_type', None) or 'smd'


def _obstacle_types(pad_type: Optional[str]) -> tuple:
    """The item types an obstacle stamp stands for: a track or via (None),
    a graphic (`GRAPHIC_OBSTACLE`), else a pad of that pad type."""
    if pad_type is None:
        return _ROUTED_TYPES
    return ('graphic',) if pad_type == GRAPHIC_OBSTACLE else ('pad',)


class KindClearance(float):
    """What an obstacle track or via keeps from a routed net's copper where the
    rules ask more of a via than of a track (#865: `A.isPlated() && B.Type ==
    'track'`): the most of it, and in ``tt`` what two TRACKS keep, which
    `GridRouteConfig.track_obstacle_clearance` reads for a track's cells. As
    one number it held two tracks as far apart as a via and a track."""

    __slots__ = ('tt',)

    def __new__(cls, value: float, tt: float):
        own = super().__new__(cls, value)
        own.tt = tt
        return own

    def __getnewargs__(self):
        return float(self), self.tt


def _of_kinds(value: float, tt: Optional[float]) -> float:
    return value if tt is None or tt >= value else KindClearance(value, tt)


class ScopedClearanceInstall:
    """A call's scoped-channel stamps (#1491): for an obstacle net (and pad
    type), the requirement of every routed net group against it -- a rule's
    value where one binds (pinned up to the fab floor), else the class value
    `GridRouteConfig.obstacle_clearance` already prices -- maxed over the
    routed set. ``stamp`` answers None for an obstacle no scoped rule binds
    against any routed net, so the caller keeps its own value unchanged."""

    def __init__(self, sc: ScopedClearanceRules, routed_net_ids, net_clearances,
                 fab_floor: Optional[float] = None):
        self.sc = sc
        self.fab_floor = fab_floor or 0.0
        groups: Dict[tuple, int] = {}
        nc = net_clearances or {}
        for nid in routed_net_ids or ():
            groups.setdefault((sc._sig(nid), nc.get(nid)), int(nid))
        self.reps = sorted(groups.values())
        self._memo: Dict[tuple, Optional[tuple]] = {}
        self._layer_memo: Dict[tuple, Optional[float]] = {}
        self._layered_memo: Dict[tuple, tuple] = {}
        #: relaxing rules a routed net held up: {(rule, obstacle key)}
        self._held = set()

    def _entry(self, net_id: int, pad_type: Optional[str], tracks: bool = False):
        key = (self.sc._sig(net_id), pad_type, tracks)
        if key in self._memo:
            return self._memo[key]
        types = ('track',) if tracks else _obstacle_types(pad_type)
        rule_max, unmatched, relaxers = None, [], []
        for r in self.reps:
            hit_all = True
            for rt in ('track',) if tracks else _ROUTED_TYPES:
                for t in types:
                    got = self.sc.pair_value(r, rt, net_id, t, None,
                                             pad_type if t == 'pad' else None,
                                             stamp=True)
                    if got is None:
                        hit_all = False
                        continue
                    v = max(got[0], self.fab_floor)
                    rule_max = v if rule_max is None else max(rule_max, v)
                    relaxers.append((got[1], v))
            if not hit_all:
                unmatched.append(r)
        e = None if rule_max is None else (rule_max, tuple(unmatched), tuple(relaxers))
        self._memo[key] = e
        return e

    def rule_value(self, net_id: int, pad_type: Optional[str] = None) -> Optional[float]:
        """The widest value a scoped rule sets for an item of `net_id` (a
        track or via, or a pad of `pad_type`) against a routed net, pinned
        up to the fab floor; None when no rule binds it."""
        e = self._entry(net_id, pad_type)
        return None if e is None else e[0]

    def stamp(self, net_id: int, pad_type: Optional[str], config) -> Optional[float]:
        e = self._entry(net_id, pad_type)
        if e is None:
            return None
        rule_max, unmatched, relaxers = e
        value = rule_max
        if unmatched:
            cp = self._class_value(net_id, unmatched, config)
            if cp > rule_max:
                for name, v in relaxers:
                    if v < cp:
                        self._held.add((name, (self.sc._sig(net_id), pad_type)))
            value = max(rule_max, cp)
        if pad_type is not None:
            return value
        # (a track or a via: what a track of it keeps from a routed track)
        t = self._entry(net_id, None, tracks=True)
        rule, unruled = (0.0, self.reps) if t is None else t[:2]
        return _of_kinds(value, max(rule, self._class_value(net_id, unruled, config) if unruled else 0.0))

    @staticmethod
    def _class_value(net_id: int, routed, config) -> float:
        """The class value the obstacle net and the nets ``routed`` keep."""
        clr = config.clearance
        nc = config.net_clearances or {}
        return max([clr, nc.get(int(net_id or 0), clr)] + [nc.get(r, clr) for r in routed])

    def stamps_never_hold(self, config) -> bool:
        """Whether no `stamp` of this install can record a held-up relaxing
        rule under `config`: every rule's value (pinned up to the fab floor)
        is at least the widest class value a stamp compares one with. A stamp
        then reads the install and writes only its memos, so two builds that
        stamp different obstacle sets leave it in the same state."""
        widest = max([config.clearance]
                     + list((config.net_clearances or {}).values()))
        return all(max(r.constraints['clearance']['min'], self.fab_floor) >= widest
                   for r in self.sc.rules)

    def fingerprint(self, config, keep) -> tuple:
        """What every stamp of this install depends on, by value: the rule
        set, the fab floor and the routed GROUPS (rule signature and class
        value of each representative) -- a stamp is a max over the groups and
        reads a representative through nothing else. Two installs with equal
        fingerprints stamp every obstacle alike. `keep` holds the rule set,
        compared by identity."""
        keep.append(self.sc)
        nc = config.net_clearances or {}
        return ('scoped', id(self.sc), self.fab_floor, self.sc.open_vias,
                tuple(sorted({(repr(self.sc._sig(r)), nc.get(r)) for r in self.reps},
                             key=repr)))

    @property
    def max_value(self) -> float:
        """The widest value any scoped rule can price a pair at."""
        return max([max(r.constraints['clearance']['min'], self.fab_floor) for r in self.sc.rules]
                   + ([self.sc.open_vias.via] if self.sc.open_vias else []) or [0.0])

    @property
    def held_up(self) -> Dict[str, int]:
        """{relaxing rule: obstacle groups another routed net held up}."""
        out: Dict[str, int] = {}
        for name, _k in self._held:
            out[name] = out.get(name, 0) + 1
        return out

    @property
    def layered_layers(self):
        """The copper layers a scoped rule with a (layer ...) clause names."""
        return self.sc.layered_layers

    def stamp_layered(self, net_id: int, pad_type: Optional[str], layer: str,
                      config) -> Optional[float]:
        """#1897: the stamp on `layer` for an obstacle a scoped rule with a
        `(layer ...)` clause binds there against a routed net: per routed
        group KiCad's last match among that rule, a scoped rule with no
        clause, the layer's own rule and the class value; maxed over the
        routed set. None when no such rule binds the obstacle on the layer, so
        the caller keeps the value it had."""
        if layer not in self.sc.layered_layers:
            return None
        clr = config.clearance
        nc = config.net_clearances or {}
        lmap = config.layer_clearances or _NO_LAYER_RULES
        key = (self.sc._sig(net_id), pad_type, layer, id(lmap), clr,
               nc.get(int(net_id or 0)), self.sc.open_vias is None)
        hit = self._layered_memo.get(key)
        if hit is not None and hit[0] is lmap:
            return hit[1]
        types = _obstacle_types(pad_type)
        bound, vals, tracks = False, [], []
        for r in self.reps:
            cp = max(clr, nc.get(int(net_id or 0), clr), nc.get(r, clr))
            for rt in _ROUTED_TYPES:
                for t in types:
                    base, lm = self.sc.resolve_pair(
                        r, rt, net_id, t, None, pad_type if t == 'pad' else None,
                        cp, lmap, self.fab_floor, stamp=True)
                    if layer in getattr(lm, 'names', ()):
                        bound = True
                    vals.append(apply_layer_rules(base, lm, layer=layer))
                    if rt == t == 'track':
                        tracks.append(vals[-1])
        out = _of_kinds(max(vals), max(tracks, default=None)) if bound and vals else None
        self._layered_memo[key] = (lmap, out)
        return out

    def stamp_on_layer(self, net_id: int, pad_type: Optional[str], layer: str,
                       layer_value: float) -> Optional[float]:
        """The stamp on a layer the layer channel rules at `layer_value`: a
        scoped rule LATER in the file than that layer's rule replaces it for
        the routed nets it binds (KiCad's last match), the rest keep the layer
        value; maxed over the routed set. None when no scoped rule binding
        this obstacle comes after the layer's rule, so the layer value stands
        as before."""
        key = (self.sc._sig(net_id), pad_type, layer, layer_value)
        if key in self._layer_memo:
            return self._layer_memo[key]
        lo = self.sc.layer_orders.get(layer, -1)
        types = _obstacle_types(pad_type)
        later, vals, tracks = False, [], []
        for r in self.reps:
            for rt in _ROUTED_TYPES:
                for t in types:
                    got = self.sc.pair_value(r, rt, net_id, t, None,
                                             pad_type if t == 'pad' else None,
                                             stamp=True)
                    if got is not None and got[2] > lo:
                        later = True
                        vals.append(max(got[0], self.fab_floor))
                    else:
                        vals.append(layer_value)
                    if rt == t == 'track':
                        tracks.append(vals[-1])
        out = _of_kinds(max(vals), max(tracks, default=None)) if later else None
        self._layer_memo[key] = out
        return out

    def pair(self, net_a: int, net_b: int, types_a, types_b, class_value: float,
             layer_map: Optional[Dict[str, float]] = None, *,
             layer: Optional[str] = None, stack: bool = False, pad_layers=None
             ) -> float:
        """The verdict side (#1136): KiCad's clearance between two SPECIFIC
        nets, maxed over the item types each may be (a type, or `('pad',
        pad_type)`): per combination `resolve_pair` (a binding scoped rule
        replaces `class_value`, pinned up to the fab floor) and then the layer
        rules later in the file (`apply_layer_rules` on `layer`, the stack or
        `pad_layers`)."""
        best = None
        for ta in types_a:
            for tb in types_b:
                ka, pta = (ta if isinstance(ta, tuple) else (ta, None))
                kb, ptb = (tb if isinstance(tb, tuple) else (tb, None))
                base, lm = self.sc.resolve_pair(net_a, ka, net_b, kb, pta, ptb,
                                                class_value, layer_map or {},
                                                self.fab_floor)
                v = apply_layer_rules(base, lm, layer=layer, stack=stack,
                                      pad_layers=pad_layers)
                best = v if best is None else max(best, v)
        return class_value if best is None else best


def install_scoped_clearances(config, input_file, pcb_data, routed_net_ids=None,
                              given=None):
    """Install the scoped channel on ``config`` for this call's routed set
    (#1491), engine-side like the layer and track channels -- no flag, no GUI
    control. ``config.scoped_clearance`` is None on a board with no rule in
    the subset, and every stamp is then exactly what it was.

    ``given`` (#1602): the ScopedClearanceRules a PARENT run resolved, which
    a nested sub-run (a reconciliation lap, the plane finalize and its
    reconnects) is handed as it is handed the layer map: it wins over the
    auto-read, re-bound to this call's board, because the sub-run reads the
    output file, whose .kicad_dru is the parent's carry and not its source."""
    config.scoped_clearance = None
    if pcb_data is None:
        return
    copper = list(getattr(getattr(pcb_data, 'board_info', None),
                          'copper_layers', None) or []) or None
    try:
        sc = (given.rebind(pcb_data, copper_layers=copper) if given is not None
              else ScopedClearanceRules.for_board(pcb_data, input_file or None,
                                                  copper_layers=copper))
    except Exception as e:                                       # noqa: BLE001
        print(f"  .kicad_dru: class/type-scoped clearance rules not read ({e})")
        return
    from mask_openings import open_vias
    asked = open_vias(pcb_data) if getattr(pcb_data, 'board_info', None) is not None else None
    if asked is not None:
        if sc is None:
            from design_rules import DesignRules
            sc = ScopedClearanceRules(DesignRules.from_project(
                pcb_data, input_file or getattr(pcb_data, 'source_path', '') or None, copper_layers=copper), [])
        # (a parent's own stays the parent's: it is lifted by the board it is bound to)
        sc = copy.copy(sc)
        sc.hold_open_vias(asked, pcb_data.board_info)
    if sc is None:
        return
    try:
        # #1630: a rule's value floors at the board minimum, never at the
        # Default class #1262 floors the clearance base at.
        from fab_tiers import rule_fab_floors
        floor = rule_fab_floors(len(getattr(pcb_data.board_info, 'copper_layers', None)
                                    or []) or 2).get('clearance')
    except Exception:                                            # noqa: BLE001
        floor = None
    nets = [nid for nid, n in pcb_data.nets.items() if getattr(n, 'name', None)]
    config.scoped_clearance = ScopedClearanceInstall(
        sc, routed_net_ids if routed_net_ids is not None else nets,
        getattr(config, 'net_clearances', None), floor)
    path = os.path.abspath(sc.dr.source or input_file
                           or getattr(pcb_data, 'source_path', '') or '')
    _key = (path, tuple((r.name, r.condition_src,
                         r.constraints['clearance']['min']) for r in sc.rules))
    if rules_said.once(_SCOPED_ANNOUNCED, _key):
        for r in sc.rules:
            print(f"Class/type-scoped clearance rule from the board's .kicad_dru "
                  f"(#1491): '{r.name}' {r.constraints['clearance']['min']:g}mm "
                  f"when {r.condition_src!r}"
                  f"{f' on {r.layer_clause}' if r.layer_clause else ''}"
                  f" -- replaces the class value; "
                  f"a relaxing one only as far as every routed net allows")


#: The obstacle item kinds a route-group requirement row is taken against:
#: what a routed track or via meets on the board.
_GROUP_OBSTACLES = (('track', None), ('via', None), ('pad', 'smd'),
                    ('pad', 'thru_hole'), (GRAPHIC_OBSTACLE, None))


def scoped_route_groups(pcb_data, board_path: Optional[str] = None,
                        net_ids=None) -> List[dict]:
    """The nets of a routing call that a class/type-scoped .kicad_dru
    clearance rule (#1491) needs routed in SEPARATE route.py steps, or []
    when one step serves them all.

    A routing call stamps each obstacle ONCE, at the widest clearance any
    routed net needs against it (`ScopedClearanceInstall`: "maxed over the
    routed set"). A rule that keeps two groups of nets apart -- "fast lines
    keep 1 mm from the comparator inputs" -- then reaches every net the call
    routes: in one `--nets '*'` call every fast pad is stamped at 1 mm because
    the comparator inputs are routed too, and that 1 mm walls in the fast
    nets beside it, which need only the class clearance from each other
    (shift registers whose inputs and outputs alternate on a 0.65 mm pitch:
    every pin boxed in). Nothing is wrong with the rule; the call mixes nets
    that need different clearances against the same copper.

    Each routed net's REQUIREMENT ROW is what the scoped rules ask of its
    tracks and vias against every kind of item of every net on the board
    (None where no rule binds). Nets with one row are priced exactly by one
    call; a call whose nets have different rows over-prices some of them.
    Returns one group per distinct row when there is more than one and a
    rule binds at least one: ``{'nets': [net ids], 'names': [...], 'rules':
    [rule names binding the group], 'bound': bool}``, the groups a rule binds
    first (fewest nets first), the nets no rule binds last. ``net_ids``: the
    call's nets (default every named net)."""
    sc = ScopedClearanceRules.for_board(pcb_data, board_path)
    if sc is None:
        return []
    names = {int(nid): n.name for nid, n in (getattr(pcb_data, 'nets', None) or {}).items()
             if nid and getattr(n, 'name', None)}
    routed = sorted(int(n) for n in (net_ids if net_ids is not None else names)
                    if int(n or 0) in names)
    if not routed:
        return []
    reps = {}
    for nid in sorted(names):
        reps.setdefault(sc.net_signature(nid), nid)
    columns = sorted(reps.values())
    rows, rules_of = {}, {}

    def row(nid):
        sig = sc.net_signature(nid)
        if sig in rows:
            return rows[sig]
        out, bound_by = [], set()
        for j in columns:
            best = None
            for rt in _ROUTED_TYPES:
                for ot, pt in _GROUP_OBSTACLES:
                    got = sc.pair_value(nid, rt, j, ot, None, pt, stamp=True)
                    if got is not None:
                        best = got[0] if best is None else max(best, got[0])
                        bound_by.add(got[1])
            out.append(best)
        rows[sig] = tuple(out)
        rules_of[rows[sig]] = rules_of.get(rows[sig], set()) | bound_by
        return rows[sig]

    groups: Dict[tuple, List[int]] = {}
    for nid in routed:
        groups.setdefault(row(nid), []).append(nid)
    if len(groups) < 2:
        return []
    out = [{'nets': g, 'names': [names[n] for n in g],
            'rules': sorted(rules_of.get(r, ())),
            'bound': any(v is not None for v in r)}
           for r, g in groups.items()]
    if not any(g['bound'] for g in out):
        return []
    out.sort(key=lambda g: (not g['bound'], len(g['nets']), g['nets'][0]))
    return out


def route_groups_spanned(groups: List[dict], net_ids) -> List[int]:
    """The indices of `groups` (scoped_route_groups) a call routing
    `net_ids` takes nets from: two or more is a call the rule over-prices."""
    ids = {int(n) for n in net_ids or ()}
    return [i for i, g in enumerate(groups) if ids & set(g['nets'])]


def scoped_widening_nets(config, pcb_data, routed_net_ids, candidate_ids,
                         net_clearances=None) -> List[int]:
    """The `candidate_ids` that would raise a scoped stamp (#1491) if a call
    routing `routed_net_ids` routed them too.

    A pre-existing net the call may rip and re-route joins its routed set, and
    the stamps are maxed over that set. A net an EARLIER step routed in
    another route group (scoped_route_groups) would bring back the pricing the
    split took out: routing the fast nets after the comparator inputs, every
    fast pad was stamped at the inputs' 1 mm again because the inputs were rip
    candidates, and the shift registers' pins were walled in exactly as in one
    mixed call. A candidate whose rows add nothing (a net no rule binds, or
    one priced as the routed nets already are) is not returned.

    Compared stamp by stamp -- `ScopedClearanceInstall.stamp`, and
    `stamp_layered` on each layer a scoped rule names -- for every obstacle
    signature on the board and every item kind a track or via meets, between
    the install over `routed_net_ids` and the same install with the
    candidate's group added. Where no rule binds, the value is the class value
    the stamp itself falls back to."""
    inst = getattr(config, 'scoped_clearance', None)
    if inst is None or not candidate_ids:
        return []
    from types import SimpleNamespace
    sc, floor = inst.sc, inst.fab_floor
    nc = dict(net_clearances if net_clearances is not None
              else (getattr(config, 'net_clearances', None) or {}))
    clr = config.clearance
    view = SimpleNamespace(clearance=clr, net_clearances=nc,
                           layer_clearances=getattr(config, 'layer_clearances', None))
    base = ScopedClearanceInstall(sc, routed_net_ids, nc, floor)
    columns: Dict[tuple, int] = {}
    for nid in [0] + sorted(int(n) for n in (getattr(pcb_data, 'nets', None) or {})):
        columns.setdefault((sc._sig(nid), nc.get(nid)), nid)
    kinds = (None, 'smd', 'thru_hole', GRAPHIC_OBSTACLE)
    layers = [None] + sorted(sc.layered_layers or ())

    def value(x, j, pt, layer):
        s = x.stamp(j, pt, view)
        v = (max([clr, nc.get(j, clr)] + [nc.get(r, clr) for r in x.reps])
             if s is None else s)
        if layer is not None:
            sl = x.stamp_layered(j, pt, layer, view)
            if sl is not None:
                v = sl
        return v

    widens: Dict[tuple, bool] = {}
    out = []
    for c in candidate_ids:
        key = (sc._sig(c), nc.get(c))
        if key not in widens:
            trial = ScopedClearanceInstall(sc, list(base.reps) + [int(c)], nc, floor)
            widens[key] = any(value(trial, j, pt, L) > value(base, j, pt, L) + 1e-9
                              for j in columns.values() for pt in kinds for L in layers)
        if widens[key]:
            out.append(int(c))
    return out


def scoped_clearance_report(config) -> List[dict]:
    """What the scoped channel held back this call (#1491): one row per
    relaxing rule another routed net kept at its class value, for the run's
    JSON_SUMMARY.design_rules and console."""
    s = getattr(config, 'scoped_clearance', None)
    if s is None:
        return []
    return [{'rule': name, 'held_by_routed_nets': n,
             'why': ("routed nets the rule does not cover need more against the "
                     "same copper; route the rule's class in its own call")}
            for name, n in sorted(s.held_up.items())]


class PairRuleVerdicts:
    """KiCad's clearance between two SPECIFIC items, for an engine that
    prices its own pairs outside a routing call (the QFN and BGA fanouts,
    #1565): ``config.pair_clearance`` -- the base, the two nets' classes, a
    class/type-scoped rule (#1491) for the items' types, the layer rule --
    and then the track channel (#735) pair-exact through
    ``track_pair_clearance``, as check_drc grades a seg-seg pair. The
    config's own track map is a per-obstacle over-approximation for shared
    stamps; a verdict about two named nets does not need one.

    ``live`` is False on a board with neither a scoped nor a track rule; a
    caller then keeps the pricing it had."""

    def __init__(self, config, pcb_data, track_rules=None, memberships=None):
        self.cfg = config
        if track_rules is None:
            track_rules, memberships = board_track_rules(pcb_data)
        self.track_rules = list(track_rules or ())
        self.memberships = dict(memberships or {})
        self._names = ({nid: n.name for nid, n in (pcb_data.nets or {}).items()}
                       if self.track_rules and pcb_data is not None else {})
        self._memo: Dict[tuple, float] = {}

    @property
    def live(self) -> bool:
        return self.cfg.scoped_clearance is not None or bool(self.track_rules)

    def describe(self) -> str:
        """One console line naming what the verdicts hold ('' when not live)."""
        if not self.live:
            return ''
        sc = self.cfg.scoped_clearance
        parts = ([f"{len(sc.sc.rules)} class/type-scoped (#1491)"] if sc is not None and sc.sc.rules else []) \
            + ([f"{len(self.track_rules)} track-scoped (#735)"] if self.track_rules else [])
        return (f".kicad_dru: {' and '.join(parts)} clearance rule(s) held by "
                f"this escape (#1565)") if parts else ''

    def group_key(self, net_id: int):
        """Nets with one key are alike to every rule of either channel: the
        same classes, effective class and rule-named name literals (the
        scoped channel's signature) and the same track-rule memberships."""
        sc = self.cfg.scoped_clearance
        return (sc.sc._sig(net_id) if sc is not None else None,
                frozenset(self.memberships.get(net_id, ())) if self.track_rules else None)

    def rule_value(self, net_a: int, net_b: int) -> float:
        """The widest value a rule binding the two nets' tracks or vias sets
        (0.0 when none binds them)."""
        v = 0.0
        for kind in ('track', 'layer'):
            if self.binds(net_a, net_b, kind=kind):
                v = max(v, self(net_a, net_b, base=0.0, kind=kind))
        return v

    def obstacle_floors(self, routed_net_ids, net_ids) -> Dict[int, float]:
        """{net of `net_ids`: the widest value a rule sets between its tracks
        and vias and those of the routed nets}, for an engine that holds each
        OBSTACLE net at one value (a class map): the scoped channel's stamps
        (``ScopedClearanceInstall.rule_value``) and the track channel's
        (``effective_track_clearances``) for that routed set."""
        out: Dict[int, float] = {}
        sc = self.cfg.scoped_clearance
        routed = list(routed_net_ids or ())
        if sc is not None and routed:
            inst = ScopedClearanceInstall(sc.sc, routed, self.cfg.net_clearances,
                                          sc.fab_floor)
            for n in net_ids:
                v = inst.rule_value(n)
                if v is not None:
                    out[n] = v
        if self.track_rules and routed:
            for n, v in effective_track_clearances(self.track_rules, self.memberships,
                                                   net_ids, routed).items():
                if v > out.get(n, 0.0):
                    out[n] = v
        return out

    def binds(self, net_a: int, net_b: int, layer: Optional[str] = None, *,
              kind: str = 'layer', types=None) -> bool:
        """Does a scoped rule, or on a track pair a track rule, bind this
        pair of items? (Its value then holds whatever clearance the copper
        was laid at.)"""
        if net_a == net_b:
            return False
        sc = self.cfg.scoped_clearance
        if kind == 'track' and types is None:
            types = (('track',), ('track',))
        if sc is not None:
            ta, tb = (types if types is not None else
                      (('via',), ('via',)) if kind == 'stack' else
                      (('track', 'via'), ('track', 'via')))
            for a in ta:
                for b in tb:
                    ka, pa = a if isinstance(a, tuple) else (a, None)
                    kb, pb = b if isinstance(b, tuple) else (b, None)
                    if sc.sc.pair_value(net_a, ka, net_b, kb, pa, pb) is not None:
                        return True
        if kind == 'track' and self.track_rules:
            return track_pair_clearance(
                self.track_rules, self.memberships.get(net_a, ()),
                self.memberships.get(net_b, ()), 0.0,
                coupled=nets_coupled(self._names.get(net_a), self._names.get(net_b)),
                layer=layer)[1] is not None
        return False

    def max_value(self, base: float) -> float:
        """The widest value either channel can price a pair at (a reach)."""
        v = base
        if self.cfg.scoped_clearance is not None:
            v = max(v, self.cfg.scoped_clearance.max_value)
        return max([v] + [r.clearance_mm for r in self.track_rules])

    def __call__(self, net_a: int, net_b: int, layer: Optional[str] = None, *,
                 base: float, kind: str = 'layer', types=None) -> float:
        """`kind` 'layer' (the items meet on `layer`, or anywhere when None),
        'track' (two tracks on `layer`: the track channel applies) or 'stack'
        (two barrels); `types` as ``GridRouteConfig.pair_clearance``.
        Memoized: an escape asks the same pair millions of times."""
        key = (net_a, net_b, layer, base, kind, types)
        v = self._memo.get(key)
        if v is None:
            v = self._memo[key] = self._value(net_a, net_b, layer, base, kind, types)
        return v

    def _value(self, net_a, net_b, layer, base, kind, types):
        if kind == 'track' and types is None:
            types = (('track',), ('track',))
        v = self.cfg.pair_clearance(net_a, net_b, layer,
                                    kind='stack' if kind == 'stack' else 'layer',
                                    base=base, types=types)
        if kind == 'track' and self.track_rules and net_a != net_b:
            v = track_pair_clearance(
                self.track_rules, self.memberships.get(net_a, ()),
                self.memberships.get(net_b, ()), v,
                coupled=nets_coupled(self._names.get(net_a), self._names.get(net_b)),
                layer=layer)[0]
        return v


def install_pair_rule_channels(config, pcb_data, routed_net_ids) -> PairRuleVerdicts:
    """#1565: give a fanout's config the scoped and track channels the route
    steps install (``install_track_clearances``, which installs the scoped
    channel too: the obstacle map's stamps, for this call's routed set), after
    its layer map and net classes, quietly, and return the pair-exact verdicts
    for the pairs the engine prices itself. Every value is unchanged on a
    board with no such rule."""
    with rules_said.quietly():
        install_track_clearances(config, None, None, pcb_data,
                                 routed_net_ids=list(routed_net_ids or ()) or None)
    return PairRuleVerdicts(config, pcb_data)


_SCOPED_ANNOUNCED = set()  # (board path, rules) already printed (rules_said.once)

_ANNOUNCED = set()  # (board path, map items) already printed (rules_said.once)


def _install_rules(config, input_file, pcb_data, net_keepouts=False):
    """#530: attach the full DesignRules table as ``config.rules`` at the same
    chokepoint every engine already passes through for the layer map. It
    reports what the step holds of them where that is this read's to do
    (`rules_said`); the legacy channels below keep deciding the copper until
    each consumer is migrated. No failure is raised into an engine."""
    if pcb_data is None:
        return
    try:
        from design_rules import install_design_rules
        from fab_tiers import rule_fab_floors
        copper = list(getattr(getattr(pcb_data, 'board_info', None),
                              'copper_layers', None) or getattr(config, 'layers', []) or [])
        fab = None
        try:
            # #1630: the floor a rule- or class-set value is raised to
            fab = rule_fab_floors(len(copper) or 2)
        except Exception:                                       # noqa: BLE001
            fab = None
        install_design_rules(config, input_file, pcb_data, fab_floor=fab,
                             net_keepouts=net_keepouts)
    except Exception as e:                                      # noqa: BLE001
        print(f"  WARNING: design rules not installed ({e})")


def _install_area_clearance(config, pcb_data) -> None:
    """#1843: the clearance rules scoped by a rule area, read off
    ``config.rules`` at the chokepoint that installs it."""
    if pcb_data is None:
        return
    try:
        from area_clearance import install
        install(config, pcb_data)
    except Exception as e:                                      # noqa: BLE001
        print(f"  WARNING: area clearance rules not installed ({e})")


def board_layer_clearance_map(pcb_data) -> Dict[str, float]:
    """Fab-pinned #498 layer-clearance map for a PCBData, discovered via its
    ``source_path`` sibling .kicad_dru. Quiet ({} when there is none) -- for
    engines that consume the map outside a GridRouteConfig (fanout scalars)."""
    path = getattr(pcb_data, 'source_path', "") or ""
    if not path:
        return {}
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    if not copper:
        return {}
    try:
        from fab_tiers import fab_floors
        floor = fab_floors(len(copper)).get('clearance')
    except Exception:
        floor = None
    lmap, _ = read_board_layer_clearances(path, copper, fab_clearance_floor=floor)
    return lmap


def min_rule_clearance(board_path: str) -> Optional[float]:
    """Smallest honored .kicad_dru layer-rule clearance for ``board_path``'s
    project, or None (no dru / no layer clearance rules). The DRC-settings
    writeback caps ``rules.min_clearance`` at this: KiCad's board minimum is an
    ABSOLUTE floor that outranks custom rules, so leaving it above a RELAXING
    rule re-manufactures phantom violations on copper legally routed at the
    rule value. Uses a generous synthetic copper list -- for the minimum it
    only matters that every plausibly-referenced layer resolves.

    A coupled-pair rule (``AB.isCoupledDiffPair()``, #1293) counts too: KiCad
    grades a pair's gap at max(this minimum, its class diff_pair_gap), so a
    board minimum above the rule fails every pair built at the rule's value
    (measured on KiCad 10: 6 diff_pair_gap_out_of_range at 0.25, 0 at 0.15)."""
    copper = ["F.Cu", "B.Cu"] + [f"In{i}.Cu" for i in range(1, 31)]
    lmap, _ = read_board_layer_clearances(board_path, copper)
    vals = list(lmap.values())
    dru = os.path.splitext(board_path)[0] + ".kicad_dru" if board_path else ""
    if dru and os.path.isfile(dru):
        try:
            from design_rules import parse_dru
            with open(dru, encoding="utf-8") as fh:
                rules, _ = parse_dru(fh.read())
            vals += [r.constraints["clearance"]["min"] for r in rules
                     if r.coupled and not r.unsupported
                     and "min" in r.constraints.get("clearance", {})]
            # #1843: and a rule scoped by a rule area, which copper inside
            # the area is routed to
            vals += [r.constraints["clearance"]["min"] for r in rules
                     if r.area_scoped_condition is not None
                     and "min" in r.constraints.get("clearance", {})]
            # and a rule scoped by a part's courtyard, routed to the same way
            from design_rules import courtyard_pair_scope, courtyard_scope
            vals += [r.constraints["clearance"]["min"] for r in rules
                     if (courtyard_scope(r.courtyard_condition) or courtyard_pair_scope(r.courtyard_condition)) is not None
                     and "min" in r.constraints.get("clearance", {})]
        except Exception:                                       # noqa: BLE001
            pass
    return min(vals) if vals else None


def _record_board_copper(config, pcb_data) -> None:
    """Keep the board's copper list on `config` for
    `GridRouteConfig.pad_pair_clearance`; untouched without a board."""
    copper = list(getattr(getattr(pcb_data, 'board_info', None),
                          'copper_layers', None) or [])
    if copper:
        config.board_copper_layers = copper


def _read_layer_map(input_file, pcb_data, fallback_layers):
    """({layer: mm}, notes, copper) for the board: its sibling .kicad_dru
    expanded over the board's copper list (``fallback_layers`` without one)
    and pinned up to the fab tier's clearance floor."""
    copper = None
    if pcb_data is not None and getattr(pcb_data, 'board_info', None) is not None:
        copper = list(pcb_data.board_info.copper_layers or [])
    if not copper:
        copper = list(fallback_layers or [])
    try:
        from fab_tiers import fab_floors
        floor = fab_floors(len(copper)).get('clearance')
    except Exception:
        floor = None
    lmap, notes = read_board_layer_clearances(input_file or "", copper,
                                              fab_clearance_floor=floor)
    return lmap, notes, copper


def resolve_layer_clearances(layer_clearances, input_file, pcb_data=None,
                             fallback_layers=()) -> Dict[str, float]:
    """The #498 map `install_layer_clearances` installs, for a caller that
    needs it before it has a config (route_diff's coupling gap, #1145).
    Quiet; the same precedence: an explicit dict wins, else the sibling
    .kicad_dru of ``input_file`` (or ``PCBData.source_path``)."""
    if layer_clearances is not None:
        return dict(layer_clearances)
    if not input_file:
        input_file = getattr(pcb_data, 'source_path', "") or ""
    return _read_layer_map(input_file, pcb_data, fallback_layers)[0]


def pair_gap_rule_floor(layer_map: Dict[str, float], layers,
                        track_rules: List[TrackRule] = (),
                        p_cls=frozenset(), n_cls=frozenset(),
                        coupled: bool = False
                        ) -> Tuple[float, Optional[str]]:
    """The largest .kicad_dru clearance that binds a diff pair's P against
    its own N on a layer in ``layers``, and what set it: (mm, why), or
    (0.0, None) when no rule binds (#1145).

    KiCad grades P against N like any two nets, so a layer rule (#498) on a
    layer the pair routes on and a track rule (#735) whose class takes in
    the pair (``track_pair_clearance``, pair-exact: an ``other_only`` rule
    exempts a member's own partner, and so does a "keep pairs apart" rule
    when ``coupled`` -- the two names are a pair to KiCad, #1295) both bind
    the coupled run. The caller raises the coupling gap to this and never
    lowers it, so a rule that RELAXES its layer below the class changes
    nothing. One value over every layer: a per-layer gap would need
    per-layer geometry."""
    best, why = 0.0, None
    for layer in layers or ():
        v = layer_map.get(layer) if layer_map else None
        if v is not None and v > best:
            best, why = v, f"the .kicad_dru clearance rule on {layer}"
    if track_rules:
        for layer in list(layers or ()) or [None]:
            v, rule = track_pair_clearance(track_rules, p_cls, n_cls, best,
                                           coupled=coupled, layer=layer)
            if rule is not None:
                best, why = v, (f"the .kicad_dru track rule '{rule.name}' "
                                f"(class '{rule.cls}')")
    return best, why


def install_layer_clearances(config, layer_clearances, input_file, pcb_data=None,
                             net_keepouts=False):
    """Resolve and install the #498 per-layer map on ``config``, engine-side so
    BOTH fronts inherit it (the CLI passes nothing; the GUI passes nothing --
    there is deliberately no flag or control, the .kicad_dru is the single
    source of truth). An explicit dict (tests) wins and stops the auto-read,
    mirroring the net_clearances pattern; None -> read the sibling .kicad_dru
    of ``input_file``, expanded over the BOARD's full copper list (rules may
    target layers outside the routed subset -- via keep-outs still need them)
    and pinned up to the fab tier's clearance floor. Prints what is honored.
    ``net_keepouts``: the caller stamps net-filtered keep-outs (route.py /
    route_diff.py / repair_planes.py), so the design rules derive them
    (net_keepouts.py). A read for a question of the caller's own is made under
    `rules_said.quietly`. With the map goes the board's own hole rule
    (`config.board_hole_rule`)."""
    from obstacle_map import declared_hole_clearance
    try:
        config.board_hole_rule = float(declared_hole_clearance(pcb_data, input_file)[0] or 0.0)
    except Exception:                                          # noqa: BLE001
        pass
    if layer_clearances is not None:
        config.layer_clearances = dict(layer_clearances)
        _install_rules(config, input_file, pcb_data, net_keepouts)
        _record_board_copper(config, pcb_data)
        _install_area_clearance(config, pcb_data)
        return
    if not input_file:
        # Engines whose signatures carry no input path (planes, fanout, oracle
        # sub-configs) discover the board file via PCBData.source_path.
        input_file = getattr(pcb_data, 'source_path', "") or ""
    _install_rules(config, input_file, pcb_data, net_keepouts)
    lmap, notes, copper = _read_layer_map(input_file, pcb_data, config.layers)
    # The copper list the map is expanded over, for pad_pair_clearance (a
    # `*.Cu` pad's shared layers are the BOARD's, not the routed subset's).
    config.board_copper_layers = list(copper)
    # One announcement per (board, map) per process -- plane/fanout runs build
    # several configs for the same board and would repeat it.
    _key = (os.path.abspath(input_file) if input_file else "",
            tuple(sorted(lmap.items())))
    if rules_said.once(_ANNOUNCED, _key):
        for note in notes:
            print(f"  .kicad_dru: {note}")
        if lmap:
            vals = ", ".join(f"{l}:{v:g}" for l, v in sorted(lmap.items()))
            print(f"Per-layer clearance rules from the board's .kicad_dru (#498, "
                  f"replace net/class values on their layers): {vals}")
    config.layer_clearances = lmap
    _install_area_clearance(config, pcb_data)
